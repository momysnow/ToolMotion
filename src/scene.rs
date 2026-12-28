//! La vista 3D: lo sfondo radiale di ToolMotion, la scena disegnata dal renderer di Solidcraft
//! (solidcraft-viewport-gpu, in una paint callback di egui) e il cubo di orientamento di ToolMotion
//! (ViewCube in components/Workspace.tsx), rifatto in egui e guidato dalla telecamera.
//!
//! Tre scene, come i livelli del viewer della prima versione (viewer/Viewer.ts): quella principale (grezzo, modelli, percorso da
//! eseguire, origini, griglia) si ricarica solo quando cambiano programma, setup o impostazioni; il percorso eseguito
//! e le corse macchina cambiano con il movimento; l'utensile è un livello mosso dal renderer a ogni fotogramma.

use std::sync::{Arc, Mutex};

use cad_mesh::Mesh;
use cad_values::Vec3;
use egui::{Color32, Mesh as EguiMesh, Pos2, Rect, Sense, Stroke, Ui, pos2, vec2};
use serde::{Deserialize, Serialize};
use solidcraft_viewport::vec::{Bounds, Vec3Ops as _};
use solidcraft_viewport::{Camera, CameraAnim, Rgb, Scene, SceneLine, SceneMesh, StandardView};
use tm_nc::package::{Held, MagazineStep, Xf};
use solidcraft_viewport_gpu::view::{Frame, MotionRows, Motions, MovingLayer, SceneSlot};
use tm_nc::gcode::operation_at;
use tm_nc::kinematics::{lerp_rot, rot_sweep, tool_axis};
use tm_nc::lathe_tools::{bar_reach, is_bar};
use tm_nc::machine_kinematics::{KinematicConfig, is_tcp, move_tip};
use tm_nc::machines::axis;
use tm_nc::models::{ModelRole, point_mapper, rotation_matrix};
use tm_nc::tools::{Tool, holder_by_id};

use crate::session::Session;
use crate::{Count, count};
use crate::stock_engine::feature_edges;
use crate::theme::{Pal, mix};
use crate::tool_mesh::Look;
use crate::ui::{Cx, font};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PathMode { #[default] All, Done, Operation }
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ColorMode { Material, #[default] Tool, Depth, Compare }

/// Che cosa sta fermo nella vista: la macchina (la tavola gira col pezzo), il pezzo (gira la macchina) o la punta.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Follow { #[default] Machine, Part, Tool }

/// Impostazioni della vista (`ViewSettings`), salvate nella preferenza `view` come nella prima versione.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct ViewSettings {
    pub show_stock: bool, pub show_tool: bool, pub show_holder: bool, pub simple_tool: bool, pub tool_transparent: bool, pub stock_transparent: bool,
    pub path_mode: PathMode, pub show_path: bool, pub show_rapids: bool, pub color_mode: ColorMode, pub show_grid: bool,
    pub show_fixture: bool, pub fixture_transparent: bool, pub show_part: bool, pub part_transparent: bool, pub show_wcs: bool, pub show_envelope: bool,
    /// La macchina della cartella (URDF), con i colori dell'URDF: assi pieni o in vetro, parte fissa in vetro, piena o nascosta.
    pub show_machine: bool, pub machine_transparent: bool, pub show_machine_frame: bool, pub machine_frame_transparent: bool,
    pub follow: Follow,
    /// Sezione: un piano per l'asse del pezzo (vedi `View3d::section`) toglie la metà verso chi guarda.
    pub section: bool,
    /// Confronto con il pezzo finito: scostamento ammesso, µm (intero: le impostazioni sono anche la chiave delle scene).
    pub tolerance: u32,
}
impl Default for ViewSettings {
    fn default() -> Self {
        ViewSettings {
            show_stock: true, show_tool: true, show_holder: true, simple_tool: false, tool_transparent: false, stock_transparent: false,
            path_mode: PathMode::All, show_path: true, show_rapids: true, color_mode: ColorMode::Tool, show_grid: false,
            show_fixture: true, fixture_transparent: false, show_part: true, part_transparent: true, show_wcs: true, show_envelope: false,
            show_machine: true, machine_transparent: false, show_machine_frame: true, machine_frame_transparent: true, follow: Follow::Machine,
            section: false, tolerance: 50,
        }
    }
}

pub(crate) type Slot = (u64, SceneSlot);
pub(crate) fn slot() -> Slot { (0, Arc::new(Mutex::new(None))) }
pub(crate) fn load(slot: &mut Slot, scene: &Scene) { load_as(slot, scene, |_| {}); }
/// Come [`load`], con un ritocco alla geometria prima di darla al renderer.
fn load_as(slot: &mut Slot, scene: &Scene, edit: impl FnOnce(&mut solidcraft_viewport_gpu::view::GpuScene)) {
    // Chiave unica fra tutte le viste: un'anteprima nuova su una vista già usata non deve ritrovare la chiave vecchia (il renderer salta il caricamento).
    static NEXT: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(1);
    slot.0 = NEXT.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
    count(Count::Scenes, 1);
    count(Count::Points, scene.lines.iter().map(|l| l.points.len()).sum());
    count(Count::Triangles, scene.meshes.iter().map(|m| m.mesh.triangles.len()).sum());
    let mut geometry = solidcraft_viewport_gpu::capture::scene_geometry(scene);
    edit(&mut geometry);
    *slot.1.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(geometry);
}

pub struct View3d {
    pub cam: Camera,
    anim: Option<CameraAnim>,
    bounds: Bounds,
    /// Riquadro da inquadrare (senza i rapidi lontani, come quelli di G28) e quello della macchina a riposo, nella vista.
    framed: Bounds,
    machine_box: Option<Bounds>,
    /// Larghezza su altezza dell'ultimo disegno; `fresh`: la vista iniziale è stata adattata prima di conoscerla.
    aspect: f64,
    fresh: bool,
    /// La vista l'ha scelta l'utente (o TM_VIEW): non si cerca più da sola la direzione libera.
    pub touched: bool,
    /// Dove si è premuto, con le pose di pezzo e utensile viste allora (vedi `press`); `released`: ed era un clic.
    aimed: Option<(Pos2, Xf, [[f32; 4]; 4])>,
    released: bool,
    /// Clic semplice in attesa: ora, punto e, sul percorso, versione del programma, movimento e parte percorsa.
    pub clicked: Option<(f64, Pos2, Option<(u64, usize, f64)>)>,
    /// Il puntatore, se è sulla vista e non su ciò che le sta sopra.
    pub hover: Option<Pos2>,
    /// Macchina per cui la direzione libera è già stata cercata.
    freed: Option<usize>,
    /// Tempo del fotogramma prima; `moving`: riproduzione in corso o tempo cambiato (barra trascinata). Finché dura, meno
    /// campioni per le ombre di contatto.
    time: f64,
    moving: bool,
    /// Angolo del mandrino del tornio che gira (radianti) e ora dell'ultimo aggiornamento.
    spin: f64,
    /// Angolo dell'utensile che gira nel mandrino (o nella testa motorizzata) attorno al suo asse.
    tool_spin: f64,
    spun_at: f64,
    main: Slot,
    main_for: Option<(u64, ViewSettings, bool, usize, u64, bool)>,
    /// Percorso eseguito e grezzo all'istante mostrato (livello di anteprima del renderer).
    done: Slot,
    done_for: Option<(u64, ViewSettings, bool, usize, usize, u64, u64)>,
    done_at: f64,
    /// Parte già conclusa del percorso eseguito (livello degli schizzi del renderer): dal primo movimento, nella chiave, a
    /// `fixed_end`. `done` disegna solo la coda.
    fixed: Slot,
    fixed_for: Option<(u64, ViewSettings, bool, usize)>,
    fixed_end: usize,
    /// Il grezzo lo disegna la scheda grafica (vedi `stock_pass`).
    gpu_stock: bool,
    /// Per utensile, rifatti con la versione del programma o la macchina: definizione scritta, petto in basso,
    /// portautensile. `tools_rev` cambia solo se cambiano loro.
    tools: Vec<(String, bool, Option<(Holder, [f64; 3])>)>,
    tools_for: Option<(u64, usize)>,
    tools_rev: u64,
    tool: Slot,
    /// Le facce del livello mobile (utensili, macchina, griffe), da cui `hit_scene` prende quelle da accendere.
    tool_meshes: Vec<SceneMesh>,
    tool_for: Option<(u64, usize, ViewSettings, bool)>,
    tool_transform: [[f32; 4]; 4],
    /// Origini da etichettare: nome, posizione, dimensione della terna.
    wcs: Vec<(String, [f64; 3])>,
    wcs_size: f64,
    fitted: u64,
    /// Il renderer è installato (c'è una GPU wgpu); senza, si vede solo lo sfondo.
    pub gpu: bool,
    /// Il grezzo che si sta tagliando può disegnarlo la GPU (`stock_shader_builds`).
    pub stock_on_gpu: bool,
    /// Il grezzo opaco disegnato dalla GPU (checkpoint meno le passate iniziate), la sua finestra di passate con la
    /// chiave che la identifica e la versione, e il disegno da dare alla vista in questo fotogramma.
    stock_gpu: Arc<crate::stock_gpu::StockGpu>,
    span_for: Option<(Arc<tm_nc::engine_cuts::CutPlan>, usize, u64, usize)>,
    span: Option<(u64, Arc<crate::stock_gpu::Span>)>,
    custom: Option<(u64, Arc<dyn solidcraft_viewport_gpu::view::CustomPass>)>,
    /// Mesh della macchina chiesta (nome della cartella) e pronte; posa di ogni corpo in questo fotogramma.
    machine: Arc<Mutex<(Option<String>, Option<Arc<MachineMeshes>>)>>,
    motions: Motions,
    /// I corpi che si toccano adesso, ridisegnati in rosso sopra i loro (evidenziazione del renderer): così un urto che
    /// comincia o finisce carica solo quei corpi. Chiave: nomi, utensile in uso, `tool_for`, versione, macchina.
    hit: Slot,
    hit_for: Option<(Vec<String>, usize, Option<(u64, usize, ViewSettings, bool)>, u64, usize)>,
    hit_slots: Vec<u32>,
    machine_radius: f64,
    /// La macchina disegnata nel livello dell'utensile (si ricarica con lui, non con la scena principale).
    machine_layer_for: Option<(usize, bool, bool, Option<String>, u64)>,
    repaint: Option<egui::Context>,
    /// Dal sistema del pezzo, in cui è costruita la scena, a quello della vista (vedi `Follow`): entra solo nella
    /// proiezione, così le scene non si ricaricano.
    display: Xf,
    /// Sezione: la Y del piano (sistema del pezzo) che taglia la vista, parallelo a XZ. Tornio: l'asse del mandrino,
    /// così si vede il profilo; fresa: il centro del grezzo.
    section: Option<f64>,
}

impl View3d {
    pub fn new(gpu: bool) -> View3d {
        View3d {
            cam: Camera::default(), anim: None, bounds: Bounds::default(), framed: Bounds::default(), machine_box: None, aspect: 1.0, fresh: false, touched: false, aimed: None, released: false, clicked: None, hover: None, freed: None, time: f64::NAN, moving: false, spin: 0.0, tool_spin: 0.0, spun_at: 0.0, main: slot(), main_for: None, done: slot(), done_for: None, done_at: 0.0,
            fixed: slot(), fixed_for: None, fixed_end: 0, gpu_stock: false, tools: vec![], tools_for: None, tools_rev: 0,
            tool: slot(), tool_meshes: vec![], tool_for: None, tool_transform: IDENTITY, wcs: vec![], wcs_size: 10.0, fitted: u64::MAX, gpu, stock_on_gpu: gpu,
            stock_gpu: Arc::default(), span_for: None, span: None, custom: None,
            machine: Arc::default(), hit: slot(), hit_for: None, hit_slots: vec![], motions: Motions::default(), machine_radius: 0.0, repaint: None, machine_layer_for: None, display: Xf::ID, section: None,
        }
    }

    /// Porta la telecamera su una vista standard, con la stessa animazione di Solidcraft.
    pub fn set_view(&mut self, view: StandardView, now: f64) {
        let mut to = self.cam;
        to.set_view(view);
        to.fit_aspect(&self.in_view(&self.framed), self.aspect);
        self.touched = true;
        self.anim = Some(CameraAnim::new(self.cam, to, now));
    }

    /// Una scatola del sistema del pezzo in quello della vista.
    fn in_view(&self, b: &Bounds) -> Bounds { moved_box(&self.display, b) }

    /// Proiezione della telecamera composta con il passaggio dal sistema del pezzo alla vista.
    fn view_proj(&self, aspect: f64, radius: f64) -> solidcraft_viewport::Mat4 {
        let (r, t) = (self.display.r, self.display.t);
        let d = solidcraft_viewport::Mat4([[r[0][0], r[1][0], r[2][0], 0.0], [r[0][1], r[1][1], r[2][1], 0.0], [r[0][2], r[1][2], r[2][2], 0.0], [t[0], t[1], t[2], 1.0]]);
        self.cam.view_proj(aspect, radius).mul(&d)
    }

    pub fn fit(&mut self, now: f64) {
        let fitted = |b: &Bounds| { let mut c = self.cam; c.fit_aspect(b, self.aspect); c };
        let mut to = fitted(&self.in_view(&self.framed));
        // Già adattata al pezzo: si passa alla macchina intera, e da lì di nuovo al pezzo.
        if len3(to.target - self.cam.target) < 0.01 * to.distance && (to.distance / self.cam.distance - 1.0).abs() < 0.01 && let Some(b) = &self.machine_box { to = fitted(b); }
        self.anim = Some(CameraAnim::new(self.cam, to, now));
    }

    /// Aggiorna le scene dallo stato: ogni livello si ricarica solo se è cambiato ciò che mostra.
    pub fn sync(&mut self, s: &Session, v: &ViewSettings, pal: &Pal, now: f64) {
        let p = &s.program;
        let Some(pose) = tm_nc::gcode::pose_at(p, s.view_time()) else { return };
        let op = operation_at(p, pose.index);
        let main_op = if v.path_mode == PathMode::Operation { op } else { usize::MAX };
        self.moving = s.playing || std::mem::replace(&mut self.time, s.view_time()) != s.view_time();
        // Percorso eseguito e grezzo: a ogni istante o superficie nuova, al più dieci volte al secondo finché il tempo corre.
        // La stessa superficie con e senza i colori del confronto sono due disegni.
        let stock = s.sim.as_ref().map_or(0, |sim| { let (version, shown) = sim.shown(); version * 2 + u64::from(compared(s, v, shown.as_ref()).is_some()) });
        let done_key = (s.version, *v, pal.dark, pose.index, op, stock, pose.fraction.to_bits());
        // Tornio: il grezzo è solo questo (la GPU non sottrae le passate in corso), quindi ogni superficie nuova si mostra subito.
        let new_turned = tm_nc::machines::is_lathe(&s.machine) && self.done_for.is_some_and(|k| k.5 != stock);
        let new_done = self.done_for.is_none_or(|k| k != done_key && (!self.moving || now - self.done_at > 0.1 || new_turned || (k.0, k.1, k.2) != (done_key.0, done_key.1, done_key.2)));
        if new_done {
            self.done_for = Some(done_key);
            self.done_at = now;
        }
        // Il grezzo trasparente sta nella scena principale (il livello di anteprima non disegna superfici trasparenti),
        // con la superficie dell'ultimo aggiornamento del percorso eseguito: stesso limite di dieci al secondo.
        let glass = if v.stock_transparent { self.done_for.map_or(0, |k| k.5) } else { 0 };
        // Prima dell'inquadratura, che la usa.
        self.display = display_frame(s, v.follow);
        let machine = self.machine_meshes(s);
        let shown = machine.as_ref().filter(|_| v.show_machine);
        if self.main_for != Some((s.version, *v, pal.dark, main_op, glass, shown.is_some())) {
            self.main_for = Some((s.version, *v, pal.dark, main_op, glass, shown.is_some()));
            self.bounds = scene_bounds(s);
            self.framed = scene_box(s);
            let cut = &p.stats.cut_bounds;
            if cut.min[0] < f64::INFINITY { self.framed.add(v3(cut.min)); self.framed.add(v3(cut.max)); }
            let scene = main_scene(s, v, pal, main_op, shown.map(|m| (m.as_ref(), s)));
            load(&mut self.main, &scene);
            let labels = std::iter::once("G54".to_string()).chain(p.used_wcs.iter().filter(|l| *l != "G54" && *l != "G53").cloned());
            let off = s.offsets();
            self.wcs = labels.map(|l| { let o = off.get(&l).copied().unwrap_or([0.0; 3]); (l, o) }).collect();
            self.wcs_size = wcs_size(s);
            if self.fitted != s.program_id {
                // Programma nuovo: vista isometrica adattata, senza animazione (`viewer.view('iso', false)`).
                self.fitted = s.program_id;
                self.cam.set_view(StandardView::Iso);
                self.cam.fit_aspect(&self.in_view(&self.framed), self.aspect);
                self.anim = None;
                (self.fresh, self.touched, self.freed) = (true, false, None);
            }
        }
        if new_done {
            let first = if v.path_mode == PathMode::Operation { p.operations[op].start_move } else { 0 };
            self.fix_path(s, v, pal, first, pose.index);
            // Il vetro qui è solo il grezzo neutro della sezione del confronto (`stock_meshes`): resta la sua faccia tagliata.
            load_as(&mut self.done, &done_scene(s, v, pal, self.fixed_end..pose.index + 1, pose.fraction, op, &self.bounds), |g| g.glass.clear());
        }
        // Utensile: si ricostruisce solo se cambiano definizione, colori o trasparenza; la posa è una trasformazione.
        let base = p.moves[pose.index].tool as usize;
        let change = if shown.is_some() && !tm_nc::machines::is_lathe(&s.machine) { s.tool_change(s.view_time()) } else { None };
        // A metà della pausa, con la testa in alto, l'utensile nuovo prende il posto del vecchio.
        let (old, new) = change.map_or((base, base), |(next, _)| (p.operations[next - 1].tool, p.operations[next].tool));
        let tool = if change.is_some_and(|(_, f)| f >= 0.5) { new } else { old };
        // Con la macchina ci sono tutti gli utensili del programma: sulla torretta ognuno alla sua stazione, sulle frese
        // quelli fermi ridotti a un punto. Così il cambio utensile non ricarica la macchina.
        let turret = shown.is_some() && s.package.as_ref().is_some_and(|p| p.turret.is_some());
        let drawn: Vec<usize> = if shown.is_some() { (0..s.defs.len()).collect() } else { vec![tool] };
        let tools_for = (s.version, s.package.as_ref().map_or(0, |p| Arc::as_ptr(p) as usize));
        if self.tools_for != Some(tools_for) {
            self.tools_for = Some(tools_for);
            let tools = (0..s.defs.len()).map(|k| (serde_json::to_string(&s.defs[k]).unwrap_or_default(), rake_down(s, k), holder_of(s, k))).collect();
            if self.tools != tools { (self.tools, self.tools_rev) = (tools, self.tools_rev + 1); }
        }
        let holders: Vec<Option<(Holder, [f64; 3])>> = self.tools.iter().enumerate().map(|(k, t)| t.2.filter(|_| turret || k == tool)).collect();
        // L'utensile in uso conta solo se cambia ciò che si disegna: da solo, o con il portautensile che ha soltanto lui.
        let one = if shown.is_some() && (turret || holders[tool].is_none()) { usize::MAX } else { tool };
        let tool_key = (self.tools_rev, one, *v, pal.dark);
        // Griffe disegnate dall'app: quelle del modello della macchina non si vedono.
        // Lo stesso per gli utensili generici del magazzino di una fresa: nei posti ci sono quelli del programma.
        let hide = s.package.as_ref().and_then(|p| p.jaws.clone().filter(|_| s.own_jaws()).or(p.magazine.as_ref().and_then(|m| m.tools.clone())));
        let jaws = shown.is_some() && s.own_jaws();
        let layer = shown.map(|m| (Arc::as_ptr(m) as usize, v.machine_transparent, pal.dark, hide.clone(), if jaws { s.version } else { 0 }));
        if self.tool_for.as_ref() != Some(&tool_key) || self.machine_layer_for != layer {
            self.tool_for = Some(tool_key);
            self.machine_layer_for = layer;
            let mut scene = if shown.is_some() {
                let mut all = Scene { transparent: true, radius: 400.0, ..Default::default() };
                for &k in &drawn {
                    let one = mounted_tool_scene(s, k, v, pal);
                    all.meshes.extend(one.meshes);
                    all.lines.extend(one.lines);
                }
                all
            } else { mounted_tool_scene(s, tool, v, pal) };
            if let Some(m) = shown {
                let ms = machine_scene(m, v, pal, hide.as_deref());
                scene.meshes.extend(ms.meshes);
                scene.lines.extend(ms.lines);
                if jaws { jaw_scene(&mut scene, s, v, pal); }
            }
            load(&mut self.tool, &scene);
            self.tool_meshes = scene.meshes;
        }
        self.tool_transform = tool_pose(s, pose.index, [pose.x, pose.y, pose.z]);
        // Il mandrino gira con il tempo vero, non con quello del programma: a 40× sembrerebbe fermo o a scatti. Sul tornio
        // porta il pezzo, sulle frese e nelle teste motorizzate l'utensile.
        // shortcut: un giro e un quinto al secondo per ogni S, perché ai giri veri l'occhio vede solo sfarfallio.
        let modal = &p.moves[pose.index].modal;
        // Come nel motore: M133 e C valgono finché non torna M3, ma un utensile a inserto non gira mai.
        let live = modal.live && s.defs[base].insert.is_none();
        let turning = tm_nc::machines::is_lathe(&s.machine) && !live;
        let sign = match modal.spindle_dir { 3 => 1.0, 4 => -1.0, _ => 0.0 };
        let step = if s.playing { (now - self.spun_at).clamp(0.0, 0.1) * 1.2 * std::f64::consts::TAU } else { 0.0 };
        self.spin = if turning { (self.spin + sign * step).rem_euclid(std::f64::consts::TAU) } else { 0.0 };
        // M3 è orario visto dal mandrino: attorno all'asse dell'utensile, che va dalla punta in su, l'angolo cala.
        // shortcut: le teste motorizzate girano sempre in avanti, il verso di M134 non è nel programma letto.
        let sign = if turning || change.is_some() { 0.0 } else if live { 1.0 } else { sign };
        self.tool_spin = if turning { 0.0 } else { (self.tool_spin - sign * step).rem_euclid(std::f64::consts::TAU) };
        self.spun_at = now;
        // Un millesimo in più: `goto_event` e Play si fermano poco dopo l'inizio, anche di un contatto di un istante.
        let t = s.view_time();
        let mut hit: Vec<String> = s.event_list().iter().filter(|e| e.contacts.iter().any(|c| c.0 <= t && t <= c.1 + 1e-3)).flat_map(|e| e.bodies.clone()).collect();
        hit.sort();
        hit.dedup();
        let hit_for = Some((hit, tool, self.tool_for, s.version, shown.map_or(0, |m| Arc::as_ptr(m) as usize)));
        if self.hit_for != hit_for {
            let scene = hit_scene(s, &hit_for.as_ref().unwrap().0, tool, &self.tool_meshes, shown.map(Arc::as_ref), v, pal);
            self.hit_slots = scene.meshes.iter().map(|m| m.motion_slot).filter(|k| *k != 0).collect();
            self.hit_for = hit_for;
            // Il renderer non disegna il vetro di questo livello, e il rosso pieno finirebbe sotto quello dei corpi: va fra le
            // superfici trasparenti, che vengono dopo (i vertici sono gli stessi).
            load_as(&mut self.hit, &scene, |g| g.trans = std::mem::take(&mut g.glass));
        }
        let (mut rows, radius) = match (shown, &s.package, s.axes_at(s.view_time())) {
            (Some(m), Some(p), Some(mut axes)) => {
                let q0 = p.joints(&axes);
                // L'utensile `base` nel sistema del naso; un altro ha la punta più su o più giù della differenza di lunghezza.
                let in_nose = p.urdf.pose(&p.nose, &q0).inverse().mul(&p.work_frame(&q0, s.setup.g54)).mul(&of_columns(&self.tool_transform));
                let length = |k: usize| tm_nc::setup::tool_gauge(&s.machine, Some(&s.defs[k]));
                let mounted = |k: usize| in_nose.mul(&Xf::at([0.0, 0.0, length(base) - length(k)]));
                let (mut pots, now) = s.pockets(change.map_or(op, |(next, _)| next - 1));
                let mut step = MagazineStep::rest(axes, if p.magazine.is_some() { now } else { 1.0 });
                if let Some((next, f)) = change {
                    step = match &p.magazine {
                        // Il braccio non scambia un utensile con sé stesso.
                        Some(m) if m.arm.is_some() && old == new => step,
                        Some(m) => m.at(f, axes, now, pots[new]),
                        // Senza magazzino nel modello: un terzo della pausa per salire al limite di Z, un terzo per lo scambio,
                        // un terzo per tornare.
                        None => {
                            let up = (f.min(1.0 - f) * 3.0).min(1.0);
                            if let Some(z) = axis(&s.machine, "Z") { step.axes[2] += (z.max - axes[2]).max(0.0) * up; }
                            step
                        }
                    };
                    if step.held == Held::New { pots = s.pockets(next).0; }
                    axes = step.axes;
                    let q = p.joints(&axes);
                    self.tool_transform = columns(&p.work_frame(&q, s.setup.g54).inverse().mul(&p.urdf.pose(&p.nose, &q)).mul(&mounted(tool)));
                }
                // Gli utensili del programma nei loro posti del magazzino, tranne quello nel mandrino.
                let q = p.joints(&axes);
                let pockets: Vec<Option<Xf>> = (0..s.defs.len()).map(|k| {
                    let held = match step.held { Held::None | Held::Arm => None, _ => Some(tool) };
                    if held == Some(k) || p.turret.is_some() { return None; }
                    let at = if step.held == Held::Arm && k == old { p.urdf.pose(&p.nose, &q) } else { p.pocket_pose(&q, &step, pots[k])? };
                    let at = if step.held == Held::Arm && (k == old || k == new) { p.arm_motion(&step)?.mul(&at) } else { at };
                    Some(at.mul(&mounted(k)))
                }).collect();
                let extra = p.magazine_joints(&step);
                let stations: Vec<(f64, [f64; 3], bool)> = (0..s.defs.len()).map(|k| (s.program.tools[k].hint.num, s.away(k), holders[k].is_some_and(|h| h.0 == Holder::Live { radial: true }))).collect();
                if tm_nc::machines::is_lathe(&s.machine) {
                    axes = crate::machine_check::back(&axes, s.away_at(s.view_time()));
                }
                (machine_motions(m, p, axes, s.turret_station(s.view_time()), s.setup.g54, self.tool_transform, &stations, &pockets, &extra, tool, self.spin, self.tool_spin), m.radius)
            }
            // Senza macchina c'è solo l'utensile in uso, che gira attorno al suo asse, con il suo blocco.
            _ => (vec![(TOOL_SLOT + tool as u32, motion_rows(&Xf::turn([0.0, 0.0, 1.0], self.tool_spin))), (BLOCK_SLOT + tool as u32, motion_rows(&Xf::at([0.0, 0.0, s.away(tool).iter().sum()])))], 0.0),
        };
        self.machine_radius = radius;
        // L'evidenziazione non passa per la posa del livello mobile: la porta il suo movimento.
        let to_part = of_columns(&self.tool_transform);
        let lit: Vec<_> = rows.iter().filter(|(k, _)| self.hit_slots.contains(&(k + HIT_SLOT))).map(|(k, x)| (k + HIT_SLOT, after(&to_part, x))).collect();
        rows.extend(lit);
        self.motions = Motions::new(rows);
        self.machine_box = shown.zip(s.package.as_ref()).zip(s.axes_at(s.view_time())).map(|((m, p), axes)| moved_box(&self.display.mul(&p.work_frame(&p.joints(&axes), s.setup.g54).inverse()), &m.home));
        // Una volta per programma e macchina, se l'utente non ha ancora girato la vista: la direzione da cui il pezzo si vede.
        if let Some(m) = shown && !self.touched && self.freed != Some(Arc::as_ptr(m) as usize) {
            self.freed = Some(Arc::as_ptr(m) as usize);
            if let Some(back) = free_direction(s, v, m, &self.framed, v.follow) { self.cam = self.cam.looking_from(back); }
        }
        self.section = v.section.then(|| if tm_nc::machines::is_lathe(&s.machine) { 0.0 } else { (s.stock.min[1] + s.stock.max[1]) / 2.0 });
        self.custom = self.stock_pass(s, v, pal);
    }

    /// Aggiorna la parte ferma del percorso eseguito, da `first` al movimento in corso `index` escluso.
    fn fix_path(&mut self, s: &Session, v: &ViewSettings, pal: &Pal, first: usize, index: usize) {
        let key = Some((s.version, *v, pal.dark, first));
        let end = if !v.show_path { first } else { fixed_end(&s.program, first, if self.fixed_for == key { self.fixed_end } else { first }, index) };
        if self.fixed_for == key && self.fixed_end == end { return; }
        (self.fixed_for, self.fixed_end) = (key, end);
        let mut scene = Scene { transparent: true, radius: self.bounds.diagonal().max(100.0), ..Default::default() };
        path_lines(&mut scene.lines, s, first..end, None, 1.0, v.show_rapids);
        load(&mut self.fixed, &scene);
    }

    /// Le mesh della macchina sono ancora in lettura (le catture le aspettano).
    pub fn loading(&self) -> bool { let m = self.machine.lock().unwrap_or_else(std::sync::PoisonError::into_inner); m.0.is_some() && m.1.is_none() }

    /// Le mesh della macchina del setup, se pronte; la prima volta le fa leggere a un thread.
    fn machine_meshes(&mut self, s: &Session) -> Option<Arc<MachineMeshes>> {
        let want = s.package.as_ref().and_then(|p| p.machine.package.clone());
        let mut slot = self.machine.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        if slot.0 != want {
            *slot = (want.clone(), None);
            if let (Some(name), Some(p)) = (want, s.package.clone()) {
                let (shared, ctx) = (self.machine.clone(), self.repaint.clone());
                std::thread::spawn(move || {
                    let loaded = load_machine(&p, &name);
                    let mut slot = shared.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
                    // Solo se è ancora la macchina chiesta: un caricamento vecchio non copre quello nuovo.
                    if slot.0.as_deref() == Some(name.as_str()) {
                        match loaded { Ok(m) => slot.1 = Some(Arc::new(m)), Err(e) => eprintln!("Macchina {name}: {e}") }
                    }
                    if let Some(c) = ctx { c.request_repaint(); }
                });
            }
        }
        slot.1.clone()
    }

    /// Il grezzo opaco per la GPU: superficie del checkpoint mostrato, passate della sua finestra, tempo e colori.
    fn stock_pass(&mut self, s: &Session, v: &ViewSettings, pal: &Pal) -> Option<(u64, Arc<dyn solidcraft_viewport_gpu::view::CustomPass>)> {
        // Tornio: le passate dopo il checkpoint sono rivoluzioni, non frese; il grezzo esatto lo disegna la CPU.
        // Sezione: il passo della GPU non conosce il piano di taglio, il grezzo lo disegna la CPU.
        self.gpu_stock = self.gpu && self.stock_on_gpu && v.show_stock && !v.stock_transparent && !v.section && !tm_nc::machines::is_lathe(&s.machine);
        let sim = s.sim.as_ref().filter(|_| self.gpu_stock)?;
        let (version, shown) = sim.shown();
        // Confronto: i colori sono della superficie esatta; finché non arriva, e in riproduzione, disegna la GPU.
        self.gpu_stock = v.color_mode != ColorMode::Compare || shown.as_ref().is_none_or(|m| m.checkpoint.is_some());
        let (cut0, time0, surface) = shown?.checkpoint.clone()?;
        let end = sim.span_end(cut0, s.time);
        crate::count(crate::Count::Missed, sim.begun(end, s.time).filter(|c| c.cutting && touches(c, &s.stock)).count());
        // Il piano tenuto qui non si libera, quindi un nuovo calcolo non ne può riusare l'indirizzo.
        let id = (cut0, time0.to_bits(), end);
        if !self.span_for.as_ref().is_some_and(|(p, c, t, e)| Arc::ptr_eq(p, &sim.plan) && (*c, *t, *e) == id) {
            let plan = &sim.plan;
            let reach = plan.cuts.iter().map(|c| c.radius).fold(0.0, f64::max);
            let ceiling = s.stock.max[2] + reach + 1.0;
            let list: Vec<_> = (cut0..end.min(plan.cuts.len()))
                .filter(|&k| plan.cuts[k].cutting && touches(&plan.cuts[k], &s.stock))
                .map(|k| (&plan.cuts[k], sim.cut_start(k), plan.end[k]))
                .collect();
            let n = self.span.as_ref().map_or(0, |x| x.0) + 1;
            self.span = Some((n, Arc::new(crate::stock_gpu::span(&list, time0, ceiling))));
            self.span_for = Some((sim.plan.clone(), id.0, id.1, id.2));
        }
        let span = self.span.clone()?;
        let palette: Vec<[f32; 3]> = crate::theme::TOOL_COLORS.iter().map(|&c| linear(c)).collect();
        let mode = match v.color_mode { ColorMode::Material | ColorMode::Compare => 0, ColorMode::Tool => 1, ColorMode::Depth => 2 };
        let ink = if pal.dark { 0x23272d } else { 0x434a50 };
        let mut i = self.stock_gpu.inputs.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        *i = crate::stock_gpu::Inputs {
            up: self.display.inverse().dir([0.0, 0.0, 1.0]).map(|x| x as f32),
            surface: Some((version, surface)),
            span: Some(span.clone()),
            time: s.time,
            precision: sim.precision,
            top: s.stock.max[2],
            bottom: s.stock.min[2],
            mode,
            stock: linear(STOCK_BASE[usize::from(pal.dark)]),
            cut: linear(STOCK_CUT[usize::from(pal.dark)]),
            ink: linear(ink),
            palette,
            contours: true,
        };
        let key = [version, span.0, s.time.to_bits(), u64::from(mode), u64::from(pal.dark)].iter().fold(0xcbf2_9ce4_8422_2325u64, |h, &x| (h ^ x).wrapping_mul(0x0100_0000_01b3));
        Some((key, self.stock_gpu.clone()))
    }

    /// Il primo oggetto sotto il punto `at` della vista `rect`: grezzo, utensile con portautensile o staffaggio.
    pub fn pick(&self, s: &Session, v: &ViewSettings, pal: &Pal, rect: Rect, at: Pos2) -> Option<Picked> {
        let (o, d) = self.ray(rect, at);
        self.first_hit(s, v, pal, o, d, false).map(|h| h.0)
    }

    /// Il raggio sotto il punto `at` della vista `rect`, nel sistema del pezzo.
    fn ray(&self, rect: Rect, at: Pos2) -> ([f64; 3], [f64; 3]) {
        let (o, d) = self.cam.ray(f64::from(at.x - rect.left()), f64::from(at.y - rect.top()), f64::from(rect.width()), f64::from(rect.height()));
        let back = self.display.inverse();
        (back.apply([o.x, o.y, o.z]), back.dir([d.x, d.y, d.z]))
    }

    /// Il punto di grezzo, staffaggio o pezzo finito sotto `at`, nel sistema del pezzo. Come vertice si prende il più
    /// vicino entro 10 punti fra i tre del triangolo colpito, se è un angolo vero e si vede.
    // shortcut: tutti i triangoli a ogni chiamata; un albero (`tm_nc::collide::Bvh`) se con grezzi enormi il segno va a scatti.
    pub fn point_at(&self, s: &Session, v: &ViewSettings, pal: &Pal, rect: Rect, at: Pos2) -> Option<Spot> {
        const REACH: f32 = 10.0;
        let cut = self.cut();
        let removed = |p: [f64; 3], margin: f64| cut.is_some_and(|(y, n)| (p[1] - y) * n > margin);
        // Sezione: la metà tolta non si vede, il raggio parte dal piano (`true`).
        let cast = |at: Pos2| {
            let (o, d) = self.ray(rect, at);
            let Some((y, _)) = cut.filter(|_| removed(o, 0.0)) else { return Some((o, d, false)) };
            let k = (y - o[1]) / d[1];
            (k.is_finite() && k > 0.0).then(|| ([0, 1, 2].map(|i| o[i] + d[i] * k), d, true))
        };
        let (o, d, from_cut) = cast(at)?;
        let (what, p, t) = self.first_hit(s, v, pal, o, d, true)?;
        let [a, b, c] = t.map(v3);
        // Una faccia vista da dietro: il raggio parte dentro il corpo, e lì si vede la superficie tagliata.
        if from_cut && (b - a).cross(c - a).dot(v3(d)) > 0.0 { return Some((o, false, what)); }
        let mut near: Vec<_> = t.into_iter().filter(|q| !removed(*q, 0.01)).filter_map(|q| Some((q, self.on_screen(rect, q)?.distance(at), vec![]))).filter(|q| q.1 <= REACH).collect();
        if near.is_empty() { return Some((p, false, what)); }
        near.sort_by(|a, b| a.1.total_cmp(&b.1));
        // Le normali delle facce attorno a ogni vertice.
        self.each_triangle(s, v, pal, true, |t, _| for (q, _, normals) in &mut near {
            let t = t.map(v3);
            if t.iter().any(|x| len3(*x - v3(*q)) < 1e-3) { normals.extend(face_normal(t)); }
        });
        let corner = near.into_iter().find(|(q, gap, normals)| is_corner(normals) && {
            // Si vede se si vede il triangolo colpito fino a un punto da lui.
            let m = [0, 1, 2].map(|i| q[i] + (p[i] - q[i]) * f64::from(gap.recip().min(1.0)));
            self.on_screen(rect, m).and_then(cast).is_some_and(|(o, d, _)| self.first_hit(s, v, pal, o, d, true).is_none_or(|h| h.2 == t || (v3(m) - v3(h.1)).dot(v3(d)) < 0.01))
        });
        Some(corner.map_or((p, false, what), |q| (q.0, true, what)))
    }

    /// Dove si vede il punto `p` del sistema del pezzo, se sta davanti all'occhio.
    pub fn on_screen(&self, rect: Rect, p: [f64; 3]) -> Option<Pos2> {
        let c = self.view_proj(f64::from(rect.width()) / f64::from(rect.height().max(1.0)), self.bounds.diagonal().max(1.0)).apply(v3(p));
        (c[3] > 0.0).then(|| pos2(rect.left() + ((c[0] / c[3] + 1.0) / 2.0) as f32 * rect.width(), rect.top() + ((1.0 - c[1] / c[3]) / 2.0) as f32 * rect.height()))
    }

    /// Sezione: la Y del piano e il verso (±1) della metà tolta, quella dalla parte dell'occhio (in prospettiva la sua
    /// posizione, in ortogonale la direzione).
    fn cut(&self) -> Option<(f64, f64)> {
        let (y, back) = (self.section?, self.display.inverse());
        let (e, b) = (self.cam.eye(), self.cam.back());
        let toward = if self.cam.fov > 0.0 { back.apply([e.x, e.y, e.z])[1] - y } else { back.dir([b.x, b.y, b.z])[1] };
        Some((y, if toward >= 0.0 { 1.0 } else { -1.0 }))
    }

    /// Il primo oggetto lungo il raggio da `o` in direzione `d`, nel sistema del pezzo, con il punto e il triangolo colpiti.
    /// `parts`: anche il pezzo finito.
    fn first_hit(&self, s: &Session, v: &ViewSettings, pal: &Pal, o: [f64; 3], d: [f64; 3], parts: bool) -> Option<(Picked, [f64; 3], [[f64; 3]; 3])> {
        let mut best: Option<(f64, Picked, [[f64; 3]; 3])> = None;
        self.each_triangle(s, v, pal, parts, |t, what| {
            if let Some(k) = ray_triangle(o, d, t) && best.is_none_or(|b| k < b.0) { best = Some((k, what, t)); }
        });
        best.map(|(k, what, t)| (what, [0, 1, 2].map(|i| o[i] + d[i] * k), t))
    }

    /// Tutti i triangoli che si possono cliccare, nel sistema del pezzo. `parts`: anche il pezzo finito.
    fn each_triangle(&self, s: &Session, v: &ViewSettings, pal: &Pal, parts: bool, mut hit: impl FnMut([[f64; 3]; 3], Picked)) {
        let mesh_tris = |m: &Mesh, map: &dyn Fn([f64; 3]) -> [f64; 3]| -> Vec<[[f64; 3]; 3]> {
            m.triangles.iter().map(|t| t.map(|i| { let p = m.positions[i as usize]; map([p.x, p.y, p.z]) })).collect()
        };
        if v.show_stock && let Some(sim) = &s.sim {
            match sim.shown().1 {
                Some(m) => for t in m.positions.chunks_exact(3) { hit([0, 1, 2].map(|i| t[i].map(f64::from)), Picked::Stock) },
                None => for t in mesh_tris(&box_mesh(s.stock.min, s.stock.max), &|p| p) { hit(t, Picked::Stock) },
            }
        }
        let parts = s.setup.models.iter().filter(|m| parts && v.show_part && m.role == ModelRole::Part);
        // Le griffe nella vista sono copie: vengono da un file se nel setup ce n'è una.
        let jaws = s.setup.models.iter().any(|m| m.role == ModelRole::Jaw);
        for model in s.fixtures().filter(|_| v.show_fixture).chain(parts).filter(|m| m.visible) {
            let from_file = model.shape.is_none() && (jaws || s.setup.models.iter().any(|m| std::ptr::eq(m, model)));
            let what = if from_file { Picked::Model } else { Picked::Fixture };
            let (map, p) = (point_mapper(model.transform), &model.mesh.positions);
            for t in triangles_of(&model.mesh) { hit(t.map(|i| map([p[i * 3], p[i * 3 + 1], p[i * 3 + 2]].map(f64::from))), what); }
        }
        if v.show_tool && let Some(pose) = tm_nc::gcode::pose_at(&s.program, s.view_time()) {
            let m = self.tool_transform.map(|c| c.map(f64::from));
            let to_world = |p: [f64; 3]| [0, 1, 2].map(|r| m[0][r] * p[0] + m[1][r] * p[1] + m[2][r] * p[2] + m[3][r]);
            for part in mounted_tool_scene(s, s.program.moves[pose.index].tool as usize, v, pal).meshes {
                for t in mesh_tris(&part.mesh, &to_world) { hit(t, Picked::Tool); }
            }
        }
    }

    /// Mouse premuto, da chiamare prima di `sync`: vale la vista che si vede ancora, perché in riproduzione al rilascio il
    /// pezzo è già altrove. `free`: niente pannellini o menu aperti, che quel clic chiude soltanto.
    pub fn press(&mut self, ui: &Ui, free: bool) {
        let Some(at) = ui.input(|i| i.pointer.interact_pos().filter(|_| i.pointer.primary_pressed())) else { return };
        self.aimed = free.then_some((at, self.display, self.tool_transform));
    }

    /// Il punto del percorso cliccato, quando è passato il tempo in cui il clic poteva diventare doppio.
    pub fn click(&mut self, ui: &Ui, s: &Session, v: &ViewSettings, pal: &Pal, rect: Rect) -> Option<(usize, f64)> {
        let now = ui.input(|i| i.time);
        if std::mem::take(&mut self.released) && let Some((at, display, tool)) = self.aimed.take() {
            let current = (std::mem::replace(&mut self.display, display), std::mem::replace(&mut self.tool_transform, tool));
            self.clicked = self.path_at(s, v, pal, rect, at).map(|(k, f)| (now, at, Some((s.version, k, f))));
            (self.display, self.tool_transform) = current;
        }
        self.settled(ui)?.1.filter(|c| c.0 == s.version).map(|(_, k, f)| (k, f))
    }

    /// Come `click`, ma il punto dello schermo, qualunque cosa ci sia sotto.
    pub fn point_click(&mut self, ui: &Ui) -> Option<Pos2> {
        if std::mem::take(&mut self.released) && let Some((at, ..)) = self.aimed.take() { self.clicked = Some((ui.input(|i| i.time), at, None)); }
        self.settled(ui).filter(|c| c.1.is_none()).map(|c| c.0)
    }

    /// Il clic in attesa, quando è passato il tempo in cui poteva diventare doppio.
    fn settled(&mut self, ui: &Ui) -> Option<(Pos2, Option<(u64, usize, f64)>)> {
        let (since, at, on) = self.clicked?;
        let left = since + ui.ctx().options(|o| o.input_options.max_double_click_delay) - ui.input(|i| i.time);
        if left > 0.0 { ui.ctx().request_repaint_after(std::time::Duration::from_secs_f64(left)); return None; }
        self.clicked = None;
        // Chi chiama cambia il tempo dopo `sync`, e senza eventi nessun altro chiede il fotogramma che lo mostra.
        ui.ctx().request_repaint();
        Some((at, on))
    }

    /// Il punto del percorso disegnato sotto `at`, entro 6 punti: movimento e parte percorsa. Fra le linee alla stessa
    /// distanza quella più vicina all'occhio; una linea coperta da grezzo, utensile o staffaggio non si vede e non vale.
    // shortcut: la macchina non copre, e con la sezione contano anche le linee nella metà tolta; provare anche quelle se
    // capita di cliccare linee che non si vedono.
    pub fn path_at(&self, s: &Session, v: &ViewSettings, pal: &Pal, rect: Rect, at: Pos2) -> Option<(usize, f64)> {
        const REACH: f64 = 6.0;
        let pose = tm_nc::gcode::pose_at(&s.program, s.view_time()).filter(|_| v.show_path)?;
        let range = match v.path_mode {
            PathMode::All => 0..s.program.moves.len(),
            PathMode::Done => 0..pose.index + 1,
            PathMode::Operation => { let o = &s.program.operations[operation_at(&s.program, pose.index)]; o.start_move..o.end_move }
        };
        let pointer = (f64::from(at.x - rect.left()), f64::from(at.y - rect.top()));
        // (distanza a mezzi punti, verso l'occhio, movimento, parte percorsa, punto nella vista)
        let mut found: Vec<(i64, f64, usize, f64, Vec3)> = range.filter_map(|k| {
            let upto = if v.path_mode == PathMode::Done && k == pose.index { pose.fraction } else { 1.0 };
            let (pts, _) = move_points(s, k, upto).filter(|m| v.show_rapids || !m.1)?;
            let pts: Vec<Vec3> = pts.iter().map(|q| v3(self.display.apply([q.x, q.y, q.z]))).collect();
            let near = solidcraft_viewport::nearest_drawn_point(&self.cam, f64::from(rect.width()), f64::from(rect.height()), pointer, [((), &pts[..])]).filter(|n| n.gap <= REACH)?;
            let b = self.cam.back();
            Some(((near.gap * 2.0) as i64, near.point.x * b.x + near.point.y * b.y + near.point.z * b.z, k, (near.segment as f64 + near.t) / (pts.len() - 1) as f64 * upto, near.point))
        }).collect();
        found.sort_by(|a, b| a.0.cmp(&b.0).then(b.1.total_cmp(&a.1)));
        let back = self.display.inverse();
        // Un corpo semitrasparente non nasconde.
        let solid = |hit: Option<Picked>| match hit { None => false, Some(Picked::Stock) => !v.stock_transparent, Some(Picked::Tool) => !v.tool_transparent, Some(Picked::Fixture | Picked::Model) => !v.fixture_transparent };
        // shortcut: si prova la vista delle 32 linee migliori; con più linee nascoste davanti il clic non trova nulla.
        found.iter().take(32).find(|f| v.section || {
            let to_eye = if self.cam.fov > 0.0 { self.cam.eye() - f.4 } else { self.cam.back() };
            let l = len3(to_eye).max(1e-9);
            let (o, d) = (back.apply([f.4.x, f.4.y, f.4.z]), back.dir([to_eye.x / l, to_eye.y / l, to_eye.z / l]));
            // Le passate dopo la superficie pronta le toglie la scheda grafica: per la CPU quelle linee sono ancora nel pieno.
            // shortcut: per loro il grezzo non copre affatto, nemmeno da dietro; sottrarre qui le passate se dà fastidio.
            let m = &s.program.moves[f.2];
            let time = m.t0 + (m.t1 - m.t0) * f.3;
            let fresh = self.gpu_stock && time <= s.view_time() && s.sim.as_ref().is_some_and(|sim| time > sim.shown_time());
            // Mezzo millimetro di margine: il percorso passa sul fondo appena lavorato.
            !solid(self.first_hit(s, &ViewSettings { show_stock: v.show_stock && !fresh, ..*v }, pal, [0, 1, 2].map(|i| o[i] + d[i] * 0.5), d, false).map(|h| h.0))
        }).map(|f| (f.2, f.3))
    }

    /// La vista nel rettangolo `rect`: sfondo, scena, interazione con il mouse. Restituisce il punto del doppio clic.
    pub fn show(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect, active_wcs: &str, show_wcs: bool) -> Option<Pos2> {
        radial_background(ui.painter(), rect, pal.vp_top, pal.vp_bottom);
        let now = ui.input(|i| i.time);
        if self.repaint.is_none() { self.repaint = Some(ui.ctx().clone()); }
        if let Some(anim) = &self.anim {
            let (cam, done) = anim.sample(now);
            self.cam = cam;
            if done {
                self.anim = None;
            }
            ui.ctx().request_repaint();
        }
        // Alla fermata un altro fotogramma: percorso aggiornato e ombre piene.
        if self.moving { ui.ctx().request_repaint(); }
        let r = ui.interact(rect, ui.scope_id().with("viewport"), Sense::click_and_drag());
        let aspect = f64::from(rect.width()) / f64::from(rect.height().max(1.0));
        // Il primo adattamento non conosceva ancora le proporzioni della vista.
        if std::mem::take(&mut self.fresh) { self.cam.distance *= self.aspect.min(1.0) / aspect.clamp(0.1, 1.0); }
        self.aspect = aspect.max(0.1);
        let moved = orbit_input(&mut self.cam, ui, &r, rect);
        if moved {
            self.anim = None;
            self.touched = true;
        }
        if self.gpu {
            let ppp = ui.ctx().pixels_per_point();
            let size = [rect.width() * ppp, rect.height() * ppp];
            let mut f = frame(&self.cam, size, self.main.0, self.main.1.clone(), self.bounds.diagonal().max(self.machine_radius));
            f.motions = self.motions.clone();
            (f.hl_key, f.hl_slot) = self.hit.clone();
            // La scena è nel sistema del pezzo: proiezione, luce e occhio passano per `display`.
            f.view_proj = self.view_proj(f64::from(size[0]) / f64::from(size[1].max(1.0)), self.bounds.diagonal().max(self.machine_radius).max(1.0)).to_f32();
            let back = self.display.inverse();
            let (b, e) = (back.dir(f.back.map(f64::from)), back.apply([0, 1, 2].map(|i| f64::from(f.eye[i]))));
            f.back = b.map(|x| x as f32);
            f.eye = [e[0] as f32, e[1] as f32, e[2] as f32, f.eye[3]];
            let compare = self.done_for.is_some_and(|k| k.1.color_mode == ColorMode::Compare);
            // La luce viene dall'alto della stanza, non del pezzo che gira con la tavola.
            let up = back.dir([0.0, 0.0, 1.0]);
            // Nel confronto niente riflessi e ombre leggere (bit 3): il colore è una misura, e più chiaro o più scuro sembrerebbe quello di un'altra fascia.
            f.sky = [up[0] as f32, up[1] as f32, up[2] as f32, f.sky[3] + if compare { 8.0 } else { 0.0 }];
            // In movimento bastano meno campioni: il fotogramma fermo si ridisegna con tutti.
            if self.moving || moved || self.anim.is_some() { f.ao_samples = solidcraft_viewport_gpu::view::AO_SAMPLES_MOVING; }
            if let Some((y, n)) = self.cut() {
                // Un centesimo oltre il piano, così il percorso del tornio (su Y = 0) resta.
                f.clip = solidcraft_viewport_gpu::view::clip_planes(&[(Vec3::new(0.0, n, 0.0), n * y + 0.01)]);
            }

            // Il percorso sopra gli spigoli del grezzo, che stanno con la coda. Quando il grezzo lo disegna la CPU sta anche lui
            // con la coda, e il livello degli schizzi non lo ombreggia. Cambia solo con impostazioni o versione, quando le
            // due scene si ricaricano: il renderer prende ogni scena una volta sola.
            // shortcut: con il grezzo della CPU gli spigoli passano sopra la parte ferma del percorso (sulla piastra in sezione
            // qualche centinaio di pixel, dove si sovrappongono); se si nota, un livello del renderer solo per loro.
            // Il confronto passa da solo fra GPU e CPU senza ricaricarle: lì l'ordine è sempre quello della CPU.
            let (under, over) = if self.gpu_stock && !compare { (&self.done, &self.fixed) } else { (&self.fixed, &self.done) };
            (f.sketch_key, f.sketch_slot) = under.clone();
            (f.pv_key, f.pv_slot) = over.clone();
            f.pv_hide = false;
            f.moving = Some(MovingLayer { key: self.tool.0, slot: self.tool.1.clone(), transform: self.tool_transform });
            // Vista 0: le anteprime degli utensili sono altre viste e il renderer tiene un'immagine per ciascuna. Il grezzo
            // della GPU va dato al renderer prima che prepari la vista.
            ui.painter().add(egui_wgpu::Callback::new_paint_callback(rect, crate::stock_gpu::SetPass(0, self.custom.clone())));
            ui.painter().add(egui_wgpu::Callback::new_paint_callback(rect, solidcraft_viewport_egui::TileCallback(0, f)));
        }
        if show_wcs {
            self.wcs_labels(ui.painter(), pal, rect, active_wcs);
        }
        self.hover = r.hover_pos();
        let double = r.double_clicked();
        if moved || r.clicked() { self.clicked = None; }
        self.released = r.clicked() && !double;
        double.then(|| r.interact_pointer_pos()).flatten()
    }

    /// Etichette a pillola delle origini (`labelSprite`), in basso a destra dell'origine.
    fn wcs_labels(&self, p: &egui::Painter, pal: &Pal, rect: Rect, active: &str) {
        for (label, o) in &self.wcs {
            let Some(at) = self.on_screen(rect, [o[0] + self.wcs_size * 0.18, o[1] - self.wcs_size * 0.18, o[2]]) else { continue };
            let on = label == active;
            let (bg, fg) = if on { (Color32::from_rgb(0x2a, 0x9f, 0xd8), Color32::WHITE) } else if pal.dark { (Color32::from_rgb(0x3a, 0x3a, 0x3d), Color32::from_rgb(0xf5, 0xf5, 0xf7)) } else { (Color32::WHITE, Color32::from_rgb(0x1d, 0x1d, 0x1f)) };
            let galley = p.layout_no_wrap(label.clone(), font(12.0, 600), fg);
            let pill = Rect::from_min_size(at, vec2(galley.size().x + 16.0, 22.0));
            if !rect.contains_rect(pill) {
                continue;
            }
            p.rect(pill, 11.0, bg, Stroke::new(1.0, Color32::from_black_alpha(31)), egui::StrokeKind::Inside);
            p.galley(pill.center() - galley.size() / 2.0, galley, fg);
        }
    }
}

/// Come OrbitControls nella prima versione: sinistro ruota (il modello segue il cursore), centrale
/// avvicina, destro sposta, rotella e pizzico ingrandiscono. Restituisce `true` se la telecamera è cambiata.
pub(crate) fn orbit_input(cam: &mut Camera, ui: &Ui, r: &egui::Response, rect: Rect) -> bool {
    let d = r.drag_delta();
    let mut moved = d != egui::Vec2::ZERO;
    if moved {
        if r.dragged_by(egui::PointerButton::Primary) {
            cam.orbit(f64::from(d.x), f64::from(d.y));
        } else if r.dragged_by(egui::PointerButton::Middle) {
            cam.zoom_at((f64::from(d.y) * 0.01).exp(), None);
        } else if r.dragged_by(egui::PointerButton::Secondary) {
            cam.pan(f64::from(d.x), f64::from(d.y), f64::from(rect.height()));
        } else {
            moved = false;
        }
    }
    if r.hovered() {
        // Rotella o pizzico del trackpad, verso il punto sotto il cursore.
        // shortcut: l'origine del raggio è un punto fermo solo in ortografica (l'unica in uso); in prospettiva è l'occhio.
        let (scroll, pinch) = ui.input(|i| (f64::from(i.smooth_scroll_delta.y), f64::from(i.zoom_delta())));
        if scroll != 0.0 || pinch != 1.0 {
            let at = r.hover_pos().map(|q| q - rect.min);
            let anchor = at.map(|q| cam.ray(f64::from(q.x), f64::from(q.y), f64::from(rect.width()), f64::from(rect.height())).0);
            cam.zoom_at((-scroll * 0.002).exp() / pinch, anchor);
            moved = true;
        }
    }
    moved
}

/// Anteprima 3D di un utensile (`createToolPreview`): tagliente, gambo e portautensile, da orbitare.
pub struct ToolPreview { cam: Camera, home: Camera, slot: Slot, key: Option<String>, bounds: Bounds, view: u64 }

/// Vista iniziale di `toolPreview`: ortografica, quasi frontale (occhio in (0,9; 0,5; 2,6)·L con Y in alto, guarda
/// (0; 0,45; 0)·L), mezza altezza 0,6·L. Qui Z è in alto e il fronte guarda +Y: la stessa direzione è (0,9; −2,6; 0,05).
/// `turning`: utensile da tornio, col portautensile lungo X (vedi `ToolPreview::show`); `aspect` è larghezza/altezza
/// della vista, perché lo stelo orizzontale entri anche in una vista alta e stretta.
fn preview_camera(total: f64, turning: bool, aspect: f64) -> Camera {
    let (x, y, z) = (0.9, -2.6, 0.05);
    let pitch = (z / f64::hypot(f64::hypot(x, y), z)).asin();
    // back() = (−sin yaw·cos p, −cos yaw·cos p, sin p); mezza altezza ortografica = 0,4·distanza.
    let target = if turning { Vec3::new(0.45 * total, 0.0, -0.1 * total) } else { Vec3::new(0.0, 0.0, 0.45 * total) };
    let half = if turning { 0.6_f64.max(0.7 / aspect.max(0.1)) } else { 0.6 };
    Camera { target, yaw: (-x).atan2(-y), pitch, distance: half * total / 0.4, ..Default::default() }
}

/// L'utensile come si guarda da solo, con la sua vista per un riquadro largo `aspect` volte l'altezza. Quelli che girano
/// stanno in piedi, con la punta in basso; quelli da tornio sono visti sul petto dell'inserto, i bareni coricati.
/// `icon`: solo la testa, coricata e senza portautensile, per le liste, con il gambo che esce dal riquadro; le spianatrici
/// si vedono un po' di fronte, con la corona di inserti.
pub(crate) fn tool_view(t: &Tool, pal: &Pal, aspect: f64, icon: bool) -> (Scene, Camera) {
    let mut t = crate::tool_mesh::sane(t);
    let r = t.diameter / 2.0;
    let icon_half = r.max(tm_nc::tools::shank_radius(&t)) * 1.06;
    if icon { t.stickout = t.stickout.max(2.4 * icon_half * aspect); }
    let t = &t;
    let mut scene = tool_scene(t, &ViewSettings { show_holder: !icon || t.insert.is_some(), ..Default::default() }, pal, false, true);
    let (turning, boring) = (t.insert.is_some(), is_bar(t));
    // Assi del disegno → assi della vista (ortogonale, X a destra e Z in alto).
    let turn: Option<fn(Vec3) -> Vec3> = if boring { Some(|p| Vec3::new(p.z, -p.y, p.x)) } else if turning { Some(|p| Vec3::new(p.x, -p.y, -p.z)) } else if icon { Some(|p| Vec3::new(p.z, p.y, -p.x)) } else { None };
    if let Some(f) = turn {
        for m in &mut scene.meshes {
            let mesh = Arc::make_mut(&mut m.mesh);
            for p in mesh.positions.iter_mut().chain(mesh.normals.iter_mut()) { *p = f(*p); }
        }
        for l in &mut scene.lines { for p in &mut l.points { *p = f(*p); } }
    }
    let mut cam = preview_camera(100.0, turning, aspect);
    let (target, half) = if turning {
        // La testa con un tratto di stelo o di barra, che esce dal riquadro.
        let b = t.shank_diameter.clamp(6.0, 50.0);
        let (lo, hi) = if boring { (-b - bar_reach(t, b), 0.0) } else if t.kind == "threading" { (-b, 1.5) } else if t.kind == "grooving" { (-b, 0.0) } else { (-b - 5.0, 0.0) };
        if icon {
            // L'inserto distingue un utensile dall'altro: riempie l'icona, il resto dello stelo ne esce.
            let mut head = Bounds::default();
            for p in &scene.meshes[0].mesh.positions { head.add(*p); }
            let half = (0.8 * (head.max.z - head.min.z)).max(0.3 * (head.max.x - head.min.x));
            (Vec3::new(head.min.x + half * aspect * 0.94, 0.0, head.center().z), half)
        } else {
            let half = (0.5 * (hi - lo) + 0.42 * b).max(1.5 * b / aspect);
            (Vec3::new(half * aspect * 0.94 - 0.35 * b, 0.0, (lo + hi) / 2.0), half)
        }
    } else if icon {
        let turn = if t.kind == "face-mill" { ICON_YAW } else { 0.0 };
        // Di sbieco il disco sporge a sinistra del suo centro.
        let x = icon_half * aspect * 0.97 - r * turn.sin();
        (Vec3::new(x * turn.cos(), -x * turn.sin(), 0.0), icon_half)
    } else {
        let segments = &holder_by_id(Some(&t.holder_id)).segments;
        let (stick, full) = (t.stickout, segments.iter().map(|s| s.h).sum::<f64>());
        let wide = segments.iter().map(|s| s.d1.max(s.d2) / 2.0).fold(r.max(tm_nc::tools::shank_radius(t)), f64::max);
        // Riquadro largo: l'utensile e il naso del portautensile, che esce in alto. Alto: tutto, fino al cono.
        let (top, side) = if aspect > 0.8 { (stick + full.min((0.35 * stick).clamp(8.0, 40.0)), r) } else { (stick + full + if full > 0.0 { 30.0 } else { 0.0 }, wide) };
        let half = (0.6 * top).max(1.6 * side / aspect);
        // Sotto la punta resta il posto della quota del diametro; un utensile corto senza portautensile sta in mezzo.
        let whole = stick + if full > 0.0 { full + 94.0 } else { 0.0 };
        (Vec3::new(0.0, 0.0, if whole < 1.6 * half { whole / 2.0 } else { if aspect > 0.8 { 0.66 * half } else { 0.8 * half } }), half)
    };
    (cam.target, cam.distance) = (target, half / 0.4);
    if icon || turning { cam.yaw = if icon && t.kind == "face-mill" { ICON_YAW } else { 0.0 }; cam.pitch = if icon { 0.0 } else { 0.08 }; }
    (scene, cam)
}

/// Quanto le spianatrici sono girate verso chi guarda nelle icone.
const ICON_YAW: f64 = 0.61;

impl ToolPreview {
    /// `view`: numero della vista per il renderer, diverso per ogni anteprima visibile insieme alle altre.
    pub fn new(view: u64) -> ToolPreview { ToolPreview { cam: Camera::default(), home: Camera::default(), slot: slot(), key: None, bounds: Bounds::default(), view } }

    /// `.lib-preview`: sfondo del viewport con angoli arrotondati, l'utensile e le sue quote principali.
    pub fn show(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect, tool: Option<&Tool>, gpu: bool) {
        radial_background(ui.painter(), rect, pal.vp_top, pal.vp_bottom);
        let key = tool.map(|t| format!("{}{}", serde_json::to_string(t).unwrap_or_default(), pal.dark));
        if key != self.key {
            self.key = key;
            if let Some(t) = tool {
                let (scene, cam) = tool_view(t, pal, f64::from(rect.aspect_ratio()), false);
                self.bounds = Bounds::default();
                for p in scene.meshes.iter().flat_map(|m| &m.mesh.positions) { self.bounds.add(*p); }
                load(&mut self.slot, &scene);
                (self.cam, self.home) = (cam, cam);
            }
        }
        let r = ui.interact(rect, ui.scope_id().with(("tool-preview", self.view)), Sense::click_and_drag());
        orbit_input(&mut self.cam, ui, &r, rect);
        if r.double_clicked() { self.cam = self.home; }
        if gpu && let Some(t) = tool {
            let ppp = ui.ctx().pixels_per_point();
            let f = frame(&self.cam, [rect.width() * ppp, rect.height() * ppp], self.slot.0, self.slot.1.clone(), self.bounds.diagonal());
            ui.painter().add(egui_wgpu::Callback::new_paint_callback(rect, solidcraft_viewport_egui::TileCallback(self.view, f)));
            self.dimensions(&ui.painter().with_clip_rect(rect.shrink(4.0)), pal, rect, t);
        }
        // Angoli arrotondati: un bordo esterno nel colore del fondo copre gli spigoli del rettangolo.
        ui.painter().rect_stroke(rect, 10.0, Stroke::new(5.0, pal.bg_side), egui::StrokeKind::Outside);
        ui.painter().rect_stroke(rect, 10.0, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Inside);
    }

    /// Le quote come in un disegno tecnico, finché la vista è quella di partenza: girando l'utensile non sarebbero più vere
    /// (attorno al suo asse sì, per quelli che girano).
    fn dimensions(&self, p: &egui::Painter, pal: &Pal, rect: Rect, t: &Tool) {
        let turning = t.insert.is_some();
        if (self.cam.pitch - self.home.pitch).abs() > 0.02 || turning && (self.cam.yaw - self.home.yaw).abs() > 0.02 { return; }
        let vp = self.cam.view_proj(f64::from(rect.aspect_ratio()), self.bounds.diagonal().max(1.0));
        let back = self.cam.back();
        let right = cross3(Vec3::new(0.0, 0.0, 1.0), back);
        let right = right * (1.0 / len3(right).max(1e-9));
        // Punto del piano della vista: `x` a destra dell'asse, `z` in alto.
        let at = |x: f64, z: f64| { let c = vp.apply(right * x + Vec3::new(0.0, 0.0, z)); pos2(rect.left() + ((c[0] / c[3] + 1.0) / 2.0) as f32 * rect.width(), rect.top() + ((1.0 - c[1] / c[3]) / 2.0) as f32 * rect.height()) };
        let ink = pal.text2;
        let thin = Stroke::new(1.0, ink.gamma_multiply(0.75));
        let ext = Stroke::new(0.75, ink.gamma_multiply(0.45));
        let mm = |v: f64| crate::format::n(v, 2);
        let halo = pal.vp_bottom.gamma_multiply(0.8);
        let label = |c: Pos2, align: egui::Align2, s: &str| {
            let g = p.layout_no_wrap(s.to_owned(), font(11.0, 500), pal.text);
            let r = align.anchor_size(c, g.size());
            p.rect_filled(r.expand2(vec2(2.0, 0.0)), 2.0, halo);
            p.galley(r.min, g, pal.text);
        };
        let arrow = |tip: Pos2, dir: egui::Vec2, ink: Color32| { let n = vec2(-dir.y, dir.x); p.add(egui::Shape::convex_polygon(vec![tip, tip - dir * 6.0 + n * 1.9, tip - dir * 6.0 - n * 1.9], ink, Stroke::NONE)); };
        // Quota verticale a `x` pixel, fra due altezze, con le linee di riferimento dai punti `a` e `b`.
        let vertical = |x: f32, a: Pos2, b: Pos2, s: &str, ink: Color32| {
            let thin = Stroke::new(1.0, ink.gamma_multiply(0.75));
            let (top, low) = (a.y.min(b.y), a.y.max(b.y));
            let past = if x > a.x { 3.0 } else { -3.0 };
            for q in [a, b] { p.line_segment([pos2(q.x + past, q.y), pos2(x + past, q.y)], ext); }
            if low - top > 26.0 {
                p.line_segment([pos2(x, top), pos2(x, low)], thin);
                arrow(pos2(x, top), vec2(0.0, -1.0), ink);
                arrow(pos2(x, low), vec2(0.0, 1.0), ink);
                label(pos2(x, (top + low) / 2.0), egui::Align2::CENTER_CENTER, s);
            } else {
                // Tratto corto: frecce da fuori e numero di lato.
                p.line_segment([pos2(x, top - 11.0), pos2(x, low + 11.0)], thin);
                arrow(pos2(x, top), vec2(0.0, 1.0), ink);
                arrow(pos2(x, low), vec2(0.0, -1.0), ink);
                label(pos2(x + past * 2.0, (top + low) / 2.0), if past > 0.0 { egui::Align2::LEFT_CENTER } else { egui::Align2::RIGHT_CENTER }, s);
            }
        };
        let leader = |tip: Pos2, to: Pos2, s: &str| {
            let d = (tip - to).normalized();
            p.line_segment([to, tip], thin);
            arrow(tip, d, ink);
            label(to, if to.x > tip.x { egui::Align2::LEFT_CENTER } else { egui::Align2::RIGHT_CENTER }, s);
        };
        if let Some(i) = &t.insert {
            if ![t.shank_diameter, i.width, i.nose_radius].iter().all(|x| x.is_finite()) { return; }
            let b = t.shank_diameter.clamp(6.0, 50.0);
            // Lo stelo esce dal riquadro: la sua quota ci sta sopra, in chiaro.
            let light = Color32::from_gray(225);
            let x = rect.right() - 26.0;
            let edge = |z: f64| pos2(x - 14.0, at(0.0, z).y);
            let (bar, out) = (is_bar(t), bar_reach(t, b));
            match t.kind.as_str() {
                _ if bar => vertical(x, edge(-out), edge(-out - b), &format!("Ø{}", mm(t.shank_diameter)), light),
                k => { let v = if k == "turning" { -5.0 } else if k == "grooving" { -0.15 } else { 0.0 }; vertical(x, edge(v), edge(v - b), &mm(t.shank_diameter), light) }
            }
            match t.kind.as_str() {
                "grooving" => { let tip = at(0.0, 0.0); vertical(tip.x - 16.0, tip, at(0.0, -i.width), &mm(i.width), ink); }
                "threading" => leader(at(0.0, 0.0), at(0.0, 0.0) + vec2(-10.0, -34.0), "60°"),
                _ => { let tip = at(0.3 * i.nose_radius, if t.kind == "boring" { -0.3 } else { -0.3 } * i.nose_radius); leader(tip, tip + vec2(if bar { -14.0 } else { -6.0 }, -26.0), &format!("r{}", mm(i.nose_radius))); }
            }
            return;
        }
        let r = t.diameter / 2.0;
        if ![r, t.cutting_length, t.stickout].iter().all(|x| x.is_finite() && *x > 0.0) { return; }
        let (o, tip_r) = (at(0.0, 0.0), at(r, 0.0));
        // Quota a cui la testa è larga quanto il diametro: da lì partono le linee di riferimento.
        let zc = match t.kind.as_str() { "ball-mill" | "lollipop" => r, "t-slot" => t.cutting_length / 2.0, "bull-nose" => t.corner_radius, "drill" | "chamfer-mill" => (r / (t.tip_angle.unwrap_or(118.0).to_radians() / 2.0).tan()).min(t.cutting_length), _ => 0.0 };
        // Diametro sotto la punta.
        let y = o.y + 20.0;
        let half = tip_r.x - o.x;
        for s in [-1.0f32, 1.0] { p.line_segment([pos2(o.x + s * half, at(0.0, zc).y + 3.0), pos2(o.x + s * half, y + 3.0)], ext); }
        let text = format!("Ø{}", mm(t.diameter));
        if half > 26.0 {
            p.line_segment([pos2(o.x - half, y), pos2(o.x + half, y)], thin);
            for s in [-1.0, 1.0] { arrow(pos2(o.x + s * half, y), vec2(s, 0.0), ink); }
            label(pos2(o.x, y), egui::Align2::CENTER_CENTER, &text);
        } else {
            p.line_segment([pos2(o.x - half - 12.0, y), pos2(o.x + half + 16.0, y)], thin);
            for s in [-1.0, 1.0] { arrow(pos2(o.x + s * half, y), vec2(-s, 0.0), ink); }
            label(pos2(o.x + half + 18.0, y), egui::Align2::LEFT_CENTER, &text);
        }
        let shank = tm_nc::tools::shank_radius(t);
        let wide = at(r.max(shank), 0.0).x - o.x;
        // Tagliente a destra, sporgenza a sinistra.
        vertical(o.x + wide + 24.0, pos2(o.x + half, o.y), pos2(o.x + half, at(0.0, t.cutting_length).y), &mm(t.cutting_length), ink);
        vertical(o.x - wide - 24.0, pos2(o.x - half, o.y), pos2(o.x - at(shank, 0.0).x + o.x, at(0.0, t.stickout).y), &mm(t.stickout), ink);
        if t.kind == "bull-nose" || t.kind == "t-slot" && t.corner_radius > 0.0 {
            let k = t.corner_radius * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
            let c = at(-(r - k), k);
            leader(c, c + vec2(-20.0, 16.0), &format!("R{}", mm(t.corner_radius)));
        }
        if let Some(a) = t.tip_angle.filter(|_| zc > 0.0) { let c = at(-r * 0.55, zc * 0.55); leader(c, pos2(o.x - half.max(14.0) - 16.0, o.y + 13.0), &format!("{}°", mm(a))); }
    }
}

const IDENTITY: [[f32; 4]; 4] = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];

/// `radial-gradient(120% 90% at 50% 18%, --vp-top 0%, --vp-bottom 100%)`, come maglia di egui.
fn radial_background(painter: &egui::Painter, rect: Rect, top: Color32, bottom: Color32) {
    const N: usize = 24;
    let centre = pos2(rect.center().x, rect.top() + rect.height() * 0.18);
    let (rx, ry) = (rect.width() * 1.2, rect.height() * 0.9);
    let mut mesh = EguiMesh::default();
    for j in 0..=N {
        for i in 0..=N {
            let p = pos2(rect.left() + rect.width() * i as f32 / N as f32, rect.top() + rect.height() * j as f32 / N as f32);
            let t = (((p.x - centre.x) / rx).powi(2) + ((p.y - centre.y) / ry).powi(2)).sqrt().min(1.0);
            mesh.colored_vertex(p, mix(bottom, top, t));
        }
    }
    let w = (N + 1) as u32;
    for j in 0..N as u32 {
        for i in 0..N as u32 {
            let a = j * w + i;
            mesh.add_triangle(a, a + 1, a + w + 1);
            mesh.add_triangle(a, a + w + 1, a + w);
        }
    }
    painter.add(mesh);
}

fn rgb(hex: u32) -> Rgb { Rgb((hex >> 16) as u8, (hex >> 8) as u8, hex as u8) }

/// Griffe del tornio: acciaio temprato, più scuro dell'autocentrante e delle griffe di base del modello.
const JAW_COLOR: u32 = 0x7f868e;
/// I corpi che si toccano.
const HIT_COLOR: u32 = 0xe5352b;
/// Staffaggio (chiaro, scuro): 0x8f9baa e 0x6b7685 della prima versione schiariti (×2,6 lineare) perché le luci di Solidcraft sono
/// più deboli di quelle metalliche di three.js; tarato a pixel sulle tre facce della morsa della piastra in vista iso.
const FIXTURE_COLOR: [u32; 2] = [0xdbedff, 0xa6b4c8];

/// Colori del grezzo di `BrepStock.ts` (base, lavorato) e mescolanza in spazio lineare come nello shader della prima versione.
const STOCK_BASE: [u32; 2] = [0xb9bec6, 0x8d929b];
const STOCK_CUT: [u32; 2] = [0xdde1e7, 0xc9ced6];
fn linear(hex: u32) -> [f32; 3] {
    let c = |x: u32| { let v = (x & 255) as f32 / 255.0; if v <= 0.04045 { v / 12.92 } else { ((v + 0.055) / 1.055).powf(2.4) } };
    [c(hex >> 16), c(hex >> 8), c(hex)]
}
fn srgb(l: [f32; 3], cut: [f32; 3], k: f32) -> Rgb {
    let c = |a: f32, b: f32| { let v = (a * (1.0 - k) + b * k).clamp(0.0, 1.0); ((if v <= 0.003_130_8 { v * 12.92 } else { 1.055 * v.powf(1.0 / 2.4) - 0.055 }) * 255.0).round() as u8 };
    Rgb(c(l[0], cut[0]), c(l[1], cut[1]), c(l[2], cut[2]))
}
/// Il segmento a-b tocca il riquadro lo-hi (metodo delle lastre).
fn segment_hits_box(a: [f32; 3], b: [f32; 3], lo: [f32; 3], hi: [f32; 3]) -> bool {
    let (mut t0, mut t1) = (0.0f32, 1.0f32);
    for i in 0..3 {
        let d = b[i] - a[i];
        if d.abs() < 1e-12 {
            if a[i] < lo[i] || a[i] > hi[i] { return false; }
            continue;
        }
        let (p, q) = ((lo[i] - a[i]) / d, (hi[i] - a[i]) / d);
        t0 = t0.max(p.min(q));
        t1 = t1.min(p.max(q));
        if t0 > t1 { return false; }
    }
    true
}

/// Rampa della profondità (`cadRamp`): blu, verde, giallo, rosso.
fn depth_ramp(t: f64) -> [f32; 3] {
    const C: [[f32; 3]; 4] = [[0.039, 0.518, 1.0], [0.188, 0.82, 0.345], [1.0, 0.839, 0.039], [1.0, 0.271, 0.227]];
    let t = t.clamp(0.0, 0.999) as f32 * 3.0;
    let (i, f) = (t as usize, t.fract());
    [0, 1, 2].map(|k| C[i][k] + (C[i + 1][k] - C[i][k]) * f)
}

/// Il confronto con il pezzo finito, se la vista lo chiede ed è di questa superficie: mai i colori di una vecchia.
fn compared<'a>(s: &'a Session, v: &ViewSettings, shown: Option<&Arc<crate::stock_engine::StockMesh>>) -> Option<&'a crate::compare::Outcome> {
    s.compare.as_ref().filter(|c| v.color_mode == ColorMode::Compare && shown.is_some_and(|m| Arc::ptr_eq(m, &c.surface)))?.outcome()?
}
/// Tolleranza del confronto, mm: quella scelta, ma non sotto la precisione della simulazione.
pub fn tolerance(v: &ViewSettings, o: &crate::compare::Outcome) -> f64 { (f64::from(v.tolerance) / 1000.0).max(o.least) }

/// Il grezzo della simulazione all'istante mostrato: facce del grezzo iniziale nel colore base, facce lavorate nel colore
/// del taglio, dell'utensile o della profondità secondo la vista (`continuous.style`).
// shortcut: colore per triangolo (la profondità in 48 fasce sul baricentro); per pixel serve uno shader (la rampa dei
// valori di Solidcraft ha 3 colori, `cadRamp` 4).
fn stock_meshes(s: &Session, v: &ViewSettings, pal: &Pal, scene: &mut Scene) {
    let out = &mut scene.meshes;
    let Some(sim) = s.sim.as_ref().filter(|_| v.show_stock) else { return };
    let (base, cut) = (STOCK_BASE[usize::from(pal.dark)], linear(STOCK_CUT[usize::from(pal.dark)]));
    let see_through = |mut m: SceneMesh| { if v.stock_transparent { m.opacity = 0.28; } m };
    let Some(shown) = sim.shown().1 else {
        // La prima superficie è in arrivo: intanto il riquadro intero.
        out.push(see_through(SceneMesh::solid(Arc::new(box_mesh(s.stock.min, s.stock.max)), rgb(base))));
        return;
    };
    // Spigoli sottili come quelli dello staffaggio, al posto del contorno a schermo (INK) di `StockSurfacePass`; opachi
    // come l'INK della prima versione, perché a 0,55 sui colori degli utensili non si vedono.
    let ink = rgb(if pal.dark { 0x23272d } else { 0x434a50 });
    // Le linee sono del checkpoint, la GPU sottrae subito le passate dopo: via quelle nel loro riquadro, finché il
    // checkpoint successivo non le rifà.
    // shortcut: riquadro della passata, non il volume spazzato; nasconde per poco anche linee vicine non tagliate.
    let gone: Vec<([f32; 3], [f32; 3])> = shown.checkpoint.as_ref().map_or(vec![], |&(cut0, _, _)| {
        let plan = &sim.plan;
        (cut0..sim.span_end(cut0, s.time))
            .take_while(|&k| sim.cut_start(k) < s.time)
            .filter(|&k| plan.cuts[k].cutting)
            .map(|k| crate::stock_gpu::cut_bounds(&plan.cuts[k], f64::INFINITY))
            .collect()
    });
    // Prima il riquadro comune: in riproduzione le passate sono fino a 96, e quasi tutte le linee ne stanno fuori.
    let all = gone.iter().fold(([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]), |b, g| (std::array::from_fn(|i| b.0[i].min(g.0[i])), std::array::from_fn(|i| b.1[i].max(g.1[i]))));
    let hidden = |e: &[[f32; 3]; 2]| segment_hits_box(e[0], e[1], all.0, all.1) && gone.iter().any(|&(lo, hi)| segment_hits_box(e[0], e[1], lo, hi));
    for [a, b] in shown.edges.iter().filter(|e| !hidden(e)) {
        scene.lines.push(line(vec![v3(a.map(f64::from)), v3(b.map(f64::from))], ink, if v.stock_transparent { 0.4 } else { 1.0 }, 1.0, false));
    }
    // Un checkpoint per la GPU lo disegna `StockGpu` (`View3d::stock_pass`), con le passate iniziate dopo; le sue linee
    // sono quelle del checkpoint.
    if shown.checkpoint.is_some() && !v.stock_transparent { return; }
    const BANDS: f64 = 48.0;
    const DEPTH: u32 = 1 << 20;
    let (top, bottom) = (s.stock.max[2], s.stock.min[2]);
    const COMPARE: u32 = 1 << 21;
    let compared = compared(s, v, Some(&shown));
    let limit = compared.map_or(0.0, |o| tolerance(v, o));
    let mut groups: std::collections::BTreeMap<u32, Mesh> = std::collections::BTreeMap::new();
    for (i, t) in compared.map_or(&shown.positions, |o| &o.positions).chunks_exact(3).enumerate() {
        let at = i;
        let p = [0, 1, 2].map(|c| t[c].map(f64::from));
        let key = if let Some(o) = compared { COMPARE.saturating_add_signed(o.band(i, limit)) } else { match (shown.tool[i], v.color_mode) {
            (0, _) => 0,
            (_, ColorMode::Material | ColorMode::Compare) => 1,
            (k, ColorMode::Tool) => 1 + k,
            (_, ColorMode::Depth) => DEPTH + (((top - (p[0][2] + p[1][2] + p[2][2]) / 3.0) / (top - bottom).max(1e-3)).clamp(0.0, 0.999) * BANDS) as u32,
        } };
        let (a, b) = ([0, 1, 2].map(|i| p[1][i] - p[0][i]), [0, 1, 2].map(|i| p[2][i] - p[0][i]));
        let n = [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-30);
        let mesh = groups.entry(key).or_default();
        let i = mesh.positions.len() as u32;
        for (k, q) in p.into_iter().enumerate() {
            mesh.positions.push(v3(q));
            // Il confronto divide i triangoli: lì le normali sono quelle delle facce.
            mesh.normals.push(if compared.is_some() { Vec3::new(n[0] / l, n[1] / l, n[2] / l) } else { v3(shown.normals[at * 3 + k].map(f64::from)) });
        }
        mesh.push_triangle([i, i + 1, i + 2], 0);
    }
    // Sezione: la faccia tagliata prende il colore del corpo, e nel confronto sembrerebbe materiale in più o mancante. Le
    // facce colorate non la riempiono; lo fa il grezzo intero nel colore base.
    let filled = compared.is_some() && v.section && !v.stock_transparent;
    if filled {
        scene.clip = vec![(Vec3::Y, 0.0)];
        let mut mesh = Mesh { positions: shown.positions.iter().map(|p| v3(p.map(f64::from))).collect(), ..Default::default() };
        for i in (0..mesh.positions.len() as u32).step_by(3) { mesh.push_triangle([i, i + 1, i + 2], 0); }
        out.push(SceneMesh { opacity: 0.5, ..SceneMesh::solid(Arc::new(mesh), rgb(base)) });
    }
    for (key, mesh) in groups {
        let color = match key {
            0 => rgb(base),
            1 => srgb(cut, cut, 0.0),
            k if k < DEPTH => { let c = crate::theme::tool_color(k as usize - 2); srgb(linear(u32::from_be_bytes([0, c.r(), c.g(), c.b()])), cut, 0.22) }
            k if k >= COMPARE - 3 => rgb(crate::compare::color(k as i32 - COMPARE as i32, compared.is_some_and(|o| o.closed))),
            k => srgb(depth_ramp((f64::from(k - DEPTH) + 0.5) / BANDS), cut, 0.15),
        };
        let mesh = SceneMesh { closed: !filled, ..SceneMesh::solid(Arc::new(mesh), color) };
        // Nel confronto è trasparente solo ciò che va bene: attraverso il vetro le fasce sembrano tutte uguali.
        out.push(if key >= COMPARE - 3 && key != COMPARE { mesh } else { see_through(mesh) });
    }
}
fn v3(p: [f64; 3]) -> Vec3 { Vec3::new(p[0], p[1], p[2]) }
fn line(points: Vec<Vec3>, color: Rgb, alpha: f32, width: f64, on_top: bool) -> SceneLine { SceneLine { points, color, alpha, width, on_top, motion_slot: 0 } }

/// La passata tocca il grezzo `stock` con il tagliente (`touches(c, true)` di OcctSimulation).
fn touches(c: &tm_nc::engine_cuts::EngineCut, stock: &tm_nc::gcode::Bounds) -> bool {
    if c.axis.is_some() { return true; }
    let (lo, hi) = ([0, 1, 2].map(|i| c.from[i].min(c.to[i])), [0, 1, 2].map(|i| c.from[i].max(c.to[i])));
    let (r, e) = (c.radius, 1e-7);
    lo[0] - r < stock.max[0] - e && hi[0] + r > stock.min[0] + e && lo[1] - r < stock.max[1] - e && hi[1] + r > stock.min[1] + e
        && lo[2] < stock.max[2] - e && hi[2] + c.cutting_length > stock.min[2] + e
}

/// Grezzo + modelli visibili (ombra e griglia), come `sceneBox`.
fn scene_box(s: &Session) -> Bounds {
    let mut b = Bounds::default();
    b.add(v3(s.stock.min));
    b.add(v3(s.stock.max));
    for m in s.setup.models.iter().filter(|m| m.visible && m.role != ModelRole::Stock && !s.idle(m)) {
        let map = point_mapper(m.transform);
        for c in m.mesh.positions.chunks_exact(3) { b.add(v3(map([f64::from(c[0]), f64::from(c[1]), f64::from(c[2])]))); }
    }
    b
}
/// Riquadro da inquadrare: grezzo, percorso, modelli (`bounds()` del viewer).
fn scene_bounds(s: &Session) -> Bounds {
    let mut b = scene_box(s);
    let pb = &s.program.stats.bounds;
    if pb.min[0] < f64::INFINITY {
        b.add(v3(pb.min));
        b.add(v3(pb.max));
    }
    b
}
fn wcs_size(s: &Session) -> f64 { (s.stock.max[0] - s.stock.min[0]).hypot(s.stock.max[1] - s.stock.min[1]).mul_add(0.07, 0.0).clamp(8.0, 40.0) }

/// Le facce di un modello del setup, se si vede; `hl`: quello in posizionamento, sempre visibile e in azzurro.
fn model_faces(model: &tm_nc::models::Model, hl: bool, v: &ViewSettings, pal: &Pal) -> Option<SceneMesh> {
    let fixture = model.role == ModelRole::Fixture;
    if !hl && if fixture { !v.show_fixture } else { !v.show_part } { return None; }
    let transparent = hl || if fixture { v.fixture_transparent } else { v.part_transparent };
    let color = if hl { 0x2a9fd8 } else if fixture { FIXTURE_COLOR[usize::from(pal.dark)] } else if transparent { 0x34c759 } else { 0x5fbf7a };
    let mut m = SceneMesh::solid(Arc::new(model_mesh(model)), rgb(color));
    if transparent { m.opacity = if hl { 0.45 } else if fixture { 0.3 } else { 0.22 }; }
    Some(m)
}
/// Un modello del setup con i suoi spigoli.
fn model_scene(scene: &mut Scene, model: &tm_nc::models::Model, hl: bool, v: &ViewSettings, pal: &Pal) {
    let Some(faces) = model_faces(model, hl, v, pal) else { return };
    let (fixture, transparent) = (model.role == ModelRole::Fixture, faces.glass());
    scene.meshes.push(faces);
    // Spigoli vivi del modello (`edgesOf`), sotto i 400 000 triangoli come nella prima versione.
    // shortcut: mesh e spigoli ricalcolati a ogni ricostruzione della scena principale, metterli in cache per modello se gli STEP grandi rallentano.
    let tris = model.mesh.indices.as_ref().map_or(model.mesh.positions.len() / 3, Vec::len) / 3;
    if tris < 400_000 {
        let edge = if fixture { if pal.dark { 0x2b3139 } else { 0x4f5966 } } else { 0x1f8f3c };
        let map = point_mapper(model.transform);
        let p = &model.mesh.positions;
        for [a, b] in feature_edges(triangles_of(&model.mesh).into_iter().map(|t| t.map(|i| [p[i * 3], p[i * 3 + 1], p[i * 3 + 2]])), false, |_| (0, false)) {
            scene.lines.push(line(vec![v3(map(a.map(f64::from))), v3(map(b.map(f64::from)))], rgb(edge), if transparent { 0.23 } else { 0.55 }, 1.0, false));
        }
    }
}
/// Le griffe disegnate dall'app nel livello mobile, sul posto che gira con il mandrino.
fn jaw_scene(out: &mut Scene, s: &Session, v: &ViewSettings, pal: &Pal) {
    let mut scene = Scene::default();
    for model in &s.jaws { model_scene(&mut scene, model, false, v, pal); }
    out.meshes.extend(scene.meshes.into_iter().map(|m| SceneMesh { motion_slot: JAWS_SLOT, color: rgb(JAW_COLOR), ..m }));
    out.lines.extend(scene.lines.into_iter().map(|l| SceneLine { motion_slot: JAWS_SLOT, ..l }));
}

/// La scena principale: grezzo, staffaggi e pezzo finito, percorso da eseguire, terne delle origini, griglia.
fn main_scene(s: &Session, v: &ViewSettings, pal: &Pal, op: usize, machine: Option<(&MachineMeshes, &Session)>) -> Scene {
    let mut scene = Scene { transparent: true, radius: scene_bounds(s).diagonal().max(100.0), ..Default::default() };
    if let Some((m, _)) = machine { scene.radius = scene.radius.max(m.radius); }
    if v.stock_transparent { stock_meshes(s, v, pal, &mut scene); }
    // Il modello in posizionamento prende il posto del suo nel setup (o si aggiunge se nuovo) ed è sempre visibile, in azzurro.
    let preview = s.preview.as_ref();
    // Le griffe importate si vedono nelle loro copie (`Session::jaws`), tranne quella in posizionamento.
    let models = s.setup.models.iter().map(|m| preview.filter(|p| p.id == m.id).unwrap_or(m))
        // Con la macchina in vista le griffe girano con il mandrino, nel livello mobile.
        .chain(preview.filter(|p| !s.setup.models.iter().any(|m| m.id == p.id))).chain(s.jaws.iter().filter(|_| machine.is_none()));
    for model in models {
        let hl = preview.is_some_and(|p| p.id == model.id);
        if !hl && (!model.visible || s.idle(model) || model.role == ModelRole::Stock || model.role == ModelRole::Jaw) { continue; }
        model_scene(&mut scene, model, hl, v, pal);
    }
    let p = &s.program;
    if v.show_path && v.path_mode != PathMode::Done {
        let range = if v.path_mode == PathMode::Operation { p.operations[op].start_move..p.operations[op].end_move } else { 0..p.moves.len() };
        path_lines(&mut scene.lines, s, range, None, if pal.dark { 0.22 } else { 0.2 }, v.show_rapids);
    }
    if v.show_wcs {
        let size = wcs_size(s);
        let off = s.offsets();
        for label in s.wcs_labels() {
            let o = off.get(&label).copied().unwrap_or([0.0; 3]);
            for (k, color) in [0xff453a, 0x30d158, 0x0a84ff].into_iter().enumerate() {
                let mut end = o;
                end[k] += size;
                scene.lines.push(line(vec![v3(o), v3(end)], rgb(color), 1.0, 2.0, true));
            }
        }
    }
    if v.show_grid {
        let b = scene_box(s);
        let size = ((b.max.x - b.min.x).max(b.max.y - b.min.y) * 2.0 / 10.0).ceil() * 10.0;
        let (cx, cy, z) = ((b.min.x + b.max.x) / 2.0, (b.min.y + b.max.y) / 2.0, b.min.z - 0.05);
        let n = (size / 10.0) as i64;
        for i in 0..=n {
            let t = -size / 2.0 + i as f64 * 10.0;
            let color = if i * 2 == n { if pal.dark { 0x4a4d55 } else { 0xc4c7cd } } else if pal.dark { 0x34363c } else { 0xe0e2e6 };
            for points in [vec![Vec3::new(cx + t, cy - size / 2.0, z), Vec3::new(cx + t, cy + size / 2.0, z)], vec![Vec3::new(cx - size / 2.0, cy + t, z), Vec3::new(cx + size / 2.0, cy + t, z)]] {
                scene.grid.push(line(points, rgb(color), 0.8, 1.0, false));
            }
        }
    }
    scene
}

/// Fine della parte ferma del percorso eseguito da `first` a `index` (escluso), se ora è `end`: si sposta quando la coda
/// supera mille movimenti e il 10% della parte ferma, o tornando indietro, e allora si lascia un margine. Sempre dopo un
/// taglio, perché il tratteggio dei rapidi non riparta.
fn fixed_end(p: &tm_nc::gcode::Program, first: usize, end: usize, index: usize) -> usize {
    if index >= end && index - end <= ((end - first) / 10).max(1000) { return end; }
    let to = if index < end { first + index.saturating_sub(first) * 9 / 10 } else { index };
    (first..to).rev().find(|&k| !matches!(p.moves[k].kind, 0 | 3)).map_or(first, |k| k + 1)
}

/// Coda del percorso eseguito (movimenti `range`, l'ultimo fino a `fraction`) e corse della macchina.
fn done_scene(s: &Session, v: &ViewSettings, pal: &Pal, range: std::ops::Range<usize>, fraction: f64, op: usize, bounds: &Bounds) -> Scene {
    let mut scene = Scene { transparent: true, radius: bounds.diagonal().max(100.0), ..Default::default() };
    if !v.stock_transparent { stock_meshes(s, v, pal, &mut scene); }
    let p = &s.program;
    if v.show_path { path_lines(&mut scene.lines, s, range, Some(fraction), 1.0, v.show_rapids); }
    if v.show_envelope {
        // Corse della macchina nel sistema G54, con la lunghezza dell'utensile dell'operazione (`updateEnvelope`).
        let (m, g) = (&s.machine, s.setup.g54);
        let gl = tm_nc::setup::tool_gauge(m, s.defs.get(p.operations[op].tool));
        if let (Some(x), Some(y), Some(z)) = (axis(m, "X"), axis(m, "Y"), axis(m, "Z")) {
            let lo = [x.min - g[0], y.min - g[1], z.min - g[2] - gl];
            let hi = [x.max - g[0], y.max - g[1], z.max - g[2] - gl];
            for (a, b) in box_edges(lo, hi) { dashed(&mut scene.lines, &[a, b], 8.0, 6.0, rgb(0xff9500), 0.8); }
        }
    }
    scene
}

/// I punti del movimento `k` fino alla frazione `upto`, equidistanti nel tempo, e se è un rapido; None se non si disegna.
fn move_points(s: &Session, k: usize, upto: f64) -> Option<(Vec<Vec3>, bool)> {
    let (p, m) = (&s.program, &s.program.moves[k]);
    let kin: Option<&KinematicConfig> = s.kin.joint.then_some(&s.kin.cfg);
    let turns = kin.is_some_and(|c| !is_tcp(c.mode, m));
    if m.kind == 3 && !(turns && m.rotary) { return None; }
    let r0 = if k > 0 { p.moves[k - 1].rot } else { [0.0; 3] };
    let steps = if turns { (rot_sweep(r0, m.rot) / 3.0).ceil().clamp(1.0, 240.0) as usize } else { 1 };
    let point = |f: f64| {
        let q = [m.x0 + (m.x1 - m.x0) * f, m.y0 + (m.y1 - m.y0) * f, m.z0 + (m.z1 - m.z0) * f];
        v3(match kin { Some(c) => move_tip(c, m, q, lerp_rot(r0, m.rot, f)), None => q })
    };
    Some(((0..=steps).map(|i| point(i as f64 / steps as f64 * upto)).collect(), m.kind == 0 || (m.kind == 3 && m.code == 0.0)))
}

/// Spezzate del percorso per i movimenti `range`: tagli nel colore dell'utensile, rapidi tratteggiati in rosso.
/// Con la cinematica a giunti il percorso è quello visto dal pezzo (archi attorno ai centri e al perno).
/// `last`: frazione percorsa dell'ultimo movimento.
fn path_lines(out: &mut Vec<SceneLine>, s: &Session, range: std::ops::Range<usize>, last: Option<f64>, alpha: f32, rapids: bool) {
    let p = &s.program;
    // Di un programma fermato per troppi movimenti si disegna l'inizio: tutto prenderebbe 10 GB.
    let end = range.end.min(p.moves.len()).min(if s.cut_short() { 200_000 } else { usize::MAX });
    let mut cut: Vec<Vec3> = vec![];
    let mut cut_tool = usize::MAX;
    let mut dash = 0.0;
    let before = out.len();
    let flush = |out: &mut Vec<SceneLine>, pts: &mut Vec<Vec3>, tool: usize| {
        if pts.len() > 1 { out.push(line(std::mem::take(pts), rgb(u32::from_str_radix(p.tools[tool].color.trim_start_matches('#'), 16).unwrap_or(0x0a84ff)), alpha, 1.5, false)); }
        pts.clear();
    };
    for k in range.start..end {
        let m = &p.moves[k];
        let Some((pts, rapid)) = move_points(s, k, if k + 1 == end { last.unwrap_or(1.0) } else { 1.0 }) else { continue };
        if rapid {
            flush(out, &mut cut, cut_tool);
            if rapids { dash = dashed_from(out, &pts, 1.2, 1.2, rgb(0xff453a), alpha, dash, p.stats.rapid_length); }
            continue;
        }
        dash = 0.0;
        let tool = m.tool as usize;
        if tool != cut_tool || cut.last().is_none_or(|l| len3(*l - pts[0]) > 1e-9) { flush(out, &mut cut, cut_tool); }
        cut_tool = tool;
        if cut.is_empty() { cut.push(pts[0]); }
        cut.extend_from_slice(&pts[1..]);
    }
    flush(out, &mut cut, cut_tool);
    count(Count::PathPoints, out[before..].iter().map(|l| l.points.len()).sum());
}

fn dashed(out: &mut Vec<SceneLine>, pts: &[Vec3], on: f64, off: f64, color: Rgb, alpha: f32) { dashed_from(out, pts, on, off, color, alpha, 0.0, 0.0); }
/// Trattini lungo la spezzata a partire dalla distanza `start` del motivo; restituisce la distanza alla fine.
/// `total`: quanto è lungo in tutto ciò che si tratteggia; oltre circa 200 mila trattini (mezzo chilometro di rapidi, o un
/// refuso in una quota) si allungano, almeno due per segmento.
#[allow(clippy::too_many_arguments)]
fn dashed_from(out: &mut Vec<SceneLine>, pts: &[Vec3], on: f64, off: f64, color: Rgb, alpha: f32, start: f64, total: f64) -> f64 {
    let mut d = start;
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let len = len3(b - a);
        let k = (total / (200_000.0 * (on + off))).min(len / (2.0 * (on + off))).max(1.0);
        let (on, period) = (on * k, (on + off) * k);
        let mut t = 0.0;
        while t < len {
            let phase = d.rem_euclid(period);
            let step = if phase < on { on - phase } else { period - phase }.max(1e-6 * period).min(len - t);
            if phase < on { out.push(line(vec![a + (b - a) * (t / len), a + (b - a) * ((t + step) / len)], color, alpha, 1.5, false)); }
            t += step;
            d = phase + step;
        }
    }
    d
}

fn box_edges(lo: [f64; 3], hi: [f64; 3]) -> Vec<(Vec3, Vec3)> {
    let p = |x: usize, y: usize, z: usize| Vec3::new([lo[0], hi[0]][x], [lo[1], hi[1]][y], [lo[2], hi[2]][z]);
    [((0, 0, 0), (1, 0, 0)), ((0, 1, 0), (1, 1, 0)), ((0, 0, 1), (1, 0, 1)), ((0, 1, 1), (1, 1, 1)),
     ((0, 0, 0), (0, 1, 0)), ((1, 0, 0), (1, 1, 0)), ((0, 0, 1), (0, 1, 1)), ((1, 0, 1), (1, 1, 1)),
     ((0, 0, 0), (0, 0, 1)), ((1, 0, 0), (1, 0, 1)), ((0, 1, 0), (0, 1, 1)), ((1, 1, 0), (1, 1, 1))]
        .iter().map(|&(a, b)| (p(a.0, a.1, a.2), p(b.0, b.1, b.2))).collect()
}

/// Un modello del setup nella sua posa, con le normali (calcolate se il file non le ha).
fn model_mesh(model: &tm_nc::models::Model) -> Mesh {
    let src = &model.mesh;
    let map = point_mapper(model.transform);
    let mut mesh = Mesh::default();
    // Senza normali proprie le facce sono piatte (`flatShading: !model.mesh.normals`): mediate sui vertici condivisi,
    // gli spigoli dei blocchi sembrerebbero arrotondati.
    let Some(normals) = &src.normals else { return flat_mesh(src, &map) };
    let r = rotation_matrix(model.transform.rotation);
    for (c, n) in src.positions.chunks_exact(3).zip(normals.chunks_exact(3)) {
        mesh.positions.push(v3(map([f64::from(c[0]), f64::from(c[1]), f64::from(c[2])])));
        let n = [f64::from(n[0]), f64::from(n[1]), f64::from(n[2])];
        mesh.normals.push(v3([r[0] * n[0] + r[1] * n[1] + r[2] * n[2], r[3] * n[0] + r[4] * n[1] + r[5] * n[2], r[6] * n[0] + r[7] * n[1] + r[8] * n[2]]));
    }
    for t in triangles_of(src) { mesh.push_triangle(t.map(|i| i as u32), 0); }
    mesh
}

/// Facce piatte: tre vertici per triangolo con la normale della faccia.
pub(crate) fn flat_mesh(src: &tm_nc::models::Mesh, map: &dyn Fn([f64; 3]) -> [f64; 3]) -> Mesh {
    let mut mesh = Mesh::default();
    for t in triangles_of(src) {
        let p = t.map(|i| map([0, 1, 2].map(|k| f64::from(src.positions[i * 3 + k]))));
        let (u, v) = ([0, 1, 2].map(|k| p[1][k] - p[0][k]), [0, 1, 2].map(|k| p[2][k] - p[0][k]));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-30);
        let i = mesh.positions.len() as u32;
        for q in p { mesh.positions.push(v3(q)); mesh.normals.push(v3(n.map(|x| x / l))); }
        mesh.push_triangle([i, i + 1, i + 2], 0);
    }
    mesh
}

/// Mesh di una macchina: normali lisce dove le facce sono strisce di una curva, spigoli vivi in `edges`. Due triangoli
/// vicini sono la stessa curva se l'angolo è sotto 35° e la freccia della corda (h·tan(angolo/4)/2, con h l'altezza del
/// triangolo più stretto sul lato comune) sotto 0,4 mm: con il solo angolo si arrotonderebbero le pieghe da 20° delle colonne.
pub(crate) fn smooth_mesh(src: &tm_nc::models::Mesh) -> Mesh { smooth_mesh_from(src, 10.0) }
/// `smooth_mesh` con la misura delle catene di spigoli più piccole da tenere (mm).
pub(crate) fn smooth_mesh_from(src: &tm_nc::models::Mesh, chain: f64) -> Mesh {
    use std::collections::HashMap;
    let mut out = flat_mesh(src, &|q| q);
    let n = out.positions.len() / 3;
    let key = |p: Vec3| [p.x, p.y, p.z].map(|x| (x * 1e3).round() as i64);
    let mut ids: HashMap<[i64; 3], u32> = HashMap::new();
    let ids: Vec<u32> = out.positions.iter().map(|p| { let next = ids.len() as u32; *ids.entry(key(*p)).or_insert(next) }).collect();
    let count = ids.iter().max().map_or(0, |m| *m as usize + 1);
    // Vettore area (doppio) di ogni triangolo; i degeneri non hanno normale e non contano.
    let area: Vec<Vec3> = (0..n).map(|t| { let [a, b, c] = [0, 1, 2].map(|k| out.positions[t * 3 + k]); cross3(b - a, c - a) }).collect();
    let dot = |a: Vec3, b: Vec3| a.x * b.x + a.y * b.y + a.z * b.z;
    let angle = |a: usize, b: usize| { let l = len3(area[a]) * len3(area[b]); if l > 0.0 { (dot(area[a], area[b]) / l).clamp(-1.0, 1.0).acos() } else { std::f64::consts::PI } };
    let max = 35f64.to_radians();
    let mut sides: HashMap<(u32, u32), Vec<u32>> = HashMap::new();
    for t in 0..n {
        if len3(area[t]) < 1e-9 { continue; }
        for k in 0..3 { let (a, b) = (ids[t * 3 + k], ids[t * 3 + (k + 1) % 3]); sides.entry((a.min(b), a.max(b))).or_default().push(t as u32); }
    }
    // Triangoli uniti lisci, per vertice; il resto dei lati è uno spigolo vivo (un lato aperto no: i corpi sono chiusi).
    let mut joined: Vec<Vec<(u32, u32)>> = vec![vec![]; count];
    let mut at = vec![Vec3::ZERO; count];
    for (i, p) in ids.iter().zip(&out.positions) { at[*i as usize] = *p; }
    let mut sharp: Vec<(u32, u32)> = vec![];
    for (&(a, b), ts) in &sides {
        let len = len3(at[a as usize] - at[b as usize]).max(1e-9);
        let mut hard = false;
        for (i, &t) in ts.iter().enumerate() {
            for &u in &ts[i + 1..] {
                let (w, h) = (angle(t as usize, u as usize), len3(area[t as usize]).min(len3(area[u as usize])) / len);
                if w < max && h * (w / 4.0).tan() / 2.0 < 0.4 { joined[a as usize].push((t, u)); joined[b as usize].push((t, u)); } else { hard = true; }
            }
        }
        if hard { sharp.push((a, b)); }
    }
    for i in 0..out.positions.len() {
        // I triangoli raggiunti attorno al vertice passando solo da lati lisci, entro 35° dalla propria faccia.
        let (me, links) = (i as u32 / 3, &joined[ids[i] as usize]);
        let mut group = vec![me];
        let mut k = 0;
        while k < group.len() {
            for &(t, u) in links {
                let other = if t == group[k] { u } else if u == group[k] { t } else { continue };
                if !group.contains(&other) && angle(me as usize, other as usize) < max { group.push(other); }
            }
            k += 1;
        }
        let sum = group.iter().fold(Vec3::ZERO, |s, &t| s + area[t as usize]);
        let l = len3(sum);
        if l > 0.0 { out.normals[i] = sum * (1.0 / l); }
    }
    // Catene di spigoli più piccole di `chain` (viti e fori delle macchine): da lontano sarebbero solo macchie nere.
    let mut parent: Vec<u32> = (0..count as u32).collect();
    fn root(p: &mut [u32], mut i: u32) -> u32 { while p[i as usize] != i { p[i as usize] = p[p[i as usize] as usize]; i = p[i as usize]; } i }
    for &(a, b) in &sharp { let (a, b) = (root(&mut parent, a), root(&mut parent, b)); parent[a as usize] = b; }
    let mut size: HashMap<u32, Bounds> = HashMap::new();
    for &(a, b) in &sharp { let s = size.entry(root(&mut parent, a)).or_default(); s.add(at[a as usize]); s.add(at[b as usize]); }
    out.edges = sharp.into_iter().filter(|e| size[&root(&mut parent, e.0)].diagonal() > chain).map(|(a, b)| vec![at[a as usize], at[b as usize]]).collect();
    out
}

/// La scatola che contiene `b` portata da `x`.
fn moved_box(x: &Xf, b: &Bounds) -> Bounds {
    let mut out = Bounds::default();
    if b.is_empty() { return out; }
    for i in 0..8 { out.add(v3(x.apply([if i & 1 == 0 { b.min.x } else { b.max.x }, if i & 2 == 0 { b.min.y } else { b.max.y }, if i & 4 == 0 { b.min.z } else { b.max.z }]))); }
    out
}

// ================= Macchina della cartella =================

/// Primo posto della tabella dei movimenti del renderer usato dai corpi della macchina (0 = fermo).
const MACHINE_SLOT: u32 = 1;
/// Primo posto degli utensili del programma sulla torretta del tornio (indice dell'utensile in più).
const TOOL_SLOT: u32 = 4096;
/// Primo posto dei blocchi portautensile della torretta, che stanno fermi quando l'utensile gira.
const BLOCK_SLOT: u32 = 8192;
/// Il posto delle griffe disegnate dall'app, che girano con il mandrino.
const JAWS_SLOT: u32 = 4095;
/// Da sommare al posto di un corpo per avere quello della sua copia in rosso.
const HIT_SLOT: u32 = 16384;

/// I corpi di una cartella macchina per la vista: nome, mesh nel suo sistema (mm) una per colore dell'URDF, fisso
/// (nessun asse lo muove). `cover`: i corpi che si possono vedere in vetro (carenatura e porte); `home`: riquadro a riposo.
pub struct MachineMeshes { pub links: Vec<(String, Vec<(Arc<Mesh>, Option<[f32; 4]>)>, bool)>, pub cover: Vec<bool>, home: Bounds, radius: f64 }

pub(crate) fn load_machine(p: &tm_nc::package::Package, name: &str) -> Result<MachineMeshes, String> {
    let dir = crate::store::machine_dir(name);
    // Parte fissa: i corpi che non muove nessun asse. Il mandrino del tornio (gira, ma non è un asse del programma) e la
    // contropunta restano con le parti mobili; porte e magazzino utensili con il bancale.
    let mut moved: Vec<&str> = p.axes.iter().map(|a| a.joint.as_str()).collect();
    moved.extend(p.urdf.chain(&p.work).iter().filter(|j| j.kind != tm_nc::package::JointKind::Fixed).map(|j| j.name.as_str()));
    moved.extend(p.tailstock.iter().flat_map(|t| t[..2].iter().map(String::as_str)));
    let home = p.joints(&[0.0; 6]);
    let (mut radius, mut at_home) = (0.0f64, Bounds::default());
    let links = tm_nc::package::load_visuals(&dir, &p.urdf)?.into_iter().map(|(link, parts)| {
        let fixed = !p.urdf.chain(&link).iter().any(|j| moved.contains(&j.name.as_str()));
        let pose = p.urdf.pose(&link, &home);
        for c in parts.iter().flat_map(|(_, m)| m.positions.chunks_exact(3)) {
            let w = pose.apply([0, 1, 2].map(|k| f64::from(c[k])));
            at_home.add(v3(w));
            radius = radius.max((w[0] * w[0] + w[1] * w[1] + w[2] * w[2]).sqrt());
        }
        (link, parts.iter().map(|(color, m)| (Arc::new(smooth_mesh(m)), *color)).collect(), fixed)
    }).collect::<Vec<_>>();
    // Le cartelle senza un corpo per la carenatura l'hanno fusa con il basamento: va in vetro tutta la parte fissa. Le
    // macchine di base senza carenatura non hanno niente da nascondere.
    let closed = links.iter().any(|l| l.0 == "enclosure");
    let whole = !closed && !tm_nc::machines::is_base_package(name);
    let cover = links.iter().map(|(link, _, fixed)| *fixed && (whole || link == "enclosure" || link.starts_with("door"))).collect();
    // Il pezzo sta dentro la macchina: il doppio della distanza più grande dall'origine la contiene comunque.
    Ok(MachineMeshes { links, cover, home: at_home, radius: radius * 2.0 })
}

/// Lo spigolo di un corpo della macchina, più leggero sul vetro.
pub(crate) fn edge_line(points: Vec<Vec3>, glass: bool) -> SceneLine { line(points, rgb(0x15181c), if glass { 0.12 } else { 0.4 }, 1.0, false) }

/// I corpi della macchina, da mettere nel livello mobile dell'utensile: ognuno ha il suo posto nella tabella dei movimenti.
fn machine_scene(m: &MachineMeshes, v: &ViewSettings, pal: &Pal, hide: Option<&str>) -> Scene {
    let mut scene = Scene { transparent: true, radius: m.radius, ..Default::default() };
    for (i, (_, parts, fixed)) in m.links.iter().enumerate().filter(|(_, l)| (v.show_machine_frame || !l.2) && Some(l.0.as_str()) != hide) {
        // Ogni colore è una mesh, tutte nel posto del corpo nella tabella dei movimenti.
        for (mesh, color) in parts {
            let base = color.map_or(rgb(if *fixed { 0xb4bac2 } else if pal.dark { 0x7d8590 } else { 0x9aa2ac }), |c| Rgb(c[0].mul_add(255.0, 0.5) as u8, c[1].mul_add(255.0, 0.5) as u8, c[2].mul_add(255.0, 0.5) as u8));
            let mut sm = SceneMesh::solid(mesh.clone(), base);
            sm.motion_slot = MACHINE_SLOT + i as u32;
            // In vetro la carenatura è più leggera degli assi; piena prende l'alfa dell'URDF.
            let glass = if m.cover[i] { v.machine_frame_transparent.then_some(0.12) } else if *fixed { None } else { v.machine_transparent.then_some(0.3) };
            sm.opacity = glass.unwrap_or_else(|| color.map_or(1.0, |c| c[3]));
            let glass = sm.glass();
            scene.lines.extend(mesh.edges.iter().map(|e| SceneLine { motion_slot: sm.motion_slot, ..edge_line(e.clone(), glass) }));
            scene.meshes.push(sm);
        }
    }
    scene
}

/// I corpi `names` di un urto (vedi `Event::bodies`), in rosso, fra quelli che la vista disegna; il grezzo no: il rapido nel
/// materiale lo colora già il motore.
/// shortcut: sul tornio non si sa quale griffa o staffaggio è stato toccato, si accendono tutti.
fn hit_scene(s: &Session, names: &[String], tool: usize, layer: &[SceneMesh], machine: Option<&MachineMeshes>, v: &ViewSettings, pal: &Pal) -> Scene {
    let has = |n: &str| names.iter().any(|x| x == n);
    let clamps = has("griffe e staffaggi") || has("staffaggio");
    let jaws = clamps || has("griffe");
    let k = tool as u32;
    let mut slots: Vec<u32> = machine.iter().flat_map(|m| m.links.iter().enumerate()).filter(|(_, l)| has(&l.0)).map(|(i, _)| MACHINE_SLOT + i as u32).collect();
    if has("utensile") { slots.extend([TOOL_SLOT + k, BLOCK_SLOT + k]); }
    // Con la macchina in vista le griffe girano con il mandrino, nel livello mobile.
    if jaws { slots.push(JAWS_SLOT); }
    let still = s.setup.models.iter().filter(|m| m.role == ModelRole::Fixture && m.visible && !s.idle(m) && (clamps || has(&format!("staffaggio «{}»", m.name))))
        .chain(s.jaws.iter().filter(|_| jaws && machine.is_none()));
    let red = |m: &SceneMesh| {
        let slot = if m.motion_slot == 0 { 0 } else { m.motion_slot + HIT_SLOT };
        // Un corpo in vetro resta in vetro: si deve vedere ancora ciò che ha dentro.
        // shortcut: il rosso in vetro si stende anche sul vetro che gli sta davanti; ordinarli per distanza nel renderer se confonde.
        let opacity = if m.glass() { m.opacity } else { 1.0 };
        SceneMesh { motion_slot: slot, opacity, ..SceneMesh::solid(m.mesh.clone(), rgb(HIT_COLOR)) }
    };
    let still = still.filter_map(|m| model_faces(m, false, v, pal)).map(|m| red(&m));
    Scene { meshes: layer.iter().filter(|m| slots.contains(&m.motion_slot)).map(red).chain(still).collect(), ..Default::default() }
}

/// La direzione verso l'occhio da cui meno corpi della macchina coprono il pezzo durante le lavorazioni, fra poche viste
/// dall'alto; `None` se l'isometrica va già bene.
/// shortcut: cinque istanti; di più se un programma lungo cambia lato di lavoro e la vista resta coperta.
fn free_direction(s: &Session, v: &ViewSettings, m: &MachineMeshes, piece: &Bounds, follow: Follow) -> Option<Vec3> {
    use rayon::prelude::*;
    let p = s.package.as_ref()?;
    // Solo mentre si taglia: nei cambi utensile la torretta o la testa sono lontane e nulla copre il pezzo.
    let cuts: Vec<f64> = s.program.moves.iter().filter(|m| m.kind != 0 && m.t1 > m.t0).map(|m| (m.t0 + m.t1) / 2.0).collect();
    let times: Vec<f64> = if cuts.is_empty() { vec![s.program.stats.total_time / 2.0] } else { (0..5).map(|i| cuts[cuts.len() * (2 * i + 1) / 10]).collect() };
    let boxes: Vec<Bounds> = m.links.iter().map(|(_, parts, _)| {
        let mut b = Bounds::default();
        for c in parts.iter().flat_map(|(mesh, _)| &mesh.positions) { b.add(v3([c.x, c.y, c.z])); }
        b
    }).collect();
    // Le ultime due, quasi di fianco, per le orizzontali: davanti al pezzo ci sono mandrino e montante.
    let views = [[1.0, -1.0, 1.0], [-1.0, -1.0, 1.0], [1.0, -1.0, 2.2], [-1.0, -1.0, 2.2], [0.35, -1.0, 0.8], [-0.35, -1.0, 0.8], [1.0, 0.1, 0.55], [-1.0, 0.1, 0.55]];
    let mut n = [0; 8];
    for time in times {
        let q = p.joints(&s.axes_at(time)?);
        // La vista di allora, non adesso: con la macchina ferma la tavola gira il pezzo.
        let shown = display_at(s, follow, time);
        let to_view = shown.mul(&p.work_frame(&q, s.setup.g54).inverse());
        let b = moved_box(&shown, piece);
        let c = b.center();
        // Appena dentro gli angoli, più il centro: griffe e piano d'appoggio toccano il pezzo e lo coprirebbero sempre.
        let points: Vec<[f64; 3]> = (0..9).map(|i| if i == 8 { [c.x, c.y, b.max.z] } else {
            let k = |bit: usize, lo: f64, hi: f64| { let mid = (lo + hi) / 2.0; mid + (if i & bit == 0 { lo } else { hi } - mid) * 0.8 };
            [k(1, b.min.x, b.max.x), k(2, b.min.y, b.max.y), k(4, b.min.z, b.max.z)]
        }).collect();
        let near = b.diagonal() * 0.05;
        // I raggi nel sistema di ogni corpo: il suo riquadro ne scarta quasi tutti.
        let bodies: Vec<_> = m.links.iter().zip(&boxes).enumerate().filter(|(i, _)| !(m.cover[*i] && v.machine_frame_transparent))
            .map(|(_, ((link, parts, _), b))| (to_view.mul(&p.urdf.pose(link, &q)).inverse(), parts, b)).collect();
        n.par_iter_mut().zip(views).for_each(|(n, view)| {
            *n += points.iter().filter(|o| bodies.iter().any(|(x, parts, b)| {
                let (o, d) = (x.apply(**o), x.dir(view));
                ray_box(o, d, b) && parts.iter().any(|(mesh, _)| mesh.triangles.iter().any(|t| {
                    ray_triangle(o, d, t.map(|k| { let c = mesh.positions[k as usize]; [c.x, c.y, c.z] })).is_some_and(|k| k > near)
                }))
            })).count();
        });
    }
    let best = (0..views.len()).min_by_key(|&i| n[i])?;
    // Per tre punti su quarantacinque non si lascia l'isometrica.
    (n[best] + 3 < n[0]).then(|| v3(views[best]))
}

/// Il raggio da `o` in direzione `d` passa nel riquadro.
fn ray_box(o: [f64; 3], d: [f64; 3], b: &Bounds) -> bool {
    let (lo, hi) = ([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z]);
    let (mut near, mut far) = (0.0f64, f64::INFINITY);
    for i in 0..3 {
        if d[i].abs() < 1e-12 { if o[i] < lo[i] || o[i] > hi[i] { return false; } continue; }
        let (a, z) = ((lo[i] - o[i]) / d[i], (hi[i] - o[i]) / d[i]);
        (near, far) = (near.max(a.min(z)), far.min(a.max(z)));
    }
    near <= far
}

/// Posa di ogni corpo nel sistema del pezzo per le quote degli assi `axes` (X Y Z A B C), tolta la posa dell'utensile
/// `tool` (per colonne) che il livello mobile applica dopo il movimento del corpo.
/// Il passaggio dal sistema del pezzo alla vista per `follow`. «Fresa»: come «Macchina», spostata perché la punta resti
/// dov'era a inizio programma.
fn display_frame(s: &Session, follow: Follow) -> Xf { display_at(s, follow, s.view_time()) }
fn display_at(s: &Session, follow: Follow, time: f64) -> Xf {
    let general = |axes: Option<[f64; 6]>| match (&s.package, axes, s.axes_at(0.0)) {
        (Some(p), Some(axes), Some(mut at)) if follow != Follow::Part => { at[3..].fill(0.0); p.display_frame(&axes, &at, s.setup.g54) }
        // shortcut: senza cartella macchina «Macchina» resta come «Pezzo»; servirebbe la cinematica dell'app per la tavola.
        _ => Xf::ID,
    };
    let d = general(s.axes_at(time));
    let d = match (follow, tm_nc::gcode::pose_at(&s.program, time), tm_nc::gcode::pose_at(&s.program, 0.0)) {
        (Follow::Tool, Some(now), Some(start)) => {
            let (a, b) = (general(s.axes_at(0.0)).apply([start.x, start.y, start.z]), d.apply([now.x, now.y, now.z]));
            Xf { t: [0, 1, 2].map(|i| d.t[i] + a[i] - b[i]), ..d }
        }
        _ => d,
    };
    // Tornio: l'asse Z del programma è quello del mandrino, orizzontale. La vista tiene gli assi della macchina, con il
    // bancale in basso.
    match (&s.package, s.axes_at(0.0)) {
        (Some(p), Some(at)) if tm_nc::machines::is_lathe(&s.machine) => Xf { r: p.work_frame(&p.joints(&at), s.setup.g54).r, t: [0.0; 3] }.mul(&d),
        // Centro orizzontale: la macchina ha Y in alto e il pezzo mostra la faccia lavorata (+Z) davanti.
        (Some(p), _) if p.machine.structure == "horizontal" => Xf { r: [[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]], t: [0.0; 3] }.mul(&d),
        // Tornio senza modello: mandrino orizzontale (Z del pezzo a destra), X del pezzo in alto.
        (None, _) if tm_nc::machines::is_lathe(&s.machine) => Xf { r: [[0.0, 0.0, 1.0], [0.0, -1.0, 0.0], [1.0, 0.0, 0.0]], t: [0.0; 3] }.mul(&d),
        _ => d,
    }
}

/// `tools`: stazione, `away` e radiale (testa motorizzata radiale) di ogni utensile del programma, disegnati su `TOOL_SLOT`.
/// `pockets`: posa nel mondo degli utensili che stanno nel magazzino di una fresa; `extra`: i giunti del magazzino;
/// `active`: l'utensile in uso, che gira di `tool_spin` se non è nel suo posto. `spin`: angolo del mandrino del tornio
/// oltre a quello di C.
#[allow(clippy::too_many_arguments)]
fn machine_motions(m: &MachineMeshes, p: &tm_nc::package::Package, axes: [f64; 6], station: f64, g54: [f64; 3], tool: [[f32; 4]; 4], tools: &[(f64, [f64; 3], bool)], pockets: &[Option<Xf>], extra: &[(String, f64)], active: usize, spin: f64, tool_spin: f64) -> Vec<(u32, MotionRows)> {
    let mut q = p.joints(&axes);
    if let Some((j, v)) = p.turret_at(station) { q.insert(j, v); }
    q.extend(extra.iter().cloned());
    let (t, work) = (of_columns(&tool), p.work_frame(&q, g54));
    let to_work = t.inverse().mul(&work.inverse());
    // Il mandrino gira attorno a Z del pezzo, con tutto ciò che porta; il sistema del pezzo (percorso, G54) resta fermo.
    let turn = Xf::turn([0.0, 0.0, 1.0], spin);
    let spun = work.mul(&turn).mul(&work.inverse());
    let spindle = p.urdf.chain(&p.work).iter().rev().find(|j| j.kind != tm_nc::package::JointKind::Fixed).map(|j| j.name.clone()).filter(|_| spin != 0.0);
    let rows = |x: Xf| motion_rows(&x);
    let links = m.links.iter().enumerate().map(|(i, (link, _, _))| (MACHINE_SLOT + i as u32, {
        let turns = spindle.as_ref().is_some_and(|s| p.urdf.chain(link).iter().any(|j| j.name == *s));
        rows(to_work.mul(&if turns { spun.mul(&p.urdf.pose(link, &q)) } else { p.urdf.pose(link, &q) }))
    }));
    // Utensili sulla torretta: in lavoro sul naso (assi del disegno portati sul naso come nel controllo urti), poi la
    // torretta li porta alla loro stazione.
    // shortcut: tutti con la punta sul naso, senza i correttori di ogni utensile; gli utensili fermi non entrano negli urti.
    let home = p.joints(&[0.0; 6]);
    let only_r = |x: Xf| Xf { t: [0.0; 3], ..x };
    let on_nose = p.urdf.pose(&p.nose, &q).mul(&only_r(p.urdf.pose(&p.nose, &home)).inverse()).mul(&only_r(p.work_frame(&home, g54)));
    let radial = Xf { r: [[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]], t: [0.0; 3] };
    let tools = tools.iter().enumerate().flat_map(|(k, &(s, away, r))| {
        let pocket = pockets.get(k).copied().flatten();
        let block = match (p.station_motion(&q, station, s), pocket) {
            (Some(moved), _) => { let at = moved.mul(&on_nose); to_work.mul(&if r { at.mul(&radial) } else { at }) }
            (None, Some(at)) => to_work.mul(&at),
            (None, None) if k != active => Xf { r: [[0.0; 3]; 3], ..Xf::ID },
            (None, None) if tm_nc::machines::is_lathe(&p.machine) => to_work.mul(&on_nose),
            (None, None) => Xf::ID,
        };
        // La punta è più avanti del posto del disegno di quanto la torretta è più indietro.
        let at = block.mul(&Xf::at([0.0, 0.0, -away.iter().sum::<f64>()]));
        let spun = if k == active && pocket.is_none() { at.mul(&Xf::turn([0.0, 0.0, 1.0], tool_spin)) } else { at };
        [(TOOL_SLOT + k as u32, rows(spun)), (BLOCK_SLOT + k as u32, rows(block))]
    });
    links.chain(tools).chain([(JAWS_SLOT, rows(t.inverse().mul(&turn)))]).collect()
}

/// Una posa come riga della tabella dei movimenti.
fn motion_rows(x: &Xf) -> MotionRows { [0, 1, 2].map(|r| [x.r[r][0] as f32, x.r[r][1] as f32, x.r[r][2] as f32, x.t[r] as f32]) }

/// `x` e poi `outer`.
fn after(outer: &Xf, x: &MotionRows) -> MotionRows { motion_rows(&outer.mul(&Xf { r: x.map(|r| [0, 1, 2].map(|k| f64::from(r[k]))), t: x.map(|r| f64::from(r[3])) })) }

/// Una matrice per colonne (come le vuole il renderer) da una posa, e viceversa.
fn columns(x: &Xf) -> [[f32; 4]; 4] {
    let c = |j: usize| [x.r[0][j] as f32, x.r[1][j] as f32, x.r[2][j] as f32, 0.0];
    [c(0), c(1), c(2), [x.t[0] as f32, x.t[1] as f32, x.t[2] as f32, 1.0]]
}
fn of_columns(m: &[[f32; 4]; 4]) -> Xf { Xf { r: [0, 1, 2].map(|i| [0, 1, 2].map(|j| f64::from(m[j][i]))), t: [0, 1, 2].map(|i| f64::from(m[3][i])) } }

/// Vertici di ogni triangolo, con o senza indici.
pub(crate) fn triangles_of(src: &tm_nc::models::Mesh) -> Vec<[usize; 3]> {
    match &src.indices {
        Some(ix) => ix.chunks_exact(3).map(|t| [t[0] as usize, t[1] as usize, t[2] as usize]).collect(),
        None => (0..src.positions.len() / 9).map(|t| [t * 3, t * 3 + 1, t * 3 + 2]).collect(),
    }
}

/// Profilo dell'utensile (raggio, altezza) dalla punta, come `toolProfile` di viewer/toolGeometry.ts.
pub(crate) fn tool_profile(t: &Tool) -> Vec<(f64, f64)> {
    let r = t.diameter / 2.0;
    let mut pts = vec![];
    let quarter = |from: f64, n: u32| (0..=n).map(move |i| f64::from(i) / f64::from(n) * std::f64::consts::FRAC_PI_2 + from);
    match t.kind.as_str() {
        // Testa chiusa: la sfera intera, o il disco con il raccordo sopra e sotto. Il collo è del gambo.
        "lollipop" => return (0..=48).map(|i| f64::from(i) / 48.0 * std::f64::consts::PI).map(|a| ((r * a.sin()).max(1e-4), r - r * a.cos())).collect(),
        "t-slot" => {
            let (cr, h) = (t.corner_radius.min(r), t.cutting_length);
            pts.push((1e-4, 0.0));
            pts.extend(quarter(0.0, 12).map(|a| (r - cr + cr * a.sin(), cr - cr * a.cos())));
            pts.extend(quarter(std::f64::consts::FRAC_PI_2, 12).map(|a| (r - cr + cr * a.sin(), h - cr - cr * a.cos())));
            pts.push((1e-4, h));
            return pts;
        }
        "ball-mill" => pts.extend((0..=24).map(|i| { let a = f64::from(i) / 24.0 * std::f64::consts::FRAC_PI_2; (r * a.sin(), r * (1.0 - a.cos())) })),
        "bull-nose" if t.corner_radius > 0.0 => {
            pts.push((0.0, 0.0));
            let cr = t.corner_radius;
            pts.extend((0..=16).map(|i| { let a = f64::from(i) / 16.0 * std::f64::consts::FRAC_PI_2; (r - cr + cr * a.sin(), cr * (1.0 - a.cos())) }));
        }
        "drill" | "chamfer-mill" => {
            let half = t.tip_angle.unwrap_or(if t.kind == "drill" { 118.0 } else { 90.0 }).to_radians() / 2.0;
            pts.extend([(0.0, 0.0), (r, t.cutting_length.min(r / half.tan()))]);
        }
        _ => pts.extend([(0.0, 0.0), (r, 0.0)]),
    }
    pts.extend([(r, t.cutting_length), (0.0, t.cutting_length)]);
    pts.into_iter().map(|(x, y)| (x.max(1e-4), y)).collect()
}

/// Solido di rivoluzione attorno a Z del profilo (r, z), dal basso verso l'alto: normali per tratto del profilo.
pub(crate) fn lathe(mesh: &mut Mesh, profile: &[(f64, f64)], z0: f64, segments: u32) {
    for w in profile.windows(2) {
        let ((r0, za), (r1, zb)) = (w[0], w[1]);
        let (dr, dz) = (r1 - r0, zb - za);
        let len = dr.hypot(dz);
        if len < 1e-9 { continue; }
        let (nr, nz) = (dz / len, -dr / len);
        let base = mesh.positions.len() as u32;
        for j in 0..=segments {
            let a = f64::from(j) / f64::from(segments) * std::f64::consts::TAU;
            let (c, s) = (a.cos(), a.sin());
            for (r, z) in [(r0, za), (r1, zb)] {
                mesh.positions.push(Vec3::new(r * c, r * s, z0 + z));
                mesh.normals.push(Vec3::new(nr * c, nr * s, nz));
            }
        }
        for j in 0..segments {
            let (a, b, c, d) = (base + j * 2, base + j * 2 + 2, base + j * 2 + 3, base + j * 2 + 1);
            mesh.push_triangle([a, b, c], 0);
            mesh.push_triangle([a, c, d], 0);
        }
    }
}

/// Oggetto della vista che un doppio clic rende semitrasparente o di nuovo opaco. `Model`: staffaggio o pezzo finito da un
/// file, con le sue misure; `Fixture`: morsa pronta e griffe standard, che a quelle in macchina somigliano soltanto.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Picked { Stock, Tool, Fixture, Model }

/// Un punto cliccato nel sistema del pezzo, se è un vertice, e il corpo su cui sta.
pub type Spot = ([f64; 3], bool, Picked);

/// Distanza lungo il raggio (o, d) del triangolo t, se lo colpisce davanti all'occhio (Möller–Trumbore, due facce).
fn ray_triangle(o: [f64; 3], d: [f64; 3], t: [[f64; 3]; 3]) -> Option<f64> {
    let sub = |a: [f64; 3], b: [f64; 3]| [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
    let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (e1, e2) = (sub(t[1], t[0]), sub(t[2], t[0]));
    let p = cross(d, e2);
    let det = dot(e1, p);
    if det.abs() < 1e-12 { return None; }
    let s = sub(o, t[0]);
    let u = dot(s, p) / det;
    let q = cross(s, e1);
    let v = dot(d, q) / det;
    let k = dot(e2, q) / det;
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && k > 0.0).then_some(k)
}

/// Normale di un triangolo; niente per una scheggia, dove è solo rumore delle coordinate.
fn face_normal([a, b, c]: [Vec3; 3]) -> Option<Vec3> {
    let n = (b - a).cross(c - a);
    let l = len3(n);
    (l > 1e-3 * len3(b - a).max(len3(c - a)).max(len3(c - b))).then(|| n * (1.0 / l))
}

/// Un angolo vero, dalle normali delle facce che lo toccano: due oltre 30° e una terza fuori dal loro piano. Non lo sono i
/// vertici della triangolazione in mezzo a una faccia piana, a una parete curva o a uno spigolo diritto.
fn is_corner(normals: &[Vec3]) -> bool {
    normals.iter().any(|a| normals.iter().any(|b| a.dot(*b) < 30f64.to_radians().cos() && {
        let n = a.cross(*b);
        normals.iter().any(|c| n.dot(*c).abs() > 0.01)
    }))
}

/// Tornio verticale: gli utensili stanno sullo slittone, con il portautensile in alto lungo Z.
pub(crate) fn ram_tools(s: &Session) -> bool { s.machine.structure == "lathe-vertical" }

/// Portautensile sulla torretta del tornio, fissato alla faccia della stazione (`Package::axial_mount`).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub(crate) enum Holder {
    /// Utensili a inserto per l'esterno (tornire, gole, filetti): blocco radiale che stringe lo stelo quadro.
    External,
    /// Bareni, e punte e frese ferme sull'asse del pezzo: blocco assiale.
    Internal,
    /// Frese e punte che girano a mandrino fermo (M133, asse C): testa con il motore, assiale o radiale.
    Live { radial: bool },
}

/// Tornio: con M3 (rotazione attorno a +Z del pezzo) il materiale arriva sull'utensile verso +Y, quindi il petto guarda −Y;
/// con M4 il contrario. Il disegno ha il petto verso +Y: con M3 utensile e blocco sono il suo specchio, un utensile di mano
/// opposta. Così in alto o in basso lo decide la torretta, dal lato dell'operatore o dietro. Contano le passate: nei primi
/// rapidi di un utensile può valere ancora il verso di quello prima.
fn rake_down(s: &Session, k: usize) -> bool {
    let any = |dir: u8| s.program.moves.iter().any(|m| m.tool as usize == k && matches!(m.kind, tm_nc::gcode::FEED | tm_nc::gcode::ARC) && m.modal.spindle_dir == dir);
    tm_nc::machines::is_lathe(&s.machine) && (any(3) || !any(4))
}
fn mirror_y<'a>(points: impl IntoIterator<Item = &'a mut Vec3>) { for p in points { p.y = -p.y; } }
fn mirrored(mut m: Mesh) -> Mesh {
    mirror_y(m.positions.iter_mut().chain(&mut m.normals).chain(m.edges.iter_mut().flatten()));
    for t in &mut m.triangles { t.swap(1, 2); }
    m
}

/// L'utensile `k` del programma com'è montato sulla macchina: `tool_scene` più, sui torni che dichiarano l'attacco
/// della torretta, il suo portautensile (`Holder`). Utensile e blocco hanno ognuno il suo posto nei movimenti.
pub(crate) fn mounted_tool_scene(s: &Session, k: usize, v: &ViewSettings, pal: &Pal) -> Scene {
    let mut scene = tool_scene(&s.defs[k], v, pal, ram_tools(s), false);
    if s.defs[k].insert.is_some() && rake_down(s, k) {
        for m in &mut scene.meshes { m.mesh = Arc::new(mirrored((*m.mesh).clone())); }
        mirror_y(scene.lines.iter_mut().flat_map(|l| &mut l.points));
    }
    let own = (scene.meshes.len(), scene.lines.len());
    if v.show_tool && v.show_holder { for mesh in block_meshes(s, k, &scene) { add_part(&mut scene, mesh, Look::Burnished, v, pal); } }
    let slot = |i: usize, own: usize| if i < own { TOOL_SLOT } else { BLOCK_SLOT } + k as u32;
    for (i, m) in scene.meshes.iter_mut().enumerate() { m.motion_slot = slot(i, own.0); }
    for (i, l) in scene.lines.iter_mut().enumerate() { l.motion_slot = slot(i, own.1); }
    scene
}

/// Il blocco dell'utensile `k` sulla torretta, se la macchina lo vuole; `tool`: il suo utensile già disegnato e girato.
fn block_meshes(s: &Session, k: usize, tool: &Scene) -> Vec<Mesh> {
    let Some((holder, mut mount)) = holder_of(s, k) else { return vec![] };
    // L'attacco è quello della macchina: si specchia prima, perché torni al suo posto con il blocco.
    let down = rake_down(s, k);
    if down { mount[1] = -mount[1]; }
    // Lo stelo degli esterni: le parti del disegno dopo l'inserto.
    let shank = tool.meshes.iter().skip(1).flat_map(|m| m.mesh.positions.iter()).map(|p| if down { [p.x, -p.y, p.z] } else { [p.x, p.y, p.z] })
        .fold(None, |b: Option<([f64; 3], [f64; 3])>, p| { let (lo, hi) = b.unwrap_or(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3])); Some(([0, 1, 2].map(|i| lo[i].min(p[i])), [0, 1, 2].map(|i| hi[i].max(p[i])))) });
    holder_meshes(&s.defs[k], holder, mount, shank).into_iter().map(|m| if down { mirrored(m) } else { m }).collect()
}

/// Le mesh dell'utensile `k` per il controllo degli urti: la prima è la parte che taglia (l'inserto, o la sagoma di
/// `tool_envelope`), l'ultimo valore dice da quale cominciano quelle del blocco.
pub(crate) fn collision_meshes(s: &Session, k: usize, pal: &Pal) -> (Vec<Arc<Mesh>>, usize) {
    let t = &s.defs[k];
    if t.insert.is_some() {
        let meshes = mounted_tool_scene(s, k, &ViewSettings::default(), pal).meshes;
        let own = meshes.iter().filter(|m| m.motion_slot == TOOL_SLOT + k as u32).count();
        return (meshes.into_iter().map(|m| m.mesh).collect(), own);
    }
    (tool_envelope(t).into_iter().chain(block_meshes(s, k, &Scene::default())).map(Arc::new).collect(), 2)
}

/// Di quanto la torretta è più lontana dal pezzo che nel disegno, dove la punta sta sul naso della macchina, negli assi del
/// pezzo: l'utensile `k` è più lungo del posto che ha fra la punta e il suo blocco (più corto se negativo). `None`: non si sa,
/// la macchina non dichiara l'attacco o lo mette lontano dal davanti della torretta, come i torni di base di prima (100 mm).
/// shortcut: 85 mm è una soglia fra quei torni e lo slittone di adesso (72); misurare la faccia dalle mesh se serve.
pub(crate) fn away(s: &Session, k: usize) -> Option<[f64; 3]> {
    let t = &s.defs[k];
    let Some(mount) = s.package.as_ref().and_then(|p| p.axial_mount).filter(|m| m[2] < 85.0) else { return (!along_axis(t)).then_some([0.0; 3]) };
    // Una barra, o lo stelo sullo slittone, finisce sul dorso del blocco o della sede; una punta comincia davanti al blocco.
    let end = t.overall_length - (mount[2] + 30.0);
    Some(match holder_of(s, k).map(|h| h.0) {
        Some(Holder::Internal) if t.insert.is_some() => [0.0, 0.0, end],
        Some(Holder::Internal) => [0.0, 0.0, t.stickout - (mount[2] - 30.0)],
        // Il blocco comincia dietro la ghiera della pinza.
        Some(Holder::Live { radial }) => {
            let z = mount[if radial { 0 } else { 2 }];
            let out = t.stickout + holder_nut(t).map_or(0.0, |n| n.h) - (z + live_front(t, z));
            if radial { [out, 0.0, 0.0] } else { [0.0, 0.0, out] }
        }
        None if ram_tools(s) => [0.0, 0.0, end],
        // Il blocco degli esterni segue già lo stelo.
        Some(Holder::External) | None => [0.0; 3],
    })
}
/// Bareni, punte e frese: sporgono lungo il loro asse di quanto serve al foro.
fn along_axis(t: &Tool) -> bool { t.insert.is_none() || is_bar(t) }

/// Il portautensile dell'utensile `k` e il centro della faccia d'attacco, se la macchina la dichiara.
pub(crate) fn holder_of(s: &Session, k: usize) -> Option<(Holder, [f64; 3])> {
    let mount = s.package.as_ref()?.axial_mount?;
    let t = &s.defs[k];
    let moves = || s.program.moves.iter().filter(|m| m.tool as usize == k);
    let holder = if t.insert.is_some() { if is_bar(t) { Holder::Internal } else { Holder::External } }
        else if moves().any(|m| m.modal.live) { Holder::Live { radial: moves().any(|m| m.modal.radial()) } }
        else { Holder::Internal };
    // Torretta quadra e slittone: lo stelo sta nella cava, sotto le viti del modello, senza blocco.
    if holder == Holder::External && (s.machine.tool_changer.pockets <= 4.0 || ram_tools(s)) { return None; }
    Some((holder, mount))
}

/// Il portautensile negli assi del disegno dell'utensile (punta nell'origine; asse +Z per quelli che girano, che da
/// radiali hanno +Z lungo X e +X lungo −Z del pezzo, vedi `tool_pose`). `mount`: centro della faccia d'attacco negli assi
/// del pezzo; `shank`: il box dello stelo degli esterni.
fn holder_meshes(t: &Tool, holder: Holder, mount: [f64; 3], shank: Option<([f64; 3], [f64; 3])>) -> Vec<Mesh> {
    match holder {
        Holder::Internal => vec![axial_block(t, mount, -30.0)],
        // Stringe l'ultimo tratto dello stelo (2 b) e arriva lungo Z alla faccia della torretta.
        Holder::External => shank.map(|(lo, hi)| {
            let b = t.shank_diameter.clamp(6.0, 50.0);
            let (lo, hi, y) = ([hi[0] - 2.0 * b, lo[1] - 6.0, lo[2].min(mount[2] - 30.0)], [hi[0] + 6.0, hi[1] + 6.0, (hi[2] + 6.0).max(mount[2] + 30.0)], hi[2] - b / 2.0);
            // Tre viti sul dorso che stringono lo stelo e quattro che fissano il blocco alla torretta.
            let mut bolts: Vec<_> = [0.2, 0.5, 0.8].map(|k| (Side::Top, [lo[0] + (hi[0] - lo[0]) * k, y], 5.0)).to_vec();
            bolts.extend([(0, 0), (0, 1), (1, 0), (1, 1)].map(|(i, j)| (Side::Front, [[lo[0], hi[0]][i] + [9.0, -9.0][i], [lo[1], hi[1]][j] + [9.0, -9.0][j]], 4.0)));
            vec![bolted(lo, hi, &bolts, None)]
        }).unwrap_or_default(),
        // Il blocco come gli interni, ma comincia dietro la ghiera della pinza, che sporge da un collare tondo; il motore
        // dietro, sull'asse dell'utensile.
        Holder::Live { radial } => {
            let m = if radial { [-mount[2], mount[1], mount[0]] } else { mount };
            let r = 0.7 * (holder_radius(t) + 15.0);
            // Il motore, con le alette di raffreddamento.
            let ribs = (0..5).flat_map(|k| { let z = 8.0 + 6.0 * f64::from(k); [(r, z), (0.93 * r, z), (0.93 * r, z + 2.5), (r, z + 2.5)] });
            let motor = crate::tool_mesh::turned(&[(0.0, 0.0), (r - 1.5, 0.0), (r, 1.5)].into_iter().chain(ribs).chain([(r, 43.0), (r - 2.0, 45.0), (0.0, 45.0)]).map(|(r, z)| (r, z + m[2] + 30.0)).collect::<Vec<_>>());
            let nut = holder_nut(t);
            let front = live_front(t, m[2]);
            let mut block = axial_block(t, m, front);
            if let Some(s) = nut {
                let (r, z) = (s.d1.max(s.d2) / 2.0 + 7.0, m[2] + front);
                let h = (0.4 * s.h).min(z - t.stickout);
                if h > 1.0 { crate::tool_mesh::add(&mut block, crate::tool_mesh::turned(&[(0.0, z - h), (r - 1.5, z - h), (r, z - h + 1.5), (r, z + 1.0), (0.0, z + 1.0)])); }
            }
            vec![block, motor]
        }
    }
}

/// La ghiera della pinza, il primo tratto del portautensile.
fn holder_nut(t: &Tool) -> Option<&'static tm_nc::tools::HolderSegment> { holder_by_id(Some(&t.holder_id)).segments.first().filter(|_| t.holder_id != "none") }
/// Dove comincia il blocco di un utensile motorizzato rispetto all'attacco, che sta a `mount` dalla punta lungo l'asse.
fn live_front(t: &Tool, mount: f64) -> f64 { holder_nut(t).map_or(-30.0, |s| (t.stickout + s.h - mount).clamp(-30.0, 10.0)) }

/// Raggio del gambo o del portautensile più largo di un utensile che gira.
fn holder_radius(t: &Tool) -> f64 {
    holder_by_id(Some(&t.holder_id)).segments.iter().map(|s| s.d1.max(s.d2)).fold(t.shank_diameter, f64::max) / 2.0
}

/// Blocco portautensile assiale di un tornio, negli assi dell'utensile (punta nell'origine, X radiale, Z lontano dal
/// mandrino). Avvolge l'utensile con 15 mm di materiale e arriva alla faccia d'attacco della torretta, di cui `mount` è
/// il centro; lungo Z sta attorno a lei, da `front` (30 mm prima, o meno per lasciare fuori la pinza) a 30 mm dopo.
/// Quanto l'utensile sporge dal blocco lo dice `away`: qui il blocco sta dov'è l'attacco.
fn axial_block(t: &Tool, mount: [f64; 3], front: f64) -> Mesh {
    // Asse dell'utensile in X e raggio dentro il blocco. Bareno come in `tool_mesh::turning`: la barra sta dietro la punta,
    // verso l'asse del mandrino.
    let (ax, r) = if t.insert.is_some() {
        let b = t.shank_diameter.clamp(6.0, 50.0);
        (-b / 2.0 - bar_reach(t, b), b / 2.0)
    } else {
        (0.0, holder_radius(t))
    };
    let w = r + 15.0;
    let (lo, hi) = ([(ax - w).min(mount[0]), (-w).min(mount[1]), mount[2] + front], [(ax + w).max(mount[0]), w.max(mount[1]), mount[2] + 30.0]);
    // Quattro viti verso la torretta sulla faccia opposta all'attacco, due che stringono l'utensile sul dorso.
    let mut bolts: Vec<_> = [(0, 0), (0, 1), (1, 0), (1, 1)].map(|(i, j)| (Side::Back, [[lo[1], hi[1]][i] + [9.0, -9.0][i], [lo[2], hi[2]][j] + [9.0, -9.0][j]], 5.0)).to_vec();
    bolts.extend([0.27, 0.73].map(|k| (Side::Top, [ax, lo[2] + (hi[2] - lo[2]) * k], 4.0)));
    bolted(lo, hi, &bolts, Some(([ax, 0.0], r)))
}

/// Faccia di un blocco portautensile: dorso (+Y), fronte verso il mandrino (−Z) o quella verso −X.
#[derive(Clone, Copy)]
enum Side { Top, Front, Back }

/// Blocco smussato fra `lo` e `hi` con le viti a filo nelle loro lamature (faccia, posizione sulla faccia, raggio) e, attorno
/// all'utensile assiale (asse e raggio), la bussola.
fn bolted(lo: [f64; 3], hi: [f64; 3], bolts: &[(Side, [f64; 2], f64)], bush: Option<([f64; 2], f64)>) -> Mesh {
    use crate::tool_mesh as tm;
    let mut solid = tm::block(lo, hi, 2.0);
    let mut heads = Mesh::default();
    for &(side, p, r) in bolts {
        let (o, x, y, out) = match side {
            Side::Top => (Vec3::new(p[0], hi[1], p[1]), Vec3::new(0.0, 0.0, 1.0), Vec3::X, Vec3::new(0.0, 1.0, 0.0)),
            Side::Front => (Vec3::new(p[0], p[1], lo[2]), Vec3::new(0.0, 1.0, 0.0), Vec3::X, Vec3::new(0.0, 0.0, -1.0)),
            Side::Back => (Vec3::new(lo[0], p[0], p[1]), Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, 1.0, 0.0), Vec3::new(-1.0, 0.0, 0.0)),
        };
        solid = solid.difference(&tm::bore(o, x, y, out, r * 1.25, r * 1.1));
        tm::add(&mut heads, tm::placed(tm::screw(r, r * 0.95), o - out * r, x, y, out));
    }
    if let Some((c, r)) = bush {
        let (o, z) = (Vec3::new(c[0], c[1], lo[2]), Vec3::new(0.0, 0.0, -1.0));
        let (x, y) = (Vec3::new(0.0, 1.0, 0.0), Vec3::X);
        solid = solid.difference(&tm::bore(o, x, y, z, r + 8.0, 2.0).difference(&tm::bore(o, x, y, z, r + 5.0, 3.0)));
    }
    let mut mesh = tm::meshed(&solid);
    tm::add(&mut mesh, heads);
    mesh
}

/// L'utensile a sé: `up` mette il portautensile da tornio lungo +Z (slittone del tornio verticale) invece che lungo +X,
/// `cone` disegna anche il cono che sulla macchina sta dentro il mandrino.
pub(crate) fn tool_scene(t: &Tool, v: &ViewSettings, pal: &Pal, up: bool, cone: bool) -> Scene {
    let mut scene = Scene { transparent: true, radius: 400.0, ..Default::default() };
    if !v.show_tool { return scene; }
    if t.insert.is_some() {
        for p in crate::tool_mesh::turning(t, up).into_iter().take(if v.show_holder { 3 } else { 1 }) { add_part(&mut scene, p.mesh, p.look, v, pal); }
        return scene;
    }
    for p in crate::tool_mesh::rotating(t, v.show_holder, v.simple_tool, cone) { add_part(&mut scene, p.mesh, p.look, v, pal); }
    scene
}

/// Il colore di un materiale dell'utensile. Provate anche le finiture metalliche del renderer (`SceneMesh::finish`): qui
/// scuriscono tutto e le gole si leggono peggio, quindi la luce è quella della macchina.
fn look(l: Look, dark: bool) -> u32 {
    match l {
        Look::Carbide => 0xdcae52,
        Look::Hss => 0xdcc68a,
        Look::Insert => 0xeab83c,
        Look::Steel => 0xccd2d9,
        Look::Burnished => if dark { 0x76828f } else { 0x586370 },
        Look::Screw => 0x3b4148,
    }
}

/// Una parte dell'utensile nella scena, con i suoi spigoli.
fn add_part(scene: &mut Scene, mesh: Mesh, l: Look, v: &ViewSettings, pal: &Pal) {
    let edges = mesh.edges.clone();
    let mut m = SceneMesh::solid(Arc::new(mesh), rgb(look(l, pal.dark)));
    if v.tool_transparent { m.opacity = 0.3; }
    let glass = m.glass();
    scene.meshes.push(m);
    scene.lines.extend(edges.into_iter().map(|e| edge_line(e, glass)));
}

/// L'icona di un utensile per le liste, disegnata fuori schermo su fondo trasparente (RGBA): il gambo sfuma verso destra.
pub(crate) fn tool_icon_picture(gpu: &solidcraft_viewport_gpu::capture::Headless, t: &Tool, pal: &Pal, w: u32, h: u32) -> Result<Vec<u8>, String> {
    let (scene, cam) = tool_view(t, pal, f64::from(w) / f64::from(h), true);
    let (mut rgba, _) = gpu.rgba(&scene, &cam, w, h)?;
    for (i, a) in rgba.iter_mut().skip(3).step_by(4).enumerate() {
        let x = (i as u32 % w) as f32 / w as f32;
        *a = (f32::from(*a) * ((1.0 - x) / 0.25).min(1.0)) as u8;
    }
    Ok(rgba)
}

/// La sagoma di rivoluzione di un utensile che gira, quella del motore, per gli urti contro la macchina (le gole e le
/// tacche ferme del disegno lascerebbero passare un contatto): la parte che taglia e, a sé, collo, gambo e portautensile.
pub(crate) fn tool_envelope(t: &Tool) -> [Mesh; 2] {
    let (mut cutter, mut out) = (Mesh::default(), Mesh::default());
    lathe(&mut cutter, &tool_profile(t), 0.0, 48);
    let (neck_r, z0) = tm_nc::tools::neck_of(t);
    let neck = t.shoulder_length - z0;
    if neck > 0.01 { lathe(&mut out, &[(0.0, 0.0), (neck_r, 0.0), (neck_r, neck), (0.0, neck)], z0, 40); }
    let shaft = (t.stickout - t.shoulder_length).max(0.0);
    let sr = tm_nc::tools::shank_radius(t);
    if shaft > 0.01 { lathe(&mut out, &[(0.0, 0.0), (sr, 0.0), (sr, shaft), (0.0, shaft)], t.shoulder_length, 40); }
    let mut z = t.stickout;
    for s in &holder_by_id(Some(&t.holder_id)).segments {
        lathe(&mut out, &[(0.0, 0.0), (s.d1 / 2.0, 0.0), (s.d2 / 2.0, s.h), (0.0, s.h)], z, 48);
        z += s.h;
    }
    [cutter, out]
}

/// Posa dell'utensile: punta nel pezzo e, con assi rotativi, asse inclinato (`toolPoseAt`). Matrice per colonne.
fn tool_pose(s: &Session, index: usize, p: [f64; 3]) -> [[f32; 4]; 4] {
    let m = &s.program.moves[index];
    if s.kin.axes.is_empty() && !m.modal.radial() {
        return [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [p[0] as f32, p[1] as f32, p[2] as f32, 1.0]];
    }
    let rot = s.rot_at(index);
    let tip = if s.kin.joint { move_tip(&s.kin.cfg, m, p, rot) } else { p };
    // Tornio, utensile motorizzato radiale: punta verso l'asse del pezzo, girato di C.
    let z = v3(if m.modal.radial() { tm_nc::kinematics::radial_axis(rot) } else { tool_axis(rot) });
    let z = z * (1.0 / len3(z).max(1e-12));
    // Radiale: +X del disegno lungo −Z del pezzo, così il portautensile (non simmetrico) resta verso la torretta con C.
    if m.modal.radial() {
        let y = cross3(Vec3::new(0.0, 0.0, 1.0), z);
        let f = |c: Vec3| [c.x as f32, c.y as f32, c.z as f32, 0.0];
        return [[0.0, 0.0, -1.0, 0.0], f(y * (1.0 / len3(y).max(1e-12))), f(z), [tip[0] as f32, tip[1] as f32, tip[2] as f32, 1.0]];
    }
    // Rotazione minima da +Z all'asse (`setFromUnitVectors`).
    let k = cross3(Vec3::new(0.0, 0.0, 1.0), z);
    let (c, sn) = (z.z, len3(k));
    let cols = if sn < 1e-12 {
        if c > 0.0 { [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] } else { [[1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, -1.0]] }
    } else {
        let k = k * (1.0 / sn);
        let col = |e: Vec3| e * c + cross3(k, e) * sn + k * ((k.x * e.x + k.y * e.y + k.z * e.z) * (1.0 - c));
        let (a, b, d) = (col(Vec3::new(1.0, 0.0, 0.0)), col(Vec3::new(0.0, 1.0, 0.0)), col(Vec3::new(0.0, 0.0, 1.0)));
        [[a.x, a.y, a.z], [b.x, b.y, b.z], [d.x, d.y, d.z]]
    };
    let f = |c: [f64; 3]| [c[0] as f32, c[1] as f32, c[2] as f32, 0.0];
    [f(cols[0]), f(cols[1]), f(cols[2]), [tip[0] as f32, tip[1] as f32, tip[2] as f32, 1.0]]
}

/// Un parallelepipedo: sei facce piane con le loro normali e i dodici spigoli.
pub(crate) fn box_mesh(lo: [f64; 3], hi: [f64; 3]) -> Mesh {
    let p = |x: usize, y: usize, z: usize| Vec3::new([lo[0], hi[0]][x], [lo[1], hi[1]][y], [lo[2], hi[2]][z]);
    // Ogni faccia: normale e i quattro angoli in senso antiorario visti da fuori.
    let faces: [(Vec3, [(usize, usize, usize); 4]); 6] = [
        (Vec3::new(0.0, 0.0, 1.0), [(0, 0, 1), (1, 0, 1), (1, 1, 1), (0, 1, 1)]),
        (Vec3::new(0.0, 0.0, -1.0), [(0, 0, 0), (0, 1, 0), (1, 1, 0), (1, 0, 0)]),
        (Vec3::new(0.0, -1.0, 0.0), [(0, 0, 0), (1, 0, 0), (1, 0, 1), (0, 0, 1)]),
        (Vec3::new(0.0, 1.0, 0.0), [(0, 1, 0), (0, 1, 1), (1, 1, 1), (1, 1, 0)]),
        (Vec3::new(1.0, 0.0, 0.0), [(1, 0, 0), (1, 1, 0), (1, 1, 1), (1, 0, 1)]),
        (Vec3::new(-1.0, 0.0, 0.0), [(0, 0, 0), (0, 0, 1), (0, 1, 1), (0, 1, 0)]),
    ];
    let mut mesh = Mesh::default();
    for (f, (n, corners)) in faces.iter().enumerate() {
        let base = mesh.positions.len() as u32;
        for &(x, y, z) in corners {
            mesh.positions.push(p(x, y, z));
            mesh.normals.push(*n);
        }
        mesh.push_triangle([base, base + 1, base + 2], f as u32);
        mesh.push_triangle([base, base + 2, base + 3], f as u32);
    }
    for (a, b) in box_edges(lo, hi) {
        mesh.edges.push(vec![a, b]);
    }
    mesh
}

/// I parametri di un fotogramma, come `capture::frame_with_slot` di Solidcraft per una scena
/// senza sezione né analisi.
pub(crate) fn frame(cam: &Camera, size_px: [f32; 2], key: u64, slot: SceneSlot, radius: f64) -> Frame {
    use solidcraft_viewport_gpu::view as v;
    let empty = || Arc::new(Mutex::new(None));
    let eye = cam.eye();
    let back = cam.back();
    Frame {
        product_lights: None,
        product: false,
        upload_error: None,
        key,
        slot,
        sketch_key: 0,
        sketch_slot: empty(),
        hl_key: key,
        hl_slot: Arc::new(Mutex::new(Some(Default::default()))),
        pv_key: 0,
        pv_slot: empty(),
        // Il livello di anteprima del renderer è unico per tutte le viste: chi non ne ha uno lo nasconde, o vedrebbe quello della vista principale.
        pv_hide: true,
        preview_bounds: None,
        view_proj: cam.view_proj(f64::from(size_px[0]) / f64::from(size_px[1].max(1.0)), radius.max(1.0)).to_f32(),
        turned_depth: None,
        back: [back.x as f32, back.y as f32, back.z as f32],
        size_px,
        clip: v::clip_planes(&[]),
        clip_hatch: v::clip_hatches(&[]),
        cap: [214.0 / 255.0, 128.0 / 255.0, 72.0 / 255.0, 1.0],
        images: Vec::new(),
        clouds: Vec::new(),
        analysis: v::analysis_uniform(None, None),
        analysis_colors: [0.0; 36],
        access: None,
        outline: true,
        eye: [eye.x as f32, eye.y as f32, eye.z as f32, if cam.fov > 0.0 { 1.0 } else { 0.0 }],
        // Ombre di contatto larghe sempre uguali sullo schermo: qualche millimetro sul pezzo, un palmo sulla macchina intera.
        ao_radius: (cam.half_height() * 0.08) as f32,
        ao_samples: v::AO_SAMPLES,
        occlusion: false,
        edge_px: v::EDGE_PX,
        sky: [0.0, 0.0, 1.0, 6.0],
        ssaa: 1.0,
        hover_tint: [0.0; 3],
        selection_all: false,
        hover_body: None,
        selection_tint: [0.0; 3],
        hatch: Default::default(),
        moving: None,
        motions: Default::default(),
        ground: None,
    }
}

// ================= Cubo di orientamento =================

/// Le facce del cubo come in Workspace.tsx: vista, etichetta, assi u e v della faccia, normale.
const FACES: [(StandardView, &str, [f32; 3], [f32; 3], [f32; 3]); 6] = [
    (StandardView::Top, tm_nc::tk!("ALTO##vista"), [1.0, 0.0, 0.0], [0.0, -1.0, 0.0], [0.0, 0.0, 1.0]),
    (StandardView::Bottom, tm_nc::tk!("BASSO##vista"), [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, -1.0]),
    (StandardView::Front, tm_nc::tk!("FRONTE##vista"), [1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, -1.0, 0.0]),
    (StandardView::Back, tm_nc::tk!("RETRO##vista"), [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]),
    (StandardView::Right, tm_nc::tk!("DESTRA##vista"), [0.0, 1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]),
    (StandardView::Left, tm_nc::tk!("SINISTRA##vista"), [0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [-1.0, 0.0, 0.0]),
];
const HALF: f32 = 29.0;

fn dot(a: [f32; 3], b: Vec3) -> f32 {
    a[0] * b.x as f32 + a[1] * b.y as f32 + a[2] * b.z as f32
}

/// Il cubo nel riquadro di 104 punti in alto a destra della vista (`.viewcube`), in proiezione
/// ortogonale come lo disegna il CSS 3D. Restituisce la vista scelta con un clic.
pub fn view_cube(ui: &mut Ui, cx: &Cx, cam: &Camera, area: Rect) -> Option<StandardView> {
    let box_rect = Rect::from_min_size(pos2(area.right() - 12.0 - 104.0, area.top() + 10.0), vec2(104.0, 104.0));
    let c = box_rect.center();
    let (r, u, b) = cam.basis();
    // Punto del cubo (coordinate mondo) → schermo: x lungo la destra della camera, y verso il basso.
    let screen = |w: [f32; 3]| pos2(c.x + dot(w, r), c.y - dot(w, u));
    let hover_pos = ui.input(|i| i.pointer.hover_pos());
    let clicked = ui.input(|i| i.pointer.primary_clicked());
    let painter = ui.painter_at(box_rect.expand(4.0));
    let mut visible: Vec<_> = FACES.iter().filter(|f| dot(f.4, b) > 1e-3).collect();
    visible.sort_by(|a, z| dot(a.4, b).total_cmp(&dot(z.4, b)));
    let mut chosen = None;
    let mut over_face = None;
    for f in visible.iter().rev() {
        let outline = face_outline(f.2, f.3, f.4).iter().map(|&w| screen(w)).collect::<Vec<_>>();
        if hover_pos.is_some_and(|p| inside(&outline, p)) {
            over_face = Some(f.0);
            break;
        }
    }
    for f in &visible {
        let outline: Vec<Pos2> = face_outline(f.2, f.3, f.4).iter().map(|&w| screen(w)).collect();
        let hot = over_face == Some(f.0);
        let fill = if hot { mix(cx.pal.accent, cx.pal.bg_elevated, 0.30) } else { cx.pal.bg_elevated.gamma_multiply(0.86) };
        painter.add(egui::Shape::convex_polygon(outline.clone(), fill, Stroke::NONE));
        painter.add(egui::Shape::closed_line(outline, Stroke::new(1.0, cx.pal.sep_strong)));
        let centre = screen([f.4[0] * HALF, f.4[1] * HALF, f.4[2] * HALF]);
        // Le colonne della trasformazione della faccia sullo schermo: dove vanno x e y del testo.
        let ax = screen(f.2) - screen([0.0; 3]);
        let ay = screen(f.3) - screen([0.0; 3]);
        face_label(&painter, tm_nc::i18n::tr(f.1), centre, ax, ay, if hot { cx.pal.text } else { cx.pal.text2 });
    }
    if clicked {
        chosen = over_face;
    }
    // Il bottone «Vista iniziale» compare passando sul cubo.
    let home = Rect::from_min_size(box_rect.min + vec2(2.0, 2.0), vec2(22.0, 22.0));
    if hover_pos.is_some_and(|p| box_rect.contains(p)) {
        let hot = hover_pos.is_some_and(|p| home.contains(p));
        if hot {
            painter.rect_filled(home, 6.0, cx.pal.fill);
        }
        cx.icons.paint(&painter, "home", home.center(), 14.0, if hot { cx.pal.text } else { cx.pal.text3 });
        if hot && clicked {
            chosen = Some(StandardView::Iso);
        }
    }
    chosen
}

/// Il contorno di una faccia di 58×58 con angoli arrotondati di 7 (`.vc-face`), in coordinate mondo.
fn face_outline(u: [f32; 3], v: [f32; 3], n: [f32; 3]) -> Vec<[f32; 3]> {
    const R: f32 = 7.0;
    let mut out = Vec::new();
    for (cx, cy, a0) in [(HALF - R, HALF - R, 0.0f32), (-(HALF - R), HALF - R, 90.0), (-(HALF - R), -(HALF - R), 180.0), (HALF - R, -(HALF - R), 270.0)] {
        for k in 0..=4 {
            let a = (a0 + k as f32 * 22.5).to_radians();
            let (x, y) = (cx + R * a.cos(), cy + R * a.sin());
            out.push([0, 1, 2].map(|i| u[i] * x + v[i] * y + n[i] * HALF));
        }
    }
    out
}

fn inside(poly: &[Pos2], p: Pos2) -> bool {
    let mut odd = false;
    let mut j = poly.len() - 1;
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[j]);
        if (a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x {
            odd = !odd;
        }
        j = i;
    }
    odd
}

/// L'etichetta di una faccia (`font: 600 9.5px`, spaziatura 0.04em), deformata come la faccia:
/// il testo è tassellato e i suoi vertici passano per la trasformazione della faccia.
fn face_label(painter: &egui::Painter, text: &str, centre: Pos2, ax: egui::Vec2, ay: egui::Vec2, color: Color32) {
    let ctx = painter.ctx();
    let mut job = egui::text::LayoutJob::single_section(text.to_owned(), egui::TextFormat { font_id: font(9.5, 600), color, extra_letter_spacing: 0.38, ..Default::default() });
    job.halign = egui::Align::Center;
    let galley = ctx.fonts_mut(|f| f.layout_job(job));
    let size = galley.size();
    let origin = pos2(0.0, -size.y / 2.0);
    // Una parola lunga in un'altra lingua si stringe per stare nella faccia.
    let k = ((2.0 * HALF - 4.0) / size.x.max(1.0)).min(1.0);
    let shape = egui::epaint::TextShape::new(origin, galley, color);
    let mut mesh = EguiMesh::default();
    let tex_size = ctx.fonts(|f| f.font_image_size());
    let mut tess = egui::epaint::Tessellator::new(ctx.pixels_per_point(), Default::default(), tex_size, Vec::new());
    tess.tessellate_text(&shape, &mut mesh);
    for v in &mut mesh.vertices {
        let (x, y) = (v.pos.x * k, v.pos.y * k);
        v.pos = centre + ax * x + ay * y;
    }
    painter.add(mesh);
}

fn len3(v: Vec3) -> f64 { (v.x * v.x + v.y * v.y + v.z * v.z).sqrt() }
fn cross3(a: Vec3, b: Vec3) -> Vec3 { Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x) }


#[cfg(test)]
mod tests {
    use super::*;

    /// Prisma retto a `n` lati di raggio `r` e altezza `h`, chiuso, come mesh di un STL.
    fn prism(n: usize, r: f64, h: f64) -> tm_nc::models::Mesh {
        let at = |i: usize, z: f64| { let a = std::f64::consts::TAU * (i % n) as f64 / n as f64; [r * a.cos(), r * a.sin(), z] };
        let mut p: Vec<[f64; 3]> = vec![];
        for i in 0..n {
            p.extend([at(i, 0.0), at(i + 1, 0.0), at(i + 1, h), at(i, 0.0), at(i + 1, h), at(i, h)]);
            p.extend([[0.0, 0.0, h], at(i, h), at(i + 1, h), [0.0, 0.0, 0.0], at(i + 1, 0.0), at(i, 0.0)]);
        }
        tm_nc::models::Mesh { positions: p.iter().flatten().map(|&x| x as f32).collect(), indices: None, normals: None, slack: None }
    }

    /// Un refuso in una quota (migliaia di chilometri) o mille rapidi da 50 m restano pochi trattini, e il ciclo finisce.
    #[test]
    fn long_rapids_have_few_dashes() {
        let dashes = |len: f64, times: usize| {
            let mut out = vec![];
            let mut d = 0.0;
            for _ in 0..times { d = dashed_from(&mut out, &[Vec3::ZERO, Vec3::new(len, 0.0, 0.0)], 1.2, 1.2, rgb(0), 1.0, d, len * times as f64); }
            out.len()
        };
        assert!((100..=101).contains(&dashes(240.0, 1)));
        assert!((1..210_000).contains(&dashes(5e12, 1)) && (1000..210_000).contains(&dashes(50_000.0, 4000)), "{} {}", dashes(5e12, 1), dashes(50_000.0, 4000));
    }

    /// Un cilindro a 48 lati è liscio e ha solo i due cerchi; un prisma a 18 facce larghe 100 mm (20° l'una dall'altra)
    /// resta sfaccettato con tutti gli spigoli; una vite piccola non ne ha.
    #[test]
    fn curves_are_smooth_and_flat_faces_stay_sharp() {
        let radial = |m: &Mesh| -> Vec<f64> { m.positions.iter().zip(&m.normals).filter(|(_, n)| n.z.abs() < 0.5).map(|(p, n)| (p.x * n.x + p.y * n.y) / p.x.hypot(p.y)).collect() };
        let round = smooth_mesh(&prism(48, 40.0, 100.0));
        assert!(radial(&round).iter().all(|&c| c > 0.9995));
        assert_eq!(round.edges.len(), 96);
        let faces = smooth_mesh(&prism(18, 288.0, 600.0));
        assert!(radial(&faces).iter().all(|&c| c < 0.99));
        assert_eq!(faces.edges.len(), 54);
        assert!(smooth_mesh(&prism(24, 3.0, 5.0)).edges.is_empty());
    }

    /// Il mandrino che gira porta con sé autocentrante e griffe dell'app dello stesso angolo, non il bancale né gli utensili;
    /// nella pausa del cambio utensile di una fresa la testa sale e a metà l'utensile nuovo prende il posto del vecchio,
    /// con il naso fermo dov'era alla fine.
    #[test]
    fn spindle_turns_and_tool_change_lifts() {
        let mut s = crate::session::Session::new(crate::store::temp_store("spin"));
        let row = |m: &Motions, slot: u32| m.of(slot);
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "cflange").unwrap());
        let p = s.package.clone().unwrap();
        let m = load_machine(&p, p.machine.package.as_deref().unwrap()).unwrap();
        let id = columns(&Xf::ID);
        let axes = s.axes_at(0.0).unwrap();
        let turned = |spin: f64, tool: f64| Motions::new(machine_motions(&m, &p, axes, 1.0, s.setup.g54, id, &[(1.0, [0.0; 3], false)], &[], &[], 0, spin, tool));
        let at = |spin: f64| turned(spin, 0.0);
        let slot = |name: &str| MACHINE_SLOT + m.links.iter().position(|l| l.0 == name).unwrap() as u32;
        let (still, quarter) = (at(0.0), at(std::f64::consts::FRAC_PI_2));
        assert_eq!(row(&still, slot("base_link")), row(&quarter, slot("base_link")));
        assert_eq!(row(&still, TOOL_SLOT), row(&quarter, TOOL_SLOT));
        assert!((row(&quarter, JAWS_SLOT)[0][1] + 1.0).abs() < 1e-6);
        // La testa motorizzata gira l'utensile in uso, non il suo blocco né il pezzo.
        let live = turned(0.0, 1.0);
        assert!(row(&live, TOOL_SLOT) != row(&still, TOOL_SLOT) && row(&live, BLOCK_SLOT) == row(&still, BLOCK_SLOT) && row(&live, JAWS_SLOT) == row(&still, JAWS_SLOT));
        // Un bareno che sporge 80 mm oltre il posto del disegno: la punta è 80 mm più vicina al mandrino del suo blocco.
        let long = Motions::new(machine_motions(&m, &p, axes, 1.0, s.setup.g54, id, &[(1.0, [0.0, 0.0, 80.0], false)], &[], &[], 0, 0.0, 0.0));
        assert!(row(&long, BLOCK_SLOT) == row(&still, BLOCK_SLOT) && (row(&long, BLOCK_SLOT)[2][3] - row(&long, TOOL_SLOT)[2][3] - 80.0).abs() < 1e-3);
        // Un quarto di giro attorno a Z del pezzo: la riga X di prima è la riga Y di adesso.
        let (a, b) = (row(&still, slot("spindle")), row(&quarter, slot("spindle")));
        assert!((0..4).all(|k| (a[0][k] - b[1][k]).abs() < 1e-3 && (a[2][k] - b[2][k]).abs() < 1e-3), "{a:?} {b:?}");

        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "plate").unwrap());
        let start = s.program.operations[1].t0 - s.program.change_time;
        assert_eq!(s.tool_change(start - 0.01), None);
        assert!(s.tool_change(start + s.program.change_time / 2.0).is_some_and(|(k, f)| k == 1 && (f - 0.5).abs() < 1e-6));
        assert_eq!(s.tool_change(s.program.operations[1].t0), None);
    }

    /// Durante la riproduzione gira la fresa (con M3 oraria vista dal mandrino) o, sul tornio, il pezzo e non l'utensile; in
    /// una testa motorizzata il contrario. In pausa tutto resta dov'è.
    #[test]
    fn playing_turns_the_right_spindle() {
        let pal = crate::theme::light();
        let after = |sample: &str, tool: f64, playing: bool, live: bool| {
            let mut s = crate::session::Session::new(crate::store::temp_store(&format!("gira-{sample}-{tool}-{playing}-{live}")));
            s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == sample).unwrap());
            let op = s.program.operations.iter().find(|o| s.program.tools[o.tool].hint.num == tool).unwrap().clone();
            s.set_time((op.t0 + op.t1) / 2.0);
            s.playing = playing;
            // Sul tornio la vista aspetta il grezzo pronto, che a computer carico è ancora all'operazione di prima.
            s.sim = None;
            if live { for m in &mut s.program.moves { m.modal = Arc::new(tm_nc::gcode::Modal { live, ..(*m.modal).clone() }); } }
            let mut v = View3d::new(false);
            for now in [1.0, 1.05] { v.sync(&s, &ViewSettings { show_machine: false, ..Default::default() }, &pal, now); }
            (v.spin, v.tool_spin, v.motions.of(TOOL_SLOT + op.tool as u32)[0][1])
        };
        // Il primo fotogramma conta il massimo, 0,1 s; il secondo 0,05 s.
        let step = 0.15 * 1.2 * std::f64::consts::TAU;
        let near = |a: f64, b: f64| (a - b).abs() < 1e-6;
        let (work, tool, row) = after("plate", 2.0, true, false);
        assert!(work == 0.0 && near(tool, std::f64::consts::TAU - step) && near(f64::from(row), step.sin()), "{work} {tool} {row}");
        assert_eq!(after("plate", 2.0, false, false), (0.0, 0.0, 0.0));
        // L'inserto non gira neanche se il programma ha già dato una C (testa motorizzata) prima di M3.
        for live in [false, true] {
            let (work, tool, _) = after("cflange", 1.0, true, live);
            assert!(near(work, step) && tool == 0.0, "{live}: {work} {tool}");
        }
        let (work, tool, _) = after("cflange", 6.0, true, false);
        assert!(work == 0.0 && near(tool, std::f64::consts::TAU - step), "{work} {tool}");
    }

    /// Parte ferma e coda insieme sono il percorso intero, andando avanti, indietro e cambiando operazione, e la coda resta
    /// corta.
    #[test]
    fn done_path_in_two_parts() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("percorso-in-due"));
        let mut text = String::from("G21 G90\nT1 M6\nS1000 M3\nG0 X0 Y0 Z5\n");
        for k in 0..6000 {
            if k == 3000 { text += "G0 Z5\nT2 M6\nS1000 M3\n"; }
            text += &if k % 7 == 0 { format!("G0 X{} Y{} Z5\n", k % 50, k % 9) } else { format!("G1 X{} Y{} Z-1 F500\n", k % 50, k % 11) };
        }
        s.open_program(text, "percorso.nc".into(), None, None);
        let pieces = |lines: &[SceneLine]| -> Vec<[[u64; 3]; 2]> {
            lines.iter().flat_map(|l| l.points.windows(2).map(|w| [w[0], w[1]].map(|q| [q.x, q.y, q.z].map(f64::to_bits)))).collect()
        };
        let n = s.program.moves.len();
        for mode in [PathMode::All, PathMode::Operation] {
            let v = ViewSettings { path_mode: mode, show_stock: false, ..Default::default() };
            let mut view = View3d::new(false);
            for index in [10, 900, 1500, 1600, 2900, n / 2 + 5, n - 1, n - 2, n / 2 + 900, 1700, 400, 0, n - 1] {
                let first = if mode == PathMode::Operation { s.program.operations[operation_at(&s.program, index)].start_move } else { 0 };
                view.fix_path(&s, &v, &pal, first, index);
                assert!(first <= view.fixed_end && view.fixed_end <= index && index - view.fixed_end <= 1010, "{index} {}", view.fixed_end);
                let part = |a: usize, b: usize, last: Option<f64>| { let mut out = vec![]; path_lines(&mut out, &s, a..b, last, 1.0, true); pieces(&out) };
                assert_eq!([part(first, view.fixed_end, None), part(view.fixed_end, index + 1, Some(0.5))].concat(), part(first, index + 1, Some(0.5)), "{index}");
            }
        }
    }

    /// Dal punto dello schermo al movimento e alla sua parte: vista iso e dall'alto, tavola girata, rapidi spenti, linee
    /// sotto il grezzo, clic lontano.
    #[test]
    fn click_finds_the_move() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("clic-sul-percorso"));
        let rect = Rect::from_min_size(pos2(40.0, 30.0), vec2(900.0, 600.0));
        let mut v = ViewSettings { show_stock: false, show_tool: false, show_fixture: false, ..Default::default() };
        let on_screen = |view: &View3d, s: &Session, k: usize, f: f64| {
            let c = view.view_proj(1.5, 1.0).apply(*move_points(s, k, f).unwrap().0.last().unwrap());
            pos2(rect.left() + ((c[0] / c[3] + 1.0) / 2.0) as f32 * rect.width(), rect.top() + ((1.0 - c[1] / c[3]) / 2.0) as f32 * rect.height())
        };
        s.open_program("G21 G90\nT1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 Z-2 F500\nG1 X60 Y3\nG1 X55 Y40\nG1 X7 Y30\nG0 Z5\nG0 X90 Y50\n".into(), "clic.nc".into(), None, None);
        let cuts: Vec<usize> = (0..s.program.moves.len()).filter(|&k| s.program.moves[k].kind != 3 && s.program.moves[k].z1 < 0.0 && s.program.moves[k].z0 < 0.0).collect();
        assert_eq!(cuts.len(), 3);
        for side in [StandardView::Iso, StandardView::Top] {
            let mut view = View3d::new(false);
            view.sync(&s, &v, &pal, 1.0);
            view.cam.set_view(side);
            for &k in &cuts {
                let at = on_screen(&view, &s, k, 0.37) + vec2(1.0, -1.0);
                let (m, f) = view.path_at(&s, &v, &pal, rect, at).unwrap();
                assert!(m == k && (f - 0.37).abs() < 0.02, "{side:?} {k}: {m} {f}");
            }
            let (rapid, cut) = (on_screen(&view, &s, s.program.moves.len() - 1, 0.8), on_screen(&view, &s, cuts[0], 0.5));
            assert!(view.path_at(&s, &v, &pal, rect, rapid).is_some() && view.path_at(&s, &v, &pal, rect, rect.min).is_none());
            assert!(view.path_at(&s, &ViewSettings { show_rapids: false, ..v }, &pal, rect, rapid).is_none());
            assert!(view.path_at(&s, &ViewSettings { path_mode: PathMode::Done, ..v }, &pal, rect, cut).is_none());
            // Il taglio non ancora fatto sta dentro il grezzo pieno.
            assert!(view.path_at(&s, &ViewSettings { show_stock: true, ..v }, &pal, rect, cut).is_none());
            assert!(view.path_at(&s, &ViewSettings { show_stock: true, stock_transparent: true, ..v }, &pal, rect, cut).is_some());
        }
        // Asse A girato a metà programma: linee sovrapposte, conta che il punto trovato sia quello sotto il cursore.
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "four").unwrap());
        s.set_time(s.program.stats.total_time * 0.6);
        v.show_machine = false;
        let mut view = View3d::new(false);
        view.sync(&s, &v, &pal, 1.0);
        let mut turned = 0;
        for k in (0..s.program.moves.len()).step_by(7).filter(|&k| s.program.moves[k].t1 > s.program.moves[k].t0 && move_points(&s, k, 1.0).is_some()) {
            let at = on_screen(&view, &s, k, 0.4);
            let (m, f) = view.path_at(&s, &v, &pal, rect, at).unwrap();
            let gap = on_screen(&view, &s, m, f).distance(at);
            assert!(gap < 1.0, "{k}: {m} {f} a {gap}");
            turned += usize::from(s.program.moves[k].rotary);
        }
        assert!(turned > 0);
    }

    /// Il punto sotto il cursore: su una faccia nota (anche con la tavola girata), il vertice se è vicino, il fondo di una
    /// tasca a metà programma come lo chiede l'app, la faccia tagliata con la sezione.
    #[test]
    fn click_finds_the_point() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("clic-sul-punto"));
        let rect = Rect::from_min_size(pos2(40.0, 30.0), vec2(900.0, 600.0));
        let v = ViewSettings { show_machine: false, show_tool: false, show_holder: false, ..Default::default() };
        let ready = |s: &Session| {
            let (sim, since) = (s.sim.as_ref().unwrap(), std::time::Instant::now());
            sim.request(s.time, false, true);
            while sim.shown_time() != s.time { assert!(since.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(5)); }
        };
        let at = |view: &View3d, s: &Session, p: [f64; 3]| view.point_at(s, &v, &pal, rect, view.on_screen(rect, p).unwrap());
        let close = |a: [f64; 3], b: [f64; 3]| (0..3).all(|k| (a[k] - b[k]).abs() < 1e-3);
        // Quarto asse con A girato: chi guarda vede la faccia a Y minima del grezzo, i punti sono nel sistema del pezzo.
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "four").unwrap());
        let k = s.program.moves.iter().position(|m| m.rotary).unwrap();
        s.set_time((s.program.moves[k].t0 + s.program.moves[k].t1) / 2.0);
        ready(&s);
        let mut view = View3d::new(false);
        view.sync(&s, &v, &pal, 1.0);
        assert!(view.display.r != Xf::ID.r);
        for (x, z) in [(-20.0, -15.0), (10.0, 5.0), (25.0, -10.0), (50.0, 15.0), (70.0, 0.0)] {
            let face = [x, s.stock.min[1], z];
            let (p, corner, _) = view.point_at(&s, &ViewSettings { show_fixture: false, ..v }, &pal, rect, view.on_screen(rect, face).unwrap()).unwrap();
            assert!(!corner && close(p, face), "{face:?} {p:?} {corner}");
        }

        // Tasca profonda 6 a metà programma.
        s.open_program("(STOCK MIN X-15. Y-15. Z-20. MAX X55. Y35. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X0. Y0. Z5.\nG1 Z-6. F500.\nX40.\nY16.\nX0.\nY0.\nY8.\nX40.\nG0 Z50.\nX0. Y0.\nG1 Z-1. F100.\nG0 Z50.\n".into(), "tasca.nc".into(), None, None);
        let (top, hi) = (s.stock.max[2], s.stock.max);
        for side in [StandardView::Iso, StandardView::Top] {
            s.set_time(0.0);
            ready(&s);
            let mut view = View3d::new(false);
            view.sync(&s, &v, &pal, 1.0);
            view.cam.set_view(side);
            view.cam.fit_aspect(&view.framed, 1.5);
            let face = [20.0, 10.0, top];
            let (p, corner, _) = at(&view, &s, face).unwrap();
            assert!(!corner && close(p, face), "{side:?} {p:?}");
            // Un vertice: a pochi punti lo prende esatto, oltre no.
            let v0 = [hi[0], s.stock.min[1], top];
            let (c, mid) = (view.on_screen(rect, v0).unwrap(), view.on_screen(rect, face).unwrap());
            let step = (mid - c).normalized();
            assert_eq!(view.point_at(&s, &v, &pal, rect, c + step * 8.0), Some((v0, true, Picked::Stock)), "{side:?}");
            assert!(!view.point_at(&s, &v, &pal, rect, c + step * 14.0).unwrap().1);
            // La misura del lato di 70.
            let [a, b] = [[s.stock.min[0], v0[1], top], v0].map(|q| { let c = view.on_screen(rect, q).unwrap(); view.point_at(&s, &v, &pal, rect, c + (mid - c).normalized() * 5.0).unwrap() });
            assert_eq!(crate::windows::measure_text(a, b, false), "≈ Distanza 70,00 mm\nΔX 70,00 · ΔY 0,00 · ΔZ 0,00", "{side:?}");
            assert!(view.point_at(&s, &v, &pal, rect, rect.min).is_none());
            // A tasca finita il fondo; la superficie è quella per la scheda grafica.
            s.set_time(s.program.stats.total_time * 0.6);
            ready(&s);
            // Il fondo è diviso in triangoli: i loro vertici non contano, il punto è quello sotto il cursore.
            let floor = [20.0, 10.0, -6.0];
            let (p, corner, _) = at(&view, &s, floor).unwrap();
            assert!(s.sim.as_ref().unwrap().shown().1.unwrap().checkpoint.is_some() && !corner && close(p, floor), "{side:?} {p:?} {corner}");
            // La profondità programmata, Z-6.
            let rim = at(&view, &s, [-10.0, 10.0, top]).unwrap();
            assert!(crate::windows::measure_text(rim, at(&view, &s, floor).unwrap(), false).ends_with(" · ΔZ −6,00"), "{side:?}");
            // Ovunque si clicchi, i vertici sono solo quelli veri (agli estremi dei lati diritti, sul fondo e in alto) e si vedono.
            let mut corners = 0;
            for (i, j) in (0..150).flat_map(|i| (0..100).map(move |j| (i, j))) {
                let Some((q, true, _)) = view.point_at(&s, &v, &pal, rect, rect.min + vec2(i as f32 * 6.0 + 1.0, j as f32 * 6.0 + 1.0)) else { continue };
                corners += 1;
                let out = |k: usize, hi: f64| (-q[k]).max(q[k] - hi);
                let (x, y) = (out(0, 40.0), out(1, 16.0));
                let stock = (0..3).all(|k| q[k] == s.stock.min[k] || q[k] == s.stock.max[k]);
                assert!(stock || (x > -1e-3 && y > -1e-3 && (x.max(0.0).hypot(y.max(0.0)) - 5.0).abs() < 0.1 && (q[2] == top || (q[2] + 6.0).abs() < 1e-3)), "{side:?} {q:?}");
                // Coperto: attorno a lui, dovunque si guardi, c'è qualcosa almeno 1 mm davanti.
                let c = view.on_screen(rect, q).unwrap();
                let covered = (0..9).all(|k| {
                    let (o, d) = view.ray(rect, c + egui::Vec2::angled(k as f32 * 0.7) * if k == 0 { 0.0 } else { 1.5 });
                    view.first_hit(&s, &v, &pal, o, d, true).is_some_and(|h| (v3(q) - v3(h.1)).dot(v3(d)) > 1.0)
                });
                assert!(!covered, "{side:?} {q:?}");
            }
            assert!(corners > 20, "{side:?} {corners}");
        }
        // Sezione: la metà davanti non si clicca; dentro il pezzo la faccia tagliata, nella tasca la parete di là dal piano.
        let mut view = View3d::new(false);
        let cut = ViewSettings { section: true, ..v };
        view.sync(&s, &cut, &pal, 1.0);
        view.cam.set_view(StandardView::Front);
        view.cam.fit_aspect(&view.framed, 1.5);
        let y = view.section.unwrap();
        let q = [20.0, y, (s.stock.min[2] - 6.0) / 2.0];
        let (p, corner, _) = view.point_at(&s, &cut, &pal, rect, view.on_screen(rect, q).unwrap()).unwrap();
        assert!(!corner && (p[1] - y).abs() < 1e-6 && (p[2] - q[2]).abs() < 0.5, "{p:?} {q:?}");
        let (p, ..) = view.point_at(&s, &cut, &pal, rect, view.on_screen(rect, [20.0, y, -2.0]).unwrap()).unwrap();
        assert!(p[1] > y + 5.0, "{p:?}");
    }

    /// Tornio: fra uno spallamento Ø50 e uno Ø30 la misura dà la differenza dei diametri del programma, da qualunque lato si
    /// clicchi. La morsa dell'esempio viene da un file e i suoi vertici sono esatti; la morsa pronta no.
    #[test]
    fn click_measures_the_part() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("misura"));
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        let v = ViewSettings { show_machine: false, show_tool: false, show_holder: false, ..Default::default() };
        let ready = |s: &mut Session| {
            s.set_time(f64::INFINITY);
            let (sim, since) = (s.sim.as_ref().unwrap(), std::time::Instant::now());
            sim.request(s.time, true, true);
            while sim.shown_time() != s.time { assert!(since.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(5)); }
        };
        s.open_program("(STOCK D60 L100)\nT0101 (SGROSSATORE CNMG 120408)\nS500 M3\nG0 X50. Z2.\nG1 Z-40. F0.2\nG0 X62.\nZ2.\nX40.\nG1 Z-20.\nG0 X62.\nZ2.\nX30.\nG1 Z-20.\nG0 X62.\nZ50.\n".into(), "misura.nc".into(), None, None);
        s.set_machine(tm_nc::machines::find_machine(Some("base-3d-lathe-flat"), &s.machines.clone()), true);
        ready(&mut s);
        let mut view = View3d::new(false);
        view.sync(&s, &v, &pal, 1.0);
        // I punti dei due cilindri rivolti verso chi guarda, a due angoli diversi.
        let b = view.display.inverse().dir({ let b = view.cam.back(); [b.x, b.y, b.z] });
        let toward = b[1].atan2(b[0]);
        let on = |r: f64, turn: f64, z: f64| { let a = toward + turn; view.point_at(&s, &v, &pal, rect, view.on_screen(rect, [r * a.cos(), r * a.sin(), z]).unwrap()).unwrap() };
        let (small, large) = (on(15.0, 0.4, -8.0), on(25.0, -0.4, -32.0));
        assert!(small.2 == Picked::Stock && large.2 == Picked::Stock);
        let step = 2.0 * (large.0[0].hypot(large.0[1]) - small.0[0].hypot(small.0[1]));
        assert!((step - 20.0).abs() < 2.0 * s.precision && (large.0[2] - small.0[2] + 24.0).abs() < 0.2, "{small:?} {large:?}");

        s.open_sample(0);
        ready(&mut s);
        let mut bodies = |s: &Session| {
            view.sync(s, &v, &pal, 1.0);
            view.cam.fit_aspect(&view.bounds, 1.5);
            let mut found = vec![];
            for (i, j) in (0..180).flat_map(|i| (0..120).map(move |j| (i, j))) {
                if let Some((_, true, what)) = view.point_at(s, &v, &pal, rect, pos2(i as f32 * 5.0, j as f32 * 5.0)) && !found.contains(&what) { found.push(what); }
            }
            found
        };
        let found = bodies(&s);
        assert!(found.contains(&Picked::Model) && !found.contains(&Picked::Fixture), "{found:?}");
        s.setup.models.clear();
        s.add_vise();
        ready(&mut s);
        let found = bodies(&s);
        assert!(found.contains(&Picked::Fixture) && !found.contains(&Picked::Model), "{found:?}");
    }

    /// I due corpi di un urto si accendono finché dura, al loro posto anche se la macchina sta nel livello mobile.
    #[test]
    fn colliding_bodies_turn_red() {
        use crate::machine_check::{Check, State};
        let mut s = crate::session::Session::new(crate::store::temp_store("rosso"));
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "plate").unwrap());
        s.sim = None;
        let k = s.program.moves.len() / 2;
        let (t0, t1) = (s.program.moves[k].t0, s.program.moves[k].t1);
        let table = s.package.as_ref().unwrap().work_side[0].clone();
        s.machine_check = Some(Check::at(State { done: true, revision: 1, issues: vec![tm_nc::setup::MachineIssue {
            kind: "collision".into(), line: 0, move_index: k, end_move: k, time: t0, message: String::new(), count: 1, bodies: vec!["utensile".into(), table.clone()], contacts: vec![(t0, t0 + (t1 - t0) * 0.6)],
        }], ..State::default() }));
        let mut v = View3d::new(false);
        let mut at = |s: &mut crate::session::Session, time: f64| {
            s.set_time(time);
            loop {
                v.sync(s, &ViewSettings::default(), &crate::theme::light(), 1.0);
                if !v.loading() { break; }
                std::thread::sleep(std::time::Duration::from_millis(5));
            }
            v.sync(s, &ViewSettings::default(), &crate::theme::light(), 1.0);
            let i = v.machine.lock().unwrap().1.as_ref().unwrap().links.iter().position(|l| l.0 == table).unwrap() as u32;
            let tool = TOOL_SLOT + s.program.moves[k].tool as u32;
            let placed = [MACHINE_SLOT + i, tool].iter().all(|n| v.motions.of(n + HIT_SLOT) == after(&of_columns(&v.tool_transform), &v.motions.of(*n)));
            (v.hit_slots.contains(&(MACHINE_SLOT + i + HIT_SLOT)) && v.hit_slots.contains(&(tool + HIT_SLOT)) && placed, v.hit_slots.is_empty())
        };
        assert_eq!(at(&mut s, (t0 + t1) / 2.0), (true, false));
        // Staccati, anche a movimento in corso.
        assert_eq!(at(&mut s, t0 + (t1 - t0) * 0.7), (false, true));
        assert_eq!(at(&mut s, t1 + 1.0), (false, true));
        // L'utensile in vetro è rosso fra le superfici trasparenti, la tavola piena fra le altre; niente nel vetro, che non si disegna.
        s.set_time((t0 + t1) / 2.0);
        v.sync(&s, &ViewSettings { tool_transparent: true, ..Default::default() }, &crate::theme::light(), 1.0);
        let slot = v.hit.1.lock().unwrap();
        let g = slot.as_ref().unwrap();
        assert!(!g.trans.is_empty() && g.glass.is_empty() && !(g.tris.is_empty() && g.open_tris.is_empty()));
    }

    /// Clic durante la riproduzione veloce: vale il punto visto quando si preme, anche se il pezzo si sposta, e il salto
    /// chiede subito un altro fotogramma. Niente salto con il doppio clic, un pannellino aperto o un programma cambiato.
    #[test]
    fn click_while_playing() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("clic-in-riproduzione"));
        s.open_sample(0);
        let v = ViewSettings { show_stock: false, show_tool: false, show_fixture: false, ..Default::default() };
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        let total = s.program.stats.total_time;
        // Un fotogramma: `press`, `sync`, `show`, `click`, come `view_pane`. Il punto cliccato e se si ridisegna subito.
        let frame = |view: &mut View3d, ctx: &egui::Context, s: &mut crate::session::Session, now: f64, free: bool, events: Vec<egui::Event>| {
            s.set_time(total * 0.3 + now * 40.0);
            let mut hit = None;
            let input = egui::RawInput { screen_rect: Some(rect), time: Some(now), events, ..Default::default() };
            let mut out = ctx.run_ui(input, |ui| {
                view.press(ui, free);
                view.sync(s, &v, &pal, now);
                // Si guarda solo il ridisegno chiesto dal clic, non quello del tempo che corre.
                view.moving = false;
                view.show(ui, &pal, rect, "G54", false);
                hit = view.click(ui, s, &v, &pal, rect);
            });
            out.textures_delta.clear();
            (hit, out.viewport_output[&egui::ViewportId::ROOT].repaint_delay.is_zero())
        };
        let button = |pos: Pos2, pressed: bool| egui::Event::PointerButton { pos, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        let (mut clicks, mut elsewhere) = (0, 0);
        for i in 0..20 {
            let (mut view, ctx) = (View3d::new(false), egui::Context::default());
            for k in 0..4 { frame(&mut view, &ctx, &mut s, f64::from(k) * 0.02, true, vec![]); }
            let k = (i * 37 + 11) % s.program.moves.len();
            let Some(p) = move_points(&s, k, 0.4).and_then(|m| m.0.last().copied()) else { continue };
            let c = view.view_proj(1.5, 1.0).apply(p);
            let at = pos2(((c[0] / c[3] + 1.0) / 2.0) as f32 * rect.width(), ((1.0 - c[1] / c[3]) / 2.0) as f32 * rect.height());
            let Some(seen) = view.path_at(&s, &v, &pal, rect, at).filter(|_| rect.shrink(9.0).contains(at)) else { continue };
            for case in 0..4 {
                let start = 1.0 + f64::from(case) * 5.0;
                // Il fotogramma mostrato quando si preme è quello dell'inizio: stesso istante, stessa vista.
                let step = |view: &mut View3d, s: &mut crate::session::Session, d: f64, events| frame(view, &ctx, s, start + d, case != 1, events);
                s.set_time(total * 0.3 + 0.06 * 40.0);
                view.sync(&s, &v, &pal, start);
                assert_eq!(step(&mut view, &mut s, 0.02, vec![egui::Event::PointerMoved(at), button(at, true)]).0, None);
                assert_eq!(step(&mut view, &mut s, 0.1, vec![button(at, false)]).0, None);
                if case == 2 { step(&mut view, &mut s, 0.15, vec![button(at, true)]); step(&mut view, &mut s, 0.2, vec![button(at, false)]); }
                if case == 3 { s.version += 1; }
                // A riposo non si ridisegna subito, nemmeno appena prima del salto.
                let still: Vec<bool> = (0..4).map(|k| step(&mut view, &mut s, 0.25 + f64::from(k) * 0.03, vec![]).1).collect();
                assert!(!still[3], "{k} {case} {still:?}");
                let late = step(&mut view, &mut s, 0.6, vec![]);
                if case == 0 {
                    assert_eq!(late, (Some(seen), true), "{k}");
                    clicks += 1;
                    elsewhere += usize::from(view.path_at(&s, &v, &pal, rect, at) != Some(seen));
                } else { assert_eq!(late.0, None, "{k} {case}"); }
                assert_eq!(step(&mut view, &mut s, 1.5, vec![]).0, None);
            }
        }
        assert!(clicks >= 10 && elsewhere >= 5, "{clicks} {elsewhere}");
    }

    /// All'apertura la vista dei torni gira dove torretta e slittone non coprono il pezzo mentre si taglia (a metà programma
    /// di `lathe` c'è un cambio utensile, e allora non lo copre nulla); la piastra resta in isometrica.
    #[test]
    fn opening_view_shows_the_part_while_cutting() {
        for (id, turns) in [("lathe", true), ("vtl", true), ("plate", false)] {
            let mut s = crate::session::Session::new(crate::store::temp_store("vista-libera"));
            s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == id).unwrap());
            s.sim = None;
            let p = s.package.clone().unwrap();
            let m = load_machine(&p, &s.machine.package.clone().unwrap()).unwrap();
            let v = ViewSettings::default();
            let piece = Bounds { min: v3(s.stock.min), max: v3(s.stock.max) };
            assert_eq!(free_direction(&s, &v, &m, &piece, v.follow).is_some(), turns, "{id}");
        }
    }

    /// Il clic per scegliere un punto vale ovunque, dopo l'attesa del doppio clic, e non diventa poi un clic sul percorso.
    #[test]
    fn point_click_waits_and_stays_a_point() {
        let (pal, v) = (crate::theme::light(), ViewSettings::default());
        let s = crate::session::Session::new(crate::store::temp_store("clic-punto"));
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        let at = pos2(300.0, 200.0);
        let button = |pressed: bool| egui::Event::PointerButton { pos: at, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        for picking_ends in [false, true] {
            let (mut view, ctx) = (View3d::new(false), egui::Context::default());
            let mut frame = |now: f64, picking: bool, events: Vec<egui::Event>| {
                let mut hit = (None, None);
                let mut out = ctx.run_ui(egui::RawInput { screen_rect: Some(rect), time: Some(now), events, ..Default::default() }, |ui| {
                    view.press(ui, true);
                    view.show(ui, &pal, rect, "G54", false);
                    hit = if picking { (view.point_click(ui), None) } else { (None, view.click(ui, &s, &v, &pal, rect)) };
                });
                out.textures_delta.clear();
                hit
            };
            frame(0.0, true, vec![egui::Event::PointerMoved(at)]);
            assert_eq!(frame(0.1, true, vec![button(true)]), (None, None));
            assert_eq!(frame(0.15, true, vec![button(false)]), (None, None));
            assert_eq!(frame(1.0, !picking_ends, vec![]), (Some(at).filter(|_| !picking_ends), None));
            assert_eq!(frame(2.0, true, vec![]), (None, None));
        }
    }

    /// Con la superficie del grezzo tenuta, la linea appena tagliata si vede (le passate le toglie la scheda grafica) e si
    /// può cliccare; quella ancora da tagliare no.
    #[test]
    fn click_on_a_fresh_cut() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("clic-taglio-nuovo"));
        s.open_program("(T1 D=10 CR=0 - FRESA PIANA)\nG21 G90\nT1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 Z-2 F500\nG1 X60 Y3\nG1 X55 Y40\nG1 X7 Y30\nG0 Z5\n".into(), "fresco.nc".into(), None, None);
        let cuts: Vec<usize> = (0..s.program.moves.len()).filter(|&k| s.program.moves[k].z1 < 0.0 && s.program.moves[k].z0 < 0.0).collect();
        let sim = s.sim.as_ref().unwrap();
        sim.request(s.program.moves[cuts[0]].t0, false, true);
        let start = std::time::Instant::now();
        while sim.shown_time() != s.program.moves[cuts[0]].t0 { assert!(start.elapsed().as_secs() < 60); std::thread::sleep(std::time::Duration::from_millis(5)); }
        s.set_time(s.program.moves[cuts[1]].t0);
        let v = ViewSettings { show_tool: false, show_fixture: false, show_machine: false, ..Default::default() };
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0));
        let mut view = View3d::new(true);
        view.sync(&s, &v, &pal, 0.0);
        view.cam.set_view(StandardView::Top);
        let found = |k: usize| {
            let c = view.view_proj(1.5, 1.0).apply(*move_points(&s, k, 0.5).unwrap().0.last().unwrap());
            view.path_at(&s, &v, &pal, rect, pos2(((c[0] / c[3] + 1.0) / 2.0) as f32 * rect.width(), ((1.0 - c[1] / c[3]) / 2.0) as f32 * rect.height())).map(|h| h.0)
        };
        assert_eq!((found(cuts[0]), found(cuts[2])), (Some(cuts[0]), None));
    }

    /// In riproduzione la linea eseguita avanza una decina di volte al secondo anche dentro un movimento lungo, con la
    /// superficie del grezzo ferma.
    #[test]
    fn done_path_follows_a_long_move() {
        let pal = crate::theme::light();
        let mut s = crate::session::Session::new(crate::store::temp_store("movimento-lungo"));
        s.open_program("G21 G90\nT1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 X100 F600\n".into(), "lungo.nc".into(), None, None);
        s.sim = None;
        let from = s.program.moves.last().unwrap().t0;
        let v = ViewSettings { show_machine: false, ..Default::default() };
        let mut view = View3d::new(true);
        s.play(true);
        let mut loads = std::collections::BTreeSet::new();
        for k in 0..240 {
            let now = f64::from(k) / 60.0;
            s.set_time(from + 0.5 + now);
            view.sync(&s, &v, &pal, now);
            loads.insert(view.done.0);
        }
        assert!((30..=41).contains(&loads.len()), "{} in 4 s", loads.len());
    }

    /// Tempo per preparare le macchine: `cargo test --release -- --ignored --nocapture prepare_time`.
    #[test]
    #[ignore = "misura"]
    fn prepare_time() {
        // TM_PACKAGE=nome: anche una cartella dei dati dell'app (TM_DATA_DIR).
        for name in tm_nc::machines::BASE_MACHINES.iter().filter_map(|m| m.package.clone()).chain(std::env::var("TM_PACKAGE").ok()) {
            let p = tm_nc::package::read_package(&crate::store::machine_dir(&name), &name).unwrap();
            let t = std::time::Instant::now();
            let all = load_machine(&p, &name).unwrap();
            let (tris, edges) = all.links.iter().flat_map(|l| &l.1).fold((0, 0), |a, (m, _)| (a.0 + m.triangles.len(), a.1 + m.edges.len()));
            let t2 = std::time::Instant::now();
            load(&mut slot(), &machine_scene(&all, &ViewSettings::default(), &crate::theme::light(), None));
            println!("{name}: {tris} triangoli, {edges} spigoli, lettura {:?}, scena a ogni cambio utensile {:?}", t2 - t, t2.elapsed());
        }
    }

    /// Una linea che attraversa il riquadro, anche sotto un soffitto infinito, lo tocca; una accanto o sotto no.
    #[test]
    fn segment_box() {
        let (lo, hi) = ([0.0, 0.0, -1.0], [10.0, 10.0, f32::INFINITY]);
        assert!(super::segment_hits_box([-5.0, 5.0, 0.0], [15.0, 5.0, 0.0], lo, hi));
        assert!(super::segment_hits_box([5.0, 5.0, 3.0], [5.0, 5.0, 3.0], lo, hi));
        assert!(!super::segment_hits_box([-5.0, 5.0, -2.0], [15.0, 5.0, -2.0], lo, hi));
        assert!(!super::segment_hits_box([-5.0, 12.0, 0.0], [15.0, 20.0, 0.0], lo, hi));
    }

    /// Il raggio colpisce il triangolo davanti all'occhio e alla distanza giusta, non quello dietro né fuori dai lati.
    #[test]
    fn ray_hits_triangle() {
        let t = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]];
        assert_eq!(ray_triangle([2.0, 2.0, 5.0], [0.0, 0.0, -1.0], t), Some(5.0));
        assert_eq!(ray_triangle([2.0, 2.0, -5.0], [0.0, 0.0, -1.0], t), None);
        assert_eq!(ray_triangle([8.0, 8.0, 5.0], [0.0, 0.0, -1.0], t), None);
    }

    /// La proiezione con `display` porta un punto del pezzo dove la telecamera vedrebbe il punto già spostato.
    #[test]
    fn display_composes_with_the_camera() {
        let mut v = View3d::new(false);
        v.display = Xf { t: [10.0, -5.0, 30.0], ..Xf::turn([0.3, 0.5, 0.8], 0.7) };
        let p = [12.0, 7.0, -3.0];
        let q = v.display.apply(p);
        let (a, b) = (v.view_proj(1.5, 200.0).apply(Vec3::new(p[0], p[1], p[2])), v.cam.view_proj(1.5, 200.0).apply(Vec3::new(q[0], q[1], q[2])));
        assert!((0..4).all(|i| (a[i] - b[i]).abs() < 1e-9), "{a:?} {b:?}");
    }

    /// Il blocco assiale avvolge l'utensile e arriva alla faccia d'attacco, 30 mm prima e dopo il suo centro.
    #[test]
    fn axial_block_reaches_the_mount() {
        let extent = |t: &Tool, mount| {
            let m = axial_block(t, mount, -30.0);
            m.positions.iter().fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), p| ([lo[0].min(p.x), lo[1].min(p.y), lo[2].min(p.z)], [hi[0].max(p.x), hi[1].max(p.y), hi[2].max(p.z)]))
        };
        // Bareno Ø20: asse a X −13; il blocco va da 15 mm oltre la barra alla faccia a X 52.
        let bar = tm_nc::lathe_tools::lathe_tool_from_comment(&tm_nc::gcode::describe_tool(1.0, "BARENO VCMT 110302")).unwrap();
        assert_eq!(extent(&bar, [52.0, 0.0, 100.0]), ([-38.0, -25.0, 70.0], [52.0, 25.0, 130.0]));
        // Punta Ø6 in pinza ER16: la flangia Ø63 è più larga della distanza dalla faccia (35 mm), il blocco la avvolge.
        let mut drill = tm_nc::tools::tool_from_comment(&tm_nc::gcode::describe_tool(6.0, "PUNTA D6")).unwrap();
        drill.holder_id = "er16-sk40".into();
        assert_eq!(extent(&drill, [35.0, 0.0, 100.0]), ([-46.5, -46.5, 70.0], [46.5, 46.5, 130.0]));
    }

    /// I tre portautensili della flangia sul tornio con asse C: sgrossatore esterno, fresa e punta motorizzate frontali,
    /// punta motorizzata radiale. Il blocco esterno stringe lo stelo e arriva alla faccia della torretta; la testa
    /// radiale arriva alla faccia lungo −X del disegno (Z del pezzo).
    #[test]
    fn holders_by_tool() {
        use super::{Holder, holder_of, mounted_tool_scene};
        let mut s = crate::session::Session::new(crate::store::temp_store("holders"));
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "cflange").unwrap());
        let kinds: Vec<(f64, Holder)> = (0..s.defs.len()).map(|k| (s.program.tools[k].hint.num, holder_of(&s, k).unwrap().0)).collect();
        assert_eq!(kinds, [(1.0, Holder::External), (5.0, Holder::Live { radial: false }), (6.0, Holder::Live { radial: false }), (7.0, Holder::Live { radial: true })]);
        let pal = crate::theme::light();
        let extent = |k: usize| mounted_tool_scene(&s, k, &super::ViewSettings::default(), &pal).meshes.last().unwrap().mesh.positions.iter()
            .fold(([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]), |(lo, hi), p| ([lo[0].min(p.x), lo[1].min(p.y), lo[2].min(p.z)], [hi[0].max(p.x), hi[1].max(p.y), hi[2].max(p.z)]));
        assert_eq!(extent(0).1[2], 70.0, "{:?}", extent(0));
        // M3: petto dell'inserto verso −Y (contro il materiale che arriva), blocco compreso; M4: verso +Y, come nel disegno.
        let rake = |s: &crate::session::Session| { let m = mounted_tool_scene(s, 0, &super::ViewSettings::default(), &pal); let y = |i: usize| m.meshes[i].mesh.positions.iter().map(|p| p.y).fold((f64::INFINITY, f64::NEG_INFINITY), |b, y| (b.0.min(y), b.1.max(y))); (y(0), y(m.meshes.len() - 1)) };
        let (insert, block) = rake(&s);
        assert!(insert.0.abs() < 1e-9 && insert.1 > 4.0 && block.0 < 0.0 && block.1 > 25.0, "{insert:?} {block:?}");
        let mut m4 = crate::session::Session::new(crate::store::temp_store("m4"));
        m4.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "cflange").unwrap());
        for m in m4.program.moves.iter_mut().filter(|m| m.modal.spindle_dir == 3 && m.kind != 0) { m.modal = std::sync::Arc::new(tm_nc::gcode::Modal { spindle_dir: 4, ..(*m.modal).clone() }); }
        let (i4, b4) = rake(&m4);
        assert_eq!((i4, b4), ((-insert.1, -insert.0), (-block.1, -block.0)));
        // Testa radiale: il blocco (penultima mesh) va 6,5 mm oltre l'attacco (X −40 del disegno): Ø63 della pinza e 15 mm
        // di parete attorno all'asse.
        let radial = mounted_tool_scene(&s, 3, &super::ViewSettings::default(), &pal);
        let block = &radial.meshes[radial.meshes.len() - 2].mesh;
        assert_eq!(block.positions.iter().map(|p| p.x).fold(f64::INFINITY, f64::min), -46.5);
        // Torretta quadra: lo stelo sta nella cava, senza blocco.
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        assert_eq!(holder_of(&s, 0), None);
    }

    /// La vista iniziale dell'anteprima guarda come la camera di toolGeometry.ts, con la stessa mezza altezza.
    #[test]
    fn preview_camera_like_the_first_version() {
        let c = preview_camera(100.0, false, 1.0);
        let (b, l) = (c.back(), f64::hypot(f64::hypot(0.9, 2.6), 0.05));
        assert!((b.x - 0.9 / l).abs() + (b.y + 2.6 / l).abs() + (b.z - 0.05 / l).abs() < 1e-9, "{b:?}");
        assert!((c.half_height() - 60.0).abs() < 1e-9);
    }
}

#[cfg(test)]
mod zoom {
    use super::*;

    /// Rotella e pizzico ingrandiscono e il punto sotto il cursore resta dov'è.
    #[test]
    fn zoom_keeps_the_point_under_the_cursor() {
        let rect = Rect::from_min_size(pos2(0.0, 0.0), vec2(400.0, 300.0));
        for pinch in [false, true] {
            let ctx = egui::Context::default();
            // Vista di fronte, lungo Y: sullo schermo contano X e Z.
            let mut cam = Camera { distance: 100.0, yaw: 0.0, pitch: 0.0, fov: 0.0, ..Camera::default() };
            let under = |c: &Camera| { let o = c.ray(300.0, 80.0, 400.0, 300.0).0; (o.x, o.z) };
            let before = under(&cam);
            for frame in 0..8 {
                let mut input = egui::RawInput { screen_rect: Some(rect), ..Default::default() };
                input.events.push(egui::Event::PointerMoved(pos2(300.0, 80.0)));
                if frame == 3 {
                    input.events.push(if pinch { egui::Event::Zoom(1.5) } else {
                        egui::Event::MouseWheel { unit: egui::MouseWheelUnit::Point, delta: vec2(0.0, 80.0), modifiers: egui::Modifiers::NONE, phase: egui::TouchPhase::Move, source: egui::MouseWheelSource::Wheel }
                    });
                }
                ctx.run_ui(input, |ui| { let r = ui.interact(rect, egui::Id::unique("vista"), Sense::click_and_drag()); orbit_input(&mut cam, ui, &r, rect); }).textures_delta.clear();
            }
            assert!(cam.distance < 95.0, "{}", cam.distance);
            let after = under(&cam);
            assert!((after.0 - before.0).abs() < 1e-9 && (after.1 - before.1).abs() < 1e-9 && before.0.abs() > 1.0, "{before:?} {after:?}");
        }
    }
}
