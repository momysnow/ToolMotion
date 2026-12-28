//! ToolMotion: la finestra principale in egui, con la scena 3D di Solidcraft. Alcuni commenti citano «la prima versione»:
//! l'app Electron da cui questa è nata e di cui legge ancora setup e preferenze (stessi file in Application Support).
//!
//! `TM_SHOT=file.png` salva la finestra dopo qualche fotogramma ed esce (`TM_SHOT_DARK=1` per il tema scuro,
//! `TM_VIEW=top|front|…` per la vista, `TM_ZOOM=4` per allontanare la telecamera, `TM_CAMERA` per muoverla in una sequenza, `TM_OPEN=file.nc` per aprire un programma (`TM_SAMPLE=lathe` per un esempio), `TM_DATA_DIR` per leggere le preferenze da un'altra cartella, `TM_TIME=0.5` per
//! l'istante come frazione del programma: la cattura aspetta il grezzo simulato, al più tre minuti). Con `TM_FRAMES=90` e
//! `TM_TIME=0.1..0.9` salva una sequenza (`file_000.png`, …) per le animazioni: vedi `scripts/media.sh`.
//! `TM_PLAY=40` misura la fluidità: aspetta macchina, grezzo e controllo (`TM_PLAY_SUBITO=1`: solo la macchina), riproduce
//! per 10 s a 40× da `TM_TIME`, scrive una riga `chiave=valore` su stderr ed esce. Con `TM_PLAY_MODIFICA=1` sta fermo e cambia
//! una riga nell'editor: il massimo di `intervallo_ms` è quanto resta ferma la finestra. Le righe `TM_TAPPA` sono i tempi
//! di apertura e rilettura (vedi `lap`).

// Su Windows l'app non apre la finestra nera della console; compilata per lo sviluppo sì, per leggere gli errori.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

mod compare;
mod diff;
mod editor;
mod format;
mod forms;
mod icon_data;
mod inspector;
mod jaws;
mod machine_check;
mod machine_view;
mod machines_window;
mod menu;
mod menu_bar;
mod model_import;
mod stock_engine;
mod stock_gpu;
#[cfg(target_os = "macos")]
mod native_menu;
mod report;
mod scene;
mod plugins;
mod session;
mod settings;
mod sidebar;
mod store;
mod theme;
mod tool_mesh;
mod tools_window;
mod ui;
mod windows;

use std::rc::Rc;
use std::sync::atomic::{AtomicU64, Ordering};

use egui::{Align2, Color32, Rect, Stroke, Ui, pos2, vec2};
use serde::{Deserialize, Serialize};
use solidcraft_viewport::StandardView;
use tm_nc::gcode::operation_at;
use tm_nc::i18n::{self, tr};
use tm_nc::nc_commands::NC_COMMANDS;
use tm_nc::samples::SAMPLES;
use tm_nc::{tk, trf};

use crate::format::{f1, fmt_time, next_speed, num, slider_from_speed, speed_from_slider};
use crate::editor::EditorEvent;
use crate::menu::{Action, Item, Menu, Outcome};
use crate::scene::{ColorMode, ViewSettings};
use crate::session::{Session, StopOn, Toast, ToastKind};
use crate::store::Store;
use crate::theme::Pal;
use crate::ui::{Cx, Seg, font, mono};

const TITLEBAR_H: f32 = 52.0;
/// `PROGRAM_EXTENSIONS` (shared/ipc.ts).
const PROGRAM_EXTENSIONS: [&str; 13] = ["nc", "gcode", "gc", "ngc", "tap", "cnc", "iso", "mpf", "spf", "eia", "ptp", "txt", "h"];
const STATUS_H: f32 = 26.0;
/// La riga dei menu su Windows e Linux.
const MENU_H: f32 = 28.0;
/// Larghezze dei pannelli, più strette sotto i 1180 punti (`@media (max-width: 1180px)`).
fn panel_widths(window: f32) -> (f32, f32) { if window <= 1180.0 { (224.0, 272.0) } else { (252.0, 300.0) } }

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Layout { Code, Split, View }

#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Tab { Setup, Info, Stats }

#[derive(Clone, Copy, PartialEq)]
enum ViewPop { Follow, Scene }

/// Finestre secondarie (`WindowSpec`).
#[derive(Clone, Copy)]
pub enum Window { Tools, Machines }

/// Preferenze dell'interfaccia, con le chiavi e i valori predefiniti della prima versione (`session.ts`, `init`).
pub struct Prefs {
    pub layout: Layout,
    pub tab: Tab,
    pub theme: Option<String>,
    pub sidebar: bool,
    pub inspector: bool,
    pub show_dro: bool,
    pub follow: bool,
    pub stop: StopOn,
    pub precision: f64,
    pub speed: f64,
    pub code_width: Option<f32>,
    /// Larghezza del pannello a destra scelta trascinandone il bordo; `None`: quella della prima versione.
    pub inspector_width: Option<f32>,
    pub view: ViewSettings,
}

impl Prefs {
    fn load(st: &Store) -> Prefs {
        Prefs {
            layout: st.get("layout", Layout::Split),
            tab: st.get("tab", Tab::Setup),
            theme: st.get("theme", None),
            sidebar: st.get("sidebar", true),
            inspector: st.get("inspector", true),
            show_dro: st.get("showDro", true),
            follow: st.get("follow", true),
            stop: st.get("stopOn", StopOn::events(st.get("stopOnCollision", true))),
            precision: session::precision_pref(st),
            speed: st.get("speed", 40.0),
            code_width: st.get("codeWidth", None),
            inspector_width: st.get("inspectorWidth", None),
            view: st.get("view", ViewSettings::default()),
        }
    }
}

/// Il testo negli appunti per la voce Incolla del menu (da tastiera lo legge egui-winit).
fn clipboard_text() -> Option<String> {
    arboard::Clipboard::new().ok()?.get_text().ok()
}

pub struct App {
    pub s: Session,
    ctx: egui::Context,
    /// Chiusura confermata: la prossima richiesta non si ferma più.
    closing: bool,
    /// Titolo della finestra mandato per ultimo (nome, «modificato»).
    title: String,
    pub windows: Vec<(u64, windows::Win)>,
    /// Navigazione della libreria (utensili o macchine) chiesta da una finestra sopra di lei.
    pub lib_nav: Option<tools_window::Nav>,
    pub prefs: Prefs,
    dark: bool,
    pub icons: Rc<ui::Icons>,
    pub editor: editor::Editor,
    #[cfg(target_os = "macos")]
    native_menu: Option<native_menu::NativeMenu>,
    /// La voce scelta nel menu della finestra, da eseguire al prossimo fotogramma.
    queued: Option<String>,
    /// Il campo attivo prima di aprire un menu nella finestra: Taglia, Copia e Incolla tornano a lui.
    focus: Option<egui::Id>,
    /// Il bottone «Confronta» se il codice è in vista: il comando del menu apre lì la scelta.
    compare_rect: Option<Rect>,
    /// Il menu da aprire al prossimo disegno (solo per le catture).
    open_bar_menu: Option<usize>,
    /// Modelli in lettura (nome del file e thread) e letti in attesa del posizionamento, uno alla volta.
    imports: Vec<(String, std::thread::JoinHandle<Result<model_import::ReadModel, String>>)>,
    to_place: std::collections::VecDeque<tm_nc::models::Model>,
    /// Confronto aperto e disposizione da ripristinare alla chiusura.
    diff: Option<(diff::DiffView, Layout)>,
    view: scene::View3d,
    menu: Option<Menu>,
    /// Il pannellino aperto dalla barra della vista e il bottone a cui è attaccato.
    view_pop: Option<(ViewPop, Rect)>,
    /// Misura nella vista: versione e istante per cui valgono i punti presi, e i punti (al più due).
    measure: Option<((u64, f64), Vec<scene::Spot>)>,
    pub precision_draft: Option<f64>,
    speed_draft: Option<f64>,
    code_drag: Option<f32>,
    insp_drag: Option<f32>,
    toast: Option<(Toast, f64)>,
    /// Programma, versione e collisioni (motore e macchina) già mostrati nell'editor.
    synced: (u64, u64, (usize, usize)),
    sim_line: Option<usize>,
    last_frame: Option<f64>,
    /// L'istante del programma mostrato e da quando è quello (vedi `comparing`).
    still: (f64, f64),
    /// Stato della riproduzione all'inizio del trascinamento sul binario.
    scrub: Option<bool>,
    shot: Option<Shot>,
    play_test: Option<PlayTest>,
}

impl App {
    fn new(cc: &eframe::CreationContext) -> App {
        let store = Store::open(store::data_dir());
        // In inglese finché non si sceglie un'altra lingua dalle impostazioni.
        let language = std::env::var("TM_LANG").unwrap_or_else(|_| store.get("language", "en".to_string()));
        i18n::set_lang(i18n::from_code(&language).unwrap_or(i18n::Lang::En));
        ui::install_fonts(&cc.egui_ctx, i18n::lang() == i18n::Lang::Zh);
        let gpu = cc.wgpu_render_state.as_ref().is_some_and(|rs| {
            let scene = solidcraft_viewport_gpu::view::GpuTarget {
                format: rs.target_format,
                depth: egui_wgpu::depth_format_from_bits(24, 8),
                samples: 4,
                tess: false,
                oit: false,
                edges: false,
            };
            let window = solidcraft_viewport_gpu::view::GpuTarget { format: rs.target_format, depth: None, samples: 1, tess: false, oit: false, edges: false };
            // Con TM_PLAY e TM_SHOT anche la scheda e l'API grafica scelte (su Windows Vulkan o DirectX 12).
            if std::env::var_os("TM_PLAY").is_some() || std::env::var_os("TM_SHOT").is_some() { eprintln!("TM_GPU {:?}", rs.adapter.get_info()); }
            solidcraft_viewport_egui::install(rs, scene, window, false, false, |e| eprintln!("GPU: {e}"));
            true
        });
        let prefs = Prefs::load(&store);
        let system_dark = cc.egui_ctx.system_theme().is_some_and(|t| t == egui::Theme::Dark);
        let dark = std::env::var_os("TM_SHOT_DARK").is_some() || prefs.theme.as_deref().map_or(system_dark, |t| t == "dark");
        let mut view = scene::View3d::new(gpu);
        view.stock_on_gpu = cc.wgpu_render_state.as_ref().is_some_and(|rs| stock_shader_builds(rs.adapter.get_info().backend, &solidcraft_viewport_gpu::dx12_compiler()));
        let mut s = Session::new(store);
        // TM_VIEW=top|front|right|… per le catture: la vista subito, senza animazione.
        let fixed_view = std::env::var("TM_VIEW").ok().and_then(|v| StandardView::parse(&v));
        view.sync(&s, &prefs.view, &if dark { theme::dark() } else { theme::light() }, 0.0);
        if let Some(v) = fixed_view {
            view.cam.set_view(v);
            view.touched = true;
        }
        // TM_ZOOM=4 per le catture: telecamera quattro volte più lontana (la macchina intera).
        if let Some(z) = std::env::var("TM_ZOOM").ok().and_then(|z| z.parse::<f64>().ok()) { view.cam.distance *= z; }
        s.toasts.clear();
        let mut app = App {
            s,
            ctx: cc.egui_ctx.clone(),
            windows: vec![],
            lib_nav: None,
            prefs,
            dark,
            icons: Rc::new(ui::Icons::new()),
            editor: editor::Editor::new(),
            diff: None,
            #[cfg(target_os = "macos")]
            native_menu: ui::mac_style().then(|| native_menu::NativeMenu::new(&cc.egui_ctx).inspect_err(|e| eprintln!("menu: {e}")).ok()).flatten(),
            queued: None,
            focus: None,
            compare_rect: None,
            open_bar_menu: None,
            imports: vec![],
            to_place: Default::default(),
            view,
            menu: None,
            view_pop: None,
            measure: None,
            precision_draft: None,
            speed_draft: None,
            code_drag: None,
            insp_drag: None,
            toast: None,
            synced: (u64::MAX, 0, (0, 0)),
            sim_line: None,
            last_frame: None, still: (f64::NAN, 0.0),
            scrub: None,
            closing: false,
            title: String::new(),
            shot: std::env::var_os("TM_SHOT").map(|p| Shot::new(p.into())),
            play_test: None,
        };
        if let Some(speed) = std::env::var("TM_PLAY").ok().and_then(|v| v.parse().ok()) {
            app.prefs.speed = speed;
            app.play_test = Some(PlayTest::default());
        }
        // Le catture delle finestre (TM_WINDOW) si fanno sull'esempio, se non c'è TM_OPEN.
        if std::env::var_os("TM_WINDOW").is_some() && std::env::var_os("TM_OPEN").is_none() { app.s.open_sample(0); }
        // TM_OPEN=file.nc per le prove: il programma aperto all'avvio, con vista e zoom come sopra.
        // TM_SAMPLE=lathe per le prove: l'esempio con quell'id, con il suo setup.
        let sample = std::env::var("TM_SAMPLE").ok().and_then(|id| SAMPLES.iter().position(|s| s.id == id));
        if std::env::var_os("TM_OPEN").is_some() || sample.is_some() {
            match (sample, std::env::var_os("TM_OPEN")) { (Some(i), _) => app.s.open_sample(i), (None, Some(p)) => app.open_path(p.into()), _ => {} }
            app.view.sync(&app.s, &app.prefs.view, &if app.dark { theme::dark() } else { theme::light() }, 0.0);
            if let Some(v) = fixed_view { app.view.cam.set_view(v); app.view.touched = true; }
            if let Some(z) = std::env::var("TM_ZOOM").ok().and_then(|z| z.parse::<f64>().ok()) { app.view.cam.distance *= z; }
        }
        if let Some((a, _)) = shot_times() { app.s.set_time(a * app.s.program.stats.total_time); }
        // TM_WINDOW=renumber|origin|measure|tools|tool|machines|placement per le catture: la finestra aperta all'avvio.
        match std::env::var("TM_WINDOW").as_deref() {
            Ok("renumber") => app.open_renumber(),
            Ok("origin") => app.open_origin("G54"),
            // `origin-pick`: in attesa del clic nella vista (con TM_POINTER il segno sul punto).
            Ok("origin-pick") => { app.open_origin("G54"); if let Some(o) = app.origin() { o.picking = true; } }
            // `measure`: misura con due punti già presi, che a `TM_TIME=0` stanno sul grezzo.
            Ok("measure") => {
                let b = app.s.stock;
                let a = if tm_nc::machines::is_lathe(&app.s.machine) { [0.0, 0.0, b.max[2]] } else { [b.min[0], b.min[1], b.max[2]] };
                app.measure = Some(((app.s.version, app.s.time), [a, [b.max[0], a[1], a[2]]].map(|p| (p, true, scene::Picked::Stock)).to_vec()));
            }
            Ok("tools") => app.open_window(Window::Tools),
            Ok("tool") => app.open_tools(Some(0)),
            Ok("find") => {
                app.editor.open_find();
                app.editor.set_query("g1 x");
            }
            Ok("goto") => app.editor.open_goto(),
            // `feeds`: avanzamenti al 90% e giri al 110%.
            Ok("feeds") => { app.editor.load(&app.s.text); app.open_feeds(90.0, 110.0) }
            // `nc-trimZeros`, `nc-toggleSkip`…: il comando già eseguito.
            Ok(w) if w.starts_with("nc-") => if let Some(id) = NC_COMMANDS.iter().filter_map(|c| c.id).find(|id| *id == &w[3..]) { app.editor.load(&app.s.text); app.run_nc(id) },
            Ok("about") => app.push_window(windows::Win::About),
            // `quit`: programma modificato e richiesta di chiusura, per catturare la conferma.
            Ok("quit") => {
                app.s.set_text(app.s.text.clone() + "\n");
                cc.egui_ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
            // `compare[-inline][-fold]`: l'originale con qualche riga tolta, cambiata e aggiunta.
            Ok(w) if w.starts_with("compare") => {
                app.s.store.set("diffLoose", w.contains("loose"));
                let mut lines: Vec<String> = app.s.text.lines().map(str::to_owned).collect();
                lines.remove(19);
                lines[27] = "G1 X76 Y30 F1200".into();
                lines.insert(40, "(VECCHIO COMMENTO)".into());
                app.s.store.set("diffInline", w.contains("inline"));
                app.open_diff(lines.join("\n"), tk!("Versione all’apertura").into());
                if w.contains("fold") { app.diff.as_mut().unwrap().0.set_fold(true); }
            }
            // `plugin:<cartella>:<file>`: gli utensili del file importati con quel plugin nella prima libreria. Solo per le prove: nell'app un plugin parte
            // soltanto se lo sceglie l'utente.
            Ok(w) if cfg!(debug_assertions) && w.starts_with("plugin:") => if let Some((id, file)) = w[7..].split_once(':') {
                app.open_tools(None);
                let dest = app.s.tools.libraries[0].id.clone();
                app.import_with_plugin(plugins::load(&plugins::dir().join(id)), std::path::Path::new(file), dest);
            },
            Ok("tools-program") => app.open_tools(Some(0)),
            // `tools:<id>` e `tool-editor:<id>`: la libreria o l'editor su un utensile di base.
            Ok(w) if w.starts_with("tools:") => app.push_window(windows::Win::Tools(Box::new(tools_window::Tools::on_base(&w[6..])))),
            Ok(w) if w.starts_with("tool-editor:") => {
                let t = tm_nc::tools::BASE_TOOLS.iter().find(|t| t.id == w[12..]).unwrap_or(&tm_nc::tools::BASE_TOOLS[0]).clone();
                app.open_tools(None);
                app.push_window(windows::Win::ToolEditor(Box::new(tools_window::ToolEditor::new(t, tr("Modifica utensile").into(),tools_window::Target::Library))));
            }
            // `machines:<n>` e `machine-editor:<n>`: con la macchina di base n selezionata.
            Ok(w) if w.starts_with("machines:") => {
                let k: usize = w[9..].parse().unwrap_or(0);
                app.s.setup.machine_id = tm_nc::machines::BASE_MACHINES[k].id.clone();
                app.open_machines();
            }
            Ok(w) if w.starts_with("machine-editor") => {
                let k: usize = w.strip_prefix("machine-editor:").and_then(|k| k.parse().ok()).unwrap_or(3);
                let m = tm_nc::machines::BASE_MACHINES[k].clone();
                app.open_machines();
                app.push_window(windows::Win::MachineEditor(Box::new(machines_window::MachineEditor::new(m, tr("Modifica macchina"), 1))));
            }
            Ok("tool-editor") => {
                let tool = app.s.defs[0].clone();
                app.open_tools(Some(0));
                app.push_window(windows::Win::ToolEditor(Box::new(tools_window::ToolEditor::new(tool, tr("Modifica utensile").into(),tools_window::Target::Library))));
            }
            Ok("machines") => app.open_window(Window::Machines),
            // `use-machine:<nome>`: usa nel setup la macchina personale con quel nome.
            Ok(w) if w.starts_with("use-machine:") => if let Some(m) = app.s.machines.machines.iter().find(|m| m.name == w[12..]).cloned() { app.s.set_machine(m, true) },
            // `import:<file>`: legge il modello come «Importa modello…» e apre il posizionamento.
            Ok(w) if w.starts_with("import:") => app.import_model_files(vec![w[7..].into()]),
            // `view-scene` / `view-follow`: il pannellino della barra della vista aperto.
            Ok("view-scene") => app.view_pop = Some((ViewPop::Scene, Rect::NOTHING)),
            Ok("view-follow") => app.view_pop = Some((ViewPop::Follow, Rect::NOTHING)),
            Ok("settings") => app.open_settings(),
            // `menu:0`: il primo menu nella finestra (Windows e Linux) aperto.
            Ok(w) if w.starts_with("menu:") => app.open_bar_menu = w[5..].parse().ok(),
            Ok("placement") => if let Some(id) = app.s.setup.models.first().map(|m| m.id.clone()) { app.run(Action::ModelPlace(id)) },
            _ => {}
        }
        app
    }

    pub fn toggle_menu(&mut self, menu: Menu) {
        let same = self.menu.as_ref().is_some_and(|m| m.anchor == menu.anchor);
        self.menu = if same { None } else { Some(menu) };
    }

    /// Aspetto chiaro o scuro; `None`: quello del sistema.
    pub fn set_theme(&mut self, theme: Option<&str>) {
        self.dark = theme.map_or(self.ctx.system_theme() == Some(egui::Theme::Dark), |t| t == "dark");
        self.prefs.theme = theme.map(Into::into);
        self.s.store.set("theme", theme);
    }

    /// Dopo un cambio di lingua: i testi già nell'editor.
    pub fn retranslated(&mut self) { self.synced.1 = u64::MAX; }

    pub fn set_stop(&mut self, stop: StopOn) {
        if stop == self.prefs.stop { return; }
        self.prefs.stop = stop;
        self.s.store.set("stopOn", stop);
    }

    pub fn open_window(&mut self, w: Window) {
        match w {
            Window::Tools => self.open_tools(None),
            Window::Machines => self.open_machines(),
        }
    }
    /// «Importa modello…» (`importModels`): al più 20 file, ciascuno al più 300 MB.
    pub fn import_models(&mut self) {
        let dialog = rfd::FileDialog::new().set_title(tr("Importa modelli")).add_filter(tr("Modelli 3D"), &["step", "stp", "stl"]);
        let paths = dialog.pick_files().unwrap_or_default();
        self.import_model_files(paths);
    }
    fn import_model_files(&mut self, paths: Vec<std::path::PathBuf>) {
        for path in paths.into_iter().take(20) {
            let name = path.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
            let read = std::fs::metadata(&path).map_err(|e| e.to_string()).and_then(|m| {
                if !m.is_file() || m.len() > model_import::MAX_MODEL_BYTES { return Err(tr("file troppo grande (massimo 300 MB)").to_owned()); }
                std::fs::read(&path).map_err(|e| e.to_string())
            });
            match read {
                Ok(bytes) => self.imports.push((name.clone(), model_import::read_in_background(name, bytes))),
                Err(e) => self.s.toast(format!("{name}: {e}"), ToastKind::Warning),
            }
        }
    }
    /// Modelli letti: il posizionamento li apre uno alla volta e ne propone il ruolo.
    fn poll_imports(&mut self, ctx: &egui::Context) {
        let mut k = 0;
        while k < self.imports.len() {
            if !self.imports[k].1.is_finished() { k += 1; continue; }
            let (name, handle) = self.imports.remove(k);
            match handle.join().unwrap_or_else(|_| Err(tr("Errore interno del lettore STEP su questo file").into())) {
                Ok(read) => {
                    let stem = name.rsplit_once('.').map_or(name.as_str(), |(s, _)| s);
                    let mut m = tm_nc::models::create_model(stem, read.mesh, tm_nc::models::ModelRole::Fixture);
                    (m.format, m.units) = (read.format.into(), read.units.into());
                    self.to_place.push_back(m);
                }
                Err(e) => self.s.toast(format!("{name}: {e}"), ToastKind::Warning),
            }
        }
        if !self.imports.is_empty() {
            ctx.request_repaint_after(std::time::Duration::from_millis(100));
        }
        if !self.placing() && let Some(m) = self.to_place.pop_front() {
            self.open_placement(m, true);
        }
    }

    /// Esegue un'azione scelta in un menu.
    fn run(&mut self, action: Action) {
        if action.changes_models() && self.refused_while_placing() { return; }
        match action {
            Action::OpenSample(i) => self.open_program(SAMPLES[i].program(), SAMPLES[i].file.into(), Some(i), None),
            Action::OpenFile => self.open_file_dialog(),
            Action::Dialect(d) => {
                let mut r = self.s.reading;
                r.dialect = d;
                self.s.set_reading(r);
            }
            Action::Nc(id) => self.run_nc(id),
            Action::Renumber => self.open_renumber(),
            Action::StopOn(stop) => self.set_stop(stop),
            Action::GotoWarning(line) => {
                self.editor.reveal(line);
                self.s.seek_line(line);
            }
            Action::ModelPlace(id) => if let Some(m) = self.s.setup.models.iter().find(|m| m.id == id).cloned() { self.open_placement(m, false) },
            Action::ModelRole(id, role) => self.s.set_model_role(&id, role),
            Action::ModelDuplicate(id) => self.open_copy(&id),
            Action::ModelRemove(id) => {
                let name = self.s.setup.models.iter().find(|m| m.id == id).map_or_else(String::new, |m| m.name.clone());
                self.confirm(tr("Rimuovi modello"), trf!("Rimuovere «{}» dal setup?", tr(&name)), tr("Rimuovi"), true, windows::Then::RemoveModel(id));
            }
            Action::CompareOriginal => self.open_diff(self.s.original_text.clone(), tk!("Versione all’apertura").into()),
            Action::CompareSaved => self.open_diff(self.s.saved_text.clone(), tk!("Ultimo salvataggio").into()),
            Action::CompareSample(i) => self.open_diff(SAMPLES[i].program(), SAMPLES[i].file.into()),
            Action::CompareFile => {
                let dialog = rfd::FileDialog::new().set_title(tr("Confronta con un file")).add_filter(tr("Programmi CNC"),&PROGRAM_EXTENSIONS);
                if let Some(path) = dialog.pick_file() {
                    match read_text(&path) {
                        Ok((text, _)) => self.open_diff(text, path.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned())),
                        Err(e) => self.s.toast(trf!("Impossibile aprire il file: {}", e), ToastKind::Warning),
                    }
                }
            }
            Action::ImportToolsJson => self.import_tools_json(),
            Action::ImportToolsPlugin(id, dest) => self.import_tools_plugin(&id, dest),
            Action::PluginsFolder => if let Err(e) = plugins::open_dir() { self.s.toast(trf!("Cartella dei plugin: {}", e), ToastKind::Warning) },
            Action::Command(id) => {
                if let Some(f) = self.focus.take() { self.ctx.memory_mut(|m| m.request_focus(f)); }
                // Al prossimo fotogramma, come dal menu di sistema: qui l'editor ha già letto i suoi eventi, e Copia o Incolla andrebbero persi.
                self.queued = Some(id);
                self.ctx.request_repaint();
            }
            Action::Pick(id, i) => { self.ctx.data_mut(|d| d.insert_temp(id.with("pick"), i)); }
        }
    }

    /// Un comando NC sull'intero file (`runNc`; senza selezione, l'editor è in sola lettura).
    fn run_nc(&mut self, id: &str) {
        let label = tr(NC_COMMANDS.iter().find(|c| c.id == Some(id)).and_then(|c| c.label).unwrap_or(id));
        if id == "toggleSkip" { return self.toggle_skip(); }
        if id == "scaleFeeds" { return self.open_feeds(100.0, 100.0); }
        let c = self.nc_context();
        let mut kept = 0;
        let (changed, scope) = if id == "removeNumbers" {
            let program = |lines: &[String], c: &_| tm_nc::nc_commands::remove_numbers_program(lines, c).map(|(l, n)| { kept = n; l });
            let Some(done) = self.transform_numbers(tm_nc::nc_commands::remove_numbers, program) else { return };
            done
        } else {
            let mut failed = None;
            let done = self.transform_text(|lines| tm_nc::nc_commands::transform_in(id, lines, &c).unwrap_or_else(|e| { failed = Some(e); lines.to_vec() }));
            if let Some(e) = failed { return self.s.toast(format!("{label}: {e}"), ToastKind::Warning); }
            done
        };
        let undo = ui::keys_label("CmdOrCtrl+Z");
        let mut message = match changed {
            0 => trf!("{}: nessuna modifica", label),
            1 => trf!("{}: {} riga modificata ({}) · {} per annullare", label, 1, scope, undo),
            n => trf!("{}: {} righe modificate ({}) · {} per annullare", label, f1(n as f64), scope, undo),
        };
        if kept > 0 { message += &format!(" · {}", trf!("{} N richiamate restano", kept)); }
        self.s.toast(message, ToastKind::Info);
    }

    fn toggle_skip(&mut self) {
        let c = self.nc_context();
        let mut failed = None;
        let (changed, _) = self.editor.transform(true, |lines| tm_nc::nc_commands::toggle_skip(lines, &c).unwrap_or_else(|e| { failed = Some(e); lines.to_vec() }));
        self.flush_editor();
        let (message, kind) = match failed {
            Some(e) => (trf!("Salto blocco: {}", e), ToastKind::Warning),
            None if changed == 0 => (tr("Salto blocco: nessuna riga da cambiare").into(), ToastKind::Info),
            None => {
                let rows = if changed == 1 { trf!("Salto blocco: {} riga", 1) } else { trf!("Salto blocco: {} righe", f1(changed as f64)) };
                let note = if self.s.reading.block_skip { trf!("{} per annullare", ui::keys_label("CmdOrCtrl+Z")) } else { tr("vale con «Salta i blocchi con /» nel Setup").into() };
                (format!("{rows} · {note}"), ToastKind::Info)
            }
        };
        self.s.toast(message, kind);
    }

    /// `save`: sul file aperto, oppure (esempi, «Salva con nome») dove sceglie l'utente.
    fn save(&mut self, save_as: bool) {
        self.flush_editor();
        let path = match self.s.file_path.clone().filter(|_| !save_as) {
            Some(p) => p,
            None => {
                let dialog = rfd::FileDialog::new().set_title(tr("Salva programma")).set_file_name(&self.s.file_name)
                    .add_filter(tr("Programmi CNC"), &PROGRAM_EXTENSIONS).add_filter(tr("Tutti i file"),&["*"]);
                let Some(p) = dialog.save_file() else { return };
                p
            }
        };
        // Scrittura atomica come la prima versione: file temporaneo accanto, poi rinomina.
        let temp = path.with_extension(format!("{}.tmp", std::process::id()));
        let latin = self.s.latin.then(|| store::encode_1252(&self.s.text));
        let bytes = match &latin { Some(Ok(b)) => b.as_slice(), _ => self.s.text.as_bytes() };
        match std::fs::write(&temp, bytes).and_then(|()| std::fs::rename(&temp, &path)) {
            Ok(()) => {
                self.s.saved_as(path);
                match latin {
                    Some(Err(c)) => {
                        self.s.latin = false;
                        self.s.toast(trf!("Salvato in UTF-8: «{}» non esiste in Windows-1252", c), ToastKind::Warning);
                    }
                    _ => self.s.toast(trf!("Salvato «{}»",self.s.file_name), ToastKind::Info),
                }
            }
            Err(e) => self.s.toast(trf!("Salvataggio non riuscito: {}", e), ToastKind::Warning),
        }
    }

    /// «Salva rapporto…»: solo a controllo finito, o l'elenco dei problemi potrebbe non essere intero.
    pub fn save_report(&mut self) {
        self.flush_editor();
        let empty = self.s.verdict().outcome == session::Outcome::Empty;
        if empty || self.s.checking() {
            return self.s.toast(if empty { tr("Nessun movimento da controllare: niente rapporto") } else { tr("Controllo in corso: il rapporto si salva quando è finito") }, ToastKind::Warning);
        }
        let text = report::text(&self.s);
        let name = std::path::Path::new(&self.s.file_name).file_stem().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        let dialog = rfd::FileDialog::new().set_title(tr("Salva rapporto della simulazione")).set_file_name(trf!("{}_rapporto.txt", name)).add_filter(tr("Testo"),&["txt"]);
        let Some(path) = dialog.save_file() else { return };
        match tools_window::write_atomic(&path, &text) {
            Ok(()) => self.s.toast(trf!("Rapporto salvato in «{}»",tools_window::file_name(&path)), ToastKind::Info),
            Err(e) => self.s.toast(trf!("Rapporto non salvato: {}", e), ToastKind::Warning),
        }
    }

    fn open_file_dialog(&mut self) {
        let dialog = rfd::FileDialog::new().set_title(tr("Apri programma")).add_filter(tr("Programmi CNC"), &PROGRAM_EXTENSIONS).add_filter(tr("Tutti i file"),&["*"]);
        if let Some(path) = dialog.pick_file() {
            self.open_path(path);
        }
    }

    fn open_path(&mut self, path: std::path::PathBuf) {
        lap("");
        match read_text(&path) {
            Ok((text, latin)) => {
                lap("file dal disco");
                let name = path.file_name().map_or_else(|| "programma.nc".into(), |n| n.to_string_lossy().into_owned());
                // UTF-16 o binario; qualche byte nullo in testa, come da certe DNC, non disturba.
                if text.matches('\0').count() * 10 > text.len() { self.s.toast(trf!("«{}» non sembra un file di testo leggibile", name), ToastKind::Warning); }
                self.open_program(text, name, None, Some((path, latin)));
            }
            Err(e) => self.s.toast(trf!("Impossibile aprire il file: {}", e),ToastKind::Warning),
        }
    }

    /// Confronta il testo dell'editor con `text` (`openDiff`): il codice a tutta larghezza finché non si chiude.
    fn open_diff(&mut self, text: String, name: String) {
        let c = self.nc_context();
        let back = self.diff.take().map_or(self.prefs.layout, |d| d.1);
        self.prefs.layout = Layout::Code;
        let inline = self.s.store.get("diffInline", false);
        self.diff = Some((diff::DiffView::new(name, &text, &self.s.text, inline, self.s.store.get("diffLoose", false), &c), back));
    }
    fn close_diff(&mut self) {
        if let Some((_, layout)) = self.diff.take() {
            self.set_layout(layout);
        }
    }

    fn set_layout(&mut self, layout: Layout) {
        self.prefs.layout = layout;
        self.s.store.set("layout", layout);
    }

    /// Suggerimenti sopra i cambi utensile e segni nel margine (`setLenses`, `renderMarkers`).
    fn sync_editor(&mut self) {
        let key = (self.s.program_id, self.s.version, (self.s.sim.as_ref().map_or(0, stock_engine::StockSim::collision_count), self.s.machine_check.as_ref().map_or(0, machine_check::Check::count)));
        if self.synced == key {
            return;
        }
        if self.synced.0 != key.0 {
            // Un altro programma chiude il confronto (non il primo caricamento, che arriva dopo l'apertura dell'app).
            if self.synced.0 != u64::MAX { self.close_diff(); }
            lap("");
            self.editor.load(&self.s.text);
            lap("testo nell'editor");
            self.sim_line = None;
        } else if self.editor.pending() || self.s.is_reading() {
            // Suggerimenti e segni si rifanno dopo la rilettura del testo modificato.
            return;
        }
        self.synced = key;
        let p = &self.s.program;
        let mut markers = std::collections::HashMap::new();
        let lenses = p.operations.iter().filter(|_| !self.s.blank()).map(|o| {
            let t = &p.tools[o.tool];
            let (num, name) = (tm_nc::js::fmt(t.hint.num), tm_nc::tools::tool_name(&self.s.defs[o.tool].name));
            markers.insert(o.line, editor::Marker::Tool(o.tool));
            (o.line, if t.source.as_deref() == Some("library") { trf!("T{} · {} — Apri nella libreria utensili", num, name) } else { trf!("T{} · {} (dal commento) — Apri nella libreria utensili", num, name) }, o.tool)
        }).collect();
        for c in self.s.events() {
            // Le collisioni prevalgono sui fuori corsa della stessa riga, come nella prima versione.
            if !c.travel || markers.get(&c.line) != Some(&editor::Marker::Collision) {
                markers.insert(c.line, if c.travel { editor::Marker::Travel } else { editor::Marker::Collision });
            }
        }
        self.editor.set_decor(lenses, markers);
        self.editor.set_tools(p.tools.iter().zip(&self.s.defs).map(|(t, d)| {
            (t.hint.num, tm_nc::tools::tool_name(&d.name), tool_detail(t, d))
        }).collect());
    }

    /// Il testo modificato nell'editor passa subito alla sessione (prima di salvare, aprire, trasformare).
    pub fn flush_editor(&mut self) {
        if let Some(t) = self.editor.take_text() {
            self.s.read_text(t);
        }
        self.s.finish_reading();
    }

    /// Riga in simulazione e scorrimento con «Segui» (`updateFrame`).
    fn sync_sim_line(&mut self) {
        let line = self.s.pose().map(|p| self.s.program.moves[p.index].line);
        self.editor.sim = line;
        if line != self.sim_line {
            self.sim_line = line;
            if self.prefs.follow && let Some(l) = line {
                self.editor.reveal(l);
            }
        }
    }

    fn keys(&mut self, ui: &Ui) {
        if !self.windows.is_empty() {
            return;
        }
        let typing = ui.ctx().memory(|m| m.focused().is_some());
        let now = ui.input(|i| i.time);
        let events = ui.input(|i| i.events.clone());
        for e in events {
            let egui::Event::Key { key, pressed: true, modifiers: m, .. } = e else { continue };
            use egui::Key::*;
            if m.ctrl && !m.command && key == G {
                // ⌃G: vai alla riga.
                if self.prefs.layout == Layout::View { self.set_layout(Layout::Split); }
                self.editor.open_goto();
                continue;
            }
            if m.command {
                match key {
                    F if !m.alt => {
                        if self.prefs.layout == Layout::View { self.set_layout(Layout::Split); }
                        self.editor.open_find();
                    }
                    // Con l'editor attivo ⌘Z lo gestisce l'editor; qui vale per quando nessun campo è attivo (dopo un comando NC).
                    Z if !typing => if m.shift { self.editor.redo(now) } else { self.editor.undo(now) },
                    Num1 | Num2 | Num3 if !m.alt => self.set_layout([Layout::Code, Layout::Split, Layout::View][key as usize - Num1 as usize]),
                    S if m.alt => { self.prefs.sidebar = !self.prefs.sidebar; self.s.store.set("sidebar", self.prefs.sidebar); }
                    I if m.alt => { self.prefs.inspector = !self.prefs.inspector; self.s.store.set("inspector", self.prefs.inspector); }
                    T if m.alt => self.open_window(Window::Tools),
                    M if m.alt => self.open_window(Window::Machines),
                    S => self.save(m.shift),
                    O => self.run(Action::OpenFile),
                    // Su macOS arrivano dalla barra di sistema.
                    N if m.alt => self.command("edit.nc.renumber", now),
                    R if m.alt => self.command("edit.nc.removeNumbers", now),
                    G => self.command("edit.gotoLine", now),
                    Q => self.command("app.quit", now),
                    Comma => self.command("app.settings", now),
                    _ => {}
                }
                continue;
            }
            if key == F11 { self.command("view.fullscreen", now); continue; }
            if typing || self.menu.is_some() {
                continue;
            }
            match key {
                Space => { let on = !self.s.playing; self.s.play(on); }
                ArrowRight if m.shift => self.s.step_operation(1),
                ArrowLeft if m.shift => self.s.step_operation(-1),
                ArrowRight => self.s.step_block(1),
                ArrowLeft => self.s.step_block(-1),
                Home => self.s.go_start(),
                End => self.s.go_end(),
                // Con il solo codice la misura non si vede: Esc è del confronto.
                Escape => if self.prefs.layout == Layout::Code || !self.stop_measure() { self.close_diff() },
                F => self.view.fit(now),
                Num0 => self.view.set_view(StandardView::Iso, now),
                Num7 => self.view.set_view(StandardView::Top, now),
                Num1 => self.view.set_view(StandardView::Front, now),
                Num3 => self.view.set_view(StandardView::Right, now),
                _ => {}
            }
        }
    }

    /// File trascinati nella finestra (`drop`).
    fn dropped(&mut self, ui: &Ui) {
        let files = ui.input(|i| i.raw.dropped_files.clone());
        let is_model = |p: &std::path::Path| p.extension().is_some_and(|e| model_import::MODEL_EXTENSIONS.contains(&e.to_string_lossy().to_ascii_lowercase().as_str()));
        let (models, programs): (Vec<_>, Vec<_>) = files.iter().map(|f| f.path().to_path_buf()).filter(|p| !p.as_os_str().is_empty()).partition(|p| is_model(p));
        if let Some(path) = programs.into_iter().next() {
            // Le finestre lavorano sul programma aperto (indice dell'utensile, posizionamento): non può cambiare sotto.
            if self.windows.is_empty() { self.open_path(path) } else { self.s.toast(tr("Chiudi prima la finestra aperta"),ToastKind::Warning) }
        }
        self.import_model_files(models);
    }
}

impl eframe::App for App {
    /// `TM_POINTER=x,y` per le catture: il mouse fermo in quel punto (suggerimenti, evidenziazioni).
    fn raw_input_hook(&mut self, _ctx: &egui::Context, raw: &mut egui::RawInput) {
        static SENT: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
        if self.shot.is_none() || SENT.swap(true, std::sync::atomic::Ordering::Relaxed) { return; }
        let Some((x, y)) = std::env::var("TM_POINTER").ok().and_then(|v| v.split_once(',').and_then(|(x, y)| Some((x.parse().ok()?, y.parse().ok()?)))) else { return };
        raw.events.push(egui::Event::PointerMoved(egui::pos2(x, y)));
    }

    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        let pal = if self.dark { theme::dark() } else { theme::light() };
        let now = ui.input(|i| i.time);
        // Windows e Linux aprono la finestra anche mezza fuori dallo schermo; macOS la fa stare da sé.
        static FITTED: std::sync::atomic::AtomicBool = std::sync::atomic::AtomicBool::new(false);
        if !ui::mac_style() && self.shot.is_none() && let Some(monitor) = ui.input(|i| i.viewport().monitor_size)
            && !FITTED.swap(true, std::sync::atomic::Ordering::Relaxed) && too_small(monitor) {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Maximized(true));
        }
        self.dropped(ui);
        self.poll_imports(&ui.ctx().clone());
        #[cfg(target_os = "macos")]
        for id in self.native_menu.as_ref().map(|m| m.events()).unwrap_or_default() {
            self.command(&id, now);
        }
        if let Some(id) = self.queued.take() { self.command(&id, now); }
        self.keys(ui);
        if ui.input(|i| i.viewport().close_requested()) { self.close_requested(); }
        // Titolo come `window:setDocument` (nella finestra senza barra si vede in Finestra e in Mission Control).
        let title = if self.s.file_name.is_empty() { "ToolMotion".to_string() } else { format!("{} — ToolMotion", if self.s.dirty() { trf!("{} — modificato", self.s.file_name) } else { self.s.file_name.clone() }) };
        if title != self.title {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Title(title.clone()));
            self.title = title;
        }
        if self.s.poll_reading() { ui.ctx().request_repaint(); }
        if self.s.playing {
            let dt = self.last_frame.map_or(0.0, |t| now - t);
            self.s.tick(dt, self.prefs.speed, self.prefs.stop);
            ui.ctx().request_repaint();
        }
        // Il grezzo all'istante mostrato si prepara in background: si ridisegna finché il motore lavora.
        self.s.poll_engine();
        if self.s.machine_check.as_ref().is_some_and(|c| c.issues().is_none()) { ui.ctx().request_repaint_after(std::time::Duration::from_millis(100)); }
        if self.still.0 != self.s.time { self.still = (self.s.time, now); }
        // Mentre si trascina la barra o si va avanti a blocchi il tempo cambia di continuo: resta il disegno della GPU, che
        // segue subito, e non parte un confronto per ogni istante.
        let comparing = self.comparing() && now - self.still.1 >= 0.2;
        if let Some(sim) = &self.s.sim {
            sim.hold(self.s.playing);
            sim.request(self.s.time, comparing || self.prefs.view.stock_transparent || self.prefs.view.section || !self.view.stock_on_gpu || tm_nc::machines::is_lathe(&self.s.machine), true);
            if !sim.settled() { ui.ctx().request_repaint_after(std::time::Duration::from_millis(50)); }
        }
        self.s.poll_compare(comparing);
        if self.compare_pending() { ui.ctx().request_repaint_after(std::time::Duration::from_millis(50)); }
        self.last_frame = Some(now);
        // Di più messaggi insieme se ne vede uno: un avviso non sparisce sotto un'informazione.
        let toasts = std::mem::take(&mut self.s.toasts);
        if let Some(t) = toasts.iter().rfind(|t| t.kind == ToastKind::Warning).or(toasts.last()) { self.toast = Some((t.clone(), now + 3.4)); }
        self.sync_editor();
        self.sync_sim_line();

        ui.painter().rect_filled(ui.max_rect(), 0.0, pal.bg_side);
        let mut full = ui.max_rect();
        if !ui::mac_style() {
            let bar = Rect::from_min_size(full.min, vec2(full.width(), MENU_H));
            self.menu_row(ui, &pal, bar);
            full.min.y = bar.bottom();
        }
        let title = Rect::from_min_max(full.min, pos2(full.right(), full.top() + TITLEBAR_H));
        let status = Rect::from_min_max(pos2(full.left(), full.bottom() - STATUS_H), full.max);
        let main = Rect::from_min_max(pos2(full.left(), title.bottom()), pos2(full.right(), status.top()));
        self.title_bar(ui, &pal, title);
        let toast_area = self.main_area(ui, &pal, main);
        self.status_bar(ui, &pal, status);
        self.windows_ui(&ui.ctx().clone(), &pal);
        // Sopra le finestre e con ogni disposizione: anche «Salvataggio non riuscito» in «Solo programma».
        self.toast_pill(&ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, egui::Id::unique("toast"))), &pal, toast_area, now);
        if let Some(menu) = self.menu.take() {
            let icons = self.icons.clone();
            match menu::show(ui, &Cx { pal: &pal, icons: &icons }, &menu) {
                Outcome::Open => self.menu = Some(menu),
                Outcome::Close => {}
                Outcome::Chosen(a) => self.run(a),
            }
        }
        self.screenshot(ui);
        self.play_test(ui);
    }
}

/// `toolTooltip`: tipo, diametro, sporgenza, attacco e se viene dal commento.
fn tool_detail(t: &tm_nc::gcode::ProgramTool, d: &tm_nc::tools::Tool) -> String {
    let from_comment = if t.source.as_deref() == Some("library") { String::new() } else { format!(" · {}", tr("dedotto dal commento")) };
    let kind = tr(tm_nc::tools::type_label(&d.kind));
    match &d.insert {
        Some(i) => format!("{kind} · {}{from_comment}", trf!("inserto {}", tm_nc::lathe_tools::insert_caption(&d.kind, i))),
        None => format!("{kind} · Ø{} mm · {} · {}{from_comment}", format::f3(d.diameter),
            trf!("sporgenza {} mm", format::f3(d.stickout)), tr(&tm_nc::tools::holder_by_id(Some(&d.holder_id)).name)),
    }
}

/// Il segno su un punto: pieno su un vertice, vuoto altrove.
fn point_mark(p: &egui::Painter, pal: &Pal, at: egui::Pos2, corner: bool) {
    p.circle(at, 5.5, if corner { pal.accent } else { Color32::TRANSPARENT }, Stroke::new(4.0, Color32::WHITE));
    p.circle_stroke(at, 5.5, Stroke::new(2.0, pal.accent));
}

/// Le catture chieste con `TM_SHOT`: una, o `TM_FRAMES` a istanti equidistanti.
struct Shot { file: std::path::PathBuf, frames: u32, k: usize, count: usize, since: f64, base: Option<[f64; 3]> }

/// `TM_TIME=0.5` (un istante) o `TM_TIME=0.1..0.9` (gli estremi della sequenza), come frazioni del programma.
fn shot_times() -> Option<(f64, f64)> {
    let v = std::env::var("TM_TIME").ok()?;
    let (a, b) = v.split_once("..").unwrap_or((&v, &v));
    Some((a.parse().ok()?, b.parse().ok()?))
}

impl Shot {
    fn new(file: std::path::PathBuf) -> Shot {
        let count = std::env::var("TM_FRAMES").ok().and_then(|n| n.parse().ok()).unwrap_or(1).max(1);
        Shot { file, frames: 0, k: 0, count, since: 0.0, base: None }
    }
    fn path(&self) -> std::path::PathBuf {
        if self.count == 1 { return self.file.clone(); }
        self.file.with_file_name(format!("{}_{:03}.png", self.file.file_stem().unwrap_or_default().to_string_lossy(), self.k))
    }
    fn time(&self) -> f64 {
        let (a, b) = shot_times().unwrap_or((0.0, 1.0));
        a + (b - a) * self.progress()
    }
    fn progress(&self) -> f64 { self.k as f64 / (self.count - 1).max(1) as f64 }
    /// `TM_CAMERA=giro,alzata,distanza..giro,alzata,distanza`: gradi in più e fattore sulla distanza, all'inizio e alla fine
    /// della sequenza; parte e arriva piano.
    fn camera(&self) -> Option<[f64; 3]> {
        let v = std::env::var("TM_CAMERA").ok()?;
        let read = |s: &str| -> Option<[f64; 3]> { s.split(',').map(|n| n.parse().ok()).collect::<Option<Vec<f64>>>()?.try_into().ok() };
        let (a, b) = v.split_once("..").unwrap_or((&v, &v));
        let (a, b, t) = (read(a)?, read(b)?, self.progress());
        let t = t * t * (3.0 - 2.0 * t);
        Some(std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t))
    }
}

/// Lavoro dato alla scheda grafica, contato per `TM_PLAY`: non dipende dal carico del computer. `Missed`: passate già
/// iniziate che non si vedono asportate, sommate sui fotogrammi (vedi `stock_pass`).
#[derive(Clone, Copy)]
pub enum Count { Scenes, Points, PathPoints, Triangles, StockTriangles, StockFull, StockPartial, Missed }
static COUNTS: [AtomicU64; 8] = [const { AtomicU64::new(0) }; 8];
const COUNT_NAMES: [&str; 8] = ["scene", "punti_linea", "punti_percorso", "triangoli", "triangoli_grezzo", "grezzo_intero", "grezzo_parziale", "passate_fuori"];
pub fn count(what: Count, n: usize) { COUNTS[what as usize].fetch_add(n as u64, Ordering::Relaxed); }

/// Secondi di CPU del thread chiamante o di tutto il processo.
/// shortcut: 0 su Linux, dove `libc` non è fra le dipendenze; aggiungerla se si misura anche lì.
fn cpu_seconds(thread: bool) -> f64 {
    #[cfg(target_os = "macos")]
    {
        let mut t = libc::timespec { tv_sec: 0, tv_nsec: 0 };
        // SAFETY: scrive solo in `t`.
        unsafe { libc::clock_gettime(if thread { libc::CLOCK_THREAD_CPUTIME_ID } else { libc::CLOCK_PROCESS_CPUTIME_ID }, &mut t) };
        t.tv_sec as f64 + t.tv_nsec as f64 * 1e-9
    }
    #[cfg(windows)]
    {
        use windows_sys::Win32::Foundation::FILETIME;
        use windows_sys::Win32::System::Threading::{GetCurrentProcess, GetCurrentThread, GetProcessTimes, GetThreadTimes};
        let [mut born, mut ended, mut kernel, mut user] = [FILETIME::default(); 4];
        // SAFETY: scrivono solo nei quattro FILETIME.
        let ok = unsafe {
            if thread { GetThreadTimes(GetCurrentThread(), &mut born, &mut ended, &mut kernel, &mut user) }
            else { GetProcessTimes(GetCurrentProcess(), &mut born, &mut ended, &mut kernel, &mut user) }
        };
        // I FILETIME contano a passi di 100 ns; il sistema li aggiorna ogni 15 ms circa: per un fotogramma sono grossolani.
        let seconds = |t: FILETIME| (u64::from(t.dwHighDateTime) << 32 | u64::from(t.dwLowDateTime)) as f64 * 1e-7;
        if ok == 0 { 0.0 } else { seconds(kernel) + seconds(user) }
    }
    #[cfg(not(any(target_os = "macos", windows)))]
    { let _ = thread; 0.0 }
}

/// Tappa finita adesso su questo thread, su stderr e solo con `TM_PLAY`: ms di orologio e di CPU dalla tappa prima.
/// Con un nome vuoto si riparte da qui senza scrivere.
pub fn lap(name: &str) {
    static ON: std::sync::LazyLock<bool> = std::sync::LazyLock::new(|| std::env::var_os("TM_PLAY").is_some());
    thread_local!(static LAST: std::cell::Cell<Option<(std::time::Instant, f64)>> = const { std::cell::Cell::new(None) });
    if !*ON { return; }
    if let Some((at, cpu)) = LAST.get().filter(|_| !name.is_empty()) {
        eprintln!("TM_TAPPA {name}: {:.1} ms, CPU {:.1}", at.elapsed().as_secs_f64() * 1000.0, (cpu_seconds(true) - cpu) * 1000.0);
    }
    LAST.set(Some((std::time::Instant::now(), cpu_seconds(true))));
}

/// Mediana, 95° percentile e massimo, in millisecondi.
fn spread(seconds: &mut [f64]) -> String {
    seconds.sort_by(f64::total_cmp);
    let at = |q: usize| seconds.get((seconds.len() * q / 100).min(seconds.len().saturating_sub(1))).copied().unwrap_or(0.0) * 1000.0;
    format!("{:.2}/{:.2}/{:.2}", at(50), at(95), at(100))
}

/// La misura chiesta con `TM_PLAY`. Gli istanti sono [orologio, CPU di questo thread, CPU del processo], in secondi.
#[derive(Default)]
struct PlayTest {
    opened: Option<std::time::Instant>,
    frames: u32,
    /// Istanti, contatori e versione del grezzo quando è partita la riproduzione.
    start: Option<([f64; 3], [u64; 8], u64)>,
    last: [f64; 3],
    time: f64,
    /// Secondi di programma percorsi.
    program: f64,
    intervals: Vec<f64>,
    cpu: Vec<f64>,
    /// Fotogrammi fermi ad aspettare il precalcolo, e arresti sugli eventi (si riparte subito).
    waiting: u32,
    stops: u32,
}

impl App {
    fn play_test(&mut self, ui: &Ui) {
        let Some(t) = &mut self.play_test else { return };
        ui.ctx().request_repaint();
        let now = [t.opened.get_or_insert_with(std::time::Instant::now).elapsed().as_secs_f64(), cpu_seconds(true), cpu_seconds(false)];
        let counts = std::array::from_fn(|k| COUNTS[k].load(Ordering::Relaxed));
        let version = self.s.sim.as_ref().map_or(0, |s| s.shown().0);
        let edit = std::env::var_os("TM_PLAY_MODIFICA").is_some();
        t.frames += 1;
        // Fuori posto apposta: una finestra dell'app aperta dopo non la copre tutta (macOS non disegna quelle coperte).
        if t.frames == 1 { ui.ctx().send_viewport_cmd(egui::ViewportCommand::OuterPosition(pos2(0.0, 60.0))); }
        let Some((from, counted, first)) = t.start else {
            let busy = self.view.loading() || (std::env::var_os("TM_PLAY_SUBITO").is_none() && self.s.busy());
            if t.frames >= 30 && !busy {
                (t.start, t.last) = (Some((now, counts, version)), now);
                self.s.play(!edit);
                if edit { self.editor.transform(false, |l| { let mut l = l.to_vec(); let k = l.len() / 2; l[k].push(' '); l }); }
                t.time = self.s.time;
            }
            return;
        };
        t.intervals.push(now[0] - t.last[0]);
        t.cpu.push(now[1] - t.last[1]);
        t.last = now;
        t.program += self.s.time - t.time;
        t.time = self.s.time;
        if self.s.waiting { t.waiting += 1; }
        let end = self.s.time >= self.s.program.stats.total_time;
        if now[0] - from[0] < 10.0 && !end {
            if !self.s.playing && !edit { t.stops += 1; self.s.play(true); }
            return;
        }
        eprint!("TM_PLAY velocita={} pronto_s={:.1} secondi={:.2} programma_s={:.1} fotogrammi={} intervallo_ms={} cpu_ui_ms={} cpu_processo_s={:.2} attese={} arresti={} superfici={}",
            self.prefs.speed, from[0], now[0] - from[0], t.program, t.intervals.len(), spread(&mut t.intervals), spread(&mut t.cpu), now[2] - from[2], t.waiting, t.stops, version.saturating_sub(first));
        for (k, name) in COUNT_NAMES.iter().enumerate() { eprint!(" {name}={}", counts[k] - counted[k]); }
        eprintln!();
        self.play_test = None;
        self.closing = true;
        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
    }

    /// La vista chiede il confronto con il pezzo finito: in riproduzione no, resta il disegno della GPU.
    fn comparing(&self) -> bool {
        let v = &self.prefs.view;
        v.color_mode == ColorMode::Compare && v.show_stock && !self.s.playing && self.s.sim.is_some() && self.s.finished().next().is_some()
    }
    /// Chiesto e non ancora pronto; se la superficie non arriverà non si aspetta.
    fn compare_pending(&self) -> bool { self.comparing() && !self.s.sim.as_ref().is_some_and(|s| s.failed()) && self.s.compare.as_ref().is_none_or(|c| c.outcome().is_none()) }

    fn screenshot(&mut self, ui: &mut Ui) {
        let pending = self.compare_pending();
        let Some(shot) = &mut self.shot else { return };
        shot.frames += 1;
        ui.ctx().request_repaint();
        let now = ui.input(|i| i.time);
        let busy = self.view.loading() || self.s.busy() || pending;
        if [1, 10, 20, 28, 30].contains(&shot.frames) {
            eprintln!("TM_SHOT: fotogramma {} a {now:.1} s, macchina {}, calcolo {}", shot.frames, if self.view.loading() { "in lettura" } else { "pronta" }, if self.s.busy() { "in corso" } else { "finito" });
        }
        if shot.frames == 29 && busy && now - shot.since < 180.0 { shot.frames = 28; }
        // La telecamera di partenza è quella adattata al pezzo a scena pronta: prima cambia ancora.
        if (shot.frames >= 29 || shot.base.is_some()) && let Some([yaw, pitch, far]) = shot.camera() {
            let cam = &mut self.view.cam;
            let base = *shot.base.get_or_insert([cam.yaw, cam.pitch, cam.distance]);
            self.view.touched = true;
            (cam.yaw, cam.pitch, cam.distance) = (base[0] + yaw.to_radians(), base[1] + pitch.to_radians(), base[2] * far);
        }
        let last = shot.k + 1 == shot.count;
        if shot.frames == 33 && !last {
            // La cattura prende il disegno che segue la richiesta: l'istante nuovo si mette dopo. Poi pochi giri perché
            // la scena chieda il grezzo, e si aspetta il motore.
            (shot.k, shot.frames, shot.since) = (shot.k + 1, 24, now);
            let time = shot.time();
            self.s.set_time(time * self.s.program.stats.total_time);
            return;
        }
        if shot.frames != 30 { return; }
        let (path, ctx) = (shot.path(), ui.ctx().clone());
        // Dopo l'ultima cattura si esce anche con modifiche non salvate.
        self.closing = last;
        ui.ctx().send_viewport_cmd(egui::ViewportCommand::Screenshot(egui::ScreenshotCallback::new(move |image| {
            let [w, h] = image.size;
            let rgba: Vec<u8> = image.pixels.iter().flat_map(|c| c.to_srgba_unmultiplied()).collect();
            if let Err(e) = image::save_buffer(&path, &rgba, w as u32, h as u32, image::ColorType::Rgba8) {
                eprintln!("TM_SHOT: {e}");
            }
            if last { ctx.send_viewport_cmd(egui::ViewportCommand::Close); }
            ctx.request_repaint();
        })));
    }

    // ================= Barra del titolo =================

    /// I menu dentro la finestra, dove il sistema non ha una sua barra. Aperto uno, si passa agli altri col mouse.
    fn menu_row(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let p = ui.painter().clone();
        p.rect_filled(rect, 0.0, pal.bg_side);
        p.hline(rect.x_range(), rect.bottom() - 0.5, Stroke::new(1.0, pal.sep));
        if self.menu.is_none() { self.focus = ui.ctx().memory(|m| m.focused()); }
        let (mut x, menus) = (rect.left() + 4.0, menu_bar::menus(false));
        let anchors: Vec<Rect> = menus.iter().map(|(title, _)| {
            let r = Rect::from_min_size(pos2(x, rect.top() + 2.0), vec2(ui::text_width(&p, title, font(12.5, 400)) + 18.0, rect.height() - 5.0));
            x = r.right();
            r
        }).collect();
        let open = self.menu.as_ref().and_then(|m| anchors.iter().position(|a| *a == m.anchor));
        for (i, ((title, entries), r)) in menus.into_iter().zip(&anchors).enumerate() {
            let hit = ui.interact(*r, ui.scope_id().with(("menu-row", i)), egui::Sense::click());
            if hit.hovered() || open == Some(i) { p.rect_filled(*r, 5.0, pal.fill); }
            p.text(r.center(), Align2::CENTER_CENTER, title, font(12.5, 400), pal.text);
            let wanted = hit.clicked() || self.open_bar_menu == Some(i) || (open.is_some_and(|o| o != i) && ui.rect_contains_pointer(*r));
            if wanted {
                self.open_bar_menu = None;
                self.toggle_menu(Menu::down(*r, menu::bar_items(entries), 260.0));
            }
        }
    }

    fn title_bar(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let p = ui.painter().clone();
        p.rect_filled(rect, 0.0, pal.bg_side);
        p.hline(rect.x_range(), rect.bottom() - 0.5, Stroke::new(1.0, pal.sep));
        // Trascinare lo sfondo sposta la finestra, il doppio clic la ingrandisce (come macOS). Altrove c'è la barra del titolo.
        let drag = ui.interact(rect, ui.scope_id().with("titlebar"), if ui::mac_style() { egui::Sense::click_and_drag() } else { egui::Sense::hover() });
        if drag.drag_started() {
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::StartDrag);
        }
        if drag.double_clicked() {
            let max = ui.input(|i| i.viewport().maximized.unwrap_or(false));
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Maximized(!max));
        }
        let icons = self.icons.clone();
        let cx = Cx { pal, icons: &icons };
        let y = rect.center().y;
        // Sinistra: spazio dei semafori (68), barra laterale, Apri con il menu degli esempi.
        let mut x = rect.left() + if ui::mac_style() { 12.0 + 68.0 + 6.0 } else { 8.0 };
        if ui::icon_btn(ui, &cx, Rect::from_min_size(pos2(x, y - 14.0), vec2(32.0, 28.0)), "tb-sidebar", "sidebar-left", false, true).clicked() {
            self.prefs.sidebar = !self.prefs.sidebar;
            self.s.store.set("sidebar", self.prefs.sidebar);
        }
        x += 32.0 + 6.0;
        let (open, w) = ui::tb_btn(ui, &cx, pos2(x, y - 14.0), "tb-open", "folder", tr("Apri"));
        if open.clicked() {
            self.run(Action::OpenFile);
        }
        x += w - 4.0;
        let chev = Rect::from_min_size(pos2(x, y - 14.0), vec2(26.0, 28.0));
        let r = ui.interact(chev, ui.scope_id().with("tb-samples"), egui::Sense::click());
        if r.hovered() {
            p.rect_filled(chev, 7.0, pal.fill);
        }
        self.icons.paint(&p, "chevron-down", chev.center(), 14.0, pal.text2);
        if r.clicked() {
            let mut items = vec![Item::Header(tr("Programmi di esempio").into())];
            items.extend(SAMPLES.iter().enumerate().map(|(i, s)| Item::detailed(tr(s.name), tr(s.detail), Some("doc"), Action::OpenSample(i))));
            items.extend([Item::Sep, Item::detailed(tr("Apri un file…"), tr("Oppure trascinalo nella finestra"),Some("folder"), Action::OpenFile)]);
            self.toggle_menu(Menu::down(chev, items, 300.0));
        }

        // Destra, da destra verso sinistra.
        let mut r = rect.right() - 12.0;
        r -= 32.0;
        if ui::icon_btn(ui, &cx, Rect::from_min_size(pos2(r, y - 14.0), vec2(32.0, 28.0)), "tb-inspector", "sidebar-right", false, true).clicked() {
            self.prefs.inspector = !self.prefs.inspector;
            self.s.store.set("inspector", self.prefs.inspector);
        }
        r -= 6.0 + 32.0;
        if ui::icon_btn(ui, &cx, Rect::from_min_size(pos2(r, y - 14.0), vec2(32.0, 28.0)), "tb-theme", if self.dark { "sun" } else { "moon" }, false, true).clicked() {
            self.set_theme(Some(if self.dark { "light" } else { "dark" }));
        }
        r -= 6.0 + 110.0;
        let seg = Rect::from_min_size(pos2(r, y - 14.0), vec2(110.0, 28.0));
        let layouts = [Layout::Code, Layout::Split, Layout::View];
        let active = layouts.iter().position(|l| *l == self.prefs.layout).unwrap_or(1);
        if let Some(i) = ui::segmented(ui, &cx, seg, "layout", &[Seg::Icon("code"), Seg::Icon("split"), Seg::Icon("cube")], active, 12.0) {
            self.set_layout(layouts[i]);
        }
        r -= 6.0 + 6.0;
        let wm = 8.0 + 17.0 + 6.0 + ui::text_width(&p, tr("Macchine"), font(13.0, 500)) + 10.0;
        let wu = 8.0 + 17.0 + 6.0 + ui::text_width(&p, tr("Utensili"), font(13.0, 500)) + 10.0;
        if ui::tb_btn(ui, &cx, pos2(r - wm, y - 14.0), "tb-machines", "machine", tr("Macchine")).0.clicked() {
            self.open_window(Window::Machines);
        }
        if ui::tb_btn(ui, &cx, pos2(r - wm - wu, y - 14.0), "tb-tools", "tool", tr("Utensili")).0.clicked() {
            self.open_window(Window::Tools);
        }

        // Centro: nome del file, «Modificato» e riassunto del programma.
        let program = &self.s.program;
        let tools = program.tools.len();
        let machine = tr(&self.s.machine.name).to_owned();
        let sub = if self.s.blank() { machine } else { [
            program.program_number.clone(),
            Some(trf!("{} righe", f1(program.lines.len() as f64))),
            Some(if tools == 1 { trf!("{} utensile", 1) } else { trf!("{} utensili", tools) }),
            Some(fmt_time(program.stats.total_time)),
            Some(machine),
        ].into_iter().flatten().filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" · ") };
        // Fra il menu degli esempi e «Utensili»; a finestra larga resta in mezzo.
        let (lo, hi) = (chev.right() + 8.0, r - wm - wu - 8.0);
        let max = (rect.width() * 0.46).min(hi - lo);
        // shortcut: durante i 450 ms prima della rilettura il testo conta come modificato anche se è tornato uguale al salvato.
        let dirty = self.s.dirty() || self.editor.pending();
        let badge_w = if dirty { 6.0 + ui::text_width(&p, tr("Modificato"),font(10.5, 500)) + 14.0 } else { 0.0 };
        let name_w = ui::text_width(&p, &self.s.file_name, font(13.0, 600)).min(max - badge_w).max(0.0);
        let cy = rect.top() + 18.9;
        let left = (rect.center().x - (name_w + badge_w) / 2.0).min(hi - name_w - badge_w).max(lo);
        ui::text_clip(&p, pos2(left, cy), Align2::LEFT_CENTER, &self.s.file_name, font(13.0, 600), pal.text, name_w);
        if dirty {
            let b = Rect::from_min_size(pos2(left + name_w + 6.0, cy - 8.0), vec2(badge_w - 6.0, 16.0));
            p.rect_filled(b, 8.0, pal.orange.gamma_multiply(0.14));
            p.text(b.center(), Align2::CENTER_CENTER, tr("Modificato"),font(10.5, 500), pal.orange);
        }
        if rect.width() > 980.0 {
            let w = ui::text_width(&p, &sub, font(11.0, 400)).min(max).max(0.0);
            let left = (rect.center().x - w / 2.0).min(hi - w).max(lo);
            ui::text_clip(&p, pos2(left, rect.top() + 34.3), Align2::LEFT_CENTER, &sub, font(11.0, 400), pal.text2, w);
        }
    }

    // ================= Area principale =================

    fn main_area(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) -> Rect {
        self.compare_rect = None;
        let mut work = rect;
        let (sidebar_w, inspector_w) = panel_widths(rect.width());
        // shortcut: sotto i 980 punti la barra laterale si nasconde sempre (la prima versione la lascia se riaperta a mano).
        if self.prefs.sidebar && rect.width() > 980.0 {
            let side = Rect::from_min_max(rect.min, pos2(rect.left() + sidebar_w, rect.bottom()));
            self.sidebar_panel(ui, pal, side);
            work.min.x = side.right();
        }
        if self.prefs.inspector {
            let max = (rect.width() * 0.45).max(inspector_w);
            let w = self.insp_drag.or(self.prefs.inspector_width).unwrap_or(inspector_w).clamp(inspector_w.min(260.0), max);
            let insp = Rect::from_min_max(pos2(rect.right() - w, rect.top()), rect.max);
            self.inspector_panel(ui, pal, insp);
            self.inspector_edge(ui, pal, rect, insp, max);
            work.max.x = insp.left();
        }
        ui.painter().rect_filled(work, 0.0, pal.bg_content);
        let code_w = match self.prefs.layout {
            Layout::Code => work.width(),
            Layout::Split => self.code_drag.or(self.prefs.code_width).unwrap_or((work.width() * 0.42).round()).clamp(240.0, (work.width() - 320.0).max(240.0)),
            Layout::View => 0.0,
        };
        if code_w > 0.0 {
            self.code_pane(ui, pal, Rect::from_min_max(work.min, pos2(work.left() + code_w, work.bottom())));
        }
        if self.prefs.layout == Layout::Split {
            self.splitter(ui, pal, work, code_w);
        }
        if self.prefs.layout == Layout::Code { return Rect::from_min_max(pos2(work.left(), work.top() + 40.0), work.max); }
        let left = if self.prefs.layout == Layout::Split { work.left() + code_w + 1.0 } else { work.left() };
        let view = Rect::from_min_max(pos2(left, work.top()), work.max);
        self.view_pane(ui, pal, view);
        view
    }

    /// Il bordo sinistro del pannello a destra: trascinabile (fra 260 punti e il 45 % della finestra), doppio clic per
    /// tornare alla larghezza iniziale.
    fn inspector_edge(&mut self, ui: &Ui, pal: &Pal, rect: Rect, insp: Rect, max: f32) {
        let line = Rect::from_min_size(pos2(insp.left(), insp.top()), vec2(1.0, insp.height()));
        let r = ui.interact(line.expand2(vec2(4.0, 0.0)), ui.scope_id().with("inspector-edge"), egui::Sense::click_and_drag());
        let hot = r.hovered() || r.dragged();
        if hot {
            ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeColumn);
            ui.painter().rect_filled(line, 0.0, pal.accent);
        }
        if r.dragged()
            && let Some(pos) = r.interact_pointer_pos()
        {
            self.insp_drag = Some((rect.right() - pos.x).clamp(260.0, max));
        }
        if r.drag_stopped()
            && let Some(w) = self.insp_drag.take()
        {
            self.prefs.inspector_width = Some(w);
            self.s.store.set("inspectorWidth", w);
        }
        if r.double_clicked() {
            self.prefs.inspector_width = None;
            self.s.store.set("inspectorWidth", serde_json::Value::Null);
        }
    }

    /// Il divisore fra codice e vista: trascinabile, doppio clic per tornare al 42%.
    fn splitter(&mut self, ui: &Ui, pal: &Pal, work: Rect, code_w: f32) {
        let line = Rect::from_min_size(pos2(work.left() + code_w, work.top()), vec2(1.0, work.height()));
        let r = ui.interact(line.expand2(vec2(4.0, 0.0)), ui.scope_id().with("splitter"), egui::Sense::click_and_drag());
        let hot = r.hovered() || r.dragged();
        if hot {
            ui.ctx().set_cursor_icon(egui::CursorIcon::ResizeColumn);
        }
        ui.painter().rect_filled(line, 0.0, if hot { pal.accent } else { pal.sep_strong });
        if r.dragged()
            && let Some(pos) = r.interact_pointer_pos()
        {
            self.code_drag = Some((pos.x - work.left()).clamp(240.0, (work.width() - 320.0).max(240.0)));
        }
        if r.drag_stopped()
            && let Some(w) = self.code_drag.take()
        {
            self.prefs.code_width = Some(w);
            self.s.store.set("codeWidth", w);
        }
        if r.double_clicked() {
            self.prefs.code_width = None;
            self.s.store.set("codeWidth", serde_json::Value::Null);
        }
    }

    fn code_pane(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let icons = self.icons.clone();
        let cx = Cx { pal, icons: &icons };
        let p = ui.painter().clone();
        let bar = Rect::from_min_size(rect.min, vec2(rect.width(), 40.0));
        p.hline(bar.x_range(), bar.bottom() - 0.5, Stroke::new(1.0, pal.sep));
        let top = bar.center().y - 13.0;
        let mut x = bar.left() + 10.0;
        let narrow = rect.width() <= 470.0;
        let label = |l: &'static str| if narrow { "" } else { l };
        let (find, w) = ui::pane_btn(ui, &cx, pos2(x, top), "find", "search", label(tr("Cerca")), false);
        if find.clicked() {
            self.editor.open_find();
        }
        x += w + 6.0;
        let (nc, w) = ui::pane_btn(ui, &cx, pos2(x, top), "nc", "list-numbers", label(tr("Comandi NC")), !narrow);
        if nc.clicked() {
            let items = NC_COMMANDS.iter().map(|c| match (c.sep, c.id) {
                (Some(true), _) | (_, None) => Item::Sep,
                (_, Some(id)) => Item::Entry {
                    label: tr(c.label.unwrap_or(id)).into(),
                    detail: c.detail.map(|d| tr(d).into()),
                    icon: c.icon,
                    // Nella tabella sono scritte come su macOS, tutte con ⌥⌘.
                    shortcut: c.shortcut.and_then(|k| k.chars().last()).map(|k| ui::keys_label(&format!("CmdOrCtrl+Alt+{k}"))),
                    action: if id == "renumber" { Action::Renumber } else { Action::Nc(id) },
                },
            }).collect();
            self.toggle_menu(Menu::down(nc.rect, items, 290.0));
        }
        x += w + 6.0;
        let (compare, _) = ui::pane_btn(ui, &cx, pos2(x, top), "compare", "compare", label(tr("Confronta")), !narrow);
        self.compare_rect = Some(compare.rect);
        if compare.clicked() {
            let items = self.compare_items();
            self.toggle_menu(Menu::down(compare.rect, items, 300.0));
        }
        let mut r = bar.right() - 8.0 - 28.0;
        if ui::icon_btn(ui, &cx, Rect::from_min_size(pos2(r, top), vec2(28.0, 26.0)), "follow", "target", self.prefs.follow, true).clicked() {
            self.prefs.follow = !self.prefs.follow;
            self.s.store.set("follow", self.prefs.follow);
            if self.prefs.follow && let Some(l) = self.sim_line {
                self.editor.reveal(l);
            }
        }
        r -= 6.0 + 28.0;
        if ui::icon_btn(ui, &cx, Rect::from_min_size(pos2(r, top), vec2(28.0, 26.0)), "save", "save", false, self.s.dirty() || self.editor.pending()).clicked() {
            self.save(false);
        }
        r -= 6.0 + 28.0;
        if rect.width() > 300.0 && ui::icon_btn(ui, &cx, Rect::from_min_size(pos2(r, top), vec2(28.0, 26.0)), "goto", "goto", false, true).clicked() {
            self.editor.open_goto();
        }
        let body = Rect::from_min_max(pos2(rect.left(), bar.bottom()), rect.max);
        if self.diff.is_some() {
            self.diff_pane(ui, &cx, body);
            return;
        }
        let active = self.windows.is_empty() && self.menu.is_none();
        for e in self.editor.show(ui, &cx, body, active) {
            match e {
                EditorEvent::Seek(line) => self.s.seek_line(line),
                // Cursore nel codice: la simulazione va alla riga senza far scorrere l'editor (`fromEditor`).
                EditorEvent::Cursor(line) => if !self.s.playing {
                    self.s.seek_line(line);
                    self.sim_line = self.s.pose().map(|p| self.s.program.moves[p.index].line);
                },
                EditorEvent::Tool(i) => self.open_tools(Some(i)),
                EditorEvent::ToolNum(n) => {
                    let i = self.s.program.tools.iter().position(|t| t.hint.num == n);
                    self.open_tools(i);
                }
                EditorEvent::Text(t) => { self.s.read_text(t); ui.ctx().request_repaint(); }
            }
        }
    }

    /// Le scelte di «Confronta» (`compareMenu`).
    fn compare_items(&self) -> Vec<Item> {
        let mut items = vec![
            Item::Header(trf!("Confronta «{}» con", self.s.file_name)),
            Item::detailed(tr("Versione all’apertura"), if self.s.text == self.s.original_text { tr("Nessuna modifica finora") } else { tr("Modifiche fatte da quando hai aperto il file") },Some("undo"), Action::CompareOriginal),
        ];
        if self.s.saved_text != self.s.original_text {
            items.push(Item::entry(tr("Ultimo salvataggio"),Some("save"), Action::CompareSaved));
        }
        items.push(Item::detailed(tr("File dal disco…"), tr("Ad esempio una revisione precedente del programma"), Some("folder"), Action::CompareFile));
        items.extend([Item::Sep, Item::Header(tr("Programmi di esempio").into())]);
        items.extend(SAMPLES.iter().enumerate().filter(|(_, s)| s.file != self.s.file_name).map(|(i, s)| Item::entry(tr(s.name), Some("doc"), Action::CompareSample(i))));
        items
    }

    /// Un comando della barra dei menu (`menuCommand` nella prima versione).
    fn command(&mut self, id: &str, now: f64) {
        // Gli appunti valgono anche nei campi delle finestre, come i ruoli cut/copy/paste della prima versione.
        let key = |key| egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers: egui::Modifiers::COMMAND };
        let event = match id {
            "edit.cut" => Some(egui::Event::Cut),
            "edit.copy" => Some(egui::Event::Copy),
            "edit.paste" => clipboard_text().map(egui::Event::Paste),
            "edit.selectAll" => Some(key(egui::Key::A)),
            _ => None,
        };
        if let Some(e) = event {
            self.ctx.input_mut(|i| i.events.push(e));
            return;
        }
        if !self.windows.is_empty() && id != "help.about" && id != "app.quit" {
            return;
        }
        let code = |a: &mut App| if a.prefs.layout == Layout::View { a.set_layout(Layout::Split) };
        match id {
            "help.about" => self.push_window(windows::Win::About),
            // La voce Esci del menu passa dalla stessa chiusura del pulsante rosso.
            "app.quit" => self.ctx.send_viewport_cmd(egui::ViewportCommand::Close),
            "file.open" => self.run(Action::OpenFile),
            "file.save" => self.save(false),
            "file.saveAs" => self.save(true),
            "file.report" => self.save_report(),
            "edit.undo" => self.editor.undo(now),
            "edit.redo" => self.editor.redo(now),
            "edit.find" => { code(self); self.editor.open_find(); }
            "edit.gotoLine" => { code(self); self.editor.open_goto(); }
            "edit.nc.renumber" => self.open_renumber(),
            "edit.nc.scaleFeeds" => self.run(Action::Nc("scaleFeeds")),
            "edit.nc.removeNumbers" => self.run(Action::Nc("removeNumbers")),
            "edit.compare" => if let Some(r) = self.compare_rect {
                let items = self.compare_items();
                self.toggle_menu(Menu::down(r, items, 300.0));
            },
            "view.layout.code" => self.set_layout(Layout::Code),
            "view.layout.split" => self.set_layout(Layout::Split),
            "view.layout.view" => self.set_layout(Layout::View),
            "view.sidebar" => { self.prefs.sidebar = !self.prefs.sidebar; self.s.store.set("sidebar", self.prefs.sidebar); }
            "view.inspector" => { self.prefs.inspector = !self.prefs.inspector; self.s.store.set("inspector", self.prefs.inspector); }
            "view.theme" => self.set_theme(Some(if self.dark { "light" } else { "dark" })),
            "view.fullscreen" => {
                let on = self.ctx.input(|i| i.viewport().fullscreen.unwrap_or(false));
                self.ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(!on));
            }
            "app.settings" => self.open_settings(),
            "view.fit" => self.view.fit(now),
            "view.iso" => self.view.set_view(StandardView::Iso, now),
            "view.top" => self.view.set_view(StandardView::Top, now),
            "view.front" => self.view.set_view(StandardView::Front, now),
            "view.right" => self.view.set_view(StandardView::Right, now),
            "sim.play" => { let on = !self.s.playing; self.s.play(on); }
            "sim.start" => self.s.go_start(),
            "sim.end" => self.s.go_end(),
            "sim.stepBack" => self.s.step_block(-1),
            "sim.stepForward" => self.s.step_block(1),
            "sim.opBack" => self.s.step_operation(-1),
            "sim.opForward" => self.s.step_operation(1),
            "tools.tools" => self.open_window(Window::Tools),
            "tools.machines" => self.open_window(Window::Machines),
            "tools.importModel" => self.import_models(),
            s if s.starts_with("file.sample.") => if let Ok(i) = s[12..].parse() { self.run(Action::OpenSample(i)) },
            _ => {}
        }
    }

    /// `.diff-bar` e il confronto sotto.
    fn diff_pane(&mut self, ui: &mut Ui, cx: &Cx, rect: Rect) {
        let pal = cx.pal;
        let Some((d, _)) = &mut self.diff else { return };
        let p = ui.painter().clone();
        let bar = Rect::from_min_size(rect.min, vec2(rect.width(), 40.0));
        p.rect_filled(bar, 0.0, pal.bg_content.lerp_to_gamma(pal.accent, 0.09));
        p.hline(bar.x_range(), bar.bottom() - 0.5, Stroke::new(1.0, pal.sep));
        let cy = bar.center().y;
        cx.icons.paint(&p, "compare", pos2(bar.left() + 12.0 + 8.0, cy), 16.0, pal.accent);
        let narrow = rect.width() < 520.0;
        // Da destra: Fine, nascondi invariate, affiancato/in linea, frecce.
        let fine_w = ui::text_width(&p, tr("Fine##chiudi"), font(12.0, 500)) + 20.0;
        let mut r = bar.right() - 8.0 - fine_w;
        let done = forms::button(ui, cx, Rect::from_min_size(pos2(r, cy - 12.0), vec2(fine_w, 24.0)), ui.scope_id().with("diff-done"), None, tr("Fine##chiudi"),forms::Btn::Plain, true).clicked();
        r -= 8.0 + 28.0;
        let fold_rect = Rect::from_min_size(pos2(r, cy - 13.0), vec2(28.0, 26.0));
        if d.fold {
            p.rect_filled(fold_rect, 7.0, pal.accent_soft);
        }
        if ui::icon_btn(ui, cx, fold_rect, "diff-fold", "lines", d.fold, true).clicked() {
            let on = !d.fold;
            d.set_fold(on);
        }
        r -= 8.0 + 28.0;
        let loose_rect = Rect::from_min_size(pos2(r, cy - 13.0), vec2(28.0, 26.0));
        if d.loose { p.rect_filled(loose_rect, 7.0, pal.accent_soft); }
        if ui::icon_btn(ui, cx, loose_rect, "diff-loose", "list-x", d.loose, true).on_hover_text(tr("Ignora numeri N e spazi")).clicked() {
            let on = !d.loose;
            d.set_loose(on);
            self.s.store.set("diffLoose", on);
        }
        if !narrow {
            // Le due voci sono larghe uguali: conta la più lunga.
            let modes = [tr("Affiancato"), tr("In linea")];
            let seg_w = 2.0 * modes.iter().map(|t| ui::text_width(&p, t, font(11.5, 500)) + 16.0).fold(0.0, f32::max) + 6.0;
            r -= 8.0 + seg_w;
            if let Some(i) = ui::segmented(ui, cx, Rect::from_min_size(pos2(r, cy - 11.0), vec2(seg_w, 22.0)), "diff-mode", &modes.map(Seg::Text), usize::from(d.inline), 11.5) {
                d.set_inline(i == 1);
                self.s.store.set("diffInline", i == 1);
            }
        }
        for (icon, dir) in [("chevron-down", 1), ("chevron-up", -1)] {
            r -= 8.0 + 20.0;
            let br = Rect::from_min_size(pos2(r, cy - 10.0), vec2(20.0, 20.0));
            let resp = ui.interact(br, ui.scope_id().with(("diff-step", dir)), egui::Sense::click());
            if resp.hovered() {
                p.rect_filled(br, 5.0, pal.fill);
            }
            cx.icons.paint(&p, icon, br.center(), 13.0, if resp.hovered() { pal.text } else { pal.text2 });
            if resp.clicked() {
                d.step(dir);
            }
        }
        let left = bar.left() + 12.0 + 16.0 + 8.0;
        let room = r - 8.0 - left;
        let title = format!("{} ↔ {}", self.s.file_name, tr(&d.title));
        let name_w = ui::text_width(&p, &title, font(13.0, 600)).min(room);
        ui::text_clip(&p, pos2(left, cy), Align2::LEFT_CENTER, &title, font(13.0, 600), pal.text, name_w);
        if !narrow && room - name_w > 40.0 {
            ui::text_clip(&p, pos2(left + name_w + 8.0, cy + 0.5), Align2::LEFT_CENTER, &d.count(), font(11.5, 400), pal.text2, room - name_w - 8.0);
        }
        let body = Rect::from_min_max(pos2(rect.left(), bar.bottom()), rect.max);
        d.show(ui, pal, body);
        if done {
            self.close_diff();
        }
    }

    fn view_pane(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let now = ui.input(|i| i.time);
        let mut clip = ui.new_child(egui::UiBuilder::new().max_rect(rect));
        clip.set_clip_rect(rect);
        self.view.press(ui, self.view_pop.is_none() && self.menu.is_none());
        let origin = self.picking().is_some();
        let picking = origin || self.measure.is_some();
        let mut shown = self.prefs.view;
        // Nel confronto il modello finito coincide con il pezzo e ne sporcherebbe i colori.
        shown.show_part &= !(shown.color_mode == ColorMode::Compare && shown.show_stock);
        if picking {
            // La testa copre spesso il pezzo: mentre si sceglie un punto si vede solo ciò che si può cliccare.
            (shown.show_machine, shown.show_tool, shown.show_holder) = (false, false, false);
            let part = |m: &tm_nc::models::Model| m.visible && m.role == tm_nc::models::ModelRole::Part;
            shown.show_stock |= !(shown.show_fixture && self.s.fixtures().any(|m| m.visible) || shown.show_part && self.s.setup.models.iter().any(part));
        }
        self.view.sync(&self.s, &shown, pal, now);
        let active_wcs = self.s.pose().map_or_else(|| "G54".to_owned(), |p| self.s.program.moves[p.index].modal.wcs.clone());
        let double = self.view.show(&mut clip, pal, rect, &active_wcs, self.prefs.view.show_wcs);
        if origin {
            self.pick_origin(&clip, &Cx { pal, icons: &self.icons.clone() }, rect, &shown, double);
        } else if picking {
            self.pick_measure(&clip, &Cx { pal, icons: &self.icons.clone() }, rect, &shown, double);
        // Doppio clic: su grezzo, utensile o staffaggio li rende semitrasparenti (o di nuovo opachi), nel vuoto adatta la vista.
        } else if let Some(at) = double {
            let v = &mut self.prefs.view;
            match self.view.pick(&self.s, v, pal, rect, at) {
                Some(scene::Picked::Stock) => v.stock_transparent = !v.stock_transparent,
                Some(scene::Picked::Tool) => v.tool_transparent = !v.tool_transparent,
                Some(scene::Picked::Fixture | scene::Picked::Model) => v.fixture_transparent = !v.fixture_transparent,
                None => self.view.fit(now),
            }
            self.s.store.set("view", self.prefs.view);
        }
        // Clic semplice su una linea del percorso: la simulazione va in quel punto.
        if !picking && let Some((k, f)) = self.view.click(ui, &self.s, &self.prefs.view, pal, rect) {
            let m = &self.s.program.moves[k];
            let (time, line) = (m.t0 + (m.t1 - m.t0) * f, m.line);
            self.s.play(false);
            self.s.set_time(time);
            self.editor.reveal(line);
        }
        if let Some((p, corner)) = self.clicked_point() && let Some(at) = self.view.on_screen(rect, p) { point_mark(clip.painter(), pal, at, corner); }
        // Il suggerimento una volta sola, ma non nelle catture, nelle misure e mentre si sceglie un punto.
        if !picking && self.prefs.view.show_path && !self.s.program.moves.is_empty() && self.shot.is_none() && self.play_test.is_none() && !self.s.store.get("pathHint", false) {
            self.s.store.set("pathHint", true);
            self.s.toast(tr("Clicca sul percorso per andare in quel punto"),ToastKind::Info);
        }
        let icons = self.icons.clone();
        let cx = Cx { pal, icons: &icons };
        let narrow = rect.width() < 600.0;
        let medium = rect.width() < 760.0;

        // Barra della vista, in verticale a sinistra a metà altezza: adatta | grezzo, utensile, percorso | inquadratura, scena, misura. Le
        // viste standard sono nel cubo.
        let p = clip.painter().clone();
        let bar_h = 3.0 + 28.0 + 11.0 + 3.0 * 28.0 + 11.0 + 3.0 * 28.0 + 1.0;
        let bar = Rect::from_min_size(pos2(rect.left() + 12.0, (rect.center().y - bar_h / 2.0).max(rect.top() + 12.0)), vec2(34.0, bar_h));
        ui::glass(&p, pal, bar, 11.0);
        let x = bar.left() + 3.0;
        let mut y = bar.top() + 3.0;
        let hsep = |y: f32| p.hline(bar.center().x - 8.0..=bar.center().x + 8.0, y + 4.5, Stroke::new(1.0, pal.sep_strong));
        let at = |y: f32| Rect::from_min_size(pos2(x, y), vec2(28.0, 26.0));
        if ui::icon_btn(&clip, &cx, at(y), "fit", "fit", false, true).on_hover_text(tr("Adatta la vista")).clicked() {
            self.view.fit(now);
        }
        y += 28.0;
        hsep(y);
        y += 11.0;
        let mut v = self.prefs.view;
        for (id, icon, tip, on) in [("q-stock", "stock", tr("Grezzo"), &mut v.show_stock), ("q-tool", "tool", tr("Utensile"), &mut v.show_tool), ("q-path", "path", tr("Percorso"), &mut v.show_path)] {
            if ui::icon_btn(&clip, &cx, at(y), id, icon, *on, true).on_hover_text(tip).clicked() {
                *on = !*on;
            }
            y += 28.0;
        }
        if v != self.prefs.view {
            self.prefs.view = v;
            self.s.store.set("view", v);
        }
        hsep(y);
        y += 11.0;
        for (pop, id, icon, tip) in [(ViewPop::Follow, "q-follow", "target", tr("Inquadratura")), (ViewPop::Scene, "q-scene", "eye", tr("Scena"))] {
            let open = self.view_pop.is_some_and(|(w, _)| w == pop);
            if ui::icon_btn(&clip, &cx, at(y), id, icon, open, true).on_hover_text(tip).clicked() {
                self.view_pop = if open { None } else { Some((pop, at(y))) };
            } else if open {
                self.view_pop = Some((pop, at(y)));
            }
            y += 28.0;
        }
        let some = self.s.sim.is_some() || !self.s.setup.models.is_empty();
        if ui::icon_btn(&clip, &cx, at(y), "q-measure", "ruler", self.measure.is_some(), some).on_hover_text(tr("Misura fra due punti; il terzo clic ricomincia")).clicked() && !self.stop_measure() && some {
            // Il punto vale a simulazione ferma.
            self.s.play(false);
            self.measure = Some(((self.s.version, self.s.time), vec![]));
        }
        if let Some((pop, anchor)) = self.view_pop { self.view_popover(&clip, &cx, pop, anchor); }

        // Cubo di orientamento.
        let mut cube_ui = clip.new_child(egui::UiBuilder::new().max_rect(rect));
        if let Some(v) = scene::view_cube(&mut cube_ui, &cx, &self.view.cam, rect) {
            self.view.set_view(v, now);
        }

        if self.prefs.show_dro && rect.width() > 430.0 {
            self.dro(&p, pal, rect, narrow);
        }
        if !medium || self.prefs.view.color_mode == ColorMode::Compare {
            self.legend(&p, pal, rect);
        }
        self.player(&clip, &cx, rect, medium, narrow);
    }

    /// Scelta del punto di un'origine.
    fn pick_origin(&mut self, ui: &Ui, cx: &Cx, rect: Rect, shown: &ViewSettings, double: Option<egui::Pos2>) {
        let only_z = tm_nc::machines::is_lathe(&self.s.machine);
        let Some(o) = self.picking() else { return };
        let ask = if only_z { trf!("Clicca dove va Z0 di {}", o.label) } else { trf!("Clicca dove va {}", o.label) };
        let Some(spot) = self.pick_spot(ui, cx, rect, shown, double, [&ask, ""], |q| windows::point_text(q.0, only_z)) else { return };
        if let Some(o) = self.origin() {
            o.picking = false;
            if let Some((q, corner, _)) = spot { o.clicked = Some((q, corner)); }
        }
    }

    /// Misura fra due punti: i segni, la linea e le differenze. Il terzo clic ricomincia.
    fn pick_measure(&mut self, ui: &Ui, cx: &Cx, rect: Rect, shown: &ViewSettings, double: Option<egui::Pos2>) {
        let (key, lathe) = ((self.s.version, self.s.time), tm_nc::machines::is_lathe(&self.s.machine));
        let Some(m) = &mut self.measure else { return };
        // A un altro istante o con un altro setup sotto quei punti può non esserci più nulla.
        if m.0 != key { *m = (key, vec![]); }
        let points = m.1.clone();
        let p = ui.painter();
        let marks: Vec<_> = points.iter().filter_map(|q| Some((self.view.on_screen(rect, q.0)?, q.1))).collect();
        if let [(a, _), (b, _)] = marks[..] { for (w, c) in [(4.0, Color32::WHITE), (2.0, cx.pal.accent)] { p.line_segment([a, b], Stroke::new(w, c)); } }
        for (at, corner) in marks { point_mark(p, cx.pal, at, corner); }
        let (ask, note) = match points[..] {
            [a, b] => {
                let stock = [a, b].iter().any(|q| q.2 == scene::Picked::Stock);
                (windows::measure_text(a, b, lathe), if stock { trf!("Precisione della simulazione {} mm",format::n(self.s.sim_precision(), 3)) } else { String::new() })
            }
            _ => (if points.is_empty() { tr("Clicca il primo punto") } else { tr("Clicca il secondo punto") }.to_owned(), tr("Sul pezzo o sullo staffaggio, non sulla macchina").into()),
        };
        let tag = |q| match points[..] { [a] => windows::measure_text(a, q, lathe), _ => String::new() };
        match self.pick_spot(ui, cx, rect, shown, double, [&ask, &note], tag) {
            Some(Some(q)) => if let Some((_, points)) = &mut self.measure {
                if points.len() == 2 { points.clear(); }
                points.push(q);
            },
            Some(None) => self.measure = None,
            None => {}
        }
    }
    /// Chiude la misura; falso se non era aperta. Un clic ancora in attesa non deve finire al percorso.
    fn stop_measure(&mut self) -> bool {
        let on = self.measure.take().is_some();
        if on { self.view.clicked = None; }
        on
    }

    /// Un punto da cliccare nella vista, per l'origine e per la misura: che cosa fare (e sotto una nota), il segno sul punto
    /// sotto il cursore con la scritta di `tag`, e il clic che lo prende; `Some(None)` se si annulla. Il doppio clic vale come
    /// uno, così il secondo non tocca la trasparenza.
    fn pick_spot(&mut self, ui: &Ui, cx: &Cx, rect: Rect, shown: &ViewSettings, double: Option<egui::Pos2>, [ask, note]: [&str; 2], tag: impl Fn(scene::Spot) -> String) -> Option<Option<scene::Spot>> {
        let pal = cx.pal;
        // Il punto si prende dalla superficie dell'istante mostrato: quella di prima può avere materiale già tolto.
        let ready = !self.s.playing && (!shown.show_stock || self.s.sim.as_ref().is_none_or(|x| x.shown_time() == self.s.time));
        let clicked = double.or_else(|| self.view.point_click(ui));
        let p = ui.painter();
        let (text, note) = if ready { (ask, note) } else if self.s.playing { (tr("Ferma la simulazione"), "") } else { (tr("Preparo il grezzo…"), "") };
        let text = p.layout_no_wrap(text.into(), font(12.5, 500), pal.text);
        let note_h = if note.is_empty() { 0.0 } else { 16.0 };
        // In alto al centro, ma prima del cubo e dopo le quote; in una vista stretta non ci sta, e va sopra i comandi della
        // simulazione e, se sono lì, le quote.
        let size = vec2(text.size().x.max(ui::text_width(p, note, font(11.0, 400))) + 50.0, text.size().y + note_h + 16.0);
        let x = rect.center().x.min(rect.right() - 124.0 - size.x / 2.0);
        let (left, bottom) = match rect.width() { _ if !self.prefs.show_dro => (8.0, 74.0), w if w >= 600.0 => (200.0, 74.0), w if w > 430.0 => (8.0, 208.0), _ => (8.0, 74.0) };
        let at = if x - size.x / 2.0 < rect.left() + left { pos2(rect.center().x, rect.bottom() - bottom - size.y / 2.0) } else { pos2(x, rect.top() + 14.0 + size.y / 2.0) };
        let pill = Rect::from_center_size(at, size);
        ui::glass(p, pal, pill, 16.0);
        p.galley(pill.min + vec2(14.0, 8.0), text, pal.text);
        p.text(pill.left_bottom() + vec2(14.0, -8.0), Align2::LEFT_BOTTOM, note, font(11.0, 400), pal.text2);
        if ui::icon_btn(ui, cx, Rect::from_center_size(pill.right_center() - vec2(18.0, 0.0), vec2(26.0, 24.0)), "pick-cancel", "x", false, true).on_hover_text(tr("Annulla (Esc)")).clicked() {
            self.view.clicked = None;
            ui.ctx().request_repaint();
            return Some(None);
        }
        if !ready { return None; }
        if let Some(at) = self.view.hover {
            ui.ctx().set_cursor_icon(egui::CursorIcon::Crosshair);
            if let Some(q) = self.view.point_at(&self.s, shown, pal, rect, at) && let Some(at) = self.view.on_screen(rect, q.0) {
                point_mark(p, pal, at, q.1);
                let text = tag(q);
                if !text.is_empty() {
                    let text = p.layout_no_wrap(text, mono(11.5, 500), pal.text);
                    let size = text.size() + vec2(16.0, 8.0);
                    let tag = Rect::from_min_size(pos2((at.x + 14.0).min(rect.right() - size.x - 8.0), at.y + 14.0), size);
                    ui::glass(p, pal, tag, 7.0);
                    p.galley(tag.min + vec2(8.0, 4.0), text, pal.text);
                }
            }
        }
        let q = self.view.point_at(&self.s, shown, pal, rect, clicked?)?;
        ui.ctx().request_repaint();
        Some(Some(q))
    }

    /// Il pannellino accanto alla barra della vista: inquadratura o elementi della scena. Si chiude con un clic fuori o Esc.
    fn view_popover(&mut self, ui: &egui::Ui, cx: &Cx, pop: ViewPop, anchor: Rect) {
        use scene::Follow;
        let pal = cx.pal;
        let mut v = self.prefs.view;
        let mut dro = self.prefs.show_dro;
        let machine = self.s.package.is_some();
        // Le etichette sono anche gli id: si traducono quando si mostrano.
        let follows = [(Follow::Machine, tk!("Generale"), tk!("Macchina ferma, tavola e pezzo seguono gli assi")), (Follow::Part, tk!("Pezzo"), tk!("Il pezzo sta fermo e gira la macchina")), (Follow::Tool, tk!("Fresa"), tk!("La vista segue la punta dell’utensile"))];
        // Grezzo, utensile e percorso hanno il loro bottone; la trasparenza di grezzo, utensile e staffaggio si cambia con il
        // doppio clic sul corpo.
        let mut rows: Vec<(&str, &mut bool)> = vec![
            (tk!("Portautensile"), &mut v.show_holder), (tk!("Frese semplificate"), &mut v.simple_tool), (tk!("Staffaggio"), &mut v.show_fixture), (tk!("Pezzo finito"), &mut v.show_part),
            (tk!("Pezzo finito trasparente"), &mut v.part_transparent), (tk!("Origini pezzo"), &mut v.show_wcs), (tk!("Corse macchina"), &mut v.show_envelope),
        ];
        if machine { rows.push((tk!("Macchina"), &mut v.show_machine)); rows.push((tk!("Assi trasparenti"), &mut v.machine_transparent));
            rows.push((tk!("Parte fissa della macchina"), &mut v.show_machine_frame)); rows.push((tk!("Parte fissa trasparente"), &mut v.machine_frame_transparent)); }
        rows.push((tk!("Coordinate nel viewport"), &mut dro));
        rows.push((tk!("Griglia"), &mut v.show_grid));
        rows.push((tk!("Sezione"), &mut v.section));
        let hint = tr("Doppio clic su grezzo, utensile o staffaggio: semitrasparente o pieno. Sullo sfondo: adatta la vista.");
        // Larghi quanto il testo più lungo della lingua.
        let widest = |min: f32, size: f32, extra: f32, texts: &mut dyn Iterator<Item = &str>| texts.map(|t| ui::text_width(ui.painter(), tr(t), font(size, 400)) + extra).fold(min, f32::max);
        let (w, h) = match pop {
            ViewPop::Follow => (widest(320.0, 11.0, 53.0, &mut follows.iter().map(|f| f.2)), 8.0 + 24.0 + 3.0 * 44.0 + 8.0),
            ViewPop::Scene => {
                let w = widest(250.0, 13.0, 14.0 + 10.0 + 34.0 + 14.0, &mut rows.iter().map(|r| r.0));
                (w, 8.0 + 24.0 + rows.len() as f32 * 30.0 + (8.0 + ui::text_height(ui.painter(), hint, font(11.0, 400), w - 28.0, 1.4) + 10.0).max(64.0))
            }
        };
        let screen = ui.ctx().content_rect();
        let rect = Rect::from_min_size(pos2(anchor.right() + 10.0, anchor.top().min(screen.bottom() - h - 8.0).max(8.0)), vec2(w, h));
        egui::Area::new(ui.scope_id().with("view-pop")).order(egui::Order::Foreground).fixed_pos(rect.min).show(ui.ctx(), |ui| {
            // Il rettangolo dell'area decide su quale livello è il puntatore: la rotella non deve finire alla vista sotto.
            ui.expand_to_include_rect(rect);
            let p = ui.painter();
            p.add(egui::Shadow { offset: [0, 12], blur: 36, spread: 0, color: Color32::from_black_alpha(if pal.dark { 120 } else { 34 }) }.as_shape(rect, egui::CornerRadius::same(12)));
            p.rect(rect, 12.0, pal.bg_elevated.gamma_multiply(0.97), Stroke::new(0.5, pal.glass_border), egui::StrokeKind::Inside);
            let title = match pop { ViewPop::Follow => tr("Inquadratura"), ViewPop::Scene => tr("Scena") };
            p.text(pos2(rect.left() + 14.0, rect.top() + 8.0 + 12.0), Align2::LEFT_CENTER, title, font(11.0, 600), pal.text3);
            let mut y = rect.top() + 8.0 + 24.0;
            match pop {
                ViewPop::Follow => for (f, label, detail) in follows {
                    let row = Rect::from_min_size(pos2(rect.left() + 6.0, y), vec2(w - 12.0, 44.0));
                    let r = ui.interact(row, ui.scope_id().with(("follow", label)), egui::Sense::click());
                    if r.hovered() { p.rect_filled(row, 8.0, pal.fill); }
                    if v.follow == f { cx.icons.paint(p, "check", pos2(row.left() + 14.0, row.center().y), 15.0, pal.accent); }
                    p.text(pos2(row.left() + 30.0, row.top() + 14.0), Align2::LEFT_CENTER, tr(label), font(13.0, 500), pal.text);
                    ui::text_clip(p, pos2(row.left() + 30.0, row.top() + 31.0), Align2::LEFT_CENTER, tr(detail),font(11.0, 400), pal.text2, row.width() - 40.0);
                    if r.clicked() { v.follow = f; }
                    y += 44.0;
                },
                ViewPop::Scene => {
                    // shortcut: niente scorrimento; se le voci crescono oltre lo schermo, dividere in gruppi.
                    for (label, on) in rows {
                        p.text(pos2(rect.left() + 14.0, y + 15.0), Align2::LEFT_CENTER, tr(label), font(13.0, 400), pal.text);
                        ui::switch(ui, cx, Rect::from_min_size(pos2(rect.right() - 14.0 - 34.0, y + 5.0), vec2(34.0, 20.0)), &format!("vp-{label}"), on);
                        y += 30.0;
                    }
                    ui::text_wrap(p, pos2(rect.left() + 14.0, y + 8.0), hint,font(11.0, 400), pal.text3, w - 28.0, 1.4);
                }
            }
        });
        if v != self.prefs.view {
            self.prefs.view = v;
            self.s.store.set("view", v);
        }
        if dro != self.prefs.show_dro {
            self.prefs.show_dro = dro;
            self.s.store.set("showDro", dro);
        }
        let outside = ui.input(|i| i.pointer.any_pressed() && i.pointer.interact_pos().is_some_and(|q| !rect.contains(q) && !anchor.contains(q)));
        if outside || ui.input(|i| i.key_pressed(egui::Key::Escape)) { self.view_pop = None; }
    }

    /// Le quote in vetro (`Dro`): XYZ, assi rotativi, origine, utensile, avanzamento, mandrino.
    fn dro(&self, p: &egui::Painter, pal: &Pal, rect: Rect, narrow: bool) {
        let info = self.s.info();
        let m = self.s.pose().map(|pose| &self.s.program.moves[pose.index]);
        let rot = info.as_ref().and_then(|i| i.rot.clone());
        let dro_h = 8.0 + 3.0 * 21.0 + if rot.is_some() { 20.0 } else { 0.0 } + 5.0 + 1.0 + 6.0 + 13.0 + 9.0;
        // Largo quanto gli assi rotativi con tre cifre, così non cambia a ogni fotogramma mentre girano.
        let full = vec!["C −000.00°"; self.s.program.rotary_axes.len()].join("  ");
        let w = rot.iter().chain([&full]).map(|t| ui::text_width(p, t, mono(11.5, 500)) + 24.0).fold(156.0, f32::max);
        let top = if narrow { rect.bottom() - 76.0 - dro_h } else { rect.top() + 12.0 };
        let dro = Rect::from_min_size(pos2(rect.left() + 12.0, top), vec2(w, dro_h));
        ui::glass(p, pal, dro, 12.0);
        for (i, axis) in ["X", "Y", "Z"].iter().enumerate() {
            let cy = dro.top() + 8.0 + 21.0 * i as f32 + 10.5;
            let v = info.as_ref().map_or(0.0, |inf| [inf.x, inf.y, inf.z][i]);
            p.text(pos2(dro.left() + 12.0, cy + 1.0), Align2::LEFT_CENTER, *axis, font(11.0, 600), pal.text3);
            p.text(pos2(dro.right() - 12.0, cy), Align2::RIGHT_CENTER, num(v, 3), mono(14.0, 500), pal.text);
        }
        let mut foot = dro.top() + 8.0 + 63.0;
        if let Some(rot) = rot {
            ui::text_clip(p, pos2(dro.left() + 12.0, foot + 2.0 + 9.0), Align2::LEFT_CENTER, &rot, mono(11.5, 500), pal.text2, dro.width() - 24.0);
            foot += 20.0;
        }
        foot += 5.0;
        p.hline(dro.left() + 12.0..=dro.right() - 12.0, foot + 0.5, Stroke::new(1.0, pal.sep));
        let f = info.as_ref().map_or("F–".into(), |i| if i.f == tr("Rapido") { i.f.clone() } else { format!("F{}", i.f) });
        let parts = [
            (m.map_or_else(|| "G54".into(), |m| m.modal.wcs.clone()), pal.accent_strong, 600),
            (m.and_then(|m| self.s.program.tools.get(usize::try_from(m.tool).ok()?)).map_or_else(|| "T–".into(), |t| format!("T{}", tm_nc::js::fmt(t.hint.num))), pal.text, 500),
            (f, pal.text2, 500),
            (info.as_ref().map_or_else(|| "S–".into(), |i| if i.s == tr("Fermo") { i.s.clone() } else { format!("S{}", i.s.split(' ').next().unwrap_or_default()) }), pal.text2, 500),
        ];
        let mut fx = dro.left() + 12.0;
        for (part, color, weight) in parts {
            let r = p.text(pos2(fx, foot + 7.0 + 6.5), Align2::LEFT_CENTER, part, mono(10.5, weight), color);
            fx = r.right() + 9.0;
        }
    }

    /// Legenda dei colori del grezzo (`Legend`).
    fn legend(&self, p: &egui::Painter, pal: &Pal, rect: Rect) {
        let v = self.prefs.view;
        if !v.show_stock || v.color_mode == ColorMode::Material {
            return;
        }
        if v.color_mode == ColorMode::Compare { return self.compare_legend(p, pal, rect); }
        let x = rect.right() - 14.0;
        let top = rect.top() + 122.0;
        let mut rows: Vec<(Option<Color32>, String)> = vec![];
        let h;
        if v.color_mode == ColorMode::Tool {
            rows.extend(self.s.program.tools.iter().enumerate().map(|(i, t)| (Some(theme::tool_color(i)), format!("T{} · {}", tm_nc::js::fmt(t.hint.num), tm_nc::tools::tool_name(&self.s.defs[i].name)))));
            rows.push((Some(pal.red), tr("Collisione rapido").into()));
            h = 9.0 + 13.0 + rows.len() as f32 * (5.0 + 15.0) + 9.0;
        } else {
            h = 9.0 + 13.0 + 5.0 + 8.0 + 5.0 + 13.0 + 9.0;
        }
        let title = if v.color_mode == ColorMode::Tool { tr("Superfici per utensile") } else { tr("Profondità dal piano superiore") };
        let title_w = ui::text_width(p, title, font(10.5, 600));
        let w = if v.color_mode == ColorMode::Tool {
            let text = rows.iter().map(|(_, t)| ui::text_width(p, t, font(11.5, 400)) + 18.0).fold(title_w, f32::max);
            (text + 24.0).min(220.0)
        } else {
            title_w.max(150.0) + 24.0
        };
        let r = Rect::from_min_size(pos2(x - w, top), vec2(w, h));
        ui::glass(p, pal, r, 12.0);
        p.text(pos2(r.left() + 12.0, r.top() + 9.0 + 6.5), Align2::LEFT_CENTER, title, font(10.5, 600), pal.text3);
        let mut y = r.top() + 9.0 + 13.0 + 5.0;
        if v.color_mode == ColorMode::Tool {
            for (c, text) in rows {
                let cy = y + 7.5;
                p.rect_filled(Rect::from_min_size(pos2(r.left() + 12.0, cy - 5.0), vec2(10.0, 10.0)), 3.0, c.unwrap_or(pal.accent));
                ui::text_clip(p, pos2(r.left() + 30.0, cy), Align2::LEFT_CENTER, &text, font(11.5, 400), pal.text, r.width() - 42.0);
                y += 15.0 + 5.0;
            }
        } else {
            let ramp = Rect::from_min_size(pos2(r.left() + 12.0, y), vec2(150.0, 8.0));
            let stops = [(0.0, 0x0a84ff), (0.33, 0x30d158), (0.66, 0xffd60a), (1.0, 0xff453a)];
            let mut mesh = egui::Mesh::default();
            for (t, c) in stops {
                let x = ramp.left() + ramp.width() * t;
                mesh.colored_vertex(pos2(x, ramp.top()), theme::hex(c));
                mesh.colored_vertex(pos2(x, ramp.bottom()), theme::hex(c));
            }
            for k in 0..3u32 {
                mesh.add_triangle(2 * k, 2 * k + 1, 2 * k + 2);
                mesh.add_triangle(2 * k + 1, 2 * k + 3, 2 * k + 2);
            }
            p.add(mesh);
            y += 8.0 + 5.0;
            let depth = self.s.stock.max[2] - self.s.stock.min[2];
            p.text(pos2(ramp.left(), y + 6.5), Align2::LEFT_CENTER, "0", mono(10.5, 400), pal.text2);
            p.text(pos2(ramp.right(), y + 6.5), Align2::RIGHT_CENTER, format!("{} mm", num(depth, 1)), mono(10.5, 400), pal.text2);
        }
    }

    /// Il confronto della superficie mostrata, o perché non c'è.
    fn compared(&self) -> Result<&compare::Outcome, &'static str> {
        use tm_nc::models::ModelRole;
        if self.s.finished().next().is_none() {
            let hidden = self.s.setup.models.iter().any(|m| m.role == ModelRole::Part);
            return Err(if hidden { tr("Il modello «Pezzo finito» è nascosto: mostralo con l'occhio, in Setup › Modelli.") } else { tr("Nessun modello «Pezzo finito»: importalo in Setup › Modelli e dagli quel ruolo.") });
        }
        if self.s.sim.is_none() { return Err(tr("Nessun grezzo simulato da confrontare.")); }
        if self.s.playing { return Err(tr("In riproduzione il confronto è sospeso: metti in pausa per vederlo.")); }
        let Some(done) = self.s.compare.as_ref().and_then(|c| c.outcome()) else { return Err(if self.compare_pending() { tr("Calcolo il confronto…") } else { tr("Confronto non riuscito: errore interno nella simulazione del grezzo.") }) };
        let o = done.ok_or_else(|| tr("Confronto non riuscito."))?;
        if o.positions.is_empty() { Err(tr("Non resta materiale: il programma toglie tutto il grezzo.")) } else { Ok(o) }
    }

    /// Legenda del confronto: i massimi e dove, ciò che serve sapere per leggerli e le fasce con i valori in mm. Se sopra la
    /// barra di riproduzione non c'è posto, prima vanno via le fasce che sul pezzo non ci sono, poi tutte: resta il colore
    /// accanto ai massimi. In una vista stretta, dove coprirebbe il pezzo, solo i massimi.
    fn compare_legend(&self, p: &egui::Painter, pal: &Pal, rect: Rect) {
        // In una vista stretta resta libera la colonna dei pulsanti a sinistra.
        let w = 232f32.min(rect.width() - 14.0 - 50.0);
        let top = rect.top() + 122.0;
        let state = self.compared();
        struct Row { color: Option<Color32>, text: String, size: f32, weight: u16, ink: Color32, gap: f32 }
        let swatch = |band: i32, closed: bool| Some(theme::hex(compare::color(band, closed)));
        let note = |text: String| Row { color: None, text, size: 11.0, weight: 400, ink: pal.text2, gap: 5.0 };
        let rows = |level: usize| -> Vec<Row> {
            let o = match state { Ok(o) => o, Err(why) => return vec![note(why.into())] };
            let t = scene::tolerance(&self.prefs.view, o);
            let (mm, unsure) = (|k: f64| format::n(k * t, 3), o.unsure(t));
            let (steps, mut out, mut bands) = (compare::STEPS, vec![], vec![]);
            for (k, (value, text, place)) in o.summary(t).into_iter().enumerate() {
                let worst = compare::band(value, t);
                let color = if worst != 0 { swatch(worst, o.closed) } else if unsure { swatch(compare::UNSURE, o.closed) } else { None };
                out.push(Row { color, text, size: 11.5, weight: 600, ink: pal.text, gap: 2.0 });
                if level < 3 && !place.is_empty() { out.push(Row { color: None, text: place, size: 10.5, weight: 400, ink: pal.text2, gap: 4.0 }); }
                let (sign, way) = match (o.closed, k) { (false, _) => ("", 1), (_, 0) => ("+", 1), _ => ("−", -1) };
                let mut side: Vec<_> = (1..=3).filter(|k| level == 0 || *k <= worst.abs()).map(|k| {
                    let from = format!("{sign}{}", mm(steps[k as usize - 1]));
                    (way * k, match steps.get(k as usize) { Some(to) => trf!("da {} a {} mm", from, format!("{sign}{}", mm(*to))), None => trf!("oltre {} mm", from) })
                }).collect();
                if k == 0 { side.reverse(); side.push((0, trf!("in tolleranza, ±{} mm", mm(1.0)))); if unsure { side.push((compare::UNSURE, tr("non certo").into())); } }
                bands.extend(side);
            }
            if level == 3 { return out; }
            out.extend(o.notes(f64::from(self.prefs.view.tolerance) / 1000.0).into_iter().map(note));
            if self.s.time < self.s.program.stats.total_time - 1e-6 { out.push(note(tr("Il programma non è finito: qui può esserci materiale ancora da togliere.").into())); }
            if level < 2 { out.extend(bands.into_iter().map(|(band, text)| Row { color: swatch(band, o.closed), text, size: 11.5, weight: 400, ink: pal.text, gap: 2.0 })); }
            out
        };
        let left = |r: &Row| if r.color.is_some() { 30.0 } else { 12.0 };
        let height = |r: &Row| ui::text_height(p, &r.text, font(r.size, r.weight), w - left(r) - 12.0, 1.4) + r.gap;
        let tall = |rows: &[Row]| 9.0 + 13.0 + 5.0 + rows.iter().map(height).sum::<f32>() + 6.0;
        let room = rect.bottom() - 66.0 - 8.0 - top;
        let rows = if rect.width() > 430.0 { (0..2).map(rows).find(|r| tall(r) <= room).unwrap_or_else(|| rows(2)) } else { rows(3) };
        let r = Rect::from_min_size(pos2(rect.right() - 14.0 - w, top), vec2(w, tall(&rows)));
        ui::glass(p, pal, r, 12.0);
        ui::text_clip(p, pos2(r.left() + 12.0, r.top() + 9.0 + 6.5), Align2::LEFT_CENTER, tr("Confronto col pezzo finito"),font(10.5, 600), pal.text3, w - 24.0);
        let mut y = r.top() + 9.0 + 13.0 + 5.0;
        for row in &rows {
            // Il bordo stacca le fasce più scure dal pannello scuro.
            if let Some(c) = row.color { p.rect(Rect::from_min_size(pos2(r.left() + 12.0, y + row.size * 0.7 - 5.0), vec2(10.0, 10.0)), 3.0, c, Stroke::new(1.0, pal.text3), egui::StrokeKind::Outside); }
            ui::text_wrap(p, pos2(r.left() + left(row), y), &row.text, font(row.size, row.weight), row.ink, w - left(row) - 12.0, 1.4);
            y += height(row);
        }
    }

    /// Avviso in vetro in alto al centro della vista (`Toast`), per 3,4 s.
    fn toast_pill(&mut self, p: &egui::Painter, pal: &Pal, rect: Rect, now: f64) {
        let Some((toast, until)) = &self.toast else { return };
        if now > *until {
            self.toast = None;
            return;
        }
        let w = (ui::text_width(p, &toast.message, font(12.5, 500)) + 28.0).min(rect.width() - 24.0);
        let r = Rect::from_center_size(pos2(rect.center().x, rect.top() + 14.0 + 16.0), vec2(w, 32.0));
        ui::glass(p, pal, r, 16.0);
        let color = if toast.kind == ToastKind::Warning { pal.text } else { pal.text };
        ui::text_clip(p, r.center(), Align2::CENTER_CENTER, &toast.message, font(12.5, 500), color, w - 28.0);
        p.ctx().request_repaint_after(std::time::Duration::from_secs_f64((until - now).max(0.0)));
    }

    /// La barra di riproduzione in vetro in basso (`Player`).
    fn player(&mut self, ui: &Ui, cx: &Cx, view: Rect, medium: bool, narrow: bool) {
        let pal = cx.pal;
        let p = ui.painter().clone();
        let w = 820.0f32.min(view.width() - 32.0);
        let rect = Rect::from_center_size(pos2(view.center().x, view.bottom() - 16.0 - 25.0), vec2(w, 50.0));
        ui::glass(&p, pal, rect, 16.0);
        let gap = if medium { 6.0 } else { 10.0 };
        let y = rect.center().y;
        let mut x = rect.left() + 6.0;
        let playing = self.s.playing;
        let buttons: [(&str, &'static str, bool); 7] = [
            ("start", "start", true),
            ("op-back", "op-back", !narrow),
            ("step-back", "step-back", true),
            ("play", if playing { "pause" } else { "play" }, true),
            ("step-fwd", "step-fwd", true),
            ("op-fwd", "op-fwd", !narrow),
            ("end", "end", true),
        ];
        for (id, icon, shown) in buttons {
            if !shown {
                continue;
            }
            let play = id == "play";
            let size = if play { 38.0 } else { 30.0 };
            if play {
                x += 2.0;
            }
            let b = Rect::from_min_size(pos2(x, y - size / 2.0), vec2(size, size));
            let r = ui.interact(b, ui.scope_id().with(("pl", id)), egui::Sense::click());
            if r.hovered() {
                p.rect_filled(b, if play { 12.0 } else { 8.0 }, pal.fill);
            }
            let alpha = if play || r.hovered() { 1.0 } else { 0.82 };
            cx.icons.paint(&p, icon, b.center(), if play { 22.0 } else { 17.0 }, pal.text.gamma_multiply(alpha));
            if r.clicked() {
                match id {
                    "start" => self.s.go_start(),
                    "op-back" => self.s.step_operation(-1),
                    "step-back" => self.s.step_block(-1),
                    "play" => self.s.play(!playing),
                    "step-fwd" => self.s.step_block(1),
                    "op-fwd" => self.s.step_operation(1),
                    _ => self.s.go_end(),
                }
            }
            x += size + if play { 2.0 } else { 0.0 };
        }
        // «Ferma su» anche qui, accanto a Play: le stesse scelte del Setup. Con la vista strettissima lascia posto a binario e velocità.
        if w >= 360.0 {
            let mut stop = self.prefs.stop;
            let b = Rect::from_min_size(pos2(x, y - 14.0), vec2(28.0, 28.0));
            if ui::icon_btn(ui, cx, b, "stop-on", "stop", stop.choices().iter().any(|(_, on)| **on), true).on_hover_text(tr("Ferma su…")).clicked() {
                let mut items = vec![Item::Header(tr("Ferma su").into())];
                items.extend((0..3).map(|k| {
                    let mut next = stop;
                    let (label, on) = next.choices().into_iter().nth(k).unwrap();
                    *on = !*on;
                    Item::entry(tr(label), (!*on).then_some("check"), Action::StopOn(next))
                }));
                self.toggle_menu(Menu { anchor: b, items, up: true, right: false, min_width: 0.0 });
            }
            x += 28.0;
        }
        x += gap;
        p.text(pos2(x + 42.0, y), Align2::RIGHT_CENTER, fmt_time(self.s.time), mono(11.5, 500), pal.text2);
        x += 42.0 + gap;
        let right_pad = if medium { 10.0 } else { 14.0 };
        let mut end = rect.right() - right_pad;
        let total = self.s.program.stats.total_time;
        // Velocità: moltiplicatore (se al binario restano almeno 60 punti) e, con la vista larga, cursore e tempo totale.
        if end - x > 60.0 + 38.0 {
            let speed = self.speed_draft.map_or(self.prefs.speed, speed_from_slider);
            // Clic sul moltiplicatore: 0,5× → 1× → 3× → 10× → 40× → 100× e di nuovo da capo.
            let label = Rect::from_min_max(pos2(end - 36.0, y - 12.0), pos2(end + 2.0, y + 12.0));
            let r = ui.interact(label, ui.scope_id().with("speed-cycle"), egui::Sense::click()).on_hover_cursor(egui::CursorIcon::PointingHand);
            if r.clicked() {
                self.speed_draft = None;
                self.prefs.speed = next_speed(speed);
                self.s.store.set("speed", self.prefs.speed);
            }
            p.text(pos2(end, y), Align2::RIGHT_CENTER, format!("{}×", f1(speed)), mono(11.5, 500), if r.hovered() { pal.text } else { pal.text2 });
            end -= 38.0;
            if !medium {
                end -= 7.0 + 74.0;
                let track = Rect::from_min_size(pos2(end, y - 7.0), vec2(74.0, 14.0));
                let (v, done) = inspector::slider(ui, cx, track, "speed", self.speed_draft.unwrap_or_else(|| slider_from_speed(self.prefs.speed)));
                if v != self.speed_draft.unwrap_or_else(|| slider_from_speed(self.prefs.speed)) {
                    self.speed_draft = Some(v);
                }
                if done && let Some(v) = self.speed_draft.take() {
                    self.prefs.speed = speed_from_slider(v);
                    self.s.store.set("speed", self.prefs.speed);
                }
            }
            end -= gap;
        }
        if !narrow {
            p.text(pos2(end - 42.0, y), Align2::LEFT_CENTER, fmt_time(total), mono(11.5, 500), pal.text2);
            end -= 42.0 + gap;
        }
        if self.speed_draft.is_some() {
            // Durante il trascinamento la riproduzione usa già la velocità nuova.
            self.prefs.speed = speed_from_slider(self.speed_draft.unwrap_or(0.0));
        }
        self.track(ui, cx, Rect::from_min_max(pos2(x, y - 15.0), pos2(end, y + 15.0)));
    }

    /// Il binario: avanzamento, operazioni colorate, segni degli eventi, cursore e suggerimento (`Track`).
    fn track(&mut self, ui: &Ui, cx: &Cx, track: Rect) {
        let pal = cx.pal;
        let p = ui.painter().clone();
        let total = self.s.program.stats.total_time;
        let span = if total > 0.0 { total } else { 1.0 };
        let r = ui.interact(track, ui.scope_id().with("track"), egui::Sense::click_and_drag());
        let time_at = |x: f32| f64::from(((x - track.left()) / track.width()).clamp(0.0, 1.0)) * total;
        if r.drag_started() || (r.clicked() && self.scrub.is_none()) {
            self.scrub = Some(self.s.playing);
            self.s.play(false);
        }
        if (r.dragged() || r.clicked() || r.drag_started())
            && let Some(pos) = r.interact_pointer_pos()
        {
            self.s.set_time(time_at(pos.x));
        }
        if (r.drag_stopped() || (r.clicked() && !r.dragged()))
            && let Some(was) = self.scrub.take()
        {
            self.s.play(was);
        }
        let hot = r.hovered() || r.dragged();
        let rail = if hot { Rect::from_min_max(pos2(track.left(), track.top() + 10.0), pos2(track.right(), track.top() + 17.0)) } else { Rect::from_min_max(pos2(track.left(), track.top() + 11.0), pos2(track.right(), track.top() + 16.0)) };
        p.rect_filled(rail, 3.0, pal.fill);
        // Fascia verde: la parte del programma già precalcolata (`track-buffer`).
        if let Some(sim) = &self.s.sim {
            let w = rail.width() * sim.status().progress as f32;
            if w > 0.0 { p.rect_filled(Rect::from_min_max(rail.min, pos2(rail.left() + w, rail.bottom())), 3.0, pal.green.gamma_multiply(0.32)); }
        }
        let k = (self.s.time / span).clamp(0.0, 1.0) as f32;
        if k > 0.0 {
            p.rect_filled(Rect::from_min_max(rail.min, pos2(rail.left() + rail.width() * k, rail.bottom())), 3.0, pal.accent);
        }
        let program = &self.s.program;
        for o in &program.operations {
            let a = (o.t0 / span) as f32;
            let w = (((o.t1 - o.t0) / span) as f32 - 0.004).max(0.003);
            let rr = Rect::from_min_size(pos2(track.left() + track.width() * a, track.top() + 21.0), vec2(track.width() * w, 3.0));
            p.rect_filled(rr, 2.0, theme::tool_color(o.tool).gamma_multiply(0.85));
        }
        for e in self.s.events() {
            let c = pos2(track.left() + track.width() * (e.time / span) as f32, track.top() + 5.0);
            if !e.travel {
                p.circle_filled(c, 3.0 + 1.5, pal.glass);
                p.circle_filled(c, 3.0, pal.red);
                continue;
            }
            let d = 3.0 * std::f32::consts::SQRT_2;
            let pts = |d: f32| vec![pos2(c.x, c.y - d), pos2(c.x + d, c.y), pos2(c.x, c.y + d), pos2(c.x - d, c.y)];
            p.add(egui::Shape::convex_polygon(pts(d + 1.5), pal.glass, Stroke::NONE));
            p.add(egui::Shape::convex_polygon(pts(d), pal.orange, Stroke::NONE));
        }
        let thumb = pos2(track.left() + track.width() * k, track.top() + 14.5);
        let radius = if hot { 7.5 * 1.12 } else { 7.5 };
        p.add(egui::Shadow { offset: [0, 1], blur: 4, spread: 0, color: Color32::from_black_alpha(77) }.as_shape(Rect::from_center_size(thumb, vec2(2.0 * radius, 2.0 * radius)), egui::CornerRadius::same(8)));
        p.circle_filled(thumb, radius, Color32::WHITE);
        if let Some(pos) = r.hover_pos().or(if r.dragged() { r.interact_pointer_pos() } else { None }) {
            let t = time_at(pos.x);
            let line = usize::try_from(tm_nc::gcode::move_at(program, t)).ok().map_or("—".into(), |k| (program.moves[k].line + 1).to_string());
            let label = fmt_time(t);
            let lw = ui::text_width(&p, &label, mono(11.5, 500));
            let line = trf!("riga {}", line);
            let ew = ui::text_width(&p, &line, font(11.5, 400));
            let w = 8.0 + lw + 6.0 + ew + 8.0;
            let cxp = (pos.x - track.left()).min(track.width() - 40.0).max(40.0) + track.left();
            let tip = Rect::from_center_size(pos2(cxp, track.bottom() - 34.0 - 11.0), vec2(w, 22.0));
            let lp = ui.ctx().layer_painter(egui::LayerId::new(egui::Order::Tooltip, ui.scope_id().with("track-tip")));
            ui::float_shadow(&lp, pal, tip, 7.0);
            lp.rect(tip, 7.0, pal.bg_elevated, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Inside);
            lp.text(pos2(tip.left() + 8.0, tip.center().y), Align2::LEFT_CENTER, label, mono(11.5, 500), pal.text);
            lp.text(pos2(tip.left() + 8.0 + lw + 6.0, tip.center().y), Align2::LEFT_CENTER, line,font(11.5, 400), pal.text2);
        }
        let _ = operation_at;
    }

    // ================= Barra di stato =================

    fn status_bar(&mut self, ui: &Ui, pal: &Pal, rect: Rect) {
        let p = ui.painter().clone();
        p.rect_filled(rect, 0.0, pal.bg_side);
        p.hline(rect.x_range(), rect.top() + 0.5, Stroke::new(1.0, pal.sep));
        let y = rect.center().y + 0.5;
        let f = font(11.0, 400);
        let info = self.s.info();
        let mut x = rect.left() + 10.0 + 7.0;
        p.circle_filled(pos2(x + 3.5, y), 3.5, pal.green);
        x += 7.0 + 6.0;
        let status = self.s.sim.as_ref().map(stock_engine::StockSim::status);
        let building = status.as_ref().is_some_and(|st| !st.done);
        let busy = match self.imports.first() {
            Some((name, _)) => format!("{name}: {}…", tr(model_import::phase(name))),
            None if self.s.is_reading() => tr("Lettura del programma…").into(),
            None if self.s.playing && self.s.waiting => tr("Calcolo in corso…").into(),
            None if self.s.playing => tr("Simulazione in corso").into(),
            None if building => tr("Precalcolo del grezzo").into(),
            None => tr("Pronto").into(),
        };
        let r = p.text(pos2(x, y), Align2::LEFT_CENTER, busy, f.clone(), pal.text2);
        x = r.right() + 7.0 + 2.0 + 7.0;
        p.text(pos2(x, y), Align2::LEFT_CENTER, info.as_ref().map_or("—", |i| i.status_line.as_str()), f.clone(), pal.text2);
        let mut r = rect.right() - 10.0 - 7.0;
        // Precalcolo: con il tempo residuo stimato sul ritmo finora (il grezzo si complica, quindi è un minimo).
        let build = status.filter(|st| !st.done).map_or(String::new(), |st| {
            let rest = if st.progress > 0.02 { st.build_ms * (1.0 - st.progress) / st.progress / 1000.0 } else { 0.0 };
            let eta = if rest >= 5.0 { format!(" · ≥ {}", if rest < 90.0 { format!("{} s", rest.round()) } else { format!("{} min", (rest / 60.0).round()) }) } else { String::new() };
            trf!("Precalcolo {}%", (st.progress * 100.0).round()) + &eta
        });
        let items = [info.as_ref().map_or("mm".into(), |i| i.modal.clone()), trf!("Lettura {} ms", self.s.parse_ms), self.s.language_line().0, build, self.s.engine_note.clone()];
        for item in items.into_iter().filter(|i| !i.is_empty()) {
            let w = p.text(pos2(r, y), Align2::RIGHT_CENTER, item, f.clone(), pal.text2).width();
            r -= w + 7.0 + 2.0 + 7.0;
        }
        let warnings = &self.s.program.warnings;
        if !warnings.is_empty() {
            let label = if warnings.len() == 1 { trf!("{} avviso", 1) } else { trf!("{} avvisi", warnings.len()) };
            let tw = ui::text_width(&p, &label, f.clone());
            let b = Rect::from_min_max(pos2(r + 7.0 - tw - 6.0 - 13.0 - 7.0, y - 10.0), pos2(r + 7.0, y + 10.0));
            let hit = ui.interact(b, ui.scope_id().with("sb-warnings"), egui::Sense::click());
            if hit.hovered() {
                p.rect_filled(b, 5.0, pal.fill);
            }
            self.icons.paint(&p, "warning", pos2(b.left() + 7.0 + 6.5, y), 13.0, pal.orange);
            p.text(pos2(b.right() - 7.0, y), Align2::RIGHT_CENTER, label, f, if hit.hovered() { pal.text } else { pal.text2 });
            if hit.clicked() {
                let mut items = vec![Item::Header(tr("Avvisi di lettura").into())];
                items.extend(warnings.iter().map(|w| {
                    let rows = if w.count > 1 { trf!("Riga {} e altre {}", w.line + 1, w.count - 1) } else { trf!("Riga {}", w.line + 1) };
                    Item::detailed(w.message.clone(), rows,Some("warning"), Action::GotoWarning(w.line))
                }));
                self.toggle_menu(Menu { anchor: b, items, up: true, right: true, min_width: 320.0 });
            }
        }
    }
}

/// Legge un programma dal disco (`readText`: solo file, al massimo 80 MB): testo e se era in Windows-1252.
fn read_text(path: &std::path::Path) -> Result<(String, bool), String> {
    let m = std::fs::metadata(path).map_err(|e| e.to_string())?;
    if !m.is_file() { return Err(tr("Non è un file").into()); }
    if m.len() > 80 * 1024 * 1024 { return Err(tr("File troppo grande (massimo 80 MB)").into()); }
    std::fs::read(path).map(store::decode_text).map_err(|e| e.to_string())
}

/// La finestra all'avvio, in punti.
const WINDOW: egui::Vec2 = egui::vec2(1470.0, 845.0);

/// Lo schermo non la contiene con la barra del titolo e quella delle applicazioni (per esempio un Full HD al 125%, 1536×864).
fn too_small(monitor: egui::Vec2) -> bool { monitor.x < WINDOW.x || monitor.y < WINDOW.y + 80.0 }

/// Lo shader del grezzo ha cicli annidati che FXC, il compilatore di serie di DirectX 12, srotola: la finestra resterebbe
/// ferma per minuti. Lì il grezzo lo disegna la CPU, come al tornio.
// shortcut: con `dxcompiler.dll` e `dxil.dll` accanto al programma (DXC) si usa la GPU; da mettere nel pacchetto se serve.
fn stock_shader_builds(backend: eframe::wgpu::Backend, compiler: &eframe::wgpu::Dx12Compiler) -> bool {
    backend != eframe::wgpu::Backend::Dx12 || !matches!(compiler, eframe::wgpu::Dx12Compiler::Fxc)
}

/// La finestra e la scheda grafica. Il compilatore di DirectX 12 lo sceglie SolidCraft: `Auto` di wgpu prende la prima
/// `dxcompiler.dll` del PATH, di chiunque sia, e certe versioni chiudono l'app all'avvio.
fn graphics() -> egui_wgpu::WgpuConfiguration {
    // Due fotogrammi in coda invece di uno: calcolo e scheda grafica lavorano insieme. Con uno solo un fotogramma che
    // costa in tutto più di 16 ms ne salta uno, e in riproduzione si scende a 40 al secondo.
    let mut c = egui_wgpu::WgpuConfiguration::default().with_surface_config(egui_wgpu::SurfaceConfig::HIGH_THROUGHPUT);
    if let egui_wgpu::WgpuSetup::CreateNew(new) = &mut c.wgpu_setup {
        new.instance_descriptor.backend_options.dx12.shader_compiler = solidcraft_viewport_gpu::dx12_compiler();
    }
    c
}

fn window_icon() -> egui::IconData {
    let image = image::load_from_memory_with_format(include_bytes!("../assets/icon-512.png"), image::ImageFormat::Png).expect("icona").into_rgba8();
    egui::IconData { width: image.width(), height: image.height(), rgba: image.into_raw() }
}

fn main() -> eframe::Result {
    stock_engine::full_speed();
    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title("ToolMotion")
            .with_inner_size(WINDOW)
            .with_min_inner_size([760.0, 520.0])
            .with_app_id("toolmotion")
            .with_fullsize_content_view(ui::mac_style())
            .with_titlebar_shown(!ui::mac_style())
            .with_title_shown(false)
            .with_drag_and_drop(true)
            // Icona vuota: eframe non sostituisce nel Dock l'icona del pacchetto con il logo di egui.
            .with_icon(if cfg!(target_os = "macos") { egui::IconData::default() } else { window_icon() }),
        wgpu_options: graphics(),
        // shortcut: i semafori di macOS restano nella posizione predefinita (la prima versione li mette a
        // 18,18): winit 0.30 non permette di spostarli.
        ..Default::default()
    };
    eframe::run_native("ToolMotion", options, Box::new(|cc| Ok(Box::new(App::new(cc)))))
}

#[cfg(test)]
mod tests {
    /// «Ferma su collisione» di prima vale per urti e fuori corsa; una scelta nuova vince.
    #[test]
    fn old_stop_preference() {
        use crate::session::StopOn;
        let mut st = crate::store::temp_store("stop-pref");
        assert_eq!(super::Prefs::load(&st).stop, StopOn { collision: true, travel: true, tool: false });
        st.set("stopOnCollision", false);
        assert_eq!(super::Prefs::load(&st).stop, StopOn { collision: false, travel: false, tool: false });
        let new = StopOn { collision: false, travel: true, tool: true };
        st.set("stopOn", new);
        assert_eq!(super::Prefs::load(&st).stop, new);
    }

    #[test]
    fn stock_shader_only_where_it_builds() {
        use eframe::wgpu::{Backend, Dx12Compiler};
        assert!(!super::stock_shader_builds(Backend::Dx12, &Dx12Compiler::Fxc));
        assert!(super::stock_shader_builds(Backend::Vulkan, &Dx12Compiler::Fxc));
        assert!(super::stock_shader_builds(Backend::Dx12, &Dx12Compiler::DynamicDxc { dxc_path: "dxcompiler.dll".into() }));
    }

    #[test]
    fn window_on_small_screens() {
        let small = |x, y| super::too_small(egui::vec2(x, y));
        assert!(small(1024.0, 768.0) && small(1536.0, 864.0) && small(1366.0, 768.0));
        assert!(!small(1920.0, 1080.0) && !small(1600.0, 1000.0));
    }

    #[test]
    fn spread_of_frames() {
        assert_eq!(super::spread(&mut []), "0.00/0.00/0.00");
        assert_eq!(super::spread(&mut [0.002]), "2.00/2.00/2.00");
        let mut v: Vec<f64> = (0..100).rev().map(|k| f64::from(k) / 1000.0).collect();
        assert_eq!(super::spread(&mut v), "50.00/95.00/99.00");
    }
}
