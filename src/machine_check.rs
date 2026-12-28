//! Collisioni della macchina della cartella lungo il programma, in un thread. Sono controllati:
//! - i corpi dal lato utensile, l'utensile e il portautensile contro i corpi dal lato pezzo (gruppi di `macchina.tmm`);
//! - i corpi dal lato utensile contro staffaggi (griffe comprese) e, sulle frese, grezzo;
//! - l'utensile e il portautensile contro gli staffaggi: sui torni sempre, sulle frese quando è inclinato o il pezzo è
//!   capovolto (dritto lo fa il motore del grezzo);
//! - sui torni, i corpi dal lato utensile, il portautensile e l'utensile senza la parte che taglia contro il pezzo com'è
//!   lavorato in quel momento (`Piece`);
//! - sulle frese, alla partenza, staffaggi e grezzo contro la tavola e fra loro.
//!
//! Le mesh sono alleggerite (celle di 2 mm), tranne contro il pezzo del tornio: la vista usa quelle piene.

use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};

use manifold_rust::cross_section::CrossSection;
use manifold_rust::linalg::Vec2;
use tm_nc::i18n::tr;
use tm_nc::{Vec3, trf};
use tm_nc::collide::{Bvh, hits};
use tm_nc::engine_cuts::{CutPlanOptions, EngineCut, build_cut_plan};
use tm_nc::gcode::Program;
use tm_nc::kinematics::{is_vertical, tool_axis};
use tm_nc::package::{JointKind, Package, Xf, load_meshes, simplify};
use tm_nc::setup::MachineIssue;
use tm_nc::tools::Tool;

use crate::session::body_name;

/// Lato della cella delle mesh alleggerite per le collisioni, mm.
const CELL: f64 = 2.0;
/// Compenetrazione minima perché un contatto conti, mm.
const EPS: f64 = 0.05;
/// Passo dei campioni lungo i movimenti: mm di corsa lineare o gradi di rotazione.
pub const STEP_MM: f64 = 5.0;
pub const STEP_DEG: f64 = 2.0;
/// Quanto un appoggio può essere impreciso senza contare come «dentro», mm.
pub const SEAT: f64 = 1.0;
/// Fin dove si cerca l'istante del contatto, mm.
const CONTACT: f64 = 0.2;
/// Una coppia che si stacca e si ritocca nella stessa operazione, entro questi secondi, è ancora lo stesso urto.
const GAP: f64 = 2.0;

/// Un istante da controllare: movimento del programma e quote degli assi X Y Z A B C.
pub struct Sample { pub time: f64, pub index: usize, pub axes: [f64; 6] }
/// Un movimento del programma: riga, utensile, operazione, tempi e, sul tornio, se il mandrino è fermo in posizione (asse C).
pub struct Step { pub line: usize, pub tool: usize, pub op: usize, pub t0: f64, pub t1: f64, pub still: bool }
/// Uno staffaggio nel sistema del pezzo. Sul tornio `mesh` è l'anello che spazza girando, `still` la forma vera a
/// mandrino fermo.
pub struct Fixture { pub name: String, pub mesh: Bvh, pub still: Option<Bvh> }

/// Un utensile montato: triangoli con la punta nell'origine e l'asse su +Z.
pub struct Mounted {
    /// Tutto, portautensile compreso, e la lunghezza dal naso del mandrino alla punta.
    pub mesh: Bvh,
    pub gauge: f64,
    /// Tornio: senza la parte che taglia, per il pezzo. Un utensile più lungo del posto che ha nel disegno tiene lontana la
    /// torretta: `away`, negli assi del pezzo; le mesh hanno la punta avanti di tanto. `None`: non si sa di quanto, torretta
    /// e pezzo non si provano.
    pub body: Bvh,
    pub away: Option<Vec3>,
}
/// Tornio: da dove nasce il pezzo lavorato, la barra (raggio, Z minima e massima) e le passate che la consumano.
pub struct Turning { pub program: Arc<Program>, pub defs: Vec<Option<Tool>>, pub options: CutPlanOptions, pub bar: [f64; 3] }

pub struct Job {
    pub package: Arc<Package>,
    pub dir: PathBuf,
    pub g54: Vec3,
    pub samples: Vec<Sample>,
    pub steps: Vec<Step>,
    /// Per indice del programma.
    pub tools: Vec<Mounted>,
    /// Vuoto con la verifica dello staffaggio spenta.
    pub fixtures: Vec<Fixture>,
    /// Il grezzo di una fresa. L'utensile non si prova: ogni taglio sarebbe un urto.
    pub stock: Option<Bvh>,
    pub turning: Option<Turning>,
    /// Il grezzo a scatola ristretto di `SEAT` per lato; con un grezzo da modelli manca.
    pub stock_core: Option<Bvh>,
    /// La barra sta nelle griffe del divisore: sovrapporsi ai corpi della tavola è normale.
    pub divider: bool,
    pub lathe: bool,
    /// Per A B C: la distanza dall'asse del punto più lontano che gira, mm.
    pub arms: [f64; 3],
    /// Tornio: la stazione della torretta per indice dell'utensile del programma (la T).
    pub stations: Vec<f64>,
}

/// Gli assi con la torretta più lontana dalla punta di `away`.
pub fn back(axes: &[f64; 6], away: Vec3) -> [f64; 6] { std::array::from_fn(|k| axes[k] + away.get(k).unwrap_or(&0.0)) }

/// A che punto è il controllo: si legge anche mentre lavora.
#[derive(Default)]
pub struct State {
    pub issues: Vec<MachineIssue>,
    /// Tempo del programma controllato fin qui: gli urti fino a questo istante sono già in `issues`.
    pub time: f64,
    pub done: bool,
    pub error: Option<String>,
    /// Cresce a ogni urto trovato o allungato, e alla fine.
    pub revision: u64,
}

/// Il controllo in corso: annullabile; gli urti si leggono via via.
pub struct Check { cancel: Arc<AtomicBool>, state: Arc<Mutex<State>> }

fn lock(state: &Mutex<State>) -> MutexGuard<'_, State> { state.lock().unwrap_or_else(PoisonError::into_inner) }

impl Check {
    /// `job` prepara il lavoro nel thread del controllo.
    pub fn start(job: impl FnOnce() -> Job + Send + 'static) -> Check {
        let check = Check::at(State::default());
        let (cancel, state) = (check.cancel.clone(), check.state.clone());
        std::thread::spawn(move || {
            // Un errore interno non deve sembrare «nessun urto», né fermare la riproduzione per sempre.
            let out = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(&job(), &cancel, &state)));
            let mut s = lock(&state);
            s.error = out.unwrap_or_else(|_| Err(tr("errore interno del controllo della macchina").into())).err();
            s.done = true;
            s.revision += 1;
        });
        check
    }
    /// Un controllo fermo a questo stato.
    pub fn at(state: State) -> Check { Check { cancel: Arc::default(), state: Arc::new(Mutex::new(state)) } }
    /// Gli urti a controllo finito, anche con un errore (vedi `error`).
    pub fn issues(&self) -> Option<Vec<MachineIssue>> { let s = lock(&self.state); s.done.then(|| s.issues.clone()) }
    /// Gli urti trovati finora.
    pub fn so_far(&self) -> Vec<MachineIssue> { lock(&self.state).issues.clone() }
    /// Fin dove è arrivato: infinito a controllo finito, anche con un errore.
    pub fn checked_time(&self) -> f64 { let s = lock(&self.state); if s.done { f64::INFINITY } else { s.time } }
    pub fn error(&self) -> Option<String> { lock(&self.state).error.clone() }
    pub fn revision(&self) -> u64 { lock(&self.state).revision }
    pub fn count(&self) -> usize { lock(&self.state).issues.len() }
}
impl Drop for Check {
    fn drop(&mut self) { self.cancel.store(true, Ordering::Relaxed); }
}

/// Quanto si spostano i corpi fra due posizioni degli assi: la corsa lineare o l'arco più lungo dei rotativi, mm.
pub fn reach(a: &[f64; 6], b: &[f64; 6], arms: &[f64; 3]) -> f64 {
    let d = |k: usize| (b[k] - a[k]).abs();
    (0..3).map(|k| d(k + 3).to_radians() * arms[k]).fold((0..3).map(|k| d(k) * d(k)).sum::<f64>().sqrt(), f64::max)
}

/// L'istante del contatto fra due campioni, il secondo già in urto: si dimezza finché restano `CONTACT` mm. Se urta anche
/// il primo non c'è un inizio da cercare. Con `a` dopo `b` è l'istante del distacco.
/// `start`: l'inizio del movimento di `b`; prima, in una pausa, gli assi erano fermi.
fn contact(a: &Sample, b: &Sample, start: f64, arms: &[f64; 3], touch: impl Fn(&[f64; 6]) -> bool) -> f64 {
    if touch(&a.axes) { return b.time; }
    let (mut free, mut hit) = ((a.time.max(start), a.axes), (b.time, b.axes));
    while reach(&free.1, &hit.1, arms) > CONTACT {
        let mid = ((free.0 + hit.0) / 2.0, std::array::from_fn(|k| (free.1[k] + hit.1[k]) / 2.0));
        if touch(&mid.1) { hit = mid } else { free = mid }
    }
    hit.0
}

/// Come sono montati pezzo e staffaggi alla partenza: chi sta dentro la tavola o dentro il grezzo, con il messaggio e i
/// nomi dei due. Contro la tavola conta chi è dentro sia dov'è sia alzato di `SEAT` lungo la Z del pezzo: così non contano
/// né gli appoggi né ciò che è serrato da sotto, come un dado a T sotto il labbro della cava.
fn placement(job: &Job, tables: &[(&String, Bvh, &Xf)], work: &Xf) -> Vec<(String, [String; 2])> {
    let inside = |a: &Bvh, b: &Bvh, b_in_a: &Xf, eps: f64| hits(a, b, b_in_a, eps) || a.holds(b, b_in_a);
    // La tavola sono i corpi che portano il pezzo, dal primo giunto che si muove.
    let chain = job.package.urdf.chain(&job.package.work);
    let moving = chain.iter().position(|j| j.kind != JointKind::Fixed).unwrap_or(0);
    let place = |b: &str| if chain[moving..].iter().any(|j| j.child == b) { tr("la tavola").to_string() } else { body_name(b) };
    let mut out: Vec<(String, [String; 2])> = Vec::new();
    let mut add = |what: &str, place: &str, b: &str| {
        // Sulla tavola di una 5 assi i corpi sono più d'uno: si dice una volta.
        let shown = body_name(what);
        let mut rest = shown.chars();
        let first: String = rest.next().into_iter().flat_map(char::to_uppercase).collect();
        let message = trf!("{} dentro {}", first + rest.as_str(), place);
        if !out.iter().any(|o| o.0 == message) { out.push((message, [what.into(), b.into()])); }
    };
    let on_table = job.fixtures.iter().map(|f| (f.name.as_str(), &f.mesh)).chain(job.stock.iter().filter(|_| !job.divider).map(|s| ("grezzo", s)));
    let lifted = work.mul(&Xf::at([0.0, 0.0, SEAT]));
    for (name, mesh) in on_table {
        for (b, table, pose) in tables { if [work, &lifted].iter().all(|w| inside(table, mesh, &pose.inverse().mul(w), EPS)) { add(name, &place(b), b); } }
    }
    for f in &job.fixtures {
        // shortcut: contro un grezzo da modelli i triangoli più piccoli di `SEAT` sfuggono; restringerlo davvero se serve.
        let hit = match (&job.stock_core, &job.stock) {
            (Some(core), _) => inside(core, &f.mesh, &Xf::ID, EPS) || f.mesh.holds(core, &Xf::ID),
            (None, Some(stock)) => inside(stock, &f.mesh, &Xf::ID, SEAT),
            _ => false,
        };
        if hit { add(&f.name, tr("il grezzo"), "grezzo"); }
    }
    out
}

/// Di quanto si restringe il pezzo del tornio, mm: assorbe la tassellatura, chi striscia su una parete appena fatta e le
/// creste che una sgrossatura ci lascia (con κr 95° un decimo per millimetro di passata).
const SKIN: f64 = 0.3;

/// Il pezzo del tornio che si consuma: il suo profilo nel piano (raggio, z), rivoluzionato in una mesh.
struct Piece {
    /// Passate che asportano, con l'istante in cui cominciano, e quante sono già tolte.
    cuts: Vec<(f64, EngineCut)>,
    done: usize,
    turned: CrossSection,
    /// Dove ha lavorato un utensile motorizzato.
    milled: CrossSection,
    /// Il pezzo a un istante già passato: contiene quello di adesso.
    mesh: Bvh,
}

impl Piece {
    fn new(t: &Turning) -> Piece {
        // Senza unire i movimenti: una passata unita ha un tempo solo, e il corpo dell'utensile arriverebbe prima di lei.
        let plan = build_cut_plan(&t.program, &t.defs, &t.options);
        let starts = plan.moves.iter().enumerate().map(|(k, m)| t.program.moves[*m as usize].t0.max(if k > 0 { plan.end[k - 1] } else { 0.0 }));
        let cuts = starts.zip(plan.cuts).filter(|(_, c)| c.cutting).collect();
        let [r, z0, z1] = t.bar;
        let turned = CrossSection::new(vec![rect(0.0, r, z0, z1)]);
        let mut piece = Piece { cuts, done: 0, turned, milled: CrossSection::default(), mesh: Bvh::default() };
        piece.mesh = piece.revolved();
        piece
    }
    /// Toglie le passate cominciate prima di `t`; falso se non ce n'erano altre.
    /// shortcut: durante una passata (al più 8 mm) vale il pezzo com'è alla sua fine, o lama e bareno urterebbero nella
    /// gola che stanno facendo: il corpo che entra nel materiale di quella passata non si vede; accorciarle se serve.
    fn advance(&mut self, t: f64) -> bool {
        let n = self.cuts[self.done..].iter().take_while(|c| c.0 < t).count();
        if n == 0 { return false; }
        let (mut regions, mut rings) = (vec![], vec![]);
        for (_, c) in &self.cuts[self.done..self.done + n] {
            if c.silhouette.is_empty() { rings.push(milled(c)); }
            else { regions.push(tm_nc::lathe_tools::swept(&c.silhouette, [c.from[0], c.from[2]], [c.to[0], c.to[2]]).iter().map(|p| Vec2::new(p[0], p[1])).collect()); }
        }
        self.done += n;
        self.turned = self.turned.difference(&CrossSection::new(regions));
        if !rings.is_empty() { self.milled = self.milled.union(&CrossSection::new(rings)); }
        self.mesh = self.revolved();
        true
    }
    fn revolved(&self) -> Bvh {
        // Una passata lascia lati più corti di `EPS`, che nessun contatto attraversa: prima si semplifica. Spigoli vivi.
        let parts = self.turned.simplify(0.05).offset_with_params(-SKIN, 2, 2.0, 0).decompose();
        // Il pezzo troncato è caduto: resta la parte più vicina alle griffe, l'esterna se due ci arrivano.
        let key = |c: &CrossSection| { let b = c.bounds(); ((b.min.y * 100.0).round(), -b.max.x) };
        let Some(held) = parts.into_iter().filter(|c| !c.is_empty()).min_by(|a, b| { let (a, b) = (key(a), key(b)); a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)) }) else { return Bvh::default() };
        let held = held.difference(&self.milled);
        // La freccia delle corde, che in un foro sporgono verso l'asse, resta sotto 0,2 mm.
        let sides = (std::f64::consts::PI * (2.5 * held.bounds().max.x).max(0.0).sqrt()).ceil().max(24.0) as usize;
        let ring: Vec<(f64, f64)> = (0..=sides).map(|k| (std::f64::consts::TAU * (k % sides) as f64 / sides as f64).sin_cos()).collect();
        let mut tris = vec![];
        for poly in held.to_polygons() {
            for (i, a) in poly.iter().enumerate() {
                let b = poly[(i + 1) % poly.len()];
                for w in ring.windows(2) {
                    let at = |p: Vec2, (s, c): (f64, f64)| [p.x * c, p.x * s, p.y];
                    tris.extend([[at(*a, w[0]), at(*a, w[1]), at(b, w[1])], [at(*a, w[0]), at(b, w[1]), at(b, w[0])]]);
                }
            }
        }
        Bvh::new(tris)
    }
}

fn rect(r0: f64, r1: f64, z0: f64, z1: f64) -> Vec<Vec2> { vec![Vec2::new(r0, z0), Vec2::new(r1, z0), Vec2::new(r1, z1), Vec2::new(r0, z1)] }

/// La regione (raggio, z) che contiene tutto ciò che può togliere una passata a mandrino fermo.
/// shortcut: toglie il giro intero, non la sola cava: attorno a una fresatura il pezzo conta come vuoto e lì un urto non si
/// vede; per vederlo serve il solido del motore.
fn milled(c: &EngineCut) -> Vec<Vec2> {
    const FAR: f64 = 1e4;
    let (r, z) = (c.radius + SKIN, [c.from[2].min(c.to[2]), c.from[2].max(c.to[2])]);
    match &c.axis {
        // Radiale: dalla punta in fuori, lungo il suo asse.
        Some(a) => {
            let tip = |p: Vec3, a: Vec3| p[0] * a[0] + p[1] * a[1];
            rect((tip(c.from, a.from).min(tip(c.to, a.to)) - SKIN).max(0.0), FAR, z[0] - r, z[1] + r)
        }
        None => rect((crate::jaws::axis_distance([c.from, c.to, c.to]) - r).max(0.0), c.from[0].hypot(c.from[1]).max(c.to[0].hypot(c.to[1])) + r, z[0] - SKIN, FAR),
    }
}

/// Una coppia di corpi da provare: chi si muove con l'utensile (`None` = l'utensile montato) e chi sta col pezzo.
struct Pair {
    mover: Option<usize>,
    target: Target,
    /// I nomi dei due.
    bodies: [String; 2],
    /// Posa relativa dell'ultima prova senza urto, con utensile e mandrino fermo: se non cambia non si riprova.
    free: Option<(Xf, usize, bool)>,
    /// Ultimo campione a contatto e ultimo avviso della coppia.
    touched: Option<usize>,
    issue: Option<usize>,
}
#[derive(Clone, Copy)]
enum Target { Body(usize), Fixture(usize), Stock, Piece }

/// Le pose dei corpi in un campione.
struct Poses { tool_side: Vec<Xf>, work_side: Vec<Xf>, work: Xf, tool: Xf }

fn same(a: &Xf, b: &Xf) -> bool { a.t.iter().chain(a.r.iter().flatten()).zip(b.t.iter().chain(b.r.iter().flatten())).all(|(a, b)| (a - b).abs() < 1e-9) }

/// Prova tutti i campioni e scrive in `state`. Errore: qualcosa non si è potuto controllare.
pub fn run(job: &Job, cancel: &AtomicBool, state: &Mutex<State>) -> Result<(), String> {
    let p = &job.package;
    let meshes = load_meshes(&job.dir, &p.urdf)?;
    let mut missing = None;
    let mut bodies = |names: &[String]| -> Vec<(String, Bvh)> {
        names.iter().filter_map(|n| {
            let found = meshes.iter().find(|(l, _)| l == n);
            if found.is_none() { missing = Some(trf!("il corpo «{}» non ha una mesh", n)); }
            found.map(|(l, m)| (l.clone(), Bvh::from_mesh(&simplify(m, CELL), &|q| q)))
        }).collect()
    };
    let (tool_side, work_side) = (bodies(&p.tool_side), bodies(&p.work_side));
    // Contro il pezzo del tornio mesh piene: una torretta a filo della punta passa a filo degli spallamenti, e quelle
    // alleggerite spostano le facce di più.
    let full = |l: &String| meshes.iter().find(|m| m.0 == *l).map_or(Bvh::default(), |m| Bvh::from_mesh(&m.1, &|q| q));
    let on_piece: Vec<Bvh> = if job.turning.is_some() { tool_side.iter().map(|(l, _)| full(l)).collect() } else { vec![] };
    let poses = |axes: &[f64; 6], tool: usize| {
        let away = job.tools.get(tool).and_then(|t| t.away).unwrap_or([0.0; 3]);
        let mut q = p.joints(&back(axes, away));
        // La torretta ferma sulla stazione dell'utensile: nei campioni dei movimenti il cambio è già finito.
        if let Some((j, v)) = p.turret_at(job.stations.get(tool).copied().unwrap_or(1.0)) { q.insert(j, v); }
        let all = |side: &[(String, Bvh)]| side.iter().map(|(l, _)| p.urdf.pose(l, &q)).collect();
        let gauge = job.tools.get(tool).map_or(0.0, |t| t.gauge);
        let nose = p.urdf.pose(&p.nose, &q);
        Poses { tool_side: all(&tool_side), work_side: all(&work_side), work: p.work_frame(&q, job.g54), tool: nose.mul(&Xf::at([0.0, 0.0, -gauge])) }
    };
    // Coppie già a contatto con gli assi a zero: è il modello così, non una collisione del programma.
    // shortcut: quelle coppie non si controllano mai; se un modello ha corpi che si toccano a casa, dare gruppi più fini.
    let home = p.joints(&[0.0; 6]);
    let touching = |i: usize, j: usize| {
        let pose = |side: &[(String, Bvh)], k: usize| p.urdf.pose(&side[k].0, &home);
        hits(&work_side[j].1, &tool_side[i].1, &pose(&work_side, j).inverse().mul(&pose(&tool_side, i)), EPS)
    };
    let mut pairs: Vec<Pair> = Vec::new();
    for mover in (0..tool_side.len()).map(Some).chain([None]) {
        let a = mover.map_or("utensile", |i| &tool_side[i].0);
        let mut add = |target, b: &str| pairs.push(Pair { mover, target, bodies: [a.into(), b.into()], free: None, touched: None, issue: None });
        for (j, (b, _)) in work_side.iter().enumerate() { if !mover.is_some_and(|i| touching(i, j)) { add(Target::Body(j), b); } }
        for (j, f) in job.fixtures.iter().enumerate() { add(Target::Fixture(j), &f.name); }
        if mover.is_some() && job.stock.is_some() { add(Target::Stock, "grezzo"); }
        if job.turning.is_some() { add(Target::Piece, "pezzo"); }
    }
    let mut piece = job.turning.as_ref().map(Piece::new);
    if let Some(s) = job.samples.first().filter(|_| !job.lathe) {
        let (at, m) = (poses(&s.axes, job.steps[s.index].tool), &job.steps[s.index]);
        // Mesh piene: quelle alleggerite spostano le facce più della tolleranza.
        let tables: Vec<_> = work_side.iter().zip(&at.work_side).map(|((l, _), x)| (l, full(l), x)).collect();
        let mut st = lock(state);
        for (message, bodies) in placement(job, &tables, &at.work) {
            st.issues.push(MachineIssue { kind: "collision".into(), line: m.line, move_index: s.index, end_move: s.index, time: 0.0, message, count: 1, bodies: bodies.to_vec(), contacts: vec![(0.0, f64::INFINITY)] });
            st.revision += 1;
        }
    }
    // La posa di chi si muove nel sistema dell'altro.
    let placed = |mover: Option<usize>, target: Target, at: &Poses| {
        let still = match target { Target::Body(j) => &at.work_side[j], _ => &at.work };
        still.inverse().mul(mover.map_or(&at.tool, |i| &at.tool_side[i]))
    };
    // I due solidi di una coppia si toccano? `piece`: il pezzo del tornio.
    let meet = |mover: Option<usize>, target: Target, piece: &Option<Piece>, rel: &Xf, m: &Step| {
        let tool = || job.tools.get(m.tool).map(|t| if matches!(target, Target::Piece) { &t.body } else { &t.mesh });
        let still = match target {
            Target::Body(j) => Some(&work_side[j].1),
            Target::Fixture(j) => { let f = &job.fixtures[j]; Some(f.still.as_ref().filter(|_| m.still).unwrap_or(&f.mesh)) }
            Target::Stock => job.stock.as_ref(),
            Target::Piece => piece.as_ref().map(|p| &p.mesh),
        };
        let body = |i: usize| if matches!(target, Target::Piece) { &on_piece[i] } else { &tool_side[i].1 };
        still.zip(mover.map_or_else(tool, |i| Some(body(i)))).is_some_and(|(a, b)| hits(a, b, rel, EPS))
    };
    let touches = |mover: Option<usize>, target: Target, piece: &Option<Piece>, axes: &[f64; 6], m: &Step| meet(mover, target, piece, &placed(mover, target, &poses(axes, m.tool)), m);
    // shortcut: il corpo del mandrino del tornio resta all'angolo zero; per le parti che non sono tonde servirebbe
    // rivoluto attorno al suo asse.
    // shortcut: a campioni di STEP_MM e STEP_DEG, un contatto più breve può sfuggire; le macchine senza cartella non
    // hanno questo controllo. Per averlo ovunque va portato in `Fixtures::hits` del motore.
    for (n, s) in job.samples.iter().enumerate() {
        if cancel.load(Ordering::Relaxed) { return Ok(()); }
        let m = &job.steps[s.index];
        let at = poses(&s.axes, m.tool);
        // Anche a 180°: con l'asse verso il basso il motore del grezzo non prova gli staffaggi.
        let axis = tool_axis([s.axes[3], s.axes[4], s.axes[5]]);
        let tool_on_fixtures = job.lathe || !is_vertical(axis) || axis[2] < 0.0;
        for pair in &mut pairs {
            if pair.mover.is_none() && matches!(pair.target, Target::Fixture(_)) && !tool_on_fixtures { continue; }
            if pair.mover.is_some() && matches!(pair.target, Target::Piece) && job.tools.get(m.tool).is_some_and(|t| t.away.is_none()) { continue; }
            let rel = placed(pair.mover, pair.target, &at);
            if pair.free.as_ref().is_some_and(|(x, tool, still)| (*tool, *still) == (m.tool, m.still) && same(x, &rel)) { continue; }
            // Il pezzo si consuma soltanto: chi non tocca quello di prima non tocca nemmeno quello di adesso, che si rifà solo
            // se serve.
            let mut touching = meet(pair.mover, pair.target, &piece, &rel, m);
            if touching && matches!(pair.target, Target::Piece) && piece.as_mut().is_some_and(|p| p.advance(s.time)) {
                touching = meet(pair.mover, pair.target, &piece, &rel, m);
            }
            if !touching {
                pair.free = Some((rel, m.tool, m.still));
                // Si è appena staccata: l'istante è fra il campione di prima, con lo stesso utensile, e questo.
                let before = pair.touched.filter(|k| k + 1 == n).map(|k| &job.samples[k]).filter(|q| job.steps[q.index].tool == m.tool);
                if let (Some(q), Some(i)) = (before, pair.issue) {
                    let q = Sample { time: q.time.max(m.t0), ..*q };
                    let end = contact(s, &q, s.time, &job.arms, |axes| touches(pair.mover, pair.target, &piece, axes, m));
                    let mut st = lock(state);
                    if let Some(c) = st.issues[i].contacts.last_mut() { c.1 = end; }
                    st.revision += 1;
                }
                continue;
            }
            pair.free = None;
            let last = pair.touched.replace(n);
            let still = last.is_some_and(|k| k + 1 == n);
            // L'istante del contatto è fra il campione di prima, con lo stesso utensile, e questo.
            let before = n.checked_sub(1).map(|n| &job.samples[n]).filter(|q| !still && job.steps[q.index].tool == m.tool);
            let time = before.map_or(s.time, |q| contact(q, s, m.t0, &job.arms, |axes| touches(pair.mover, pair.target, &piece, axes, m)));
            let mut st = lock(state);
            // Lo stesso urto finché la coppia resta a contatto, o se si ritocca poco dopo nella stessa operazione.
            // shortcut: `GAP` si conta dall'ultimo campione a contatto, un po' prima del distacco vero: semmai un avviso in
            // più, mai uno in meno; contarlo dalla fine in `contacts` se i doppi danno fastidio.
            if let Some(it) = pair.issue.and_then(|i| st.issues.get_mut(i)) && (still || last.map(|k| &job.samples[k]).is_some_and(|q| job.steps[q.index].op == m.op && time - q.time < GAP)) {
                if it.end_move != s.index { (it.count, it.end_move) = (it.count + 1, s.index); }
                match it.contacts.last_mut().filter(|_| still) { Some(c) => c.1 = s.time, None => it.contacts.push((time, s.time)) }
                st.revision += 1;
                continue;
            }
            st.revision += 1;
            pair.issue = Some(st.issues.len());
            let [a, b] = &pair.bodies;
            let a = match (pair.mover, pair.target) { (None, Target::Piece) => "stelo o portautensile", (None, _) => "utensile o portautensile", _ => a };
            // Con i nomi tecnici: quello da leggere, nella lingua, lo fa `session::readable` da `bodies`.
            let message = format!("Collisione macchina: {a} contro {b}");
            st.issues.push(MachineIssue { kind: "collision".into(), line: m.line, move_index: s.index, end_move: s.index, time, message, count: 1, bodies: pair.bodies.to_vec(), contacts: vec![(time, s.time)] });
        }
        lock(state).time = s.time;
    }
    missing.map_or(Ok(()), Err)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tm_nc::collide::box_tris;

    /// Una barra Ø50 da Z -100 a 0 senza passate.
    fn bar() -> Piece {
        let program = tm_nc::gcode::parse_program("", "", Default::default());
        Piece::new(&Turning { program: program.into(), defs: vec![], options: CutPlanOptions { lathe: true, ..Default::default() }, bar: [25.0, -100.0, 0.0] })
    }
    fn cut(from: Vec3, to: Vec3, silhouette: Vec<[f64; 2]>, radius: f64, axis: Option<Vec3>) -> (f64, EngineCut) {
        (0.0, EngineCut { radius, tip_angle: 0.0, corner_radius: 0.0, cutting_length: 20.0, shoulder_length: 20.0, shank_radius: radius, parts: vec![], from, to, cutting: true, operation_index: 1, tool_index: 1,
            arc: None, axis: axis.map(|a| tm_nc::engine_cuts::CutAxis { from: a, to: a }), undercut: false, silhouette, thread: None })
    }
    /// Un cubetto da 2 mm con il centro a raggio `r` e quota `z` tocca il pezzo, o ci sta dentro?
    fn solid_at(p: &Piece, r: f64, z: f64) -> bool {
        let b = Bvh::new(box_tris([r - 1.0, -1.0, z - 1.0], [r + 1.0, 1.0, z + 1.0]));
        hits(&p.mesh, &b, &Xf::ID, EPS) || p.mesh.holds(&b, &Xf::ID)
    }

    /// Uno stelo da 25 con la faccia a X24 ha tutti i vertici fuori dalla barra di raggio 25: il centro della faccia è dentro.
    #[test]
    fn a_flat_shank_face_meets_the_bar() {
        let p = bar();
        let shank = |x: f64| Bvh::new(box_tris([x, -12.5, -60.0], [x + 25.0, 12.5, -35.0]));
        assert!(hits(&p.mesh, &shank(24.0), &Xf::ID, EPS));
        assert!(!hits(&p.mesh, &shank(24.95), &Xf::ID, EPS));
    }

    /// Troncando, il pezzo staccato cade; con un codolo in mezzo resta attaccato.
    #[test]
    fn a_parted_piece_falls_off() {
        let blade = vec![[0.0, 0.0], [30.0, 0.0], [30.0, 3.0], [0.0, 3.0]];
        for (x, held) in [(3.0, true), (-0.2, false)] {
            let mut p = bar();
            p.cuts = vec![cut([30.0, 0.0, -50.0], [x, 0.0, -50.0], blade.clone(), 0.0, None)];
            assert!(p.advance(1.0) && !p.advance(2.0));
            assert_eq!((solid_at(&p, 15.0, -20.0), solid_at(&p, 15.0, -48.5), solid_at(&p, 15.0, -80.0)), (held, false, true), "X {x}");
        }
    }

    /// A mandrino fermo si toglie tutto l'anello attorno alla cava, e un foro radiale passante non stacca il pezzo.
    #[test]
    fn milled_zones_count_as_empty() {
        let mut p = bar();
        // Fresa Ø10 lungo la faccia a 20 mm dall'asse, profonda 5; punta radiale Ø6 a Z -30, oltre l'asse.
        p.cuts = vec![cut([20.0, -30.0, -5.0], [20.0, 30.0, -5.0], vec![], 5.0, None), cut([40.0, 0.0, -30.0], [-5.0, 0.0, -30.0], vec![], 3.0, Some([1.0, 0.0, 0.0]))];
        assert!(p.advance(1.0));
        assert_eq!([(20.0, -3.0), (12.0, -3.0), (20.0, -8.0), (15.0, -30.0), (15.0, -80.0)].map(|(r, z)| solid_at(&p, r, z)), [false, true, true, false, true]);
    }
}
