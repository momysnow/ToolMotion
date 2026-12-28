//! Lo stato dell'app senza interfaccia (programma aperto, lettura,
//! macchina, setup, utensili, tempo). Le preferenze e i dati per programma stanno negli stessi file della prima versione.

use std::cell::RefCell;
use std::collections::{BTreeMap, HashMap};
use std::path::PathBuf;
use std::rc::Rc;
use std::sync::Arc;

use serde::{Deserialize, Serialize};
use serde_json::{Value, json};
use tm_nc::gcode::{ARC, Bounds, FEED, LatheOptions, Warning, MachineMotion, ParseOptions, Pose, Program, SimToolType, ToolHint, describe_tool, lathe_motion_name, measure_program, motion_name, move_at, move_changes, operation_at, parse_program, place_program, pose_at, retime, wcs_offset};
use tm_nc::kinematics::lerp_rot;
use tm_nc::machine_kinematics::{KinematicConfig, RotaryMode, has_joint_motion, is_tcp, kinematic_model};
use tm_nc::machines::{AxisKind, Machine, MachineLibraryData, axis, axis_rates, current_g54, current_machine, empty_machine_library, find_machine, is_lathe, machine_summary, rapid_rate, validate_machine, DEFAULT_MACHINE_ID};
use tm_nc::models::{Mesh, Model, ModelRole, Shape, ViseAxis, align_model, box_point, create_model, merge_boxes, model_bounds, union_bounds};
use tm_nc::nc::core::RotaryAxis;
use tm_nc::nc::dialect::{Dialect, Language, language_label};
use tm_nc::package::{ControlRules, Package};
use tm_nc::samples::{SAMPLES, Sample, SampleModelDef, SampleSetup};
use tm_nc::setup::{JawKind, MachineIssue, Setup, StockMode, auto_stock, default_setup, lathe_stock, machine_coords, tool_gauge, travel_issues, wcs_offsets};
use tm_nc::tools::{Tool, ToolLibraryData, empty_tool_library_data, gauge_length, tool_from_comment, validate_tool};
use tm_nc::i18n::{Lang, tr};
use tm_nc::{Vec3, js, tk, trf};

use crate::lap;
use crate::format::{f1, f3, fmt_time, num};
use crate::compare::{Compare, Finished};
use crate::machine_check::Check;
use crate::stock_engine::{Fixtures, SimOptions, StockSim};
use crate::store::Store;

/// Tolleranza della simulazione salvata (`precisionMm`), con il valore della qualità scelta come predefinito.
pub fn precision_pref(st: &Store) -> f64 {
    let quality = match st.get("quality", String::from("medium")).as_str() { "low" => 0.05, "high" => 0.005, _ => 0.02 };
    st.get("precisionMm", quality)
}

/// Un evento della verifica (`SessionEvent`): collisione del motore del grezzo o fuori corsa della macchina.
#[derive(Clone, Debug, PartialEq)]
pub struct Event {
    pub time: f64,
    /// I tratti di tempo in cui i corpi si toccano, in ordine.
    pub contacts: Vec<(f64, f64)>,
    pub line: usize,
    pub label: String,
    pub detail: String,
    pub travel: bool,
    /// Nomi tecnici dei corpi che si toccano: quelli dell'URDF, «utensile», «grezzo», «griffe», «staffaggio…».
    pub bodies: Vec<String>,
}
/// Quanto ci si può fidare dell'elenco degli eventi, e che cosa è stato controllato. `off`: fra i non controllati, quelli
/// spenti nel setup.
#[derive(Clone, Debug, PartialEq)]
pub struct Verdict { pub outcome: Outcome, pub checked: Vec<&'static str>, pub unchecked: Vec<&'static str>, pub off: Vec<&'static str> }
impl Verdict {
    /// L'esito in una frase, la stessa nella pagina Info e nel rapporto. `blank`: nessun programma aperto.
    pub fn text(&self, problems: usize, blank: bool) -> String {
        match &self.outcome {
            Outcome::Empty => if blank { tr("Nessun programma aperto") } else { tr("Nessun movimento da controllare") }.into(),
            Outcome::Off => tr("Verifiche facoltative spente").into(),
            Outcome::Running(k) => trf!("Controllo in corso · {}%", k),
            Outcome::Incomplete(why) => trf!("Verifica incompleta: {}", why),
            Outcome::Done if !self.off.is_empty() => trf!("Verifica parziale, controlli spenti: {}", self.off.join("; ")),
            Outcome::Done => match problems { 0 => tr("Nessun problema trovato").into(), 1 => tr("1 problema trovato").into(), n => trf!("{} problemi trovati", n) },
        }
    }
}
#[derive(Clone, Debug, PartialEq)]
pub enum Outcome {
    /// Nessun movimento da controllare.
    Empty,
    /// Verifiche facoltative tutte spente: i rapidi nel pezzo si provano sempre.
    Off,
    /// Percentuale già controllata.
    Running(u32),
    Incomplete(String),
    /// Finito, senza errori: un elenco vuoto vuol dire nessun problema, se nessun controllo è spento.
    Done,
}
/// Su che cosa si ferma la riproduzione (preferenza `stopOn`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StopOn { pub collision: bool, pub travel: bool, pub tool: bool }
impl StopOn {
    /// L'interruttore unico di prima («Ferma su collisione»): urti e fuori corsa insieme.
    pub fn events(on: bool) -> StopOn { StopOn { collision: on, travel: on, tool: false } }
    pub fn choices(&mut self) -> [(&'static str, &mut bool); 3] {
        [(tr("Urti"), &mut self.collision), (tr("Fuori corsa"), &mut self.travel), (tr("Cambio utensile"), &mut self.tool)]
    }
}
/// Da cosa dipende l'elenco degli eventi: `version`, motore del grezzo (finito, avanzamento), controllo della macchina, lingua.
type EventKey = (u64, Option<(bool, u64)>, Option<u64>, Lang);

/// Opzioni di lettura del programma, salvate per nome (`programReading`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
// Quote senza decimali, compensazione raggio e assi rotativi seguono il programma: i vecchi campi salvati sono ignorati.
// shortcut: X100 senza punto vale sempre 100 mm, se serve il modo Fanuc (0,1 mm) va nel controllo della macchina.
pub struct Reading { pub dialect: Dialect, pub block_skip: bool }

/// Setup salvato per nome del programma (`savableSetup`): i campi assenti restano quelli predefiniti.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
struct SavedSetup {
    machine_id: Option<String>,
    g54: Option<Vec3>,
    wcs: Option<BTreeMap<String, Vec3>>,
    stock_mode: Option<StockMode>,
    #[serde(rename = "box")]
    stock_box: Option<Bounds>,
    checks: Option<BTreeMap<String, bool>>,
    tailstock: Option<bool>,
    jaw_diameter: Option<f64>,
    jaw_kind: Option<JawKind>,
    /// Se manca (setup di prima) è automatica una G54 uguale a quella della macchina.
    g54_auto: Option<bool>,
}

/// G54 che porta il fondo (`bottom`, quota pezzo) sul piano e il centro XY del grezzo sull'origine della tavola `table`.
fn on_table(table: Vec3, stock: &Bounds, bottom: f64) -> Vec3 {
    [table[0] - (stock.min[0] + stock.max[0]) / 2.0, table[1] - (stock.min[1] + stock.max[1]) / 2.0, table[2] - bottom]
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum ToastKind { Info, Warning }
#[derive(Clone, Debug)]
pub struct Toast { pub message: String, pub kind: ToastKind }

/// Il pannello Info all'istante corrente (`InfoSnapshot`).
#[derive(Clone, Debug, Default)]
pub struct Info {
    pub x: f64, pub y: f64, pub z: f64, pub rot: Option<String>,
    pub f: String, pub s: String, pub line_text: String, pub line: String, pub motion: String,
    pub op: String, pub tool: String, pub op_progress: String, pub plane: String, pub abs: String, pub wcs: String,
    pub coolant: String, pub comp: String, pub status_line: String, pub modal: String,
}

/// Gli angoli del programma interpolati nel movimento, anche di assi che la macchina non ha.
fn program_rot(p: &Program, index: usize, time: f64) -> Vec3 {
    let m = &p.moves[index];
    let before = if index > 0 { p.moves[index - 1].rot } else { [0.0; 3] };
    let span = m.t1 - m.t0;
    let t = if span > 1e-9 { ((time - m.t0) / span).clamp(0.0, 1.0) } else { 1.0 };
    lerp_rot(before, m.rot, t)
}
/// Gli stessi angoli, solo degli assi della macchina.
fn rot_in(p: &Program, kin: &Kinematics, index: usize, time: f64) -> Vec3 {
    let r = program_rot(p, index, time);
    let mut o = [0.0; 3];
    for (k, n) in ["A", "B", "C"].iter().enumerate() { if kin.axes.iter().any(|a| a == n) { o[k] = r[k]; } }
    o
}
/// Quote degli assi X Y Z A B C (naso mandrino, coordinate macchina); `gauge`: lunghezza dal naso alla punta per utensile.
fn axes_in(p: &Program, kin: &Kinematics, g54: Vec3, gauge: impl Fn(usize) -> f64, time: f64) -> Option<[f64; 6]> {
    let pose = pose_at(p, time)?;
    let m = &p.moves[pose.index];
    let rot = rot_in(p, kin, pose.index, time);
    let mc = machine_coords(g54, [pose.x, pose.y, pose.z], gauge(m.tool as usize), Some((&kin.cfg.model, is_tcp(kin.cfg.mode, m), rot)));
    Some([mc[0], mc[1], mc[2], rot[0], rot[1], rot[2]])
}

/// Cinematica per il programma aperto: assi rotativi usati che la macchina possiede, modello, se i giunti spostano la punta.
#[derive(Clone, Debug, Default)]
pub struct Kinematics { pub axes: Vec<String>, pub cfg: KinematicConfig, pub joint: bool }

pub struct Session {
    pub store: Store,
    pub tools: ToolLibraryData,
    pub machines: MachineLibraryData,
    pub file_name: String,
    pub file_path: Option<PathBuf>,
    /// Il file aperto è in Windows-1252: si risalva così.
    pub latin: bool,
    /// Indice in `SAMPLES` del programma d'esempio aperto.
    pub sample: Option<usize>,
    pub text: String,
    pub original_text: String,
    pub saved_text: String,
    /// Testo diverso dal salvato: si confronta solo quando uno dei due cambia (`set_text`), non a ogni fotogramma.
    edited: bool,
    /// Lettura di `text` in un thread, con l'inizio e la chiave delle opzioni: finché c'è, `program` è quello di prima.
    next: Option<(std::time::Instant, Vec<Value>, std::thread::JoinHandle<Program>)>,
    /// `text` è cambiato ancora mentre il thread leggeva: finito quello, si rilegge.
    stale: bool,
    pub reading: Reading,
    pub program: Program,
    pub defs: Vec<Tool>,
    /// `scene::away` di ogni utensile, con la sua T: la rilettura li cerca per numero.
    away: Vec<(f64, Option<Vec3>)>,
    pub setup: Setup,
    pub machine: Machine,
    /// La cartella della macchina (URDF, mesh, regole del controllo), se la macchina ne ha una.
    pub package: Option<Arc<Package>>,
    /// G54 scelta dall'app: pezzo appoggiato al centro della tavola (solo macchine da cartella). Falso se scritta a mano.
    pub g54_auto: bool,
    /// Riletture annidate per la G54 automatica (vedi `rebuild_sim`).
    g54_rounds: u8,
    /// Collisioni della macchina della cartella lungo il programma, calcolate in un thread.
    pub machine_check: Option<Check>,
    pub kin: Kinematics,
    /// Modelli dei programmi non aperti, anche quelli che non si è riusciti a scrivere su disco.
    models_by_program: HashMap<String, Vec<Model>>,
    pub stock: Bounds,
    /// Quanto grezzo resta sotto le lavorazioni che arrivano alle facce strette chiudendo in X e in Y (vedi `room_below`).
    room: [f64; 2],
    pub issues: Vec<MachineIssue>,
    /// Simulazione del grezzo (assente con un grezzo non valido) e la nota del motore nella barra di stato.
    pub sim: Option<StockSim>,
    pub engine_note: String,
    /// Confronto con il pezzo finito della superficie mostrata (vedi `poll_compare`); i suoi modelli e la versione per cui
    /// sono stati guardati.
    pub compare: Option<Compare>,
    finished: (u64, Option<Arc<Finished>>),
    /// Ultimo grezzo da modello, triangoli e solido (`None` se non è chiuso): cambiare il testo non lo ricostruisce.
    stock_solid: Option<(Vec<f32>, Option<manifold_rust::manifold::Manifold>)>,
    /// Tolleranza della simulazione, mm (lo slider «Precisione»).
    pub precision: f64,
    parse_key: Vec<Value>,
    pub time: f64,
    pub playing: bool,
    /// La riproduzione aspetta il grezzo: precalcolo non abbastanza avanti o superficie mostrata indietro.
    pub waiting: bool,
    pub parse_ms: u128,
    pub toasts: Vec<Toast>,
    /// Cresce a ogni cambiamento di programma, setup o macchina: la vista ricostruisce la scena.
    pub version: u64,
    /// Cresce a ogni apertura di un programma (la vista si adatta solo allora).
    pub program_id: u64,
    /// Modello in posizionamento (`previewModels`): sostituisce quello del setup nella vista, in azzurro.
    pub preview: Option<Model>,
    /// Tornio: le griffe come staffaggi nel sistema del pezzo (vedi `jaws`), rifatte a ogni `rebuild_sim`.
    pub jaws: Vec<Model>,
    /// Le griffe importate nascoste: non si disegnano, ma si controllano come gli altri staffaggi nascosti.
    hidden_jaws: Vec<Model>,
    /// L'elenco degli eventi già pronto, con la chiave per cui vale (vedi `event_list`).
    events: RefCell<(Option<EventKey>, Rc<Vec<Event>>)>,
}

const SIM_TYPE: [(&str, SimToolType); 8] = [("end-mill", SimToolType::Flat), ("face-mill", SimToolType::Face), ("ball-mill", SimToolType::Ball),
    ("bull-nose", SimToolType::Bull), ("drill", SimToolType::Drill), ("chamfer-mill", SimToolType::Chamfer), ("t-slot", SimToolType::TSlot), ("lollipop", SimToolType::Lollipop)];

impl Session {
    /// Librerie dal disco e nessun programma: gli esempi si aprono dal menu.
    pub fn new(store: Store) -> Session {
        let (tools, machines) = load_libraries(&store);
        let machine = find_machine(Some(DEFAULT_MACHINE_ID), &machines);
        let program = parse_program("", "", ParseOptions::default());
        let setup = default_setup(&program, &machine);
        let precision = precision_pref(&store);
        let mut s = Session {
            store, tools, machines, file_name: String::new(), file_path: None, latin: false, sample: None, text: String::new(), original_text: String::new(),
            saved_text: String::new(), edited: false, next: None, stale: false, reading: Reading::default(), program, defs: vec![], away: vec![], setup, machine, package: None, g54_auto: true, g54_rounds: 0, machine_check: None, kin: Kinematics::default(),
            models_by_program: HashMap::new(), stock: Bounds { min: [0.0; 3], max: [0.0; 3] }, room: [0.0; 2], issues: vec![], parse_key: vec![],
            sim: None, engine_note: String::new(), compare: None, finished: (u64::MAX, None), stock_solid: None, precision,
            time: 0.0, playing: false, waiting: false, parse_ms: 0, toasts: vec![], version: 0, program_id: 0, preview: None, jaws: vec![], hidden_jaws: vec![], events: RefCell::default(),
        };
        s.build_program("", true);
        s
    }

    pub fn sample(&self) -> Option<&'static Sample> { self.sample.map(|i| &SAMPLES[i]) }
    pub fn dirty(&self) -> bool { self.edited }
    /// Nessun testo: l'utensile e l'operazione che il lettore aggiunge da solo non si mostrano.
    pub fn blank(&self) -> bool { self.text.trim().is_empty() }
    pub fn toast(&mut self, message: impl Into<String>, kind: ToastKind) { self.toasts.push(Toast { message: message.into(), kind }); }

    // ================= Apertura e costruzione =================

    /// Apre un programma (il chiamante ha già chiesto conferma se c'erano modifiche non salvate). `file`: percorso sul
    /// disco e se è in Windows-1252.
    pub fn open_program(&mut self, text: String, name: String, sample: Option<usize>, file: Option<(PathBuf, bool)>) {
        // I modelli del programma che si chiude restano per quando lo si riapre.
        let models = std::mem::take(&mut self.setup.models);
        if !self.file_name.is_empty() { self.models_by_program.insert(self.file_name.clone(), models); }
        self.file_name = name;
        self.latin = file.as_ref().is_some_and(|f| f.1);
        self.file_path = file.map(|f| f.0);
        self.sample = sample;
        self.original_text = text.clone();
        self.saved_text = text.clone();
        self.edited = false;
        self.text = text.clone();
        self.program_id += 1;
        self.build_program(&text, true);
    }
    pub fn open_sample(&mut self, index: usize) {
        let s = &SAMPLES[index];
        self.open_program(s.program(), s.file.into(), Some(index), None);
    }

    /// Il testo è stato scritto in `path`. Con un nome nuovo (o da un esempio) setup, utensili, lettura e modelli passano
    /// a quel nome, o alla riapertura il file avrebbe la macchina predefinita.
    pub fn saved_as(&mut self, path: PathBuf) {
        self.saved_text = self.text.clone();
        self.edited = false;
        let finer = self.sim_precision() > self.precision;
        let name = path.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned());
        // La lettura in corso è con il nome di prima.
        self.finish_reading();
        self.file_path = Some(path);
        if name == self.file_name && self.sample.is_none() { return; }
        // Gli utensili dell'esempio passano al file, la sua precisione minima no: da lì vale quella scelta.
        let tools = Some(self.assigned_tools(&self.file_name)).filter(|t| !t.is_empty());
        self.store.set_keyed("programTools", &name, tools, 200);
        let reading = self.store.keyed::<Value>("programReading", &self.file_name);
        self.store.set_keyed("programReading", &name, reading, 200);
        (self.file_name, self.sample) = (name, None);
        // Il nome conta anche per il linguaggio (estensione .h): si rilegge come farebbe la riapertura.
        let text = self.text.clone();
        self.build_program(&text, false);
        self.save_models();
        self.save_setup();
        if finer { self.toast(trf!("Il file usa la precisione scelta, {} mm, più fine di quella dell'esempio: il calcolo riparte e può durare molto", f3(self.precision)), ToastKind::Warning); }
    }

    /// Testo cambiato: si rilegge il programma, il setup resta.
    pub fn set_text(&mut self, text: String) {
        self.read_text(text);
        self.finish_reading();
    }
    /// Come [`Session::set_text`], ma legge in un thread: il programma di prima resta finché `poll_reading` non trova pronto
    /// il nuovo.
    /// shortcut: piano dei tagli, copie e scena restano nel thread della finestra (a 100 mila righe circa 0,1 s), e con le
    /// quote macchina una G54 automatica che cambia fa rileggere lì; spostarli quando il motore può nascere senza piano.
    pub fn read_text(&mut self, text: String) {
        if text == self.text { return; }
        self.edited = text != self.saved_text;
        self.text = text;
        self.playing = false;
        // Una lettura per volta: chi scrive in fretta in un programma lungo ne avvierebbe una a ogni pausa.
        self.stale = self.is_reading();
        if !self.stale { self.start_reading(); }
    }
    fn start_reading(&mut self) {
        let (name, text) = (self.file_name.clone(), self.text.clone());
        let (options, key) = self.parse_options(&name, &self.machine, self.setup.g54, &self.setup.wcs, None);
        let read = move || { lap(""); let p = parse_program(&text, &name, options); lap("lettura (tm-lettura)"); p };
        let thread = std::thread::Builder::new().name("tm-lettura".into()).stack_size(64 << 20).spawn(read).expect("thread della lettura");
        self.next = Some((std::time::Instant::now(), key, thread));
    }
    pub fn is_reading(&self) -> bool { self.next.is_some() }
    /// Prende il programma nuovo se è pronto; vero finché si sta leggendo.
    pub fn poll_reading(&mut self) -> bool {
        if self.next.as_ref().is_some_and(|n| n.2.is_finished()) {
            if std::mem::take(&mut self.stale) { self.start_reading(); } else { self.finish_reading(); }
        }
        self.is_reading()
    }
    /// Aspetta la lettura in corso e ne prende il programma. Un Play premuto nel frattempo resta.
    pub fn finish_reading(&mut self) {
        if !self.is_reading() { return; }
        lap("");
        let (text, playing) = (self.text.clone(), self.playing);
        self.build_program(&text, false);
        self.playing = playing;
    }

    /// Lingua cambiata: avvisi, fuori corsa e note sono scritti in quella di prima, si rilegge tutto. Il grezzo già finito
    /// torna dalla cache, che non ha testi.
    pub fn retranslate(&mut self) {
        // Una lettura in corso è nella lingua di prima.
        self.stale = self.is_reading();
        let (text, playing) = (self.text.clone(), self.playing);
        self.build_program(&text, false);
        self.playing = playing;
    }

    /// Lettura del programma e preparazione. `fresh`: nuovo file (setup da salvato o dall'esempio).
    fn build_program(&mut self, text: &str, fresh: bool) {
        let stale = std::mem::take(&mut self.stale);
        let next = self.next.take().filter(|_| !stale);
        let t0 = next.as_ref().map_or_else(std::time::Instant::now, |n| n.0);
        let prev_time = self.time;
        let name = self.file_name.clone();
        lap("copie del testo e resto");
        if fresh {
            self.away.clear();
            // Macchina e origini note prima della lettura: il controllo sceglie le regole ISO, le origini servono a G53/G28.
            self.reading = self.store.keyed("programReading", &name).unwrap_or_default();
            let saved = self.saved_setup(&name);
            let preset = self.sample().and_then(|s| s.setup.as_ref());
            let machine = self.machine_for(&name);
            let g54 = saved.as_ref().and_then(|s| s.g54).or(preset.filter(|p| p.machine_id == machine.id).and_then(|p| p.g54)).unwrap_or(machine.g54);
            let mut wcs = preset.and_then(|p| p.wcs.clone()).unwrap_or_default();
            wcs.extend(saved.and_then(|s| s.wcs).unwrap_or_default());
            let (options, first) = self.parse_options(&name, &machine, g54, &wcs, None);
            let mut program = parse_program(text, &name, options);
            lap("lettura");
            self.init_setup(&program);
            let (options, again) = self.parse_options(&name, &self.machine, self.setup.g54, &self.setup.wcs, Some(&program));
            lap("setup");
            if again != relevant_key(first, &program) { drop(program); program = parse_program(text, &name, options); lap("lettura"); }
            self.program = program;
        } else {
            let (options, key) = self.parse_options(&name, &self.machine, self.setup.g54, &self.setup.wcs, None);
            // La lettura del thread vale solo se intanto le opzioni non sono cambiate.
            self.program = next.filter(|n| n.1 == key).and_then(|n| n.2.join().ok()).unwrap_or_else(|| parse_program(text, &name, options));
            lap("lettura");
        }
        self.parse_key = self.parse_options(&name, &self.machine, self.setup.g54, &self.setup.wcs, Some(&self.program)).1;
        for l in &self.program.used_wcs {
            if l != "G54" && l != "G53" { self.setup.wcs.entry(l.clone()).or_insert([0.0; 3]); }
        }
        self.resolve_tools();
        let offsets = self.offsets();
        place_program(&mut self.program, &offsets);
        if let Some(w) = self.oversize() {
            if fresh { self.toast(w.message.clone(), ToastKind::Warning); }
            self.program.warnings.insert(0, w);
        }
        self.playing = false;
        lap("utensili e origini");
        self.rebuild_sim();
        let total = self.program.stats.total_time;
        self.time = if fresh { 0.0 } else { prev_time.min(total) };
        self.parse_ms = t0.elapsed().as_millis();
    }

    /// Un percorso oltre dieci volte la corsa di un asse: quasi sempre quote in millesimi scritte senza punto decimale.
    fn oversize(&self) -> Option<Warning> {
        let b = &self.program.stats.bounds;
        ["X", "Y", "Z"].iter().enumerate().find_map(|(k, name)| {
            let (size, travel) = (b.max[k] - b.min[k], axis(&self.machine, name).map(|a| a.max - a.min).filter(|t| *t > 0.0)?);
            if !(size.is_finite() && size > 10.0 * travel) { return None; }
            // Una delle due estremità è oltre cinque corse dallo zero.
            let line = self.program.moves.iter().find(|m| [m.x1, m.y1, m.z1][k].abs() > 4.0 * travel).map_or(0, |m| m.line);
            let metres = |v: f64| tm_nc::i18n::dec(js::fmt(js::round(v / 100.0) / 10.0));
            // Solo i controlli ISO leggono in millesimi le quote senza punto.
            let advice = if self.program.language.detected.language == Language::Iso { tr("quote senza punto decimale? Se il controllo le legge in millesimi, in controllo.tmc metti quote_senza_punto = \"unita-minime\"") } else { tr("controlla le quote") };
            Some(Warning { line, message: trf!("Percorso di {} m in {}, ma la corsa è {} m: {}", metres(size), name, metres(travel), advice), count: 1, skipped: false })
        })
    }

    /// Setup salvato del programma; la G54 del vecchio divisore diventa quella della macchina di oggi.
    /// Di un esempio conta solo se è sulla sua macchina: le quote di un'altra non valgono.
    fn saved_setup(&self, name: &str) -> Option<SavedSetup> {
        let mut s: SavedSetup = self.store.keyed("setups", name)?;
        if self.sample.is_some() && s.machine_id.as_ref().is_some_and(|id| *id != self.machine_for(name).id) { return None; }
        s.g54 = s.g54.map(|g| current_g54(&self.machine_for(name), g));
        Some(s)
    }
    /// Macchina del programma: un esempio si apre sempre sulla sua, mai su una scelta prima; un file sulla sua salvata o
    /// sull'ultima usata.
    fn machine_for(&self, name: &str) -> Machine {
        if let Some(s) = self.sample() { return find_machine(Some(s.setup.as_ref().map_or(DEFAULT_MACHINE_ID, |p| &p.machine_id)), &self.machines); }
        let saved = self.store.keyed::<SavedSetup>("setups", name).and_then(|s| s.machine_id);
        let id = saved.unwrap_or_else(|| self.store.get("machineId", DEFAULT_MACHINE_ID.to_string()));
        find_machine(Some(&id), &self.machines)
    }

    /// Opzioni del lettore e la chiave di ciò che può cambiarne il risultato (origini se usa coordinate macchina o più
    /// origini, raggi se la compensazione è attiva, lunghezze degli utensili assegnati se usa coordinate macchina).
    fn parse_options(&self, name: &str, machine: &Machine, g54: Vec3, wcs: &BTreeMap<String, Vec3>, program: Option<&Program>) -> (ParseOptions, Vec<Value>) {
        let r = self.reading;
        let rules = self.rules_for(machine).unwrap_or_default();
        let assigned: BTreeMap<String, Tool> = self.assigned_tools(name)
            .into_iter().filter_map(|(num, t)| Some((num, validate_tool(&t).ok()?))).collect();
        // Tornio: G41/G42 compensano il raggio di punta dell'inserto, non metà del tagliente.
        let radii: BTreeMap<&String, f64> = assigned.iter().map(|(num, t)| (num, t.insert.as_ref().map_or(t.diameter / 2.0, |i| i.nose_radius))).collect();
        // Tornio: quanto la torretta sta dietro la punta, dalle misure dell'ultima lettura (`rebuild_sim` rilegge se cambiano).
        let lathe = is_lathe(machine);
        let gauges: BTreeMap<String, Vec3> = if lathe { self.away.iter().map(|(num, a)| (js::fmt(*num), a.unwrap_or_default())).collect() }
            else { assigned.iter().map(|(num, t)| (num.clone(), [0.0, 0.0, tool_gauge(machine, Some(t))])).collect() };
        let mut origins = BTreeMap::from([("G54".to_string(), [0.0; 3])]);
        origins.extend(wcs.clone());
        for o in origins.values_mut() { *o = [g54[0] + o[0], g54[1] + o[1], g54[2] + o[2]]; }
        let rotary: Vec<RotaryAxis> = machine.axes.iter().filter_map(|a| match &a.kind {
            AxisKind::Rotary { continuous, .. } => Some(RotaryAxis { name: a.name.clone(), min: a.min, max: a.max, continuous: *continuous }),
            AxisKind::Linear { .. } => None,
        }).collect();
        let uses_origins = program.is_none_or(|p| p.machine_moves || p.used_wcs.len() > 1 || !p.defined_origins.is_empty());
        let uses_gauges = program.is_none_or(|p| p.machine_moves);
        let uses_radii = program.is_none_or(|p| p.language.compensation);
        let rates = axis_rates(machine);
        let change_z = self.change_z(machine);
        let key = vec![
            json!(machine.id), json!(machine.revision), json!(machine.control),
            json!(rotary.iter().map(|a| json!([a.name, a.min, a.max, a.continuous])).collect::<Vec<_>>()),
            json!([json!(rapid_rate(machine)), json!(rates), json!(change_z)]), json!(machine.tool_changer.change_time), json!(r), json!(format!("{rules:?}")),
            if uses_origins { json!(origins) } else { Value::Null }, if uses_radii { json!(radii) } else { Value::Null },
            if uses_gauges { json!(gauges) } else { Value::Null },
        ];
        let lookup: Vec<(f64, f64)> = radii.iter().map(|(k, v)| (js::parse_float(k), *v)).collect();
        let options = ParseOptions {
            rapid_rate: Some(rapid_rate(machine)), change_time: Some(machine.tool_changer.change_time), control: Some(machine.control.clone()),
            dialect: if r.dialect == Dialect::Auto { rules.dialect } else { r.dialect }, decimal: rules.decimal, block_skip: r.block_skip,
            compensation: rules.compensation,
            origins: Some(origins), rotary: Some(rotary),
            tool_radius: Some(Box::new(move |n| lookup.iter().find(|(k, _)| *k == n).map(|(_, r)| *r))),
            lathe: is_lathe(machine).then_some(LatheOptions { max_rpm: machine.spindle.max_rpm, positions: machine.tool_changer.pockets }),
            // Come `resolve_tools`: l'utensile assegnato al T, altrimenti quello del commento.
            machine: Some(MachineMotion {
                rates,
                tool_gauge: Box::new(move |h| gauges.get(&js::fmt(h.num)).copied().unwrap_or_else(|| [0.0, 0.0, if lathe { 0.0 } else { gauge_length(tool_from_comment(h).ok().as_ref()) }])),
                change_z,
                head: ["A", "B", "C"].map(|n| axis(machine, n).is_some_and(|a| matches!(&a.kind, AxisKind::Rotary { on, .. } if on == "head"))),
            }),
        };
        (options, key)
    }

    /// Rilegge il programma se è cambiato qualcosa che ne cambia il risultato (macchina, origini, raggi, opzioni).
    fn reparse_if_needed(&mut self) -> bool {
        let key = self.parse_options(&self.program.name, &self.machine, self.setup.g54, &self.setup.wcs, Some(&self.program)).1;
        if key == self.parse_key { return false; }
        let text = self.text.clone();
        self.build_program(&text, false);
        true
    }

    /// Opzioni di lettura del programma aperto: salvate per nome e applicate subito.
    pub fn set_reading(&mut self, reading: Reading) {
        self.reading = reading;
        let name = self.program.name.clone();
        self.store.set_keyed("programReading", &name, (reading != Reading::default()).then_some(reading), 200);
        if !self.reparse_if_needed() { self.version += 1; }
    }

    /// Spostamenti delle origini per il posizionamento: setup, poi le origini scritte dal programma (G10, #5221…).
    pub fn offsets(&self) -> BTreeMap<String, Vec3> {
        let mut off = wcs_offsets(&self.setup.wcs);
        let g = self.setup.g54;
        for (l, m) in &self.program.defined_origins { off.insert(l.clone(), [m[0] - g[0], m[1] - g[1], m[2] - g[2]]); }
        off
    }

    /// Linguaggio letto, per la barra di stato: nome breve e motivo.
    pub fn language_line(&self) -> (String, String) {
        let l = &self.program.language.detected;
        let from_machine = self.reading.dialect == Dialect::Auto && self.rules_for(&self.machine).is_some_and(|r| r.dialect != Dialect::Auto);
        (tr(&language_label(l.language, l.flavor)).into(), if from_machine { tr("controllo.tmc della macchina") } else { tr(&l.reason) }.into())
    }

    fn init_setup(&mut self, program: &Program) {
        let saved = self.saved_setup(&program.name);
        let preset = self.sample().and_then(|s| s.setup.as_ref());
        let machine = self.machine_for(&program.name);
        let mut setup = default_setup(program, &machine);
        let (auto, saved_none) = (saved.as_ref().and_then(|s| s.g54_auto), saved.is_none());
        if let Some(p) = preset {
            // La G54 dell'esempio vale sulla sua macchina: su un'altra il pezzo finirebbe a mezz'aria o dentro la tavola.
            if let Some(g) = p.g54.filter(|_| p.machine_id == machine.id) { setup.g54 = g; }
            if let Some(w) = &p.wcs { setup.wcs.extend(w.clone()); }
            if let Some(mode) = p.stock.as_ref().and_then(|s| serde_json::from_value(json!(s.mode)).ok()) { setup.stock_mode = mode; }
            setup.tailstock = p.tailstock;
        }
        if let Some(s) = saved {
            setup.g54 = s.g54.unwrap_or(setup.g54);
            setup.stock_mode = s.stock_mode.unwrap_or(setup.stock_mode);
            setup.stock_box = s.stock_box;
            setup.tailstock = s.tailstock.unwrap_or(setup.tailstock);
            setup.jaw_diameter = s.jaw_diameter.filter(|d| *d > 0.0);
            setup.jaw_kind = s.jaw_kind;
            for (k, v) in s.checks.unwrap_or_default() {
                match k.as_str() { "holder" => setup.checks.holder = v, "fixture" => setup.checks.fixture = v, "travel" => setup.checks.travel = v, "collisions" => setup.checks.collisions = Some(v), _ => {} }
            }
            setup.wcs.extend(s.wcs.unwrap_or_default());
        }
        // Un esempio provato su un'altra macchina: nemmeno i modelli messi per quella.
        let elsewhere = saved_none && self.sample.is_some() && self.store.keyed::<SavedSetup>("setups", &program.name).is_some();
        let kept = self.models_by_program.remove(&program.name).filter(|_| !elsewhere);
        let disk = if elsewhere { None } else if kept.is_none() { self.store.models_read(&program.name) } else { None };
        // File mancante o rimasto quello di prima (vedi `save_models`).
        let lost = !elsewhere && kept.is_none() && self.store.keyed::<i64>("programModels", &program.name).is_some_and(|n| disk.as_ref().map(|m| m.len() as i64) != Some(n));
        setup.models = kept.or(disk).or_else(|| preset.map(preset_models)).unwrap_or_default();
        for l in &program.used_wcs {
            if l != "G54" && l != "G53" { setup.wcs.entry(l.clone()).or_insert([0.0; 3]); }
        }
        self.g54_auto = auto.unwrap_or(setup.g54 == machine.g54);
        self.setup = setup;
        // Su disco c'erano quelli dell'altra macchina: tornerebbero appena si salva il setup su questa.
        if elsewhere { self.save_models(); }
        self.machine = machine;
        self.place_machine();
        if lost {
            self.toast(tr("Modelli importati mancanti o non aggiornati: vanno controllati"), ToastKind::Warning);
            // Con l'elenco vuoto non c'è un modello da cambiare o togliere per far smettere l'avviso: si dice una volta sola.
            if self.setup.models.is_empty() { self.store.set_keyed("programModels", &program.name, None::<i64>, 200); }
        }
    }

    /// G54 con il pezzo appoggiato sulla tavola: fondo di grezzo e staffaggi sul piano (o lo zero, se sta più in basso), grezzo centrato in XY sull'origine
    /// del corpo pezzo della cartella (il centro del piano). `None` per le macchine senza cartella.
    pub fn table_g54(&self) -> Option<Vec3> {
        // Barra nell'autocentrante, lungo l'asse `k`: la G54 della macchina è sulla faccia delle griffe, la barra vi entra al
        // più 20 mm e le griffe restano 25 mm prima dell'ultima lavorazione (lo spazio per torretta e portautensile).
        let in_chuck = |k: usize| {
            let (cut, end) = (self.program.stats.cut_bounds.min[k], self.stock.min[k]);
            let low = if cut.is_finite() { cut } else { end + 45.0 };
            let mut g = self.machine.g54;
            g[k] -= (low - 25.0).min(end + 20.0).max(end + 2.0);
            g
        };
        if is_lathe(&self.machine) { return Some(in_chuck(2)); }
        self.machine.package.as_ref()?;
        // Divisore: lo zero del programma sta sull'asse A, altrimenti il pezzo gli girerebbe attorno.
        if self.on_divider() { return Some(in_chuck(0)); }
        let fixtures: Vec<_> = self.setup.models.iter().filter(|m| m.role == ModelRole::Fixture).map(|m| (&m.mesh, &m.transform)).collect();
        let bottom = if fixtures.is_empty() { self.stock.min[2] } else { self.stock.min[2].min(union_bounds(fixtures).min[2]) };
        // Grezzo sopra lo zero (zero sul piano, pezzo su un rialzo): lo zero resta sul piano.
        let bottom = bottom.min(0.0);
        // Con un divisore sulla tavola l'origine della macchina è sulle griffe: il pezzo va sul piano libero accanto.
        let table = self.package.as_ref().and_then(|p| p.plane).map_or(self.machine.g54, |d| [0, 1, 2].map(|i| self.machine.g54[i] + d[i]));
        Some(on_table(table, &self.stock, bottom))
    }

    /// Il programma lavora sul divisore: usa A su una macchina che ha solo A, sulla tavola.
    pub fn on_divider(&self) -> bool {
        let table_a = tm_nc::machine_chain::machine_chain(&self.machine).table.iter().any(|j| j.axis.name == "A");
        table_a && self.machine.axes.iter().filter(|a| a.is_rotary()).count() == 1 && self.program.rotary_axes.iter().any(|a| a == "A")
    }

    /// Carica la cartella della macchina (una volta) e ne prende i centri dei rotativi per la G54 del setup.
    fn place_machine(&mut self) {
        let Some(name) = self.machine.package.clone() else { self.package = None; return };
        if self.package.as_ref().is_none_or(|p| p.machine.package.as_deref() != Some(&name)) {
            self.package = match tm_nc::package::read_package(&crate::store::machine_dir(&name), &name) {
                Ok(p) => Some(Arc::new(p)),
                Err(e) => { self.toast(trf!("Cartella della macchina non letta: {}", e), ToastKind::Warning); None }
            };
        }
        if let Some(p) = &self.package { self.machine = p.place(&self.machine, self.setup.g54); }
    }
    /// Regole di lettura del controllo, se `machine` è quella della cartella caricata.
    fn rules_for(&self, machine: &Machine) -> Option<ControlRules> {
        self.package.as_ref().filter(|p| machine.package.is_some() && p.machine.package == machine.package).map(|p| p.rules)
    }
    /// Quota del naso del mandrino al cambio utensile di una fresatrice: quella del magazzino, altrimenti fine corsa Z.
    fn change_z(&self, machine: &Machine) -> Option<f64> {
        let magazine = self.package.as_ref().filter(|p| machine.package.is_some() && p.machine.package == machine.package).and_then(|p| p.magazine.as_ref());
        let z = magazine.and_then(|m| m.change.iter().find(|c| c.0 == 2)).map(|c| c.1);
        axis(machine, "Z").filter(|_| !is_lathe(machine)).map(|a| z.unwrap_or(a.max))
    }

    /// Utensili assegnati ai numeri T del programma: quelli scelti, e per gli altri quelli dell'esempio.
    fn assigned_tools(&self, name: &str) -> BTreeMap<String, Value> {
        let sample = self.sample().and_then(|s| s.setup.as_ref()).map_or(&[][..], |p| p.tools);
        let mut tools: BTreeMap<String, Value> = sample.iter().filter_map(|(num, id)| {
            let tool = tm_nc::tools::BASE_TOOLS.iter().find(|t| t.id == *id)?;
            Some((num.to_string(), serde_json::to_value(tool).ok()?))
        }).collect();
        tools.extend(self.store.keyed::<BTreeMap<String, Value>>("programTools", name).unwrap_or_default());
        tools
    }
    /// Precisione della simulazione: quella scelta, ma non più fine di quella dell'esempio.
    pub fn sim_precision(&self) -> f64 { self.precision.max(self.sample().and_then(|s| s.setup.as_ref()).map_or(0.0, |p| p.precision)) }

    /// Utensili: definizione dalla libreria (assegnata al T) oppure dedotta dal commento del programma.
    fn resolve_tools(&mut self) {
        let assigned = self.assigned_tools(&self.program.name);
        let (lathe, ram) = (is_lathe(&self.machine), crate::scene::ram_tools(self));
        let bar = lathe.then(|| self.setup.stock_box.filter(|_| self.setup.stock_mode == StockMode::Box).unwrap_or_else(|| lathe_stock(&self.program)));
        let moves = &self.program.moves;
        self.defs = self.program.tools.iter_mut().enumerate().map(|(k, t)| {
            t.source = Some("comment".into());
            // Le misure tornano quelle del commento: qui sotto le cambia l'utensile assegnato, che può essere stato tolto.
            t.hint = ToolHint { name: std::mem::take(&mut t.hint.name), ..describe_tool(t.hint.num, &t.hint.comment) };
            let mut def = None;
            if let Some(Ok(d)) = assigned.get(&js::fmt(t.hint.num)).map(validate_tool) { def = Some(d); t.source = Some("library".into()); }
            let def = def.or_else(|| bar.map(|b| tm_nc::lathe_tools::lathe_tool_for(&t.hint, moves.iter().filter(|m| m.tool as usize == k), &b, ram)))
                .unwrap_or_else(|| tool_from_comment(&t.hint).expect("utensile dal commento"));
            t.hint.dia = def.diameter;
            t.hint.kind = SIM_TYPE.iter().find(|(k, _)| *k == def.kind).map_or(SimToolType::Flat, |(_, v)| *v);
            t.hint.cr = def.corner_radius;
            t.hint.angle = def.tip_angle.unwrap_or(0.0);
            t.turning = lathe && def.insert.is_some();
            t.label = Some(def.name.clone());
            def
        }).collect();
        measure_program(&mut self.program);
    }

    fn compute_stock(&mut self) -> Bounds {
        // shortcut: sul tornio niente grezzo da modello, solo la barra.
        if is_lathe(&self.machine) {
            return if self.setup.stock_mode == StockMode::Box { *self.setup.stock_box.get_or_insert_with(|| lathe_stock(&self.program)) } else { lathe_stock(&self.program) };
        }
        let stock: Vec<_> = self.setup.models.iter().filter(|m| m.role == ModelRole::Stock).map(|m| (&m.mesh, &m.transform)).collect();
        match self.setup.stock_mode {
            StockMode::Model if !stock.is_empty() => union_bounds(stock),
            StockMode::Box => *self.setup.stock_box.get_or_insert_with(|| auto_stock(&self.program)),
            _ => auto_stock(&self.program),
        }
    }

    /// Collisioni della macchina della cartella: utensili, staffaggi e grezzo; i campioni lungo ogni movimento, che in un
    /// programma lungo pesano, li calcola la chiusura nel thread del controllo.
    fn machine_check_job(&self, program: &Arc<Program>) -> Option<impl FnOnce() -> crate::machine_check::Job + Send + use<>> {
        use crate::machine_check::{Fixture, Job, Mounted, SEAT, STEP_DEG, STEP_MM, Sample, Step, Turning, reach};
        use tm_nc::collide::{Bvh, box_tris};
        let package = self.package.clone().filter(|_| self.setup.checks.collisions())?;
        let dir = crate::store::machine_dir(package.machine.package.as_ref()?);
        let lathe = is_lathe(&self.machine);
        let arms = self.rotary_arms();
        let pal = crate::theme::light();
        // Tornio: l'utensile è disegnato negli assi del pezzo (X radiale, Z del mandrino), il controllo lo posa sul naso.
        let to_nose = lathe.then(|| {
            let q = package.joints(&[0.0; 6]);
            let only_r = |x: tm_nc::package::Xf| tm_nc::package::Xf { t: [0.0; 3], ..x };
            only_r(package.urdf.pose(&package.nose, &q)).inverse().mul(&only_r(package.work_frame(&q, self.setup.g54)))
        });
        let tools = self.defs.iter().enumerate().map(|(k, d)| {
            // Quelli che girano con la loro sagoma piena, non con gole e tacche ferme; sul tornio anche il blocco che li porta.
            let (meshes, block) = crate::scene::collision_meshes(self, k, &pal);
            // Utensile motorizzato radiale (vedi `Modal::radial`): l'asse +Z del disegno va su +X, lontano dall'asse del pezzo.
            // shortcut: radiale se lo è almeno un suo movimento; un utensile usato nei due modi andrebbe girato per movimento.
            let radial = self.program.moves.iter().any(|m| m.tool as usize == k && m.modal.radial());
            let placed = |p: Vec3| {
                let p = if radial { [p[2], p[1], -p[0]] } else { p };
                to_nose.as_ref().map_or(p, |r| r.apply(p))
            };
            let away = self.away[k].1;
            // Quanto la punta esce dal posto del disegno, lungo l'asse (vedi `Mounted::away`); il blocco è al suo posto.
            let out = away.map_or(0.0, |a| a[0] + a[2]);
            // Le parti da `from` a `to`.
            let solid = |from: usize, to: usize| Bvh::new(meshes.iter().enumerate().take(to).skip(from).flat_map(|(n, m)| {
                let out = if n >= block { 0.0 } else { out };
                m.triangles.iter().map(move |t| t.map(|i| { let p = m.positions[i as usize]; placed([p.x, p.y, p.z - out]) }))
            }).collect());
            // Senza sapere dov'è l'attacco non si sa nemmeno dov'è il blocco: contro il pezzo solo l'utensile.
            Mounted { mesh: solid(0, usize::MAX), gauge: tool_gauge(&self.machine, Some(d)), body: if lathe && !self.face_groove(k) { solid(1, if away.is_some() { usize::MAX } else { block }) } else { Bvh::default() }, away }
        }).collect();
        let held: Vec<Model> = if self.setup.checks.fixture { self.fixtures().cloned().collect() } else { vec![] };
        let name = if self.setup.models.iter().any(|m| m.role == ModelRole::Fixture && !self.idle(m)) { "griffe e staffaggi" } else { "griffe" };
        // Sul tornio il pezzo è quello lavorato fin lì, con le passate del motore: la barra intera darebbe falsi urti.
        let turning = (lathe && (0..3).all(|k| self.stock.max[k] - self.stock.min[k] > 0.01)).then(|| Turning {
            program: program.clone(), defs: self.defs.iter().cloned().map(Some).collect(), bar: [self.stock.max[0], self.stock.min[2], self.stock.max[2]],
            options: tm_nc::engine_cuts::CutPlanOptions { tilt: !self.kin.axes.is_empty(), axes: self.kin.axes.clone(), kinematics: self.kin.joint.then(|| self.kin.cfg.clone()), lathe, ..Default::default() },
        });
        let models: Vec<Model> = self.setup.models.iter().filter(|m| m.role == ModelRole::Stock && self.setup.stock_mode == StockMode::Model).cloned().collect();
        let boxed = |d: f64| {
            let (lo, hi) = (self.stock.min, self.stock.max);
            let d = [0, 1, 2].map(|k| d.min((hi[k] - lo[k]) / 4.0));
            Bvh::new(box_tris([0, 1, 2].map(|k| lo[k] + d[k]), [0, 1, 2].map(|k| hi[k] - d[k])))
        };
        let stock = (!lathe && models.is_empty()).then(|| boxed(0.0));
        let stock_core = (!lathe && models.is_empty()).then(|| boxed(SEAT));
        let stations = self.program.tools.iter().map(|t| t.hint.num).collect();
        let (g54, divider, kin, p) = (self.setup.g54, self.on_divider(), self.kin.clone(), program.clone());
        Some(move || {
            // Nel thread del controllo: un modello STEP può avere centinaia di migliaia di triangoli.
            let fixtures = if lathe {
                // Tornio: griffe e staffaggi girano con il pezzo, conta il solido che spazzano; con l'asse C sono fermi dove
                // li porta il pezzo.
                let rings = crate::jaws::rings(crate::jaws::model_tris(&held));
                let still = p.moves.iter().any(|m| m.modal.live).then(|| Bvh::new(crate::jaws::model_tris(&held).collect()));
                if rings.is_empty() { vec![] } else { vec![Fixture { name: name.into(), mesh: Bvh::new(crate::jaws::ring_tris(&rings, 96)), still }] }
            } else {
                held.iter().map(|m| {
                    let map = tm_nc::models::point_mapper(m.transform);
                    Fixture { name: format!("staffaggio «{}»", m.name), mesh: Bvh::from_mesh(&m.mesh, &|p| map(p)), still: None }
                }).collect()
            };
            let stock = stock.or_else(|| (!lathe).then(|| Bvh::new(crate::jaws::model_tris(&models).collect())));
            let axes_at = |time| axes_in(&p, &kin, g54, |tool| kin.cfg.gauge[tool], time);
            let mut samples = Vec::new();
            let steps = p.moves.iter().enumerate().map(|(k, m)| Step {
                line: m.line, tool: m.tool as usize, op: operation_at(&p, k), t0: m.t0, t1: m.t1, still: lathe && m.modal.live,
            }).collect();
            for (k, m) in p.moves.iter().enumerate() {
                let (Some(a0), Some(a1)) = (axes_at(m.t0), axes_at(m.t1)) else { continue };
                let rot = (3..6).map(|i| (a1[i] - a0[i]).abs()).fold(0.0, f64::max);
                let n = (reach(&a0, &a1, &arms) / STEP_MM).max(rot / STEP_DEG).ceil().clamp(1.0, 400.0) as usize;
                // L'inizio è la fine del movimento di prima, tranne con un utensile nuovo.
                for i in usize::from(k > 0 && p.moves[k - 1].tool == m.tool)..=n {
                    let time = m.t0 + (m.t1 - m.t0) * i as f64 / n as f64;
                    if let Some(axes) = axes_at(time) { samples.push(Sample { time, index: k, axes }); }
                }
            }
            Job { package, dir, g54, samples, steps, tools, fixtures, stock, turning, stock_core, divider, lathe, arms, stations }
        })
    }

    /// Gola frontale, dal nome o perché dalla faccia avanza solo lungo Z. shortcut: è disegnata come una lama radiale, quindi il
    /// suo stelo contro il pezzo non si prova; si potrà con una lama lungo Z.
    fn face_groove(&self, k: usize) -> bool {
        let t = &self.defs[k];
        if t.kind != "grooving" || tm_nc::lathe_tools::is_bar(t) { return false; }
        let name = t.name.to_uppercase();
        let mut cuts = self.program.moves.iter().filter(|m| m.tool as usize == k && matches!(m.kind, FEED | ARC)).peekable();
        name.contains("FRONTAL") || name.split_whitespace().any(|w| w == "FACE")
            || cuts.peek().is_some_and(|m| m.z0 >= self.stock.max[2]) && cuts.all(|m| m.kind == FEED && m.x0 == m.x1)
    }

    /// Per A B C: la distanza dall'asse del punto più lontano che gira, grezzo e staffaggi o, con l'asse sulla testa, la
    /// punta dell'utensile più lungo.
    /// shortcut: i corpi della macchina che girano non contano: un pallet più largo del pezzo può avere campioni più radi di
    /// `STEP_MM`; aggiungerne gli ingombri se un contatto radente arriva tardi.
    fn rotary_arms(&self) -> [f64; 3] {
        let boxes: Vec<Bounds> = std::iter::once(self.stock).chain(self.fixtures().map(|m| model_bounds(&m.mesh, &m.transform, true))).collect();
        let long = self.kin.cfg.gauge.iter().copied().fold(0.0, f64::max);
        ["A", "B", "C"].map(|name| {
            let Some(AxisKind::Rotary { center, on, .. }) = axis(&self.machine, name).map(|a| &a.kind) else { return 0.0 };
            if on == "head" { return center.iter().map(|c| c * c).sum::<f64>().sqrt() + long; }
            let far = |k: usize| boxes.iter().flat_map(|b| [b.min[k], b.max[k]]).map(|v| (v - center[k]).abs()).fold(0.0, f64::max);
            (0..3).filter(|k| "XYZ".find(match name { "A" => 'X', "B" => 'Y', _ => 'Z' }) != Some(*k)).map(|k| far(k) * far(k)).sum::<f64>().sqrt()
        })
    }

    /// La lettura del programma si è fermata per troppi movimenti.
    pub fn cut_short(&self) -> bool { self.program.warnings.iter().any(|w| says(w, tm_nc::gcode::TOO_LONG)) }

    /// Grezzo, simulazione, verifiche delle corse e cinematica dopo ogni cambiamento.
    pub fn rebuild_sim(&mut self) {
        // Con una lettura in corso `text` è già quello nuovo: il programma di prima non va più preparato.
        if self.is_reading() { return self.finish_reading(); }
        // Il motore precedente si ferma subito (i suoi thread vedono l'annullamento).
        self.sim = None;
        lap("motore di prima fermato");
        self.stock = self.compute_stock();
        self.room = [0, 1].map(|k| self.room_below(k));
        let stock = self.stock;
        for m in &mut self.setup.models {
            // La forma segue il grezzo, che è già nel suo posto: uno spostamento del modello conterebbe due volte.
            if let Some(shape) = m.shape { (m.mesh, m.transform) = (shape.mesh(&stock), Default::default()); }
        }
        if self.g54_auto && self.g54_rounds < 4 && let Some(g) = self.table_g54().filter(|g| *g != self.setup.g54) {
            // Un grezzo automatico ricavato da sole quote macchina (G53) si sposta con la G54: nessuna la ferma, resta quella
            // della macchina.
            self.setup.g54 = if self.g54_rounds < 3 { g } else { self.machine.g54 };
            self.place_machine();
            lap("grezzo e origine");
            // Le quote con G53/G28 dipendono dalla G54: si rilegge (e si torna qui con la stessa G54).
            self.g54_rounds += 1;
            let again = self.reparse_if_needed();
            self.g54_rounds -= 1;
            if again { return; }
        }
        // Le quote macchina di un tornio dipendono da quanto sporgono gli utensili, dedotto dal programma appena letto. Quei
        // movimenti non contano nelle misure: la seconda lettura basta, il limite è per prudenza.
        self.away = (0..self.defs.len()).map(|k| (self.program.tools[k].hint.num, if is_lathe(&self.machine) { crate::scene::away(self, k) } else { Some([0.0; 3]) })).collect();
        if is_lathe(&self.machine) && self.g54_rounds < 4 {
            self.g54_rounds += 1;
            let again = self.reparse_if_needed();
            self.g54_rounds -= 1;
            if again { return; }
        }
        // Le quote macchina scritte nel programma le ha già messe il lettore; la salita di M6 si riallinea qui.
        if !self.program.machine_moves && let Some(z) = self.change_z(&self.machine) {
            let tip: Vec<f64> = self.defs.iter().map(|d| z - self.setup.g54[2] - tool_gauge(&self.machine, Some(d))).collect();
            if !move_changes(&mut self.program, &tip) {
                self.program.machine_moves = true;
                if self.reparse_if_needed() { return; }
            }
            self.time = self.time.min(self.program.stats.total_time);
        }
        lap("salita del cambio utensile");
        (self.jaws, self.hidden_jaws) = self.make_jaws();
        let axes: Vec<String> = self.program.rotary_axes.iter().filter(|n| axis(&self.machine, n).is_some_and(|a| a.is_rotary())).cloned().collect();
        let cfg = KinematicConfig { model: kinematic_model(Some(&self.machine), Some(&axes)), mode: self.rotary_mode(), gauge: self.defs.iter().map(|d| tool_gauge(&self.machine, Some(d))).collect() };
        let joint = has_joint_motion(&cfg, &self.program.moves);
        self.kin = Kinematics { axes, cfg, joint };
        let defs: Vec<Option<Tool>> = self.defs.iter().cloned().map(Some).collect();
        lap("griffe e cinematica");
        // Milioni di movimenti di un ciclo che non finisce: grezzo e controlli riempirebbero la memoria per nulla.
        if self.cut_short() {
            (self.issues, self.machine_check, self.engine_note) = (vec![], None, tr("Troppi movimenti: grezzo e controlli non avviati").into());
            self.place_tailstock();
            self.version += 1;
            return;
        }
        let away: Vec<Vec3> = (0..self.defs.len()).map(|k| self.away(k)).collect();
        self.issues = if self.setup.checks.travel { travel_issues(&self.program, self.setup.g54, Some(&self.machine), &defs, &away, self.rotary_mode()) } else { vec![] };
        self.place_tailstock();
        lap("corse");
        let program = Arc::new(self.program.clone());
        lap("copia del programma");
        self.machine_check = self.machine_check_job(&program).map(Check::start);
        lap("solidi per gli urti");
        self.start_sim(&defs, program);
        self.version += 1;
    }

    /// Avvia il motore del grezzo (`occtSimulation` con il kernel mesh): il grezzo è il riquadro o, se chiusi, i modelli.
    fn start_sim(&mut self, defs: &[Option<Tool>], program: Arc<Program>) {
        use manifold_rust::{linalg::Vec3 as V, manifold::Manifold};
        let b = self.stock;
        // Grezzo degenere (spessore nullo): non c'è nulla da asportare né da mostrare.
        if (0..3).any(|i| !(b.max[i] - b.min[i] > 0.01)) || self.program.moves.is_empty() {
            self.engine_note = if self.program.moves.is_empty() { String::new() } else { tr("Grezzo non valido").into() };
            return;
        }
        let lathe = is_lathe(&self.machine);
        let block = || Manifold::cube(V::new(b.max[0] - b.min[0], b.max[1] - b.min[1], b.max[2] - b.min[2]), false).translate(V::new(b.min[0], b.min[1], b.min[2]));
        let stock_models: Vec<_> = self.setup.models.iter().filter(|m| m.role == ModelRole::Stock).map(|m| (&m.mesh, &m.transform)).collect();
        let from_models = (!lathe && self.setup.stock_mode == StockMode::Model && !stock_models.is_empty()).then(|| {
            let soup = tm_nc::engine_cuts::triangle_soup(stock_models).0;
            if self.stock_solid.as_ref().is_none_or(|s| s.0 != soup) { self.stock_solid = Some((soup.clone(), crate::stock_engine::closed_solid(soup))); }
            self.stock_solid.as_ref().and_then(|s| s.1.clone())
        });
        let rotary = !self.kin.axes.is_empty();
        self.engine_note = match &from_models {
            _ if lathe => tr("Mesh (tornio)").into(),
            _ if rotary => if self.kin.joint { tr("Mesh (assi rotativi, giunti)") } else { tr("Mesh (assi rotativi, TCP)") }.into(),
            Some(Some(_)) => tr("Mesh (grezzo da modello)").into(),
            Some(None) => tr("Mesh (riquadro: il modello del grezzo non è chiuso)").into(),
            None => "Mesh".into(),
        };
        let solid = if lathe { crate::stock_engine::lathe_bar(b.max[0], b.min[2], b.max[2], self.sim_precision()) } else { from_models.flatten().unwrap_or_else(block) };
        let options = tm_nc::engine_cuts::CutPlanOptions {
            tolerance: self.sim_precision() * 0.5, arcs: true, tilt: rotary, axes: self.kin.axes.clone(),
            kinematics: self.kin.joint.then(|| self.kin.cfg.clone()), lathe, ..Default::default()
        };
        lap("solido del grezzo");
        let plan = crate::stock_engine::chord_arcs(tm_nc::engine_cuts::build_cut_plan(&self.program, defs, &options), &self.program, self.sim_precision());
        lap("piano dei tagli");
        let mut ends = vec![];
        let soup = self.setup.checks.fixture.then(|| {
            ends = self.fixtures().scan(0, |n, m| { *n += m.mesh.indices.as_ref().map_or(m.mesh.positions.len() / 3, Vec::len) / 3; Some(*n) }).collect();
            let models = self.fixtures().map(|m| (&m.mesh, &m.transform));
            tm_nc::engine_cuts::triangle_soup(models).0
        });
        let (plan, precision, holder) = (Arc::new(plan), self.sim_precision(), self.setup.checks.holder);
        let (bare, cuts, text, dir) = (solid.clone(), plan.clone(), self.text.clone(), crate::store::data_dir().join("runs"));
        // Nel thread del grezzo: in un programma lungo la chiave pesa più di tutto il resto dell'avvio.
        let prepare = move || {
            lap("");
            // Chiave della cache (`runKey`): piano dei tagli (utensili, cinematica e tempi compresi), testo per le righe delle
            // collisioni, grezzo, staffaggi, tolleranza e verifica del portautensile.
            let mut key = crate::stock_engine::KeyHasher::new();
            let gl = bare.get_mesh_gl(-1);
            let raw = gl.vert_properties.iter().map(|x| x.to_bits()).chain(gl.tri_verts.iter().copied()).chain(soup.iter().flatten().map(|x| x.to_bits()));
            let parts = (&cuts.cuts, &cuts.moves, &cuts.last_move, &cuts.end, &text, precision, holder, soup.is_some(), &ends);
            let cache = serde_json::to_writer(&mut key, &parts).is_ok().then(|| {
                for w in raw { std::io::Write::write_all(&mut key, &w.to_le_bytes()).ok(); }
                crate::stock_engine::RunCache::new(dir, key)
            });
            lap("chiave della cache (tm-grezzo)");
            let fixtures = soup.and_then(|s| Fixtures::new(&s, ends, lathe));
            lap("griglia degli staffaggi (tm-grezzo)");
            SimOptions { holder, fixtures, cache }
        };
        let sim = StockSim::start(program, plan, solid, precision, prepare);
        lap("avvio");
        sim.request(self.time, false, false);
        self.sim = Some(sim);
    }

    /// Collisioni del motore e fuori corsa, in ordine di tempo (`allEvents`).
    pub fn events(&self) -> Vec<Event> { self.event_list().to_vec() }
    /// Come [`Session::events`], senza copia: l'elenco si rifà solo quando cambia qualcosa. Chi lo tiene può richiederlo
    /// ancora: se intanto arriva un urto ne nasce un altro.
    pub fn event_list(&self) -> Rc<Vec<Event>> {
        // La chiave si legge prima delle collisioni: se intanto ne arriva una, si ricalcola la volta dopo.
        let key = self.event_key();
        if self.events.borrow().0 != Some(key) { *self.events.borrow_mut() = (Some(key), Rc::new(self.build_events())); }
        self.events.borrow().1.clone()
    }
    /// Il motore aggiunge e allunga le collisioni sotto lo stesso blocco che fa avanzare `progress`.
    fn event_key(&self) -> EventKey {
        let sim = self.sim.as_ref().map(StockSim::status).map(|s| (s.done, s.progress.to_bits()));
        (self.version, sim, self.machine_check.as_ref().map(Check::revision), tm_nc::i18n::lang())
    }
    fn build_events(&self) -> Vec<Event> {
        let p = &self.program;
        // Un tratto che finisce più in alto, tornato da un sottoprogramma, si dice con la sola riga d'inizio.
        let lines = |a: usize, b: usize| if b <= a { (a + 1).to_string() } else { format!("{}–{}", a + 1, b + 1) };
        // Tornio, utensile non assegnato: l'urto può venire dalla lunghezza dedotta dal percorso, non dal programma.
        let guessed = |k: usize| is_lathe(&self.machine) && p.tools.get(k).is_some_and(|t| t.source.as_deref() == Some("comment"))
            && self.defs.get(k).is_some_and(|d| d.insert.is_none() || d.kind == "grooving" || tm_nc::lathe_tools::is_bar(d) || crate::scene::ram_tools(self));
        // Un rapido nel materiale solo se parte da casa o ci va, con un utensile che sporge lungo il suo asse, e se il punto
        // scritto nel programma all'altro capo è fuori dalla barra: dentro urterebbe con qualunque lunghezza.
        let from_home = |k: usize| p.moves.get(k).is_some_and(|m| {
            let end = if m.home.contains(&true) { [m.x0, m.y0, m.z0] } else if k == 0 || p.moves[k - 1].home.contains(&true) { [m.x1, m.y1, m.z1] } else { return false };
            end[0].hypot(end[1]) > self.stock.max[0] || end[2] > self.stock.max[2]
        });
        let advise = |label: String, on: bool| if on { trf!("{} · lunghezza dedotta, assegna l’utensile vero", label) } else { label };
        // Macchina che non dice dove si fissa l'utensile: con uno lungo la torretta sta più indietro di così.
        let unknown = |k: usize| self.package.is_some() && self.away.get(k).is_some_and(|a| a.1.is_none());
        let mut out: Vec<Event> = self.sim.iter().flat_map(StockSim::collisions).map(|c| {
            use crate::stock_engine::ContactKind::{Fixture, FixtureHolder, Rapid};
            let k = c.tool as usize;
            let own = guessed(k) && c.kind == Rapid && self.away(k) != [0.0; 3] && from_home(c.move_index);
            let tool = usize::try_from(c.tool).ok().and_then(|t| p.tools.get(t)).map_or("?".into(), |t| js::fmt(t.hint.num));
            // Il nome dello staffaggio come nel controllo della macchina; sul tornio il motore non lo sa.
            let name = c.fixture.and_then(|n| self.fixtures().nth(n)).map(|m| (format!("«{}»", m.name), format!(" · «{}»", tr(&m.name))));
            // `bodies` sono nomi tecnici: `scene::hit_scene` li cerca così, non si traducono.
            let other = match &name { Some((n, _)) => format!("staffaggio {n}"), None if matches!(c.kind, Fixture | FixtureHolder) => "staffaggio".into(), None => "grezzo".into() };
            // Niente « · mm» di profondità: anche OcctSimulation.ts registra le collisioni sempre con profondità 0.
            Event { time: c.time, contacts: c.contacts, line: c.line, label: advise(c.kind.label().into(), own), detail: format!("{} · T{tool}{}", trf!("Riga {}", lines(c.line, c.end_line)), name.map_or(String::new(), |n| n.1)), travel: false, bodies: vec!["utensile".into(), other] }
        }).collect();
        let machine = self.machine_check.as_ref().map(Check::so_far).unwrap_or_default();
        let label = |c: &MachineIssue| {
            let Some(tool) = p.moves.get(c.move_index).map(|m| m.tool as usize) else { return readable(c) };
            let turret = tm_nc::setup::is_over(&c.message, "Z", false) || c.bodies.first().is_some_and(|b| b != "utensile");
            if turret && unknown(tool) { return trf!("{} · distanza della torretta non nota, aggiorna la macchina", readable(c)); }
            advise(readable(c), c.bodies.get(1).is_some_and(|b| b == "pezzo") && guessed(tool))
        };
        out.extend(self.issues.iter().chain(&machine).map(|c| Event {
            time: c.time, contacts: c.contacts.clone(), line: c.line, label: label(c), detail: trf!("Riga {}", lines(c.line, p.moves.get(c.end_move).filter(|_| c.end_move != c.move_index).map_or(c.line, |m| m.line))),
            travel: c.kind == "travel",
            // Montato male, per tutto il programma: si nomina solo chi va spostato, o la tavola resterebbe rossa fino alla fine.
            bodies: if c.contacts.iter().any(|x| x.1 == f64::INFINITY) { c.bodies.iter().find(|b| *b != "grezzo").into_iter().cloned().collect() } else { c.bodies.clone() },
        }));
        out.sort_by(|a, b| a.time.total_cmp(&b.time));
        out
    }

    /// Tempo e riga del problema dopo o prima dell'istante corrente.
    pub fn next_event(&self, forward: bool) -> Option<(f64, usize)> {
        let list = self.event_list();
        // `goto_event` si ferma 1e-4 s dopo l'inizio.
        let e = if forward { list.iter().find(|e| self.ahead(e.time)) } else { list.iter().rev().find(|e| e.time < self.time - 2e-4) };
        e.map(|e| (e.time, e.line))
    }

    /// Che cosa vale l'elenco degli eventi adesso: controllo della macchina e motore del grezzo insieme.
    pub fn verdict(&self) -> Verdict {
        let (p, c, lathe) = (&self.program, self.setup.checks, is_lathe(&self.machine));
        let (sim, check) = (self.sim.as_ref().map(StockSim::status), self.machine_check.as_ref());
        let fixtures = self.fixtures().next().is_some();
        let machine = c.collisions() && self.machine.package.is_some();
        let mut out = Verdict { outcome: Outcome::Done, checked: vec![], unchecked: vec![], off: vec![] };
        if p.moves.is_empty() && !self.is_reading() { out.outcome = Outcome::Empty; return out; }
        if self.cut_short() && !self.is_reading() {
            out.unchecked = vec![tr("rapidi nel pezzo"), tr("corse e mandrino"), tr("collisioni della macchina")];
            let line = p.warnings.iter().find(|w| says(w, tm_nc::gcode::TOO_LONG)).map_or(0, |w| w.line + 1);
            out.outcome = Outcome::Incomplete(trf!("troppi movimenti, la lettura si è fermata alla riga {} (un ciclo che non finisce?). Grezzo e controlli non avviati", line));
            return out;
        }
        out.off = [(lathe || c.holder, tr("gambo e portautensile")), (!fixtures || c.fixture, if lathe { tr("griffe e staffaggi") } else { tr("staffaggio") }),
            (c.travel, tr("corse e mandrino")), (self.machine.package.is_none() || c.collisions(), tr("collisioni della macchina"))].into_iter().filter(|x| !x.0).map(|x| x.1).collect();
        let mut item = |on: bool, name: &'static str| if on { out.checked.push(name) } else { out.unchecked.push(name) };
        if sim.is_some() { item(true, tr("rapidi nel pezzo")); }
        if !lathe { item(c.holder, tr("gambo e portautensile")); }
        if fixtures { item(c.fixture, if lathe { tr("griffe e staffaggi") } else { tr("staffaggio") }); }
        item(c.travel, tr("corse e mandrino"));
        if self.machine.package.is_some() { item(check.is_some(), tr("collisioni della macchina")); }
        else if c.travel || c.collisions() { item(false, tr("collisioni della macchina (questa macchina non ha un modello 3D)")); }
        if !lathe && fixtures && c.fixture && check.is_none() && !self.kin.axes.is_empty() { item(false, tr("staffaggio con l’utensile inclinato")); }
        if lathe { item(check.is_some(), tr("stelo, portautensile e torretta contro il pezzo")); }
        if lathe && check.is_some() && self.away.iter().any(|a| a.1.is_none()) {
            item(false, tr("torretta o slittone contro il pezzo con punte e bareni (la macchina non dichiara l’attacco sul davanti della torretta)"));
        }
        if lathe && check.is_some() && (0..self.defs.len()).any(|k| self.face_groove(k)) { item(false, tr("stelo delle gole frontali contro il pezzo")); }
        if p.operations.len() > 1 { item(false, tr("cambio utensile")); }
        if lathe && p.tools.len() > 1 { item(false, tr("utensili fermi sulle altre stazioni")); }
        if lathe && p.tools.iter().any(|t| t.source.as_deref() == Some("comment")) { item(false, tr("misure vere degli utensili non assegnati (dedotte dal commento e dal percorso)")); }
        if p.moves.iter().any(|m| m.kind == 0) { item(false, tr("percorso curvo dei rapidi (provati in linea retta)")); }

        let parts = [sim.as_ref().map(|s| if s.done { 1.0 } else { s.progress.min(0.99) }), check.map(|k| (k.checked_time() / p.stats.total_time.max(1e-9)).min(if k.issues().is_some() { 1.0 } else { 0.99 }))];
        let progress = parts.into_iter().flatten().fold(1.0, f64::min);
        let mut why: Vec<String> = Vec::new();
        match &sim {
            None => why.push(tr("grezzo non valido").into()),
            Some(s) => {
                why.extend(s.error.clone());
                match s.skipped { 0 => {} 1 => why.push(tr("1 passata non calcolata").into()), n => why.push(trf!("{} passate non calcolate", n)) }
            }
        }
        why.extend(check.and_then(Check::error));
        let mut skipped = p.warnings.iter().filter(|w| w.skipped);
        if let Some(w) = skipped.next() {
            why.push(match skipped.count() {
                0 => trf!("una parte del programma non è simulata (riga {}: {})", w.line + 1, w.message),
                n => trf!("una parte del programma non è simulata (riga {}: {}, e altri avvisi: {})", w.line + 1, w.message, n),
            });
        }
        // In automatico il pezzo lo mette l'app; una G54 scritta a mano dovrebbe essere quella del G50.
        if !self.g54_auto && let Some(w) = p.warnings.iter().find(|w| says(w, tm_nc::gcode::G50_KEEPS_G54)) {
            why.push(trf!("il G50 della riga {} mette lo zero pezzo in un posto diverso dalla G54 del setup", w.line + 1));
        }
        if machine && self.package.is_none() { why.push(tr("cartella della macchina non letta").into()); }
        // Accese per davvero: sul tornio il portautensile contro il pezzo segue l'interruttore delle collisioni, e senza
        // staffaggi non c'è nulla.
        out.outcome = if self.is_reading() { Outcome::Running(0) }
            else if !(c.holder && !lathe || c.fixture && fixtures || c.travel || machine) { Outcome::Off }
            else if progress < 1.0 { Outcome::Running((progress * 100.0) as u32) }
            else if why.is_empty() { Outcome::Done } else { Outcome::Incomplete(why.join("; ")) };
        out
    }

    // ================= Tempo e riproduzione =================

    pub fn set_time(&mut self, t: f64) { self.time = t.clamp(0.0, self.program.stats.total_time); }

    /// Lettura, grezzo all'istante mostrato o controllo della macchina ancora in corso (catture e misure li aspettano).
    pub fn busy(&self) -> bool {
        self.is_reading() || self.sim.as_ref().is_some_and(|s| !s.settled()) || self.machine_check.as_ref().is_some_and(|c| c.issues().is_none())
    }

    /// Lettura, grezzo o controllo della macchina non ancora finiti: l'elenco dei problemi può crescere, anche a verifiche
    /// facoltative spente.
    pub fn checking(&self) -> bool {
        self.is_reading() || self.sim.as_ref().is_some_and(|s| !s.status().done) || self.machine_check.as_ref().is_some_and(|c| c.issues().is_none())
    }

    /// I modelli del confronto. Uno nascosto non conta: con più modelli finiti (uno per fase) si sceglie così quale.
    pub fn finished(&self) -> impl Iterator<Item = &Model> { self.setup.models.iter().filter(|m| m.role == ModelRole::Part && m.visible) }

    /// Tiene il confronto della superficie esatta mostrata; `on`: la vista lo chiede ed è ferma. Una superficie o modelli
    /// nuovi annullano quello vecchio.
    pub fn poll_compare(&mut self, on: bool) {
        // Le mesh si guardano e si copiano solo quando cambia qualcosa.
        if on && self.finished.0 != self.version {
            let (models, lathe): (Vec<&Model>, _) = (self.finished().collect(), is_lathe(&self.machine));
            // Sul tornio il grezzo è sempre la barra (`start_sim`).
            let stock: Vec<&Model> = self.setup.models.iter().filter(|m| m.role == ModelRole::Stock && self.setup.stock_mode == StockMode::Model && !lathe).collect();
            let same = self.finished.1.as_ref().filter(|f| f.same(&models, &stock, lathe)).cloned();
            self.finished = (self.version, same.or_else(|| (!models.is_empty()).then(|| Arc::new(Finished::new(&models, &stock, lathe)))));
        }
        let want = self.sim.as_ref().filter(|_| on).and_then(|sim| Some((sim, sim.shown().1.filter(|m| m.checkpoint.is_none())?, self.finished.1.clone()?)));
        let Some((sim, surface, parts)) = want else { self.compare = None; return };
        if self.compare.as_ref().is_some_and(|c| Arc::ptr_eq(&c.surface, &surface) && Arc::ptr_eq(&c.parts, &parts)) { return; }
        // La superficie di un altro istante sta per cambiare: si aspetta quella giusta.
        self.compare = (sim.shown_time() == self.time).then(|| Compare::start(surface, parts, sim.precision));
    }

    pub fn play(&mut self, on: bool) {
        if on && self.time >= self.program.stats.total_time - 1e-6 { self.time = 0.0; }
        self.playing = on;
    }

    /// Il motore si è fermato per un errore: lo si dice una volta, nella barra di stato e con un avviso.
    /// shortcut: niente mappa di altezze di riserva come `fallbackToHeightmap` (in-process l'errore è solo un panic di
    /// Manifold, mai visto; la vista continua dai checkpoint); portarla se capitano grezzi che il motore non regge.
    pub fn poll_engine(&mut self) {
        let Some(error) = self.sim.as_ref().and_then(|s| s.status().error) else { return };
        let mark = format!(" · {}", tr("interrotta"));
        if self.engine_note.ends_with(&mark) { return; }
        self.engine_note += &mark;
        self.toast(trf!("Simulazione mesh interrotta: {}.", error), ToastKind::Warning);
    }

    /// `t` è ancora da raggiungere? Da fermi a zero anche ciò che comincia subito. Senza tolleranza: un fotogramma che cade
    /// appena prima di un evento lo salterebbe.
    fn ahead(&self, t: f64) -> bool { t > self.time || self.time == 0.0 && t <= 1e-6 }

    /// Il prossimo cambio utensile: l'inizio dell'operazione, con l'utensile nuovo già montato, e il suo numero T. La prima
    /// operazione non è un cambio, e nemmeno un utensile rimontato in fondo, dopo l'ultimo movimento; di più cambi nello stesso
    /// istante conta l'ultimo utensile.
    fn next_change(&self) -> Option<(f64, String)> {
        let p = &self.program;
        let o = p.operations.iter().skip(1).rev().filter(|o| o.t0 > self.time && o.start_move < p.moves.len()).min_by(|a, b| a.t0.total_cmp(&b.t0))?;
        Some((o.t0, js::fmt(p.tools[o.tool].hint.num)))
    }

    /// Un fotogramma di riproduzione: avanza di `dt` secondi alla velocità data, si ferma dove è richiesto.
    pub fn tick(&mut self, dt: f64, speed: f64, stop: StopOn) {
        if !self.playing || self.is_reading() { return; }
        let total = self.program.stats.total_time;
        let mut t = self.time + dt.min(0.1) * speed;
        // Fin dove grezzo e, se ci si ferma sugli urti, collisioni della macchina sono già noti (i fuori corsa lo sono sempre).
        let built = self.sim.as_ref().map_or(total, |s| s.built_time(total));
        let checked = self.machine_check.as_ref().filter(|_| stop.collision).map_or(total, Check::checked_time);
        let ready = built.min(checked);
        // Raggiunto il calcolo si ferma finché non è avanti di qualche secondo (o finito): poi riparte fluida invece
        // di inseguirlo a scatti.
        if t > ready { self.waiting = true; }
        if self.waiting && (ready >= total || ready >= self.time + 2.0 * speed) { self.waiting = false; }
        if self.waiting { return; }
        let hit = self.event_list().iter().find(|c| (if c.travel { stop.travel } else { stop.collision }) && self.ahead(c.time) && c.time <= t).cloned();
        // Nello stesso istante vince l'evento: il Play dopo non lo ritroverebbe.
        if let Some((at, tool)) = self.next_change().filter(|(at, _)| stop.tool && *at <= t && hit.as_ref().is_none_or(|h| *at < h.time)) {
            t = at;
            self.play(false);
            self.toast(trf!("Cambio utensile · T{}", tool), ToastKind::Info);
        } else if let Some(hit) = hit {
            t = hit.time + 1e-4;
            self.play(false);
            self.toast(trf!("{} · riga {}", hit.label, hit.line + 1), ToastKind::Warning);
        }
        if t >= total { t = total; self.play(false); }
        self.set_time(t);
    }

    pub fn pose(&self) -> Option<Pose> { pose_at(&self.program, self.time) }

    pub fn step_block(&mut self, dir: i32) {
        if self.program.moves.is_empty() { return; }
        self.play(false);
        let p = &self.program;
        let (eps, moves) = (1e-6, &p.moves);
        let line = moves[move_at(p, self.time) as usize].line;
        let t = if dir > 0 {
            let end_of_line = moves[p.line_last[line] as usize].t1;
            let next = p.line_last[line] as usize + 1;
            if self.time < end_of_line - eps { Some(end_of_line) } else if next < moves.len() { Some(moves[p.line_last[moves[next].line] as usize].t1) } else { None }
        } else {
            let first = p.line_first[line] as usize;
            if self.time > moves[first].t0 + eps { Some(moves[first].t0) } else if first > 0 { Some(moves[p.line_first[moves[first - 1].line] as usize].t0) } else { None }
        };
        if let Some(t) = t { self.set_time(t); }
    }

    pub fn step_operation(&mut self, dir: i32) {
        self.play(false);
        let p = &self.program;
        if p.operations.is_empty() { return; }
        let ops = &p.operations;
        let k = operation_at(p, move_at(p, self.time).max(0) as usize);
        let t = if dir > 0 { ops.get(k + 1).map_or(p.stats.total_time, |o| o.t0) }
            else if self.time > ops[k].t0 + 1e-6 || k == 0 { ops[k].t0 } else { ops[k - 1].t0 };
        self.set_time(t);
    }

    pub fn go_start(&mut self) { self.play(false); self.set_time(0.0); }
    pub fn go_end(&mut self) { self.play(false); self.set_time(f64::INFINITY); }

    /// Porta il tempo alla fine della riga (o all'inizio della prossima riga con movimenti).
    pub fn seek_line(&mut self, line: usize) {
        if line >= self.program.lines.len() { return; }
        self.play(false);
        let p = &self.program;
        let t = if p.line_last[line] >= 0 { p.moves[p.line_last[line] as usize].t1 } else {
            (line + 1..p.lines.len()).find(|&l| p.line_first[l] >= 0).map_or(p.stats.total_time, |l| p.moves[p.line_first[l] as usize].t0)
        };
        self.set_time(t);
    }

    pub fn goto_operation(&mut self, k: usize) {
        let t = self.program.operations[k].t0;
        self.play(false);
        self.set_time(t);
    }
    pub fn goto_event(&mut self, time: f64) { self.play(false); self.set_time(time + 1e-4); }

    /// Angoli A B C all'istante corrente (interpolati nel movimento), solo assi della macchina.
    pub fn rot_at(&self, index: usize) -> Vec3 { rot_in(&self.program, &self.kin, index, self.time) }

    /// Quote degli assi X Y Z A B C all'istante corrente (naso mandrino, coordinate macchina).
    pub fn axes_now(&self) -> Option<[f64; 6]> {
        self.axes_at(self.time).map(|a| crate::machine_check::back(&a, self.away_at(self.time)))
    }
    /// Quanto la torretta è più lontana dal pezzo con l'utensile `k` (`scene::away`); zero se non si sa.
    pub fn away(&self, k: usize) -> Vec3 { self.away.get(k).and_then(|a| a.1).unwrap_or_default() }
    /// Lo stesso a `time`. Nella pausa di un cambio a una quota macchina la torretta è ferma e la punta è già quella nuova;
    /// altrove il percorso non si interrompe, e la torretta passa piano da una distanza all'altra.
    pub fn away_at(&self, time: f64) -> Vec3 {
        let p = &self.program;
        let Some(k) = pose_at(p, time).map(|q| q.index) else { return [0.0; 3] };
        let new = self.away(p.moves[k].tool as usize);
        let Some((_, f)) = self.tool_change(time).filter(|_| k > 0 && time < p.moves[k].t0) else { return new };
        let (last, old) = (&p.moves[k - 1], self.away(p.moves[k - 1].tool as usize));
        [0, 1, 2].map(|i| if last.home[i] { new[i] } else { old[i] + (new[i] - old[i]) * f })
    }
    /// Tempo da disegnare: sul tornio in riproduzione quello del grezzo mostrato, che la CPU prepara uno o due
    /// fotogrammi dopo la richiesta (la GPU non sottrae le passate in corso); così a 40× il taglio resta sotto l'utensile.
    pub fn view_time(&self) -> f64 {
        let shown = self.sim.as_ref().filter(|_| self.playing && is_lathe(&self.machine)).map(StockSim::shown_time);
        shown.filter(|t| *t >= 0.0).map_or(self.time, |t| t.min(self.time))
    }
    pub fn axes_at(&self, time: f64) -> Option<[f64; 6]> {
        axes_in(&self.program, &self.kin, self.setup.g54, |tool| tool_gauge(&self.machine, Some(&self.defs[tool])), time)
    }

    /// Tornio: la stazione della torretta in lavoro a `time` (la T del programma). Nella pausa del cambio utensile la
    /// torretta gira dalla stazione di prima alla nuova, per la via più corta.
    pub fn turret_station(&self, time: f64) -> f64 {
        let p = &self.program;
        let station = |k: usize| p.operations.get(k).and_then(|o| p.tools.get(o.tool)).map_or(1.0, |t| t.hint.num);
        let next = p.operations.iter().position(|o| o.t0 > time).unwrap_or(p.operations.len());
        let now = station(next.saturating_sub(1));
        let n = self.machine.tool_changer.pockets;
        self.tool_change(time).map_or(now, |(next, f)| {
            let mut d = station(next) - now;
            if n > 0.0 && d.abs() > n / 2.0 { d -= d.signum() * n; }
            now + d * f
        })
    }
    /// Il posto dell'utensile `k` nel magazzino di una fresa: il numero T, se ci sta e non è doppio, se no l'ordine.
    pub fn pocket(&self, k: usize) -> f64 {
        let (n, tools) = (self.machine.tool_changer.pockets, &self.program.tools);
        let fits = |i: usize| (1.0..=n).contains(&tools[i].hint.num) && tools[i].hint.num.fract() == 0.0;
        let free = (0..tools.len()).all(|i| fits(i) && !tools[..i].iter().any(|t| t.hint.num == tools[i].hint.num));
        if free { tools[k].hint.num } else { k as f64 % n.max(1.0) + 1.0 }
    }
    /// Durante l'operazione `op`: il posto di ogni utensile e quello sul punto di presa. Il braccio di scambio lascia l'utensile
    /// vecchio nel posto del nuovo, quindi i posti cambiano lungo il programma.
    pub fn pockets(&self, op: usize) -> (Vec<f64>, f64) {
        let (mut at, ops) = ((0..self.defs.len()).map(|k| self.pocket(k)).collect::<Vec<_>>(), &self.program.operations);
        let place = |at: &[f64], op: usize| ops.get(op).and_then(|o| at.get(o.tool)).copied().unwrap_or(1.0);
        if self.package.as_ref().and_then(|p| p.magazine.as_ref()).is_none_or(|m| m.arm.is_none()) { let now = place(&at, op); return (at, now); }
        let mut now = place(&at, 0);
        for w in ops[..ops.len().min(op + 1)].windows(2).filter(|w| w[0].tool != w[1].tool) {
            now = at[w[1].tool];
            at.swap(w[0].tool, w[1].tool);
        }
        (at, now)
    }
    /// `time` cade nella pausa di un cambio utensile: l'operazione che sta per cominciare e la parte di pausa passata.
    pub fn tool_change(&self, time: f64) -> Option<(usize, f64)> {
        let (p, change) = (&self.program, self.program.change_time);
        let next = p.operations.iter().position(|o| o.t0 > time)?;
        let start = p.operations[next].t0 - change;
        (next > 0 && change > 0.0 && time > start).then(|| (next, (time - start) / change))
    }

    /// Il pannello Info all'istante corrente.
    pub fn info(&self) -> Option<Info> {
        let p = &self.program;
        let pose = self.pose()?;
        let m = &p.moves[pose.index];
        let op = &p.operations[operation_at(p, pose.index)];
        let (tool, def) = (&p.tools[m.tool as usize], &self.defs[m.tool as usize]);
        let o = wcs_offset(p, &m.modal.wcs);
        let angles = program_rot(&self.program, pose.index, self.time);
        let rot = (!p.rotary_axes.is_empty()).then(|| p.rotary_axes.iter().map(|a| format!("{a} {}°", num(angles["ABC".find(a.as_str()).unwrap_or(0)], 2))).collect::<Vec<_>>().join("  "));
        let progress = js::round(((self.time - op.t0) / (op.t1 - op.t0).max(1e-9)).clamp(0.0, 1.0) * 100.0);
        let md = &m.modal;
        let arrow = if md.spindle_dir == 3 { '↻' } else { '↺' };
        // Tornio in G96: i giri veri al raggio della punta, con la velocità di taglio programmata.
        let s = match () {
            () if md.live && md.live_rpm > 0.0 => trf!("{} · motorizzato", js::fmt(md.live_rpm)),
            () if md.spindle_dir == 0 => tr("Fermo").into(),
            () if md.css => format!("{} {arrow} · {} {}", js::fmt(js::round(md.rpm_at((pose.x - o[0]).abs()))), js::fmt(md.spindle), if md.inch { tr("piedi/min") } else { "m/min" }),
            () => format!("{} {arrow}", js::fmt(md.spindle)),
        };
        let line_text = p.lines[m.line].trim().to_string();
        Some(Info {
            // Tornio: X sul diametro, come nel programma e sul controllo.
            x: (pose.x - o[0]) * if is_lathe(&self.machine) { 2.0 } else { 1.0 }, y: pose.y - o[1], z: pose.z - o[2], rot,
            f: if m.kind == 0 { tr("Rapido").into() } else { js::fmt(js::round(m.feed)) },
            s,
            line_text, line: trf!("{} di {}", m.line + 1, p.lines.len()),
            motion: if m.rotary { tr("Rotazione assi").into() } else { format!("G{} · {}", js::fmt(m.code), if is_lathe(&self.machine) { lathe_motion_name(m.code) } else { motion_name(m.code) }) },
            op: tr(&op.name).into(), tool: format!("T{} · {}", js::fmt(tool.hint.num), tm_nc::tools::tool_name(&def.name)),
            op_progress: trf!("{}% · {} rimanenti", progress, fmt_time(op.t1 - self.time)),
            plane: match md.plane { 18 => "G18 · ZX", 19 => "G19 · YZ", _ => "G17 · XY" }.into(),
            abs: if md.abs { tr("G90 · assolute") } else { tr("G91 · incrementali") }.into(),
            wcs: if md.wcs == "G54" { tr("G54 · riferimento").into() } else { format!("{} · {}", md.wcs, o.map(f3).join(" / ")) },
            coolant: if md.coolant { tr("Attivo##refrigerante") } else { tr("Spento##refrigerante") }.into(),
            comp: if md.comp == 40 { tr("G40 · disattiva").into() } else { format!("G{} · {}", md.comp, if md.comp_on { tr("simulata") } else { tr("non simulata") }) },
            status_line: format!("{} · {} / {}", trf!("Riga {}", m.line + 1), fmt_time(self.time), fmt_time(p.stats.total_time)),
            modal: format!("{} · G{} · G{} · {}", if md.inch { tr("pollici → mm") } else { "mm" }, md.plane, if md.abs { 90 } else { 91 }, md.wcs),
        })
    }

    // ================= Utensili =================

    pub fn assign_tool(&mut self, index: usize, tool: &Tool) {
        let (num, name) = (js::fmt(self.program.tools[index].hint.num), self.program.name.clone());
        let mut a: BTreeMap<String, Value> = self.store.keyed("programTools", &name).unwrap_or_default();
        a.insert(num, serde_json::to_value(tool).unwrap_or(Value::Null));
        self.store.set_keyed("programTools", &name, Some(a), 200);
        self.apply_tool_change();
    }
    pub fn reset_tool(&mut self, index: usize) {
        let (num, name) = (js::fmt(self.program.tools[index].hint.num), self.program.name.clone());
        let mut a: BTreeMap<String, Value> = self.store.keyed("programTools", &name).unwrap_or_default();
        a.remove(&num);
        // Null: tolto, vale anche contro l'utensile che l'esempio assegna da sé.
        if self.sample().and_then(|s| s.setup.as_ref()).is_some_and(|p| p.tools.iter().any(|t| t.0 == num)) { a.insert(num, Value::Null); }
        self.store.set_keyed("programTools", &name, Some(a), 200);
        self.apply_tool_change();
    }
    fn apply_tool_change(&mut self) {
        // Con la compensazione raggio attiva il percorso dipende dal diametro: si rilegge il programma.
        if self.reparse_if_needed() { return; }
        self.resolve_tools();
        self.rebuild_sim();
    }

    pub fn save_tools(&mut self, data: ToolLibraryData) {
        let result = self.store.library_write("tools", &serde_json::to_value(&data).unwrap_or(Value::Null));
        self.tools = data;
        if let Err(e) = result { self.toast(trf!("Libreria utensili non salvata: {}", e), ToastKind::Warning); }
    }
    pub fn save_machines(&mut self, data: MachineLibraryData) {
        let result = self.store.library_write("machines", &serde_json::to_value(crate::plugins::without_machines(&data)).unwrap_or(Value::Null));
        self.machines = data;
        if let Err(e) = result { self.toast(trf!("Libreria macchine non salvata: {}", e), ToastKind::Warning); }
    }

    // ================= Macchina =================

    pub fn set_machine(&mut self, machine: Machine, silent: bool) {
        // La posizione del pezzo rispetto alla tavola resta; in automatico la ricalcola `rebuild_sim`.
        if !silent { self.setup.g54 = [0, 1, 2].map(|i| machine.g54[i] + self.setup.g54[i] - self.machine.g54[i]); }
        // Da una macchina senza modello a una che lo ha: quella posizione non era rispetto a una tavola.
        if !silent && self.machine.package.is_none() && machine.package.is_some() { self.g54_auto = true; }
        // Fra tornio e fresa un riquadro mai toccato si rifà: resterebbe la barra al posto del blocco, o viceversa.
        let auto = if is_lathe(&self.machine) { lathe_stock } else { auto_stock };
        if is_lathe(&self.machine) != is_lathe(&machine) && self.setup.stock_box == Some(auto(&self.program)) { self.setup.stock_box = None; }
        self.setup.machine_id = machine.id.clone();
        self.store.set("machineId", &machine.id);
        let name = machine.name.clone();
        self.machine = machine;
        self.place_machine();
        self.save_setup();
        // Controllo, assi rotativi e rapido cambiano la lettura (regole del dialetto, G53.1/PLANE, tempi).
        if !self.reparse_if_needed() {
            retime(&mut self.program, rapid_rate(&self.machine));
            self.rebuild_sim();
        }
        if !silent { self.toast(trf!("Macchina: {}", tr(&name)), ToastKind::Info); }
    }

    /// Il programma sembra per l'altro tipo di macchina (torni e frese): la frase, il rimedio e la macchina da usare.
    pub fn other_machine(&self) -> Option<(&'static str, &'static str, &'static str)> {
        use tm_nc::gcode::{LATHE_ON_MILL, MILL_ON_LATHE};
        self.program.warnings.iter().find_map(|w| {
            if says(w, LATHE_ON_MILL) { Some((tr("Sembra un programma da tornio, ma è letto da fresa."), tr("Usa un tornio"), "base-3d-lathe-flat")) }
            else if says(w, MILL_ON_LATHE) { Some((tr("Sembra un programma da fresa, ma è letto da tornio."), tr("Usa una fresa"), DEFAULT_MACHINE_ID)) }
            else { None }
        })
    }

    fn rotary_mode(&self) -> RotaryMode { self.rules_for(&self.machine).map_or(RotaryMode::Auto, |r| r.rotary) }

    pub fn machine_line(&self) -> String {
        let m = &self.machine;
        trf!("{} · rapido {} m/min · S max {}", machine_summary(m), f1(rapid_rate(m) / 1000.0), f1(m.spindle.max_rpm))
    }

    // ================= Setup =================

    fn save_setup(&mut self) {
        let s = &self.setup;
        let saved = json!({ "machineId": s.machine_id, "g54": (!self.g54_auto).then_some(s.g54), "wcs": s.wcs, "stockMode": s.stock_mode, "box": s.stock_box, "checks": s.checks, "tailstock": s.tailstock, "jawDiameter": s.jaw_diameter, "jawKind": s.jaw_kind, "g54Auto": self.g54_auto });
        let name = self.program.name.clone();
        self.store.set_keyed("setups", &name, Some(saved), 200);
    }

    /// I modelli su disco per la riapertura; nelle preferenze resta solo quanti sono, per accorgersi se il file manca
    /// (-1: scrittura non riuscita, il file è vecchio).
    fn save_models(&mut self) {
        let name = self.file_name.clone();
        if name.is_empty() { return; }
        // Anche l'elenco vuoto si scrive: i modelli tolti da un esempio non devono tornare.
        let result = self.store.models_write(&name, &self.setup.models);
        let count = if result.is_ok() { self.setup.models.len() as i64 } else { -1 };
        self.store.set_keyed("programModels", &name, (count != 0).then_some(count), 200);
        if let Err(e) = result {
            self.toast(trf!("Modelli non salvati per la riapertura: {}", e), ToastKind::Warning);
        }
    }

    /// `place`: le origini sono cambiate, si riposiziona il percorso.
    pub fn setup_changed(&mut self, place: bool) {
        self.save_setup();
        // Le misure dedotte seguono la barra, come alla riapertura.
        if is_lathe(&self.machine) { self.resolve_tools(); }
        // Origini cambiate con G53/G28 o più origini nel programma: le quote dipendono dagli zeri, si rilegge.
        if self.reparse_if_needed() { return; }
        if place { let o = self.offsets(); place_program(&mut self.program, &o); }
        self.rebuild_sim();
    }

    pub fn set_g54(&mut self, index: usize, value: f64) {
        if value.is_finite() { self.setup.g54[index] = value; self.g54_auto = false; }
        self.place_machine();
        self.setup_changed(false);
    }
    /// Torna al pezzo appoggiato al centro della tavola.
    pub fn center_on_table(&mut self) {
        self.g54_auto = true;
        self.setup_changed(false);
    }
    /// Staffaggi del setup e griffe del tornio, nel sistema del pezzo.
    pub fn fixtures(&self) -> impl Iterator<Item = &Model> {
        self.setup.models.iter().filter(|m| m.role == ModelRole::Fixture && !self.idle(m)).chain(&self.jaws).chain(&self.hidden_jaws)
    }
    /// La morsa pronta non serve dove il pezzo sta in un autocentrante: resta nel setup, ma non si disegna né si controlla.
    pub fn vise_fits(&self) -> bool { !is_lathe(&self.machine) && !self.on_divider() }
    pub fn idle(&self, m: &Model) -> bool { m.shape.is_some() && !self.vise_fits() }
    /// Quanto grezzo resta sotto la passata più bassa fra quelle che arrivano a meno di 1 mm da una faccia stretta
    /// chiudendo lungo l'asse `k`, mm: ciò che resta in mezzo al pezzo non incontra le ganasce.
    /// shortcut: Z del programma agli estremi dei movimenti, e contano anche le passate di fianco alle ganasce; con il pezzo
    /// inclinato può sbagliare, e lo dicono comunque gli urti.
    fn room_below(&self, k: usize) -> f64 {
        let (lo, hi) = (self.stock.min[k] + 1.0, self.stock.max[k] - 1.0);
        let cuts = self.program.moves.iter().filter(|m| matches!(m.kind, FEED | ARC)).filter(|m| {
            let (a, b) = if k == 0 { (m.x0, m.x1) } else { (m.y0, m.y1) };
            let r = self.program.tools[m.tool as usize].hint.dia / 2.0;
            a.min(b) - r < lo || a.max(b) + r > hi
        });
        cuts.map(|m| m.z0.min(m.z1)).fold(self.stock.max[2], f64::min) - self.stock.min[2]
    }
    /// La morsa pronta con le misure proposte: stringe il lato corto, appena sotto le lavorazioni.
    pub fn add_vise(&mut self) {
        let size = [0, 1].map(|i| self.stock.max[i] - self.stock.min[i]);
        // Orizzontale: con un pezzo alto la vite, verso il basso, arriverebbe nel pallet.
        // shortcut: 200 mm è il limite del centro generico; su altri lo dice l'urto con la tavola.
        let tall = self.machine.structure == "horizontal" && size[1] > 200.0;
        let axis = if size[0] < size[1] || tall { ViseAxis::X } else { ViseAxis::Y };
        let grip = ((self.room[axis as usize] - 1.0).clamp(1.0, 10.0) * 10.0).floor() / 10.0;
        let shape = Shape::Vise { axis, grip, rise: 10.0 };
        if self.setup.models.iter().any(|m| m.role == ModelRole::Fixture) {
            self.toast(tr("C'è già uno staffaggio nel setup: se è un'altra morsa, togline una"), ToastKind::Warning);
        }
        let mut m = create_model(tk!("Morsa pronta"), shape.mesh(&self.stock), ModelRole::Fixture);
        m.shape = Some(shape);
        self.commit_placement(m, None);
    }
    /// Poco grezzo sotto le lavorazioni per la presa di `shape`.
    pub fn vise_warning(&self, Shape::Vise { axis, grip, .. }: Shape) -> Option<String> {
        let room = self.room[axis as usize];
        let left = f1(room.max(0.0));
        (room < grip.max(3.0)).then(|| if grip > 1.0 { trf!("Sotto le lavorazioni restano solo {} mm: abbassa il fondo del grezzo o riduci la presa", left) }
            else { trf!("Sotto le lavorazioni restano solo {} mm: abbassa il fondo del grezzo", left) })
    }
    /// Tornio: le griffe sono dell'app (standard o importate), non quelle del modello della macchina.
    pub fn own_jaws(&self) -> bool { is_lathe(&self.machine) && (self.machine.chuck.is_some() || self.setup.models.iter().any(|m| m.role == ModelRole::Jaw)) }
    /// Tornio: la faccia delle griffe in Z pezzo (la G54 della macchina è lì).
    pub fn jaw_face(&self) -> f64 { self.machine.g54[2] - self.setup.g54[2] }
    /// Tornio: griffe importate (ruolo «Griffa») ripetute attorno all'asse, altrimenti quelle dell'autocentrante chiuse
    /// sul diametro di presa (quello della barra se non è scelto). Quelle da disegnare e quelle nascoste.
    fn make_jaws(&self) -> (Vec<Model>, Vec<Model>) {
        if !is_lathe(&self.machine) { return Default::default(); }
        let n = self.machine.chuck.map_or(3, |c| c.jaws);
        let imported: Vec<&Model> = self.setup.models.iter().filter(|m| m.role == ModelRole::Jaw).collect();
        if !imported.is_empty() {
            let copies = |visible: bool| imported.iter().filter(|m| m.visible == visible).flat_map(|m| crate::jaws::from_model(m, n)).collect();
            return (copies(true), copies(false));
        }
        let Some(c) = self.machine.chuck else { return Default::default() };
        let (r, face) = (self.setup.jaw_diameter.unwrap_or(2.0 * self.stock.max[0]) / 2.0, self.jaw_face());
        (match self.setup.jaw_kind.unwrap_or_default() {
            JawKind::Stepped => crate::jaws::standard(c, r, face),
            kind => crate::jaws::soft(c, r, face, (kind == JawKind::SoftStop && self.stop_fits()).then_some(self.stock.min[2])),
        }, vec![])
    }
    /// Tornio: quanta barra sta nelle griffe, mm; zero o meno se non ci arriva.
    pub fn bar_in_jaws(&self) -> f64 { self.jaw_face() - self.stock.min[2] }
    /// La barra finisce dentro le griffe: c'è posto per la battuta.
    pub fn stop_fits(&self) -> bool { self.machine.chuck.is_some_and(|c| self.bar_in_jaws() > 0.0 && self.bar_in_jaws() < c.height) }
    /// Cosa non va nella presa delle griffe dell'autocentrante, e se è un errore (`true`) o solo una nota.
    pub fn jaw_note(&self) -> Option<(&'static str, bool)> {
        let over = self.setup.jaw_diameter.map_or(0.0, |d| d - 2.0 * self.stock.max[0]);
        if self.bar_in_jaws() <= 0.0 { Some((tr("Nelle griffe non c'è barra: allunga la barra o riduci la sporgenza"), true)) }
        else if over > 1e-3 { Some((tr("Le griffe non toccano la barra: riduci il Ø di presa"), true)) }
        else if over < -1e-3 { Some((tr("Presa su un diametro già lavorato"), false)) }
        else { None }
    }
    pub fn set_jaw_kind(&mut self, kind: JawKind) {
        self.setup.jaw_kind = Some(kind).filter(|k| *k != JawKind::Stepped);
        self.setup_changed(false);
    }
    /// Diametro di presa delle griffe; `None` = quello della barra.
    pub fn set_jaw_diameter(&mut self, d: Option<f64>) {
        self.setup.jaw_diameter = d.filter(|d| d.is_finite() && *d > 0.0);
        self.setup_changed(false);
    }
    pub fn set_tailstock(&mut self, on: bool) {
        self.setup.tailstock = on;
        self.setup_changed(false);
    }
    /// Tornio: contropunta in presa con la punta del centro sulla faccia libera della barra, o indietro a riposo.
    fn place_tailstock(&mut self) {
        let Some(p) = self.package.as_mut().filter(|p| p.tailstock.is_some()) else { return };
        let at = p.work_frame(&p.joints(&[0.0; 6]), self.setup.g54).apply([0.0, 0.0, self.stock.max[2]]);
        let aux = if self.setup.tailstock { p.tailstock_at(at) } else { Ok(vec![]) };
        let aux = aux.unwrap_or_else(|message| {
            self.issues.push(MachineIssue { kind: "travel".into(), line: 0, move_index: 0, end_move: 0, time: 0.0, message, count: 1, bodies: vec![], contacts: vec![] });
            vec![]
        });
        if p.aux != aux { Arc::make_mut(p).aux = aux; }
    }
    pub fn set_stock_mode(&mut self, mode: StockMode) {
        if mode == StockMode::Box { self.setup.stock_box = Some(self.stock); }
        self.setup.stock_mode = mode;
        self.setup_changed(false);
    }
    /// `side`: 0 = minimo, 1 = massimo.
    pub fn set_stock_value(&mut self, axis: usize, side: usize, value: f64) {
        let mut s = self.stock;
        if value.is_finite() { if side == 0 { s.min[axis] = value } else { s.max[axis] = value } }
        if s.max[axis] - s.min[axis] <= 0.1 { self.toast(tr("Il massimo deve superare il minimo"), ToastKind::Warning); return; }
        self.setup.stock_mode = StockMode::Box;
        self.setup.stock_box = Some(s);
        self.setup_changed(false);
    }
    /// Tornio: la barra dalle sue misure, con la faccia `face` mm oltre lo zero. Con la G54 a mano resta ferma la sporgenza.
    pub fn set_bar(&mut self, d: f64, length: f64, face: f64) {
        if !(d.is_finite() && length.is_finite() && face.is_finite() && d > 0.1 && length > 0.1) {
            self.toast(tr("Diametro e lunghezza della barra devono essere maggiori di zero"), ToastKind::Warning);
            return;
        }
        let out = self.stickout();
        self.setup.stock_mode = StockMode::Box;
        self.stock = Bounds { min: [-d / 2.0, -d / 2.0, face - length], max: [d / 2.0, d / 2.0, face] };
        self.setup.stock_box = Some(self.stock);
        if self.g54_auto { self.setup_changed(false) } else { self.set_stickout(out) }
    }
    /// Tornio: quanto la faccia della barra sporge dalle griffe, mm.
    pub fn stickout(&self) -> f64 { self.stock.max[2] - self.jaw_face() }
    pub fn set_stickout(&mut self, v: f64) { self.set_g54(2, self.machine.g54[2] - self.stock.max[2] + v); }
    /// Tornio: il pezzo non è sull'asse del mandrino (setup salvati con X o Y diverse da quelle della macchina).
    pub fn off_axis(&self) -> bool { (0..2).any(|i| (self.setup.g54[i] - self.machine.g54[i]).abs() > 0.01) }
    pub fn set_wcs_value(&mut self, label: &str, axis: usize, value: f64) {
        if value.is_finite() && let Some(o) = self.setup.wcs.get_mut(label) { o[axis] = value; }
        self.setup_changed(true);
    }
    pub fn set_check(&mut self, key: &str, on: bool) {
        let c = &mut self.setup.checks;
        match key {
            "holder" => c.holder = on,
            "fixture" => c.fixture = on,
            "collisions" => c.collisions = Some(on),
            // Le collisioni restano com'erano: finché sono assenti seguirebbero le corse.
            _ => { c.collisions = Some(c.collisions()); c.travel = on }
        }
        self.setup_changed(false);
    }

    pub fn wcs_labels(&self) -> Vec<String> {
        std::iter::once("G54".to_string()).chain(self.program.used_wcs.iter().filter(|l| *l != "G54" && *l != "G53").cloned()).collect()
    }

    // ================= Modelli =================

    /// Conferma del posizionamento: aggiunge il modello al setup se nuovo e ricalcola.
    /// Il nome `name`, o il primo libero se un altro modello del setup lo ha già: «Staffa» → «Staffa (2)» → «Staffa (3)».
    pub fn free_name(&self, name: &str, id: &str) -> String {
        let free = |n: &str| self.setup.models.iter().all(|m| m.id == id || tr(&m.name) != tr(n));
        if free(name) { return name.into(); }
        let name = tr(name);
        let stem = name.strip_suffix(')').and_then(|n| n.rsplit_once(" (")).filter(|(_, n)| n.parse::<u32>().is_ok()).map_or(name, |(stem, _)| stem);
        (2..).map(|n| format!("{stem} ({n})")).find(|n| free(n)).unwrap_or_default()
    }
    // shortcut: due nomi uguali già nei setup salvati restano finché non si riposiziona uno dei due.
    pub fn commit_placement(&mut self, mut model: Model, previous_role: Option<ModelRole>) {
        let becomes_stock = model.role == ModelRole::Stock && previous_role != Some(ModelRole::Stock);
        let vise = model.shape.is_some() && self.vise_fits();
        // Gli urti dicono il nome dello staffaggio.
        model.name = self.free_name(&model.name, &model.id);
        match self.setup.models.iter_mut().find(|m| m.id == model.id) { Some(m) => *m = model, None => self.setup.models.push(model) }
        if becomes_stock { self.setup.stock_mode = StockMode::Model; }
        // Con la G54 a mano la morsa può finire nella tavola: si alza la sola Z, quanto basta.
        if vise && !self.g54_auto && let Some(g) = self.table_g54() && g[2] > self.setup.g54[2] {
            self.toast(trf!("Z della G54 alzata di {} mm: la morsa poggia sulla tavola", f1(g[2] - self.setup.g54[2])), ToastKind::Info);
            self.setup.g54[2] = g[2];
            self.place_machine();
        }
        self.save_models();
        self.setup_changed(false);
    }
    pub fn preview_model(&mut self, model: Option<Model>) {
        self.preview = model;
        self.version += 1;
    }
    pub fn toggle_model(&mut self, id: &str) {
        if let Some(m) = self.setup.models.iter_mut().find(|m| m.id == id) { m.visible = !m.visible; }
        (self.jaws, self.hidden_jaws) = self.make_jaws();
        // shortcut: la visibilità va su disco solo con la modifica seguente dei modelli (riscrivere le mesh a ogni clic
        // bloccherebbe l'interfaccia), da salvare a parte se serve ritrovarla sempre.
        self.version += 1;
    }
    pub fn set_model_role(&mut self, id: &str, role: ModelRole) {
        if let Some(m) = self.setup.models.iter_mut().find(|m| m.id == id) { m.role = role; }
        if role == ModelRole::Stock { self.setup.stock_mode = StockMode::Model; }
        self.save_models();
        self.setup_changed(false);
    }
    /// Il chiamante ha già chiesto conferma.
    pub fn remove_model(&mut self, id: &str) {
        self.setup.models.retain(|m| m.id != id);
        self.save_models();
        self.setup_changed(false);
    }

    /// Origine da un punto di un modello (vedi [`Session::set_origin`]).
    pub fn apply_origin(&mut self, label: &str, model_id: &str, ix: u8, iy: u8, iz: u8) {
        let Some(model) = self.setup.models.iter().find(|m| m.id == model_id) else { return };
        let p = box_point(&model_bounds(&model.mesh, &model.transform, true), ix, iy, iz);
        // La morsa pronta sta sul grezzo.
        self.set_origin(label, p, model.shape.is_some());
    }
    /// Il grezzo viene dai modelli e si sposta con loro (sul tornio mai: lì c'è solo la barra).
    pub fn stock_from_models(&self) -> bool {
        !is_lathe(&self.machine) && self.setup.stock_mode == StockMode::Model && self.setup.models.iter().any(|m| m.role == ModelRole::Stock)
    }
    /// Origine nel punto `p`. Per G54 si spostano i modelli e, con `stock`, anche un grezzo che non viene da loro: diventa un
    /// riquadro, perché quello automatico resterebbe dov'è.
    pub fn set_origin(&mut self, label: &str, p: Vec3, stock: bool) {
        let mut p = p.map(|v| js::round(v * 1e4) / 1e4);
        // Tornio: conta la sola Z, la barra e le altre origini restano sull'asse del mandrino.
        if is_lathe(&self.machine) { (p[0], p[1]) = self.setup.wcs.get(label).filter(|_| label != "G54").map_or((0.0, 0.0), |o| (o[0], o[1])); }
        if label == "G54" {
            if stock && !self.stock_from_models() { (self.setup.stock_mode, self.setup.stock_box) = (StockMode::Box, Some(self.stock)); }
            for m in &mut self.setup.models {
                for (i, v) in m.transform.position.iter_mut().enumerate() { *v = js::round((*v - p[i]) * 1e6) / 1e6; }
            }
            if let Some(b) = &mut self.setup.stock_box {
                for i in 0..3 { b.min[i] -= p[i]; b.max[i] -= p[i]; }
            }
            // Pezzo posizionato a mano: il grezzo che si è spostato resta fermo sulla tavola, o nelle griffe, e si muove lo zero.
            if !self.g54_auto && (self.setup.stock_mode == StockMode::Box || self.stock_from_models()) {
                for (g, v) in self.setup.g54.iter_mut().zip(p) { *g = js::round((*g + v) * 1e6) / 1e6; }
                self.place_machine();
            }
            self.save_models();
        } else {
            self.setup.wcs.insert(label.into(), p);
        }
        self.setup_changed(label != "G54");
    }
    pub fn align_model_to(&self, model: &mut Model, ix: u8, iy: u8, iz: u8, target: &str) {
        align_model(model, ix, iy, iz, wcs_offsets(&self.setup.wcs).get(target).copied().unwrap_or([0.0; 3]));
    }
}

/// L'avviso comincia con `text`, una costante di `tm_nc::gcode`: com'è nel codice o nella lingua dell'interfaccia.
fn says(w: &Warning, text: &str) -> bool { w.message.starts_with(tr(text)) || w.message.starts_with(text) }

/// Il nome da leggere di un corpo (vedi `Event::bodies`); quelli che non sono qui restano come nel file della macchina.
pub(crate) fn body_name(n: &str) -> String {
    match n {
        "utensile" => tr("utensile o portautensile"),
        "grezzo" => tr("grezzo"),
        "pezzo" => tr("pezzo"),
        "griffe" => tr("griffe"),
        "griffe e staffaggi" => tr("griffe e staffaggi"),
        "staffaggio" => tr("staffaggio"),
        "spindle_head" => tr("testa##macchina"),
        "table" => tr("tavola"),
        "cradle" => tr("culla##macchina"),
        "platter" => tr("piatto##macchina"),
        "spindle" => tr("autocentrante"),
        "turret" | "toolpost" => tr("torretta"),
        "z_carriage" => tr("carro Z"),
        "x_slide" => tr("slitta X"),
        "z_ram" => tr("slittone"),
        "tailstock" => tr("contropunta"),
        "quill" => tr("canotto"),
        "base_link" => tr("basamento"),
        "enclosure" => tr("carenatura"),
        n => match n.strip_prefix("staffaggio «").and_then(|n| n.strip_suffix('»')) { Some(model) => return trf!("staffaggio «{}»", tr(model)), None => n },
    }.to_string()
}
/// Il messaggio con i nomi dei corpi da leggere.
fn readable(issue: &MachineIssue) -> String {
    let [a, b] = &issue.bodies[..] else { return issue.message.clone() };
    // Un urto ha un tratto che finisce; chi è montato male resta dentro per tutto il programma.
    if issue.contacts.first().is_some_and(|c| c.1.is_finite()) {
        // Contro il pezzo lavorato, sul tornio: la parte che taglia non conta.
        let a = if a == "utensile" && b == "pezzo" { tr("stelo o portautensile").into() } else { body_name(a) };
        return trf!("Collisione macchina: {} contro {}", a, body_name(b));
    }
    // «… dentro base_link»: il corpo è in fondo.
    issue.message.strip_suffix(b.as_str()).map_or(issue.message.clone(), |start| format!("{start}{}", body_name(b)))
}

/// Primo `parse_options` confrontabile con quello calcolato sul programma letto.
fn relevant_key(mut key: Vec<Value>, program: &Program) -> Vec<Value> {
    if !(program.machine_moves || program.used_wcs.len() > 1 || !program.defined_origins.is_empty()) { key[8] = Value::Null; }
    if !program.language.compensation { key[9] = Value::Null; }
    if !program.machine_moves { key[10] = Value::Null; }
    key
}

fn preset_models(preset: &SampleSetup) -> Vec<Model> {
    let model = |d: &SampleModelDef, role| { let mut m = create_model(&d.name, d.mesh.clone().unwrap_or_else(|| merge_boxes(&d.boxes)), role); m.format = tk!("Esempio").into(); m };
    let stock = preset.stock.iter().flat_map(|s| s.models.iter().flatten()).map(|m| model(m, ModelRole::Stock));
    let fixtures = preset.fixtures.iter().map(|f| model(f, ModelRole::Fixture));
    let read = preset.models.iter().filter_map(|&(name, role, bytes)| { let mut m = create_model(name, Mesh::from_bytes(bytes)?, role); m.format = tk!("Esempio").into(); Some(m) });
    stock.chain(fixtures).chain(read).collect()
}

/// Librerie personali dal disco: voci non valide o di librerie sconosciute scartate. Un nome lungo resta: scartarlo
/// toglierebbe anche tutti i suoi utensili.
fn load_libraries(store: &Store) -> (ToolLibraryData, MachineLibraryData) {
    fn libraries<T: Clone + for<'de> Deserialize<'de>>(raw: &Value, fallback: Vec<T>) -> Vec<T> {
        let ok = |l: &&Value| l["id"].as_str().is_some_and(|id| (1..=80).contains(&id.len()) && id.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_' || b == b'-'))
            && l["name"].as_str().is_some_and(|n| !n.is_empty());
        let list: Vec<T> = raw["libraries"].as_array().into_iter().flatten().filter(ok).filter_map(|l| serde_json::from_value(l.clone()).ok()).collect();
        if list.is_empty() { fallback } else { list }
    }
    let mut tools = empty_tool_library_data();
    if let Some(raw) = store.library_read("tools").filter(Value::is_object) {
        let libs = libraries(&raw, tools.libraries.clone());
        let list = raw["tools"].as_array().into_iter().flatten().filter_map(|t| validate_tool(t).ok()).filter(|t| libs.iter().any(|l| l.id == t.library_id)).collect();
        tools = ToolLibraryData { libraries: libs, tools: list };
    }
    let mut machines = empty_machine_library();
    if let Some(raw) = store.library_read("machines").filter(Value::is_object) {
        let libs = libraries(&raw, machines.libraries.clone());
        let list = raw["machines"].as_array().into_iter().flatten().filter_map(|m| validate_machine(m).ok().map(current_machine)).filter(|m| libs.iter().any(|l| l.id == m.library_id)).collect();
        machines = MachineLibraryData { libraries: libs, machines: list };
    }
    crate::plugins::add_machines(&crate::plugins::dir(), &mut machines);
    (tools, machines)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine_check::State;
    use crate::store::temp_store;

    /// Una libreria con il nome lungo resta, con i suoi utensili.
    #[test]
    fn long_library_name_survives() {
        let store = temp_store("long-library");
        let mut data = empty_tool_library_data();
        data.libraries[0].name = "n".repeat(90);
        data.tools.push(tm_nc::tools::copy_tool(&tm_nc::tools::BASE_TOOLS[0], &data.libraries[0].id, 1.0).unwrap());
        store.library_write("tools", &serde_json::to_value(&data).unwrap()).unwrap();
        let read = load_libraries(&store).0;
        assert_eq!((read.libraries[0].name.len(), read.tools.len()), (90, 1));
    }

    #[test]
    fn part_sits_on_the_table_center() {
        let stock = Bounds { min: [-5.0, -5.0, 60.0], max: [75.0, 55.0, 72.0] };
        let g = on_table([-330.0, -257.0, -610.0], &stock, 58.0);
        // Centro del grezzo (35, 25) e fondo (58) sull'origine della tavola: quota pezzo + G54 = tavola.
        assert_eq!(g, [-365.0, -282.0, -668.0]);
        assert_eq!([35.0 + g[0], 25.0 + g[1], 58.0 + g[2]], [-330.0, -257.0, -610.0]);
    }

    /// Ogni comando dell'ispettore deve far ridisegnare la vista: la scena si ricostruisce quando cambia `version`.
    #[test]
    fn every_setup_change_bumps_the_version() {
        let mut s = Session::new(temp_store("version"));
        s.open_sample(0);
        let model = s.setup.models.first().expect("la piastra ha la morsa").id.clone();
        let wcs = s.wcs_labels().into_iter().find(|l| l != "G54");
        let mut steps: Vec<(&str, Box<dyn Fn(&mut Session)>)> = vec![
            ("g54", Box::new(|s| s.set_g54(2, -280.0))),
            ("stock mode", Box::new(|s| s.set_stock_mode(StockMode::Box))),
            ("stock value", Box::new(|s| { let v = s.stock.max[2] + 1.0; s.set_stock_value(2, 1, v) })),
            ("check", Box::new(|s| s.set_check("travel", false))),
            ("reading", Box::new(|s| { let mut r = s.reading; r.block_skip = !r.block_skip; s.set_reading(r) })),
            ("machine", Box::new(|s| { let m = tm_nc::machines::find_machine(Some("base-5x-ac"), &s.machines); s.set_machine(m, true) })),
            ("toggle", { let id = model.clone(); Box::new(move |s| s.toggle_model(&id)) }),
            ("role", { let id = model.clone(); Box::new(move |s| s.set_model_role(&id, ModelRole::Part)) }),
            ("vise", Box::new(Session::add_vise)),
            ("remove", { let id = model.clone(); Box::new(move |s| s.remove_model(&id)) }),
        ];
        if let Some(l) = wcs { steps.push(("wcs", Box::new(move |s| s.set_wcs_value(&l, 0, 5.0)))); }
        for (name, step) in steps {
            let before = s.version;
            step(&mut s);
            assert!(s.version > before, "{name} non aggiorna la vista");
        }
    }

    /// Con le cartelle importate in `TM_DATA_DIR` (vedi `import_real_folders`): la piastra sulla prima fresa a 3 assi con la G54
    /// 150 mm sopra la partenza non urta, 150 mm sotto porta utensile e testa nella tavola.
    #[test]
    fn machine_collisions_real_3_axes() {
        let Some(_) = std::env::var_os("TM_PACKAGES") else { return };
        let root = crate::store::data_dir().join("machines");
        let m = std::fs::read_dir(&root).unwrap().filter_map(|e| tm_nc::package::read_package(&e.as_ref().unwrap().path(), &e.unwrap().file_name().to_string_lossy()).ok())
            .find(|p| p.machine.kinematics == "3x" && !is_lathe(&p.machine)).expect("una fresa a 3 assi importata").machine;
        let mut s = Session::new(temp_store("vera-3-assi"));
        // Con i punti decimali: senza, la regola delle unità minime schiaccerebbe il percorso.
        s.open_program("%\nO1000 (STOCK MIN X-40. Y-30. Z-30. MAX X40. Y30. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS6000 M3\nG0 G90 G54 X-30. Y-20.\nG43 H1 Z50.\nG0 Z2.\nG1 Z-5. F500.\nG1 X30.\nG1 Y20.\nG1 X-30.\nG1 Y-20.\nG0 Z50.\nG49\nM30\n%\n".into(), "vera.nc".into(), None, None);
        let g = m.g54;
        s.set_machine(m, true);
        let wait = |s: &Session| -> Vec<MachineIssue> {
            let t = std::time::Instant::now();
            loop {
                if let Some(i) = s.machine_check.as_ref().unwrap().issues() { println!("controllo in {:?}", t.elapsed()); return i; }
                assert!(t.elapsed().as_secs() < 600, "controllo troppo lento");
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
        };
        let ext = s.program.moves.iter().fold([f64::MAX, f64::MIN], |e, m| [e[0].min(m.z1), e[1].max(m.z1)]);
        println!("Z del programma {ext:?}");
        assert!(ext[1] - ext[0] > 10.0, "percorso schiacciato: quote senza punto?");
        // Appoggiato al centro del piano (la G54 automatica) non tocca nulla.
        s.center_on_table();
        let issues = wait(&s);
        println!("sul piano: G54 {:?} grezzo {:?} {:?}", s.setup.g54, s.stock.min, s.stock.max);
        assert!(issues.is_empty(), "{:?}", issues.iter().map(|c| &c.message).collect::<Vec<_>>());
        assert_eq!(s.setup.g54[2], g[2] - s.stock.min[2]);
        // Con la G54 di partenza lo Z0 del programma è sul piano della tavola e il grezzo (Z −30..0) ci sta dentro:
        // l'urto utensile-tavola è vero, si stampa soltanto.
        for (i, z) in [(2usize, 0.0), (0, 150.0), (1, -150.0)] {
            for k in 0..3 { s.set_g54(k, [g[0], g[1], g[2] + z][k]); }
            let issues = wait(&s);
            println!("G54 Z {}: {:?}", g[2] + z, issues.iter().map(|c| format!("{} ×{} riga {}", c.message, c.count, c.line + 1)).collect::<Vec<_>>());
            if i < 2 { assert_eq!(issues.is_empty(), i == 0); }
        }
    }

    /// La prima macchina importata con B/C su tavola, con un programma TCP G234: piatto inclinato e girato, senza urti; con la punta 30 mm
    /// sotto il piano del piatto l'utensile entra nel piatto.
    #[test]
    fn machine_collisions_real_5_axes() {
        let Some(_) = std::env::var_os("TM_PACKAGES") else { return };
        let root = crate::store::data_dir().join("machines");
        let m = std::fs::read_dir(&root).unwrap().filter_map(|e| tm_nc::package::read_package(&e.as_ref().unwrap().path(), &e.unwrap().file_name().to_string_lossy()).ok())
            .find(|p| p.machine.kinematics == "table-bc").expect("una macchina B/C su tavola importata").machine;
        let mut s = Session::new(temp_store("vera-5-assi"));
        let program = |b: f64, x: f64, z: f64| format!("%\nO1000 (STOCK MIN X-30. Y-30. Z-30. MAX X30. Y30. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS6000 M3\nG0 G90 G54 X0. Y0. B0. C0.\nG43 H1 Z100.\nG234\nG0 B{b:.1} C0.\nG0 X{x:.1} Y0. Z40.\nG1 Z{z:.1} F1000.\nG1 C90.\nG1 C180.\nG0 Z100.\nG49\nG0 B0. C0.\nM30\n%\n");
        s.open_program(program(45.0, 40.0, 5.0), "vera.nc".into(), None, None);
        let g = m.g54;
        s.set_machine(m, true);
        for k in 0..3 { s.set_g54(k, [g[0], g[1], g[2] + 30.0][k]); }
        let wait = |s: &Session| -> Vec<MachineIssue> {
            let t = std::time::Instant::now();
            loop {
                if let Some(i) = s.machine_check.as_ref().unwrap().issues() { println!("controllo in {:?}, {} movimenti", t.elapsed(), s.program.moves.len()); return i; }
                assert!(t.elapsed().as_secs() < 600, "controllo troppo lento");
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
        };
        let show = |i: &[MachineIssue]| i.iter().map(|c| format!("{} ×{} riga {}", c.message, c.count, c.line + 1)).collect::<Vec<_>>();
        let ok = wait(&s);
        println!("B45: {:?} · rotativi {:?}", show(&ok), s.kin.axes);
        s.set_text(program(110.0, 0.0, -60.0));
        let crash = wait(&s);
        println!("B110 X0 Z-60: {:?}", show(&crash));
        assert!(ok.is_empty() && !crash.is_empty());
    }

    #[test]
    fn plate_sample_opens_with_its_setup() {
        let mut s = Session::new(temp_store("plate"));
        assert!(s.file_name.is_empty() && s.program.moves.is_empty(), "all'avvio nessun programma");
        s.open_sample(0);
        assert_eq!(s.file_name, "piastra_demo.nc");
        assert_eq!(s.machine.id, SAMPLES[0].setup.as_ref().unwrap().machine_id);
        assert!(s.program.moves.len() > 100 && s.defs.len() == s.program.tools.len());
        assert!(s.stock.max[0] > s.stock.min[0]);
        // Quote con il punto: chi legge in millesimi quelle senza vede lo stesso pezzo.
        assert!(s.text.contains("G0 X-80. Y-40. Z15.") && s.text.contains("(STOCK MIN X-65 "));
        // Provata su un'altra macchina, alla riapertura torna sulla sua: così anche se l'ultima usata è un'altra.
        let models = s.setup.models.len();
        s.set_machine(find_machine(Some("base-3d-5x-ac"), &s.machines), false);
        s.remove_model(&s.setup.models[0].id.clone());
        for i in [2, 0] { s.open_sample(i); assert_eq!(s.machine.id, "base-3d-vmc-3x"); }
        assert_eq!(s.setup.models.len(), models);
        // Il setup salvato vince sull'esempio alla riapertura.
        s.set_g54(2, -250.0);
        s.open_sample(1);
        s.open_sample(0);
        assert_eq!(s.setup.g54[2], -250.0);
        let mut again = Session::new(Store::open(std::env::temp_dir().join(format!("tm-store-plate-{}", std::process::id()))));
        again.open_sample(0);
        assert_eq!((again.setup.models.len(), again.setup.g54[2]), (models, -250.0), "al riavvio non tornano i modelli dell'altra macchina");
        // Fine riga e operazioni: il tempo si muove in avanti e torna all'inizio.
        s.step_block(1);
        assert!(s.time > 0.0);
        s.step_operation(1);
        let t = s.time;
        s.go_start();
        assert!(s.time == 0.0 && t > 0.0);
        assert!(s.info().is_some_and(|i| i.status_line.starts_with("Riga ")));
    }

    /// Porta il programma aperto alla fine e aspetta motore del grezzo e controllo della macchina: gli eventi.
    fn events_at_the_end(s: &mut Session) -> Vec<String> {
        let end = s.program.stats.total_time;
        s.set_time(end);
        let t = std::time::Instant::now();
        loop {
            s.poll_engine();
            if let Some(sim) = &s.sim { sim.request(end, true, false); if sim.settled() && s.machine_check.as_ref().is_none_or(|c| c.issues().is_some()) { break; } }
            assert!(t.elapsed().as_secs() < 600, "simulazione troppo lenta");
            std::thread::sleep(std::time::Duration::from_millis(20));
        }
        s.events().iter().map(|e| format!("{} · {} · {:.2} s", e.label, e.detail, e.time)).collect()
    }

    /// Tempo di CPU del controllo della macchina su ogni esempio: `cargo test --release -- --ignored --nocapture machine_check_times`.
    #[test]
    #[ignore = "misura"]
    #[cfg(target_os = "macos")]
    fn machine_check_times() {
        let cpu = || {
            let mut t = libc::timespec { tv_sec: 0, tv_nsec: 0 };
            // SAFETY: legge solo l'orologio del thread.
            unsafe { libc::clock_gettime(libc::CLOCK_THREAD_CPUTIME_ID, &mut t) };
            t.tv_sec as f64 * 1e3 + t.tv_nsec as f64 / 1e6
        };
        for (i, x) in SAMPLES.iter().enumerate() {
            let mut s = Session::new(temp_store(&format!("times{i}")));
            s.open_sample(i);
            let t = cpu();
            let job = s.machine_check_job(&Arc::new(s.program.clone())).unwrap()();
            let (built, n) = (cpu(), job.samples.len());
            let state = std::sync::Mutex::new(State::default());
            crate::machine_check::run(&job, &std::sync::atomic::AtomicBool::new(false), &state).unwrap();
            println!("{}: {n} campioni, preparazione {:.0} ms, controllo {:.0} ms, {} urti", x.id, built - t, cpu() - built, state.lock().unwrap().issues.len());
        }
    }

    /// L'elenco tenuto pronto è sempre quello che si otterrebbe rifacendolo: a precalcolo in corso, quando una collisione si
    /// allunga (Riga a–b) e quando arriva il controllo della macchina.
    #[test]
    fn kept_events_are_up_to_date() {
        let mut s = Session::new(temp_store("events"));
        // Due rapidi di seguito nel pezzo, poi abbastanza passate da più checkpoint.
        let cuts: String = (0..80).map(|k| format!("G1 X{}. Y{}.\n", if k % 2 == 0 { 100 } else { 0 }, k / 4)).collect();
        s.open_program(format!("(STOCK MIN X-10. Y-10. Z-20. MAX X110. Y110. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-30. Y0. Z5.\nG0 Z-5.\nG0 X50.\nG0 X100.\nG1 F2000. Y0.\n{cuts}G0 Z50.\n"), "e.nc".into(), None, None);
        let t = std::time::Instant::now();
        let mut lists = 0;
        loop {
            // La pagina Info tiene l'elenco mentre chiede il problema seguente.
            let (held, _) = (s.event_list(), s.next_event(true));
            assert!(held.len() <= s.event_list().len());
            let (key, kept) = (s.event_key(), s.events());
            let fresh = s.build_events();
            // Se intanto il calcolo è andato avanti il confronto non vale.
            if s.event_key() == key { assert_eq!(kept, fresh); lists += 1; }
            if s.sim.as_ref().unwrap().status().done && s.machine_check.as_ref().is_none_or(|c| c.issues().is_some()) { break; }
            assert!(t.elapsed().as_secs() < 600);
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        let events = s.events();
        assert_eq!(events, s.build_events());
        let rapid = events.iter().find(|e| e.detail == "Riga 7–8 · T1").unwrap_or_else(|| panic!("{events:?}"));
        assert!(lists > 0 && rapid.contacts.last().unwrap().1 == s.program.moves[s.program.line_last[7] as usize].t1 && rapid.bodies == ["utensile", "grezzo"], "{rapid:?}");
    }

    /// Sul tornio stelo, portautensile e torretta contro il pezzo sono controllati solo con il modello 3D e l'interruttore
    /// delle collisioni acceso; gli utensili fermi mai.
    #[test]
    fn lathe_verdict_tells_what_it_checks() {
        let mut s = Session::new(temp_store("lathe-verdict"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        let piece = "stelo, portautensile e torretta contro il pezzo";
        let on = |s: &Session| { let v = s.verdict(); assert!(v.unchecked.contains(&"utensili fermi sulle altre stazioni") && v.checked.contains(&piece) != v.unchecked.contains(&piece)); v.checked.contains(&piece) };
        assert!(on(&s));
        s.set_check("collisions", false);
        assert!(!on(&s));
        s.set_check("collisions", true);
        s.set_machine(find_machine(Some("base-lathe-2x"), &empty_machine_library()), true);
        assert!(!on(&s));
    }

    /// Il verde vale solo a controllo finito, senza errori e con una verifica accesa; una mesh illeggibile lo dice e non
    /// ferma la riproduzione.
    #[test]
    fn verdict_is_honest() {
        let mut s = Session::new(temp_store("verdict"));
        assert_eq!(s.verdict().outcome, Outcome::Empty);
        s.open_program("(STOCK MIN X0. Y0. Z-10. MAX X50. Y50. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-20. Y0. Z5.\nG1 Z-1. F1000.\nX60.\nG0 Z50.\n".into(), "v.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        let total = s.program.stats.total_time;
        // A metà del controllo della macchina, con il grezzo pronto.
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
        s.machine_check = Some(Check::at(State { time: 0.4 * total, ..State::default() }));
        assert_eq!(s.verdict().outcome, Outcome::Running(40));
        s.machine_check = Some(Check::at(State { done: true, ..State::default() }));
        let v = s.verdict();
        assert_eq!(v.outcome, Outcome::Done);
        assert!(v.checked.contains(&"collisioni della macchina") && v.unchecked == ["percorso curvo dei rapidi (provati in linea retta)"], "{v:?}");

        // La cartella della macchina senza una mesh del mandrino.
        let mut job = s.machine_check_job(&Arc::new(s.program.clone())).unwrap()();
        let dir = std::env::temp_dir().join(format!("tm-mesh-{}", std::process::id()));
        std::fs::create_dir_all(dir.join("meshes/colori")).unwrap();
        let mut job_files = tm_nc::package::package_files(&job.dir, &job.package);
        job_files.retain(|f| f.ends_with(".stl"));
        let gone = job_files.pop().unwrap();
        for f in &job_files { std::fs::copy(job.dir.join(f), dir.join(f)).unwrap(); }
        job.dir = dir.clone();
        s.machine_check = Some(Check::start(move || job));
        while s.machine_check.as_ref().unwrap().issues().is_none() { std::thread::sleep(std::time::Duration::from_millis(5)); }
        std::fs::remove_dir_all(&dir).unwrap();
        assert!(matches!(s.verdict().outcome, Outcome::Incomplete(why) if why.contains(&gone)), "{:?}", s.verdict());
        s.play(true);
        let t = std::time::Instant::now();
        while s.playing { s.tick(0.1, 40.0, StopOn::events(true)); assert!(t.elapsed().as_secs() < 60, "ferma a {}", s.time); }
        assert_eq!(s.time, total);

        // Con il solo «Staffaggio», senza staffaggi, non si controlla nulla.
        for k in ["holder", "travel"] { s.set_check(k, false); }
        // Le collisioni della macchina hanno il loro interruttore: spente le corse restano accese, e si dice.
        assert!(s.machine_check.is_some() && s.issues.is_empty() && s.verdict().outcome != Outcome::Off);
        assert!(s.verdict().checked.contains(&"collisioni della macchina") && s.verdict().unchecked.contains(&"corse e mandrino"));
        s.set_check("collisions", false);
        assert!(s.machine_check.is_none() && s.verdict().unchecked.contains(&"collisioni della macchina"));
        assert_eq!(s.verdict().outcome, Outcome::Off);
        let inside = MachineIssue { kind: "collision".into(), line: 0, move_index: 0, end_move: 0, time: 0.0, message: "Grezzo dentro base_link".into(), count: 1, bodies: vec!["grezzo".into(), "base_link".into()], contacts: vec![] };
        assert_eq!(readable(&inside), "Grezzo dentro basamento");
        s.set_check("collisions", true);
        s.set_machine(find_machine(Some("base-vmc-3x-m"), &empty_machine_library()), true);
        assert!(s.verdict().unchecked.contains(&"collisioni della macchina (questa macchina non ha un modello 3D)"));
        s.set_check("travel", true);
        s.set_check("collisions", false);
        assert!(s.verdict().unchecked.contains(&"collisioni della macchina (questa macchina non ha un modello 3D)"));
        s.set_check("travel", false);
        s.set_check("collisions", true);
        assert_eq!(s.verdict().outcome, Outcome::Off, "senza modello 3D l'interruttore delle collisioni non prova nulla");
    }

    /// Utensile e testa contro la tavola: fuori dal grezzo il piano della tavola è a Z-20 (Y50 non cade in una cava).
    fn crash_program(s: &mut Session, moves: &str) {
        s.open_program(format!("(STOCK MIN X0. Y0. Z-20. MAX X50. Y50. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-60. Y50. Z30.\n{moves}"), "crash.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
    }
    /// Un fotogramma ogni 2 ms di orologio e 16 ms di riproduzione finché va: gli avvisi dati.
    fn play_to_stop(s: &mut Session, speed: f64) -> Vec<String> {
        let t = std::time::Instant::now();
        s.toasts.clear();
        s.play(true);
        while s.playing {
            s.tick(0.016, speed, StopOn::events(true));
            assert!(t.elapsed().as_secs() < 300, "ferma a {} di {}", s.time, s.program.stats.total_time);
            std::thread::sleep(std::time::Duration::from_millis(2));
        }
        s.toasts.iter().map(|t| t.message.clone()).collect()
    }

    /// Play appena aperto, a 40×: il tempo si ferma al primo urto anche se il controllo non l'aveva ancora trovato, e il Play
    /// dopo riparte da lì.
    #[test]
    fn play_stops_at_the_first_crash() {
        let mut s = Session::new(temp_store("play"));
        crash_program(&mut s, "G1 Z-10. F200.\nX-70.\nG1 Z-30. F200.\nG0 Z30.\n");
        let toasts = play_to_stop(&mut s, 40.0);
        let events = s.events();
        assert!(events[0].label == "Collisione macchina: utensile o portautensile contro tavola", "{events:?}");
        assert!((s.time - events[0].time - 1e-4).abs() < 1e-9 && toasts.len() == 1, "{} {toasts:?} {events:?}", s.time);
        let at = s.time;
        s.play(true);
        while s.playing && s.time <= at { s.tick(0.016, 1.0, StopOn::events(true)); }
        assert!(s.time > at);
    }

    /// Un urto già noto oltre il calcolo non avvisa in anticipo: si aspetta, poi ci si ferma lì. Un controllo in errore non
    /// ferma nulla, e nemmeno uno indietro se non ci si ferma sugli eventi.
    #[test]
    fn play_waits_for_the_check() {
        let mut s = Session::new(temp_store("wait"));
        crash_program(&mut s, "G1 X-80. F200.\nX-60.\nX-80.\n");
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
        let total = s.program.stats.total_time;
        let hit = |time: f64| MachineIssue { kind: "collision".into(), line: 4, move_index: 1, end_move: 1, time, message: "urto".into(), count: 1, bodies: vec![], contacts: vec![] };
        let state = |time: f64, done: bool, error: Option<&str>, issues: Vec<MachineIssue>| Some(Check::at(State { issues, time, done, error: error.map(Into::into), revision: 0 }));
        s.machine_check = state(1.0, false, None, vec![hit(3.0)]);
        s.play(true);
        for _ in 0..200 { s.tick(0.1, 1.0, StopOn::events(true)); }
        assert!(s.playing && s.waiting && s.time <= 1.0 && s.toasts.is_empty(), "{} {:?}", s.time, s.toasts);
        s.machine_check = state(total, true, None, vec![hit(3.0)]);
        s.version += 1;
        for _ in 0..200 { s.tick(0.1, 1.0, StopOn::events(true)); }
        assert!(!s.playing && (s.time - 3.0001).abs() < 1e-9 && s.toasts.len() == 1, "{} {:?}", s.time, s.toasts);
        // Un urto a tempo zero ferma il primo Play, non il secondo.
        s.machine_check = state(total, true, Some("mesh"), vec![hit(0.0)]);
        s.version += 1;
        s.go_start();
        for want in [1e-4, total] {
            s.play(true);
            while s.playing { s.tick(0.1, 40.0, StopOn::events(true)); }
            assert_eq!(s.time, want);
        }
        s.machine_check = state(0.0, false, None, vec![]);
        s.go_start();
        s.play(true);
        while s.playing { s.tick(0.1, 40.0, StopOn::events(false)); }
        assert_eq!(s.time, total);
    }

    /// Setup salvato prima dell'interruttore delle collisioni: segue le corse, e si riscrive uguale finché non lo si tocca.
    #[test]
    fn old_setup_keeps_its_checks() {
        let text = "(STOCK MIN X0. Y0. Z-10. MAX X50. Y50. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-20. Y0. Z5.\nG1 Z-1. F1000.\n";
        for on in [true, false] {
            let mut store = temp_store(&format!("old-checks-{on}"));
            store.set_keyed("setups", "v.nc", Some(json!({ "machineId": "base-3d-vmc-3x", "checks": { "holder": true, "fixture": true, "travel": on } })), 200);
            let mut s = Session::new(store);
            s.open_program(text.into(), "v.nc".into(), None, None);
            assert_eq!((s.setup.checks.travel, s.setup.checks.collisions, s.machine_check.is_some()), (on, None, on));
            s.set_check("holder", false);
            let saved = |s: &Session| s.store.keyed::<Value>("setups", "v.nc").unwrap()["checks"].clone();
            assert_eq!(saved(&s), json!({ "holder": false, "fixture": true, "travel": on }));
            // Le corse da sole: le collisioni restano com'erano, anche alla riapertura.
            s.set_check("travel", !on);
            assert_eq!((saved(&s)["collisions"].clone(), s.machine_check.is_some()), (json!(on), on));
            s.open_program(text.into(), "v.nc".into(), None, None);
            assert_eq!((s.setup.checks.travel, s.setup.checks.collisions(), s.machine_check.is_some()), (!on, on, on));
        }
    }

    /// Le tre scelte di «Ferma su», una alla volta e insieme, a 40×: (istante, avviso) di ogni arresto fino alla fine.
    #[test]
    fn play_stops_where_asked() {
        let mut s = Session::new(temp_store("stop-on"));
        s.open_program("(STOCK MIN X0. Y0. Z-10. MAX X50. Y50. Z0.)\n(T1 D=10)\n(T2 D=8)\n(T3 D=6)\nT1 M6\nS1000 M3\nG0 X-20. Y0. Z5.\nG1 X-30. F2000.\nT2 M6\nS1000 M3\nG1 X-31. F2000.\nT3 M6\nS1000 M3\nG1 X-40. F200.\n".into(), "s.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
        let total = s.program.stats.total_time;
        let ops: Vec<f64> = s.program.operations.iter().map(|o| o.t0).collect();
        // Con la pausa del cambio la prima operazione non comincia a zero, e non è un cambio.
        assert!(ops.len() == 3 && ops[0] > 0.0, "{ops:?}");
        let issue = |time: f64, kind: &str| MachineIssue { kind: kind.into(), line: 4, move_index: 1, end_move: 1, time, message: kind.into(), count: 1, bodies: vec![], contacts: vec![] };
        // Un urto prima dei cambi, uno nello stesso istante del secondo; un fuori corsa fra i due cambi.
        let (crash, over) = (ops[0] + 0.1, ops[1] + 0.05);
        s.machine_check = Some(Check::at(State { issues: vec![issue(crash, "collision"), issue(ops[2], "collision")], time: total, done: true, ..State::default() }));
        s.issues = vec![issue(over, "travel")];
        s.version += 1;
        let run = |s: &mut Session, speed: f64, stop: StopOn| {
            s.go_start();
            let mut out = vec![];
            for _ in 0..20 {
                s.toasts.clear();
                s.play(true);
                while s.playing { s.tick(0.1, speed, stop); }
                if s.toasts.is_empty() { break; }
                out.push((s.time, s.toasts[0].message.split(" · riga").next().unwrap().to_string()));
            }
            assert_eq!(s.time, s.program.stats.total_time);
            out
        };
        let at = |list: &[(f64, &str)]| list.iter().map(|(t, m)| (*t, m.to_string())).collect::<Vec<_>>();
        let (hit1, out, hit2) = ((crash + 1e-4, "collision"), (over + 1e-4, "travel"), (ops[2] + 1e-4, "collision"));
        let (t2, t3) = ((ops[1], "Cambio utensile · T2"), (ops[2], "Cambio utensile · T3"));
        let none = StopOn::events(false);
        for speed in [1.0, 40.0, 1000.0] {
            assert_eq!(run(&mut s, speed, none), at(&[]));
            assert_eq!(run(&mut s, speed, StopOn { collision: true, ..none }), at(&[hit1, hit2]));
            assert_eq!(run(&mut s, speed, StopOn { travel: true, ..none }), at(&[out]));
            assert_eq!(run(&mut s, speed, StopOn { tool: true, ..none }), at(&[t2, t3]));
            assert_eq!(run(&mut s, speed, StopOn { tool: true, ..StopOn::events(true) }), at(&[hit1, t2, out, hit2]));
        }
        // Il primo utensile rimontato in fondo, senza altri movimenti: non c'è nulla da controllare prima di ripartire.
        s.set_text(format!("{}T1 M6\nM30\n", s.text));
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
        assert_eq!(s.program.operations.len(), 4);
        s.machine_check = None;
        assert_eq!(run(&mut s, 40.0, StopOn { tool: true, ..none }), at(&[t2, t3]));
        // Il controllo della macchina ancora indietro si aspetta solo per gli urti.
        s.issues = vec![issue(over, "travel")];
        s.machine_check = Some(Check::at(State::default()));
        s.version += 1;
        assert_eq!(run(&mut s, 40.0, StopOn { travel: true, tool: true, collision: false }), at(&[t2, out, t3]));
    }

    /// Un avviso per ogni urto: due discese separate nella tavola sono due, movimenti di fila a contatto uno solo.
    #[test]
    fn every_crash_is_listed() {
        let mut s = Session::new(temp_store("crashes"));
        let tool = |s: &Session| machine_issues(s).into_iter().filter(|i| i.bodies == ["utensile", "table"]).map(|i| (i.line, i.end_move, i.count)).collect::<Vec<_>>();
        let last = |s: &Session, line: usize| s.program.line_last[line] as usize;
        // Riga 5 giù, 6 di fianco, 7 su; 8 e 9 lontano per più di 2 s; 10 di nuovo giù.
        crash_program(&mut s, "G1 Z-30. F1000.\nX-70.\nG0 Z30.\nG1 X-60. F200.\nX-70.\nG1 Z-30. F1000.\nG0 Z30.\n");
        assert_eq!(tool(&s), [(5, last(&s, 7), 3), (10, last(&s, 11), 2)]);
        // Su e subito giù nella stessa operazione, in meno di 2 s: lo stesso urto.
        crash_program(&mut s, "G1 Z-30. F1000.\nG0 Z30.\nX-61.\nX-60.\nG0 Z-30.\n");
        assert_eq!(tool(&s), [(5, last(&s, 9), 3)]);
        assert!(s.events().iter().any(|e| e.detail == "Riga 6–10" && e.bodies == ["utensile", "table"] && e.contacts.last().unwrap().1 == s.program.moves[last(&s, 9)].t1), "{:?}", s.events());
        // Contano gli istanti di contatto, non gli estremi dei movimenti: il secondo urto arriva dopo quasi un minuto di
        // discesa lenta, e anche Play ci si ferma.
        for (between, line) in [("", 7), ("G0 X-61.\n", 8)] {
            crash_program(&mut s, &format!("G1 Z-30. F1000.\nG0 Z30.\n{between}G1 X-150. Z-30. F100.\nG0 Z30.\n"));
            assert_eq!(tool(&s), [(5, last(&s, 6), 2), (line, last(&s, line + 1), 2)]);
            for want in [5, line] {
                play_to_stop(&mut s, 40.0);
                assert!(s.events().iter().any(|e| e.line == want && (s.time - e.time - 1e-4).abs() < 1e-9), "{} {:?}", s.time, s.events());
            }
        }
        // A contatto per un minuto, poi su e subito giù: sempre lo stesso urto.
        crash_program(&mut s, "G1 Z-22. F1000.\nG1 X-150. F100.\nG0 Z30.\nG0 Z-22.\n");
        assert_eq!(tool(&s), [(5, last(&s, 8), 3)]);
    }

    /// Il rosso dura quanto il contatto, non quanto il movimento: chi esce dalla tavola alla stessa Z a cui è entrato, un
    /// rapido solo nel tratto dentro il grezzo. Uno staffaggio montato nella tavola resta acceso, e la tavola no.
    #[test]
    fn contacts_end_when_the_bodies_part() {
        let mut s = Session::new(temp_store("contacts"));
        crash_program(&mut s, "G1 Z-32. F800.\nG1 Z100. F800.\nG0 Y25. Z-5.\nG0 X110.\n");
        machine_issues(&s);
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
        let events = s.events();
        let [(a, b)] = events.iter().find(|e| e.bodies == ["utensile", "table"]).unwrap().contacts[..] else { panic!("{events:?}") };
        let z = |t: f64| s.axes_at(t).unwrap()[2];
        assert!(b > a && (z(a) - z(b)).abs() < 0.4, "{} {}", z(a), z(b));
        let rapid = events.iter().find(|e| e.label == "Rapido nel materiale").unwrap_or_else(|| panic!("{events:?}"));
        let x = |t: f64| pose_at(&s.program, t).unwrap().x;
        let [(a, b)] = rapid.contacts[..] else { panic!("{rapid:?}") };
        assert!((x(a) + 5.0).abs() < 0.1 && (x(b) - 55.0).abs() < 0.1 && rapid.time == a, "{} {}", x(a), x(b));

        let mut m = create_model("Dado", tm_nc::models::box_mesh([-40.0, 13.0, -60.0], [-30.0, 37.0, 10.0]), ModelRole::Fixture);
        m.id = "dado".into();
        s.commit_placement(m, None);
        s.set_g54(2, s.setup.g54[2] - 20.0);
        machine_issues(&s);
        let nut = s.events().into_iter().find(|e| e.label == "Staffaggio «Dado» dentro la tavola").unwrap();
        assert_eq!((nut.bodies, nut.contacts), (vec!["staffaggio «Dado»".to_string()], vec![(0.0, f64::INFINITY)]));
    }

    /// Due morse attraversate nella stessa passata: due urti con il loro nome, e Play si ferma a tutti e due.
    #[test]
    fn both_vises_are_named() {
        let mut s = Session::new(temp_store("two-vises"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "two").unwrap());
        s.set_text("(T1 D=10 CR=0 - FRESA PIANA)\nG90 G54\nT1 M6\nS1000 M3\nG0 X-120. Y-42. Z60.\nG1 Z-25. F2000.\nG1 X260. F2000.\n".into());
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
        s.machine_check = None;
        let hits: Vec<Event> = s.events().into_iter().filter(|e| e.label == "Utensile contro lo staffaggio").collect();
        let names: Vec<&str> = hits.iter().map(|e| e.bodies[1].as_str()).collect();
        assert_eq!(names, ["staffaggio «Morsa 1»", "staffaggio «Morsa 2»"], "{:?}", s.events());
        let x = |t: f64| pose_at(&s.program, t).unwrap().x;
        assert!(x(hits[0].contacts.last().unwrap().1) < x(hits[1].time));
        for h in &hits {
            // Prima di un urto possono essercene altri, del portautensile.
            while s.time < h.time { play_to_stop(&mut s, 1.0); }
            assert!((s.time - h.time - 1e-4).abs() < 1e-9, "{} {}", s.time, h.time);
        }
    }

    /// Un urto che finisce tornati al programma chiamante, scritto più in alto: solo la riga dove comincia.
    #[test]
    fn crash_across_a_subprogram() {
        let mut s = Session::new(temp_store("subprogram"));
        s.open_program("%\nO0001\n(STOCK MIN X0. Y0. Z-20. MAX X50. Y50. Z0.)\n(T1 D=10 - FRESA PIANA)\nM98 P0002\nM30\nO0002\nT1 M6\nS1000 M3\nG0 X-60. Y50. Z30.\nM98 P0003\nG1 X-70. F1000.\nG0 Z50.\nM99\nO0003\nG0 Z-30.\nM99\n%\n".into(), "sub.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        let hit = machine_issues(&s).into_iter().find(|i| i.bodies == ["utensile", "table"]).unwrap();
        assert!(s.program.moves[hit.end_move].line < hit.line);
        assert!(s.events().iter().any(|e| e.bodies == hit.bodies && e.detail == "Riga 16"), "{:?}", s.events());
    }

    /// Montaggio sbagliato alla partenza: con la G54 automatica nessun avviso su nessun esempio, 20 mm più in basso staffaggi
    /// e grezzo sono nella tavola; una staffa dentro il grezzo si vede anche se non ne tocca le facce.
    #[test]
    fn bad_mounting_is_reported() {
        let inside = |s: &Session| machine_issues(s).into_iter().filter(|i| i.message.contains(" dentro ")).map(|i| { assert_eq!(i.time, 0.0); i.message }).collect::<Vec<_>>();
        let mut s = Session::new(temp_store("mounting"));
        for (i, x) in SAMPLES.iter().enumerate() {
            s.open_sample(i);
            if is_lathe(&s.machine) { continue; }
            s.center_on_table();
            assert_eq!(inside(&s), Vec::<String>::new(), "{}", x.id);
            let divider = s.on_divider();
            let fixtures: Vec<String> = s.fixtures().map(|m| format!("Staffaggio «{}» dentro la tavola", m.name)).collect();
            s.set_g54(2, s.setup.g54[2] - 20.0);
            let found = inside(&s);
            assert!(found.contains(&"Grezzo dentro la tavola".to_string()) != divider || !fixtures.is_empty(), "{}: {found:?}", x.id);
            assert!(fixtures.iter().any(|f| found.contains(f)) || fixtures.is_empty(), "{}: {found:?} {fixtures:?}", x.id);
        }
        // Una piastra sottile sepolta: nessuna faccia attraversa il piano.
        crash_program(&mut s, "G0 X-61.\n");
        s.set_stock_value(2, 0, -5.0);
        s.center_on_table();
        assert!(inside(&s).is_empty());
        s.set_g54(2, s.setup.g54[2] - 12.0);
        assert_eq!(inside(&s), ["Grezzo dentro la tavola"]);
        // Una staffa che attraversa il grezzo, una tutta dentro, una appoggiata.
        s.center_on_table();
        s.set_stock_value(2, 0, -20.0);
        for (lo, hi, bad) in [([-10.0, 20.0, -15.0], [10.0, 30.0, 5.0], true), ([10.0, 10.0, -15.0], [20.0, 20.0, -5.0], true), ([-10.0, 20.0, -20.0], [0.0, 30.0, 0.0], false), ([10.0, 10.0, 0.0], [20.0, 20.0, 5.0], false)] {
            let mut m = create_model("Staffa", merge_boxes(&[(lo, hi)]), ModelRole::Fixture);
            m.id = "staffa".into();
            s.commit_placement(m, None);
            assert_eq!(inside(&s), if bad { vec!["Staffaggio «Staffa» dentro il grezzo"] } else { vec![] }, "{lo:?}");
        }
        s.set_check("fixture", false);
        assert!(inside(&s).is_empty());

        // Un dado a T nella cava a Y25, largo 24: serrato a filo sotto il labbro non è dentro, più in alto sì.
        let mut s = Session::new(temp_store("t-nut"));
        crash_program(&mut s, "G0 X-61.\n");
        s.set_g54(2, s.setup.g54[2]);
        for (top, bad) in [(-35.0, false), (-34.5, false), (-34.0, false), (-33.0, true)] {
            let mut m = create_model("Dado", merge_boxes(&[([-40.0, 21.0, top], [-30.0, 29.0, 10.0]), ([-40.0, 13.0, top - 7.0], [-30.0, 37.0, top])]), ModelRole::Fixture);
            m.id = "dado".into();
            s.commit_placement(m, None);
            assert_eq!(inside(&s), if bad { vec!["Staffaggio «Dado» dentro la tavola"] } else { vec![] }, "cima a {top}");
        }
    }

    /// Il grezzo da modelli è la sua forma, non la scatola: la testa che scende dove il pezzo non c'è non lo urta.
    #[test]
    fn head_misses_the_empty_side_of_the_stock() {
        let mut s = Session::new(temp_store("stock-shape"));
        crash_program(&mut s, "G0 X25. Y25. Z30.\nZ-10.\n");
        let hit = |s: &Session| machine_issues(s).iter().any(|i| i.bodies == ["spindle_head", "grezzo"]);
        // Una scatola alta due metri attorno all'utensile, poi un modello con lo stesso ingombro fatto di due angoli lontani.
        s.set_stock_value(0, 0, -400.0);
        s.set_stock_value(0, 1, 450.0);
        s.set_stock_value(2, 1, 300.0);
        assert!(hit(&s));
        let corners = [([-400.0, 0.0, -20.0], [-390.0, 50.0, 300.0]), ([440.0, 0.0, -20.0], [450.0, 50.0, 300.0]), ([-400.0, 0.0, -20.0], [450.0, 50.0, -15.0])];
        s.commit_placement(create_model("Culla", merge_boxes(&corners), ModelRole::Stock), None);
        assert!(s.setup.stock_mode == StockMode::Model && !hit(&s), "{:?}", machine_issues(&s));
    }

    /// L'urto è al contatto, non al campione dopo: entro 0,2 mm da quello trovato a passi di 0,02 mm. Già in urto alla
    /// partenza, il tempo è quello della partenza.
    #[test]
    fn crash_time_is_the_contact() {
        let mut s = Session::new(temp_store("contact"));
        // Fuori dal grezzo, giù finché la testa arriva sulla tavola.
        crash_program(&mut s, "G1 Z-250. F1000.\n");
        let of = |i: &[MachineIssue], a: &str| i.iter().find(|i| i.bodies == [a, "table"]).unwrap_or_else(|| panic!("{i:?}")).time;
        let found = machine_issues(&s);
        for body in ["utensile", "spindle_head"] {
            let mut job = s.machine_check_job(&Arc::new(s.program.clone())).unwrap()();
            let (time, near) = (of(&found, body), job.samples.len() - 1);
            let index = job.samples[near].index;
            let speed = 1000.0 / 60.0;
            job.samples = (0..=600).map(|k| time - 6.0 / speed + f64::from(k) * 0.02 / speed)
                .map(|time| crate::machine_check::Sample { time, index, axes: s.axes_at(time).unwrap() }).collect();
            let state = std::sync::Mutex::new(State::default());
            crate::machine_check::run(&job, &std::sync::atomic::AtomicBool::new(false), &state).unwrap();
            let fine = of(&state.lock().unwrap().issues, body);
            assert!(((time - fine) * speed).abs() < 0.2, "{body}: {} mm", (time - fine) * speed);
        }
        let mut job = s.machine_check_job(&Arc::new(s.program.clone())).unwrap()();
        job.samples.drain(..job.samples.len() - 1);
        let (time, state) = (job.samples[0].time, std::sync::Mutex::new(State::default()));
        crate::machine_check::run(&job, &std::sync::atomic::AtomicBool::new(false), &state).unwrap();
        assert_eq!(of(&state.lock().unwrap().issues, "utensile"), time);
    }

    /// Un avviso per ogni tratto fuori corsa, con il valore peggiore; il mandrino resta uno per tutto il programma.
    #[test]
    fn every_overtravel_is_listed_with_its_worst() {
        let mut s = Session::new(temp_store("travel"));
        crash_program(&mut s, "G0 X0.\n");
        let up = |s: &Session, over: f64| axis(&s.machine, "Z").unwrap().max - s.setup.g54[2] - tool_gauge(&s.machine, Some(&s.defs[0])) + over;
        let (a, b, c) = (up(&s, 5.0), up(&s, 12.4), up(&s, 0.05));
        s.set_text(format!("{}G0 Z{a:.3}\nZ{b:.3}\nZ{a:.3}\nZ30.\nS900000 M3\nZ{c:.3}\nZ30.\nS800000 M3\nX1.\n", s.text));
        let issues: Vec<(usize, &str)> = s.issues.iter().map(|i| (i.line, i.message.as_str())).collect();
        assert_eq!((issues.len(), issues[0], issues[1]), (3, (6, "Z oltre il finecorsa positivo di 12,4 mm"), (11, "Z oltre il finecorsa positivo di 0,05 mm")), "{issues:?}");
        assert!(issues[2].1.starts_with("S900000 oltre il massimo") && issues[2].1.ends_with(" · 2 movimenti"));
        let details: Vec<String> = s.events().into_iter().map(|e| e.detail).collect();
        assert_eq!(details, ["Riga 7–9", "Riga 12", "Riga 11"]);
        // Avanti e indietro fra i problemi, uno per volta (i due allo stesso istante contano come uno).
        s.go_start();
        let mut at = vec![];
        while let Some((t, line)) = s.next_event(true) { s.goto_event(t); at.push(line); }
        while let Some((t, line)) = s.next_event(false) { s.goto_event(t); at.push(line); }
        assert_eq!((at.len(), at[0], at[at.len() - 1]), (3, 6, 6), "{at:?}");
        // Meno di mezzo millesimo è arrotondamento, non un fuori corsa «di 0 mm».
        let x = axis(&s.machine, "X").unwrap().max - s.setup.g54[0];
        s.set_text(format!("G0 X0. Y0. Z30.\nX{:.4}\nX0.\nX{:.4}\nX0.\n", x + 0.0004, x + 0.0006));
        assert_eq!(s.issues.iter().map(|i| (i.line, i.message.as_str())).collect::<Vec<_>>(), [(3, "X oltre il finecorsa positivo di 0,001 mm")]);
        // Gradi per i rotativi.
        s.set_machine(find_machine(Some("base-3d-5x-ac"), &empty_machine_library()), true);
        let max = axis(&s.machine, "A").unwrap().max;
        s.set_text(format!("G0 X0. Y0. Z50.\nA{:.1}\nA{:.1}\nA0.\n", max + 2.0, max + 7.5));
        assert!(s.issues.iter().any(|i| i.message == "A oltre il finecorsa positivo di 7,5°" && i.count == 2), "{:?}", s.issues);
    }

    /// La girante si apre con i suoi tre modelli, gli utensili lunghi e la precisione minima; salvata come file li tiene.
    #[test]
    fn impeller_opens_ready() {
        let mut s = Session::new(temp_store("impeller"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "impeller").unwrap());
        let ready = |s: &Session| {
            assert_eq!(s.setup.models.iter().map(|m| m.role).collect::<Vec<_>>(), [ModelRole::Stock, ModelRole::Fixture, ModelRole::Part]);
            assert_eq!((s.setup.stock_mode, s.stock.min, s.stock.max), (StockMode::Model, [-100.0, -100.0, -32.0], [100.0, 100.0, 66.0]));
            assert_eq!(s.defs.iter().map(|d| d.id.as_str()).collect::<Vec<_>>(), ["base-end-mill-8-0-long-4z", "base-ball-mill-8-4-long-2z"]);
        };
        ready(&s);
        s.precision = 0.02;
        assert_eq!(s.sim_precision(), 0.05);
        s.precision = 0.1;
        assert_eq!(s.sim_precision(), 0.1);
        s.saved_as(std::env::temp_dir().join("girante_mia.nc"));
        ready(&s);
        s.open_sample(SAMPLES.iter().position(|x| x.id == "impeller").unwrap());
        s.reset_tool(0);
        assert_eq!(s.program.tools.iter().map(|t| t.source.as_deref()).collect::<Vec<_>>(), [Some("comment"), Some("library")]);
    }

    /// Come gli altri esempi, ma dura minuti: `cargo test --release -- --ignored impeller_runs_clean`.
    #[test]
    #[ignore = "minuti"]
    fn impeller_runs_clean() {
        let mut s = Session::new(temp_store("impeller-run"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "impeller").unwrap());
        assert_eq!(events_at_the_end(&mut s), Vec::<String>::new());
    }

    /// Ogni esempio da fresa, con la sua macchina, arriva alla fine senza urti, rapidi nel pezzo né fuori corsa (i torni
    /// li prova `lathe_samples_turn_clean`).
    #[test]
    fn mill_samples_run_clean() {
        for (i, x) in SAMPLES.iter().enumerate() {
            if x.setup.as_ref().is_some_and(|p| p.precision > 0.0) { continue; } // `impeller_runs_clean`
            let mut s = Session::new(temp_store(&format!("mill{i}")));
            s.open_sample(i);
            if is_lathe(&s.machine) { continue; }
            let events = events_at_the_end(&mut s);
            println!("{}: avvisi {:?}", x.id, s.program.warnings);
            // La piastra fora sui paralleli: quattro contatti veri, uno per foro.
            let known = events.iter().filter(|e| x.id == "plate" && e.starts_with("Utensile contro lo staffaggio · Riga 132") && e.contains("· «Paralleli»")).count();
            assert_eq!((known, events.len()), if x.id == "plate" { (4, 4) } else { (0, 0) }, "{} su {}: {events:#?}", x.id, s.machine.id);
        }
    }

    /// Ogni esempio da tornio arriva alla fine senza urti, fuori corsa o rapidi nel pezzo: il controllo di ogni macchina
    /// e di ogni esempio nuovo.
    #[test]
    fn lathe_samples_turn_clean() {
        let lathes: Vec<usize> = SAMPLES.iter().enumerate().filter(|(_, x)| x.setup.as_ref().is_some_and(|st| is_lathe(&find_machine(Some(&st.machine_id), &empty_machine_library())))).map(|(i, _)| i).collect();
        assert!(!lathes.is_empty());
        for i in lathes {
            let mut s = Session::new(temp_store(&format!("lathe{i}")));
            s.open_sample(i);
            assert!(is_lathe(&s.machine) && s.program.warnings.is_empty(), "{}: {:?}", SAMPLES[i].id, s.program.warnings);
            let events = events_at_the_end(&mut s);
            assert!(s.machine_check.is_some(), "{}: collisioni della macchina non controllate", SAMPLES[i].id);
            assert!(events.is_empty(), "{}: {events:#?}", SAMPLES[i].id);
            // Anche con le griffe tenere. Sono alte fino al bordo: sulla flangia il blocco della punta radiale, che passa sopra
            // i gradini, le tocca davvero; bastano 2 mm di sporgenza in più.
            s.set_jaw_kind(JawKind::SoftStop);
            let mut events = events_at_the_end(&mut s);
            if SAMPLES[i].id == "cflange" {
                assert!(!events.is_empty() && events.iter().all(|e| e.contains("portautensile contro griffe")), "{events:#?}");
                s.set_g54(2, s.setup.g54[2] + 2.0);
                events = events_at_the_end(&mut s);
            }
            assert!(events.is_empty(), "{} con griffe tenere: {events:#?}", SAMPLES[i].id);
            // Un esempio senza setup dopo il tornio: macchina e lettura da fresa.
            s.open_sample(SAMPLES.iter().position(|x| x.id == "drilling").unwrap());
            assert!(!is_lathe(&s.machine));
        }
        // E il controllo vede l'utensile: portato in rapido (la G54 automatica guarda solo i tagli) a r 40, tra il foro
        // dell'autocentrante (r 32) e le griffe (r 46), fin oltre la faccia del corpo, 50 mm dietro quella delle griffe.
        let mut s = Session::new(temp_store("lathe-crash"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        s.set_text(s.text.replace("G0 X54. Z2. M8", "G0 X80. Z2. M8\nG0 Z-155.\nG0 Z2."));
        let t = std::time::Instant::now();
        let issues = loop {
            if let Some(i) = s.machine_check.as_ref().and_then(Check::issues) { break i; }
            assert!(t.elapsed().as_secs() < 600);
            std::thread::sleep(std::time::Duration::from_millis(20));
        };
        assert!(issues.iter().any(|i| i.message.contains("utensile o portautensile contro spindle")), "{issues:?}");
    }

    /// Gli urti del controllo contro il pezzo lavorato: riga (da 1) e messaggio.
    fn on_piece(s: &Session) -> Vec<(usize, String)> {
        let found = machine_issues(s);
        assert!(s.machine_check.as_ref().unwrap().error().is_none());
        found.iter().filter(|i| i.bodies[1] == "pezzo").map(|i| (i.line + 1, readable(i))).collect()
    }

    /// Ogni esempio da tornio su ogni tornio incluso che lo può fare, con le griffe a gradini e tenere: stelo, portautensile e
    /// torretta non toccano mai il pezzo.
    #[test]
    fn lathe_samples_clear_the_piece() {
        let lathes: Vec<_> = tm_nc::machines::BASE_MACHINES.iter().filter(|m| is_lathe(m) && m.package.is_some()).collect();
        let mut tried = 0;
        for (i, x) in SAMPLES.iter().enumerate().filter(|(_, x)| x.setup.as_ref().is_some_and(|st| lathes.iter().any(|m| m.id == st.machine_id))) {
            let mut s = Session::new(temp_store(&format!("clear{i}")));
            s.open_sample(i);
            for m in &lathes {
                s.set_machine((*m).clone(), true);
                // Una barra più larga dell'autocentrante non ci sta, e senza asse C non si fresa: lì urta davvero.
                if 2.0 * s.stock.max[0] > m.chuck.unwrap().diameter || !s.program.rotary_axes.is_empty() && axis(m, "C").is_none() { continue; }
                for jaws in [JawKind::Stepped, JawKind::SoftStop] {
                    s.set_jaw_kind(jaws);
                    let mut found = machine_issues(&s);
                    found.retain(|i| i.bodies[1] == "pezzo");
                    assert!(found.is_empty(), "{} su {}: {found:?}", x.id, m.id);
                    tried += 1;
                }
            }
        }
        assert_eq!(tried, 16);
    }

    /// Un programma sul tornio `machine`: gli urti contro il pezzo.
    fn turn(name: &str, machine: &str, stock: &str, text: &str) -> (Session, Vec<(usize, String)>) {
        let mut s = Session::new(temp_store(name));
        s.open_program(format!("%\nO1 (GREZZO {stock})\nG21 G40 G99 G97\nG28 U0 W0\n{text}G28 U0 W0\nM30\n%\n"), "t.nc".into(), None, None);
        s.set_machine(find_machine(Some(machine), &empty_machine_library()), true);
        let found = on_piece(&s);
        (s, found)
    }
    const SHANK: &str = "Collisione macchina: stelo o portautensile contro pezzo";
    const TURRET: &str = "Collisione macchina: torretta contro pezzo";

    /// Il controllo usa il pezzo lavorato: lo stesso bareno alla stessa quota urta il foro Ø22 e passa in quello Ø30.
    #[test]
    fn a_bar_hits_until_the_hole_is_wide() {
        let bore = "T0404 (BARENO D20 CCMT 060204)\nS800 M3\nG0 X21. Z5.\nG1 Z-30. F0.2\nG0 Z5.\nG28 U0 W0\n";
        let drill = |t: u32, d: u32| format!("T0{t}0{t} (PUNTA D{d})\nS500 M3\nG0 X0. Z5.\nG1 Z-50. F0.2\nG0 Z5.\nG28 U0 W0\n");
        for m in ["base-3d-lathe-flat", "base-3d-lathe-slant-c", "base-3d-lathe-vertical"] {
            let (s, found) = turn("bore", m, "D80 L90", &format!("{}{bore}{}{bore}", drill(1, 22), drill(2, 30)));
            assert!(!s.verdict().unchecked.iter().any(|u| u.starts_with("torretta o slittone")), "{m}");
            let first = 1 + s.text.lines().position(|l| l == "G1 Z-30. F0.2").unwrap();
            assert_eq!(found, [(first, SHANK.to_string())], "{m}");
        }
    }

    /// Stelo dietro uno spallamento, portautensile sulla faccia, torretta sulla barra: ognuno con il suo nome, e senza urto
    /// un poco più in su o con un utensile più lungo.
    #[test]
    fn holder_and_turret_hit_the_piece() {
        // Lo sgrossatore affonda in mezzo alla barra: l'inserto si fa posto, la testa che gli sta dietro no.
        let plunge = |x: f64| turn("shoulder", "base-3d-lathe-slant-c", "D60 L120", &format!("T0101 (SGROSSATORE CNMG 120408)\nS500 M3\nG0 X64. Z-50.\nG1 X{x} F0.1\nG0 X64.\n")).1;
        assert_eq!((plunge(58.0), plunge(40.0)), (vec![], vec![(8, SHANK.to_string())]));
        // Il bareno dedotto è lungo quanto serve al foro; uno da 150 il blocco lo stringe 90 mm dietro la punta (e la torretta è lì).
        let bore = "T0101 (PUNTA D40)\nS500 M3\nG0 X0. Z5.\nG1 Z-120. F0.2\nG0 Z5.\nG28 U0 W0\nT0404 (BARENO CCMT 060204)\nS800 M3\nG0 X42. Z5.\nG1 Z-100. F0.2\nG0 X41.\nG0 Z5.\n";
        let (mut s, found) = turn("deep", "base-3d-lathe-slant-c", "D160 L180", bore);
        assert_eq!(found, []);
        s.assign_tool(1, &Tool { shoulder_length: 150.0, overall_length: 150.0, ..s.defs[1].clone() });
        assert_eq!(on_piece(&s), [(14, TURRET.to_string()), (14, SHANK.to_string())]);
        s.reset_tool(1);
        // Con un bareno di 60 mm a Z -55 la faccia arriva al blocco che lo stringe.
        let mut short = turn("short", "base-3d-lathe-slant-c", "D100 L120", &bore.replace("Z-100.", "Z-55.")).0;
        assert_eq!(on_piece(&short), []);
        short.assign_tool(1, &Tool { shoulder_length: 60.0, overall_length: 60.0, ..short.defs[1].clone() });
        assert_eq!(on_piece(&short), [(14, SHANK.to_string())]);
        // La punta dedotta sporge quanto basta; una corta porta il blocco e poi la torretta sulla faccia.
        s.assign_tool(0, &Tool { cutting_length: 50.0, shoulder_length: 60.0, stickout: 60.0, overall_length: 120.0, ..s.defs[0].clone() });
        let found = on_piece(&s);
        assert!([SHANK, TURRET].iter().all(|m| found.contains(&(8, m.to_string()))), "{found:?}");
        // Una gola profonda in mezzo a una barra grossa: la torretta quadra sta 35 mm dietro la punta.
        let groove = |x: f64| turn("groove", "base-3d-lathe-flat", "D120 L120", &format!("T0303 (TRONCATORE GOLA 3MM)\nS500 M3\nG0 X124. Z-40.\nG1 X{x} F0.05\nG0 X124.\n")).1;
        assert_eq!(groove(84.0), []);
        assert!(groove(40.0).contains(&(8, TURRET.to_string())), "{:?}", groove(40.0));
    }

    /// Lavori comuni con gli utensili scritti solo nel commento: nessun urto, né del controllo della macchina né del motore, e nessun fuori corsa.
    #[test]
    fn ordinary_turning_is_clean() {
        let hole = |d: f64, z: u32| format!("T0202 (PUNTA D{d})\nS400 M3\nG0 X0. Z5.\nG1 Z-{z}. F0.2\nG0 Z5.\nG28 U0 W0\n");
        let step = "T0101 (SGROSSATORE CNMG 120408)\nS400 M3\nG0 X52. Z1.\nG90 X45. Z-24.9 F0.2\nX40.\nX35.\nX30.\nX25.\nX24.\nG28 U0 W0\nT0303 (TRONCATORE GOLA 3MM)\nS400 M3\nG0 X52. Z-25.\nG1 X20. F0.05\nG0 X52.\nG28 U0 W0\n";
        let bore = format!("{}T0404 (BARENO CCMT 09T304)\nS400 M3\nG0 X42. Z5.\nG1 Z-40. F0.2\nX41.\nG0 Z5.\n", hole(40.0, 70));
        let work = [
            ("D120 L90", bore.clone()), ("D160 L90", bore.clone()), ("D200 L90", bore),
            ("D120 L100", "T0101 (SGROSSATORE CNMG 120408)\nS400 M3\nG0 X124. Z0.\nG1 X-1.6 F0.2\nG0 Z2.\n".into()),
            ("D60 L120", "T0101 (SGROSSATORE CNMG 120408)\nS400 M3\nG0 X64. Z2.\nG90 X56. Z-75. F0.2\nX52.\n".into()),
            ("D50 L80", format!("{step}T0404 (FILETTATORE 60 GRADI)\nS400 M3\nG0 X28. Z4.\nG76 P020060 Q100 R0.05\nG76 X20.32 Z-23. P1840 Q400 F3.\n")),
            ("D80 L60", format!("{}T0606 (FILETTATORE INTERNO 60 GRADI)\nS400 M3\nG0 X35. Z5.\nG76 P020060 Q100 R0.05\nG76 X38. Z-25. P1227 Q300 F2.\nG0 Z5.\n", hole(36.0, 45))),
            ("D80 L80", format!("{}T0505 (BARENO GOLA INTERNA 3MM)\nS400 M3\nG0 X29. Z5.\nZ-20.\nG1 X36. F0.05\nG0 X29.\nZ5.\n", hole(30.0, 40))),
            ("D50 L80", format!("{}T0303 (MASCHIO M12X1.75)\nS300 M3\nG0 X0. Z8.\nG84 Z-25. R5. F1.75\nG80\n", hole(10.2, 40))),
            ("D50 L80", format!("{}T0303 (ALESATORE D12 H7)\nS300 M3\nG0 X0. Z5.\nG1 Z-30. F0.3\nG0 Z5.\n", hole(11.8, 40))),
            ("D120 L130", format!("{}T0404 (BARENO CCMT 09T304)\nS400 M3\nG0 X41. Z5.\nG1 Z-100. F0.2\nX40.\nG0 Z5.\n", hole(40.0, 115))),
            // La gola interna con il ritorno un asse per volta: la lama non si allunga fino a casa.
            ("D80 L80", format!("{}T0505 (GOLA INTERNA 3MM)\nS400 M3\nG0 X29. Z5.\nZ-20.\nG1 X36. F0.05\nG0 X29.\nZ5.\nG28 U0\nG28 W0\n", hole(30.0, 40))),
            ("D50 L80", format!("{}T0303 (MASCHIO PER FILETTARE M10)\nS300 M3\nG0 X0. Z8.\nG84 Z-25. R5. F1.5\nG80\n", hole(8.5, 40))),
            ("D60 L60", format!("{}T0404 (BARENO CCMT 060204)\nS400 M3\nG0 X21. Z2.\nG1 Z-40. F0.1\nX20.\nG0 Z5.\n", hole(20.0, 50))),
            ("D60 L80", "T0303 (TRONCATORE GOLA 3MM)\nS400 M3\nG0 X64. Z-40.\nG1 X-0.6 F0.05\nG0 X64.\n".into()),
            // Il secondo utensile scende in rapido nella gola già aperta dal primo.
            ("D60 L100", "T0303 (GOLA 4MM)\nS400 M3\nG0 X64. Z-40.\nG1 X20. F0.08\nG0 X64.\nG28 U0 W0\nT0404 (TRONCATORE 3MM)\nS400 M3\nG0 X64. Z-39.5\nG0 X22.\nG1 X-1. F0.05\nG0 X64.\n".into()),
        ];
        for m in ["base-3d-lathe-flat", "base-3d-lathe-slant-c", "base-3d-lathe-vertical"] {
            for (k, (stock, text)) in work.iter().enumerate() {
                let (mut s, found) = turn(&format!("work{k}"), m, stock, text);
                assert_eq!(found, [], "{m}\n{text}");
                let rest = events_at_the_end(&mut s);
                assert!(rest.is_empty(), "{m}: {rest:?}\n{text}");
            }
        }
    }

    /// G28 e G53 portano la torretta alla quota scritta con ogni utensile, lungo, corto o radiale, e nella pausa del cambio
    /// resta lì. Un utensile che non ci sta è un fuori corsa.
    #[test]
    fn machine_zero_is_the_turret() {
        let text = "T0101 (SGROSSATORE CNMG 120408)\nS400 M3\nG0 X64. Z2.\nG1 X56. F0.2\nG53 G0 X-20.\nG53 G0 Z-150.\nT0202 (PUNTA D12)\nS400 M3\nG0 X0. Z5.\nG1 Z-60. F0.2\nG0 Z5.\nG53 G0 X-20.\nG53 G0 Z-150.\nT0303 (PUNTA CENTRARE D3)\nS400 M3\nG0 X0. Z3.\nG1 Z-3. F0.05\nG0 Z5.\nG28 U0 W0\nT0707 (PUNTA RADIALE D8)\nG98\nM154\nM133 P3000\nG0 X66. Z-20. C0.\nG241 X20. R62. F120.\nG80\nG0 X66.\nM135\nM155\n";
        for m in ["base-3d-lathe-flat", "base-3d-lathe-slant-c", "base-3d-lathe-vertical"] {
            // La punta radiale solo dove c'è l'asse C.
            let text = if m.ends_with("-c") { text } else { &text[..text.find("T0707").unwrap()] };
            let mut s = turn("zero", m, "D60 L100", text).0;
            s.set_time(0.0);
            assert!(s.axes_now().unwrap()[..3].iter().all(|v| v.abs() < 1e-9), "{m}: {:?}", s.axes_now());
            for k in 0..s.program.moves.len() {
                let line = s.program.lines[s.program.moves[k].line].clone();
                let Some((axes, at)) = [("G28 U0 W0", ([0, 2].as_slice(), 0.0)), ("G53 G0 X-20.", (&[0], -10.0)), ("G53 G0 Z-150.", (&[2], -150.0))].iter().find(|c| c.0 == line).map(|c| c.1) else { continue };
                // Alla fine del movimento e, se segue un cambio, per tutta la pausa.
                let (end, last) = (s.program.moves[k].t1, k + 1 == s.program.moves.len());
                let pause = s.program.moves.get(k + 1).map_or(0.0, |n| n.t0 - end);
                for f in [0.0, 0.3, 0.7, 0.99] {
                    s.set_time(if last { end } else { end + pause * f });
                    let now = s.axes_now().unwrap();
                    assert!(axes.iter().all(|a| (now[*a] - at).abs() < 1e-6), "{m} {line} {f}: {now:?}");
                }
            }
            assert!(!s.issues.iter().any(|i| i.message.contains("finecorsa")), "{m}: {:?}", s.issues);
        }
        let over = |m: &str, stock: &str, text: &str| turn("over", m, stock, text).0.issues.iter().map(|i| i.message.clone()).collect::<Vec<_>>();
        assert_eq!(over("base-3d-lathe-flat", "D60 L100", "T0202 (PUNTA D12)\nS400 M3\nG0 X0. Z5.\nG1 Z-60. F0.2\nG0 Z5.\nG53 G0 X0.\nG53 G0 Z-600.\n"), ["Z oltre il finecorsa negativo di 20 mm"]);
        // Un foro da 220 in una barra da 280: lo slittone non sale abbastanza.
        assert_eq!(over("base-3d-lathe-vertical", "D150 L280", "T0202 (PUNTA D25)\nS400 M3\nG0 X0. Z5.\nG1 Z-220. F0.2\nG0 Z5.\n"), ["Z oltre il finecorsa positivo di 40 mm"; 2]);
        // Le misure tolgono 176 mm allo zero, che cade proprio su Z5: è comunque una quota del programma, e l'origine resta la sua.
        let s = turn("same", "base-3d-lathe-vertical", "D80 L260", "T0202 (PUNTA D20)\nS400 M3\nG0 X0. Z5.\nG1 Z-200. F0.15\nG0 Z5.\n").0;
        assert_eq!((s.setup.g54[2], s.table_g54().unwrap()[2]), (-181.0, -181.0));
    }

    /// G50 X Z con la torretta allo zero macchina, a una quota di G53 o ferma dov'è all'avvio: le stesse passate del programma
    /// senza G50, qualunque quota abbia, e un avviso se non torna con la G54. Con U e W, o a una quota del programma anche dopo
    /// una T, invece sposta.
    #[test]
    fn g50_keeps_the_piece() {
        let program = |g: [&str; 4], home: &str| format!("{}T0101 (SGROSSATORE CNMG 120408)\n{}S400 M3\nG0 X62. Z2.\nG1 X58. F0.2\nG1 Z-30.\nX64.\nG0 Z5.\n{home}{}T0202 (PUNTA D20)\n{}S400 M3\nG0 X0. Z5.\nG1 Z-40. F0.15\nG0 Z5.\n", g[0], g[1], g[2], g[3]);
        let (home, g53) = ("G28 U0 W0\n", "G53 G0 X-20.\nG53 G0 Z-150.\n");
        for m in ["base-3d-lathe-flat", "base-3d-lathe-slant-c", "base-3d-lathe-vertical"] {
            let run = |text: &str| {
                let mut s = turn("g50", m, "D60 L100", text).0;
                assert!(!s.reparse_if_needed(), "{m}: non converge\n{text}");
                let cuts: Vec<_> = s.program.moves.iter().filter(|m| m.kind != 0).map(|m| [m.x0, m.z0, m.x1, m.z1]).collect();
                let warned = s.program.warnings.iter().any(|w| w.message.starts_with(tm_nc::gcode::G50_KEEPS_G54));
                (cuts, s.setup.g54, s.defs.iter().map(|d| d.stickout).collect::<Vec<_>>(), warned, s)
            };
            let plain = run(&program([""; 4], home));
            // Il G50 che torna con la G54 di questa macchina: X sul diametro.
            let exact = &format!("G50 X{:.4} Z{}\n", -2.0 * plain.1[0], -plain.1[2]);
            for (g, home, warned) in [
                ([exact, "", exact, ""], home, false), (["", exact, "", exact], home, false), (["", exact, "", ""], home, false),
                (["G50 X200. Z150.\n", "", "G50 X200. Z150.\n", ""], home, true), (["", "G50 X200. Z150.\n", "", "G50 X210. Z120. S1000\n"], home, true),
                (["", "", "", "G50 X200. Z150.\n"], home, true), (["", "", "", "G50 X200. Z150.\n"], g53, true), (["", "", "", "G0 U-10. W-10.\nG50 X200. Z150.\n"], home, true),
                (["", "G50 S900\n", "", "G50 S900\n"], home, false), (["G50 X200. Z150.\n", "", "G50 X200. Z150.\n", "G50 X200. Z150.\n"], "G0 X200. Z150.\n", true),
            ] {
                let text = program(g, home);
                let s = run(&text);
                assert_eq!((&s.0, s.1, &s.2, s.3), (&plain.0, plain.1, &plain.2, warned), "{m}\n{text}");
            }
            let deep = |g: &str| run(&program(["", "", "", g], home)).4.program.stats.cut_bounds.min[2];
            assert_eq!([deep("G50 W10.\n"), deep("G0 X60. Z0.\nG50 Z10.\n")], [-50.0, -50.0], "{m}");
            // Uno spostamento di prima finisce con il G50 allo zero macchina; dopo una T a una quota del programma resta.
            let after = |moved: &str, home: &str, g: &str| run(&format!("T0101 (SGROSSATORE CNMG 120408)\nS400 M3\nG0 X62. Z2.\n{moved}{home}T0202 (PUNTA D20)\n{g}S400 M3\nG0 X0. Z5.\nG1 Z-40. F0.15\nG0 Z5.\n")).4.program.stats.cut_bounds.min[2];
            for moved in ["G50 Z12.\n", "G50 W10.\n"] {
                assert_eq!([after(moved, home, "G50 X200. Z150.\n"), after(moved, home, ""), after(moved, "G0 X200. Z150.\n", "G50 X200. Z150.\n")], [-40.0, -50.0, -50.0], "{m} {moved}");
            }
            // Dopo una T a una quota del programma: il secondo pezzo si taglia 20 mm più in là, come con il G50 prima della T.
            let part = |g: &str| {
                let piece = "S400 M3\nG0 X32. Z2.\nG1 X20. F0.2\nZ-15.\nX34.\nG0 X100. Z50.\n";
                run(&format!("T0101 (SGROSSATORE CNMG 120408)\n{piece}T0303 (TRONCATORE 3MM)\nG0 X34. Z-20.\nG1 X-1. F0.05\nG0 X34.\nG0 X100. Z50.\n{g}{piece}")).4
            };
            for g in ["T0101\nG50 X100. Z70.\n", "G50 X100. Z70.\nT0101\n"] { assert_eq!(part(g).program.stats.cut_bounds.min[2], -35.0, "{m} {g}"); }
            assert_eq!(after("", "G0 X100. Z50.\n", "G50 X100. Z45.\n"), -35.0, "{m}");
            // Se il programma misura gli utensili con il G50, quello di un utensile nuovo può essere la sua lunghezza: si dice.
            for (g, clean) in [("G50 X210. Z120.\n", false), ("G50 X200. Z150.\n", true)] {
                let s = run(&program(["", "G50 X200. Z150.\n", "", g], "G0 X200. Z150.\n")).4;
                assert_eq!(s.program.warnings.iter().all(|w| !w.skipped), clean, "{m} {g}");
            }
            // Allo zero macchina due G50 diversi per lo stesso utensile: il secondo pezzo non è al suo posto, e si dice.
            for (z, skipped) in [(190, vec![9]), (150, vec![])] {
                let s = run(&format!("G28 U0 W0\nT0101 (SGROSSATORE CNMG 120408)\nG50 X200. Z150.\nS400 M3\nG0 X62. Z2.\nG1 Z-20. F0.2\nX64.\n{home}G50 X200. Z{z}.\nT0101\nG0 X62. Z2.\nG1 Z-20. F0.2\n")).4;
                assert_eq!(s.program.warnings.iter().filter(|w| w.skipped).map(|w| w.line + 1 - 4).collect::<Vec<_>>(), skipped, "{m} {:?}", s.program.warnings);
            }
            // La G54 scritta a mano dovrebbe essere quella del G50: se non lo è l'esito non è pulito.
            for (g, clean) in [(exact.as_str(), true), ("G50 X200. Z150.\n", false)] {
                let mut s = run(&program(["", g, "", g], home)).4;
                s.set_g54(2, s.setup.g54[2]);
                assert!(events_at_the_end(&mut s).is_empty());
                assert_eq!(s.verdict().outcome == Outcome::Done, clean, "{m} {:?}", s.verdict().outcome);
            }
        }
    }

    /// Le misure dedotte seguono la barra cambiata nel setup, come alla riapertura.
    #[test]
    fn a_longer_bar_lengthens_the_tools() {
        let mut s = turn("longer", "base-3d-lathe-slant-c", "D50 L80", "T0202 (PUNTA D10)\nS400 M3\nG0 X0. Z45.\nG1 Z-20. F0.2\nG0 Z45.\n").0;
        let before = (s.defs[0].stickout, s.away(0)[2]);
        s.set_stock_mode(StockMode::Box);
        s.set_stock_value(2, 1, 40.0);
        let after = (s.defs[0].stickout, s.away(0)[2]);
        assert!(after.0 > before.0 && (after.1 - before.1 - after.0 + before.0).abs() < 1e-9, "{before:?} {after:?}");
        s.go_end();
        assert!(s.axes_now().unwrap()[2].abs() < 1e-9);
        s.resolve_tools();
        assert_eq!(s.defs[0].stickout, after.0);
    }

    /// Quello che non si sa controllare si dice, invece di dare un urto: un attacco lontano dal davanti della torretta, lo
    /// stelo di una gola frontale. Una punta radiale si avvicina di traverso anche prima del suo ciclo.
    #[test]
    fn unknown_shapes_are_declared() {
        let unsure = |s: &Session, what: &str| s.verdict().unchecked.iter().any(|u| u.starts_with(what));
        let drill = "T0202 (PUNTA D30)\nS400 M3\nG0 X0. Z5.\nG1 Z-95. F0.2\nG0 Z5.\n";
        let mut s = turn("mount", "base-3d-lathe-flat", "D80 L130", drill).0;
        assert!(!unsure(&s, "torretta o slittone") && s.away[0].1.is_some());
        s.package = s.package.take().map(|p| Arc::new(Package { axial_mount: p.axial_mount.map(|m| [m[0], m[1], 100.0]), ..(*p).clone() }));
        s.rebuild_sim();
        assert!(unsure(&s, "torretta o slittone") && s.away[0].1.is_none() && on_piece(&s).is_empty());
        // Fuori corsa e urti della torretta con quella distanza ignota lo dicono; quelli del mandrino no.
        let over = |s: &mut Session| { s.open_program("(GREZZO D80 L130)\nT0202 (PUNTA D30)\nS99999 M3\nG0 X0. Z5.\nG1 Z-600. F0.2\nG0 Z5.\n".into(), "o.nc".into(), None, None); };
        over(&mut s);
        let told = |s: &Session| s.events().iter().filter(|e| e.travel).map(|e| (e.label.starts_with('Z'), e.label.ends_with("aggiorna la macchina"))).collect::<Vec<_>>();
        assert!(s.away[0].1.is_none() && told(&s).contains(&(true, true)) && told(&s).iter().all(|t| t.0 == t.1), "{:?}", s.events());
        let (s, found) = turn("face", "base-3d-lathe-flat", "D80 L80", "T0303 (GOLA FRONTALE 4MM)\nS600 M3\nG0 X50. Z2.\nG1 Z-10. F0.05\nG0 Z2.\n");
        assert!(found.is_empty() && unsure(&s, "stelo delle gole frontali"));
        // Lo stesso senza la parola: avanza solo lungo Z dalla faccia. Una gola radiale no.
        let (s, found) = turn("face", "base-3d-lathe-flat", "D80 L80", "T0303 (GOLA 4MM)\nS600 M3\nG0 X50. Z2.\nG74 R1.\nG74 Z-10. Q3000 F0.05\nG0 Z5.\n");
        assert!(found.is_empty() && unsure(&s, "stelo delle gole frontali"));
        assert!(!unsure(&turn("face", "base-3d-lathe-flat", "D80 L80", "T0303 (GOLA 4MM)\nS600 M3\nG0 X84. Z-20.\nG1 X70. F0.05\nG0 X84.\n").0, "stelo delle gole frontali"));
        let (mut s, found) = turn("radial", "base-3d-lathe-slant-c", "D60 L120", "T0707 (PUNTA RADIALE D8)\nG98\nM154\nM133 P3000\nG0 X66. Z-20. C0.\nG241 X20. R62. F120.\nC180.\nG80\nG0 X66. Z-30. C0.\nG1 X10. F100.\nG0 X66.\nM135\nM155\n");
        assert!(found.is_empty() && events_at_the_end(&mut s).is_empty(), "{:?}", events_at_the_end(&mut s));
    }

    /// Dopo la troncatura il pezzo è caduto: la lama ci passa in mezzo senza urtarlo con lo stelo.
    #[test]
    fn a_parted_piece_is_gone() {
        for m in ["base-3d-lathe-flat", "base-3d-lathe-slant-c", "base-3d-lathe-vertical"] {
            assert_eq!(turn("part", m, "D36 L100", "T0303 (TRONCATORE GOLA 3MM)\nS500 M3\nG0 X40. Z-35.\nG1 X-0.4 F0.05\nG0 Z-20.\nG0 X40.\n").1, [], "{m}");
        }
    }

    /// Un utensile lungo che scende accanto alla tavola entra nella sella e nel basamento: il controllo li vede.
    #[test]
    fn long_tool_hits_the_fixed_parts() {
        let mut s = Session::new(temp_store("basamento"));
        s.open_program("(T1 D=10 - FRESA PIANA)\nT1 M6\nM3 S1000\nG0 X0. Y0.\nZ5.\nG1 Z-1. F500.\nX50. Y50.\nG53 G0 Z0.\nG53 G0 X0. Y250.\nG53 G0 Z-570.\nG53 G0 Z0.\n".into(), "b.nc".into(), None, None);
        s.set_machine(tm_nc::machines::BASE_MACHINES.iter().find(|m| m.id == "base-3d-vmc-4x-a").unwrap().clone(), false);
        s.assign_tool(0, &Tool { stickout: 450.0, overall_length: 500.0, ..s.defs[0].clone() });
        let t = std::time::Instant::now();
        let issues = loop {
            if let Some(i) = s.machine_check.as_ref().and_then(crate::machine_check::Check::issues) { break i; }
            assert!(t.elapsed().as_secs() < 600);
            std::thread::sleep(std::time::Duration::from_millis(20));
        };
        let hit: Vec<(usize, &str)> = issues.iter().map(|i| (i.line, i.message.rsplit(' ').next().unwrap())).collect();
        assert_eq!(hit, [(9, "saddle"), (9, "base_link")]);
    }

    /// Programmi con le sole quote macchina: il grezzo automatico segue la G54, che resta quella della macchina senza
    /// rileggere all'infinito.
    #[test]
    fn machine_moves_only_keep_the_machine_g54() {
        let mut s = Session::new(temp_store("g53"));
        for m in tm_nc::machines::BASE_MACHINES.iter().filter(|m| m.id.starts_with("base-3d-")) {
            for text in ["T1 M6\nG53 G0 Z0.\nG53 G0 X100. Y50.\nG53 G0 Z-100.\nM30\n", "T1 M6\nM3 S1000\nG53 G0 Z0.\nG53 G0 X100. Y50.\nG53 G1 X150. F500.\nG53 G1 Z-100.\nM30\n"] {
                s.open_program(text.into(), "g53.nc".into(), None, None);
                s.set_machine(m.clone(), false);
                let g = s.setup.g54;
                s.rebuild_sim();
                assert_eq!(s.setup.g54, g, "{}", m.id);
                if !is_lathe(m) { assert_eq!(g, s.machine.g54, "{}", m.id); }
            }
        }
    }

    /// G28 e G53 in Z portano il naso del mandrino alla quota macchina, con ogni lunghezza d'utensile: prima del primo M6,
    /// dopo un cambio con un utensile più lungo, senza T, e dopo aver assegnato un altro utensile. Mai un falso fuori corsa.
    #[test]
    fn machine_zero_is_the_spindle_nose() {
        let mut s = Session::new(temp_store("g28"));
        let nose = |s: &Session, k: usize| s.axes_at(s.program.moves[k].t1).unwrap()[2];
        let long = tm_nc::tools::BASE_TOOLS.iter().filter(|t| t.insert.is_none()).max_by(|a, b| tm_nc::tools::gauge_length(Some(a)).total_cmp(&tm_nc::tools::gauge_length(Some(b)))).unwrap();
        for text in [
            "(T1 D=10 - FRESA PIANA)\n(T2 D=20 - FRESA PIANA)\nG0 X0. Y0.\nG91 G28 Z0.\nG90\nT1 M6\nM3 S1000\nG0 X10. Y10.\nZ5.\nG1 Z-1. F100.\nG91 G28 Z0.\nG90\nT2 M6\nM3\nG0 X20. Y0.\nZ5.\nG53 G0 Z0.\n",
            "G91 G28 Z0.\nG90 G0 X10. Y10.\nG0 Z5.\n",
        ] {
            s.open_program(text.into(), "g28.nc".into(), None, None);
            assert_eq!(s.machine.id, DEFAULT_MACHINE_ID);
            for assigned in [false, true] {
                if assigned { for k in 0..s.program.tools.len() { s.assign_tool(k, long); } }
                assert!(s.issues.is_empty(), "{:?}", s.issues.iter().map(|i| &i.message).collect::<Vec<_>>());
                for (k, m) in s.program.moves.iter().enumerate() {
                    let line = &s.program.lines[m.line];
                    if ["G28", "G53", "G0 X20.", "G90 G0 X10."].iter().any(|c| line.contains(c)) { assert!(nose(&s, k).abs() < 1e-9, "{line}: {}", nose(&s, k)); }
                }
            }
            for k in 0..s.program.tools.len() { s.reset_tool(k); }
        }
    }

    /// M6 porta il mandrino alla quota di cambio (magazzino, o fine corsa Z) prima di cambiare: il nuovo utensile arriva sul pezzo dall'alto. Non se il
    /// programma l'ha già ritirato, e gli ingombri restano quelli del lavoro.
    #[test]
    fn tool_change_goes_up() {
        let mut s = Session::new(temp_store("change"));
        let text = |retract: &str| format!("(T1 D=10 - FRESA PIANA)\n(T2 D=20 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X0. Y0. Z5.\nG1 Z-1. F100.\nX20.\nG0 Z5.\n{retract}\nT2 M6\nS1000 M3\nG0 X30. Y0. Z5.\nG1 Z-1. F100.\n");
        s.open_program(text(""), "change.nc".into(), None, None);
        let up = s.program.moves.iter().position(|m| m.line == 9).expect("nessuna salita");
        let nose = |k: usize| s.axes_at(s.program.moves[k].t1).unwrap()[2];
        let top = s.change_z(&s.machine).unwrap();
        assert!(top == -110.0 && s.change_z(&find_machine(Some("base-vmc-3x-m"), &empty_machine_library())) == Some(0.0), "{top}");
        assert!((nose(up) - top).abs() < 1e-9 && s.program.operations[1].start_move == up + 1, "{}", nose(up));
        // La punta del secondo utensile parte dalla sua lunghezza, il naso da dov'era.
        let m = &s.program.moves[up + 1];
        assert!((m.z0 + s.setup.g54[2] + tool_gauge(&s.machine, Some(&s.defs[1])) - top).abs() < 1e-9);
        assert!(s.issues.is_empty() && s.program.stats.bounds.max[2] == 5.0, "{:?} {:?}", s.issues, s.program.stats.bounds);
        s.open_program(text("G91 G28 Z0.\nG90"), "change.nc".into(), None, None);
        assert!(s.issues.is_empty() && s.program.moves.iter().all(|m| m.line != 10), "salita doppia");
    }

    /// Il braccio di scambio lascia l'utensile vecchio nel posto del nuovo; senza braccio ognuno torna al suo posto.
    #[test]
    fn arm_swaps_the_pockets() {
        let mut s = Session::new(temp_store("arm"));
        let part = |t: u32| format!("T{t} M6\nS1000 M3\nG0 X0. Y0. Z5.\nG1 Z-1. F100.\nX20.\nG0 Z5.\n");
        let text = format!("(T1 D=10 - FRESA PIANA)\n(T2 D=20 - FRESA PIANA)\n(T7 D=8 - FRESA PIANA)\n{}", [1, 7, 2, 1].map(part).concat());
        s.open_program(text, "braccio.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-5x-ac-arm"), &empty_machine_library()), true);
        let at = |s: &Session, op: usize| {
            let (p, now) = s.pockets(op);
            ([1.0, 2.0, 7.0].map(|n| p[s.program.tools.iter().position(|t| t.hint.num == n).unwrap()]), now)
        };
        assert_eq!(s.program.operations.len(), 4);
        // T1, T2, T7: quello nel mandrino ha il posto rimasto vuoto.
        assert_eq!([0, 1, 2, 3].map(|k| at(&s, k)), [([1.0, 2.0, 7.0], 1.0), ([7.0, 2.0, 1.0], 7.0), ([7.0, 1.0, 2.0], 2.0), ([1.0, 7.0, 2.0], 7.0)]);
        s.set_machine(find_machine(Some("base-3d-5x-ac"), &empty_machine_library()), true);
        assert_eq!([0, 1, 2, 3].map(|k| at(&s, k)), [1.0, 7.0, 2.0, 1.0].map(|now| ([1.0, 2.0, 7.0], now)));
    }

    /// La salita di M6 segue la G54 e gli utensili senza rileggere il programma, con gli stessi movimenti e tempi di una
    /// lettura da capo; si rilegge solo se il programma usa la quota della salita o se la salita compare o sparisce.
    #[test]
    fn tool_change_follows_the_setup() {
        let long = tm_nc::tools::BASE_TOOLS.iter().filter(|t| t.insert.is_none()).max_by(|a, b| tm_nc::tools::gauge_length(Some(a)).total_cmp(&tm_nc::tools::gauge_length(Some(b)))).unwrap();
        let iso = |wcs: &str, after: &str| format!("(T1 D=10 - FRESA PIANA)\n(T2 D=20 - FRESA PIANA)\nT1 M6\n{wcs} S1000 M3\nG0 X0. Y0. Z5.\nG1 Z-1. F100.\nX20.\nT2 M6\nS1000 M3\n{after}\nG1 Z-1. F100.\nT1 M6\nT2 M6\nG0 X5.\nZ2.\n");
        let klartext = "0 BEGIN PGM A MM\n1 TOOL CALL 1 Z S500 F300\n2 L X+0 Y+0 Z+5 R0 FMAX M3\n3 L Z-1 F300\n4 TOOL CALL 2 Z S500 F300\n5 L X+30 R0 FMAX M3\n6 L IZ-50 FMAX\n7 L X+50 F300\n8 END PGM A MM\n".to_string();
        for (n, (text, name, reread)) in [
            (iso("G54", "G0 X30. Y0.\nZ5."), "a.nc", false),
            (iso("G55", "G0 X30. Y0. Z5."), "a.nc", false),
            (iso("G54", "G0 X30. Y0.\nG91 Z-50.\nG90"), "a.nc", true),
            (iso("G54", "G0 X30. Y0.\nG98 G81 Z-5. R2. F100.\nX40.\nG80"), "a.nc", true),
            (iso("G54", "#1=#5043\nG0 X30. Y0. Z[#1-50.]"), "a.nc", true),
            (iso("G54", "G1 X30. F500.\nG0 Z5."), "a.nc", true),
            (klartext, "a.h", true),
        ].into_iter().enumerate() {
            let mut s = Session::new(temp_store(&format!("follow{n}")));
            s.open_program(text.clone(), name.into(), None, None);
            assert_eq!(s.program.machine_moves, reread, "{text}");
            let same = |s: &mut Session, what: &str| {
                let all = |s: &Session| s.program.moves.iter().flat_map(|m| [m.x0, m.z0, m.x1, m.z1, m.len, m.feed, m.t0, m.t1]).chain([s.program.stats.total_time]).collect::<Vec<_>>();
                let got = all(s);
                let text = s.text.clone();
                s.build_program(&text, false);
                let fresh = all(s);
                assert!(got.len() == fresh.len() && got.iter().zip(&fresh).all(|(a, b)| (a - b).abs() < 1e-6), "{what}\n{text}\n{got:?}\n{fresh:?}");
            };
            same(&mut s, "apertura");
            let z = s.setup.g54[2];
            // L'ultima quota è oltre la corsa: il mandrino è già più in alto del cambio e la salita sparisce, poi torna.
            for d in [-40.0, 25.0, 2000.0, -10.0] { s.set_g54(2, z + d); same(&mut s, &format!("G54 {d}")); }
            s.set_g54(0, 12.0);
            same(&mut s, "G54 X");
            s.assign_tool(1, long);
            same(&mut s, "utensile assegnato");
            s.reset_tool(1);
            same(&mut s, "utensile tolto");
        }
    }

    /// Info · S: in G96 i giri veri al raggio della punta e la velocità di taglio, i giri dell'utensile motorizzato, «Fermo»
    /// dopo M5.
    #[test]
    fn info_shows_the_real_speed() {
        let mut s = Session::new(temp_store("speed"));
        s.set_machine(find_machine(Some("base-lathe-2x"), &empty_machine_library()), true);
        s.open_program("T0101 (SGROSSATORE CNMG 120408)\nG50 S3000\nG96 S180 M3\nG0 X51.273 Z2.\nG0 X10.\nM5\nM133 P2500\nG0 X60.\nM135\nM155\nG0 X70.\n".into(), "s.nc".into(), None, None);
        let mut at = |line: usize| { let t = s.program.moves[s.program.line_last[line] as usize].t1; s.set_time(t - 1e-9); s.info().unwrap().s };
        assert_eq!((at(3).as_str(), at(4).as_str(), at(7).as_str(), at(10).as_str()), ("1117 ↻ · 180 m/min", "3000 ↻ · 180 m/min", "2500 · motorizzato", "Fermo"));
    }

    /// Info · Compensazione: «simulata» solo se il percorso è davvero corretto, non con il raggio ignoto.
    #[test]
    fn info_tells_if_the_offset_is_applied() {
        let mut s = Session::new(temp_store("comp"));
        let mut comp = |tool: &str| {
            s.open_program(format!("0 BEGIN PGM A MM\n2 TOOL CALL 1 Z S500 F300 ;{tool}\n3 L X+0 Y+0 Z+0 R0 FMAX M3\n4 L X+10 Y+0 RL F300\n5 L X+50\n6 L Y+50 R0\n7 END PGM A MM\n"), "a.h".into(), None, None);
            let t = s.program.moves[s.program.line_last[3] as usize].t1;
            s.set_time(t - 1e-9);
            (s.info().unwrap().comp, s.program.warnings.iter().any(|w| w.message.contains("non applicata")))
        };
        assert_eq!([comp(""), comp("D=10 - FRESA PIANA")], [("G41 · non simulata".to_string(), true), ("G41 · simulata".to_string(), false)]);
    }

    /// 4 assi con modello: con A girata, anche di 180°, l'utensile che scende dentro uno staffaggio è un urto; più in alto
    /// no, né con la verifica dello staffaggio spenta.
    #[test]
    fn tilted_tool_hits_the_fixture() {
        let mut s = Session::new(temp_store("tilted"));
        s.set_machine(find_machine(Some("base-3d-vmc-4x-a"), &empty_machine_library()), true);
        let text = |a: f64, y: f64, z: f64| format!("(STOCK MIN X-10. Y-20. Z-20. MAX X60. Y20. Z20.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X30. Y{y:.1} Z100.\nG0 X31.\nG0 A{a:.1}\nG0 Z{z:.1}\nG0 Z100.\n");
        s.open_program(text(90.0, 0.0, 30.0), "tilt.nc".into(), None, None);
        // G54 sull'asse A: il pezzo gira attorno al suo asse. Con A90 il lato +Z della macchina è una faccia Y del pezzo, da una parte o dall'altra.
        let AxisKind::Rotary { center, .. } = axis(&s.machine, "A").unwrap().kind.clone() else { panic!() };
        for k in 1..3 { s.set_g54(k, s.setup.g54[k] + center[k]); }
        let boxes = [([20.0, 20.0, -20.0], [40.0, 45.0, 20.0]), ([20.0, -45.0, -20.0], [40.0, -20.0, 20.0])];
        let mut m = create_model("Blocco", merge_boxes(&boxes), ModelRole::Fixture);
        m.id = "blocco".into();
        s.commit_placement(m, None);
        let hit = |s: &mut Session| events_at_the_end(s).iter().any(|e| e.contains("utensile o portautensile contro staffaggio «Blocco»"));
        assert!(hit(&mut s));
        s.set_check("fixture", false);
        assert!(!hit(&mut s));
        s.set_check("fixture", true);
        s.set_text(text(90.0, 0.0, 60.0));
        assert!(!hit(&mut s));
        // Seconda faccia: accanto al pezzo capovolto, dentro il blocco e sopra.
        s.set_text(text(180.0, 32.0, 10.0));
        assert!(hit(&mut s));
        s.set_text(text(180.0, 32.0, 30.0));
        assert!(!hit(&mut s));
    }

    /// La chiave calcolata prima della lettura vale anche dopo, se il programma non usa origini, raggi né lunghezze: un
    /// programma normale si legge una volta sola.
    #[test]
    fn plain_program_is_read_once() {
        let s = Session::new(temp_store("once"));
        let options = |p: Option<&Program>| s.parse_options("", &s.machine, s.setup.g54, &s.setup.wcs, p);
        for text in ["T1 M6\nG0 X10. Y5. Z2.\nG1 Z-1. F100.\n", "G54 G0 X10.\nG55 X20.\n"] {
            let (o, first) = options(None);
            let p = parse_program(text, "", o);
            assert_eq!(relevant_key(first, &p), options(Some(&p)).1, "{text}");
        }
    }

    /// Torretta: ferma sulla stazione della T, gira nella pausa del cambio (1,5 s sul tornio piano).
    #[test]
    fn turret_turns_in_the_change() {
        let mut s = Session::new(temp_store("turret"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        let ops: Vec<f64> = s.program.operations.iter().map(|o| o.t0).collect();
        assert_eq!(s.program.change_time, 1.5);
        let at = |t: f64| (s.turret_station(t) * 1000.0).round() / 1000.0;
        assert_eq!((at(0.0), at(ops[1] - 2.0), at(ops[1] - 0.75), at(ops[1]), at(ops[3] + 1.0)), (1.0, 1.0, 1.5, 2.0, 4.0));
    }

    /// Un inserto della libreria assegnato a un T del tornio resta un inserto: riletto dallo store e validato.
    #[test]
    fn lathe_library_tool_is_assigned() {
        let mut s = Session::new(temp_store("lathe-lib"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        let d = tm_nc::tools::BASE_TOOLS.iter().find(|t| t.id == "base-lathe-dnmg-150608").unwrap();
        s.assign_tool(0, d);
        assert_eq!((s.program.tools[0].source.as_deref(), s.defs[0].insert.as_ref().map(|i| i.shape.as_str())), (Some("library"), Some("D")));
        // Su una fresatrice l'inserto si assegna senza fermare la simulazione.
        s.open_sample(0);
        s.assign_tool(0, d);
        assert_eq!(s.defs[0].kind, "turning");
    }

    /// Copia e setup salvati con il divisore del verticale 3D al vecchio posto: G54 del modello di oggi, di nuovo automatica.
    #[test]
    fn old_divider_setup_is_updated() {
        let base = find_machine(Some("base-3d-vmc-4x-a"), &empty_machine_library());
        let old = json!([-540.0, 0.0, -525.0]);
        let mut store = temp_store("divider-old");
        let mut lib = empty_machine_library();
        let mut copy = tm_nc::machines::copy_machine(&base, &lib.libraries[0].id);
        copy.g54 = [-540.0, 0.0, -525.0];
        lib.machines.push(copy.clone());
        store.library_write("machines", &json!(lib)).unwrap();
        let sample = SAMPLES.iter().position(|x| x.id == "four").unwrap();
        for id in [&base.id, &copy.id] {
            store.set("setups", json!({ SAMPLES[sample].file: { "machineId": id, "g54": old } }));
            let mut s = Session::new(store);
            s.open_program(SAMPLES[sample].text.clone(), SAMPLES[sample].file.into(), None, None);
            assert_eq!((&s.machine.id, s.machine.g54, s.g54_auto), (id, base.g54, true));
            store = s.store;
        }
    }

    /// Un file da tornio aperto con la fresa predefinita e uno da fresa rimasto sul tornio: la macchina non cambia da sola, il
    /// rimedio proposto toglie l'avviso.
    #[test]
    fn wrong_kind_of_machine() {
        let mut s = Session::new(temp_store("other-machine"));
        let text = |id: &str| SAMPLES.iter().find(|x| x.id == id).unwrap().text.clone();
        s.open_program(text("lathe"), "mio.nc".into(), None, None);
        for (lathe, file) in [(false, "mio.nc"), (true, "piastra.nc")] {
            if lathe { s.open_program(text("plate"), file.into(), None, None); }
            assert_eq!(is_lathe(&s.machine), lathe, "la macchina cambia solo con il collegamento");
            let (_, _, id) = s.other_machine().unwrap();
            s.set_machine(find_machine(Some(id), &s.machines), false);
            assert!(s.machine.id == id && is_lathe(&s.machine) != lathe && s.other_machine().is_none(), "{:?}", s.program.warnings);
            let b = s.stock;
            if lathe { assert_eq!((b.min, b.max), ([-65.0, -45.0, -20.0], [65.0, 45.0, 0.0])); }
            else { assert!(s.g54_auto && b.max[0] == -b.min[0] && s.bar_in_jaws() > 5.0, "{b:?}"); }
        }
    }

    /// Il confronto dal programma ai valori, con modelli costruiti a parte: una tasca 0,2 mm troppo profonda e un rilievo
    /// spianato via sulla fresa, un diametro di 0,3 mm in più sul tornio. Si annulla quando la vista non lo chiede, si rifà
    /// quando cambiano i modelli che si vedono.
    #[test]
    fn finished_part_against_the_program() {
        use manifold_rust::{linalg::Vec3 as V, manifold::Manifold};
        let block = |lo: Vec3, hi: Vec3| Manifold::cube(V::new(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]), false).translate(V::new(lo[0], lo[1], lo[2]));
        let rod = |r: f64, x: f64, y: f64, lo: f64, hi: f64| Manifold::cylinder(hi - lo, r, r, 180).translate(V::new(x, y, lo));
        let pocket = [[35.0, 30.0], [65.0, 30.0], [35.0, 50.0], [65.0, 50.0]].iter().fold(block([30.0, 30.0, -8.0], [70.0, 50.0, 5.0]).union(&block([35.0, 25.0, -8.0], [65.0, 55.0, 5.0])), |m, c| m.union(&rod(5.0, c[0], c[1], -8.0, 5.0)));
        let plate = block([0.0, 0.0, -20.0], [100.0, 80.0, 0.0]).union(&block([83.0, 63.0, -1.0], [87.0, 67.0, 2.0])).difference(&pocket).difference(&rod(4.0, 15.0, 15.0, -30.0, 5.0));
        let shaft = rod(20.0, 0.0, 0.0, -50.0, 0.0).union(&rod(30.0, 0.0, 0.0, -89.0, -50.0));
        let mesh = |m: &Manifold| { let g = m.get_mesh_gl(-1); tm_nc::models::Mesh { positions: g.vert_properties.chunks_exact(g.num_prop as usize).flat_map(|p| [p[0], p[1], p[2]]).collect(), indices: Some(g.tri_verts.clone()), normals: None, slack: None } };
        let mill = "(STOCK MIN X0 Y0 Z-20 MAX X100 Y80 Z3)\n(T1 D=50 CR=0 - FRESA A SPIANARE)\n(T2 D=10 CR=0 - FRESA PIANA)\n(T3 D=8 - PUNTA 118DEG)\nT1 M6\nS3000 M3\nG0 X-30 Y15 Z10\nG1 Z0 F800\nX130\nY45\nX-30\nY75\nX130\nG0 Z20\n(TASCA)\nT2 M6\nS8000 M3\nG0 X35 Y30 Z10\nG1 Z-8.2 F300\nX65\nY38\nX35\nY46\nX65\nY50\nX35\nY30\nX65\nY50\nG0 Z20\n(FORO)\nT3 M6\nS4000 M3\nG0 X15 Y15 Z10\nG1 Z-25 F200\nG0 Z50\nM30\n";
        let turn = "(GREZZO D60 L90)\nG21 G18 G40 G80 G99\nT101 (SGROSSATORE CNMG 120408)\nG54\nG97 S1200 M03\nG00 X64. Z0. M08\nG01 X-1.6 F0.2\nG00 X54. Z2.\nG01 Z-50.\nX62.\nG00 Z2.\nX47.\nG01 Z-50.\nX62.\nG00 Z2.\nX40.3\nG01 Z-50.\nX62.\nG00 X100. Z50.\nM30\n";
        let wait = |s: &mut Session| {
            let t = std::time::Instant::now();
            loop {
                if let Some(sim) = &s.sim { sim.request(s.time, true, false); }
                s.poll_compare(true);
                if s.compare.as_ref().is_some_and(|c| c.outcome().is_some()) { return; }
                assert!(t.elapsed().as_secs() < 600);
                std::thread::sleep(std::time::Duration::from_millis(10));
            }
        };
        let open = |file: &str, text: &str, machine: &str, part: &Manifold| {
            let mut s = Session::new(temp_store(file));
            s.open_program(text.into(), format!("{file}.nc"), None, None);
            s.set_machine(find_machine(Some(machine), &s.machines), false);
            s.commit_placement(create_model(&format!("{file}.stl"), mesh(part), ModelRole::Part), None);
            s.set_time(s.program.stats.total_time);
            s
        };
        // Le distanze dei triangoli con il centro in `at`.
        let values = |s: &Session, at: &dyn Fn(Vec3) -> bool| -> Vec<f64> {
            let o = s.compare.as_ref().unwrap().outcome().unwrap().unwrap();
            let v: Vec<f64> = o.positions.chunks_exact(3).zip(&o.distance).filter(|(t, _)| at([0, 1, 2].map(|k| f64::from(t[0][k] + t[1][k] + t[2][k]) / 3.0))).map(|(_, d)| f64::from(*d)).collect();
            assert!(v.len() > 20, "{}", v.len());
            v
        };

        let mut s = open("confronto-fresa", mill, "base-3d-vmc-3x", &plate);
        wait(&mut s);
        let o = s.compare.as_ref().unwrap().outcome().unwrap().unwrap();
        assert!(o.closed && o.least < 0.05 && o.extra == 0.0 && (o.missing - 2.0).abs() < 1e-3, "{} {} {}", o.least, o.extra, o.missing);
        assert!(values(&s, &|p| p[0] > 36.0 && p[0] < 64.0 && p[1] > 31.0 && p[1] < 49.0 && p[2] < -4.0 && p[2] > -19.0).iter().all(|d| (d + 0.2).abs() < 1e-3));
        // Pareti della tasca, foro e facce: giusti.
        assert!(values(&s, &|p| p[2] > -7.9 && p[2] < -0.1).iter().all(|d| d.abs() < o.least));
        // Senza richiesta si butta; tolto dalla vista il modello non conta più; di nuovo visibile, si rifà.
        s.poll_compare(false);
        assert!(s.compare.is_none());
        let id = s.setup.models[0].id.clone();
        s.toggle_model(&id);
        s.poll_compare(true);
        assert!(s.compare.is_none() && s.finished().next().is_none());
        s.toggle_model(&id);
        wait(&mut s);

        let mut s = open("confronto-tornio", turn, "base-3d-lathe-flat", &shaft);
        assert!(is_lathe(&s.machine));
        wait(&mut s);
        let o = s.compare.as_ref().unwrap().outcome().unwrap().unwrap();
        let turned = values(&s, &|p| p[0].hypot(p[1]) > 19.0 && p[0].hypot(p[1]) < 21.0 && p[2] > -48.0 && p[2] < -1.0);
        assert!(o.closed && turned.iter().all(|d| (d - 0.15).abs() < o.least), "{}", o.least);
        assert!(o.missing == 0.0 && o.extra < 0.6, "{} {}", o.extra, o.missing);
    }

    /// Tornio senza modello: le stesse letture e le griffe dell'autocentrante del file, senza cartella.
    #[test]
    fn lathe_without_a_model() {
        let mut s = Session::new(temp_store("lathe-plain"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        s.set_machine(find_machine(Some("base-lathe-2x"), &empty_machine_library()), true);
        assert!(s.package.is_none() && s.program.warnings.is_empty(), "{:?}", s.program.warnings);
        assert_eq!(s.jaws.len(), 3);
        // G54 automatica come con la cartella: Z0 davanti alle griffe, X sull'asse.
        assert!(s.jaw_face() < 0.0 && s.setup.g54[0] == s.machine.g54[0]);
        assert!(s.issues.is_empty(), "{:?}", s.issues.iter().map(|i| &i.message).collect::<Vec<_>>());
        // Con l'asse C (fori radiali e assiali della flangia). La flangia è un programma Haas (G241): controllo Haas.
        s.open_sample(SAMPLES.iter().position(|x| x.id == "cflange").unwrap());
        let mut haas = find_machine(Some("base-lathe-2x"), &empty_machine_library());
        haas.control = "Haas NGC".into();
        s.set_machine(haas, true);
        assert!(s.program.warnings.is_empty() && s.issues.is_empty(), "{:?} {:?}", s.program.warnings, s.issues.iter().map(|i| &i.message).collect::<Vec<_>>());
    }

    /// Le griffe girano con il pezzo: con lo zero a 10 mm dalla loro faccia la sgrossatura (fino a Z-60) ci entra, e
    /// lo vedono sia il motore (la sagoma dell'utensile) sia il controllo della macchina (la torretta).
    #[test]
    fn lathe_jaws_are_hit() {
        let mut s = Session::new(temp_store("lathe-jaws"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        assert_eq!(s.jaws.len(), 3);
        s.set_g54(2, s.machine.g54[2] + 10.0);
        assert!((s.jaw_face() + 10.0).abs() < 1e-9);
        let end = s.program.stats.total_time;
        s.set_time(end);
        let t = std::time::Instant::now();
        let issues = loop {
            s.poll_engine();
            if let Some(sim) = &s.sim { sim.request(end, true, false); }
            if s.sim.as_ref().is_some_and(StockSim::settled) && let Some(i) = s.machine_check.as_ref().and_then(Check::issues) { break i; }
            assert!(t.elapsed().as_secs() < 600);
            std::thread::sleep(std::time::Duration::from_millis(20));
        };
        let events: Vec<String> = s.events().iter().map(|e| e.label.clone()).collect();
        assert!(events.iter().any(|l| l.contains("staffaggio")), "{events:?}");
        // Un urto della macchina non è un fuori corsa.
        assert!(s.events().iter().any(|e| e.label.contains("griffe") && !e.travel));
        assert!(issues.iter().any(|i| i.message.contains("griffe")), "{issues:?}");
    }

    /// Aspetta il controllo della macchina: i suoi urti.
    fn machine_issues(s: &Session) -> Vec<MachineIssue> {
        let t = std::time::Instant::now();
        loop {
            if let Some(i) = s.machine_check.as_ref().unwrap().issues() { return i; }
            assert!(t.elapsed().as_secs() < 600);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    /// L'inserto sta nel foro fra le griffe, lo stelo le attraversa: non lo vede il motore, lo vede il controllo della macchina; con lo «Staffaggio» spento le griffe non si provano più, nemmeno contro la torretta.
    #[test]
    fn lathe_holder_hits_the_jaws() {
        let mut s = Session::new(temp_store("lathe-holder"));
        let hits = |s: &Session, tool: bool| machine_issues(s).iter().filter(|i| i.message.ends_with(" contro griffe") && i.message.contains("utensile o portautensile") == tool).count();
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        assert_eq!((s.jaw_face(), hits(&s, true)), (-85.0, 0));
        s.set_text(s.text.replace("G0 X24. Z4.", "G0 X10. Z4.\nG0 Z-90.\nG0 Z4.\nG0 X24. Z4."));
        assert!(hits(&s, true) > 0);
        while !s.sim.as_ref().unwrap().status().done { std::thread::sleep(std::time::Duration::from_millis(10)); }
        assert!(s.sim.as_ref().unwrap().collisions().iter().all(|c| c.kind != crate::stock_engine::ContactKind::Fixture), "{:?}", s.events());
        // Più vicino alle griffe anche la torretta.
        s.set_g54(2, s.machine.g54[2] - 30.0);
        assert!(hits(&s, true) > 0 && hits(&s, false) > 0, "{:?}", machine_issues(&s));
        s.set_check("fixture", false);
        assert_eq!((hits(&s, true), hits(&s, false)), (0, 0));
        // Una griffa importata e nascosta non si disegna, ma si controlla.
        s.set_check("fixture", true);
        let mut m = create_model("Griffa mia", tm_nc::models::box_mesh([25.0, -10.0, -135.0], [100.0, 10.0, -60.0]), ModelRole::Jaw);
        m.id = "griffa".into();
        s.commit_placement(m, None);
        assert_eq!(s.jaws.len(), 3);
        s.toggle_model("griffa");
        assert!(s.jaws.is_empty());
        s.setup_changed(false);
        assert!(s.jaws.is_empty() && hits(&s, true) > 0);
    }

    /// Griffe tenere su ogni tornio di base con barra piccola, media e grande: presa sul diametro, sede sul fondo della barra
    /// e 3 mm più strette sotto; il controllo degli urti prova la stessa forma. Il tipo si salva; senza il campo sono a gradini.
    #[test]
    fn soft_jaws_hold_the_bar() {
        let dir = std::env::temp_dir().join(format!("tm-store-soft-{}", std::process::id()));
        let mut s = Session::new(temp_store("soft"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        let env = |s: &Session| crate::jaws::rings(crate::jaws::model_tris(&s.jaws));
        let near = |a: f64, b: f64| (a - b).abs() < 1e-3;
        let lathes: Vec<_> = tm_nc::machines::BASE_MACHINES.iter().filter(|m| is_lathe(m) && m.package.is_some()).collect();
        assert_eq!(lathes.len(), 3);
        for m in lathes {
            s.set_machine(m.clone(), true);
            let chuck = m.chuck.unwrap();
            for r in [0.04, 0.2, 0.42].map(|k| (k * chuck.diameter).round()) {
                s.setup.stock_mode = StockMode::Box;
                s.setup.stock_box = Some(Bounds { min: [-r, -r, -100.0], max: [r, r, 1.0] });
                s.set_jaw_kind(JawKind::Stepped);
                let stepped = env(&s);
                s.set_jaw_kind(JawKind::Soft);
                let (face, what) = (s.jaw_face(), format!("{} r {r}", m.id));
                let e = env(&s);
                assert!(e != stepped && e.iter().all(|e| near(e.2, r)) && near(e[0].0, face - chuck.height) && near(e[e.len() - 1].1, face), "{what}: {e:?}");
                // Non escono dall'autocentrante (di una freccia agli spigoli) più di quelle a gradini.
                let out = |e: &[crate::jaws::Ring]| e.iter().map(|e| e.3).fold(0.0, f64::max);
                assert!(out(&e) < out(&stepped).max(chuck.diameter / 2.0 + 2.5) + 1e-3, "{what}: {} {}", out(&e), out(&stepped));
                s.set_jaw_kind(JawKind::SoftStop);
                assert!(s.stop_fits() && s.jaw_note().is_none(), "{what}");
                let e = env(&s);
                assert!(e.iter().any(|e| near(e.1, -100.0)), "{what}: {e:?}");
                assert!(e.iter().all(|e| near(e.2, if e.1 < -100.0 + 1e-3 { r - 3.0 } else { r })), "{what}: {e:?}");
                assert_eq!(s.machine_check_job(&Arc::new(s.program.clone())).unwrap()().fixtures.len(), 1, "{what}");
            }
        }
        // La barra passa oltre le griffe: niente battuta. Non ci arriva: errore.
        let g = s.setup.g54[2];
        s.set_g54(2, g - 200.0);
        assert!(s.bar_in_jaws() > s.machine.chuck.unwrap().height && !s.stop_fits());
        assert!(env(&s).iter().all(|e| near(e.2, s.stock.max[0])));
        s.set_g54(2, g + 200.0);
        assert_eq!(s.jaw_note(), Some(("Nelle griffe non c'è barra: allunga la barra o riduci la sporgenza", true)));
        s.set_g54(2, g);
        let bar = 2.0 * s.stock.max[0];
        for (d, note) in [(bar + 2.0, Some(("Le griffe non toccano la barra: riduci il Ø di presa", true))), (bar, None), (bar - 2.0, Some(("Presa su un diametro già lavorato", false)))] {
            s.set_jaw_diameter(Some(d));
            assert_eq!(s.jaw_note(), note, "{d}");
        }
        // Salvate e riaperte; un setup di prima, senza il campo, a gradini.
        let (jaws, file) = (s.jaws.clone(), s.program.name.clone());
        let open = |store: Store| { let mut s = Session::new(store); s.open_program(SAMPLES.iter().find(|x| x.id == "lathe").unwrap().text.clone(), file.clone(), None, None); s };
        let again = open(Store::open(dir.clone()));
        assert!(again.setup.jaw_kind == Some(JawKind::SoftStop) && again.jaws == jaws);
        let mut store = Store::open(dir);
        let mut old: Value = store.keyed("setups", &file).unwrap();
        assert_eq!(old.as_object_mut().unwrap().remove("jawKind"), Some(json!("softStop")));
        store.set_keyed("setups", &file, Some(old), 200);
        let again = open(store);
        assert!(again.setup.jaw_kind.is_none() && again.setup.jaw_diameter == Some(bar - 2.0) && again.jaws != jaws);
    }

    /// La barra dalle sue misure: riquadro simmetrico, sporgenza e presa dalla faccia delle griffe, G54 a mano o automatica.
    #[test]
    fn lathe_bar_by_its_sizes() {
        let mut s = Session::new(temp_store("bar"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        let bar = |s: &Session| (s.stock.min, s.stock.max);
        s.set_bar(50.0, 80.0, 1.0);
        assert_eq!(bar(&s), ([-25.0, -25.0, -79.0], [25.0, 25.0, 1.0]));
        assert!(s.g54_auto && s.setup.stock_mode == StockMode::Box && !s.off_axis());
        // Automatica: la barra più corta resta nelle griffe.
        s.set_bar(50.0, 70.0, 1.0);
        assert!(s.g54_auto && s.bar_in_jaws() >= 2.0, "{}", s.bar_in_jaws());
        s.set_bar(50.0, 80.0, 1.0);
        s.set_stickout(60.0);
        assert!(!s.g54_auto);
        assert_eq!((s.stickout(), s.jaw_face(), s.bar_in_jaws()), (60.0, s.stock.max[2] - 60.0, 20.0));
        // Cambia il sovrametallo: la barra resta dov'è nelle griffe, si sposta lo zero.
        let g = s.setup.g54[2];
        s.set_bar(50.0, 80.0, 3.0);
        assert_eq!((s.stickout(), s.jaw_face(), s.bar_in_jaws(), s.setup.g54[2]), (60.0, -57.0, 20.0, g - 2.0));
        s.set_stickout(85.0);
        assert!(s.bar_in_jaws() == -5.0 && s.jaw_note().is_some_and(|n| n.1));
        // Misure non valide: avviso, e tutto com'era.
        let before = (bar(&s), s.setup.clone(), s.version);
        for (d, l, f) in [(0.0, 80.0, 1.0), (-50.0, 80.0, 1.0), (50.0, 0.0, 1.0), (f64::NAN, 80.0, 1.0), (50.0, f64::INFINITY, 1.0), (50.0, 80.0, f64::NAN)] {
            s.toasts.clear();
            s.set_bar(d, l, f);
            assert!(s.toasts.len() == 1 && s.toasts[0].kind == ToastKind::Warning, "{d} {l} {f}");
            assert!((bar(&s), s.setup.clone(), s.version) == before, "{d} {l} {f}");
        }
        // Zero pezzo proprio sulla faccia delle griffe: alla riapertura resta scritta a mano.
        s.set_bar(50.0, 80.0, 1.0);
        s.set_stickout(1.0);
        assert_eq!(s.setup.g54, s.machine.g54);
        let lathe = s.sample.unwrap();
        s.open_sample(0);
        s.open_sample(lathe);
        assert!(!s.g54_auto && s.stickout() == 1.0, "{}", s.stickout());
        // Fuori asse solo se un setup lo ha spostato; «Automatica» lo riporta.
        s.set_g54(0, s.machine.g54[0] + 4.0);
        assert!(s.off_axis());
        s.center_on_table();
        assert!(s.g54_auto && !s.off_axis());
    }

    /// Contano solo le passate e i fori che arrivano alle due facce strette: quelli in mezzo al pezzo non tolgono presa.
    #[test]
    fn vise_grip_counts_only_cuts_at_the_jaws() {
        let mut s = Session::new(temp_store("vise-grip"));
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        let stock = "(STOCK MIN X-50. Y-35. Z-20. MAX X50. Y35. Z0.)\n";
        let drill = |y: &str| format!("(T1 D=8 - PUNTA)\nT1 M6\nS1000 M3\nG0 X0. Y0.\nZ2.\nG1 Z-15. F100.\nG0 Z2.\nX30. Y{y}\nG1 Z-15.\nG0 Z50.\n");
        let plunge = "(T1 D=16 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X0. Y-35. Z2.\nG1 Z-16. F100.\nG0 Z50.\n";
        let pocket = "(T1 D=12 - FRESA PIANA)\nT1 M6\nS3500 M3\nG0 X0. Y0. Z10.\nG1 Z1. F800.\nG3 X0. Y0. Z-10. I6. J0. F400.\nG3 X0. Y0. Z-20.5 I6. J0.\nG1 X20. F800.\nY12.\nX-20.\nY-12.\nX20.\nY0.\nX0.\nG0 Z50.\n";
        for (what, text, grip) in [
            // Senza misure il grezzo finisce a filo dei fori, e il suo fondo è 4 mm sotto.
            ("fori a filo", drill("20."), 3.0), ("fori in mezzo", format!("{stock}{}", drill("20.")), 10.0),
            ("tuffo sul bordo", format!("{stock}{plunge}"), 3.0), ("tasca passante", format!("{stock}{pocket}"), 10.0),
        ] {
            s.open_program(text, format!("{what}.nc"), None, None);
            s.add_vise();
            let shape = s.setup.models[0].shape.unwrap();
            let Shape::Vise { grip: found, .. } = shape;
            assert_eq!((found, s.vise_warning(shape)), (grip, None), "{what}");
            assert_eq!(events_at_the_end(&mut s), Vec::<String>::new(), "{what}");
        }
        // Presa già al minimo: il rimedio è solo il grezzo.
        s.open_program(format!("{stock}{}", plunge.replace("Z-16.", "Z-19.")), "basso.nc".into(), None, None);
        s.add_vise();
        let warning = |grip| s.vise_warning(Shape::Vise { axis: ViseAxis::Y, grip, rise: 10.0 }).unwrap();
        assert!(warning(1.0).ends_with("abbassa il fondo del grezzo"), "{}", warning(1.0));
    }

    /// La G54 a mano resta, ma la morsa pronta non finisce nella tavola: si alza la sola Z, anche cambiando il rialzo.
    #[test]
    fn ready_vise_lifts_a_manual_origin() {
        let mut s = Session::new(temp_store("vise-manual"));
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        s.open_program("(STOCK MIN X-50. Y-30. Z-25. MAX X50. Y30. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS3000 M3\nG0 X0. Y0. Z10.\nG1 Z-5. F500.\nX20.\nG0 Z50.\n".into(), "mano.nc".into(), None, None);
        let x = s.setup.g54[0] + 10.0;
        s.set_g54(0, x);
        s.add_vise();
        let mut m = s.setup.models[0].clone();
        let higher = Shape::Vise { axis: ViseAxis::Y, grip: 10.0, rise: 25.0 };
        (m.shape, m.mesh) = (Some(higher), higher.mesh(&s.stock));
        for _ in 0..2 {
            assert_eq!(machine_issues(&s).iter().map(|i| i.message.clone()).collect::<Vec<_>>(), Vec::<String>::new());
            assert!(!s.g54_auto && s.setup.g54[0] == x && s.setup.g54[2] == s.table_g54().unwrap()[2]);
            s.commit_placement(m.clone(), Some(ModelRole::Fixture));
        }
        // Più in alto di così l'ha messa l'utente: non si tocca.
        let z = s.setup.g54[2] + 40.0;
        s.set_g54(2, z);
        s.commit_placement(m, Some(ModelRole::Fixture));
        assert_eq!(s.setup.g54[2], z);
        // Una seconda morsa sullo stesso pezzo si aggiunge, ma lo si dice.
        assert!(s.toasts.iter().all(|t| t.kind == ToastKind::Info));
        s.commit_placement(create_model("Morsa mia", tm_nc::models::box_mesh([0.1; 3], [10.0; 3]), ModelRole::Fixture), None);
        s.remove_model(&s.setup.models[0].id.clone());
        s.add_vise();
        assert!(s.setup.models.len() == 2 && s.toasts.last().is_some_and(|t| t.kind == ToastKind::Warning));
    }

    /// Sul cubo dell'orizzontale la vite verso il basso arriverebbe nel pallet: i pezzi alti si stringono di fianco.
    #[test]
    fn ready_vise_fits_the_horizontal_machine() {
        let mut s = Session::new(temp_store("vise-hmc"));
        s.set_machine(find_machine(Some("base-3d-hmc-4x-b"), &empty_machine_library()), true);
        for (x, y) in [(100, 60), (320, 200), (320, 220), (400, 200), (400, 250), (300, 300), (400, 300)] {
            s.open_program(format!("(STOCK MIN X0 Y0 Z-30 MAX X{x} Y{y} Z0)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS3000 M3\nG0 X50. Y30. Z10.\nG1 Z-5. F500.\nX60.\nG0 Z50.\n"), format!("{x}x{y}.nc"), None, None);
            s.add_vise();
            assert_eq!(machine_issues(&s).iter().map(|i| i.message.clone()).collect::<Vec<_>>(), Vec::<String>::new(), "{x}×{y}");
        }
    }

    /// G54 su un punto fuori asse di un modello: sul tornio si sposta la sola Z, il diametro della barra non cambia.
    #[test]
    fn lathe_origin_keeps_the_bar_on_the_axis() {
        let mut s = Session::new(temp_store("lathe-origin"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        s.add_vise();
        s.set_machine(find_machine(Some("base-3d-lathe-flat"), &empty_machine_library()), true);
        s.commit_placement(create_model("staffa", tm_nc::models::box_mesh([30.0, 40.0, -10.0], [80.0, 90.0, 5.0]), ModelRole::Fixture), None);
        for mode in [StockMode::Auto, StockMode::Box] {
            s.set_stock_mode(mode);
            for id in s.setup.models.iter().map(|m| m.id.clone()).collect::<Vec<_>>() {
                s.apply_origin("G54", &id, 0, 0, 2);
                assert_eq!((s.stock.min[0], s.stock.max[0], s.stock.max[1]), (-25.0, 25.0, 25.0), "{mode:?}");
            }
        }
        let staffa = s.setup.models.iter().find(|m| m.shape.is_none()).unwrap();
        assert_eq!(model_bounds(&staffa.mesh, &staffa.transform, true).max, [80.0, 90.0, 0.0]);
    }

    /// G54 su un punto cliccato: con il solo grezzo automatico quel punto va a zero, con uno staffaggio importato si
    /// sposta tutto insieme; sul tornio la barra resta sull'asse, anche per le altre origini.
    #[test]
    fn origin_on_a_clicked_point() {
        let mut s = Session::new(temp_store("origine-cliccata"));
        s.open_program("G21 G90\nT1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 Z-6 F500\nG1 X40 Y20\nG0 Z50\n".into(), "zero.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        for fixture in [false, true] {
            if fixture { s.commit_placement(create_model("staffa", tm_nc::models::box_mesh([60.0, 0.0, -10.0], [80.0, 20.0, 5.0]), ModelRole::Fixture), None); }
            s.set_stock_mode(StockMode::Auto);
            let (stock, p) = (s.stock, [s.stock.max[0], s.stock.min[1], s.stock.max[2]]);
            let staffa = |s: &Session| s.setup.models.first().map(|m| model_bounds(&m.mesh, &m.transform, true).min);
            let before = staffa(&s);
            s.set_origin("G54", p, true);
            assert_eq!(s.setup.stock_mode, StockMode::Box);
            for k in 0..3 {
                assert!((s.stock.min[k] - stock.min[k] + p[k]).abs() < 1e-3 && (s.stock.max[k] - stock.max[k] + p[k]).abs() < 1e-3);
                if let Some((a, b)) = before.zip(staffa(&s)) { assert!((b[k] - a[k] + p[k]).abs() < 1e-3); }
            }
        }
        s.set_origin("G55", [1.5, 2.5, -3.5], true);
        assert_eq!(s.setup.wcs["G55"], [1.5, 2.5, -3.5]);
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        s.set_wcs_value("G55", 0, 0.0);
        let bar = s.stock;
        s.set_origin("G55", [25.0, 3.0, -7.0], true);
        assert_eq!((s.setup.wcs["G55"], s.stock), ([0.0, 0.0, -7.0], bar));
        s.set_origin("G54", [25.0, 3.0, -7.0], true);
        assert_eq!((s.stock.min, s.stock.max), ([bar.min[0], bar.min[1], bar.min[2] + 7.0], [bar.max[0], bar.max[1], bar.max[2] + 7.0]));
    }

    /// G54 su un punto con la posizione del pezzo messa a mano: il grezzo resta fermo sulla tavola e la barra nelle griffe.
    #[test]
    fn origin_keeps_a_hand_placed_piece_still() {
        let mut s = Session::new(temp_store("origine-a-mano"));
        s.open_program("G21 G90\nT1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 Z-6 F500\nG1 X40 Y20\nG0 Z50\n".into(), "zero.nc".into(), None, None);
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        s.commit_placement(create_model("staffa", tm_nc::models::box_mesh([60.0, 0.0, -10.0], [80.0, 20.0, 5.0]), ModelRole::Fixture), None);
        s.set_g54(0, 100.0);
        let on_table = |s: &Session| {
            let staffa = model_bounds(&s.setup.models[0].mesh, &s.setup.models[0].transform, true).min;
            [s.stock.min, staffa].map(|m| [0, 1, 2].map(|k| ((s.setup.g54[k] + m[k]) * 1e3).round()))
        };
        let (before, id) = (on_table(&s), s.setup.models[0].id.clone());
        // Da modello con il grezzo automatico: questo resta sul programma, si spostano solo i modelli.
        s.apply_origin("G54", &id, 0, 0, 2);
        assert_eq!((on_table(&s)[0], s.setup.stock_mode), (before[0], StockMode::Auto));
        let before = on_table(&s);
        s.set_origin("G54", [s.stock.max[0], s.stock.min[1], -2.5], true);
        assert_eq!((on_table(&s), s.stock.max[0], s.setup.stock_mode), (before, 0.0, StockMode::Box));
        // Con il riquadro si sposta tutto anche da modello.
        s.apply_origin("G54", &id, 2, 2, 0);
        assert_eq!(on_table(&s), before);

        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        s.set_stickout(85.0);
        let (out, held) = (s.stickout(), s.bar_in_jaws());
        for z in [s.stock.max[2] - 10.0, -80.0] {
            s.set_origin("G54", [5.0, 3.0, z], true);
            assert!((s.stickout() - out).abs() < 1e-6 && (s.bar_in_jaws() - held).abs() < 1e-6 && !s.off_axis(), "{z}: {} {}", s.stickout(), s.bar_in_jaws());
        }
    }

    /// Barra senza misure nel programma: il diametro è la X più grande, senza il raggio dell'utensile, e le griffe ne
    /// tengono 20 mm; l'accostamento a quel diametro non è un urto.
    #[test]
    fn lathe_bar_without_sizes() {
        let mut s = Session::new(temp_store("bar-auto"));
        for id in ["base-3d-lathe-flat", "base-3d-lathe-slant-c"] {
            s.set_machine(find_machine(Some(id), &empty_machine_library()), true);
            for x in ["54.", "55."] {
                s.open_program(format!("O2001 (ALBERO)\nG21 G40 G99\nT0101 (SGROSSATORE CNMG 120408)\nG50 S2500\nG96 S200 M3\nG0 X{x} Z0.\nG1 X-1. F0.2\nG0 X46. Z2.\nG1 Z-45. F0.3\nX{x}\nG0 Z2.\nG0 X100. Z100.\nM30\n"), format!("{id}{x}nc"), None, None);
                assert_eq!((2.0 * s.stock.max[0], s.bar_in_jaws()), (x.trim_end_matches('.').parse().unwrap(), 20.0), "{id}");
                assert_eq!(events_at_the_end(&mut s), Vec::<String>::new(), "{id}");
            }
        }
        // Gli esempi con le misure scritte hanno una presa buona (sotto 5 mm l'ispettore la segna in rosso).
        for i in 0..SAMPLES.len() {
            s.open_sample(i);
            assert!(!is_lathe(&s.machine) || s.bar_in_jaws() >= 5.0, "{}: {}", SAMPLES[i].id, s.bar_in_jaws());
        }
        s.set_machine(find_machine(Some("base-3d-lathe-flat"), &empty_machine_library()), true);
        // Una punta sull'asse toglie il suo diametro.
        s.open_program("T0202 (PUNTA D12)\nG97 S1000 M3\nG0 X0. Z2.\nG1 Z-20. F0.1\nG0 Z50.\nM30\n".into(), "foro.nc".into(), None, None);
        assert_eq!(s.stock.max[0], 6.0);
    }

    /// Mandrino fermo con l'asse C: contano le griffe dove sono, non l'anello che spazzano. Una punta fra due griffe passa,
    /// girata di 60° no.
    #[test]
    fn still_jaws_leave_room_between() {
        let mut s = Session::new(temp_store("still-jaws"));
        let sample = SAMPLES.iter().position(|x| x.id == "cflange").unwrap();
        let hit = [30.0, -30.0, 90.0, 150.0].map(|c| {
            s.open_sample(sample);
            assert_eq!(s.jaw_face(), -65.0);
            s.set_text(s.text.replacen("C270.\nG80\n", &format!("C270.\nG80\nG0 X84. C{c:.1}\nG0 Z-75.\nG0 Z5.\n"), 1));
            machine_issues(&s).iter().any(|i| i.message.contains("portautensile contro griffe"))
        });
        assert_eq!(hit, [false, true, true, false]);
    }

    /// Il quarto asse su un verticale con divisore: Y0 Z0 del programma sull'asse A, la barra presa fra le griffe; l'esempio
    /// a cinque assi portato su una macchina con modello resta in automatico anche alla riapertura.
    #[test]
    fn automatic_origin_follows_the_machine() {
        let machine = |id: &str| tm_nc::machines::BASE_MACHINES.iter().find(|m| m.id == id).unwrap().clone();
        let mut s = Session::new(temp_store("divider"));
        let open = |s: &mut Session, id: &str| s.open_sample(SAMPLES.iter().position(|x| x.id == id).unwrap());
        open(&mut s, "four");
        s.set_machine(machine("base-3d-vmc-4x-a"), false);
        assert!(s.g54_auto && s.on_divider());
        let (g, table) = (s.setup.g54, s.machine.g54);
        assert_eq!([g[1], g[2]], [table[1], table[2]]);
        let face = table[0] - g[0];
        assert!(face >= s.stock.min[0] + 2.0 && face <= s.stock.min[0] + 20.0, "{face} {:?}", s.stock);
        open(&mut s, "five");
        s.set_machine(machine("base-3d-5x-ac"), false);
        assert!(s.g54_auto);
        let g = s.setup.g54;
        open(&mut s, "plate");
        open(&mut s, "five");
        assert!(s.machine.id == "base-3d-5x-ac" && s.g54_auto && s.setup.g54 == g, "{} {:?} {g:?}", s.machine.id, s.setup.g54);
    }

    /// Gli esempi si aprono su macchine con il modello 3D e non segnalano urti, fuori corsa o rapidi nel materiale.
    #[test]
    fn samples_run_clean_on_their_machines() {
        // Un filo per esempio: il calcolo del grezzo di ognuno è indipendente.
        let light = |i: &usize| SAMPLES[*i].setup.as_ref().is_none_or(|p| p.precision == 0.0); // la girante: `impeller_runs_clean`
        let runs: Vec<_> = (0..SAMPLES.len()).filter(light).map(|i| std::thread::spawn(move || {
            let id = SAMPLES[i].id;
            let mut s = Session::new(temp_store(&format!("clean-{id}")));
            s.open_sample(i);
            assert!(s.package.is_some(), "{id}: macchina senza modello");
            let end = s.program.stats.total_time;
            s.set_time(end);
            let t = std::time::Instant::now();
            loop {
                s.poll_engine();
                if let Some(sim) = &s.sim { sim.request(end, true, false); }
                if s.sim.as_ref().is_some_and(StockSim::settled) && s.machine_check.as_ref().is_none_or(|c| c.issues().is_some()) { break; }
                assert!(t.elapsed().as_secs() < 600, "{id}: troppo lento");
                std::thread::sleep(std::time::Duration::from_millis(20));
            }
            eprintln!("{id}: {:.1} s", t.elapsed().as_secs_f64());
            // La piastra fora apposta fin dentro i paralleli.
            s.events().iter().filter(|e| !(id == "plate" && e.label.contains("staffaggio"))).map(|e| format!("{id}: {} · {}", e.label, e.detail)).collect::<Vec<_>>()
        })).collect();
        let bad: Vec<String> = runs.into_iter().flat_map(|r| r.join().unwrap()).collect();
        assert!(bad.is_empty(), "{}", bad.join("\n"));
    }

    /// Tornio in riproduzione: si disegna al tempo del grezzo mostrato, mai oltre il tempo della riproduzione.
    #[test]
    fn lathe_view_follows_the_shown_stock() {
        let mut s = Session::new(temp_store("view-time"));
        s.open_sample(SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        s.set_time(10.0);
        let t = std::time::Instant::now();
        while !s.sim.as_ref().is_some_and(|x| { x.request(10.0, true, false); x.settled() }) { s.poll_engine(); assert!(t.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(10)); }
        s.set_time(12.0);
        assert_eq!(s.view_time(), 12.0);
        s.play(true);
        assert_eq!(s.view_time(), 10.0);
        s.set_time(5.0);
        assert_eq!(s.view_time(), 5.0);
    }

    /// Un pezzo di programma non simulato non dà un esito verde; un avviso su come si è letto sì, e così tutti gli esempi.
    #[test]
    fn skipped_parts_are_not_a_clean_result() {
        let mut s = Session::new(temp_store("skipped"));
        let mut why = |text: &str, name: &str| {
            s.open_program(format!("(STOCK MIN X-10 Y-10 Z-20 MAX X60 Y60 Z0)\n(T1 D=8 - FRESA)\nT1 M6\nS2000 M3\nG0 X0. Y0. Z20.\nG1 Z2.\n{text}G0 Z100.\nM30\n"), name.into(), None, None);
            events_at_the_end(&mut s);
            match s.verdict().outcome { Outcome::Done => None, Outcome::Incomplete(w) => Some(w), o => panic!("{o:?}") }
        };
        // Avanzamento non definito: si dice, ma il percorso c'è tutto.
        assert_eq!(why("", "a.nc"), None);
        let w = why("M98 P9100\nG150 X50. Y50. Z-10.\n", "a.nc").unwrap();
        assert!(w.contains("riga 7: Sottoprogramma O9100") && w.ends_with("altri avvisi: 1)"), "{w}");
        for (text, name) in [("G47 P0 X10. Y10. (TESTO)\n", "a.nc"), ("G1 X[1+\n", "a.nc"), ("N10 G0 X5.\nX0.\nGOTO 10\n", "a.nc")] { assert!(why(text, name).is_some(), "{text}"); }
        // Quello che non cambia il percorso non toglie il verde, e i limiti di zona non sono un movimento.
        let heid = |b: &str| (format!("0 BEGIN PGM A MM\n1 BLK FORM 0.1 Z X-10 Y-10 Z-20\n2 BLK FORM 0.2 X+60 Y+60 Z+0\n3 TOOL CALL 1 Z S2000 F500 ; FRESA D8\n4 L X+0 Y+0 Z+20 R0 FMAX M3\n{b}20 L Z+2 F500\n21 L X+40\n22 L Z+100 R0 FMAX M30\n23 END PGM A MM\n"), "a.h");
        let siem = |b: &str| (format!("WORKPIECE(,\"\",,\"BOX\",112,0,-20,-80,-10,-10,60,60)\nT1 D1 M6 ; FRESA D8\nG17 G90 G54 G71\nS2000 M3\nG0 X0 Y0 Z20\n{b}G1 Z2 F500\nG1 X40\nG0 Z100\nM30\n"), "a.mpf");
        let iso = |b: &str| (format!("(STOCK MIN X-10 Y-10 Z-20 MAX X60 Y60 Z0)\n(T1 D=8 - FRESA)\nT1 M6\nS2000 M3\nG0 X0. Y0. Z20.\n{b}G1 Z2. F500\nX40.\nG0 Z100.\nM30\n"), "a.nc");
        let mut open = |(text, name): (String, &str)| {
            s.open_program(text, name.into(), None, None);
            events_at_the_end(&mut s);
            (s.verdict().outcome, s.program.moves.len(), s.program.spindle_events.len(), s.program.warnings.iter().map(|w| w.message.clone()).collect::<Vec<_>>())
        };
        for (plain, good) in [
            (heid(""), vec![heid("5 ; SGROSSATURA CONTORNO\n6\n7 * - FINITURA\n12 ; PASSATA\n"), heid("5 CYCL DEF 32.0 TOLLERANZA\n6 CYCL DEF 32.1 T0.01\n7 CYCL DEF 32.2 HSC-MODE:1 TA0.5\n"), heid("5 PLANE SPATIAL SPA+0 SPB+0 SPC+0 TURN FMAX\n6 PLANE RESET STAY\n")]),
            (siem(""), vec![siem("GROUP_BEGIN(0,\"TASCA (1)\",0,0)\nGROUP_END(0,0)\n"), siem("CYCLE832(0.01,_ROUGH,1)\nMSG(\"X=\"<<R1)\nCYCLE832()\n"), siem("DYNNORM\nDYNSEMIFIN\nDYNROUGH\nDYNFINISH\nDYNPREC\n"), siem("G25 S100\nG26 S5000\nG25 X-100 Y-100 Z-100\nG26 X200 Y200 Z300\nWALIMON\n")]),
            (iso(""), vec![iso("G22 X100. Y100. Z50. I-100. J-100. K-100.\nG23\n"), iso("G97\nG25\nG26\nG96\nG97\n"), iso("G68.2 X0 Y0 Z0 I0 J0 K0\nG53.1\nG69\n")]),
        ] {
            let plain = open(plain);
            assert!(plain.0 == Outcome::Done, "{plain:?}");
            for t in good { let text = t.0.clone(); assert_eq!(open(t), plain, "{text}"); }
        }
        // G23 non ha quote: quelle del suo blocco sono il movimento. Con G25 e G26 sono limiti, e un G0 insieme si perde.
        assert_eq!(open(iso("G90 G23 G0 X30. Y30.\n")), open(iso("G90 G0 X30. Y30.\n")));
        assert!(matches!(open(siem("G26 S3000 G0 X30 Y30\n")).0, Outcome::Incomplete(_)));
        // Una tavola che ruota solo attorno ad A orienta l'utensile attorno a X, non a Y.
        for (angles, clean) in [("SPA+20 SPB+0", true), ("SPA+20 SPB+0.001", true), ("SPA+0 SPB+20", false), ("SPA+20 SPB+1", false)] {
            let mut s = Session::new(temp_store("tilt"));
            s.open_program(heid(&format!("5 PLANE SPATIAL {angles} SPC+0 TURN MB MAX FMAX\n6 PLANE RESET STAY\n")).0, "a.h".into(), None, None);
            s.set_machine(find_machine(Some("base-3d-vmc-4x-a"), &empty_machine_library()), true);
            assert_eq!(s.program.warnings.iter().all(|w| !w.skipped), clean, "{angles} {:?}", s.program.warnings);
            assert_eq!(s.program.moves.iter().any(|m| (m.rot[0].abs() - 20.0).abs() < 0.01), clean, "{angles}");
        }
        // Il percorso simulato non è quello scritto: non è un esito pulito.
        for t in [heid("5 PLANE SPATIAL SPA+20 SPB+0 SPC+0 TURN MB MAX FMAX\n6 PLANE RESET STAY\n"), heid("5 L Z-2 F500\n6 L X+10 Y+10 RL\n7 L X+20\n8 CR X+20 Y+14 R+2 DR+\n9 L X+0\n10 L Y+30 R0\n"), heid("5 L Z+2 F500\n6 L X+10\n7 RND R2\n8 CR X+20 Y+10 R+10 DR+\n"), siem("CYCLE800(1,\"\",0,57,0,0,0,20,0,0,0,0,0,1)\nCYCLE800()\n"), iso("G68.2 X0 Y0 Z0 I0 J20. K0\nG53.1\nG69\n")] {
            let text = t.0.clone();
            assert!(matches!(open(t).0, Outcome::Incomplete(_)), "{text}");
        }
        for text in ["G0 X50. Z2.\nG1 Z-20. F0.2\nG1 X58. C2.\nZ-30.\nX64.\n", "G0 X62. Z2.\nG71 U2. R0.5\nG71 P100 Q200 U0.4 W0.1 F0.25\nN100 G0 X50.\nG1 Z-10. F0.1\nX40. Z-20.\nZ-30.\nN200 X62. Z-40.\n"] {
            let mut s = turn("skipped", "base-3d-lathe-flat", "D60 L80", &format!("T0101 (SGROSSATORE DNMG 110404)\nS400 M3\n{text}")).0;
            events_at_the_end(&mut s);
            assert!(matches!(s.verdict().outcome, Outcome::Incomplete(_)), "{text}");
        }
        s.open_program("(SOLO COMMENTI)\n".into(), "c.nc".into(), None, None);
        assert!(s.verdict().outcome == Outcome::Empty && !s.blank());
        for i in 0..SAMPLES.len() {
            s.open_sample(i);
            assert!(s.program.warnings.iter().all(|w| !w.skipped), "{}: {:?}", s.file_name, s.program.warnings);
        }
    }

    /// Una lettura fermata per troppi movimenti non fa partire grezzo e controlli, e l'esito lo dice.
    #[test]
    fn a_cut_program_is_not_checked() {
        let mut s = Session::new(temp_store("cut"));
        s.open_sample(0);
        assert!(s.sim.is_some() && s.machine_check.is_some());
        s.program.warnings.push(Warning { line: 6, message: format!("{}: simulati i primi", tm_nc::gcode::TOO_LONG), count: 1, skipped: true });
        s.rebuild_sim();
        assert!(s.sim.is_none() && s.machine_check.is_none() && !s.busy());
        let v = s.verdict();
        assert!(v.checked.is_empty() && matches!(&v.outcome, Outcome::Incomplete(w) if w.contains("riga 7")), "{:?}", v.outcome);
    }

    /// Quote in millesimi scritte senza punto: lo si dice, una volta, con la riga. Un programma normale no.
    #[test]
    fn a_huge_path_is_told() {
        for (text, machine, line) in [("T1 M6\nS2000 M3\nG0 X0 Y0 Z50000\nG1 Z-2000 F500000\nX80000\nM30\n", DEFAULT_MACHINE_ID, 5), ("T0101\nS500 M3\nG0 X62000 Z2000\nG1 Z-30000 F200\nM30\n", "base-3d-lathe-flat", 3)] {
            let mut s = Session::new(temp_store("huge"));
            s.open_program(text.into(), "h.nc".into(), None, None);
            s.set_machine(find_machine(Some(machine), &empty_machine_library()), true);
            s.setup_changed(true);
            let found: Vec<_> = s.program.warnings.iter().filter(|w| w.message.contains("quote senza punto decimale?")).map(|w| w.line + 1).collect();
            assert_eq!(found, [line], "{:?}", s.program.warnings);
        }
        // Il Klartext è sempre in millimetri: niente consiglio sul punto decimale.
        let mut s = Session::new(temp_store("huge"));
        s.open_program("0 BEGIN PGM A MM\n1 TOOL CALL 1 Z S2000 F500\n2 L X+0 Y+0 Z+50 R0 FMAX M3\n3 L X+20000\n4 END PGM A MM\n".into(), "h.h".into(), None, None);
        assert!(s.program.warnings.iter().any(|w| w.message.ends_with("controlla le quote")) && s.program.warnings.iter().all(|w| !w.message.contains("punto")), "{:?}", s.program.warnings);
        for i in 0..SAMPLES.len() {
            let mut s = Session::new(temp_store("huge"));
            s.open_sample(i);
            assert!(s.oversize().is_none(), "{}", SAMPLES[i].id);
        }
    }

    /// Un urto che può venire dalla lunghezza dedotta dice di assegnare l'utensile vero; con l'utensile assegnato no.
    #[test]
    fn a_guessed_length_is_told() {
        let mut s = turn("guessed", "base-3d-lathe-slant-c", "D80 L260", "T0202 (PUNTA D20)\nS400 M3\nG0 X0. Z5.\nG1 Z-200. F0.15\nG0 Z5.\n").0;
        let labels = |s: &mut Session| { events_at_the_end(s); s.events().into_iter().filter(|e| e.label.starts_with("Rapido")).map(|e| e.label).collect::<Vec<_>>() };
        let found = labels(&mut s);
        assert!(!found.is_empty() && found.iter().all(|l| l.ends_with("assegna l’utensile vero")), "{found:?}");
        s.assign_tool(0, &s.defs[0].clone());
        let found = labels(&mut s);
        assert!(!found.is_empty() && found.iter().all(|l| l == "Rapido nel materiale"), "{found:?}");
        // Lo sgrossatore che affonda in mezzo alla barra urta per il programma, non per la lunghezza.
        let mut s = turn("plunge", "base-3d-lathe-slant-c", "D60 L120", "T0101 (SGROSSATORE CNMG 120408)\nS500 M3\nG0 X64. Z-50.\nG1 X40. F0.1\nG0 X64.\n").0;
        events_at_the_end(&mut s);
        assert!(s.events().iter().any(|e| e.label == SHANK) && s.events().iter().all(|e| !e.label.contains("dedotta")), "{:?}", s.events());
        // Un rapido scritto nel pezzo è del programma, non della lunghezza: anche arrivandoci da casa.
        for path in ["G0 X0. Z5.\nG0 Z-20.\nG0 Z5.\n", "G0 X0. Z-20.\nG1 Z-40. F0.15\nG0 Z5.\n"] {
            let mut s = turn("written", "base-3d-lathe-slant-c", "D60 L100", &format!("T0202 (PUNTA D20)\nS400 M3\n{path}")).0;
            let found = labels(&mut s);
            assert!(!found.is_empty() && found.iter().all(|l| l == "Rapido nel materiale"), "{found:?}");
        }
    }

    /// Modificato, rimesso com'era, modificato di nuovo e salvato.
    #[test]
    fn dirty_follows_the_text() {
        let mut s = Session::new(temp_store("dirty"));
        s.open_program("G0 X1\n".into(), "a.nc".into(), None, None);
        let mut dirty = |text: &str| { s.set_text(text.into()); s.dirty() };
        assert_eq!([dirty("G0 X1\n"), dirty("G0 X2\n"), dirty("G0 X1\n"), dirty("G0 X3\n")], [false, true, false, true]);
        s.saved_as("/x/a.nc".into());
        assert!(!s.dirty());
    }

    /// Lettura nel thread: il testo è subito quello nuovo, il programma resta quello di prima e l'esito «in corso»; poi è
    /// come `set_text`. Setup e opzioni cambiati a metà valgono per il programma nuovo, e un Play premuto intanto resta.
    #[test]
    fn text_is_read_in_a_thread() {
        let text = |x: u32| format!("(STOCK MIN X0. Y0. Z-10. MAX X50. Y50. Z0.)\n(T1 D=10 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-20. Y0. Z5.\nG1 Z-1. F1000.\nX{x}.\n/X90.\nG0 Z50.\n");
        let end = |s: &Session| s.program.moves.iter().map(|m| m.x1).fold(0.0, f64::max);
        let mut s = Session::new(temp_store("reading"));
        s.open_program(text(60), "l.nc".into(), None, None);
        s.read_text(text(70));
        assert!(s.text == text(70) && s.dirty() && s.busy() && s.verdict().outcome == Outcome::Running(0));
        assert_eq!(end(&s), 90.0);
        s.play(true);
        s.tick(0.1, 1.0, StopOn::events(false));
        assert_eq!(s.time, 0.0, "il programma di prima non avanza");
        while s.poll_reading() { std::thread::sleep(std::time::Duration::from_millis(1)); }
        assert!(s.playing && s.program.lines[6].contains("X70"));
        // Opzioni cambiate a metà: la lettura partita con quelle di prima non vale.
        s.read_text(text(80));
        s.set_reading(Reading { block_skip: true, ..Default::default() });
        assert!(!s.is_reading() && end(&s) == 80.0);
        // Setup cambiato a metà, e un altro testo prima che la lettura finisca.
        s.read_text(text(85));
        s.setup_changed(false);
        assert!(!s.is_reading() && end(&s) == 85.0);
        s.read_text(text(60));
        // Con una lettura in corso non ne parte un'altra: finita quella si legge solo l'ultimo testo.
        s.read_text(text(65));
        assert!(s.stale);
        s.read_text(text(75));
        s.saved_as("/x/altro.nc".into());
        assert!(!s.is_reading() && !s.dirty() && end(&s) == 75.0 && s.program.name == "altro.nc");
        s.read_text(text(60));
        s.open_program(text(65), "m.nc".into(), None, None);
        assert!(!s.poll_reading() && s.program.lines[6].contains("X65"));
    }

    /// «Salva con nome» e riapertura in un'altra sessione: macchina, origini, utensili e modelli seguono il file nuovo.
    #[test]
    fn saved_as_keeps_setup_and_models() {
        let mut s = Session::new(temp_store("saveas"));
        let dir = std::env::temp_dir().join(format!("tm-store-saveas-{}", std::process::id()));
        s.open_sample(0);
        s.assign_tool(0, &tm_nc::tools::BASE_TOOLS[0]);
        s.saved_as("/x/nuovo.nc".into());
        assert!((s.file_name.as_str(), s.program.name.as_str(), s.sample, s.dirty()) == ("nuovo.nc", "nuovo.nc", None, false));
        s.set_g54(2, -250.0);
        s.commit_placement(create_model("morsa mia", tm_nc::models::box_mesh([0.1; 3], [10.0; 3]), ModelRole::Fixture), None);
        let (models, machine, tool, text) = (s.setup.models.clone(), s.machine.id.clone(), s.defs[0].clone(), s.text.clone());
        let mut s = Session::new(Store::open(dir.clone()));
        s.open_program(text.clone(), "nuovo.nc".into(), None, Some(("/x/nuovo.nc".into(), false)));
        assert!(s.setup.models == models, "modelli");
        assert_eq!((&s.machine.id, &s.defs[0], s.setup.g54[2]), (&machine, &tool, -250.0));
        assert!(s.toasts.is_empty(), "{:?}", s.toasts);
        assert!(!std::fs::read_to_string(dir.join("settings.json")).unwrap().contains("positions"));
        // Scrittura non riuscita (qui una cartella al posto del file temporaneo): alla riapertura c'è l'elenco vecchio e lo si dice.
        for e in std::fs::read_dir(dir.join("models")).unwrap().flatten().filter(|e| e.path().extension().is_some_and(|x| x == "json")) {
            std::fs::create_dir(format!("{}.{}.tmp", e.path().display(), std::process::id())).unwrap();
        }
        s.set_model_role(&models[0].id, models[0].role);
        let mut s = Session::new(Store::open(dir.clone()));
        s.open_program(text.clone(), "nuovo.nc".into(), None, None);
        assert!(s.setup.models == models && s.toasts.iter().any(|t| t.kind == ToastKind::Warning));
        // Il file dei modelli non c'è più: lo si dice. Un programma mai visto non dice nulla.
        std::fs::remove_dir_all(dir.join("models")).unwrap();
        let mut s = Session::new(Store::open(dir.clone()));
        s.open_program(text.clone(), "nuovo.nc".into(), None, None);
        assert!(s.setup.models.is_empty() && s.toasts.iter().any(|t| t.kind == ToastKind::Warning));
        s.toasts.clear();
        s.open_program(text.clone(), "altro.nc".into(), None, None);
        assert!(s.toasts.is_empty());
        // Scrittura non riuscita sopra un elenco vuoto: lo si dice alla riapertura, una volta sola.
        s.save_models();
        let file = std::fs::read_dir(dir.join("models")).unwrap().flatten().next().unwrap().path();
        std::fs::create_dir(format!("{}.{}.tmp", file.display(), std::process::id())).unwrap();
        s.commit_placement(models[0].clone(), None);
        for warned in [true, false] {
            let mut s = Session::new(Store::open(dir.clone()));
            s.open_program(text.clone(), "altro.nc".into(), None, None);
            assert!(s.setup.models.is_empty() && s.toasts.iter().any(|t| t.kind == ToastKind::Warning) == warned);
        }
    }

    /// «simulata» solo se il percorso è davvero spostato: raggio ignoto e piani diversi da G17 lasciano quello programmato.
    #[test]
    fn compensation_readout_tells_if_it_is_applied() {
        let mut s = Session::new(temp_store("comp"));
        let mut read = |tool: &str, plane: &str| {
            let text = format!("0 BEGIN PGM A MM\n2 TOOL CALL 1 {plane} S3000 F500 ; {tool}\n3 L X+0 Y+0 Z+0 R0 FMAX M3\n4 L X+10 Y+10 RL\n5 L X+50\n6 L Y+50\n7 L X+80 Y+80 R0\n8 END PGM A MM\n");
            s.open_program(text, "a.h".into(), None, None);
            let m = s.program.moves.iter().find(|m| m.modal.comp == 41 && m.x1 > 40.0).unwrap();
            let t = (m.t0 + m.t1) / 2.0;
            s.set_time(t);
            s.info().unwrap().comp
        };
        assert_eq!(read("D10 FRESA", "Z"), "G41 · simulata");
        assert_eq!(read("FRESA", "Z"), "G41 · non simulata");
        assert_eq!(read("D10 FRESA", "Y"), "G41 · non simulata");
    }

    /// Le quote degli assi rotativi girano con la tavola, non saltano all'angolo d'arrivo.
    #[test]
    fn rotary_readout_is_interpolated() {
        let mut s = Session::new(temp_store("rot"));
        s.open_program("G0 X0 Y0 Z50 A0 C0\nG1 X100 A20 C100 F1000\nM30\n".into(), "rot.nc".into(), None, None);
        let k = s.program.moves.iter().position(|m| m.rot[2] == 100.0).unwrap();
        s.set_time((s.program.moves[k].t0 + s.program.moves[k].t1) / 2.0);
        assert_eq!(s.info().unwrap().rot.as_deref(), Some("A 10.00°  C 50.00°"));
    }

    /// La morsa pronta si chiude sul grezzo e lo segue, il pezzo resta sul piano, e urta solo se la presa arriva alle passate.
    #[test]
    fn ready_vise_follows_the_stock() {
        let dir = std::env::temp_dir().join(format!("tm-store-vise-{}", std::process::id()));
        let mut s = Session::new(temp_store("vise"));
        let contour = "(STOCK MIN X-50. Y-30. Z-25. MAX X50. Y30. Z0.)\n(T1 D=10 - FRESA PIANA)\n(T2 D=6 - PUNTA)\nT1 M6\nS3000 M3\nG0 X-70. Y-35. Z10.\nG1 Z-12. F500.\nX55.\nY35.\nX-55.\nY-35.\nG0 Z50.\nT2 M6\nS1000 M3\nG0 X0. Y0.\nZ2.\nG1 Z-28. F100.\nG0 Z50.\n";
        s.open_program(contour.into(), "morsa.nc".into(), None, None);
        let vise = |s: &Session| s.setup.models.iter().find(|m| m.shape.is_some()).unwrap().clone();
        let bounds = |s: &Session| { let m = vise(s); assert_eq!(m.transform, Default::default()); model_bounds(&m.mesh, &m.transform, true) };
        // Nessun vertice della morsa sopra il fondo sta dentro il grezzo, e le ganasce ne toccano le due facce.
        let closed = |s: &Session, k: usize| {
            let (b, p) = (s.stock, vise(s).mesh.positions);
            let v: Vec<f64> = p.chunks(3).filter(|p| f64::from(p[2]) > b.min[2] + 1e-3).map(|p| f64::from(p[k])).collect();
            let mid = (b.min[k] + b.max[k]) / 2.0;
            let near = |side: f64| v.iter().map(|x| (x - mid) * side).filter(|d| *d > 0.0).fold(f64::MAX, f64::min);
            assert!([-1.0, 1.0].iter().all(|q| (near(*q) - (b.max[k] - mid)).abs() < 1e-3), "{} {}", near(-1.0), near(1.0));
        };
        let on_table = |s: &Session| {
            let g = s.table_g54().unwrap();
            assert!(s.g54_auto && s.setup.g54 == g);
            let plane = s.machine.g54[2] + s.package.as_ref().and_then(|p| p.plane).map_or(0.0, |d| d[2]);
            assert!((bounds(s).min[2] + g[2] - plane).abs() < 1e-3);
        };
        for m in tm_nc::machines::BASE_MACHINES.iter().filter(|m| m.package.is_some() && !is_lathe(m)) {
            s.set_machine(m.clone(), true);
            s.center_on_table();
            if !s.setup.models.is_empty() { s.remove_model(&vise(&s).id); }
            // La foratura arriva sotto il pezzo ma non conta: 13 mm sotto il contorno, presa piena.
            s.add_vise();
            assert_eq!(vise(&s).shape, Some(Shape::Vise { axis: ViseAxis::Y, grip: 10.0, rise: 10.0 }));
            assert_eq!(s.vise_warning(vise(&s).shape.unwrap()), None);
            closed(&s, 1);
            on_table(&s);
            assert_eq!(events_at_the_end(&mut s), Vec::<String>::new(), "{}", m.id);
        }
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        // Grezzo più largo e più basso: le ganasce seguono.
        s.set_stock_value(1, 1, 40.0);
        s.set_stock_value(2, 0, -30.0);
        closed(&s, 1);
        on_table(&s);
        // Salvata e riaperta: la stessa.
        let saved = s.setup.models.clone();
        let mut again = Session::new(Store::open(dir));
        again.open_program(contour.into(), "morsa.nc".into(), None, None);
        assert!(again.setup.models == saved && again.toasts.is_empty(), "{:?}", again.toasts);
        // Un punto della morsa a zero: grezzo e morsa si spostano insieme, una volta sola.
        let (stock, before) = (s.stock, bounds(&s));
        s.apply_origin("G54", &vise(&s).id, 0, 1, 2);
        let p = box_point(&before, 0, 1, 2);
        for k in 0..3 {
            assert!((s.stock.min[k] - stock.min[k] + p[k]).abs() < 1e-3);
            assert!((bounds(&s).min[k] - before.min[k] + p[k]).abs() < 1e-3 && (bounds(&s).max[k] - before.max[k] + p[k]).abs() < 1e-3);
        }
        // Presa sopra il fondo del contorno: rosso e urto.
        s.open_program(contour.into(), "alta.nc".into(), None, None);
        s.add_vise();
        let mut m = vise(&s);
        m.shape = Some(Shape::Vise { axis: ViseAxis::Y, grip: 15.0, rise: 10.0 });
        s.commit_placement(m, Some(ModelRole::Fixture));
        assert!(s.vise_warning(vise(&s).shape.unwrap()).is_some_and(|w| w.contains("solo 13 mm")));
        assert!(events_at_the_end(&mut s).iter().any(|e| e.contains("staffaggio")));
        // Poco grezzo sotto: presa minima.
        s.set_stock_value(2, 0, -14.0);
        s.remove_model(&vise(&s).id);
        s.add_vise();
        assert_eq!(vise(&s).shape, Some(Shape::Vise { axis: ViseAxis::Y, grip: 1.0, rise: 10.0 }));
        assert!(s.vise_warning(vise(&s).shape.unwrap()).is_some_and(|w| w.contains("solo 2 mm")));
        // Su un tornio resta nel setup senza contare; tornati alla fresa stringe di nuovo.
        s.set_machine(find_machine(Some("base-3d-lathe-flat"), &empty_machine_library()), true);
        assert!(!s.vise_fits() && s.setup.models.len() == 1 && s.fixtures().all(|m| m.shape.is_none()));
        s.set_machine(find_machine(Some("base-3d-vmc-3x"), &empty_machine_library()), true);
        assert!(s.vise_fits() && s.fixtures().count() == 1);
        closed(&s, 1);
    }

    #[test]
    fn wcs_offsets_move_the_path() {
        let mut s = Session::new(temp_store("wcs"));
        let two = SAMPLES.iter().position(|x| x.id == "two").unwrap();
        s.open_sample(two);
        let label = s.wcs_labels().into_iter().find(|l| l != "G54").expect("due origini");
        let before = s.program.moves.iter().find(|m| m.modal.wcs == label).unwrap().x1;
        s.set_wcs_value(&label, 0, s.setup.wcs[&label][0] + 10.0);
        let after = s.program.moves.iter().find(|m| m.modal.wcs == label).unwrap().x1;
        assert!((after - before - 10.0).abs() < 1e-9);
    }
}

