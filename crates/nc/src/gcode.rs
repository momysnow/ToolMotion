//! Parser G-code per lettura e simulazione (fresatura).
//! Produce movimenti lineari temporizzati: gli archi sono già suddivisi in corde, i cicli fissi espansi in
//! rapidi/avanzamenti. Le quote dei movimenti sono nel sistema dell'origine attiva (G54…G59, G54.1 Pn):
//! `place_program` le porta nel sistema comune del setup (G54 = origine del mondo).

use crate::nc::core::{Core, CoreOptions, RotaryAxis, ROTARY_RATE};
use crate::nc::dialect::{detect_language, Detected, Dialect, Language};
use crate::nc::{heidenhain, iso, siemens};
use crate::i18n::tr;
use crate::{js, tk, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};
use std::sync::Arc;

pub const RAPID: u8 = 0;
pub const FEED: u8 = 1;
pub const ARC: u8 = 2;
pub const DWELL: u8 = 3;

/// mm/min, stima dei rapidi (sostituita dal rapido della macchina).
pub const DEFAULT_RAPID: f64 = 10000.0;

/// Tipo di utensile come lo vede il simulatore.
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Serialize, Deserialize, Hash)]
#[serde(rename_all = "lowercase")]
pub enum SimToolType { #[default] Flat, Face, Ball, Bull, Drill, Chamfer, TSlot, Lollipop }

pub const TOOL_TYPES: [(SimToolType, &str); 6] = [
    (SimToolType::Flat, tk!("Fresa piana")), (SimToolType::Face, tk!("Fresa a spianare")), (SimToolType::Ball, tk!("Fresa sferica")),
    (SimToolType::Bull, tk!("Fresa torica")), (SimToolType::Drill, tk!("Punta")), (SimToolType::Chamfer, tk!("Smussatore")),
];

/// 0 = fondo piatto, 1 = sferico, 2 = torico, 3 = conico (le frese per sottosquadri: la testa a T con raccordo come
/// la torica, la lollipop come la sferica).
pub fn tool_kind(t: SimToolType) -> u8 {
    match t {
        SimToolType::Flat | SimToolType::Face => 0,
        SimToolType::Ball | SimToolType::Lollipop => 1,
        SimToolType::Bull | SimToolType::TSlot => 2,
        SimToolType::Drill | SimToolType::Chamfer => 3,
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolHint {
    pub num: f64,
    pub comment: String,
    pub name: String,
    pub dia: f64,
    #[serde(rename = "type")]
    pub kind: SimToolType,
    pub cr: f64,
    pub angle: f64,
}

/// Deduce tipo e geometria dell'utensile dal commento del programma.
pub fn describe_tool(num: f64, comment: &str) -> ToolHint {
    let text = comment.to_uppercase();
    let number = |r: &regex::Regex| r.captures(&text).and_then(|c| c.get(1)).map(|m| js::parse_float(&m.as_str().replace(',', ".")));
    let dia = number(re!(r"\bD(?:IA(?:M)?)?\s*=?\s*(\d+(?:[.,]\d+)?)")).or_else(|| number(re!(r"[ØΦ]\s*(\d+(?:[.,]\d+)?)"))).or_else(|| number(re!(r"(\d+(?:[.,]\d+)?)\s*MM")));
    let cr = number(re!(r"\bCR\s*=?\s*(\d+(?:[.,]\d+)?)")).unwrap_or(0.0);
    // Le frese per sottosquadri prima delle altre: «lollipop ball» resta una lollipop. NUTENFRÄSER senza T è una fresa
    // per cave normale.
    let kind = if re!(r"\bT-?SLOT|FRESA A T\b|CAVA A T|\bT-?NUTEN|WOODRUFF").is_match(&text) { SimToolType::TSlot }
        else if re!("LOLLI").is_match(&text) { SimToolType::Lollipop }
        else if re!("FACE|SPIAN|PLANFR|SURFAC").is_match(&text) { SimToolType::Face }
        else if re!("BALL|SFER|BOULE|KUGEL").is_match(&text) { SimToolType::Ball }
        else if re!("DRILL|PUNTA|FORET|BOHR|TWIST").is_match(&text) { SimToolType::Drill }
        else if re!("CHAMFER|SMUSS|V-?BIT|ENGRAV|INCIS|SPOT|CENTER|CENTRIN").is_match(&text) { SimToolType::Chamfer }
        else if re!("BULL|TORIC|RADIUS").is_match(&text) || cr > 0.0 { SimToolType::Bull }
        else { SimToolType::Flat };
    let mut angle = number(re!(r"(\d{2,3})\s*(?:°|DEG)")).or_else(|| number(re!(r"\b(60|82|90|118|120|135|140)\b")));
    if kind == SimToolType::Drill { angle = angle.or(Some(118.0)); }
    if kind == SimToolType::Chamfer { angle = angle.or(Some(90.0)); }
    let dia = dia.unwrap_or(6.0);
    let stripped = re!(r"(?i)^T\d+\s*").replace(comment, "");
    let stripped = re!(r"(?i)\b[A-Z]+\s*=\s*-?[\d.,]+").replace_all(&stripped, "");
    let last = re!(r"\s-\s").split(&stripped).map(|s| s.trim_matches(|c: char| c == '-' || c.is_whitespace()).to_string()).filter(|s| !s.is_empty()).last().unwrap_or_default();
    let name = clean_name(&last);
    ToolHint { num, comment: comment.to_string(), name, dia, kind, cr: if matches!(kind, SimToolType::Ball | SimToolType::Lollipop) { dia / 2.0 } else { cr }, angle: angle.unwrap_or(0.0) }
}

/// Normalizza testi tutto maiuscolo dei commenti CAM ("FLAT END MILL" → "Flat end mill").
pub fn clean_name(text: &str) -> String {
    let t = re!(r"\s+").replace_all(text, " ").trim().to_string();
    let cased = if re!("[a-z]").is_match(&t) || !re!("[A-Z]").is_match(&t) { t } else {
        let mut c = t.chars();
        let first = c.next().map(String::from).unwrap_or_default();
        first + &c.as_str().to_lowercase()
    };
    re!(r"(?i)(\d+)\s*deg\b").replace_all(&cased, "${1}°").into_owned()
}

/// Palette di sistema senza rossi: il rosso è riservato alle collisioni.
pub const TOOL_COLORS: [&str; 10] = ["#0a84ff", "#ff9f0a", "#30d158", "#bf5af2", "#64d2ff", "#ffd60a", "#5e5ce6", "#66d4cf", "#ac8e68", "#ff6482"];

pub fn motion_name(code: f64) -> String {
    let n = match code as i64 {
        0 => tr("Rapido"), 1 => tr("Lineare"), 2 => tr("Arco orario"), 3 => tr("Arco antiorario"), 4 => tr("Sosta"),
        73 => tr("Foratura rompitruciolo"), 81 => tr("Foratura"), 82 => tr("Foratura con sosta"), 83 => tr("Foratura a tratti"),
        84 => tr("Maschiatura"), 85 | 86 => tr("Alesatura"), 89 => tr("Alesatura con sosta"), _ => "",
    };
    if n.is_empty() || code.fract() != 0.0 { format!("G{}", js::fmt(code)) } else { n.into() }
}

/// Come `motion_name`, con i codici dei torni (sistema A di Fanuc, Haas).
pub fn lathe_motion_name(code: f64) -> String {
    match code as i64 {
        32 | 92 => tr("Filettatura"), 70 => tr("Finitura del profilo"), 71 => tr("Sgrossatura lungo Z"), 72 => tr("Sgrossatura lungo X"),
        73 => tr("Ripetizione del profilo"), 74 => tr("Foratura o gola frontale a tratti"), 75 => tr("Gola a tratti"),
        76 => tr("Filettatura a più passate"), 90 => tr("Tornitura"), 94 => tr("Sfacciatura"), _ => return motion_name(code),
    }.into()
}

fn is_false(b: &bool) -> bool { !*b }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Modal {
    pub plane: u8,
    pub abs: bool,
    pub inch: bool,
    pub wcs: String,
    pub coolant: bool,
    pub spindle_dir: u8,
    pub spindle: f64,
    pub comp: u8,
    pub retract: u8,
    /// XYZ sono la punta utensile nel pezzo (TCP G43.4/M128/TRAORI o piano inclinato).
    #[serde(default, skip_serializing_if = "is_false")]
    pub tcp: bool,
    /// Tornio, G96: `spindle` è la velocità di taglio costante (m/min, piedi/min in pollici), non i giri.
    #[serde(default, skip_serializing_if = "is_false")]
    pub css: bool,
    /// Tornio: mandrino fermo in posizione (asse C), lavora un utensile motorizzato; senza, il pezzo gira e si tornisce.
    #[serde(default, skip_serializing_if = "is_false")]
    pub live: bool,
    /// Tornio: giri massimi con G96 (G50 S, o quelli del mandrino); 0 = nessun limite. Fuori dal JSON del riferimento,
    /// come i giri dell'utensile motorizzato (P di M133/M134).
    #[serde(skip)]
    pub rpm_max: f64,
    #[serde(skip)]
    pub live_rpm: f64,
    /// G41/G42 applicata davvero al percorso: falso con raggio ignoto o fuori dal piano G17.
    #[serde(skip)]
    pub comp_on: bool,
}
impl Modal {
    /// Giri/min del mandrino con la punta al raggio `r` (mm): con G96 la velocità di taglio è costante e i giri salgono
    /// verso il centro, fino al massimo.
    pub fn rpm_at(&self, r: f64) -> f64 {
        if !self.css { return self.spindle; }
        let rpm = self.spindle * if self.inch { 304.8 } else { 1000.0 } / (2.0 * std::f64::consts::PI * r.max(1e-6));
        if self.rpm_max > 0.0 { rpm.min(self.rpm_max) } else { rpm }
    }
    /// Tornio: utensile motorizzato radiale (mandrino fermo e piano G19), con l'asse lungo X verso l'asse del pezzo.
    pub fn radial(&self) -> bool { self.live && self.plane == 19 }
}
impl Default for Modal {
    fn default() -> Self { Modal { plane: 17, abs: true, inch: false, wcs: "G54".into(), coolant: false, spindle_dir: 0, spindle: 0.0, comp: 40, retract: 98, tcp: false, css: false, live: false, rpm_max: 0.0, live_rpm: 0.0, comp_on: false } }
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Move {
    pub line: usize,
    pub kind: u8,
    pub code: f64,
    pub x0: f64, pub y0: f64, pub z0: f64,
    pub x1: f64, pub y1: f64, pub z1: f64,
    pub len: f64,
    pub dt: f64,
    pub feed: f64,
    pub tool: i64,
    pub modal: Arc<Modal>,
    pub rot: Vec3,
    /// Origine precedente: il movimento parte dalla posizione espressa in quell'origine.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub from_wcs: Option<String>,
    /// Pausa generata da una rotazione di soli assi rotativi.
    #[serde(default, skip_serializing_if = "is_false")]
    pub rotary: bool,
    /// Gli assi X Y Z che arrivano a una quota macchina (G28, G53…) o vi sono rimasti: vale per il naso del mandrino o la
    /// torretta, non per la punta.
    #[serde(skip)]
    pub home: [bool; 3],
    /// La durata è programmata (G93, tempo inverso): una rotazione insieme alle quote non la allunga.
    #[serde(skip)]
    pub timed: bool,
    pub t0: f64,
    pub t1: f64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ProgramTool {
    #[serde(flatten)]
    pub hint: ToolHint,
    pub color: String,
    pub first_line: usize,
    pub index: usize,
    /// Tempo di lavorazione complessivo, s.
    pub time: f64,
    /// Origine della definizione: "comment" o "library" (impostato dall'app).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub source: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub label: Option<String>,
    /// Inserto da tornio (impostato dall'app): il punto programmato è già sul pezzo, senza raggio.
    #[serde(skip)]
    pub turning: bool,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Operation { pub tool: usize, pub name: String, pub line: usize, pub start_move: usize, pub end_move: usize, pub end_line: usize, pub t0: f64, pub t1: f64 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Warning {
    pub line: usize,
    pub message: String,
    pub count: usize,
    /// Una parte del programma non è simulata: l'esito della verifica non può essere «nessun problema».
    #[serde(skip)]
    pub skipped: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Bounds { pub min: Vec3, pub max: Vec3 }
impl Bounds {
    pub fn empty() -> Self { Bounds { min: [f64::INFINITY; 3], max: [f64::NEG_INFINITY; 3] } }
    pub fn grow(&mut self, x: f64, y: f64, z: f64) {
        if x < self.min[0] { self.min[0] = x; } if y < self.min[1] { self.min[1] = y; } if z < self.min[2] { self.min[2] = z; }
        if x > self.max[0] { self.max[0] = x; } if y > self.max[1] { self.max[1] = y; } if z > self.max[2] { self.max[2] = z; }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ProgramStats {
    pub moves: usize, pub tool_changes: usize,
    pub cut_time: f64, pub rapid_time: f64, pub total_time: f64,
    pub cut_length: f64, pub rapid_length: f64,
    pub bounds: Bounds, pub cut_bounds: Bounds,
}
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SpindleEvent { pub line: usize, pub s: f64 }
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct StockDirective { pub min: Vec3, pub max: Vec3 }

/// Arco G2/G3, linearizzato nei movimenti [first, last]. Il centro è relativo al punto iniziale (nel piano dell'arco),
/// così resta valido quando si spostano le origini. sweep: angolo con segno (positivo = antiorario).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ArcSpan { pub first: usize, pub last: usize, pub plane: u8, pub du: f64, pub dv: f64, pub sweep: f64 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LanguageInfo {
    #[serde(flatten)]
    pub detected: Detected,
    pub compensation: bool,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Program {
    pub name: String,
    pub lines: Vec<String>,
    pub moves: Vec<Move>,
    /// Archi del programma (fuori da `moves`: i movimenti restano corde).
    pub arcs: Vec<ArcSpan>,
    pub tools: Vec<ProgramTool>,
    pub operations: Vec<Operation>,
    pub warnings: Vec<Warning>,
    pub line_first: Vec<i32>,
    pub line_last: Vec<i32>,
    pub move_ends: Vec<f64>,
    pub stats: ProgramStats,
    pub program_number: Option<String>,
    pub program_title: Option<String>,
    pub stock_directive: Option<StockDirective>,
    pub used_wcs: Vec<String>,
    pub rotary_axes: Vec<String>,
    pub spindle_events: Vec<SpindleEvent>,
    /// Spostamento di ogni origine rispetto a G54 già applicato ai movimenti.
    pub applied: BTreeMap<String, Vec3>,
    pub rapid_rate: f64,
    /// Secondi di ogni cambio utensile (`Machine.tool_changer`), messi nei tempi prima di ogni operazione. Fuori dal
    /// JSON come nel programma di riferimento.
    #[serde(skip)]
    pub change_time: f64,
    /// Assi della macchina per i tempi (`MachineMotion::rates`); None = il solo `rapid_rate`, come nel riferimento.
    #[serde(skip)]
    pub axis_rates: Option<AxisRates>,
    /// Linguaggio riconosciuto (o scelto) e compensazione raggio applicata.
    pub language: LanguageInfo,
    /// Movimenti in coordinate macchina (G53, G28…): con origini diverse il programma va riletto.
    pub machine_moves: bool,
    /// Origini impostate dal programma (G10 L2, #5221…), coordinate macchina.
    pub defined_origins: BTreeMap<String, Vec3>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum Decimal { #[default] Calculator, Fanuc }

/// Macchina tornio: il lettore ISO usa i codici dei torni (sistema A di Fanuc, Haas), con X sul diametro.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LatheOptions {
    /// Giri/min massimi del mandrino: limite della velocità di taglio costante (G96) finché non c'è un G50 S. 0 = nessuno.
    pub max_rpm: f64,
    /// Posizioni della torretta: una T con stazione più alta è un avviso. 0 = non controllare.
    pub positions: f64,
}

/// Rapido (mm/min o °/min) e accelerazione (m/s², infinita se non è nota) di un asse.
#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
pub struct AxisRate { pub rapid: f64, pub accel: f64 }
/// Assi X Y Z A B C; None = la macchina non ha l'asse.
pub type AxisRates = [Option<AxisRate>; 6];

/// Quello che il lettore sa della macchina vera. Senza (casi dorati) si legge come il programma di riferimento.
pub struct MachineMotion {
    /// Per i tempi: ogni asse con il suo rapido e la sua accelerazione, e il tempo delle rotazioni.
    pub rates: AxisRates,
    /// Quanto il naso del mandrino, o la torretta, è lontano dalla punta di un utensile, lungo X Y Z: le quote macchina (G28,
    /// G53…) sono sue.
    pub tool_gauge: Box<dyn Fn(&ToolHint) -> Vec3 + Send>,
    /// Frese: quota macchina Z dove M6 porta il mandrino prima di cambiare (la fine della corsa). None sui torni.
    pub change_z: Option<f64>,
    /// Quali fra A B C inclinano la testa.
    pub head: [bool; 3],
}

#[derive(Default)]
pub struct ParseOptions {
    pub rapid_rate: Option<f64>,
    /// Secondi di ogni cambio utensile (predefinito 0).
    pub change_time: Option<f64>,
    /// Linguaggio forzato (predefinito: riconosciuto dal testo).
    pub dialect: Dialect,
    /// Controllo della macchina (`Machine.control`): sceglie la variante ISO (Haas, Okuma…).
    pub control: Option<String>,
    /// Fanuc: quote senza punto decimale in unità minime (X100 = 0,1 mm). Predefinito: calcolatrice.
    pub decimal: Decimal,
    /// Salta i blocchi con / (interruttore del controllo inserito).
    pub block_skip: bool,
    /// Zero di ogni origine in coordinate macchina (G54 = setup.g54): abilita G53, G28, G30 e i cambi di origine esatti.
    pub origins: Option<BTreeMap<String, Vec3>>,
    /// Compensazione raggio G41/G42 (RL/RR). None = automatica: solo Heidenhain, dove fa parte del linguaggio.
    pub compensation: Option<bool>,
    /// Raggio degli utensili per numero (libreria), per la compensazione e i cicli che lo usano.
    pub tool_radius: Option<Box<dyn Fn(f64) -> Option<f64> + Send>>,
    /// Assi rotativi della macchina (per G53.1 / PLANE / CYCLE800).
    pub rotary: Option<Vec<RotaryAxis>>,
    /// La macchina è un tornio.
    pub lathe: Option<LatheOptions>,
    pub machine: Option<MachineMotion>,
}

/// Avvisi di un programma letto con il tipo di macchina sbagliato: il Setup ci mette accanto il rimedio.
pub const MILL_ON_LATHE: &str = tk!("Tornio: il programma ha M6 e sembra da fresa, ma è letto da tornio (X sul diametro, senza Y). Per leggerlo da fresa scegli una fresa nel setup");
pub const LATHE_ON_MILL: &str = tk!("Sembra un programma da tornio, ma è letto da fresa. Scegli un tornio nel setup");

/// La lettura si è fermata a `MAX_MOVES`: grezzo e controlli non partono.
pub const TOO_LONG: &str = tk!("Programma troppo lungo");
/// Tornio: G50 X Z con la torretta a una quota macchina (vedi `set_position` del lettore ISO). Con la G54 scritta a mano l'esito
/// della verifica lo dice.
pub const G50_KEEPS_G54: &str = tk!("G50 X Z con la torretta a una quota macchina (G28, G53): non sposta lo zero pezzo, che resta la G54 del setup");

pub fn parse_program(text: &str, name: &str, options: ParseOptions) -> Program {
    let rapid_rate = options.rapid_rate.unwrap_or(DEFAULT_RAPID);
    let axis_rates = options.machine.as_ref().map(|m| m.rates);
    let lines: Vec<String> = re!(r"\r?\n").split(text).map(String::from).collect();
    let detected = detect_language(text, name, options.dialect, options.control.as_deref());
    let heid = matches!(detected.language, Language::Heidenhain | Language::HeidenhainIso);
    // shortcut: sul tornio G41/G42 (raggio di punta) non si applicano, il percorso resta quello programmato; da fare
    // con gli utensili da tornio, che portano raggio e orientamento della punta.
    let compensation = options.compensation.unwrap_or(heid) && options.lathe.is_none();
    // Heidenhain DIN/ISO: tradotto riga per riga in Klartext (stessi numeri di riga).
    let source = if detected.language == Language::HeidenhainIso { heidenhain::iso_to_klartext(&lines) } else { lines.clone() };
    let pre = if heid { heidenhain::prescan_heidenhain(&source) } else { iso::prescan_iso(&lines, options.lathe.is_some()) };
    let mut core = Core::new(CoreOptions {
        rapid_rate, tool_comments: pre.tool_comments, first_z: pre.first_z, origins: options.origins, compensation, tool_radius: options.tool_radius, machine: options.machine,
    });
    let rotary = options.rotary.as_deref();
    if options.lathe.is_some() && detected.language != Language::Iso {
        core.warn("lathe-language", 0, tr("Tornio: letti come programmi da tornio solo quelli ISO (Fanuc, Haas). Questo è letto come un programma di fresatura"));
    } else if options.lathe.is_some() && pre.has_m6 {
        // Sul tornio l'utensile si cambia con T0101, senza M6: un M6 dice quasi sempre che il programma è da fresa.
        core.warn("lathe-mill", 0, tr(MILL_ON_LATHE));
    } else if options.lathe.is_none() && axis_rates.is_some() && detected.language == Language::Iso && pre.turning {
        // `axis_rates`: senza macchina (casi dorati) si legge come il programma di riferimento.
        core.warn("mill-lathe", 0, tr(LATHE_ON_MILL));
    }
    match detected.language {
        Language::Siemens => siemens::run_siemens(&mut core, &lines, rotary, options.block_skip),
        Language::Heidenhain | Language::HeidenhainIso => heidenhain::run_heidenhain(&mut core, &source, rotary, options.block_skip),
        Language::Mazatrol => core.warn("mazatrol", 0, tr("Programma Mazatrol conversazionale: non leggibile come testo, esportarlo in EIA/ISO dal controllo")),
        Language::Iso => iso::run_iso(&mut core, &lines, &iso::IsoOptions { flavor: detected.flavor, heidenhain: false, decimal: options.decimal, block_skip: options.block_skip, rotary: rotary.map(<[_]>::to_vec), has_m6: pre.has_m6, lathe: options.lathe }),
    }

    if core.tools.is_empty() {
        core.use_tool(0, 0, "");
        core.mount(0);
        core.tools[0].hint.name = tr("Utensile predefinito").into();
        core.operations.push(Operation { tool: 0, name: tr("Programma").into(), line: 0, start_move: 0, end_move: 0, end_line: 0, t0: 0.0, t1: 0.0 });
    }
    // I movimenti prima del primo cambio utensile appartengono alla prima operazione.
    core.operations[0].start_move = 0;
    let first_tool = core.operations[0].tool as i64;
    for m in &mut core.moves { if m.tool < 0 { m.tool = first_tool; } }
    let n_ops = core.operations.len();
    for k in 0..n_ops {
        let (end_move, end_line) = match core.operations.get(k + 1) { Some(n) => (n.start_move, n.line.saturating_sub(1)), None => (core.moves.len(), lines.len() - 1) };
        core.operations[k].end_move = end_move;
        core.operations[k].end_line = end_line;
    }

    // Mappa riga → movimenti per la sincronizzazione editor/simulazione.
    let mut line_first = vec![-1i32; lines.len()];
    let mut line_last = vec![-1i32; lines.len()];
    for (k, m) in core.moves.iter().enumerate() {
        if line_first[m.line] < 0 { line_first[m.line] = k as i32; }
        line_last[m.line] = k as i32;
    }

    // Origini usate dai movimenti, nell'ordine in cui compaiono.
    let mut used_wcs: Vec<String> = Vec::new();
    let mut last: Option<&Arc<Modal>> = None;
    for m in &core.moves {
        if last.is_none_or(|l| !Arc::ptr_eq(l, &m.modal)) {
            last = Some(&m.modal);
            if !used_wcs.contains(&m.modal.wcs) { used_wcs.push(m.modal.wcs.clone()); }
        }
    }
    if used_wcs.is_empty() { used_wcs.push("G54".into()); }

    let header = lines.iter().take(40).find_map(|l| re!(r"(?i)^\s*O(\d+)\s*(?:\((.*)\))?").captures(l));
    let n_moves = core.moves.len();
    // shortcut: Siemens e Heidenhain hanno quote incrementali parola per parola (IC, IZ), quindi con la salita di M6 si
    // rileggono sempre; per evitarlo il lettore deve segnare quelle parole in Z.
    core.machine_moves |= detected.language != Language::Iso && core.moves.iter().any(|m| m.home[2]);
    let mut program = Program {
        name: name.to_string(),
        moves: std::mem::take(&mut core.moves), arcs: std::mem::take(&mut core.arcs), tools: std::mem::take(&mut core.tools),
        operations: std::mem::take(&mut core.operations), warnings: std::mem::take(&mut core.warnings),
        line_first, line_last, move_ends: vec![0.0; n_moves],
        stats: ProgramStats { moves: n_moves, tool_changes: n_ops, cut_time: 0.0, rapid_time: 0.0, total_time: 0.0, cut_length: 0.0, rapid_length: 0.0, bounds: Bounds::empty(), cut_bounds: Bounds::empty() },
        program_number: header.as_ref().map(|h| format!("O{}", &h[1])),
        program_title: header.as_ref().and_then(|h| h.get(2)).map(|m| m.as_str().to_string()),
        stock_directive: pre.stock_directive, used_wcs, rotary_axes: std::mem::take(&mut core.rotary_used),
        spindle_events: std::mem::take(&mut core.spindle_events), applied: BTreeMap::new(), rapid_rate, change_time: options.change_time.unwrap_or(0.0), axis_rates,
        language: LanguageInfo { detected, compensation }, machine_moves: core.machine_moves, defined_origins: std::mem::take(&mut core.defined_origins),
        lines,
    };
    retime(&mut program, rapid_rate);
    measure_program(&mut program);
    program
}

/// Durata (s) di un tratto `d` di un asse con partenza e arrivo da fermo: a trapezio, o a triangolo se non fa in tempo a
/// raggiungere il rapido.
fn axis_time(d: f64, a: AxisRate) -> f64 {
    let (v, acc) = (a.rapid / 60.0, a.accel * 1000.0);
    if d * acc >= v * v { d / v + v / acc } else { 2.0 * (d / acc).sqrt() }
}

/// Durata (s) del movimento `m` sulla macchina, con i rotativi che partono da `rot`.
// shortcut: gli avanzamenti sono senza rampe (i controlli guardano avanti e non si fermano a ogni blocco); con il TCP conta
// la corsa della punta, non quella degli assi lineari. Per tempi più fedeli serve la cinematica dentro `retime`.
fn machine_time(m: &Move, rot: Vec3, rates: &AxisRates, rapid_rate: f64) -> f64 {
    let turn = [0, 1, 2].map(|k| (m.rot[k] - rot[k]).abs());
    // I rotativi non vanno mai più svelti del loro rapido.
    let spin = js::max(&[0, 1, 2].map(|k| turn[k] / rates[3 + k].map_or(ROTARY_RATE, |a| a.rapid) * 60.0));
    match m.kind {
        // Tornio in G112: il rapido è spezzato in corde e non si ferma a ognuna.
        RAPID if m.modal.live && m.modal.tcp => (m.len / rapid_rate * 60.0).max(spin),
        RAPID => {
            let d = [m.x1 - m.x0, m.y1 - m.y0, m.z1 - m.z0].map(f64::abs);
            js::max(&[0, 1, 2].map(|k| rates[k].map_or(d[k] / rapid_rate * 60.0, |a| axis_time(d[k], a)))).max(spin)
        }
        DWELL if !m.rotary => m.dt,
        DWELL if m.code == 0.0 => spin,
        DWELL => m.dt.max(spin),
        _ if m.timed => m.len / m.feed * 60.0,
        // G94 senza TCP: millimetri e gradi insieme, come nelle righe di sola rotazione.
        _ => (m.len.hypot(if m.modal.tcp { 0.0 } else { js::max(&turn) }) / m.feed * 60.0).max(spin),
    }
}

/// Ricalcola durate e tempi cumulativi (es. dopo il cambio di macchina e quindi di rapido).
pub fn retime(program: &mut Program, rapid_rate: f64) {
    program.rapid_rate = rapid_rate;
    let stats = &mut program.stats;
    let mut t = 0.0;
    stats.cut_time = 0.0; stats.rapid_time = 0.0; stats.cut_length = 0.0; stats.rapid_length = 0.0;
    // Cambio utensile: una pausa prima del primo movimento di ogni operazione, ferma dove la lascia il programma.
    // shortcut: la torretta (o il mandrino) sta ferma col nuovo utensile; rotazione e braccio del cambio non si vedono.
    let mut rot = [0.0; 3];
    let mut starts = program.operations.iter().map(|o| o.start_move).peekable();
    for (k, m) in program.moves.iter_mut().enumerate() {
        while starts.next_if(|&s| s <= k).is_some() { t += program.change_time; }
        if let Some(rates) = &program.axis_rates { m.dt = machine_time(m, rot, rates, rapid_rate); }
        else if m.kind == RAPID { m.dt = m.len / rapid_rate * 60.0; }
        else if m.kind != DWELL { m.dt = m.len / m.feed * 60.0; }
        rot = m.rot;
        if m.kind == RAPID { m.feed = rapid_rate; stats.rapid_time += m.dt; stats.rapid_length += m.len; }
        else if m.kind != DWELL { stats.cut_time += m.dt; stats.cut_length += m.len; }
        else if m.rotary && m.code == 0.0 { stats.rapid_time += m.dt; }
        else { stats.cut_time += m.dt; }
        m.t0 = t; t += m.dt; m.t1 = t;
        program.move_ends[k] = t;
    }
    t += program.change_time * starts.count() as f64;
    stats.total_time = t;
    for op in &mut program.operations {
        op.t0 = program.moves.get(op.start_move).map_or(t, |m| m.t0);
        op.t1 = if op.end_move > op.start_move { program.moves[op.end_move - 1].t1 } else { op.t0 };
    }
    for tool in &mut program.tools {
        tool.time = program.operations.iter().filter(|o| o.tool == tool.index).map(|o| o.t1 - o.t0).sum();
    }
}

/// Riallinea la salita di M6 alla G54 e agli utensili senza rileggere il programma: `tip` è la Z della punta di ogni
/// utensile con il naso alla quota del cambio. Falso se con quelle quote la salita non ci sarebbe: va riletto.
pub fn move_changes(program: &mut Program, tip: &[f64]) -> bool {
    let (mut home, mut moved) = (false, false);
    for m in &mut program.moves {
        let z = tip[m.tool as usize];
        let (z0, z1) = (if home { z } else { m.z0 }, if m.home[2] { z } else { m.z1 });
        if m.home[2] && z1 < z0 - 1e-9 { return false; }
        home = m.home[2];
        if (z0 - m.z0).abs() < 1e-9 && (z1 - m.z1).abs() < 1e-9 { continue; }
        (m.z0, m.z1, moved) = (z0, z1, true);
        m.len = ((m.x1 - m.x0).powi(2) + (m.y1 - m.y0).powi(2) + (z1 - z0).powi(2)).sqrt();
    }
    if moved { let r = program.rapid_rate; retime(program, r); }
    true
}

/// Ingombri del percorso (quote correnti dei movimenti) e dell'area lavorata (con il raggio utensile).
pub fn measure_program(program: &mut Program) {
    let (mut b, mut cb) = (Bounds::empty(), Bounds::empty());
    // Con la macchina vera le soste alla quota macchina (cambio utensile, G28) non allargano gli ingombri: dipendono dalla
    // G54, che in automatico dipende dal grezzo, che si ricava da qui.
    let machine = program.axis_rates.is_some();
    let mut home = false;
    for m in &program.moves {
        if m.kind == DWELL { continue; }
        let ends = [(!(machine && home)).then_some([m.x0, m.y0, m.z0]), (!(machine && m.home[2])).then_some([m.x1, m.y1, m.z1])];
        home = m.home[2];
        for [x, y, z] in ends.into_iter().flatten() {
            b.grow(x, y, z);
            if m.kind == FEED || m.kind == ARC {
                let t = &program.tools[m.tool as usize];
                let r = if t.turning { 0.0 } else { t.hint.dia / 2.0 };
                cb.grow(x - r, y - r, z); cb.grow(x + r, y + r, z);
            }
        }
    }
    program.stats.bounds = b;
    program.stats.cut_bounds = cb;
}

/// Porta i movimenti nel sistema del setup: ogni origine ha uno spostamento rispetto a G54.
/// Incrementale: applica solo la differenza rispetto al posizionamento precedente.
pub fn place_program(program: &mut Program, offsets: &BTreeMap<String, Vec3>) -> bool {
    let mut delta: HashMap<String, Vec3> = HashMap::new();
    for label in &program.used_wcs {
        let a = program.applied.get(label).copied().unwrap_or([0.0; 3]);
        let b = offsets.get(label).copied().unwrap_or([0.0; 3]);
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        if d.iter().any(|v| v.abs() > 1e-9) { delta.insert(label.clone(), d); }
    }
    program.applied = program.used_wcs.iter().map(|l| (l.clone(), offsets.get(l).copied().unwrap_or([0.0; 3]))).collect();
    if delta.is_empty() { return false; }
    let mut relinked = false;
    for m in &mut program.moves {
        let d1 = delta.get(&m.modal.wcs);
        let d0 = match &m.from_wcs { Some(f) => delta.get(f), None => d1 };
        if let Some(d) = d0 { m.x0 += d[0]; m.y0 += d[1]; m.z0 += d[2]; }
        if let Some(d) = d1 { m.x1 += d[0]; m.y1 += d[1]; m.z1 += d[2]; }
        if m.from_wcs.is_some() && d0 != d1 {
            m.len = ((m.x1 - m.x0).powi(2) + (m.y1 - m.y0).powi(2) + (m.z1 - m.z0).powi(2)).sqrt();
            relinked = true;
        }
    }
    if relinked { let r = program.rapid_rate; retime(program, r); }
    measure_program(program);
    true
}
pub fn wcs_offset(program: &Program, label: &str) -> Vec3 { program.applied.get(label).copied().unwrap_or([0.0; 3]) }

/// Indice del movimento attivo al tempo t (ricerca binaria sui tempi di fine).
pub fn move_at(program: &Program, time: f64) -> i64 {
    let ends = &program.move_ends;
    if ends.is_empty() { return -1; }
    let (mut lo, mut hi) = (0usize, ends.len() - 1);
    if time >= ends[hi] { return hi as i64; }
    while lo < hi { let mid = (lo + hi) >> 1; if ends[mid] > time { hi = mid } else { lo = mid + 1 } }
    lo as i64
}

#[derive(Clone, Copy, Debug)]
pub struct Pose { pub index: usize, pub fraction: f64, pub x: f64, pub y: f64, pub z: f64 }

/// Posizione programmata e movimento al tempo t.
pub fn pose_at(program: &Program, time: f64) -> Option<Pose> {
    let k = usize::try_from(move_at(program, time)).ok()?;
    let m = &program.moves[k];
    let f = if m.dt > 0.0 { ((time - m.t0) / m.dt).clamp(0.0, 1.0) } else { 1.0 };
    Some(Pose { index: k, fraction: f, x: m.x0 + (m.x1 - m.x0) * f, y: m.y0 + (m.y1 - m.y0) * f, z: m.z0 + (m.z1 - m.z0) * f })
}

pub fn operation_at(program: &Program, move_index: usize) -> usize {
    program.operations.iter().rposition(|o| move_index >= o.start_move).unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn read(text: &str, name: &str) -> Program {
        let axis = |rapid, accel| Some(AxisRate { rapid, accel });
        let rates = [axis(36000.0, 4.0), axis(36000.0, 4.0), axis(12000.0, 4.0), axis(7200.0, f64::INFINITY), None, None];
        parse_program(text, name, ParseOptions { rapid_rate: Some(12000.0), machine: Some(MachineMotion { rates, tool_gauge: Box::new(|_| [0.0; 3]), change_z: None, head: [false; 3] }), ..Default::default() })
    }

    /// Un ciclo che non può finire si ferma subito, in ogni linguaggio; uno che va avanti con una variabile o con la sola
    /// posizione, o una ripetizione uguale con un numero di volte, no.
    #[test]
    fn endless_loops_stop() {
        let run = |text: &str, name: &str| { let p = read(text, name); (p.moves.len(), p.warnings.iter().any(|w| w.skipped && w.message.contains("ciclo infinito"))) };
        for (text, name) in [
            ("G0 X0. Y0. Z0.\n#1=0\nWHILE [#1 LT 5] DO1\nG0 X10.\nX0.\nEND1\nM30\n", "a.nc"),
            ("G0 X0. Y0. Z0.\n#1=0\nWHILE [#1 LT 5] DO1\n#2=0\nWHILE [#2 LT 3] DO2\nG0 X[#2+1]\n#2=#2+1\nEND2\nG0 X0.\nEND1\nM30\n", "a.nc"),
            ("G0 X0. Y0. Z0.\nN10 G0 X10.\nX0.\nGOTO 10\n", "a.nc"),
            // Una variabile che cambia e torna com'era: con un contatore delle scritture il ciclo non si vedrebbe.
            ("G0 X0. Y0. Z0.\nN10 #100=0\nWHILE [#100 LT 3] DO2\nG0 X[#100+1]\n#100=#100+1\nEND2\nG0 X0.\nGOTO 10\n", "a.nc"),
            ("G17 G90\nG0 X0 Y0 Z0\nR1=0\nWHILE R1<5\nFOR R2=1 TO 3\nG0 X=R2\nENDFOR\nG0 X0\nENDWHILE\nM30\n", "a.mpf"),
            ("0 BEGIN PGM A MM\n1 LBL 1\n2 Q1 = 5\n3 L X+Q1 Y+0 Z+0 R0 FMAX\n4 Q1 = 0\n5 L X+Q1 R0 FMAX\n6 FN 12: IF +Q1 LT +5 GOTO LBL 1\n7 END PGM A MM\n", "a.h"),
            ("G17 G90\nG0 X0 Y0 Z0\nR1=0\nWHILE R1<5\nG0 X10\nG0 X0\nENDWHILE\nM30\n", "a.mpf"),
            ("0 BEGIN PGM A MM\n1 Q1 = 0\n2 LBL 1\n3 L X+10 Y+0 Z+0 R0 FMAX\n4 L X+0 R0 FMAX\n5 FN 12: IF +Q1 LT +5 GOTO LBL 1\n6 END PGM A MM\n", "a.h"),
        ] {
            let (n, stopped) = run(text, name);
            assert!(stopped && n > 10 && n < 100, "{n} {stopped}\n{text}");
        }
        assert_eq!(run("G0 X0. Y0. Z0.\n#1=0\nWHILE [#1 LT 500] DO1\nG0 X10.\nX0.\n#1=#1+1\nEND1\nM30\n", "a.nc"), (1000, false));
        assert_eq!(run("G0 X0. Y0. Z0.\nG91\nN10 G0 Z-1.\nIF [#5003 GT -50] GOTO 10\nM30\n", "a.nc"), (50, false));
        // Cambia solo il correttore raggio.
        assert_eq!(run("G0 X0. Y0. Z0.\n#13001=20.\nN10 G0 X10.\nX0.\n#13001=#13001-1.\nIF [#13001 GT 3.] GOTO 10\nM30\n", "a.nc"), (34, false));
        assert_eq!(run("G0 X0. Y0. Z0.\nG10 L12 P1 R20.\nN10 G0 X10.\nX0.\nG10 L12 P1 R[#13001-1.]\nIF [#13001 GT 3.] GOTO 10\nM30\n", "a.nc"), (34, false));
        assert_eq!(run("O1\nG0 X0. Y0. Z0.\nM98 P2 L50\nM30\nO2\n#1=0\nWHILE [#1 LT 1] DO1\nG0 X10.\nX0.\n#1=#1+1\nEND1\nM99\n", "a.nc"), (100, false));
    }

    /// Un commento staccato su un blocco numerato dà la misura all'utensile solo se ne nomina uno.
    #[test]
    fn a_note_is_not_the_tool() {
        let dia = |c: &str| read(&format!("0 BEGIN PGM A MM\n1 {c}\n2 TOOL CALL 1 Z S2000 F500\n3 L X+0 Y+0 Z+20 R0 FMAX M3\n4 END PGM A MM\n"), "a.h").tools[0].hint.dia;
        assert_eq!(["; SGROSSATURA FORO D30", "; FRESATURA CAVA D30", "; FRESA D12", "; PLANFRÄSER D50", "* - FORI D30"].map(dia), [6.0, 6.0, 12.0, 50.0, 30.0]);
    }

    /// Rapidi con le rampe, ogni asse al suo rapido; le rotazioni costano tempo anche insieme alle quote, e i tempi restano
    /// gli stessi se si ricalcolano.
    #[test]
    fn times_follow_the_axes() {
        let mut p = read("G0 X0 Y0 Z0 A0\nG0 X50.\nG0 X650. Y10.\nG0 Z100.\nG0 A90.\nG1 X660. A720. F500.\nG1 A0.\nG93 G1 X670. A90. F2.\nG94 G43.4 G1 X680. A180. F100.\nG0 X681. A0.\n", "t.nc");
        for _ in 0..2 {
            let dt = |line: usize| p.moves.iter().filter(|m| m.line == line).map(|m| m.dt).sum::<f64>();
            let near = |line: usize, want: f64| assert!((dt(line) - want).abs() < 1e-9, "riga {line}: {} invece di {want}", dt(line));
            near(1, 2.0 * (0.05f64 / 4.0).sqrt()); // 50 mm: non arriva a 36 m/min
            near(2, 0.6 / 0.6 + 0.6 / 4.0); // comanda X, che ci arriva
            near(3, 0.1 / 0.2 + 0.2 / 4.0); // Z è più lento
            near(4, 90.0 / 120.0);
            near(5, 10f64.hypot(630.0) / 500.0 * 60.0);
            near(6, 720.0 / 500.0 * 60.0);
            near(7, 30.0); // G93: il tempo programmato
            near(8, 6.0); // TCP: la punta fa 10 mm a 100 mm/min, A i suoi 90° in meno
            near(9, 180.0 / 120.0);
            assert!((p.stats.total_time - p.moves.iter().map(|m| m.dt).sum::<f64>()).abs() < 1e-9);
            retime(&mut p, 12000.0);
        }
    }
}
