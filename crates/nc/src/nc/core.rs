//! Nucleo comune dei lettori di programma (ISO/Fanuc/Haas, Siemens, Heidenhain): stato modale, movimenti e archi,
//! utensili e operazioni, cicli di foratura, trasformazioni di coordinate, coordinate macchina e compensazione raggio.
//! I lettori dei dialetti risolvono la sintassi e chiamano questi metodi con quote ASSOLUTE nel sistema di programma;
//! qui si applica la trasformazione attiva e si emettono i movimenti nel sistema dell'origine (G54…).
//!
//! Stesse corde, durate e avvisi della prima versione (`tests/golden.rs`).

use crate::gcode::{describe_tool, ArcSpan, MachineMotion, Modal, Move, Operation, ProgramTool, SpindleEvent, Warning, ARC, DWELL, FEED, RAPID, TOO_LONG, TOOL_COLORS};
use crate::i18n::tr;
use crate::{js, trf, Vec3};
use std::collections::{BTreeMap, HashMap};
use std::f64::consts::PI;
use std::hash::{DefaultHasher, Hash, Hasher};
use std::sync::Arc;

pub const ROTARY_RATE: f64 = 10800.0; // °/min, rapido degli assi rotativi
pub const ARC_TOLERANCE: f64 = 0.005; // mm, errore di corda massimo
pub const DEFAULT_FEED: f64 = 100.0; // mm/min se il programma non ne dichiara
const MAX_ARC_CHORDS: f64 = 2000.0;
/// Movimenti massimi: oltre si interrompe (cicli infiniti, programmi enormi).
pub const MAX_MOVES: usize = 4_000_000;
/// Ripetizioni o fori di una sola istruzione: oltre è un errore di battitura, e senza limite la lettura non finisce.
pub const MAX_REPEATS: i64 = 100_000;

// ---------------------------------------------------------------- trasformazioni affini (programma → origine)

/// Matrice 3×3 per righe e traslazione: p' = M·p + t.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine { pub m: [f64; 9], pub t: [f64; 3] }
pub const IDENTITY: Affine = Affine { m: [1., 0., 0., 0., 1., 0., 0., 0., 1.], t: [0.; 3] };
pub fn is_identity(a: &Affine) -> bool { a.m.iter().zip(IDENTITY.m).all(|(v, i)| (v - i).abs() < 1e-15) && a.t.iter().all(|v| *v == 0.0) }
fn is_diagonal(a: &Affine) -> bool { [1, 2, 3, 5, 6, 7].iter().all(|&i| a.m[i].abs() < 1e-15) }

/// a∘b: prima b, poi a.
pub fn compose(a: &Affine, b: &Affine) -> Affine {
    let (mut m, mut t) = ([0.0; 9], [0.0; 3]);
    for r in 0..3 {
        for c in 0..3 { m[r * 3 + c] = a.m[r * 3] * b.m[c] + a.m[r * 3 + 1] * b.m[3 + c] + a.m[r * 3 + 2] * b.m[6 + c]; }
        t[r] = a.m[r * 3] * b.t[0] + a.m[r * 3 + 1] * b.t[1] + a.m[r * 3 + 2] * b.t[2] + a.t[r];
    }
    Affine { m, t }
}
pub fn invert(a: &Affine) -> Affine {
    let [a0, a1, a2, a3, a4, a5, a6, a7, a8] = a.m;
    let (c0, c1, c2) = (a4 * a8 - a5 * a7, a5 * a6 - a3 * a8, a3 * a7 - a4 * a6);
    let det = a0 * c0 + a1 * c1 + a2 * c2;
    if det.abs() < 1e-15 { return IDENTITY; }
    let m = [c0, a2 * a7 - a1 * a8, a1 * a5 - a2 * a4, c1, a0 * a8 - a2 * a6, a2 * a3 - a0 * a5, c2, a1 * a6 - a0 * a7, a0 * a4 - a1 * a3].map(|v| v / det);
    let t = [0, 1, 2].map(|r| -(m[r * 3] * a.t[0] + m[r * 3 + 1] * a.t[1] + m[r * 3 + 2] * a.t[2]));
    Affine { m, t }
}
pub fn translate(x: f64, y: f64, z: f64) -> Affine { Affine { m: IDENTITY.m, t: [x, y, z] } }
pub fn scale(sx: f64, sy: f64, sz: f64, c: [f64; 3]) -> Affine {
    Affine { m: [sx, 0., 0., 0., sy, 0., 0., 0., sz], t: [c[0] * (1.0 - sx), c[1] * (1.0 - sy), c[2] * (1.0 - sz)] }
}
/// Rotazione di `deg` attorno all'asse k (0 X, 1 Y, 2 Z) passante per c.
pub fn rotation(k: usize, deg: f64, c: [f64; 3]) -> Affine {
    let a = deg * PI / 180.0;
    let (cs, sn) = (a.cos(), a.sin());
    let m = match k { 0 => [1., 0., 0., 0., cs, -sn, 0., sn, cs], 1 => [cs, 0., sn, 0., 1., 0., -sn, 0., cs], _ => [cs, -sn, 0., sn, cs, 0., 0., 0., 1.] };
    compose(&translate(c[0], c[1], c[2]), &compose(&Affine { m, t: [0.; 3] }, &translate(-c[0], -c[1], -c[2])))
}
pub fn apply(a: &Affine, p: [f64; 3]) -> [f64; 3] {
    if is_diagonal(a) { return [0, 1, 2].map(|i| p[i] * a.m[i * 4] + a.t[i]); } // le quote ignote (NaN) restano tali per asse
    let q = p.map(|v| if v.is_finite() { v } else { 0.0 });
    [0, 1, 2].map(|r| a.m[r * 3] * q[0] + a.m[r * 3 + 1] * q[1] + a.m[r * 3 + 2] * q[2] + a.t[r])
}
pub fn apply_dir(a: &Affine, d: [f64; 3]) -> [f64; 3] { [0, 1, 2].map(|r| a.m[r * 3] * d[0] + a.m[r * 3 + 1] * d[1] + a.m[r * 3 + 2] * d[2]) }

/// Indici degli assi del piano (u, v, normale) per G17/G18/G19.
pub fn plane_axes(plane: u8) -> [usize; 3] { match plane { 18 => [2, 0, 1], 19 => [1, 2, 0], _ => [0, 1, 2] } }
fn hypot3(v: [f64; 3]) -> f64 { (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt() }

// ---------------------------------------------------------------- entità per compensazione ed emissione

#[derive(Clone, Debug)]
struct Ent {
    arc: bool,
    line: usize,
    mv: u8,
    code: f64,
    a: [f64; 3],
    b: [f64; 3],
    // Solo archi: piano, centro nel piano (u, v), raggio, angolo iniziale, ampiezza con segno, quote lungo la normale.
    plane: u8,
    c: [f64; 2],
    r: f64,
    a0: f64,
    sweep: f64,
    z0: f64,
    z1: f64,
    /// Arco valido come `ArcSpan` (trasformazione conforme).
    span: bool,
    /// Estremo programmato (vertice) delle entità spostate dalla compensazione.
    raw: Option<[f64; 3]>,
}
impl Ent {
    fn line(line: usize, mv: u8, code: f64, a: [f64; 3], b: [f64; 3]) -> Self {
        Ent { arc: false, line, mv, code, a, b, plane: 17, c: [0.0; 2], r: 0.0, a0: 0.0, sweep: 0.0, z0: 0.0, z1: 0.0, span: false, raw: None }
    }
    #[allow(clippy::too_many_arguments)]
    fn arc(line: usize, code: f64, plane: u8, a: [f64; 3], b: [f64; 3], c: [f64; 2], r: f64, a0: f64, sweep: f64, z0: f64, z1: f64) -> Self {
        Ent { arc: true, line, mv: ARC, code, a, b, plane, c, r, a0, sweep, z0, z1, span: true, raw: None }
    }
}

pub struct CoreOptions {
    pub rapid_rate: f64,
    pub tool_comments: HashMap<i64, String>,
    pub first_z: Option<f64>,
    /// Zero di ogni origine in coordinate macchina (G54 = setup.g54): abilita G53, G28, G30 e i cambi di origine esatti.
    pub origins: Option<BTreeMap<String, Vec3>>,
    /// Compensazione raggio G41/G42 (RL/RR): applicata solo se attiva.
    pub compensation: bool,
    /// Raggio degli utensili per numero (dalla libreria dell'app), usato dalla compensazione.
    pub tool_radius: Option<Box<dyn Fn(f64) -> Option<f64> + Send>>,
    pub machine: Option<MachineMotion>,
}

#[derive(Clone, Debug)]
pub struct RotaryAxis { pub name: String, pub min: f64, pub max: f64, pub continuous: bool }

/// L'avviso con questa chiave dice che una parte del programma non è nel percorso (chiamata mancante, ciclo non simulato, riga
/// non capita, lettura interrotta) o non è come è scritto (utensile non orientato, smusso saltato); gli altri dicono solo come è stata letta.
fn skips(key: &str) -> bool {
    re!(r"^(?:maxmoves|runaway|alarm|mazatrol|syntax|eval|sub|depth$|goto|m97|m198|pgm|lbl|call|fn14|while|end\d|cyc[0-9A-Z]|nocyc|g75|g47|g150|g107|g68x|g10L|g\?|c7tab|kw|fk|g25|g50z|probe|arcR?\d|cc\d|cr\d|cp\d|lp\d|pole|pattern|pat\d|holes|toolr|pocketsmall|pocket\d|plane[A-Z]|planeturn|g531|cycle800r|cycplane|lathe-draw|rnd|compArc|profile)").is_match(key)
}

pub struct Core {
    pub opts: CoreOptions,
    pub moves: Vec<Move>,
    pub arcs: Vec<ArcSpan>,
    pub warnings: Vec<Warning>,
    warned: HashMap<String, usize>,
    /// Salti all'indietro per riga d'arrivo: com'era l'esecuzione l'ultima volta e quante volte di fila era così (vedi `go_back`).
    laps: HashMap<usize, (u64, u32)>,
    /// Impronta delle variabili scritte: due stati uguali hanno la stessa (vedi `wrote`).
    vars: u64,
    pub tools: Vec<ProgramTool>,
    tool_by_num: HashMap<i64, usize>,
    pub operations: Vec<Operation>,
    pub spindle_events: Vec<SpindleEvent>,
    /// Assi rotativi usati, nell'ordine in cui compaiono.
    pub rotary_used: Vec<String>,
    /// Zero delle origini definite dal programma (G10, variabili #5221…), coordinate macchina.
    pub defined_origins: BTreeMap<String, Vec3>,
    /// Il programma usa coordinate macchina (G53, G28, G30): va riletto se cambiano le origini.
    pub machine_moves: bool,

    pub modal: Arc<Modal>,
    wcs_from: Option<String>,
    /// Posizione nel sistema dell'origine attiva (uscita) e nel sistema di programma (prima delle trasformazioni).
    pub pos: [f64; 3],
    pub ppos: [f64; 3],
    pub rot: Vec3,
    pub feed: f64,
    /// 94 mm/min, 95 mm/giro, 93 tempo inverso (1/min).
    pub feed_mode: u8,
    pub tool_index: i64,
    /// `MachineMotion::tool_gauge` dell'utensile montato (0 senza utensile).
    pub gauge: Vec3,
    /// Gli assi che adesso stanno a una quota macchina (vedi `Move::home`) e quelli che ci stavano alla partenza (tornio).
    pub home: [bool; 3],
    pub start: [bool; 3],
    /// Tornio: gli assi a cui il programma non ha ancora dato una quota assoluta da quando la torretta è a una quota macchina
    /// (vedi `set_position` del lettore ISO).
    pub untold: [bool; 3],
    /// Operazioni già segnalate per il mandrino fermo: una volta ciascuna.
    still: usize,
    /// Righe che tagliano ancora con il mandrino acceso anche se lette dopo M5 (vedi `stop_spindle`).
    stopping: std::ops::RangeInclusive<usize>,
    pub next_tool: Option<i64>,
    pub ended: bool,
    pub last_comment: Option<String>,
    pub last_comment_line: i64,
    xf: Affine,
    xf_inv: Affine,
    plain: bool,
    tcp_on: bool,
    tilted: bool,

    // Compensazione raggio
    comp_side: i8,
    pub comp_radius: f64,
    pending: Option<(Ent, bool)>,
    tail: Vec<Ent>,
    pending_startup: bool,
    /// Valori dei correttori D (G10 L12, #2001…): raggio per numero.
    pub d_register: HashMap<i64, f64>,
}

impl Core {
    pub fn new(opts: CoreOptions) -> Self {
        let pos = [f64::NAN, f64::NAN, opts.first_z.unwrap_or(25.0)];
        Core {
            opts, moves: Vec::new(), arcs: Vec::new(), warnings: Vec::new(), warned: HashMap::new(), laps: HashMap::new(), vars: 0, tools: Vec::new(),
            tool_by_num: HashMap::new(), operations: Vec::new(), spindle_events: Vec::new(), rotary_used: Vec::new(),
            defined_origins: BTreeMap::new(), machine_moves: false, modal: Arc::new(Modal::default()), wcs_from: None,
            pos, ppos: pos, rot: [0.0; 3], feed: 0.0, feed_mode: 94, tool_index: -1, gauge: [0.0; 3], home: [false; 3], start: [false; 3], untold: [false; 3], still: usize::MAX, stopping: 1..=0, next_tool: None, ended: false,
            last_comment: None, last_comment_line: -10, xf: IDENTITY, xf_inv: IDENTITY, plain: true, tcp_on: false, tilted: false,
            comp_side: 0, comp_radius: 0.0, pending: None, tail: Vec::new(), pending_startup: false, d_register: HashMap::new(),
        }
    }

    pub fn warn(&mut self, key: &str, line: usize, message: &str) {
        if let Some(&k) = self.warned.get(key) { self.warnings[k].count += 1; return; }
        self.warned.insert(key.to_string(), self.warnings.len());
        self.warnings.push(Warning { line, message: message.to_string(), count: 1, skipped: skips(key) });
    }
    /// La variabile `name` è passata da `old` a `new`: aggiorna l'impronta senza riguardare le altre.
    pub fn wrote(&mut self, name: impl Hash, old: Option<f64>, new: Option<f64>) {
        let mark = |v: Option<f64>| v.map_or(0, |v| { let mut h = DefaultHasher::new(); (&name, v.to_bits()).hash(&mut h); h.finish() });
        self.vars ^= mark(old) ^ mark(new);
    }
    /// Correttore raggio `n` scritto dal programma (G10 L12, #13001…): conta come una variabile.
    pub fn set_radius(&mut self, n: i64, r: f64) {
        let old = self.d_register.insert(n, r);
        self.wrote(("D", n), old, Some(r));
    }
    /// Un salto all'indietro alla riga `to`, con le variabili locali e le chiamate in corso in `state`. Dieci volte di fila con tutto
    /// uguale, posizione compresa: il ciclo non può più finire, e l'esecuzione si ferma.
    /// shortcut: un ciclo infinito che cambia una variabile a ogni giro arriva fino a `MAX_MOVES`; un limite più basso
    /// taglierebbe anche le macro lunghe.
    pub fn go_back(&mut self, to: usize, line: usize, state: impl Hash) {
        let mut h = DefaultHasher::new();
        (state, self.vars, [self.pos, self.ppos, self.rot].map(|p| p.map(f64::to_bits))).hash(&mut h);
        let (now, lap) = (h.finish(), self.laps.entry(to).or_default());
        *lap = (now, if lap.0 == now { lap.1 + 1 } else { 0 });
        if lap.1 < 10 { return; }
        self.warn("runaway", line, tr("Esecuzione interrotta: ciclo infinito, si ripete senza cambiare variabili né posizione"));
        self.ended = true;
    }
    pub fn use_rotary(&mut self, name: &str) { if !self.rotary_used.iter().any(|r| r == name) { self.rotary_used.push(name.to_string()); } }

    pub fn origin_of(&self, label: &str) -> Option<Vec3> {
        let o = self.opts.origins.as_ref()?;
        self.defined_origins.get(label).or_else(|| o.get(label)).or_else(|| self.defined_origins.get("G54")).or_else(|| o.get("G54")).copied()
    }

    /// Cambia lo stato modale: `f` modifica una copia (gli oggetti modali dei movimenti già emessi restano).
    pub fn set_modal(&mut self, f: impl FnOnce(&mut Modal)) {
        let mut next = (*self.modal).clone();
        f(&mut next);
        if next.wcs != self.modal.wcs {
            if let (Some(from), Some(to)) = (self.origin_of(&self.modal.wcs), self.origin_of(&next.wcs)) {
                // Origini note: la posizione passa nel nuovo sistema, il movimento seguente parte già da lì.
                self.flush_comp();
                for k in 0..3 { self.pos[k] = self.pos[k] + from[k] - to[k]; }
                self.modal = Arc::new(next);
                self.ppos = apply(&self.xf_inv, self.pos);
                return;
            }
            if !self.moves.is_empty() && self.wcs_from.is_none() { self.wcs_from = Some(self.modal.wcs.clone()); }
        }
        self.modal = Arc::new(next);
    }

    // ---------------------------------------------------------------- trasformazione attiva

    pub fn frame(&self) -> &Affine { &self.xf }
    pub fn set_frame(&mut self, a: Affine) {
        self.flush_comp();
        self.xf = a;
        self.xf_inv = invert(&a);
        self.plain = is_identity(&a);
        self.ppos = apply(&self.xf_inv, self.pos);
        // Piano inclinato (l'asse Z del programma non è più verticale): il lettore emette la punta nel pezzo, come in TCP.
        self.tilted = a.m[2].abs() > 1e-9 || a.m[5].abs() > 1e-9;
        self.update_tcp();
    }
    /// TCP esplicito (G43.4/G43.5, M128, FUNCTION TCPM, TRAORI) acceso o spento.
    pub fn set_tcp(&mut self, on: bool) { self.tcp_on = on; self.update_tcp(); }
    fn update_tcp(&mut self) {
        let on = self.tcp_on || self.tilted;
        if on == self.modal.tcp { return; }
        let mut m = (*self.modal).clone();
        m.tcp = on;
        self.modal = Arc::new(m);
    }
    /// Quota di programma → sistema dell'origine.
    pub fn out(&self, p: [f64; 3]) -> [f64; 3] { if self.plain { p } else { apply(&self.xf, p) } }
    /// Sistema dell'origine → quota di programma.
    pub fn to_program(&self, p: [f64; 3]) -> [f64; 3] { if self.plain { p } else { apply(&self.xf_inv, p) } }

    // ---------------------------------------------------------------- utensili e operazioni

    pub fn use_tool(&mut self, num: i64, line_index: usize, inline_comment: &str) -> usize {
        if let Some(&k) = self.tool_by_num.get(&num) { return k; }
        let comment = self.opts.tool_comments.get(&num).cloned().unwrap_or_else(|| inline_comment.to_string());
        let index = self.tools.len();
        self.tools.push(ProgramTool { hint: describe_tool(num as f64, &comment), color: TOOL_COLORS[index % TOOL_COLORS.len()].into(), first_line: line_index, index, time: 0.0, source: None, label: None, turning: false });
        self.tool_by_num.insert(num, index);
        index
    }
    /// Cambio utensile (M6, TOOL CALL): nuova operazione se l'utensile cambia.
    pub fn change_tool(&mut self, line_index: usize, comment: &str, name: Option<String>) {
        let Some(next) = self.next_tool else { return };
        self.flush_comp();
        let idx = self.use_tool(next, line_index, comment);
        if idx as i64 == self.tool_index { return; }
        self.raise_to_change(line_index);
        self.mount(idx);
        // Su una fresatrice il cambio ferma il mandrino; la torretta di un tornio no.
        if self.opts.machine.as_ref().is_some_and(|m| m.change_z.is_some()) { self.set_modal(|m| m.spindle_dir = 0); }
        let tool = &self.tools[idx];
        let named = name.or_else(|| self.last_comment.clone().filter(|_| line_index as i64 - self.last_comment_line <= 4));
        let name = named.unwrap_or_else(|| if tool.hint.name.is_empty() { trf!("Utensile T{}", js::fmt(tool.hint.num)) } else { tool.hint.name.clone() });
        self.operations.push(Operation { tool: idx, name, line: line_index, start_move: self.moves.len(), end_move: 0, end_line: 0, t0: 0.0, t1: 0.0 });
    }
    /// M6 su una fresatrice: prima di cambiare il mandrino sale da solo alla quota del cambio, se ha già lavorato e il
    /// programma non l'ha già portato a una quota macchina. Con testa inclinata o TCP resta dov'è: lì la Z non basta.
    fn raise_to_change(&mut self, line_index: usize) {
        let Some((z, head)) = self.opts.machine.as_ref().and_then(|m| Some((m.change_z?, m.head))) else { return };
        let Some(o) = self.origin_of(&self.modal.wcs) else { return };
        if self.tool_index < 0 || self.home[2] || self.modal.tcp || (0..3).any(|k| head[k] && self.rot[k] != 0.0) { return; }
        if !self.moves.iter().any(|m| m.kind == FEED || m.kind == ARC) { return; }
        // Già più in alto: con un'altra G54 la salita ci sarebbe, si rilegge.
        if self.pos[2] + o[2] + self.gauge[2] >= z { self.machine_moves = true; return; }
        // La sola salita non fa rileggere il programma: la riallinea `move_changes` (vedi anche `push`).
        let explicit = self.machine_moves;
        self.machine_line(line_index, RAPID, 28.0, [f64::NAN, f64::NAN, z], "M6");
        self.machine_moves = explicit;
    }
    /// Monta l'utensile `idx`. Il naso del mandrino (la torretta) non si muove: sugli assi a una quota macchina la punta si
    /// sposta della differenza di lunghezza. I movimenti senza utensile diventano del primo (`parse_program`): anche i loro.
    pub fn mount(&mut self, idx: usize) {
        let gauge = self.opts.machine.as_ref().map_or([0.0; 3], |m| (m.tool_gauge)(&self.tools[idx].hint));
        let d = [0, 1, 2].map(|k| self.gauge[k] - gauge[k]);
        if self.tool_index < 0 && d != [0.0; 3] {
            let mut home = self.start;
            for m in &mut self.moves {
                for (k, (from, to)) in [(&mut m.x0, &mut m.x1), (&mut m.y0, &mut m.y1), (&mut m.z0, &mut m.z1)].into_iter().enumerate() {
                    if home[k] { *from += d[k]; }
                    if m.home[k] { *to += d[k]; }
                }
                home = m.home;
                m.len = hypot3([m.x1 - m.x0, m.y1 - m.y0, m.z1 - m.z0]);
            }
        }
        (self.gauge, self.tool_index) = (gauge, idx as i64);
        if (0..3).any(|k| self.home[k] && d[k] != 0.0) {
            for k in 0..3 { if self.home[k] { self.pos[k] += d[k]; } }
            self.ppos = self.to_program(self.pos);
        }
    }
    pub fn set_spindle(&mut self, line_index: usize, s: f64) {
        self.set_modal(|m| m.spindle = s);
        if self.spindle_events.last().map(|e| e.s) != Some(s) { self.spindle_events.push(SpindleEvent { line: line_index, s }); }
    }
    /// Avanzamento per il movimento (modi G93/G95 convertiti in mm/min). `r`: raggio medio del movimento, per G96
    /// (su una sfacciatura a giri non limitati dà il tempo esatto).
    fn feed_for(&self, len: f64, r: f64) -> f64 {
        match self.feed_mode {
            95 => self.feed * self.modal.rpm_at(r).max(1.0),
            93 => if self.feed > 0.0 { len * self.feed } else { 0.0 },
            _ => self.feed,
        }
    }

    // ---------------------------------------------------------------- emissione

    /// Movimento lineare nel sistema dell'origine (come il `pushMove` originale).
    fn push(&mut self, line_index: usize, kind: u8, code: f64, to: [f64; 3], duration: f64) {
        // Quote ignote (NaN): partenza = arrivo per quell'asse, e viceversa (come il parser originale).
        let p = self.pos;
        let x0 = if p[0].is_finite() { p[0] } else { to[0] };
        let y0 = if p[1].is_finite() { p[1] } else { to[1] };
        let z0 = if p[2].is_finite() { p[2] } else { to[2] };
        let x1 = if to[0].is_finite() { to[0] } else { x0 };
        let y1 = if to[1].is_finite() { to[1] } else { y0 };
        let z1 = if to[2].is_finite() { to[2] } else { z0 };
        if !(x1.is_finite() && y1.is_finite() && z1.is_finite()) {
            if x1.is_finite() { self.pos[0] = x1; }
            if y1.is_finite() { self.pos[1] = y1; }
            if z1.is_finite() { self.pos[2] = z1; }
            self.sync_program();
            return;
        }
        let len = ((x1 - x0).powi(2) + (y1 - y0).powi(2) + (z1 - z0).powi(2)).sqrt();
        self.pos = [x1, y1, z1];
        // Dopo la salita di M6 solo un G0 assoluto non dipende da quanto è salito: G91, cicli e il resto fanno rileggere.
        if self.home[2] && kind != DWELL && !(code == 0.0 && self.modal.abs && self.plain && self.comp_side == 0) { self.machine_moves = true; }
        for (k, d) in [x1 - x0, y1 - y0, z1 - z0].into_iter().enumerate() { self.home[k] &= d.abs() < 1e-9; }
        self.sync_program();
        let from_wcs = if kind != DWELL { self.wcs_from.clone().filter(|w| *w != self.modal.wcs) } else { None };
        if kind != DWELL { self.wcs_from = None; }
        if kind != DWELL && len < 1e-9 && from_wcs.is_none() { return; }
        if self.moves.len() >= MAX_MOVES {
            self.warn("maxmoves", line_index, &format!("{}: {}", tr(TOO_LONG), trf!("simulati i primi {} movimenti", js::it_int(MAX_MOVES as u64))));
            self.ended = true;
            return;
        }
        let mut f = if kind == RAPID || kind == DWELL || self.feed_mode == 94 { self.feed } else { self.feed_for(len, (x0.abs() + x1.abs()) / 2.0) };
        if kind != RAPID && kind != DWELL && !(f > 0.0) {
            self.warn("feed", line_index, tr("Avanzamento non definito: uso 100 mm/min"));
            f = DEFAULT_FEED;
        }
        self.check_spindle(line_index, kind, code, z1 - z0);
        self.moves.push(Move {
            line: line_index, kind, code, x0, y0, z0, x1, y1, z1, len, dt: if kind == DWELL { duration } else { 0.0 },
            feed: if kind == RAPID { self.opts.rapid_rate } else { f }, tool: self.tool_index, modal: self.modal.clone(), rot: self.rot,
            from_wcs, rotary: false, home: self.home, timed: self.feed_mode == 93, t0: 0.0, t1: 0.0,
        });
    }

    /// M5: ha effetto a fine blocco, quindi non vale per il movimento della sua riga, né per quelli prima che la
    /// compensazione raggio tiene ancora in sospeso.
    pub fn stop_spindle(&mut self, line_index: usize) {
        if self.modal.spindle_dir != 0 { self.stopping = self.pending.as_ref().map_or(line_index, |(e, _)| e.line)..=line_index; }
        self.set_modal(|m| m.spindle_dir = 0);
    }
    /// Avviso, uno per operazione, se si taglia a mandrino fermo. Non per gli utensili motorizzati, le maschiature (il ciclo
    /// avvia il mandrino da solo), le risalite e i programmi con il tastatore (G31).
    fn check_spindle(&mut self, line_index: usize, kind: u8, code: f64, dz: f64) {
        if !(kind == FEED || kind == ARC) || self.modal.spindle_dir != 0 || self.modal.live || dz > 0.0 || self.still == self.operations.len() { return; }
        if self.opts.machine.is_none() || [53.0, 74.0, 84.0, 195.0, 196.0].contains(&code) || self.warned.contains_key("g31") || self.stopping.contains(&line_index) { return; }
        self.still = self.operations.len();
        self.warn("still", line_index, tr("Lavorazione a mandrino fermo: manca M3 o M4 prima del taglio (M5 e il cambio utensile lo fermano)"));
    }

    /// Senza trasformazioni né compensazione la quota di programma è la posizione emessa (anche con l'arrotondamento
    /// dell'ultima corda di un arco), come nel parser originale.
    fn sync_program(&mut self) { if self.plain && !self.comp_active() { self.ppos = self.pos; } }

    fn emit(&mut self, e: Ent) {
        if !e.arc { self.push(e.line, e.mv, e.code, e.b, 0.0); return; }
        let [a0i, a1i, a2i] = plane_axes(e.plane);
        let r = e.r;
        let step = if r > ARC_TOLERANCE { (PI / 36.0).min(2.0 * (1.0 - ARC_TOLERANCE / r).acos()) } else { PI / 4.0 };
        let n = MAX_ARC_CHORDS.min((e.sweep.abs() / step).ceil().max(1.0)) as usize;
        let first = self.moves.len();
        let s: [f64; 3] = [0, 1, 2].map(|i| if self.pos[i].is_finite() { self.pos[i] } else { e.a[i] });
        for k in 1..=n {
            let t = k as f64 / n as f64;
            let a = e.a0 + e.sweep * t;
            let mut p = [0.0; 3];
            p[a0i] = e.c[0] + a.cos() * r;
            p[a1i] = e.c[1] + a.sin() * r;
            p[a2i] = e.z0 + (e.z1 - e.z0) * t;
            if k == n { p[a0i] = e.b[a0i]; p[a1i] = e.b[a1i]; }
            self.push(e.line, ARC, e.code, p, 0.0);
        }
        if e.span && self.moves.len() > first {
            self.arcs.push(ArcSpan { first, last: self.moves.len() - 1, plane: e.plane, du: e.c[0] - s[a0i], dv: e.c[1] - s[a1i], sweep: e.sweep });
        }
    }

    /// Sosta o rotazione sul posto (durata in s).
    pub fn dwell(&mut self, line_index: usize, code: f64, seconds: f64, rotary: bool) {
        self.flush_comp();
        let n = self.moves.len();
        self.push(line_index, DWELL, code, self.pos, seconds);
        if rotary && self.moves.len() > n { self.moves[n].rotary = true; }
    }

    /// Movimento lineare verso una quota di programma ASSOLUTA (NaN = asse non programmato, resta).
    pub fn line(&mut self, line_index: usize, kind: u8, code: f64, target: [f64; 3]) {
        let pp = self.ppos;
        let p = [0, 1, 2].map(|k| if target[k].is_finite() { target[k] } else { pp[k] });
        // Estremo programmato di partenza: serve solo alla compensazione (la posizione emessa è spostata).
        let from = if self.opts.compensation { self.out(pp) } else { self.pos };
        self.ppos = p;
        let b = if self.plain { p } else { apply(&self.xf, p) };
        self.entity(Ent::line(line_index, kind, code, from, b));
    }

    /// Arco G2/G3 nel piano attivo verso `end` (quote di programma assolute, NaN = invariato). Centro assoluto nel piano
    /// (u, v) oppure raggio con segno (R negativo = arco oltre 180°). `turns`: giri completi aggiuntivi (eliche).
    pub fn arc(&mut self, line_index: usize, cw: bool, end: [f64; 3], centre: Option<[f64; 2]>, radius: Option<f64>, turns: f64) {
        let plane = self.modal.plane;
        let [a0i, a1i, a2i] = plane_axes(plane);
        let target = [0, 1, 2].map(|k| if end[k].is_finite() { end[k] } else { self.ppos[k] });
        let start = [0, 1, 2].map(|i| if self.ppos[i].is_finite() { self.ppos[i] } else { target[i] });
        let (s, e) = ([start[a0i], start[a1i]], [target[a0i], target[a1i]]);
        let c: [f64; 2];
        if let Some(radius) = radius {
            let (dx, dy) = (e[0] - s[0], e[1] - s[1]);
            let d = dx.hypot(dy);
            if d < 1e-9 { self.warn(&format!("arcR{line_index}"), line_index, tr("Arco R con estremi coincidenti ignorato")); return; }
            if radius.abs() * 2.0 < d - 1e-3 { self.warn("arcRsmall", line_index, tr("Raggio R minore di metà corda: arco portato a mezza circonferenza")); }
            let h = (radius * radius - d * d / 4.0).max(0.0).sqrt();
            let sgn = (if cw { -1.0 } else { 1.0 }) * (if radius > 0.0 { 1.0 } else { -1.0 });
            c = [(s[0] + e[0]) / 2.0 - dy / d * h * sgn, (s[1] + e[1]) / 2.0 + dx / d * h * sgn];
        } else {
            c = centre.unwrap_or([0.0; 2]);
        }
        let r = (s[0] - c[0]).hypot(s[1] - c[1]);
        let r_end = (e[0] - c[0]).hypot(e[1] - c[1]);
        if radius.is_none() && (r - r_end).abs() > 0.01f64.max(r * 1e-3) {
            self.warn("arcRadius", line_index, &trf!("Arco con raggio iniziale e finale diversi ({} / {} mm): percorso approssimato", js::fixed(r, 3), js::fixed(r_end, 3)));
        }
        let a0 = (s[1] - c[1]).atan2(s[0] - c[0]);
        let mut sweep = (e[1] - c[1]).atan2(e[0] - c[0]) - a0;
        let closed = (e[0] - s[0]).hypot(e[1] - s[1]) < 1e-6;
        if cw { if sweep >= -1e-9 { sweep -= PI * 2.0; } } else if sweep <= 1e-9 { sweep += PI * 2.0; }
        if closed && radius.is_none() { sweep = if cw { -PI * 2.0 } else { PI * 2.0 }; }
        if turns > 0.0 { sweep += (if cw { -1.0 } else { 1.0 }) * PI * 2.0 * turns; }
        self.ppos = target;
        let (z0, z1) = (start[a2i], target[a2i]);
        let code = if cw { 2.0 } else { 3.0 };
        if self.plain {
            self.entity(Ent::arc(line_index, code, plane, start, target, c, r, a0, sweep, z0, z1));
            return;
        }
        // Con trasformazione: arco conforme (rotazione nel piano, scala uniforme, specchio) → arco nel piano d'uscita;
        // altrimenti (scala non uniforme, piano inclinato) solo corde.
        let (mut eu, mut ev, mut en) = ([0.0; 3], [0.0; 3], [0.0; 3]);
        eu[a0i] = 1.0; ev[a1i] = 1.0; en[a2i] = 1.0;
        let (lu, lv, ln) = (apply_dir(&self.xf, eu), apply_dir(&self.xf, ev), apply_dir(&self.xf, en));
        let (nu, nv) = (hypot3(lu), hypot3(lv));
        let principal = [17u8, 18, 19].into_iter().find(|&pl| { let k = plane_axes(pl)[2]; (ln[k].abs() - hypot3(ln)).abs() < 1e-9 });
        let conformal = principal.is_some() && (nu - nv).abs() < 1e-9 * nu && (lu[0] * lv[0] + lu[1] * lv[1] + lu[2] * lv[2]).abs() < 1e-9 * nu * nv
            && (hypot3(ln) - nu).abs() < 1e-9 * nu;
        let out_end = self.out(target);
        if let (true, Some(principal)) = (conformal, principal) {
            let [b0, b1, b2] = plane_axes(principal);
            let mut cc = [0.0; 3];
            cc[a0i] = c[0]; cc[a1i] = c[1]; cc[a2i] = z0;
            let (oc, os) = (self.out(cc), self.out(start));
            let det = lu[b0] * lv[b1] - lu[b1] * lv[b0];
            let oa0 = (os[b1] - oc[b1]).atan2(os[b0] - oc[b0]);
            let code = if (det < 0.0) != cw { 2.0 } else { 3.0 };
            self.entity(Ent::arc(line_index, code, principal, os, out_end, [oc[b0], oc[b1]], r * nu, oa0, if det < 0.0 { -sweep } else { sweep }, os[b2], out_end[b2]));
            return;
        }
        self.flush_comp();
        let step = if r > ARC_TOLERANCE { (PI / 36.0).min(2.0 * (1.0 - ARC_TOLERANCE / (r * nu.max(nv))).acos()) } else { PI / 4.0 };
        let n = MAX_ARC_CHORDS.min((sweep.abs() / step).ceil().max(1.0)) as usize;
        for k in 1..=n {
            let t = k as f64 / n as f64;
            let a = a0 + sweep * t;
            let mut p = [0.0; 3];
            p[a0i] = c[0] + a.cos() * r; p[a1i] = c[1] + a.sin() * r; p[a2i] = z0 + (z1 - z0) * t;
            let to = if k == n { out_end } else { self.out(p) };
            self.push(line_index, ARC, code, to, 0.0);
        }
    }

    /// Movimento in coordinate macchina (G53; secondo tratto di G28/G30): gli assi indicati vanno alla quota macchina,
    /// gli altri restano. Senza posizione delle origini non si può simulare. Le quote sono del naso del mandrino o della torretta.
    // shortcut: la lunghezza si toglie lungo Z; con TCP o testa inclinata e rotativi diversi da zero non è esatta, da fare
    // con la cinematica inversa (`machine_kinematics`) se servono quei ritiri.
    pub fn machine_line(&mut self, line_index: usize, kind: u8, code: f64, machine: [f64; 3], what: &str) {
        let Some(o) = self.origin_of(&self.modal.wcs.clone()) else {
            self.warn(&format!("g{}", js::fmt(code)), line_index, &trf!("{} non simulato: posizione invariata", what));
            return;
        };
        self.flush_comp();
        self.machine_moves = true;
        let to = [0, 1, 2].map(|k| if machine[k].is_finite() { machine[k] - o[k] - self.gauge[k] } else { self.pos[k] });
        let n = self.moves.len();
        self.push(line_index, kind, code, to, 0.0);
        for k in 0..3 {
            if !machine[k].is_finite() { continue; }
            (self.home[k], self.untold[k]) = (true, true);
            if let Some(m) = self.moves.get_mut(n) { m.home[k] = true; }
        }
        self.ppos = self.to_program(self.pos);
    }

    // ---------------------------------------------------------------- cicli fissi

    /// Numero di ripetizioni scritto nel programma, al più `MAX_REPEATS` (con un avviso).
    pub fn repeats(&mut self, line_index: usize, n: f64) -> i64 { self.grid(line_index, n, 1.0).0 }
    /// Colonne e righe di uno schema di fori: anche il loro prodotto sta in `MAX_REPEATS`.
    pub fn grid(&mut self, line_index: usize, nx: f64, ny: f64) -> (i64, i64) {
        let (nx, ny, max) = (js::round(nx).max(0.0), js::round(ny).max(0.0), MAX_REPEATS as f64);
        if nx < 1.0 || ny < 1.0 { return (0, 0); }
        if nx * ny <= max { return (nx as i64, ny as i64); }
        self.warn(&format!("repeats{line_index}"), line_index, &trf!("Troppe ripetizioni in un blocco: simulate le prime {}", js::it_int(MAX_REPEATS as u64)));
        let nx = nx.min(max);
        (nx as i64, ny.min((max / nx).floor()) as i64)
    }

    /// Un foro di ciclo fisso (G73…G89, CYCLE8x, CYCL DEF 20x) in quote di programma: posizione, piano R, fondo Z,
    /// quota di ritorno, incremento Q, sosta P (s). Lungo l'asse utensile di programma (anche su piano inclinato).
    pub fn hole(&mut self, line_index: usize, code: f64, h: Hole) {
        self.flush_comp();
        let Hole { x, y, r, z, back, q, p } = h;
        let here = self.ppos[2];
        let rr = |c: &mut Self, zz: f64| c.line(line_index, RAPID, code, [x, y, zz]);
        let ff = |c: &mut Self, zz: f64| c.line(line_index, FEED, code, [x, y, zz]);
        if code == 87.0 {
            // Alesatura posteriore: rapido al fondo (R sotto il pezzo), avanzamento in salita fino a Z, ritorno al piano iniziale.
            rr(self, here); rr(self, r); ff(self, z); rr(self, back);
            return;
        }
        rr(self, here); rr(self, r);
        if (code == 83.0 || code == 73.0) && q > 0.0 {
            // Q minuscolo: al più 1000 tratti, altrimenti il ciclo non finisce (i passi sotto 1e-9 non contano nei movimenti).
            let (q, mut depth) = (q.max((r - z).abs() / 1000.0), r);
            for _ in 0..1000 {
                if depth <= z + 1e-9 { break; }
                let next = z.max(depth - q);
                if depth != r && code == 83.0 { rr(self, depth + 0.5); }
                ff(self, next);
                depth = next;
                if depth > z + 1e-9 { rr(self, if code == 83.0 { r } else { depth + 0.5 }); }
                if code == 73.0 && depth > z + 1e-9 { rr(self, depth); }
            }
        } else {
            ff(self, z);
        }
        if [82.0, 89.0, 76.0, 88.0].contains(&code) && p > 0.0 { self.dwell(line_index, code, p, false); }
        if [84.0, 74.0, 85.0, 89.0].contains(&code) { ff(self, r); }
        rr(self, back);
    }

    /// Orienta gli assi rotativi della macchina sull'asse utensile `n` (versore nel sistema dell'origine):
    /// G53.1, PLANE … TURN, CYCLE800 con allineamento. Tra le due soluzioni sceglie quella entro i limiti; `negative`
    /// preferisce l'angolo di inclinazione negativo. Restituisce false se la macchina non ha gli assi rotativi che servono.
    pub fn align_tool(&mut self, line_index: usize, n: [f64; 3], rotary: Option<&[RotaryAxis]>, negative: bool) -> bool {
        let rotary = rotary.unwrap_or(&[]);
        let has = |k: &str| rotary.iter().any(|a| a.name == k) || self.rotary_used.iter().any(|r| r == k);
        let within = |name: &str, v: f64| rotary.iter().find(|x| x.name == name).is_none_or(|a| a.continuous || (v >= a.min - 1e-6 && v <= a.max + 1e-6));
        let deg = |v: f64| v * 180.0 / PI;
        let pick = |cand: [Vec3; 2], ok: &dyn Fn(&Vec3) -> bool| {
            let order = if negative { [cand[1], cand[0]] } else { cand };
            order.into_iter().find(|r| ok(r)).unwrap_or(order[0])
        };
        // Il residuo di un angolo arrotondato nel programma (0,001°) non chiede un altro rotativo: fino a 0,06° va bene così.
        const DUST: f64 = 1e-3;
        let tilt0 = n[2].clamp(-1.0, 1.0).acos();
        let flip = |c: f64| c + if c > 0.0 { -180.0 } else { 180.0 };
        let rot: Vec3 = if has("C") && (has("A") || !has("B")) {
            // A/C: asse = (sin a sin c, −sin a cos c, cos a)
            let c = if tilt0.sin().abs() < 1e-9 { self.rot[2] } else { deg(n[0].atan2(-n[1])) };
            pick([[deg(tilt0), 0.0, c], [-deg(tilt0), 0.0, flip(c)]], &|r| within("A", r[0]) && within("C", r[2]))
        } else if has("C") && has("B") {
            let c = if tilt0.sin().abs() < 1e-9 { self.rot[2] } else { deg(n[1].atan2(n[0])) };
            pick([[0.0, deg(tilt0), c], [0.0, -deg(tilt0), flip(c)]], &|r| within("B", r[1]) && within("C", r[2]))
        } else if has("A") && n[0].abs() < DUST {
            [deg((-n[1]).atan2(n[2])), 0.0, 0.0]
        } else if has("B") && n[1].abs() < DUST {
            [0.0, deg(n[0].atan2(n[2])), 0.0]
        } else {
            // Senza i rotativi che servono va bene solo se l'utensile è già dritto.
            return tilt0 < DUST;
        };
        let sweep = js::max(&[0, 1, 2].map(|k| (rot[k] - self.rot[k]).abs()));
        for (k, l) in ["A", "B", "C"].into_iter().enumerate() { if rot[k] != 0.0 || self.rot[k] != 0.0 { self.use_rotary(l); } }
        self.rot = rot;
        if sweep > 0.0 { self.dwell(line_index, 0.0, sweep / ROTARY_RATE * 60.0, true); }
        true
    }
    /// Raggio dell'utensile attivo: libreria, poi diametro scritto nel commento; None se ignoto (niente valore inventato).
    pub fn active_tool_radius(&self) -> Option<f64> {
        let tool = self.tools.get(usize::try_from(self.tool_index).ok()?)?;
        if let Some(lib) = self.opts.tool_radius.as_ref().and_then(|f| f(tool.hint.num)) { return Some(lib); }
        crate::re!(r"(?i)\bD(?:IA(?:M)?)?\s*=?\s*\d|[ØΦ]\s*\d|\d\s*MM\b").is_match(&tool.hint.comment).then_some(tool.hint.dia / 2.0)
    }
    /// Assi rotativi a zero (fine piano inclinato con riposizionamento).
    pub fn reset_rotary(&mut self, line_index: usize) {
        let sweep = js::max(&self.rot.map(f64::abs));
        if !(sweep > 0.0) { return; }
        self.rot = [0.0; 3];
        self.dwell(line_index, 0.0, sweep / ROTARY_RATE * 60.0, true);
    }

    // ---------------------------------------------------------------- compensazione raggio (piano XY d'uscita)

    /// G41 (+1, sinistra) / G42 (−1, destra) / G40 (0). Il raggio è quello del correttore attivo.
    pub fn set_comp(&mut self, side: i8, radius: f64, line_index: usize) {
        if !self.opts.compensation { return; }
        let on = side != 0 && self.modal.plane == 17;
        if side != 0 && !on { self.warn("compPlane", line_index, tr("Compensazione raggio solo nel piano G17: percorso programmato")); }
        self.set_modal(|m| m.comp_on = on);
        if !on { self.comp_side = 0; return; } // l'entità del blocco G40 chiude la correzione (vedi entity)
        if self.comp_side == 0 { self.pending_startup = true; }
        self.comp_side = side;
        self.comp_radius = radius;
    }
    pub fn comp_active(&self) -> bool { self.comp_side != 0 || self.pending.is_some() }

    fn entity(&mut self, e: Ent) {
        if !self.opts.compensation || (self.comp_side == 0 && self.pending.is_none()) { self.emit(e); return; }
        let planar = (e.b[0] - e.a[0]).hypot(e.b[1] - e.a[1]) > 1e-9 || e.arc;
        if !planar { if self.pending.is_some() { self.tail.push(e) } else { self.emit(e) } return; }
        if e.arc && e.plane != 17 { self.flush_comp(); self.emit(e); return; }
        if self.comp_side == 0 {
            // Blocco di disattivazione: l'entità precedente finisce sulla normale, poi si va al punto programmato.
            self.flush_comp(); self.emit(e); return;
        }
        let Some((pent, pstartup)) = self.pending.take() else {
            // Avvio: il blocco di attivazione porta l'utensile sulla normale d'inizio dell'entità successiva.
            if !self.pending_startup { let off = self.offset_ent(&e, true); self.pending = Some((off, false)); return; }
            self.pending_startup = false;
            self.pending = Some((e, true));
            return;
        };
        let mut next = self.offset_ent(&e, false);
        if pstartup {
            let to_start = next.a;
            self.emit_with_end(&pent, to_start, true);
        } else {
            let corner = pent.raw.unwrap_or(pent.b);
            let (tp, te) = (end_tangent(&pent), start_tangent(&e));
            let cross = tp[0] * te[1] - tp[1] * te[0];
            let dot = tp[0] * te[0] + tp[1] * te[1];
            let inside = f64::from(self.comp_side) * cross > 1e-9;
            if cross.abs() < 1e-9 && dot > 0.0 {
                self.emit_with_end(&pent, next.a, false);
            } else if inside {
                if let Some(x) = intersect(&pent, &next, corner) {
                    self.emit_with_end(&pent, x, false);
                    set_start(&mut next, x);
                } else {
                    self.emit_with_end(&pent, pent.b, false);
                    self.emit_tail();
                    self.emit(Ent::line(e.line, FEED, 1.0, self.pos, next.a));
                    self.pending = Some((next, false));
                    return;
                }
            } else {
                self.emit_with_end(&pent, pent.b, false);
                self.emit_tail();
                // Spigolo esterno: raccordo di raggio pari al raggio utensile attorno al vertice programmato.
                let c = [corner[0], corner[1]];
                let rr = self.comp_radius;
                let a0 = (self.pos[1] - c[1]).atan2(self.pos[0] - c[0]);
                let a1 = (next.a[1] - c[1]).atan2(next.a[0] - c[0]);
                let mut sweep = a1 - a0;
                if self.comp_side > 0 { while sweep > 1e-12 { sweep -= 2.0 * PI; } } else { while sweep < -1e-12 { sweep += 2.0 * PI; } }
                if sweep.abs() > 1e-6 && rr > 0.0 {
                    let end = [next.a[0], next.a[1], self.pos[2]];
                    let z = self.pos[2];
                    self.emit(Ent::arc(e.line, if sweep < 0.0 { 2.0 } else { 3.0 }, 17, self.pos, end, c, rr, a0, sweep, z, z));
                }
                self.pending = Some((next, false));
                return;
            }
        }
        self.emit_tail();
        self.pending = Some((next, false));
    }
    /// Entità spostata del raggio di compensazione; conserva l'estremo programmato (vertice) in `raw`.
    fn offset_ent(&mut self, e: &Ent, from_current: bool) -> Ent {
        let (side, rc) = (f64::from(self.comp_side), self.comp_radius);
        if !e.arc {
            let (dx, dy) = (e.b[0] - e.a[0], e.b[1] - e.a[1]);
            let l = dx.hypot(dy);
            let (ox, oy) = (-dy / l * rc * side, dx / l * rc * side);
            let a = [e.a[0] + ox, e.a[1] + oy, e.a[2]];
            let b = [e.b[0] + ox, e.b[1] + oy, e.b[2]];
            return Ent { a: if from_current { self.pos } else { a }, b, raw: Some(e.b), ..e.clone() };
        }
        let rr = e.r - side * js::sign(e.sweep) * rc;
        if rr <= 1e-6 {
            self.warn(&format!("compArc{}", e.line), e.line, tr("Arco con raggio minore del raggio utensile: compensazione impossibile"));
            return e.clone();
        }
        let k = rr / e.r;
        let pt = |ang: f64, z: f64| [e.c[0] + ang.cos() * rr, e.c[1] + ang.sin() * rr, z];
        let a_end = e.a0 + e.sweep;
        Ent { r: rr, a: if from_current { self.pos } else { pt(e.a0, e.z0) }, b: pt(a_end, e.z1), span: e.span && k > 0.0, raw: Some(e.b), ..e.clone() }
    }
    /// Emette `e` terminandolo in `end` (punto sulla stessa entità spostata).
    fn emit_with_end(&mut self, e: &Ent, end: [f64; 3], startup: bool) {
        if !e.arc || startup {
            self.emit(Ent::line(e.line, if !e.arc { e.mv } else { FEED }, e.code, self.pos, [end[0], end[1], e.b[2]]));
            return;
        }
        let a0 = (self.pos[1] - e.c[1]).atan2(self.pos[0] - e.c[0]);
        let a1 = (end[1] - e.c[1]).atan2(end[0] - e.c[0]);
        let mut sweep = a1 - a0;
        let full = (e.sweep.abs() - 2.0 * PI).abs() < 1e-6 && sweep.abs() < 1e-6;
        if full { sweep = e.sweep; } else if e.sweep > 0.0 { while sweep <= 0.0 { sweep += 2.0 * PI; } } else { while sweep >= 0.0 { sweep -= 2.0 * PI; } }
        self.emit(Ent { a: self.pos, b: [end[0], end[1], e.z1], a0, sweep, ..e.clone() });
    }
    fn emit_tail(&mut self) {
        for t in std::mem::take(&mut self.tail) {
            let ent = Ent { a: self.pos, b: [self.pos[0], self.pos[1], t.b[2]], ..t };
            self.emit(ent);
        }
    }
    /// Chiude la compensazione in sospeso (l'ultima entità finisce sulla normale).
    pub fn flush_comp(&mut self) {
        let Some((ent, startup)) = self.pending.take() else { return };
        if startup { self.emit(ent) } else { let b = ent.b; self.emit_with_end(&ent, b, false) }
        // Con la correzione ancora attiva la prossima entità riparte spostata dalla posizione attuale (vedi entity).
        self.emit_tail();
    }
}

/// Parametri di un foro di ciclo fisso.
#[derive(Clone, Copy, Debug, Default)]
pub struct Hole { pub x: f64, pub y: f64, pub r: f64, pub z: f64, pub back: f64, pub q: f64, pub p: f64 }

fn start_tangent(e: &Ent) -> [f64; 2] {
    if !e.arc {
        let (dx, dy) = (e.b[0] - e.a[0], e.b[1] - e.a[1]);
        let l = dx.hypot(dy);
        let l = if l == 0.0 { 1.0 } else { l };
        return [dx / l, dy / l];
    }
    let s = js::sign(e.sweep);
    [-e.a0.sin() * s, e.a0.cos() * s]
}
fn end_tangent(e: &Ent) -> [f64; 2] {
    if !e.arc { return start_tangent(e); }
    let (s, a) = (js::sign(e.sweep), e.a0 + e.sweep);
    [-a.sin() * s, a.cos() * s]
}
fn set_start(e: &mut Ent, p: [f64; 3]) {
    e.a = [p[0], p[1], e.a[2]];
    if e.arc { e.a0 = (p[1] - e.c[1]).atan2(p[0] - e.c[0]); }
}
/// Intersezione delle due entità spostate più vicina al vertice (rette prolungate, circonferenze intere).
fn intersect(a: &Ent, b: &Ent, corner: [f64; 3]) -> Option<[f64; 3]> {
    let mut pts: Vec<[f64; 2]> = Vec::new();
    let line_of = |e: &Ent| (e.a, [e.b[0] - e.a[0], e.b[1] - e.a[1]]);
    if !a.arc && !b.arc {
        let ((ap, ad), (bp, bd)) = (line_of(a), line_of(b));
        let den = ad[0] * bd[1] - ad[1] * bd[0];
        if den.abs() < 1e-12 { return None; }
        let t = ((bp[0] - ap[0]) * bd[1] - (bp[1] - ap[1]) * bd[0]) / den;
        pts.push([ap[0] + ad[0] * t, ap[1] + ad[1] * t]);
    } else if a.arc && b.arc {
        let (dx, dy) = (b.c[0] - a.c[0], b.c[1] - a.c[1]);
        let d = dx.hypot(dy);
        if d < 1e-12 || d > a.r + b.r || d < (a.r - b.r).abs() { return None; }
        let l = (a.r * a.r - b.r * b.r + d * d) / (2.0 * d);
        let h = (a.r * a.r - l * l).max(0.0).sqrt();
        let (mx, my) = (a.c[0] + dx * l / d, a.c[1] + dy * l / d);
        pts.push([mx + dy * h / d, my - dx * h / d]);
        pts.push([mx - dy * h / d, my + dx * h / d]);
    } else {
        let (l, c) = if !a.arc { (a, b) } else { (b, a) };
        let (p, d) = line_of(l);
        let (fx, fy) = (p[0] - c.c[0], p[1] - c.c[1]);
        let a2 = d[0] * d[0] + d[1] * d[1];
        let b2 = 2.0 * (fx * d[0] + fy * d[1]);
        let c2 = fx * fx + fy * fy - c.r * c.r;
        let disc = b2 * b2 - 4.0 * a2 * c2;
        if disc < 0.0 || a2 < 1e-18 { return None; }
        for s in [-1.0, 1.0] {
            let t = (-b2 + s * disc.sqrt()) / (2.0 * a2);
            pts.push([p[0] + d[0] * t, p[1] + d[1] * t]);
        }
    }
    let mut best: Option<[f64; 3]> = None;
    let mut bd = f64::INFINITY;
    for q in pts {
        let dd = (q[0] - corner[0]).hypot(q[1] - corner[1]);
        if dd < bd { bd = dd; best = Some([q[0], q[1], 0.0]); }
    }
    best
}

