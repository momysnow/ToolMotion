//! Lettore ISO (Fanuc, Haas, Mazak EIA, Okuma OSP, Fidia, Selca, ISO generico; Heidenhain DIN/ISO con le sue
//! differenze). Ogni riga è compilata una volta (parole, espressioni macro, istruzioni di controllo) ed eseguita con
//! contatore di programma, pila di chiamate (M98/M97/G65/G66, CALL di Okuma) e variabili.
//!
//! Fonti delle regole (manuali, nessun codice di terzi):
//! - Fanuc 0i-MF / 30i «Operator's manual (milling)»: macro B, M98/M99, G65/G66, G10, G52/G92, G68/G68.2, G51/G51.1,
//!   G15/G16, G28/G30/G53, cicli G73…G89 con K ripetizioni; ordine delle trasformazioni: specchio, scala, rotazione;
//! - Haas Mill «Operator's manual», capitoli G-codes, M-codes, Macros: M97 P (sottoprogramma locale per N), L ripetizioni,
//!   G12/G13 tasca circolare, G70/G71/G72 schemi di fori, G100/G101 specchio, G154 P / G110…G129, #7001 / #14001;
//! - Okuma OSP «Programming manual»: G15 H origini, variabili VC, CALL O… / RTS, salti a etichette N…;
//! - Heidenhain TNC «DIN/ISO programming»: G70/G71 unità, I J K centro assoluto (polo) modale, blocchi terminati da *.

use super::core::{compose, rotation, scale, translate, Affine, Core, Hole, RotaryAxis, IDENTITY};
use super::dialect::IsoFlavor;
use super::macro_expr::{Expr, ExprReader, MacroContext, Value};
use super::text::strip_comments;
use crate::gcode::{clean_name, Decimal, FEED, G50_KEEPS_G54, RAPID};
use crate::i18n::{dec, tr};
use crate::{js, trf, Vec3};
use regex::Regex;
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

mod lathe;

/// Blocchi eseguiti al massimo (cicli WHILE o salti infiniti).
const MAX_BLOCKS: usize = 20_000_000;
const DEG: f64 = std::f64::consts::PI / 180.0;
/// Indirizzi di quota/distanza: senza punto decimale valgono in unità minime se `decimal: Fanuc`.
const DISTANCE: &str = "XYZIJRQABCUVW";
/// Argomenti di G65/G66 (specifica I): lettera → variabile locale.
const ARGS: [(char, usize); 21] = [('A', 1), ('B', 2), ('C', 3), ('D', 7), ('E', 8), ('F', 9), ('H', 11), ('I', 4), ('J', 5), ('K', 6), ('M', 13), ('Q', 17), ('R', 18), ('S', 19), ('T', 20), ('U', 21), ('V', 22), ('W', 23), ('X', 24), ('Y', 25), ('Z', 26)];
/// Codici G senza effetto sulla simulazione (correttori lunghezza, lisciatura, controllo del contorno…).
const SILENT: [f64; 40] = [5., 5.1, 5.2, 7.1, 8., 9., 13.1, 25., 26., 40.1, 43., 43.4, 43.5, 44., 49., 61., 61.1, 62., 63., 64., 96., 97., 103., 104., 187., 234., 254., 255., 49.1, 120., 121., 131., 132., 133., 141., 142., 143., 268., 269., 23.];

/// Parole del blocco per lettera (A…Z).
pub type Words = [Option<f64>; 26];
fn li(c: char) -> usize { (c as u8 - b'A') as usize }

#[derive(Clone)]
enum Label { Expr(Expr), Name(String) }
#[derive(Clone)]
enum Ctrl {
    Goto(Label),
    If(Expr, Label),
    Then(Expr, Vec<Assign>),
    While(Option<Expr>, i64),
    End(i64),
    Call(f64, Vec<(String, Expr)>),
    Rts,
}
#[derive(Clone)]
struct Assign { index: Option<Expr>, name: Option<String>, value: Expr }
#[derive(Clone)]
enum WordVal { Num(f64), Expr(Expr) }
#[derive(Clone)]
struct Word { l: char, v: WordVal, dec: bool }
#[derive(Clone, Default)]
struct Fixed { words: Words, dec: [bool; 26], gs: Vec<f64>, ms: Vec<f64>, praw: String }
#[derive(Clone, Default)]
struct Block {
    del: u32,
    n: Option<String>,
    words: Vec<Word>,
    assigns: Vec<Assign>,
    ctrl: Option<Ctrl>,
    comment: String,
    header: Option<f64>,
    error: Option<String>,
    empty: bool,
    /// Riga di sole costanti: parole già pronte per l'esecuzione.
    fixed: Option<Fixed>,
}

pub struct IsoOptions {
    pub flavor: IsoFlavor,
    /// Heidenhain DIN/ISO letto come ISO (G70/G71 unità, I J centro). `parse_program` non lo usa.
    pub heidenhain: bool,
    pub decimal: Decimal,
    pub block_skip: bool,
    pub rotary: Option<Vec<RotaryAxis>>,
    pub has_m6: bool,
    /// Tornio: codici del sistema A di Fanuc (e Haas), X sul diametro, U e W incrementali.
    pub lathe: Option<crate::gcode::LatheOptions>,
}

pub struct Prescan { pub tool_comments: HashMap<i64, String>, pub stock_directive: Option<crate::gcode::StockDirective>, pub has_m6: bool, pub first_z: Option<f64>, pub turning: bool }

/// Commenti di intestazione (tabella utensili, grezzo), presenza di M6 e prima quota Z. Sul tornio T0101 è l'utensile 1.
/// Da tornio: nessun M6, una T a quattro cifre e la velocità di taglio costante (G96) o il suo limite di giri (G50 S).
/// shortcut: un programma da tornio con le T a due cifre o tutto in G97 senza G50 non si riconosce.
pub fn prescan_iso(lines: &[String], lathe: bool) -> Prescan {
    let mut p = Prescan { tool_comments: HashMap::new(), stock_directive: None, has_m6: false, first_z: None, turning: false };
    let (mut station, mut css) = (false, false);
    for l in lines {
        let s = strip_comments(l);
        if !s.comment.is_empty() {
            if let Some(t) = re!(r"(?i)^T(\d+)\b\s*(.*)$").captures(&s.comment) {
                let n = js::num(&t[1]) as i64;
                p.tool_comments.entry(if lathe && n >= 100 { n / 100 } else { n }).or_insert_with(|| s.comment.clone());
            }
            if let Some(c) = re!(r"(?i)STOCK\s+MIN\s+X\s*(-?[\d.]+)\s*Y\s*(-?[\d.]+)\s*Z\s*(-?[\d.]+)\s+MAX\s+X\s*(-?[\d.]+)\s*Y\s*(-?[\d.]+)\s*Z\s*(-?[\d.]+)").captures(&s.comment) {
                let v = |k: usize| js::num(&c[k]);
                p.stock_directive = Some(crate::gcode::StockDirective { min: [v(1), v(2), v(3)], max: [v(4), v(5), v(6)] });
            }
        }
        if re!(r"(?i)M0?6\b").is_match(&s.code) { p.has_m6 = true; }
        station |= re!(r"(?i)(?:^|[^A-Z])T\d{4}(?:\D|$)").is_match(&s.code);
        css |= re!(r"(?i)G96(?:[^\d.]|$)|G50(?:[^\d.].*)?S\s*[\d#]").is_match(&s.code);
        if p.first_z.is_none() {
            if let Some(z) = re!(r"(?i)Z\s*([+-]?(?:\d+\.?\d*|\.\d+))").captures(&s.code) {
                if !re!(r"(?i)G9[01]|G2[89]|G53").is_match(&s.code) { p.first_z = Some(js::num(&z[1])); }
            }
        }
    }
    p.turning = station && css && !p.has_m6;
    p
}

/// Le parole di una riga fatta solo di lettere e numeri: lettera maiuscola e numero com'è scritto. None se la riga ha
/// variabili, espressioni o due lettere di fila. I caratteri estranei si saltano.
fn simple_words(code: &str) -> Option<Vec<(char, &str)>> {
    let b = code.as_bytes();
    let digit = |k: usize| b.get(k).is_some_and(u8::is_ascii_digit);
    let mut out = Vec::with_capacity(8);
    let mut k = 0;
    while k < b.len() {
        if matches!(b[k], b'#' | b'[' | b']' | b'=') { return None; }
        k += 1;
        if !b[k - 1].is_ascii_alphabetic() { continue; }
        let letter = b[k - 1].to_ascii_uppercase() as char;
        k = code.len() - code[k..].trim_start().len();
        if b.get(k).is_some_and(u8::is_ascii_alphabetic) { return None; }
        // `[+-]?(?:\d+\.?\d*|\.\d+)`
        let from = k;
        let mut to = k + usize::from(matches!(b.get(k), Some(b'+' | b'-')));
        if !digit(to) && !(b.get(to) == Some(&b'.') && digit(to + 1)) { continue; }
        while digit(to) { to += 1; }
        if b.get(to) == Some(&b'.') { to += 1; }
        while digit(to) { to += 1; }
        out.push((letter, &code[from..to]));
        k = to;
    }
    Some(out)
}

fn okuma_vars() -> &'static Regex { re!(r"(?i)^(?:VC|VS|LV|VDIN|VDOUT|V)\d+$") }

/// Compila una riga.
fn compile(raw: &str, okuma: bool) -> Block {
    let s = strip_comments(raw);
    let mut b = Block { comment: s.comment, empty: true, ..Default::default() };
    let mut code = s.code.as_str();
    if let Some(m) = code.starts_with('/').then(|| re!(r"^/(\d)?").captures(code)).flatten() {
        b.del = m.get(1).map_or(1, |d| d.as_str().parse().unwrap_or(1));
        code = &code[m[0].len()..];
    }
    let code = code.trim().to_string();
    if code.is_empty() || code == "%" { return b; }
    if let Some(h) = code.starts_with(['O', 'o', ':']).then(|| re!(r"(?i)^(?:O|:)(\d+)").captures(&code)).flatten() { b.header = Some(js::num(&h[1])); return b; }
    b.empty = false;
    // Riga semplice: solo parole lettera+numero (lettura veloce, identica al parser originale).
    if let Some(words) = simple_words(&code) {
        let mut fixed = Fixed::default();
        b.words.reserve_exact(words.len());
        for (l, text) in words {
            let v = js::parse_float(text);
            let dec = text.contains('.');
            b.words.push(Word { l, v: WordVal::Num(v), dec });
            match l {
                'G' => fixed.gs.push(v),
                'M' => fixed.ms.push(js::round(v)),
                _ => {
                    fixed.words[li(l)] = Some(v);
                    fixed.dec[li(l)] = dec;
                    if l == 'P' { fixed.praw = text.to_string(); }
                    if l == 'N' { b.n = Some(js::fmt(v)); }
                }
            }
        }
        b.fixed = Some(fixed);
        return b;
    }
    if let Err(e) = compile_complex(&mut b, &code, okuma) { b.error = Some(e); }
    b
}

fn compile_complex(b: &mut Block, code: &str, okuma: bool) -> Result<(), String> {
    let mut r = ExprReader::new(code, okuma.then(|| okuma_vars().clone()), '[');
    fn kw(r: &ExprReader) -> String { r.at().chars().take_while(|c| c.is_ascii_alphabetic()).collect() }
    fn skip_ws(r: &mut ExprReader) { while matches!(r.ch(r.pos), Some(' ' | '\t')) { r.pos += 1; } }
    fn assignment(r: &mut ExprReader) -> Result<Assign, String> {
        skip_ws(r);
        if r.ch(r.pos) == Some('#') {
            r.pos += 1;
            let index = r.var_index()?;
            skip_ws(r);
            if r.ch(r.pos) != Some('=') { return Err(tr("Atteso = dopo la variabile").into()); }
            r.pos += 1;
            return Ok(Assign { index: Some(index), name: None, value: r.expr()? });
        }
        let at = r.at();
        let Some(m) = re!(r"^([A-Za-z]+\d+)\s*=").captures(&at) else { return Err(tr("Assegnazione non valida").into()) };
        r.pos += m[0].chars().count();
        Ok(Assign { index: None, name: Some(m[1].to_uppercase()), value: r.expr()? })
    }
    let label = |r: &mut ExprReader| -> Result<Label, String> {
        skip_ws(r);
        let at = r.at();
        if let Some(m) = re!(r"(?i)^N?([A-Za-z]\w*)").captures(&at) {
            if okuma { r.pos += m[0].chars().count(); return Ok(Label::Name(m[1].to_uppercase())); }
        }
        if at.starts_with(['N', 'n']) { r.pos += 1; }
        Ok(Label::Expr(r.unary()?))
    };
    let n = r.src.len();
    while r.pos < n {
        skip_ws(&mut r);
        if r.pos >= n { break; }
        let ch = r.ch(r.pos).unwrap();
        let at = r.at();
        let okuma_var = if okuma { re!(r"^([A-Za-z]+\d+)\s*=").captures(&at).map(|m| m[1].to_string()) } else { None };
        if ch == '#' || okuma_var.is_some_and(|v| okuma_vars().is_match(&v)) { b.assigns.push(assignment(&mut r)?); continue; }
        let word = kw(&r);
        if word.chars().count() >= 2 {
            let up = word.to_uppercase();
            // Etichetta Okuma all'inizio del blocco (NLOOP1).
            if okuma && up.starts_with('N') && b.words.is_empty() && b.n.is_none() && up != "NOT" {
                let m = re!(r"(?i)^N(\w+)").captures(&at).unwrap();
                b.n = Some(m[1].to_uppercase());
                r.pos += m[0].chars().count();
                continue;
            }
            if up == "IF" {
                r.pos += 2;
                let cond = r.primary()?;
                skip_ws(&mut r);
                let next = kw(&r).to_uppercase();
                if next == "GOTO" { r.pos += 4; b.ctrl = Some(Ctrl::If(cond, label(&mut r)?)); }
                else if next == "THEN" {
                    r.pos += 4;
                    let mut assigns = Vec::new();
                    while r.peek().is_some() { assigns.push(assignment(&mut r)?); }
                    b.ctrl = Some(Ctrl::Then(cond, assigns));
                } else if okuma && r.at().starts_with(['N', 'n']) { b.ctrl = Some(Ctrl::If(cond, label(&mut r)?)); }
                else { return Err(tr("IF senza GOTO o THEN").into()); }
                break;
            }
            if up == "GOTO" { r.pos += 4; b.ctrl = Some(Ctrl::Goto(label(&mut r)?)); break; }
            if up == "WHILE" {
                r.pos += 5;
                let cond = r.primary()?;
                skip_ws(&mut r);
                if !r.at().to_uppercase().starts_with("DO") { return Err(tr("WHILE senza DO").into()); }
                r.pos += 2;
                b.ctrl = Some(Ctrl::While(Some(cond), r.number(true).map_or(1, |v| v as i64)));
                break;
            }
            if re!(r"(?i)^DO\d*$").is_match(&up) { r.pos += 2; b.ctrl = Some(Ctrl::While(None, r.number(true).map_or(1, |v| v as i64))); break; }
            if re!(r"^END\d*$").is_match(&up) { r.pos += 3; b.ctrl = Some(Ctrl::End(r.number(true).map_or(1, |v| v as i64))); break; }
            if okuma && up == "CALL" {
                r.pos += 4;
                skip_ws(&mut r);
                let at = r.at();
                let Some(m) = re!(r"(?i)^O(\d+)").captures(&at) else { return Err(tr("CALL senza programma O").into()) };
                r.pos += m[0].chars().count();
                let mut args = Vec::new();
                loop {
                    skip_ws(&mut r);
                    let at = r.at();
                    let Some(a) = re!(r"^([A-Za-z]+\d*)\s*=").captures(&at) else { break };
                    r.pos += a[0].chars().count();
                    args.push((a[1].to_uppercase(), r.expr()?));
                }
                b.ctrl = Some(Ctrl::Call(js::num(&m[1]), args));
                break;
            }
            if okuma && up == "RTS" { b.ctrl = Some(Ctrl::Rts); break; }
            if re!(r"^(?:DPRNT|BPRNT|POPEN|PCLOS|SETVN|PRINT|MSG|OPEN|CLOSE|WRITE)").is_match(&up) { break; }
            if !up.starts_with(|c: char| c.is_ascii_uppercase()) || !re!(r"^[A-Za-z]\s*[-+.\d#\[=]").is_match(&at) {
                return Err(trf!("Istruzione «{}» non riconosciuta", word));
            }
        }
        if ch.is_ascii_alphabetic() {
            r.pos += 1;
            skip_ws(&mut r);
            if r.ch(r.pos) == Some('=') { r.pos += 1; } // Okuma X=VC1
            let start = r.pos;
            let v = r.unary()?;
            let text: String = r.src[start..r.pos].iter().collect();
            let constant = re!(r"^\s*[+-]?(?:\d+\.?\d*|\.\d+)\s*$").is_match(&text);
            let l = ch.to_ascii_uppercase();
            b.words.push(Word { l, v: if constant { WordVal::Num(js::parse_float(&text)) } else { WordVal::Expr(v) }, dec: !constant || text.contains('.') });
            if l == 'N' && constant { b.n = Some(js::fmt(js::parse_float(&text))); }
            continue;
        }
        r.pos += 1; // carattere estraneo: ignorato come nel parser semplice
    }
    Ok(())
}

struct Range { start: usize, end: usize, number: Option<f64>, labels: HashMap<String, usize>, loops: HashMap<usize, usize> }
type Locals = Rc<RefCell<Vec<Value>>>;
/// `modal_macro`: dentro la macro di G66, dove i movimenti non la richiamano.
struct Frame { range: usize, ret: usize, entry: usize, repeat: i64, locals: Locals, modal_macro: bool }
struct G66 { prog: f64, args: Vec<(usize, Value)>, repeat: i64 }
enum Deferred { M98(f64, i64, usize), M97(String, i64, usize), M99(Option<String>, usize) }

struct Run<'a> {
    core: &'a mut Core,
    lines: &'a [String],
    opts: &'a IsoOptions,
    okuma: bool,
    haas: bool,
    heid: bool,
    blocks: Vec<Option<Rc<Block>>>,
    seen: Vec<u8>,
    ranges: Vec<Range>,
    by_number: HashMap<i64, usize>,
    indexed: HashSet<usize>,
    common: HashMap<i64, Value>,
    named: HashMap<String, Value>,
    system: HashMap<i64, Value>,
    frames: Vec<Frame>,
    frame: Frame,
    motion: f64,
    cycle_init_z: Option<f64>,
    pc: usize,
    calls: Vec<Deferred>,
    cyc_r: Option<f64>,
    cyc_z: Option<f64>,
    cyc_q: f64,
    cyc_p: f64,
    arc_absolute: bool,
    pole: Option<[f64; 2]>,
    polar: bool,
    /// Tornio, G112 o G12.1: X Y sono la punta nel pezzo, convertite in X e C.
    xc: bool,
    polar_r: f64,
    polar_a: f64,
    g66: Option<G66>,
    d_word: f64,
    h_word: f64,
    mirror: [Option<f64>; 3],
    scaling: Option<(Vec3, Vec3)>,
    rot_angle: f64,
    rot_centre: [f64; 2],
    rot_plane: u8,
    tilt: Option<Affine>,
    local: Vec3,
    shift92: Vec3,
    lathe: bool,
    /// Tornio, G50 con la torretta a una quota macchina: dove metterebbe lo zero (quota macchina) e la riga, finché il programma
    /// non dà una quota a quell'asse; e quello con cui ogni utensile ha lavorato la prima volta (utensile, asse).
    g50: [Option<(f64, usize)>; 3],
    zeros: HashMap<(i64, usize), f64>,
    /// Tornio: gli assi scritti con U e W nell'ultimo blocco.
    inc: [bool; 3],
    /// Primo blocco di un ciclo da tornio scritto su due blocchi (G71 U R, G76 P Q R…): codice, parole, punti decimali.
    lathe_first: Option<(f64, Words, [bool; 26])>,
    /// Punto X Z e conicità dei cicli semplici G90/G92/G94, che valgono anche per i blocchi dopo.
    lathe_mod: [Option<f64>; 3],
    /// Si sta leggendo il profilo di un ciclo: lì dentro un altro ciclo non parte.
    in_profile: bool,
    /// Tornio: il nome dell'utensile del primo commento di ogni stazione della torretta.
    stations: HashMap<i64, String>,
}

type R<T> = Result<T, String>;

/// Esegue il programma ISO sul nucleo.
pub fn run_iso(core: &mut Core, lines: &[String], opts: &IsoOptions) {
    let n = lines.len();
    if let Some(l) = opts.lathe {
        // Tornio all'accensione: piano ZX, avanzamento al giro (G99), Y ferma sull'asse del mandrino, utensile allo zero
        // macchina se le origini sono note (altrimenti parte dal primo movimento, non dal primo Z vicino al pezzo).
        core.set_modal(|m| { m.plane = 18; m.rpm_max = l.max_rpm; });
        core.feed_mode = 95;
        let wcs = core.modal.wcs.clone();
        core.pos = core.origin_of(&wcs).map_or([f64::NAN, 0.0, f64::NAN], |o| [-o[0], 0.0, -o[2]]);
        core.start = [core.origin_of(&wcs).is_some(), false, core.origin_of(&wcs).is_some()];
        (core.home, core.untold, core.machine_moves) = (core.start, core.start, core.start[0]);
        core.ppos = core.to_program(core.pos);
    }
    let mut run = Run {
        core, lines, opts, okuma: opts.flavor == IsoFlavor::Okuma, haas: opts.flavor == IsoFlavor::Haas, heid: opts.heidenhain,
        blocks: vec![None; n], seen: vec![0; n], ranges: Vec::new(), by_number: HashMap::new(), indexed: HashSet::new(),
        common: HashMap::new(), named: HashMap::new(), system: HashMap::new(), frames: Vec::new(),
        frame: Frame { range: 0, ret: n, entry: 0, repeat: 0, locals: Rc::new(RefCell::new(vec![None; 34])), modal_macro: false },
        motion: 0.0, cycle_init_z: None, pc: 0, calls: Vec::new(), cyc_r: None, cyc_z: None, cyc_q: 0.0, cyc_p: 0.0,
        arc_absolute: false, pole: None, polar: false, xc: false, polar_r: 0.0, polar_a: 0.0, g66: None, d_word: 0.0, h_word: 0.0,
        mirror: [None; 3], scaling: None, rot_angle: 0.0, rot_centre: [0.0; 2], rot_plane: 17, tilt: None, local: [0.0; 3], shift92: [0.0; 3],
        lathe: opts.lathe.is_some(), g50: [None; 3], zeros: HashMap::new(), inc: [false; 3], lathe_first: None, lathe_mod: [None; 3], in_profile: false,
        stations: HashMap::new(),
    };
    run.run();
}

impl Run<'_> {
    fn block(&mut self, i: usize) -> Rc<Block> {
        if let Some(b) = &self.blocks[i] { return b.clone(); }
        let c = Rc::new(compile(&self.lines[i], self.okuma));
        // Righe compilate: in cache solo dalla seconda esecuzione (sottoprogrammi, cicli).
        if self.seen[i] > 0 { self.blocks[i] = Some(c.clone()); }
        self.seen[i] = self.seen[i].saturating_add(1);
        c
    }
    fn unit(&self) -> f64 { if self.core.modal.inch { 25.4 } else { 1.0 } }
    fn tool_radius(&self, num: f64) -> Option<f64> {
        if let Some(r) = self.core.opts.tool_radius.as_ref().and_then(|f| f(num)) { return Some(r); }
        let d = self.core.tools.iter().find(|t| t.hint.num == num).map_or(f64::NAN, |t| t.hint.dia) / 2.0;
        (d != 0.0 && !d.is_nan()).then_some(d)
    }
    fn active_tool(&self) -> Option<&crate::gcode::ProgramTool> { usize::try_from(self.core.tool_index).ok().and_then(|k| self.core.tools.get(k)) }

    fn run(&mut self) {
        let n = self.lines.len();
        // Programmi nel file: ogni intestazione O… (o :…) apre un programma; le righe prima della prima appartengono al primo.
        for i in 0..n {
            if !self.lines[i].trim_start().starts_with(['O', 'o', ':']) || !re!(r"(?i)^\s*[O:]\d").is_match(&self.lines[i]) { continue; }
            let b = self.block(i);
            let Some(h) = b.header else { continue };
            if let Some(last) = self.ranges.last_mut() { last.end = i; }
            let start = if self.ranges.is_empty() { 0 } else { i };
            self.ranges.push(Range { start, end: n, number: Some(h), labels: HashMap::new(), loops: HashMap::new() });
        }
        if self.ranges.is_empty() { self.ranges.push(Range { start: 0, end: n, number: None, labels: HashMap::new(), loops: HashMap::new() }); }
        for (k, r) in self.ranges.iter().enumerate() { if let Some(num) = r.number { self.by_number.entry(num as i64).or_insert(k); } }

        self.index(0);
        let mut executed = 0;
        while self.pc < n && !self.core.ended {
            executed += 1;
            if executed > MAX_BLOCKS { self.core.warn("runaway", self.pc, tr("Esecuzione interrotta: troppi blocchi eseguiti (ciclo infinito?)")); break; }
            let i = self.pc;
            // Fine del testo del programma senza M99/M30: ritorno al chiamante (o fine).
            if i >= self.ranges[self.frame.range].end { self.ret(None, i); continue; }
            self.pc = i + 1;
            let b = self.block(i);
            if !b.comment.is_empty() && b.empty && b.header.is_none() && !re!(r"(?i)^T\d+").is_match(&b.comment) && !re!(r"(?i)STOCK").is_match(&b.comment) {
                let cleaned = clean_name(re!(r"^[=\-*\s]+|[=\-*\s]+$").replace_all(&b.comment, "").as_ref());
                if !cleaned.is_empty() { self.core.last_comment = Some(cleaned); self.core.last_comment_line = i as i64; }
            }
            if b.header.is_some() || b.empty { continue; }
            if b.del > 0 && self.opts.block_skip { continue; }
            if let Some(e) = &b.error { self.core.warn(&format!("syntax{e}"), i, &trf!("Riga non interpretata: {}", e)); continue; }
            if let Err(e) = self.step(&b, i) { self.core.warn(&format!("eval{i}"), i, &trf!("Riga non interpretata: {}", e)); }
        }
        self.core.flush_comp();
    }

    fn step(&mut self, b: &Block, i: usize) -> R<()> {
        for a in &b.assigns { self.assign(a, i)?; }
        if let Some(c) = &b.ctrl {
            self.control(c, i)?;
            if !matches!(c, Ctrl::Then(..)) || b.words.is_empty() { return Ok(()); }
        }
        if !b.words.is_empty() {
            self.execute_block(b, i)?;
            // Chiamate e ritorni (M98, M97, M99) dopo il movimento del blocco.
            for c in std::mem::take(&mut self.calls) {
                match c {
                    Deferred::M98(p, rep, i) => { let r = self.by_number.get(&(p as i64)).copied(); self.call(r, &format!("O{}", js::fmt(p)), rep, None, i, None); }
                    Deferred::M97(label, rep, i) => {
                        let fr = self.frame.range;
                        self.index(fr);
                        match self.ranges[fr].labels.get(&label).copied() {
                            None => self.core.warn(&format!("m97{label}"), i, &trf!("M97: N{} non trovato", label)),
                            Some(at) => self.call(None, &format!("N{label}"), rep, None, i, Some(at)),
                        }
                    }
                    Deferred::M99(target, i) => self.ret(target, i),
                }
            }
        }
        Ok(())
    }

    /// Etichette N e coppie WHILE/END: indicizzate al primo uso di ogni programma.
    fn index(&mut self, r: usize) {
        if !self.indexed.insert(r) { return; }
        let mut stack: HashMap<i64, Vec<usize>> = HashMap::new();
        let (start, end) = (self.ranges[r].start, self.ranges[r].end);
        for i in start..end {
            let s = &self.lines[i];
            if s.trim_start().starts_with(['/', 'N', 'n']) && let Some(n) = re!(r"(?i)^\s*(?:/\d?\s*)?N\s*(\d+(?:\.\d*)?|[A-Za-z]\w*)").captures(s) {
                let digit = n[1].starts_with(|c: char| c.is_ascii_digit());
                let key = if digit { js::fmt(js::parse_float(&n[1])) } else { n[1].to_uppercase() };
                if self.okuma || digit { self.ranges[r].labels.entry(key).or_insert(i); }
            }
            if !re!(r"(?i)WHILE|\bDO\s*\d|END\s*\d|\bDO\b|\bEND\b").is_match(s) { continue; }
            let b = self.block(i);
            match &b.ctrl {
                Some(Ctrl::While(_, id)) => stack.entry(*id).or_default().push(i),
                Some(Ctrl::End(id)) => { if let Some(w) = stack.get_mut(id).and_then(|v| v.pop()) { self.ranges[r].loops.insert(w, i); self.ranges[r].loops.insert(i, w); } }
                _ => {}
            }
        }
    }

    // ---------------------------------------------------------------- variabili

    fn wcs_label_of(&self, n: i64) -> Option<String> {
        if (5221..=5326).contains(&n) { return Some(format!("G{}", 54 + (n - 5221) / 20)); }
        if (7001..=7946).contains(&n) { let k = (n - 7001) / 20 + 1; return Some(if self.haas { format!("G154 P{k}") } else { format!("G54.1 P{k}") }); }
        if (14001..=15986).contains(&n) { return Some(format!("G154 P{}", (n - 14001) / 20 + 1)); }
        None
    }
    fn wcs_axis_of(n: i64) -> usize { ((if n >= 14001 { n - 14001 } else if n >= 7001 { n - 7001 } else { n - 5221 }) % 20) as usize }
    fn modal_code(&self, n: i64) -> Value {
        let m = &self.core.modal;
        Some(match n {
            4001 => self.motion, 4002 => f64::from(m.plane), 4003 => if m.abs { 90.0 } else { 91.0 }, 4005 => f64::from(self.core.feed_mode),
            4006 => if m.inch { 20.0 } else { 21.0 }, 4007 => f64::from(m.comp), 4009 => if self.motion >= 73.0 { self.motion } else { 80.0 }, 4010 => f64::from(m.retract),
            4012 => if self.g66.is_some() { 66.0 } else { 67.0 },
            4014 => re!(r"^G(\d+)").captures(&m.wcs).map_or(54.0, |w| js::num(&w[1])),
            4016 => if self.rot_angle != 0.0 { 68.0 } else { 69.0 }, 4109 => self.core.feed / self.unit(), 4119 => m.spindle,
            4120 => self.active_tool().map_or(0.0, |t| t.hint.num), 4107 => self.d_word, 4111 => self.h_word,
            _ => return None,
        })
    }
    fn set_named(&mut self, name: String, v: Value) {
        let old = self.named.insert(name.clone(), v).flatten();
        self.core.wrote(name, old, v);
    }
    fn set_var(&mut self, n: i64, v: Value, i: usize) {
        if (1..=33).contains(&n) { self.frame.locals.borrow_mut()[n as usize] = v; return; }
        if (100..=199).contains(&n) || (500..=999).contains(&n) { let old = self.common.insert(n, v).flatten(); self.core.wrote(n, old, v); return; }
        if n == 3000 {
            let c = self.block(i).comment.clone();
            self.core.warn("alarm", i, &trf!("Allarme della macro (#3000 = {}): {}", js::fmt(v.unwrap_or(0.0)), if c.is_empty() { tr("programma interrotto") } else { &c }));
            self.core.ended = true;
            return;
        }
        if n == 3006 { let c = self.block(i).comment.clone(); self.core.warn("stop3006", i, trf!("Arresto con messaggio (#3006): {}", c).trim()); return; }
        if let Some(label) = self.wcs_label_of(n) {
            let k = Self::wcs_axis_of(n);
            if k <= 2 { let u = self.unit(); self.define_origin(&label, k, v.unwrap_or(0.0) * u, i); }
            return;
        }
        if (13001..=13999).contains(&n) || (2401..=2600).contains(&n) {
            let u = self.unit();
            self.core.set_radius(if n >= 13001 { n - 13000 } else { n - 2400 }, v.unwrap_or(0.0) * u);
            return;
        }
        let old = self.system.insert(n, v).flatten();
        self.core.wrote(n, old, v);
    }
    fn define_origin(&mut self, label: &str, axis: usize, value: f64, i: usize) {
        let before = self.core.origin_of(label);
        let mut current = self.core.defined_origins.get(label).copied().or(before).unwrap_or([0.0; 3]);
        current[axis] = value;
        self.core.defined_origins.insert(label.to_string(), current);
        if let (true, Some(before)) = (label == self.core.modal.wcs, before) {
            // L'origine attiva si sposta: l'utensile resta fermo, cambiano le sue quote.
            self.core.pos[axis] = self.core.pos[axis] + before[axis] - value;
            self.core.ppos = self.core.to_program(self.core.pos);
        }
        if self.core.opts.origins.is_none() { self.core.warn("g10", i, tr("Origini impostate dal programma (G10 / variabili): usate per posizionare le origini del setup")); }
    }

    fn update_frame(&mut self) {
        let mut a = IDENTITY;
        if self.mirror.iter().any(Option::is_some) {
            let s = |k: usize| if self.mirror[k].is_some() { -1.0 } else { 1.0 };
            a = compose(&scale(s(0), s(1), s(2), self.mirror.map(|v| v.unwrap_or(0.0))), &a);
        }
        if let Some((f, c)) = self.scaling { a = compose(&scale(f[0], f[1], f[2], c), &a); }
        if self.rot_angle != 0.0 {
            let [u, v, n] = super::core::plane_axes(self.rot_plane);
            let mut c = [0.0; 3];
            c[u] = self.rot_centre[0]; c[v] = self.rot_centre[1];
            a = compose(&rotation(n, self.rot_angle, c), &a);
        }
        if let Some(t) = &self.tilt { a = compose(t, &a); }
        if self.local.iter().any(|v| *v != 0.0) || self.shift92.iter().any(|v| *v != 0.0) {
            a = compose(&translate(self.local[0] + self.shift92[0], self.local[1] + self.shift92[1], self.local[2] + self.shift92[2]), &a);
        }
        self.core.set_frame(a);
    }

    /// Quote assolute di programma dalle parole X Y Z (NaN = non programmato).
    fn target_of(&mut self, w: [Option<f64>; 3], abs: bool) -> [f64; 3] {
        let pp = self.core.ppos;
        let mut t = pp;
        for k in 0..3 {
            match w[k] {
                None => { if !t[k].is_finite() { t[k] = f64::NAN; } }
                Some(v) => {
                    // Tornio: una quota assoluta scritta è del programma, anche quando cade proprio sullo zero macchina.
                    if self.lathe && abs { (self.core.home[k], self.core.untold[k]) = (false, self.core.untold[k] && self.inc[k]); }
                    if !self.core.untold[k] && let Some(g) = self.g50[k].take() { self.check_zero(k, g); }
                    t[k] = if abs { v } else { (if pp[k].is_finite() { pp[k] } else { 0.0 }) + v };
                }
            }
        }
        if self.polar {
            let [ui, vi, _] = super::core::plane_axes(self.core.modal.plane);
            let (rw, aw) = (w[ui], w[vi]);
            if rw.is_some() || aw.is_some() {
                let pole_at = if abs { [0.0, 0.0] } else { [if pp[ui].is_finite() { pp[ui] } else { 0.0 }, if pp[vi].is_finite() { pp[vi] } else { 0.0 }] };
                if let Some(r) = rw { self.polar_r = r.abs(); }
                if let Some(a) = aw { let u = self.unit(); self.polar_a = if abs { a / u } else { self.polar_a + a / u }; }
                t[ui] = pole_at[0] + self.polar_r * (self.polar_a * DEG).cos();
                t[vi] = pole_at[1] + self.polar_r * (self.polar_a * DEG).sin();
            }
        }
        t
    }
    fn target(&mut self, w: [Option<f64>; 3]) -> [f64; 3] { let abs = self.core.modal.abs; self.target_of(w, abs) }

    fn call(&mut self, range: Option<usize>, label: &str, repeat: i64, macro_args: Option<Vec<(usize, Value)>>, i: usize, entry: Option<usize>) {
        if range.is_none() && entry.is_none() { self.core.warn(&format!("sub{label}"), i, &trf!("Sottoprogramma {} non presente nel file: chiamata saltata", label)); return; }
        if self.frames.len() >= 64 { self.core.warn("depth", i, tr("Troppe chiamate annidate (oltre 64): chiamata saltata")); return; }
        if repeat <= 0 { return; }
        let r = range.unwrap_or(self.frame.range);
        let rs = self.ranges[r].start;
        let start = entry.unwrap_or_else(|| rs + if rs == 0 && self.block(0).header.is_none() { 0 } else { 1 });
        let locals = match macro_args {
            Some(args) => { let mut l = vec![None; 34]; for (k, v) in args { l[k] = v; } Rc::new(RefCell::new(l)) }
            None => self.frame.locals.clone(),
        };
        let next = Frame { range: r, ret: self.pc, entry: start, repeat: repeat - 1, locals, modal_macro: self.frame.modal_macro };
        self.frames.push(std::mem::replace(&mut self.frame, next));
        self.index(r);
        self.pc = start;
    }
    fn ret(&mut self, target: Option<String>, i: usize) {
        if self.frame.repeat > 0 { self.frame.repeat -= 1; self.pc = self.frame.entry; return; }
        let Some(back) = self.frames.pop() else {
            // M99 nel programma principale: sul controllo ricomincia da capo; qui fine programma (o salto a N se indicato).
            if let Some(t) = target { self.jump(&t, i); return; }
            self.core.ended = true;
            return;
        };
        self.pc = self.frame.ret;
        self.frame = back;
        if let Some(t) = target { self.jump(&t, i); }
    }
    fn jump(&mut self, target: &str, i: usize) {
        let r = self.frame.range;
        self.index(r);
        match self.ranges[r].labels.get(target) {
            None => self.core.warn(&format!("goto{target}"), i, &trf!("Salto a N{} non trovato: ignorato", target)),
            Some(&to) => { self.pc = to; self.went_back(i); }
        }
    }
    /// Dopo un salto dalla riga `i`: vedi `Core::go_back`.
    fn went_back(&mut self, i: usize) {
        if self.pc > i { return; }
        let bits = |v: &Value| v.map(f64::to_bits);
        let origins: Vec<_> = self.core.defined_origins.values().map(|o| o.map(f64::to_bits)).collect();
        let locals: Vec<_> = self.frame.locals.borrow().iter().map(bits).collect();
        let calls: Vec<_> = self.frames.iter().chain([&self.frame]).map(|f| (f.ret, f.repeat)).collect();
        self.core.go_back(self.pc, i, (origins, locals, calls));
    }
    fn label_value(&mut self, t: &Label) -> R<String> {
        Ok(match t { Label::Name(s) => s.clone(), Label::Expr(e) => js::fmt(js::round(e(self)?.unwrap_or(0.0))) })
    }
    fn macro_args_of(words: &Words) -> Vec<(usize, Value)> {
        ARGS.iter().filter(|(l, _)| words[li(*l)].is_some()).map(|(l, k)| (*k, words[li(*l)])).collect()
    }

    fn assign(&mut self, a: &Assign, i: usize) -> R<()> {
        let v = (a.value)(self)?;
        if let Some(name) = &a.name { self.set_named(name.clone(), v); return Ok(()); }
        let n = js::round(a.index.as_ref().map(|e| e(self)).transpose()?.flatten().unwrap_or(0.0));
        self.set_var(n as i64, v, i);
        Ok(())
    }

    fn control(&mut self, c: &Ctrl, i: usize) -> R<()> {
        match c {
            Ctrl::Goto(t) => { let l = self.label_value(t)?; self.jump(&l, i); }
            Ctrl::If(cond, t) => { if cond(self)?.unwrap_or(0.0) != 0.0 { let l = self.label_value(t)?; self.jump(&l, i); } }
            Ctrl::Then(cond, assigns) => { if cond(self)?.unwrap_or(0.0) != 0.0 { for a in assigns { self.assign(a, i)?; } } }
            Ctrl::While(cond, id) => {
                let r = self.frame.range;
                self.index(r);
                let Some(&end) = self.ranges[r].loops.get(&i) else { self.core.warn(&format!("while{i}"), i, &trf!("WHILE/DO{0} senza END{0}", id)); return Ok(()) };
                if let Some(cond) = cond { if cond(self)?.unwrap_or(0.0) == 0.0 { self.pc = end + 1; } }
            }
            Ctrl::End(id) => {
                let r = self.frame.range;
                self.index(r);
                let Some(&start) = self.ranges[r].loops.get(&i) else { self.core.warn(&format!("end{i}"), i, &trf!("END{0} senza WHILE/DO{0}", id)); return Ok(()) };
                self.pc = start;
                self.went_back(i);
            }
            Ctrl::Call(prog, args) => {
                let mut vals = Vec::new();
                for (k, e) in args { vals.push((k.clone(), e(self)?)); }
                let r = self.by_number.get(&(*prog as i64)).copied();
                self.call(r, &format!("O{}", js::fmt(*prog)), 1, Some(Vec::new()), i, None);
                for (k, v) in vals { self.set_named(k, v); }
            }
            Ctrl::Rts => self.ret(None, i),
        }
        Ok(())
    }

    /// Parole del blocco con le espressioni valutate (variabile vuota = parola omessa).
    fn evaluate_words(&mut self, b: &Block, line: usize) -> R<Fixed> {
        let mut f = Fixed::default();
        let fanuc = self.opts.decimal == Decimal::Fanuc;
        // G70–G73 del tornio: Q è il blocco N di fine profilo, non una quota.
        let label_q = b.words.iter().any(|w| w.l == 'G' && matches!(w.v, WordVal::Num(n) if (70.0..=73.0).contains(&n)));
        for w in &b.words {
            let v = match &w.v { WordVal::Num(n) => Some(*n), WordVal::Expr(e) => e(self)? };
            let Some(mut v) = v else { continue }; // variabile vuota: parola omessa
            if fanuc && !w.dec && DISTANCE.contains(w.l) && !(label_q && w.l == 'Q') {
                let (k, unit) = if self.core.modal.inch { (0.0001, tr("pollici")) } else { (0.001, "mm") };
                // Un programma scritto in millimetri senza punti si schiaccia: lo si dice, con il primo esempio.
                if v != 0.0 && matches!(w.v, WordVal::Num(_)) {
                    let it = |x: f64| dec(js::fmt(x));
                    self.core.warn("min-units", line, &trf!("Quote senza punto lette in unità minime come sul controllo della macchina: {}{} = {} {}. Se il controllo le legge in millimetri, in controllo.tmc metti quote_senza_punto = \"mm\"", w.l, it(v), it(v * k), unit));
                }
                v *= k;
            }
            match w.l {
                'G' => f.gs.push(v),
                'M' => f.ms.push(js::round(v)),
                l => { f.words[li(l)] = Some(v); f.dec[li(l)] = w.dec; if l == 'P' { f.praw = if w.dec { ".".into() } else { String::new() }; } }
            }
        }
        Ok(f)
    }

    fn execute_block(&mut self, b: &Block, i: usize) -> R<()> {
        let Fixed { mut words, dec, gs, mut ms, mut praw } = match (&b.fixed, self.opts.decimal) {
            (Some(f), Decimal::Calculator) => f.clone(),
            _ => self.evaluate_words(b, i)?,
        };
        let w = |words: &Words, l: char| words[li(l)];
        let u = self.unit();
        // G65/G66: le lettere sono argomenti della macro (F, S, T non cambiano avanzamento, mandrino, utensile).
        let macro_call = gs.iter().any(|g| { let r = js::round(g * 10.0); r == 650.0 || r == 660.0 });
        let mut non_modal: Option<f64> = None;
        let mut consumed = false; // le parole d'asse sono dati del codice (G10, G52, G92…), non un movimento
        // Tornio: X sul diametro, U e W incrementali. Non nella sosta e nei cicli G70–G76, dove sono dati del ciclo.
        let lathe_data = macro_call || gs.iter().any(|g| { let r = js::round(*g); r == 4.0 || (70.0..=76.0).contains(&r) });
        self.inc = [words[li('U')].is_some(), false, words[li('W')].is_some()];
        if self.lathe && !lathe_data { self.lathe_axes(&mut words); }
        for &g in &gs {
            let gi = js::round(g * 10.0) / 10.0;
            let u = self.unit();
            if self.heid && (gi == 70.0 || gi == 71.0) { self.core.set_modal(|m| m.inch = gi == 70.0); continue; }
            let int = gi.fract() == 0.0;
            match gi {
                // Tornio (sistema A di Fanuc, Haas): questi numeri hanno un altro significato che sulle frese.
                90.0 | 92.0 | 94.0 if self.lathe => { self.motion = gi; self.lathe_mod = [None; 3]; }
                32.0 if self.lathe => self.motion = 32.0,
                112.0 | 12.1 if self.lathe => self.set_xc(true),
                c if self.radial_code(c) => self.motion = c,
                113.0 | 13.1 if self.lathe => self.set_xc(false),
                98.0 | 99.0 if self.lathe => self.core.feed_mode = if gi == 98.0 { 94 } else { 95 },
                96.0 | 97.0 if self.lathe => self.core.set_modal(|m| m.css = gi == 96.0),
                50.0 if self.lathe => {
                    // G50 S: giri massimi con G96. G50 X Z: imposta le quote, come il G92 delle frese.
                    if let Some(s) = words[li('S')].take() { self.core.set_modal(|m| m.rpm_max = s); }
                    self.set_position(&words, i);
                    consumed = true;
                }
                _ if self.lathe && int && (70.0..=76.0).contains(&gi) => { non_modal = Some(gi); consumed = true; }
                20.0 => self.core.set_modal(|m| m.inch = true),
                21.0 => self.core.set_modal(|m| m.inch = false),
                17.0 | 18.0 | 19.0 => { self.core.flush_comp(); self.core.set_modal(|m| m.plane = gi as u8); }
                90.0 => self.core.set_modal(|m| m.abs = true),
                91.0 => self.core.set_modal(|m| m.abs = false),
                90.1 => self.arc_absolute = true,
                91.1 => self.arc_absolute = false,
                98.0 | 99.0 => self.core.set_modal(|m| m.retract = gi as u8),
                40.0 | 41.0 | 42.0 => {
                    self.core.set_modal(|m| m.comp = gi as u8);
                    if let Some(d) = w(&words, 'D') { self.d_word = js::round(d); }
                    if !self.core.opts.compensation {
                        if gi != 40.0 { self.core.warn("comp", i, tr("Compensazione raggio G41/G42 non simulata: percorso programmato")); }
                    } else {
                        let r = if gi == 40.0 { 0.0 } else {
                            let dw = self.d_word;
                            let num = if dw != 0.0 { dw } else { self.active_tool().map_or(0.0, |t| t.hint.num) };
                            // Senza diametro il commento dà 6 mm presunti: si compensa con quelli, ma lo si dice.
                            let known = self.core.d_register.contains_key(&(dw as i64)) || self.core.opts.tool_radius.as_ref().and_then(|f| f(num)).is_some() || self.core.active_tool_radius().is_some();
                            if !known { self.core.warn("compr", i, tr("Raggio utensile ignoto (né libreria né commento): G41/G42 applicata con un diametro presunto")); }
                            self.core.d_register.get(&(dw as i64)).copied().or_else(|| self.tool_radius(num)).unwrap_or_else(|| self.active_tool().map_or(0.0, |t| t.hint.dia) / 2.0)
                        };
                        self.core.set_comp(if gi == 40.0 { 0 } else if gi == 41.0 { 1 } else { -1 }, r.abs(), i);
                    }
                }
                54.1 | 154.0 => {
                    // Origini aggiuntive: G54.1 P1…P48 (Fanuc), G154 P1…P99 (Haas).
                    let label = format!("G{} P{}", js::fmt(gi), js::fmt(js::round(w(&words, 'P').unwrap_or(1.0))));
                    self.core.set_modal(|m| m.wcs = label);
                    words[li('P')] = None;
                    praw.clear();
                }
                _ if int && ((54.0..=59.0).contains(&gi) || (110.0..=129.0).contains(&gi)) => {
                    let label = if self.haas && gi >= 110.0 { format!("G154 P{}", js::fmt(gi - 109.0)) } else { format!("G{}", js::fmt(gi)) };
                    self.core.set_modal(|m| m.wcs = label);
                }
                15.0 if self.okuma && w(&words, 'H').is_some() => { let h = js::fmt(js::round(w(&words, 'H').unwrap())); self.core.set_modal(|m| m.wcs = format!("G15 H{h}")); }
                15.0 => self.polar = false,
                16.0 => { self.polar = true; self.polar_r = 0.0; self.polar_a = 0.0; }
                68.0 | 68.1 => {
                    let plane = self.core.modal.plane;
                    let [ui, vi, _] = super::core::plane_axes(plane);
                    let letters = ['X', 'Y', 'Z'];
                    let r = w(&words, 'R').unwrap_or(0.0);
                    let pp = self.core.ppos;
                    let or0 = |v: f64| if v == 0.0 || v.is_nan() { 0.0 } else { v };
                    self.rot_centre = [w(&words, letters[ui]).map_or(or0(pp[ui]), |v| v * u), w(&words, letters[vi]).map_or(or0(pp[vi]), |v| v * u)];
                    self.rot_angle = if self.core.modal.abs { r } else { self.rot_angle + r };
                    self.rot_plane = plane;
                    self.update_frame();
                    consumed = true;
                }
                68.2 | 68.3 | 68.4 => {
                    let p = w(&words, 'P');
                    if gi != 68.2 || p.is_some_and(|p| p != 0.0) {
                        let ps = p.filter(|p| *p != 0.0 && !p.is_nan()).map_or(String::new(), |p| format!(" P{}", js::fmt(p)));
                        self.core.warn("g68x", i, &trf!("Piano inclinato G{}{}: solo la forma con angoli di Eulero (G68.2 I J K) è simulata", js::fmt(gi), ps));
                    }
                    let o = ['X', 'Y', 'Z'].map(|l| w(&words, l).unwrap_or(0.0) * u);
                    let z0 = [0.0; 3];
                    self.tilt = Some(compose(&translate(o[0], o[1], o[2]), &compose(&rotation(2, w(&words, 'I').unwrap_or(0.0), z0), &compose(&rotation(0, w(&words, 'J').unwrap_or(0.0), z0), &rotation(2, w(&words, 'K').unwrap_or(0.0), z0)))));
                    self.update_frame();
                    consumed = true;
                }
                53.1 | 53.6 => { self.align_tool(i); consumed = true; }
                69.0 => { self.rot_angle = 0.0; self.tilt = None; self.update_frame(); }
                _ if gi == 51.1 || (self.haas && gi == 101.0) => {
                    for (k, l) in ['X', 'Y', 'Z'].into_iter().enumerate() { if let Some(v) = w(&words, l) { self.mirror[k] = Some(v * u); } }
                    self.update_frame();
                    consumed = true;
                }
                _ if gi == 50.1 || (self.haas && gi == 100.0) => {
                    let any = ['X', 'Y', 'Z'].iter().any(|l| w(&words, *l).is_some());
                    for (k, l) in ['X', 'Y', 'Z'].into_iter().enumerate() { if !any || w(&words, l).is_some() { self.mirror[k] = None; } }
                    self.update_frame();
                    consumed = true;
                }
                51.0 => {
                    let factor = |v: Option<f64>, d: bool| v.map(|v| if d || v < 100.0 { v } else { v / 1000.0 });
                    let p = factor(w(&words, 'P'), dec[li('P')]).unwrap_or(1.0);
                    let f = [factor(w(&words, 'I'), dec[li('I')]).unwrap_or(p), factor(w(&words, 'J'), dec[li('J')]).unwrap_or(p), factor(w(&words, 'K'), dec[li('K')]).unwrap_or(p)];
                    let pp = self.core.ppos;
                    let c = [0, 1, 2].map(|k| w(&words, ['X', 'Y', 'Z'][k]).map_or(if pp[k].is_finite() { pp[k] } else { 0.0 }, |v| v * u));
                    self.scaling = Some((f, c));
                    self.update_frame();
                    consumed = true;
                }
                50.0 => { self.scaling = None; self.update_frame(); }
                52.0 => {
                    for (k, l) in ['X', 'Y', 'Z'].into_iter().enumerate() { if let Some(v) = w(&words, l) { self.local[k] = v * u; } }
                    if ['X', 'Y', 'Z'].iter().all(|l| w(&words, *l).is_none()) { self.local = [0.0; 3]; }
                    self.update_frame();
                    consumed = true;
                }
                92.0 => { self.set_position(&words, i); consumed = true; }
                92.1 => { self.shift92 = [0.0; 3]; self.update_frame(); }
                10.0 => { self.data_setting(&words, i); consumed = true; }
                80.0 => { if self.motion >= 73.0 { self.motion = 0.0; } self.cycle_init_z = None; self.cyc_r = None; self.cyc_z = None; }
                0.0 | 1.0 | 2.0 | 3.0 | 73.0 | 74.0 | 76.0 | 81.0 | 82.0 | 83.0 | 84.0 | 85.0 | 86.0 | 87.0 | 88.0 | 89.0 | 84.2 | 84.3 => {
                    self.motion = if gi == 84.2 || gi == 84.3 { 84.0 } else { gi };
                    // G0–G3 annullano il ciclo come G80: il prossimo riparte dalla quota in cui si trova.
                    if gi < 4.0 { (self.cycle_init_z, self.cyc_r, self.cyc_z) = (None, None, None); }
                }
                31.0 => { self.motion = 1.0; self.core.warn("g31", i, tr("G31 (tastatura): simulato come avanzamento fino al punto programmato")); }
                4.0 => non_modal = Some(4.0),
                28.0 | 30.0 | 53.0 | 29.0 => non_modal = Some(gi),
                12.0 | 13.0 => non_modal = Some(gi),
                70.0 | 71.0 | 72.0 if !self.heid => non_modal = Some(gi),
                65.0 => non_modal = Some(65.0),
                66.0 => {
                    self.g66 = Some(G66 { prog: js::round(w(&words, 'P').unwrap_or(0.0)), args: Self::macro_args_of(&words), repeat: (js::round(w(&words, 'L').unwrap_or(1.0)) as i64).max(1) });
                    consumed = true;
                }
                67.0 => self.g66 = None,
                93.0 | 94.0 | 95.0 => self.core.feed_mode = gi as u8,
                60.0 => self.motion = 0.0,
                _ if gi == 43.4 || gi == 43.5 || (self.haas && gi == 234.0) => self.core.set_tcp(true), // TCP (Haas G234 TCPC)
                49.0 => self.core.set_tcp(false),
                22.0 => consumed = true, // zona vietata: X Y Z I J K sono i suoi limiti
                _ if SILENT.contains(&gi) => {} // nessun effetto sulla simulazione
                47.0 => self.core.warn("g47", i, tr("Incisione testo G47 (Haas) non simulata")),
                150.0 => self.core.warn("g150", i, tr("Svuotatura G150 (Haas) non simulata")),
                107.0 => self.core.warn("g107", i, tr("Mappatura cilindrica G107 non simulata")),
                _ => self.core.warn(&format!("g?{}", js::fmt(gi)), i, &trf!("Codice G{} non riconosciuto: ignorato", js::fmt(gi))),
            }
        }
        let u = { let _ = u; self.unit() };
        if let Some(h) = w(&words, 'H') { self.h_word = js::round(h); }
        if let Some(d) = w(&words, 'D') { self.d_word = js::round(d); }
        if self.xc && let Some(c) = words[li('C')].take() { words[li('Y')] = Some(c); }
        if self.lathe && self.motion == 1.0 && !consumed {
            // Tornio: C, R e A sul G1 sono smusso, raccordo e angolo della retta, non assi (se la macchina non li ha).
            let rotary = self.opts.rotary.as_deref().unwrap_or(&[]);
            let mut drawn = w(&words, 'R').is_some();
            for l in ['A', 'C'] {
                if w(&words, l).is_some() && !rotary.iter().any(|a| a.name.starts_with(l)) { words[li(l)] = None; drawn = true; }
            }
            if drawn { self.core.warn("lathe-draw", i, tr("Smusso, raccordo o angolo scritti sul G1 (C, R, A) non simulati: il movimento va al punto programmato")); }
        }
        if let (Some(f), false) = (w(&words, 'F'), macro_call) { self.core.feed = if self.core.feed_mode == 93 { f } else { f * u }; }
        if let (Some(s), false) = (w(&words, 'S'), macro_call) { self.core.set_spindle(i, s); }
        // Assi rotativi: posizioni lette e verificate sui limiti; la simulazione inclinata è nel motore del grezzo.
        let mut rot_next: Option<Vec3> = None;
        if !consumed {
            for (k, letter) in ["A", "B", "C"].into_iter().enumerate() {
                let Some(v) = w(&words, letter.chars().next().unwrap()) else { continue };
                let r = rot_next.get_or_insert(self.core.rot);
                r[k] = if self.core.modal.abs { v } else { r[k] + v };
                self.core.use_rotary(letter);
                // Tornio: posizionare C ferma il mandrino (asse C) fino al prossimo M3/M4.
                if self.lathe && letter == "C" { self.core.set_modal(|m| m.live = true); }
            }
        }
        // Sul tornio C è il mandrino in posizione: niente utensile inclinato da spiegare.
        if rot_next.is_some() && !self.lathe {
            self.core.warn("rotary", i, tr("Assi rotativi A/B/C: con TCP (G43.4, M128, TRAORI) o piano inclinato XYZ sono la punta utensile, senza TCP le quote degli assi (cinematica della macchina); grezzo con utensile inclinato (motore mesh)"));
        }
        if let (Some(t), false) = (w(&words, 'T'), macro_call) {
            let t = js::round(t) as i64;
            if self.lathe {
                // Tornio: T0101 = posto 1 in torretta con il correttore 1; il cambio avviene alla T, senza M6.
                let tool = if t >= 100 { t / 100 } else { t };
                if tool > 0 { self.core.next_tool = Some(tool); ms.push(6.0); }
                self.check_station(i, tool, &b.comment);
            } else {
                self.core.next_tool = Some(t);
                if !self.opts.has_m6 { ms.push(6.0); }
            }
        }
        // M6 prima degli altri: «T2 S3000 M3» accende il mandrino con l'utensile nuovo.
        ms.sort_by_key(|m| *m != 6.0);
        for &m in &ms {
            match m as i64 {
                3 | 4 => self.core.set_modal(|md| { md.spindle_dir = m as u8; md.live = false; }),
                // Tornio: utensile motorizzato (Haas M133/M134), asse C inserito (M154) o mandrino orientato (M19); M155 lo toglie.
                133 | 134 | 154 | 19 if self.lathe => self.core.set_modal(|md| { md.live = true; if let (133 | 134, Some(p)) = (m as i64, w(&words, 'P')) { md.live_rpm = p; } }),
                135 if self.lathe => self.core.set_modal(|md| md.live_rpm = 0.0),
                155 if self.lathe => self.core.set_modal(|md| md.live = false),
                // Frese: M13/M14 = M3/M4 con il refrigerante.
                13 | 14 if !self.lathe => self.core.set_modal(|md| { md.spindle_dir = m as u8 - 10; md.coolant = true; }),
                5 => self.core.stop_spindle(i),
                7 | 8 => self.core.set_modal(|md| md.coolant = true),
                9 => self.core.set_modal(|md| md.coolant = false),
                6 => self.core.change_tool(i, &b.comment, None),
                30 | 2 => { self.core.flush_comp(); self.core.ended = true; }
                98 => {
                    let mut prog = js::round(w(&words, 'P').unwrap_or(0.0));
                    let mut rep = w(&words, 'L').map_or(1, |l| js::round(l) as i64);
                    // Fanuc: M98 P□□□□△△△△ = ripetizioni e numero di programma (senza L).
                    if w(&words, 'L').is_none() && !self.haas && !self.by_number.contains_key(&(prog as i64)) && prog > 9999.0 {
                        rep = (prog / 10000.0).floor() as i64;
                        prog %= 10000.0;
                    }
                    self.calls.push(Deferred::M98(prog, rep, i));
                }
                97 => self.calls.push(Deferred::M97(js::fmt(js::round(w(&words, 'P').unwrap_or(0.0))), js::round(w(&words, 'L').unwrap_or(1.0)) as i64, i)),
                99 => self.calls.push(Deferred::M99(w(&words, 'P').map(|p| js::fmt(js::round(p))), i)),
                198 => self.core.warn("m198", i, tr("M198 (programma esterno) non simulato")),
                _ => {}
            }
        }

        if let (false, Some(h), Some(t)) = (self.lathe, w(&words, 'H').map(js::round), self.active_tool().map(|t| t.hint.num)) && h != 0.0 && h != t && gs.iter().any(|g| [43.0, 43.4, 43.5, 44.0].contains(g)) {
            self.core.warn(&format!("h{}-{}", js::fmt(t), js::fmt(h)), i, &trf!("T{} con correttore H{}: controllare", js::fmt(t), js::fmt(h)));
        }

        match non_modal {
            Some(c) if self.lathe && (70.0..=76.0).contains(&c) => { self.lathe_cycle(i, c, &words, &dec); return Ok(()); }
            Some(4.0) => {
                let p = match w(&words, 'P') { Some(p) => if praw.contains('.') { p } else { p / 1000.0 }, None => w(&words, 'X').or(w(&words, 'U').filter(|_| self.lathe)).unwrap_or(0.0) };
                if p > 0.0 { self.core.dwell(i, 4.0, p, false); }
                return Ok(());
            }
            Some(65.0) => {
                let prog = js::round(w(&words, 'P').unwrap_or(0.0));
                let r = self.by_number.get(&(prog as i64)).copied();
                self.call(r, &format!("O{}", js::fmt(prog)), (js::round(w(&words, 'L').unwrap_or(1.0)) as i64).max(1), Some(Self::macro_args_of(&words)), i, None);
                return Ok(());
            }
            Some(c @ (28.0 | 30.0 | 29.0 | 53.0)) => { self.reference_move(c, &words, i); return Ok(()); }
            Some(c @ (12.0 | 13.0)) => { self.circular_pocket(c == 12.0, &words, i); return Ok(()); }
            Some(c @ (70.0 | 71.0 | 72.0)) => { self.bolt_pattern(c, &words, i); return Ok(()); }
            _ => {}
        }
        if consumed { return Ok(()); }

        let xyz = [w(&words, 'X'), w(&words, 'Y'), w(&words, 'Z')];
        let has_axis = xyz.iter().any(Option::is_some);
        let mut turn = 0.0; // rotazione di questa riga (gradi), per le righe con XYZ invariati
        if let Some(rn) = rot_next {
            let prev = self.core.rot;
            let sweep = js::max(&[0, 1, 2].map(|k| (rn[k] - prev[k]).abs()));
            turn = sweep;
            self.core.rot = rn;
            if !has_axis && sweep > 0.0 {
                let t = self.rotary_time(sweep);
                self.core.dwell(i, if self.motion == 1.0 { 1.0 } else { 0.0 }, t, true);
                // Tornio con un ciclo di foratura attivo: il blocco con la sola C fa il foro nella nuova posizione.
                if self.radial_code(self.motion) { self.radial_cycle(i, &words, &praw, [None; 3]); }
                else if self.lathe && (73.0..90.0).contains(&self.motion) { let m = self.motion; self.canned_cycle(i, m, &words, &praw, [None; 3]); }
                return Ok(());
            }
        }
        let arc_centre_words = ['I', 'J', 'K'].iter().any(|l| w(&words, *l).is_some());
        if self.heid && arc_centre_words && !has_axis { self.set_pole(&words); return Ok(()); }
        if !has_axis && !((2.0..=3.0).contains(&self.motion) && arc_centre_words) { return Ok(()); }
        let scaled = xyz.map(|v| v.map(|v| v * u));
        if self.lathe && matches!(self.motion, 90.0 | 92.0 | 94.0) { self.lathe_simple(i, &words, scaled); return Ok(()); }
        if self.radial_code(self.motion) { self.radial_cycle(i, &words, &praw, scaled); return Ok(()); }
        if self.motion >= 73.0 {
            let m = self.motion;
            self.canned_cycle(i, m, &words, &praw, scaled);
            return Ok(());
        }
        let target = self.target(scaled);
        // XYZ invariati ma angoli cambiati (es. G1 X30 Y20 Z-2 A45): è una rotazione sul posto, non un movimento nullo.
        if turn > 0.0 && (self.motion == 0.0 || self.motion == 1.0) && (0..3).all(|k| target[k] == self.core.ppos[k]) {
            let t = self.rotary_time(turn);
            self.core.dwell(i, if self.motion == 1.0 { 1.0 } else { 0.0 }, t, true);
            return Ok(());
        }
        if self.xc && matches!(self.motion, 0.0 | 1.0 | 2.0 | 3.0) { self.xc_move(i, &words, target); return Ok(()); }
        match self.motion {
            0.0 => self.core.line(i, RAPID, 0.0, target),
            1.0 => self.core.line(i, FEED, 1.0, target),
            2.0 | 3.0 => self.arc(i, self.motion == 2.0, &words, target),
            32.0 => self.thread(i, 32.0, target),
            _ => {}
        }
        if has_axis && !self.frame.modal_macro {
            if let Some(g) = &self.g66 {
                let depth = self.frames.len();
                let (prog, rep, args) = (g.prog, g.repeat, g.args.clone());
                let r = self.by_number.get(&(prog as i64)).copied();
                self.call(r, &format!("O{}", js::fmt(prog)), rep, Some(args), i, None);
                if self.frames.len() > depth { self.frame.modal_macro = true; }
            }
        }
        Ok(())
    }

    /// L'utensile montato lavora con lo zero che il G50 di `line` mette a `zero` lungo l'asse `k`. Fra utensili diversi cambia la
    /// lunghezza; per lo stesso è un secondo pezzo.
    /// shortcut: quello spostamento si dice e non si simula, perché può essere anche la misura dell'altro tagliente (T0111);
    /// applicare la differenza se servono i programmi con più pezzi scritti così.
    fn check_zero(&mut self, k: usize, (zero, line): (f64, usize)) {
        let first = *self.zeros.entry((self.core.tool_index, k)).or_insert(zero);
        if (zero - first).abs() < 0.01 { return; }
        let by = dec(js::fmt(js::round((zero - first) * 1000.0) / 1000.0));
        self.core.warn(&format!("g50z{line}"), line, &trf!("G50 con la torretta a una quota macchina: per lo stesso utensile sposta lo zero di {} {} rispetto al suo primo G50. Spostamento non simulato", ["X", "Y", "Z"][k], by));
    }

    /// G92 (G50 sul tornio) con le quote: il punto dove si trova l'utensile prende quelle quote. Sul tornio, con la torretta
    /// ancora a una quota macchina, le quote del G50 sono una misura presa sulla macchina vera con
    /// l'utensile vero: qui le lunghezze le toglie già il lettore e il pezzo lo mette il setup. Lo zero resta quello, e se il
    /// G50 lo mettesse altrove si dice dove. Con U e W è uno spostamento, e vale sempre.
    fn set_position(&mut self, words: &Words, i: usize) {
        if self.core.opts.origins.is_none() && self.core.moves.is_empty() && !self.core.ppos[0].is_finite() { return; }
        let (u, pp) = (self.unit(), self.core.ppos);
        let origin = self.core.origin_of(&self.core.modal.wcs).filter(|_| self.lathe);
        let mut away = String::new();
        for (k, l) in ['X', 'Y', 'Z'].into_iter().enumerate() {
            let (Some(v), true) = (words[li(l)], pp[k].is_finite()) else { continue };
            let d = pp[k] - v * u;
            let Some(o) = origin.filter(|_| self.core.untold[k] && !self.inc[k]) else {
                // Il programma misura gli utensili con il G50, e questo è il primo di un utensile appena chiamato.
                let fresh = self.core.operations.last().is_some_and(|op| op.start_move == self.core.moves.len());
                if fresh && !self.inc[k] && !self.zeros.is_empty() && !self.zeros.contains_key(&(self.core.tool_index, k)) && d.abs() > 0.01 {
                    self.core.warn(&format!("g50z{i}"), i, tr("G50 dopo una T a una quota del programma: simulato come spostamento dello zero. Se è la misura dell'utensile, il pezzo non va spostato"));
                }
                self.shift92[k] += d;
                continue
            };
            // Allo zero macchina il G50 toglie anche uno spostamento di prima: si torna alla G54.
            let d = if self.core.home[k] { d + std::mem::take(&mut self.shift92[k]) } else { d };
            // Misura della torretta o della punta: se torna una delle due, lo zero è già lì.
            let turret = d + self.core.gauge[k];
            let zero = o[k] + self.local[k] + self.shift92[k] + turret;
            self.g50[k] = Some((zero, i));
            if d.abs() > 0.01 && turret.abs() > 0.01 { away += &format!(" {l} {}", dec(js::fmt(js::round(zero * 1000.0) / 1000.0))); }
        }
        if !away.is_empty() { self.core.warn("g50", i, &format!("{}. {}", tr(G50_KEEPS_G54), trf!("Il G50 lo metterebbe a {} in quote macchina", away.trim_start()))); }
        self.update_frame();
    }

    fn rotary_time(&self, sweep: f64) -> f64 {
        let c = &self.core;
        // Nei cicli di foratura la rotazione tra un foro e l'altro è un posizionamento in rapido.
        let rate = if self.motion == 0.0 || self.motion >= 73.0 || !(c.feed > 0.0) { 10800.0 } else if c.feed_mode == 93 { 0.0 } else { c.feed };
        if c.feed_mode == 93 && c.feed > 0.0 { 60.0 / c.feed } else { sweep / rate * 60.0 }
    }

    fn plane_letters(&self) -> ([usize; 2], [char; 2]) {
        match self.core.modal.plane { 18 => ([2, 0], ['K', 'I']), 19 => ([1, 2], ['J', 'K']), _ => ([0, 1], ['I', 'J']) }
    }
    fn set_pole(&mut self, words: &Words) {
        let ([ui, vi], [lu, lv]) = self.plane_letters();
        let pp = self.core.ppos;
        let or0 = |v: f64| if v == 0.0 || v.is_nan() { 0.0 } else { v };
        let base = self.pole.unwrap_or([or0(pp[ui]), or0(pp[vi])]);
        let u = self.unit();
        let abs = self.core.modal.abs;
        let get = |l: char, k: usize, axis: usize| match words[li(l)] { None => base[k], Some(v) => if abs { v * u } else { or0(pp[axis]) + v * u } };
        self.pole = Some([get(lu, 0, ui), get(lv, 1, vi)]);
    }

    fn arc(&mut self, i: usize, cw: bool, words: &Words, target: [f64; 3]) {
        let u = self.unit();
        let r = words[li('R')];
        if let (Some(r), false) = (r, self.heid) { self.core.arc(i, cw, target, None, Some(r * u), 0.0); return; }
        let ([ui, vi], [lu, lv]) = self.plane_letters();
        if self.heid {
            if words[li(lu)].is_some() || words[li(lv)].is_some() { self.set_pole(words); }
            if let Some(r) = r { self.core.arc(i, cw, target, None, Some(r * u), 0.0); return; }
            let Some(pole) = self.pole else { self.core.warn(&format!("pole{i}"), i, tr("Arco senza centro (I J): ignorato")); return };
            self.core.arc(i, cw, target, Some(pole), None, 0.0);
            return;
        }
        let pp = self.core.ppos;
        let start = [0, 1, 2].map(|k| if pp[k].is_finite() { pp[k] } else { target[k] });
        let (oa, ob) = (words[li(lu)].unwrap_or(0.0) * u, words[li(lv)].unwrap_or(0.0) * u);
        let c = if self.arc_absolute {
            [if words[li(lu)].is_some() { oa } else { start[ui] }, if words[li(lv)].is_some() { ob } else { start[vi] }]
        } else {
            [start[ui] + oa, start[vi] + ob]
        };
        self.core.arc(i, cw, target, Some(c), None, 0.0);
    }

    fn canned_cycle(&mut self, i: usize, code: f64, words: &Words, praw: &str, xyz: [Option<f64>; 3]) {
        let u = self.unit();
        if self.cycle_init_z.is_none() { self.cycle_init_z = Some(self.core.ppos[2]); }
        let init = self.cycle_init_z.unwrap();
        let abs = self.core.modal.abs;
        // Torni Fanuc (sistema A): R è la distanza dal piano iniziale, anche in assoluto. Sui torni Haas è una quota.
        let r_abs = abs && !(self.lathe && !self.haas);
        let r = match words[li('R')] { Some(v) => v * u + if r_abs { 0.0 } else { init }, None => self.cyc_r.unwrap_or(init) };
        let z = match words[li('Z')] { Some(v) => v * u + if abs { 0.0 } else { r }, None => self.cyc_z.unwrap_or(r) };
        self.cyc_r = Some(r);
        self.cyc_z = Some(z);
        if let Some(q) = words[li('Q')] { self.cyc_q = (q * u).abs(); }
        if let Some(p) = words[li('P')] { self.cyc_p = if praw.contains('.') { p } else { p / 1000.0 }; }
        // Ripetizioni: K (Fanuc) o L (Haas); con G91 ogni foro si sposta degli incrementi X Y.
        let count = match (words[li('K')], self.haas, words[li('L')]) { (Some(k), false, _) => js::round(k), (_, _, Some(l)) => js::round(l), _ => 1.0 };
        let (mut x, mut y) = (self.core.ppos[0], self.core.ppos[1]);
        let step = |v: Option<f64>| match v { None => 0.0, Some(v) => if abs { f64::NAN } else { v } };
        if count <= 0.0 {
            // L0 / K0: solo definizione del ciclo; l'utensile va comunque sulla posizione (centro di G70/G71).
            let t = self.target([xyz[0], xyz[1], None]);
            self.core.line(i, RAPID, code, [t[0], t[1], f64::NAN]);
            return;
        }
        for _ in 0..self.core.repeats(i, count) {
            if self.core.ended { break; }
            if abs { if let Some(v) = xyz[0] { x = v; } if let Some(v) = xyz[1] { y = v; } }
            else { x = (if x.is_finite() { x } else { 0.0 }) + step(xyz[0]); y = (if y.is_finite() { y } else { 0.0 }) + step(xyz[1]); }
            self.drill_at(i, code, x, y);
            if abs { break; }
        }
    }
    fn drill_at(&mut self, i: usize, code: f64, x: f64, y: f64) {
        let init = self.cycle_init_z.unwrap_or(self.core.ppos[2]);
        let r = self.cyc_r.unwrap_or(init);
        let z = self.cyc_z.unwrap_or(r);
        let back = if code == 87.0 { init } else if self.core.modal.retract == 98 { init.max(r) } else { r };
        self.core.hole(i, code, Hole { x, y, r, z, back, q: self.cyc_q, p: self.cyc_p });
    }

    /// Haas G70 (cerchio di fori), G71 (arco di fori), G72 (fori in linea): il ciclo attivo su ogni posizione.
    fn bolt_pattern(&mut self, code: f64, words: &Words, i: usize) {
        if self.motion < 73.0 { self.core.warn(&format!("pattern{}", js::fmt(code)), i, &trf!("G{}: nessun ciclo fisso attivo, schema di fori ignorato", js::fmt(code))); return; }
        let u = self.unit();
        let abs = self.core.modal.abs;
        if words[li('Z')].is_some() || words[li('R')].is_some() {
            let init = self.cycle_init_z.unwrap_or(self.core.ppos[2]);
            if let Some(r) = words[li('R')] { self.cyc_r = Some(r * u + if abs { 0.0 } else { init }); }
            if let Some(z) = words[li('Z')] { self.cyc_z = Some(z * u + if abs { 0.0 } else { self.cyc_r.unwrap_or(init) }); }
        }
        let n = self.core.repeats(i, words[li('L')].unwrap_or(0.0));
        let ii = words[li('I')].unwrap_or(0.0) * u;
        let jj = words[li('J')].unwrap_or(0.0);
        let or0 = |v: f64| if v == 0.0 || v.is_nan() { 0.0 } else { v };
        let (cx, cy) = (or0(self.core.ppos[0]), or0(self.core.ppos[1]));
        for k in 0..n {
            if self.core.ended { break; }
            let kf = k as f64;
            let (x, y) = if code == 72.0 {
                (cx + kf * ii * (jj * DEG).cos(), cy + kf * ii * (jj * DEG).sin())
            } else {
                let a = (jj + kf * if code == 70.0 { 360.0 / n as f64 } else { words[li('K')].unwrap_or(0.0) }) * DEG;
                (cx + ii * a.cos(), cy + ii * a.sin())
            };
            let m = self.motion;
            self.drill_at(i, m, x, y);
        }
        if code != 72.0 { self.core.ppos = self.core.to_program(self.core.pos); }
    }

    /// Haas G12/G13 (e cerchio di fresatura Fanuc): cerchi concentrici dal centro, poi ritorno al centro.
    fn circular_pocket(&mut self, cw: bool, words: &Words, i: usize) {
        let u = self.unit();
        let or0 = |v: f64| if v == 0.0 || v.is_nan() { 0.0 } else { v };
        let (cx, cy) = (or0(self.core.ppos[0]), or0(self.core.ppos[1]));
        let tr = match words[li('D')] {
            Some(d) => { let d = js::round(d); self.core.d_register.get(&(d as i64)).copied().or_else(|| self.tool_radius(d)).unwrap_or(0.0) }
            None => self.active_tool().map_or(0.0, |t| t.hint.dia) / 2.0,
        };
        if let Some(z) = words[li('Z')] { let tz = if self.core.modal.abs { z * u } else { self.core.ppos[2] + z * u }; self.core.line(i, FEED, 1.0, [cx, cy, tz]); }
        let first = words[li('I')].unwrap_or(0.0) * u;
        let last = words[li('K')].map_or(first, |k| k * u);
        let q = words[li('Q')].map_or(0.0, |q| (q * u).abs());
        let mut radii = Vec::new();
        if q > 0.0 && last > first {
            // Q minuscolo: al più 1000 giri, come in `Core::hole`.
            let (q, mut r) = (q.max((last - first) / 1000.0), first);
            for _ in 0..=1000 { if r >= last - 1e-9 { break; } radii.push(r); r += q; }
        }
        radii.push(last);
        for rr in radii {
            let r = rr - tr;
            if r <= 1e-6 { continue; }
            self.core.line(i, FEED, 1.0, [cx + r, cy, f64::NAN]);
            self.core.arc(i, cw, [cx + r, cy, f64::NAN], Some([cx, cy]), None, 0.0);
        }
        self.core.line(i, FEED, 1.0, [cx, cy, f64::NAN]);
    }

    /// G28/G30 (riferimento passando per il punto intermedio), G29 (ritorno), G53 (coordinate macchina).
    fn reference_move(&mut self, code: f64, words: &Words, i: usize) {
        let u = self.unit();
        let xyz = [words[li('X')], words[li('Y')], words[li('Z')]];
        let listed = xyz.map(|v| v.is_some());
        let scaled = xyz.map(|v| v.map(|v| v * u));
        if code == 53.0 {
            let kind = if self.motion == 1.0 { FEED } else { RAPID };
            self.core.machine_line(i, kind, 53.0, scaled.map(|v| v.unwrap_or(f64::NAN)), "G53");
            return;
        }
        if code == 29.0 { let t = self.target(scaled); self.core.line(i, RAPID, 29.0, t); return; }
        if self.core.opts.origins.is_none() { self.core.warn(&format!("g{}", js::fmt(code)), i, &trf!("G{} non simulato: posizione invariata", js::fmt(code))); return; }
        let all = self.haas && !listed.iter().any(|v| *v);
        let axes = if all { [true; 3] } else { listed };
        if !axes.iter().any(|v| *v) { return; }
        // Punto intermedio nel sistema di programma (assoluto o incrementale), poi riferimento in coordinate macchina.
        let mid = self.target(scaled);
        if listed.iter().any(|v| *v) { self.core.line(i, RAPID, code, mid); }
        if code == 30.0 { self.core.warn("g30", i, tr("G30: posizione del riferimento 2/3/4 non nota, uso lo zero macchina")); }
        self.core.machine_line(i, RAPID, code, axes.map(|on| if on { 0.0 } else { f64::NAN }), &format!("G{}", js::fmt(code)));
    }

    /// G10: L2 / L20 origini, L12 / L13 correttori raggio.
    fn data_setting(&mut self, words: &Words, i: usize) {
        let l = js::round(words[li('L')].unwrap_or(2.0)) as i64;
        let p = js::round(words[li('P')].unwrap_or(0.0)) as i64;
        let u = self.unit();
        if l == 2 || l == 20 {
            let label = if l == 20 { if self.haas { format!("G154 P{p}") } else { format!("G54.1 P{p}") } } else if p == 0 { "EXT".into() } else { format!("G{}", 53 + p) };
            for (k, letter) in ['X', 'Y', 'Z'].into_iter().enumerate() {
                let Some(v) = words[li(letter)] else { continue };
                let before = self.core.defined_origins.get(&label).copied().or_else(|| self.core.origin_of(&label)).unwrap_or([0.0; 3]);
                let value = if self.core.modal.abs { v * u } else { before[k] + v * u };
                self.define_origin(&label, k, value, i);
            }
            return;
        }
        if [12, 13, 10, 11].contains(&l) {
            if let (true, Some(r)) = (l == 12 || l == 13, words[li('R')]) { self.core.set_radius(p, r * u); }
            return;
        }
        self.core.warn(&format!("g10L{l}"), i, &trf!("G10 L{} non simulato", l));
    }

    /// G53.1: assi rotativi orientati sull'asse Z del piano inclinato (G68.2).
    fn align_tool(&mut self, i: usize) {
        let Some(t) = self.tilt else { return };
        if !self.core.align_tool(i, [t.m[2], t.m[5], t.m[8]], self.opts.rotary.as_deref(), false) {
            self.core.warn("g531", i, tr("G53.1: macchina senza gli assi rotativi che servono, utensile non orientato"));
        }
    }
}

impl MacroContext for Run<'_> {
    fn get(&mut self, n: f64) -> Value {
        let n = n as i64;
        let u = self.unit();
        // La posizione letta alla quota del cambio dipende dalla G54 e dalla lunghezza dell'utensile.
        if self.core.home[2] && (5001..=5063).contains(&n) { self.core.machine_moves = true; }
        match n {
            0 => None,
            1..=33 => self.frame.locals.borrow()[n as usize],
            100..=199 | 500..=999 => self.common.get(&n).copied().flatten(),
            4001..=4130 => self.modal_code(n),
            5001..=5003 => Some(self.core.ppos[(n - 5001) as usize] / u),
            5041..=5043 => Some(self.core.ppos[(n - 5041) as usize] / u),
            5061..=5063 => Some(self.core.ppos[(n - 5061) as usize] / u),
            5004..=5006 => Some(self.core.rot[(n - 5004) as usize]),
            5021..=5023 => {
                let k = (n - 5021) as usize;
                let wcs = self.core.modal.wcs.clone();
                Some(match self.core.origin_of(&wcs) { Some(o) => (self.core.pos[k] + o[k] + self.core.gauge[k]) / u, None => self.core.pos[k] / u })
            }
            _ => {
                if let Some(label) = self.wcs_label_of(n) {
                    let k = Self::wcs_axis_of(n);
                    if k > 2 { return Some(0.0); }
                    let o = self.core.defined_origins.get(&label).copied().or_else(|| self.core.opts.origins.as_ref().and_then(|o| o.get(&label).copied()));
                    return Some(o.map_or(0.0, |o| o[k] / u));
                }
                if (3001..=3012).contains(&n) || n == 3901 || n == 3902 { return Some(0.0); }
                if (13001..=13999).contains(&n) || (2401..=2600).contains(&n) {
                    let d = if n >= 13001 { n - 13000 } else { n - 2400 };
                    return Some(self.core.d_register.get(&d).copied().or_else(|| self.tool_radius(d as f64)).unwrap_or(0.0) / u);
                }
                if let Some(v) = self.system.get(&n) { return *v; }
                if n >= 1000 { let pc = self.pc; self.core.warn(&format!("sysvar{n}"), pc, &trf!("Variabile di sistema #{} non disponibile in simulazione: vale 0", n)); return Some(0.0); }
                None
            }
        }
    }
    fn named(&mut self, name: &str) -> Value { self.named.get(name).copied().flatten() }
}

#[cfg(test)]
mod tests {
    use crate::gcode::{parse_program, Program};

    fn read(text: &str) -> Program { parse_program(text, "p.nc", Default::default()) }

    /// La scansione a mano dà le stesse parole delle espressioni regolari del parser originale, su righe a caso.
    #[test]
    fn simple_words_match_the_regexes() {
        let old = |code: &str| {
            if re!(r"[#\[\]=]").is_match(code) || re!(r"[A-Za-z]\s*[A-Za-z]").is_match(code) { return None; }
            Some(re!(r"([A-Za-z])\s*([+-]?(?:\d+\.?\d*|\.\d+))").captures_iter(code).map(|m| (m[1].to_ascii_uppercase(), m[2].to_string())).collect::<Vec<_>>())
        };
        let parts = ["G", "x", "Y", "7", "0", "12", ".", "+", "-", " ", "\t", "\u{a0}", "è", "%", ",", "#", "=", "/"];
        let (mut seed, mut simple) = (1u64, 0);
        for _ in 0..200_000 {
            let mut code = String::new();
            for _ in 0..8 {
                seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
                code += parts[(seed >> 33) as usize % parts.len()];
            }
            let new = super::simple_words(&code).map(|w| w.into_iter().map(|(l, t)| (l.to_string(), t.to_string())).collect::<Vec<_>>());
            assert_eq!(new, old(&code), "{code:?}");
            simple += usize::from(new.is_some_and(|w| w.len() > 1));
        }
        assert!(simple > 1000, "poche righe semplici: {simple}");
    }

    /// Mandrino fermo dopo M5 o senza M3 dopo M6: un avviso, contato per operazione. Non sulle maschiature né sul tornio,
    /// dove la torretta non lo ferma. E il correttore H di un altro utensile.
    #[test]
    fn still_spindle_and_wrong_offset_warn() {
        use crate::gcode::{MachineMotion, ParseOptions};
        let warnings = |text: &str, mill: bool| {
            let machine = Some(MachineMotion { rates: [None; 6], tool_gauge: Box::new(|_| [0.0; 3]), change_z: mill.then_some(0.0), head: [false; 3] });
            let p = parse_program(text, "p.nc", ParseOptions { machine, lathe: (!mill).then(Default::default), ..Default::default() });
            p.warnings.into_iter().map(|w| (w.line, w.message.split(':').next().unwrap().to_string(), w.count)).collect::<Vec<_>>()
        };
        let still = |line, count| vec![(line, "Lavorazione a mandrino fermo".to_string(), count)];
        assert_eq!(warnings("T1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 Z-1 F100\nX10\nM5\nX20\nT2 M6\nG1 X30\nX40\n", true), still(6, 2));
        assert!(warnings("T1 M6\nS1000 M3\nG0 X0 Y0 Z5\nG1 Z-1 F100\nT2 M3 S500 M6\nG1 X30\nM5\nG1 Z5\nG84 X0 Z-5 R2 F500\n", true).is_empty());
        // M13 e M14 accendono il mandrino; Siemens con M6 dopo M3 nella riga; un programma senza nessun M3 ha un solo avviso.
        assert!(warnings("T1 M6\nS1000 M13\nG0 X0 Y0 Z5\nG1 Z-1 F100\nT2 M6\nS900 M14\nG1 X30\n", true).is_empty());
        assert_eq!(warnings("G0 X0 Y0 Z5\nG1 Z-1 F100\nT2 M6\nG1 X30\n", true), still(1, 2));
        let named = |text: &str, name: &str| {
            let machine = Some(MachineMotion { rates: [None; 6], tool_gauge: Box::new(|_| [0.0; 3]), change_z: Some(0.0), head: [false; 3] });
            parse_program(text, name, ParseOptions { machine, ..Default::default() }).warnings.iter().filter(|w| w.message.starts_with("Lavorazione a mandrino fermo")).count()
        };
        let siemens = |start: &str| named(&format!("G17 G90 G54\n{start}\nG0 X0 Y0 Z10\nG1 Z-1 F300\nCYCLE84(10,0,2,-15,,0.5,3,,1.25,0,400,400)\n"), "p.mpf");
        assert_eq!(["T1 M6 S500 M3", "S500 M3 T1 M6", "T1 M6\nS500 M13", "T1 M6 S500"].map(siemens), [0, 0, 0, 1]);
        let klartext = |m: &str| named(&format!("0 BEGIN PGM A MM\n1 TOOL CALL 1 Z S500 F300\n2 L X+0 Y+0 Z+10 R0 FMAX {m}\n3 L Z-1 F300\n4 END PGM A MM\n"), "a.h");
        assert_eq!(["M3", "M13", ""].map(klartext), [0, 0, 1]);
        // M5 vale a fine blocco, anche se la compensazione emette dopo il taglio; il taglio dopo, o a mandrino già fermo, no.
        let stop = |end: &str| format!("T1 M6\nG54 S1000 M3\nG0 X0 Y0 Z5\nG1 Z-1 F100\n{end}\n");
        for name in ["p.nc", "p.mpf"] { assert_eq!(["G1 X50 M5\nG0 Z50", "G1 X50 M5\nG1 X60", "M5\nG1 X60 M5"].map(|e| named(&stop(e), name)), [0, 1, 1], "{name}"); }
        let machine = Some(MachineMotion { rates: [None; 6], tool_gauge: Box::new(|_| [0.0; 3]), change_z: Some(0.0), head: [false; 3] });
        let p = parse_program(&format!("(T1 D=10)\n{}", stop("G41 D1 G1 X10\nY50\nG0 Z50 M5")), "p.nc", ParseOptions { machine, compensation: Some(true), ..Default::default() });
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        // Siemens, indirizzo esteso del mandrino 1.
        let p = |m: &str| parse_program(&format!("T1 M6\nG54\nS1=1000 {m}\nG0 X0 Y0 Z5\nG1 Z-1 F100\n"), "p.mpf", Default::default()).moves.last().map(|m| (m.modal.spindle, m.modal.spindle_dir));
        assert_eq!((p("M1=3"), p("M1=5")), (Some((1000.0, 3)), Some((1000.0, 0))));
        assert!(warnings("T1 S1000 M3\nG0 X0 Y0 Z5\nG1 Z-1 F100\nT2 S500 M3\nG1 X30\n", true).is_empty());
        assert!(warnings("T0101\nG97 S1000 M3\nG0 X50. Z2.\nG1 Z-5. F0.2\nT0202\nG1 X60.\n", false).is_empty());
        assert_eq!(warnings("T1 M6\nG43 H4 Z5.\nT2 M6\nG43 H2 Z5.\n", true), [(1, "T1 con correttore H4".to_string(), 1)]);
    }

    /// Gli esempi letti con una fresa: l'avviso «da tornio» per quelli da tornio e per nessun altro; mai senza macchina.
    #[test]
    fn lathe_program_on_a_mill_warns() {
        use crate::gcode::{LATHE_ON_MILL, MachineMotion, ParseOptions};
        let warned = |text: &str, name: &str, machine: bool| {
            let machine = machine.then(|| MachineMotion { rates: [None; 6], tool_gauge: Box::new(|_| [0.0; 3]), change_z: Some(0.0), head: [false; 3] });
            parse_program(text, name, ParseOptions { machine, ..Default::default() }).warnings.iter().any(|w| w.message == LATHE_ON_MILL)
        };
        let found = |machine: bool| crate::samples::SAMPLES.iter().filter(|x| warned(&x.text, x.file, machine)).map(|x| x.id).collect::<Vec<_>>();
        assert_eq!(found(true), ["lathe", "between", "cflange", "vtl"]);
        assert!(found(false).is_empty());
        // Codici attaccati e G50 con S nella stessa riga; non un M6, una T corta, G50.1, G50 senza S, i commenti.
        let is = |text: &str| warned(text, "p.nc", true);
        assert!(is("N10T0101M8\nG96S200M3\nX10.\n") && is("G50 S2000\nT0202\nG97 S900 M3\n") && is("G50S#500\nT0202\n"));
        for t in ["T0101 M6\nG96 S200\n", "T12 G96 S200\n", "T0101\nG50.1 X0 S20\n", "T0101\nG50\nS2000 M3\n", "T0101\nG97 S900\n", "T0101 (G96 S200)\n", "T1\nG96 S200 (T0101)\n"] { assert!(!is(t), "{t}"); }
        assert!(!warned("T0101\nG96 S200 M4\nG0 X50 Z2\n", "p.mpf", true), "solo i programmi ISO");
    }

    /// G41 con un utensile senza diametro nel commento: si compensa con quello presunto, dicendolo.
    #[test]
    fn unknown_radius_warns() {
        let count = |tool: &str| parse_program(&format!("({tool})\nT1 M6\nG0 X0 Y0 Z0\nG41 D1 G1 X10 F100\nY10\nG40 X0\n"), "p.nc", crate::gcode::ParseOptions { compensation: Some(true), ..Default::default() })
            .warnings.iter().filter(|w| w.message.starts_with("Raggio utensile ignoto")).count();
        assert_eq!((count("T1 FRESA"), count("T1 FRESA D=10")), (1, 0));
    }

    /// Un G0 senza G80 annulla il ciclo: il secondo ciclo con G98 torna alla Z100 da cui parte, non alla Z5 del primo.
    #[test]
    fn rapid_cancels_the_cycle() {
        let p = read("T1 M6\nG0 X10. Y10. Z5.\nG98 G81 X10. Z-10. R2. F200.\nG0 Z100.\nG98 G81 X50. Z-10. R2.\nX70.\nG80\n");
        let last = |line: usize| p.moves.iter().rfind(|m| m.line == line).unwrap().z1;
        assert_eq!((last(2), last(4), last(5)), (5.0, 100.0, 100.0));
    }

    /// G66: la macro parte dopo ogni posizione del programma, non dopo i suoi stessi movimenti, nemmeno in una macro
    /// chiamata da lei.
    #[test]
    fn modal_macro_does_not_call_itself() {
        let p = read("O1\nT1 M6\nG0 X0. Y0. Z5.\nG66 P9010\nG0 X20.\nX40.\nG67\nX60.\nM30\nO9010\nG91 G1 Z-1. F500.\nG65 P9011\nZ1.\nG90\nM99\nO9011\nZ-0.5\nZ0.5\nM99\n");
        assert!(p.warnings.is_empty(), "{:?}", p.warnings);
        assert_eq!(p.moves.iter().filter(|m| m.line > 8).count(), 2 * 4);
        assert_eq!(p.moves.last().map(|m| (m.x1, m.z1)), Some((60.0, 5.0)));
    }
}
