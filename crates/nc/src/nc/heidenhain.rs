//! Lettore Heidenhain Klartext (TNC 320/620/640, iTNC 530) e DIN/ISO (tradotto riga per riga in Klartext).
//!
//! Fonti: «TNC 640 – Manuale utente programmazione Klartext» (L, C, CC, CR, CT, LP, CP, RND, CHF, APPR/DEP, RL/RR/R0,
//! FMAX/FAUTO, M91/M92/M140, LBL/CALL LBL REP, parametri Q con FN 0…FN 14 e formule, PLANE) e «Programmazione cicli di
//! lavorazione» (cicli 200–209, 240, 251, 252, 220, 221, PATTERN DEF, cicli 7, 8, 9, 10, 11, 19, cicli storici 1, 2, 17).
//! Regole scritte dai manuali, senza codice di terzi.
//!
//! Limiti dichiarati con un avviso: programmazione libera FK, tabelle (punti zero, punti, preset), cicli di tastatura,
//! cicli di fresatura diversi da 251/252/208, PLANE PROJECTED.

use super::core::{compose, plane_axes, rotation, scale, translate, Affine, Core, Hole, RotaryAxis, IDENTITY};
use super::iso::Prescan;
use super::macro_expr::{compile_expr, Expr, MacroContext, Value};
use crate::gcode::{StockDirective, FEED, RAPID};
use crate::i18n::tr;
use crate::{js, trf, Vec3};
use regex::{Captures, Regex};
use std::collections::{HashMap, HashSet};

const DEG: f64 = std::f64::consts::PI / 180.0;
const MAX_BLOCKS: usize = 20_000_000;
const AXES: [&str; 3] = ["X", "Y", "Z"];
const NUMQ: &str = r"[+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+)";

#[derive(Clone, Debug)]
pub struct Stmt { pub line: usize, pub text: String, pub comment: String }

fn strip_comment(raw: &str) -> (String, String) {
    let mut in_str = false;
    for (i, ch) in raw.char_indices() {
        if ch == '"' { in_str = !in_str; }
        else if ch == ';' && !in_str { return (raw[..i].trim().into(), raw[i + 1..].trim().into()); }
    }
    (raw.trim().into(), String::new())
}

/// `code.replace(/^\d+\s*(?=\S)/, '')` (senza lookahead): il numero di blocco iniziale.
fn strip_block_number(code: &str) -> &str {
    let n = code.bytes().take_while(u8::is_ascii_digit).count();
    if n == 0 { return code; }
    let rest = &code[n..];
    let ws = rest.len() - rest.trim_start().len();
    if ws < rest.len() { return &rest[ws..]; }
    // Solo cifre: un blocco con il numero e al più un commento.
    if rest.is_empty() { "" } else { code }
}

/// Blocchi: numero di blocco tolto, righe con ~ unite alla successiva (definizioni dei cicli).
pub fn statements(lines: &[String]) -> Vec<Stmt> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < lines.len() {
        let start = i;
        let (mut code, mut comment) = strip_comment(&lines[i]);
        while code.ends_with('~') && i + 1 < lines.len() {
            i += 1;
            let (nc, ncm) = strip_comment(&lines[i]);
            code = format!("{} {}", code[..code.len() - 1].trim_end(), nc);
            if comment.is_empty() { comment = ncm; }
        }
        if code.ends_with('~') { code.pop(); }
        let mut code = strip_block_number(&code).trim().to_string();
        if let Some(c) = code.strip_prefix('*') { comment = c.trim_start_matches(|c: char| c.is_whitespace() || c == '-').trim().to_string(); code.clear(); }
        // Più istruzioni nella stessa riga (traduzione DIN/ISO): separate da \n.
        for part in code.split('\n') { out.push(Stmt { line: start, text: part.trim().into(), comment: comment.clone() }); }
        i += 1;
    }
    out
}

fn tool_call_re() -> &'static Regex { re!(r#"(?i)^TOOL\s+CALL\s*(?:(\d+)|"([^"]*)"|'([^']*)'|(Q[LR]?\d+))?\s*(?:([XYZ])\b)?(.*)$"#) }
fn opt<'a>(c: &'a Captures, k: usize) -> Option<&'a str> { c.get(k).map(|m| m.as_str()) }

/// Numeri degli utensili chiamati per nome: dopo il numero più alto chiamato per numero.
fn tool_numbers(st: &[Stmt]) -> HashMap<String, i64> {
    let (mut max, mut names) = (0i64, Vec::<String>::new());
    for s in st {
        let Some(m) = tool_call_re().captures(&s.text) else { continue };
        if let Some(n) = opt(&m, 1) { max = max.max(js::num(n) as i64); }
        if let Some(name) = opt(&m, 2).or(opt(&m, 3)) { if !name.is_empty() && !names.iter().any(|x| x == name) { names.push(name.into()); } }
    }
    names.into_iter().enumerate().map(|(k, n)| (n, max + k as i64 + 1)).collect()
}

pub fn prescan_heidenhain(lines: &[String]) -> Prescan {
    let st = statements(lines);
    let named = tool_numbers(&st);
    let mut p = Prescan { tool_comments: HashMap::new(), stock_directive: None, has_m6: false, first_z: None, turning: false };
    let mut inch = false;
    let mut blk_min: Option<Vec3> = None;
    let num = |r: &Regex, t: &str| r.captures(t).map(|m| js::parse_float(&m[1]));
    // Un blocco numerato con solo un commento («3 ; SGROSSATURA FORO D30»): di solito dice la lavorazione, non l'utensile.
    let note = |s: &Stmt| re!(r"^\s*\d+\s*;").is_match(&lines[s.line]);
    let names_tool = |c: &str| re!(r"(?i)\b(?:FRESA|PUNTA|MASCHIO|ALESATORE|CENTRINO|BULINO|SMUSSATORE|SVASATORE|LAMATORE|BARENO|UTENSILE|(?:END\s*)?MILL|CUTTER|DRILL|TAP|REAMER|\w*FR(?:Ä|AE)SER|\w*BOHRER|REIBAHLE|SENKER)\b").is_match(c);
    for (k, s) in st.iter().enumerate() {
        let t = s.text.to_uppercase();
        if re!(r"^BEGIN\s+PGM\s+\S+\s+INCH").is_match(&t) { inch = true; }
        if let Some(m) = tool_call_re().captures(&s.text) {
            let name = opt(&m, 2).or(opt(&m, 3));
            if opt(&m, 1).is_some_and(|v| !v.is_empty()) || name.is_some_and(|v| !v.is_empty()) {
                let n = match opt(&m, 1) { Some(v) if !v.is_empty() => js::num(v) as i64, _ => named[name.unwrap()] };
                if !p.tool_comments.contains_key(&n) {
                    let mut comment = s.comment.clone();
                    let mut j = k as i64 - 1;
                    while comment.is_empty() && j >= (k as i64 - 2).max(0) { let o = &st[j as usize]; if o.text.is_empty() && !o.comment.is_empty() && (!note(o) || names_tool(&o.comment)) { comment = o.comment.clone(); } j -= 1; }
                    let text = [name.unwrap_or(""), &comment].iter().filter(|x| !x.is_empty()).copied().collect::<Vec<_>>().join(" - ");
                    if !text.is_empty() { p.tool_comments.insert(n, format!("T{n} {text}")); }
                }
            }
        }
        let u = if inch { 25.4 } else { 1.0 };
        if re!(r"^BLK\s+FORM\s+0\.1").is_match(&t) {
            blk_min = Some([num(re!(r"\sX([+-]?[\d.]+)"), &t).unwrap_or(0.0) * u, num(re!(r"\sY([+-]?[\d.]+)"), &t).unwrap_or(0.0) * u, num(re!(r"\sZ([+-]?[\d.]+)"), &t).unwrap_or(0.0) * u]);
        } else if let (true, Some(lo)) = (re!(r"^BLK\s+FORM\s+0\.2").is_match(&t), blk_min) {
            let v = |l: &str, k2: usize| {
                if let Some(inc) = num(&Regex::new(&format!(r"\sI{l}([+-]?[\d.]+)")).unwrap(), &t) { return lo[k2] + inc * u; }
                num(&Regex::new(&format!(r"\s{l}([+-]?[\d.]+)")).unwrap(), &t).map_or(lo[k2], |a| a * u)
            };
            let hi = [v("X", 0), v("Y", 1), v("Z", 2)];
            p.stock_directive = Some(StockDirective { min: [0, 1, 2].map(|k2| lo[k2].min(hi[k2])), max: [0, 1, 2].map(|k2| lo[k2].max(hi[k2])) });
        } else if re!(r"^BLK\s+FORM\s+CYLINDER").is_match(&t) {
            let r = num(re!(r"\sR([\d.]+)"), &t).unwrap_or_else(|| num(re!(r"\sD([\d.]+)"), &t).unwrap_or(0.0) / 2.0) * u;
            let l = num(re!(r"\sL([\d.]+)"), &t).unwrap_or(0.0) * u;
            let dist = num(re!(r"\sDIST([+-]?[\d.]+)"), &t).unwrap_or(0.0) * u;
            p.stock_directive = Some(StockDirective { min: [-r, -r, dist - l], max: [r, r, dist] });
        }
        if p.first_z.is_none() && re!(r"^L\s").is_match(&t) && !re!(r"\bM9[12]\b").is_match(&t) {
            if let Some(z) = num(re!(r"\sZ([+-]?[\d.]+)"), &t) { p.first_z = Some(z * u); }
        }
    }
    p
}

#[derive(Default, Clone)]
struct Words {
    v: HashMap<String, f64>,
    inc: HashSet<String>,
    comp: Option<String>,
    fmax: bool,
    fauto: bool,
    dr: Option<char>,
    ms: Vec<f64>,
}
impl Words { fn get(&self, k: &str) -> Option<f64> { self.v.get(k).copied() } }

struct QCtx<'a>(&'a HashMap<String, Value>);
impl MacroContext for QCtx<'_> {
    fn get(&mut self, _n: f64) -> Value { None }
    fn named(&mut self, n: &str) -> Value { Some(self.0.get(n).copied().flatten().unwrap_or(0.0)) }
}

type R<T> = Result<T, String>;

struct Run<'a> {
    core: &'a mut Core,
    rotary: Option<&'a [RotaryAxis]>,
    st: Vec<Stmt>,
    named: HashMap<String, i64>,
    labels: HashMap<String, usize>,
    values: HashMap<String, Value>,
    exprs: HashMap<String, Expr>,
    unit: f64,
    pc: usize,
    /// Sottoprogrammi aperti: riga del ritorno, inizio, ripetizioni ancora da fare.
    stack: Vec<(usize, usize, i64)>,
    reps: HashMap<usize, i64>,
    cc: Option<[f64; 2]>,
    dir: char,
    last_dir: Option<[f64; 2]>,
    comp_side: i8,
    delta_r: f64,
    tool_feed: f64,
    cyc: Option<i64>,
    modal_call: bool,
    legacy: HashMap<i64, HashMap<usize, f64>>,
    pattern: Option<Vec<[f64; 3]>>,
    shift: [f64; 3],
    tilt: Option<Affine>,
    mirror: [f64; 3],
    rot_z: f64,
    scl: [f64; 3],
    consumed: HashSet<usize>,
    fk_warned: bool,
}

pub fn run_heidenhain(core: &mut Core, lines: &[String], rotary: Option<&[RotaryAxis]>, block_skip: bool) {
    let st = statements(lines);
    let named = tool_numbers(&st);
    let mut labels = HashMap::new();
    for (k, s) in st.iter().enumerate() {
        if let Some(m) = re!(r#"(?i)^LBL\s*(?:"([^"]*)"|'([^']*)'|(\S+))"#).captures(&s.text) {
            let n = opt(&m, 1).or(opt(&m, 2)).or(opt(&m, 3)).unwrap_or("").to_uppercase();
            if !n.is_empty() && n != "0" { labels.entry(n).or_insert(k); }
        }
    }
    let mut run = Run {
        core, rotary, st, named, labels, values: HashMap::new(), exprs: HashMap::new(), unit: 1.0, pc: 0, stack: Vec::new(), reps: HashMap::new(),
        cc: None, dir: '+', last_dir: None, comp_side: 0, delta_r: 0.0, tool_feed: 0.0, cyc: None, modal_call: false, legacy: HashMap::new(),
        pattern: None, shift: [0.0; 3], tilt: None, mirror: [1.0; 3], rot_z: 0.0, scl: [1.0; 3], consumed: HashSet::new(), fk_warned: false,
    };
    let mut executed = 0;
    while run.pc < run.st.len() && !run.core.ended {
        executed += 1;
        if executed > MAX_BLOCKS { let l = run.st[run.pc].line; run.core.warn("runaway", l, tr("Esecuzione interrotta: troppi blocchi eseguiti (ciclo infinito?)")); break; }
        let k = run.pc;
        run.pc += 1;
        let s = run.st[k].clone();
        let i = s.line;
        let mut text = s.text.as_str();
        if text.is_empty() { if !s.comment.is_empty() { run.core.last_comment = Some(s.comment.clone()); run.core.last_comment_line = i as i64; } continue; }
        if let Some(t) = text.strip_prefix('/') { if block_skip { continue; } text = t.trim(); }
        if let Err(e) = run.exec(text, k, i, &s.comment) { run.core.warn(&format!("eval{i}"), i, &trf!("Blocco non interpretato: {}", e)); }
    }
    run.core.flush_comp();
}

fn sub3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn cross3(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn norm3(a: [f64; 3]) -> [f64; 3] { let l = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt(); let l = if l == 0.0 { 1.0 } else { l }; [a[0] / l, a[1] / l, a[2] / l] }
fn fin(v: f64, d: f64) -> f64 { if v.is_finite() { v } else { d } }

impl Run<'_> {
    fn set(&mut self, name: String, v: f64) {
        let old = self.values.insert(name.clone(), Some(v)).flatten();
        self.core.wrote(name, old, Some(v));
    }
    fn q(&self, n: i64) -> f64 { self.values.get(&format!("Q{n}")).copied().flatten().unwrap_or(0.0) }
    fn value(&mut self, src: &str) -> R<f64> {
        // Numeri semplici (quasi tutti i blocchi CAM): niente compilazione né cache.
        if re!(r"^[+-]?(?:\d+\.?\d*|\.\d+)$").is_match(src) { return Ok(js::parse_float(src)); }
        let e = match self.exprs.get(src) {
            Some(e) => e.clone(),
            None => {
                // Funzioni senza parentesi (SIN Q1, SQ 2) e potenza a^b portate alla forma con parentesi.
                let n = re!(r"(?i)\b(SIN|COS|TAN|ASIN|ACOS|ATAN|SQRT|SQ|ABS|INT|FRAC|NEG|LN|LOG|EXP|SGN)\s+([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))").replace_all(src, "$1($2)");
                let n = re!(r"(?i)(Q[LR]?\d+|\d+\.?\d*|\([^()]*\))\s*\^\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\([^()]*\)))").replace_all(&n, "POW($1,$2)");
                let e = compile_expr(&n, Some(re!(r"(?i)^Q[LRS]?\d+$").clone()), '(')?;
                self.exprs.insert(src.to_string(), e.clone());
                e
            }
        };
        Ok(e(&mut QCtx(&self.values))?.unwrap_or(0.0))
    }

    fn apply_frame(&mut self) {
        let n = plane_axes(self.core.modal.plane)[2];
        let mut f = compose(&rotation(n, self.rot_z, [0.0; 3]), &compose(&scale(self.mirror[0], self.mirror[1], self.mirror[2], [0.0; 3]), &scale(self.scl[0], self.scl[1], self.scl[2], [0.0; 3])));
        if let Some(t) = &self.tilt { f = compose(t, &f); }
        self.core.set_frame(compose(&translate(self.shift[0], self.shift[1], self.shift[2]), &f));
    }
    /// Raggio attivo (libreria o commento, più DR); NaN se ignoto.
    fn radius(&self) -> f64 { self.core.active_tool_radius().unwrap_or(f64::NAN) + self.delta_r }

    fn exec(&mut self, text: &str, k: usize, i: usize, comment: &str) -> R<()> {
        // Movimenti per primi: sono quasi tutti i blocchi di un programma CAM.
        if let Some(m) = re!(r"(?i)^(LP|LN|L|CC|CR|CT|CP|C|RND|CHF)(\s.*)?$").captures(text) {
            let rest = opt(&m, 2).unwrap_or("").to_string();
            return self.motion(&m[1].to_uppercase(), &rest, k, i);
        }
        let t = text.to_uppercase();
        if let Some(m) = re!(r"^BEGIN\s+PGM\s+\S+\s+(MM|INCH)").captures(&t) {
            self.unit = if &m[1] == "INCH" { 25.4 } else { 1.0 };
            let inch = self.unit != 1.0;
            self.core.set_modal(|md| md.inch = inch);
            return Ok(());
        }
        if re!(r"^END\s+PGM").is_match(&t) { self.core.flush_comp(); self.core.ended = true; return Ok(()); }
        if re!(r"^FUNCTION\s+(RESET\s+)?TCPM\b").is_match(&t) { self.core.set_tcp(!t.contains("RESET")); return Ok(()); }
        if re!(r"^(BLK\s+FORM|TOOL\s+DEF|DECLARE|QS\d+\s*=|FUNCTION\s+(?:MODE|PARAXCOMP|PARAXMODE|LIFTOFF|CORRDATA|PROG\s+PATH)|SEL\s+(?:TABLE|CORR-TABLE))").is_match(&t) { return Ok(()); }
        if let Some(m) = tool_call_re().captures(text) { return self.tool_call(&m, i, comment); }
        if let Some(m) = re!(r#"(?i)^LBL\s*(?:"([^"]*)"|'([^']*)'|(\S+))"#).captures(text) {
            if opt(&m, 3) == Some("0") {
                match self.stack.last_mut() {
                    Some((_, start, left)) if *left > 0 => { *left -= 1; self.pc = *start; }
                    Some(&mut (back, ..)) => { self.pc = back; self.stack.pop(); }
                    None => {}
                }
            }
            return Ok(());
        }
        if let Some(m) = re!(r#"(?i)^CALL\s+LBL\s*(?:"([^"]*)"|'([^']*)'|(\S+))(?:\s+REP\s*(\d+))?"#).captures(text) {
            let name = opt(&m, 1).or(opt(&m, 2)).or(opt(&m, 3)).unwrap_or("").to_uppercase();
            self.call_label(&name, opt(&m, 4).map(|r| js::num(r) as i64), k, i);
            return Ok(());
        }
        if re!(r"^CALL\s+PGM").is_match(&t) { self.core.warn(&format!("pgm{i}"), i, tr("CALL PGM: programma esterno non disponibile, chiamata saltata")); return Ok(()); }
        if let Some(m) = re!(r"(?i)^FN\s*(\d+)\s*:\s*(.*)$").captures(text) { return self.fn_(js::num(&m[1]) as i64, &m[2], i); }
        if let Some(m) = re!(r"(?i)^(Q[LR]?\d+)\s*=\s*(.+)$").captures(text) { let v = self.value(&m[2])?; self.set(m[1].to_uppercase(), v); return Ok(()); }
        if let Some(m) = re!(r"(?i)^CYCL\s+DEF\s+(\d+)\.(\d+)\s*(.*)$").captures(text) { return self.cycle_sub(js::num(&m[1]) as i64, js::num(&m[2]) as usize, &m[3], i); }
        if let Some(m) = re!(r"(?i)^CYCL\s+DEF\s+(\d+)\b(.*)$").captures(text) { return self.cycle_def(js::num(&m[1]) as i64, &m[2], i); }
        if let Some(m) = re!(r"(?i)^CYCL\s+CALL\b\s*(.*)$").captures(text) { return self.cycle_call(&m[1], i); }
        if let Some(m) = re!(r"(?i)^PATTERN\s+DEF\b(.*)$").captures(text) { self.pattern = Some(self.pattern_def(&m[1], i)?); return Ok(()); }
        if let Some(m) = re!(r"(?i)^PLANE\s+(\w+)(.*)$").captures(text) { return self.plane(&m[1].to_uppercase(), &m[2].to_uppercase(), i); }
        if let Some(m) = re!(r"(?i)^(APPR|DEP)\s+(LCT|PLCT|PLT|PLN|PCT|LT|LN|CT)\b(.*)$").captures(text) { return self.approach(&m[1].to_uppercase(), &m[2].to_uppercase(), &m[3], i); }
        if re!(r"^(FL|FLT|FC|FCT|FPOL|FSELECT|FSTOP|FK)\b").is_match(&t) {
            if !self.fk_warned { self.core.warn("fk", i, tr("Programmazione libera FK non simulata: blocchi FL/FC ignorati")); }
            self.fk_warned = true;
            return Ok(());
        }
        if let Some(m) = re!(r"^FUNCTION\s+DWELL\s+(TIME|REV)\s*(\S+)").captures(&t) {
            let v = self.value(&m[2])?;
            let s = if &m[1] == "TIME" { v } else { v / self.core.modal.spindle.max(1.0) * 60.0 };
            self.core.dwell(i, 4.0, s, false);
            return Ok(());
        }
        if re!(r"^TCH\s+PROBE").is_match(&t) { self.core.warn("probe", i, tr("Cicli di tastatura non simulati")); return Ok(()); }
        if re!(r"^(M\d|STOP)").is_match(&t) {
            let w = self.words(&re!(r"(?i)^STOP\s*").replace(text, ""))?;
            self.m_start(&w);
            self.m_end(&w, i, text);
            return Ok(());
        }
        let first_up = t.split_whitespace().next().unwrap_or("");
        let first = text.split_whitespace().next().unwrap_or("");
        self.core.warn(&format!("kw{first_up}"), i, &trf!("Istruzione «{}» non simulata", first));
        Ok(())
    }

    // ---------------------------------------------------------------- parole

    fn tokens(text: &str) -> Vec<String> {
        let mut out: Vec<String> = Vec::new();
        let mut depth = 0i32;
        for raw in text.split_whitespace() {
            if depth > 0 { out.last_mut().unwrap().push_str(raw); } else { out.push(raw.into()); }
            for ch in raw.chars() { if ch == '(' { depth += 1; } else if ch == ')' { depth -= 1; } }
        }
        out
    }
    fn words(&mut self, text: &str) -> R<Words> {
        let mut w = Words::default();
        for tok in Self::tokens(text) {
            let t = tok.to_uppercase();
            match t.as_str() {
                "RL" | "RR" | "R0" | "R+" | "R-" => { w.comp = Some(t); continue; }
                "FMAX" => { w.fmax = true; continue; }
                "FAUTO" => { w.fauto = true; continue; }
                "DR+" | "DR-" => { w.dr = t.chars().nth(2); continue; }
                _ => {}
            }
            let Some(m) = re!(r"^(IPR|IPA|PR|PA|CCA|LEN|IX|IY|IZ|IA|IB|IC|X|Y|Z|A|B|C|R|FU|FZ|F|S|M|DL|DR|NX|NY|NZ|TX|TY|TZ)([+\-(.\dQ].*)$").captures(&t) else { continue };
            let a = m[1].to_string();
            if a == "M" { let v = self.value(&m[2])?; w.ms.push(js::round(v)); continue; }
            let inc = a.len() > 1 && a.starts_with('I');
            let key = if inc { a[1..].to_string() } else { a.clone() };
            let v = self.value(&tok[a.len()..])?;
            w.v.insert(key.clone(), v);
            if inc { w.inc.insert(key); }
        }
        Ok(w)
    }
    /// Quote assolute di programma (X/IX…), in mm, partendo da `from`.
    fn resolve(&self, w: &Words, from: [f64; 3]) -> [f64; 3] {
        let mut t = from;
        for (k, l) in AXES.iter().enumerate() {
            let Some(v) = w.get(l) else { continue };
            t[k] = if w.inc.contains(*l) { fin(from[k], 0.0) + v * self.unit } else { v * self.unit };
        }
        t
    }

    // ---------------------------------------------------------------- utensile, M, compensazione

    fn tool_call(&mut self, m: &Captures, i: usize, comment: &str) -> R<()> {
        let name = opt(m, 2).or(opt(m, 3));
        let n = match (opt(m, 1).filter(|v| !v.is_empty()), name.filter(|v| !v.is_empty()), opt(m, 4).filter(|v| !v.is_empty())) {
            (Some(v), _, _) => Some(js::num(v) as i64),
            (None, Some(name), _) => self.named.get(name).copied(),
            (None, None, Some(q)) => Some(js::round(self.value(q)?) as i64),
            _ => None,
        };
        if let Some(axis) = opt(m, 5) {
            self.core.flush_comp();
            let plane = match axis.to_uppercase().as_str() { "Z" => 17, "Y" => 18, _ => 19 };
            self.core.set_modal(|md| md.plane = plane);
        }
        let rest = opt(m, 6).unwrap_or("").to_uppercase();
        let grab = |r: &Regex| r.captures(&rest).map(|c| c[1].to_string());
        let dr = grab(re!(r"\bDR\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))"));
        if let Some(n) = n {
            self.delta_r = match &dr { Some(d) => self.value(d)? * self.unit, None => 0.0 };
            self.core.next_tool = Some(n);
            self.core.change_tool(i, comment, None);
        } else if let Some(d) = &dr { self.delta_r = self.value(d)? * self.unit; }
        if let Some(s) = grab(re!(r"\bS\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))")) { let v = self.value(&s)?; self.core.set_spindle(i, v); }
        if let Some(f) = grab(re!(r"\bF\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))")) { self.tool_feed = self.value(&f)? * self.unit; }
        Ok(())
    }
    fn set_comp(&mut self, c: &str, i: usize) {
        let mut c = c;
        if c == "R+" || c == "R-" { self.core.warn("paraxcomp", i, tr("Correzione parassiale R+/R- non simulata")); c = "R0"; }
        let side: i8 = match c { "RL" => 1, "RR" => -1, _ => 0 };
        if side == self.comp_side { return; }
        self.comp_side = side;
        self.core.set_modal(|m| m.comp = match side { 0 => 40, 1 => 41, _ => 42 });
        if !self.core.opts.compensation { if side != 0 { self.core.warn("comp", i, tr("Correzione raggio RL/RR non simulata: percorso programmato")); } return; }
        let r = if side != 0 { self.radius() } else { 0.0 };
        if r.is_nan() { self.core.set_comp(0, 0.0, i); self.core.warn("compr", i, tr("Raggio utensile ignoto (né libreria né commento): RL/RR non applicata, percorso programmato")); return; }
        self.core.set_comp(side, r.abs(), i);
    }
    /// Funzioni M attive a inizio blocco.
    fn m_start(&mut self, w: &Words) {
        for &m in &w.ms {
            if [3.0, 4.0, 13.0, 14.0].contains(&m) { let d = if m == 3.0 || m == 13.0 { 3 } else { 4 }; self.core.set_modal(|md| md.spindle_dir = d); }
            if [8.0, 13.0, 14.0].contains(&m) { self.core.set_modal(|md| md.coolant = true); }
            if m == 89.0 { self.modal_call = true; }
            if m == 128.0 || m == 129.0 { self.core.set_tcp(m == 128.0); }
        }
    }
    /// Funzioni M attive a fine blocco.
    fn m_end(&mut self, w: &Words, i: usize, text: &str) {
        for &m in &w.ms {
            if m == 5.0 { self.core.stop_spindle(i); }
            else if m == 9.0 { self.core.set_modal(|md| md.coolant = false); }
            else if m == 99.0 { self.modal_call = false; self.call_at(i, 0.0); }
            else if m == 140.0 {
                // M140 MB: ritorno lungo l'asse utensile (MB MAX fino al finecorsa, coordinate macchina).
                let mb = re!(r"(?i)\bMB\s*(MAX|[+-]?[\d.]+)").captures(text);
                let n = plane_axes(self.core.modal.plane)[2];
                match mb {
                    Some(mb) if mb[1].to_uppercase() != "MAX" => { let mut t = self.core.ppos; t[n] = fin(t[n], 0.0) + js::parse_float(&mb[1]) * self.unit; self.core.line(i, RAPID, 0.0, t); }
                    _ => { let mut t = [f64::NAN; 3]; t[n] = 0.0; self.core.machine_line(i, RAPID, 53.0, t, "M140 MB MAX"); }
                }
            } else if m == 2.0 || m == 30.0 { self.core.flush_comp(); self.core.ended = true; }
        }
    }

    // ---------------------------------------------------------------- programma: etichette e parametri Q

    fn call_label(&mut self, name: &str, rep: Option<i64>, k: usize, i: usize) {
        let Some(&to) = self.labels.get(name) else { self.core.warn(&format!("lbl{name}"), i, &trf!("CALL LBL {}: etichetta non trovata", name)); return };
        if let (Some(rep), true) = (rep, to < k) {
            // Ripetizione di blocchi di programma: torna all'etichetta REP volte.
            let left = self.reps.get(&k).copied().unwrap_or(rep);
            if left > 0 { self.reps.insert(k, left - 1); self.pc = to + 1; } else { self.reps.remove(&k); }
            return;
        }
        if self.stack.len() >= 19 { self.core.warn("depth", i, tr("Troppi sottoprogrammi annidati: chiamata saltata")); return; }
        // Sottoprogramma: esegue fino a LBL 0 e torna (con REP: ripetuto).
        let left = self.core.repeats(i, rep.unwrap_or(0) as f64);
        self.stack.push((self.pc, to + 1, left));
        self.pc = to + 1;
    }
    fn fn_(&mut self, code: i64, rest: &str, i: usize) -> R<()> {
        if (9..=12).contains(&code) {
            // FN 9…12: IF a EQU|NE|GT|LT b GOTO LBL n.
            let Some(m) = re!(r#"(?i)^IF\s+(\S+)\s+(EQU|NE|GT|LT)\s+(\S+)\s+GOTO\s+LBL\s*(?:"([^"]*)"|'([^']*)'|(\S+))"#).captures(rest.trim()) else { return Err(trf!("FN {} non valida", code)) };
            let (a, b) = (self.value(&m[1])?, self.value(&m[3])?);
            let ok = match code { 9 => (a - b).abs() < 1e-9, 10 => (a - b).abs() >= 1e-9, 11 => a > b, _ => a < b };
            if !ok { return Ok(()); }
            let name = opt(&m, 4).or(opt(&m, 5)).or(opt(&m, 6)).unwrap_or("").to_uppercase();
            match self.labels.get(&name) {
                None => self.core.warn(&format!("lbl{name}"), i, &trf!("Salto a LBL {} non trovato", name)),
                Some(&to) => {
                    // Un salto all'indietro: vedi `Core::go_back`.
                    let back = to < self.pc;
                    self.pc = to + 1;
                    if back {
                        let reps: Vec<_> = self.reps.iter().collect();
                        self.core.go_back(self.pc, i, (reps, &self.stack));
                    }
                }
            }
            return Ok(());
        }
        if code == 14 { self.core.warn(&format!("fn14{i}"), i, &trf!("FN 14: errore programmato ({}), esecuzione fermata", rest.trim())); self.core.flush_comp(); self.core.ended = true; return Ok(()); }
        let t: Vec<&str> = rest.split_whitespace().collect();
        let target = t.first().map(|s| s.to_uppercase());
        let valid = target.as_ref().is_some_and(|tg| re!(r"(?i)^Q[LRS]?\d+$").is_match(tg)) && t.get(1) == Some(&"=");
        if !valid { if code >= 15 { return Ok(()); } return Err(trf!("FN {} non valida", code)); }
        let arg = |s: &mut Self, k: usize| s.value(t.get(k).copied().unwrap_or("0"));
        let v = match code {
            0 => arg(self, 2)?,
            1 => arg(self, 2)? + arg(self, 4)?,
            2 => arg(self, 2)? - arg(self, 4)?,
            3 => arg(self, 2)? * arg(self, 4)?,
            4 => { let b = arg(self, 4)?; if b == 0.0 { return Err(tr("Divisione per zero").into()); } arg(self, 2)? / b }
            5 => arg(self, 3)?.sqrt(),
            6 => (arg(self, 3)? * DEG).sin(),
            7 => (arg(self, 3)? * DEG).cos(),
            8 => arg(self, 2)?.hypot(arg(self, 4)?),
            13 => { let v = arg(self, 4)?.atan2(arg(self, 2)?) / DEG; if v < 0.0 { v + 360.0 } else { v } }
            18 => { self.core.warn("fn18", i, tr("FN 18 SYSREAD: dato di sistema non disponibile, valore 0")); 0.0 }
            _ => return Ok(()),
        };
        self.set(target.unwrap(), v);
        Ok(())
    }

    // ---------------------------------------------------------------- movimenti

    fn motion(&mut self, kind: &str, rest: &str, k: usize, i: usize) -> R<()> {
        let w = self.words(rest)?;
        if let Some(c) = &w.comp { self.set_comp(c, i); }
        if let Some(f) = w.get("F") { self.core.feed_mode = 94; self.core.feed = f * self.unit; }
        if let Some(f) = w.get("FU") { self.core.feed_mode = 95; self.core.feed = f * self.unit; }
        if w.get("FZ").is_some() { self.core.warn("fz", i, tr("Avanzamento per dente FZ non simulato")); }
        if w.fauto && self.tool_feed > 0.0 { self.core.feed = self.tool_feed; }
        if let Some(d) = w.dr { self.dir = d; }
        self.m_start(&w);
        let kind_move = if w.fmax { RAPID } else { FEED };
        let code = if w.fmax { 0.0 } else { 1.0 };
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let start = self.core.ppos;
        let machine = w.ms.contains(&91.0) || w.ms.contains(&92.0);

        // Assi rotativi A B C (come gli altri lettori: XYZ = punta utensile).
        let mut rot_next: Option<Vec3> = None;
        for (n, l) in ["A", "B", "C"].into_iter().enumerate() {
            let Some(v) = w.get(l) else { continue };
            let r = rot_next.get_or_insert(self.core.rot);
            r[n] = if w.inc.contains(l) { r[n] + v } else { v };
            self.core.use_rotary(l);
        }
        if rot_next.is_some() { self.core.warn("rotary", i, tr("Assi rotativi A/B/C: con TCP (G43.4, M128, TRAORI) o piano inclinato XYZ sono la punta utensile, senza TCP le quote degli assi (cinematica della macchina); grezzo con utensile inclinato (motore mesh)")); }
        let moved = AXES.iter().any(|l| w.get(l).is_some());
        if let Some(rn) = rot_next {
            let sweep = js::max(&[0, 1, 2].map(|n| (rn[n] - self.core.rot[n]).abs()));
            self.core.rot = rn;
            if !moved && kind == "L" && sweep > 0.0 {
                let rate = if w.fmax || !(self.core.feed > 0.0) { 10800.0 } else { self.core.feed };
                self.core.dwell(i, code, sweep / rate * 60.0, true);
            }
        }
        let cw = self.dir == '-';
        match kind {
            "CC" => {
                // Polo / centro del cerchio: quote del piano, incrementali rispetto all'ultima posizione; senza quote = posizione attuale.
                let (lu, lv) = (AXES[ui], AXES[vi]);
                let base = [fin(start[ui], 0.0), fin(start[vi], 0.0)];
                let f = |l: &str, b: f64| match w.get(l) { None => b, Some(p) => if w.inc.contains(l) { b + p * self.unit } else { p * self.unit } };
                self.cc = Some([f(lu, base[0]), f(lv, base[1])]);
            }
            "L" | "LN" => {
                if moved {
                    if machine {
                        let t = AXES.map(|l| w.get(l).map_or(f64::NAN, |v| v * self.unit));
                        self.core.machine_line(i, kind_move, 53.0, t, if w.ms.contains(&91.0) { "M91" } else { "M92" });
                    } else {
                        let target = self.resolve(&w, start);
                        if !self.round_corner(k, kind_move, start, target)? { self.core.line(i, kind_move, code, target); }
                        self.set_line_dir(start, target);
                    }
                }
            }
            "LP" => {
                if let Some(target) = self.polar(&w, start, i) { self.core.line(i, kind_move, code, target); self.set_line_dir(start, target); }
            }
            "C" => match self.cc {
                None => self.core.warn(&format!("cc{i}"), i, tr("Arco C senza centro CC: ignorato")),
                Some(cc) => { let target = self.resolve(&w, start); self.core.arc(i, cw, target, Some(cc), None, 0.0); self.set_arc_dir(cw, target, cc); }
            },
            "CR" => {
                let target = self.resolve(&w, start);
                match w.get("R") {
                    None => self.core.warn(&format!("cr{i}"), i, tr("Arco CR senza raggio: ignorato")),
                    Some(r) => { self.core.arc(i, cw, target, None, Some(r * self.unit), 0.0); self.last_dir = None; }
                }
            }
            "CT" => { let target = self.resolve(&w, start); self.tangent_arc(i, start, target); }
            "CP" => match self.cc {
                None => self.core.warn(&format!("cc{i}"), i, tr("Arco polare CP senza polo CC: ignorato")),
                Some(cc) => {
                    let (su, sv) = (fin(start[ui], 0.0), fin(start[vi], 0.0));
                    let r = (su - cc[0]).hypot(sv - cc[1]);
                    let a0 = (sv - cc[1]).atan2(su - cc[0]) / DEG;
                    match w.get("PA") {
                        None => self.core.warn(&format!("cp{i}"), i, tr("Arco polare CP senza angolo PA/IPA: ignorato")),
                        Some(pa) => {
                            let inc = w.inc.contains("PA");
                            let end = if inc { a0 + pa } else { pa };
                            // IPA oltre 360°: giri completi (elica con IZ).
                            let turns = if inc { ((pa.abs() / 360.0 - 1e-9).ceil() - 1.0).max(0.0) } else { 0.0 };
                            let mut target = self.resolve(&w, start);
                            target[ui] = cc[0] + r * (end * DEG).cos();
                            target[vi] = cc[1] + r * (end * DEG).sin();
                            self.core.arc(i, cw, target, Some(cc), None, turns);
                            self.set_arc_dir(cw, target, cc);
                        }
                    }
                }
            },
            "RND" | "CHF" => { if !self.consumed.contains(&k) { self.core.warn(&format!("rnd{i}"), i, &trf!("{}: raccordo/smusso simulato solo tra due rette L: spigolo vivo", kind)); } }
            _ => {}
        }
        self.m_end(&w, i, rest);
        if self.modal_call && (kind == "L" || kind == "LP") && moved && !w.ms.contains(&99.0) { self.call_at(i, 0.0); }
        Ok(())
    }

    fn polar(&mut self, w: &Words, start: [f64; 3], i: usize) -> Option<[f64; 3]> {
        let Some(cc) = self.cc else { self.core.warn(&format!("lp{i}"), i, tr("Retta polare senza polo CC: ignorata")); return None };
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let (su, sv) = (fin(start[ui], cc[0]), fin(start[vi], cc[1]));
        let r0 = (su - cc[0]).hypot(sv - cc[1]);
        let a0 = (sv - cc[1]).atan2(su - cc[0]) / DEG;
        let pr = match w.get("PR") { None => r0, Some(v) => if w.inc.contains("PR") { r0 + v * self.unit } else { v * self.unit } };
        let pa = match w.get("PA") { None => a0, Some(v) => if w.inc.contains("PA") { a0 + v } else { v } };
        let mut t = self.resolve(w, start);
        t[ui] = cc[0] + pr * (pa * DEG).cos();
        t[vi] = cc[1] + pr * (pa * DEG).sin();
        Some(t)
    }
    fn set_line_dir(&mut self, a: [f64; 3], b: [f64; 3]) {
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let d = [b[ui] - a[ui], b[vi] - a[vi]];
        let l = d[0].hypot(d[1]);
        if l > 1e-9 { self.last_dir = Some([d[0] / l, d[1] / l]); }
    }
    fn set_arc_dir(&mut self, cw: bool, end: [f64; 3], c: [f64; 2]) {
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let (ru, rv) = (end[ui] - c[0], end[vi] - c[1]);
        let l = ru.hypot(rv);
        let l = if l == 0.0 || l.is_nan() { 1.0 } else { l };
        self.last_dir = Some(if cw { [rv / l, -ru / l] } else { [-rv / l, ru / l] });
    }
    fn tangent_arc(&mut self, i: usize, start: [f64; 3], target: [f64; 3]) {
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let Some(ld) = self.last_dir else { self.core.line(i, FEED, 1.0, target); self.set_line_dir(start, target); return };
        let (s, e) = ([start[ui], start[vi]], [target[ui], target[vi]]);
        let d = [e[0] - s[0], e[1] - s[1]];
        let n = [-ld[1], ld[0]];
        let den = 2.0 * (d[0] * n[0] + d[1] * n[1]);
        if den.abs() < 1e-12 { self.core.line(i, FEED, 1.0, target); return; }
        let r = (d[0] * d[0] + d[1] * d[1]) / den;
        let c = [s[0] + n[0] * r, s[1] + n[1] * r];
        self.core.arc(i, r < 0.0, target, Some(c), None, 0.0);
        self.set_arc_dir(r < 0.0, target, c);
    }

    /// RND / CHF tra due rette: la retta corrente si ferma al punto di tangenza, poi raccordo o smusso.
    fn round_corner(&mut self, k: usize, kind: u8, start: [f64; 3], corner: [f64; 3]) -> R<bool> {
        let next = |st: &[Stmt], from: usize| { let mut j = from; while j < st.len() && st[j].text.is_empty() { j += 1; } j };
        let r = next(&self.st, k + 1);
        let rtext = self.st.get(r).map_or(String::new(), |s| s.text.clone());
        let Some(m) = re!(r"(?i)^(RND|CHF)\s+(.*)$").captures(&rtext) else { return Ok(false) };
        let l2 = next(&self.st, r + 1);
        let l2text = self.st.get(l2).map_or(String::new(), |s| s.text.clone());
        let Some(m2) = re!(r"(?i)^L\s+(.*)$").captures(&l2text) else { return Ok(false) };
        if re!(r"(?i)\bM9[12]\b").is_match(&m2[1]) { return Ok(false); }
        let [ui, vi, ni] = plane_axes(self.core.modal.plane);
        if ![start[ui], start[vi], corner[ui], corner[vi]].iter().all(|v| v.is_finite()) { return Ok(false); }
        let chamfer = m[1].to_uppercase() == "CHF";
        // RND R5 F…; CHF 2 (lato dello smusso).
        let src = if chamfer { re!(r"^\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))").replace(&m[2], "R$1").into_owned() } else { m[2].to_string() };
        let wr = self.words(&src)?;
        let size = wr.get("R").unwrap_or(f64::NAN) * self.unit;
        if !(size > 0.0) { return Ok(false); }
        let wl = self.words(&m2[1])?;
        let end = self.resolve(&wl, corner);
        let d1 = [corner[ui] - start[ui], corner[vi] - start[vi]];
        let d2 = [end[ui] - corner[ui], end[vi] - corner[vi]];
        let (n1, n2) = (d1[0].hypot(d1[1]), d2[0].hypot(d2[1]));
        if n1 < 1e-9 || n2 < 1e-9 { return Ok(false); }
        let (u1, u2) = ([d1[0] / n1, d1[1] / n1], [d2[0] / n2, d2[1] / n2]);
        let cross = u1[0] * u2[1] - u1[1] * u2[0];
        let dot = u1[0] * u2[0] + u1[1] * u2[1];
        if cross.abs() < 1e-9 { return Ok(false); }
        let t = if chamfer { size } else { size * (dot.clamp(-1.0, 1.0).acos() / 2.0).tan() };
        let rline = self.st[r].line;
        if t > n1 + 1e-9 || t > n2 + 1e-9 { self.core.warn(&format!("rndbig{rline}"), rline, &trf!("{}: raccordo più lungo delle rette, spigolo vivo", &m[1])); return Ok(false); }
        let (mut p1, mut p2) = (corner, corner);
        p1[ui] = corner[ui] - u1[0] * t; p1[vi] = corner[vi] - u1[1] * t;
        p2[ui] = corner[ui] + u2[0] * t; p2[vi] = corner[vi] + u2[1] * t;
        p2[ni] = if end[ni].is_finite() && corner[ni].is_finite() { corner[ni] + (end[ni] - corner[ni]) * (t / n2) } else { corner[ni] };
        let line = self.st[k].line;
        self.core.line(line, kind, if kind == RAPID { 0.0 } else { 1.0 }, p1);
        if let Some(f) = wr.get("F") { self.core.feed = f * self.unit; }
        if chamfer { self.core.line(rline, FEED, 1.0, p2); }
        else {
            let left = cross > 0.0;
            let c = [p1[ui] + (if left { -u1[1] } else { u1[1] }) * size, p1[vi] + (if left { u1[0] } else { -u1[0] }) * size];
            self.core.arc(rline, !left, p2, Some(c), None, 0.0);
        }
        self.consumed.insert(r);
        Ok(true)
    }

    /// APPR / DEP: avvicinamento e allontanamento semplificati (rettilinei) con correzione raggio.
    fn approach(&mut self, what: &str, kind: &str, rest: &str, i: usize) -> R<()> {
        let w = self.words(rest)?;
        self.core.warn("appr", i, tr("APPR/DEP: avvicinamento e distacco simulati in linea retta"));
        if let Some(f) = w.get("F") { self.core.feed = f * self.unit; }
        self.m_start(&w);
        let start = self.core.ppos;
        if what == "APPR" {
            if let Some(c) = &w.comp { self.set_comp(c, i); }
            let target = if kind.starts_with('P') { self.polar(&w, start, i) } else { Some(self.resolve(&w, start)) };
            if let Some(t) = target { self.core.line(i, FEED, 1.0, t); self.set_line_dir(start, t); }
        } else {
            let [ui, vi, _] = plane_axes(self.core.modal.plane);
            let mut target = self.resolve(&w, start);
            let len = w.get("LEN").or(w.get("R")).unwrap_or(0.0) * self.unit;
            if let (false, Some(ld), true) = (AXES.iter().any(|l| w.get(l).is_some()), self.last_dir, len > 0.0) {
                target = start;
                let d = if kind == "LN" { [-ld[1], ld[0]] } else { ld };
                target[ui] = start[ui] + d[0] * len;
                target[vi] = start[vi] + d[1] * len;
            }
            self.set_comp("R0", i);
            self.core.line(i, FEED, 1.0, target);
        }
        self.m_end(&w, i, rest);
        Ok(())
    }

    // ---------------------------------------------------------------- cicli

    fn cycle_def(&mut self, n: i64, rest: &str, i: usize) -> R<()> {
        // I parametri Q del ciclo sono parametri Q globali (letti alla chiamata).
        for m in re!(r"(?i)\b(Q\d+)\s*=\s*([+-]?(?:\([^)]*\)|Q[LR]?\d+|\d+\.?\d*|\.\d+))").captures_iter(rest) {
            let v = self.value(&m[2])?;
            self.set(m[1].to_uppercase(), v);
        }
        if n == 220 || n == 221 { return self.pattern_cycle(n, i); }
        if n == 32 || n == 247 || n == 332 { if n == 247 { self.core.warn("c247", i, tr("Ciclo 247: impostazione preset non simulata")); } return Ok(()); }
        if (400..500).contains(&n) { self.core.warn("probe", i, tr("Cicli di tastatura non simulati")); return Ok(()); }
        self.cyc = Some(n);
        Ok(())
    }
    /// Cicli a sottoblocchi: 1, 2, 17 (foratura e maschiatura), 7, 8, 10, 11, 26 (trasformazioni), 9 (sosta), 19 (piano).
    fn cycle_sub(&mut self, n: i64, sub: usize, rest: &str, i: usize) -> R<()> {
        let up = rest.to_uppercase();
        let last = |s: &mut Self| -> R<f64> { match re!(r"(?i)([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))\s*$").captures(rest.trim()) { Some(m) => s.value(&m[1]), None => Ok(0.0) } };
        match n {
            1 | 2 | 17 => {
                if sub == 0 { self.legacy.insert(n, HashMap::new()); self.cyc = Some(n); }
                else { let v = last(self)?; if let Some(l) = self.legacy.get_mut(&n) { l.insert(sub, v); } }
            }
            9 => { if sub == 1 { let v = last(self)?; self.core.dwell(i, 4.0, v, false); } }
            7 => {
                if sub == 0 { return Ok(()); }
                if up.contains('#') { self.core.warn("c7tab", i, tr("Ciclo 7 con tabella punti zero non simulato")); return Ok(()); }
                let w = self.words(rest)?;
                for (k, l) in AXES.iter().enumerate() { if let Some(v) = w.get(l) { self.shift[k] = if w.inc.contains(*l) { self.shift[k] + v * self.unit } else { v * self.unit }; } }
                self.apply_frame();
            }
            8 => {
                if sub == 0 { return Ok(()); }
                self.mirror = AXES.map(|l| if Regex::new(&format!(r"(?:^|\s){l}(?:\s|$)")).unwrap().is_match(&up) { -1.0 } else { 1.0 });
                self.apply_frame();
            }
            10 => {
                if sub == 0 { return Ok(()); }
                if let Some(m) = re!(r"(I?)ROT\s*(\S+)").captures(&up) {
                    let v = self.value(&m[2])?;
                    self.rot_z = if m[1].is_empty() { v } else { self.rot_z + v };
                    self.apply_frame();
                }
            }
            11 => {
                if sub == 0 { return Ok(()); }
                if let Some(m) = re!(r"SCL\s*(\S+)").captures(&up) { let f = self.value(&m[1])?; self.scl = [f; 3]; self.apply_frame(); }
            }
            26 => {
                if sub == 0 { return Ok(()); }
                let w = self.words(&re!(r"(?i)CC[XYZ]\s*\S+").replace_all(rest, ""))?;
                self.scl = AXES.map(|l| w.get(l).unwrap_or(1.0));
                if re!(r"(?i)CC[XYZ]").is_match(&up) { self.core.warn("c26", i, tr("Ciclo 26: centro di scala ignorato (scala attorno al punto zero)")); }
                self.apply_frame();
            }
            19 => {
                if sub != 1 { return Ok(()); }
                let w = self.words(rest)?;
                let (a, b, c) = (w.get("A").unwrap_or(0.0), w.get("B").unwrap_or(0.0), w.get("C").unwrap_or(0.0));
                let z = [0.0; 3];
                self.tilt = if a.abs() + b.abs() + c.abs() < 1e-12 { None } else { Some(compose(&rotation(2, c, z), &compose(&rotation(1, b, z), &rotation(0, a, z)))) };
                self.apply_frame();
            }
            32 => {} // tolleranza: non cambia il percorso programmato
            _ => { if sub == 0 { self.core.warn(&format!("cyc{n}"), i, &trf!("Ciclo {} non simulato", n)); } }
        }
        Ok(())
    }
    fn cycle_call(&mut self, rest: &str, i: usize) -> R<()> {
        let up = rest.to_uppercase();
        if re!(r"^PAT\b").is_match(&up) {
            let Some(pattern) = self.pattern.clone() else { self.core.warn(&format!("pat{i}"), i, tr("CYCL CALL PAT senza PATTERN DEF")); return Ok(()) };
            let w = self.words(&re!(r"(?i)^PAT\b").replace(rest, ""))?;
            if let Some(f) = w.get("F") { self.core.feed = f * self.unit; }
            self.m_start(&w);
            for [x, y, z] in pattern { self.core.line(i, RAPID, 0.0, [x, y, f64::NAN]); self.call_at(i, z); }
            self.m_end(&w, i, rest);
            return Ok(());
        }
        if re!(r"^POS\b").is_match(&up) {
            // CYCL CALL POS: posizionamento nel piano, la quota sull'asse utensile è la superficie (sommata a Q203).
            let w = self.words(&re!(r"(?i)^POS\b").replace(rest, ""))?;
            self.m_start(&w);
            let start = self.core.ppos;
            let mut t = self.resolve(&w, start);
            let n = plane_axes(self.core.modal.plane)[2];
            let given = w.get(AXES[n]).is_some();
            let surf = t[n];
            t[n] = start[n];
            self.core.line(i, if w.fmax || w.get("F").is_none() { RAPID } else { FEED }, 0.0, t);
            self.call_at(i, if given { surf } else { 0.0 });
            self.m_end(&w, i, rest);
            return Ok(());
        }
        let w = self.words(rest)?;
        self.m_start(&w);
        self.call_at(i, 0.0);
        self.m_end(&w, i, rest);
        Ok(())
    }

    /// Esegue il ciclo attivo nella posizione corrente (piano di lavoro), superficie = base + Q203.
    fn call_at(&mut self, i: usize, base: f64) {
        let Some(cyc) = self.cyc else { self.core.warn(&format!("nocyc{i}"), i, tr("Chiamata ciclo senza CYCL DEF")); return };
        if self.core.modal.plane != 17 { self.core.warn("cycplane", i, tr("Cicli simulati solo con asse utensile Z")); }
        let (x, y, u) = (self.core.ppos[0], self.core.ppos[1], self.unit);
        let (keep_feed, keep_mode) = (self.core.feed, self.core.feed_mode);
        let q206 = self.q(206);
        if q206 > 0.0 { self.core.feed = q206 * u; }
        // Maschiatura rigida: l'avanzamento è il passo Q239 per i giri, non il Q206 rimasto dal ciclo prima.
        let tap = self.q(239).abs() * u * self.core.modal.spindle;
        if matches!(cyc, 207 | 209) && tap > 0.0 { (self.core.feed, self.core.feed_mode) = (tap, 94); }
        let q = |n: i64| self.q(n);
        let surf = base + q(203) * u;
        let clr = q(200).abs() * u;
        let back = surf + clr.max(q(204) * u);
        let depth = q(201).abs() * u;
        let bottom = surf - depth;
        let pk = q(202).abs() * u;
        let pecked = pk > 0.0 && pk < depth - 1e-9;
        let (q211, q213) = (q(211), q(213));
        let hole = |core: &mut Core, code: f64, z: Option<f64>, qq: f64, p: f64| core.hole(i, code, Hole { x, y, r: surf + clr, z: z.unwrap_or(bottom), back, q: qq, p });
        match cyc {
            200 => hole(self.core, if pecked { 83.0 } else if q211 > 0.0 { 82.0 } else { 81.0 }, None, pk, q211),
            201 => hole(self.core, 85.0, None, 0.0, q211),
            202 => hole(self.core, 88.0, None, 0.0, q211),
            203 => hole(self.core, if pecked { if q213 > 0.0 { 73.0 } else { 83.0 } } else if q211 > 0.0 { 82.0 } else { 81.0 }, None, pk, q211),
            205 => hole(self.core, if pecked { 83.0 } else { 81.0 }, None, pk, q211),
            206 | 207 | 209 => hole(self.core, 84.0, None, 0.0, 0.0),
            240 => {
                let ang = usize::try_from(self.core.tool_index).ok().and_then(|k| self.core.tools.get(k)).map(|t| t.hint.angle).filter(|a| *a != 0.0 && !a.is_nan()).unwrap_or(90.0);
                let d = if self.q(343) == 1.0 { self.q(344) * u / 2.0 / (ang / 2.0 * DEG).tan() } else { depth };
                hole(self.core, if q211 > 0.0 { 82.0 } else { 81.0 }, Some(surf - d), 0.0, q211);
            }
            208 => self.bore_mill(i, x, y, surf, clr, bottom, back),
            251 | 252 => self.pocket(i, cyc, x, y, surf, clr, back),
            1 | 2 | 17 => {
                // Cicli storici: partenza dalla posizione attuale = distanza di sicurezza sopra la superficie.
                let v = self.legacy.get(&cyc).cloned().unwrap_or_default();
                let g = |k: usize| v.get(&k).copied();
                let set = g(1).unwrap_or(0.0).abs() * u;
                let dp = g(2).unwrap_or(0.0).abs() * u;
                let z0 = fin(self.core.ppos[2], set);
                let s0 = z0 - set;
                let peck = if cyc == 1 { g(3).unwrap_or(0.0).abs() * u } else { 0.0 };
                let f = if cyc == 1 { g(5) } else if cyc == 2 { g(4) } else { None };
                if let Some(f) = f.filter(|f| *f != 0.0 && !f.is_nan()) { self.core.feed = f * u; }
                let code = if cyc == 1 { if peck > 0.0 && peck < dp { 83.0 } else { 81.0 } } else { 84.0 };
                self.core.hole(i, code, Hole { x, y, r: z0, z: s0 - dp, back: z0, q: peck, p: if cyc == 1 { g(4).unwrap_or(0.0) } else { 0.0 } });
            }
            _ => self.core.warn(&format!("cyc{cyc}"), i, &trf!("Ciclo {} non simulato", cyc)),
        }
        (self.core.feed, self.core.feed_mode) = (keep_feed, keep_mode);
    }

    fn tool_r(&mut self, i: usize) -> f64 {
        let r = self.radius();
        if !(r > 0.0) { self.core.warn(&format!("toolr{i}"), i, tr("Raggio utensile ignoto: ciclo di fresatura non simulato")); }
        r
    }
    /// Ciclo 208: fresatura di foro ad elica (passo Q334) fino al fondo, giro finale, ritorno al centro.
    #[allow(clippy::too_many_arguments)]
    fn bore_mill(&mut self, i: usize, x: f64, y: f64, surf: f64, clr: f64, bottom: f64, back: f64) {
        let tr = self.tool_r(i);
        if !(tr > 0.0) { return; }
        let r = self.q(335) * self.unit / 2.0 - tr;
        if r <= 1e-3 { self.core.hole(i, 81.0, Hole { x, y, r: surf + clr, z: bottom, back, q: 0.0, p: 0.0 }); return; }
        let cw = self.q(351) == -1.0;
        let pitch = { let p = self.q(334).abs() * self.unit; if p == 0.0 || p.is_nan() { r } else { p } };
        let top = surf + clr;
        self.core.line(i, RAPID, 0.0, [x, y, top]);
        self.core.line(i, FEED, 1.0, [x + r, y, top]);
        let turns = ((top - bottom) / pitch - 1e-9).ceil().max(1.0);
        self.core.arc(i, cw, [x + r, y, bottom], Some([x, y]), None, turns - 1.0);
        self.core.arc(i, cw, [x + r, y, bottom], Some([x, y]), None, 0.0);
        self.core.line(i, FEED, 1.0, [x, y, bottom]);
        self.core.line(i, RAPID, 0.0, [x, y, back]);
    }
    /// Cicli 251 (tasca rettangolare) e 252 (tasca circolare): passate concentriche per livello, concordi (Q351).
    #[allow(clippy::too_many_arguments)]
    fn pocket(&mut self, i: usize, n: i64, x: f64, y: f64, surf: f64, clr: f64, back: f64) {
        let tr = self.tool_r(i);
        if !(tr > 0.0) { return; }
        let u = self.unit;
        let q = |n: i64| self.q(n);
        let or = |v: f64, d: f64| if v == 0.0 || v.is_nan() { d } else { v };
        let allow = q(368) * u;
        let depth = q(201).abs() * u - q(369) * u;
        // Passata minuscola: al più 1000 livelli, come in `Core::hole`.
        let pk = or(q(202).abs() * u, depth).max(depth / 1000.0);
        let step = 0.05f64.max(or(q(370), 1.0) * tr);
        let cw = q(351) == -1.0;
        let plunge = if q(206) > 0.0 { q(206) * u } else { self.core.feed };
        let mill = if q(207) > 0.0 { q(207) * u } else { self.core.feed };
        let (mut cx, mut cy) = (x, y);
        let (a, b);
        if n == 251 {
            let (l1, l2, pos) = (q(218) * u, q(219) * u, js::round(q(367)));
            match pos as i64 { 1 => { cx += l1 / 2.0; cy += l2 / 2.0; } 2 => { cx -= l1 / 2.0; cy += l2 / 2.0; } 3 => { cx -= l1 / 2.0; cy -= l2 / 2.0; } 4 => { cx += l1 / 2.0; cy -= l2 / 2.0; } _ => {} }
            a = l1 / 2.0 - tr - allow;
            b = l2 / 2.0 - tr - allow;
        } else {
            a = q(223) * u / 2.0 - tr - allow;
            b = a;
        }
        if a <= 0.0 || b <= 0.0 { self.core.warn(&format!("pocketsmall{i}"), i, &trf!("Ciclo {}: utensile più grande della tasca", n)); return; }
        let rot = q(224) * DEG;
        let (cs, sn) = (rot.cos(), rot.sin());
        let pp = |px: f64, py: f64, z: f64| [cx + px * cs - py * sn, cy + px * sn + py * cs, z];
        let rings = (a.max(b) / step - 1e-9).ceil().clamp(1.0, 10_000.0) as i64;
        self.core.line(i, RAPID, 0.0, [cx, cy, surf + clr]);
        let mut z = surf;
        for _ in 0..=1000 {
            if z <= surf - depth + 1e-9 { break; }
            z = (surf - depth).max(z - pk);
            self.core.feed = plunge;
            self.core.line(i, FEED, 1.0, [cx, cy, z]);
            self.core.feed = mill;
            for k in 1..=rings {
                if self.core.ended { return; }
                let (ra, rb) = (a * k as f64 / rings as f64, b * k as f64 / rings as f64);
                if n == 252 {
                    self.core.line(i, FEED, 1.0, [cx + ra, cy, z]);
                    self.core.arc(i, cw, [cx + ra, cy, z], Some([cx, cy]), None, 0.0);
                } else {
                    let pts = if cw { [[ra, 0.0], [ra, -rb], [-ra, -rb], [-ra, rb], [ra, rb], [ra, 0.0]] } else { [[ra, 0.0], [ra, rb], [-ra, rb], [-ra, -rb], [ra, -rb], [ra, 0.0]] };
                    for [px, py] in pts { self.core.line(i, FEED, 1.0, pp(px, py, z)); }
                }
            }
            self.core.line(i, FEED, 1.0, [cx, cy, z]);
        }
        self.core.line(i, RAPID, 0.0, [cx, cy, back]);
    }

    /// Cicli 220 (punti su cerchio) e 221 (punti su griglia): chiamano il ciclo di lavorazione attivo su ogni punto.
    fn pattern_cycle(&mut self, n: i64, i: usize) -> R<()> {
        let u = self.unit;
        let count = if n == 220 { (js::round(self.q(241)).max(1.0), 1.0) } else { (js::round(self.q(242)).max(1.0), js::round(self.q(243)).max(1.0)) };
        let (nx, ny) = self.core.grid(i, count.0, count.1);
        let q = |n: i64| self.q(n);
        let mut pts = Vec::new();
        if n == 220 {
            let (cx, cy, r, a0, a1) = (q(216) * u, q(217) * u, q(244) * u / 2.0, q(245), q(246));
            let cnt = nx;
            let span = a1 - a0;
            let step = if q(247) != 0.0 { q(247) } else if span.abs() < 1e-9 || (span.abs() - 360.0).abs() < 1e-9 { 360.0 / cnt as f64 } else { span / (cnt - 1).max(1) as f64 };
            for k in 0..cnt { let a = (a0 + k as f64 * step) * DEG; pts.push([cx + r * a.cos(), cy + r * a.sin()]); }
        } else {
            let (x0, y0, dx, dy) = (q(225) * u, q(226) * u, q(237) * u, q(238) * u);
            let rot = q(224) * DEG;
            let (cs, sn) = (rot.cos(), rot.sin());
            for r in 0..ny {
                for c0 in 0..nx {
                    let c = if r % 2 == 1 { nx - 1 - c0 } else { c0 };
                    let (px, py) = (c as f64 * dx, r as f64 * dy);
                    pts.push([x0 + px * cs - py * sn, y0 + px * sn + py * cs]);
                }
            }
        }
        for [x, y] in pts { if self.core.ended { break; } self.core.line(i, RAPID, 0.0, [x, y, f64::NAN]); self.call_at(i, 0.0); }
        Ok(())
    }
    /// PATTERN DEF: POS, ROW, PAT, FRAME, CIRC, PITCHCIRC → punti [x, y, superficie].
    fn pattern_def(&mut self, rest: &str, i: usize) -> R<Vec<[f64; 3]>> {
        let mut out: Vec<[f64; 3]> = Vec::new();
        let u = self.unit;
        for g in re!(r"(?i)\b(POS|ROW|PAT|FRAME|CIRC|PITCHCIRC)\d*\s*\(([^)]*)\)").captures_iter(rest) {
            let kind = g[1].to_uppercase();
            let mut vals: Vec<(String, f64)> = Vec::new();
            for m in re!(r"(?i)\b(IX|IY|IZ|X|Y|Z|D|NUM|ROTX|ROTY|ROT|START|STEP)\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))").captures_iter(&g[2]) {
                vals.push((m[1].to_uppercase(), self.value(&m[2])?));
            }
            let get = |k: &str, nth: usize, d: f64| vals.iter().filter(|v| v.0 == k).nth(nth).map_or(d, |v| v.1);
            let has = |k: &str| vals.iter().any(|v| v.0 == k);
            let prev = out.last().copied().unwrap_or([0.0; 3]);
            let x = if has("IX") { prev[0] + get("IX", 0, 0.0) * u } else { get("X", 0, 0.0) * u };
            let y = if has("IY") { prev[1] + get("IY", 0, 0.0) * u } else { get("Y", 0, 0.0) * u };
            let z = get("Z", 0, 0.0) * u;
            let rot = get("ROT", 0, 0.0) * DEG;
            let (cs, sn) = (rot.cos(), rot.sin());
            match kind.as_str() {
                "POS" => out.push([x, y, z]),
                "ROW" => { let d = get("D", 0, 0.0) * u; for k in 0..self.core.repeats(i, get("NUM", 0, 1.0)) { let k = k as f64; out.push([x + k * d * cs, y + k * d * sn, z]); } }
                "PAT" | "FRAME" => {
                    let (dx, dy) = (get("D", 0, 0.0) * u, get("D", 1, 0.0) * u);
                    let (nx, ny) = self.core.grid(i, get("NUM", 0, 1.0), get("NUM", 1, 1.0));
                    for r in 0..ny {
                        for c in 0..nx {
                            if kind == "FRAME" && r > 0 && r < ny - 1 && c > 0 && c < nx - 1 { continue; }
                            let (px, py) = (c as f64 * dx, r as f64 * dy);
                            out.push([x + px * cs - py * sn, y + px * sn + py * cs, z]);
                        }
                    }
                }
                _ => {
                    let (r, a0, cnt) = (get("D", 0, 0.0) * u / 2.0, get("START", 0, 0.0), self.core.repeats(i, get("NUM", 0, 1.0)));
                    let step = if kind == "CIRC" { 360.0 / cnt.max(1) as f64 } else { get("STEP", 0, 0.0) };
                    for k in 0..cnt { let a = (a0 + k as f64 * step) * DEG; out.push([x + r * a.cos(), y + r * a.sin(), z]); }
                }
            }
            // Il limite vale per il blocco intero, non per ogni schema.
            let max = self.core.repeats(i, out.len() as f64) as usize;
            if out.len() > max { out.truncate(max); break; }
        }
        Ok(out)
    }

    // ---------------------------------------------------------------- piano inclinato

    fn plane(&mut self, kind: &str, rest: &str, i: usize) -> R<()> {
        let n = |s: &mut Self, k: &str, d: f64| -> R<f64> {
            match Regex::new(&format!(r"\b{k}\s*({NUMQ})")).unwrap().captures(rest) { Some(m) => s.value(&m[1]), None => Ok(d) }
        };
        let turn = re!(r"\b(TURN|MOVE)\b").is_match(rest);
        let negative = re!(r"\b(SYM|SEQ)\s*-").is_match(rest);
        let z = [0.0; 3];
        let mut axial: Option<Vec3> = None;
        match kind {
            "RESET" => { self.tilt = None; self.apply_frame(); if turn { self.core.reset_rotary(i); } return Ok(()); }
            // Angoli spaziali: rotazione prima attorno a X (SPA), poi Y (SPB), poi Z (SPC), assi fissi.
            "SPATIAL" => { let (c, b, a) = (n(self, "SPC", 0.0)?, n(self, "SPB", 0.0)?, n(self, "SPA", 0.0)?); self.tilt = Some(compose(&rotation(2, c, z), &compose(&rotation(1, b, z), &rotation(0, a, z)))); }
            "RELATIV" | "RELATIVE" => {
                let Some(m) = re!(r"\b(SP[ABC])\s*([+-]?\S+)").captures(rest) else { return Ok(()) };
                let k = match &m[1] { "SPA" => 0, "SPB" => 1, _ => 2 };
                let v = self.value(&m[2])?;
                self.tilt = Some(compose(&self.tilt.unwrap_or(IDENTITY), &rotation(k, v, z)));
            }
            "EULER" => { let (pr, nu, rot) = (n(self, "EULPR", 0.0)?, n(self, "EULNU", 0.0)?, n(self, "EULROT", 0.0)?); self.tilt = Some(compose(&rotation(2, pr, z), &compose(&rotation(0, nu, z), &rotation(2, rot, z)))); }
            "VECTOR" => {
                let zz = norm3([n(self, "NX", 0.0)?, n(self, "NY", 0.0)?, n(self, "NZ", 1.0)?]);
                let b = [n(self, "BX", 1.0)?, n(self, "BY", 0.0)?, n(self, "BZ", 0.0)?];
                let d = b[0] * zz[0] + b[1] * zz[1] + b[2] * zz[2];
                let x = norm3([b[0] - d * zz[0], b[1] - d * zz[1], b[2] - d * zz[2]]);
                let y = cross3(zz, x);
                self.tilt = Some(Affine { m: [x[0], y[0], zz[0], x[1], y[1], zz[1], x[2], y[2], zz[2]], t: [0.0; 3] });
            }
            "POINTS" => {
                let mut p = [[0.0; 3]; 3];
                for k in 0..3 { p[k] = [n(self, &format!("P{}X", k + 1), 0.0)?, n(self, &format!("P{}Y", k + 1), 0.0)?, n(self, &format!("P{}Z", k + 1), 0.0)?]; }
                let x = norm3(sub3(p[1], p[0]));
                let zz = norm3(cross3(x, sub3(p[2], p[0])));
                let y = cross3(zz, x);
                self.tilt = Some(Affine { m: [x[0], y[0], zz[0], x[1], y[1], zz[1], x[2], y[2], zz[2]], t: [0.0; 3] });
            }
            "AXIAL" => {
                let ax = [n(self, "A", 0.0)?, n(self, "B", 0.0)?, n(self, "C", 0.0)?];
                self.tilt = Some(compose(&rotation(2, ax[2], z), &compose(&rotation(1, ax[1], z), &rotation(0, ax[0], z))));
                axial = Some(ax);
            }
            _ => { self.core.warn(&format!("plane{kind}"), i, &trf!("PLANE {} non simulato", kind)); return Ok(()); }
        }
        self.apply_frame();
        if !turn { return Ok(()); }
        if let Some(ax) = axial {
            let sweep = js::max(&[0, 1, 2].map(|k| (ax[k] - self.core.rot[k]).abs()));
            for (k, l) in ["A", "B", "C"].into_iter().enumerate() { if ax[k] != 0.0 { self.core.use_rotary(l); } }
            self.core.rot = ax;
            if sweep > 0.0 { self.core.dwell(i, 0.0, sweep / 10800.0 * 60.0, true); }
            return Ok(());
        }
        let t = self.tilt.unwrap();
        if !self.core.align_tool(i, [t.m[2], t.m[5], t.m[8]], self.rotary, negative) {
            self.core.warn("planeturn", i, tr("PLANE … TURN: macchina senza gli assi rotativi che servono, utensile non orientato"));
        }
        Ok(())
    }
}

// ---------------------------------------------------------------- Heidenhain DIN/ISO → Klartext

/// Traduce un programma Heidenhain DIN/ISO in Klartext, riga per riga (più istruzioni separate da \n).
pub fn iso_to_klartext(lines: &[String]) -> Vec<String> {
    let (mut motion, mut abs) = (1i64, true);
    let sign = |v: &str| if v.starts_with(['+', '-']) { v.to_string() } else { format!("+{v}") };
    lines.iter().map(|raw| {
        let (raw_code, comment) = strip_comment(raw);
        let mut t = re!(r"\*\s*$").replace(&raw_code, "").trim().to_string();
        let tail = if comment.is_empty() { String::new() } else { format!(" ;{comment}") };
        let skip = if t.starts_with('/') { "/" } else { "" };
        if !skip.is_empty() { t = t[1..].trim().to_string(); }
        if let Some(m) = re!(r"(?i)^%(\S+)\s+G7([01])").captures(&t) { return format!("BEGIN PGM {} {}{tail}", &m[1], if &m[2] == "1" { "MM" } else { "INCH" }); }
        if let Some(m) = re!(r"(?i)^N\d+\s+%(\S+)\s+G7([01])").captures(&t) { return format!("END PGM {} {}", &m[1], if &m[2] == "1" { "MM" } else { "INCH" }); }
        t = re!(r"(?i)^N\d+\s*").replace(&t, "").into_owned();
        if t.is_empty() { return if comment.is_empty() { String::new() } else { format!(";{comment}") }; }
        if re!(r"(?i)^(Q[LRS]?\d+\s*=|PLANE\b|FUNCTION\b|PATTERN\s+DEF|TCH\s+PROBE)").is_match(&t) { return format!("{skip}{t}{tail}"); }
        if let Some(m) = re!(r"(?i)^D(\d+)\s+(.*)$").captures(&t) {
            // D00…D14: Q1 P01 a P02 b (P03 etichetta per i salti).
            let n = js::num(&m[1]) as i64;
            let p = |k: i64| Regex::new(&format!(r"(?i)P0?{k}\s*(\S+)")).unwrap().captures(&m[2]).map_or("+0".to_string(), |c| c[1].to_string());
            let q = re!(r"(?i)(Q[LR]?\d+)").captures(&m[2]).map_or("Q0".to_string(), |c| c[1].to_string());
            let rel = match n { 9 => Some("EQU"), 10 => Some("NE"), 11 => Some("GT"), 12 => Some("LT"), _ => None };
            if let Some(r) = rel { return format!("{skip}FN {n}: IF {} {r} {} GOTO LBL {}", p(1), p(2), p(3).trim_start_matches('+')); }
            if n == 14 { return format!("{skip}FN 14: ERROR = {}", p(1)); }
            if n == 0 { return format!("{skip}FN 0: {q} = {}", p(1)); }
            if (5..=7).contains(&n) { return format!("{skip}FN {n}: {q} = {} {}", ["SQRT", "SIN", "COS"][(n - 5) as usize], p(1)); }
            let op = match n { 1 => Some("+"), 2 => Some("-"), 3 => Some("*"), 4 => Some("DIV"), 8 => Some("LEN"), 13 => Some("ANG"), _ => None };
            if let Some(op) = op { return format!("{skip}FN {n}: {q} = {} {op} {}", p(1), p(2)); }
            return String::new();
        }
        if let Some(m) = re!(r"(?i)^G(2\d\d|3\d\d|4\d\d)\b(.*)$").captures(&t) { return format!("{skip}CYCL DEF {}{}", &m[1], &m[2]); }
        if let Some(m) = re!(r"(?i)^G79\b(.*)$").captures(&t) { return format!("{skip}CYCL CALL{}", &m[1]); }
        if let Some(m) = re!(r"(?i)^G98\s*L\s*(\S+)").captures(&t) { return format!("LBL {}", &m[1]); }
        if let Some(m) = re!(r#"(?i)^L\s*(\d+|"[^"]*"),\s*(\d+)"#).captures(&t) {
            let rep = if js::num(&m[2]) > 0.0 { format!(" REP {}", &m[2]) } else { String::new() };
            return format!("{skip}CALL LBL {}{rep}", &m[1]);
        }
        if re!(r"(?i)^G99\b").is_match(&t) { return String::new(); }

        let gs: Vec<i64> = re!(r"(?i)G\s*(\d+)").captures_iter(&t).map(|g| js::num(&g[1]) as i64).collect();
        let mut w: HashMap<String, String> = HashMap::new();
        let mut ms: Vec<String> = Vec::new();
        let stripped = re!(r"(?i)G\s*\d+").replace_all(&t, " ");
        for x in re!(r"(?i)(DL|DR|[A-Z])\s*([+-]?(?:Q[LR]?\d+|\d+\.?\d*|\.\d+))").captures_iter(&stripped) {
            let a = x[1].to_uppercase();
            if a == "M" { ms.push(format!("M{}", js::fmt(js::num(&x[2])))); } else { w.insert(a, x[2].to_string()); }
        }
        let mut out: Vec<String> = Vec::new();
        let ax = |w: &HashMap<String, String>, l: &str, kl: &str, abs: bool| w.get(l).map_or(String::new(), |v| format!("{}{kl}{}", if abs { "" } else { "I" }, sign(v)));
        let mut comp = String::new();
        let mut non_modal: Option<i64> = None;
        for &g in &gs {
            match g {
                90 => abs = true,
                91 => abs = false,
                0 | 1 | 2 | 3 | 5 | 6 | 10 | 11 | 12 | 13 | 15 | 16 => motion = g,
                40 => comp = "R0".into(),
                41 => comp = "RL".into(),
                42 => comp = "RR".into(),
                43 | 44 => comp = if g == 43 { "R+".into() } else { "R-".into() },
                _ => { non_modal.get_or_insert(g); }
            }
        }
        let axis_of = if gs.contains(&18) { "Y" } else if gs.contains(&19) { "X" } else { "Z" };
        let coords = ["X", "Y", "Z", "A", "B", "C"].iter().map(|l| ax(&w, l, l, abs)).filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ");
        if let Some(tn) = w.get("T") {
            let extra = ["S", "DL", "DR"].iter().filter_map(|k| w.get(*k).map(|v| format!("{k}{}", if *k == "S" { v.clone() } else { sign(v) }))).collect::<Vec<_>>().join(" ");
            out.push(format!("TOOL CALL {} {axis_of} {extra}", js::fmt(js::num(tn))).trim().to_string());
            if !ms.is_empty() { out.push(ms.join(" ")); }
            return format!("{skip}{}{tail}", out.join("\n"));
        }
        let get = |k: &str, d: &str| w.get(k).cloned().unwrap_or_else(|| d.to_string());
        match non_modal {
            Some(c @ (30 | 31)) => {
                let inc = if c == 31 && !abs { "I" } else { "" };
                let cs = ["X", "Y", "Z"].iter().filter_map(|l| w.get(*l).map(|v| format!("{inc}{l}{}", sign(v)))).collect::<Vec<_>>().join(" ");
                return if c == 30 { format!("BLK FORM 0.1 {axis_of} {cs}") } else { format!("BLK FORM 0.2 {cs}") };
            }
            Some(4) => return format!("{skip}FUNCTION DWELL TIME {}", get("F", "0")),
            Some(24) => return format!("{skip}CHF {}", get("R", "0")),
            Some(25) => return format!("{skip}RND R{}{}", get("R", "0"), w.get("F").map_or(String::new(), |f| format!(" F{f}"))),
            Some(54) => return format!("{skip}CYCL DEF 7.1 {}", ["X", "Y", "Z"].iter().map(|l| ax(&w, l, l, abs)).filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ")),
            Some(28) => return format!("{skip}CYCL DEF 8.1 {}", ["X", "Y", "Z"].iter().filter(|l| Regex::new(&format!(r"(?i)\b{l}\b")).unwrap().is_match(&t)).copied().collect::<Vec<_>>().join(" ")),
            Some(73) => return format!("{skip}CYCL DEF 10.1 {}ROT{}", if abs { "" } else { "I" }, sign(&get("H", "0"))),
            Some(72) => return format!("{skip}CYCL DEF 11.1 SCL{}", get("F", "1")),
            Some(80) => return format!("{skip}CYCL DEF 19.1 {}", ["A", "B", "C"].iter().map(|l| ax(&w, l, l, abs)).filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ")),
            Some(29) => out.push("CC".into()),
            Some(26 | 27 | 7 | 17 | 18 | 19 | 70 | 71 | 50 | 53) | None => {}
            Some(g) => return format!("{skip}G{g} {t}"),
        }
        // I J K: centro / polo (CC), nello stesso blocco prima del movimento.
        if ["I", "J", "K"].iter().any(|l| w.contains_key(*l)) {
            let c = [("I", "X"), ("J", "Y"), ("K", "Z")].iter().map(|(l, k)| ax(&w, l, k, abs)).filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" ");
            out.push(format!("CC {c}").trim().to_string());
        }
        let feed = w.get("F").map_or(String::new(), |f| format!(" F{f}"));
        let tail_words = format!("{}{feed}{}", if comp.is_empty() { String::new() } else { format!(" {comp}") }, if ms.is_empty() { String::new() } else { format!(" {}", ms.join(" ")) });
        let polar = motion >= 10;
        let has_move = ["X", "Y", "Z", "A", "B", "C"].iter().any(|l| w.contains_key(*l)) || (polar && (w.contains_key("H") || (w.contains_key("R") && motion <= 11)));
        if has_move || !comp.is_empty() {
            let c = &coords;
            let i_ = if abs { "" } else { "I" };
            let pr = if polar { w.get("R").map_or(String::new(), |r| format!(" {i_}PR{}", sign(r))) } else { String::new() };
            let pa = if polar { w.get("H").map_or(String::new(), |h| format!(" {i_}PA{}", sign(h))) } else { String::new() };
            out.push(match motion {
                0 => format!("L {c}{tail_words} FMAX"),
                1 => format!("L {c}{tail_words}"),
                2 | 3 | 5 => {
                    let d = match motion { 2 => " DR-", 3 => " DR+", _ => "" };
                    match w.get("R") { Some(r) => format!("CR {c} R{}{d}{tail_words}", sign(r)), None => format!("C {c}{d}{tail_words}") }
                }
                6 => format!("CT {c}{tail_words}"),
                10 => format!("LP{pr}{pa} {c}{tail_words} FMAX"),
                11 => format!("LP{pr}{pa} {c}{tail_words}"),
                12 => format!("CP{pa} {c} DR-{tail_words}"),
                13 => format!("CP{pa} {c} DR+{tail_words}"),
                _ => format!("CP{pa} {c}{tail_words}"),
            });
        } else if !ms.is_empty() || w.contains_key("F") {
            out.push(format!("L{feed}{}", if ms.is_empty() { String::new() } else { format!(" {}", ms.join(" ")) }).trim().to_string());
        }
        if let Some(s) = w.get("S") { out.insert(0, format!("TOOL CALL S{s}")); }
        let text = out.iter().map(|x| re!(r"\s+").replace_all(x, " ").trim().to_string()).filter(|x| !x.is_empty()).collect::<Vec<_>>().join("\n");
        if !text.is_empty() { format!("{skip}{text}{tail}") } else if !comment.is_empty() { format!(";{comment}") } else { String::new() }
    }).collect()
}
