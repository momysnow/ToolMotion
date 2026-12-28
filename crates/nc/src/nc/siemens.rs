//! Lettore Siemens Sinumerik (840D sl / 828D).
//!
//! Fonti: «SINUMERIK 840D sl Programming Manual – Fundamentals» e «Job Planning» (parametri R, DEF, salti GOTOF/GOTOB,
//! IF/WHILE/LOOP/FOR/REPEAT, frame TRANS/ROT/SCALE/MIRROR e varianti A…, SUPA, G110/G111/G112 con AP/RP,
//! CR/AR/CIP/CT/TURN), «Cycles» (CYCLE81…CYCLE89, MCALL, HOLES1/HOLES2, CYCLE800). Regole scritte dai manuali, senza
//! codice di terzi.
//!
//! Limiti dichiarati con un avviso: svuotature e scanalature (POCKET, SLOT, CYCLE61…), RND/CHF tra i blocchi, CYCLE800
//! solo con rotazione asse per asse.

use super::core::{compose, plane_axes, rotation, scale, translate, Affine, Core, Hole, RotaryAxis, IDENTITY};
use super::macro_expr::{Expr, ExprReader, MacroContext, Value};
use crate::gcode::{FEED, RAPID};
use crate::i18n::tr;
use crate::{js, trf, Vec3};
use regex::Regex;
use std::cell::RefCell;
use std::collections::{HashMap, HashSet};
use std::rc::Rc;

const DEG: f64 = std::f64::consts::PI / 180.0;
const MAX_BLOCKS: usize = 20_000_000;
/// Indirizzi che accettano «=espressione» (gli altri nomi seguiti da = sono variabili).
const ADDRESSES: &[&str] = &["X", "Y", "Z", "A", "B", "C", "I", "J", "K", "F", "S", "T", "D", "H", "M", "G", "L", "P", "Q", "U", "V", "W", "E", "M1", "S1",
    "CR", "AR", "TURN", "AP", "RP", "I1", "J1", "K1", "RND", "RNDM", "CHF", "CHR", "RPL", "FA", "SF", "OFFN"];
/// Parole chiave senza effetto sulla simulazione.
const SILENT: &[&str] = &["SOFT", "BRISK", "DRIVE", "FFWON", "FFWOF", "CFTCP", "CFC", "CFIN", "COMPON", "COMPCURV", "COMPCAD", "COMPOF",
    "TRAORI", "TRAFOOF", "TCOABS", "TCOFR", "ORIWKS", "ORIMKS", "ORIAXES", "ORIVECT", "UPATH", "SPATH", "DIAMOF", "DIAMON", "SPOS", "SPOSA",
    "WAITS", "STOPRE", "CUT2D", "CUT3DC", "CUT3DF", "ORIRESET", "TOFRAME", "TOROT", "TOFRAMEZ", "PAROT", "PAROTOF", "TOROTOF", "NORM", "KONT",
    "KONTC", "KONTT", "ACC", "SETMS", "CPRECON", "CPRECOF", "FGROUP", "FGREF", "DEFAULT", "MCALL", "G90", "G91", "DIAM90", "ADIS", "ADISPOS",
    "OFFN", "FNORM", "FLIN", "FCUB", "CTOL", "OTOL", "ATOL",
    "DYNNORM", "DYNPOS", "DYNROUGH", "DYNSEMIFIN", "DYNFINISH", "DYNPREC", "WALIMON", "WALIMOF", "ORISON", "ORISOF"];
/// Chiamate senza effetto sul percorso: gli argomenti (testi, costanti come _ROUGH) non si leggono.
const SILENT_CALLS: &[&str] = &["CYCLE832", "MSG", "WORKPIECE", "GROUP_BEGIN", "GROUP_END", "GROUP_ADDEND", "F_HEAD"];

type R<T> = Result<T, String>;

struct Seg { start: usize, end: usize, name: String }
#[derive(Clone)]
struct Call { name: String, args: Vec<Option<Expr>> }
#[derive(Clone)]
struct Word { addr: String, value: Expr, abs: Option<bool>, text: String }
#[derive(Clone)]
struct Jump { dir: String, label: String }
#[derive(Clone)]
enum Ctrl { If(Expr, Option<Jump>), Else, Endif, While(Expr), Endwhile, Loop, Endloop, For(String, Expr, Expr), Endfor, Repeat, Until(Expr), Goto(Jump), Ret, Proc }
#[derive(Default)]
struct Stmt {
    label: Option<String>,
    skip: bool,
    words: Vec<Word>,
    keywords: Vec<String>,
    calls: Vec<Call>,
    assigns: Vec<(String, Expr)>,
    ctrl: Option<Ctrl>,
    error: Option<String>,
    empty: bool,
    comment: String,
    defs: Vec<(String, Option<Expr>)>,
}

fn strip_comment(raw: &str) -> (String, String) {
    let mut in_str = false;
    for (i, ch) in raw.char_indices() {
        if ch == '"' { in_str = !in_str; }
        else if ch == ';' && !in_str { return (raw[..i].trim().into(), raw[i + 1..].trim().into()); }
    }
    (raw.trim().into(), String::new())
}
fn constant(v: f64) -> Expr { Rc::new(move |_| Ok(Some(v))) }
fn nchars(s: &str) -> usize { s.chars().count() }
fn ws(r: &mut ExprReader) { while matches!(r.ch(r.pos), Some(' ' | '\t')) { r.pos += 1; } }
/// Spazi, poi `re` (ancorata) sul resto: avanza e restituisce i gruppi.
fn take(r: &mut ExprReader, re: &Regex) -> Option<Vec<Option<String>>> {
    ws(r);
    let at = r.at();
    let m = re.captures(&at)?;
    r.pos += nchars(&m[0]);
    Some(m.iter().map(|g| g.map(|g| g.as_str().to_string())).collect())
}
fn jump_of(m: &[Option<String>]) -> Jump {
    let label = m[2].clone().unwrap_or_default();
    let label = if label.bytes().all(|b| b.is_ascii_digit()) { js::fmt(js::num(&label)) } else { label.to_uppercase() };
    Jump { dir: m[1].clone().unwrap_or_default().to_uppercase(), label }
}
/// `/^([A-Za-z])\s*([+-]?(?:\d+\.?\d*|\.\d+))(?![A-Za-z_])/` con il ritorno indietro di JavaScript sul numero.
fn address_number(s: &str) -> Option<(usize, char, String)> {
    let m = re!(r"^([A-Za-z])\s*([+-]?)(\d+\.?\d*|\.\d+)").captures(s)?;
    let (whole, sign, mut digits) = (m.get(0).unwrap(), &m[2], m[3].to_string());
    let next = s[whole.end()..].chars().next();
    if next.is_some_and(|c| c.is_ascii_alphabetic() || c == '_') {
        digits.pop();
        if !re!(r"^(?:\d+\.?\d*|\.\d+)$").is_match(&digits) { return None; }
    }
    let len = whole.end() - (m[3].len() - digits.len());
    Some((nchars(&s[..len]), m[1].chars().next().unwrap().to_ascii_uppercase(), format!("{sign}{digits}")))
}

fn compile(raw: &str, vars: &Rc<RefCell<HashSet<String>>>) -> Stmt {
    let (raw_code, comment) = strip_comment(raw);
    let mut st = Stmt { empty: true, comment, ..Default::default() };
    let mut code = raw_code;
    if code.starts_with('/') { st.skip = true; code = re!(r"^/\d?").replace(&code, "").trim().to_string(); }
    if code.is_empty() || code.starts_with('%') { return st; }
    st.empty = false;
    // Percorso veloce: solo indirizzi con numero (G1 X10 Y-2.5 F500), quasi tutti i blocchi CAM.
    if re!(r"^(?:[A-Za-z]\s*[+-]?(?:\d+\.?\d*|\.\d+)\s*)+$").is_match(&code) {
        for m in re!(r"([A-Za-z])\s*([+-]?(?:\d+\.?\d*|\.\d+))").captures_iter(&code) {
            let addr = m[1].to_uppercase();
            if addr == "N" { continue; }
            if addr == "L" { st.keywords.push(format!("L{}", &m[2])); continue; }
            st.words.push(Word { addr, value: constant(js::parse_float(&m[2])), abs: None, text: m[2].to_string() });
        }
        return st;
    }
    if let Err(e) = compile_complex(&code, vars, &mut st) { st.error = Some(e); }
    st
}

fn compile_complex(code: &str, vars: &Rc<RefCell<HashSet<String>>>, st: &mut Stmt) -> R<()> {
    // Variabili: parametri R, nomi dichiarati con DEF o assegnati, variabili di sistema $….
    let mut r = ExprReader::new(code, None, '(');
    let v2 = vars.clone();
    r.is_var = Some(Box::new(move |w: &str| re!(r"(?i)^R\d+$").is_match(w) || v2.borrow().contains(&w.to_uppercase()) || w.starts_with('$')));
    let len = r.src.len();
    if take(&mut r, re!(r"(?i)^N\d+\s*")).is_none() { take(&mut r, re!(r"^:\d+\s*")); }
    {
        ws(&mut r);
        let at = r.at();
        if let Some(m) = re!(r"^([A-Za-z_]\w*)\s*:").captures(&at) {
            if !at[m.get(0).unwrap().end()..].starts_with('=') { st.label = Some(m[1].to_uppercase()); r.pos += nchars(&m[0]); }
        }
    }
    ws(&mut r);
    if r.pos >= len { st.empty = true; return Ok(()); }
    let at = r.at();
    let kw = re!(r"^[A-Za-z_$][A-Za-z0-9_$]*").find(&at).map_or(String::new(), |m| m.as_str().to_uppercase());
    let rest = |r: &mut ExprReader| { r.pos += nchars(&kw); ws(r); };
    let goto = re!(r"(?i)^GOTO([FBC]?)\s+([A-Za-z_]\w*|\d+)");
    st.ctrl = match kw.as_str() {
        "IF" => { rest(&mut r); let cond = r.expr()?; let j = take(&mut r, goto); Some(Ctrl::If(cond, j.map(|j| jump_of(&j)))) }
        "ELSE" => Some(Ctrl::Else),
        "ENDIF" => Some(Ctrl::Endif),
        "WHILE" => { rest(&mut r); Some(Ctrl::While(r.expr()?)) }
        "ENDWHILE" => Some(Ctrl::Endwhile),
        "LOOP" => Some(Ctrl::Loop),
        "ENDLOOP" => Some(Ctrl::Endloop),
        "REPEAT" if re!(r"(?i)^REPEAT\s*$").is_match(&at) => Some(Ctrl::Repeat),
        "UNTIL" => { rest(&mut r); Some(Ctrl::Until(r.expr()?)) }
        "ENDFOR" => Some(Ctrl::Endfor),
        "FOR" => {
            rest(&mut r);
            let m = take(&mut r, re!(r"^([A-Za-z_$]\w*)\s*=")).ok_or(tr("FOR senza variabile"))?;
            let name = m[1].clone().unwrap().to_uppercase();
            vars.borrow_mut().insert(name.clone());
            let from = r.expr()?;
            take(&mut r, re!(r"(?i)^TO\b")).ok_or(tr("FOR senza TO"))?;
            Some(Ctrl::For(name, from, r.expr()?))
        }
        "GOTOF" | "GOTOB" | "GOTOC" | "GOTO" => { let m = take(&mut r, goto).ok_or(tr("GOTO senza etichetta"))?; Some(Ctrl::Goto(jump_of(&m))) }
        "RET" => Some(Ctrl::Ret),
        "PROC" => Some(Ctrl::Proc),
        "DEF" => {
            rest(&mut r);
            take(&mut r, re!(r"(?i)^(?:REAL|INT|BOOL|CHAR|STRING\s*\[\s*\d+\s*\]|AXIS|FRAME)\s+"));
            while let Some(m) = take(&mut r, re!(r"^([A-Za-z_]\w*)\s*(\[[^\]]*\])?")) {
                let name = m[1].clone().unwrap().to_uppercase();
                vars.borrow_mut().insert(name.clone());
                ws(&mut r);
                let mut value = None;
                if r.ch(r.pos) == Some('=') { r.pos += 1; value = Some(r.expr()?); }
                st.defs.push((name, value));
                if take(&mut r, re!(r"^,")).is_none() { break; }
            }
            return Ok(());
        }
        _ => None,
    };
    if st.ctrl.is_some() { return Ok(()); }
    while r.pos < len {
        ws(&mut r);
        if r.pos >= len { break; }
        let s = r.at();
        // Nome = espressione: indirizzo con espressione o assegnazione di variabile.
        if let Some(eq) = re!(r"^([A-Za-z_$][A-Za-z0-9_$]*)\s*(\[[^\]]*\])?\s*=").captures(&s).filter(|m| !s[m.get(0).unwrap().end()..].starts_with('=')) {
            let name = eq[1].to_uppercase();
            r.pos += nchars(&eq[0]);
            ws(&mut r);
            if ADDRESSES.contains(&name.as_str()) || re!(r"^[XYZABCIJK]\d?$").is_match(&name) {
                if name == "T" && r.ch(r.pos) == Some('"') {
                    let at = r.at();
                    let m = re!(r#"^"([^"]*)""#).captures(&at).ok_or_else(|| trf!("Manca {}", '"'))?;
                    r.pos += nchars(&m[0]);
                    st.words.push(Word { addr: "T".into(), value: Rc::new(|_| Ok(None)), abs: None, text: m[1].to_string() });
                    continue;
                }
                if let Some(mode) = take(&mut r, re!(r"(?i)^(AC|IC|ACP|ACN|DC|CAC|CIC)\s*\(")) {
                    let value = r.expr()?;
                    take(&mut r, re!(r"^\)")).ok_or_else(|| trf!("Manca {}", ')'))?;
                    let inc = re!(r"(?i)^(?:IC|CIC)$").is_match(mode[1].as_deref().unwrap());
                    st.words.push(Word { addr: name, value, abs: Some(!inc), text: String::new() });
                } else {
                    st.words.push(Word { addr: name, value: r.expr()?, abs: None, text: String::new() });
                }
            } else {
                if r.ch(r.pos) == Some('"') {
                    let at = r.at();
                    let m = re!(r#"^"[^"]*""#).find(&at).ok_or_else(|| trf!("Manca {}", '"'))?;
                    r.pos += nchars(m.as_str());
                    continue;
                }
                vars.borrow_mut().insert(name.clone());
                st.assigns.push((name, r.expr()?));
            }
            continue;
        }
        // Indirizzo con numero (X10, G1, M30, L100 …).
        if let Some((n, addr, text)) = address_number(&s) {
            r.pos += n;
            if addr == 'L' { st.keywords.push(format!("L{text}")); continue; }
            st.words.push(Word { addr: addr.to_string(), value: constant(js::parse_float(&text)), abs: None, text });
            continue;
        }
        // Chiamata con argomenti: CYCLE81(…), HOLES1(…), MSG("…").
        if let Some(call) = re!(r"^([A-Za-z_$][A-Za-z0-9_$]*)\s*\(").captures(&s) {
            r.pos += nchars(&call[0]);
            if SILENT_CALLS.contains(&call[1].to_uppercase().as_str()) && take(&mut r, re!(r#"^(?:"[^"]*"|[^"()]|\((?:"[^"]*"|[^"()])*\))*\)"#)).is_some() { continue; }
            let mut args = Vec::new();
            loop {
                ws(&mut r);
                match r.ch(r.pos) {
                    Some(')') => { r.pos += 1; break; }
                    Some(',') => { args.push(None); r.pos += 1; continue; }
                    Some('"') => { let at = r.at(); let m = re!(r#"^"[^"]*""#).find(&at).ok_or_else(|| trf!("Manca {}", '"'))?; r.pos += nchars(m.as_str()); args.push(None); }
                    _ => args.push(Some(r.expr()?)),
                }
                ws(&mut r);
                match r.ch(r.pos) {
                    Some(',') => { r.pos += 1; if re!(r"^\s*\)").is_match(&r.at()) { args.push(None); } continue; }
                    Some(')') => { r.pos += 1; break; }
                    _ => return Err(trf!("Argomenti di {} non validi", &call[1])),
                }
            }
            st.calls.push(Call { name: call[1].to_uppercase(), args });
            continue;
        }
        if let Some(word) = re!(r"^[A-Za-z_$][A-Za-z0-9_$]*").find(&s) { r.pos += nchars(word.as_str()); st.keywords.push(word.as_str().to_uppercase()); continue; }
        r.pos += 1;
    }
    Ok(())
}

struct Ctx<'a>(&'a HashMap<String, Value>);
impl MacroContext for Ctx<'_> {
    fn get(&mut self, _n: f64) -> Value { None }
    fn named(&mut self, n: &str) -> Value { self.0.get(n).copied().flatten().or(if n.starts_with('$') { Some(0.0) } else { None }) }
}

struct Frame { seg: usize, ret: usize, repeat: i64, entry: usize, sub: usize }

struct Run<'a> {
    core: &'a mut Core,
    rotary: Option<&'a [RotaryAxis]>,
    segs: Vec<Seg>,
    by_name: HashMap<String, usize>,
    labels: Vec<HashMap<String, usize>>,
    pairs: HashMap<usize, usize>,
    elses: HashMap<usize, usize>,
    values: HashMap<String, Value>,
    seg: usize,
    pc: usize,
    stack: Vec<Frame>,
    for_state: HashMap<usize, (String, f64)>,
    motion: i32,
    mcall: Option<Call>,
    tool_names: HashMap<String, i64>,
    has_m6: bool,
    frame: Affine,
    tilt: Option<Affine>,
    pole: [f64; 2],
    last_dir: Option<[f64; 2]>,
}

pub fn run_siemens(core: &mut Core, lines: &[String], rotary: Option<&[RotaryAxis]>, block_skip: bool) {
    let vars = Rc::new(RefCell::new(HashSet::new()));
    let stmts: Vec<Stmt> = lines.iter().map(|l| compile(l, &vars)).collect();
    // Sezioni: %_N_NOME_MPF / %_N_NOME_SPF (archivio Sinumerik) o PROC NOME.
    let mut segs: Vec<Seg> = Vec::new();
    for (i, l) in lines.iter().enumerate() {
        let archive = re!(r"(?i)^\s*%_N_(\w+?)_(?:MPF|SPF)\b").captures(l);
        let proc = re!(r"(?i)^\s*(?:N\d+\s+)?PROC\s+(\w+)").captures(l);
        if archive.is_none() && proc.is_none() { continue; }
        if let (Some(p), Some(last)) = (&proc, segs.last_mut()) {
            if last.start + 2 >= i && last.end == lines.len() { last.name = p[1].to_uppercase(); continue; }
        }
        if let Some(last) = segs.last_mut() { if last.end > i { last.end = i; } }
        segs.push(Seg { start: i, end: lines.len(), name: archive.or(proc).unwrap()[1].to_uppercase() });
    }
    if segs.first().is_none_or(|s| s.start > 0) { let end = segs.first().map_or(lines.len(), |s| s.start); segs.insert(0, Seg { start: 0, end, name: String::new() }); }
    let by_name: HashMap<String, usize> = segs.iter().enumerate().filter(|(_, s)| !s.name.is_empty()).map(|(k, s)| (s.name.clone(), k)).collect();
    // Etichette e strutture (IF/ELSE/ENDIF, WHILE, LOOP, FOR, REPEAT) per sezione.
    let (mut labels, mut pairs, mut elses) = (Vec::new(), HashMap::new(), HashMap::new());
    for seg in &segs {
        let mut map: HashMap<String, usize> = HashMap::new();
        let mut stack: Vec<(&str, usize)> = Vec::new();
        for i in seg.start..seg.end {
            let s = &stmts[i];
            if let Some(l) = &s.label { map.entry(l.clone()).or_insert(i); }
            if let Some(n) = re!(r"(?i)^\s*N(\d+)").captures(&lines[i]) { map.entry(js::fmt(js::num(&n[1]))).or_insert(i); }
            let Some(c) = &s.ctrl else { continue };
            match c {
                Ctrl::If(_, None) => stack.push(("if", i)),
                Ctrl::While(_) | Ctrl::Loop | Ctrl::For(..) | Ctrl::Repeat => stack.push(("", i)),
                Ctrl::Else => { if let Some(&("if", top)) = stack.last() { elses.insert(top, i); } }
                Ctrl::Endif | Ctrl::Endwhile | Ctrl::Endloop | Ctrl::Endfor | Ctrl::Until(_) => {
                    if let Some((_, open)) = stack.pop() {
                        pairs.insert(open, i);
                        pairs.insert(i, open);
                        if let Some(&e) = elses.get(&open) { pairs.insert(e, i); }
                    }
                }
                _ => {}
            }
        }
        labels.push(map);
    }
    let has_m6 = lines.iter().any(|l| re!(r"(?i)\bM0?6\b").is_match(&strip_comment(l).0));
    let mut run = Run {
        core, rotary, segs, by_name, labels, pairs, elses, values: HashMap::new(), seg: 0, pc: 0, stack: Vec::new(), for_state: HashMap::new(),
        motion: 0, mcall: None, tool_names: HashMap::new(), has_m6, frame: IDENTITY, tilt: None, pole: [0.0; 2], last_dir: None,
    };
    run.pc = run.segs[0].start;
    let mut executed = 0;
    while run.pc < lines.len() && !run.core.ended {
        executed += 1;
        if executed > MAX_BLOCKS { let pc = run.pc; run.core.warn("runaway", pc, tr("Esecuzione interrotta: troppi blocchi eseguiti (ciclo infinito?)")); break; }
        if run.pc >= run.segs[run.seg].end { if !run.ret() { break; } continue; }
        let i = run.pc;
        run.pc += 1;
        let st = &stmts[i];
        if st.empty { if !st.comment.is_empty() && re!(r"^\s*;").is_match(&lines[i]) { run.core.last_comment = Some(st.comment.clone()); run.core.last_comment_line = i as i64; } continue; }
        if st.skip && block_skip { continue; }
        if let Some(e) = &st.error { run.core.warn(&format!("syntax{e}"), i, &trf!("Riga non interpretata: {}", e)); continue; }
        if let Err(e) = run.exec(st, i) { run.core.warn(&format!("eval{i}"), i, &trf!("Riga non interpretata: {}", e)); }
    }
    run.core.flush_comp();
}

fn or0(v: f64) -> f64 { if v == 0.0 || v.is_nan() { 0.0 } else { v } }

impl Run<'_> {
    fn ev(&self, e: Option<&Expr>) -> R<Value> { match e { Some(e) => e(&mut Ctx(&self.values)), None => Ok(None) } }
    fn set(&mut self, name: &str, v: Value) {
        let old = self.values.insert(name.to_string(), v).flatten();
        self.core.wrote(name, old, v);
    }
    fn unit(&self) -> f64 { if self.core.modal.inch { 25.4 } else { 1.0 } }
    fn apply_frame(&mut self) { let f = match &self.tilt { Some(t) => compose(t, &self.frame), None => self.frame }; self.core.set_frame(f); }

    fn exec(&mut self, st: &Stmt, i: usize) -> R<()> {
        for (name, value) in &st.defs { let v = match value { Some(e) => self.ev(Some(e))?, None => Some(0.0) }; self.set(name, v); }
        for (name, value) in &st.assigns { let v = self.ev(Some(value))?; self.set(name, v); }
        if let Some(c) = &st.ctrl { return self.control(c, i); }
        self.block(st, i)
    }

    fn ret(&mut self) -> bool {
        let Some(top) = self.stack.last_mut() else { self.core.ended = true; return false };
        if top.repeat > 0 { top.repeat -= 1; self.seg = top.sub; self.pc = top.entry; return true; }
        let top = self.stack.pop().unwrap();
        self.seg = top.seg;
        self.pc = top.ret;
        true
    }
    fn call_sub(&mut self, name: &str, repeat: i64, i: usize) {
        let Some(&s) = self.by_name.get(name) else { self.core.warn(&format!("sub{name}"), i, &trf!("Sottoprogramma {} non presente nel file: chiamata saltata", name)); return };
        if self.stack.len() >= 32 { self.core.warn("depth", i, tr("Troppe chiamate annidate: chiamata saltata")); return; }
        let entry = self.segs[s].start + 1;
        self.stack.push(Frame { seg: self.seg, ret: self.pc, repeat: (repeat - 1).max(0), entry, sub: s });
        self.seg = s;
        self.pc = entry;
    }
    fn jump(&mut self, dir: &str, label: &str, i: usize) {
        let Some(&to) = self.labels[self.seg].get(label) else { self.core.warn(&format!("goto{label}"), i, &trf!("Salto a {} non trovato: ignorato", label)); return };
        if (dir == "F" && to < i) || (dir == "B" && to > i) { self.core.warn(&format!("direction{label}"), i, &trf!("GOTO{} {}: etichetta nella direzione opposta, salto eseguito comunque", dir, label)); }
        self.pc = to;
        self.went_back(i);
    }
    /// Dopo un salto dalla riga `i`: vedi `Core::go_back`.
    fn went_back(&mut self, i: usize) {
        if self.pc > i { return; }
        let calls: Vec<_> = self.stack.iter().map(|f| (f.ret, f.repeat)).collect();
        self.core.go_back(self.pc, i, calls);
    }
    fn control(&mut self, c: &Ctrl, i: usize) -> R<()> {
        match c {
            Ctrl::If(cond, jump) => {
                let ok = self.ev(Some(cond))?.unwrap_or(0.0) != 0.0;
                if let Some(j) = jump { if ok { self.jump(&j.dir, &j.label, i); } return Ok(()); }
                if !ok { self.pc = self.elses.get(&i).or(self.pairs.get(&i)).copied().unwrap_or(i) + 1; }
            }
            Ctrl::Else => { if let Some(&end) = self.pairs.get(&i) { self.pc = end + 1; } }
            Ctrl::While(cond) => { if self.ev(Some(cond))?.unwrap_or(0.0) == 0.0 { self.pc = self.pairs.get(&i).copied().unwrap_or(i) + 1; } }
            Ctrl::Endwhile | Ctrl::Endloop | Ctrl::Endfor => { if let Some(&s) = self.pairs.get(&i) { self.pc = s; self.went_back(i); } }
            Ctrl::For(name, from, to) => {
                if !self.for_state.contains_key(&i) {
                    let v = self.ev(Some(from))?;
                    self.set(name, v);
                    let to = self.ev(Some(to))?.unwrap_or(0.0);
                    self.for_state.insert(i, (name.clone(), to));
                } else {
                    let v = self.values.get(name).copied().flatten().unwrap_or(0.0) + 1.0;
                    self.set(name, Some(v));
                }
                let (name, to) = self.for_state[&i].clone();
                if self.values.get(&name).copied().flatten().unwrap_or(0.0) > to { self.for_state.remove(&i); self.pc = self.pairs.get(&i).copied().unwrap_or(i) + 1; }
            }
            Ctrl::Until(cond) => { if self.ev(Some(cond))?.unwrap_or(0.0) == 0.0 { if let Some(&s) = self.pairs.get(&i) { self.pc = s + 1; self.went_back(i); } } }
            Ctrl::Goto(j) => self.jump(&j.dir, &j.label, i),
            Ctrl::Ret => { self.ret(); }
            Ctrl::Endif | Ctrl::Loop | Ctrl::Repeat | Ctrl::Proc => {}
        }
        Ok(())
    }

    fn num(&self, w: &HashMap<String, Word>, a: &str) -> R<Option<f64>> { match w.get(a) { None => Ok(None), Some(x) => self.ev(Some(&x.value)) } }

    fn block(&mut self, st: &Stmt, i: usize) -> R<()> {
        let mut w: HashMap<String, Word> = HashMap::new();
        let (mut gs, mut ms) = (Vec::new(), Vec::new());
        for word in &st.words {
            match word.addr.as_str() {
                "G" => gs.push(self.ev(Some(&word.value))?.unwrap_or(0.0)),
                // Indirizzo esteso: M1=3 e S1=1000 sono del mandrino 1.
                // shortcut: solo il mandrino 1, l'unico di una fresatrice; con più mandrini serve quello di SETMS.
                "M" | "M1" => ms.push(js::round(self.ev(Some(&word.value))?.unwrap_or(0.0))),
                "S1" => { w.insert("S".into(), word.clone()); }
                _ => { w.insert(word.addr.clone(), word.clone()); }
            }
        }
        let (mut non_modal, mut frame_words, mut polar_set): (Option<&str>, bool, Option<i32>) = (None, false, None);
        let moving = gs.iter().any(|g| (0.0..4.0).contains(g));
        for g in gs {
            let gi = js::round(g * 10.0) / 10.0;
            let int = gi.fract() == 0.0;
            match gi {
                70.0 | 700.0 => self.core.set_modal(|m| m.inch = true),
                71.0 | 710.0 => self.core.set_modal(|m| m.inch = false),
                17.0 | 18.0 | 19.0 => { self.core.flush_comp(); self.core.set_modal(|m| m.plane = gi as u8); }
                90.0 => self.core.set_modal(|m| m.abs = true),
                91.0 => self.core.set_modal(|m| m.abs = false),
                0.0 | 1.0 | 2.0 | 3.0 => self.motion = gi as i32,
                40.0 | 41.0 | 42.0 => {
                    self.core.set_modal(|m| m.comp = gi as u8);
                    let r = if gi == 40.0 { Some(0.0) } else { self.core.active_tool_radius() };
                    if !self.core.opts.compensation { if gi != 40.0 { self.core.warn("comp", i, tr("Compensazione raggio G41/G42 non simulata: percorso programmato")); } }
                    else if let Some(r) = r { self.core.set_comp(if gi == 40.0 { 0 } else if gi == 41.0 { 1 } else { -1 }, r, i); }
                    else { self.core.set_comp(0, 0.0, i); self.core.warn("compr", i, tr("Raggio utensile ignoto (né libreria né commento): G41/G42 non applicata")); }
                }
                _ if int && ((54.0..=57.0).contains(&gi) || (505.0..=599.0).contains(&gi)) => self.core.set_modal(|m| m.wcs = format!("G{}", js::fmt(gi))),
                500.0 => self.core.set_modal(|m| m.wcs = "G54".into()),
                53.0 | 153.0 => non_modal = Some("SUPA"),
                4.0 => non_modal = Some("G4"),
                74.0 => non_modal = Some("G74"),
                75.0 => self.core.warn("g75", i, tr("G75 (punto fisso) non simulato")),
                93.0 | 94.0 | 95.0 => self.core.feed_mode = gi as u8,
                110.0 | 111.0 | 112.0 => polar_set = Some(gi as i32),
                // Limiti del mandrino (S) o dell'area di lavoro (X Y Z): non sono un movimento.
                25.0 | 26.0 => {
                    if moving && w.keys().any(|a| a.starts_with(['X', 'Y', 'Z'])) { self.core.warn(&format!("g25{i}"), i, &trf!("G{} con un movimento nello stesso blocco: X Y Z letti come limiti, movimento non simulato", js::fmt(gi))); }
                    w.retain(|a, _| !a.starts_with(['X', 'Y', 'Z', 'S']));
                }
                9.0 | 60.0 | 64.0 | 450.0 | 451.0 | 601.0 | 602.0 | 603.0 | 641.0 | 642.0 | 643.0 | 644.0 | 645.0 => {}
                _ => self.core.warn(&format!("g?{}", js::fmt(gi)), i, &trf!("Codice G{} non riconosciuto: ignorato", js::fmt(gi))),
            }
        }
        for k in &st.keywords {
            match k.as_str() {
                "SUPA" => non_modal = Some("SUPA"),
                "CIP" => self.motion = 5,
                "CT" => self.motion = 6,
                // La chiamata del blocco diventa modale (non eseguita qui).
                "MCALL" => self.mcall = st.calls.first().cloned(),
                "TRANS" | "ATRANS" | "ROT" | "AROT" | "SCALE" | "ASCALE" | "MIRROR" | "AMIRROR" => { self.frame_op(k, &w)?; frame_words = true; }
                "RET" => { self.ret(); }
                _ if re!(r"^L\d+$").is_match(k) || self.by_name.contains_key(k) => { let p = js::round(self.num(&w, "P")?.unwrap_or(1.0)); self.call_sub(k, p as i64, i); }
                "TRAORI" | "TRAFOOF" => self.core.set_tcp(k == "TRAORI"),
                _ if SILENT.contains(&k.as_str()) => {}
                _ => self.core.warn(&format!("kw{k}"), i, &trf!("Istruzione {} non simulata", k)),
            }
        }
        let u = self.unit();
        if w.contains_key("F") && !frame_words {
            let f = self.num(&w, "F")?.unwrap_or(f64::NAN);
            self.core.feed = if self.core.feed_mode == 93 { f } else { f * u };
        }
        if w.contains_key("S") { let s = self.num(&w, "S")?.unwrap_or(f64::NAN); self.core.set_spindle(i, s); }
        if let Some(t) = w.get("T") {
            let named = !t.text.is_empty() && !re!(r"^[+-]?[\d.]+$").is_match(&t.text);
            let mut n = js::round(self.num(&w, "T")?.unwrap_or(0.0)) as i64;
            if named {
                let size = self.tool_names.len() as i64;
                n = *self.tool_names.entry(t.text.clone()).or_insert(size + 1);
                self.core.opts.tool_comments.entry(n).or_insert_with(|| format!("T{n} {}", t.text));
            }
            self.core.next_tool = Some(n);
            if !self.has_m6 { self.core.change_tool(i, &st.comment, None); }
        }
        // Come nel lettore ISO: M6 prima degli altri, M13/M14 = M3/M4 con il refrigerante.
        ms.sort_by_key(|m| *m != 6.0);
        for m in ms {
            match m as i64 {
                3 | 4 => self.core.set_modal(|md| md.spindle_dir = m as u8),
                13 | 14 => self.core.set_modal(|md| { md.spindle_dir = m as u8 - 10; md.coolant = true; }),
                5 => self.core.stop_spindle(i),
                7 | 8 => self.core.set_modal(|md| md.coolant = true),
                9 => self.core.set_modal(|md| md.coolant = false),
                6 => self.core.change_tool(i, &st.comment, None),
                30 | 2 => { self.core.flush_comp(); self.core.ended = true; }
                17 => { self.ret(); }
                _ => {}
            }
        }
        // Rotativi A B C come nel lettore ISO (punta utensile TCP).
        let mut rot_next: Option<Vec3> = None;
        if !frame_words {
            for (k, l) in ["A", "B", "C"].into_iter().enumerate() {
                let Some(v) = self.num(&w, l)? else { continue };
                let r = rot_next.get_or_insert(self.core.rot);
                r[k] = if w[l].abs.unwrap_or(self.core.modal.abs) { v } else { r[k] + v };
                self.core.use_rotary(l);
            }
        }
        if rot_next.is_some() { self.core.warn("rotary", i, tr("Assi rotativi A/B/C: con TCP (G43.4, M128, TRAORI) o piano inclinato XYZ sono la punta utensile, senza TCP le quote degli assi (cinematica della macchina); grezzo con utensile inclinato (motore mesh)")); }

        let has_mcall = st.keywords.iter().any(|k| k == "MCALL");
        for (n, c) in st.calls.iter().enumerate() { if n > 0 || !has_mcall { self.cycle_call(c, i)?; } }
        if frame_words { return Ok(()); }
        if non_modal == Some("G4") {
            let (f, s) = (self.num(&w, "F")?, self.num(&w, "S")?);
            let t = match (f, s) { (Some(f), _) => f, (None, Some(s)) => s / self.core.modal.spindle.max(1.0) * 60.0, _ => 0.0 };
            if t > 0.0 { self.core.dwell(i, 4.0, t, false); }
            return Ok(());
        }
        let axes = [self.num(&w, "X")?, self.num(&w, "Y")?, self.num(&w, "Z")?];
        if non_modal == Some("SUPA") { self.core.machine_line(i, if self.motion == 1 { FEED } else { RAPID }, 53.0, axes.map(|v| v.map_or(f64::NAN, |v| v * u)), "SUPA/G53"); return Ok(()); }
        if non_modal == Some("G74") { self.core.machine_line(i, RAPID, 28.0, axes.map(|v| v.map_or(f64::NAN, |_| 0.0)), "G74"); return Ok(()); }
        if let Some(ps) = polar_set {
            // Polo: G111 assoluto, G110 rispetto all'ultima posizione, G112 rispetto all'ultimo polo.
            let [ui, vi, _] = plane_axes(self.core.modal.plane);
            let (pu, pv) = (self.num(&w, ["X", "Y", "Z"][ui])?, self.num(&w, ["X", "Y", "Z"][vi])?);
            let base = match ps { 111 => [0.0, 0.0], 110 => [or0(self.core.ppos[ui]), or0(self.core.ppos[vi])], _ => self.pole };
            self.pole = [base[0] + pu.unwrap_or(0.0) * u, base[1] + pv.unwrap_or(0.0) * u];
            return Ok(());
        }
        let mut target = self.target_of(&w)?;
        let moved = ["X", "Y", "Z", "AP", "RP"].iter().any(|l| w.contains_key(*l));
        if let Some(rn) = rot_next {
            let sweep = js::max(&[0, 1, 2].map(|k| (rn[k] - self.core.rot[k]).abs()));
            self.core.rot = rn;
            if !moved && sweep > 0.0 {
                let rate = if self.motion == 0 || !(self.core.feed > 0.0) { 10800.0 } else { self.core.feed };
                self.core.dwell(i, if self.motion == 1 { 1.0 } else { 0.0 }, sweep / rate * 60.0, true);
                return Ok(());
            }
        }
        let arc_data = ["I", "J", "K", "CR", "AR", "I1", "J1", "K1"].iter().any(|l| w.contains_key(*l));
        if !moved && !(self.motion >= 2 && arc_data) { return Ok(()); }
        let before = self.core.ppos;
        match self.motion {
            0 => self.core.line(i, RAPID, 0.0, target),
            1 => self.core.line(i, FEED, 1.0, target),
            _ => self.arc(i, &w, &mut target)?,
        }
        if self.motion <= 1 {
            let d = [target[0] - before[0], target[1] - before[1]];
            let l = d[0].hypot(d[1]);
            if l > 1e-9 { self.last_dir = Some([d[0] / l, d[1] / l]); }
        }
        if let (Some(c), true) = (self.mcall.clone(), moved) { self.cycle_call(&c, i)?; }
        Ok(())
    }

    /// Quote assolute di programma: G90/G91, AC()/IC(), polari AP/RP.
    fn target_of(&self, w: &HashMap<String, Word>) -> R<[f64; 3]> {
        let mut t = self.core.ppos;
        let u = self.unit();
        for (k, l) in ["X", "Y", "Z"].into_iter().enumerate() {
            let Some(x) = w.get(l) else { continue };
            let v = self.ev(Some(&x.value))?.unwrap_or(0.0) * u;
            let p = self.core.ppos[k];
            t[k] = if x.abs.unwrap_or(self.core.modal.abs) { v } else { (if p.is_finite() { p } else { 0.0 }) + v };
        }
        if w.contains_key("AP") || w.contains_key("RP") {
            let [ui, vi, _] = plane_axes(self.core.modal.plane);
            let (cu, cv) = (or0(self.core.ppos[ui]) - self.pole[0], or0(self.core.ppos[vi]) - self.pole[1]);
            let rp = match w.get("RP") { Some(x) => self.ev(Some(&x.value))?.unwrap_or(0.0) * u, None => cu.hypot(cv) };
            let ap = match w.get("AP") { Some(x) => self.ev(Some(&x.value))?.unwrap_or(0.0), None => cv.atan2(cu) / DEG };
            t[ui] = self.pole[0] + rp * (ap * DEG).cos();
            t[vi] = self.pole[1] + rp * (ap * DEG).sin();
        }
        Ok(t)
    }

    fn arc(&mut self, i: usize, w: &HashMap<String, Word>, target: &mut [f64; 3]) -> R<()> {
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let start: [f64; 3] = std::array::from_fn(|k| if self.core.ppos[k].is_finite() { self.core.ppos[k] } else { target[k] });
        let (s, e) = ([start[ui], start[vi]], [target[ui], target[vi]]);
        let turns = js::max(&[0.0, js::round(self.num(w, "TURN")?.unwrap_or(0.0))]);
        let u = self.unit();
        let abs = self.core.modal.abs;
        if self.motion == 5 {
            // CIP: cerchio per tre punti (inizio, intermedio I1 J1 K1, fine).
            let mut m = start;
            for (k, l) in ["I1", "J1", "K1"].into_iter().enumerate() {
                let Some(x) = w.get(l) else { continue };
                let v = self.ev(Some(&x.value))?.unwrap_or(0.0) * u;
                m[k] = if x.abs.unwrap_or(abs) { v } else { start[k] + v };
            }
            let Some(c) = circumcentre(s, [m[ui], m[vi]], e) else { self.core.line(i, FEED, 1.0, *target); return Ok(()) };
            let cross = (m[ui] - s[0]) * (e[1] - s[1]) - (m[vi] - s[1]) * (e[0] - s[0]);
            self.core.arc(i, cross < 0.0, *target, Some(c), None, turns);
            self.set_dir(cross < 0.0, *target, c);
            return Ok(());
        }
        if self.motion == 6 {
            // CT: arco tangente al movimento precedente.
            let Some(ld) = self.last_dir else { self.core.line(i, FEED, 1.0, *target); return Ok(()) };
            let d = [e[0] - s[0], e[1] - s[1]];
            let n = [-ld[1], ld[0]];
            let den = 2.0 * (d[0] * n[0] + d[1] * n[1]);
            if den.abs() < 1e-12 { self.core.line(i, FEED, 1.0, *target); return Ok(()); }
            let r = (d[0] * d[0] + d[1] * d[1]) / den;
            let c = [s[0] + n[0] * r, s[1] + n[1] * r];
            self.core.arc(i, r < 0.0, *target, Some(c), None, turns);
            self.set_dir(r < 0.0, *target, c);
            return Ok(());
        }
        let cw = self.motion == 2;
        if w.contains_key("CR") { let r = self.num(w, "CR")?.unwrap_or(0.0) * u; self.core.arc(i, cw, *target, None, Some(r), turns); self.last_dir = None; return Ok(()); }
        let ls = match self.core.modal.plane { 17 => ["I", "J"], 18 => ["K", "I"], _ => ["J", "K"] };
        let mut c: Option<[f64; 2]> = None;
        if w.contains_key(ls[0]) || w.contains_key(ls[1]) {
            let mut cc = s;
            for k in 0..2 {
                let Some(x) = w.get(ls[k]) else { continue };
                let v = self.ev(Some(&x.value))?.unwrap_or(0.0) * u;
                cc[k] = if x.abs == Some(true) { v } else { s[k] + v };
            }
            c = Some(cc);
        }
        if w.contains_key("AR") {
            let ar = self.num(w, "AR")?.unwrap_or(0.0) * DEG;
            match c {
                None => {
                    // Ampiezza e punto finale: centro sulla perpendicolare della corda.
                    let d = (e[0] - s[0]).hypot(e[1] - s[1]);
                    if d < 1e-9 { return Ok(()); }
                    let r = d / 2.0 / (ar / 2.0).sin();
                    let h = js::max(&[0.0, r * r - d * d / 4.0]).sqrt() * (if ar > std::f64::consts::PI { -1.0 } else { 1.0 }) * (if cw { -1.0 } else { 1.0 });
                    c = Some([(s[0] + e[0]) / 2.0 - (e[1] - s[1]) / d * h, (s[1] + e[1]) / 2.0 + (e[0] - s[0]) / d * h]);
                }
                Some(c) if !["X", "Y", "Z"].iter().any(|l| w.contains_key(*l)) => {
                    // Centro e ampiezza: punto finale calcolato.
                    let a0 = (s[1] - c[1]).atan2(s[0] - c[0]) + if cw { -ar } else { ar };
                    let r = (s[0] - c[0]).hypot(s[1] - c[1]);
                    target[ui] = c[0] + r * a0.cos();
                    target[vi] = c[1] + r * a0.sin();
                }
                _ => {}
            }
        }
        let Some(c) = c else { self.core.warn(&format!("arc{i}"), i, tr("Arco senza centro né raggio: ignorato")); return Ok(()) };
        self.core.arc(i, cw, *target, Some(c), None, turns);
        self.set_dir(cw, *target, c);
        Ok(())
    }
    fn set_dir(&mut self, cw: bool, end: [f64; 3], c: [f64; 2]) {
        let [ui, vi, _] = plane_axes(self.core.modal.plane);
        let (ru, rv) = (end[ui] - c[0], end[vi] - c[1]);
        let l = ru.hypot(rv);
        let l = if l == 0.0 || l.is_nan() { 1.0 } else { l };
        self.last_dir = Some(if cw { [rv / l, -ru / l] } else { [-rv / l, ru / l] });
    }

    /// Frame programmabile: assoluto (sostituisce tutto il frame) o additivo (A…), composto nell'ordine scritto.
    fn frame_op(&mut self, k: &str, w: &HashMap<String, Word>) -> R<()> {
        let v = |l: &str| -> R<Option<f64>> { match w.get(l) { Some(x) => Ok(Some(self.ev(Some(&x.value))?.unwrap_or(0.0))), None => Ok(None) } };
        let additive = re!(r"^A(?:TRANS|ROT|SCALE|MIRROR)$").is_match(k);
        let base = if additive { self.frame } else { IDENTITY };
        let op = if additive { &k[1..] } else { k };
        let (u, z) = (self.unit(), [0.0; 3]);
        let f = match op {
            "TRANS" => compose(&base, &translate(v("X")?.unwrap_or(0.0) * u, v("Y")?.unwrap_or(0.0) * u, v("Z")?.unwrap_or(0.0) * u)),
            "ROT" => match v("RPL")? {
                Some(rpl) => compose(&base, &rotation(plane_axes(self.core.modal.plane)[2], rpl, z)),
                None => { let (rz, ry, rx) = (v("Z")?.unwrap_or(0.0), v("Y")?.unwrap_or(0.0), v("X")?.unwrap_or(0.0)); compose(&base, &compose(&rotation(2, rz, z), &compose(&rotation(1, ry, z), &rotation(0, rx, z)))) }
            },
            "SCALE" => compose(&base, &scale(v("X")?.unwrap_or(1.0), v("Y")?.unwrap_or(1.0), v("Z")?.unwrap_or(1.0), z)),
            _ => { let s = |l: &str| if w.contains_key(l) { -1.0 } else { 1.0 }; compose(&base, &scale(s("X"), s("Y"), s("Z"), z)) }
        };
        self.frame = f;
        self.apply_frame();
        Ok(())
    }

    /// Cicli: foratura CYCLE81…89, schemi HOLES1/HOLES2, piano inclinato CYCLE800.
    fn cycle_call(&mut self, c: &Call, i: usize) -> R<()> {
        let mut a: Vec<Value> = Vec::with_capacity(c.args.len());
        for x in &c.args { a.push(self.ev(x.as_ref())?); }
        let n = |k: usize, d: f64| a.get(k).copied().flatten().unwrap_or(d);
        let truthy = |k: usize| a.get(k).copied().flatten().is_some_and(|v| v != 0.0 && !v.is_nan());
        let u = self.unit();
        let name = c.name.as_str();
        if re!(r"^CYCLE8[1-9]$|^CYCLE840$").is_match(name) {
            // CYCLE8x(RTP, RFP, SDIS, DP, DPR, …): ritorno, riferimento, distanza di sicurezza, fondo assoluto o relativo.
            let (rtp, rfp, sdis) = (n(0, 0.0) * u, n(1, 0.0) * u, n(2, 0.0).abs() * u);
            let dp = a.get(3).copied().flatten();
            let depth = match dp { Some(dp) if !truthy(4) => dp * u, _ => rfp - n(4, 0.0).abs() * u };
            let mut code = match name { "CYCLE81" => 81.0, "CYCLE82" => 82.0, "CYCLE83" => 83.0, "CYCLE84" | "CYCLE840" => 84.0, "CYCLE85" => 85.0, "CYCLE86" => 86.0, "CYCLE87" | "CYCLE88" => 88.0, _ => 89.0 };
            let (mut q, mut p) = (0.0, 0.0);
            if [82.0, 89.0, 86.0, 88.0, 85.0].contains(&code) { p = n(5, 0.0); }
            if code == 83.0 {
                // FDEP / FDPR prima passata, VARI = 1 scarico completo (G83), 0 rompitruciolo (G73).
                // Il passo del ciclo parte dal piano R (RFP + SDIS): la prima passata arriva alla quota FDEP.
                let first = match a.get(5).copied().flatten() { Some(fdep) if !truthy(6) => rfp - fdep * u, _ => n(6, 0.0).abs() * u };
                q = if first > 0.0 { first + sdis } else { (depth - rfp - sdis).abs() };
                code = if n(11, 0.0) == 1.0 { 83.0 } else { 73.0 };
                p = n(8, 0.0);
            }
            // Maschiatura: avanzamento = passo per giri. CYCLE84(…, DTB, SDAC, MPIT, PIT, POSS, SST), CYCLE840(…, DTB, SDR,
            // SDAC, ENC, MPIT, PIT) con i giri di S.
            let (keep_feed, keep_mode) = (self.core.feed, self.core.feed_mode);
            if code == 84.0 {
                let (mpit, pit, sst) = if name == "CYCLE84" { (n(7, 0.0), n(8, 0.0), n(10, 0.0)) } else { (n(9, 0.0), n(10, 0.0), 0.0) };
                let pitch = if pit != 0.0 { pit.abs() * u } else { metric_pitch(mpit.abs()) };
                let tap = pitch * if sst > 0.0 { sst } else { self.core.modal.spindle };
                if tap > 0.0 { (self.core.feed, self.core.feed_mode) = (tap, 94); }
            }
            let (x, y) = (self.core.ppos[0], self.core.ppos[1]);
            self.core.hole(i, code, Hole { x, y, r: rfp + sdis, z: depth, back: rtp, q, p });
            (self.core.feed, self.core.feed_mode) = (keep_feed, keep_mode);
            return Ok(());
        }
        if name == "HOLES1" || name == "HOLES2" {
            // Uno schema modale (MCALL HOLES1) non è un ciclo: richiamerebbe se stesso.
            let Some(cycle) = self.mcall.clone().filter(|c| !c.name.starts_with("HOLES")) else { self.core.warn(&format!("holes{i}"), i, &trf!("{} senza MCALL di un ciclo: schema ignorato", name)); return Ok(()) };
            let mut pts = Vec::new();
            let cnt = js::round(n(5, 0.0));
            let cnt_i = self.core.repeats(i, cnt);
            if name == "HOLES1" {
                // HOLES1(SPCA, SPCO, STA1, FDIS, DBH, NUM): fori in linea.
                let (x0, y0, sta, fdis, dbh) = (n(0, 0.0) * u, n(1, 0.0) * u, n(2, 0.0), n(3, 0.0) * u, n(4, 0.0) * u);
                for k in 0..cnt_i { let d = fdis + k as f64 * dbh; pts.push([x0 + d * (sta * DEG).cos(), y0 + d * (sta * DEG).sin()]); }
            } else {
                // HOLES2(CPA, CPO, RAD, STA1, INDA, NUM): fori su cerchio (INDA = 0: passo 360°/NUM).
                let (cx, cy, rad, sta, inda) = (n(0, 0.0) * u, n(1, 0.0) * u, n(2, 0.0) * u, n(3, 0.0), n(4, 0.0));
                let step = if inda == 0.0 || inda.is_nan() { 360.0 / js::max(&[cnt, 1.0]) } else { inda };
                for k in 0..cnt_i { let ang = (sta + k as f64 * step) * DEG; pts.push([cx + rad * ang.cos(), cy + rad * ang.sin()]); }
            }
            for [x, y] in pts { if self.core.ended { break; } self.core.line(i, RAPID, 0.0, [x, y, f64::NAN]); self.cycle_call(&cycle, i)?; }
            return Ok(());
        }
        if name == "CYCLE800" {
            // CYCLE800(_FR, _TC, _ST, _MODE, _X0, _Y0, _Z0, _A, _B, _C, _X1, _Y1, _Z1, _DIR …): rotazione asse per asse X, Y, Z.
            let [x0, y0, z0, ra, rb, rc, x1, y1, z1] = [4, 5, 6, 7, 8, 9, 10, 11, 12].map(|k| n(k, 0.0));
            let mode = js::round(n(3, 57.0));
            if mode != 57.0 && mode != 0.0 { self.core.warn("cycle800", i, &trf!("CYCLE800 modo {}: simulata la rotazione asse per asse (X, Y, Z)", js::fmt(mode))); }
            let zero = ra.abs() + rb.abs() + rc.abs() + x0.abs() + y0.abs() + z0.abs() < 1e-12;
            let z = [0.0; 3];
            self.tilt = if zero { None } else { Some(compose(&translate(x0 * u, y0 * u, z0 * u), &compose(&rotation(0, ra, z), &compose(&rotation(1, rb, z), &compose(&rotation(2, rc, z), &translate(x1 * u, y1 * u, z1 * u)))))) };
            self.apply_frame();
            // _DIR: 1 / -1 sceglie la soluzione positiva o negativa, 0 nessun posizionamento degli assi.
            let dir = js::round(n(13, 1.0));
            match self.tilt {
                Some(t) => { if dir != 0.0 && !self.core.align_tool(i, [t.m[2], t.m[5], t.m[8]], self.rotary, dir < 0.0) { self.core.warn("cycle800r", i, tr("CYCLE800: macchina senza gli assi rotativi che servono, utensile non orientato")); } }
                None => self.core.reset_rotary(i),
            }
            return Ok(());
        }
        if ["SETAL", "STOPRE", "WAITM", "G4"].contains(&name) { return Ok(()); }
        if re!(r"^(?:POCKET|SLOT|LONGHOLE|CYCLE6|CYCLE7|CYCLE9|CYCLE899|CYCLE60|CYCLE76|CYCLE77|CYCLE79|CYCLE80|CYCLE70)").is_match(name) {
            self.core.warn(&format!("cyc{name}"), i, &trf!("{}: ciclo di fresatura non simulato", name));
            return Ok(());
        }
        if self.by_name.contains_key(name) { self.call_sub(name, 1, i); return Ok(()); }
        self.core.warn(&format!("call{name}"), i, &trf!("{}(…) non simulato", name));
        Ok(())
    }
}

/// Passo grosso di una filettatura metrica M`size` (MPIT: M3…M48); 0 se la misura non è unificata.
// shortcut: PIT è letto nelle unità del programma; i passi in filetti per pollice dei controlli nuovi no, da aggiungere se
// arrivano programmi che li usano.
fn metric_pitch(size: f64) -> f64 {
    const COARSE: [(f64, f64); 21] = [(3.0, 0.5), (4.0, 0.7), (5.0, 0.8), (6.0, 1.0), (8.0, 1.25), (10.0, 1.5), (12.0, 1.75), (14.0, 2.0), (16.0, 2.0), (18.0, 2.5), (20.0, 2.5),
        (22.0, 2.5), (24.0, 3.0), (27.0, 3.0), (30.0, 3.5), (33.0, 3.5), (36.0, 4.0), (39.0, 4.0), (42.0, 4.5), (45.0, 4.5), (48.0, 5.0)];
    COARSE.iter().find(|(d, _)| *d == size).map_or(0.0, |(_, p)| *p)
}

fn circumcentre(a: [f64; 2], b: [f64; 2], c: [f64; 2]) -> Option<[f64; 2]> {
    let d = 2.0 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]));
    if d.abs() < 1e-12 { return None; }
    let (a2, b2, c2) = (a[0].powi(2) + a[1].powi(2), b[0].powi(2) + b[1].powi(2), c[0].powi(2) + c[1].powi(2));
    Some([(a2 * (b[1] - c[1]) + b2 * (c[1] - a[1]) + c2 * (a[1] - b[1])) / d, (a2 * (c[0] - b[0]) + b2 * (a[0] - c[0]) + c2 * (b[0] - a[0])) / d])
}

#[cfg(test)]
mod tests {
    use super::address_number;
    use crate::gcode::{parse_program, FEED};

    /// Conteggi enormi, passi minuscoli e schemi che richiamano se stessi: la lettura finisce, con un avviso.
    #[test]
    fn absurd_repeats_end() {
        let warned = |text: &str, name: &str| {
            let p = parse_program(text, name, Default::default());
            assert!(p.moves.len() <= crate::nc::core::MAX_MOVES, "{text}");
            p.warnings.iter().any(|w| w.message.starts_with("Troppe ripetizioni"))
        };
        let siemens = |s: &str| format!("T1 M6\nG17 G90 G54\nS500 M3 F300\nG0 X0 Y0 Z10\n{s}\nX5\nM30\n");
        assert!(!warned(&siemens("MCALL HOLES1(0,0,0,0,10,2)"), "p.mpf"));
        assert!(warned(&siemens("MCALL CYCLE81(10,0,2,-5)\nHOLES2(0,0,20,0,0,1000000000000)"), "p.mpf"));
        let iso = |s: &str| format!("T1 M6\nG90 G54 G0 X0 Y0 Z10. S500 M3\n{s}\nG80\nM30\n");
        assert!(warned(&iso("G91 G81 X1. Z-2. R-1. F100 K999999999"), "p.nc"));
        warned(&iso("G13 I1. K50. Q0.0000001 F100"), "p.nc");
        let klartext = |s: &str| format!("0 BEGIN PGM A MM\n1 TOOL CALL 1 Z S500 F300\n2 L X+0 Y+0 Z+10 R0 FMAX M3\n{s}\n9 END PGM A MM\n");
        assert!(warned(&klartext("3 CALL LBL 1 REP 999999999999\n4 M30\n5 LBL 1\n6 L X+1 FMAX\n7 LBL 0"), "p.h"));
        assert!(warned(&klartext("3 PATTERN DEF PAT1 (X+0 Y+0 D1 NUM90000 D1 NUM90000 ROT+0 Z+0)"), "p.h"));
        assert!(warned(&klartext(&format!("3 PATTERN DEF {}", "ROW1 (X+0 Y+0 D1 NUM99999 ROT+0 Z+0) ".repeat(50))), "p.h"));
        warned(&klartext("3 PATTERN DEF PAT1 (X+0 Y+0 D1 NUM0 D1 NUM999999999999 ROT+0 Z+0)"), "p.h");
        warned(&klartext(&format!("3 CYCL DEF 252 TASCA CIRCOLARE ~\n Q223={} ~\n Q201=-5 ~\n Q202=5 ~\n Q207=500 ~\n Q206=100\n4 CYCL CALL M3", "9".repeat(400))), "p.h");
        // Le ripetizioni non contano come annidamento: qui 31 passate, ognuna con il suo sottoprogramma.
        let p = parse_program(&klartext("3 CALL LBL 1 REP 30\n4 M30\n5 LBL 1\n6 CALL LBL 2\n7 LBL 0\n8 LBL 2\n9 L IX+1 FMAX\n10 LBL 0"), "p.h", Default::default());
        assert_eq!(p.moves.last().unwrap().x1, 31.0, "{:?}", p.warnings);
    }

    /// Maschiatura Siemens e Heidenhain: l'avanzamento è passo per giri, poi torna quello di prima.
    #[test]
    fn tapping_feed_is_pitch_times_speed() {
        let feeds = |text: &str, name: &str| { let mut f: Vec<f64> = parse_program(text, name, Default::default()).moves.iter().filter(|m| m.kind == FEED).map(|m| m.feed.round()).collect(); f.dedup(); f };
        let siemens = |cycle: &str| feeds(&format!("T1 M6\nG17 G90 G54\nS500 M3 F300\nG0 X0 Y0 Z10\n{cycle}\nG1 X20\n"), "p.mpf");
        assert_eq!(siemens("CYCLE84(10,0,2,-15,,0.5,3,,1.25,0,400,400)"), [500.0, 300.0]);
        assert_eq!(siemens("CYCLE84(10,0,2,-15,,0.5,3,8,,0)"), [625.0, 300.0]);
        assert_eq!(siemens("CYCLE840(10,0,2,-15,,0,4,3,0,,1.5)"), [750.0, 300.0]);
        let klartext = "0 BEGIN PGM A MM\n1 TOOL CALL 1 Z S500 F300\n2 L X+0 Y+0 Z+10 R0 FMAX M3\n3 CYCL DEF 207 MASCHIATURA RIG. ~\n Q200=2 ~\n Q201=-15 ~\n Q239=+1.25 ~\n Q203=+0 ~\n Q204=10\n4 CYCL CALL\n5 L X+20 F300\n6 END PGM A MM\n";
        assert_eq!(feeds(klartext, "a.h"), [625.0, 300.0]);
    }

    #[test]
    fn address_number_backtracks_like_javascript() {
        assert_eq!(address_number("X10 Y2"), Some((3, 'X', "10".into())));
        assert_eq!(address_number("X10ABC"), Some((2, 'X', "1".into())));
        assert_eq!(address_number("X1.A"), Some((2, 'X', "1".into())));
        assert_eq!(address_number("M3S1"), None);
        assert_eq!(address_number("x -.25B"), Some((5, 'X', "-.2".into())));
    }
}
