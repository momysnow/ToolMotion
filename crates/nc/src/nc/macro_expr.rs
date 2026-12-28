//! Espressioni delle macro (Fanuc Custom Macro B, Haas, Mazak EIA, Okuma User Task, parametri R di Siemens e Q di
//! Heidenhain con lo stesso nucleo): compilate una volta in funzioni, valutate a ogni esecuzione della riga.
//!
//! Regole (manuale Fanuc 0i-MF «Custom macro», Haas Mill «Macros»):
//! - variabile vuota (#0 o mai assegnata) = None: nelle operazioni vale 0, nei confronti EQ/NE è diversa da 0, in un
//!   indirizzo (X#1) la parola viene omessa;
//! - angoli in gradi; ATAN[a]/[b] e ATAN[a,b] = atan2 con risultato 0…360°;
//! - precedenze: funzioni, * / MOD, + -, confronti, AND OR XOR.

use crate::i18n::tr;
use crate::{js, trf};
use regex::Regex;
use std::rc::Rc;

pub type Value = Option<f64>;

pub trait MacroContext {
    fn get(&mut self, n: f64) -> Value;
    /// Variabile di sistema o nominata (Siemens/Heidenhain, ad es. R1, Q5): letta per nome.
    fn named(&mut self, _name: &str) -> Value { None }
}

/// Errore di valutazione (divisione per zero) o di sintassi: il testo è il messaggio per l'utente.
pub type Expr = Rc<dyn Fn(&mut dyn MacroContext) -> Result<Value, String>>;

const DEG: f64 = std::f64::consts::PI / 180.0;
fn num(v: Value) -> f64 { v.unwrap_or(0.0) }
fn atan360(y: f64, x: f64) -> f64 { let a = y.atan2(x) / DEG; if a < 0.0 { a + 360.0 } else { a } }
fn constant(v: Value) -> Expr { Rc::new(move |_| Ok(v)) }

fn function(name: &str, a: &[f64]) -> Option<f64> {
    let x = a.first().copied().unwrap_or(f64::NAN);
    let b = a.get(1).copied();
    Some(match name {
        "SIN" => (x * DEG).sin(), "COS" => (x * DEG).cos(), "TAN" => (x * DEG).tan(),
        "ASIN" => x.asin() / DEG, "ACOS" => x.acos() / DEG,
        "ATAN" => match b { None => x.atan() / DEG, Some(b) => atan360(x, b) },
        "ATAN2" => x.atan2(b.unwrap_or(1.0)) / DEG,
        "SQRT" | "SQR" => x.sqrt(), "ABS" => x.abs(),
        "ROUND" | "RND" => js::sign(x) * js::round(x.abs()),
        "FIX" | "TRUNC" | "INT" => x.trunc(), "FUP" => if x < 0.0 { x.floor() } else { x.ceil() },
        "LN" => x.ln(), "EXP" => x.exp(), "POW" => x.powf(b.unwrap_or(1.0)), "ADP" => x,
        "BIN" => { let (mut v, mut r, mut k) = (js::int32(x.trunc()), 0.0, 1.0); while v > 0 { r += f64::from(v & 15) * k; v >>= 4; k *= 10.0; } r }
        "BCD" => { let (mut v, mut r, mut k) = (x.trunc(), 0i32, 0u32); if !v.is_finite() { v = 0.0; } while v > 0.0 { r |= js::int32(v % 10.0).wrapping_shl(k); v = (v / 10.0).floor(); k += 4; } f64::from(r) }
        "MAX" | "MAXVAL" => js::max(a), "MIN" | "MINVAL" => js::min(a),
        "POT" | "SQ" => x * x, "NEG" => -x, "FRAC" => x - x.trunc(), "SGN" => js::sign(x), "LOG" => x.log10(),
        _ => return None,
    })
}
fn is_function(name: &str) -> bool { function(name, &[0.0, 0.0]).is_some() }

fn relop(op: &str, a: Value, b: Value) -> bool {
    match op {
        "EQ" | "==" => match (a, b) { (Some(a), Some(b)) => (a - b).abs() < 1e-9, _ => a.is_none() && b.is_none() },
        "NE" | "<>" | "!=" => !relop("EQ", a, b),
        "GT" | ">" => num(a) > num(b), "GE" | ">=" => num(a) >= num(b) - 1e-12,
        "LT" | "<" => num(a) < num(b), "LE" | "<=" => num(a) <= num(b) + 1e-12,
        _ => false,
    }
}

/// Lettore di espressioni su una stringa (posizione condivisa con chi analizza il blocco).
/// `named`: riconosce i nomi di variabile del dialetto (R12, Q5, QL3…) come variabili.
pub struct ExprReader {
    pub src: Vec<char>,
    pub pos: usize,
    named: Option<Regex>,
    /// Riconoscitore dinamico (Siemens: nomi dichiarati con DEF fino a quel punto del programma).
    pub is_var: Option<Box<dyn Fn(&str) -> bool>>,
    open: char,
    close: char,
    depth: usize,
    terms: usize,
}

type R<T> = Result<T, String>;

impl ExprReader {
    pub fn new(src: &str, named: Option<Regex>, brackets: char) -> Self {
        Self { src: src.chars().collect(), pos: 0, named, is_var: None, open: brackets, close: if brackets == '[' { ']' } else { ')' }, depth: 0, terms: 0 }
    }
    pub fn at(&self) -> String { self.src[self.pos.min(self.src.len())..].iter().collect() }
    pub fn ch(&self, k: usize) -> Option<char> { self.src.get(k).copied() }
    fn ws(&mut self) { while matches!(self.ch(self.pos), Some(' ' | '\t')) { self.pos += 1; } }
    pub fn peek(&mut self) -> Option<char> { self.ws(); self.ch(self.pos) }
    fn word(&mut self) -> Option<String> {
        self.ws();
        let s = &self.src[self.pos.min(self.src.len())..];
        if !s.first().is_some_and(|c| c.is_ascii_alphabetic() || *c == '_' || *c == '$') { return None; }
        Some(s.iter().take_while(|c| c.is_ascii_alphanumeric() || **c == '_' || **c == '$').collect())
    }
    fn take(&mut self, s: &str) -> bool {
        self.ws();
        let n = s.chars().count();
        if self.pos + n > self.src.len() { return false; }
        let got: String = self.src[self.pos..self.pos + n].iter().collect();
        if got.to_uppercase() != s.to_uppercase() { return false; }
        // Una parola chiave non deve continuare con lettere (EQ ≠ EQUAL).
        if s.starts_with(|c: char| c.is_ascii_alphabetic()) && self.ch(self.pos + n).is_some_and(|c| c.is_ascii_alphabetic() || c == '_') { return false; }
        self.pos += n;
        true
    }

    /// Espressione completa (livello logico).
    pub fn expr(&mut self) -> R<Expr> {
        let mut left = self.cmp()?;
        loop {
            // Bit a bit sugli interi (Fanuc), logici sui valori non interi.
            if self.take("AND") {
                let (a, b) = (left, self.cmp()?);
                left = Rc::new(move |c| { let (x, y) = (num(a(c)?), num(b(c)?)); Ok(Some(if x.fract() == 0.0 && y.fract() == 0.0 { f64::from(js::int32(x) & js::int32(y)) } else if x != 0.0 && y != 0.0 && !x.is_nan() && !y.is_nan() { 1.0 } else { 0.0 })) });
            } else if self.take("OR") {
                let (a, b) = (left, self.cmp()?);
                left = Rc::new(move |c| { let (x, y) = (num(a(c)?), num(b(c)?)); Ok(Some(if x.fract() == 0.0 && y.fract() == 0.0 { f64::from(js::int32(x) | js::int32(y)) } else if (x != 0.0 && !x.is_nan()) || (y != 0.0 && !y.is_nan()) { 1.0 } else { 0.0 })) });
            } else if self.take("XOR") {
                let (a, b) = (left, self.cmp()?);
                left = Rc::new(move |c| Ok(Some(f64::from(js::int32(num(a(c)?)) ^ js::int32(num(b(c)?))))));
            } else {
                return Ok(left);
            }
        }
    }
    fn cmp(&mut self) -> R<Expr> {
        let left = self.sum()?;
        self.ws();
        for op in ["==", "<>", "!=", ">=", "<=", ">", "<", "EQ", "NE", "GT", "GE", "LT", "LE"] {
            if self.take(op) {
                let right = self.sum()?;
                return Ok(Rc::new(move |c| { let (a, b) = (left(c)?, right(c)?); Ok(Some(if relop(op, a, b) { 1.0 } else { 0.0 })) }));
            }
        }
        Ok(left)
    }
    fn sum(&mut self) -> R<Expr> {
        let mut left = self.term()?;
        loop {
            match self.peek() {
                Some('+') => { self.pos += 1; let (a, b) = (left, self.term()?); left = Rc::new(move |c| Ok(Some(num(a(c)?) + num(b(c)?)))); }
                Some('-') => { self.pos += 1; let (a, b) = (left, self.term()?); left = Rc::new(move |c| Ok(Some(num(a(c)?) - num(b(c)?)))); }
                _ => return Ok(left),
            }
        }
    }
    fn term(&mut self) -> R<Expr> {
        let mut left = self.unary()?;
        loop {
            if self.peek() == Some('*') {
                self.pos += 1; let (a, b) = (left, self.unary()?);
                left = Rc::new(move |c| Ok(Some(num(a(c)?) * num(b(c)?))));
            } else if self.peek() == Some('/') {
                self.pos += 1; let (a, b) = (left, self.unary()?);
                left = Rc::new(move |c| { let d = num(b(c)?); if d == 0.0 { return Err(tr("Divisione per zero nella macro").into()); } Ok(Some(num(a(c)?) / d)) });
            } else if self.take("MOD") {
                let (a, b) = (left, self.unary()?);
                left = Rc::new(move |c| { let (x, y) = (num(a(c)?), num(b(c)?)); Ok(Some(if y != 0.0 && !y.is_nan() { x - (x / y).trunc() * y } else { 0.0 })) });
            } else if self.take("DIV") {
                let (a, b) = (left, self.unary()?);
                left = Rc::new(move |c| { let x = num(a(c)?); let y = num(b(c)?); Ok(Some((x / if y == 0.0 || y.is_nan() { 1.0 } else { y }).trunc())) });
            } else {
                return Ok(left);
            }
        }
    }
    /// Valore di un indirizzo: segno facoltativo e un termine (numero, #variabile, [espressione], funzione).
    pub fn unary(&mut self) -> R<Expr> { self.nested(Self::unary_inner) }
    /// Un termine: oltre 64 livelli (Fanuc ne ammette 5) o 1000 termini nel blocco il file è guasto, e la ricorsione di
    /// lettura, calcolo e rilascio (`1+1+1…` è annidato a sinistra) finirebbe lo stack.
    fn nested(&mut self, read: fn(&mut Self) -> R<Expr>) -> R<Expr> {
        self.terms += 1;
        if self.depth >= 64 || self.terms > 1000 { return Err(tr("Espressione troppo lunga o con troppe parentesi").into()); }
        self.depth += 1;
        let e = read(self);
        self.depth -= 1;
        e
    }
    fn unary_inner(&mut self) -> R<Expr> {
        match self.peek() {
            Some('-') => { self.pos += 1; let a = self.unary()?; return Ok(Rc::new(move |c| Ok(a(c)?.map(|v| -v)))); }
            Some('+') => { self.pos += 1; return self.unary(); }
            _ => {}
        }
        if self.take("NOT") { let a = self.unary()?; return Ok(Rc::new(move |c| Ok(Some(if num(a(c)?) != 0.0 { 0.0 } else { 1.0 })))); }
        self.primary()
    }
    pub fn primary(&mut self) -> R<Expr> {
        let ch = self.peek();
        if ch == Some(self.open) {
            self.pos += 1;
            let e = self.expr()?;
            if self.peek() != Some(self.close) { return Err(trf!("Manca {}", self.close)); }
            self.pos += 1;
            return Ok(e);
        }
        if ch == Some('#') {
            self.pos += 1;
            let index = self.var_index()?;
            return Ok(Rc::new(move |c| { let n = js::round(index(c)?.unwrap_or(0.0)); Ok(c.get(n)) }));
        }
        if let Some(n) = self.number(false) { return Ok(constant(Some(n))); }
        if let Some(w) = self.word() {
            let up = w.to_uppercase();
            let n = w.chars().count();
            if is_function(&up) && self.ch(self.pos + n).is_some() {
                let save = self.pos;
                self.pos += n;
                if self.peek() == Some(self.open) {
                    self.pos += 1;
                    let mut args = vec![self.expr()?];
                    while self.peek() == Some(',') { self.pos += 1; args.push(self.expr()?); }
                    if self.peek() != Some(self.close) { return Err(trf!("Manca {}", self.close)); }
                    self.pos += 1;
                    // Forma Fanuc ATAN[a]/[b].
                    if up == "ATAN" && args.len() == 1 && self.peek() == Some('/') {
                        let save2 = self.pos;
                        self.pos += 1;
                        if self.peek() == Some(self.open) { args.push(self.primary()?) } else { self.pos = save2 }
                    }
                    return Ok(Rc::new(move |c| {
                        let mut v = Vec::with_capacity(args.len());
                        for a in &args { v.push(num(a(c)?)); }
                        Ok(function(&up, &v))
                    }));
                }
                self.pos = save;
            }
            if self.named.as_ref().is_some_and(|r| r.is_match(&w)) || self.is_var.as_ref().is_some_and(|f| f(&w)) {
                self.pos += n;
                return Ok(Rc::new(move |c| Ok(c.named(&up))));
            }
            match up.as_str() {
                "TRUE" => { self.pos += n; return Ok(constant(Some(1.0))); }
                "FALSE" => { self.pos += n; return Ok(constant(Some(0.0))); }
                "PI" => { self.pos += n; return Ok(constant(Some(std::f64::consts::PI))); }
                _ => {}
            }
        }
        let near: String = self.src[self.pos.min(self.src.len())..].iter().take(12).collect();
        Err(trf!("Espressione non valida vicino a «{}»", near))
    }
    /// Indice di variabile dopo '#': numero, [espressione] o un'altra variabile (#[#1]).
    pub fn var_index(&mut self) -> R<Expr> { self.nested(Self::var_index_inner) }
    fn var_index_inner(&mut self) -> R<Expr> {
        let ch = self.peek();
        if ch == Some(self.open) || ch == Some('#') {
            let e: Expr = if ch == Some('#') {
                self.pos += 1;
                let i = self.var_index()?;
                Rc::new(move |c| { let n = js::round(num(i(c)?)); Ok(c.get(n)) })
            } else {
                self.primary()?
            };
            return Ok(Rc::new(move |c| Ok(Some(js::round(num(e(c)?))))));
        }
        match self.number(true) {
            Some(n) => Ok(constant(Some(n))),
            None => Err(tr("Numero di variabile mancante dopo #").into()),
        }
    }
    /// Numero letterale (con punto decimale facoltativo, niente esponente: E è un indirizzo).
    pub fn number(&mut self, integer: bool) -> Option<f64> {
        self.ws();
        let s = &self.src[self.pos.min(self.src.len())..];
        let mut i = s.iter().take_while(|c| c.is_ascii_digit()).count();
        if !integer {
            if i > 0 && s.get(i) == Some(&'.') { i += 1; i += s[i..].iter().take_while(|c| c.is_ascii_digit()).count(); }
            else if i == 0 && s.first() == Some(&'.') && s.get(1).is_some_and(|c| c.is_ascii_digit()) { i = 1 + s[1..].iter().take_while(|c| c.is_ascii_digit()).count(); }
        }
        if i == 0 { return None; }
        let t: String = s[..i].iter().collect();
        self.pos += i;
        Some(js::parse_float(&t))
    }
}

/// Compila un'espressione completa (tutto il testo).
pub fn compile_expr(src: &str, named: Option<Regex>, brackets: char) -> R<Expr> {
    let mut r = ExprReader::new(src, named, brackets);
    let e = r.expr()?;
    if r.peek().is_some() {
        let near: String = r.src[r.pos..].iter().take(12).collect();
        return Err(trf!("Testo inatteso «{}»", near));
    }
    Ok(e)
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Vars;
    impl MacroContext for Vars { fn get(&mut self, n: f64) -> Value { if n == 1.0 { Some(3.0) } else { None } } }
    fn eval(s: &str) -> Value { compile_expr(s, None, '[').unwrap()(&mut Vars).unwrap() }
    #[test]
    fn fanuc_macro_rules() {
        assert_eq!(eval("1+2*3"), Some(7.0));
        assert_eq!(eval("[#1 GT 2] AND [#2 EQ #0]"), Some(1.0));
        assert_eq!(eval("ATAN[1]/[-1]"), Some(135.0));
        assert_eq!(eval("-#2"), None);
        assert_eq!(eval("7 MOD 3"), Some(1.0));
        assert!(compile_expr("1/0", None, '[').unwrap()(&mut Vars).is_err());
    }
    /// Righe guaste: un errore o un valore, non la chiusura dell'app né un ciclo senza fine.
    #[test]
    fn broken_expressions_end() {
        for s in ["[".repeat(100_000), "-".repeat(100_000), "#".repeat(100_000), format!("1{}", "+1".repeat(100_000))] { assert!(compile_expr(&s, None, '[').is_err()); }
        assert_eq!(eval(&format!("{}7{}", "[".repeat(30), "]".repeat(30))), Some(7.0));
        assert_eq!(eval(&format!("1{}", "+1".repeat(900))), Some(901.0));
        assert_eq!(eval("BCD[EXP[1000]]"), Some(0.0));
        assert_eq!(eval("BCD[25]"), Some(37.0));
    }
}
