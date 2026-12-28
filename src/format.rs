//! Numeri, tempi e lunghezze come la prima versione: it-IT, segno meno tipografico.

use tm_nc::js;

const MINUS: &str = "−";

/// Valore con `d` decimali fissi e segno meno tipografico (quote del DRO e del pannello Info).
pub fn num(v: f64, d: usize) -> String {
    if !v.is_finite() { return "—".into(); }
    format!("{}{}", if v < -5e-7 { MINUS } else { "" }, js::fixed(v.abs(), d))
}

pub fn fmt_time(s: f64) -> String {
    if !s.is_finite() { return "—".into(); }
    let s = js::max(&[0.0, js::round(s)]) as u64;
    let (h, m, sec) = (s / 3600, s / 60 % 60, s % 60);
    if h > 0 { format!("{h}:{m:02}:{sec:02}") } else { format!("{m}:{sec:02}") }
}

/// Come `Intl.NumberFormat` con `maximumFractionDigits: d`: separatori della lingua, quello delle migliaia da 10.000.
fn intl(v: f64, d: usize) -> String {
    let (dot, group) = tm_nc::i18n::separators();
    if v.is_nan() { return "NaN".into(); }
    if v.is_infinite() { return if v > 0.0 { "∞" } else { "-∞" }.into(); }
    // Intl arrotonda la rappresentazione decimale più corta (12500.55 → 12500,6), a metà via dallo zero.
    let short = format!("{}", v.abs());
    let (int, frac) = short.split_once('.').unwrap_or((&short, ""));
    let mut digits: Vec<u8> = format!("{int}{:0<d$}", &frac[..frac.len().min(d)]).into_bytes();
    if frac.as_bytes().get(d).is_some_and(|&c| c >= b'5') {
        let mut k = digits.len();
        loop {
            if k == 0 { digits.insert(0, b'1'); break; }
            k -= 1;
            if digits[k] == b'9' { digits[k] = b'0'; } else { digits[k] += 1; break; }
        }
    }
    let split = digits.len() - d;
    let int = String::from_utf8(digits[..split].to_vec()).unwrap();
    let frac = String::from_utf8(digits[split..].to_vec()).unwrap();
    let frac = frac.trim_end_matches('0');
    let mut out = String::new();
    if v < 0.0 || (v == 0.0 && v.is_sign_negative()) { out.push('-'); }
    for (k, c) in int.chars().enumerate() {
        if int.len() >= 5 && k > 0 && (int.len() - k) % 3 == 0 { out.push(group); }
        out.push(c);
    }
    if !frac.is_empty() { out.push(dot); out.push_str(frac); }
    out
}
pub fn f1(v: f64) -> String { intl(v, 1) }
pub fn f3(v: f64) -> String { intl(v, 3) }
pub fn fmt_len(mm: f64) -> String { if mm >= 1000.0 { format!("{} m", f1(mm / 1000.0)) } else { format!("{} mm", f1(mm)) } }
/// Numero con il separatore della lingua, arrotondato a `d` decimali (tabelle, finestre).
pub fn n(v: f64, d: i32) -> String {
    if !v.is_finite() { return "—".into(); }
    let k = 10f64.powi(d);
    tm_nc::i18n::dec(js::fmt(js::round(v * k) / k))
}
/// Il numero scritto in un campo, con la virgola o il punto per i decimali.
pub fn parse_field(v: &str) -> f64 { parse_with(v, tm_nc::i18n::separators().1) }
/// `group`: le migliaia come le scrive `intl`. Con la virgola «12,000» è dodicimila e «12,5» resta dodici e mezzo.
/// shortcut: con il punto «12.000» resta dodici, perché «1.250» si scrive anche per i decimali.
fn parse_with(v: &str, group: char) -> f64 {
    let v: String = v.trim().chars().map(|c| if c.is_whitespace() { ' ' } else { c }).collect();
    let grouped = |g: char| {
        let int = v.trim_start_matches(['-', '−', '+']).split('.').next().unwrap_or("");
        let mut parts = int.split(g);
        let first = parts.next().unwrap_or("");
        let digits = |s: &str| s.bytes().all(|c| c.is_ascii_digit());
        let rest: Vec<&str> = parts.collect();
        (1..=3).contains(&first.len()) && !first.starts_with('0') && digits(first) && !rest.is_empty() && rest.iter().all(|s| s.len() == 3 && digits(s))
    };
    let v = if group == ',' && grouped(',') { v.replace(',', "") } else if v.contains(' ') && grouped(' ') { v.replace(' ', "") } else { v };
    let x = js::parse_float(&v.replacen(',', ".", 1).replacen('−', "-", 1));
    if x.is_finite() { x } else { f64::NAN }
}
pub fn speed_from_slider(v: f64) -> f64 { js::max(&[1.0, js::round(10f64.powf(v / 100.0 * 3.0))]) }
pub fn slider_from_speed(s: f64) -> f64 { s.log10() / 3.0 * 100.0 }
/// La velocità dopo un clic sul moltiplicatore: la prossima fra 0,5× 1× 3× 10× 40× 100×, poi di nuovo 0,5×.
pub fn next_speed(s: f64) -> f64 { [0.5, 1.0, 3.0, 10.0, 40.0, 100.0].into_iter().find(|&v| v > s + 1e-9).unwrap_or(0.5) }

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn speed_cycle() {
        assert_eq!([0.5, 1.0, 3.0, 10.0, 40.0, 100.0, 2.0].map(next_speed), [1.0, 3.0, 10.0, 40.0, 100.0, 0.5, 3.0]);
    }
    /// Un numero ridigitato come lo mostra l'app torna quello.
    #[test]
    fn thousands_are_not_decimals() {
        let read = |g: char| move |v: &str| parse_with(v, g);
        assert_eq!(["12,000", "1,234,567.5", "-1,250", "12,5", "0,125", "1,2345", "12.5", "1250"].map(read(',')), [12000.0, 1234567.5, -1250.0, 12.5, 0.125, 1.2345, 12.5, 1250.0]);
        assert_eq!(["12\u{202f}000", "12 000", "1,250", "−3,5"].map(read('\u{202f}')), [12000.0, 12000.0, 1.25, -3.5]);
        assert_eq!(["1,250", "1.250", "12,5"].map(read('.')), [1.25, 1.25, 12.5]);
        assert!(read(',')("").is_nan() && read(',')("abc").is_nan());
    }
    #[test]
    fn like_intl_it() {
        // Valori presi da Node (Intl.NumberFormat it-IT).
        let vals = [0.0, -0.0, -0.04, 0.05, 0.25, 1354.0, 12500.0, 12500.55, -12345.6789, 0.0005, 2.5, -2.5, 1000000.25];
        assert_eq!(vals.map(f1).join(" | "), "0 | -0 | -0 | 0,1 | 0,3 | 1354 | 12.500 | 12.500,6 | -12.345,7 | 0 | 2,5 | -2,5 | 1.000.000,3");
        assert_eq!(vals.map(f3).join(" | "), "0 | -0 | -0,04 | 0,05 | 0,25 | 1354 | 12.500 | 12.500,55 | -12.345,679 | 0,001 | 2,5 | -2,5 | 1.000.000,25");
        assert_eq!([0.0, 59.5, 338.0, 3725.4, -3.0].map(fmt_time).join(" | "), "0:00 | 1:00 | 5:38 | 1:02:05 | 0:00");
        assert_eq!(num(-80.0, 3), "−80.000");
    }
}
