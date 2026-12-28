//! Le regole numeriche di JavaScript che la prima versione dava per scontate: i numeri devono restare gli stessi (`tests/golden.rs`).

/// `Math.round`: metà verso +∞ (−2,5 → −2).
pub fn round(x: f64) -> f64 {
    let r = (x + 0.5).floor();
    // Come in JS, i valori già interi grandi restano tali (x + 0,5 può arrotondare in f64).
    if x.fract() == 0.0 { x } else { r }
}

/// `Math.sign`: 0 resta 0 (f64::signum dà 1).
pub fn sign(x: f64) -> f64 {
    if x > 0.0 { 1.0 } else if x < 0.0 { -1.0 } else { x }
}

/// `Math.max(...v)` con NaN contagioso.
/// `Math.hypot` come in V8 (scalatura sul massimo e somma di Kahan): i confronti al limite di una tolleranza
/// (Douglas–Peucker del piano dei tagli) danno lo stesso esito dell'originale.
pub fn hypot(v: &[f64]) -> f64 {
    let max = v.iter().fold(0.0f64, |m, x| if x.is_infinite() { f64::INFINITY } else if x.is_nan() || m.is_nan() { f64::NAN } else { m.max(x.abs()) });
    if max == 0.0 || !max.is_finite() { return max; }
    let (mut sum, mut compensation) = (0.0, 0.0);
    for x in v {
        let n = x.abs() / max;
        let summand = n * n - compensation;
        let preliminary = sum + summand;
        compensation = (preliminary - sum) - summand;
        sum = preliminary;
    }
    sum.sqrt() * max
}

pub fn max(v: &[f64]) -> f64 {
    v.iter().fold(f64::NEG_INFINITY, |a, &b| if a.is_nan() || b.is_nan() { f64::NAN } else { a.max(b) })
}
pub fn min(v: &[f64]) -> f64 {
    v.iter().fold(f64::INFINITY, |a, &b| if a.is_nan() || b.is_nan() { f64::NAN } else { a.min(b) })
}

/// `ToInt32` degli operatori bit.
pub fn int32(x: f64) -> i32 {
    if !x.is_finite() { return 0; }
    (x.trunc().rem_euclid(4294967296.0) as u64 as u32) as i32
}

/// `parseFloat`: il prefisso numerico del testo (NaN se non c'è).
pub fn parse_float(s: &str) -> f64 {
    let t = s.trim_start();
    let b = t.as_bytes();
    let mut i = 0;
    if i < b.len() && (b[i] == b'+' || b[i] == b'-') { i += 1; }
    if t[i..].starts_with("Infinity") { return if b.first() == Some(&b'-') { f64::NEG_INFINITY } else { f64::INFINITY }; }
    let digits = |i: &mut usize| { let s = *i; while *i < b.len() && b[*i].is_ascii_digit() { *i += 1; } *i > s };
    let mut any = digits(&mut i);
    if i < b.len() && b[i] == b'.' { let save = i; i += 1; if digits(&mut i) { any = true; } else if !any { i = save; } }
    if !any { return f64::NAN; }
    if i < b.len() && (b[i] == b'e' || b[i] == b'E') {
        let mut j = i + 1;
        if j < b.len() && (b[j] == b'+' || b[j] == b'-') { j += 1; }
        if digits(&mut j) { i = j; }
    }
    t[..i].parse().unwrap_or(f64::NAN)
}

/// `Number(s)` / `+s` per i testi già riconosciuti come numero dalle espressioni regolari.
pub fn num(s: &str) -> f64 {
    let t = s.trim();
    if t.is_empty() { return 0.0; }
    t.parse().unwrap_or(f64::NAN)
}

/// `String(n)` per i numeri che l'app stampa (etichette, avvisi).
pub fn fmt(n: f64) -> String {
    if n == 0.0 { return "0".into(); }
    if n.is_nan() { return "NaN".into(); }
    if n.is_infinite() { return if n > 0.0 { "Infinity".into() } else { "-Infinity".into() }; }
    format!("{n}")
}

/// `n.toFixed(d)`.
pub fn fixed(n: f64, d: usize) -> String {
    if !n.is_finite() { return fmt(n); }
    // Rust arrotonda i casi esattamente a metà al pari, JavaScript lontano da zero: si guarda l'espansione esatta.
    let long = format!("{:.*}", d + 30, n.abs());
    let (head, tail) = long.split_at(long.len() - 30);
    let mut s = if tail.starts_with('5') && tail[1..].bytes().all(|b| b == b'0') {
        let mut digits: Vec<u8> = head.trim_end_matches('.').bytes().collect();
        let mut k = digits.len();
        loop {
            if k == 0 { digits.insert(0, b'1'); break; }
            k -= 1;
            match digits[k] { b'.' => continue, b'9' => digits[k] = b'0', _ => { digits[k] += 1; break; } }
        }
        String::from_utf8(digits).unwrap()
    } else { format!("{:.d$}", n.abs()) };
    // −0 dà "0", ogni altro negativo tiene il segno anche se arrotonda a zero (−0.04 → "-0.0").
    if n < 0.0 { s.insert(0, '-'); }
    s
}

/// `n.toLocaleString()` per interi: separatore delle migliaia della lingua, da 10.000 in su (le regole CLDR per l'italiano).
pub fn it_int(n: u64) -> String {
    let s = n.to_string();
    if n < 10_000 { return s; }
    let (mut out, sep) = (String::new(), crate::i18n::separators().1);
    for (k, c) in s.chars().enumerate() {
        if k > 0 && (s.len() - k) % 3 == 0 { out.push(sep); }
        out.push(c);
    }
    out
}

#[cfg(test)]
mod tests {
    #[test]
    fn javascript_numbers() {
        assert_eq!(super::round(-2.5), -2.0);
        assert_eq!(super::round(2.5), 3.0);
        assert_eq!(super::parse_float("12.5mm"), 12.5);
        assert_eq!(super::parse_float(".5"), 0.5);
        assert!(super::parse_float("x").is_nan());
        assert_eq!(super::fmt(10.0), "10");
        assert_eq!(super::fmt(0.1 + 0.2), "0.30000000000000004");
        assert_eq!(super::int32(-1.0) & 3, 3);
        assert_eq!(super::it_int(4_000_000), "4.000.000");
    }
}

/// `s.slice(0, max)` di JavaScript (unità UTF-16).
pub fn slice(s: &str, max: usize) -> String {
    if s.len() <= max { return s.to_string(); }
    String::from_utf16_lossy(&s.encode_utf16().take(max).collect::<Vec<_>>())
}
/// `s.length` di JavaScript (unità UTF-16).
pub fn len(s: &str) -> usize { s.encode_utf16().count() }
/// Valore «vero» di JavaScript per un dato JSON.
pub fn truthy(v: &serde_json::Value) -> bool {
    use serde_json::Value;
    match v { Value::Null => false, Value::Bool(b) => *b, Value::Number(n) => n.as_f64().is_some_and(|x| x != 0.0 && !x.is_nan()), Value::String(s) => !s.is_empty(), _ => true }
}

/// Identificatore casuale per librerie, utensili, macchine e modelli (UUID versione 4).
pub fn uid() -> String {
    use std::hash::{BuildHasher, Hasher};
    use std::sync::atomic::{AtomicU64, Ordering};
    static N: AtomicU64 = AtomicU64::new(0);
    // shortcut: casualità da RandomState (SipHash con chiave casuale), non crittografica; basta per id locali.
    let word = || { let mut h = std::collections::hash_map::RandomState::new().build_hasher(); h.write_u64(N.fetch_add(1, Ordering::Relaxed)); h.finish() };
    let (a, b) = (word(), word());
    let b = (b & 0x3fff_ffff_ffff_ffff) | 0x8000_0000_0000_0000;
    format!("{:08x}-{:04x}-4{:03x}-{:04x}-{:012x}", a >> 32, (a >> 16) & 0xffff, a & 0x0fff, b >> 48, b & 0xffff_ffff_ffff)
}


/// `Math.cos` / `Math.sin` di V8 (fdlibm), uguali all'ultimo bit: la libm di sistema può differire.
pub fn cos(x: f64) -> f64 { libm::cos(x) }
pub fn sin(x: f64) -> f64 { libm::sin(x) }
#[cfg(test)]
#[test]
fn to_fixed_like_javascript() {
    assert_eq!([fixed(-0.04, 1), fixed(-0.0, 1), fixed(0.25, 1), fixed(-0.25, 1), fixed(2.5, 0), fixed(1.005, 2), fixed(9.95, 1), fixed(99.5, 0)].join(" "), "-0.0 0.0 0.3 -0.3 3 1.00 9.9 100");
}
