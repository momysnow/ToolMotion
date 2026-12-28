//! Lingue dell'interfaccia. La chiave è il testo italiano scritto nel codice; le altre lingue stanno in `i18n/*.json`.
//! `tr("Apri")` per un testo, `trf!("Riga {} di {}", a, b)` con valori, `tk!("Morsa")` per le tabelle fisse, che si
//! traducono con `tr` quando si mostrano. Una parola con due sensi ha il contesto dopo `##`: `tr("Fine##chiudi")`.

use std::collections::HashMap;
use std::fmt::Display;
use std::sync::LazyLock;
use std::sync::atomic::{AtomicU8, Ordering::Relaxed};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lang { En, It, De, Fr, Es, Pt, Zh }
use Lang::*;

/// Le lingue con il codice salvato nelle preferenze e il nome scritto nella lingua stessa.
pub const LANGS: [(Lang, &str, &str); 7] =
    [(En, "en", "English"), (It, "it", "Italiano"), (De, "de", "Deutsch"), (Fr, "fr", "Français"), (Es, "es", "Español"), (Pt, "pt", "Português"), (Zh, "zh", "简体中文")];

/// L'italiano è la lingua dei test e di chi usa solo la libreria; l'app imposta la sua all'avvio.
static LANG: AtomicU8 = AtomicU8::new(It as u8);

pub fn lang() -> Lang { LANGS[LANG.load(Relaxed) as usize].0 }
pub fn set_lang(l: Lang) { LANG.store(l as u8, Relaxed); }
pub fn from_code(code: &str) -> Option<Lang> { LANGS.iter().find(|l| l.1 == code).map(|l| l.0) }

type Table = HashMap<String, String>;
static TABLES: LazyLock<[Table; 7]> = LazyLock::new(|| {
    let read = |s: &str| serde_json::from_str(s).expect("tabella di una lingua");
    [read(include_str!("../i18n/en.json")), Table::new(), read(include_str!("../i18n/de.json")), read(include_str!("../i18n/fr.json")),
        read(include_str!("../i18n/es.json")), read(include_str!("../i18n/pt.json")), read(include_str!("../i18n/zh.json"))]
});

/// Il testo in una lingua; se manca, in inglese, e se manca anche lì com'è nel codice.
pub fn tr_in(l: Lang, key: &str) -> &str {
    if l != It && let Some(s) = TABLES[l as usize].get(key).or_else(|| TABLES[En as usize].get(key)) { return s; }
    // Solo per i testi del codice: un nome dato dall'utente può contenere `##`.
    key.split_once("##").filter(|_| TABLES[En as usize].contains_key(key)).map_or(key, |k| k.0)
}
pub fn tr(key: &str) -> &str { tr_in(lang(), key) }

/// Mette i valori al posto di `{}` (in ordine) o di `{0}`, `{1}`… quando la lingua li vuole in un altro ordine.
pub fn fill(template: &str, args: &[&dyn Display]) -> String {
    let (mut out, mut next, mut rest) = (String::new(), 0, template);
    while let Some(i) = rest.find('{') {
        let Some(end) = rest[i..].find('}').map(|e| i + e) else { break };
        let inner = &rest[i + 1..end];
        let k = if inner.is_empty() { next += 1; Some(next - 1) } else { inner.parse().ok() };
        out.push_str(&rest[..i]);
        match k.and_then(|k: usize| args.get(k)) {
            Some(a) => out.push_str(&a.to_string()),
            None => out.push_str(&rest[i..=end]),
        }
        rest = &rest[end + 1..];
    }
    out + rest
}

#[macro_export]
macro_rules! trf { ($key:expr $(, $arg:expr)* $(,)?) => { $crate::i18n::fill($crate::i18n::tr($key), &[$(&$arg as &dyn std::fmt::Display),*]) }; }
/// Segna un testo di una tabella fissa: resta com'è, ma entra fra quelli da tradurre.
#[macro_export]
macro_rules! tk { ($key:literal) => { $key }; }

/// Separatore dei decimali e delle migliaia.
pub fn separators() -> (char, char) { separators_in(lang()) }
pub fn separators_in(l: Lang) -> (char, char) {
    match l { En | Zh => ('.', ','), Fr => (',', '\u{202f}'), _ => (',', '.') }
}
/// Un numero scritto con il punto, con il separatore dei decimali della lingua.
pub fn dec(s: impl AsRef<str>) -> String { s.as_ref().replacen('.', &separators().0.to_string(), 1) }

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BTreeSet;

    /// I testi da tradurre scritti nei sorgenti, senza i test (in fondo ai file).
    fn keys() -> BTreeSet<String> {
        let root = concat!(env!("CARGO_MANIFEST_DIR"), "/");
        let (mut dirs, mut out) = (vec![format!("{root}src"), format!("{root}../../src")], BTreeSet::new());
        while let Some(d) = dirs.pop() {
            for e in std::fs::read_dir(d).unwrap().flatten() {
                let p = e.path();
                if p.is_dir() { dirs.push(p.to_string_lossy().into_owned()); continue; }
                if p.extension().is_none_or(|x| x != "rs") || p.ends_with("i18n.rs") { continue; }
                let t = std::fs::read_to_string(&p).unwrap();
                let t = t.split("\n#[cfg(test)]\nmod ").next().unwrap();
                for c in re!(r#"\b(?:tr|trf!|tk!)\(\s*("(?:[^"\\]|\\.)*")"#).captures_iter(t) {
                    out.insert(serde_json::from_str(&c[1]).unwrap_or_else(|e| panic!("{}: {} {e}", p.display(), &c[1])));
                }
            }
        }
        out
    }
    /// Quante volte c'è ogni segnaposto: `{}` in ordine vale come `{0}`, `{1}`…
    fn holes(s: &str) -> Vec<String> {
        let mut n = 0;
        let mut v: Vec<String> = re!(r"\{(\d*)\}").captures_iter(s).map(|c| if c[1].is_empty() { n += 1; (n - 1).to_string() } else { c[1].into() }).collect();
        v.sort();
        v
    }

    /// Ogni testo c'è in ogni lingua, con gli stessi valori dentro, e non ce ne sono di troppo.
    #[test]
    fn every_text_in_every_language() {
        let keys = keys();
        // Con TM_KEYS scrive l'elenco da tradurre.
        if let Ok(p) = std::env::var("TM_KEYS") { std::fs::write(p, serde_json::to_string_pretty(&keys).unwrap()).unwrap(); }
        let mut wrong = vec![];
        for (l, code, _) in LANGS {
            if l == It { continue; }
            let t = &TABLES[l as usize];
            for k in &keys {
                match t.get(k) {
                    None => wrong.push(format!("{code}: manca {k:?}")),
                    Some(v) if v.trim().is_empty() || holes(v) != holes(k) => wrong.push(format!("{code}: {k:?} -> {v:?}")),
                    _ => {}
                }
            }
            wrong.extend(t.keys().filter(|k| !keys.contains(*k)).map(|k| format!("{code}: non serve {k:?}")));
        }
        assert!(wrong.is_empty(), "{}:\n{}", wrong.len(), wrong[..wrong.len().min(40)].join("\n"));
    }

    #[test]
    fn values_go_in_their_place() {
        assert_eq!(fill("Riga {} di {}", &[&3, &"x"]), "Riga 3 di x");
        assert_eq!(fill("{1}/{0} {z} {", &[&3, &"{0}"]), "{0}/3 {z} {");
        assert_eq!(tr_in(It, "Fine##chiudi"), "Fine");
        assert_eq!(tr_in(Zh, "testo che non c'è"), "testo che non c'è");
        for (i, l) in LANGS.iter().enumerate() { assert!(l.0 as usize == i && from_code(l.1) == Some(l.0)); }
    }
}
