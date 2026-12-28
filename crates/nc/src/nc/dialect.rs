//! Riconoscimento del linguaggio del programma. Il testo decide la famiglia (ISO, Siemens, Heidenhain Klartext o
//! DIN/ISO); il controllo della macchina decide solo i codici che i dialetti ISO usano in modo diverso.

use crate::i18n::tr;
use crate::tk;
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Language { Iso, Siemens, Heidenhain, HeidenhainIso, Mazatrol }

#[derive(Clone, Copy, PartialEq, Eq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum IsoFlavor { Fanuc, Haas, Okuma, Mazak, Fidia, Selca, Generic }

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Serialize, Deserialize)]
#[serde(rename_all = "kebab-case")]
pub enum Dialect { #[default] Auto, Fanuc, Haas, Okuma, Mazak, Siemens, Heidenhain, HeidenhainIso, Generic }

pub const DIALECTS: [(Dialect, &str); 9] = [
    (Dialect::Auto, tk!("Automatico")), (Dialect::Fanuc, "ISO Fanuc"), (Dialect::Haas, "ISO Haas"), (Dialect::Mazak, "ISO Mazak (EIA)"),
    (Dialect::Okuma, "Okuma OSP"), (Dialect::Siemens, "Siemens Sinumerik"), (Dialect::Heidenhain, "Heidenhain Klartext"),
    (Dialect::HeidenhainIso, "Heidenhain DIN/ISO"), (Dialect::Generic, tk!("ISO generico")),
];

pub fn language_name(l: Language) -> &'static str {
    match l {
        Language::Iso => "ISO", Language::Siemens => "Siemens Sinumerik", Language::Heidenhain => "Heidenhain Klartext",
        Language::HeidenhainIso => "Heidenhain DIN/ISO", Language::Mazatrol => "Mazatrol",
    }
}
pub fn flavor_name(f: IsoFlavor) -> &'static str {
    match f {
        IsoFlavor::Fanuc => "Fanuc", IsoFlavor::Haas => "Haas", IsoFlavor::Okuma => "Okuma OSP", IsoFlavor::Mazak => "Mazak EIA",
        IsoFlavor::Fidia => "Fidia", IsoFlavor::Selca => "Selca", IsoFlavor::Generic => "ISO generico",
    }
}

/// Variante ISO dal nome del controllo della macchina (`Machine.control`).
pub fn flavor_of_control(control: Option<&str>) -> IsoFlavor {
    let c = control.unwrap_or("").to_lowercase();
    for (k, f) in [("haas", IsoFlavor::Haas), ("okuma", IsoFlavor::Okuma), ("mazak", IsoFlavor::Mazak), ("fidia", IsoFlavor::Fidia), ("selca", IsoFlavor::Selca), ("fanuc", IsoFlavor::Fanuc)] {
        if c.contains(k) { return f; }
    }
    IsoFlavor::Generic
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Detected { pub language: Language, pub flavor: IsoFlavor, pub reason: String }

/// Linguaggio dal testo (e dall'estensione). `dialect` forza la scelta; `control` sceglie la variante ISO.
pub fn detect_language(text: &str, name: &str, dialect: Dialect, control: Option<&str>) -> Detected {
    let flavor = match dialect {
        Dialect::Fanuc => IsoFlavor::Fanuc, Dialect::Haas => IsoFlavor::Haas, Dialect::Okuma => IsoFlavor::Okuma,
        Dialect::Mazak => IsoFlavor::Mazak, Dialect::Generic => IsoFlavor::Generic, _ => flavor_of_control(control),
    };
    let d = |language, reason: &str| Detected { language, flavor, reason: reason.into() };
    match dialect {
        Dialect::Siemens => return d(Language::Siemens, tr("scelto nel setup")),
        Dialect::Heidenhain => return d(Language::Heidenhain, tr("scelto nel setup")),
        Dialect::HeidenhainIso => return d(Language::HeidenhainIso, tr("scelto nel setup")),
        Dialect::Auto => {}
        _ => return d(Language::Iso, tr("scelto nel setup")),
    }
    let ext = re!(r"(?i)\.([a-z0-9]+)$").captures(name).map(|c| c[1].to_lowercase()).unwrap_or_default();
    let head = match text.char_indices().nth(200_000) { Some((i, _)) => &text[..i], None => text };
    if re!(r"(?im)^\s*\d*\s*BEGIN\s+PGM\b").is_match(head)
        || re!(r"(?im)^\s*\d+\s+(?:TOOL\s+CALL|CYCL\s+DEF|LBL\s|L\s+[XYZIJKABC][+-]|CC\s+[XY]|BLK\s+FORM)").is_match(head)
    {
        return d(Language::Heidenhain, tr("blocchi BEGIN PGM / L / TOOL CALL"));
    }
    if ext == "h" { return d(Language::Heidenhain, tr("estensione .h")); }
    let lines: Vec<&str> = re!(r"\r?\n").split(head).filter(|l| !l.trim().is_empty()).collect();
    let starred = lines.iter().filter(|l| re!(r"\*\s*(?:;.*)?$").is_match(l)).count();
    if re!(r"(?m)^\s*%\S+\s+G7[01]\s*\*").is_match(head) || (lines.len() > 3 && starred as f64 > lines.len() as f64 * 0.6) || ext == "i" {
        return d(Language::HeidenhainIso, tr("blocchi terminati da *"));
    }
    let mut siemens = 0;
    if ext == "mpf" || ext == "spf" { siemens += 3; }
    if re!(r"(?i)\bCYCLE\d{2,3}\s*\(").is_match(head) { siemens += 3; }
    if re!(r"(?im)^\s*(?:N\d+\s+)?R\d+\s*=").is_match(head) { siemens += 2; }
    // Parole chiave e indirizzi Siemens solo fuori dai commenti ISO ( … ) (es. «CR=1» nei commenti utensile Fanuc).
    let code = re!(r"\([^()\n]*\)").replace_all(head, " ");
    if re!(r"(?i)\b(?:GOTOF|GOTOB|ENDLOOP|ENDWHILE|ENDFOR|ENDIF|TRANS|ATRANS|AROT|SUPA|G500|TRAORI|CYCLE800|MCALL)\b|\bDEF\s+(?:REAL|INT|BOOL)\b").is_match(&code)
        || re!(r"(?i)\b(?:MSG|WORKPIECE)\s*\(").is_match(head) { siemens += 2; }
    if re!(r"(?i)\b(?:CR|AR|TURN)\s*=").is_match(&code) || re!(r"(?i)=\s*(?:AC|IC)\s*\(").is_match(head) { siemens += 2; }
    if re!(r#"(?i)\bT\s*=\s*""#).is_match(&code) { siemens += 2; }
    if siemens >= 3 { return d(Language::Siemens, tr("cicli CYCLE, parametri R o frame Siemens")); }
    if re!(r"(?i)\.(?:pbg|pbd|mzk)$").is_match(name) || (!re!(r"(?i)[GM]\d").is_match(head) && re!(r"(?i)MAZATROL|UNo\.|UNIT\s*:").is_match(head)) {
        return d(Language::Mazatrol, tr("programma Mazatrol conversazionale"));
    }
    if re!(r"(?im)^\s*(?:N\d+\s+)?(?:VC|LV|VS)\d+\s*=").is_match(head) || (re!(r"(?i)\bG15\s*H\d").is_match(head) && flavor != IsoFlavor::Fanuc) {
        return Detected { language: Language::Iso, flavor: IsoFlavor::Okuma, reason: tr("variabili VC / G15 H Okuma").into() };
    }
    d(Language::Iso, tr("G-code ISO"))
}

/// Nome breve del linguaggio letto (barra di stato): «ISO Fanuc», «Siemens Sinumerik»…
pub fn language_label(language: Language, flavor: IsoFlavor) -> String {
    if language == Language::Iso {
        if flavor == IsoFlavor::Generic { tr("ISO generico").into() } else { format!("ISO {}", flavor_name(flavor)) }
    } else {
        language_name(language).into()
    }
}
