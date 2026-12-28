//! Utensili da tornio: inserto (forma, raggio di punta, lunghezza del tagliente, angolo di registrazione) e la sua sagoma
//! nel piano del tornio, che il simulatore spazza lungo il movimento e fa ruotare attorno all'asse del mandrino.
//!
//! Piano del tornio: (x, z) con x sul raggio. La sagoma è relativa al punto programmato. Senza compensazione del
//! raggio di punta (G41/G42) il controllo porta sul punto programmato la punta teorica, l'incrocio delle tangenti al
//! raggio di punta parallele a X e a Z; così la sagoma lo tiene, e su coni e raccordi resta l'errore vero del raggio.

use crate::gcode::{Bounds, FEED, Move, RAPID, ToolHint};
use crate::i18n::tr;
use crate::{js, tk, trf};
use crate::tools::{CutPreset, Tool, tool_from_comment};
use serde::{Deserialize, Serialize};

/// Tipi degli utensili da tornio: fuori da `CAD_TOOL_TYPES` (casi dorati) e dai menu delle frese.
pub const LATHE_TOOL_TYPES: [(&str, &str); 4] = [
    ("turning", tk!("Tornitura esterna")), ("boring", tk!("Tornitura interna")), ("grooving", tk!("Gola e troncatura")), ("threading", tk!("Filettatura")),
];
pub fn is_lathe_tool(kind: &str) -> bool { LATHE_TOOL_TYPES.iter().any(|(k, _)| *k == kind) }

/// Inserto da tornio. Gole: `width` è la larghezza, il punto programmato è lo spigolo verso il mandrino.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Insert {
    /// Lettera ISO della forma: C, D, V, T, W, S, R.
    pub shape: String,
    pub nose_radius: f64,
    /// Lunghezza del tagliente (diametro per R), mm; per le gole quanto entra la lama.
    pub edge: f64,
    /// Angolo di registrazione κr fra il tagliente principale e la direzione di avanzamento verso il mandrino, gradi.
    pub lead: f64,
    #[serde(default)]
    pub width: f64,
    /// Gole e filetti dentro un foro: l'utensile è un bareno, con la punta verso l'esterno.
    #[serde(default)]
    pub internal: bool,
}

/// Bareni, e gole e filetti interni: una barra lungo Z con la punta verso l'esterno.
pub fn is_bar(t: &Tool) -> bool { t.kind == "boring" || t.insert.as_ref().is_some_and(|i| i.internal) }
/// Quanto la punta esce dal fianco della barra di diametro `b`: tutta la lama di una gola, sennò quanto basta all'inserto.
pub fn bar_reach(t: &Tool, b: f64) -> f64 { (0.15 * b).max(t.insert.as_ref().filter(|_| t.kind == "grooving").map_or(0.0, |i| i.edge)) }

/// Angolo della punta dell'inserto per lettera ISO.
pub fn insert_angle(shape: &str) -> f64 {
    match shape { "D" => 55.0, "V" => 35.0, "T" => 60.0, "S" => 90.0, "R" => 180.0, _ => 80.0 }
}

/// Utensile da tornio dal commento del programma: designazione ISO dell'inserto (CNMG 120408 = rombo 80°, tagliente
/// 12 mm, raggio 0,8) e parole chiave (gola, filetto, interno). None per punte, maschi, alesatori e frese: restano utensili
/// assiali.
pub fn lathe_tool_from_comment(h: &ToolHint) -> Option<Tool> { lathe_tool(h, false, None) }

/// `off_axis`: avanza lungo Z lontano dall'asse, quindi «filetto maschio» è un filetto esterno e non un maschio. `outward`: il
/// primo avanzamento nel pezzo va dritto verso l'esterno (o verso l'asse), quindi la gola è interna (o esterna) se il commento ha un «interna».
fn lathe_tool(h: &ToolHint, off_axis: bool, outward: Option<bool>) -> Option<Tool> {
    let text = h.comment.to_uppercase();
    let thread = re!(r"FILET|THREAD|GEWINDE").is_match(&text);
    if is_tap(&text) && !(off_axis && thread) || re!(r"PUNTA|DRILL|FORET|BOHRER|\bCENTR|FRESA|\bMILL|ALESATORE\b|REAMER|REIBAHLE").is_match(&text) && !re!("BARENO|BORING").is_match(&text) { return None; }
    // Lo spessore è di due cifre (04) o con la T (09T3).
    let iso = re!(r"\b([CDVTWSR])[A-Z]{2,3}\s*-?\s*(\d{2})(?:\d{2}|T\d)(\d{2}|M0)").captures(&text);
    let inside = |t: &str| re!(r"BARENO|INTERN|BORING|BOHRSTANGE|INNEN|ALESAT").is_match(t);
    let (groove, said) = (!thread && re!(r"GOLA|TRONC|GROOV|PART|CUT-?OFF|ABSTECH|EINSTECH|SAIGN").is_match(&text), inside(&not_coolant(&text)));
    let inside = match outward { Some(out) if groove => out && inside(&text), _ => said };
    let number = |r: &regex::Regex| r.captures(&text).map(|c| js::parse_float(&c[1].replace(',', ".")));
    let (kind, shape, edge, nose, lead, width) = if thread {
        ("threading", "T".to_string(), 16.0, 0.05, 90.0, 0.0)
    } else if groove {
        let w = number(re!(r"\b(?:W|L|LARGH\w*)\s*=?\s*(\d+(?:[.,]\d+)?)")).or_else(|| number(re!(r"(\d+(?:[.,]\d+)?)\s*MM"))).unwrap_or(3.0);
        ("grooving", "S".to_string(), 20.0, 0.2_f64.min(w / 4.0), 90.0, w.clamp(0.5, 12.0))
    } else {
        let shape = iso.as_ref().map_or("C".to_string(), |c| c[1].to_string());
        let edge = iso.as_ref().map_or(12.0, |c| js::parse_float(&c[2])).max(4.0);
        let nose = iso.as_ref().and_then(|c| (&c[3] != "M0").then(|| js::parse_float(&c[3]) / 10.0)).unwrap_or(if shape == "R" { edge / 2.0 } else { 0.8 });
        let lead = match shape.as_str() { "D" | "V" => 93.0, "T" => 91.0, "S" => 75.0, _ => 95.0 };
        (if inside { "boring" } else { "turning" }, shape, edge, nose, lead, 0.0)
    };
    let insert = Insert { nose_radius: if shape == "R" { edge / 2.0 } else { nose.min(edge / 4.0) }, shape, edge, lead, width, internal: inside && kind != "boring" };
    let name = if h.name.is_empty() { LATHE_TOOL_TYPES.iter().find(|(k, _)| *k == kind).unwrap().1.to_string() } else { h.name.clone() };
    // Stelo 20×20 lungo 125 (ISO K) come i portautensili di catalogo; il bareno sporge 150 mm.
    let length = if inside { 150.0 } else { 125.0 };
    Some(Tool {
        id: js::uid(), library_id: "program".into(), revision: 0, tool_number: (h.num.max(1.0)) as i64, name, kind: kind.into(),
        diameter: insert.edge, corner_radius: 0.0, shank_diameter: 20.0, cutting_length: insert.edge, shoulder_length: length, overall_length: length,
        flutes: 1, description: tk!("Dedotto dal commento del programma").into(), vendor: String::new(), product_id: String::new(), product_url: String::new(),
        holder_id: "none".into(), stickout: insert.edge, tip_angle: Some(insert_angle(&insert.shape)), neck_diameter: None,
        // Un preset come gli utensili da fresa, perché la libreria e l'editor ne vogliono almeno uno.
        presets: vec![CutPreset { id: js::uid(), name: tk!("Default").into(), spindle: 1500.0, feed: 150.0, plunge_feed: 50.0, coolant: "flood".into(),
            ramp_spindle: None, lead_in_feed: None, lead_out_feed: None, transition_feed: None, ramp_feed: None }],
        insert: Some(insert),
    })
}

/// Il testo (maiuscolo) senza «refrigerazione interna» e simili: lì interno o esterno è il refrigerante, non l'utensile. Le
/// forme in -ata («gola refrigerata interna») invece parlano dell'utensile.
pub(crate) fn not_coolant(text: &str) -> std::borrow::Cow<'_, str> {
    re!(r"\b(?:(?:REF|LUB)R\w*?(?:ANT[EI]|[^T\W][AEIO]|[^AEIO\W])|(?:REFR|LUBR)|ADDUZ\w*|ACQUA|COOLANT|PRESSIONE)\.?(?:\W+(?:D[A-Z]*|REFR\w*|LUBR\w*))*\W+(?:INT|EST)ERN\w*|\b(?:INT|EXT)ERNAL\W+COOL\w*").replace_all(text, "")
}

fn is_tap(text: &str) -> bool { re!(r"\bMASCHI|\bTAP\b|TAPPING|GEWINDEBOHR|TARAUD").is_match(text) }

/// Utensile di un programma da tornio senza uno assegnato: quello del commento, con le misure che il commento non dice prese
/// da ciò che fanno i suoi movimenti `moves`. Sul tornio verticale (`ram`) anche gli steli esterni scendono lungo Z.
/// shortcut: conta il grezzo di quando si legge il programma; se poi si allunga la barra si assegna un utensile.
pub fn lathe_tool_for<'a>(h: &ToolHint, moves: impl Iterator<Item = &'a Move> + Clone, stock: &Bounds, ram: bool) -> Tool {
    let text = h.comment.to_uppercase();
    let number = |r: &regex::Regex| r.captures(&text).map(|c| js::parse_float(&c[1].replace(',', ".")));
    let radial = moves.clone().any(|m| m.modal.radial());
    // Quanto lavora sotto la faccia del grezzo (sotto il diametro esterno, se radiale), al più appena oltre il grezzo.
    let k = if radial { 0 } else { 2 };
    let deep = moves.clone().filter(|m| m.kind != RAPID && !m.home[k]).map(|m| stock.max[k] - [m.x1, m.y1, m.z1][k]).filter(|d| d.is_finite()).fold(0.0, f64::max).min(stock.max[k] - stock.min[k] + 10.0);
    // Un maschio fermo lavora solo sull'asse; uno motorizzato dove si vuole.
    let off_axis = moves.clone().any(|m| m.kind == FEED && !m.modal.live && m.z0 != m.z1 && m.x0.min(m.x1) > 0.01);
    let outward = moves.clone().find(|m| m.kind == FEED && m.z1 < stock.max[2]).filter(|m| m.z0 == m.z1 && m.x0 != m.x1).map(|m| m.x1 > m.x0);
    let Some(mut t) = lathe_tool(h, off_axis, outward) else {
        let dia = if is_tap(&text) { number(re!(r"\bM\s*(\d+(?:[.,]\d+)?)")).unwrap_or(h.dia) } else { h.dia };
        let mut t = tool_from_comment(&ToolHint { dia, ..h.clone() }).expect("utensile dal commento");
        // La sporgenza che serve al foro: portautensile e torretta stanno subito dietro.
        if t.kind == "drill" { t.cutting_length = (deep + 5.0).max(3.0 * t.diameter); t.shoulder_length = t.cutting_length + 2.0; }
        t.shoulder_length = t.shoulder_length.max(deep + 5.0);
        t.stickout = t.shoulder_length + 10.0;
        t.overall_length = t.shoulder_length + 35.0;
        return t;
    };
    // Il foro più stretto in cui scende, sul raggio.
    let narrowest = moves.clone().filter(|m| m.z1 < m.z0 && m.z1 < stock.max[2]).map(|m| m.x0.min(m.x1)).fold(f64::INFINITY, f64::min);
    if t.kind == "grooving" {
        // La corsa più lunga verso il fondo alla stessa Z: la lama ci deve entrare tutta. Dei rapidi, che arrivano anche da
        // casa, conta il tratto dentro il pezzo: la discesa in una gola già aperta.
        let hole = if is_bar(&t) { narrowest } else { 0.0 };
        let (mut z, mut lo, mut hi, mut depth) = (f64::NAN, 0.0f64, 0.0f64, 0.0f64);
        for m in moves.clone().filter(|m| m.z0 == m.z1 && !m.home[0] && (m.kind == FEED || m.kind == RAPID && m.z1 < stock.max[2])) {
            let [x0, x1] = [m.x0, m.x1].map(|x| if m.kind == FEED { x } else { x.max(hole).min(stock.max[0]) });
            if m.z1 != z { (z, lo, hi) = (m.z1, x0, x0); }
            (lo, hi) = (lo.min(x0).min(x1), hi.max(x0).max(x1));
            depth = depth.max(hi - lo);
        }
        let i = t.insert.as_mut().unwrap();
        i.edge = (depth + 2.0).clamp(if i.internal { 4.0 } else { i.edge }, 100.0);
        (t.diameter, t.cutting_length, t.stickout) = (i.edge, i.edge, i.edge);
    }
    if is_bar(&t) {
        // Una D più larga del foro è il foro, non la barra.
        let hole = 2.0 * narrowest;
        let said = number(re!(r"(?:\bD(?:IA)?\s*=?|Ø)\s*(\d+(?:[.,]\d+)?)")).filter(|d| (6.0..=50.0).contains(d) && *d < hole);
        t.shank_diameter = said.unwrap_or_else(|| (6..=20).rev().map(f64::from).find(|b| 1.1 * b + bar_reach(&t, *b) <= hole).unwrap_or(6.0));
        // Lunga quanto il foro, più i 60 mm nel blocco e l'aria per la torretta.
        t.overall_length = t.overall_length.max(deep + 80.0);
        t.shoulder_length = t.overall_length;
    } else if ram {
        // Lo stelo sta per 60 mm nella sede dello slittone, che deve restare sopra il pezzo.
        t.overall_length = t.overall_length.max(deep + 65.0);
        t.shoulder_length = t.overall_length;
    }
    t
}

/// Punti di un arco di centro `c` e raggio `r` da `a0` ad `a1` (radianti), estremi compresi.
fn arc(c: [f64; 2], r: f64, a0: f64, a1: f64) -> impl Iterator<Item = [f64; 2]> {
    let n = ((a1 - a0).abs() / 0.2).ceil().max(1.0) as usize;
    (0..=n).map(move |k| { let a = a0 + (a1 - a0) * k as f64 / n as f64; [c[0] + r * a.cos(), c[1] + r * a.sin()] })
}

/// Didascalia dell'inserto nelle liste: forma, angolo e raggio di punta (o larghezza per le gole), con i decimali della lingua.
pub fn insert_caption(kind: &str, i: &Insert) -> String {
    let mm = |v: f64| crate::i18n::dec(js::fmt(js::round(v * 100.0) / 100.0));
    let inside = if i.internal { format!(" · {}", tr("interna##gola o filetto")) } else { String::new() };
    if kind == "grooving" { return trf!("larghezza {}", mm(i.width)) + &inside; }
    format!("{} {}° · r{}{inside}", i.shape, js::fmt(insert_angle(&i.shape)), mm(i.nose_radius))
}

/// Sagoma dell'inserto nel piano (x, z) attorno al punto programmato, poligono convesso antiorario.
pub fn insert_silhouette(kind: &str, i: &Insert) -> Vec<[f64; 2]> {
    let rn = i.nose_radius.max(0.0);
    let pts: Vec<[f64; 2]> = match kind {
        // Gola: lama larga `width` verso +Z dallo spigolo programmato, alta tre volte la larghezza.
        "grooving" => {
            let (w, h) = (i.width.max(0.1), (i.width * 3.0).max(6.0));
            let r = rn.min(w / 2.0);
            let mut p: Vec<_> = arc([r, w - r], r, 0.5 * std::f64::consts::PI, std::f64::consts::PI).collect();
            p.reverse();
            let mut out: Vec<[f64; 2]> = arc([r, r], r, std::f64::consts::PI, 1.5 * std::f64::consts::PI).collect();
            out.extend([[h, 0.0], [h, w]]);
            out.extend(p);
            out
        }
        // Filetto: profilo a 60° con la punta sul punto programmato.
        "threading" => { let h = 2.5; let s = h * (30f64).to_radians().tan(); vec![[0.0, 0.0], [h, -s], [h * 1.6, -s], [h * 1.6, s], [h, s]] }
        _ if i.shape == "R" => arc([rn, rn], rn, 0.0, std::f64::consts::TAU).skip(1).collect(),
        _ => {
            // Spigoli dalla punta: il principale a κr dalla direzione verso il mandrino (−Z), l'altro ruotato ancora di ε.
            let (lead, eps) = (i.lead.to_radians(), insert_angle(&i.shape).to_radians());
            let d1 = [lead.sin(), -lead.cos()];
            let d2 = [(lead + eps).sin(), -(lead + eps).cos()];
            let b = { let s = [d1[0] + d2[0], d1[1] + d2[1]]; let l = s[0].hypot(s[1]); [s[0] / l, s[1] / l] };
            // Centro del raggio di punta a (rn, rn) dalla punta teorica; il vertice dell'inserto è lungo la bisettrice.
            let c = [rn, rn];
            let v = [c[0] - b[0] * rn / (eps / 2.0).sin(), c[1] - b[1] * rn / (eps / 2.0).sin()];
            let l = i.edge;
            let far = [v[0] + l * d1[0], v[1] + l * d1[1]];
            let other = [v[0] + l * d2[0], v[1] + l * d2[1]];
            // Arco di punta fra le normali esterne dei due spigoli.
            let (n1, n2) = ([d1[1], -d1[0]], [-d2[1], d2[0]]);
            let (a1, mut a2) = (n1[1].atan2(n1[0]), n2[1].atan2(n2[0]));
            while a2 > a1 { a2 -= std::f64::consts::TAU; }
            let mut out: Vec<[f64; 2]> = if rn > 0.0 { arc(c, rn, a2, a1).collect() } else { vec![v] };
            // I punti dell'arco più bassi in X e in Z, esatti: sono quelli che toccano il punto programmato.
            if rn > 0.0 {
                let q = std::f64::consts::FRAC_PI_2;
                out.extend((-8..=8).map(|k| f64::from(k) * q).filter(|a| *a > a2 && *a < a1).map(|a| [c[0] + rn * a.cos(), c[1] + rn * a.sin()]));
            }
            out.push(far);
            if i.shape != "T" { out.push([far[0] + l * d2[0], far[1] + l * d2[1]]); }
            out.push(other);
            out
        }
    };
    // Interna: la punta guarda verso il pezzo, che sta fuori (+X); l'inserto è lo specchio di quello esterno.
    let pts = if kind == "boring" || i.internal { pts.iter().map(|p| [-p[0], p[1]]).collect() } else { pts };
    hull(pts)
}

/// Sagoma di un utensile assiale (punta, fresa) con la punta sul punto programmato e il corpo verso +Z.
pub fn axial_silhouette(radius: f64, tip_angle: f64, corner: f64, length: f64) -> Vec<[f64; 2]> {
    let r = radius.max(0.01);
    let mut p = vec![[-r, length], [r, length]];
    if tip_angle > 0.0 {
        p.extend([[r, (r / (tip_angle.to_radians() / 2.0).tan()).min(length)], [0.0, 0.0], [-r, (r / (tip_angle.to_radians() / 2.0).tan()).min(length)]]);
    } else if corner > 0.0 {
        let c = corner.min(r);
        p.extend(arc([r - c, c], c, 0.0, -0.5 * std::f64::consts::PI));
        p.extend(arc([-(r - c), c], c, -0.5 * std::f64::consts::PI, -std::f64::consts::PI));
    } else {
        p.extend([[r, 0.0], [-r, 0.0]]);
    }
    hull(p)
}

/// Inviluppo convesso antiorario (catena monotona).
pub fn hull(mut p: Vec<[f64; 2]>) -> Vec<[f64; 2]> {
    p.sort_by(|a, b| a[0].total_cmp(&b[0]).then(a[1].total_cmp(&b[1])));
    p.dedup_by(|a, b| (a[0] - b[0]).abs() < 1e-12 && (a[1] - b[1]).abs() < 1e-12);
    if p.len() < 3 { return p; }
    let cross = |o: [f64; 2], a: [f64; 2], b: [f64; 2]| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let mut out: Vec<[f64; 2]> = Vec::with_capacity(p.len() * 2);
    for pass in [p.clone(), p.into_iter().rev().collect()] {
        let start = out.len();
        for q in pass {
            while out.len() >= start + 2 && cross(out[out.len() - 2], out[out.len() - 1], q) <= 1e-12 { out.pop(); }
            out.push(q);
        }
        out.pop();
    }
    out
}

/// Regione del piano spazzata dalla sagoma convessa in linea retta da `a` a `b` (punti (x, z)).
pub fn swept(silhouette: &[[f64; 2]], a: [f64; 2], b: [f64; 2]) -> Vec<[f64; 2]> {
    hull(silhouette.iter().flat_map(|p| [[a[0] + p[0], a[1] + p[1]], [b[0] + p[0], b[1] + p[1]]]).collect())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::describe_tool;

    fn area(p: &[[f64; 2]]) -> f64 { p.iter().zip(p.iter().cycle().skip(1)).map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>() / 2.0 }
    fn bounds(p: &[[f64; 2]]) -> [f64; 4] {
        p.iter().fold([f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY], |b, q| [b[0].min(q[0]), b[1].min(q[1]), b[2].max(q[0]), b[3].max(q[1])])
    }

    #[test]
    fn inserts_from_comments() {
        let t = |c: &str| lathe_tool_from_comment(&describe_tool(1.0, c));
        let c = t("T1 SGROSSATORE CNMG 120408").unwrap();
        assert_eq!((c.kind.as_str(), c.insert.clone().unwrap()), ("turning", Insert { shape: "C".into(), nose_radius: 0.8, edge: 12.0, lead: 95.0, width: 0.0, internal: false }));
        let d = t("FINITORE DNMG 150404").unwrap().insert.unwrap();
        assert_eq!((d.shape.as_str(), d.nose_radius, d.edge, d.lead), ("D", 0.4, 15.0, 93.0));
        assert_eq!(t("BARENO VCMT 110302").unwrap().kind, "boring");
        let g = t("TRONCATORE GOLA 3MM").unwrap();
        assert_eq!((g.kind.as_str(), g.insert.unwrap().width), ("grooving", 3.0));
        assert_eq!(t("FILETTATORE 60 GRADI").unwrap().kind, "threading");
        assert_eq!(insert_caption(&g.kind, &Insert { width: 2.5, ..d.clone() }), "larghezza 2,5");
        assert_eq!(insert_caption("threading", &t("FILETTATORE 60 GRADI").unwrap().insert.unwrap()), "T 60° · r0,05");
        assert!(t("PUNTA D10").is_none() && t("T5 CENTRINO").is_none());
        // Senza indicazioni sul tornio: un utensile da tornitura esterna.
        assert_eq!(t("").unwrap().kind, "turning");
        let r = t("RCMT 1204M0").unwrap().insert.unwrap();
        assert_eq!((r.shape.as_str(), r.nose_radius), ("R", 6.0));
        // Libreria: l'utensile dal commento resta lo stesso dopo la validazione, inserto compreso.
        for c in ["CNMG 120408", "DNMG 150404", "BARENO VCMT 110302", "GOLA 3MM", "GOLA INTERNA 3MM", "FILETTO", "FILETTO INTERNO", "RCMT 1204M0", ""] {
            let tool = t(c).unwrap();
            assert_eq!(crate::tools::validate_tool(&serde_json::to_value(&tool).unwrap()), Ok(tool), "{c}");
        }
    }

    /// Maschi e alesatori sono assiali; le misure che il commento non dice vengono dai movimenti.
    #[test]
    fn tools_sized_by_the_program() {
        for c in ["MASCHIO M12", "MASCHIO MOTORIZZATO M6", "MASCHIO PER FILETTARE M10", "FILETTATURA CON MASCHIO M10", "TAP M8", "ALESATORE D12 H7", "REAMER D10"] { assert!(lathe_tool_from_comment(&describe_tool(1.0, c)).is_none(), "{c}"); }
        let insert = |c: &str| { let t = lathe_tool_from_comment(&describe_tool(1.0, c)).unwrap(); (t.kind.clone(), t.insert.unwrap()) };
        for c in ["MASCHIO FILETTO M10", "MASCHIO PER FILETTATURA M8X1.25", "FILETTATURA INTERNA CON MASCHIO M10", "FILETTATURA M10 CON MASCHIO", "MASCHIO M10 REFRIGERAZIONE ESTERNA", "MASCHIATURA M6", "SPIRAL TAP M10X1.5", "THREAD TAPPING M8"] {
            assert!(lathe_tool_from_comment(&describe_tool(1.0, c)).is_none(), "{c}");
        }
        // L'acqua che passa dentro non fa un utensile interno.
        assert!(!insert("TRONCATORE 3MM REFRIGERAZIONE INTERNA").1.internal && !insert("GOLA 3MM ADDUZIONE DI REFRIGERANTE INTERNA").1.internal && !insert("GROOVE 3MM INTERNAL COOLANT").1.internal);
        assert!(insert("GOLA INTERNA 3MM REFRIGERATA").1.internal && insert("GOLA INTERNA 3MM REFRIGERAZIONE ESTERNA").1.internal && insert("INTERNAL GROOVE 3MM COOLANT").1.internal);
        assert!(["GOLA REFRIGERATA D16 INTERNA", "GOLA LUBRIFICATA INTERNA 3MM"].iter().all(|c| insert(c).1.internal) && ["TRONCATORE 3MM COOLANT INTERNAL", "TRONCATORE 3MM ACQUA INTERNA", "TRONCATORE 3MM REFRIG. INTERNA", "GOLA 3MM REFR. INTERNA", "GOLA 3MM CANALI REFRIGERANTI INTERNI", "GOLA 3MM LUBROREFRIGERAZ. INTERNA"].iter().all(|c| !insert(c).1.internal));
        assert_eq!([insert("EXTERNAL THREAD M20X1.5").0, insert("BARRA ALESATRICE").0, insert("TAPER CNMG 120408").0], ["threading", "boring", "turning"]);
        assert_eq!({ let i = insert("BARENO CCMT 09T304").1; (i.edge, i.nose_radius) }, (9.0, 0.4));
        assert!(insert("GOLA INTERNA 3MM").1.internal && insert("FILETTATORE INTERNO").1.internal && !insert("BARENO CCMT 060204").1.internal && !insert("GOLA 3MM").1.internal);
        // La sagoma di una gola interna è lo specchio di quella esterna.
        let i = insert("GOLA INTERNA 3MM").1;
        assert_eq!(bounds(&insert_silhouette("grooving", &i)), [-9.0, 0.0, 0.0, 3.0]);

        let sized = |c: &str, path: &str, ram: bool| {
            let p = crate::gcode::parse_program(&format!("T0101 ({c})\n{path}"), "", crate::gcode::ParseOptions { lathe: Some(crate::gcode::LatheOptions { max_rpm: 4000.0, positions: 0.0 }), ..Default::default() });
            lathe_tool_for(&p.tools[0].hint, p.moves.iter(), &Bounds { min: [-30.0, -30.0, -99.0], max: [30.0, 30.0, 1.0] }, ram)
        };
        // «Filetto maschio»: lontano dall'asse è un filetto esterno, sull'asse o motorizzato un maschio.
        let kinds = |path: &str| ["FILETTO MASCHIO M20", "FILETTO G1/2 MASCHIO", "FILETTATURA EST.MASCHIO M20", "FILETTATURA DESTRA MASCHIO M20X1.5", "INSERTO FILETTO 60 GRADI MASCHIO", "FILETTATURA, MASCHIO M20X1.5"].map(|c| sized(c, path, false)).map(|t| (t.kind, t.insert.is_some_and(|i| !i.internal)));
        assert!(["G0 X24. Z5.\nG92 X19.4 Z-20. F1.5\nX18.8\n", "G0 X24. Z5.\nG76 P020060 Q100 R0.05\nG76 X18.16 Z-20. P920 Q300 F1.5\n"].iter().all(|p| kinds(p).iter().all(|k| *k == ("threading".into(), true))));
        assert!(["G0 X0. Z8.\nG84 Z-25. R5. F1.5\nG80\n", "M154\nM133 P500\nG0 X30. Z5. C0.\nG1 Z-20. F1.5\n"].iter().all(|p| kinds(p).iter().all(|k| !k.1)));
        // Il verso del primo avanzamento decide se «interna» è la gola o il refrigerante; una gola frontale che si allarga resta esterna.
        let inside = |c: &str, path: &str| sized(c, path, false).insert.unwrap().internal;
        for c in ["GOLA 3MM PASSAGGIO INTERNO REFRIGERANTE", "GOLA 3MM INTERNA REFRIGERAZIONE"] {
            assert_eq!(["G0 X64. Z-40.\nG1 X20. F0.05\n", "G0 X29. Z-20.\nG1 X36. F0.05\n"].map(|p| inside(c, p)), [false, true], "{c}");
        }
        assert!(inside("GOLA INTERNA 3MM", "G0 X50. Z5.\nG1 X29. F1.\nZ-20.\nX36. F0.05\n"));
        assert!(!inside("GOLA 4MM", "G0 X50. Z2.\nG1 Z-10. F0.05\nX56.\n") && !inside("GOLA 4MM", "G0 X20. Z-20.\nG1 X56. F0.05\n"));
        // Il foro Ø21 vuole una barra da 16; la D del commento vale, se non è quella del foro.
        let hole = "G0 X21. Z5.\nG1 Z-40. F0.1\nX20.\nG0 Z5.\n";
        assert_eq!(["BARENO CCMT 060204", "BARENO D12 CCMT 060204", "BARENO D20 CCMT 060204", "BARENO D21"].map(|c| sized(c, hole, false).shank_diameter), [16.0, 12.0, 20.0, 16.0]);
        assert_eq!(sized("BARENO CCMT 060204", "G0 X50. Z5.\nG1 Z-40. F0.1\n", false).shank_diameter, 20.0);
        assert_eq!(["G0 X41. Z5.\nG1 Z-40. F0.1\n", "G0 X41. Z5.\nG1 Z-89. F0.1\n"].map(|p| sized("BARENO CCMT 09T304", p, false).overall_length), [150.0, 170.0]);
        // Lama: 32,3 mm fino al centro, a tratti o no; 20 se basta.
        for cut in ["G1 X-0.6 F0.05\nG0 X64.\n", "G1 X30. F0.05\nG0 X32.\nG1 X-0.6 F0.05\nG0 X64.\n"] { assert!((sized("GOLA 3MM", &format!("G0 X64. Z-40.\n{cut}"), false).insert.unwrap().edge - 34.3).abs() < 1e-9); }
        // Entrata in rapido in una gola già aperta: la lama parte dal diametro esterno, o dal foro.
        for (path, internal, edge) in [
            ("G0 X64. Z-40.\nG0 X30.\nG1 X-1. F0.05\nG0 X64.\nX500.\nZ300.\n", false, 32.5), ("G0 X500. Z-37.\nX64.\nG0 X20.\nZ-38.5\nG1 X8. F0.05\nG0 X64.\n", false, 28.0),
            ("G0 X29. Z5.\nZ-20.\nX40.\nG1 X46. F0.05\nG0 X29.\nZ5.\nX500.\nZ300.\n", true, 10.5),
        ] { assert_eq!(sized(if internal { "GOLA INTERNA 3MM" } else { "GOLA 3MM" }, path, false).insert.unwrap().edge, edge, "{path}"); }
        // Il ritorno allo zero, anche un asse per volta, e l'avvicinamento non sono lama.
        for (path, internal) in [("G0 X64. Z-40.\nG1 X50. F0.05\nG0 X64.\n", false), ("G0 X500. Z-40.\nX64.\nG1 X50. F0.05\nG0 X64.\nX500.\nZ300.\n", false), ("G0 X29. Z5.\nZ-20.\nG1 X36. F0.05\nG0 X29.\nZ5.\nX500.\nZ300.\n", true)] {
            assert_eq!(sized(if internal { "GOLA INTERNA 3MM" } else { "GOLA 3MM" }, path, false).insert.unwrap().edge, if internal { 5.5 } else { 20.0 }, "{path}");
        }
        // Maschio M12: 12 mm, lungo quanto il foro; sullo slittone lo stelo scende con la passata.
        let tap = sized("MASCHIO M12X1.75", "G0 X0. Z8.\nG1 Z-60. F1.75\nG0 Z8.\n", false);
        assert_eq!((tap.diameter, tap.shoulder_length, tap.stickout), (12.0, 66.0, 76.0));
        assert_eq!([false, true].map(|ram| sized("CNMG 120408", "G0 X50. Z2.\nG1 Z-75. F0.2\n", ram).overall_length), [125.0, 141.0]);
    }

    #[test]
    fn library_rejects_bad_inserts() {
        let v = |c: &str, edit: &dyn Fn(&mut serde_json::Value)| {
            let mut v = serde_json::to_value(lathe_tool_from_comment(&describe_tool(1.0, c)).unwrap()).unwrap();
            edit(&mut v);
            crate::tools::validate_tool(&v)
        };
        assert!(v("CNMG 120408", &|v| { v.as_object_mut().unwrap().remove("insert"); }).is_err());
        assert!(v("GOLA 3MM", &|v| v["insert"]["width"] = 0.0.into()).is_err());
        assert!(v("CNMG 120408", &|v| v["insert"]["shape"] = "X".into()).is_err());
        assert!(v("CNMG 120408", &|v| v["insert"]["noseRadius"] = 7.0.into()).is_err());
        // Il tagliente secondario non può scendere sotto la punta: 80° + 101° > 180°.
        assert!(v("CNMG 120408", &|v| v["insert"]["lead"] = 101.0.into()).is_err());
        // Diametro e tagliente seguono l'inserto; un inserto su una fresa sparisce.
        let t = v("CNMG 120408", &|v| { v["insert"]["edge"] = 16.0.into(); v["diameter"] = 3.0.into(); }).unwrap();
        assert_eq!((t.diameter, t.cutting_length, t.stickout), (16.0, 16.0, 16.0));
        let mut mill = serde_json::to_value(crate::tools::tool_from_comment(&describe_tool(1.0, "D10")).unwrap()).unwrap();
        mill["insert"] = serde_json::to_value(t.insert).unwrap();
        assert_eq!(crate::tools::validate_tool(&mill).unwrap().insert, None);
        // Un utensile salvato prima del campo `internal` lo prende dal nome; una scelta scritta resta.
        let internal = |edit: &dyn Fn(&mut serde_json::Value)| v("GOLA INTERNA 3MM", edit).unwrap().insert.unwrap().internal;
        assert!(internal(&|v| { v["insert"].as_object_mut().unwrap().remove("internal"); }) && !internal(&|v| v["insert"]["internal"] = false.into()));
        assert!(!internal(&|v| { v["insert"].as_object_mut().unwrap().remove("internal"); v["name"] = "Troncatore 3 mm".into(); v["description"] = "Troncatore esterno, refrigerazione interna".into(); }));
    }

    #[test]
    fn silhouettes_touch_the_programmed_point() {
        // La punta teorica sta sul punto programmato: la sagoma tocca x = 0 e z = 0 e sta tutta sopra e a destra.
        for shape in ["C", "D", "V", "T", "W", "S", "R"] {
            let i = Insert { shape: shape.into(), nose_radius: if shape == "R" { 6.0 } else { 0.8 }, edge: 12.0, lead: if shape == "S" { 75.0 } else { 93.0 }, width: 0.0, internal: false };
            let p = insert_silhouette("turning", &i);
            let b = bounds(&p);
            assert!(area(&p) > 0.0, "{shape} antiorario");
            assert!(b[0].abs() < 1e-9 && b[2] > 3.0, "{shape} {b:?}");
            if shape != "S" { assert!(b[1].abs() < 1e-9, "{shape} {b:?}"); }
            // Interna: specchio in X.
            let q = bounds(&insert_silhouette("boring", &i));
            assert!(q[2].abs() < 1e-9 && q[0] < -3.0);
        }
        // Rombo 80° a 95°: lo spigolo principale sale quasi verticale, il secondario va indietro lungo Z (5° di spoglia).
        let c = insert_silhouette("turning", &Insert { shape: "C".into(), nose_radius: 0.0, edge: 10.0, lead: 95.0, width: 0.0, internal: false });
        assert!(c.iter().any(|p| (p[0] - 10.0 * 95f64.to_radians().sin()).abs() < 1e-9 && (p[1] + 10.0 * 95f64.to_radians().cos()).abs() < 1e-9));
        let g = bounds(&insert_silhouette("grooving", &Insert { shape: "S".into(), nose_radius: 0.2, edge: 20.0, lead: 90.0, width: 3.0, internal: false }));
        assert!(g[0].abs() < 1e-9 && g[1].abs() < 1e-9 && (g[3] - 3.0).abs() < 1e-9);
        let d = bounds(&axial_silhouette(5.0, 118.0, 0.0, 50.0));
        assert_eq!(d, [-5.0, 0.0, 5.0, 50.0]);
    }

    #[test]
    fn sweep_is_the_hull_of_both_ends() {
        let sq = vec![[0.0, 0.0], [1.0, 0.0], [1.0, 1.0], [0.0, 1.0]];
        let s = swept(&sq, [0.0, 0.0], [0.0, -10.0]);
        assert!((area(&s) - 11.0).abs() < 1e-12 && s.len() == 4);
        let d = swept(&sq, [0.0, 0.0], [3.0, -4.0]);
        assert!((area(&d) - (1.0 + 3.0 + 4.0)).abs() < 1e-12);
        assert_eq!(hull(vec![[0.0, 0.0], [1.0, 1.0], [2.0, 2.0]]).len(), 2);
    }
}
