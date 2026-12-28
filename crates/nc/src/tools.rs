//! Modello utensile e libreria di base:
//! stessa struttura dati, stesse validazioni e stesso catalogo della prima versione.

use crate::gcode::{SimToolType, ToolHint, describe_tool};
use crate::lathe_tools::{Insert, insert_angle, is_lathe_tool};
use crate::i18n::{Lang, lang, separators, tr};
use crate::{js, tk, trf};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::sync::LazyLock;

pub const CAD_TOOL_TYPES: [(&str, &str); 6] = [
    ("end-mill", tk!("Fresa a candela")), ("ball-mill", tk!("Fresa sferica")), ("bull-nose", tk!("Fresa torica")), ("face-mill", tk!("Fresa a spianare")),
    ("drill", tk!("Punta")), ("chamfer-mill", tk!("Fresa per smussi")),
];
/// Frese per sottosquadri: tipi di quest'app oltre la prima versione, fuori da `CAD_TOOL_TYPES` (che resta uguale a nc-core
/// per i casi dorati). La testa taglia, il collo (`neck_diameter`) è più stretto.
pub const UNDERCUT_TOOL_TYPES: [(&str, &str); 2] = [("t-slot", tk!("Fresa a T")), ("lollipop", tk!("Fresa lollipop"))];
/// Tutti i tipi dell'app, nell'ordine dei menu: frese e punte, poi gli utensili da tornio.
pub fn tool_types() -> impl Iterator<Item = &'static (&'static str, &'static str)> {
    CAD_TOOL_TYPES.iter().chain(UNDERCUT_TOOL_TYPES.iter()).chain(crate::lathe_tools::LATHE_TOOL_TYPES.iter())
}
pub fn is_undercut(kind: &str) -> bool { UNDERCUT_TOOL_TYPES.iter().any(|(k, _)| *k == kind) }
pub const COOLANTS: [(&str, &str); 9] = [
    ("off", tk!("Spento")), ("flood", tk!("Getto d’acqua")), ("mist", tk!("Nebulizzato")), ("tool", tk!("Attraverso l’utensile")),
    ("air", tk!("Aria")), ("air-tool", tk!("Aria attraverso l’utensile")), ("suction", tk!("Aspirazione")),
    ("flood-mist", tk!("Getto e nebulizzato")), ("flood-tool", tk!("Getto e attraverso")),
];
pub const HOLDER_TYPES: [(&str, &str); 5] = [("collet", tk!("Pinza ER")), ("shrink", tk!("Calettamento termico")), ("weldon", "Weldon"), ("arbor", tk!("Mandrino porta-frese")), ("none", tk!("Nessuno"))];
pub const BASE_LIBRARY_ID: &str = "cad-base-mills";
pub const BASE_DRILLS_ID: &str = "tm-base-drills";
pub const BASE_LATHE_ID: &str = "tm-base-lathe";
pub const USER_LIBRARY_ID: &str = "my-tools";
pub const TOOLS_FILE_FORMAT: &str = "toolmotion-tools";

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CutPreset {
    pub id: String,
    pub name: String,
    pub spindle: f64,
    pub feed: f64,
    pub plunge_feed: f64,
    pub coolant: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ramp_spindle: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_in_feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_out_feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub transition_feed: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub ramp_feed: Option<f64>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Tool {
    pub id: String,
    pub library_id: String,
    pub revision: i64,
    pub tool_number: i64,
    pub name: String,
    #[serde(rename = "type")]
    pub kind: String,
    pub diameter: f64,
    pub corner_radius: f64,
    pub shank_diameter: f64,
    pub cutting_length: f64,
    pub shoulder_length: f64,
    pub overall_length: f64,
    pub flutes: i64,
    pub description: String,
    pub vendor: String,
    pub product_id: String,
    pub product_url: String,
    pub holder_id: String,
    pub stickout: f64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub tip_angle: Option<f64>,
    /// Solo frese per sottosquadri: diametro del collo, fra la testa e `shoulder_length`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub neck_diameter: Option<f64>,
    pub presets: Vec<CutPreset>,
    /// Solo utensili da tornio (`lathe_tools`): l'inserto. Diametro e lunghezza tagliente ne riportano il tagliente.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub insert: Option<crate::lathe_tools::Insert>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolLibrary {
    pub id: String,
    pub name: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub base: Option<bool>,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolLibraryData { pub libraries: Vec<ToolLibrary>, pub tools: Vec<Tool> }

// ---------------- Portautensili (tronchi di cono dal naso verso il mandrino) ----------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct HolderSegment { pub d1: f64, pub d2: f64, pub h: f64 }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Holder { pub id: String, pub name: String, pub kind: String, pub segments: Vec<HolderSegment> }
fn holder(id: &str, name: &str, kind: &str, segments: &[[f64; 3]]) -> Holder {
    Holder { id: id.into(), name: name.into(), kind: kind.into(), segments: segments.iter().map(|&[d1, d2, h]| HolderSegment { d1, d2, h }).collect() }
}
pub static BASE_HOLDERS: LazyLock<Vec<Holder>> = LazyLock::new(|| vec![
    holder("none", tk!("Nessun portautensile"), "none", &[]),
    holder("er16-sk40", tk!("Pinza ER16 · SK40"), "collet", &[[22.0, 28.0, 30.0], [44.0, 44.0, 18.0], [63.0, 63.0, 16.0]]),
    holder("er25-sk40", tk!("Pinza ER25 · SK40"), "collet", &[[35.0, 42.0, 32.0], [50.0, 50.0, 18.0], [63.0, 63.0, 16.0]]),
    holder("er32-sk40", tk!("Pinza ER32 · SK40"), "collet", &[[42.0, 50.0, 35.0], [50.0, 50.0, 15.0], [63.0, 63.0, 16.0]]),
    holder("er40-sk40", tk!("Pinza ER40 · SK40"), "collet", &[[50.0, 63.0, 40.0], [63.0, 63.0, 16.0]]),
    holder("shrink-6-hsk63", tk!("Calettamento Ø6 · HSK63"), "shrink", &[[21.0, 27.0, 60.0], [27.0, 40.0, 25.0], [63.0, 63.0, 20.0]]),
    holder("shrink-12-hsk63", tk!("Calettamento Ø12 · HSK63"), "shrink", &[[24.0, 32.0, 70.0], [32.0, 44.0, 20.0], [63.0, 63.0, 20.0]]),
    holder("shrink-20-hsk63", tk!("Calettamento Ø20 · HSK63"), "shrink", &[[33.0, 44.0, 75.0], [44.0, 50.0, 15.0], [63.0, 63.0, 20.0]]),
    holder("weldon-20-sk40", "Weldon Ø20 · SK40", "weldon", &[[52.0, 52.0, 50.0], [63.0, 63.0, 16.0]]),
    holder("arbor-22-sk40", tk!("Porta-frese Ø22 · SK40"), "arbor", &[[40.0, 40.0, 25.0], [63.0, 63.0, 16.0]]),
]);
pub fn holder_by_id(id: Option<&str>) -> &'static Holder { BASE_HOLDERS.iter().find(|h| Some(h.id.as_str()) == id).unwrap_or(&BASE_HOLDERS[0]) }
pub fn default_holder_for(kind: &str, shank_diameter: f64) -> &'static str {
    if kind == "face-mill" { "arbor-22-sk40" } else if shank_diameter <= 10.0 { "er16-sk40" } else if shank_diameter <= 16.0 { "er25-sk40" } else { "er32-sk40" }
}

// ---------------- Modello ----------------

fn new_tool_value(library_id: &str, tool_number: f64, tool_id: Option<&str>, preset_id: Option<&str>) -> Value {
    // Come i parametri predefiniti di JavaScript: prima l'id dell'utensile, poi quello del preset.
    let tool_id = tool_id.map_or_else(js::uid, String::from);
    let preset_id = preset_id.map_or_else(js::uid, String::from);
    json!({ "id": tool_id, "libraryId": library_id, "revision": 0, "toolNumber": tool_number, "name": "Fresa a candela Ø6 mm",
        "type": "end-mill", "diameter": 6, "cornerRadius": 0, "shankDiameter": 6,
        "cuttingLength": 20, "shoulderLength": 25, "overallLength": 60, "flutes": 2,
        "description": "", "vendor": "", "productId": "", "productUrl": "",
        "holderId": "er16-sk40", "stickout": 35,
        "presets": [{ "id": preset_id, "name": tk!("Default"), "spindle": 8000, "feed": 400, "plungeFeed": 100, "coolant": "off" }] })
}
/// Utensile nuovo (non validato, come nella prima versione: il numero può essere qualsiasi).
pub fn new_tool(library_id: &str, tool_number: f64, tool_id: Option<&str>, preset_id: Option<&str>) -> Value {
    let mut v = new_tool_value(library_id, tool_number, tool_id, preset_id);
    translate_texts(&mut v);
    v
}
/// I testi della libreria di base nella lingua di adesso: da qui sono dell'utente, che li modifica.
fn translate_texts(v: &mut Value) {
    v["name"] = tool_name(v["name"].as_str().unwrap_or("")).into();
    v["description"] = tr(v["description"].as_str().unwrap_or("")).into();
    for p in v["presets"].as_array_mut().into_iter().flatten() { p["name"] = tr(p["name"].as_str().unwrap_or("")).into(); }
}

fn text(v: &Value, max: usize) -> bool { v.as_str().is_some_and(|s| js::len(s) <= max) }
fn id_ok(v: &Value) -> bool { text(v, 80) && v.as_str().is_some_and(|s| re!(r"^[a-zA-Z0-9_-]+$").is_match(s)) }
fn positive(v: &Value) -> bool { v.as_f64().is_some_and(|x| x.is_finite() && x > 0.0 && x <= 100000.0) }
fn nonnegative(v: &Value) -> bool { v.as_f64().is_some_and(|x| x.is_finite() && x >= 0.0 && x <= 1000000.0) }
fn integer(v: &Value) -> Option<f64> { v.as_f64().filter(|x| x.is_finite() && x.fract() == 0.0) }
fn n(v: &Value) -> f64 { v.as_f64().unwrap_or(f64::NAN) }
/// Proprietà presente (anche null), come `!== undefined` su un oggetto letto da JSON.
fn present<'a>(o: &'a Value, k: &str) -> Option<&'a Value> { o.as_object().and_then(|m| m.get(k)) }

/// Inserto di un utensile da tornio: forma ISO, tagliente, raggio di punta, registrazione e larghezza delle gole.
fn lathe_insert(kind: &str, source: &Value) -> Result<Insert, String> {
    let bad = || tr("Controlla forma, tagliente, raggio di punta e angoli dell’inserto").to_string();
    let mut i: Insert = present(source, "insert").and_then(|v| serde_json::from_value(v.clone()).ok()).ok_or_else(bad)?;
    if source["insert"].get("internal").is_none() { i.internal = ["name", "description"].iter().any(|k| source[*k].as_str().is_some_and(|t| crate::lathe_tools::not_coolant(&t.to_uppercase()).contains("INTERN"))); }
    // Gole e filetti hanno sagome proprie: forma e registrazione fisse, come dal commento.
    match kind {
        "grooving" => { i.shape = "S".into(); i.lead = 90.0; }
        "threading" => { i.shape = "T".into(); i.lead = 90.0; i.width = 0.0; }
        _ => (i.width, i.internal) = (0.0, false),
    }
    if i.shape == "R" { i.nose_radius = i.edge / 2.0; }
    let within = |x: f64, lo: f64, hi: f64| x.is_finite() && x >= lo && x <= hi;
    // Registrazione: il tagliente secondario non deve scendere sotto la punta (κr + angolo dell'inserto ≤ 180°).
    let ok = ["C", "D", "V", "T", "W", "S", "R"].contains(&i.shape.as_str()) && within(i.edge, 1.0, 100.0) && within(i.nose_radius, 0.0, i.edge / 2.0)
        && (i.shape == "R" || within(i.lead, 1.0, 180.0 - insert_angle(&i.shape)))
        && (kind != "grooving" || within(i.width, 0.1, 30.0) && i.nose_radius <= i.width / 2.0);
    if ok { Ok(i) } else { Err(bad()) }
}

pub fn validate_tool(source: &Value) -> Result<Tool, String> {
    let kind = source["type"].as_str().unwrap_or("");
    let insert = if is_lathe_tool(kind) { Some(lathe_insert(kind, source)?) } else { None };
    // Tornio: diametro, tagliente e sporgenza seguono l'inserto, un solo tagliente, nessun portautensile da fresa
    // (lo dà la torretta); l'angolo è quello dell'inserto, fuori dall'intervallo delle punte.
    let lathe_source;
    let source = match &insert {
        Some(i) => {
            let mut v = source.clone();
            for (k, x) in [("diameter", i.edge), ("cuttingLength", i.edge), ("stickout", i.edge), ("cornerRadius", 0.0), ("flutes", 1.0)] { v[k] = x.into(); }
            v["shoulderLength"] = source["overallLength"].clone();
            v["holderId"] = "none".into();
            v.as_object_mut().map(|o| o.remove("tipAngle"));
            lathe_source = v;
            &lathe_source
        }
        None => source,
    };
    let s = |k: &str| &source[k];
    let name_ok = s("name").as_str().is_some_and(|x| js::len(x) <= 120 && !x.trim().is_empty());
    let tool_number = integer(s("toolNumber"));
    let revision = integer(s("revision")).filter(|r| r.abs() <= 9007199254740991.0);
    let flutes = integer(s("flutes"));
    let url = s("productUrl");
    let presets = s("presets").as_array();
    let bad = !source.is_object() || !id_ok(s("id")) || !id_ok(s("libraryId")) || !name_ok || !tool_types().any(|(k, _)| *k == kind)
        || !tool_number.is_some_and(|t| (1.0..=999999.0).contains(&t))
        || !revision.is_some_and(|r| r >= 0.0)
        || !["diameter", "shankDiameter", "cuttingLength", "shoulderLength", "overallLength"].iter().all(|k| positive(s(k)))
        || !nonnegative(s("cornerRadius")) || n(s("cornerRadius")) > n(s("diameter")) / 2.0
        || n(s("cuttingLength")) > n(s("shoulderLength")) || n(s("shoulderLength")) > n(s("overallLength"))
        || !flutes.is_some_and(|f| (1.0..=100.0).contains(&f))
        || !text(s("description"), 2000) || !text(s("vendor"), 120) || !text(s("productId"), 120) || !text(url, 2048)
        || (js::truthy(url) && !re!(r"(?i)^https?://\S+$").is_match(url.as_str().unwrap_or("")))
        || !presets.is_some_and(|p| !p.is_empty() && p.len() <= 50);
    if bad { return Err(tr("Controlla nome, tipo, dimensioni e dati dell’utensile").into()); }
    let (d, cr, cut, overall) = (n(s("diameter")), n(s("cornerRadius")), n(s("cuttingLength")), n(s("overallLength")));
    if kind == "ball-mill" && (cr - d / 2.0).abs() > 1e-6 { return Err(tr("Il raggio della fresa sferica deve essere metà del diametro").into()); }
    if !matches!(kind, "ball-mill" | "bull-nose" | "t-slot" | "lollipop") && cr != 0.0 { return Err(tr("Il raggio angolo è disponibile solo per frese sferiche e toriche").into()); }
    let neck = present(source, "neckDiameter").and_then(Value::as_f64);
    if is_undercut(kind) && !neck.is_some_and(|x| x.is_finite() && x > 0.0 && x < d) { return Err(tr("Il diametro del collo deve essere minore del diametro").into()); }
    if kind == "lollipop" && ((cr - d / 2.0).abs() > 1e-6 || (cut - d).abs() > 1e-6) { return Err(tr("Nella fresa lollipop raggio angolo e lunghezza tagliente seguono il diametro della sfera").into()); }
    if kind == "t-slot" && cr > cut / 2.0 { return Err(tr("Il raggio angolo della fresa a T non può superare metà dello spessore").into()); }
    if (kind == "ball-mill" || kind == "bull-nose") && cut < cr { return Err(tr("La lunghezza tagliente non può essere inferiore al raggio angolo").into()); }
    let tip = present(source, "tipAngle");
    let tip_or = |dflt: f64| match tip { None | Some(Value::Null) => dflt, Some(v) => n(v) };
    if kind == "drill" && cut < d / 2.0 / (tip_or(118.0) * std::f64::consts::PI / 360.0).tan() { return Err(tr("Lunghezza tagliente inferiore alla punta conica").into()); }
    if tip.is_some() && !tip.and_then(Value::as_f64).is_some_and(|a| a.is_finite() && (60.0..=175.0).contains(&a)) { return Err(tr("Angolo punta: da 60 a 175 gradi").into()); }
    let stickout = match present(source, "stickout") { None | Some(Value::Null) => Value::from(overall.min(n(s("shoulderLength")) + 10.0)), Some(v) => v.clone() };
    if !positive(&stickout) || n(&stickout) < cut || n(&stickout) > overall { return Err(tr("Sporgenza: tra lunghezza tagliente e lunghezza totale").into()); }
    let mut ids: Vec<String> = Vec::new();
    let mut out_presets = Vec::new();
    for p in presets.unwrap() {
        let pid = p["id"].as_str().unwrap_or("");
        let coolant = p["coolant"].as_str().unwrap_or("");
        let pname_ok = p["name"].as_str().is_some_and(|x| js::len(x) <= 120 && !x.trim().is_empty());
        if !js::truthy(p) || !id_ok(&p["id"]) || ids.iter().any(|x| x == pid) || !pname_ok || !positive(&p["spindle"]) || !positive(&p["feed"]) || !positive(&p["plungeFeed"])
            || !COOLANTS.iter().any(|(c, _)| *c == coolant) { return Err(tr("Dati di taglio non validi").into()); }
        let mut opt = [None; 5];
        for (slot, key) in opt.iter_mut().zip(["rampSpindle", "leadInFeed", "leadOutFeed", "transitionFeed", "rampFeed"]) {
            match present(p, key) {
                None | Some(Value::Null) => {}
                Some(v) => { if !positive(v) { return Err(tr("Dati di taglio non validi").into()); } *slot = v.as_f64(); }
            }
        }
        ids.push(pid.into());
        out_presets.push(CutPreset { id: pid.into(), name: p["name"].as_str().unwrap().trim().into(), spindle: n(&p["spindle"]), feed: n(&p["feed"]), plunge_feed: n(&p["plungeFeed"]),
            coolant: coolant.into(), ramp_spindle: opt[0], lead_in_feed: opt[1], lead_out_feed: opt[2], transition_feed: opt[3], ramp_feed: opt[4] });
    }
    let shank = n(s("shankDiameter"));
    let holder_id = s("holderId").as_str().filter(|h| BASE_HOLDERS.iter().any(|b| b.id == *h)).unwrap_or_else(|| default_holder_for(kind, shank));
    let tip_angle = match kind { "drill" => Some(tip_or(118.0)), "chamfer-mill" => Some(tip_or(90.0)), _ => insert.as_ref().map(|i| insert_angle(&i.shape)) };
    let st = |k: &str| s(k).as_str().unwrap().to_string();
    Ok(Tool {
        id: st("id"), library_id: st("libraryId"), revision: revision.unwrap() as i64, tool_number: tool_number.unwrap() as i64, name: st("name").trim().into(), kind: kind.into(),
        diameter: d, corner_radius: cr, shank_diameter: shank, cutting_length: cut, shoulder_length: n(s("shoulderLength")), overall_length: overall, flutes: flutes.unwrap() as i64,
        description: st("description"), vendor: st("vendor"), product_id: st("productId"), product_url: st("productUrl"),
        holder_id: holder_id.into(), stickout: n(&stickout), tip_angle, neck_diameter: neck.filter(|_| is_undercut(kind)), presets: out_presets, insert,
    })
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CuttingMetrics { pub surface_speed: f64, pub feed_per_tooth: f64 }
pub fn cutting_metrics(diameter: f64, flutes: f64, spindle: f64, feed: f64) -> CuttingMetrics {
    CuttingMetrics { surface_speed: std::f64::consts::PI * diameter * spindle / 1000.0, feed_per_tooth: feed / (flutes * spindle) }
}
pub fn copy_tool(source: &Tool, library_id: &str, tool_number: f64) -> Result<Tool, String> {
    let tool = validate_tool(&serde_json::to_value(source).unwrap())?;
    let mut v = serde_json::to_value(&tool).unwrap();
    v["id"] = js::uid().into();
    v["libraryId"] = library_id.into();
    v["toolNumber"] = tool_number.into();
    v["revision"] = 0.into();
    translate_texts(&mut v);
    for p in v["presets"].as_array_mut().unwrap() { p["id"] = js::uid().into(); }
    validate_tool(&v)
}
fn fmt_mm(v: f64) -> String { js::fmt(js::round(v * 1000.0) / 1000.0).replacen('.', ",", 1) }
/// Tipo dell'utensile nella lingua dell'interfaccia.
pub fn type_label(kind: &str) -> &'static str { tr(raw_type_label(kind)) }
/// In italiano, per i nomi che restano nei dati: li traduce `tool_name` quando si mostrano.
fn raw_type_label(kind: &str) -> &'static str {
    tool_types().find(|(k, _)| *k == kind).map_or("", |(_, v)| v)
}
/// Nome di un utensile da mostrare: quelli composti dall'app («Fresa torica Ø6 R0.5 mm · corta · 4 taglienti») si
/// traducono a pezzi, quelli dell'utente restano come sono.
pub fn tool_name(name: &str) -> String {
    let whole = tr(name);
    if lang() == Lang::It || whole != name { return whole.into(); }
    let Some((kind, rest)) = name.split_once(" Ø") else { return name.into() };
    if !tool_types().map(|t| t.1).chain(["Punta elicoidale", "Punta da centri", "Punta in metallo duro"]).any(|k| k == kind) { return name.into(); }
    let (size, label) = rest.split_once(" · ").map_or((rest, None), |(s, l)| (s, Some(l)));
    let size = size.replace([',', '.'], &separators().0.to_string());
    format!("{} Ø{size}{}", tr(kind), label.map_or(String::new(), |l| format!(" · {}", tr(l))))
}

/// Mozzo di una fresa a spianare: si monta sul naso del portafresa e lo spazio fra i due è tutto corpo, non un perno
/// largo quanto il foro. Zero per gli altri utensili.
// shortcut: 0,7 volte il diametro, alto quanto la sporgenza (23 mm in quelle di base, i cui dati sono fissati dai casi
// dorati); un campo apposta nell'utensile se servono frese con il mozzo misurato.
fn hub(t: &Tool) -> f64 { if t.kind == "face-mill" { 0.35 * t.diameter } else { 0.0 } }
/// Raggio dell'utensile fra la spalla e il portautensile: il gambo, o il mozzo delle frese a spianare.
pub fn shank_radius(t: &Tool) -> f64 { (t.shank_diameter / 2.0).max(hub(t)) }
/// Collo dell'utensile: raggio e quota dalla punta a cui esce dal tagliente. Nelle frese per sottosquadri è il collo
/// vero, che esce dal raccordo alto della testa (dalla sfera nella lollipop); nelle altre quello presunto dal gambo, e
/// nelle frese a spianare almeno il mozzo.
pub fn neck_of(t: &Tool) -> (f64, f64) {
    let Some(n) = t.neck_diameter.filter(|_| is_undercut(&t.kind)) else { return ((t.shank_diameter.min(t.diameter) * 0.45).max(hub(t)), t.cutting_length) };
    let (r, rc, rn) = (t.diameter / 2.0, t.corner_radius, n / 2.0);
    let over = (rn - (r - rc)).max(0.0);
    (rn, t.cutting_length - rc + (rc * rc - over * over).max(0.0).sqrt())
}
pub fn tool_label(kind: &str, diameter: f64, corner_radius: f64) -> String {
    let r = if corner_radius != 0.0 && !corner_radius.is_nan() && kind == "bull-nose" { format!(" R{}", fmt_mm(corner_radius)) } else { String::new() };
    format!("{} Ø{}{r}", raw_type_label(kind), fmt_mm(diameter))
}

// ---------------- Libreria di base ----------------

struct Def { kind: &'static str, d: f64, cr: Option<f64>, variant: Option<&'static str>, label: Option<&'static str>, cut: Option<f64>, shoulder: Option<f64>, overall: Option<f64>, flutes: Option<f64> }
fn def(kind: &'static str, d: f64) -> Def { Def { kind, d, cr: None, variant: None, label: None, cut: None, shoulder: None, overall: None, flutes: None } }

pub static BASE_TOOLS: LazyLock<Vec<Tool>> = LazyLock::new(|| {
    let mut defs: Vec<Def> = Vec::new();
    defs.extend([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0, 12.0, 16.0, 20.0].map(|d| def("end-mill", d)));
    defs.extend([2.0, 3.0, 4.0, 6.0, 8.0, 10.0, 12.0].map(|d| def("ball-mill", d)));
    defs.extend([[6.0, 0.5], [8.0, 1.0], [10.0, 1.0], [12.0, 2.0], [16.0, 2.0], [20.0, 3.0]].map(|[d, cr]| Def { cr: Some(cr), ..def("bull-nose", d) }));
    defs.extend([20.0, 32.0, 40.0, 50.0, 63.0].map(|d| def("face-mill", d)));
    defs.extend([6.0, 10.0, 16.0].map(|d| def("chamfer-mill", d)));
    for d in [6.0, 8.0, 10.0, 12.0] {
        defs.push(Def { variant: Some("short-4z"), label: Some(tk!("corta · 4 taglienti")), cut: Some(d * 1.5), overall: Some(d * 1.5 + 40.0), flutes: Some(4.0), ..def("end-mill", d) });
        defs.push(Def { variant: Some("long-4z"), label: Some(tk!("lunga · 4 taglienti")), cut: Some(d * 4.0), overall: Some(d * 4.0 + 40.0), flutes: Some(4.0), ..def("end-mill", d) });
    }
    defs.extend([4.0, 6.0, 8.0, 10.0].map(|d| Def { variant: Some("long-2z"), label: Some(tk!("lunga · 2 taglienti")), cut: Some(d * 4.0), overall: Some(d * 4.0 + 40.0), flutes: Some(2.0), ..def("ball-mill", d) }));
    defs.extend([[6.0, 0.5], [8.0, 1.0], [10.0, 1.0], [12.0, 2.0]].map(|[d, cr]| Def { cr: Some(cr), variant: Some("long-4z"), label: Some(tk!("lunga · 4 taglienti")), cut: Some(d * 4.0), overall: Some(d * 4.0 + 40.0), flutes: Some(4.0), ..def("bull-nose", d) }));
    defs.extend([6.0, 8.0, 10.0, 12.0].map(|d| Def { variant: Some("medium-3z"), label: Some(tk!("media · 3 taglienti")), cut: Some(d * 3.0), overall: Some(d * 3.0 + 35.0), flutes: Some(3.0), ..def("end-mill", d) }));
    defs.extend([4.0, 6.0, 8.0, 10.0].map(|d| Def { variant: Some("long-shoulder-2z"), label: Some(tk!("spalla lunga · 2 taglienti")), cut: Some(d * 1.5), shoulder: Some(d * 6.0), overall: Some(d * 6.0 + 35.0), flutes: Some(2.0), ..def("ball-mill", d) }));
    defs.extend([6.0, 8.0, 10.0, 12.0].map(|d| Def { cr: Some(0.25), variant: Some("short-4z"), label: Some(tk!("corta · 4 taglienti")), cut: Some(d * 1.5), overall: Some(d * 1.5 + 35.0), flutes: Some(4.0), ..def("bull-nose", d) }));
    let mut tools: Vec<Tool> = defs.iter().enumerate().map(|(index, df)| {
        let (kind, d) = (df.kind, df.d);
        let cr = if kind == "ball-mill" { d / 2.0 } else { df.cr.unwrap_or(0.0) };
        let id = format!("base-{kind}-{}-{}{}", js::fmt(d), js::fmt(cr), df.variant.map_or(String::new(), |v| format!("-{v}"))).replace('.', "_");
        let cut = df.cut.unwrap_or(if kind == "face-mill" { 8.0 } else if kind == "chamfer-mill" { d } else { 6f64.max(50f64.min(d * 2.5)) });
        let shoulder = df.shoulder.unwrap_or(cut + 5.0);
        let overall = df.overall.unwrap_or(40f64.max(cut + 30.0));
        let mut v = new_tool_value(BASE_LIBRARY_ID, (index + 1) as f64, Some(&id), Some(&format!("{id}-preset")));
        let name = format!("{} Ø{}{} mm{}", raw_type_label(kind), js::fmt(d), if cr != 0.0 { format!(" R{}", js::fmt(cr)) } else { String::new() }, df.label.map_or(String::new(), |l| format!(" · {l}")));
        for (k, x) in [("name", json!(name)), ("type", json!(kind)), ("diameter", json!(d)), ("cornerRadius", json!(cr)), ("shankDiameter", json!(if kind == "face-mill" { 16.0 } else { 3f64.max(d) })),
            ("cuttingLength", json!(cut)), ("shoulderLength", json!(shoulder)), ("overallLength", json!(overall)), ("stickout", json!(overall.min(shoulder + 10.0))),
            ("flutes", json!(df.flutes.unwrap_or(if kind == "face-mill" { 4.0 } else if kind == "chamfer-mill" { 3.0 } else { 2.0 }))),
            ("description", json!(tk!("Modello metrico generico della libreria base. Copia nella libreria locale per adattare dimensioni e dati di taglio al tuo utensile."))),
            ("holderId", Value::Null)] { v[k] = x; }
        v["presets"][0]["name"] = tk!("Da configurare").into();
        validate_tool(&v).unwrap()
    }).collect();
    for (index, d) in [3.3, 4.2, 5.0, 6.0, 6.8, 8.0, 8.5, 10.0, 10.2, 12.0].into_iter().enumerate() {
        let id = format!("base-drill-{}", js::fmt(d)).replace('.', "_");
        let (cut, overall) = (js::round(d * 9.0), js::round(d * 9.0 + 40.0));
        let mut v = new_tool_value(BASE_DRILLS_ID, (index + 1) as f64, Some(&id), Some(&format!("{id}-preset")));
        for (k, x) in [("name", json!(format!("{} Ø{} mm · 118°", tk!("Punta elicoidale"), js::fmt(d).replacen('.', ",", 1)))), ("type", json!("drill")), ("diameter", json!(d)), ("cornerRadius", json!(0)),
            ("tipAngle", json!(118)), ("shankDiameter", json!(d)), ("cuttingLength", json!(cut)), ("shoulderLength", json!(cut + 2.0)), ("overallLength", json!(overall)),
            ("stickout", json!(cut + 10.0)), ("flutes", json!(2)), ("description", json!(tk!("Punta generica. Copiala per adattarla."))), ("holderId", Value::Null)] { v[k] = x; }
        let p = &mut v["presets"][0];
        p["name"] = tk!("Da configurare").into();
        p["spindle"] = js::round(25000.0 / d).into();
        p["feed"] = js::round(25000.0 / d * 0.1).into();
        p["plungeFeed"] = js::round(25000.0 / d * 0.1).into();
        tools.push(validate_tool(&v).unwrap());
    }
    debug_assert_eq!(tools.len(), PROTOTYPE_BASE_TOOLS);
    // Oltre la prima versione: i tipi e le misure che mancavano (frese a T e lollipop, smussatori a 60° e 120°, punte da centri
    // e in metallo duro, diametri grandi). In coda, così ids e numeri di quelli prima non cambiano.
    let mills: [(&str, f64, &str, &[(&str, f64)]); 17] = [
        ("end-mill", 25.0, "", &[]),
        ("ball-mill", 16.0, "", &[]), ("ball-mill", 20.0, "", &[]),
        ("bull-nose", 25.0, "", &[("cornerRadius", 4.0)]),
        ("face-mill", 80.0, "", &[("shankDiameter", 27.0)]), ("face-mill", 100.0, "", &[("shankDiameter", 32.0)]),
        ("chamfer-mill", 10.0, "60°", &[("tipAngle", 60.0)]), ("chamfer-mill", 10.0, "120°", &[("tipAngle", 120.0)]),
        ("t-slot", 16.0, "", &[("cuttingLength", 3.0), ("neckDiameter", 8.0), ("shankDiameter", 12.0)]),
        ("t-slot", 20.0, "", &[("cuttingLength", 5.0), ("neckDiameter", 10.0), ("shankDiameter", 16.0)]),
        ("t-slot", 25.0, "", &[("cuttingLength", 6.0), ("neckDiameter", 12.0), ("shankDiameter", 16.0)]),
        ("t-slot", 32.0, "", &[("cuttingLength", 8.0), ("neckDiameter", 16.0), ("shankDiameter", 20.0)]),
        ("lollipop", 3.0, "", &[]), ("lollipop", 4.0, "", &[]), ("lollipop", 6.0, "", &[]), ("lollipop", 8.0, "", &[]), ("lollipop", 10.0, "", &[]),
    ];
    let drills: [(f64, f64, &str); 7] = [(6.0, 90.0, tk!("Punta da centri")), (10.0, 90.0, tk!("Punta da centri")), (3.0, 140.0, tk!("Punta in metallo duro")), (5.0, 140.0, tk!("Punta in metallo duro")),
        (6.8, 140.0, tk!("Punta in metallo duro")), (8.5, 140.0, tk!("Punta in metallo duro")), (10.2, 140.0, tk!("Punta in metallo duro"))];
    let list = mills.iter().map(|&(kind, d, label, over)| (BASE_LIBRARY_ID, kind, d, label.to_string(), over.to_vec()))
        .chain(drills.iter().map(|&(d, tip, name, )| (BASE_DRILLS_ID, "drill", d, name.to_string(), vec![("tipAngle", tip), ("cuttingLength", js::round(d * if tip < 100.0 { 2.0 } else { 5.0 }))])));
    for (lib, kind, d, label, over) in list.collect::<Vec<_>>() {
        let mut v = serde_json::to_value(tool_from_comment(&ToolHint { num: 1.0, comment: String::new(), name: String::new(), dia: d, kind: SimToolType::Flat, cr: 0.0, angle: 0.0 }).unwrap()).unwrap();
        let get = |k: &str| over.iter().find(|(o, _)| *o == k).map(|x| x.1);
        let tip = get("tipAngle");
        let cr = match kind { "ball-mill" | "lollipop" => d / 2.0, _ => get("cornerRadius").unwrap_or(0.0) };
        let cut = get("cuttingLength").unwrap_or(match kind { "face-mill" => 8.0, "chamfer-mill" | "lollipop" => d, _ => 6f64.max(50f64.min(d * 2.5)) });
        let shoulder = match kind { "drill" => cut + 2.0, "t-slot" => cut + d, "lollipop" => 4.0 * d, _ => cut + 5.0 };
        let overall = 40f64.max(shoulder + 35.0);
        let number = tools.iter().filter(|t| t.library_id == lib).count() + 1;
        let id = format!("base-{kind}-{}-{}{}", js::fmt(d), js::fmt(tip.unwrap_or(cr)), if kind == "chamfer-mill" || kind == "drill" { "-tip" } else { "" }).replace('.', "_");
        let (fresh, preset) = (new_tool_value(lib, number as f64, Some(&id), Some(&format!("{id}-preset"))), v["presets"][0].clone());
        let mm = |x: f64| js::fmt(x).replacen('.', ",", 1);
        let name = if kind == "drill" { format!("{label} Ø{} mm · {}°", mm(d), js::fmt(tip.unwrap())) } else {
            format!("{} Ø{} mm{}{}", raw_type_label(kind), mm(d), if kind == "bull-nose" { format!(" R{}", mm(cr)) } else { String::new() }, if label.is_empty() { String::new() } else { format!(" · {label}") })
        };
        v = fresh;
        for (k, x) in [("name", json!(name)), ("type", json!(kind)), ("diameter", json!(d)), ("cornerRadius", json!(cr)), ("shankDiameter", json!(get("shankDiameter").unwrap_or(if kind == "lollipop" { d.max(6.0) } else { d.max(3.0) }))),
            ("cuttingLength", json!(cut)), ("shoulderLength", json!(shoulder)), ("overallLength", json!(overall)), ("stickout", json!(overall.min(shoulder + 10.0))),
            ("flutes", json!(match kind { "drill" => 2, "face-mill" => 5, "end-mill" | "bull-nose" => 4, "t-slot" => 6, _ => 3 })),
            ("description", json!(tk!("Modello metrico generico della libreria base. Copia nella libreria locale per adattare dimensioni e dati di taglio al tuo utensile."))),
            ("holderId", Value::Null)] { v[k] = x; }
        if let Some(t) = tip { v["tipAngle"] = t.into(); }
        if let Some(n) = get("neckDiameter") { v["neckDiameter"] = n.into(); } else if kind == "lollipop" { v["neckDiameter"] = (js::round(d * 6.0) / 10.0).into(); }
        v["presets"] = json!([preset]);
        v["presets"][0]["id"] = format!("{id}-preset").into();
        v["presets"][0]["name"] = tk!("Da configurare").into();
        tools.push(validate_tool(&v).unwrap());
    }
    // Tornio: inserti comuni dal riconoscitore dei commenti, con ids e numeri fissi.
    let lathe = [
        ("cnmg-120408", "CNMG 120408", tk!("Sgrossatore esterno CNMG 120408"), 25.0), ("dnmg-150608", "DNMG 150608", tk!("Copiatore esterno DNMG 150608"), 25.0),
        ("vnmg-160404", "VNMG 160404", tk!("Finitore esterno VNMG 160404"), 20.0), ("ccmt-060204", "BARENO CCMT 060204", tk!("Bareno Ø16 CCMT 060204"), 16.0),
        ("grooving-3", "GOLA 3MM", tk!("Gole e troncatura 3 mm"), 20.0), ("threading-60", "FILETTO", tk!("Filettatore esterno 60°"), 20.0),
    ];
    for (index, (key, comment, name, shank)) in lathe.into_iter().enumerate() {
        let t = crate::lathe_tools::lathe_tool_from_comment(&describe_tool(1.0, comment)).unwrap();
        let id = format!("base-lathe-{key}");
        let mut v = serde_json::to_value(Tool { library_id: BASE_LATHE_ID.into(), tool_number: index as i64 + 1, name: name.into(), shank_diameter: shank,
            description: tk!("Modello metrico generico della libreria base. Copia nella libreria locale per adattare inserto e dati di taglio al tuo utensile.").into(), ..t }).unwrap();
        v["id"] = id.clone().into();
        v["presets"][0]["id"] = format!("{id}-preset").into();
        v["presets"][0]["name"] = tk!("Da configurare").into();
        tools.push(validate_tool(&v).unwrap());
    }
    tools
});
/// Utensili di base della prima versione, in testa a `BASE_TOOLS` (i casi dorati confrontano solo questi).
pub const PROTOTYPE_BASE_TOOLS: usize = 70;
pub fn base_libraries() -> Vec<ToolLibrary> {
    vec![
        ToolLibrary { id: BASE_LIBRARY_ID.into(), name: tk!("Frese").into(), base: Some(true) }, ToolLibrary { id: BASE_DRILLS_ID.into(), name: tk!("Punte").into(), base: Some(true) },
        ToolLibrary { id: BASE_LATHE_ID.into(), name: tk!("Tornio").into(), base: Some(true) },
    ]
}
pub fn is_base_tool(id: &str) -> bool { BASE_TOOLS.iter().any(|t| t.id == id) }

// ---------------- Librerie personali (la persistenza è dell'app) ----------------

pub fn empty_tool_library_data() -> ToolLibraryData {
    ToolLibraryData { libraries: vec![ToolLibrary { id: USER_LIBRARY_ID.into(), name: tk!("I miei utensili").into(), base: None }], tools: vec![] }
}
pub fn next_tool_number(tools: &[Tool], library_id: &str) -> i64 {
    let mut n = 1;
    while tools.iter().any(|t| t.library_id == library_id && t.tool_number == n) { n += 1; }
    n
}
pub fn export_library(data: &ToolLibraryData, library_id: Option<&str>) -> String {
    let libraries: Vec<&ToolLibrary> = data.libraries.iter().filter(|l| library_id.is_none_or(|id| id.is_empty() || l.id == id)).collect();
    let tools: Vec<&Tool> = data.tools.iter().filter(|t| libraries.iter().any(|l| l.id == t.library_id)).collect();
    serde_json::to_string_pretty(&json!({ "format": TOOLS_FILE_FORMAT, "version": 1, "libraries": libraries, "tools": tools })).unwrap()
}
fn js_string(v: &Value) -> String {
    match v { Value::String(s) => s.clone(), Value::Number(x) => js::fmt(x.as_f64().unwrap()), Value::Bool(b) => b.to_string(), Value::Null => "null".into(), _ => "[object Object]".into() }
}
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Imported { pub data: ToolLibraryData, pub count: usize }
pub fn import_library_json(text: &str, data: &ToolLibraryData) -> Result<Imported, String> {
    // shortcut: il messaggio per un JSON malformato è quello di serde_json, non quello di JSON.parse.
    let doc: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    let (Some(libs), Some(tools)) = (doc["libraries"].as_array(), doc["tools"].as_array()) else { return Err(tr("File non riconosciuto: serve un export libreria ToolMotion (.json)").into()) };
    if doc["format"] != TOOLS_FILE_FORMAT || doc["version"].as_f64() != Some(1.0) { return Err(tr("File non riconosciuto: serve un export libreria ToolMotion (.json)").into()); }
    let mut out = data.clone();
    let mut map: HashMap<String, String> = HashMap::new();
    for lib in libs {
        let id = js::uid();
        let mut name = js::slice(&if js::truthy(&lib["name"]) { js_string(&lib["name"]) } else { tr("Libreria importata").into() }, 80);
        while out.libraries.iter().any(|l| l.name == name) { name = trf!("{} (importata)", name); }
        out.libraries.push(ToolLibrary { id: id.clone(), name, base: None });
        map.insert(lib["id"].to_string(), id);
    }
    let mut count = 0;
    for t in tools {
        let Some(lib) = map.get(&t["libraryId"].to_string()) else { continue };
        let mut v = t.clone();
        v["id"] = js::uid().into();
        v["libraryId"] = lib.clone().into();
        v["revision"] = 0.into();
        let presets: Vec<Value> = t["presets"].as_array().cloned().unwrap_or_default().into_iter().map(|mut p| { if p.is_object() { p["id"] = js::uid().into(); } p }).collect();
        v["presets"] = presets.into();
        out.tools.push(validate_tool(&v)?);
        count += 1;
    }
    Ok(Imported { data: out, count })
}

/// Gli utensili scritti da un plugin aggiunti alla libreria `dest`: `{ "tools": […], "warnings": […] }`, con gli utensili come
/// nell'export. Id e numero li dà l'app. Una misura che manca è un errore, non un valore predefinito; con un utensile
/// sbagliato non se ne aggiunge nessuno. Restituisce la libreria e gli avvisi.
pub fn add_plugin_tools(text: &str, data: &ToolLibraryData, dest: &str) -> Result<(ToolLibraryData, Vec<String>), String> {
    let doc: Value = serde_json::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| trf!("il plugin non ha scritto un JSON valido: {}", e))?;
    let tools = doc["tools"].as_array().filter(|t| !t.is_empty()).ok_or(tr("il plugin non ha dato nessun utensile"))?;
    if tools.len() > 5000 { return Err(tr("il plugin ha dato più di 5000 utensili").into()); }
    let mut out = data.clone();
    let mut number = 0;
    for (i, t) in tools.iter().enumerate() {
        let wrong = |e: &str| trf!("utensile {} «{}»: {}", i + 1, js::slice(t["name"].as_str().unwrap_or(""), 60), e);
        // `validate_tool` darebbe loro un valore predefinito; la sporgenza conta per gli urti.
        let kind = t["type"].as_str().unwrap_or("");
        if !is_lathe_tool(kind) && t["stickout"].is_null() { return Err(wrong(tr("manca stickout"))); }
        if matches!(kind, "drill" | "chamfer-mill") && t["tipAngle"].is_null() { return Err(wrong(tr("manca tipAngle"))); }
        if !t["holderId"].is_null() && !BASE_HOLDERS.iter().any(|h| t["holderId"] == h.id) { return Err(wrong(tr("holderId sconosciuto"))); }
        number += 1;
        while data.tools.iter().any(|t| t.tool_number == number && t.library_id == dest) { number += 1; }
        let mut v = t.clone();
        let Some(o) = v.as_object_mut() else { return Err(trf!("utensile {}: non è un oggetto", i + 1)) };
        for k in ["description", "vendor", "productId", "productUrl"] { o.entry(k).or_insert_with(|| "".into()); }
        o.entry("holderId").or_insert_with(|| default_holder_for(kind, n(&t["shankDiameter"])).into());
        for (k, x) in [("id", json!(js::uid())), ("libraryId", json!(dest)), ("revision", json!(0)), ("toolNumber", json!(number))] { o.insert(k.into(), x); }
        for p in o.get_mut("presets").and_then(Value::as_array_mut).into_iter().flatten() { if p.is_object() { p["id"] = js::uid().into(); } }
        out.tools.push(validate_tool(&v).map_err(|e| wrong(&e))?);
    }
    Ok((out, doc["warnings"].as_array().into_iter().flatten().filter_map(|w| w.as_str().map(String::from)).collect()))
}

// ---------------- Utensili del programma ----------------

/// Utensile completo dedotto dal commento del programma (quando non è assegnato dalla libreria).
pub fn tool_from_comment(info: &ToolHint) -> Result<Tool, String> {
    let kind = match info.kind {
        SimToolType::Flat => "end-mill", SimToolType::Face => "face-mill", SimToolType::Ball => "ball-mill", SimToolType::Bull => "bull-nose",
        SimToolType::Drill => "drill", SimToolType::Chamfer => "chamfer-mill", SimToolType::TSlot => "t-slot", SimToolType::Lollipop => "lollipop",
    };
    // Il testo del programma può dire qualunque cosa: ciò che la libreria non accetterebbe torna nei suoi limiti.
    let d = if (0.1..=1000.0).contains(&info.dia) { info.dia } else { 6.0 };
    // Fresa a T: testa spessa un quarto del diametro e collo di metà diametro; lollipop: collo al 60%, sbraccio 4 diametri.
    let cut = match kind { "drill" => js::round(d * 9.0), "face-mill" => 8.0, "chamfer-mill" | "lollipop" => d, "t-slot" => (d / 4.0).max(1.0), _ => 6f64.max(50f64.min(d * 2.5)) };
    let shoulder = match kind { "drill" => cut + 2.0, "t-slot" => cut + d, "lollipop" => 4.0 * d, _ => cut + 5.0 };
    let overall = 40f64.max(shoulder + 35.0);
    let or = |v: f64, d: f64| if v == 0.0 || v.is_nan() { d } else { v };
    let mut v = new_tool_value("program", or(info.num, 1.0).round().clamp(1.0, 999999.0), None, None);
    let mut name = if info.name.is_empty() { tool_label(kind, d, 0.0) } else { info.name.clone() };
    while js::len(&name) > 120 { name.pop(); }
    let cr = match kind { "ball-mill" | "lollipop" => d / 2.0, "bull-nose" => or(info.cr, d * 0.1).min(d / 2.0), "t-slot" => info.cr.max(0.0).min(cut / 2.0), _ => 0.0 };
    let shank = if kind == "face-mill" { 22.0 } else { d };
    for (k, x) in [("name", json!(name)), ("type", json!(kind)), ("diameter", json!(d)), ("cornerRadius", json!(cr)),
        ("shankDiameter", json!(shank)), ("cuttingLength", json!(cut)), ("shoulderLength", json!(shoulder)), ("overallLength", json!(overall)), ("stickout", json!(shoulder + 10.0)),
        ("flutes", json!(match kind { "drill" => 2, "face-mill" => 4, _ => 3 })), ("description", json!(tk!("Dedotto dal commento del programma"))),
        ("holderId", json!(default_holder_for(kind, shank)))] { v[k] = x; }
    if kind == "drill" { v["tipAngle"] = Some(info.angle).filter(|a| (60.0..=175.0).contains(a)).unwrap_or(118.0).into(); }
    // Sotto i 60° è l'angolo di un fianco: «smusso 45°» è una fresa da 90°.
    if kind == "chamfer-mill" { let a = or(info.angle, 90.0); v["tipAngle"] = if a < 60.0 { a * 2.0 } else { a }.clamp(60.0, 175.0).into(); }
    if is_undercut(kind) { v["neckDiameter"] = (d * if kind == "t-slot" { 0.5 } else { 0.6 }).into(); }
    validate_tool(&v)
}

/// Lunghezza dal naso del mandrino alla punta: sporgenza + portautensile.
pub fn gauge_length(def: Option<&Tool>) -> f64 {
    // Tornio: le quote della torretta sono già quelle della punta (riferimento `naso` della macchina).
    if def.is_some_and(|d| d.insert.is_some()) { return 0.0; }
    def.map_or(0.0, |d| d.stickout + holder_by_id(Some(&d.holder_id)).segments.iter().map(|s| s.h).sum::<f64>())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::gcode::describe_tool;

    /// Gli utensili di un plugin prendono id e numero dalla libreria; una misura che manca ferma tutto.
    #[test]
    fn plugin_tools_join_the_library() {
        let mut data = empty_tool_library_data();
        data.tools.push(validate_tool(&new_tool(USER_LIBRARY_ID, 1.0, None, None)).unwrap());
        let one = json!({ "id": "x", "name": "Fresa 8", "type": "end-mill", "diameter": 8, "cornerRadius": 0, "shankDiameter": 8, "cuttingLength": 20, "shoulderLength": 25,
            "overallLength": 63, "flutes": 3, "stickout": 35, "presets": [{ "name": "Acciaio", "spindle": 4000, "feed": 600, "plungeFeed": 200, "coolant": "flood" }] });
        let (after, warnings) = add_plugin_tools(&json!({ "tools": [one, one], "warnings": ["Controlla i dati"] }).to_string(), &data, USER_LIBRARY_ID).unwrap();
        assert_eq!(after.tools.iter().map(|t| t.tool_number).collect::<Vec<_>>(), [1, 2, 3]);
        assert!(after.tools[1].id != after.tools[2].id && after.tools[1].id != "x" && after.tools[1].diameter == 8.0 && after.tools[1].holder_id == "er16-sk40");
        assert_eq!(warnings, ["Controlla i dati"]);
        let mut bad = one.clone();
        bad.as_object_mut().unwrap().remove("diameter");
        assert!(add_plugin_tools(&json!({ "tools": [one, bad] }).to_string(), &data, USER_LIBRARY_ID).unwrap_err().starts_with("utensile 2 «Fresa 8»"));
        for (k, x) in [("stickout", Value::Null), ("holderId", json!("boh")), ("type", json!("drill"))] {
            let mut bad = one.clone();
            bad[k] = x;
            assert!(add_plugin_tools(&json!({ "tools": [bad] }).to_string(), &data, USER_LIBRARY_ID).is_err(), "{k}");
        }
        // Il massimo ammesso, senza far aspettare; e il BOM che certi programmi mettono davanti.
        let t = std::time::Instant::now();
        assert_eq!(add_plugin_tools(&format!("\u{feff}{}", json!({ "tools": vec![one; 5000] })), &data, USER_LIBRARY_ID).unwrap().0.tools[5000].tool_number, 5001);
        assert!(t.elapsed().as_secs() < 10);
        for t in ["", "[]", "{\"tools\":[]}", "{\"tools\":[1]}"] { assert!(add_plugin_tools(t, &data, USER_LIBRARY_ID).is_err(), "{t}"); }
    }

    /// Libreria di base: ids diversi, numeri unici per libreria, almeno un utensile per ogni tipo.
    #[test]
    fn base_tools_cover_every_type() {
        let ids: std::collections::HashSet<_> = BASE_TOOLS.iter().map(|t| &t.id).collect();
        let numbers: std::collections::HashSet<_> = BASE_TOOLS.iter().map(|t| (&t.library_id, t.tool_number)).collect();
        assert_eq!((ids.len(), numbers.len()), (BASE_TOOLS.len(), BASE_TOOLS.len()));
        for (k, _) in tool_types() { assert!(BASE_TOOLS.iter().any(|t| t.kind == *k), "{k}"); }
    }

    /// Qualunque commento e numero T danno un utensile: il programma aperto non può fermare l'app.
    #[test]
    fn every_comment_gives_a_tool() {
        let long = "FRESA MOLTO LUNGA ".repeat(20);
        let huge = format!("D{} FRESA", "9".repeat(400));
        let sizes = ["", "D0", "D0.0001", "D10", "D99999999", "D10 CR 8", "D10 CR 0.5", &huge, &long, "\u{1}", "D10 10 DEG", "D10 45 DEG", "D10 60 DEG", "D10 179 DEG", "D10 180 DEG", "D10 999 DEG"];
        let kinds = ["", "FRESA", "SPIANARE", "SFERICA", "TORICA", "PUNTA", "SMUSSO", "FRESA A T", "LOLLIPOP", "MASCHIO M999999999", "ALESATORE"];
        let mut bad = vec![];
        for k in kinds { for s in sizes { for num in [0.0, 1.0, 1.5, -3.0, 1e9, f64::NAN] {
            let hint = describe_tool(num, &format!("{k} {s}"));
            crate::lathe_tools::lathe_tool_for(&hint, [].iter(), &crate::models::Bounds { min: [-25.0, -25.0, -100.0], max: [25.0, 25.0, 0.0] }, false);
            if let Err(e) = tool_from_comment(&hint) { bad.push(format!("T{num} {k} {}: {e}", s.chars().take(20).collect::<String>())); }
        } } }
        assert_eq!(tool_from_comment(&describe_tool(1.0, "SMUSSO D10 45 DEG")).unwrap().tip_angle, Some(90.0));
        assert!(bad.is_empty(), "{} casi\n{}", bad.len(), bad.join("\n"));
    }

    /// Il mozzo delle spianatrici larghe arriva intero al portafresa; quelle piccole restano sul loro gambo.
    #[test]
    fn face_mills_have_a_hub() {
        let t = |d: f64| tool_from_comment(&crate::gcode::ToolHint { dia: d, ..describe_tool(1.0, "FRESA A SPIANARE") }).unwrap();
        assert_eq!(t(50.0).kind, "face-mill");
        assert_eq!((neck_of(&t(50.0)), shank_radius(&t(50.0))), ((17.5, 8.0), 17.5));
        assert_eq!((neck_of(&t(20.0)), shank_radius(&t(20.0))), ((9.0, 8.0), 11.0));
    }

    /// Frese per sottosquadri dal commento: tipo, collo e quota a cui il collo esce dalla testa; il collo largo quanto la
    /// testa non è valido.
    #[test]
    fn undercut_tools_from_comments() {
        let t = tool_from_comment(&describe_tool(5.0, "T5 FRESA A T D20")).unwrap();
        assert_eq!((t.kind.as_str(), t.cutting_length, t.neck_diameter), ("t-slot", 5.0, Some(10.0)));
        assert_eq!(neck_of(&t), (5.0, 5.0));
        let l = tool_from_comment(&describe_tool(6.0, "T6 LOLLIPOP BALL D6")).unwrap();
        assert_eq!((l.kind.as_str(), l.corner_radius, l.cutting_length), ("lollipop", 3.0, 6.0));
        let (rn, z) = neck_of(&l);
        assert!((rn - 1.8).abs() < 1e-12 && (z - 5.4).abs() < 1e-12, "{rn} {z}");
        let mut v = serde_json::to_value(&t).unwrap();
        v["neckDiameter"] = 20.0.into();
        assert!(validate_tool(&v).is_err());
        for flat in ["FRESA A TAGLIENTI D8", "NUTENFRAESER D8", "T3 NUTENFRÄSER D8", "CUT-SLOT D6"] { assert_eq!(describe_tool(1.0, flat).kind, SimToolType::Flat, "{flat}"); }
        assert_eq!(describe_tool(1.0, "T-NUTENFRÄSER D20").kind, SimToolType::TSlot);
    }
}
