//! Modello macchina e libreria di base: modelli di base in sola
//! lettura (da copiare) e librerie personali modificabili. La persistenza è dell'app: qui solo dati e validazione.

use crate::i18n::tr;
use crate::{js, tk, trf, Vec3};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::sync::LazyLock;

pub const CONTROLS: [&str; 9] = ["Fanuc", "Heidenhain TNC", "Siemens Sinumerik", "Haas NGC", "Mazak Mazatrol", "Okuma OSP", "Fidia", "Selca", tk!("Generico ISO")];
pub const STRUCTURES: [(&str, &str); 4] = [("vertical", tk!("Centro verticale")), ("horizontal", tk!("Centro orizzontale")), ("gantry", tk!("Portale")), ("router", tk!("Pantografo"))];
pub const KINEMATICS: [(&str, &str); 7] = [
    ("3x", tk!("3 assi")),
    ("table-a", tk!("4 assi · tavola A (asse X)")),
    ("table-b", tk!("4 assi · tavola B (asse Y)")),
    ("table-ac", tk!("5 assi · tavola basculante A/C")),
    ("table-bc", tk!("5 assi · tavola basculante B/C")),
    ("head-b-table-c", tk!("5 assi · testa B / tavola C")),
    ("head-ac", tk!("5 assi · testa A/C (forcella)")),
];
/// Torni: strutture e cinematiche di quest'app oltre la prima versione, fuori da `STRUCTURES` e `KINEMATICS` (che restano
/// uguali a nc-core per i casi dorati). Un tornio ha gli assi X e Z, senza Y; la quota macchina X è sul raggio.
pub const LATHE_STRUCTURES: [(&str, &str); 3] = [("lathe-flat", tk!("Tornio a bancale piano")), ("lathe-slant", tk!("Tornio a bancale inclinato")), ("lathe-vertical", tk!("Tornio verticale"))];
pub const LATHE_KINEMATICS: [(&str, &str); 2] = [("lathe-xz", tk!("Tornio 2 assi")), ("lathe-xzc", tk!("Tornio con asse C"))];
pub fn is_lathe(m: &Machine) -> bool { m.kinematics.starts_with("lathe") }
/// Gli assi lineari che la cinematica vuole.
pub fn linear_names(kinematics: &str) -> &'static [&'static str] { if kinematics.starts_with("lathe") { &["X", "Z"] } else { &["X", "Y", "Z"] } }
pub fn structure_label(key: &str) -> &'static str { STRUCTURES.iter().chain(&LATHE_STRUCTURES).find(|(k, _)| *k == key).map_or("", |(_, v)| v) }
pub fn kinematics_label(key: &str) -> &'static str { KINEMATICS.iter().chain(&LATHE_KINEMATICS).find(|(k, _)| *k == key).map_or("", |(_, v)| v) }
pub const TAPERS: [&str; 13] = ["SK30", "SK40", "SK50", "BT30", "BT40", "BT50", "CT40", "CT50", "HSK-A40", "HSK-A63", "HSK-A100", "CAPTO C6", tk!("ER (pantografo)")];
/// Perno predefinito di un asse di testa: 150 mm sopra il naso del mandrino.
pub const DEFAULT_HEAD_PIVOT: Vec3 = [0.0, 0.0, 150.0];
pub const BASE_MACHINE_LIBRARY: &str = "tm-base-machines";
/// Le librerie di base, in sola lettura (come `BASE_MACHINE_LIBRARIES`).
pub const BASE_MACHINE_LIBRARIES: [(&str, &str); 1] = [(BASE_MACHINE_LIBRARY, tk!("Macchine di base"))];
pub const DEFAULT_MACHINE_ID: &str = "base-3d-vmc-3x";
/// Identificativo di formato dei file di scambio: resta stabile anche se il nome del prodotto cambia.
pub const MACHINES_FILE_FORMAT: &str = "toolmotion-machines";

pub fn label<'a>(table: &[(&str, &'a str)], key: &str) -> &'a str { table.iter().find(|(k, _)| *k == key).map_or("", |(_, v)| v) }
pub fn rotary_axes_for(kinematics: &str) -> &'static [&'static str] {
    match kinematics { "table-a" => &["A"], "table-b" => &["B"], "table-ac" => &["A", "C"], "table-bc" | "head-b-table-c" => &["B", "C"], "head-ac" => &["A", "C"], _ => &[] }
}
pub fn is_head_axis(kinematics: &str, name: &str) -> bool { kinematics == "head-ac" || (kinematics == "head-b-table-c" && name == "B") }
fn rotary_axis(name: &str) -> &'static str { match name { "A" => "X", "B" => "Y", _ => "Z" } }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum AxisKind {
    Linear { accel: f64 },
    /// `center`: un punto dell'asse di rotazione con i rotativi a zero. Tavola: rispetto all'origine pezzo G54.
    /// Testa: rispetto al naso del mandrino (es. [0, 0, 150] = perno 150 mm sopra il naso). Vedi `machine_kinematics`.
    Rotary { axis: String, continuous: bool, center: Vec3, on: String },
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Axis {
    pub name: String,
    #[serde(flatten)]
    pub kind: AxisKind,
    pub min: f64,
    pub max: f64,
    pub rapid: f64,
}
impl Axis {
    pub fn is_rotary(&self) -> bool { matches!(self.kind, AxisKind::Rotary { .. }) }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Spindle { pub min_rpm: f64, pub max_rpm: f64, pub power: f64, pub taper: String }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ToolChanger { pub pockets: f64, pub change_time: f64 }
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Table { pub x: f64, pub y: f64, pub load: f64 }
/// Tornio: autocentrante. `diameter` del corpo, `height` delle griffe sulla faccia (mm). Con un autocentrante l'app
/// disegna le griffe chiuse sul diametro di presa del setup (e nasconde quelle del modello, vedi `Package::jaws`).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Chuck { pub jaws: u32, pub diameter: f64, pub height: f64 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Machine {
    pub id: String,
    pub library_id: String,
    pub revision: i64,
    pub name: String,
    pub manufacturer: String,
    pub model: String,
    pub control: String,
    pub structure: String,
    pub kinematics: String,
    pub description: String,
    pub axes: Vec<Axis>,
    pub spindle: Spindle,
    pub tool_changer: ToolChanger,
    pub table: Table,
    /// Posizione predefinita di G54 in coordinate macchina.
    pub g54: Vec3,
    /// Cartella della macchina (URDF, mesh, `macchina.tmm`, `controllo.tmc`) nei dati dell'app: vedi `package`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub package: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub chuck: Option<Chuck>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Library { pub id: String, pub name: String }
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MachineLibraryData { pub libraries: Vec<Library>, pub machines: Vec<Machine> }

fn linear(name: &str, min: f64, max: f64, rapid: f64) -> Value { json!({ "name": name, "type": "linear", "min": min, "max": max, "rapid": rapid, "accel": 4 }) }
fn rotary(name: &str, min: f64, max: f64, continuous: bool, rapid: f64, center: Vec3, on: &str) -> Value {
    json!({ "name": name, "type": "rotary", "axis": rotary_axis(name), "min": min, "max": max, "continuous": continuous, "rapid": rapid, "center": center, "on": on })
}

fn new_machine_value(library_id: &str) -> Value {
    json!({ "id": js::uid(), "libraryId": library_id, "revision": 0, "name": tr("Nuova macchina"), "manufacturer": "", "model": "", "control": "Fanuc",
        "structure": "vertical", "kinematics": "3x", "description": "",
        "axes": [linear("X", -400.0, 400.0, 30000.0), linear("Y", -250.0, 250.0, 30000.0), linear("Z", -500.0, 0.0, 30000.0)],
        "spindle": { "minRpm": 100, "maxRpm": 12000, "power": 15, "taper": "SK40" },
        "toolChanger": { "pockets": 24, "changeTime": 3 },
        "table": { "x": 1000, "y": 500, "load": 500 },
        "g54": [0, 0, -350] })
}
pub fn new_machine(library_id: &str) -> Machine { serde_json::from_value(new_machine_value(library_id)).unwrap() }

/// Sincronizza gli assi rotativi con la cinematica scelta, conservando i valori già impostati.
pub fn sync_axes(machine: &Machine) -> Machine {
    let k = machine.kinematics.as_str();
    let mut axes: Vec<Axis> = machine.axes.iter().filter(|a| !a.is_rotary()).cloned().collect();
    for &name in rotary_axes_for(k) {
        let head = is_head_axis(k, name);
        let pivot = |head: bool| if head && name != "C" { DEFAULT_HEAD_PIVOT } else { [0.0; 3] };
        let mut a = machine.axes.iter().find(|a| a.name == name && a.is_rotary()).cloned().unwrap_or_else(|| {
            let c = name == "C";
            serde_json::from_value(rotary(name, if c { -360.0 } else { -110.0 }, if c { 360.0 } else { 110.0 }, c, 10800.0, pivot(head), if head { "head" } else { "table" })).unwrap()
        });
        if let AxisKind::Rotary { axis, center, on, .. } = &mut a.kind {
            let want = if head { "head" } else { "table" };
            // Cambio di lato: il centro ha un altro riferimento (G54 per la tavola, naso mandrino per la testa).
            if on != want { *center = pivot(head); }
            *on = want.into();
            *axis = rotary_axis(name).into();
        }
        axes.push(a);
    }
    Machine { axes, ..machine.clone() }
}

fn num(v: &Value) -> Option<f64> { v.as_f64() }
fn num_or(v: &Value, d: f64) -> f64 { num(v).filter(|x| x.is_finite()).unwrap_or(d) }
fn gt(a: &Value, b: &Value) -> bool { matches!((num(a), num(b)), (Some(a), Some(b)) if a > b) }
fn str_or(v: &Value, max: usize) -> String { v.as_str().map_or(String::new(), |s| js::slice(s, max)) }

/// Valida e normalizza: l'oggetto restituito ha solo i campi ammessi (anche per i file importati).
pub fn validate_machine(src: &Value) -> Result<Machine, String> {
    let name = src.get("name").and_then(Value::as_str).filter(|n| !n.trim().is_empty() && js::len(n) <= 120).ok_or(tr("Il nome della macchina è obbligatorio"))?;
    let key = |k: &str| src.get(k).and_then(Value::as_str).unwrap_or("");
    let (kinematics, structure) = (key("kinematics"), key("structure"));
    let has = |table: &[(&str, &str)], key: &str| table.iter().any(|(k, _)| *k == key);
    // Fresa con struttura da fresa, tornio con struttura da tornio.
    if !(has(&KINEMATICS, kinematics) && has(&STRUCTURES, structure) || has(&LATHE_KINEMATICS, kinematics) && has(&LATHE_STRUCTURES, structure)) {
        return Err(tr("Struttura o cinematica non valide").into());
    }
    let src_axes = src.get("axes").and_then(Value::as_array).filter(|a| a.len() <= 9).ok_or(tr("Assi mancanti o non validi"))?;
    let mut names: Vec<&str> = Vec::new();
    for a in src_axes {
        let n = a.get("name").and_then(Value::as_str).unwrap_or("");
        let ty = a.get("type").and_then(Value::as_str).unwrap_or("");
        if !js::truthy(a) || !re!(r"^[XYZABCUVW]$").is_match(n) || names.contains(&n) || !["linear", "rotary"].contains(&ty) {
            let shown = match a.get("name") { Some(Value::String(s)) => s.clone(), Some(Value::Number(x)) => js::fmt(x.as_f64().unwrap()), _ => "?".into() };
            return Err(trf!("Asse duplicato o non valido: {}", shown));
        }
        names.push(n);
        if !num(&a["rapid"]).is_some_and(|r| r > 0.0 && r.is_finite()) { return Err(trf!("Asse {}: rapido non valido", n)); }
        let fin = |k: &str| num(&a[k]).is_some_and(f64::is_finite);
        if ty == "linear" && !(fin("min") && fin("max") && gt(&a["max"], &a["min"])) { return Err(trf!("Asse {}: il massimo deve superare il minimo", n)); }
        if ty == "rotary" && !js::truthy(&a["continuous"]) && !gt(&a["max"], &a["min"]) { return Err(trf!("Asse {}: limiti di rotazione non validi", n)); }
    }
    for req in linear_names(kinematics) { if !names.contains(req) { return Err(trf!("Manca l’asse lineare {}", req)); } }
    for req in rotary_axes_for(kinematics) { if !names.contains(req) { return Err(trf!("La cinematica richiede l’asse {}", req)); } }
    let s = &src["spindle"];
    let (min_rpm, max_rpm) = (num(&s["minRpm"]), num(&s["maxRpm"]));
    match (min_rpm, max_rpm) {
        (Some(lo), Some(hi)) if hi > 0.0 && lo >= 0.0 && lo < hi => {}
        _ => return Err(tr("Velocità mandrino non valide").into()),
    }
    let g54 = src.get("g54").and_then(Value::as_array).filter(|g| g.len() == 3 && g.iter().all(|v| num(v).is_some_and(f64::is_finite))).ok_or(tr("Posizione G54 non valida"))?;
    let axes = src_axes.iter().map(|a| {
        let n = a["name"].as_str().unwrap().to_string();
        if a["type"] == "rotary" {
            let center = match a["center"].as_array() { Some(c) if c.len() == 3 => [num_or(&c[0], 0.0), num_or(&c[1], 0.0), num_or(&c[2], 0.0)], _ => [0.0; 3] };
            let on = if a["on"] == "head" { "head" } else { "table" };
            Axis { kind: AxisKind::Rotary { axis: rotary_axis(&n).into(), continuous: js::truthy(&a["continuous"]), center, on: on.into() }, name: n, min: num_or(&a["min"], -360.0), max: num_or(&a["max"], 360.0), rapid: a["rapid"].as_f64().unwrap() }
        } else {
            Axis { kind: AxisKind::Linear { accel: num_or(&a["accel"], 4.0) }, name: n, min: a["min"].as_f64().unwrap(), max: a["max"].as_f64().unwrap(), rapid: a["rapid"].as_f64().unwrap() }
        }
    }).collect();
    let control = src.get("control").and_then(Value::as_str).filter(|c| CONTROLS.contains(c)).unwrap_or("Generico ISO");
    let taper = s.get("taper").and_then(Value::as_str).filter(|t| TAPERS.contains(t)).unwrap_or(TAPERS[1]);
    let chuck = match src.get("chuck").filter(|c| !c.is_null()) {
        None => None,
        Some(c) => match (c["jaws"].as_u64(), num(&c["diameter"]), num(&c["height"])) {
            (Some(j @ 2..=8), Some(d), Some(h)) if d > 0.0 && h > 0.0 && d.is_finite() && h.is_finite() => Some(Chuck { jaws: j as u32, diameter: d, height: h }),
            _ => return Err(tr("Autocentrante non valido: da 2 a 8 griffe, diametro e altezza positivi").into()),
        },
    };
    let revision = src.get("revision").and_then(Value::as_f64).filter(|r| r.fract() == 0.0 && r.abs() <= 9007199254740991.0).map_or(0, |r| r as i64);
    Ok(Machine {
        id: str_or(&src["id"], 80), library_id: str_or(&src["libraryId"], 80), revision,
        name: name.trim().into(), manufacturer: str_or(&src["manufacturer"], 120), model: str_or(&src["model"], 120), control: control.into(),
        structure: structure.into(), kinematics: kinematics.into(), description: str_or(&src["description"], 2000), axes,
        spindle: Spindle { min_rpm: min_rpm.unwrap(), max_rpm: max_rpm.unwrap(), power: num_or(&s["power"], 0.0), taper: taper.into() },
        tool_changer: ToolChanger { pockets: num_or(&src["toolChanger"]["pockets"], 0.0), change_time: num_or(&src["toolChanger"]["changeTime"], 0.0) },
        table: Table { x: num_or(&src["table"]["x"], 0.0), y: num_or(&src["table"]["y"], 0.0), load: num_or(&src["table"]["load"], 0.0) },
        g54: [0, 1, 2].map(|k| g54[k].as_f64().unwrap()),
        package: src.get("package").and_then(Value::as_str).filter(|p| re!(r"^[A-Za-z0-9_-]{1,80}$").is_match(p)).map(String::from),
        chuck,
    })
}

pub fn axis<'a>(m: &'a Machine, name: &str) -> Option<&'a Axis> { m.axes.iter().find(|a| a.name == name) }
pub fn linear_axis<'a>(m: &'a Machine, name: &str) -> Option<&'a Axis> { axis(m, name).filter(|a| !a.is_rotary()) }
/// Rapido usato per i tempi: il minore tra X, Y, Z.
pub fn rapid_rate(m: &Machine) -> f64 { js::min(&linear_names(&m.kinematics).iter().map(|n| axis(m, n).map_or(10000.0, |a| a.rapid)).collect::<Vec<_>>()) }
/// Rapido e accelerazione degli assi X Y Z A B C, per i tempi.
// shortcut: 4 m/s² per gli assi lineari se la macchina non li scrive, e rotativi subito al rapido (il file non ha la loro
// accelerazione): i tempi restano una stima.
pub fn axis_rates(m: &Machine) -> crate::gcode::AxisRates {
    ["X", "Y", "Z", "A", "B", "C"].map(|n| axis(m, n).map(|a| crate::gcode::AxisRate {
        rapid: a.rapid, accel: match a.kind { AxisKind::Linear { accel } if accel > 0.0 => accel, _ => f64::INFINITY },
    }))
}
pub fn travel(m: &Machine, name: &str) -> f64 { axis(m, name).map_or(0.0, |a| a.max - a.min) }
pub fn machine_summary(m: &Machine) -> String {
    format!("{} · {} mm", tr(kinematics_label(&m.kinematics)), linear_names(&m.kinematics).iter().map(|n| js::fmt(travel(m, n))).collect::<Vec<_>>().join(" × "))
}

// ---------------- Libreria di base ----------------

/// Le macchine di base nello stesso formato delle cartelle macchina (`macchina.tmm` senza modello).
const BASE_FILES: [(&str, &str); 9] = [
    ("base-vmc-3x-s", include_str!("../macchine/base-vmc-3x-s.tmm")),
    ("base-vmc-3x-m", include_str!("../macchine/base-vmc-3x-m.tmm")),
    ("base-vmc-4x-a", include_str!("../macchine/base-vmc-4x-a.tmm")),
    ("base-5x-ac", include_str!("../macchine/base-5x-ac.tmm")),
    ("base-5x-bc", include_str!("../macchine/base-5x-bc.tmm")),
    ("base-gantry-5x-ac", include_str!("../macchine/base-gantry-5x-ac.tmm")),
    ("base-hmc-4x", include_str!("../macchine/base-hmc-4x.tmm")),
    ("base-gantry-3x", include_str!("../macchine/base-gantry-3x.tmm")),
    ("base-router-3x", include_str!("../macchine/base-router-3x.tmm")),
];
/// Le macchine di base con modello: cartelle `macchine/<id>/` (macchina.tmm, URDF, STL per colore), id = cartella.
/// Qui servono i testi; le mesh l'app le legge dalla cartella installata con il programma.
const BASE_PACKAGES: [(&str, &str, &str); 8] = [
    ("base-3d-5x-ac", include_str!("../macchine/base-3d-5x-ac/macchina.tmm"), include_str!("../macchine/base-3d-5x-ac/fresa_5assi_ac.urdf")),
    ("base-3d-vmc-4x-a", include_str!("../macchine/base-3d-vmc-4x-a/macchina.tmm"), include_str!("../macchine/base-3d-vmc-4x-a/fresa_verticale_4assi_a.urdf")),
    ("base-3d-hmc-4x-b", include_str!("../macchine/base-3d-hmc-4x-b/macchina.tmm"), include_str!("../macchine/base-3d-hmc-4x-b/fresa_orizzontale_4assi_b.urdf")),
    ("base-3d-lathe-flat", include_str!("../macchine/base-3d-lathe-flat/macchina.tmm"), include_str!("../macchine/base-3d-lathe-flat/tornio_piano.urdf")),
    ("base-3d-lathe-vertical", include_str!("../macchine/base-3d-lathe-vertical/macchina.tmm"), include_str!("../macchine/base-3d-lathe-vertical/tornio_verticale.urdf")),
    ("base-3d-lathe-slant-c", include_str!("../macchine/base-3d-lathe-slant-c/macchina.tmm"), include_str!("../macchine/base-3d-lathe-slant-c/tornio_inclinato_asse_c.urdf")),
    ("base-3d-vmc-3x", include_str!("../macchine/base-3d-vmc-3x/macchina.tmm"), include_str!("../macchine/base-3d-vmc-3x/fresa_verticale_3assi.urdf")),
    ("base-3d-5x-ac-arm", include_str!("../macchine/base-3d-5x-ac-arm/macchina.tmm"), include_str!("../macchine/base-3d-5x-ac-arm/fresa_5assi_ac_braccio.urdf")),
];
/// Il tornio senza modello: solo griffe e utensile, dopo le macchine con modello.
const PLAIN_LATHE: (&str, &str) = ("base-lathe-2x", include_str!("../macchine/base-lathe-2x.tmm"));
/// Le macchine di base che aveva la prima versione (le prime): il test dorato confronta solo quelle.
pub const PROTOTYPE_BASE_MACHINES: usize = 9;
pub static BASE_MACHINES: LazyLock<Vec<Machine>> = LazyLock::new(|| {
    let plain = BASE_FILES.iter().chain([&PLAIN_LATHE]).map(|(id, text)| crate::package::read_machine(text, id, BASE_MACHINE_LIBRARY).and_then(|m| m.ok_or("ha un URDF".into()))
        .unwrap_or_else(|e| panic!("macchina di base {id}: {e}")));
    let with_model = BASE_PACKAGES.iter().map(|(id, tmm, urdf)| {
        let p = crate::package::package_from(tmm, |_| Ok(urdf.to_string()), Default::default(), id).unwrap_or_else(|e| panic!("macchina di base {id}: {e}"));
        Machine { id: id.to_string(), library_id: BASE_MACHINE_LIBRARY.into(), ..p.machine }
    });
    let mut all: Vec<Machine> = plain.chain(with_model).collect();
    // Il tornio senza modello va in fondo: prima ci sono quelle della prima versione, poi le cartelle.
    let lathe = all.remove(BASE_FILES.len());
    all.push(lathe);
    all
});
/// Nomi e descrizioni delle macchine di base, scritti nei loro `macchina.tmm`: qui solo per entrare fra i testi da tradurre.
#[cfg(test)]
const BASE_TEXTS: &[&str] = &[
    tk!("Centro verticale 3 assi · compatto"),
    tk!("Modello generico. Copialo nelle tue macchine e imposta corse e dati reali."),
    tk!("Centro verticale 3 assi · medio"),
    tk!("Centro verticale 4 assi · tavola A"),
    tk!("Divisore sull’asse X. Modello generico da completare con i dati reali."),
    tk!("Centro 5 assi · tavola basculante A/C"),
    tk!("Trunnion A/C. Centro di rotazione da misurare sulla macchina reale."),
    tk!("Centro 5 assi · testa B / tavola C"),
    tk!("Testa basculante B e tavola rotante C. Modello generico."),
    tk!("Portale 5 assi · testa a forcella A/C"),
    tk!("Portale per stampi con testa a forcella: perno A 180 mm sopra il naso. Modello generico."),
    tk!("Centro orizzontale 4 assi · pallet B"),
    tk!("Pallet girevole B. Modello generico."),
    tk!("Portale 3 assi · grande"),
    tk!("Portale per stampi e piastre di grandi dimensioni. Modello generico."),
    tk!("Pantografo 3 assi"),
    tk!("Pantografo per legno, plastica e alluminio. Modello generico."),
    tk!("Centro 5 assi · montante mobile A/C · 3D"),
    tk!("5 assi a montante mobile con tavola basculante A/C e magazzino a disco 20 posti. Modello generico."),
    tk!("Centro verticale 4 assi · divisore A · 3D"),
    tk!("Verticale a C con tavola a croce 1700 x 400, divisore A, contropunta e magazzino a ombrello 16 posti. Modello generico."),
    tk!("Centro orizzontale 4 assi · pallet B · 3D"),
    tk!("Orizzontale a T: montante X, testa Y, slitta pallet Z, pallet B 500 con cubo, magazzino a disco 24 posti. Modello generico."),
    tk!("Tornio piano 2 assi · 3D"),
    tk!("Bancale piano con due guide prismatiche, altezza punte 230 mm, autocentrante Ø250, torretta a 4 posizioni e contropunta. Modello generico."),
    tk!("Tornio verticale 2 assi · 3D"),
    tk!("Montante singolo con traversa, piattaforma Ø800 a 4 griffe (presa da Ø500), slittone verticale. Modello generico."),
    tk!("Tornio inclinato con asse C · 3D"),
    tk!("Bancale inclinato a 45°, torretta a disco a 12 stazioni con utensili motorizzati, mandrino usabile come asse C. Modello generico."),
    tk!("Centro verticale 3 assi · tavola a croce · 3D"),
    tk!("Verticale a C con tavola a croce 1320 x 500 e magazzino a ombrello 16 posti. Modello generico."),
    tk!("Centro 5 assi · A/C · cambio a braccio · 3D"),
    tk!("5 assi a montante mobile con tavola basculante A/C, magazzino a 20 bicchieri e braccio di scambio a doppia pinza. Modello generico."),
    tk!("Tornio senza modello"),
    tk!("Solo autocentrante e utensile, senza i limiti di una macchina vera. Con asse C per le lavorazioni motorizzate."),
];
/// La cartella macchina `package` è una di quelle di base, installate con il programma.
pub fn is_base_package(package: &str) -> bool { BASE_PACKAGES.iter().any(|p| p.0 == package) }

pub fn is_base_machine(id: &str) -> bool { BASE_MACHINES.iter().any(|m| m.id == id) }
pub fn empty_machine_library() -> MachineLibraryData {
    MachineLibraryData { libraries: vec![Library { id: "my-machines".into(), name: tk!("Le mie macchine").into() }], machines: vec![] }
}

pub fn find_machine(id: Option<&str>, user: &MachineLibraryData) -> Machine {
    BASE_MACHINES.iter().chain(&user.machines).find(|m| Some(m.id.as_str()) == id)
        .or_else(|| BASE_MACHINES.iter().find(|m| m.id == DEFAULT_MACHINE_ID)).unwrap().clone()
}
/// La G54 proposta del verticale 3D con divisore prima che il divisore fosse portato dentro la corsa X.
const OLD_DIVIDER: (&str, Vec3, f64) = ("base-3d-vmc-4x-a", [-540.0, 0.0, -525.0], -420.0);
/// `g54` salvata per la macchina `m`: se è quella del vecchio divisore diventa quella del modello di oggi.
// shortcut: solo il valore esatto; una G54 scritta a mano per il modello vecchio non si distingue da una scelta di oggi.
pub fn current_g54(m: &Machine, g54: Vec3) -> Vec3 {
    let (id, old, _) = OLD_DIVIDER;
    if m.package.as_deref() != Some(id) || (0..3).any(|k| (g54[k] - old[k]).abs() > 1e-6) { return g54; }
    find_machine(Some(id), &MachineLibraryData::default()).g54
}
/// Macchina riletta dalla libreria o da un file: una copia fatta con il vecchio divisore, e lasciata com'era, prende la G54
/// e la corsa Z del modello di oggi (la cartella è la stessa, quote e corse sono congelate nella copia).
pub fn current_machine(mut m: Machine) -> Machine {
    let g54 = current_g54(&m, m.g54);
    if g54 == m.g54 { return m; }
    m.g54 = g54;
    let base = find_machine(Some(OLD_DIVIDER.0), &MachineLibraryData::default());
    if let (Some(z), Some(now)) = (m.axes.iter_mut().find(|a| a.name == "Z" && (a.min - OLD_DIVIDER.2).abs() < 1e-6), axis(&base, "Z")) { z.min = now.min; }
    m
}
pub fn copy_machine(m: &Machine, library_id: &str) -> Machine {
    let mut v = serde_json::to_value(m).unwrap();
    v["id"] = js::uid().into();
    v["libraryId"] = library_id.into();
    v["revision"] = 0.into();
    let mut name = if is_base_machine(&m.id) { tr(&m.name).to_owned() } else { trf!("{} · copia", tr(&m.name)) };
    // Il limite di `validate_machine`.
    while js::len(&name) > 120 { name.pop(); }
    v["name"] = name.into();
    v["description"] = tr(&m.description).into();
    validate_machine(&v).unwrap()
}

pub fn export_machines(machines: &[Machine]) -> String {
    serde_json::to_string_pretty(&json!({ "format": MACHINES_FILE_FORMAT, "version": 1, "machines": machines })).unwrap()
}
pub fn import_machines_json(text: &str, library_id: &str) -> Result<Vec<Machine>, String> {
    // shortcut: il messaggio per un JSON malformato è quello di serde_json, non quello di JSON.parse.
    let doc: Value = serde_json::from_str(text).map_err(|e| e.to_string())?;
    let list = match (&doc["format"], &doc["version"], doc["machines"].as_array()) {
        (Value::String(f), v, Some(list)) if f == MACHINES_FILE_FORMAT && v.as_f64() == Some(1.0) => list,
        _ => return Err(tr("File non riconosciuto: serve un export macchine (.json)").into()),
    };
    list.iter().map(|m| {
        let mut v = new_machine_value(library_id);
        if let Value::Object(o) = m { for (k, x) in o { v[k] = x.clone(); } }
        v["id"] = js::uid().into();
        v["libraryId"] = library_id.into();
        v["revision"] = 0.into();
        validate_machine(&v).map(current_machine)
    }).collect()
}

#[cfg(test)]
mod base_files {
    #[test]
    fn copy_of_a_long_name() {
        let mut m = super::copy_machine(&super::BASE_MACHINES[0], "my-machines");
        m.name = "🙂".repeat(60);
        assert!(crate::js::len(&super::copy_machine(&m, "my-machines").name) <= 120);
    }

    /// Le macchine di base si leggono tutte (il confronto con nc-core è nel test dorato), con id distinti e la predefinita.
    #[test]
    fn base_files_read() {
        let ids: Vec<&str> = super::BASE_MACHINES.iter().map(|m| m.id.as_str()).collect();
        assert_eq!(ids.len(), 18);
        // Il tornio: due assi, e ripassa la validazione così com'è (come quando si rilegge dalla libreria salvata).
        let lathe = super::BASE_MACHINES.iter().find(|m| super::is_lathe(m)).unwrap();
        assert_eq!((lathe.axes.len(), super::machine_summary(lathe).as_str()), (2, "Tornio 2 assi · 370 × 580 mm"));
        assert_eq!(&super::validate_machine(&serde_json::to_value(lathe).unwrap()).unwrap(), lathe);
        let mut mixed = serde_json::to_value(lathe).unwrap();
        mixed["structure"] = "vertical".into();
        assert!(super::validate_machine(&mixed).is_err());
        let plain = super::BASE_MACHINES.last().unwrap();
        assert_eq!((plain.kinematics.as_str(), plain.package.is_none(), plain.chuck.map(|c| c.jaws)), ("lathe-xzc", true, Some(3)));
        assert_eq!(&super::validate_machine(&serde_json::to_value(plain).unwrap()).unwrap(), plain);
        assert!(super::BASE_MACHINES[super::PROTOTYPE_BASE_MACHINES..ids.len() - 1].iter().all(|m| m.package.as_deref() == Some(m.id.as_str()) && super::is_base_package(&m.id)));
        // Lo zero proposto dalle macchine con modello si raggiunge: sta dentro le corse X e Y.
        for m in super::BASE_MACHINES.iter().filter(|m| m.package.is_some()) {
            for (k, n) in ["X", "Y"].iter().enumerate() {
                if let Some(a) = super::axis(m, n) { assert!((a.min..=a.max).contains(&m.g54[k]), "{}: G54 {n}{} fuori corsa {}..{}", m.id, m.g54[k], a.min, a.max); }
            }
        }
        // Copie del verticale con il vecchio divisore: G54 e corsa Z di oggi, anche da un file; ciò che è cambiato a mano resta.
        let base = super::find_machine(Some("base-3d-vmc-4x-a"), &Default::default());
        let copy = |g54: [f64; 3]| { let mut m = super::copy_machine(&base, "mie"); m.g54 = g54; m.axes.iter_mut().find(|a| a.name == "Z").unwrap().min = -420.0; m };
        let old = copy([-540.0, 0.0, -525.0]);
        assert_ne!(old.axes, base.axes);
        for m in [super::current_machine(old.clone()), super::import_machines_json(&super::export_machines(&[old]), "mie").unwrap().remove(0)] { assert_eq!((m.g54, &m.axes), (base.g54, &base.axes)); }
        for g54 in [base.g54, [-300.0, 0.0, -500.0]] { let m = copy(g54); assert_eq!(super::current_machine(m.clone()), m); }
        assert!(ids.iter().enumerate().all(|(i, id)| !ids[..i].contains(id)) && ids.contains(&super::DEFAULT_MACHINE_ID));
    }

    #[test]
    fn base_texts_are_listed() {
        for m in super::BASE_MACHINES.iter() { for t in [&m.name, &m.description] { assert!(super::BASE_TEXTS.contains(&t.as_str()), "{}: {t:?}", m.id); } }
    }
}
