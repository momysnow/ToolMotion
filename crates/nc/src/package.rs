//! Cartella macchina di ToolMotion. Geometria e giunti restano nell'URDF con le sue mesh STL; accanto due file
//! TOML nostri: `macchina.tmm` (assi CNC ↔ giunti URDF, mandrino, tavola, cambio utensile, gruppi per le
//! collisioni) e `controllo.tmc` (come leggere i programmi: un lettore esistente e le sue regole).
//! Qui tutto è in mm e radianti; i file nostri sono in mm, gradi, mm/min e °/min.

use std::collections::HashMap;
use std::path::Path;

use serde::Deserialize;
use serde_json::json;

use crate::Vec3;
use crate::gcode::Decimal;
use crate::i18n::tr;
use crate::machine_kinematics::RotaryMode;
use crate::machines::{Machine, validate_machine};
use crate::nc::dialect::Dialect;
use crate::trf;

pub const MACHINE_FILE: &str = "macchina.tmm";
pub const CONTROL_FILE: &str = "controllo.tmc";
// Le parole dei due file (giunto, segno, su…) entrano nei messaggi come valori: chi le corregge le scrive così.
fn in_machine(m: impl std::fmt::Display) -> String { format!("{MACHINE_FILE}: {m}") }
fn in_control(m: impl std::fmt::Display) -> String { format!("{CONTROL_FILE}: {m}") }

// ---------------- Trasformazioni rigide ----------------

/// Moto rigido: `p ↦ r·p + t` (mm).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Xf { pub r: [[f64; 3]; 3], pub t: Vec3 }

impl Xf {
    pub const ID: Xf = Xf { r: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]], t: [0.0; 3] };
    pub fn at(t: Vec3) -> Xf { Xf { t, ..Xf::ID } }
    pub fn dir(&self, v: Vec3) -> Vec3 { [0, 1, 2].map(|i| self.r[i][0] * v[0] + self.r[i][1] * v[1] + self.r[i][2] * v[2]) }
    pub fn apply(&self, p: Vec3) -> Vec3 { let d = self.dir(p); [d[0] + self.t[0], d[1] + self.t[1], d[2] + self.t[2]] }
    pub fn mul(&self, o: &Xf) -> Xf {
        let r = [0, 1, 2].map(|i| [0, 1, 2].map(|j| (0..3).map(|k| self.r[i][k] * o.r[k][j]).sum()));
        Xf { r, t: self.apply(o.t) }
    }
    pub fn inverse(&self) -> Xf {
        let r = [0, 1, 2].map(|i| [0, 1, 2].map(|j| self.r[j][i]));
        let t = Xf { r, t: [0.0; 3] }.dir(self.t);
        Xf { r, t: t.map(|v| -v) }
    }
    /// Rotazione di `angle` radianti attorno all'asse unitario `a` (regola della mano destra).
    pub fn turn(a: Vec3, angle: f64) -> Xf {
        let (s, c) = angle.sin_cos();
        let k = 1.0 - c;
        let [x, y, z] = a;
        Xf { r: [[c + x * x * k, x * y * k - z * s, x * z * k + y * s], [y * x * k + z * s, c + y * y * k, y * z * k - x * s], [z * x * k - y * s, z * y * k + x * s, c + z * z * k]], t: [0.0; 3] }
    }
    /// Origine URDF: `xyz` in metri, `rpy` = Rz(yaw)·Ry(pitch)·Rx(roll).
    fn urdf(xyz: Vec3, rpy: Vec3) -> Xf {
        let r = Xf::turn([0.0, 0.0, 1.0], rpy[2]).mul(&Xf::turn([0.0, 1.0, 0.0], rpy[1])).mul(&Xf::turn([1.0, 0.0, 0.0], rpy[0]));
        Xf { t: xyz.map(|v| v * 1000.0), ..r }
    }
}

fn sub(a: Vec3, b: Vec3) -> Vec3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn near(a: Vec3, b: Vec3) -> bool { (0..3).all(|i| (a[i] - b[i]).abs() < 1e-6) }

// ---------------- URDF ----------------

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointKind { Fixed, Prismatic, Revolute, Continuous }

#[derive(Clone, Debug)]
pub struct UrdfJoint {
    pub name: String,
    pub kind: JointKind,
    pub parent: String,
    pub child: String,
    pub origin: Xf,
    pub axis: Vec3,
    /// Limiti: mm per i prismatici, radianti per i rotativi; `None` per i continui.
    pub limit: Option<(f64, f64)>,
    /// Velocità massima: mm/s o rad/s.
    pub velocity: Option<f64>,
}

/// Mesh di un corpo: file relativo alla cartella, posa nel corpo, scala (già in mm), colore RGBA 0–1 del `<material>`.
#[derive(Clone, Debug)]
pub struct Visual { pub file: String, pub origin: Xf, pub scale: Vec3, pub color: Option<[f32; 4]> }

#[derive(Clone, Debug, Default)]
pub struct Urdf { pub links: Vec<(String, Vec<Visual>)>, pub joints: Vec<UrdfJoint> }

/// Percorso relativo dentro la cartella: solo nomi, niente `..`, radice, unità (`C:`), `\\` o schemi (`package://`).
fn inside(path: &str) -> bool {
    !path.is_empty() && !path.contains(['\\', ':']) && Path::new(path).components().all(|c| matches!(c, std::path::Component::Normal(_)))
}

fn floats(s: Option<&str>, default: Vec3) -> Result<Vec3, String> {
    let Some(s) = s else { return Ok(default) };
    let v: Vec<f64> = s.split_whitespace().map(str::parse).collect::<Result<_, _>>().map_err(|_| trf!("URDF: numeri non validi «{}»", s))?;
    <[f64; 3]>::try_from(v).map_err(|_| trf!("URDF: servono tre numeri «{}»", s))
}

fn origin_of(node: roxmltree::Node) -> Result<Xf, String> {
    match node.children().find(|c| c.has_tag_name("origin")) {
        Some(o) => Ok(Xf::urdf(floats(o.attribute("xyz"), [0.0; 3])?, floats(o.attribute("rpy"), [0.0; 3])?)),
        None => Ok(Xf::ID),
    }
}

/// `<material><color rgba="r g b a"/></material>`; un colore scritto male si ignora (è solo l'aspetto).
fn material_color(m: roxmltree::Node) -> Option<[f32; 4]> {
    let rgba = m.children().find(|c| c.has_tag_name("color"))?.attribute("rgba")?;
    let v: Vec<f32> = rgba.split_whitespace().map(str::parse).collect::<Result<_, _>>().ok()?;
    <[f32; 4]>::try_from(v).ok()
}

pub fn parse_urdf(text: &str) -> Result<Urdf, String> {
    let doc = roxmltree::Document::parse(text).map_err(|e| trf!("URDF non valido: {}", e))?;
    let robot = doc.root_element();
    if !robot.has_tag_name("robot") { return Err(tr("URDF non valido: manca <robot>").into()); }
    let mut out = Urdf::default();
    // I materiali con nome definiti sotto <robot>, richiamati dai corpi con <material name="…"/>.
    let named: HashMap<&str, [f32; 4]> = robot.children().filter(|n| n.has_tag_name("material"))
        .filter_map(|m| Some((m.attribute("name")?, material_color(m)?))).collect();
    for link in robot.children().filter(|n| n.has_tag_name("link")) {
        let name = link.attribute("name").ok_or(tr("URDF: corpo senza nome"))?.to_string();
        let mut visuals = Vec::new();
        for v in link.children().filter(|n| n.has_tag_name("visual")) {
            let Some(mesh) = v.descendants().find(|n| n.has_tag_name("mesh")) else { continue };
            let file = mesh.attribute("filename").ok_or(tr("URDF: mesh senza file"))?;
            if !inside(file) { return Err(trf!("URDF: percorso mesh non ammesso «{}»", file)); }
            let color = v.children().find(|n| n.has_tag_name("material"))
                .and_then(|m| material_color(m).or_else(|| named.get(m.attribute("name")?).copied()));
            visuals.push(Visual { file: file.into(), origin: origin_of(v)?, scale: floats(mesh.attribute("scale"), [1.0; 3])?.map(|s| s * 1000.0), color });
        }
        out.links.push((name, visuals));
    }
    for j in robot.children().filter(|n| n.has_tag_name("joint")) {
        let name = j.attribute("name").ok_or(tr("URDF: giunto senza nome"))?.to_string();
        let kind = match j.attribute("type") {
            Some("fixed") => JointKind::Fixed, Some("prismatic") => JointKind::Prismatic,
            Some("revolute") => JointKind::Revolute, Some("continuous") => JointKind::Continuous,
            other => return Err(trf!("URDF: giunto {} di tipo non gestito {}", name, format!("{:?}", other))),
        };
        let link_of = |tag: &str| j.children().find(|c| c.has_tag_name(tag)).and_then(|c| c.attribute("link")).map(String::from).ok_or(trf!("URDF: giunto {} senza {}", name, tag));
        let a = floats(j.children().find(|c| c.has_tag_name("axis")).and_then(|c| c.attribute("xyz")), [1.0, 0.0, 0.0])?;
        let len = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt();
        if len < 1e-9 { return Err(trf!("URDF: giunto {} con asse nullo", name)); }
        let unit = if kind == JointKind::Prismatic { 1000.0 } else { 1.0 };
        let lim = j.children().find(|c| c.has_tag_name("limit"));
        let num = |k: &str| lim.and_then(|l| l.attribute(k)).and_then(|v| v.parse::<f64>().ok());
        let limit = match (kind, num("lower"), num("upper")) {
            (JointKind::Prismatic | JointKind::Revolute, Some(lo), Some(hi)) => Some((lo * unit, hi * unit)),
            _ => None,
        };
        if limit.is_some_and(|(lo, hi)| !(lo.is_finite() && hi.is_finite() && lo <= hi)) { return Err(trf!("URDF: giunto {} con limiti non validi", name)); }
        out.joints.push(UrdfJoint { kind, parent: link_of("parent")?, child: link_of("child")?, origin: origin_of(j)?, axis: a.map(|v| v / len), limit, velocity: num("velocity").map(|v| v * unit), name });
    }
    Ok(out)
}

impl Urdf {
    pub fn joint(&self, name: &str) -> Option<&UrdfJoint> { self.joints.iter().find(|j| j.name == name) }
    fn parent_joint(&self, link: &str) -> Option<&UrdfJoint> { self.joints.iter().find(|j| j.child == link) }
    /// I giunti dalla radice a `link`, nell'ordine.
    pub fn chain(&self, link: &str) -> Vec<&UrdfJoint> {
        let mut out = Vec::new();
        let mut at = link;
        while let Some(j) = self.parent_joint(at) {
            if out.len() > self.joints.len() { break; } // anello nel file
            out.push(j);
            at = &j.parent;
        }
        out.reverse();
        out
    }
    /// Posa nel mondo di `link` con i giunti in `q` (mm o radianti; assenti = 0).
    pub fn pose(&self, link: &str, q: &HashMap<String, f64>) -> Xf {
        self.chain(link).iter().fold(Xf::ID, |acc, j| acc.mul(&j.origin).mul(&joint_motion(j, q.get(&j.name).copied().unwrap_or(0.0))))
    }
    /// Pose di tutti i corpi (un corpo senza giunto padre è una radice, al mondo).
    pub fn poses(&self, q: &HashMap<String, f64>) -> HashMap<String, Xf> {
        self.links.iter().map(|(n, _)| (n.clone(), self.pose(n, q))).collect()
    }
}

fn joint_motion(j: &UrdfJoint, v: f64) -> Xf {
    match j.kind {
        JointKind::Fixed => Xf::ID,
        JointKind::Prismatic => Xf::at(j.axis.map(|a| a * v)),
        JointKind::Revolute | JointKind::Continuous => Xf::turn(j.axis, v),
    }
}

// ---------------- macchina.tmm e controllo.tmc ----------------

/// `macchina.tmm`, un formato per tutte le macchine. Con `urdf` (cartella con modello) corse, rapidi e centri vengono
/// dall'URDF e ogni asse nomina il suo giunto; senza (macchine di base, macchine senza modello) si scrivono nel file:
/// `min`, `max`, `rapido`, per i rotativi anche `continuo`, `centro` e `su` = "testa" | "tavola", e la `g54`.
///
/// `tipo` = "fresa" (predefinito) | "tornio". Un tornio ha gli assi X e Z, `[mandrino] giunto` (il giunto che fa girare
/// il pezzo) e `[torretta]` al posto di cono, `[cambio_utensile]` e `[tavola]`. `naso` è la punta dell'utensile in
/// posizione di lavoro, `pezzo` un corpo che gira con il mandrino con l'origine sul suo asse (lo zero pezzo proposto).
/// Le direzioni di X e Z sono quelle dei giunti, quindi l'URDF resta com'è anche con il bancale inclinato. La quota
/// macchina X è sul raggio: che il programma la scriva sul diametro è una regola di lettura, non della macchina.
/// `[autocentrante]`: griffe disegnate dall'app, chiuse sul diametro di presa; senza URDF il tornio è solo griffe e
/// utensile.
/// shortcut: niente contromandrino finché non arriva la sua simulazione.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MachineFile {
    formato: String,
    versione: u32,
    #[serde(default = "mill")] tipo: String,
    nome: String,
    #[serde(default)] costruttore: String,
    #[serde(default)] modello: String,
    #[serde(default)] descrizione: String,
    /// Nome del controllo come nella libreria (es. "Haas NGC").
    controllo: String,
    /// vertical | horizontal | gantry | router
    struttura: String,
    urdf: Option<String>,
    riferimenti: Option<Refs>,
    /// Senza URDF: G54 predefinita in coordinate macchina (con l'URDF si calcola dal naso sul corpo pezzo).
    g54: Option<Vec3>,
    assi: std::collections::BTreeMap<String, AxisFile>,
    mandrino: SpindleFile,
    cambio_utensile: Option<ChangerFile>,
    torretta: Option<TurretFile>,
    contropunta: Option<TailstockFile>,
    autocentrante: Option<ChuckFile>,
    tavola: Option<TableFile>,
    #[serde(default)] collisioni: CollisionFile,
}
impl MachineFile {
    fn lathe(&self) -> bool { self.tipo == "tornio" }
    /// Magazzino della fresa o torretta del tornio: posti e tempo di cambio.
    fn table(&self) -> serde_json::Value { let t = self.tavola.as_ref(); json!({ "x": t.map_or(0.0, |t| t.x), "y": t.map_or(0.0, |t| t.y), "load": t.map_or(0.0, |t| t.carico) }) }
    fn changer(&self) -> (f64, f64) {
        match (&self.cambio_utensile, &self.torretta) { (Some(c), _) => (c.tasche, c.tempo), (_, Some(t)) => (t.posizioni, t.tempo), _ => (0.0, 0.0) }
    }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct Refs { naso: String, pezzo: String, piano: Option<String> }
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct AxisFile {
    giunto: Option<String>, segno: Option<f64>, rapido: Option<f64>,
    min: Option<f64>, max: Option<f64>, #[serde(default)] continuo: bool, centro: Option<Vec3>, su: Option<String>,
}
fn mill() -> String { "fresa".into() }

/// Legge `macchina.tmm` e controlla formato, versione e tipo.
fn parse_machine_file(text: &str) -> Result<MachineFile, String> {
    let f: MachineFile = toml::from_str(text).map_err(|e| format!("{MACHINE_FILE}: {e}"))?;
    if f.formato != "toolmotion-macchina" || f.versione != 1 { return Err(in_machine(trf!("serve {}", "formato = \"toolmotion-macchina\", versione = 1"))); }
    let no = |given: bool, what: &str| if given { Err(in_machine(what)) } else { Ok(()) };
    match f.tipo.as_str() {
        "fresa" => {
            no(f.mandrino.cono.is_none(), tr("manca il cono del mandrino"))?;
            no(f.contropunta.is_some(), tr("la contropunta è dei torni"))?;
            no(f.torretta.is_some() || f.mandrino.giunto.is_some(), tr("torretta e giunto del mandrino sono dei torni"))?;
        }
        "tornio" => {
            no(f.mandrino.cono.is_some() || f.cambio_utensile.is_some() || f.tavola.is_some(), &trf!("nei torni {}, {} e {} non servono: usa {}", "cono", "cambio_utensile", "tavola", "[torretta]"))?;
            no(f.torretta.is_none(), &trf!("un tornio vuole la {}", "[torretta] (posizioni, tempo)"))?;
            no(!crate::machines::LATHE_STRUCTURES.iter().any(|(k, _)| *k == f.struttura), &trf!("struttura «{}» non è di un tornio: {}", f.struttura, crate::machines::LATHE_STRUCTURES.map(|s| s.0).join(" | ")))?;
        }
        t => return Err(format!("{MACHINE_FILE}: tipo «{t}»: fresa | tornio")),
    }
    Ok(f)
}

/// Cinematica dell'app dai rotativi su testa e tavola (es. testa «B», tavola «C»).
fn kinematics_of(head: &str, table: &str) -> Result<&'static str, String> {
    Ok(match (head, table) {
        ("", "") => "3x", ("", "A") => "table-a", ("", "B") => "table-b", ("", "AC") => "table-ac", ("", "BC") => "table-bc",
        ("B", "C") => "head-b-table-c", ("AC", "") => "head-ac",
        (h, t) => return Err(in_machine(trf!("cinematica non gestita (testa «{}», tavola «{}»)", h, t))),
    })
}

fn check_lists(f: &MachineFile) -> Result<(), String> {
    if !crate::machines::CONTROLS.contains(&f.controllo.as_str()) { return Err(in_machine(trf!("controllo «{}» non in elenco", f.controllo))); }
    if let Some(c) = f.mandrino.cono.as_ref().filter(|c| !crate::machines::TAPERS.contains(&c.as_str())) { return Err(in_machine(trf!("cono «{}» non in elenco", c))); }
    Ok(())
}

/// Una macchina senza modello dal suo `macchina.tmm`: `None` se il file nomina un URDF (allora è una cartella da
/// leggere con [`read_package`]).
pub fn read_machine(text: &str, id: &str, library_id: &str) -> Result<Option<Machine>, String> {
    let f = parse_machine_file(text)?;
    if f.urdf.is_some() { return Ok(None); }
    let lathe = f.lathe();
    if f.autocentrante.as_ref().is_some_and(|c| c.griffe.is_some()) { return Err(in_machine(trf!("{} serve solo con l'urdf", "autocentrante, griffe"))); }
    if f.autocentrante.is_some() && !lathe { return Err(in_machine(tr("l'autocentrante è dei torni"))); }
    if f.riferimenti.is_some() || !f.collisioni.utensile.is_empty() || !f.collisioni.pezzo.is_empty() {
        return Err(in_machine(trf!("{} e {} servono solo con l'urdf", "riferimenti", "collisioni")));
    }
    check_lists(&f)?;
    // Tornio: X sul raggio e Z lungo il mandrino; C è il mandrino, attorno all'asse del pezzo.
    let (allowed, needed) = if lathe { ("XZC", "XZ") } else { ("XYZABC", "XYZ") };
    if let Some(n) = f.assi.keys().find(|n| !allowed.contains(n.as_str()) || n.len() != 1) { return Err(in_machine(trf!("asse «{}» non gestito ({})", n, allowed))); }
    let (mut axes, mut head, mut table) = (Vec::new(), String::new(), String::new());
    for n in ["X", "Y", "Z", "A", "B", "C"] {
        let Some(a) = f.assi.get(n) else {
            if needed.contains(n) { return Err(in_machine(trf!("manca l'asse {}", n))); }
            continue;
        };
        if a.giunto.is_some() || a.segno.is_some() { return Err(in_machine(trf!("asse {}, {} e {} servono solo con l'urdf", n, "giunto", "segno"))); }
        let need = |v: Option<f64>, k: &str| v.ok_or(in_machine(trf!("asse {}, manca {}", n, k)));
        let (min, max, rapid) = (need(a.min, "min")?, need(a.max, "max")?, need(a.rapido, "rapido")?);
        if "XYZ".contains(n) {
            if a.continuo || a.centro.is_some() || a.su.is_some() { return Err(in_machine(trf!("asse {}, {}, {} e {} sono dei rotativi", n, "continuo", "centro", "su"))); }
            axes.push(json!({ "name": n, "type": "linear", "min": min, "max": max, "rapid": rapid, "accel": 4 }));
        } else {
            if lathe && (a.su.is_some() || a.centro.is_some()) { return Err(in_machine(trf!("asse {}, nel tornio C è il mandrino: togli {} e {}", n, "centro", "su"))); }
            let on = match a.su.as_deref() { _ if lathe => "table", Some("testa") => "head", Some("tavola") => "table", _ => return Err(in_machine(trf!("asse {}, {}", n, "su = \"testa\" | \"tavola\""))) };
            if on == "head" { head.push_str(n) } else { table.push_str(n) }
            let center = if lathe { [0.0; 3] } else { a.centro.ok_or(in_machine(trf!("asse {}, manca {}", n, "centro")))? };
            axes.push(json!({ "name": n, "type": "rotary", "min": min, "max": max, "continuous": a.continuo, "rapid": rapid, "center": center, "on": on }));
        }
    }
    let g54 = f.g54.ok_or(in_machine(trf!("manca {}", "g54")))?;
    let v = json!({
        "id": id, "libraryId": library_id, "revision": 0, "name": f.nome, "manufacturer": f.costruttore, "model": f.modello,
        "control": f.controllo, "structure": f.struttura, "description": f.descrizione, "axes": axes,
        "kinematics": if lathe { if table == "C" { "lathe-xzc" } else { "lathe-xz" } } else { kinematics_of(&head, &table)? },
        "spindle": { "minRpm": f.mandrino.giri_min, "maxRpm": f.mandrino.giri_max, "power": f.mandrino.potenza, "taper": f.mandrino.cono },
        "toolChanger": { "pockets": f.changer().0, "changeTime": f.changer().1 },
        "table": f.table(), "g54": g54, "chuck": f.autocentrante.as_ref().map(ChuckFile::json),
    });
    validate_machine(&v).map(Some)
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SpindleFile { #[serde(default)] giri_min: f64, giri_max: f64, #[serde(default)] potenza: f64, cono: Option<String>, giunto: Option<String> }
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ChangerFile { tasche: f64, tempo: f64, magazzino: Option<MagazineFile> }
/// Il magazzino della fresa nel modello: il giunto che gira il disco, il corpo sul posto 1 (la posa del naso quando
/// prende quell'utensile), le quote macchina del cambio, la slitta e di quanto si sfila il cono.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct MagazineFile { giunto: String, posto: String, cambio: std::collections::BTreeMap<String, f64>, slitta: Option<SlideFile>, braccio: Option<ArmFile>, sfilo: f64, #[serde(default)] utensili: Option<String> }
/// Il braccio di scambio a doppia pinza: i suoi giunti (gradi per aggancio e ribaltamento) e quello del bicchiere.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ArmFile { giro: String, sfilo: String, aggancio: f64, bicchiere: String, ribaltamento: f64 }
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct SlideFile { giunto: String, corsa: f64, #[serde(default)] assiale: bool }
/// Tornio: giunto della contropunta, del canotto e corpo sulla punta del centro.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TailstockFile { giunto: String, canotto: String, punta: String }
/// Tornio: autocentrante con `numero` griffe alte `altezza` sulla faccia, corpo di `diametro` (mm). `griffe`, solo con
/// l'urdf: il corpo con le griffe del modello, che l'app nasconde quando disegna le sue.
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ChuckFile { griffe: Option<String>, #[serde(default = "three")] numero: u32, diametro: f64, altezza: f64 }
fn three() -> u32 { 3 }
impl ChuckFile {
    fn json(&self) -> serde_json::Value { json!({ "jaws": self.numero, "diameter": self.diametro, "height": self.altezza }) }
}
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TurretFile { posizioni: f64, tempo: f64, attacco_assiale: Option<String>, giunto: Option<String> }
#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct TableFile { x: f64, y: f64, carico: f64 }
#[derive(Deserialize, Default, Clone)]
#[serde(deny_unknown_fields)]
struct CollisionFile { #[serde(default)] utensile: Vec<String>, #[serde(default)] pezzo: Vec<String> }

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct ControlFile {
    formato: String,
    versione: u32,
    linguaggio: Dialect,
    #[serde(default = "mm")] quote_senza_punto: String,
    #[serde(default = "auto")] compensazione_raggio: String,
    #[serde(default = "program")] assi_rotativi: String,
}
fn mm() -> String { "mm".into() }
fn auto() -> String { "automatica".into() }
fn program() -> String { "programma".into() }

/// Come il controllo legge i programmi (`controllo.tmc`).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ControlRules { pub dialect: Dialect, pub decimal: Decimal, pub compensation: Option<bool>, pub rotary: RotaryMode }

pub fn parse_control(text: &str) -> Result<ControlRules, String> {
    let f: ControlFile = toml::from_str(text).map_err(|e| format!("{CONTROL_FILE}: {e}"))?;
    if f.formato != "toolmotion-controllo" || f.versione != 1 { return Err(in_control(trf!("serve {}", "formato = \"toolmotion-controllo\", versione = 1"))); }
    let decimal = match f.quote_senza_punto.as_str() { "mm" => Decimal::Calculator, "unita-minime" => Decimal::Fanuc, o => return Err(format!("{CONTROL_FILE}: quote_senza_punto «{o}»: mm | unita-minime")) };
    let compensation = match f.compensazione_raggio.as_str() { "automatica" => None, "sul-contorno" => Some(true), "centro-utensile" => Some(false), o => return Err(format!("{CONTROL_FILE}: compensazione_raggio «{o}»: automatica | sul-contorno | centro-utensile")) };
    let rotary = match f.assi_rotativi.as_str() { "programma" => RotaryMode::Auto, "tcp" => RotaryMode::Tcp, "assi" => RotaryMode::Joint, o => return Err(format!("{CONTROL_FILE}: assi_rotativi «{o}»: programma | tcp | assi")) };
    Ok(ControlRules { dialect: f.linguaggio, decimal, compensation, rotary })
}

/// Un asse CNC e il giunto URDF che muove: valore del giunto = segno × quota (mm, o gradi → radianti).
#[derive(Clone, Debug)]
pub struct AxisLink { pub name: String, pub joint: String, pub sign: f64, pub rotary: bool, pub head: bool }

/// La macchina letta da una cartella.
#[derive(Clone, Debug)]
pub struct Package {
    pub machine: Machine,
    pub urdf: Urdf,
    /// L'URDF nella cartella (come lo nomina `macchina.tmm`).
    pub urdf_file: String,
    pub axes: Vec<AxisLink>,
    /// Corpi URDF: naso del mandrino e corpo che porta il pezzo.
    pub nose: String,
    pub work: String,
    /// Il sistema CNC dentro il corpo `work` (solo rotazione). Fresa: identità, il corpo ha già gli assi CNC. Tornio:
    /// X e Z presi dai giunti.
    pub frame: Xf,
    pub rules: ControlRules,
    /// Gruppi per le collisioni: corpi dal lato utensile e dal lato pezzo.
    pub tool_side: Vec<String>,
    pub work_side: Vec<String>,
    /// Tornio: giunto della contropunta, del canotto, corpo sulla punta del centro.
    pub tailstock: Option<[String; 3]>,
    /// Giunti fermi in una posizione data dal setup (contropunta in presa), aggiunti a quelli degli assi.
    pub aux: Vec<(String, f64)>,
    /// Tornio: il centro della faccia della torretta dove si fissa il blocco degli utensili assiali (bareni, punte),
    /// dalla punta `nose`, negli assi del pezzo (mm).
    pub axial_mount: Option<Vec3>,
    /// Fresa con un divisore sulla tavola (`[riferimenti] piano`): il centro della zona libera del piano tavola, dall'origine
    /// del corpo `work` con i rotativi a zero, negli assi CNC (mm). `machine.g54 + plane` è la G54 su quel punto.
    pub plane: Option<Vec3>,
    /// Tornio: il corpo con le griffe del modello (`[autocentrante] griffe`).
    pub jaws: Option<String>,
    /// Tornio: il giunto che gira la torretta e il passo tra due stazioni (radianti). Giunto a 0 = stazione 1 in lavoro.
    pub turret: Option<(String, f64)>,
    /// Fresa: il magazzino utensili del modello (`[cambio_utensile.magazzino]`).
    pub magazine: Option<Magazine>,
}

/// Magazzino di una fresa: il mandrino prende l'utensile da solo, oppure lo scambia il braccio (`arm`).
#[derive(Clone, Debug)]
pub struct Magazine {
    /// Giunto del disco e passo fra due posti (radianti). Giunto a 0 = posto 1 sul punto di presa.
    pub index: String,
    pub pitch: f64,
    /// Corpo sul posto 1: con le quote di `change` e il disco accostato coincide con il naso.
    pub pocket: String,
    /// Quote macchina del cambio (asse, valore), nell'ordine in cui si raggiungono: Z, Y, X.
    pub change: Vec<(usize, f64)>,
    /// Giunto della slitta e corsa (mm). Assiale: sfila il disco dal cono; altrimenti lo accosta al mandrino, e il cono lo
    /// sfila la Z salendo di `pull`.
    pub slide: Option<(String, f64, bool)>,
    pub pull: f64,
    /// Gli utensili generici del modello: l'app li nasconde quando mette nei posti quelli del programma.
    pub tools: Option<String>,
    pub arm: Option<Arm>,
}

/// Braccio di scambio: gira di `grip` (radianti) e aggancia l'utensile nel mandrino e quello nel bicchiere, scende di `pull`,
/// gira di mezzo giro, risale e torna indietro. Il bicchiere sul punto di presa si ribalta di `tilt` (radianti).
#[derive(Clone, Debug)]
pub struct Arm { pub swing: String, pub lift: String, pub grip: f64, pub pot: String, pub tilt: f64 }

/// Un istante del cambio utensile: quote macchina, slitta (mm), posto sul punto di presa, utensile nel mandrino; con il
/// braccio anche bicchiere (radianti), giro (radianti) e discesa (mm) del braccio.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MagazineStep { pub axes: [f64; 6], pub slide: f64, pub station: f64, pub held: Held, pub tilt: f64, pub swing: f64, pub lift: f64 }
impl MagazineStep {
    pub fn rest(axes: [f64; 6], station: f64) -> Self { MagazineStep { axes, slide: 0.0, station, held: Held::Old, tilt: 0.0, swing: 0.0, lift: 0.0 } }
}
/// `Arm`: il vecchio e il nuovo sono tutti e due nelle pinze del braccio.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Held { Old, None, New, Arm }

impl Magazine {
    /// La pausa del cambio alla frazione `f`, partendo dalle quote `axes`: si va alla quota di cambio, si lascia l'utensile
    /// `from` nel suo posto, il disco gira fino a `to` per la via più corta, si prende il nuovo e si torna.
    pub fn at(&self, f: f64, axes: [f64; 6], from: f64, to: f64) -> MagazineStep {
        if let Some(arm) = &self.arm { return self.arm_at(arm, f, axes, from, to); }
        let radial = self.slide.as_ref().filter(|s| !s.2).map_or(0.0, |s| s.1);
        let axial = self.slide.as_ref().filter(|s| s.2).map_or(0.0, |s| s.1);
        // Andata: un tratto per asse, più l'accostamento e lo sfilo; poi il disco gira per un quinto della pausa.
        let legs = self.change.len() + usize::from(radial != 0.0) + 1;
        let turn = 0.2;
        let half = (1.0 - turn) / 2.0;
        let done = if f < half { f / half } else if f > 1.0 - half { (1.0 - f) / half } else { 1.0 } * legs as f64;
        let part = |k: usize| (done - k as f64).clamp(0.0, 1.0);
        let mut out = MagazineStep { held: if f < 0.5 { Held::Old } else { Held::New }, ..MagazineStep::rest(axes, from) };
        for (k, &(axis, v)) in self.change.iter().enumerate() { out.axes[axis] += (v - axes[axis]) * part(k); }
        if radial != 0.0 { out.slide = radial * part(self.change.len()); }
        let pulled = part(legs - 1);
        if axial != 0.0 { out.slide = axial * pulled; } else { out.axes[2] += self.pull * pulled; }
        if pulled > 0.0 { out.held = Held::None; }
        out.station += self.shortest(from, to) * ((f - half) / turn).clamp(0.0, 1.0);
        out
    }
    /// Quanti posti da `from` a `to` per la via più corta.
    fn shortest(&self, from: f64, to: f64) -> f64 {
        let (d, n) = (to - from, (std::f64::consts::TAU / self.pitch).round());
        if d.abs() > n / 2.0 { d - d.signum() * n } else { d }
    }
    /// Con il braccio: mentre gli assi vanno alle quote di cambio il disco porta il posto `to` in presa e il bicchiere si
    /// ribalta; poi aggancio, sfilo, mezzo giro, risalita e braccio a riposo, e tutto torna.
    fn arm_at(&self, arm: &Arm, f: f64, axes: [f64; 6], from: f64, to: f64) -> MagazineStep {
        let part = |a: f64, b: f64| ((f - a) / (b - a)).clamp(0.0, 1.0);
        let mut out = MagazineStep::rest(axes, from + self.shortest(from, to) * part(0.0, 0.22));
        let done = (part(0.0, 0.34) - part(0.66, 1.0)) * self.change.len() as f64;
        for (k, &(axis, v)) in self.change.iter().enumerate() { out.axes[axis] += (v - axes[axis]) * (done - k as f64).clamp(0.0, 1.0); }
        out.tilt = arm.tilt * (part(0.22, 0.34) - part(0.66, 0.78));
        // Dopo il mezzo giro il braccio, uguale a sé stesso, torna indietro del solo aggancio.
        out.swing = arm.grip * (part(0.34, 0.40) - part(0.60, 0.66)) + std::f64::consts::PI * part(0.44, 0.56);
        out.lift = self.pull * (part(0.40, 0.44) - part(0.56, 0.60));
        out.held = if f < 0.40 { Held::Old } else if f < 0.60 { Held::Arm } else { Held::New };
        out
    }
}

/// Il moto (nel mondo) del braccio dall'aggancio al giro `swing` e alla discesa `lift`.
fn arm_motion(urdf: &Urdf, a: &Arm, swing: f64, lift: f64) -> Option<Xf> {
    let child = &urdf.joint(&a.swing)?.child;
    let pose = |s: f64, l: f64| urdf.pose(child, &HashMap::from([(a.swing.clone(), s), (a.lift.clone(), l)]));
    Some(pose(swing, lift).mul(&pose(a.grip, 0.0).inverse()))
}

impl Package {
    /// La posa del posto `station` del magazzino all'istante `step`: quella del naso quando prende quell'utensile.
    pub fn pocket_pose(&self, q: &HashMap<String, f64>, step: &MagazineStep, station: f64) -> Option<Xf> {
        let m = self.magazine.as_ref()?;
        let mut q = q.clone();
        q.extend(self.magazine_joints(step));
        q.insert(m.index.clone(), (step.station - station) * m.pitch);
        // Si ribalta solo il bicchiere sul punto di presa.
        if let Some(arm) = &m.arm && ((step.station - station) * m.pitch).cos() < (m.pitch / 2.0).cos() { q.insert(arm.pot.clone(), 0.0); }
        Some(self.urdf.pose(&m.pocket, &q))
    }
    /// I giunti del magazzino all'istante `step`. Con il braccio il bicchiere mobile è uno solo e il disco è uguale a ogni
    /// posto: gira solo della parte frazionaria, così in presa c'è sempre quel bicchiere.
    pub fn magazine_joints(&self, step: &MagazineStep) -> Vec<(String, f64)> {
        let Some(m) = &self.magazine else { return vec![] };
        let mut out = vec![(m.index.clone(), if m.arm.is_some() { step.station - step.station.round() } else { step.station - 1.0 } * m.pitch)];
        out.extend(m.slide.iter().map(|s| (s.0.clone(), step.slide)));
        if let Some(a) = &m.arm { out.extend([(a.swing.clone(), step.swing), (a.lift.clone(), step.lift), (a.pot.clone(), step.tilt)]); }
        out
    }
    /// Il moto (nel mondo) di ciò che il braccio tiene, da quando l'ha agganciato all'istante `step`.
    pub fn arm_motion(&self, step: &MagazineStep) -> Option<Xf> {
        let a = self.magazine.as_ref()?.arm.as_ref()?;
        arm_motion(&self.urdf, a, step.swing, step.lift)
    }
    /// Valori dei giunti per le quote macchina `coords` (X Y Z A B C, mm e gradi).
    pub fn joints(&self, coords: &[f64; 6]) -> HashMap<String, f64> {
        let mut q = joints_of(&self.axes, coords);
        q.extend(self.aux.iter().cloned());
        q
    }
    /// Il giunto della torretta e il suo valore con la stazione `station` in lavoro (anche frazionaria, mentre gira).
    pub fn turret_at(&self, station: f64) -> Option<(String, f64)> {
        self.turret.as_ref().map(|(j, pitch)| (j.clone(), (station - 1.0) * pitch))
    }
    /// Torretta alle quote `q`, con la stazione `now` in lavoro: il moto (nel mondo) di ciò che sta in lavoro con la
    /// stazione `station` fino al suo posto sulla torretta, una rotazione attorno all'asse del giunto.
    pub fn station_motion(&self, q: &HashMap<String, f64>, now: f64, station: f64) -> Option<Xf> {
        let (j, pitch) = self.turret.as_ref()?;
        let joint = self.urdf.joint(j)?;
        let a = self.urdf.pose(&joint.child, q);
        Some(a.mul(&Xf::turn(joint.axis, (now - station) * pitch)).mul(&a.inverse()))
    }
    /// Contropunta in presa con la punta del centro in `at` (mondo, mm): valori di contropunta e canotto. Il canotto sta a
    /// metà corsa; se la contropunta non ci arriva, lei va a fine corsa e il canotto fa il resto.
    pub fn tailstock_at(&self, at: Vec3) -> Result<Vec<(String, f64)>, String> {
        let [joint, quill, tip] = self.tailstock.as_ref().ok_or(tr("la macchina non ha la contropunta"))?;
        let limit = |n: &str| self.urdf.joints.iter().find(|j| j.name == n).and_then(|j| j.limit).unwrap_or((0.0, 0.0));
        let mut q = joints_of(&self.axes, &[0.0; 6]);
        let mut tip_at = |t: f64, c: f64| { q.insert(joint.clone(), t); q.insert(quill.clone(), c); self.urdf.pose(tip, &q).t };
        let (p0, pt, pc) = (tip_at(0.0, 0.0), tip_at(1.0, 0.0), tip_at(0.0, 1.0));
        // Quanto muovere un giunto (mm) perché la punta vada da `from` ad `at`, lungo la direzione di 1 mm del giunto.
        let along = |from: Vec3, unit: Vec3| {
            let d = [0, 1, 2].map(|i| unit[i] - p0[i]);
            (0..3).map(|i| (at[i] - from[i]) * d[i]).sum::<f64>() / (0..3).map(|i| d[i] * d[i]).sum::<f64>().max(1e-12)
        };
        let ((tl, th), (cl, ch)) = (limit(joint), limit(quill));
        let mid = (cl + ch) / 2.0;
        let t = along([0, 1, 2].map(|i| p0[i] + mid * (pc[i] - p0[i])), pt).clamp(tl, th);
        let c = along([0, 1, 2].map(|i| p0[i] + t * (pt[i] - p0[i])), pc);
        if c < cl - 1e-6 || c > ch + 1e-6 {
            return Err(trf!("Contropunta: la punta non arriva alla faccia della barra (corsa della contropunta {}…{} mm, del canotto {}…{} mm)", crate::js::fmt(tl), crate::js::fmt(th), crate::js::fmt(cl), crate::js::fmt(ch)));
        }
        Ok(vec![(joint.clone(), t), (quill.clone(), c)])
    }
    fn linear(g: Vec3) -> [f64; 6] { [g[0], g[1], g[2], 0.0, 0.0, 0.0] }
    /// L'origine pezzo nel corpo `work`: dove sta il naso quando le quote macchina sono G54 (rotativi a zero).
    pub fn work_origin(&self, g54: Vec3) -> Vec3 {
        let q = self.joints(&Package::linear(g54));
        self.work_pose(&q).inverse().apply(self.urdf.pose(&self.nose, &q).t)
    }
    /// Il sistema CNC nel mondo, con l'origine del corpo `work`.
    fn work_pose(&self, q: &HashMap<String, f64>) -> Xf { self.urdf.pose(&self.work, q).mul(&self.frame) }
    /// Sistema del pezzo nel mondo, con i giunti `q`: assi del corpo `work`, origine G54.
    /// Dal sistema del pezzo alla vista «Generale»: la macchina ferma, la tavola e il pezzo che si muovono con gli assi.
    /// Con gli assi a `at` coincide con il sistema del pezzo (quelli di inizio programma, rotativi a zero).
    pub fn display_frame(&self, axes: &[f64; 6], at: &[f64; 6], g54: Vec3) -> Xf {
        self.work_frame(&self.joints(at), g54).inverse().mul(&self.work_frame(&self.joints(axes), g54))
    }
    pub fn work_frame(&self, q: &HashMap<String, f64>, g54: Vec3) -> Xf {
        self.work_pose(q).mul(&Xf::at(self.work_origin(g54)))
    }
    /// Centri dei rotativi come li vuole la cinematica dell'app: punto dell'asse meno naso, con quote macchina G54.
    pub fn centers(&self, g54: Vec3) -> Vec<(String, Vec3)> {
        let q = self.joints(&Package::linear(g54));
        let nose = self.urdf.pose(&self.nose, &q).t;
        self.axes.iter().filter(|a| a.rotary).map(|a| {
            let j = self.urdf.joint(&a.joint).unwrap();
            // Tornio: nel sistema del pezzo (X radiale, Z del mandrino); per le frese `frame` è l'identità.
            (a.name.clone(), self.frame.inverse().dir(sub(self.urdf.pose(&j.parent, &q).mul(&j.origin).t, nose)))
        }).collect()
    }
    /// `m` (questa macchina, anche modificata in libreria) con i centri dei rotativi presi dall'URDF per questa G54.
    pub fn place(&self, m: &Machine, g54: Vec3) -> Machine {
        let mut m = m.clone();
        for (name, c) in self.centers(g54) {
            if let Some(crate::machines::AxisKind::Rotary { center, .. }) = m.axes.iter_mut().find(|a| a.name == name).map(|a| &mut a.kind) { *center = c; }
        }
        m
    }
}

fn joints_of(axes: &[AxisLink], coords: &[f64; 6]) -> HashMap<String, f64> {
    axes.iter().map(|a| {
        let v = coords["XYZABC".find(&a.name).unwrap_or(0)] * a.sign;
        (a.joint.clone(), if a.rotary { v.to_radians() } else { v })
    }).collect()
}

fn read(dir: &Path, file: &str) -> Result<String, String> {
    std::fs::read_to_string(dir.join(file)).map_err(|e| format!("{file}: {e}"))
}

/// Legge una cartella macchina (`macchina.tmm`, `controllo.tmc`, l'URDF che nomina). `package` è il nome che la
/// cartella avrà nei dati dell'app.
pub fn read_package(dir: &Path, package: &str) -> Result<Package, String> {
    let rules = match std::fs::read_to_string(dir.join(CONTROL_FILE)) { Ok(t) => parse_control(&t)?, Err(_) => ControlRules::default() };
    package_from(&read(dir, MACHINE_FILE)?, |file| read(dir, file), rules, package)
}

/// Come [`read_package`], dal testo di `macchina.tmm` e dell'URDF che nomina (le macchine di base con modello).
pub fn package_from(tmm: &str, urdf_text: impl FnOnce(&str) -> Result<String, String>, rules: ControlRules, package: &str) -> Result<Package, String> {
    let f = parse_machine_file(tmm)?;
    let Some(urdf_file) = f.urdf.clone() else { return Err(in_machine(tr("macchina senza modello (nessun urdf)"))) };
    if !inside(&urdf_file) { return Err(in_machine(tr("percorso URDF non ammesso"))); }
    let urdf = parse_urdf(&urdf_text(&urdf_file)?)?;
    build(f, urdf, rules, package).map(|p| Package { urdf_file, ..p })
}

/// I file di una cartella macchina che l'app usa: `macchina.tmm`, `controllo.tmc` se c'è, l'URDF e le sue mesh.
pub fn package_files(dir: &Path, p: &Package) -> Vec<String> {
    let mut out = vec![MACHINE_FILE.to_string()];
    if dir.join(CONTROL_FILE).is_file() { out.push(CONTROL_FILE.into()); }
    out.push(p.urdf_file.clone());
    for (_, visuals) in &p.urdf.links { for v in visuals { if !out.contains(&v.file) { out.push(v.file.clone()); } } }
    out
}

/// Il sistema CNC di un tornio nel corpo pezzo: X e Z sono le direzioni dei loro giunti (con il segno), Y = Z × X.
/// Il mandrino deve far girare il corpo pezzo attorno a Z, e l'origine del corpo deve stare sul suo asse.
fn lathe_frame(f: &MachineFile, urdf: &Urdf, axes: &[AxisLink], work: &str, work_chain: &[String], raw: &dyn Fn(&HashMap<String, f64>) -> Vec3) -> Result<Xf, String> {
    let zero = joints_of(axes, &[0.0; 6]);
    let dir = |n: &str| {
        let a = axes.iter().find(|a| a.name == n).unwrap();
        let mut q = zero.clone();
        q.insert(a.joint.clone(), a.sign);
        sub(raw(&q), raw(&zero))
    };
    let dot = |a: Vec3, b: Vec3| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let (x, z) = (dir("X"), dir("Z"));
    if dot(x, z).abs() > 1e-6 { return Err(in_machine(tr("i giunti di X e Z non sono perpendicolari"))); }
    let y = [z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]];
    let name = f.mandrino.giunto.as_ref().ok_or(in_machine(trf!("un tornio vuole il giunto del mandrino ({})", "[mandrino] giunto")))?;
    let j = urdf.joint(name).ok_or(in_machine(trf!("il giunto del mandrino «{}» non è nell'URDF", name)))?;
    if !matches!(j.kind, JointKind::Revolute | JointKind::Continuous) || !work_chain.contains(&j.name) {
        return Err(in_machine(trf!("il giunto del mandrino «{}» deve far girare il corpo pezzo «{}»", name, work)));
    }
    // L'asse del mandrino nel corpo pezzo: direzione e un suo punto.
    let (to_work, at) = (urdf.pose(work, &zero).inverse(), urdf.pose(&j.parent, &zero).mul(&j.origin));
    let (a, o) = (to_work.dir(at.dir(j.axis)), to_work.apply(at.t));
    if dot(a, z).abs() < 1.0 - 1e-6 { return Err(in_machine(trf!("l'asse Z non è parallelo all'asse del mandrino «{}»", name))); }
    let off = sub(o, a.map(|v| v * dot(o, a)));
    if dot(off, off).sqrt() > 0.01 { return Err(in_machine(trf!("l'origine del corpo pezzo «{}» non è sull'asse del mandrino", work))); }
    Ok(Xf { r: [0, 1, 2].map(|i| [x[i], y[i], z[i]]), t: [0.0; 3] })
}

fn build(f: MachineFile, urdf: Urdf, rules: ControlRules, package: &str) -> Result<Package, String> {
    let refs = f.riferimenti.as_ref().ok_or(in_machine(trf!("con l'urdf servono i riferimenti ({})", "naso, pezzo")))?;
    if f.g54.is_some() { return Err(in_machine(tr("con l'urdf la g54 si calcola dal modello: togli g54"))); }
    let has = |l: &str| urdf.links.iter().any(|(n, _)| n == l);
    for l in [&refs.naso, &refs.pezzo].into_iter().chain(&refs.piano).chain(&f.collisioni.utensile).chain(&f.collisioni.pezzo).chain(f.contropunta.as_ref().map(|t| &t.punta))
        .chain(f.torretta.as_ref().and_then(|t| t.attacco_assiale.as_ref())).chain(f.autocentrante.as_ref().and_then(|c| c.griffe.as_ref())) {
        if !has(l) { return Err(in_machine(trf!("il corpo «{}» non è nell'URDF", l))); }
    }
    let prismatic = |n: &str| urdf.joints.iter().any(|j| j.name == n && j.kind == JointKind::Prismatic && j.limit.is_some());
    if let Some(t) = &f.contropunta && !(prismatic(&t.giunto) && prismatic(&t.canotto)) {
        return Err(in_machine(format!("contropunta: {}", trf!("«{}» e «{}» vanno giunti prismatici con i limiti", t.giunto, t.canotto))));
    }
    let tailstock = f.contropunta.as_ref().map(|t| [t.giunto.clone(), t.canotto.clone(), t.punta.clone()]);
    let nose_chain: Vec<String> = urdf.chain(&refs.naso).iter().map(|j| j.name.clone()).collect();
    let work_chain: Vec<String> = urdf.chain(&refs.pezzo).iter().map(|j| j.name.clone()).collect();
    let mut axes = Vec::new();
    let names: &[&str] = if f.lathe() { &["X", "Z", "C"] } else { &["X", "Y", "Z", "A", "B", "C"] };
    for (name, a) in &f.assi {
        if !names.contains(&name.as_str()) { return Err(in_machine(trf!("asse «{}» non gestito ({})", name, names.join(" ")))); }
        if a.min.is_some() || a.max.is_some() || a.continuo || a.centro.is_some() || a.su.is_some() {
            return Err(in_machine(trf!("asse {}, con l'urdf corse e centri vengono dai giunti: togli {}", name, "min, max, continuo, centro, su")));
        }
        let (Some(giunto), Some(segno)) = (&a.giunto, a.segno) else { return Err(in_machine(trf!("asse {}, con l'urdf servono {} e {}", name, "giunto", "segno"))) };
        let j = urdf.joint(giunto).ok_or(in_machine(trf!("asse {}, il giunto «{}» non è nell'URDF", name, giunto)))?;
        if segno.abs() != 1.0 { return Err(in_machine(trf!("asse {}, {} deve essere 1 o -1", name, "segno"))); }
        let rotary = matches!(name.as_str(), "A" | "B" | "C");
        if rotary != matches!(j.kind, JointKind::Revolute | JointKind::Continuous) || j.kind == JointKind::Fixed {
            return Err(in_machine(if rotary { trf!("asse {}, il giunto «{}» non è rotativo", name, j.name) } else { trf!("asse {}, il giunto «{}» non è prismatico", name, j.name) }));
        }
        let (head, table) = (nose_chain.contains(&j.name), work_chain.contains(&j.name));
        if head == table { return Err(in_machine(trf!("asse {}, il giunto «{}» deve muovere solo il naso o solo il pezzo", name, j.name))); }
        axes.push(AxisLink { name: name.clone(), joint: j.name.clone(), sign: segno, rotary, head });
    }
    for n in names.iter().filter(|n| "XYZ".contains(**n)) { if !axes.iter().any(|a| a.name == *n) { return Err(in_machine(trf!("manca l'asse {}", n))); } }
    // Verso degli assi: +1 mm di quota sposta il naso di +1 mm rispetto al pezzo; i rotativi seguono `kinematics::turn`
    // (testa: rotazione fisica attorno all'asse positivo; tavola: il pezzo gira attorno all'asse negativo).
    let (nose, work) = (&refs.naso, &refs.pezzo);
    let zero = joints_of(&axes, &[0.0; 6]);
    let raw = |q: &HashMap<String, f64>| urdf.pose(work, q).inverse().apply(urdf.pose(nose, q).t);
    let frame = if f.lathe() { lathe_frame(&f, &urdf, &axes, work, &work_chain, &raw)? } else { Xf::ID };
    let rel = |q: &HashMap<String, f64>| frame.inverse().apply(raw(q));
    let rel0 = rel(&zero);
    if f.lathe() {
        if rel0[1].abs() > 0.01 { return Err(in_machine(trf!("la punta «{}» non è all'altezza dell'asse del mandrino (fuori di {} mm)", nose, format!("{:.3}", rel0[1])))); }
        if rel0[0] <= 0.0 { return Err(in_machine(tr("asse X, +X deve allontanare la punta dall'asse del mandrino: controlla il segno"))); }
        if rel0[2] <= 0.0 { return Err(in_machine(tr("asse Z, +Z deve allontanare la punta dall'autocentrante: controlla il segno"))); }
    }
    // Attacco assiale: fermo rispetto alla punta, comunque si muovano X e Z.
    let axial_mount = f.torretta.as_ref().and_then(|t| t.attacco_assiale.as_ref()).map(|l| {
        let off = |q: &HashMap<String, f64>| sub(frame.inverse().apply(urdf.pose(work, q).inverse().apply(urdf.pose(l, q).t)), rel(q));
        if near(off(&joints_of(&axes, &[1.0, 0.0, 1.0, 0.0, 0.0, 0.0])), off(&zero)) { Ok(off(&zero)) }
        else { Err(in_machine(trf!("l'attacco assiale «{}» deve muoversi con la punta «{}»", l, nose))) }
    }).transpose()?;
    // Piano della tavola: fermo rispetto al corpo pezzo, comunque si muovano X Y Z.
    let plane = refs.piano.as_ref().map(|l| {
        let off = |q: &HashMap<String, f64>| urdf.pose(work, q).inverse().apply(urdf.pose(l, q).t);
        if f.lathe() { Err(in_machine(trf!("il riferimento {} è delle frese", "piano"))) }
        else if near(off(&joints_of(&axes, &[1.0, 1.0, 1.0, 0.0, 0.0, 0.0])), off(&zero)) { Ok(off(&zero)) }
        else { Err(in_machine(trf!("il piano «{}» deve muoversi con il corpo pezzo «{}»", l, work))) }
    }).transpose()?;
    // Torretta: un giunto rotativo che porta via il corpo con sé ma non la punta, che resta la stazione in lavoro.
    let turret = match f.torretta.as_ref().and_then(|t| t.giunto.as_ref().map(|j| (t, j))) {
        Some((t, j)) => {
            let ok = urdf.joint(j).is_some_and(|x| matches!(x.kind, JointKind::Revolute | JointKind::Continuous));
            if !ok { return Err(in_machine(format!("torretta: {}", trf!("«{}» va un giunto rotativo dell'URDF", j)))); }
            if urdf.chain(nose).iter().any(|x| x.name == *j) { return Err(in_machine(format!("torretta: {}", trf!("il giunto «{}» non deve muovere la punta «{}»", j, nose)))); }
            if t.posizioni < 1.0 { return Err(in_machine(format!("torretta: {}", tr("servono le posizioni")))); }
            Some((j.clone(), std::f64::consts::TAU / t.posizioni))
        }
        None => None,
    };
    let magazine = f.cambio_utensile.as_ref().and_then(|c| c.magazzino.as_ref().map(|m| (c.tasche, m))).map(|(pockets, m)| -> Result<Magazine, String> {
        let bad = |t: String| in_machine(format!("magazzino: {t}"));
        if !urdf.joint(&m.giunto).is_some_and(|x| matches!(x.kind, JointKind::Revolute | JointKind::Continuous)) { return Err(bad(trf!("«{}» va un giunto rotativo dell'URDF", m.giunto))); }
        if let Some(s) = &m.slitta && !urdf.joint(&s.giunto).is_some_and(|x| x.kind == JointKind::Prismatic) { return Err(bad(trf!("«{}» va un giunto prismatico dell'URDF", s.giunto))); }
        if let Some(a) = &m.braccio {
            if m.slitta.is_some() { return Err(bad(tr("o la slitta o il braccio, non tutti e due").into())); }
            for j in [&a.giro, &a.bicchiere] { if !urdf.joint(j).is_some_and(|x| matches!(x.kind, JointKind::Revolute | JointKind::Continuous)) { return Err(bad(trf!("«{}» va un giunto rotativo dell'URDF", j))); } }
            if !urdf.joint(&a.sfilo).is_some_and(|x| x.kind == JointKind::Prismatic) { return Err(bad(trf!("«{}» va un giunto prismatico dell'URDF", a.sfilo))); }
        }
        for l in std::iter::once(&m.posto).chain(&m.utensili) { if !has(l) { return Err(bad(trf!("il corpo «{}» non è nell'URDF", l))); } }
        if pockets < 1.0 || m.sfilo <= 0.0 { return Err(bad(tr("servono le tasche e lo sfilo").into())); }
        if let Some(k) = m.cambio.keys().find(|k| !["X", "Y", "Z"].contains(&k.as_str())) { return Err(bad(trf!("{}: «{}» non è X, Y o Z", "cambio", k))); }
        let change: Vec<(usize, f64)> = [("Z", 2), ("Y", 1), ("X", 0)].iter().filter_map(|(n, i)| m.cambio.get(*n).map(|v| (*i, *v))).collect();
        let mag = Magazine { index: m.giunto.clone(), pitch: std::f64::consts::TAU / pockets, pocket: m.posto.clone(), change, pull: m.sfilo, tools: m.utensili.clone(),
            slide: m.slitta.as_ref().map(|s| (s.giunto.clone(), s.corsa, s.assiale)),
            arm: m.braccio.as_ref().map(|a| Arm { swing: a.giro.clone(), lift: a.sfilo.clone(), grip: a.aggancio.to_radians(), pot: a.bicchiere.clone(), tilt: a.ribaltamento.to_radians() }) };
        // Al cambio, con il disco accostato, il posto 1 sta nel naso: se no l'utensile salterebbe.
        let mut at = [0.0; 6];
        for (i, v) in &mag.change { at[*i] = *v; }
        let mut q = joints_of(&axes, &at);
        if let Some((j, run, false)) = &mag.slide { q.insert(j.clone(), *run); }
        if let Some(a) = &mag.arm { q.insert(a.pot.clone(), a.tilt); }
        let (mut p, n) = (urdf.pose(&mag.pocket, &q), urdf.pose(nose, &q));
        // Il braccio porta lì il posto con mezzo giro.
        if let Some(a) = &mag.arm && let Some(half) = arm_motion(&urdf, a, a.grip + std::f64::consts::PI, 0.0) { p = half.mul(&p); }
        if !near(p.t, n.t) || !(0..3).all(|i| near(p.r[i], n.r[i])) { return Err(bad(trf!("alle quote di cambio il posto «{}» deve coincidere con il naso: posto {}, naso {}", mag.pocket, format!("{:?}", p.t), format!("{:?}", n.t)))); }
        Ok(mag)
    }).transpose()?;
    let mut json_axes = Vec::new();
    for (k, n) in ["X", "Y", "Z", "A", "B", "C"].iter().enumerate() {
        let Some(a) = axes.iter().find(|a| a.name == *n) else { continue };
        let j = urdf.joint(&a.joint).unwrap();
        let rapid = match f.assi[*n].rapido { Some(r) => r, None => j.velocity.map(|v| if a.rotary { v.to_degrees() * 60.0 } else { v * 60.0 })
            .map(|v| (v * 10.0).round() / 10.0)
            .ok_or(in_machine(trf!("asse {}, manca il rapido ({} qui o {} nell'URDF)", n, "rapido", "velocity")))? };
        let (lo, hi) = j.limit.map_or((-360.0, 360.0), |(l, h)| {
            let (l, h) = if a.rotary { (l.to_degrees(), h.to_degrees()) } else { (l, h) };
            // I radianti dell'URDF hanno sei cifre: le corse si arrotondano al millesimo (+0.0 toglie lo zero negativo).
            let r = |v: f64| (v * 1000.0).round() / 1000.0 + 0.0;
            if a.sign > 0.0 { (r(l), r(h)) } else { (r(-h), r(-l)) }
        });
        if a.rotary {
            let e = [0, 1, 2].map(|i| if i == k - 3 { 1.0 } else { 0.0 });
            let world = frame.inverse().dir(urdf.pose(&j.parent, &zero).mul(&j.origin).dir(j.axis).map(|v| v * a.sign));
            let want = if a.head { e } else { e.map(|v| -v) };
            if !near(world, want) { return Err(in_machine(trf!("asse {0}, verso o direzione del giunto «{1}» diversi dalla convenzione (testa: +{0}, tavola: -{0} con segno 1)", n, j.name))); }
            json_axes.push(json!({ "name": n, "type": "rotary", "min": lo, "max": hi, "continuous": j.kind == JointKind::Continuous, "rapid": rapid, "center": [0, 0, 0], "on": if a.head { "head" } else { "table" } }));
        } else {
            let mut q = zero.clone();
            q.insert(a.joint.clone(), a.sign);
            let step = sub(rel(&q), rel0);
            let e = [0, 1, 2].map(|i| if i == k { 1.0 } else { 0.0 });
            if !near(step, e) { return Err(in_machine(trf!("asse {0}, +1 mm non sposta il naso di +1 mm in {0} rispetto al pezzo: controlla giunto e segno", n))); }
            json_axes.push(json!({ "name": n, "type": "linear", "min": lo, "max": hi, "rapid": rapid, "accel": 4 }));
        }
    }
    let rot = |head: bool| -> String { axes.iter().filter(|a| a.rotary && a.head == head).map(|a| a.name.as_str()).collect::<Vec<_>>().join("") };
    let kinematics = match (f.lathe(), rot(false).as_str()) {
        (true, "") => "lathe-xz",
        (true, "C") if f.mandrino.giunto.as_ref() == axes.iter().find(|a| a.name == "C").map(|a| &a.joint) => "lathe-xzc",
        (true, _) => return Err(in_machine(tr("tornio, l'asse C è il giunto del mandrino"))),
        _ => kinematics_of(&rot(true), &rot(false))?,
    };
    // G54 proposta: il naso sull'origine del corpo pezzo (rotativi a zero). Gli assi lineari sono già verificati unitari.
    // Tornio: la Y non esiste (la punta è già verificata sull'asse).
    let g54 = [0, 1, 2].map(|i| if f.lathe() && i == 1 { 0.0 } else { -rel0[i] });
    let v = json!({
        "id": format!("pkg-{package}"), "libraryId": "my-machines", "revision": 0, "name": f.nome, "manufacturer": f.costruttore, "model": f.modello,
        "control": f.controllo, "structure": f.struttura, "kinematics": kinematics, "description": f.descrizione, "axes": json_axes,
        "spindle": { "minRpm": f.mandrino.giri_min, "maxRpm": f.mandrino.giri_max, "power": f.mandrino.potenza, "taper": f.mandrino.cono },
        "toolChanger": { "pockets": f.changer().0, "changeTime": f.changer().1 },
        "table": f.table(), "g54": g54, "package": package, "chuck": f.autocentrante.as_ref().map(ChuckFile::json),
    });
    check_lists(&f)?;
    if f.autocentrante.is_some() && !f.lathe() { return Err(in_machine(tr("l'autocentrante è dei torni"))); }
    let jaws = f.autocentrante.as_ref().and_then(|c| c.griffe.clone());
    let mut p = Package { machine: validate_machine(&v)?, urdf_file: String::new(), nose: nose.clone(), work: work.clone(), frame, urdf, axes, rules, tool_side: f.collisioni.utensile, work_side: f.collisioni.pezzo, tailstock, aux: vec![], axial_mount, plane, jaws, turret, magazine };
    p.machine = p.place(&p.machine, g54);
    Ok(p)
}

// ---------------- Mesh dei corpi ----------------

/// Aggiunge `m` a `positions`/`indices`, ogni vertice passato per `map`.
fn append(positions: &mut Vec<f32>, indices: &mut Vec<u32>, m: &crate::models::Mesh, map: impl Fn([f64; 3]) -> [f64; 3]) {
    let base = (positions.len() / 3) as u32;
    for c in m.positions.chunks_exact(3) { positions.extend(map([0, 1, 2].map(|k| f64::from(c[k]))).map(|x| x as f32)); }
    let n = (m.positions.len() / 3) as u32;
    match &m.indices { Some(ix) => indices.extend(ix.iter().map(|i| i + base)), None => indices.extend((0..n).map(|i| i + base)) }
}

/// Le mesh di ogni corpo che ne ha, una per colore (le `<visual>` dello stesso colore unite), in mm nel sistema del
/// corpo (origine e scala dell'URDF).
pub fn load_visuals(dir: &Path, urdf: &Urdf) -> Result<Vec<(String, Vec<(Option<[f32; 4]>, crate::models::Mesh)>)>, String> {
    let mut out = Vec::new();
    for (link, visuals) in &urdf.links {
        if visuals.is_empty() { continue; }
        let mut groups: Vec<(Option<[f32; 4]>, Vec<f32>, Vec<u32>)> = Vec::new();
        for v in visuals {
            let bytes = std::fs::read(dir.join(&v.file)).map_err(|e| format!("{}: {e}", v.file))?;
            let m = crate::models::parse_stl(&bytes).map_err(|e| format!("{}: {e}", v.file))?;
            let g = groups.iter().position(|g| g.0 == v.color).unwrap_or_else(|| { groups.push((v.color, vec![], vec![])); groups.len() - 1 });
            let (_, positions, indices) = &mut groups[g];
            append(positions, indices, &m, |p| v.origin.apply([0, 1, 2].map(|k| p[k] * v.scale[k])));
        }
        out.push((link.clone(), groups.into_iter().map(|(c, positions, indices)| (c, crate::models::Mesh { positions, indices: Some(indices), normals: None, slack: None })).collect()));
    }
    Ok(out)
}

/// Le mesh di ogni corpo che ne ha, unite (tutti i colori) e portate in mm nel sistema del corpo.
pub fn load_meshes(dir: &Path, urdf: &Urdf) -> Result<Vec<(String, crate::models::Mesh)>, String> {
    Ok(load_visuals(dir, urdf)?.into_iter().map(|(link, parts)| {
        let (mut positions, mut indices) = (Vec::new(), Vec::new());
        for (_, m) in &parts { append(&mut positions, &mut indices, m, |p| p); }
        (link, crate::models::Mesh { positions, indices: Some(indices), normals: None, slack: None })
    }).collect())
}

/// Mesh alleggerita per la vista: i vertici nella stessa cella di lato `cell` (mm) diventano uno, nella loro media;
/// i triangoli schiacciati e i doppioni spariscono. Errore di forma al più una cella.
pub fn simplify(m: &crate::models::Mesh, cell: f64) -> crate::models::Mesh {
    let n = m.positions.len() / 3;
    let mut cells: HashMap<[i64; 3], u32> = HashMap::new();
    let mut sums: Vec<([f64; 3], f64)> = Vec::new();
    let map: Vec<u32> = (0..n).map(|i| {
        let p = [0, 1, 2].map(|k| f64::from(m.positions[i * 3 + k]));
        let key = p.map(|x| (x / cell).floor() as i64);
        let id = *cells.entry(key).or_insert_with(|| { sums.push(([0.0; 3], 0.0)); (sums.len() - 1) as u32 });
        let s = &mut sums[id as usize];
        for k in 0..3 { s.0[k] += p[k]; }
        s.1 += 1.0;
        id
    }).collect();
    let tris = m.indices.clone().unwrap_or_else(|| (0..n as u32).collect());
    let mut seen = std::collections::HashSet::new();
    let mut indices = Vec::new();
    for t in tris.chunks_exact(3) {
        let t = [map[t[0] as usize], map[t[1] as usize], map[t[2] as usize]];
        if t[0] == t[1] || t[1] == t[2] || t[0] == t[2] { continue; }
        // Stesso triangolo con lo stesso verso, da qualunque vertice parta.
        let r = (0..3).map(|k| [t[k], t[(k + 1) % 3], t[(k + 2) % 3]]).min().unwrap();
        if seen.insert(r) { indices.extend(t); }
    }
    let positions = sums.iter().flat_map(|(s, c)| s.map(|x| (x / c) as f32)).collect();
    crate::models::Mesh { positions, indices: Some(indices), normals: None, slack: None }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::machine_kinematics::{kinematic_model, machine_axes, work_tip};

    /// Un 5 assi con la tavola B/C: X Y Z sull'utensile, B attorno a −Y e C attorno a −Z sotto, sulla tavola.
    const URDF: &str = r#"<robot name="t">
      <link name="base"/><link name="xc"/><link name="yr"/><link name="head"/><link name="nose"/><link name="trunnion"/><link name="platter"/><link name="top"/>
      <joint name="x_axis" type="prismatic"><parent link="base"/><child link="xc"/><axis xyz="1 0 0"/><limit lower="-0.762" upper="0" velocity="0.4"/></joint>
      <joint name="y_axis" type="prismatic"><parent link="xc"/><child link="yr"/><axis xyz="0 1 0"/><limit lower="-0.508" upper="0" velocity="0.4"/></joint>
      <joint name="z_axis" type="prismatic"><parent link="yr"/><child link="head"/><axis xyz="0 0 1"/><limit lower="-0.508" upper="0" velocity="0.4"/></joint>
      <joint name="nose_fixed" type="fixed"><parent link="head"/><child link="nose"/><origin xyz="0.33 0.9 0.877"/></joint>
      <joint name="b_axis" type="revolute"><parent link="base"/><child link="trunnion"/><origin xyz="0 0.643 0.317"/><axis xyz="0 -1 0"/><limit lower="-0.61" upper="2.09" velocity="0.87"/></joint>
      <joint name="c_axis" type="continuous"><parent link="trunnion"/><child link="platter"/><origin xyz="0 0 -0.05"/><axis xyz="0 0 -1"/><limit velocity="0.87"/></joint>
      <joint name="top_fixed" type="fixed"><parent link="platter"/><child link="top"/></joint>
    </robot>"#;

    /// Limiti rovesciati o non numerici: un errore all'importazione, non la chiusura dell'app quando servono.
    #[test]
    fn broken_limits_are_refused() {
        assert!(parse_urdf(URDF).is_ok());
        for bad in [r#"lower="0" upper="-0.762""#, r#"lower="nan" upper="0""#] {
            assert!(parse_urdf(&URDF.replacen(r#"lower="-0.762" upper="0""#, bad, 1)).is_err_and(|e| e.contains("x_axis")));
        }
    }
    const TMM: &str = r#"
formato = "toolmotion-macchina"
versione = 1
nome = "Prova 5 assi"
controllo = "Haas NGC"
struttura = "vertical"
urdf = "t.urdf"
riferimenti = { naso = "nose", pezzo = "top" }
[assi]
X = { giunto = "x_axis", segno = 1 }
Y = { giunto = "y_axis", segno = 1 }
Z = { giunto = "z_axis", segno = 1 }
B = { giunto = "b_axis", segno = 1 }
C = { giunto = "c_axis", segno = 1 }
[mandrino]
giri_max = 8100
cono = "CT40"
"#;

    fn package() -> Package { build(toml::from_str(TMM).unwrap(), parse_urdf(URDF).unwrap(), ControlRules::default(), "prova").unwrap() }

    #[test]
    fn package_machine_fields() {
        let p = package();
        let m = &p.machine;
        assert_eq!((m.kinematics.as_str(), m.spindle.taper.as_str(), m.package.as_deref()), ("table-bc", "CT40", Some("prova")));
        let x = m.axes.iter().find(|a| a.name == "X").unwrap();
        assert!((x.min + 762.0).abs() < 1e-9 && x.max == 0.0 && (x.rapid - 24000.0).abs() < 1e-6);
        // G54 proposta: naso sul piano del piatto.
        assert!(near(m.g54, [-330.0, -257.0, -610.0]), "{:?}", m.g54);
        // Centro di B rispetto all'origine pezzo: 50 mm sotto il piano.
        let b = p.centers(m.g54);
        assert!(near(b[0].1, [0.0, 0.0, 50.0]) && near(b[1].1, [0.0, 0.0, 0.0]), "{b:?}");
    }

    #[test]
    fn urdf_matches_app_kinematics() {
        let p = package();
        let g54 = [-300.0, -250.0, -600.0];
        let m = p.place(&p.machine, g54);
        let model = kinematic_model(Some(&m), None);
        let gauge = 120.0;
        for (prog, rot) in [([10.0, 20.0, 5.0], [0.0, 90.0, 0.0]), ([-30.0, 12.0, 40.0], [0.0, 35.0, 120.0]), ([5.0, -8.0, 2.0], [0.0, -20.0, -75.0])] {
            // Quote macchina a giunti (senza TCP), poi la punta vista dalla macchina URDF nel sistema del pezzo.
            let mc = machine_axes(&model, prog, rot, gauge, false, g54);
            let q = p.joints(&[mc[0], mc[1], mc[2], rot[0], rot[1], rot[2]]);
            let nose = p.urdf.pose(&p.nose, &q);
            let tip = nose.apply([0.0, 0.0, -gauge]);
            let urdf_tip = p.work_frame(&q, g54).inverse().apply(tip);
            let app_tip = work_tip(&model, prog, rot, gauge, false);
            assert!((0..3).all(|i| (urdf_tip[i] - app_tip[i]).abs() < 1e-6), "{prog:?} {rot:?}: urdf {urdf_tip:?} app {app_tip:?}");
        }
        // B+90: il piano del piatto guarda verso −X.
        let q = p.joints(&[0.0, 0.0, 0.0, 0.0, 90.0, 0.0]);
        let up = p.urdf.pose(&p.work, &q).dir([0.0, 0.0, 1.0]);
        assert!(near(up, [-1.0, 0.0, 0.0]), "{up:?}");
    }

    #[test]
    fn lathe_c_axis_matches_app_kinematics() {
        let p = package_from(include_str!("../macchine/base-3d-lathe-slant-c/macchina.tmm"),
            |_| Ok(include_str!("../macchine/base-3d-lathe-slant-c/tornio_inclinato_asse_c.urdf").to_string()), ControlRules::default(), "c").unwrap();
        let g54 = p.machine.g54;
        let model = kinematic_model(Some(&p.machine), None);
        assert_eq!((p.machine.kinematics.as_str(), model.table.len()), ("lathe-xzc", 1));
        // Attacco assiale: la faccia della stazione in lavoro sul bordo del disco.
        assert!(sub(p.axial_mount.unwrap(), [52.0, 0.0, 40.0]).iter().all(|d| d.abs() < 1e-3), "{:?}", p.axial_mount);
        // Disco a 12 stazioni: la stazione 3 è a 60°.
        assert_eq!(p.turret_at(3.0).map(|(j, q)| (j, q.to_degrees().round())), Some(("turret_index".into(), 60.0)));
        // Con la 3 in lavoro, la punta della 5 è dove il disco porta il punto che con la 5 in lavoro sta sulla punta.
        let at = |station: f64| { let mut q = p.joints(&[0.0; 6]); let (j, v) = p.turret_at(station).unwrap(); q.insert(j, v); q };
        let (q3, q5) = (at(3.0), at(5.0));
        let on_turret = p.urdf.pose("turret", &q5).inverse().apply(p.urdf.pose(&p.nose, &q5).t);
        let want = p.urdf.pose("turret", &q3).apply(on_turret);
        let got = p.station_motion(&q3, 3.0, 5.0).unwrap().apply(p.urdf.pose(&p.nose, &q3).t);
        assert!(near(got, want) && !near(got, p.urdf.pose(&p.nose, &q3).t), "{got:?} {want:?}");
        for (prog, c) in [([30.0, 0.0, -10.0], 90.0), ([12.5, 0.0, 3.0], -40.0), ([40.0, 0.0, -25.0], 215.0)] {
            // Senza TCP X Z sono le quote degli assi: la punta vista dal pezzo che gira con il mandrino.
            let rot = [0.0, 0.0, c];
            let mc = machine_axes(&model, prog, rot, 0.0, false, g54);
            let q = p.joints(&[mc[0], mc[1], mc[2], 0.0, 0.0, c]);
            let urdf_tip = p.work_frame(&q, g54).inverse().apply(p.urdf.pose(&p.nose, &q).t);
            let app_tip = work_tip(&model, prog, rot, 0.0, false);
            assert!((0..3).all(|i| (urdf_tip[i] - app_tip[i]).abs() < 1e-6), "{prog:?} C{c}: urdf {urdf_tip:?} app {app_tip:?}");
        }
        // C è l'angolo polare dell'utensile nel pezzo, visto dalla contropunta: C+90 lo porta su +Y (la tavola gira attorno a −C).
        let tip = work_tip(&model, [30.0, 0.0, 0.0], [0.0, 0.0, 90.0], 0.0, false);
        assert!(near(tip, [0.0, 30.0, 0.0]), "{tip:?}");
    }

    #[test]
    fn display_keeps_the_machine_still() {
        let p = package();
        let g54 = [-300.0, -250.0, -600.0];
        let at = [-290.0, -240.0, -480.0, 0.0, 0.0, 0.0];
        let id = p.display_frame(&at, &at, g54);
        assert!(near(id.apply([10.0, 20.0, 30.0]), [10.0, 20.0, 30.0]));
        // La base, portata dal sistema del pezzo alla vista, sta ferma qualunque siano gli assi.
        let base = |axes: [f64; 6]| { let q = p.joints(&axes); p.display_frame(&axes, &at, g54).mul(&p.work_frame(&q, g54).inverse()).mul(&p.urdf.pose("base", &q)).apply([100.0, 50.0, 20.0]) };
        let (a, b) = (base(at), base([-250.0, -200.0, -500.0, 0.0, 30.0, 140.0]));
        assert!(near(a, b), "{a:?} {b:?}");
    }

    #[test]
    fn simplify_merges_close_vertices() {
        // Due triangoli che condividono un lato più un triangolo minuscolo (lato 0,1 mm) che sparisce.
        let m = crate::models::Mesh { positions: vec![0.0, 0.0, 0.0, 10.0, 0.0, 0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 5.0, 5.0, 3.0, 5.1, 5.0, 3.0, 5.0, 5.1, 3.0],
            indices: Some(vec![0, 1, 2, 1, 3, 2, 4, 5, 6, 2, 0, 1]), normals: None, slack: None };
        let s = simplify(&m, 1.0);
        assert_eq!(s.indices.as_ref().unwrap().len(), 6, "il piccolo e il doppione ruotato vanno via");
        assert_eq!(s.positions.len(), 5 * 3);
    }

    /// Colore scritto nel corpo o richiamato per nome da <robot>; senza materiale o scritto male, nessun colore.
    #[test]
    fn urdf_material_colors() {
        let u = parse_urdf(r#"<robot name="r"><material name="blu"><color rgba="0 0 1 1"/></material>
            <link name="a"><visual><geometry><mesh filename="a.stl"/></geometry><material name="x"><color rgba="1 0.5 0 0.8"/></material></visual></link>
            <link name="b"><visual><geometry><mesh filename="b.stl"/></geometry><material name="blu"/></visual></link>
            <link name="c"><visual><geometry><mesh filename="c.stl"/></geometry><material name="y"><color rgba="1 2"/></material></visual></link>
            <link name="d"><visual><geometry><mesh filename="d.stl"/></geometry></visual></link></robot>"#).unwrap();
        let colors: Vec<_> = u.links.iter().map(|(_, v)| v[0].color).collect();
        assert_eq!(colors, [Some([1.0, 0.5, 0.0, 0.8]), Some([0.0, 0.0, 1.0, 1.0]), None, None]);
    }

    /// Due colori in un corpo: due mesh per la vista, una sola (con tutti i triangoli) per collisioni e cinematica.
    #[test]
    fn visuals_split_by_color() {
        let dir = std::env::temp_dir().join(format!("tm-colori-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let mut stl = vec![0u8; 80];
        stl.extend(1u32.to_le_bytes());
        for f in [0.0f32, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0] { stl.extend(f.to_le_bytes()); }
        stl.extend([0, 0]);
        for f in ["a.stl", "b.stl", "c.stl"] { std::fs::write(dir.join(f), &stl).unwrap(); }
        let u = parse_urdf(r#"<robot name="r"><link name="l">
            <visual><geometry><mesh filename="a.stl"/></geometry><material name="x"><color rgba="1 0 0 1"/></material></visual>
            <visual><geometry><mesh filename="b.stl"/></geometry><material name="y"><color rgba="0 0 1 1"/></material></visual>
            <visual><geometry><mesh filename="c.stl"/></geometry><material name="z"><color rgba="1 0 0 1"/></material></visual></link></robot>"#).unwrap();
        let parts = &load_visuals(&dir, &u).unwrap()[0].1;
        assert_eq!(parts.iter().map(|(c, m)| (*c, m.indices.as_ref().unwrap().len() / 3)).collect::<Vec<_>>(),
            [(Some([1.0, 0.0, 0.0, 1.0]), 2), (Some([0.0, 0.0, 1.0, 1.0]), 1)]);
        assert_eq!(load_meshes(&dir, &u).unwrap()[0].1.indices.as_ref().unwrap().len(), 9);
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Senza URDF la macchina si scrive tutta nel file; mescolare i due modi dà un errore chiaro.
    #[test]
    fn machine_without_model() {
        let head = "formato = \"toolmotion-macchina\"\nversione = 1\nnome = \"Prova\"\ncontrollo = \"Fanuc\"\nstruttura = \"vertical\"\n";
        let rest = "[mandrino]\ngiri_max = 10000\ncono = \"BT40\"\n";
        let axes = "[assi]\nX = { min = -100, max = 100, rapido = 30000 }\nY = { min = -50, max = 50, rapido = 30000 }\nZ = { min = -200, max = 0, rapido = 30000 }\n";
        let ok = format!("{head}g54 = [0, 0, -100]\n{axes}A = {{ min = -90, max = 90, rapido = 9000, centro = [0, 0, -50], su = \"tavola\" }}\n{rest}");
        let m = read_machine(&ok, "p", "my-machines").unwrap().unwrap();
        assert_eq!((m.kinematics.as_str(), m.g54, m.package.as_ref()), ("table-a", [0.0, 0.0, -100.0], None));
        let err = |text: &str| read_machine(text, "p", "my-machines").unwrap_err();
        assert!(err(&format!("{head}{axes}{rest}")).contains("manca g54"));
        assert!(err(&format!("{head}g54 = [0, 0, 0]\n{}{rest}", axes.replace("min = -100,", "giunto = \"x\", segno = 1, min = -100,"))).contains("solo con l'urdf"));
        let lathe = format!("{}tipo = \"tornio\"\ng54 = [0, 0, 0]\n{axes}[mandrino]\ngiri_max = 4000\n[torretta]\nposizioni = 8\ntempo = 1\n", head.replace("vertical", "lathe-flat"));
        // Tornio senza modello: X e Z (niente Y), autocentrante senza il corpo delle griffe.
        assert!(err(&lathe).contains("«Y» non gestito"));
        let plain = lathe.replace("Y = { min = -50, max = 50, rapido = 30000 }\n", "") + "[autocentrante]\ndiametro = 200\naltezza = 40\n";
        let m = read_machine(&plain, "p", "my-machines").unwrap().unwrap();
        assert_eq!((m.kinematics.as_str(), m.chuck), ("lathe-xz", Some(crate::machines::Chuck { jaws: 3, diameter: 200.0, height: 40.0 })));
        assert!(err(&plain.replace("[autocentrante]\n", "[autocentrante]\ngriffe = \"j\"\n")).contains("solo con l'urdf"));
        assert!(err(&lathe.replace("lathe-flat", "vertical")).contains("non è di un tornio"));
        assert!(err(&format!("{head}g54 = [0, 0, 0]\n{axes}[mandrino]\ngiri_max = 10000\n")).contains("manca il cono"));
        assert!(read_machine(&format!("{head}urdf = \"m.urdf\"\n{axes}{rest}"), "p", "my-machines").unwrap().is_none());
    }

    /// Il tornio piano di base: X e Z dai giunti (l'URDF ha Z in alto e il mandrino lungo X), quote sul raggio, zero
    /// sull'asse alla faccia delle griffe.
    #[test]
    fn lathe_package() {
        let (tmm, urdf) = (include_str!("../macchine/base-3d-lathe-flat/macchina.tmm"), include_str!("../macchine/base-3d-lathe-flat/tornio_piano.urdf"));
        let read = |tmm: &str| package_from(tmm, |_| Ok(urdf.to_string()), ControlRules::default(), "tornio");
        let p = read(tmm).unwrap();
        let m = &p.machine;
        assert_eq!((m.kinematics.as_str(), m.structure.as_str(), m.tool_changer.pockets), ("lathe-xz", "lathe-flat", 4.0));
        let axes: Vec<_> = m.axes.iter().map(|a| (a.name.as_str(), a.min, a.max, a.rapid)).collect();
        assert_eq!(axes, [("X", -220.0, 150.0, 24000.0), ("Z", -580.0, 0.0, 24000.0)]);
        assert!(near(m.g54, [-165.0, 0.0, -595.0]), "{:?}", m.g54);
        // Attacco assiale: la faccia della torretta verso l'asse, 35 mm oltre la punta in X e 40 mm dietro in Z.
        assert!(near(p.axial_mount.unwrap(), [35.0, 0.0, 40.0]), "{:?}", p.axial_mount);
        assert!(read(&tmm.replace("\"axial_mount\"", "\"spindle_face\"")).unwrap_err().contains("deve muoversi con la punta"));
        assert!(read(&tmm.replace("\"axial_mount\"", "\"manca\"")).unwrap_err().contains("«manca» non è nell'URDF"));
        // Torretta quadra: 90° a stazione, stazione 3 a 180°; il giunto va rotativo e non deve portare la punta.
        assert_eq!(p.turret_at(3.0).map(|(j, q)| (j, q.to_degrees().round())), Some(("toolpost_index".into(), 180.0)));
        assert!(read(&tmm.replace("\"toolpost_index\"", "\"tailstock\"")).unwrap_err().contains("va un giunto rotativo"));
        // La punta nel sistema del pezzo: a G54 sull'origine; +10 di X la allontana di 10 mm dall'asse.
        let tip = |x: f64, z: f64| { let q = p.joints(&[x, 0.0, z, 0.0, 0.0, 0.0]); p.work_frame(&q, m.g54).inverse().apply(p.urdf.pose(&p.nose, &q).t) };
        assert!(near(tip(-165.0, -595.0), [0.0; 3]) && near(tip(-155.0, -568.0), [10.0, 0.0, 27.0]), "{:?}", tip(-155.0, -568.0));
        // Contropunta in presa 400 mm fuori dalle griffe: la punta del centro lì, il canotto a metà corsa.
        let at = p.work_frame(&p.joints(&[0.0; 6]), m.g54).apply([0.0, 0.0, 400.0]);
        let aux = p.tailstock_at(at).unwrap();
        let mut q = p.joints(&[0.0; 6]);
        q.extend(aux.iter().cloned());
        assert!(near(p.urdf.pose("quill_tip", &q).t, at) && (aux[0].1 + 350.0).abs() < 1e-6 && (aux[1].1 - 65.0).abs() < 1e-6, "{aux:?}");
        assert!(p.tailstock_at(p.work_frame(&q, m.g54).apply([0.0, 0.0, 100.0])).unwrap_err().contains("non arriva"));
        let err = |from: &str, to: &str| { assert!(tmm.contains(from)); read(&tmm.replace(from, to)).err().unwrap() };
        assert!(err("segno = -1", "segno = 1").contains("allontanare la punta dall'asse"));
        assert!(err("segno = 1 }", "segno = -1 }").contains("dall'autocentrante"));
        assert!(err("giunto = \"spindle\"", "giunto = \"toolpost_index\"").contains("deve far girare il corpo pezzo"));
        assert!(err("pezzo = \"spindle_face\"", "pezzo = \"base_link\"").contains("deve far girare il corpo pezzo"));
        assert!(err("naso = \"tool_tip\"", "naso = \"toolpost\"").contains("altezza dell'asse"));
        assert!(err("Z = {", "Y = { giunto = \"tailstock\", segno = 1 }\nZ = {").contains("non gestito (X Z C)"));
        assert!(err("[torretta]\nposizioni = 4\ntempo = 1.5\nattacco_assiale = \"axial_mount\"\ngiunto = \"toolpost_index\"\n", "").contains("[torretta]"));
    }

    /// Il verticale con divisore: il piano libero della tavola sta accanto alle griffe e 135 mm sotto l'asse A, e si muove
    /// con la tavola. Senza divisore la G54 proposta è già sul piano.
    #[test]
    fn table_plane_reference() {
        let (tmm, urdf) = (include_str!("../macchine/base-3d-vmc-4x-a/macchina.tmm"), include_str!("../macchine/base-3d-vmc-4x-a/fresa_verticale_4assi_a.urdf"));
        let read = |tmm: &str| package_from(tmm, |_| Ok(urdf.to_string()), ControlRules::default(), "a");
        let p = read(tmm).unwrap();
        assert!(near(p.machine.g54, [-275.0, 0.0, -525.0]), "{:?}", p.machine.g54);
        assert!(near(p.plane.unwrap(), [375.0, 0.0, -135.0]), "{:?}", p.plane);
        assert!(read(&tmm.replace("\"table_plane\"", "\"spindle_nose\"")).unwrap_err().contains("deve muoversi con il corpo pezzo"));
        assert!(read(&tmm.replace("\"table_plane\"", "\"manca\"")).unwrap_err().contains("«manca» non è nell'URDF"));
    }

    /// Il cambio dal magazzino a ombrello: su in Z, accostamento, sfilo, disco per la via corta, e tutto all'indietro.
    #[test]
    fn magazine_change_sequence() {
        let m = Magazine { index: "i".into(), pitch: std::f64::consts::TAU / 16.0, pocket: "p".into(), change: vec![(2, -110.0)], slide: Some(("s".into(), 250.0, false)), pull: 110.0, tools: None, arm: None };
        let axes = [10.0, 20.0, -400.0, 0.0, 0.0, 0.0];
        let at = |f: f64| m.at(f, axes, 2.0, 15.0);
        assert_eq!(at(0.0), MagazineStep::rest(axes, 2.0));
        // Tre tratti di andata nel 40 % della pausa: alla fine del primo la testa è alla quota di cambio.
        let near = |a: f64, b: f64| (a - b).abs() < 1e-9;
        let s = at(0.4 / 3.0);
        assert!(near(s.axes[2], -110.0) && near(s.slide, 0.0) && s.held == Held::Old, "{s:?}");
        let s = at(0.8 / 3.0);
        assert!(near(s.axes[2], -110.0) && near(s.slide, 250.0), "{s:?}");
        // A metà: cono sfilato, disco a metà strada passando dal posto 16, mandrino vuoto.
        let s = at(0.5);
        assert!(near(s.axes[2], 0.0) && near(s.slide, 250.0) && near(s.station, 0.5) && s.held == Held::None, "{s:?}");
        let s = at(1.0);
        assert!(s.axes == axes && near(s.slide, 0.0) && near(s.station, -1.0) && s.held == Held::New, "{s:?}");
    }

    /// Il braccio di scambio: il bicchiere giusto si ribalta, i due utensili passano dalle pinze senza salti e alla fine il
    /// vecchio è nel posto del nuovo.
    #[test]
    fn arm_change_never_jumps() {
        let (tmm, urdf) = (include_str!("../macchine/base-3d-5x-ac-arm/macchina.tmm"), include_str!("../macchine/base-3d-5x-ac-arm/fresa_5assi_ac_braccio.urdf"));
        let read = |tmm: &str| package_from(tmm, |_| Ok(urdf.to_string()), ControlRules::default(), "braccio");
        let p = read(tmm).unwrap();
        let m = p.magazine.as_ref().unwrap();
        let axes = [120.0, -80.0, -300.0, 0.0, 0.0, 0.0];
        // Pose del vecchio (dal posto vuoto 2) e del nuovo (posto 19) all'istante f.
        let poses = |f: f64| {
            let s = m.at(f, axes, 2.0, 19.0);
            let q = p.joints(&s.axes);
            let (nose, pot) = (p.urdf.pose(&p.nose, &q), p.pocket_pose(&q, &s, 19.0).unwrap());
            match s.held { Held::Old => [nose, pot], Held::New => [pot, nose], _ => { let a = p.arm_motion(&s).unwrap(); [a.mul(&nose), a.mul(&pot)] } }
        };
        let n = 20000;
        let mut last = poses(0.0);
        for k in 1..=n {
            let now = poses(f64::from(k) / f64::from(n));
            for (a, b) in last.iter().zip(&now) {
                for tip in [[0.0; 3], [30.0, 0.0, -150.0]] {
                    let (a, b) = (a.apply(tip), b.apply(tip));
                    assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1.0), "f {}: {a:?} {b:?}", f64::from(k) / f64::from(n));
                }
            }
            last = now;
        }
        // A metà i coni sono sfilati e il braccio è a mezzo scambio; alla fine tutto è a riposo.
        let s = m.at(0.5, axes, 2.0, 19.0);
        assert!(s.held == Held::Arm && (s.lift - 45.0).abs() < 1e-9 && s.axes[..3] == [-350.0, 0.0, 0.0], "{s:?}");
        let s = m.at(1.0, axes, 2.0, 19.0);
        assert!(s.axes == axes && s.held == Held::New && s.tilt == 0.0 && s.lift == 0.0 && (s.station + 1.0).abs() < 1e-9 && (s.swing - std::f64::consts::PI).abs() < 1e-9, "{s:?}");
        // Gli altri bicchieri non si ribaltano.
        let s = m.at(0.36, axes, 2.0, 19.0);
        let down = |k: f64| p.pocket_pose(&p.joints(&s.axes), &s, k).unwrap().r[2][2];
        assert!((down(19.0) - 1.0).abs() < 1e-6 && [18.0, 20.0, 1.0, 9.0].iter().all(|k| down(*k) < 0.99), "{}", down(18.0));
        assert!(read(&tmm.replace("X = -350,", "X = -340,")).unwrap_err().contains("deve coincidere con il naso"));
        assert!(read(&tmm.replace("sfilo = 45\n", "sfilo = 45\nslitta = { giunto = \"arm_lift\", corsa = 1 }\n")).unwrap_err().contains("o la slitta o il braccio"));
    }

    /// L'orizzontale: con la testa in basso e il pallet tutto avanti niente sporge dal fronte della testa sopra il pallet
    /// (stesse mesh e tolleranza del controllo dell'app).
    #[test]
    fn horizontal_head_clears_the_pallet() {
        let id = "base-3d-hmc-4x-b";
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("macchine").join(id);
        let p = read_package(&dir, id).unwrap();
        let meshes = load_meshes(&dir, &p.urdf).unwrap();
        let bvh = |l: &str| crate::collide::Bvh::from_mesh(&simplify(&meshes.iter().find(|m| m.0 == l).unwrap().1, 2.0), &|q| q);
        let (head, pallet) = (bvh("spindle_head"), bvh("pallet"));
        let min = |n: &str| crate::machines::axis(&p.machine, n).unwrap().min;
        for x in [-400.0, 0.0, 400.0] { for y in [0.0, 20.0, 40.0, 60.0, 80.0] {
            let q = p.joints(&[x, min("Y") + y, min("Z"), 0.0, 0.0, 0.0]);
            assert!(!crate::collide::hits(&head, &pallet, &p.urdf.pose("spindle_head", &q).inverse().mul(&p.urdf.pose("pallet", &q)), 0.05), "X{x} Y+{y}");
        } }
    }

    #[test]
    fn paths_stay_inside() {
        assert!(inside("meshes/base.stl") && inside("haas.urdf"));
        for bad in ["../x.stl", "/etc/x", "C:\\x.stl", "\\\\server\\x", "package://m/x.stl", "a/../../x", ""] { assert!(!inside(bad), "{bad}"); }
    }

    /// Il tornio verticale di base: Z in alto lungo lo slittone, zero sulla faccia delle griffe, traversa ferma.
    #[test]
    fn vertical_lathe_package() {
        let (tmm, urdf) = (include_str!("../macchine/base-3d-lathe-vertical/macchina.tmm"), include_str!("../macchine/base-3d-lathe-vertical/tornio_verticale.urdf"));
        let p = package_from(tmm, |_| Ok(urdf.to_string()), ControlRules::default(), "verticale").unwrap();
        let m = &p.machine;
        assert_eq!((m.structure.as_str(), m.spindle.max_rpm), ("lathe-vertical", 450.0));
        assert!(near(m.g54, [-300.0, 0.0, -420.0]), "{:?}", m.g54);
        let tip = |x: f64, z: f64| { let q = p.joints(&[x, 0.0, z, 0.0, 0.0, 0.0]); p.work_frame(&q, m.g54).inverse().apply(p.urdf.pose(&p.nose, &q).t) };
        assert!(near(tip(-300.0, -420.0), [0.0; 3]) && near(tip(-290.0, -400.0), [10.0, 0.0, 20.0]), "{:?}", tip(-290.0, -400.0));
        // Attacco assiale: il centro della sede in fondo allo slittone.
        assert!(near(p.axial_mount.unwrap(), [0.0, 0.0, 72.0]), "{:?}", p.axial_mount);
    }

    #[test]
    fn control_rules() {
        let r = parse_control("formato = \"toolmotion-controllo\"\nversione = 1\nlinguaggio = \"haas\"\nquote_senza_punto = \"unita-minime\"\ncompensazione_raggio = \"centro-utensile\"").unwrap();
        assert_eq!(r, ControlRules { dialect: Dialect::Haas, decimal: Decimal::Fanuc, compensation: Some(false), rotary: RotaryMode::Auto });
        assert!(parse_control("formato = \"toolmotion-controllo\"\nversione = 1\nlinguaggio = \"haas\"\nrefuso = 1").is_err());
    }

    /// Quote senza punto in unità minime: un avviso, con il primo esempio non nullo; con i punti nessun avviso.
    #[test]
    fn min_units_warning() {
        let parse = |text: &str| crate::gcode::parse_program(text, "p.nc", crate::gcode::ParseOptions { decimal: Decimal::Fanuc, ..Default::default() }).warnings;
        let w = parse("G21 G90\nG0 X0 Y0 Z50\nG1 X-76 Y40 F500\nG1 X76\n");
        assert_eq!(w.len(), 1, "{w:?}");
        assert!(w[0].message.contains("Z50 = 0,05 mm") && w[0].line == 1 && w[0].count == 4, "{w:?}");
        assert!(parse("G21 G90\nG0 X0 Y0 Z50.\nG1 X-76. Y40. F500\n").is_empty());
    }
}

#[cfg(test)]
mod real {
    /// Cartelle vere, fuori dal repository: `TM_PACKAGES=dir1:dir2 cargo test -p tm-nc real_packages -- --nocapture`.
    #[test]
    fn real_packages() {
        let Some(dirs) = std::env::var_os("TM_PACKAGES") else { return };
        for dir in std::env::split_paths(&dirs) {
            let p = super::read_package(&dir, "prova").unwrap_or_else(|e| panic!("{}: {e}", dir.display()));
            let m = &p.machine;
            println!("{}: {} {} g54 {:?} rules {:?}", m.name, m.kinematics, crate::machines::machine_summary(m), m.g54, p.rules);
            for a in &m.axes { println!("  {} {:?} {}..{} rapido {}", a.name, a.kind, a.min, a.max, a.rapid); }
            let t = std::time::Instant::now();
            let meshes = super::load_meshes(&dir, &p.urdf).unwrap();
            let t1 = t.elapsed();
            for cell in [1.0, 2.0, 4.0] {
                let t = std::time::Instant::now();
                let n: usize = meshes.iter().map(|(_, m)| super::simplify(m, cell).indices.unwrap().len() / 3).sum();
                println!("  celle {cell} mm: {n} triangoli in {:?}", t.elapsed());
            }
            println!("  lettura {:?}, piene {} triangoli: {}", t1, meshes.iter().map(|(_, m)| m.indices.as_ref().unwrap().len() / 3).sum::<usize>(),
                meshes.iter().map(|(n, m)| format!("{n} {}", m.indices.as_ref().unwrap().len() / 3)).collect::<Vec<_>>().join(", "));
        }
    }
}
