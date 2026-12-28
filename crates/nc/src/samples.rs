//! Programmi di esempio per provare l'interfaccia. La piastra e i due
//! pezzi sono generati qui in forma compatta; gli altri sono testi fissi.

use crate::i18n::Lang;
use crate::js;
use crate::models::{Bounds, Mesh, ModelRole, ViseAxis};
use crate::{Vec3, tk};
use serde::Serialize;
use std::collections::BTreeMap;
use std::sync::LazyLock;

type BoxDef = (Vec3, Vec3);

fn f(v: f64) -> String {
    let s = re!(r"\.?0+$").replace(&js::fixed(if v.abs() < 5e-4 { 0.0 } else { v }, 3), "").into_owned();
    if s.is_empty() { "0".into() } else { s }
}
fn n(v: f64) -> String { js::fmt(v) }

/// Profilo rettangolare con raccordi, antiorario, partenza al centro del lato inferiore.
#[allow(clippy::too_many_arguments)]
fn rounded_rect(out: &mut Vec<String>, cx: f64, cy: f64, w: f64, h: f64, r: f64, z: f64, feed: f64) {
    let (x0, x1, y0, y1) = (cx - w / 2.0, cx + w / 2.0, cy - h / 2.0, cy + h / 2.0);
    let r = js::max(&[0.0, js::min(&[r, w / 2.0, h / 2.0])]);
    let on = r > 0.0;
    out.push(format!("G1 X{} Y{} Z{} F{}", f(cx), f(y0), f(z), n(feed)));
    out.push(format!("G1 X{}", f(x1 - r)));
    if on { out.push(format!("G3 X{} Y{} I0 J{}", f(x1), f(y0 + r), f(r))); }
    out.push(format!("G1 Y{}", f(y1 - r)));
    if on { out.push(format!("G3 X{} Y{} I{} J0", f(x1 - r), f(y1), f(-r))); }
    out.push(format!("G1 X{}", f(x0 + r)));
    if on { out.push(format!("G3 X{} Y{} I0 J{}", f(x0), f(y1 - r), f(-r))); }
    out.push(format!("G1 Y{}", f(y0 + r)));
    if on { out.push(format!("G3 X{} Y{} I{} J0", f(x0 + r), f(y0), f(r))); }
    out.push(format!("G1 X{}", f(cx)));
}
fn push(o: &mut Vec<String>, lines: &[&str]) { o.extend(lines.iter().map(|l| l.to_string())); }

fn plate_demo() -> String {
    let mut o: Vec<String> = Vec::new();
    push(&mut o, &["%", "O1001 (PIASTRA DEMO)", "(STOCK MIN X-65 Y-45 Z-20 MAX X65 Y45 Z0)",
        "(T1 D=20 CR=0 - FRESA A SPIANARE)", "(T2 D=10 CR=0 - FRESA PIANA)", "(T3 D=6 CR=3 - FRESA SFERICA)",
        "(T4 D=6 - PUNTA 118DEG)", "(T5 D=8 - SMUSSATORE 90DEG)", "", "G21 G90 G17 G40 G49 G80", "G54", ""]);

    // 1. Spianatura
    push(&mut o, &["(SPIANATURA)", "T1 M6", "S6000 M3", "G43 H1 M8", "G0 X-80 Y-40 Z15", "G0 Z2"]);
    let mut dir = 1;
    let mut y = -40;
    while y <= 44 {
        if y == -40 { o.push("G1 Z-0.5 F600".into()); }
        o.push(format!("G1 X{} Y{y} F1500", if dir > 0 { -76 } else { 76 }));
        o.push(format!("G1 X{}", if dir > 0 { 76 } else { -76 }));
        dir = -dir;
        y += 14;
    }
    push(&mut o, &["G0 Z15", "M9", ""]);

    // 2. Tasca rettangolare con entrata elicoidale
    push(&mut o, &["(TASCA RETTANGOLARE)", "T2 M6", "S9000 M3", "G43 H2 M8"]);
    let (pcx, pcy, pw, ph, pr, tr, step) = (-20.0, 0.0, 50.0, 36.0, 6.0, 5.0, 4.0);
    for z in [-3.0, -6.0] {
        o.push(format!("G0 X{} Y{} Z15", n(pcx + 3.0), n(pcy)));
        o.push("G0 Z1".into());
        // elica Ø6 fino alla quota
        let turns = 3.0;
        for k in 1..=3 { o.push(format!("G3 X{} Y{} I-3 J0 Z{} F400", n(pcx + 3.0), n(pcy), f(1.0 + (z - 1.0) * k as f64 / turns))); }
        o.push(format!("G1 X{} Y{} F900", n(pcx), n(pcy)));
        let mut passes: Vec<(f64, f64, f64)> = Vec::new();
        let mut off = tr;
        loop {
            let (w, h) = (pw - 2.0 * off, ph - 2.0 * off);
            if h < 0.0 { break; }
            passes.insert(0, (w, h, js::max(&[0.0, pr - off])));
            off += step;
        }
        passes.push((pw - 2.0 * tr, ph - 2.0 * tr, js::max(&[0.0, pr - tr])));
        for (w, h, r) in passes { rounded_rect(&mut o, pcx, pcy, js::max(&[w, 0.01]), js::max(&[h, 0.01]), r, z, 900.0); }
        o.push("G0 Z15".into());
    }

    // 3. Contorno esterno in tre passate
    push(&mut o, &["", "(CONTORNO ESTERNO)"]);
    for z in [-4.0, -8.0, -12.0] {
        push(&mut o, &["G0 X0 Y-60 Z15", "G0 Z1"]);
        o.push(format!("G1 Z{} F300", n(z)));
        o.push("G1 Y-50 F900".into());
        rounded_rect(&mut o, 0.0, 0.0, 130.0, 90.0, 13.0, z, 900.0);
        push(&mut o, &["G1 Y-60", "G0 Z15"]);
    }
    push(&mut o, &["M9", ""]);

    // 4. Conca sferica con fresa a sfera
    push(&mut o, &["(CONCA SFERICA)", "T3 M6", "S12000 M3", "G43 H3 M8"]);
    let (cx, cy, rim, big_r, br): (f64, f64, f64, f64, f64) = (32.0, 0.0, 16.0, 30.0, 3.0);
    let zc = (big_r * big_r - rim * rim).sqrt();
    let mut first = true;
    let mut dir = 1;
    let mut y = -rim + 0.4;
    while y <= rim - 0.4 {
        let half = (rim * rim - y * y).sqrt();
        let mut xs = Vec::new();
        let mut x = -half;
        while x <= half + 1e-6 { xs.push(x); x += js::max(&[0.5, half / 14.0]); }
        if *xs.last().unwrap() < half { xs.push(half); }
        if dir < 0 { xs.reverse(); }
        let tip_z = |x: f64| {
            let (d2, rr) = (x * x + y * y, (big_r - br) * (big_r - br));
            if d2 >= rr { 0.0 } else { js::min(&[0.0, zc - (rr - d2).sqrt() - br]) }
        };
        if first {
            o.push(format!("G0 X{} Y{} Z15", f(cx + xs[0]), f(cy + y)));
            o.push("G0 Z2".into());
            o.push(format!("G1 Z{} F600", f(tip_z(xs[0]))));
            first = false;
        } else { o.push(format!("G1 X{} Y{} Z{} F1800", f(cx + xs[0]), f(cy + y), f(tip_z(xs[0])))); }
        for &x in &xs[1..] { o.push(format!("G1 X{} Z{} F1800", f(cx + x), f(tip_z(x)))); }
        dir = -dir;
        y += 0.8;
    }
    push(&mut o, &["G0 Z15", "M9", ""]);

    // 5. Fori passanti
    push(&mut o, &["(FORATURA)", "T4 M6", "S2500 M3", "G43 H4 M8", "G0 X-50 Y-30 Z15", "G0 Z5"]);
    push(&mut o, &["G98 G83 X-50 Y-30 Z-24 R2 Q5 F150", "X50 Y-30", "X50 Y30", "X-50 Y30", "G80", "G0 Z15", "M9", ""]);

    // 6. Smusso del bordo tasca
    push(&mut o, &["(SMUSSO TASCA)", "T5 M6", "S8000 M3", "G43 H5"]);
    o.push(format!("G0 X{} Y{} Z15", n(pcx), n(pcy - ph / 2.0 + 6.0)));
    push(&mut o, &["G0 Z2", "G1 Z-1.5 F300"]);
    rounded_rect(&mut o, pcx, pcy, pw, ph, pr, -1.5, 600.0);
    push(&mut o, &["G0 Z15", "", "M5", "G0 Z50", "M30", "%"]);
    o.join("\n")
}

/// Due pezzi uguali su origini diverse: stessi percorsi, G54 e G55.
fn two_parts() -> String {
    let mut o: Vec<String> = Vec::new();
    push(&mut o, &["%", "O2002 (DUE PEZZI G54 G55)", "(T1 D=12 CR=0 - FRESA PIANA)", "(T2 D=6.8 - PUNTA 118DEG)", "(T3 D=10 - SMUSSATORE 90DEG)", "",
        "G21 G90 G17 G40 G49 G80", ""]);
    let part = |o: &mut Vec<String>, wcs: &str| {
        push(o, &[wcs, "G0 X-62 Y-45 Z20", "G0 Z2"]);
        for z in [-3.0, -6.0, -9.0] {
            o.push(format!("G1 Z{} F400", n(z)));
            rounded_rect(o, 0.0, 0.0, 100.0 + 12.0, 60.0 + 12.0, 10.0, z, 1200.0);
            o.push("G0 Z2".into());
        }
        push(o, &["G0 X-20 Y0 Z2", "G1 Z-4 F300"]);
        rounded_rect(o, 0.0, 0.0, 52.0, 26.0, 6.0, -4.0, 1000.0);
        rounded_rect(o, 0.0, 0.0, 40.0, 14.0, 1.0, -4.0, 1000.0);
        push(o, &["G0 Z20", ""]);
    };
    push(&mut o, &["(CONTORNO E TASCA)", "T1 M6", "S7500 M3", "G43 H1 M8"]);
    part(&mut o, "G54");
    part(&mut o, "G55");
    push(&mut o, &["M9", "", "(FORATURA)", "T2 M6", "S3200 M3", "G43 H2 M8"]);
    for wcs in ["G54", "G55"] { push(&mut o, &[wcs, "G0 X-38 Y-20 Z20", "G98 G81 X-38 Y-20 Z-23 R2 F220", "X38 Y-20", "X38 Y20", "X-38 Y20", "G80", "G0 Z20"]); }
    push(&mut o, &["M9", "", "(SMUSSO TASCA)", "T3 M6", "S9000 M3", "G43 H3"]);
    for wcs in ["G54", "G55"] {
        push(&mut o, &[wcs, "G0 X0 Y-13 Z20", "G0 Z2", "G1 Z-1.2 F300"]);
        rounded_rect(&mut o, 0.0, 0.0, 52.0, 26.0, 6.0, -1.2, 700.0);
        o.push("G0 Z20".into());
    }
    push(&mut o, &["M5", "G0 Z80", "M30", "%"]);
    o.join("\n")
}

// Staffaggi dimostrativi: parallelepipedi [min, max] in coordinate G54 (mm), quelli dei casi dorati.
fn vise(cx: f64, cy: f64, jaw_x: f64, grip_y: f64, jaw_top: f64, floor: f64) -> Vec<BoxDef> {
    vec![
        ([cx - jaw_x - 5.0, cy - grip_y - 75.0, floor - 30.0], [cx + jaw_x + 5.0, cy + grip_y + 75.0, floor]),
        ([cx - jaw_x, cy + grip_y, floor], [cx + jaw_x, cy + grip_y + 25.0, jaw_top]),
        ([cx - jaw_x, cy - grip_y - 25.0, floor], [cx + jaw_x, cy - grip_y, jaw_top]),
    ]
}
fn parallels(cx: f64, cy: f64, x: f64, y0: f64, y1: f64, top: f64, floor: f64) -> Vec<BoxDef> {
    vec![([cx - x, cy + y0, floor], [cx + x, cy + y1, top]), ([cx - x, cy - y1, floor], [cx + x, cy - y0, top])]
}

#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SampleModelDef {
    pub name: String,
    pub boxes: Vec<BoxDef>,
    /// La forma vera al posto dei parallelepipedi: stesse facce di presa, stesso piano.
    #[serde(skip)]
    pub mesh: Option<Mesh>,
}
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct SampleStock {
    /// "box" o "model".
    pub mode: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub models: Option<Vec<SampleModelDef>>,
}
#[derive(Clone, Debug, PartialEq, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct SampleSetup {
    pub machine_id: String,
    /// Origine G54 in coordinate macchina (se diversa da quella della macchina).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub g54: Option<Vec3>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub wcs: Option<BTreeMap<String, Vec3>>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stock: Option<SampleStock>,
    pub fixtures: Vec<SampleModelDef>,
    /// Tornio: contropunta in presa.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub tailstock: bool,
    /// Modelli letti da uno STEP: nome, ruolo e byte per `Mesh::from_bytes`.
    #[serde(skip)]
    pub models: &'static [(&'static str, ModelRole, &'static [u8])],
    /// Numero T e utensile della libreria di base che lo sostituisce, dove quello dedotto dal commento non basta.
    #[serde(skip)]
    pub tools: &'static [(&'static str, &'static str)],
    /// Un esempio pesante non si calcola più fine di così, mm.
    #[serde(skip)]
    pub precision: f64,
}
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Sample {
    pub id: &'static str,
    pub name: &'static str,
    pub file: &'static str,
    pub detail: &'static str,
    pub text: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub setup: Option<SampleSetup>,
    /// Usa assi rotativi: fuori dai test di parità con la prima versione.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub rotary: Option<bool>,
}

fn model(name: &str, boxes: Vec<BoxDef>) -> SampleModelDef { SampleModelDef { name: name.into(), boxes, mesh: None } }
fn vise_model(name: &str, cx: f64, jaw_x: f64, grip_y: f64, jaw_top: f64, floor: f64) -> SampleModelDef {
    let space = Bounds { min: [cx - jaw_x, -grip_y, floor], max: [cx + jaw_x, grip_y, jaw_top] };
    SampleModelDef { mesh: Some(crate::vise::vise(ViseAxis::Y, &space, floor)), ..model(name, vise(cx, 0.0, jaw_x, grip_y, jaw_top, floor)) }
}
fn setup(machine_id: &str, g54: Option<Vec3>, stock: SampleStock, fixtures: Vec<SampleModelDef>) -> Option<SampleSetup> {
    Some(SampleSetup { machine_id: machine_id.into(), g54, wcs: None, stock: Some(stock), fixtures, tailstock: false, models: &[], tools: &[], precision: 0.0 })
}
fn boxed() -> SampleStock { SampleStock { mode: "box".into(), models: None } }

/// I commenti dei programmi in inglese, per ogni lingua che non sia l'italiano: nel codice NC si scrivono così ovunque. I più
/// lunghi prima di quelli che contengono.
const COMMENTS: [(&str, &str); 66] = [
    ("PIASTRA DEMO", "DEMO PLATE"),
    ("FRESA A SPIANARE", "FACE MILL"),
    ("FRESA PIANA LUNGA", "LONG FLAT END MILL"),
    ("FRESA PIANA", "FLAT END MILL"),
    ("FRESA SFERICA LUNGA", "LONG BALL END MILL"),
    ("FRESA SFERICA", "BALL END MILL"),
    ("SMUSSATORE", "CHAMFER MILL"),
    ("PUNTA 118DEG", "DRILL 118DEG"),
    ("SPIANATURA", "FACING"),
    ("CONTORNO ESTERNO", "OUTER CONTOUR"),
    ("CONCA SFERICA", "SPHERICAL POCKET"),
    ("TASCA RETTANGOLARE", "RECTANGULAR POCKET"),
    ("FORATURA", "DRILLING"),
    ("SMUSSO TASCA", "POCKET CHAMFER"),
    ("DUE PEZZI", "TWO PARTS"),
    ("CONTORNO E TASCA", "CONTOUR AND POCKET"),
    ("Dimostrazione cicli di foratura fissi G81-G83", "Drilling with the canned cycles G81-G83"),
    ("ARCHI E GEOMETRIE", "ARCS AND SHAPES"),
    ("CERCHI E ARCHI", "CIRCLES AND ARCS"),
    ("Fresa 4mm", "4mm end mill"),
    ("ELICA", "HELIX"),
    ("4 ASSI - BARRA QUADRA 54", "4 AXES - SQUARE BAR 54"),
    ("Asse A attorno a X, origine pezzo sull'asse della barra.", "A axis around X, part zero on the bar axis."),
    ("Il pezzo gira sotto l'utensile verticale (interpretazione a giunti).", "The part turns under the vertical tool (joint interpretation)."),
    ("SCANALATURE ASSIALI A 0/90/180/270", "AXIAL SLOTS AT 0/90/180/270"),
    ("SCANALATURA ELICOIDALE: X E A INSIEME", "HELICAL SLOT: X AND A TOGETHER"),
    ("SMUSSI INDICIZZATI SUGLI SPIGOLI", "INDEXED CHAMFERS ON THE EDGES"),
    ("5 ASSI - TCP", "5 AXES - TCP"),
    ("Interpretazione TCP (G43.4): XYZ sono la punta dell'utensile,", "TCP interpretation (G43.4): XYZ are the tool tip,"),
    ("A e C inclinano l'asse; il controllo compensa il centro di rotazione.", "A and C tilt the axis; the control compensates the center of rotation."),
    ("CONTORNO CON ASSE CHE SI INCLINA", "CONTOUR WITH TILTING AXIS"),
    ("3+2: ASSE INCLINATO FISSO", "3+2: FIXED TILTED AXIS"),
    ("PASSATE PARALLELE CON INCLINAZIONE VARIABILE", "PARALLEL PASSES WITH VARIABLE TILT"),
    ("ROTAZIONE C A PUNTA FERMA", "C ROTATION WITH THE TIP STILL"),
    ("ALBERINO PROVA", "TEST SPINDLE SHAFT"),
    ("ALBERO TRA LE PUNTE", "SHAFT BETWEEN CENTERS"),
    ("FLANGIA CON ASSE C", "FLANGE WITH C AXIS"),
    ("FLANGIA TORNIO VERTICALE", "VERTICAL LATHE FLANGE"),
    ("ESAGONO FRESATO IN G112", "HEXAGON MILLED IN G112"),
    ("FILETTATORE 60 GRADI", "THREADING TOOL 60 DEG"),
    ("FINITORE DNMG", "FINISHING TOOL DNMG"),
    ("SGROSSATORE CNMG", "ROUGHING TOOL CNMG"),
    ("SFACCIATURA E SGROSSATURA", "FACING AND ROUGHING"),
    ("TRONCATORE GOLA 3MM", "GROOVE PARTING TOOL 3MM"),
    ("FORI FRONTALI A 90 GRADI", "FACE HOLES EVERY 90 DEGREES"),
    ("FORI RADIALI A 45 GRADI", "RADIAL HOLES EVERY 45 DEGREES"),
    ("FRESA MOTORIZZATA", "LIVE END MILL"),
    ("PUNTA MOTORIZZATA", "LIVE DRILL"),
    ("PUNTA RADIALE", "RADIAL DRILL"),
    ("GREZZO TORNITO SUL PROFILO DELLE PUNTE, CON BASE DI PRESA", "BLANK TURNED TO THE TIP PROFILE, WITH CLAMPING BASE"),
    ("GREZZO D", "STOCK D"),
    ("SGROSSATURA DEI VANI A STRATI - 5 ASSI CONTINUI", "CHANNEL ROUGHING IN LAYERS - 5 CONTINUOUS AXES"),
    ("FINITURA PALE E MOZZO - 5 ASSI CONTINUI", "BLADE AND HUB FINISHING - 5 CONTINUOUS AXES"),
    ("SGROSSATURA", "ROUGHING"),
    ("FINITURA", "FINISHING"),
    ("FILETTATURA", "THREADING"),
    ("TRONCATURA", "PARTING"),
    ("GOLA", "GROOVE"),
    ("TORNITURA", "TURNING"),
    ("GIRANTE TURBO - 6 PALE INTERE E 6 CORTE", "TURBO IMPELLER - 6 FULL AND 6 SPLITTER BLADES"),
    ("ZERO PEZZO: X0 Y0 ASSE, Z0 PIANO DEL DISCO AL BORDO", "PART ZERO: X0 Y0 AXIS, Z0 DISC FACE AT THE RIM"),
    ("MACCHINA: CENTRO 5 ASSI TAVOLA A/C - TCP G43.4", "MACHINE: 5-AXIS CENTER, A/C TABLE - TCP G43.4"),
    ("ATTREZZATURA: 3 STAFFE SULLA BASE A 30, 150 E 270 GRADI", "FIXTURE: 3 CLAMPS ON THE BASE AT 30, 150 AND 270 DEGREES"),
    ("VANO", "CHANNEL"),
    ("MOZZO", "HUB"),
    ("FIANCHI", "WALLS"),
];

/// Il programma con i commenti nella lingua dell'interfaccia; il resto non cambia.
fn text_in(text: &str, lang: Lang) -> String {
    if lang == Lang::It { return text.into(); }
    text.split('\n').map(|l| {
        let Some(at) = l.find(['(', ';']) else { return l.to_string() };
        l[..at].to_string() + &COMMENTS.iter().fold(l[at..].to_string(), |c, (it, en)| c.replace(it, en))
    }).collect::<Vec<_>>().join("\n")
}
impl Sample { pub fn program(&self) -> String { text_in(&self.text, crate::i18n::lang()) } }

/// Le quote intere con il punto: senza, molti controlli le leggono in millesimi (`X-50` sarebbe 0,05 mm).
fn pointed(text: &str) -> String {
    text.split('\n').map(|l| {
        let code = l.find(['(', ';']).unwrap_or(l.len());
        re!(r"([XYZIJKRQABC]-?\d+)([^\d.]|$)").replace_all(&l[..code], "$1.$2").into_owned() + &l[code..]
    }).collect::<Vec<_>>().join("\n")
}

pub static SAMPLES: LazyLock<Vec<Sample>> = LazyLock::new(|| {
    let mut two = setup("base-3d-vmc-3x", None, SampleStock { mode: "model".into(), models: Some(vec![
        model(tk!("Grezzo pezzo 1"), vec![([-56.0, -36.0, -20.0], [56.0, 36.0, 0.0])]), model(tk!("Grezzo pezzo 2"), vec![([94.0, -36.0, -20.0], [206.0, 36.0, 0.0])])]) },
        vec![vise_model(tk!("Morsa 1"), 0.0, 60.0, 36.0, -12.0, -40.0), vise_model(tk!("Morsa 2"), 150.0, 60.0, 36.0, -12.0, -40.0),
            model(tk!("Paralleli"), [parallels(0.0, 0.0, 60.0, 26.0, 34.0, -20.0, -40.0), parallels(150.0, 0.0, 60.0, 26.0, 34.0, -20.0, -40.0)].concat())]);
    two.as_mut().unwrap().wcs = Some(BTreeMap::from([("G55".to_string(), [150.0, 0.0, 0.0])]));
    vec![
        Sample { id: "plate", name: tk!("Piastra dimostrativa"), file: "piastra_demo.nc", detail: tk!("5 utensili · morsa e paralleli · fori sui paralleli"), text: pointed(&plate_demo()),
            setup: setup("base-3d-vmc-3x", None, boxed(), vec![vise_model(tk!("Morsa"), 0.0, 75.0, 45.0, -13.0, -45.0), model(tk!("Paralleli"), parallels(0.0, 0.0, 75.0, 28.0, 38.0, -20.0, -45.0))]), rotary: None },
        Sample { id: "two", name: tk!("Due pezzi G54 / G55"), file: "due_pezzi_g54_g55.nc", detail: tk!("Grezzi da modello · origini multiple · due morse"), text: pointed(&two_parts()), setup: two, rotary: None },
        Sample { id: "drilling", name: tk!("Cicli di foratura"), file: "drilling_cycles_demo.gcode", detail: "G81 · G82 · G83 · G73", text: pointed(DRILLING), setup: None, rotary: None },
        Sample { id: "arcs", name: tk!("Archi e geometrie"), file: "arcs_geometry_demo.gcode", detail: tk!("G2/G3 · R · IJK · elica"), text: pointed(ARCS), setup: None, rotary: None },
        Sample { id: "four", name: tk!("4 assi · barra con asse A"), file: "4assi_barra.nc", detail: tk!("Asse A a giunti · scanalature, elica, smussi indicizzati"), text: pointed(FOUR_AXIS),
            setup: setup("base-3d-vmc-4x-a", None, boxed(), vec![]), rotary: Some(true) },
        Sample { id: "five", name: tk!("5 assi · TCP con tavola A/C"), file: "5assi_tcp.nc", detail: tk!("G43.4 · contorno inclinato · 3+2 · rotazione C a punta ferma"), text: pointed(FIVE_AXIS),
            setup: setup("base-3d-5x-ac", None, boxed(), vec![]), rotary: Some(true) },
        Sample { id: "impeller", name: tk!("5 assi · girante di turbocompressore"), file: "girante_turbo.nc", detail: tk!("Pale e mozzo a 5 assi continui · staffe · confronto col pezzo finito · il primo calcolo dura qualche minuto"),
            text: include_str!("../esempi/girante_turbo/girante_turbo.nc").into(),
            setup: setup("base-3d-5x-ac", None, SampleStock { mode: "model".into(), models: None }, vec![])
                .map(|s| SampleSetup { models: IMPELLER, tools: &[("1", "base-end-mill-8-0-long-4z"), ("2", "base-ball-mill-8-4-long-2z")], precision: 0.05, ..s }), rotary: Some(true) },
        Sample { id: "lathe", name: tk!("Tornio · alberino"), file: "alberino_tornio.nc", detail: tk!("Tornio piano · sfacciatura, sgrossatura e finitura del profilo, gola, filetto"), text: SHAFT.into(),
            setup: setup("base-3d-lathe-flat", None, boxed(), vec![]), rotary: None },
        Sample { id: "between", name: tk!("Tornio · albero tra le punte"), file: "albero_tra_le_punte.nc", detail: tk!("Tornio piano · Ø40 × 420 con la contropunta in presa"), text: BETWEEN.into(),
            setup: setup("base-3d-lathe-flat", None, boxed(), vec![]).map(|s| SampleSetup { tailstock: true, ..s }), rotary: None },
        Sample { id: "cflange", name: tk!("Tornio · asse C e utensili motorizzati"), file: "flangia_asse_c.nc", detail: tk!("Tornio inclinato con asse C · esagono in G112, fori frontali e radiali"), text: C_FLANGE.into(),
            setup: setup("base-3d-lathe-slant-c", None, boxed(), vec![]), rotary: None },
        Sample { id: "vtl", name: tk!("Tornio verticale · flangia"), file: "flangia_tornio_verticale.nc", detail: tk!("Tornio verticale · Ø500, sfacciatura, sgrossatura e finitura"), text: FLANGE.into(),
            setup: setup("base-3d-lathe-vertical", None, boxed(), vec![]), rotary: None },
    ]
});

const IMPELLER: &[(&str, ModelRole, &[u8])] = &[
    (tk!("Grezzo tornito"), ModelRole::Stock, include_bytes!("../esempi/girante_turbo/grezzo.mesh")),
    (tk!("Attrezzatura con staffe"), ModelRole::Fixture, include_bytes!("../esempi/girante_turbo/attrezzatura_staffe.mesh")),
    (tk!("Pezzo finito"), ModelRole::Part, include_bytes!("../esempi/girante_turbo/pezzo_finito.mesh")),
];

/// Esempi della prima versione, quelli dei casi dorati; dopo vengono quelli solo di quest'app.
pub const PROTOTYPE_SAMPLES: usize = 6;

const BETWEEN: &str = r#"%
O2002 (ALBERO TRA LE PUNTE)
(GREZZO D40 L420)
G21 G40 G99
G28 U0 W0
(SGROSSATURA)
T0101 (SGROSSATORE CNMG 120408)
G50 S2500
G96 S180 M3
G0 Z2. M8
X42.
G71 U2. R0.5
G71 P100 Q200 U0.4 W0.1 F0.3
N100 G0 X26.
G1 Z0. F0.15
X30. Z-2.
Z-120.
X34.
X36. Z-121.
Z-300.
X38.
N200 X42.
G28 U0
(FINITURA)
T0303 (FINITORE DNMG 150404)
G96 S220 M3
G0 X42. Z2.
G70 P100 Q200
G28 U0
G28 W0
M9
M5
M30
%
"#;

const C_FLANGE: &str = r#"%
O2003 (FLANGIA CON ASSE C)
(GREZZO D60 L80)
G21 G40 G99
G28 U0 W0
(TORNITURA)
T0101 (SGROSSATORE CNMG 120408)
G50 S3000
G96 S200 M3
G0 Z2. M8
X64.
G94 X-1.6 Z0. F0.2
G0 X62. Z2.
G71 U2. R0.5
G71 P100 Q200 U0.4 W0.1 F0.3
N100 G0 X50.
G1 Z0. F0.15
X56. Z-3.
Z-40.
N200 X62.
G70 P100 Q200
G28 U0
M5
(ESAGONO FRESATO IN G112)
T0505 (FRESA MOTORIZZATA D10)
G98
M154
M133 P2500
G0 C0.
G0 X80. Z2.
G112
G17
G1 Z-5. F300.
X57.735 Y0. F400.
X28.868 Y25.
X-28.868 Y25.
X-57.735 Y0.
X-28.868 Y-25.
X28.868 Y-25.
X57.735 Y0.
X80.
G0 Z2.
G113
G28 U0
(FORI FRONTALI A 90 GRADI)
T0606 (PUNTA MOTORIZZATA D6)
M133 P3000
G0 X30. C0. Z5.
G83 Z-12. R2. Q3. F150.
C90.
C180.
C270.
G80
G28 U0
(FORI RADIALI A 45 GRADI)
T0707 (PUNTA RADIALE D5)
M133 P3000
G0 X66. Z-20. C45.
G241 X40. R62. F120.
C135.
C225.
C315.
G80
M135
M155
G28 U0
G28 W0
M9
M30
%
"#;

const FLANGE: &str = r#"%
O3001 (FLANGIA TORNIO VERTICALE)
(GREZZO D500 L100)
G21 G40 G99
G28 U0 W0
(SFACCIATURA E SGROSSATURA)
T0101 (SGROSSATORE CNMG 190616)
G50 S400
G96 S200 M3
G0 X510. Z5. M8
G94 X-2. Z0. F0.35
G0 X510. Z2.
G71 U3. R1.
G71 P100 Q200 U0.6 W0.2 F0.4
N100 G0 X300.
G1 Z0. F0.2
X320. Z-10.
Z-30.
G3 X360. Z-50. R20.
G1 X440.
X480. Z-55.
Z-60.
N200 X510.
G28 U0 W0
(FINITURA)
T0303 (FINITORE DNMG 150608)
G96 S250 M3
G0 X510. Z2.
G70 P100 Q200
G28 U0 W0
M9
M5
M30
%
"#;

const SHAFT: &str = r#"%
O2001 (ALBERINO PROVA)
(GREZZO D50 L100)
G21 G40 G99
G28 U0 W0
(SFACCIATURA E SGROSSATURA)
T0101 (SGROSSATORE CNMG 120408)
G50 S3000
G96 S180 M3
G0 X54. Z2. M8
G94 X-1.6 Z0. F0.2
G0 X52. Z2.
G71 U2. R0.5
G71 P100 Q200 U0.4 W0.1 F0.3
N100 G0 X16.
G1 Z0. F0.12
X20. Z-2.
Z-20.
X28.
G3 X36. Z-24. R4.
G1 Z-40.
X44. Z-48.
Z-60.
N200 X52.
G28 U0 W0
T0202 (FINITORE DNMG 150404)
G96 S220 M3
G0 X52. Z2.
G70 P100 Q200
G28 U0 W0
T0303 (TRONCATORE GOLA 3MM)
G97 S800 M3
G0 X38. Z-34.
G75 R0.5
G75 X30. Z-32. P2000 Q2000 F0.06
G28 U0 W0
T0404 (FILETTATORE 60 GRADI)
G97 S1000 M3
G0 X24. Z4.
G76 P020060 Q100 R0.05
G76 X17.546 Z-17. P1227 Q400 F2.
G28 U0 W0
M9
M5
M30
%
"#;

const DRILLING: &str = r#"; Canned Drilling Cycles Demo
; Dimostrazione cicli di foratura fissi G81-G83
; Tool: 5mm drill
; Stock: 100x100x20mm plate

; === Setup ===
G21                 ; Millimeters
G90                 ; Absolute mode
G17                 ; XY plane
G54                 ; Work offset

; === Tool Selection ===
T10 M6              ; 5mm drill
S3000 M3            ; Spindle on CW
G43 H10             ; Tool length compensation

; === Simple Drilling G81 ===
G0 X10 Y10 Z5       ; Position above first hole

G98                 ; Retract to initial Z (Z5)
G81 X10 Y10 Z-15 R2 F200  ; Drill first hole, 15mm deep

X30 Y10             ; Hole 2
X50 Y10             ; Hole 3
X70 Y10             ; Hole 4
X90 Y10             ; Hole 5

G80                 ; Cancel canned cycle

; === Dwell Drilling G82 ===
G0 X10 Y30 Z5

G82 X10 Y30 Z-15 R2 P0.5 F200  ; Drill with 0.5s dwell

X30 Y30
X50 Y30
X70 Y30
X90 Y30

G80

; === Peck Drilling G83 ===
G0 X10 Y50 Z5

G99                 ; Retract to R plane between holes
G83 X10 Y50 Z-25 R2 Q3 F150  ; Deep hole, 3mm peck

X30 Y50
X50 Y50
X70 Y50
X90 Y50

G80

; === Chip Break Drilling G73 ===
G0 X10 Y70 Z5

G98                 ; Back to initial Z retract
G73 X10 Y70 Z-20 R2 Q5 F300  ; Faster peck, 5mm increments

X30 Y70
X50 Y70
X70 Y70
X90 Y70

G80

; === End ===
G0 Z50              ; Retract
M5                  ; Spindle off
M30                 ; Program end
"#;

const ARCS: &str = r#"%
O3001 (ARCHI E GEOMETRIE)
(STOCK MIN X0 Y0 Z-10 MAX X100 Y100 Z0)
G21 G90 G17 G54

(CERCHI E ARCHI)
T2 M6 ; Fresa 4mm
S10000 M3
G43 H2
G0 X0 Y0 Z10

G0 X70 Y50 Z5
G1 Z-2 F500
G2 X70 Y50 I-20 J0 F600
G0 Z5

G0 X25 Y50
G1 Z-2 F500
G3 X25 Y50 I15 J0 F600
G0 Z5

G0 X10 Y80
G1 Z-2 F500
G2 X30 Y80 R10 F500
G3 X50 Y80 R10 F500
G2 X70 Y80 R10 F500
G0 Z5

G0 X50 Y20
G1 Z-1 F400
G2 X55 Y20 I2.5 J0 F400
G2 X60 Y20 I2.5 J0 F400
G2 X67 Y20 I3.5 J0 F400
G2 X76 Y20 I4.5 J0 F400
G0 Z5

G0 X10 Y10
G1 Z-3 F400
G1 X35 F600
G2 X40 Y15 R5
G1 Y35
G2 X35 Y40 R5
G1 X15
G2 X10 Y35 R5
G1 Y15
G2 X15 Y10 R5
G1 X10
G0 Z5

(ELICA)
G0 X85 Y85 Z5
G1 Z0 F300
G3 X85 Y85 I-6 J0 Z-2 F500
G3 X85 Y85 I-6 J0 Z-4
G3 X85 Y85 I-6 J0 Z-6
G3 X85 Y85 I-6 J0
G0 Z20
G0 X0 Y0
M5
M30
%
"#;

const FOUR_AXIS: &str = r#"%
O4001 (4 ASSI - BARRA QUADRA 54)
(STOCK MIN X-50 Y-27 Z-27 MAX X92 Y27 Z27)
(T1 D=6 CR=0 - FRESA PIANA)
; Asse A attorno a X, origine pezzo sull'asse della barra.
; Il pezzo gira sotto l'utensile verticale (interpretazione a giunti).
G21 G90 G17 G40 G49 G80 G54
T1 M6
S9000 M3
G43 H1 M8
G0 X0 Y0 Z40 A0

(SCANALATURE ASSIALI A 0/90/180/270)
G0 A0
G0 X0 Z28
G1 Z24 F300
G1 X80 F600
G0 Z45
G0 A90
G0 X0
G0 Z28
G1 Z24 F300
G1 X80 F600
G0 Z45
G0 A180
G0 X0
G0 Z28
G1 Z24 F300
G1 X80 F600
G0 Z45
G0 A270
G0 X0
G0 Z28
G1 Z24 F300
G1 X80 F600
G0 Z45

(SCANALATURA ELICOIDALE: X E A INSIEME)
G0 X0 A0
G0 Z28
G1 Z25.5 F300
G1 X20 A90 F700
G1 X40 A180
G1 X60 A270
G1 X80 A360
G0 Z45

(SMUSSI INDICIZZATI SUGLI SPIGOLI)
G0 A45
G0 X35 Z45
G1 Z32 F300
G1 X55 F500
G0 Z45
G0 A135
G0 X35
G1 Z32 F300
G1 X55 F500
G0 Z45
G0 A225
G0 X35
G1 Z32 F300
G1 X55 F500
G0 Z45
G0 A315
G0 X35
G1 Z32 F300
G1 X55 F500

G0 Z50
G0 A0 X0
M5
M9
M30
%
"#;

const FIVE_AXIS: &str = r#"%
O5001 (5 ASSI - TCP G43.4)
(STOCK MIN X-5 Y-5 Z-12 MAX X75 Y55 Z0)
(T1 D=6 CR=3 - FRESA SFERICA)
; Interpretazione TCP (G43.4): XYZ sono la punta dell'utensile,
; A e C inclinano l'asse; il controllo compensa il centro di rotazione.
G21 G90 G17 G40 G49 G80 G54
T1 M6
S12000 M3
G43.4 H1 M8
G0 X0 Y0 Z30 A0 C0
G0 X10 Y10 Z5

(CONTORNO CON ASSE CHE SI INCLINA)
G1 Z-3 F500
G1 X60 Y10 A15 F800
G1 X60 Y40 A30
G1 X10 Y40 A15
G1 X10 Y10 A0
G0 Z5

(3+2: ASSE INCLINATO FISSO A20 C45)
G0 X35 Y25 A20 C45
G1 Z-2.5 F500
G1 X45 Y25 F600
G1 X35 Y25
G1 X25 Y25
G1 X35 Y25

(PASSATE PARALLELE CON INCLINAZIONE VARIABILE)
G0 Z5
G0 X15 Y15 A0 C0
G1 Z-1.5 F500
G1 X65 Y15 A12 F800
G1 X65 Y22 A12
G1 X15 Y22 A-12
G1 X15 Y29 A-12
G1 X65 Y29 A12
G0 Z5
G0 X35 Y25 A20 C45
G1 Z-2.5 F500

(ROTAZIONE C A PUNTA FERMA)
G1 A20 C135 F300
G1 A20 C225
G1 A20 C315
G1 A28 C360
G0 Z30 A0 C0
G49
M5
M9
M30
%
"#;

#[cfg(test)]
mod tests {
    use super::*;

    /// In inglese cambiano solo i commenti: stessi movimenti, utensili, grezzo e avvisi.
    #[test]
    fn english_comments_read_the_same() {
        use crate::gcode::{ParseOptions, describe_tool, parse_program};
        for s in SAMPLES.iter() {
            let en = text_in(&s.text, Lang::En);
            let [a, b] = [&s.text, &en].map(|t| parse_program(t, s.file, ParseOptions::default()));
            assert_eq!((a.moves.len(), a.operations.len(), a.warnings.len(), a.stats.total_time), (b.moves.len(), b.operations.len(), b.warnings.len(), b.stats.total_time), "{}", s.id);
            assert_eq!(format!("{:?}", a.stock_directive), format!("{:?}", b.stock_directive), "{}", s.id);
            for (x, y) in a.tools.iter().zip(&b.tools) {
                let of = |h: &crate::gcode::ToolHint| { let d = describe_tool(h.num, &h.comment); (d.dia, d.kind, d.cr, d.angle) };
                assert_eq!(of(&x.hint), of(&y.hint), "{}: {} / {}", s.id, x.hint.comment, y.hint.comment);
                let lathe = |h: &crate::gcode::ToolHint| crate::lathe_tools::lathe_tool_for(h, std::iter::empty(), &crate::setup::lathe_stock(&a), false);
                if s.id == "lathe" || s.setup.as_ref().is_some_and(|p| p.machine_id.contains("lathe")) {
                    let k = |d: &crate::tools::Tool| (d.kind.clone(), d.diameter, format!("{:?}", d.insert));
                    assert_eq!(k(&lathe(&x.hint)), k(&lathe(&y.hint)), "{}: {}", s.id, y.hint.comment);
                }
            }
            let bar = |p: &crate::gcode::Program| crate::setup::lathe_stock(p);
            assert_eq!(bar(&a), bar(&b), "{}", s.id);
            // Nessuna parola italiana dimenticata.
            for l in en.lines().filter_map(|l| l.find(['(', ';']).map(|i| &l[i..])) {
                assert!(!re!(r"(?i)\b(DI|DEL|CON|FRESA|PUNTA|GREZZO|ASSI|GRADI|FORI|TASCA|FINITURA|SGROSS\w+|SMUSS\w+|GOLA|FILETT\w+|PEZZO|SUL|E)\b").is_match(l), "{}: {l}", s.id);
            }
        }
    }
}
