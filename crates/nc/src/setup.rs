//! Setup di lavorazione: macchina, origini, grezzo, staffaggio.
//! Riferimento comune ("mondo") = origine G54; le altre origini sono spostamenti rispetto a G54; la posizione di G54
//! in coordinate macchina serve per le corse.

use crate::gcode::{Program, ARC, FEED};
use crate::js;
use crate::kinematics::{lerp_rot, rot_sweep, tool_axis};
use crate::machine_kinematics::{is_tcp, kinematic_model, machine_axes, KinematicModel, RotaryMode};
use crate::machines::{axis, Axis, AxisKind, Machine};
use crate::models::{Bounds, Model};
use crate::tools::{gauge_length, Tool};
use crate::{tk, trf, Vec3};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, HashMap};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum StockMode { #[default] Auto, Box, Model }
pub const STOCK_MODES: [(&str, &str); 3] = [("auto", tk!("Automatico")), ("box", tk!("Riquadro")), ("model", tk!("Da modello"))];

/// Tornio: le griffe dell'autocentrante. `SoftStop`: tenere con la battuta sul fondo della barra.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum JawKind { #[default] Stepped, Soft, SoftStop }

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct SetupChecks {
    pub holder: bool,
    pub fixture: bool,
    /// Corse degli assi e giri del mandrino.
    pub travel: bool,
    /// Collisioni della macchina; assente (setup di prima) = come `travel`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub collisions: Option<bool>,
}
impl SetupChecks { pub fn collisions(&self) -> bool { self.collisions.unwrap_or(self.travel) } }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Setup {
    pub machine_id: String,
    /// Posizione di G54 in coordinate macchina.
    pub g54: Vec3,
    /// Spostamento delle altre origini rispetto a G54.
    pub wcs: BTreeMap<String, Vec3>,
    pub stock_mode: StockMode,
    #[serde(rename = "box")]
    pub stock_box: Option<Bounds>,
    pub models: Vec<Model>,
    pub checks: SetupChecks,
    /// Tornio: contropunta in presa sulla faccia libera della barra.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub tailstock: bool,
    /// Tornio: diametro su cui si chiudono le griffe (mm); assente = quello della barra.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_diameter: Option<f64>,
    /// Tornio: tipo di griffe; assente = a gradini.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub jaw_kind: Option<JawKind>,
}

pub fn default_setup(program: &Program, machine: &Machine) -> Setup {
    Setup {
        machine_id: machine.id.clone(), g54: machine.g54,
        wcs: program.used_wcs.iter().filter(|l| *l != "G54").map(|l| (l.clone(), [0.0; 3])).collect(),
        stock_mode: if program.stock_directive.is_some() { StockMode::Box } else { StockMode::Auto },
        stock_box: None, models: vec![], checks: SetupChecks { holder: true, fixture: true, travel: true, collisions: None }, tailstock: false, jaw_diameter: None, jaw_kind: None,
    }
}

/// Grezzo automatico: direttiva del programma, altrimenti il riquadro delle lavorazioni (o dei movimenti) arrotondato,
/// con sotto almeno 2 mm o un quarto della profondità.
pub fn auto_stock(program: &Program) -> Bounds {
    if let Some(d) = program.stock_directive { return Bounds { min: d.min, max: d.max }; }
    let b = if program.stats.cut_bounds.min[0] < f64::INFINITY { program.stats.cut_bounds } else { program.stats.bounds };
    if !(b.min[0] < f64::INFINITY) { return Bounds { min: [-50.0, -50.0, -20.0], max: [50.0, 50.0, 0.0] }; }
    let top = if b.min[2] < 0.0 { 0.0 } else { js::round(b.max[2]) };
    let bottom = (b.min[2] - js::max(&[2.0, (top - b.min[2]) * 0.25])).floor();
    Bounds { min: [b.min[0].floor(), b.min[1].floor(), bottom], max: [b.max[0].ceil(), b.max[1].ceil(), top] }
}

/// Tornio: la barra (cilindro attorno a Z, come riquadro). Diametro e lunghezza dal commento del programma (GREZZO D50
/// L80, STOCK Ø50 L80), altrimenti il raggio massimo delle lavorazioni e 45 mm oltre l'ultima (25 liberi e 20 nelle
/// griffe); la faccia a +1 mm, il sovrametallo da sfacciare.
/// shortcut: di un programma di soli interni si sa il foro e non la parete: il diametro va scritto a mano.
// shortcut: barra con lo zero sulla faccia verso la contropunta; programmi con lo zero dalla parte del mandrino da gestire.
pub fn lathe_stock(program: &Program) -> Bounds {
    let b = if program.stats.cut_bounds.min[0] < f64::INFINITY { program.stats.cut_bounds } else { program.stats.bounds };
    let found = program.lines.iter().take(60).find_map(|l| {
        let c = re!(r"(?i)\b(?:GREZZO|STOCK|BARRA|BAR|ROHTEIL|BRUT)\b[^)\n]*?(?:\bD(?:IA)?|Ø)\s*=?\s*(\d+(?:[.,]\d+)?)(?:[^)\n]*?\bL\s*=?\s*(\d+(?:[.,]\d+)?))?").captures(l)?;
        Some((js::parse_float(&c[1].replace(',', ".")), c.get(2).map(|m| js::parse_float(&m.as_str().replace(',', ".")))))
    });
    let known = b.min[0] < f64::INFINITY;
    let r = found.map_or(if known { b.max[0].abs().max(b.min[0].abs()) } else { 25.0 }, |f| f.0 / 2.0).max(0.5);
    let top = if known { b.max[2].clamp(0.0, 1.0) } else { 1.0 };
    let bottom = match found.and_then(|f| f.1) { Some(l) => top - l, None if known => b.min[2].floor() - 45.0, None => top - 80.0 };
    Bounds { min: [-r, -r, bottom], max: [r, r, top] }
}

pub fn wcs_offsets(wcs: &BTreeMap<String, Vec3>) -> BTreeMap<String, Vec3> {
    let mut out = BTreeMap::from([("G54".to_string(), [0.0; 3])]);
    out.extend(wcs.iter().map(|(k, v)| (k.clone(), *v)));
    out
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MachineIssue {
    /// "travel" (corse e mandrino) o "collision" (corpi della macchina della cartella).
    #[serde(rename = "type")]
    pub kind: String,
    pub line: usize,
    #[serde(rename = "move")]
    pub move_index: usize,
    pub end_move: usize,
    pub time: f64,
    pub message: String,
    pub count: usize,
    /// Collisioni: i nomi tecnici dei due corpi.
    #[serde(skip)]
    pub bodies: Vec<String>,
    /// Collisioni: i tratti di tempo in cui i due si toccano, in ordine.
    #[serde(skip)]
    pub contacts: Vec<(f64, f64)>,
}

/// cos 3°: asse utensile entro 3° dalla verticale (asse C).
fn singular() -> f64 { (3.0 * std::f64::consts::PI / 180.0).cos() }
fn fmt(v: f64) -> String { crate::i18n::dec(js::fmt(js::round(v * 1000.0) / 1000.0)).replacen('-', "−", 1) }

fn first_move_from(program: &Program, line: usize) -> usize {
    (line..program.lines.len()).find_map(|l| usize::try_from(program.line_first[l]).ok()).unwrap_or(program.moves.len().saturating_sub(1))
}

/// Sotto questo eccesso (mm o gradi) l'app non dà un fuori corsa: è arrotondamento, e si leggerebbe «di 0 mm».
pub const LEAST_OVER: f64 = 0.0005;

/// Quanto manca a un finecorsa, o quanto lo si supera: «12,4 mm», «5°»; sotto il decimo con i millesimi.
pub fn amount(v: f64, rotary: bool) -> String {
    let d = if v < 0.1 { 1000.0 } else { 10.0 };
    format!("{}{}", fmt(js::round(v * d) / d), if rotary { "°" } else { " mm" })
}

fn over_message(axis: &str, above: bool, by: &str) -> String {
    if above { trf!("{} oltre il finecorsa positivo di {}", axis, by) } else { trf!("{} oltre il finecorsa negativo di {}", axis, by) }
}
/// Il messaggio di `travel_issues` dice che `axis` ha passato quel finecorsa? In ogni lingua, dovunque metta il valore.
pub fn is_over(message: &str, axis: &str, above: bool) -> bool {
    let shape = over_message(axis, above, "\0");
    let (start, end) = shape.split_once('\0').unwrap_or((&shape, ""));
    message.strip_prefix(start).is_some_and(|m| m.contains(end))
}

/// Un problema trovato in un movimento, con la chiave che unisce quelli uguali.
struct Found<'a> { key: String, line: usize, index: usize, time: f64, what: What<'a> }
enum What<'a> {
    /// Un asse oltre il suo limite: quota e limite.
    Over(&'a Axis, f64, f64),
    /// Mandrino, asse mancante, singolarità.
    Note(String),
}
impl Found<'_> {
    fn issue(&self, message: String) -> MachineIssue {
        MachineIssue { kind: "travel".into(), line: self.line, move_index: self.index, end_move: self.index, time: self.time, message, count: 1, bodies: vec![], contacts: vec![] }
    }
}

/// Verifiche macchina sul percorso: corse lineari (con la lunghezza utensile+portautensile in Z), limiti degli assi
/// rotativi, assi mancanti, velocità mandrino. Un avviso per tipo su tutto il programma, con il primo valore.
pub fn machine_checks(program: &Program, g54: Vec3, machine: Option<&Machine>, defs: &[Option<Tool>], mode: RotaryMode) -> Vec<MachineIssue> {
    let mut issues: Vec<MachineIssue> = Vec::new();
    let mut seen: HashMap<String, usize> = HashMap::new();
    find_issues(program, g54, machine, defs, &[], mode, &mut |f| {
        if let Some(&i) = seen.get(&f.key) { issues[i].count += 1; issues[i].end_move = f.index; return; }
        let message = match &f.what {
            What::Note(m) => m.clone(),
            What::Over(ax, v, limit) => {
                let (above, rotary) = (v > limit, ax.is_rotary());
                let (what, unit) = match (rotary, above) { (true, _) => ("limite", "°"), (_, true) => ("finecorsa positivo", ""), _ => ("finecorsa negativo", "") };
                format!("{} oltre il {what}: {}{unit} {} {}{unit}", ax.name, fmt(*v), if above { '>' } else { '<' }, fmt(*limit))
            }
        };
        issues.push(f.issue(message));
        seen.insert(f.key, issues.len() - 1);
    });
    for it in &mut issues { if it.count > 1 { it.message += &format!(" · {} movimenti", it.count); } }
    issues.sort_by(|a, b| a.time.total_cmp(&b.time));
    issues
}

/// Le stesse verifiche per l'app: un avviso per ogni tratto di movimenti consecutivi oltre un limite, con il valore
/// peggiore; mandrino, asse mancante e singolarità restano uno per tutto il programma, sul primo movimento.
/// shortcut: con TCP il peggiore è fra punti ogni 5° di `find_issues`: può essere qualche decimo sotto quello dal vivo;
/// infittirli solo qui, se serve, senza toccare `machine_checks`. `away`: tornio, quanto la
/// torretta è più lontana dal pezzo con ogni utensile.
pub fn travel_issues(program: &Program, g54: Vec3, machine: Option<&Machine>, defs: &[Option<Tool>], away: &[Vec3], mode: RotaryMode) -> Vec<MachineIssue> {
    let mut issues: Vec<MachineIssue> = Vec::new();
    // L'ultimo avviso di ogni chiave e di quanto è oltre il limite.
    let mut last: HashMap<String, (usize, f64)> = HashMap::new();
    find_issues(program, g54, machine, defs, away, mode, &mut |f| {
        let (over, message) = match &f.what {
            What::Note(m) => (None, m.clone()),
            What::Over(ax, v, limit) => {
                let by = (v - limit).abs();
                if by < LEAST_OVER { return; }
                (Some(by), over_message(&ax.name, v > limit, &amount(by, ax.is_rotary())))
            }
        };
        if let Some((i, worst)) = last.get_mut(&f.key) {
            let it = &mut issues[*i];
            match over {
                None => { it.count += 1; return; }
                Some(by) if f.index <= it.end_move + 1 => {
                    if f.index != it.end_move { it.count += 1; it.end_move = f.index; }
                    if by > *worst { *worst = by; it.message = message; }
                    return;
                }
                Some(_) => {}
            }
        }
        issues.push(f.issue(message));
        last.insert(f.key, (issues.len() - 1, over.unwrap_or(0.0)));
    });
    // Solo gli avvisi uniti su tutto il programma contano più movimenti restando sul primo.
    for it in &mut issues { if it.count > 1 && it.end_move == it.move_index { it.message += &format!(" · {}", trf!("{} movimenti", it.count)); } }
    issues.sort_by(|a, b| a.time.total_cmp(&b.time));
    issues
}

/// Tutti i problemi, movimento per movimento (con TCP anche più volte nello stesso), poi quelli del mandrino.
fn find_issues<'a>(program: &Program, g54: Vec3, machine: Option<&'a Machine>, defs: &[Option<Tool>], away: &[Vec3], mode: RotaryMode, report: &mut dyn FnMut(Found<'a>)) {
    let Some(machine) = machine else { return };
    let g = g54;
    // Quote vere degli assi lineari: con TCP la macchina compensa centri e perno (cinematica inversa).
    let model = kinematic_model(Some(machine), None);
    let rotating = !model.table.is_empty() || !model.head.is_empty();
    let lin = ["X", "Y", "Z"].map(|n| axis(machine, n));
    let gauge: Vec<f64> = defs.iter().map(|d| tool_gauge(machine, d.as_ref())).collect();
    let moves = &program.moves;
    for (k, m) in moves.iter().enumerate() {
        let gl = usize::try_from(m.tool).ok().and_then(|t| gauge.get(t)).copied().unwrap_or(0.0);
        let back = usize::try_from(m.tool).ok().and_then(|t| away.get(t)).copied().unwrap_or_default();
        let r0 = if k > 0 { moves[k - 1].rot } else { m.rot };
        let mut found = |key: String, what: What<'a>| report(Found { key, line: m.line, index: k, time: m.t0, what });
        let over = |found: &mut dyn FnMut(String, What<'a>), ax: &'a Axis, v: f64| {
            if v > ax.max + 1e-6 { found(format!("{}+", ax.name), What::Over(ax, v, ax.max)); }
            else if v < ax.min - 1e-6 { found(format!("{}-", ax.name), What::Over(ax, v, ax.min)); }
        };
        let mut check_linear = |pos: Vec3| for a in 0..3 { if let Some(ax) = lin[a] { over(&mut found, ax, pos[a] + back[a]); } };
        if !rotating || !is_tcp(mode, m) { check_linear([g[0] + m.x1, g[1] + m.y1, g[2] + m.z1 + gl]); } else {
            // Con TCP e rotazione gli assi lineari percorrono un arco: punti intermedi ogni ≤5°.
            let steps = 1f64.max(72f64.min((rot_sweep(r0, m.rot) / 5.0).ceil())) as usize;
            for s in 1..=steps {
                let f = s as f64 / steps as f64;
                let p = [m.x0 + (m.x1 - m.x0) * f, m.y0 + (m.y1 - m.y0) * f, m.z0 + (m.z1 - m.z0) * f];
                check_linear(machine_axes(&model, p, lerp_rot(r0, m.rot, f), gl, true, g));
            }
        }
        // Singolarità: utensile quasi parallelo all'asse C mentre C ruota molto durante una lavorazione.
        if (m.kind == FEED || m.kind == ARC) && (m.rot[2] - r0[2]).abs() > 20.0 && tool_axis(r0)[2] > singular() && tool_axis(m.rot)[2] > singular() {
            found("sing".into(), What::Note(trf!("Vicino alla singolarità (utensile quasi parallelo all’asse C): C ruota di {}° in un movimento di lavoro", fmt((m.rot[2] - r0[2]).abs()))));
        }
        for (i, name) in ["A", "B", "C"].into_iter().enumerate() {
            let v = m.rot[i];
            if v == 0.0 || v.is_nan() { continue; }
            let Some(ax) = axis(machine, name) else { found(format!("no{name}"), What::Note(trf!("La macchina non ha l’asse {}", name))); continue };
            if matches!(ax.kind, AxisKind::Rotary { continuous: true, .. }) { continue; }
            over(&mut found, ax, v);
        }
    }
    let sp = &machine.spindle;
    for e in &program.spindle_events {
        let k = first_move_from(program, e.line);
        let note = if e.s > sp.max_rpm { ("S+", trf!("S{} oltre il massimo del mandrino ({} giri/min)", fmt(e.s), fmt(sp.max_rpm))) }
            else if e.s > 0.0 && e.s < sp.min_rpm { ("S-", trf!("S{} sotto il minimo del mandrino ({} giri/min)", fmt(e.s), fmt(sp.min_rpm))) }
            else { continue };
        report(Found { key: note.0.into(), line: e.line, index: k, time: moves.get(k).map_or(0.0, |m| m.t0), what: What::Note(note.1) });
    }
}

/// Quote degli assi lineari (naso mandrino a rotativi zero, coordinate macchina) per la posizione programmata p.
/// Con `kin` (modello, TCP, angoli) tiene conto dei centri dei rotativi e del perno della testa.
pub fn machine_coords(g54: Vec3, p: Vec3, gauge: f64, kin: Option<(&KinematicModel, bool, Vec3)>) -> Vec3 {
    match kin {
        Some((model, tcp, rot)) => machine_axes(model, p, rot, gauge, tcp, g54),
        None => [g54[0] + p[0], g54[1] + p[1], g54[2] + p[2] + gauge],
    }
}

/// Lunghezza dell'utensile da sommare alle quote su questa macchina: sul tornio la punta sta già su `naso`, e di quanto la
/// torretta se ne allontana lo dice `scene::away` dell'app.
pub fn tool_gauge(machine: &Machine, def: Option<&Tool>) -> f64 { if crate::machines::is_lathe(machine) { 0.0 } else { gauge_length(def) } }

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn which_limit_a_message_is_about() {
        let m = over_message("Z", false, "12,4 mm") + " · 2 movimenti";
        assert!(is_over(&m, "Z", false) && !is_over(&m, "Z", true) && !is_over(&m, "X", false));
    }
}
