//! Cinematica reale della macchina: dalla posizione
//! programmata e dagli angoli A B C alla punta nel pezzo (diretta) e alle quote vere degli assi lineari (inversa).
//! Tavola: centro rispetto all'origine pezzo G54. Testa: centro rispetto al naso del mandrino. TCP: XYZ = punta;
//! giunti: XYZ = quote degli assi.

use crate::gcode::Move;
use crate::kinematics::{nonzero, turn};
use crate::machines::{axis, AxisKind, Machine};
use crate::Vec3;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct KinematicJoint { pub name: String, pub k: usize, pub center: Vec3 }
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct KinematicModel { pub table: Vec<KinematicJoint>, pub head: Vec<KinematicJoint> }

/// auto: dal programma (TCP attivo per movimento); tcp / joint: imposto per tutto il programma.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum RotaryMode { #[default] Auto, Tcp, Joint }

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct KinematicConfig {
    pub model: KinematicModel,
    pub mode: RotaryMode,
    /// Lunghezza naso mandrino → punta per indice utensile del programma.
    pub gauge: Vec<f64>,
}

/// Modello dalla macchina: solo i suoi assi rotativi (fra `used`, se dato), ognuno dal suo lato con il suo centro.
pub fn kinematic_model(machine: Option<&Machine>, used: Option<&[String]>) -> KinematicModel {
    let mut out = KinematicModel::default();
    let Some(m) = machine else { return out };
    for (k, name) in ["A", "B", "C"].into_iter().enumerate() {
        let Some(AxisKind::Rotary { center, on, .. }) = axis(m, name).map(|a| &a.kind) else { continue };
        if used.is_some_and(|u| !u.iter().any(|x| x == name)) { continue; }
        let j = KinematicJoint { name: name.into(), k, center: *center };
        if on == "head" { out.head.push(j) } else { out.table.push(j) }
    }
    out
}

/// Spostamento della punta dovuto agli assi di testa (sistema macchina): punta ruotata − punta a rotativi zero.
pub fn head_offset(model: &KinematicModel, rot: Vec3, gauge: f64) -> Vec3 {
    if model.head.is_empty() { return [0.0; 3]; }
    let mut v = [0.0, 0.0, -gauge];
    for j in &model.head { if nonzero(rot[j.k]) { v = turn(j.k, rot[j.k], v, j.center); } }
    [v[0], v[1], v[2] + gauge]
}
fn table_to_work(model: &KinematicModel, rot: Vec3, p: Vec3) -> Vec3 {
    let mut v = p;
    for j in &model.table { if nonzero(rot[j.k]) { v = turn(j.k, rot[j.k], v, j.center); } }
    v
}
fn work_to_table(model: &KinematicModel, rot: Vec3, p: Vec3) -> Vec3 {
    let mut v = p;
    for j in model.table.iter().rev() { if nonzero(rot[j.k]) { v = turn(j.k, -rot[j.k], v, j.center); } }
    v
}

/// Punta dell'utensile nel sistema del pezzo. `tcp`: XYZ sono già la punta.
pub fn work_tip(model: &KinematicModel, p: Vec3, rot: Vec3, gauge: f64, tcp: bool) -> Vec3 {
    if tcp { return p; }
    let h = head_offset(model, rot, gauge);
    table_to_work(model, rot, [p[0] + h[0], p[1] + h[1], p[2] + h[2]])
}

/// Quote degli assi lineari X Y Z (naso mandrino a rotativi zero, coordinate macchina). `g54`: origine in macchina.
pub fn machine_axes(model: &KinematicModel, p: Vec3, rot: Vec3, gauge: f64, tcp: bool, g54: Vec3) -> Vec3 {
    if !tcp { return [g54[0] + p[0], g54[1] + p[1], g54[2] + p[2] + gauge]; }
    let (m, h) = (work_to_table(model, rot, p), head_offset(model, rot, gauge));
    [g54[0] + m[0] - h[0], g54[1] + m[1] - h[1], g54[2] + m[2] - h[2] + gauge]
}

/// Il movimento si legge come TCP?
pub fn is_tcp(mode: RotaryMode, mv: &Move) -> bool {
    match mode { RotaryMode::Tcp => true, RotaryMode::Joint => false, RotaryMode::Auto => mv.modal.tcp }
}

/// Il programma ha movimenti letti a giunti con assi rotativi della macchina che spostano la punta?
pub fn has_joint_motion(cfg: &KinematicConfig, moves: &[Move]) -> bool {
    if cfg.model.table.is_empty() && cfg.model.head.is_empty() { return false; }
    let ks: Vec<usize> = cfg.model.table.iter().chain(&cfg.model.head).map(|j| j.k).collect();
    moves.iter().any(|m| !is_tcp(cfg.mode, m) && ks.iter().any(|&k| m.rot[k] != 0.0))
}

/// Punta nel pezzo per un punto del movimento `mv` con rotazione `rot` (configurazione completa).
pub fn move_tip(cfg: &KinematicConfig, mv: &Move, p: Vec3, rot: Vec3) -> Vec3 {
    let gauge = usize::try_from(mv.tool).ok().and_then(|t| cfg.gauge.get(t)).copied().unwrap_or(0.0);
    work_tip(&cfg.model, p, rot, gauge, is_tcp(cfg.mode, mv))
}
