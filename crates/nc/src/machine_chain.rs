//! Catena cinematica della macchina: i giunti in ordine dalla
//! base, fino al pezzo (tavola) e fino all'utensile (testa). Stessa convenzione di disegno di `machine_svg`.

use crate::kinematics::DEG;
use crate::machines::{axis, Axis, Machine};
use crate::{Vec3, tk};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Joint {
    /// Asse della macchina (per nome, tipo e limiti).
    pub axis: Axis,
    /// "table" o "head".
    pub side: String,
    /// Corpo che si muove (Sella, Tavola, Culla, Piatto, Testa, Ponte…).
    pub body: String,
    /// Direzione di traslazione (lineare) o asse di rotazione (rotativo), nel sistema della macchina.
    pub dir: Vec3,
    /// Verso del moto fisico del corpo rispetto al comando: −1 dal lato del pezzo, +1 dal lato dell'utensile.
    pub sign: f64,
}
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct MachineChain { pub table: Vec<Joint>, pub head: Vec<Joint> }

fn unit(name: &str) -> Vec3 { match name { "X" | "A" => [1.0, 0.0, 0.0], "Y" | "B" => [0.0, 1.0, 0.0], _ => [0.0, 0.0, 1.0] } }

/// Catena dei giunti, dalla base verso il pezzo e verso l'utensile. Gli assi mancanti si saltano.
pub fn machine_chain(m: &Machine) -> MachineChain {
    let joint = |name: &str, side: &str, body: &str| -> Vec<Joint> {
        axis(m, name).map_or(vec![], |a| vec![Joint { axis: a.clone(), side: side.into(), body: body.into(), dir: unit(name), sign: if side == "table" { -1.0 } else { 1.0 } }])
    };
    let cat = |parts: Vec<Vec<Joint>>| parts.concat();
    let (lt, lh) = match m.structure.as_str() {
        "horizontal" => (vec![], cat(vec![joint("Z", "head", tk!("Slitta")), joint("X", "head", tk!("Montante")), joint("Y", "head", tk!("Testa"))])),
        s if s.starts_with("lathe") => (vec![], cat(vec![joint("Z", "head", tk!("Carro")), joint("X", "head", tk!("Slitta"))])),
        "gantry" | "router" => (vec![], cat(vec![joint("X", "head", tk!("Ponte")), joint("Y", "head", tk!("Carro")), joint("Z", "head", tk!("Slittone"))])),
        _ => (cat(vec![joint("Y", "table", tk!("Sella")), joint("X", "table", tk!("Tavola"))]), joint("Z", "head", tk!("Testa"))),
    };
    let (rt, rh) = match m.kinematics.as_str() {
        "table-a" => (joint("A", "table", tk!("Divisore")), vec![]),
        "table-b" => (joint("B", "table", if m.structure == "horizontal" { tk!("Pallet") } else { tk!("Tavola girevole") }), vec![]),
        "table-ac" => (cat(vec![joint("A", "table", tk!("Culla")), joint("C", "table", tk!("Piatto"))]), vec![]),
        "table-bc" => (cat(vec![joint("B", "table", tk!("Culla")), joint("C", "table", tk!("Piatto"))]), vec![]),
        "head-b-table-c" => (joint("C", "table", tk!("Tavola rotante")), joint("B", "head", tk!("Testa B"))),
        "head-ac" => (vec![], cat(vec![joint("C", "head", tk!("Testa C")), joint("A", "head", tk!("Forcella"))])),
        _ => (vec![], vec![]),
    };
    MachineChain { table: [lt, rt].concat(), head: [lh, rh].concat() }
}

/// Rotazione di `deg` gradi attorno al versore `k` (mano destra) applicata a `v`.
pub fn rotate_about(k: Vec3, deg: f64, v: Vec3) -> Vec3 {
    let t = deg * DEG;
    let (c, s) = (t.cos(), t.sin());
    let d = k[0] * v[0] + k[1] * v[1] + k[2] * v[2];
    let x = [k[1] * v[2] - k[2] * v[1], k[2] * v[0] - k[0] * v[2], k[0] * v[1] - k[1] * v[0]];
    [0, 1, 2].map(|i| v[i] * c + x[i] * s + k[i] * d * (1.0 - c))
}

/// Asse utensile nel sistema del pezzo muovendo i corpi della catena alle posizioni `values` (gradi per i rotativi).
pub fn chain_tool_axis(chain: &MachineChain, values: &HashMap<String, f64>) -> Vec3 {
    let angle = |j: &Joint| j.sign * values.get(&j.axis.name).copied().unwrap_or(0.0);
    let mut tool = [0.0, 0.0, 1.0];
    // Testa: dalla punta verso la base si applicano le rotazioni dal giunto più interno.
    for j in chain.head.iter().rev() { if j.axis.is_rotary() { tool = rotate_about(j.dir, angle(j), tool); } }
    // Pezzo: le rotazioni della tavola si annullano dalla base verso il pezzo (inversa della catena).
    for j in &chain.table { if j.axis.is_rotary() { tool = rotate_about(j.dir, -angle(j), tool); } }
    tool
}
