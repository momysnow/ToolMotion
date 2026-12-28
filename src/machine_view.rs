//! Vista della cinematica della macchina (`MachineKinematics.tsx` e `viewer/machineScene.ts`): i corpi mobili in scala
//! vera, costruiti nel sistema della macchina, e un cursore per ogni asse con i limiti di corsa. Come sulla macchina vera,
//! i corpi dal lato del pezzo vanno al contrario del comando.

use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};
use std::sync::Arc;

use cad_mesh::Mesh;
use cad_values::Vec3;
use egui::{Align2, Color32, Rect, Sense, Stroke, Ui, pos2, vec2};
use solidcraft_viewport::vec::{Bounds, Vec3Ops};
use solidcraft_viewport::{Camera, Rgb, Scene, SceneMesh};
use tm_nc::i18n::{lang, tr};
use tm_nc::machine_chain::{Joint, MachineChain, machine_chain};
use tm_nc::machines::{AxisKind, Chuck, Machine, axis, is_lathe};
use tm_nc::trf;

use crate::format::{f1, n};
use crate::forms::{self, Btn};
use crate::scene::{Slot, box_mesh, frame, lathe, load, orbit_input, slot};
use crate::ui::{self, Cx, font, mono, text_clip};

const DEG: f64 = PI / 180.0;
const RED: u32 = 0xff3b30;

pub fn axis_color(name: &str) -> u32 { match name { "X" => 0xff453a, "Y" => 0x30d158, "Z" => 0x0a84ff, _ => 0xff9500 } }
fn c32(hex: u32) -> Color32 { Color32::from_rgb((hex >> 16) as u8, (hex >> 8) as u8, hex as u8) }
fn rgb(hex: u32) -> Rgb { Rgb((hex >> 16) as u8, (hex >> 8) as u8, hex as u8) }
fn lerp(a: Rgb, b: Rgb, t: f64) -> Rgb {
    let l = |x: u8, y: u8| (f64::from(x) + (f64::from(y) - f64::from(x)) * t).round() as u8;
    Rgb(l(a.0, b.0), l(a.1, b.1), l(a.2, b.2))
}
/// Direzione di un asse nel sistema della macchina (A attorno a X, B a Y, C a Z).
fn dir(name: &str) -> Vec3 { match name { "X" | "A" => Vec3::X, "Y" | "B" => Vec3::Y, _ => Vec3::Z } }
fn v(x: f64, y: f64, z: f64) -> Vec3 { Vec3::new(x, y, z) }
/// Raggio del naso mandrino per attacco, mm.
fn nose(taper: &str) -> f64 {
    match taper { "SK30" | "BT30" => 45.0, "SK50" | "BT50" | "HSK-A100" => 85.0, "HSK-A40" => 40.0, "ER (pantografo)" => 35.0, _ => 60.0 }
}
/// Posizione di riposo di un asse: lo zero macchina se è dentro la corsa, altrimenti l'estremo più vicino.
pub fn home_value(j: &Joint) -> f64 { 0f64.max(j.axis.min).min(j.axis.min.max(j.axis.max)) }
fn is_rotary(j: &Joint) -> bool { j.axis.is_rotary() }
fn continuous(j: &Joint) -> bool { matches!(j.axis.kind, AxisKind::Rotary { continuous: true, .. }) }
fn range(j: &Joint) -> (f64, f64) { if continuous(j) && j.axis.max <= j.axis.min { (0.0, 360.0) } else { (j.axis.min, j.axis.max) } }

/// Versore perpendicolare a `d`, il più vicino possibile a `pref`.
fn perpendicular(d: Vec3, pref: Vec3) -> Vec3 {
    let mut p = pref - d * pref.dot(d);
    if p.dot(p) < 1e-6 { p = Vec3::X - d * d.x; }
    if p.dot(p) < 1e-6 { p = Vec3::Y - d * d.y; }
    p.normalized().unwrap_or(Vec3::X)
}

/// Rototraslazione: colonne della rotazione e traslazione.
#[derive(Clone, Copy)]
struct Xf { x: Vec3, y: Vec3, z: Vec3, t: Vec3 }
const ID: Xf = Xf { x: Vec3::X, y: Vec3::Y, z: Vec3::Z, t: Vec3::ZERO };
impl Xf {
    fn at(t: Vec3) -> Xf { Xf { t, ..ID } }
    fn basis(x: Vec3, y: Vec3, z: Vec3) -> Xf { Xf { x, y, z, t: Vec3::ZERO } }
    fn dir(&self, p: Vec3) -> Vec3 { self.x * p.x + self.y * p.y + self.z * p.z }
    fn pt(&self, p: Vec3) -> Vec3 { self.dir(p) + self.t }
    fn mul(&self, o: &Xf) -> Xf { Xf { x: self.dir(o.x), y: self.dir(o.y), z: self.dir(o.z), t: self.pt(o.t) } }
    /// Rotazione di `a` radianti attorno al versore `k` (mano destra).
    fn rot(k: Vec3, a: f64) -> Xf {
        let (s, c) = a.sin_cos();
        let r = |p: Vec3| p * c + k.cross(p) * s + k * (k.dot(p) * (1.0 - c));
        Xf::basis(r(Vec3::X), r(Vec3::Y), r(Vec3::Z))
    }
    /// Asse locale Z lungo `z` (versore).
    fn along(z: Vec3) -> Xf {
        let x = z.any_perp();
        Xf::basis(x, z.cross(x), z)
    }
}

fn transformed(mesh: &Mesh, xf: &Xf) -> Mesh {
    let mut m = mesh.clone();
    for p in m.positions.iter_mut().chain(m.edges.iter_mut().flatten()) { *p = xf.pt(*p); }
    for n in &mut m.normals { *n = xf.dir(*n); }
    m
}
/// Cilindro (o tronco di cono) da `a` (raggio `r`) a `b` (raggio `r2`).
fn rod_mesh(r: f64, a: Vec3, b: Vec3, r2: f64, segments: u32) -> Mesh {
    let len = a.dist(b);
    let mut m = Mesh::default();
    lathe(&mut m, &[(0.0, 0.0), (r, 0.0), (r2, len), (0.0, len)], 0.0, segments);
    let z = (b - a).normalized().unwrap_or(Vec3::Z);
    transformed(&m, &Xf { t: a, ..Xf::along(z) })
}
fn sphere_mesh(r: f64) -> Mesh {
    let profile: Vec<(f64, f64)> = (0..=12).map(|k| { let t = f64::from(k) / 12.0 * PI; (r * t.sin(), -r * t.cos()) }).collect();
    let mut m = Mesh::default();
    lathe(&mut m, &profile, 0.0, 16);
    m
}
/// Prisma lungo X dal poligono convesso `yz` (antiorario nel piano YZ visto da +X), chiuso alle due teste.
fn prism_mesh(yz: &[(f64, f64)], x0: f64, x1: f64) -> Mesh {
    let mut m = Mesh::default();
    let n = yz.len();
    for i in 0..n {
        let ((ya, za), (yb, zb)) = (yz[i], yz[(i + 1) % n]);
        let normal = v(0.0, zb - za, ya - yb).normalized().unwrap_or(Vec3::Z);
        let base = m.positions.len() as u32;
        for p in [v(x0, ya, za), v(x0, yb, zb), v(x1, yb, zb), v(x1, ya, za)] { m.positions.push(p); m.normals.push(normal); }
        m.push_triangle([base, base + 1, base + 2], 0);
        m.push_triangle([base, base + 2, base + 3], 0);
    }
    for (x, s) in [(x1, 1.0), (x0, -1.0)] {
        let base = m.positions.len() as u32;
        for &(y, z) in yz { m.positions.push(v(x, y, z)); m.normals.push(v(s, 0.0, 0.0)); }
        for i in 1..n as u32 - 1 { m.push_triangle(if s > 0.0 { [base, base + i, base + i + 1] } else { [base, base + i + 1, base + i] }, 0); }
    }
    m
}
/// `RoundedBoxGeometry` di three.js con 3 segmenti: ogni faccia è una griglia di 7×7 celle; ogni vertice va sulla sfera
/// di raggio `r` attorno all'angolo del box interno (la striscia di mezzo collassa sulla faccia piana).
fn rounded_box_mesh(lo: [f64; 3], hi: [f64; 3], r: f64) -> Mesh {
    const SEG: u32 = 7;
    let half = [0, 1, 2].map(|i| (hi[i] - lo[i]) / 2.0);
    let r = r.min(half[0]).min(half[1]).min(half[2]);
    let (centre, inner) = ([0, 1, 2].map(|i| (hi[i] + lo[i]) / 2.0), half.map(|h| h - r));
    let mut m = Mesh::default();
    // Faccia: asse normale, segno, assi u e v (u × v = normale verso fuori).
    for (k, s, a, b) in [(2, 1.0, 0, 1), (2, -1.0, 1, 0), (0, 1.0, 1, 2), (0, -1.0, 2, 1), (1, 1.0, 2, 0), (1, -1.0, 0, 2)] {
        let base = m.positions.len() as u32;
        for i in 0..=SEG {
            for j in 0..=SEG {
                let mut q = [0.0; 3];
                q[k] = 0.5 * s;
                q[a] = f64::from(i) / f64::from(SEG) - 0.5;
                q[b] = f64::from(j) / f64::from(SEG) - 0.5;
                let n = v(q[0] - q[0].signum() * 0.5 / f64::from(SEG), q[1] - q[1].signum() * 0.5 / f64::from(SEG), q[2] - q[2].signum() * 0.5 / f64::from(SEG));
                let n = n.normalized().unwrap_or(Vec3::Z);
                m.positions.push(v(centre[0] + q[0].signum() * inner[0], centre[1] + q[1].signum() * inner[1], centre[2] + q[2].signum() * inner[2]) + n * r);
                m.normals.push(n);
            }
        }
        for i in 0..SEG {
            for j in 0..SEG {
                let (p, q) = (base + i * (SEG + 1) + j, base + (i + 1) * (SEG + 1) + j);
                m.push_triangle([p, q, q + 1], 0);
                m.push_triangle([p, q + 1, p + 1], 0);
            }
        }
    }
    m
}

/// Arco di toro nel piano XY, da `from` per `arc` radianti.
fn torus_mesh(r: f64, tube: f64, from: f64, arc: f64) -> Mesh {
    let (nu, nv) = ((arc * 24.0).ceil().max(12.0) as u32, 8u32);
    let mut m = Mesh::default();
    for i in 0..=nu {
        let u = from + arc * f64::from(i) / f64::from(nu);
        for j in 0..=nv {
            let w = f64::from(j) / f64::from(nv) * TAU;
            let n = v(w.cos() * u.cos(), w.cos() * u.sin(), w.sin());
            m.positions.push(v(r * u.cos(), r * u.sin(), 0.0) + n * tube);
            m.normals.push(n);
        }
    }
    for i in 0..nu {
        for j in 0..nv {
            let (a, b) = (i * (nv + 1) + j, (i + 1) * (nv + 1) + j);
            m.push_triangle([a, b, b + 1], 0);
            m.push_triangle([a, b + 1, a + 1], 0);
        }
    }
    m
}

enum Motion { Fixed, Slide(Vec3), Turn(Vec3) }
struct Node { parent: usize, local: Xf, motion: Motion, joint: String }
struct Part { node: usize, mesh: Mesh, color: Rgb, owner: Option<String>, opacity: f32 }
enum Show { Always, Lit(String), Title(String, bool) }
struct Label { node: usize, pos: Vec3, text: String, color: u32, px: f32, show: Show }

/// Il modello costruito per una forma della macchina; la posa si applica dopo.
pub struct Built { nodes: Vec<Node>, parts: Vec<Part>, labels: Vec<Label> }

struct Colors { cast: Rgb, cover: Rgb, slot: Rgb, part: Rgb, steel: Rgb, tool: Rgb }

struct B<'a> {
    m: &'a Machine,
    chain: MachineChain,
    nodes: Vec<Node>,
    parts: Vec<Part>,
    labels: Vec<Label>,
    owner: Option<String>,
    places: HashMap<usize, [usize; 3]>,
    c: Colors,
    size: f64,
    u: f64,
    rn: f64,
    rh: f64,
}

impl B<'_> {
    fn node(&mut self, parent: usize, local: Xf) -> usize {
        self.nodes.push(Node { parent, local, motion: Motion::Fixed, joint: String::new() });
        self.nodes.len() - 1
    }
    fn j(&self, name: &str) -> Option<Joint> { self.chain.table.iter().chain(&self.chain.head).find(|j| j.axis.name == name).cloned() }
    fn lin(&self, name: &str) -> (f64, f64) {
        axis(self.m, name).filter(|a| !a.is_rotary()).map_or((-200.0, 200.0), |a| (a.min, a.max.max(a.min + 1.0)))
    }
    fn center(&self, name: &str) -> Vec3 {
        match axis(self.m, name).map(|a| &a.kind) { Some(AxisKind::Rotary { center, .. }) => v(center[0], center[1], center[2]), _ => Vec3::ZERO }
    }
    fn own<R>(&mut self, j: Option<&Joint>, f: impl FnOnce(&mut Self) -> R) -> R {
        let before = std::mem::replace(&mut self.owner, j.map(|j| j.axis.name.clone()));
        let out = f(self);
        self.owner = before;
        out
    }
    /// Colore del corpo: la ghisa tinta col colore dell'asse che lo muove.
    fn tint(&self) -> Rgb { self.owner.as_deref().map_or(self.c.cast, |o| lerp(self.c.cast, rgb(axis_color(o)), 0.32)) }
    fn solid(&mut self, node: usize, mesh: Mesh, color: Option<Rgb>) {
        let color = color.unwrap_or_else(|| self.tint());
        self.parts.push(Part { node, mesh, color, owner: self.owner.clone(), opacity: 1.0 });
    }
    /// shortcut: le decorazioni (guide, finecorsa, frecce) sono illuminate come i corpi, nella prima versione sono a tinta unita:
    /// `SceneMesh` di Solidcraft non ha un materiale senza luce; da rifare se il viewport lo aggiunge.
    fn flat(&mut self, node: usize, mesh: Mesh, color: u32, opacity: f32) {
        self.parts.push(Part { node, mesh, color: rgb(color), owner: None, opacity });
    }
    /// Blocco tra due spigoli opposti; `round`: smussato come `block` di machineScene.ts (raggio 8% del lato minore, al
    /// più 1,2% della macchina), senza le linee degli spigoli.
    fn block(&mut self, node: usize, lo: [f64; 3], hi: [f64; 3], color: Option<Rgb>, round: bool) {
        let (lo, hi) = ([0, 1, 2].map(|i| lo[i].min(hi[i])), [0, 1, 2].map(|i| lo[i].max(hi[i])));
        let r = (0..3).map(|i| hi[i] - lo[i]).fold(f64::INFINITY, f64::min) * 0.08;
        let r = r.min(self.size * 0.012);
        let mesh = if round && r > 0.5 { rounded_box_mesh(lo, hi, r) } else { box_mesh(lo, hi) };
        self.solid(node, mesh, color);
    }
    fn rod(&mut self, node: usize, r: f64, a: Vec3, b: Vec3, color: Option<Rgb>, r2: f64, segments: u32) {
        self.solid(node, rod_mesh(r, a, b, r2, segments), color);
    }
    fn label(&mut self, node: usize, text: String, color: u32, pos: Vec3, px: f32, detail: Option<&str>) {
        let show = detail.map_or(Show::Always, |d| Show::Lit(d.to_owned()));
        self.labels.push(Label { node, pos, text, color, px, show });
    }
    /// Nome del giunto: la sola lettera, per esteso («X · Tavola») quando il giunto è evidenziato.
    fn title(&mut self, node: usize, j: &Joint, color: u32, pos: Vec3) {
        let name = &j.axis.name;
        for (text, mine) in [(name.clone(), false), (format!("{name} · {}", tr(&j.body)), true)] {
            self.labels.push(Label { node, pos, text, color, px: 15.0, show: Show::Title(name.clone(), mine) });
        }
    }
    fn arrow(&mut self, node: usize, d: Vec3, len: f64, color: u32, head: f64, width: f64) {
        let u = self.u;
        self.flat(node, rod_mesh(0.25 * u, Vec3::ZERO, d * (len - head), 0.25 * u, 8), color, 1.0);
        self.flat(node, rod_mesh(width / 2.0, d * (len - head), d * len, 0.0, 16), color, 1.0);
    }

    /// Giunto lineare: il corpo figlio si sposta di `segno · valore` lungo l'asse. Guida con i finecorsa nel padre per
    /// `rail`, freccia e nome sul figlio in `tag`; si possono spostare dopo con `place`.
    fn slide(&mut self, parent: usize, j: Option<Joint>, rail: Vec3, tag: Vec3) -> usize {
        let pivot = self.node(parent, ID);
        let Some(j) = j else { return pivot };
        let (name, u) = (j.axis.name.clone(), self.u);
        let (color, d) = (axis_color(&name), dir(&name));
        let (lo, hi) = (d * (j.sign * j.axis.min), d * (j.sign * j.axis.max));
        let guide = self.node(parent, ID);
        if lo.dist(hi) > 1e-3 { self.flat(guide, rod_mesh(0.55 * u, lo, hi, 0.55 * u, 12), color, 0.8); }
        let away = perpendicular(d, Vec3::Z);
        for (p, text) in [(lo, format!("min {}", f1(j.axis.min))), (hi, format!("max {}", f1(j.axis.max)))] {
            let s = 1.1 * u;
            self.flat(guide, box_mesh([p.x - s, p.y - s, p.z - s], [p.x + s, p.y + s, p.z + s]), if j.axis.max > j.axis.min { color } else { RED }, 1.0);
            self.label(guide, text, color, p + away * (8.0 * u), 13.0, Some(&name));
        }
        self.nodes[pivot].motion = Motion::Slide(d * j.sign);
        self.nodes[pivot].joint = name.clone();
        // Cursore sulla guida (si muove col corpo) e freccia del verso fisico di +asse.
        let cursor = self.node(pivot, ID);
        self.flat(cursor, sphere_mesh(1.5 * u), color, 1.0);
        let plus = d * j.sign;
        let marker = self.node(pivot, ID);
        self.arrow(marker, plus, 10.0 * u, color, 3.0 * u, 2.2 * u);
        self.label(marker, format!("+{name}"), color, plus * (15.0 * u), 13.0, Some(&name));
        self.title(marker, &j, color, (if plus.z.abs() > 0.9 { Vec3::X } else { Vec3::Z }) * (-5.0 * u));
        self.places.insert(pivot, [guide, cursor, marker]);
        self.place(pivot, rail, tag);
        pivot
    }
    /// Sposta guida (`rail`, nel padre) e freccia e nome (`tag`, nel corpo) di un giunto lineare già creato.
    fn place(&mut self, pivot: usize, rail: Vec3, tag: Vec3) {
        if let Some([guide, cursor, marker]) = self.places.get(&pivot).copied() {
            self.nodes[guide].local = Xf::at(rail);
            self.nodes[cursor].local = Xf::at(rail);
            self.nodes[marker].local = Xf::at(tag);
        }
    }
    /// Giunto rotativo attorno all'asse per `at`: arco dei limiti (anello se continuo) nel padre, lancetta sul figlio.
    fn hinge(&mut self, parent: usize, j: Option<Joint>, at: Vec3, r: f64, pref: Vec3, shift: Vec3) -> usize {
        let pivot = self.node(parent, Xf::at(at));
        let Some(j) = j else { return pivot };
        let (name, u) = (j.axis.name.clone(), self.u);
        let (color, d) = (axis_color(&name), dir(&name));
        let p0 = perpendicular(d, pref);
        let (cont, valid) = (continuous(&j), j.axis.max > j.axis.min);
        let rot = Xf::basis(p0, d.cross(p0), d);
        let frame = self.node(parent, Xf { t: at + shift, ..rot });
        let from = if cont { 0.0 } else { (j.sign * j.axis.min).min(j.sign * j.axis.max) * DEG };
        let arc = if cont { TAU } else { TAU.min((j.axis.max - j.axis.min).abs() * DEG) };
        if arc > 1e-3 { self.flat(frame, torus_mesh(r, 0.55 * u, from, arc), color, 0.8); }
        self.flat(frame, rod_mesh(0.3 * u, v(0.0, 0.0, -1.3 * r), v(0.0, 0.0, 1.3 * r), 0.3 * u, 8), color, 0.45);
        let at2 = |deg: f64| v((j.sign * deg * DEG).cos() * r, (j.sign * deg * DEG).sin() * r, 0.0);
        if cont {
            self.label(frame, tr("continuo").into(), color, v(0.0, -r - 5.0 * u, 0.0), 13.0, Some(&name));
        } else {
            for (deg, text) in [(j.axis.min, format!("min {}°", f1(j.axis.min))), (j.axis.max, format!("max {}°", f1(j.axis.max)))] {
                let (p, s) = (at2(deg), 1.1 * u);
                self.flat(frame, box_mesh([p.x - s, p.y - s, -s], [p.x + s, p.y + s, s]), if valid { color } else { RED }, 1.0);
                self.label(frame, text, color, p * (1.0 + 10.0 * u / r), 13.0, Some(&name));
            }
        }
        // Lancetta dall'asse all'arco con la punta orientata come +asse (verso fisico).
        let needle = self.node(pivot, Xf { t: shift, ..rot });
        self.flat(needle, rod_mesh(0.5 * u, Vec3::ZERO, v(r, 0.0, 0.0), 0.5 * u, 8), color, 1.0);
        let tip = v(r, j.sign * 1.8 * u, 0.0);
        self.flat(needle, rod_mesh(1.8 * u, tip - Vec3::Y * (j.sign * 2.25 * u), tip + Vec3::Y * (j.sign * 2.25 * u), 0.0, 16), color, 1.0);
        self.label(needle, format!("+{name}"), color, v(r * 0.5, j.sign * 5.0 * u, 0.0), 13.0, Some(&name));
        self.nodes[pivot].motion = Motion::Turn(d * j.sign);
        self.nodes[pivot].joint = name.clone();
        self.title(frame, &j, color, v(0.0, 0.0, r * 0.35 + 6.0 * u));
        pivot
    }

    // ------------------------------------------------------------------ testa e mandrino

    /// Naso, portautensile e utensile dal punto `nose` verso −Z.
    fn spindle_tip(&mut self, parent: usize, nose: Vec3) {
        let (rn, steel, tool) = (self.rn, self.c.steel, self.c.tool);
        self.own(None, |b| {
            b.rod(parent, rn, nose + v(0.0, 0.0, 30.0), nose, Some(steel), rn, 48);
            b.rod(parent, rn * 0.72, nose, nose + v(0.0, 0.0, -65.0), Some(steel), 22.0, 40);
            b.rod(parent, 7.0, nose + v(0.0, 0.0, -65.0), nose + v(0.0, 0.0, -125.0), Some(tool), 7.0, 24);
        });
    }
    /// Mandrino e rotativi di testa nel sistema del carro Z (origine = naso a rotativi zero). Restituisce la quota sopra
    /// il naso dove comincia il corpo della testa.
    fn head_assembly(&mut self, head: usize) -> f64 {
        let rot: Vec<Joint> = self.chain.head.iter().filter(|j| is_rotary(j)).cloned().collect();
        let tilt = rot.iter().find(|j| j.axis.name != "C").cloned();
        let spin = rot.iter().find(|j| j.axis.name == "C").cloned();
        let rh = self.rh;
        let Some(tilt) = tilt else {
            // Mandrino verticale fisso (eventuale C coassiale della testa: corpo che gira attorno all'asse).
            if let Some(spin) = spin {
                let c = self.center("C");
                let body = self.hinge(head, Some(spin.clone()), v(c.x, c.y, 0.0), rh * 2.2, Vec3::X, v(0.0, 0.0, 330.0));
                self.own(Some(&spin), |b| b.rod(body, rh, v(-c.x, -c.y, 0.0), v(-c.x, -c.y, 320.0), None, rh, 40));
                self.spindle_tip(body, v(-c.x, -c.y, 0.0));
                return 330.0;
            }
            let jz = self.j("Z");
            self.own(jz.as_ref(), |b| b.rod(head, rh, Vec3::ZERO, v(0.0, 0.0, 300.0), None, rh, 40));
            self.spindle_tip(head, Vec3::ZERO);
            return 300.0;
        };
        let p = self.center(&tilt.axis.name);
        let td = dir(&tilt.axis.name);
        let side = perpendicular(td, Vec3::Z).cross(td).normalized().unwrap_or(Vec3::X);
        let (boss, half) = ((rh * 1.25).max(70.0), rh + 45.0);
        if let Some(spin) = spin {
            // Forcella: corpo C sopra, due bracci ai lati del perno, mandrino appeso fra i bracci.
            let c = self.center("C");
            let c_top = p.z + boss + 40.0;
            let c_body = self.hinge(head, Some(spin.clone()), v(c.x, c.y, c_top), rh * 2.4, Vec3::X, v(0.0, 0.0, 230.0));
            let local = |q: Vec3| q - v(c.x, c.y, c_top);
            self.own(Some(&spin), |b| {
                b.rod(c_body, rh * 1.5, Vec3::ZERO, v(0.0, 0.0, 220.0), None, rh * 1.5, 40);
                for s in [-1.0, 1.0] {
                    let arm = local(p + td * (s * (half + 30.0)));
                    let (ex, ey) = (30.0 * td.x.abs() + rh * 0.8 * side.x.abs(), 30.0 * td.y.abs() + rh * 0.8 * side.y.abs());
                    b.block(c_body, [arm.x - ex, arm.y - ey, arm.z - boss * 0.8], [arm.x + ex, arm.y + ey, 0.0], None, true);
                }
            });
            let a_body = self.hinge(c_body, Some(tilt.clone()), local(p), rh * 2.0, -Vec3::Z, td * (half + 90.0));
            self.own(Some(&tilt), |b| {
                b.rod(a_body, rh, -p, v(0.0, 0.0, boss * 0.6), None, rh, 40);
                b.rod(a_body, boss, td * -half, td * half, None, boss, 40);
            });
            self.spindle_tip(a_body, -p);
            return c_top + 230.0;
        }
        // Testa basculante (B): tamburo sul perno, mandrino sotto; il corpo fisso della testa sopra il tamburo.
        let body = self.hinge(head, Some(tilt.clone()), p, rh * 2.1, -Vec3::Z, td * (half + 70.0));
        self.own(Some(&tilt), |b| {
            b.rod(body, rh, -p, Vec3::ZERO, None, rh, 40);
            b.rod(body, boss * 1.15, td * -half, td * half, None, boss * 1.15, 40);
        });
        self.spindle_tip(body, -p);
        let jz = self.j("Z");
        self.own(jz.as_ref(), |b| {
            for s in [-1.0, 1.0] {
                let q = p + td * (s * (half + 25.0));
                let (ex, ey) = (25.0 + rh * side.x.abs(), 25.0 + rh * side.y.abs());
                b.block(head, [q.x - ex, q.y - ey, q.z - boss], [q.x + ex, q.y + ey, p.z + boss * 1.15 + 20.0], None, true);
            }
        });
        p.z + boss * 1.15 + 20.0
    }

    // ------------------------------------------------------------------ tavola, rotativi di tavola e pezzo

    fn part_on(&mut self, parent: usize, cx: f64, cy: f64, z0: f64, z1: f64, w: f64, d: f64) {
        let part = self.c.part;
        self.own(None, |b| b.block(parent, [cx - w / 2.0, cy - d / 2.0, z0.min(z1 - 5.0)], [cx + w / 2.0, cy + d / 2.0, z1], Some(part), false));
    }
    fn t_slots(&mut self, parent: usize, cx: f64, cy: f64, w: f64, d: f64, z: f64) {
        let slot = self.c.slot;
        self.own(None, |b| {
            let n = (d / 110.0).round().clamp(3.0, 9.0) as usize;
            for k in 0..n {
                let y = cy - d / 2.0 + d * (k as f64 + 0.5) / n as f64;
                b.block(parent, [cx - w / 2.0 + 2.0, y - 9.0, z - 4.0], [cx + w / 2.0 - 2.0, y + 9.0, z + 0.5], Some(slot), false);
            }
        });
    }
    fn pr(&self) -> f64 { (self.m.table.x.min(self.m.table.y) / 2.0).max(80.0) }
    /// Piatto rotante attorno a un asse verticale per `at`, con la faccia superiore a `top_z`.
    fn plate(&mut self, parent: usize, j: Option<Joint>, at: Vec3, top_z: f64) -> usize {
        let (pr, u, slot) = (self.pr(), self.u, self.c.slot);
        let p = self.hinge(parent, j.clone(), at, pr + 4.0 * u, Vec3::X, v(0.0, 0.0, top_z - at.z + 2.0 * u));
        let h = top_z - at.z;
        self.own(j.as_ref(), |b| {
            b.rod(p, pr, v(0.0, 0.0, h - 55.0), v(0.0, 0.0, h), None, pr, 72);
            for k in [-1.0, 0.0, 1.0] {
                let o = k * pr * 0.45;
                let w = (pr * pr - o * o).sqrt() * 0.92;
                b.block(p, [-w, o - 9.0, h - 4.0], [w, o + 9.0, h + 0.5], Some(slot), false);
            }
        });
        p
    }
    /// Rotativi di tavola nel sistema della tavola (origine pezzo a G54). Restituisce la quota della faccia della tavola
    /// lineare sotto di essi, il centro in pianta e l'ingombro in X e Y.
    fn table_rotary(&mut self, parent: usize, part_top: f64, default_top: f64) -> Option<[f64; 5]> {
        let m = self.m;
        let g54 = v(m.g54[0], m.g54[1], m.g54[2]);
        let table_rot: Vec<Joint> = self.chain.table.iter().filter(|j| is_rotary(j)).cloned().collect();
        let tilting = table_rot.iter().find(|j| j.axis.name != "C" && !(m.structure == "horizontal" && j.axis.name == "B")).cloned();
        let turning = table_rot.iter().find(|j| Some(&j.axis.name) != tilting.as_ref().map(|t| &t.axis.name)).cloned();
        let (pr, steel, part, cover) = (self.pr(), self.c.steel, self.c.part, self.c.cover);
        if table_rot.is_empty() {
            self.part_on(parent, g54.x, g54.y, default_top, part_top, (m.table.x * 0.35).min(320.0), (m.table.y * 0.45).min(220.0));
            return None;
        }
        let Some(tilting) = tilting else {
            // Solo tavola rotante C: basamento fisso sulla tavola, piatto sopra.
            let turning = turning?;
            let c = g54 + self.center(&turning.axis.name);
            let (plate_top, table_top) = (part_top - 60.0, part_top - 60.0 - 55.0 - 130.0);
            self.own(None, |b| b.rod(parent, pr * 0.85, v(c.x, c.y, table_top), v(c.x, c.y, plate_top - 55.0), Some(cover), pr * 0.85, 64));
            let p = self.plate(parent, Some(turning), v(c.x, c.y, plate_top), plate_top);
            self.part_on(p, 0.0, 0.0, 0.0, part_top - plate_top, pr * 0.9, pr * 0.65);
            return Some([table_top, c.x, c.y, (pr * 2.4).max(m.table.x), (pr * 2.4).max(m.table.y)]);
        };
        let name = tilting.axis.name.clone();
        let td = dir(&name);
        let cross = Vec3::Z.cross(td).normalized().unwrap_or(Vec3::X);
        let pp = g54 + self.center(&name);
        let along = |q: Vec3, s: f64| q + td * s;
        let box_around = |b: &mut Self, par: usize, c: Vec3, a: f64, w: f64, z0: f64, z1: f64| {
            let (ex, ey) = (a * td.x.abs() + w * cross.x.abs(), a * td.y.abs() + w * cross.y.abs());
            b.block(par, [c.x - ex, c.y - ey, z0], [c.x + ex, c.y + ey, z1], None, true);
        };
        let along_x = td.x.abs() > 0.5;
        // Ingombro in pianta: `len` lungo l'asse basculante, `wid` attraverso.
        let extent = |len: f64, wid: f64| if along_x { (len, wid) } else { (wid, len) };
        let Some(turning) = turning else {
            // Divisore: testa motrice, autocentrante e contropunta; il pezzo è una barra lungo l'asse.
            let l = (m.table.x.max(m.table.y) * 0.62).min(900.0);
            let table_top = pp.z - 170f64.max(pr * 0.7);
            self.own(None, |b| {
                box_around(b, parent, along(pp, -l / 2.0 + 70.0), 75.0, 140.0, table_top, pp.z + 140.0);
                box_around(b, parent, along(pp, l / 2.0 - 50.0), 55.0, 80.0, table_top, pp.z + 40.0);
                b.rod(parent, 22.0, along(pp, l / 2.0 - 105.0), along(pp, l / 2.0 - 170.0), Some(steel), 4.0, 24);
            });
            let chuck = self.hinge(parent, Some(tilting.clone()), pp, 150.0, Vec3::Z, td * (-l / 2.0 + 120.0));
            self.own(Some(&tilting), |b| b.rod(chuck, 115.0, td * (-l / 2.0 + 145.0), td * (-l / 2.0 + 205.0), None, 115.0, 48));
            self.own(None, |b| b.rod(chuck, 45.0, td * (-l / 2.0 + 205.0), td * (l / 2.0 - 170.0), Some(part), 45.0, 40));
            // Il divisore sta su una tavola normale, con cave a T.
            let (ex, ey) = extent((l + 160.0).max(if along_x { m.table.x } else { m.table.y }), 420f64.max(if along_x { m.table.y } else { m.table.x }));
            return Some([table_top, pp.x, pp.y, ex, ey]);
        };
        // Culla (A o B) con piatto rotante C: perni sull'asse, fianchi e trave sotto il piatto.
        let q = g54 + self.center(&turning.axis.name);
        let plate_top = part_top - 60.0;
        let rot_bottom = plate_top - 55.0 - 120.0;
        let beam_bottom = rot_bottom - 70.0;
        let s = pr + 70.0;
        // Spazio sotto la culla perché ruoti senza toccare la tavola.
        let reach = (s + 40.0).hypot(pp.z - beam_bottom) + 30.0;
        let table_top = beam_bottom.min(pp.z - reach.min(pr.hypot(pp.z - beam_bottom) + 40.0)) - 40.0;
        self.own(None, |b| for k in [-1.0, 1.0] { box_around(b, parent, along(pp, k * (s + 95.0)), 55.0, 150.0, table_top, pp.z + 150.0); });
        let cradle = self.hinge(parent, Some(tilting.clone()), pp, (pr * 0.55).max(120.0), Vec3::Z, td * (s + 175.0));
        let rel = q - pp;
        let rod_color = lerp(cover, rgb(axis_color(&name)), 0.32);
        self.own(Some(&tilting), |b| {
            box_around(b, cradle, Vec3::ZERO, s + 40.0, pr * 0.95, beam_bottom - pp.z, rot_bottom - pp.z);
            for k in [-1.0, 1.0] { box_around(b, cradle, td * (k * (s + 10.0)), 30.0, pr * 0.55, beam_bottom - pp.z, 90.0); }
            for k in [-1.0, 1.0] { b.rod(cradle, 70.0, td * (k * (s + 40.0)), td * (k * (s + 150.0)), None, 70.0, 40); }
            b.rod(cradle, pr * 0.8, v(rel.x, rel.y, rot_bottom - pp.z), v(rel.x, rel.y, plate_top - 55.0 - pp.z), Some(rod_color), pr * 0.8, 64);
        });
        let p = self.plate(cradle, Some(turning), v(rel.x, rel.y, plate_top - pp.z), plate_top - pp.z);
        self.part_on(p, 0.0, 0.0, 0.0, part_top - plate_top, pr * 0.9, pr * 0.65);
        let (ex, ey) = extent(2.0 * (s + 170.0), (2.0 * pr + 140.0).max(420.0));
        Some([table_top, pp.x, pp.y, ex, ey])
    }

    // ------------------------------------------------------------------ strutture

    /// Tornio, come i torni 3D di base: mandrino lungo X del mondo con l'autocentrante a sinistra e la slitta X verso il
    /// davanti (bancale piano) o in alto e indietro a 45° (inclinato); verticale con la piattaforma in basso e lo
    /// slittone dall'alto. Nel sistema della macchina (`top`) la punta a riposo è l'origine, l'asse del mandrino passa
    /// per X = G54 X e la faccia delle griffe è a Z = G54 Z, come nel `macchina.tmm`. Corpi in misura con l'autocentrante.
    fn lathe(&mut self, top: usize, g: usize) {
        let m = self.m;
        let ch = m.chuck.unwrap_or(Chuck { jaws: 3, diameter: 250.0, height: 50.0 });
        let (r, h) = ((ch.diameter / 2.0).max(40.0), ch.height.max(10.0));
        let (gx, gz) = (m.g54[0], m.g54[2]);
        let ((xmin, xmax), (zmin, zmax)) = (self.lin("X"), self.lin("Z"));
        let (jx, jz) = (self.j("X"), self.j("Z"));
        let (u, steel, tool, part, cover, slot) = (self.u, self.c.steel, self.c.tool, self.c.part, self.c.cover, self.c.slot);
        let vertical = m.structure == "lathe-vertical";
        let (xw, zw) = match m.structure.as_str() {
            "lathe-vertical" => (Vec3::X, Vec3::Z),
            "lathe-flat" => (-Vec3::Y, Vec3::X),
            _ => (v(0.0, FRAC_1_SQRT_2, FRAC_1_SQRT_2), Vec3::X),
        };
        let frame = Xf::basis(xw, zw.cross(xw), zw);
        self.nodes[top].local = frame;
        // Autocentrante, griffe (quelle della simulazione) e pezzo sull'asse.
        let back = gz - h - if vertical { 0.35 } else { 0.45 } * 2.0 * r;
        let rp = (0.3 * r).max(12.0);
        self.own(None, |b| {
            b.rod(g, r, v(gx, 0.0, back), v(gx, 0.0, gz - h), Some(steel), r, 64);
            for jaw in crate::jaws::standard(Chuck { diameter: 2.0 * r, height: h, ..ch }, rp, 0.0) {
                b.solid(g, crate::scene::flat_mesh(&jaw.mesh, &|q| [q[0] + gx, q[1], q[2] + gz]), Some(slot));
            }
            b.rod(g, rp, v(gx, 0.0, gz - h), v(gx, 0.0, gz + 1.6 * r), Some(part), rp, 40);
        });
        if vertical {
            // Piattaforma su basamento; sella sulla traversa fra due montanti, slittone verticale con l'utensile verso −Z.
            let rw = (0.3 * r).max(60.0);
            let lt = rw + 40.0;
            let ram = zmax - zmin + 0.6 * r + 300.0;
            let (zs0, zs1) = (zmax + lt + 30.0, zmax + lt + 0.6 * r + 270.0);
            let (cx0, cx1) = (xmin - 1.3 * rw - 80.0, xmax + 1.3 * rw + 80.0);
            let table = back - 0.5 * r;
            let floor = table - 0.5 * r - 200.0;
            self.own(None, |b| {
                b.rod(g, 1.15 * r, v(gx, 0.0, table), v(gx, 0.0, back), Some(cover), 1.15 * r, 64);
                b.block(g, [(gx - 1.6 * r).min(cx0 - 260.0), -1.6 * r, floor], [(gx + 1.6 * r).max(cx1 + 260.0), rw + 440.0, table], None, true);
                b.block(g, [cx0 - 220.0, rw + 110.0, table], [cx0, rw + 400.0, zs1 + 80.0], None, true);
                b.block(g, [cx1, rw + 110.0, table], [cx1 + 220.0, rw + 400.0, zs1 + 80.0], None, true);
                b.block(g, [cx0, rw + 110.0, zs0 + 20.0], [cx1, rw + 300.0, zs1 - 20.0], None, true);
            });
            let saddle = self.slide(g, jx.clone(), Vec3::ZERO, Vec3::ZERO);
            let head = self.slide(saddle, jz.clone(), Vec3::ZERO, Vec3::ZERO);
            self.own(jx.as_ref(), |b| b.block(saddle, [-1.3 * rw, rw, zs0], [1.3 * rw, rw + 110.0, zs1], None, true));
            self.own(jz.as_ref(), |b| {
                b.block(head, [-rw, -rw, lt], [rw, rw, lt + ram], None, true);
                b.block(head, [-0.35 * rw, -0.35 * rw, 0.3 * lt], [0.35 * rw, 0.35 * rw, lt], Some(steel), false);
                b.block(head, [-0.3 * rw, -0.15 * rw, 0.0], [0.0, 0.15 * rw, 0.3 * lt], Some(tool), false);
            });
            self.place(saddle, v(0.0, rw + 110.0 - 2.0 * u, zs0 + 20.0), v(1.3 * rw + 2.0 * u, rw, zs1 - 40.0));
            self.place(head, v(-1.3 * rw - 2.0 * u, rw, zs0 - zmin), v(rw + 2.0 * u, -rw, lt + 40.0));
            return;
        }
        // Torretta a disco con l'asse parallelo al mandrino: l'utensile della stazione in lavoro punta verso −X con la
        // punta nell'origine; slitta X sotto il disco, carro Z sotto la slitta, guide del bancale (lato `k` in Y macchina:
        // verso il basso del mondo).
        let rt = (1.05 * r).max(90.0);
        let (lt, wt) = (0.45 * rt, 0.55 * rt);
        let ct = rt + lt;
        let k = if frame.y.z > 0.0 { -1.0 } else { 1.0 };
        let y = |d: f64| k * (rt + d);
        let (x0, x1) = (xmin + ct - 0.95 * rt - 50.0, xmax + ct + 0.95 * rt + 50.0);
        let carriage = self.slide(g, jz.clone(), Vec3::ZERO, Vec3::ZERO);
        let slide = self.slide(carriage, jx.clone(), Vec3::ZERO, Vec3::ZERO);
        self.own(jz.as_ref(), |b| b.block(carriage, [x0, y(85.0), -0.15 * rt], [x1, y(165.0), wt + rt + 60.0], None, true));
        self.own(jx.as_ref(), |b| {
            b.block(slide, [ct - 0.95 * rt, y(15.0), -0.05 * rt], [ct + 0.95 * rt, y(85.0), wt + rt + 20.0], None, true);
            b.block(slide, [ct - 0.75 * rt, -k * 0.75 * rt, wt + 5.0], [ct + 0.75 * rt, y(15.0), wt + rt], None, true);
            b.rod(slide, rt, v(ct, 0.0, 0.0), v(ct, 0.0, wt), None, rt, 48);
        });
        let n = if m.tool_changer.pockets >= 2.0 { m.tool_changer.pockets.round().min(24.0) as u32 } else { 12 };
        for i in 0..n {
            let st = self.node(slide, Xf { t: v(ct, 0.0, 0.0), ..Xf::rot(Vec3::Z, PI + TAU * f64::from(i) / f64::from(n)) });
            self.own(jx.as_ref(), |b| if i == 0 {
                b.block(st, [rt - 10.0, -0.12 * rt, 0.0], [rt + 0.7 * lt, 0.12 * rt, 0.5 * wt], Some(steel), false);
                b.block(st, [rt + 0.7 * lt, -0.1 * rt, 0.0], [rt + lt, 0.1 * rt, 0.25 * wt], Some(tool), false);
            } else {
                b.block(st, [rt - 10.0, -0.12 * rt, 0.15 * wt], [rt + 0.25 * lt, 0.12 * rt, 0.85 * wt], Some(steel), false);
            });
        }
        // Naso del mandrino e testa; bancale nel mondo: basamento in piano e, se inclinato, il cuneo sotto le guide.
        let (hz1, rail) = (back - 50.0, y(185.0));
        let hz0 = hz1 - (1.8 * r).max(350.0);
        let (bx0, bx1) = ((hz0 - 40.0).min(zmin - 0.15 * rt - 60.0), zmax + wt + rt + 140.0);
        let a = frame.dir(v(gx, 0.0, 0.0));
        let ends = [x0 - 40.0, x1 + 40.0].map(|x| frame.dir(v(x, rail, 0.0)));
        let (pf, pb) = if ends[0].y < ends[1].y { (ends[0], ends[1]) } else { (ends[1], ends[0]) };
        let zt = pf.z.min(pb.z);
        let floor = zt - 0.5 * r - 260.0;
        self.own(None, |b| {
            b.rod(g, 0.7 * r, v(gx, 0.0, hz1), v(gx, 0.0, back), Some(steel), 0.7 * r, 48);
            for xr in [x0 + 30.0, x1 - 90.0] { b.block(g, [xr, y(165.0), bx0], [xr + 60.0, rail, bx1], Some(cover), false); }
            // Inclinato: la testa arriva indietro fino al piano delle guide.
            let head_top = a.z + 1.35 * r;
            let head_back = if frame.y.y.abs() > 0.1 { (rail - frame.y.z * head_top) / frame.y.y } else { 0.0 };
            b.block(0, [hz0, a.y - 1.35 * r, zt - 1.0], [hz1, head_back.max(a.y + 1.35 * r), head_top], None, true);
            b.block(0, [bx0, pf.y.min(a.y - 1.35 * r) - 60.0, floor], [bx1, pb.y.max(a.y + 1.35 * r) + 40.0, zt], None, true);
            if pb.z > zt + 1.0 {
                let mut wedge = vec![(pf.y, zt), (pb.y, zt), (pb.y, pb.z)];
                if pf.z > zt + 1.0 { wedge.push((pf.y, pf.z)); }
                b.solid(0, prism_mesh(&wedge, bx0, bx1), None);
            }
        });
        // Guide: Z sullo spigolo del bancale verso l'osservatore, X sul carro sotto la slitta.
        let fx = if frame.x.y < 0.0 { x1 + 2.0 * u } else { x0 - 2.0 * u };
        self.place(carriage, v(fx, y(165.0), 0.0), v(fx, y(125.0), -0.15 * rt));
        self.place(slide, v(ct, y(85.0), -0.15 * rt - 2.0 * u), v(ct + 0.95 * rt + 2.0 * u, y(50.0), wt / 2.0));
    }

    fn build(&mut self) {
        let m = self.m;
        let top = self.node(0, ID);
        let g = self.node(top, ID);
        if is_lathe(m) { return self.lathe(top, g); }
        let ((xmin, xmax), (ymin, ymax), (zmin, zmax)) = (self.lin("X"), self.lin("Y"), self.lin("Z"));
        let g54 = v(m.g54[0], m.g54[1], m.g54[2]);
        let (u, rh, size) = (self.u, self.rh, self.size);
        let (jx, jy, jz) = (self.j("X"), self.j("Y"), self.j("Z"));
        let (cover, slot, part) = (self.c.cover, self.c.slot, self.c.part);
        if m.structure == "gantry" || m.structure == "router" {
            // Tavola fissa; il ponte scorre in X sui fianchi, il carro in Y sulla trave, lo slittone in Z.
            let (cx, cy, router) = ((xmin + xmax) / 2.0, (ymin + ymax) / 2.0, m.structure == "router");
            let part_top = g54.z;
            let info = self.table_rotary(g, part_top, part_top - 60.0);
            let table_top = info.map_or(part_top - 60.0, |i| i[0]);
            let (tw, tl) = (m.table.x.max(xmax - xmin), m.table.y.max(ymax - ymin));
            self.own(None, |b| {
                b.block(g, [cx - tw / 2.0, cy - tl / 2.0, table_top - 110.0], [cx + tw / 2.0, cy + tl / 2.0, table_top], None, true);
                b.t_slots(g, cx, cy, tw, tl, table_top);
                b.block(g, [cx - tw / 2.0 + 60.0, cy - tl / 2.0 + 60.0, table_top - 520.0], [cx + tw / 2.0 - 60.0, cy + tl / 2.0 - 60.0, table_top - 110.0], None, true);
            });
            // Il ponte: montanti sui due fianchi, trave lungo Y a lato dello slittone (verso +X).
            let ram_w = rh + 30.0;
            let beam_x0 = ram_w + 110.0;
            let beam_x1 = beam_x0 + 260f64.max(size * 0.12);
            let (y_r0, y_r1) = (ymin.min(cy - tl / 2.0) - 260.0, ymax.max(cy + tl / 2.0) + 260.0);
            let zr = table_top + if router { 120.0 } else { 260.0 };
            self.own(None, |b| for y in [y_r0, y_r1] {
                b.block(g, [xmin.min(cx - tw / 2.0) - 200.0, y - 90.0, table_top - 520.0], [xmax.max(cx + tw / 2.0) + beam_x1 + 160.0, y + 90.0, zr], None, true);
            });
            let bridge = self.slide(g, jx.clone(), Vec3::ZERO, Vec3::ZERO);
            let carriage = self.slide(bridge, jy.clone(), Vec3::ZERO, Vec3::ZERO);
            let ram = self.slide(carriage, jz.clone(), Vec3::ZERO, Vec3::ZERO);
            let top0 = self.head_assembly(ram);
            let (ram_len, zb) = (zmax - zmin + 520.0, zmax + top0 + 300.0);
            self.own(jz.as_ref(), |b| b.block(ram, [-ram_w, -ram_w, top0], [ram_w, ram_w, top0 + ram_len], None, true));
            self.own(jy.as_ref(), |b| b.block(carriage, [ram_w + 5.0, -ram_w - 70.0, zb - 220.0], [beam_x0 - 5.0, ram_w + 70.0, zb + 420.0], None, true));
            self.own(jx.as_ref(), |b| {
                b.block(bridge, [beam_x0, y_r0 - 120.0, zb], [beam_x1, y_r1 + 120.0, zb + 320.0], None, true);
                for y in [y_r0, y_r1] { b.block(bridge, [beam_x0 - 60.0, y - 80.0, zr], [beam_x1 + 60.0, y + 80.0, zb + 1.0], None, true); }
            });
            // Guide: X sul fianco anteriore, Y sulla faccia della trave, Z sul carro accanto allo slittone.
            self.place(bridge, v(0.0, y_r0 - 90.0 - 2.0 * u, zr), v((beam_x0 + beam_x1) / 2.0, y_r0 - 120.0, zb + 320.0 + 4.0 * u));
            self.place(carriage, v(beam_x0 - 2.0 * u, 0.0, zb + 160.0), v(ram_w + 30.0, -ram_w - 70.0 - 2.0 * u, zb + 420.0));
            self.place(ram, v(-ram_w - 3.0 * u, -ram_w, top0 + 160.0), v(-ram_w - 2.0 * u, -ram_w, top0 + 60.0));
        } else if m.structure == "horizontal" {
            // Orizzontale nel sistema macchina: Y in alto, mandrino lungo Z verso −Z. Pallet B davanti, slitta Z,
            // montante X, testa Y.
            self.nodes[top].local = Xf::basis(-Vec3::X, Vec3::Z, Vec3::Y);
            let pp = g54 + self.center("B");
            let (pw, pd, pallet_t) = (m.table.x, m.table.y, 90.0);
            let pallet_top = (g54.y - 150.0).min(ymin + 60.0);
            let base_top = pallet_top - pallet_t - 220.0;
            let part_front = g54.z.max(pp.z - pd * 0.25 + 20.0);
            let part_back = (pp.z - pd * 0.25).min(part_front - 20.0);
            // Montante dietro la corsa Z: la parte posteriore della testa non deve raggiungerlo.
            let z_col = zmax + 900.0;
            self.own(None, |b| {
                b.block(g, [(pp.x - pw * 0.8).min(xmin - 450.0), base_top - 380.0, pp.z - pd * 0.85], [(pp.x + pw * 0.8).max(xmax + 450.0), base_top, z_col + 700.0], None, true);
                let r = pw.min(pd) * 0.42;
                b.rod(g, r, v(pp.x, base_top, pp.z), v(pp.x, pallet_top - pallet_t, pp.z), Some(cover), r, 64);
            });
            let jb = self.j("B");
            let pallet = self.hinge(g, jb.clone(), v(pp.x, 0.0, pp.z), pw.max(pd) * 0.55 + 4.0 * u, Vec3::X, v(0.0, pallet_top + 3.0 * u, 0.0));
            self.own(jb.as_ref(), |b| {
                b.block(pallet, [-pw / 2.0, pallet_top - pallet_t, -pd / 2.0], [pw / 2.0, pallet_top, pd / 2.0], None, true);
                for k in 0..5 {
                    let x = -pw / 2.0 + pw * (f64::from(k) + 0.5) / 5.0;
                    b.block(pallet, [x - 9.0, pallet_top - 4.0, -pd / 2.0 + 2.0], [x + 9.0, pallet_top + 0.5, pd / 2.0 - 2.0], Some(slot), false);
                }
            });
            self.own(None, |b| b.block(pallet, [-pw * 0.25, pallet_top, part_back - pp.z], [pw * 0.25, (g54.y + 100.0).max(pallet_top + 60.0), part_front - pp.z], Some(part), false));
            let sled = self.slide(g, jz.clone(), Vec3::ZERO, Vec3::ZERO);
            let column = self.slide(sled, jx.clone(), Vec3::ZERO, Vec3::ZERO);
            let head = self.slide(column, jy.clone(), Vec3::ZERO, Vec3::ZERO);
            let (head_l, head_b) = (420.0, 400.0);
            self.own(jy.as_ref(), |b| {
                b.rod(head, rh, Vec3::ZERO, v(0.0, 0.0, head_l), None, rh, 40);
                b.block(head, [-260.0, -230.0, head_l], [260.0, 230.0, head_l + head_b], None, true);
            });
            self.spindle_tip(head, Vec3::ZERO);
            // Montante (si muove in X sulla slitta) con la testa sul fronte; slitta in Z sul basamento.
            let (col_z0, col_z1) = (head_l + head_b, head_l + head_b + 500.0);
            self.own(jx.as_ref(), |b| b.block(column, [-320.0, base_top + 150.0, col_z0], [320.0, ymax + 420.0, col_z1], None, true));
            self.own(jz.as_ref(), |b| b.block(sled, [xmin - 420.0, base_top, col_z0 - 60.0], [xmax + 420.0, base_top + 150.0, col_z1 + 60.0], None, true));
            self.place(sled, v(xmax + 420.0 + 2.0 * u, base_top + 75.0, col_z1), v(xmax + 420.0 + 2.0 * u, base_top + 150.0, col_z0));
            self.place(column, v(0.0, base_top + 150.0 + 2.0 * u, col_z0 - 60.0 - 2.0 * u), v(320.0 + 2.0 * u, base_top + 300.0, col_z0));
            self.place(head, v(320.0 + 2.0 * u, 0.0, col_z0 - 2.0 * u), v(260.0 + 2.0 * u, 0.0, head_l + 40.0));
        } else {
            // Verticale: sella in Y e tavola in X sul basamento, testa in Z sul montante posteriore. La tavola è spostata
            // di (−X, −Y): il punto (X, Y) della tavola è sotto il mandrino.
            let part_top = g54.z;
            let sad = self.slide(g, jy.clone(), Vec3::ZERO, Vec3::ZERO);
            let tab = self.slide(sad, jx.clone(), Vec3::ZERO, Vec3::ZERO);
            let cradle = {
                let rot: Vec<&Joint> = self.chain.table.iter().filter(|j| is_rotary(j)).collect();
                rot.iter().any(|j| j.axis.name != "C") && rot.len() > 1
            };
            let info = self.table_rotary(tab, part_top, part_top - 70.0);
            let (tx, ty) = info.map_or((m.table.x, m.table.y), |i| (i[3], i[4]));
            let (tcx, tcy) = info.map_or(((xmin + xmax) / 2.0, (ymin + ymax) / 2.0), |i| (i[1], i[2]));
            let table_top = info.map_or(part_top - 70.0, |i| i[0]);
            let (table_bottom, base_top) = (table_top - 85.0, table_top - 85.0 - 170.0);
            // Sella e basamento centrati sotto la tavola a metà corsa X.
            let (sx, sw, sd) = (tcx - (xmin + xmax) / 2.0, (tx * 0.62).max(480.0), (ty * 1.05).max(420.0));
            self.own(jx.as_ref(), |b| {
                b.block(tab, [tcx - tx / 2.0, tcy - ty / 2.0, table_bottom], [tcx + tx / 2.0, tcy + ty / 2.0, table_top], None, true);
                if !cradle { b.t_slots(tab, tcx, tcy, tx, ty, table_top); }
            });
            self.own(jy.as_ref(), |b| {
                b.block(sad, [sx - sw / 2.0, tcy - sd / 2.0, base_top], [sx + sw / 2.0, tcy + sd / 2.0, table_bottom], None, true);
                for k in [-1.0, 1.0] {
                    b.block(sad, [sx - sw / 2.0 - 20.0, tcy + k * ty * 0.28 - 25.0, table_bottom - 30.0], [sx + sw / 2.0 + 20.0, tcy + k * ty * 0.28 + 25.0, table_bottom], Some(cover), false);
                }
            });
            // Montante dietro la tavola nella posizione più arretrata; testa davanti al montante.
            let y_f = tcy + ty.max(sd) / 2.0 - ymin + 120.0;
            let (col_d, col_w) = (420f64.max(size * 0.3), 520f64.max(rh * 5.0));
            let y_front = tcy - ymax - sd / 2.0 - 80.0;
            let bw = sw.max(tx * 0.7).max(col_w) / 2.0 + 140.0;
            self.own(None, |b| {
                b.block(g, [sx.min(0.0) - bw, y_front, base_top - 420.0], [sx.max(0.0) + bw, y_f + col_d + 40.0, base_top], None, true);
                for k in [-1.0, 1.0] {
                    b.block(g, [sx + k * sw * 0.32 - 28.0, y_front + 30.0, base_top - 1.0], [sx + k * sw * 0.32 + 28.0, y_f - 30.0, base_top + 26.0], Some(cover), false);
                }
            });
            let head = self.slide(g, jz.clone(), Vec3::ZERO, Vec3::ZERO);
            let h0 = self.head_assembly(head);
            let (head_h, hw) = (520f64.max(size * 0.32), (rh + 90.0).max(210.0));
            let rod_color = lerp(cover, rgb(axis_color("Z")), 0.32);
            self.own(jz.as_ref(), |b| {
                b.block(head, [-hw, -rh - 90.0, h0], [hw, y_f + 2.0, h0 + head_h], None, true);
                b.rod(head, rh * 0.95, v(0.0, 0.0, h0 + head_h), v(0.0, 0.0, h0 + head_h + 180.0), Some(rod_color), rh * 0.95, 40);
            });
            self.own(None, |b| b.block(g, [-col_w / 2.0, y_f, base_top], [col_w / 2.0, y_f + col_d, zmax + h0 + head_h + 260.0], None, true));
            // Guide lineari sui corpi giusti: Y sul basamento, X sulla sella, Z sul montante.
            self.place(sad, v(sx.max(0.0) + bw + 2.0 * u, tcy, base_top - 60.0), v(sx + sw / 2.0 + 2.0 * u, tcy, table_bottom - 40.0));
            self.place(tab, v(tcx, tcy - sd / 2.0 - 2.0 * u, table_bottom - 40.0), v(tcx - tx / 2.0 - 2.0 * u, tcy - ty / 2.0, table_top - 20.0));
            self.place(head, v(col_w / 2.0 + 2.0 * u, y_f - 2.0 * u, h0 + head_h * 0.5), v(hw + 2.0 * u, -rh - 90.0, h0 + head_h * 0.6));
        }
    }
}

/// Modello della macchina in scala vera, a pose zero; i corpi si muovono con `Built::world`.
pub fn build(m: &Machine, dark: bool) -> Built {
    let lin = |name: &str| axis(m, name).filter(|a| !a.is_rotary()).map_or(400.0, |a| a.max.max(a.min + 1.0) - a.min);
    let size = [lin("X"), lin("Y"), lin("Z"), m.table.x, m.table.y, 400.0].into_iter().fold(0.0, f64::max);
    let rn = nose(&m.spindle.taper);
    let c = if dark {
        Colors { cast: rgb(0x60666e), cover: rgb(0x454a51), slot: rgb(0x2a2d31), part: rgb(0x4f9a69), steel: rgb(0x8d959d), tool: rgb(0xc5a151) }
    } else {
        Colors { cast: rgb(0xd3d7dc), cover: rgb(0xa9b0b8), slot: rgb(0x6c737b), part: rgb(0x7cc495), steel: rgb(0x9aa3ab), tool: rgb(0xc5a151) }
    };
    let root = Node { parent: 0, local: ID, motion: Motion::Fixed, joint: String::new() };
    let mut b = B { m, chain: machine_chain(m), nodes: vec![root], parts: vec![], labels: vec![], owner: None, places: HashMap::new(), c, size, u: size / 110.0, rn, rh: rn * 1.45 + 18.0 };
    b.build();
    Built { nodes: b.nodes, parts: b.parts, labels: b.labels }
}

/// La macchina della cartella: un nodo per giunto dell'URDF, i corpi con i colori e gli spigoli della simulazione; la
/// carenatura in vetro.
/// shortcut: niente etichette sugli assi e mesh ricopiate a ogni posa (~600k triangoli sulle macchine più ricche); usare i movimenti del
/// renderer come in simulazione se trascinare i cursori diventa lento.
fn build_package(m: &Machine, dark: bool) -> Result<Built, String> {
    let name = m.package.as_deref().ok_or("nessuna cartella")?;
    let dir = crate::store::machine_dir(name);
    let p = tm_nc::package::read_package(&dir, name)?;
    let meshes = crate::scene::load_machine(&p, name)?;
    let xf = |x: &tm_nc::package::Xf| { let c = |j: usize| v(x.r[0][j], x.r[1][j], x.r[2][j]); Xf { x: c(0), y: c(1), z: c(2), t: v(x.t[0], x.t[1], x.t[2]) } };
    let (cast, cover) = if dark { (rgb(0x7d8590), rgb(0x60666e)) } else { (rgb(0xb4bac2), rgb(0xa9b0b8)) };
    // Ogni corpo: il suo nodo e l'asse che lo muove più da vicino (per l'evidenziazione).
    let root = p.urdf.links.iter().map(|(l, _)| l).find(|l| !p.urdf.joints.iter().any(|j| &j.child == *l)).ok_or("URDF senza radice")?;
    // Orizzontale: l'URDF è nel sistema macchina (Y in alto), la vista ha Z in alto, come nel modello a blocchi.
    let up = if m.structure == "horizontal" { Xf::basis(-Vec3::X, Vec3::Z, Vec3::Y) } else { ID };
    let mut nodes = vec![Node { parent: 0, local: up, motion: Motion::Fixed, joint: String::new() }];
    let mut at: HashMap<String, (usize, Option<String>)> = HashMap::from([(root.clone(), (0, None))]);
    let mut todo = vec![root.clone()];
    while let Some(link) = todo.pop() {
        let (parent, owner) = at[&link].clone();
        for j in p.urdf.joints.iter().filter(|j| j.parent == link) {
            let axis = p.axes.iter().find(|a| a.joint == j.name);
            let d = j.axis;
            let motion = match (axis, &j.kind) {
                (Some(a), tm_nc::package::JointKind::Prismatic) => Motion::Slide(v(d[0], d[1], d[2]) * a.sign),
                (Some(a), _) => Motion::Turn(v(d[0], d[1], d[2]) * a.sign),
                (None, _) => Motion::Fixed,
            };
            nodes.push(Node { parent, local: xf(&j.origin), motion, joint: axis.map_or_else(String::new, |a| a.name.clone()) });
            at.insert(j.child.clone(), (nodes.len() - 1, axis.map(|a| a.name.clone()).or_else(|| owner.clone())));
            todo.push(j.child.clone());
        }
    }
    let parts = meshes.links.iter().zip(&meshes.cover).filter_map(|((link, parts, _), &glass)| {
        let (node, owner) = at.get(link)?.clone();
        Some(parts.iter().map(move |(mesh, color)| Part {
            node, mesh: mesh.as_ref().clone(), owner: owner.clone(), opacity: if glass { 0.12 } else { color.map_or(1.0, |c| c[3]) },
            color: color.map_or(if owner.is_none() { cover } else { cast }, |c| Rgb(c[0].mul_add(255.0, 0.5) as u8, c[1].mul_add(255.0, 0.5) as u8, c[2].mul_add(255.0, 0.5) as u8)),
        }))
    }).flatten().collect();
    Ok(Built { nodes, parts, labels: vec![] })
}

impl Built {
    /// Trasformazione nel mondo di ogni nodo alla posa `values` (mm e gradi per nome d'asse).
    fn world(&self, values: &HashMap<String, f64>) -> Vec<Xf> {
        let mut w: Vec<Xf> = Vec::with_capacity(self.nodes.len());
        for (i, n) in self.nodes.iter().enumerate() {
            let value = values.get(&n.joint).copied().unwrap_or(0.0);
            let motion = match n.motion { Motion::Fixed => ID, Motion::Slide(d) => Xf::at(d * value), Motion::Turn(k) => Xf::rot(k, value * DEG) };
            let parent = if i == 0 { ID } else { w[n.parent] };
            w.push(parent.mul(&n.local).mul(&motion));
        }
        w
    }
    fn scene(&self, w: &[Xf], lit: Option<&str>, radius: f64) -> Scene {
        let mut lines = vec![];
        let meshes = self.parts.iter().map(|p| {
            let mut color = p.color;
            if let Some(l) = lit.filter(|l| p.owner.as_deref() == Some(*l)) {
                // Come l'emissivo della prima versione: il colore dell'asse sommato al 30 %.
                let a = rgb(axis_color(l));
                let add = |x: u8, y: u8| (f64::from(x) + f64::from(y) * 0.3).min(255.0) as u8;
                color = Rgb(add(color.0, a.0), add(color.1, a.1), add(color.2, a.2));
            }
            let mesh = transformed(&p.mesh, &w[p.node]);
            lines.extend(mesh.edges.iter().map(|e| crate::scene::edge_line(e.clone(), p.opacity < 0.9)));
            let mut sm = SceneMesh::solid(Arc::new(mesh), color);
            sm.opacity = p.opacity;
            sm
        }).collect();
        Scene { meshes, lines, transparent: true, radius, ..Default::default() }
    }
    fn bounds(&self, w: &[Xf]) -> Bounds {
        let mut b = Bounds::default();
        for p in &self.parts { for q in &p.mesh.positions { b.add(w[p.node].pt(*q)); } }
        b
    }
}

/// Telecamera sul modello a riposo dal davanti a destra (proiezioni dei vertici) e raggio della scena; `pad` è il
/// margine in frazione della semialtezza.
fn framing(built: &Built, joints: &[Joint], aspect: f64, pad: f64) -> (Camera, f64) {
    let home: HashMap<String, f64> = joints.iter().map(|j| (j.axis.name.clone(), home_value(j))).collect();
    let w = built.world(&home);
    let back = v(1.1, -1.5, 1.0).normalized().unwrap_or(Vec3::Z);
    let mut cam = Camera { yaw: (-back.x).atan2(-back.y), pitch: back.z.asin(), roll: 0.0, fov: 0.0, ..Camera::default() };
    let (r, up, bk) = cam.basis();
    let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &built.parts {
        for q in &p.mesh.positions {
            let x = w[p.node].pt(*q);
            let (a, b) = (x.dot(r), x.dot(up));
            lo = [lo[0].min(a), lo[1].min(b)];
            hi = [hi[0].max(a), hi[1].max(b)];
        }
    }
    if !lo[0].is_finite() { (lo, hi) = ([-50.0; 2], [50.0; 2]); }
    let bounds = built.bounds(&w);
    let radius = bounds.diagonal().max(100.0);
    let (fw, fh) = (((hi[0] - lo[0]) / 2.0).max(10.0), ((hi[1] - lo[1]) / 2.0).max(10.0));
    let half = fh.max(fw / aspect) * 1.08 + pad * fh;
    cam.target = r * ((lo[0] + hi[0]) / 2.0) + up * ((lo[1] + hi[1]) / 2.0) + bk * bounds.center().dot(bk);
    // In ortogonale la semialtezza visibile è il 40 % della distanza.
    cam.distance = half / 0.4;
    (cam, radius)
}

/// Il modello della cartella a riposo, `w` × `h` pixel RGBA su fondo trasparente, disegnato dalla GPU fuori schermo.
pub fn package_picture(m: &Machine, dark: bool, w: u32, h: u32) -> Result<Vec<u8>, String> {
    let built = build_package(m, dark)?;
    let chain = machine_chain(m);
    let joints: Vec<Joint> = chain.table.into_iter().chain(chain.head).collect();
    let (cam, radius) = framing(&built, &joints, f64::from(w) / f64::from(h), 0.02);
    let home: HashMap<String, f64> = joints.iter().map(|j| (j.axis.name.clone(), home_value(j))).collect();
    let scene = built.scene(&built.world(&home), None, radius);
    let gpu = solidcraft_viewport_gpu::capture::Capturer::headless(Default::default()).map_err(|e| e.to_string())?;
    gpu.rgba(&scene, &cam, w, h).map_err(|e| e.to_string())
}

/// Frase sul verso fisico del corpo per un comando positivo.
fn motion_text(j: &Joint) -> String {
    let (a, body) = (&j.axis.name, crate::inspector::lower(tr(&j.body)));
    match &j.axis.kind {
        AxisKind::Linear { .. } if j.sign < 0.0 => trf!("+{0}: {1} verso −{0} (l'utensile va verso +{0} sul pezzo)", a, body),
        AxisKind::Linear { .. } => trf!("+{0}: {1} verso +{0}", a, body),
        AxisKind::Rotary { axis, .. } => {
            let around = match a.as_str() { "A" => "X", "B" => "Y", "C" => "Z", _ => axis.as_str() };
            if j.sign < 0.0 { trf!("+{}: {} ruota in senso orario guardando da +{}", a, body, around) } else { trf!("+{}: {} ruota in senso antiorario guardando da +{}", a, body, around) }
        }
    }
}

struct Play { steps: Vec<(String, [f64; 4])>, k: usize, t0: f64 }

/// `MachineKinematics`: vista 3D e cursori degli assi, con il suo stato (posa, asse evidenziato, prova in corso).
pub struct Kinematics {
    view: u64,
    cam: Camera,
    slot: Slot,
    built: Option<Built>,
    shape: String,
    layout: String,
    fit: bool,
    loaded: String,
    radius: f64,
    values: HashMap<String, f64>,
    hover: Option<String>,
    play: Option<Play>,
}

impl Kinematics {
    /// `view`: numero della vista per il renderer, diverso per ogni vista visibile insieme alle altre.
    pub fn new(view: u64) -> Kinematics {
        Kinematics { view, cam: Camera::default(), slot: slot(), built: None, shape: String::new(), layout: String::new(), fit: true, loaded: String::new(), radius: 1000.0, values: HashMap::new(), hover: None, play: None }
    }

    /// Ricostruisce il modello quando cambia ciò che si vede; la camera si reinquadra solo se cambia la disposizione.
    fn prepare(&mut self, m: &Machine, dark: bool) -> Vec<Joint> {
        let layout = serde_json::to_string(&(&m.structure, &m.kinematics, m.axes.iter().map(|a| (&a.name, a.is_rotary())).collect::<Vec<_>>())).unwrap_or_default();
        // Le etichette sono testo già tradotto: con la lingua si rifanno. Il tornio generato si misura anche sull'autocentrante e sulle posizioni della torretta.
        let shape = serde_json::to_string(&(&layout, &m.table, &m.g54, &m.spindle.taper, &m.axes, dark, &m.package, &m.chuck, m.tool_changer.pockets, lang() as u8)).unwrap_or_default();
        let chain = machine_chain(m);
        let all: Vec<Joint> = chain.table.into_iter().chain(chain.head).collect();
        if shape != self.shape {
            // La cartella della macchina se c'è (il modello vero), altrimenti lo schema dai parametri.
            self.built = Some(build_package(m, dark).inspect_err(|e| if m.package.is_some() { eprintln!("Modello della macchina: {e}") }).unwrap_or_else(|_| build(m, dark)));
            self.shape = shape;
            self.loaded.clear();
            if layout != self.layout { self.fit = true; self.layout = layout; }
            self.values = all.iter().map(|j| {
                let (lo, hi) = range(j);
                (j.axis.name.clone(), self.values.get(&j.axis.name).map_or_else(|| home_value(j), |x| x.max(lo).min(lo.max(hi))))
            }).collect();
        }
        all
    }

    fn stop(&mut self) { self.play = None; }
    /// Percorre min → max → riposo per ciascun asse in `list`, uno dopo l'altro.
    fn start(&mut self, list: &[&Joint], now: f64) {
        let steps: Vec<(String, [f64; 4])> = list.iter().filter_map(|j| {
            let ((lo, hi), home) = (range(j), home_value(j));
            (hi > lo).then(|| (j.axis.name.clone(), [home, lo, hi, home]))
        }).collect();
        self.play = (!steps.is_empty()).then_some(Play { steps, k: 0, t0: now });
    }
    fn tick(&mut self, now: f64) {
        let Some(p) = &mut self.play else { return };
        let (name, path) = &p.steps[p.k];
        let t = (now - p.t0) / 1.1;
        let leg = (t.floor().max(0.0) as usize).min(2);
        let u = (t - leg as f64).min(1.0);
        let e = u * u * (3.0 - 2.0 * u);
        self.values.insert(name.clone(), path[leg] + (path[leg + 1] - path[leg]) * e);
        if t >= 3.0 {
            p.k += 1;
            p.t0 = now;
            if p.k >= p.steps.len() { self.play = None; }
        }
    }
    fn playing(&self) -> Option<&str> { self.play.as_ref().map(|p| p.steps[p.k].0.as_str()) }

    /// Inquadra il modello a riposo dal davanti a destra, sulle proiezioni dei vertici.
    fn reset(&mut self, rect: Rect, joints: &[Joint]) {
        let Some(built) = &self.built else { return };
        (self.cam, self.radius) = framing(built, joints, f64::from(rect.width() / rect.height().max(1.0)), 14.0 / f64::from(rect.height().max(1.0)));
        self.fit = false;
    }

    /// `.mk-view`: il modello, le etichette e i bottoni in alto a destra.
    fn view(&mut self, ui: &mut Ui, cx: &Cx, rect: Rect, joints: &[Joint], focus: Option<&str>, gpu: bool) {
        let pal = cx.pal;
        let now = ui.input(|i| i.time);
        if self.play.is_some() {
            self.tick(now);
            ui.ctx().request_repaint();
        }
        ui.painter().rect_filled(rect, 10.0, pal.bg_content);
        if self.fit { self.reset(rect, joints); }
        let r = ui.interact(rect, ui.scope_id().with(("mk-view", self.view)), Sense::click_and_drag());
        orbit_input(&mut self.cam, ui, &r, rect);
        let lit = self.playing().map(str::to_owned).or_else(|| self.hover.clone()).or_else(|| focus.map(str::to_owned));
        let Some(built) = &self.built else { return };
        let w = built.world(&self.values);
        let mut key: Vec<(&String, String)> = self.values.iter().map(|(k, x)| (k, x.to_string())).collect();
        key.sort();
        let key = format!("{key:?}{lit:?}");
        if key != self.loaded {
            load(&mut self.slot, &built.scene(&w, lit.as_deref(), self.radius));
            self.loaded = key;
        }
        if gpu {
            let ppp = ui.ctx().pixels_per_point();
            let f = frame(&self.cam, [rect.width() * ppp, rect.height() * ppp], self.slot.0, self.slot.1.clone(), self.radius);
            ui.painter().add(egui_wgpu::Callback::new_paint_callback(rect, solidcraft_viewport_egui::TileCallback(self.view, f)));
        }
        // Etichette a dimensione fissa sullo schermo, sempre davanti; limiti e verso solo per l'asse evidenziato.
        let p = ui.painter().with_clip_rect(rect.intersect(ui.clip_rect()));
        let bg = if pal.dark { Color32::from_rgba_unmultiplied(30, 31, 34, 224) } else { Color32::from_rgba_unmultiplied(255, 255, 255, 230) };
        for l in &built.labels {
            let shown = match &l.show { Show::Always => true, Show::Lit(n) => lit.as_deref() == Some(n.as_str()), Show::Title(n, mine) => (lit.as_deref() == Some(n.as_str())) == *mine };
            if !shown { continue; }
            let Some((x, y, _)) = self.cam.to_screen(w[l.node].pt(l.pos), f64::from(rect.width()), f64::from(rect.height()), self.radius) else { continue };
            let c = pos2(rect.left() + x as f32, rect.top() + y as f32);
            let f = font(l.px * 13.0 / 22.0, 600);
            let tw = ui::text_width(&p, &l.text, f.clone()) + l.px * 14.0 / 22.0;
            let pill = Rect::from_center_size(c, vec2(tw, l.px));
            p.rect_filled(pill, l.px / 2.0, bg);
            p.text(pill.center(), Align2::CENTER_CENTER, &l.text, f, c32(l.color));
        }
        // Angoli arrotondati: un bordo esterno nel colore del fondo copre gli spigoli del rettangolo.
        ui.painter().rect_stroke(rect, 10.0, Stroke::new(5.0, pal.bg_side), egui::StrokeKind::Outside);
        ui.painter().rect_stroke(rect, 10.0, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Inside);
        // `.mk-tools`
        let fit = Rect::from_min_size(pos2(rect.right() - 6.0 - 28.0, rect.top() + 6.0), vec2(28.0, 26.0));
        if ui::icon_btn(ui, cx, fit, &format!("mk-fit-{}", self.view), "fit", false, true).on_hover_text(tr("Ripristina vista")).clicked() { self.fit = true; }
        let id = ui.scope_id().with(("mk-tools", self.view));
        let mut x = fit.left() - 4.0;
        let playing = self.play.is_some();
        let mut btn = |label: &str, k: u8| {
            let w = ui::text_width(ui.painter(), label, font(12.5, 500)) + 20.0;
            x -= w;
            let r = Rect::from_min_size(pos2(x, rect.top() + 7.0), vec2(w, 24.0));
            x -= 4.0;
            forms::button(ui, cx, r, id.with(k), None, label, Btn::Plain, true).clicked()
        };
        if btn(tr("Riposo##assi"), 0) {
            self.stop();
            self.values = joints.iter().map(|j| (j.axis.name.clone(), home_value(j))).collect();
        }
        if btn(if playing { tr("Ferma##prova") } else { tr("Prova tutti") }, 1) {
            if playing { self.stop() } else { self.start(&joints.iter().collect::<Vec<_>>(), now) }
        }
    }

    /// Altezza di una riga `.mk-row` larga `w`.
    fn row_height(ui: &Ui, j: &Joint, w: f32) -> f32 {
        6.0 + 22.0 + 5.0 + 16.0 + 3.0 + ui::text_height(ui.painter(), &motion_text(j), font(10.5, 400), w - 16.0, 1.35) + 6.0
    }
    fn list_height(ui: &Ui, m: &Machine, w: f32) -> f32 {
        let chain = machine_chain(m);
        let sec = |v: &Vec<Joint>| if v.is_empty() { 0.0 } else { 22.0 + v.iter().map(|j| Self::row_height(ui, j, w)).sum::<f32>() };
        sec(&chain.table) + sec(&chain.head)
    }

    /// `.mk-list`: sezioni pezzo e utensile, una riga per asse. Restituisce la quota sotto l'ultima riga.
    fn rows(&mut self, ui: &mut Ui, cx: &Cx, left: f32, right: f32, mut y: f32, m: &Machine, focus: Option<&str>) -> f32 {
        let pal = cx.pal;
        let chain = machine_chain(m);
        let now = ui.input(|i| i.time);
        let lit = self.playing().map(str::to_owned).or_else(|| self.hover.clone()).or_else(|| focus.map(str::to_owned));
        let mut hover = None;
        for (list, title) in [(&chain.table, tr("Pezzo · tavola")), (&chain.head, if tm_nc::machines::is_lathe(m) { tr("Utensile · torretta") } else { tr("Utensile · testa") })] {
            if list.is_empty() { continue; }
            let p = ui.painter();
            let t = p.text(pos2(left + 8.0, y + 6.0 + 12.0), Align2::LEFT_BOTTOM, title, font(11.0, 600), pal.text2);
            p.text(pos2(t.right() + 6.0, y + 6.0 + 12.0), Align2::LEFT_BOTTOM, tr("dalla base"), font(9.5, 400), pal.text3);
            y += 22.0;
            for j in list {
                let a = &j.axis;
                let h = Self::row_height(ui, j, right - left);
                let row = Rect::from_min_max(pos2(left, y), pos2(right, y + h));
                if ui.rect_contains_pointer(row) { hover = Some(a.name.clone()); }
                let (lo, hi) = range(j);
                let bad = !(a.max > a.min) && !continuous(j);
                let unit = if a.is_rotary() { "°" } else { "mm" };
                let color = c32(axis_color(&a.name));
                let p = ui.painter().clone();
                if lit.as_deref() == Some(a.name.as_str()) { p.rect_filled(row, 8.0, pal.accent_softer); }
                // `.mk-head`: lettera colorata, corpo, corsa e prova.
                let hy = y + 6.0 + 11.0;
                let cw = ui::text_width(&p, &a.name, mono(11.0, 600)).max(10.0) + 8.0;
                let chip = Rect::from_center_size(pos2(left + 8.0 + cw / 2.0, hy), vec2(cw, 15.0));
                p.rect_filled(chip, 4.0, color);
                p.text(chip.center(), Align2::CENTER_CENTER, &a.name, mono(11.0, 600), Color32::WHITE);
                let play_r = Rect::from_min_size(pos2(right - 8.0 - 24.0, hy - 11.0), vec2(24.0, 22.0));
                let range_txt = if continuous(j) { tr("continuo").to_owned() } else { format!("{} … {} {unit}", n(a.min, 3), n(a.max, 3)) };
                let ew = ui::text_width(&p, &range_txt, mono(11.0, 400));
                p.text(pos2(play_r.left() - 6.0, hy), Align2::RIGHT_CENTER, &range_txt, mono(11.0, 400), if bad { c32(RED) } else { pal.text2 });
                text_clip(&p, pos2(chip.right() + 6.0, hy), Align2::LEFT_CENTER, tr(&j.body), font(12.0, 600), pal.text, play_r.left() - 12.0 - ew - chip.right() - 6.0);
                let on = self.playing() == Some(a.name.as_str());
                let tip = if on { tr("Ferma##prova").to_owned() } else { trf!("Prova {}: min → max → riposo", a.name) };
                if ui::icon_btn(ui, cx, play_r, &format!("mk-play-{}-{}", self.view, a.name), if on { "pause" } else { "play" }, false, hi > lo).on_hover_text(tip).clicked() && hi > lo {
                    if on { self.stop() } else { self.start(&[j], now) }
                }
                // `.mk-slider`
                let sy = y + 6.0 + 22.0 + 5.0;
                let value = self.values.get(&a.name).copied().unwrap_or_else(|| home_value(j));
                let vr = Rect::from_min_size(pos2(right - 8.0 - 70.0, sy), vec2(70.0, 16.0));
                p.text(pos2(vr.right(), vr.center().y), Align2::RIGHT_CENTER, format!("{} {unit}", n(value, 1)), mono(11.0, 400), pal.text);
                let sr = Rect::from_min_max(pos2(left + 8.0, sy + 1.0), pos2(vr.left() - 8.0, sy + 15.0));
                let pct = if hi > lo { (value - lo) / (hi - lo) * 100.0 } else { 0.0 };
                let (np, _) = crate::inspector::slider(ui, cx, sr, &format!("mk-{}-{}", self.view, a.name), pct);
                if hi > lo && (np - pct).abs() > 1e-9 {
                    self.stop();
                    let step = if a.is_rotary() { 0.5 } else if hi > lo { (hi - lo) / 400.0 } else { 1.0 };
                    self.values.insert(a.name.clone(), (lo + ((np / 100.0 * (hi - lo)) / step).round() * step).min(hi));
                }
                let msg = if bad { tr("Limiti non validi: il massimo deve superare il minimo").to_owned() } else { motion_text(j) };
                ui::text_wrap(&p, pos2(left + 8.0, sy + 16.0 + 3.0), &msg, font(10.5, 400), if bad { c32(RED) } else { pal.text2 }, right - left - 16.0, 1.35);
                y += h;
            }
        }
        self.hover = hover;
        y
    }

    /// Vista compatta (ispettore della libreria): vista alta 300 e righe sotto, che scorrono con il pannello.
    pub fn compact(&mut self, ui: &mut Ui, cx: &Cx, left: f32, right: f32, y: f32, m: &Machine, gpu: bool) -> f32 {
        let joints = self.prepare(m, cx.pal.dark);
        let rect = Rect::from_min_max(pos2(left, y), pos2(right, y + 300.0));
        self.view(ui, cx, rect, &joints, None, gpu);
        self.rows(ui, cx, left - 4.0, right + 4.0, rect.bottom() + 8.0, m, None)
    }

    /// Vista piena (anteprima dell'editor): la lista prende al più il 48 % e scorre, la vista il resto.
    pub fn full(&mut self, ui: &mut Ui, cx: &Cx, rect: Rect, m: &Machine, focus: Option<&str>, gpu: bool) {
        let joints = self.prepare(m, cx.pal.dark);
        let list_h = Self::list_height(ui, m, rect.width() + 8.0).min(rect.height() * 0.48);
        let view = Rect::from_min_max(rect.min, pos2(rect.right(), (rect.bottom() - list_h - 8.0).max(rect.top() + 240.0)));
        self.view(ui, cx, view, &joints, focus, gpu);
        let list = Rect::from_min_max(pos2(rect.left() - 4.0, view.bottom() + 8.0), pos2(rect.right() + 4.0, rect.bottom()));
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(list).id_salt(("mk-list", self.view)));
        child.set_clip_rect(list.intersect(ui.clip_rect()));
        egui::ScrollArea::vertical().id_salt(("mk-list-scroll", self.view)).auto_shrink([false, false]).show(&mut child, |ui| {
            let top = ui.cursor().top();
            let bottom = self.rows(ui, cx, list.left(), list.right(), top, m, focus);
            ui.allocate_space(vec2(list.width() - 12.0, bottom - top));
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tm_nc::machines::BASE_MACHINES;

    /// Il blocco smussato riempie lo stesso riquadro, con le facce verso fuori.
    #[test]
    fn rounded_box_fills_its_bounds() {
        let (lo, hi) = ([0.0, -10.0, 5.0], [40.0, 10.0, 25.0]);
        let m = rounded_box_mesh(lo, hi, 3.0);
        for i in 0..3 {
            let (min, max) = m.positions.iter().map(|p| [p.x, p.y, p.z][i]).fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
            assert!((min - lo[i]).abs() < 1e-9 && (max - hi[i]).abs() < 1e-9, "asse {i}: {min} {max}");
        }
        let c = v(20.0, 0.0, 15.0);
        for t in &m.triangles {
            let [a, b, d] = t.map(|k| m.positions[k as usize]);
            assert!((b - a).cross(d - a).dot(a - c) > 0.0);
        }
    }

    fn node_of(b: &Built, joint: &str) -> usize { b.nodes.iter().position(|n| n.joint == joint).unwrap() }

    #[test]
    fn table_goes_against_the_command_and_hinges_turn_by_sign() {
        // Verticale: +X muove la tavola verso −X (lato pezzo).
        let m = BASE_MACHINES.iter().find(|m| m.structure == "vertical" && m.kinematics == "3x").unwrap();
        let b = build(m, false);
        let x = node_of(&b, "X");
        let w0 = b.world(&HashMap::new());
        let w1 = b.world(&HashMap::from([("X".to_owned(), 100.0)]));
        let d = w1[x].t - w0[x].t;
        assert!((d.x + 100.0).abs() < 1e-9 && d.y.abs() < 1e-9 && d.z.abs() < 1e-9, "{d:?}");
        // Rotativo: ruota di segno · valore attorno al suo asse.
        let m = BASE_MACHINES.iter().find(|m| m.kinematics == "table-a").unwrap();
        let b = build(m, false);
        let a = node_of(&b, "A");
        let w = b.world(&HashMap::from([("A".to_owned(), 90.0)]));
        let sign = machine_chain(m).table.iter().find(|j| j.axis.name == "A").unwrap().sign;
        let y = w[a].dir(Vec3::Y);
        assert!((y.z - sign).abs() < 1e-9, "{y:?}");
        assert!(!b.parts.is_empty() && !b.labels.is_empty());
    }

    /// Il tornio di base dal suo modello: +X allontana la slitta dall'asse del mandrino (−Y nel mondo dell'URDF), +Z
    /// porta il carro verso la contropunta (+X del mondo). Senza la cartella lo schema di riserva non va in errore.
    #[test]
    fn lathe_slides_follow_its_axes() {
        let m = BASE_MACHINES.iter().find(|m| tm_nc::machines::is_lathe(m)).unwrap();
        assert_eq!(machine_chain(m).head.iter().map(|j| j.axis.name.as_str()).collect::<Vec<_>>(), ["Z", "X"]);
        let b = build_package(m, false).unwrap();
        let w0 = b.world(&HashMap::new());
        let w1 = b.world(&HashMap::from([("X".to_owned(), 10.0), ("Z".to_owned(), 30.0)]));
        let d = w1[node_of(&b, "X")].t - w0[node_of(&b, "X")].t;
        assert!((d.x - 30.0).abs() < 1e-9 && (d.y + 10.0).abs() < 1e-9 && d.z.abs() < 1e-9, "{d:?}");
        let bare = Machine { package: None, ..m.clone() };
        assert!(tm_nc::machine_svg::machine_svg(&bare, 150.0, 96.0, None).starts_with("<svg"));
        // Senza cartella il modello generato muove gli assi come i torni 3D di base: piano come sopra, inclinato con +X
        // in alto e indietro a 45°, verticale con Z in alto. La punta a riposo è sull'origine, il pezzo sull'asse a G54.
        let s = std::f64::consts::FRAC_1_SQRT_2;
        // Il corpo che porta l'utensile: la slitta X sul carro, nel verticale lo slittone Z sulla sella.
        for (structure, tool, want) in [("lathe-flat", "X", v(30.0, -10.0, 0.0)), ("lathe-slant", "X", v(30.0, 10.0 * s, 10.0 * s)), ("lathe-vertical", "Z", v(10.0, 0.0, 30.0))] {
            let b = build(&Machine { structure: structure.into(), ..bare.clone() }, false);
            let (x, w0) = (node_of(&b, tool), b.world(&HashMap::new()));
            let d = b.world(&HashMap::from([("X".to_owned(), 10.0), ("Z".to_owned(), 30.0)]))[x].t - w0[x].t;
            assert!(d.dist(want) < 1e-9, "{structure}: {d:?}");
            // Il primo corpo è l'autocentrante: la sua faccia ha il centro sull'asse, all'altezza delle griffe da G54 Z.
            let face = w0[1].pt(v(bare.g54[0], 0.0, bare.g54[2] - bare.chuck.unwrap().height));
            assert!(b.parts[0].mesh.positions.iter().any(|q| w0[b.parts[0].node].pt(*q).dist(face) < 1e-6), "{structure}: autocentrante fuori asse");
        }
    }
}
