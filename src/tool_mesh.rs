//! I modelli 3D degli utensili: gole a elica, taglienti, inserti e portautensili.
//!
//! Tutto sta dentro la sagoma di rivoluzione che il motore usa per asportare e per gli urti (`tool_profile`, collo,
//! gambo, tratti del portautensile) e la tocca sui taglienti: il pezzo appare tagliato dall'utensile che si vede. Punta
//! nell'origine, asse +Z; il taglio è destro (la punta gira verso −θ) con elica destra (θ cresce con Z).
//!
//! Ogni solido è una pelle (`skin`): righe di punti dalla punta in su, chiuse attorno all'asse. Normali lisce e spigoli
//! vivi si ricavano dagli angoli fra una casella e l'altra.

use cad_mesh::Mesh;
use cad_values::Vec3;
use std::f64::consts::{FRAC_PI_2, PI, TAU};
use tm_nc::tools::{Tool, holder_by_id, is_undercut, neck_of, shank_radius};

/// Il materiale di una parte: colori e finitura li sceglie la vista.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Look { Carbide, Hss, Insert, Steel, Burnished, Screw }
pub struct Part { pub mesh: Mesh, pub look: Look }

const COLS: usize = 48;
/// Caselle al più in un tagliente (due triangoli l'una): con portautensile e inserti restano sotto i 12 000 triangoli.
const MAX_CELLS: usize = 3300;

fn len(v: Vec3) -> f64 { (v.x * v.x + v.y * v.y + v.z * v.z).sqrt() }
fn dot(a: Vec3, b: Vec3) -> f64 { a.x * b.x + a.y * b.y + a.z * b.z }
fn cross(a: Vec3, b: Vec3) -> Vec3 { Vec3::new(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x) }
fn polar(r: f64, a: f64, z: f64) -> Vec3 { Vec3::new(r * a.cos(), r * a.sin(), z) }
fn smooth(t: f64) -> f64 { let t = t.clamp(0.0, 1.0); t * t * (3.0 - 2.0 * t) }

/// Aggiunge triangoli e spigoli di `m` a `into`.
pub(crate) fn add(into: &mut Mesh, m: Mesh) {
    let base = into.positions.len() as u32;
    for t in m.triangle_indices() { into.push_triangle(t.map(|i| i + base), 0); }
    into.positions.extend(m.positions);
    into.normals.extend(m.normals);
    into.edges.extend(m.edges);
}

/// La pelle chiusa fra righe di punti con lo stesso numero di colonne. Due caselle vicine sono lisce se le normali
/// distano meno di `along` gradi (da una riga all'altra) o `around` (da una colonna all'altra); oltre 34° lo spigolo si
/// disegna. Le caselle nulle (poli, righe coincidenti) si saltano. Il verso si corregge da solo dal volume.
fn skin(rows: &[Vec<Vec3>], along: f64, around: f64) -> Mesh {
    let (n, c) = (rows.len().saturating_sub(1), rows.first().map_or(0, Vec::len));
    let mut out = Mesh::default();
    if n == 0 || c < 3 { return out; }
    let at = |i: usize, j: usize| rows[i][j % c];
    let mut cells: Vec<Vec3> = Vec::with_capacity(n * c);
    let mut volume = 0.0;
    for i in 0..n {
        for j in 0..c {
            let (a, b, d, e) = (at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j));
            cells.push(cross(d - a, e - b));
            volume += dot(a, cross(b, d)) + dot(a, cross(d, e));
        }
    }
    let flip = if volume < 0.0 { -1.0 } else { 1.0 };
    let tiny = cells.iter().map(|a| len(*a)).fold(0.0, f64::max) * 1e-9 + 1e-18;
    let unit: Vec<Option<Vec3>> = cells.iter().map(|a| { let l = len(*a); (l > tiny).then(|| *a * (flip / l)) }).collect();
    let cell = |i: usize, j: usize| unit[i * c + j % c];
    // La casella non nulla più vicina lungo la riga o la colonna.
    let up = |i: usize, j: usize, s: isize| { let mut k = i as isize + s; while k >= 0 && (k as usize) < n { if cell(k as usize, j).is_some() { return Some(k as usize); } k += s; } None };
    let side = |i: usize, j: usize, s: usize| (1..c).map(|k| (j + k * s) % c).find(|&k| cell(i, k).is_some());
    let (ca, cr, sharp) = (along.to_radians().cos(), around.to_radians().cos(), 34f64.to_radians().cos());
    let chain = |out: &mut Mesh, a: Vec3, b: Vec3| {
        if len(a - b) < 1e-7 { return; }
        match out.edges.last_mut() { Some(l) if l.last().is_some_and(|e| len(*e - a) < 1e-9) => l.push(b), _ => out.edges.push(vec![a, b]) }
    };
    for i in 0..n {
        for j in 0..c {
            let Some(me) = cell(i, j) else { continue };
            let near = [up(i, j, -1), up(i, j, 1)].map(|k| k.and_then(|k| cell(k, j)).filter(|n| dot(*n, me) > ca));
            let beside = [side(i, j, c - 1), side(i, j, 1)].map(|k| k.filter(|&k| cell(i, k).is_some_and(|n| dot(n, me) > cr)));
            let base = out.positions.len() as u32;
            for (di, dj) in [(0, 0), (0, 1), (1, 1), (1, 0)] {
                let mut sum = me;
                if let Some(n) = near[di] { sum = sum + n; }
                if let Some(k) = beside[dj] {
                    sum = sum + cell(i, k).unwrap();
                    if near[di].is_some() && let Some(n) = up(i, k, if di == 0 { -1 } else { 1 }).and_then(|q| cell(q, k)) && dot(n, me) > ca.min(cr) { sum = sum + n; }
                }
                out.positions.push(at(i + di, j + dj));
                out.normals.push(sum * (1.0 / len(sum).max(1e-12)));
            }
            // La diagonale più corta: sulle eliche segue meglio la superficie.
            let q = [at(i, j), at(i, j + 1), at(i + 1, j + 1), at(i + 1, j)];
            let p = |k: u32| q[k as usize];
            let tris = if len(p(0) - p(2)) <= len(p(1) - p(3)) { [[0, 1, 2], [0, 2, 3]] } else { [[0, 1, 3], [1, 2, 3]] };
            for t in tris {
                if len(cross(p(t[1]) - p(t[0]), p(t[2]) - p(t[0]))) <= tiny { continue; }
                let t = if flip < 0.0 { [t[0], t[2], t[1]] } else { t };
                out.push_triangle(t.map(|k| k + base), 0);
            }
        }
    }
    let hard = |a: Vec3, b: Option<Vec3>| b.is_some_and(|b| dot(a, b) < sharp);
    for i in 0..n { for j in 0..c { if let Some(me) = cell(i, j) && hard(me, up(i, j, 1).and_then(|k| cell(k, j))) { chain(&mut out, at(i + 1, j), at(i + 1, j + 1)); } } }
    for j in 0..c { for i in 0..n { if let Some(me) = cell(i, j) && hard(me, side(i, j, 1).and_then(|k| cell(i, k))) { chain(&mut out, at(i, j + 1), at(i + 1, j + 1)); } } }
    out
}

/// Solido di rivoluzione del profilo (r, z) dalla punta in su, con gli spigoli vivi.
pub(crate) fn turned(profile: &[(f64, f64)]) -> Mesh { revolved(profile, 4.0) }
/// `along`: sotto questi gradi fra due fasce la superficie è continua.
fn revolved(profile: &[(f64, f64)], along: f64) -> Mesh {
    let cols: Vec<f64> = (0..COLS).map(|j| j as f64 * TAU / COLS as f64).collect();
    skin(&profile.iter().map(|&(r, z)| cols.iter().map(|&a| polar(r, a, z)).collect()).collect::<Vec<_>>(), along, 12.0)
}

/// Come `turned`, con `count` cave larghe `width` radianti: ogni riga è (raggio, z, raggio in fondo alla cava).
fn slotted(rows: &[(f64, f64, f64)], count: usize, width: f64, turn: f64) -> Mesh {
    let pitch = TAU / count as f64;
    let steps = if count > 2 { 4 } else { COLS / count };
    let mut cols = vec![];
    for k in 0..count {
        let a = turn + k as f64 * pitch;
        cols.extend([(a, false), (a, true), (a + width / 2.0, true), (a + width, true)]);
        cols.extend((0..steps).map(|i| (a + width + (pitch - width) * i as f64 / steps as f64, false)));
    }
    skin(&rows.iter().map(|&(r, z, d)| cols.iter().map(|&(a, slot)| polar(if slot { d.min(r) } else { r }, a, z)).collect()).collect::<Vec<_>>(), 4.0, 14.0)
}

/// `m` portata nel sistema di origine `o` e assi `ax`, `ay`, `az` (destrorso).
pub(crate) fn placed(mut m: Mesh, o: Vec3, ax: Vec3, ay: Vec3, az: Vec3) -> Mesh {
    let dir = |p: Vec3| ax * p.x + ay * p.y + az * p.z;
    for p in m.positions.iter_mut().chain(m.edges.iter_mut().flatten()) { *p = o + dir(*p); }
    for n in &mut m.normals { *n = dir(*n); }
    m
}

/// Testa di una vite a esagono incassato: raggio `r`, alta `h`, lungo +Z dall'origine.
pub(crate) fn screw(r: f64, h: f64) -> Mesh {
    let ring = |r: f64, z: f64, hex: bool| (0..24).map(|j| { let a = j as f64 * TAU / 24.0; let k = if hex { (PI / 6.0).cos() / ((a + PI / 6.0).rem_euclid(PI / 3.0) - PI / 6.0).cos() } else { 1.0 }; polar(r * k, a, z) }).collect::<Vec<_>>();
    skin(&[ring(0.0, 0.0, false), ring(r, 0.0, false), ring(r, h * 0.8, false), ring(r * 0.9, h, false), ring(r * 0.55, h, true), ring(r * 0.55, h * 0.3, true), ring(0.0, h * 0.3, false)], 4.0, 20.0)
}

/// L'utensile con misure sempre disegnabili: l'editor mostra anche quelle ancora sbagliate (0 denti, tagliente più lungo
/// dell'utensile, campi vuoti). Stessi limiti di `engine_parts`.
pub(crate) fn sane(t: &Tool) -> Tool {
    let mm = |x: f64, lo: f64, hi: f64| if x.is_finite() { x.clamp(lo, hi) } else { lo };
    let mut t = t.clone();
    t.diameter = mm(t.diameter, 0.02, 2000.0);
    let d = t.diameter;
    t.cutting_length = if t.kind == "lollipop" { d } else { mm(t.cutting_length, 0.02, 5000.0) };
    t.stickout = mm(t.stickout, t.cutting_length, 5000.0);
    t.shoulder_length = mm(t.shoulder_length, t.cutting_length, t.stickout);
    t.shank_diameter = mm(t.shank_diameter, 0.02, 2000.0);
    t.overall_length = mm(t.overall_length, t.stickout, 10000.0);
    t.corner_radius = match t.kind.as_str() { "ball-mill" | "lollipop" => d / 2.0, "t-slot" => mm(t.corner_radius, 0.0, (t.cutting_length / 2.0).min(d / 2.0)), "bull-nose" => mm(t.corner_radius, 0.0, (d / 2.0).min(t.cutting_length)), _ => 0.0 };
    t.tip_angle = Some(t.tip_angle.filter(|a| a.is_finite()).unwrap_or(if t.kind == "drill" { 118.0 } else { 90.0 }).clamp(20.0, 175.0));
    if is_undercut(&t.kind) { t.neck_diameter = Some(mm(t.neck_diameter.unwrap_or(d * 0.5), 0.01, d * 0.98)); }
    t.flutes = if t.flutes < 1 { 2 } else { t.flutes.min(100) };
    // Inserto: gli intervalli di `lathe_insert`.
    if let Some(i) = &mut t.insert {
        i.edge = mm(i.edge, 1.0, 100.0);
        i.width = mm(i.width, if t.kind == "grooving" { 0.1 } else { 0.0 }, 30.0);
        i.nose_radius = if i.shape == "R" { i.edge / 2.0 } else { mm(i.nose_radius, 0.0, if t.kind == "grooving" { i.width / 2.0 } else { i.edge / 2.0 }) };
        i.lead = mm(i.lead, 1.0, (180.0 - tm_nc::lathe_tools::insert_angle(&i.shape)).max(1.0));
    }
    t
}

/// Una riga del tagliente. Il punto di una colonna profonda `g` (0 sul tagliente, 1 in fondo alla gola) ha raggio
/// `r`·(1 − `w`·`g`·(1 − nocciolo)), al più `cap`, e quota `z` + `e`·`g`; sulle punte coniche (`cot` > 0) la quota è quella
/// del cono a quel raggio.
#[derive(Clone, Copy)]
struct Row { r: f64, z: f64, w: f64, e: f64, cap: f64, cot: f64 }

/// La sezione di un dente: (angolo in frazioni del passo dal tagliente, profondità). Fianco dietro il tagliente, tallone,
/// gola e petto; il piede del petto sta dietro il tagliente dopo, che così ha l'angolo di spoglia positivo. Con due o tre
/// taglienti il dente pieno è quasi metà del passo: con la gola larga delle altre sembrerebbero un nastro attorcigliato.
/// `carbide`: punte in metallo duro, con il margine largo e la gola più stretta.
fn tooth(kind: &str, teeth: usize, carbide: bool) -> &'static [(f64, f64)] {
    match kind {
        "drill" if carbide => &[(0.0, 0.0), (0.09, 0.0), (0.1, 0.09), (0.30, 0.09), (0.60, 0.09), (0.65, 0.34), (0.70, 0.66), (0.77, 0.9), (0.85, 1.0), (0.94, 0.95), (1.0, 0.72), (1.02, 0.45)],
        "drill" => &[(0.0, 0.0), (0.05, 0.0), (0.056, 0.06), (0.30, 0.06), (0.55, 0.06), (0.60, 0.30), (0.66, 0.62), (0.74, 0.88), (0.83, 1.0), (0.93, 0.98), (1.0, 0.82), (1.03, 0.5)],
        "chamfer-mill" => &[(0.0, 0.0), (0.06, 0.02), (0.2, 0.07), (0.42, 0.16), (0.5, 0.42), (0.58, 0.72), (0.68, 0.93), (0.8, 1.0), (0.92, 0.9), (1.0, 0.6)],
        k if teeth <= 3 && k != "t-slot" => &[(0.0, 0.0), (0.07, 0.015), (0.09, 0.05), (0.24, 0.06), (0.43, 0.09), (0.47, 0.3), (0.53, 0.62), (0.61, 0.88), (0.71, 1.0), (0.83, 0.99), (0.94, 0.82), (1.0, 0.5)],
        _ if teeth > 24 => &[(0.0, 0.0), (0.45, 0.2), (0.72, 1.0), (0.98, 0.9)],
        _ if teeth > 12 => &[(0.0, 0.0), (0.12, 0.04), (0.42, 0.3), (0.62, 0.85), (0.8, 1.0), (0.99, 0.75)],
        _ => &[(0.0, 0.0), (0.07, 0.03), (0.16, 0.09), (0.25, 0.17), (0.29, 0.42), (0.35, 0.65), (0.43, 0.84), (0.54, 0.96), (0.68, 1.0), (0.84, 0.99), (0.96, 0.84), (1.01, 0.5)],
    }
}

/// Le colonne di un dente: la sua sezione spezzata ogni 9° al più, per le frese a uno o due denti.
fn columns(teeth: &[(f64, f64)], n: usize) -> Vec<(f64, f64)> {
    let mut cols: Vec<(f64, f64)> = vec![];
    let step = 9.0 * n as f64 / 360.0;
    for (k, &(a, g)) in teeth.iter().enumerate() {
        let (b, h) = teeth.get(k + 1).copied().unwrap_or((1.0, 0.0));
        let m = ((b - a) / step).ceil().max(1.0) as usize;
        cols.extend((0..m).map(|i| { let t = i as f64 / m as f64; (a + (b - a) * t, g + (h - g) * t) }));
    }
    cols
}

/// Testa tagliente con `n` gole di sezione `teeth`: elica di `rate` radianti al mm, nocciolo `core` (frazione del raggio).
fn fluted(rows: &[Row], teeth: &[(f64, f64)], n: usize, core: f64, rate: f64) -> Mesh {
    let pitch = TAU / n as f64;
    let cols = columns(teeth, n);
    let point = |q: &Row, a: f64, g: f64| {
        let r = (q.r * (1.0 - q.w * g * (1.0 - core))).min(q.cap);
        let z = if q.cot > 0.0 { r * q.cot } else { q.z + q.e * g };
        polar(r, a * pitch + z * rate, z)
    };
    // Il piede del petto, dietro il tagliente dopo, ci torna sopra dove la gola sfuma: se no la pelle si ripiega sul dente.
    let foot = |a: f64, w: f64| if a > 1.0 { 1.0 + (a - 1.0) * w } else { a };
    let mut out = skin(&rows.iter().map(|q| (0..n).flat_map(|k| cols.iter().map(move |&(a, g)| (a, k as f64, g))).map(|(a, k, g)| point(q, k + foot(a, q.w), g)).collect()).collect::<Vec<_>>(), 26.0, 34.0);
    // Dove le gole sfumano lo spigolo va e viene, e le pieghe sul fondo affiorano a tratti: sarebbero solo sporco.
    let top = rows.iter().map(|q| q.r).fold(0.0, f64::max);
    out.edges.retain(|e| { let m = e[e.len() / 2]; (m.z < top || m.x.hypot(m.y) > (core + 0.2) * top) && e.windows(2).map(|w| len(w[1] - w[0])).sum::<f64>() > 0.9 * top });
    out
}

/// Punta in metallo duro (dall'angolo: le HSS si affilano a 118-130°).
fn carbide_drill(t: &Tool) -> bool { t.kind == "drill" && t.tip_angle.is_some_and(|a| a >= 135.0) }

/// Il tagliente delle frese e delle punte e, a parte perché non è rivestito, il collo su cui le gole finiscono.
fn cutter(t: &Tool) -> (Mesh, Mesh) {
    let (r, cut, n) = (t.diameter / 2.0, t.cutting_length, if t.kind == "drill" { t.flutes.clamp(1, 4) } else { t.flutes.min(26) } as usize);
    // shortcut: oltre 26 denti se ne disegnano 26, per restare nei triangoli; da togliere se servono frese a disco vere.
    let (rn, _) = neck_of(t);
    let rn = rn.max(0.005);
    let teeth = tooth(&t.kind, n, carbide_drill(t));
    let core = match t.kind.as_str() {
        "drill" => if carbide_drill(t) { 0.36 } else { 0.24 },
        "chamfer-mill" => 0.5,
        "lollipop" => 0.7,
        "t-slot" => (rn / r + 0.12).clamp(0.72, 0.95),
        k => (0.36 + 0.07 * n as f64).clamp(if k == "ball-mill" { 0.68 } else { 0.6 }, 0.86),
    };
    let helix: f64 = match t.kind.as_str() { "drill" => 30.0, "chamfer-mill" => 0.0, "t-slot" => 8.0, "lollipop" => 18.0, "ball-mill" => 32.0, _ => 36.0 };
    let base = Row { r: 0.0, z: 0.0, w: 1.0, e: 0.0, cap: f64::INFINITY, cot: 0.0 };
    let mut rows = vec![base];
    if t.kind == "lollipop" {
        // La sfera intera: le gole si chiudono prima di arrivare al collo.
        let neck = PI - (rn / r).min(1.0).asin();
        for k in 1..24 {
            let a = PI * k as f64 / 24.0;
            let w = a.sin().max(0.0) * (1.0 - smooth((a - 0.62 * neck) / (0.36 * neck)));
            rows.push(Row { r: r * a.sin(), z: r - r * a.cos(), w, e: if a < FRAC_PI_2 { 0.15 * r * a.sin() * a.cos() } else { 0.0 }, ..base });
        }
        rows.push(Row { z: 2.0 * r, w: 0.0, ..base });
        return (fluted(&rows, teeth, n, core, helix.to_radians().tan() / r), Mesh::default());
    }
    if t.kind == "t-slot" {
        // Il disco: denti sul bordo, scarichi sotto e sopra, raccordi agli angoli.
        let (cr, bore) = (t.corner_radius, (rn * 1.08).min(0.9 * r).min(r - t.corner_radius));
        let e = 0.14 * cut;
        let mut half = vec![(bore, 0.0, 0.0, 0.0), ((bore + r - cr) / 2.0, 0.0, 0.7, 0.5)];
        let m = if cr > 1e-6 { 5 } else { 0 };
        half.extend((0..=m).map(|k| { let a = if m == 0 { 0.0 } else { FRAC_PI_2 * k as f64 / m as f64 }; (r - cr + cr * a.sin(), cr - cr * a.cos(), 1.0, 1.0) }));
        rows.extend(half.iter().map(|&(r, z, w, k)| Row { r, z, w, e: e * k, ..base }));
        rows.push(Row { r, z: cut / 2.0, ..base });
        rows.extend(half.iter().rev().map(|&(r, z, w, k)| Row { r, z: cut - z, w, e: -e * k, ..base }));
        rows.push(Row { z: cut, w: 0.0, ..base });
        rows[0].w = 0.0;
        return (fluted(&rows, teeth, n, core, helix.to_radians().tan() / r), Mesh::default());
    }
    // Testa: dalla punta al raggio pieno.
    let gash = 0.3 * r.min(cut);
    let (mut zh, mut eh) = match t.kind.as_str() {
        "ball-mill" => {
            // Le gole si chiudono verso il polo: più di metà della calotta segue la sfera, e i taglienti arrivano al centro.
            for k in 1..=14 {
                let a = FRAC_PI_2 * k as f64 / 14.0;
                rows.push(Row { r: r * a.sin(), z: r * (1.0 - a.cos()), w: a.sin().powi(2), e: 0.4 * gash * a.sin() * a.cos(), ..base });
            }
            (r, 0.0)
        }
        "chamfer-mill" => {
            // Le gole tagliano anche il cono, così i suoi taglienti si leggono.
            let zh = cut.min(r / (t.tip_angle.unwrap_or(90.0).to_radians() / 2.0).tan());
            rows.extend([0.08, 0.25, 0.45, 0.65, 0.85, 1.0].map(|k| Row { r: r * k, z: zh * k, w: 0.2 + 0.8 * k, ..base }));
            (zh, 0.0)
        }
        "drill" => {
            let zh = cut.min(r / (t.tip_angle.unwrap_or(90.0).to_radians() / 2.0).tan());
            rows.extend([0.08, 0.25, 0.5, 0.75, 1.0].map(|k| Row { r: r * k, z: zh * k, cot: zh / r, ..base }));
            (zh, 0.0)
        }
        _ => {
            let cr = t.corner_radius;
            // Il fondo rialzato delle gole resta sotto la fine del tagliente.
            let gash = gash.min(cut - cr);
            rows.extend([0.06, 0.2, 0.45, 0.72].map(|k: f64| Row { r: (r - cr) * k, e: gash * k.sqrt(), ..base }).into_iter().filter(|q| q.r > 1e-9));
            let m = if cr > 1e-6 { 6 } else { 0 };
            rows.extend((0..=m).map(|k| { let a = if m == 0 { 0.0 } else { FRAC_PI_2 * k as f64 / m as f64 }; Row { r: r - cr + cr * a.sin(), z: cr - cr * a.cos(), e: gash, ..base } }));
            (cr, gash)
        }
    };
    // Sfera più lunga del tagliente dichiarato: si ferma lì.
    if zh > cut { rows.retain(|q| q.z < cut); let last = rows.last().copied().unwrap_or(base); rows.push(Row { r: (r * r - (r - cut) * (r - cut)).max(0.0).sqrt(), z: cut, w: last.w.max(0.1), e: 0.0, ..base }); zh = cut; eh = 0.0; }
    let (last_w, rtop) = (rows.last().map_or(0.0, |q| q.w), rows.last().map_or(r, |q| q.r));
    // In cima il dente rientra verso il collo con uno smusso curvo, dentro il tagliente dichiarato.
    let taper = (0.2 * r).max(rtop - rn).min(0.35 * (cut - zh));
    // Fianco: le gole continuano sul collo e sfumano; senza un collo abbastanza lungo sfumano prima. Negli smussatori con un
    // tratto cilindrico finiscono lì.
    let own = t.kind == "chamfer-mill" && cut - zh > 0.4 * r;
    let neck = t.shoulder_length - cut;
    let fade = if own { cut - zh - taper } else { (0.75 * t.diameter).min(0.45 * (cut - zh) + neck) };
    let end = if own { cut - taper } else { (cut + neck).min(cut + fade) };
    let start = (end - fade).max(zh);
    let cells = cut + fade;
    // Righe per il fianco: quelle che restano dopo le 14 della testa.
    let budget = (MAX_CELLS / (n * columns(teeth, n).len())).saturating_sub(14).clamp(8, 150) as f64;
    // L'elica vera, meno di quanto le righe possono seguire sulle frese lunghissime e sottili.
    let rate = (helix.to_radians().tan() / r).min(budget * 13f64.to_radians() / cells);
    let step = (9f64.to_radians() / rate).min(if own { 0.1 } else { 0.5 } * r).max(cells / budget);
    let blend = (0.9 * r).min(0.6 * (cut - zh)).max(1e-9);
    let depth = |z: f64| last_w * (1.0 - smooth((z - start) / (end - start).max(1e-9)));
    let wall = |z: f64, cap: f64| Row { r: rtop, z, w: depth(z), e: (eh * (1.0 - (z - zh) / blend)).min(cut - z).max(0.0), cap, cot: 0.0 };
    if cut - zh > 1e-9 {
        let m = ((cut - taper - zh) / step).ceil().max(1.0) as usize;
        rows.extend((1..=m).map(|k| wall(zh + (cut - taper - zh) * k as f64 / m as f64, f64::INFINITY)));
        rows.extend([0.4, 0.75, 1.0].map(|k: f64| wall(cut - taper * (1.0 - k), rtop - (rtop - rn).max(0.0) * k * k)));
    }
    rows.push(Row { z: cut, w: 0.0, ..base });
    let head = fluted(&rows, teeth, n, core, rate);
    if neck <= 0.01 { return (head, Mesh::default()); }
    let mut rows = vec![Row { z: cut, w: 0.0, ..base }, wall(cut, rn)];
    if end > cut { let m = ((end - cut) / step).ceil().clamp(1.0, 24.0) as usize; rows.extend((1..=m).map(|k| wall(cut + (end - cut) * k as f64 / m as f64, rn))); }
    if cut + neck - end.max(cut) > 1e-6 { rows.push(wall(cut + neck, rn)); }
    rows.push(Row { z: cut + neck, w: 0.0, ..base });
    (head, fluted(&rows, teeth, n, core, rate))
}

/// Fresa a spianare: corpo con le tasche e la vite centrale, un inserto quadro per dente con la sua vite. Il corpo sta nel
/// disco alto quanto il tagliente, che è tutto ciò che il motore conosce sopra gli inserti.
fn face_mill(t: &Tool) -> Vec<Part> {
    let (r, cut, n) = (t.diameter / 2.0, t.cutting_length, t.flutes.clamp(1, 24) as usize);
    let s = (0.92 * cut).min(0.5 * r).min(0.55 * TAU * r / n as f64);
    let (th, pitch) = (0.27 * s, TAU / n as f64);
    let (rb, z0, turn) = (r - 0.1 * s, 0.1 * s, th / r / pitch);
    let core = ((r - 1.12 * s) / rb).clamp(0.3, 0.95);
    let teeth = [(0.0, 0.0), (0.02, 0.0), (0.42 - turn, 0.0), (0.46 - turn, 0.25), (0.52 - turn, 0.8), (0.60 - turn, 1.0), (0.8, 1.0), (0.998, 1.0)];
    let (bore, deep) = (0.3 * r, z0 + 0.35 * cut);
    let base = Row { r: 0.0, z: deep, w: 0.0, e: 0.0, cap: f64::INFINITY, cot: 0.0 };
    let c = 0.08 * cut;
    // Sopra gli inserti il corpo sale a cono verso il mozzo.
    let top = (0.4 * rb + 0.6 * neck_of(t).0).min(rb - 2.0 * c);
    let rows = [base, Row { r: bore, ..base }, Row { r: bore, z: z0, ..base }, Row { r: rb - c, z: z0, w: 1.0, ..base }, Row { r: rb, z: z0 + c, w: 1.0, ..base },
        Row { r: rb, z: 0.72 * cut, w: 1.0, ..base }, Row { r: top, z: cut, w: 0.7, ..base }, Row { z: cut, ..base }];
    let mut body = fluted(&rows, &teeth, n, core, 0.0);
    // Il corpo comincia dietro l'inserto.
    let a = th * 0.98 / r;
    body = placed(body, Vec3::ZERO, polar(1.0, a, 0.0), polar(1.0, a + FRAC_PI_2, 0.0), Vec3::new(0.0, 0.0, 1.0));
    let (mut inserts, mut steel) = (Mesh::default(), Mesh::default());
    // Inserto nel piano (x lungo il raggio, y lungo Z), spessore verso −z locale: petto davanti, fianchi che rientrano dietro.
    let ring = |inset: f64, z: f64| {
        let (h, q) = (s / 2.0 - inset, (0.12 * s).min(s / 2.0 - inset));
        (0..16).map(|k| { let (side, a) = (k / 4, FRAC_PI_2 * (k as f64 - (k / 4) as f64) / 3.0); let (cx, cy) = [(1.0, 1.0), (-1.0, 1.0), (-1.0, -1.0), (1.0, -1.0)][side]; Vec3::new(cx * (h - q) + q * a.cos(), cy * (h - q) + q * a.sin(), z) }).collect::<Vec<_>>()
    };
    let hole = |r: f64, z: f64| (0..16).map(|k| polar(r, FRAC_PI_2 * ((k / 4) as f64 + (k % 4) as f64 / 3.0 * 0.75 + 0.1), z)).collect::<Vec<_>>();
    let insert = skin(&[hole(0.0, -th), ring(0.25 * th, -th), ring(0.0, 0.0), ring(0.07 * s, 0.0), ring(0.17 * s, -0.12 * th), hole(0.26 * s, -0.12 * th), hole(0.0, -0.12 * th)], 20.0, 40.0);
    for k in 0..n {
        let a = k as f64 * pitch;
        let (er, et) = (polar(1.0, a, 0.0), polar(1.0, a + FRAC_PI_2, 0.0));
        let up = Vec3::new(0.0, 0.0, 1.0);
        let centre = er * (r - s / 2.0) + up * (s / 2.0);
        // (raggio, Z, −tangente) è destrorso.
        add(&mut inserts, placed(insert.clone(), centre, er, up, et * -1.0));
        if n <= 12 { add(&mut steel, placed(screw(0.21 * s, 0.1 * th), centre + et * (0.12 * th), er, up, et * -1.0)); }
    }
    add(&mut steel, placed(screw(bore * 0.92, 0.7 * (deep - z0)), Vec3::new(0.0, 0.0, deep), Vec3::X, Vec3::new(0.0, -1.0, 0.0), Vec3::new(0.0, 0.0, -1.0)));
    vec![Part { mesh: inserts, look: Look::Insert }, Part { mesh: body, look: Look::Burnished }, Part { mesh: steel, look: Look::Screw }]
}

/// Il mozzo delle spianatrici (vedi `neck_of`): raggio, quando è più largo del gambo, e profondità delle due cave in cima.
fn mill_hub(t: &Tool) -> Option<(f64, f64)> {
    let r = shank_radius(t);
    (t.kind == "face-mill" && r > t.shank_diameter / 2.0 && t.stickout - t.cutting_length > 0.01).then(|| (r, (0.3 * r).min(0.4 * (t.stickout - t.cutting_length))))
}
/// Metà larghezza in radianti delle cave dei trascinatori, e dove sta la prima: verso chi guarda l'anteprima.
const KEY: f64 = 0.21;
const KEY_AT: f64 = -1.3;

/// Gambo rettificato fra la spalla e il portautensile, con lo smusso dove il collo è più stretto.
fn shank(t: &Tool) -> Mesh {
    let mut out = Mesh::default();
    let (neck, z0) = neck_of(t);
    let (sr, h) = (shank_radius(t), t.stickout - t.shoulder_length);
    // Il collo delle frese a T, lollipop e a spianare; sulle altre è già parte del tagliente.
    if (is_undercut(&t.kind) || t.kind == "face-mill") && t.shoulder_length - z0 > 0.01 { add(&mut out, turned(&[(0.0, z0), (neck, z0), (neck, t.shoulder_length), (0.0, t.shoulder_length)])); }
    if h > 0.01 {
        let c = (0.8 * (sr - neck).max(0.0)).max(0.04 * sr).min(0.4 * h);
        add(&mut out, turned(&[(0.0, t.shoulder_length), ((sr - c).max(0.0), t.shoulder_length), (sr, t.shoulder_length + c), (sr, t.stickout), (0.0, t.stickout)]));
    }
    out
}

/// Il portautensile dentro i suoi tratti: naso secondo il tipo, corpo, flangia con la gola di presa e le due tacche.
/// `cone`: anche il cono e il codolo, che sulla macchina stanno dentro il mandrino.
fn holder(t: &Tool, cone: bool) -> Vec<Part> {
    let h = holder_by_id(Some(&t.holder_id));
    let (mut dark, mut steel) = (Mesh::default(), Mesh::default());
    let mut z = t.stickout;
    let last = h.segments.len().saturating_sub(1);
    let (sr, hub) = (shank_radius(t), mill_hub(t));
    for (i, s) in h.segments.iter().enumerate() {
        let (r1, r2) = (s.d1 / 2.0, s.d2 / 2.0);
        // Raggio del tratto alla quota u, da 0 a 1.
        let at = |u: f64| r1 + (r2 - r1) * u;
        let c = (0.05 * s.d1).min(0.12 * s.h).min(1.5);
        let up = |u: f64| z + u * s.h;
        if i == last && i > 0 {
            // Flangia: gola a V per le pinze del cambio utensile, due tacche per i trascinatori del mandrino.
            let g = 0.13 * r1;
            let rows: Vec<(f64, f64, f64)> = [(0.0, 0.0), (r1 - c, 0.0), (r1, c / s.h), (r1, 0.24), (r1 - g, 0.36), (r1 - g, 0.52), (r1, 0.64), (r1, 1.0 - c / s.h), (r1 - c, 1.0), (0.0, 1.0)]
                .map(|(r, u)| (r, up(u), 0.76 * r1)).to_vec();
            add(&mut dark, slotted(&rows, 2, 0.52, -0.26 + 0.9));
        } else if i > 0 {
            add(&mut dark, turned(&[(0.0, z), (r1 - c, z), (r1, z + c), (r2, z + s.h - c), (r2 - c, z + s.h), (0.0, z + s.h)]));
        } else {
            match h.kind.as_str() {
                "collet" => {
                    // Ghiera con il naso conico e otto intagli per la chiave, poi il corpo dietro una gola.
                    let rc = (sr + 0.22 * r1).clamp(0.5 * r1, 0.72 * r1);
                    let nut = 0.56;
                    let rn = at(0.16);
                    let notch = rn - 0.1 * r1;
                    let rows: Vec<(f64, f64, f64)> = [(0.0, 0.05, 9.0), (rc, 0.05, 9.0), (rc, 0.0, 9.0), (0.8 * r1, 0.0, 9.0), (rn, 0.16, 9.0), (rn, 0.2, 9.0), (rn, 0.2, 0.0), (rn, nut - 0.08, 0.0), (rn, nut - 0.08, 9.0), (rn, nut - 0.02, 9.0),
                        (rn - 0.04 * r1, nut, 9.0), (0.84 * r1, nut, 9.0), (0.84 * r1, nut + 0.05, 9.0), (at(nut + 0.05), nut + 0.05, 9.0), (r2, 1.0, 9.0), (0.0, 1.0, 9.0)]
                        .map(|(r, u, k)| (r, up(u), if k > 0.0 { r } else { notch })).to_vec();
                    add(&mut dark, slotted(&rows, 8, 0.3, 0.0));
                    // La pinza: anello chiaro con i tagli attorno al gambo.
                    let rows = [(0.0, 0.02, 0.0), (rc * 0.99, 0.02, 0.0), (rc * 0.99, 0.05, 0.0), (0.0, 0.05, 0.0)].map(|(r, u, _)| (r, up(u), r));
                    let mut ring = slotted(&rows, 8, 0.1, 0.0);
                    for k in 0..8 { let a = (k as f64 + 0.5) * TAU / 8.0; ring.edges.push(vec![polar((sr * 1.02).min(rc * 0.9), a, up(0.02) - 0.02), polar(rc * 0.97, a, up(0.02) - 0.02)]); }
                    add(&mut steel, ring);
                }
                "shrink" => {
                    let bore = (sr * 1.12).min(0.8 * r1);
                    add(&mut dark, turned(&[(0.0, up(0.02)), (bore * 0.98, up(0.02)), ((bore + 0.6).min(0.9 * r1), z), (r1 - 0.8, z), (at(0.8 / s.h), z + 0.8), (r2, up(1.0)), (0.0, up(1.0))]));
                }
                "weldon" => {
                    // Corpo con lo spianato della vite che stringe il codolo.
                    let (flat, w) = (0.88 * r1, 0.5 * r1);
                    let cols: Vec<f64> = (0..72).map(|j| j as f64 * TAU / 72.0).collect();
                    let ring = |r: f64, z: f64, cutaway: bool| cols.iter().map(|&a| { let x = (a + PI).rem_euclid(TAU) - PI + FRAC_PI_2; let x = (x + PI).rem_euclid(TAU) - PI; polar(if cutaway && x.cos() > 0.1 { r.min(flat / x.cos()) } else { r }, a, z) }).collect::<Vec<_>>();
                    let bore = (sr * 1.06).min(0.8 * r1);
                    let (za, zb) = (up(0.5) - 1.3 * w, up(0.5) + 1.3 * w);
                    add(&mut dark, skin(&[ring(0.0, z + 1.0, false), ring(bore, z + 1.0, false), ring(bore + 1.0, z, false), ring(r1 - c, z, false), ring(r1, z + c, false), ring(r1, za, false), ring(r1, za, true), ring(r1, zb, true), ring(r1, zb, false), ring(r2, up(1.0) - c, false), ring(r2 - c, up(1.0), false), ring(0.0, up(1.0), false)], 4.0, 8.0));
                    add(&mut steel, placed(screw(0.8 * w, 0.06 * r1), Vec3::new(0.0, -flat + 0.02 * r1, up(0.5)), Vec3::X, Vec3::new(0.0, 0.0, 1.0), Vec3::new(0.0, -1.0, 0.0)));
                }
                "arbor" => {
                    // Il naso su cui appoggia il mozzo della fresa; i due trascinatori entrano nelle sue cave.
                    add(&mut dark, turned(&[(0.0, z), (r1 - c, z), (r1, z + c), (r2, up(1.0) - c), (r2 - c, up(1.0)), (0.0, up(1.0))]));
                    if let Some((rh, deep)) = hub {
                        let rows = [(0.0, z - 0.92 * deep), (0.97 * rh, z - 0.92 * deep), (0.97 * rh, z), (0.0, z)].map(|(r, z)| (r, z, 0.5 * rh));
                        add(&mut steel, slotted(&rows, 2, PI - 1.8 * KEY, KEY_AT + 0.9 * KEY));
                    }
                }
                _ => {}
            }
        }
        z += s.h;
    }
    if cone && last > 0 {
        let hollow = h.id.ends_with("hsk63");
        let profile: Vec<(f64, f64)> = if hollow { vec![(0.0, 0.0), (24.0, 0.0), (24.0, 1.0), (22.6, 28.0), (21.8, 30.0), (17.0, 30.0), (17.0, 8.0), (0.0, 8.0)] } else { vec![(0.0, 0.0), (22.2, 0.0), (22.2, 3.0), (12.7, 67.0), (12.0, 68.4), (8.5, 68.4), (8.5, 74.0), (7.0, 75.0), (7.0, 84.0), (9.5, 87.0), (9.5, 91.0), (7.5, 94.0), (0.0, 94.0)] };
        add(&mut steel, turned(&profile.into_iter().map(|(r, u)| (r, z + u)).collect::<Vec<_>>()));
    }
    let mut out = vec![];
    if !dark.positions.is_empty() { out.push(Part { mesh: dark, look: Look::Burnished }); }
    if !steel.positions.is_empty() { out.push(Part { mesh: steel, look: Look::Steel }); }
    out
}

/// La parte che taglia come solido di rivoluzione, lo stesso profilo con cui il motore toglie il materiale, e il collo.
fn swept(t: &Tool) -> (Mesh, Mesh) {
    let profile: Vec<_> = crate::scene::tool_profile(t).into_iter().map(|(r, z)| (if r <= 1e-4 { 0.0 } else { r }, z)).collect();
    let (rn, z0) = neck_of(t);
    // Il collo di queste lo disegna già `shank`.
    let own = is_undercut(&t.kind) || t.kind == "face-mill" || t.shoulder_length - z0 <= 0.01;
    // I raggi d'angolo del profilo hanno passi fino a 7,5°.
    (revolved(&profile, 8.0), if own { Mesh::default() } else { turned(&[(0.0, z0), (rn, z0), (rn, t.shoulder_length), (0.0, t.shoulder_length)]) })
}

/// Utensile rotante: taglienti, gambo e, con `with_holder`, il portautensile. `simple`: la parte che taglia senza gole né
/// inserti (`swept`). `cone`: vedi `holder`.
pub fn rotating(t: &Tool, with_holder: bool, simple: bool, cone: bool) -> Vec<Part> {
    let t = &sane(t);
    let (mut parts, mut steel) = if t.kind == "face-mill" && !simple { (face_mill(t), Mesh::default()) } else {
        let (mesh, neck) = if simple { swept(t) } else { cutter(t) };
        (vec![Part { mesh, look: if t.kind == "drill" && !carbide_drill(t) { Look::Hss } else { Look::Carbide } }], neck)
    };
    if let Some((r, deep)) = mill_hub(t) {
        let (c, z1) = (0.05 * r, t.stickout);
        let rows = [(0.0, t.cutting_length, r), (r, t.cutting_length, r), (r, z1 - deep, r), (r, z1 - deep, 0.6 * r), (r, z1 - c, 0.6 * r), (r - c, z1, 0.6 * r), (0.0, z1, 0.6 * r)];
        parts.push(Part { mesh: slotted(&rows, 2, 2.0 * KEY, KEY_AT - KEY), look: Look::Burnished });
    } else { add(&mut steel, shank(t)); }
    if !steel.positions.is_empty() { parts.push(Part { mesh: steel, look: Look::Steel }); }
    if with_holder { parts.extend(holder(t, cone)); }
    parts
}

// ================= Tornio =================

use manifold_rust::{linalg::Vec3 as V, manifold::Manifold, types::OpType};

/// Spessore dell'inserto da tornio, sotto il piano di taglio Y = 0, e della placchetta d'appoggio sotto.
const INSERT_T: f64 = 4.8;
const SHIM_T: f64 = 3.2;

fn hull3(points: &[[f64; 3]]) -> Manifold { Manifold::hull(&points.iter().map(|p| V::new(p[0], p[1], p[2])).collect::<Vec<_>>()) }
/// Prisma di un poligono convesso nel piano (x, z), da `y0` a `y1`, con lo smusso `c` in alto.
fn prism(poly: &[[f64; 2]], y0: f64, y1: f64, c: f64) -> Manifold {
    let m = poly.iter().fold([0.0; 2], |m, p| [m[0] + p[0] / poly.len() as f64, m[1] + p[1] / poly.len() as f64]);
    let far = poly.iter().map(|p| (p[0] - m[0]).hypot(p[1] - m[1])).fold(1e-9, f64::max);
    let k = (1.0 - c / far).max(0.2);
    hull3(&poly.iter().flat_map(|p| [[p[0], y0, p[1]], [p[0], y1 - c, p[1]], [m[0] + (p[0] - m[0]) * k, y1, m[1] + (p[1] - m[1]) * k]]).collect::<Vec<_>>())
}
/// Blocco con gli spigoli smussati di `c`.
pub(crate) fn block(lo: [f64; 3], hi: [f64; 3], c: f64) -> Manifold {
    let c = (0..3).map(|k| (hi[k] - lo[k]) * 0.45).fold(c, f64::min).max(0.0);
    let mut pts = vec![];
    for i in 0..8 {
        let p = [0, 1, 2].map(|k| if i >> k & 1 == 0 { lo[k] } else { hi[k] });
        for flat in 0..3 { pts.push([0, 1, 2].map(|k| if k == flat { p[k] } else if i >> k & 1 == 0 { p[k] + c } else { p[k] - c })); }
    }
    hull3(&pts)
}
/// Poligono regolare di `n` lati attorno a `c`.
fn ngon(c: [f64; 2], r: f64, n: usize) -> Vec<[f64; 2]> { (0..n).map(|i| { let a = i as f64 * TAU / n as f64; [c[0] + r * a.cos(), c[1] + r * a.sin()] }).collect() }
/// Vite a testa cilindrica con esagono incassato, lungo +Y da `y0` a `y1`, con l'asse in (x, z) = `c`.
fn cap_screw(c: [f64; 2], r: f64, y0: f64, y1: f64) -> Mesh { placed(screw(r, y1 - y0), Vec3::new(c[0], y0, c[1]), Vec3::new(0.0, 0.0, 1.0), Vec3::X, Vec3::new(0.0, 1.0, 0.0)) }
/// Cilindro da togliere: dal piano per `o` con normale `out`, raggio `r`, profondo `deep`.
pub(crate) fn bore(o: Vec3, x: Vec3, y: Vec3, out: Vec3, r: f64, deep: f64) -> Manifold {
    hull3(&(0..32).flat_map(|k| { let a = k as f64 * TAU / 32.0; let p = o + x * (r * a.cos()) + y * (r * a.sin()); [p + out, p - out * deep].map(|p| [p.x, p.y, p.z]) }).collect::<Vec<_>>())
}
fn union(parts: &[Manifold]) -> Manifold { Manifold::batch_boolean(parts, OpType::Add) }

/// Il solido come mesh della vista, con normali lisce e spigoli.
pub(crate) fn meshed(m: &Manifold) -> Mesh {
    let gl = m.get_mesh_gl(-1);
    let np = gl.num_prop as usize;
    let positions = (0..gl.vert_properties.len() / np.max(1)).flat_map(|v| [0, 1, 2].map(|k| gl.vert_properties[v * np + k])).collect();
    crate::scene::smooth_mesh_from(&tm_nc::models::Mesh { positions, indices: Some(gl.tri_verts.clone()), normals: None, slack: None }, 0.8)
}

/// L'inserto: contorno `body` sul piano di taglio, petto con la fascetta, la gola rompitruciolo e il foro; `relief` è
/// quanto rientrano i fianchi in basso. Gli spigoli lontani dalla punta prendono lo stesso raggio.
fn insert_mesh(body: &[[f64; 2]], c: [f64; 2], inr: f64, nose: f64, hole: bool, relief: f64) -> Mesh {
    let n = body.len();
    let mut round = vec![];
    for i in 0..n {
        let (a, p, b) = (body[(i + n - 1) % n], body[i], body[(i + 1) % n]);
        let unit = |q: [f64; 2]| { let d = [q[0] - p[0], q[1] - p[1]]; let l = d[0].hypot(d[1]).max(1e-9); ([d[0] / l, d[1] / l], l) };
        let ((u, lu), (v, lv)) = (unit(a), unit(b));
        let half = ((u[0] * v[0] + u[1] * v[1]).clamp(-1.0, 1.0).acos()) / 2.0;
        // La punta (nell'origine) resta quella del simulatore.
        if half > 1.2 || nose < 0.05 || p[0].hypot(p[1]) < 3.0 * nose { round.push(p); continue; }
        let d = (nose / half.tan()).min(0.4 * lu.min(lv));
        let (s, e) = ([p[0] + u[0] * d, p[1] + u[1] * d], [p[0] + v[0] * d, p[1] + v[1] * d]);
        // Curva di Bézier con il vertice come controllo: tangente ai due lati e dentro lo spigolo.
        round.extend((0..=5).map(|k| { let t = k as f64 / 5.0; [0, 1].map(|q| s[q] * (1.0 - t) * (1.0 - t) + 2.0 * t * (1.0 - t) * p[q] + e[q] * t * t) }));
    }
    // Lati spezzati ogni 10° visti dal centro, così il foro è tondo.
    let mut pts: Vec<[f64; 2]> = vec![];
    for i in 0..round.len() {
        let (a, b) = (round[i], round[(i + 1) % round.len()]);
        let (x, y) = ((a[1] - c[1]).atan2(a[0] - c[0]), (b[1] - c[1]).atan2(b[0] - c[0]));
        let m = (((y - x + PI).rem_euclid(TAU) - PI).abs() / 10f64.to_radians()).ceil().max(1.0) as usize;
        pts.extend((0..m).map(|k| { let t = k as f64 / m as f64; [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t] }));
    }
    let ring = |inset: f64, y: f64| { let k = ((inr - inset) / inr).max(0.0); pts.iter().map(|p| Vec3::new(c[0] + (p[0] - c[0]) * k, y, c[1] + (p[1] - c[1]) * k)).collect::<Vec<_>>() };
    let circle = |r: f64, y: f64| pts.iter().map(|p| { let d = [p[0] - c[0], p[1] - c[1]]; let l = d[0].hypot(d[1]).max(1e-9); Vec3::new(c[0] + d[0] / l * r, y, c[1] + d[1] / l * r) }).collect::<Vec<_>>();
    let g = (0.09 * inr).min(0.5);
    let mut rows = vec![circle(0.0, -INSERT_T), ring(relief, -INSERT_T), ring(0.0, 0.0), ring(0.07 * inr, 0.0), ring(0.24 * inr, -g), ring(0.42 * inr, -0.35 * g)];
    if hole { rows.extend([circle(0.42 * inr, -0.35 * g), circle(0.34 * inr, -0.35 * g - 0.1 * inr), circle(0.34 * inr, -0.7 * INSERT_T), circle(0.0, -0.7 * INSERT_T)]); } else { rows.push(circle(0.0, -0.35 * g)); }
    skin(&rows, 7.0, 22.0)
}

/// Centro di un contorno e raggio inscritto attorno a lui: il baricentro dell'area (la media dei vertici scivolerebbe verso
/// l'arco di punta, che ne ha tanti) e la distanza dal lato più vicino.
fn incircle(body: &[[f64; 2]]) -> ([f64; 2], f64) {
    let n = body.len();
    let edges = || (0..n).map(|i| (body[i], body[(i + 1) % n]));
    let (area, m) = edges().fold((0.0, [0.0; 2]), |(s, m), (a, e)| { let w = a[0] * e[1] - e[0] * a[1]; (s + w, [m[0] + (a[0] + e[0]) * w, m[1] + (a[1] + e[1]) * w]) });
    let c = [m[0] / (3.0 * area), m[1] / (3.0 * area)];
    (c, edges().map(|(a, e)| ((e[0] - a[0]) * (c[1] - a[1]) - (e[1] - a[1]) * (c[0] - a[0])).abs() / (e[0] - a[0]).hypot(e[1] - a[1]).max(1e-9)).fold(f64::INFINITY, f64::min).max(0.05))
}
/// Raggio della vite della staffa, in frazione del cerchio inscritto dell'inserto.
const CLAMP_SCREW: f64 = 0.2;
/// La staffa di un inserto dal centro `c` nel verso `to` (versore dello stelo): quanto dista il bordo del contorno, e l'asse
/// della vite, un millimetro oltre il suo raggio dal lato più vicino.
fn clamp_reach(body: &[[f64; 2]], c: [f64; 2], inr: f64, to: [f64; 2]) -> (f64, f64) {
    let exit = |margin: f64| (0..body.len()).filter_map(|i| {
        let (a, e) = (body[i], body[(i + 1) % body.len()]);
        let l = (e[0] - a[0]).hypot(e[1] - a[1]);
        let n = [(e[1] - a[1]) / l, (a[0] - e[0]) / l];
        let k = n[0] * to[0] + n[1] * to[1];
        (k > 1e-6).then(|| ((a[0] - c[0]) * n[0] + (a[1] - c[1]) * n[1] + margin) / k)
    }).fold(f64::INFINITY, f64::min);
    let far = |x: f64| if x.is_finite() { x } else { inr };
    (far(exit(0.0)), far(exit(2.0 * inr * CLAMP_SCREW + 1.0)))
}

/// Utensile da tornio come nei cataloghi: inserto, portautensile e parti di bloccaggio. L'inserto è la sagoma del
/// simulatore, spessa `INSERT_T` sotto il piano di taglio; il filettatore è il triangolo a 60° che porta il dente. Stelo
/// quadrato di lato b = `shank_diameter`, lungo `overall_length` dal punto programmato, lungo X (lungo Z con `up`,
/// slittone del tornio verticale), col tagliente all'altezza del dorso (h1 = h).
/// - Esterni: punta 5 mm fuori dal fianco (f1 = b + 5), testa lunga 1,5 b; sotto i taglienti i fianchi della testa
///   rientrano verso il basso (spoglio); placchetta d'appoggio, perno nel foro e staffa sul bordo dell'inserto dalla parte
///   dello stelo, con la vite fuori dal contorno.
/// - Filettatori: il dente è vicino allo spigolo dell'inserto verso il mandrino e la testa resta 1 mm oltre la punta, per
///   filettare contro uno spallamento; punta in linea col fianco (f1 = b), testa lunga 1,1 b, vite nel foro dell'inserto.
/// - Gole: lama larga quanto l'inserto meno 0,3 mm e profonda `edge`, poi si allarga fino allo stelo dopo altri b mm;
///   ganasce sotto e sopra l'inserto, strette da due viti.
/// - Interni, anche gole e filetti: bareno lungo Z con la punta fuori dalla barra di `bar_reach` (f1 = 13 con Ø20), vite nel
///   foro dell'inserto.
/// Restituisce inserto (il primo), portautensile, viti e placchetta.
// shortcut: inserto in piano, senza l'inclinazione di −6° delle sedi negative; basta finché la sagoma del simulatore è piana.
pub fn turning(t: &Tool, up: bool) -> Vec<Part> {
    use tm_nc::lathe_tools::{bar_reach, hull, insert_silhouette, is_bar};
    let t = &sane(t);
    let Some(insert) = &t.insert else { return vec![] };
    let poly = insert_silhouette(&t.kind, insert);
    // Il triangolo del filettatore: un lato lungo Z dietro il dente, che ne porta uno all'estremo verso il mandrino.
    let body = if t.kind == "threading" {
        let (s, x) = (insert.edge.max(8.0), if insert.internal { -1.0 } else { 1.0 });
        hull(poly.iter().copied().chain([[2.5, -1.5], [2.5, s - 1.5], [2.5 + s * 0.866, s / 2.0 - 1.5]].map(|p| [p[0] * x, p[1]])).collect())
    } else { poly };
    let hi = body.iter().fold([f64::NEG_INFINITY; 2], |b, p| [b[0].max(p[0]), b[1].max(p[1])]);
    let (c, inr) = incircle(&body);
    let n = body.len();
    let edges = || (0..n).map(|i| (body[i], body[(i + 1) % n]));
    let shrink = |k: f64| -> Vec<[f64; 2]> { body.iter().map(|p| [c[0] + (p[0] - c[0]) * k, c[1] + (p[1] - c[1]) * k]).collect() };
    // Sede e placchetta un po' più piccole dell'inserto, perché i taglienti sporgano.
    let seat = shrink(((inr - 0.8) / inr).clamp(0.3, 1.0));
    let y_seat = -INSERT_T - SHIM_T;
    // Positivi (interni e filettatori): fianchi a 7°. Gole: il rompitruciolo, niente foro.
    let relief = if t.kind == "threading" || t.kind == "boring" { (INSERT_T * 7f64.to_radians().tan()).min(0.3 * inr) } else { 0.0 };
    let cutter = insert_mesh(&body, c, inr, if insert.shape == "R" || t.kind == "grooving" { 0.0 } else { insert.nose_radius }, t.kind != "grooving", relief);
    let b = t.shank_diameter.clamp(6.0, 50.0);
    let len = t.overall_length.max(hi[0].max(hi[1]) + 2.0 * b);
    let ch = 0.06 * b;
    let (mut solid, mut cuts, mut steel) = (vec![], vec![], Mesh::default());
    let at = |p: &[[f64; 2]], y: f64| p.iter().map(|q| [q[0], y, q[1]]).collect::<Vec<_>>();
    match t.kind.as_str() {
        _ if is_bar(t) => {
            let r = b / 2.0;
            let out = bar_reach(t, b);
            let cx = -r - out;
            // Una gola la porta un becco largo quanto lei in testa alla barra, che comincia lì.
            let groove = t.kind == "grooving";
            let m = 0.15_f64.min(insert.width.max(0.1) / 4.0);
            let z0 = if groove { m } else { hi[1] };
            // La barra con i due piani per le viti della bussola.
            let ring = |r: f64, z: f64| (0..48).map(move |k| { let a = k as f64 * TAU / 48.0; [cx + r * a.cos(), r * a.sin(), z] });
            let bar = hull3(&ring(r - ch, z0).chain(ring(r, z0 + ch)).chain(ring(r, len - ch)).chain(ring(r - ch, len)).collect::<Vec<_>>());
            for s in [-1.0, 1.0] { cuts.push(block([cx - r, if s > 0.0 { 0.9 * r } else { -2.0 * r }, hi[1] + 1.6 * b], [cx + r, if s > 0.0 { 2.0 * r } else { -0.9 * r }, len + 1.0], 0.0)); }
            solid.push(bar);
            if groove {
                solid.push(block([cx, -(0.85 * r).max(INSERT_T + 1.0), m], [0.6 * c[0], -INSERT_T, hi[1] - m], 0.0));
                add(&mut steel, cap_screw([cx, hi[1] + 0.5 * b], 0.13 * b, 0.8 * r, 1.02 * r));
            } else {
                // Testa: la barra fresata in piano sotto la placchetta, con lo spoglio sotto i taglienti.
                let back = [[cx - 0.9 * r, hi[1] + ch], [cx + 0.9 * r, hi[1] + ch]];
                solid.push(hull3(&at(&seat, -INSERT_T).into_iter().chain(at(&back, -INSERT_T)).chain(at(&shrink(0.6), -0.85 * r)).chain(at(&back, -0.85 * r)).collect::<Vec<_>>()));
                add(&mut steel, cap_screw(c, 0.33 * inr, -0.6 * INSERT_T, -0.02 * inr));
            }
            // La testa sta tutta in un foro che passa per la punta, il più stretto in cui entra: Ø 1,25 b per i bareni.
            let least = 0.55 * b + out / 2.0;
            cuts.push(block([-3.0 * b, -2.0 * b, -1.0], [2.0 * b, 2.0 * b, len + 1.0], 0.0).difference(&hull3(&(0..96).flat_map(|k| { let a = k as f64 * TAU / 96.0; [-2.0, len + 2.0].map(|z| [least * (a.cos() - 1.0), least * a.sin(), z]) }).collect::<Vec<_>>())));
        }
        "grooving" => {
            let (w, h) = (insert.width.max(0.1), hi[0]);
            let (z0, z1) = (0.15_f64.min(w / 4.0), w - 0.15_f64.min(w / 4.0));
            let (ar, l3) = (insert.edge.max(h + 5.0), insert.edge.max(h + 5.0) + b);
            // Ganascia sotto l'inserto, lama fino alla profondità massima, poi la testa si allarga fino allo stelo, col
            // fianco verso il mandrino su quello della lama.
            solid.push(hull3(&[[0.3 * h, -INSERT_T], [0.55 * h, -b], [h, -b], [h, -INSERT_T]].iter().flat_map(|p| [[p[0], p[1], z0], [p[0], p[1], z1]]).collect::<Vec<_>>()));
            solid.push(block([h - 0.01, -b, z0], [ar + 0.01, 0.0, z1], 0.0));
            solid.push(prism(&hull(vec![[ar, z0], [ar, z1], [l3, z0], [l3, z0 + b]]), -b, 0.0, 0.0));
            // Ganascia superiore: un becco sopra il dorso dell'inserto e lungo la lama.
            solid.push(hull3(&[[0.5 * h, 0.0], [0.62 * h, 2.5], [0.8 * ar, 2.5], [0.9 * ar, 0.0], [0.9 * ar, -0.5], [0.5 * h, 0.0]].iter().flat_map(|p| [[p[0], p[1], z0], [p[0], p[1], z1]]).collect::<Vec<_>>()));
            let shank = if up { ([l3 - b, -b, z0], [l3, 0.0, z0 + len]) } else { ([l3 - ch, -b, z0], [len.max(l3 + b), 0.0, z0 + b]) };
            solid.push(block(shank.0, shank.1, ch));
            let rs = 0.13 * b;
            for x in [l3 - 0.4 * b, l3 + 0.02 * b] {
                let p = [if up { l3 - 0.5 * b } else { x }, z0 + if up { 0.72 * b + x - l3 } else { 0.32 * b }];
                cuts.push(prism(&ngon(p, rs * 1.12, 24), -0.12 * b, 1.0, 0.0));
                add(&mut steel, cap_screw(p, rs, -0.13 * b, -0.02 * b));
            }
        }
        _ => {
            let threading = t.kind == "threading";
            // (lungo lo stelo, di fianco) → (x, z)
            let xz = |u: f64, v: f64| if up { [v, u] } else { [u, v] };
            let v0 = if threading && !up { 0.0 } else { 5.0 };
            let u1 = (if threading { 1.1 } else { 1.5 } * b).max(if up { hi[1] } else { hi[0] } + 0.2 * b);
            let shank = [xz(u1, v0), xz(u1, v0 + b)];
            // Pareti della tasca: 2,5 mm oltre i lati lontani dalla punta, fino allo stelo; l'inserto si toglie dopo.
            let far = body.iter().map(|p| p[0].hypot(p[1])).fold(0.0, f64::max);
            let mut rim = vec![];
            for (a, e) in edges().filter(|(a, e)| (a[0] + e[0]).hypot(a[1] + e[1]) / 2.0 > 0.55 * far) {
                let l = (e[0] - a[0]).hypot(e[1] - a[1]).max(1e-9);
                let wall = if threading { 1.2 } else { 2.5 };
                // La testa resta dietro la punta (quella dei filettatori entro 1 mm), o striscerebbe sullo spallamento e sulla faccia.
                let behind = |p: [f64; 2]| if threading { [p[0], p[1].max(-1.0)] } else { p.map(|v| v.max(0.5)) };
                rim.extend([a, e].map(|p| behind([p[0] + (e[1] - a[1]) / l * wall, p[1] - (e[0] - a[0]) / l * wall])));
            }
            solid.push(prism(&hull(rim.iter().chain(&shank).copied().collect()), y_seat - 0.01, -0.6, 0.0));
            cuts.push(prism(&shrink((inr + 0.05) / inr), y_seat, 1.0, 0.0));
            // Testa sotto la placchetta: sotto i taglienti i fianchi rientrano verso il basso (spoglio).
            let top: Vec<[f64; 2]> = seat.iter().chain(&rim).chain(&shank).copied().collect();
            solid.push(hull3(&at(&top, y_seat).into_iter().chain(at(&shrink(0.6), -b)).chain(at(&rim, -b)).chain(at(&shank, -b)).collect::<Vec<_>>()));
            // Lo smusso d'inizio dello stelo resta dentro la testa.
            let (p, q) = (xz(u1 - ch, v0), xz(len, v0 + b));
            solid.push(block([p[0].min(q[0]), -b, p[1].min(q[1])], [p[0].max(q[0]), 0.0, p[1].max(q[1])], ch));
            if threading {
                add(&mut steel, cap_screw(c, 0.33 * inr, -0.6 * INSERT_T, 0.02 * inr));
            } else {
                // Staffa sul bordo dell'inserto verso lo stelo; il foro, con il suo perno, resta in vista.
                let ic = 2.0 * inr;
                let to = xz(1.0, 0.0);
                let (edge, screw) = clamp_reach(&body, c, inr, to);
                let along = |k: f64| [c[0] + to[0] * k, c[1] + to[1] * k];
                let tail = along(screw);
                add(&mut steel, cap_screw(c, 0.32 * inr, -0.6 * INSERT_T, -0.02 * inr));
                let mut clamp = meshed(&hull3(&[(along(edge - 0.3 * inr), 0.17, -0.3, 1.6), (tail, 0.3, -0.6, 2.7)].iter().flat_map(|&(o, r, y0, y1)| {
                    ngon(o, r * ic, 24).into_iter().map(move |p| [p[0], y0, p[1]]).chain(ngon(o, r * ic, 24).into_iter().map(move |p| [p[0], y1 - 0.5, p[1]])).chain(ngon(o, (r * ic - 0.5).max(0.2), 24).into_iter().map(move |p| [p[0], y1, p[1]]))
                }).collect::<Vec<_>>()));
                add(&mut clamp, cap_screw(tail, CLAMP_SCREW * ic, 2.7, 4.5));
                add(&mut steel, clamp);
            }
            add(&mut steel, meshed(&prism(&seat, y_seat, -INSERT_T, 0.0)));
        }
    }
    let mut solid = union(&solid);
    for c in cuts { solid = solid.difference(&c); }
    vec![Part { mesh: cutter, look: Look::Insert }, Part { mesh: meshed(&solid), look: Look::Burnished }, Part { mesh: steel, look: Look::Screw }]
}

#[cfg(test)]
mod tests {
    use super::*;
    use tm_nc::tools::BASE_TOOLS;

    /// Il raggio massimo della sagoma del motore attorno alla quota `z` (0,01 mm di margine).
    fn envelope(t: &Tool, z: f64) -> f64 {
        let at = |p: &[(f64, f64)], z: f64| p.windows(2).filter(|w| z >= w[0].1.min(w[1].1) - 1e-9 && z <= w[0].1.max(w[1].1) + 1e-9)
            .map(|w| if (w[1].1 - w[0].1).abs() < 1e-9 { w[0].0.max(w[1].0) } else { w[0].0 + (w[1].0 - w[0].0) * (z - w[0].1) / (w[1].1 - w[0].1) }).fold(0.0, f64::max);
        let mut parts = vec![crate::scene::tool_profile(t)];
        let (rn, z0) = neck_of(t);
        parts.push(vec![(rn, z0), (rn, t.shoulder_length)]);
        parts.push(vec![(shank_radius(t), t.shoulder_length), (shank_radius(t), t.stickout)]);
        let mut h = t.stickout;
        for s in &holder_by_id(Some(&t.holder_id)).segments { parts.push(vec![(s.d1 / 2.0, h), (s.d2 / 2.0, h + s.h)]); h += s.h; }
        parts.iter().map(|p| [-0.01, 0.0, 0.01].iter().map(|d| at(p, z + d)).fold(0.0, f64::max)).fold(0.0, f64::max)
    }

    fn check(name: &str, parts: &[Part]) -> usize {
        let mut tris = 0;
        for p in parts {
            let m = &p.mesh;
            assert!(!m.triangles.is_empty(), "{name}: {:?} vuota", p.look);
            assert!(m.positions.iter().chain(&m.normals).chain(m.edges.iter().flatten()).all(|v| v.x.is_finite() && v.y.is_finite() && v.z.is_finite()), "{name}: {:?}", p.look);
            assert!(m.normals.iter().all(|n| (len(*n) - 1.0).abs() < 1e-6), "{name}: normali {:?}", p.look);
            assert!(m.triangles.iter().flatten().all(|&i| (i as usize) < m.positions.len()) && m.positions.len() == m.normals.len());
            tris += m.triangles.len();
        }
        assert!(tris <= 12_000, "{name}: {tris} triangoli");
        tris
    }

    /// Tutti gli utensili di base: dentro la sagoma del motore, la punta a zero e il tagliente al diametro.
    #[test]
    fn base_tools_stay_inside_the_engine_envelope() {
        let mut clock = std::time::Duration::ZERO;
        for (t, simple) in BASE_TOOLS.iter().filter(|t| t.insert.is_none()).flat_map(|t| [(t, false), (t, true)]) {
            let began = std::time::Instant::now();
            let parts = rotating(t, true, simple, false);
            let took = began.elapsed();
            clock += took;
            let tris = check(&t.name, &parts);
            if std::env::var_os("TM_BENCH").is_some() { println!("{:<50} {tris:>6} triangoli {took:?}", t.name); }
            let all = || parts.iter().flat_map(|p| p.mesh.positions.iter());
            for p in all() {
                let r = p.x.hypot(p.y);
                assert!(p.z > -1e-9 && r <= envelope(t, p.z) + 0.02, "{}: r {r} a z {} (sagoma {})", t.name, p.z, envelope(t, p.z));
            }
            let head = &parts[0].mesh.positions;
            assert!((head.iter().map(|p| p.x.hypot(p.y)).fold(0.0, f64::max) - t.diameter / 2.0).abs() < 1e-6, "{}", t.name);
            assert!(all().map(|p| p.z).fold(f64::INFINITY, f64::min).abs() < 1e-9, "{}", t.name);
        }
        println!("tutti gli utensili di base: {clock:?}");
    }

    /// Lo stesso con misure valide qualunque: angoli tondi e colli grossi delle frese a T, sfere con tagliente corto,
    /// smussatori senza tratto cilindrico, spianatrici col mozzo più largo del portafresa.
    #[test]
    fn any_valid_tool_stays_inside_the_engine_envelope() {
        let mut seed = 7u64;
        let mut any = |lo: f64, hi: f64| { seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); lo + (hi - lo) * (seed >> 40) as f64 / (1u64 << 24) as f64 };
        for round in 0..400 {
            let kind = tm_nc::tools::tool_types().filter(|k| !tm_nc::lathe_tools::is_lathe_tool(k.0)).nth(round % 8).unwrap().0;
            let d = any(1.0, 80.0);
            let mut cut = any(0.1, 2.0) * d;
            let cr = match kind { "ball-mill" | "lollipop" => d / 2.0, "bull-nose" => any(0.0, 0.5) * d.min(2.0 * cut), "t-slot" => any(0.0, 0.5) * cut.min(d), _ => 0.0 };
            if kind == "lollipop" { cut = d; } else if kind == "ball-mill" { cut = cut.max(cr); }
            let shoulder = cut + any(0.0, 1.0) * d;
            let mut t = Tool { kind: kind.into(), name: format!("{kind} {round}"), diameter: d, cutting_length: cut, corner_radius: cr, shoulder_length: shoulder, stickout: shoulder + any(0.0, 30.0), overall_length: 1000.0, shank_diameter: any(0.3, 1.3) * d,
                flutes: any(1.0, 9.0) as i64, tip_angle: Some(any(60.0, 175.0)), neck_diameter: is_undercut(kind).then(|| any(0.1, 0.98) * d), ..BASE_TOOLS[5].clone() };
            if round % 40 == 6 { t = Tool { diameter: 20.0, cutting_length: 8.0, corner_radius: 4.0, neck_diameter: Some(12.0), shoulder_length: 20.0, stickout: 30.0, ..t }; }
            if kind == "drill" { t.cutting_length = t.cutting_length.max(0.9 * d); t.shoulder_length = t.shoulder_length.max(t.cutting_length); t.stickout = t.stickout.max(t.shoulder_length); }
            let parts = rotating(&t, false, false, false);
            check(&t.name, &parts);
            for p in parts.iter().flat_map(|p| p.mesh.positions.iter().step_by(3)) {
                // I raccordi della sagoma sono spezzate più rade di quelle della mesh: la freccia della corda.
                let (r, max) = (p.x.hypot(p.y), [-0.003, 0.0, 0.003].map(|k| envelope(&t, p.z + k * d)).into_iter().fold(0.0, f64::max));
                assert!(p.z > -1e-9 && r <= max + 0.02, "{t:?}: r {r} a z {} (sagoma {max})", p.z);
            }
        }
    }

    /// La vite della staffa sta fuori dall'inserto, con il suo raggio, per ogni forma e verso dello stelo.
    #[test]
    fn clamp_screws_clear_the_insert() {
        use tm_nc::lathe_tools::{Insert, insert_silhouette};
        for (shape, lead) in [("C", 95.0), ("D", 93.0), ("V", 93.0), ("T", 91.0), ("W", 95.0), ("S", 75.0), ("R", 90.0)] {
            let body = insert_silhouette("turning", &Insert { shape: shape.into(), nose_radius: if shape == "R" { 6.0 } else { 0.8 }, edge: 12.0, lead, width: 0.0, internal: false });
            let (n, (c, inr)) = (body.len(), incircle(&body));
            let out = |p: [f64; 2]| (0..n).map(|i| { let (a, e) = (body[i], body[(i + 1) % n]); let l = (e[0] - a[0]).hypot(e[1] - a[1]); ((p[0] - a[0]) * (e[1] - a[1]) - (p[1] - a[1]) * (e[0] - a[0])) / l }).fold(f64::NEG_INFINITY, f64::max);
            for to in [[1.0, 0.0], [0.0, 1.0]] {
                let (edge, screw) = clamp_reach(&body, c, inr, to);
                let at = |k: f64| out([c[0] + to[0] * k, c[1] + to[1] * k]);
                assert!(at(edge).abs() < 1e-9 && at(screw) >= 2.0 * inr * CLAMP_SCREW + 0.99, "{shape}: {} verso {to:?}", at(screw));
            }
        }
    }

    /// Misure impossibili o estreme, come quelle a metà di una modifica nell'editor.
    #[test]
    fn odd_tools_do_not_break() {
        let base = BASE_TOOLS[5].clone();
        for (kind, _) in tm_nc::tools::tool_types().filter(|k| !tm_nc::lathe_tools::is_lathe_tool(k.0)) {
            for d in [0.1, 6.0, 200.0, f64::NAN] {
                for (cut, stick, shank) in [(20.0, 35.0, 6.0), (0.001, 0.001, 0.0), (500.0, 10.0, 60.0), (f64::NAN, f64::INFINITY, f64::NAN), (300.0, 300.0, 0.1)] {
                    for (flutes, cr) in [(0, 0.0), (1, 3.0), (3, 0.5), (100, 1e9), (-4, f64::NAN)] {
                        for holder_id in ["none", "er16-sk40", "weldon-20-sk40", "arbor-22-sk40", "shrink-6-hsk63"] {
                            let t = Tool { kind: (*kind).into(), diameter: d, cutting_length: cut, shoulder_length: cut + 1.0, stickout: stick, shank_diameter: shank, flutes, corner_radius: cr, holder_id: holder_id.into(),
                                tip_angle: if flutes == 0 { Some(f64::NAN) } else { None }, neck_diameter: if flutes == 1 { Some(-3.0) } else { None }, ..base.clone() };
                            check(&format!("{kind} Ø{d} {cut} {stick} z{flutes} {holder_id}"), &rotating(&t, true, false, true));
                            check(&format!("{kind} Ø{d} {cut} {stick} semplice"), &rotating(&t, true, true, true));
                        }
                    }
                }
            }
        }
    }

    /// Tornio: l'inserto tocca il punto programmato e non esce dalla sagoma del simulatore, anche con misure strane.
    #[test]
    fn lathe_tools_keep_the_insert_silhouette() {
        let inner = BASE_TOOLS.iter().filter(|t| matches!(t.kind.as_str(), "grooving" | "threading")).map(|t| Tool { insert: t.insert.clone().map(|i| tm_nc::lathe_tools::Insert { internal: true, ..i }), ..t.clone() });
        for base in BASE_TOOLS.iter().filter(|t| t.insert.is_some()).cloned().chain(inner) {
            let i = base.insert.clone().unwrap();
            for (shape, edge, nose, width, shank, long) in [(i.shape.as_str(), i.edge, i.nose_radius, i.width, base.shank_diameter, base.overall_length), ("R", 12.0, 6.0, 3.0, 20.0, 125.0), ("W", 1.0, 0.5, 0.1, 0.0, 0.1),
                ("V", 100.0, 0.0, 30.0, 50.0, 1e9), ("S", f64::NAN, f64::NAN, f64::NAN, f64::NAN, f64::NAN), ("T", 16.0, 8.0, 3.0, 6.0, 40.0)] {
                let t = Tool { shank_diameter: shank, overall_length: long, insert: Some(tm_nc::lathe_tools::Insert { shape: shape.into(), edge, nose_radius: nose, width, ..i.clone() }), ..base.clone() };
                for up in [false, true] {
                    let parts = turning(&t, up);
                    let name = format!("{} {shape} {edge} {up}", base.name);
                    check(&name, &parts);
                    let lo = |f: &dyn Fn(&Vec3) -> f64| parts[0].mesh.positions.iter().map(f).fold(f64::INFINITY, f64::min);
                    // La punta: X minima a zero (massima per gli interni), Z minima a zero, tranne il filettatore a cavallo.
                    let x = if tm_nc::lathe_tools::is_bar(&t) { lo(&|p| -p.x) } else { lo(&|p| p.x) };
                    assert!(x.abs() < 1e-6, "{name}: X {x}");
                    if t.kind != "threading" { assert!(lo(&|p| p.z).abs() < 1e-6, "{name}: Z {}", lo(&|p| p.z)); }
                    assert!(parts[0].mesh.positions.iter().all(|p| p.y <= 1e-9));
                }
            }
        }
    }

    /// Provini: `TM_PICTURES=cartella cargo test contact_sheet` disegna un utensile per tipo, da guardare.
    #[test]
    fn contact_sheet() {
        let Some(out) = std::env::var_os("TM_PICTURES") else { return };
        let out = std::path::PathBuf::from(out);
        let gpu = solidcraft_viewport_gpu::capture::headless(Default::default()).unwrap();
        let want = std::env::var("TM_TOOLS").unwrap_or_else(|_| "base-end-mill-10-0,base-end-mill-10-0-long-4z,base-ball-mill-10-5,base-bull-nose-12-2,base-face-mill-50-0,base-chamfer-mill-10-0,base-drill-10,base-drill-10-90-tip,base-t-slot-25-0,base-lollipop-10-5,base-lathe-cnmg-120408,base-lathe-dnmg-150608,base-lathe-vnmg-160404,base-lathe-ccmt-060204,base-lathe-grooving-3,base-lathe-threading-60".into());
        for id in want.split(',') {
            let t = BASE_TOOLS.iter().find(|t| t.id == id).unwrap_or_else(|| panic!("{id}: {:?}", BASE_TOOLS.iter().map(|t| &t.id).collect::<Vec<_>>()));
            for dark in [false, true] {
                let pal = if dark { crate::theme::dark() } else { crate::theme::light() };
                for (name, w, h, icon) in [("largo", 552, 420, false), ("alto", 552, 980, false), ("icona", 176, 56, true)] {
                    let rgba = if icon { crate::scene::tool_icon_picture(&gpu, t, &pal, w, h).unwrap() } else { let (scene, cam) = crate::scene::tool_view(t, &pal, f64::from(w) / f64::from(h), false); gpu.rgba(&scene, &cam, w, h).unwrap().0 };
                    image::save_buffer(out.join(format!("{name}-{}-{id}.png", if dark { "scuro" } else { "chiaro" })), &rgba, w, h, image::ExtendedColorType::Rgba8).unwrap();
                }
            }
        }
    }
}
