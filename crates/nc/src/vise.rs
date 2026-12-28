//! La morsa pronta: una mesh generata attorno allo spazio fra le ganasce, senza file esterni.

use crate::Vec3;
use crate::models::{Bounds, Mesh};
use serde::{Deserialize, Serialize};

/// Verso in cui la morsa si chiude.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum ViseAxis { X, Y }

/// Modello generato dall'app sul grezzo, al posto di un file.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "type", rename_all = "lowercase")]
pub enum Shape {
    /// `grip`: quanto le ganasce salgono sul fondo del grezzo; `rise`: quanto il fondo sta sopra la morsa (0 = appoggiato).
    Vise { axis: ViseAxis, grip: f64, rise: f64 },
}

impl Shape {
    /// La mesh in coordinate G54, chiusa su `stock`; con un rialzo il grezzo sta su due paralleli contro le ganasce.
    pub fn mesh(self, stock: &Bounds) -> Mesh {
        let Shape::Vise { axis, grip, rise } = self;
        let (mut space, bottom) = (*stock, stock.min[2]);
        (space.min[2], space.max[2]) = (bottom - rise, bottom + grip);
        vise(axis, &space, bottom)
    }
}

/// Morsa che stringe `space`: in pianta il pezzo, in Z dal piano della morsa alla cima delle ganasce. Paralleli fino a
/// `bottom`, se sta sopra il piano. Ganascia fissa verso il + dell'asse, vite dalla parte opposta.
pub fn vise(axis: ViseAxis, space: &Bounds, bottom: f64) -> Mesh {
    // Si disegna con V lungo la chiusura e U di traverso, poi si gira (non si specchia) per chiudere in X.
    let (lo, hi) = (space.min, space.max);
    let ([u0, u1], [v0, v1]) = match axis { ViseAxis::Y => ([lo[0], hi[0]], [lo[1], hi[1]]), ViseAxis::X => ([-hi[1], -lo[1]], [lo[0], hi[0]]) };
    let world = |[u, v, z]: Vec3| match axis { ViseAxis::Y => [u, v, z], ViseAxis::X => [v, -u, z] };
    let (floor, top) = (lo[2], hi[2]);
    // Larghe quanto il pezzo; su quelli minuscoli o stretti e lunghi la morsa resta una morsa.
    let half = (u1 - u0).max((v1 - v0) / 2.0).max(40.0) / 2.0;
    let mid = (u0 + u1) / 2.0;
    // Le altre misure sono quelle di una morsa da 150, in proporzione.
    let k = (half / 75.0).clamp(0.4, 1.6);
    let (tall, base, jaw) = (top - floor, 30.0 * k, 25.0 * k);
    let (z0, screw_z) = (floor - base, floor - 0.26 * base);
    let (back, front) = (v1 + jaw + 3.0 * k, v0 - jaw - 32.0 * k);

    let mut positions: Vec<f32> = Vec::new();
    // Prisma chiuso sulla sezione `s`, vista dalla media dei suoi vertici; il volume dice se le facce guardano fuori.
    let mut solid = |s: &[[f64; 2]], from: f64, to: f64, at: &dyn Fn([f64; 2], f64) -> Vec3| {
        let n = s.len();
        let c = [0, 1].map(|i| s.iter().map(|p| p[i]).sum::<f64>() / n as f64);
        let mut tris: Vec<[Vec3; 3]> = Vec::with_capacity(4 * n);
        for i in 0..n {
            let (p, q) = (s[i], s[(i + 1) % n]);
            let [a, b, d, e, c0, c1] = [(p, from), (q, from), (q, to), (p, to), (c, from), (c, to)].map(|(p, t)| world(at(p, t)));
            tris.extend([[a, b, d], [a, d, e], [c0, b, a], [c1, e, d]]);
        }
        let o = world(at(c, from));
        let volume: f64 = tris.iter().map(|t| {
            let [a, b, c] = t.map(|p| [p[0] - o[0], p[1] - o[1], p[2] - o[2]]);
            a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])
        }).sum();
        for mut t in tris {
            if volume < 0.0 { t.swap(1, 2); }
            positions.extend(t.iter().flatten().map(|v| *v as f32));
        }
    };
    let along_v = |[u, z]: [f64; 2], v: f64| [mid + u, v, z];
    let along_u = |[v, z]: [f64; 2], u: f64| [mid + u, v, z];

    // Corpo: piede con il bordo per le staffe, due guide e in mezzo la gola della vite.
    let (foot, bed, slot, seat) = (half + 5.0 * k, half - 1.5 * k, 0.28 * half, floor - 0.52 * base);
    solid(&[[-foot, z0], [foot, z0], [foot, z0 + 0.22 * base], [bed, z0 + 0.36 * base], [bed, seat], [-bed, seat], [-bed, z0 + 0.36 * base], [-foot, z0 + 0.22 * base]], front, back, &along_v);
    let (rail, edge) = (bed - 0.8 * k, 1.5 * k);
    for side in [-1.0, 1.0] {
        solid(&[[side * slot, seat], [side * rail, seat], [side * rail, floor - edge], [side * (rail - edge), floor], [side * slot, floor]], front, back, &along_v);
    }
    // Vite nella gola, piastra che la regge e quadro della manovella.
    let round = |n: u32, r: f64| (0..n).map(|i| { let (s, c) = (std::f64::consts::TAU * (f64::from(i) + 0.5) / f64::from(n)).sin_cos(); [r * c, screw_z + r * s] }).collect::<Vec<_>>();
    let plate = front - 9.0 * k;
    solid(&[[-bed - k, z0 + 0.1 * base], [bed + k, z0 + 0.1 * base], [bed + k, floor - 0.12 * base], [bed - 2.0 * k, floor - 0.03 * base], [2.0 * k - bed, floor - 0.03 * base], [-bed - k, floor - 0.12 * base]], plate, front, &along_v);
    solid(&round(24, 0.17 * base), front, v1 + jaw / 2.0, &along_v);
    solid(&round(24, 0.21 * base), plate - 4.0 * k, plate, &along_v);
    solid(&round(4, 0.18 * base), plate - 16.0 * k, plate - 4.0 * k, &along_v);

    // Ganasce: la piastra riportata tocca il pezzo e arriva in cima, il corpo dietro è appena più basso.
    let (face, step, bevel) = (7.0 * k, (2.0 * k).min(0.2 * tall), (4.0 * k).min(0.3 * tall));
    let (shoulder, body) = (top - step, half - 0.8 * k);
    for (at, out) in [(v0, -1.0), (v1, 1.0)] {
        let v = |d: f64| at + out * d;
        let chip = 0.6 * step;
        solid(&[[v(0.0), floor], [v(face), floor], [v(face), top - chip], [v(face - chip), top], [v(0.0), top]], -half, half, &along_u);
        // La fissa è un blocco, la mobile scende verso la vite.
        let (flat, low) = if out > 0.0 { (jaw - bevel, shoulder - bevel) } else { (0.5 * jaw, floor + 0.45 * (shoulder - floor)) };
        solid(&[[v(face), floor], [v(jaw), floor], [v(jaw), low], [v(flat), shoulder], [v(face), shoulder]], -body, body, &along_u);
    }
    if bottom > floor {
        let wide = 10f64.min(0.35 * (v1 - v0));
        for (a, b) in [(v0, v0 + wide), (v1 - wide, v1)] { solid(&[[a, floor], [b, floor], [b, bottom], [a, bottom]], -half, half, &along_u); }
    }
    Mesh { positions, indices: None, normals: None, slack: None }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    /// Piccolo, medio, grande e stretto, nei due versi: ganasce a contatto, niente dentro il pezzo, solidi chiusi con le facce in fuori.
    #[test]
    fn vise_closes_on_the_stock() {
        for size in [[8.0, 6.0, 5.0], [90.0, 60.0, 25.0], [600.0, 400.0, 80.0], [300.0, 12.0, 20.0]] {
            let stock = Bounds { min: [-7.0, 11.0, -size[2]], max: [size[0] - 7.0, size[1] + 11.0, 0.0] };
            for axis in [ViseAxis::X, ViseAxis::Y] {
                for (grip, rise) in [(1.0, 0.0), (1.0, 10.0), (4.0, 0.0), (4.0, 25.0)] {
                    let m = Shape::Vise { axis, grip, rise }.mesh(&stock);
                    let what = format!("{size:?} {axis:?} {grip} {rise}");
                    let tris: Vec<[Vec3; 3]> = m.positions.chunks(9).map(|t| [0, 1, 2].map(|i| [0, 1, 2].map(|k| f64::from(t[i * 3 + k])))).collect();
                    assert!(tris.len() < 450, "{what}: {} triangoli", tris.len());
                    let (c, across) = if axis == ViseAxis::X { (0, 1) } else { (1, 0) };
                    let bottom = stock.min[2];
                    let top = tris.iter().flatten().map(|p| p[2]).fold(f64::MIN, f64::max);
                    assert!((top - bottom - grip).abs() < 1e-4, "{what}: cima {top}");
                    // Sopra il fondo del pezzo: la faccia più vicina da una parte e dall'altra è la sua, larga almeno quanto lui.
                    let high = || tris.iter().filter(|t| t.iter().any(|p| p[2] > bottom + 1e-3)).flatten();
                    let center = (stock.min[c] + stock.max[c]) / 2.0;
                    let near = |side: f64| high().filter(|p| (p[c] - center) * side > 0.0).map(|p| (p[c] - center) * side).fold(f64::MAX, f64::min);
                    for side in [-1.0, 1.0] { assert!((near(side) - size[c] / 2.0).abs() < 1e-4, "{what}: {}", near(side)); }
                    let wide = high().map(|p| (p[across] - (stock.min[across] + stock.max[across]) / 2.0).abs()).fold(0.0, f64::max);
                    assert!(wide * 2.0 >= size[across] - 1e-4, "{what}");
                    // Ogni lato orientato ha il suo gemello.
                    let mut edges: HashMap<[[u64; 3]; 2], i32> = HashMap::new();
                    for t in &tris { for i in 0..3 {
                        let [a, b] = [t[i], t[(i + 1) % 3]].map(|p| p.map(f64::to_bits));
                        *edges.entry([a, b]).or_default() += 1;
                        *edges.entry([b, a]).or_default() -= 1;
                    } }
                    assert!(edges.values().all(|n| *n == 0), "{what}: aperta");
                }
            }
        }
        // Le facce guardano fuori: la cima delle ganasce in su, il fondo in giù, per tutti e due i versi.
        for axis in [ViseAxis::X, ViseAxis::Y] {
            let m = Shape::Vise { axis, grip: 5.0, rise: 10.0 }.mesh(&Bounds { min: [0.0; 3], max: [90.0, 60.0, 20.0] });
            let up = |t: &[f32]| (t[3] - t[0]) * (t[7] - t[1]) - (t[4] - t[1]) * (t[6] - t[0]);
            let flat = |z: f32| m.positions.chunks(9).filter(move |t| [2, 5, 8].iter().all(|i| (t[*i] - z).abs() < 1e-4)).map(up).collect::<Vec<_>>();
            assert!(!flat(5.0).is_empty() && flat(5.0).iter().all(|n| *n > 0.0), "{axis:?}");
            let low = m.positions.chunks(3).map(|p| p[2]).fold(f32::MAX, f32::min);
            assert!(!flat(low).is_empty() && flat(low).iter().all(|n| *n < 0.0), "{axis:?}");
        }
    }
}
