//! Cinematica degli assi rotativi per la simulazione del grezzo:
//! orientazione dell'utensile nel sistema del pezzo. XYZ = punta nel pezzo (TCP/RTCP), A B C ne inclinano l'asse;
//! segni ISO 841 (moto dell'utensile rispetto al pezzo), composizione Rz(C)·Ry(B)·Rx(A).

use crate::Vec3;

pub const DEG: f64 = std::f64::consts::PI / 180.0;

/// Asse utensile (versore) nel sistema del pezzo per le posizioni rotative A, B, C in gradi.
pub fn tool_axis(rot: Vec3) -> Vec3 {
    let (a, b, c) = (rot[0] * DEG, rot[1] * DEG, rot[2] * DEG);
    let (x1, y1, z1) = (a.cos() * b.sin(), -a.sin(), a.cos() * b.cos());
    [x1 * c.cos() - y1 * c.sin(), x1 * c.sin() + y1 * c.cos(), z1]
}

/// Asse di un utensile radiale del tornio nel pezzo: lungo X, girato di C (l'angolo dell'utensile attorno al pezzo).
pub fn radial_axis(rot: Vec3) -> Vec3 { let c = rot[2] * DEG; [c.cos(), c.sin(), 0.0] }

/// Rotazione di `deg` gradi attorno all'asse k (0 X, 1 Y, 2 Z) passante per `c`.
pub(crate) fn turn(k: usize, deg: f64, v: Vec3, c: Vec3) -> Vec3 {
    let t = deg * DEG;
    let (cs, sn) = (t.cos(), t.sin());
    let (x, y, z) = (v[0] - c[0], v[1] - c[1], v[2] - c[2]);
    let r = match k { 0 => [x, y * cs - z * sn, y * sn + z * cs], 1 => [x * cs + z * sn, y, -x * sn + z * cs], _ => [x * cs - y * sn, x * sn + y * cs, z] };
    [r[0] + c[0], r[1] + c[1], r[2] + c[2]]
}
/// Angolo «vero» per JavaScript: diverso da 0 e non NaN.
pub(crate) fn nonzero(v: f64) -> bool { v != 0.0 && !v.is_nan() }

/// True se gli angoli lasciano l'asse utensile verticale (nessuna rotazione utile al grezzo).
pub fn is_vertical(axis: Vec3) -> bool { axis[0].abs() < 1e-12 && axis[1].abs() < 1e-12 }

pub fn lerp_rot(a: Vec3, b: Vec3, t: f64) -> Vec3 { [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t] }

/// Massima variazione angolare, gradi, fra due posizioni rotative.
pub fn rot_sweep(a: Vec3, b: Vec3) -> f64 { crate::js::max(&[(b[0] - a[0]).abs(), (b[1] - a[1]).abs(), (b[2] - a[2]).abs()]) }
