//! Modelli del setup: grezzo, staffaggio, pezzo finito.
//! Una mesh è un array di posizioni (+ indici opzionali). STL binario e ASCII letto qui; STEP lo tessella solidcore.

pub use crate::gcode::Bounds;
pub use crate::vise::{Shape, ViseAxis};
use crate::i18n::tr;
use crate::{Vec3, js, tk};
use serde::{Deserialize, Serialize, Serializer};
use std::collections::HashMap;

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum ModelRole { #[default] Stock, Fixture, Part, Jaw }
/// Ruoli con il nome. Le prime tre sono quelle della prima versione; «Griffa» (tornio) è una griffa da ripetere attorno all'asse.
pub const ROLES: [(&str, &str); 4] = [("stock", tk!("Grezzo")), ("fixture", tk!("Staffaggio")), ("part", tk!("Pezzo finito")), ("jaw", tk!("Griffa"))];
pub const ROLE_COLORS: [(&str, &str); 4] = [("stock", "#b9bec6"), ("fixture", "#7d8a99"), ("part", "#34c759"), ("jaw", "#7d8a99")];
pub const MODEL_ACCEPT: &str = ".step,.stp,.iges,.igs,.brep,.stl";


/// I Float32Array di JavaScript diventano numeri a 64 bit: così il JSON ha gli stessi valori esatti.
fn f32s<S: Serializer>(v: &[f32], s: S) -> Result<S::Ok, S::Error> { s.collect_seq(v.iter().map(|&x| x as f64)) }
fn opt_f32s<S: Serializer>(v: &Option<Vec<f32>>, s: S) -> Result<S::Ok, S::Error> {
    match v { Some(v) => f32s(v, s), None => s.serialize_none() }
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Mesh {
    /// x,y,z consecutivi, in mm.
    #[serde(serialize_with = "f32s")]
    pub positions: Vec<f32>,
    /// Triangoli (3 indici ciascuno); assenti = vertici già a triple.
    pub indices: Option<Vec<u32>>,
    /// Normali per vertice; assenti = ombreggiatura a facce piatte.
    #[serde(default, skip_serializing_if = "Option::is_none", serialize_with = "opt_f32s")]
    pub normals: Option<Vec<f32>>,
    /// STEP: per triangolo, di quanto può scostarsi (mm) da una superficie che le normali ai vertici non bastano a giudicare;
    /// 0 dove bastano, vuoto se bastano ovunque. Assente: STL, o STEP letto da una versione precedente.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub slack: Option<Vec<f32>>,
}

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct ModelTransform { pub position: Vec3, pub rotation: Vec3, pub scale: f64 }
impl Default for ModelTransform { fn default() -> Self { ModelTransform { position: [0.0; 3], rotation: [0.0; 3], scale: 1.0 } } }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Model {
    pub id: String,
    pub name: String,
    pub role: ModelRole,
    pub format: String,
    pub units: String,
    pub mesh: Mesh,
    pub visible: bool,
    pub transparent: bool,
    pub transform: ModelTransform,
    /// Generato dall'app attorno al grezzo: la mesh si rifà a ogni cambio del setup.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<Shape>,
}

impl Mesh {
    /// Una mesh degli esempi: `TMMESH1\0`, quante coordinate, indici, coordinate delle normali e `slack` (u32), poi i valori
    /// in quest'ordine, tutto little-endian a 4 byte. None se i byte non tornano.
    pub fn from_bytes(bytes: &[u8]) -> Option<Mesh> {
        let mut words = bytes.strip_prefix(b"TMMESH1\0")?.as_chunks::<4>().0.iter().copied();
        let mut size = || words.next().map(|w| u32::from_le_bytes(w) as usize);
        let sizes = [size()?, size()?, size()?, size()?];
        if words.len() != sizes.iter().sum::<usize>() { return None; }
        let positions = words.by_ref().take(sizes[0]).map(f32::from_le_bytes).collect();
        let indices = words.by_ref().take(sizes[1]).map(u32::from_le_bytes).collect();
        let normals = words.by_ref().take(sizes[2]).map(f32::from_le_bytes).collect();
        Some(Mesh { positions, indices: Some(indices), normals: Some(normals), slack: Some(words.map(f32::from_le_bytes).collect()) })
    }
}

/// Modello nuovo, STL in mm con trasformazione identica (il chiamante cambia formato e unità se serve).
pub fn create_model(name: &str, mesh: Mesh, role: ModelRole) -> Model {
    Model { id: js::uid(), name: name.into(), role, format: "STL".into(), units: "mm".into(), mesh, visible: true, transparent: role == ModelRole::Part, transform: ModelTransform::default(), shape: None }
}

pub fn triangle_count(mesh: &Mesh) -> usize { mesh.indices.as_ref().map_or(mesh.positions.len() / 9, |i| i.len() / 3) }
pub fn vertex_count(mesh: &Mesh) -> usize { mesh.positions.len() / 3 }
fn corners(mesh: &Mesh, t: usize) -> [usize; 3] {
    match &mesh.indices { Some(i) => [i[t * 3] as usize, i[t * 3 + 1] as usize, i[t * 3 + 2] as usize], None => [t * 3, t * 3 + 1, t * 3 + 2] }
}
fn vertex(p: &[f32], i: usize) -> Vec3 { [p[i * 3] as f64, p[i * 3 + 1] as f64, p[i * 3 + 2] as f64] }

// ---------------- Trasformazione ----------------

/// Matrice 3×3 (per righe) di rotazione Euler XYZ, in gradi, come three.js (Euler 'XYZ').
pub fn rotation_matrix([rx, ry, rz]: Vec3) -> [f64; 9] {
    let (x, y, z) = (rx * std::f64::consts::PI / 180.0, ry * std::f64::consts::PI / 180.0, rz * std::f64::consts::PI / 180.0);
    let (a, b, c, d, e, f) = (x.cos(), x.sin(), y.cos(), y.sin(), z.cos(), z.sin());
    let (ae, af, be, bf) = (a * e, a * f, b * e, b * f);
    [c * e, -c * f, d, af + be * d, ae - bf * d, -b * c, bf - ae * d, be + af * d, a * c]
}

/// Applicatore di punti: scala, poi rotazione, poi traslazione.
pub fn point_mapper(t: ModelTransform) -> impl Fn(Vec3) -> Vec3 {
    let (r, s, [px, py, pz]) = (rotation_matrix(t.rotation), t.scale, t.position);
    move |[x, y, z]| {
        let (x, y, z) = (x * s, y * s, z * s);
        [r[0] * x + r[1] * y + r[2] * z + px, r[3] * x + r[4] * y + r[5] * z + py, r[6] * x + r[7] * y + r[8] * z + pz]
    }
}

/// Riquadro del modello trasformato (campionando al più ~200 000 vertici).
pub fn model_bounds(mesh: &Mesh, transform: &ModelTransform, with_position: bool) -> Bounds {
    let map = point_mapper(if with_position { *transform } else { ModelTransform { position: [0.0; 3], ..*transform } });
    let count = vertex_count(mesh);
    let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for i in (0..count).step_by(1.max(count / 200000)) {
        let v = map(vertex(&mesh.positions, i));
        for k in 0..3 { if v[k] < min[k] { min[k] = v[k]; } if v[k] > max[k] { max[k] = v[k]; } }
    }
    Bounds { min, max }
}

pub fn union_bounds<'a>(models: impl IntoIterator<Item = (&'a Mesh, &'a ModelTransform)>) -> Bounds {
    let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for (mesh, t) in models {
        let b = model_bounds(mesh, t, true);
        for k in 0..3 { if b.min[k] < min[k] { min[k] = b.min[k]; } if b.max[k] > max[k] { max[k] = b.max[k]; } }
    }
    Bounds { min, max }
}

/// Punto del riquadro: ix, iy ∈ {0,1,2} (min/centro/max), iz ∈ {0,1,2} (sotto/centro/sopra).
pub fn box_point(b: &Bounds, ix: u8, iy: u8, iz: u8) -> Vec3 {
    let pick = |a: f64, b: f64, i: u8| match i { 0 => a, 1 => (a + b) / 2.0, _ => b };
    [pick(b.min[0], b.max[0], ix), pick(b.min[1], b.max[1], iy), pick(b.min[2], b.max[2], iz)]
}

/// Sposta il modello in modo che il punto scelto del suo riquadro coincida con `target`.
pub fn align_model(model: &mut Model, ix: u8, iy: u8, iz: u8, target: Vec3) {
    let p = box_point(&model_bounds(&model.mesh, &model.transform, false), ix, iy, iz);
    let r = |v: f64| js::round(v * 1e6) / 1e6;
    model.transform.position = [r(target[0] - p[0]), r(target[1] - p[1]), r(target[2] - p[2])];
}

// ---------------- Mesh di base ----------------

pub fn box_mesh(min: Vec3, max: Vec3) -> Mesh {
    let ([x0, y0, z0], [x1, y1, z1]) = (min, max);
    let positions = [x0, y0, z0, x1, y0, z0, x1, y1, z0, x0, y1, z0, x0, y0, z1, x1, y0, z1, x1, y1, z1, x0, y1, z1].map(|v| v as f32).to_vec();
    let indices = vec![
        0, 2, 1, 0, 3, 2, // sotto
        4, 5, 6, 4, 6, 7, // sopra
        0, 1, 5, 0, 5, 4, // fronte (−Y)
        1, 2, 6, 1, 6, 5, // destra (+X)
        2, 3, 7, 2, 7, 6, // retro (+Y)
        3, 0, 4, 3, 4, 7, // sinistra (−X)
    ];
    Mesh { positions, indices: Some(indices), normals: None, slack: None }
}

pub fn merge_meshes(list: &[Mesh]) -> Mesh {
    let with_normals = !list.is_empty() && list.iter().all(|m| m.normals.as_ref().is_some_and(|n| n.len() == m.positions.len()));
    let (mut positions, mut indices, mut normals) = (Vec::new(), Vec::new(), Vec::new());
    for m in list {
        let vo = (positions.len() / 3) as u32;
        positions.extend_from_slice(&m.positions);
        if with_normals { normals.extend_from_slice(m.normals.as_ref().unwrap()); }
        match &m.indices { Some(i) => indices.extend(i.iter().map(|x| x + vo)), None => indices.extend(vo..vo + (m.positions.len() / 3) as u32) }
    }
    Mesh { positions, indices: Some(indices), normals: with_normals.then_some(normals), slack: None }
}
pub fn merge_boxes(boxes: &[(Vec3, Vec3)]) -> Mesh { merge_meshes(&boxes.iter().map(|&(a, b)| box_mesh(a, b)).collect::<Vec<_>>()) }


// ---------------- STL ----------------

/// Legge uno STL binario o ASCII. Vertici duplicati uniti per coordinate.
pub fn parse_stl(buffer: &[u8]) -> Result<Mesh, String> {
    let u32_at = |o: usize| u32::from_le_bytes(buffer[o..o + 4].try_into().unwrap());
    let binary = buffer.len() >= 84 && 84 + u32_at(80) as u64 * 50 == buffer.len() as u64;
    let raw: Vec<f64> = if binary {
        let n = u32_at(80) as usize;
        (0..n).flat_map(|t| (0..9).map(move |k| 84 + t * 50 + 12 + k * 4)).map(|o| f32::from_le_bytes(buffer[o..o + 4].try_into().unwrap()) as f64).collect()
    } else {
        let text = String::from_utf8_lossy(buffer);
        if !re!(r"(?i)^\s*solid").is_match(&text) { return Err(tr("STL non valido").into()); }
        let raw: Vec<f64> = re!(r"vertex\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)\s+([-+0-9.eE]+)").captures_iter(&text).flat_map(|m| [js::num(&m[1]), js::num(&m[2]), js::num(&m[3])]).collect();
        if raw.len() % 9 != 0 { return Err(tr("STL ASCII incompleto").into()); }
        raw
    };
    if raw.is_empty() { return Err(tr("STL vuoto").into()); }
    if raw.iter().any(|v| !v.is_finite()) { return Err(tr("STL con coordinate non valide").into()); }
    // Unione dei vertici coincidenti (−0 e 0 sono la stessa chiave, come la stringa di JavaScript).
    let mut lookup: HashMap<[u64; 3], u32> = HashMap::new();
    let (mut positions, mut indices) = (Vec::new(), Vec::with_capacity(raw.len() / 3));
    for v in raw.chunks(3) {
        let key = [v[0] + 0.0, v[1] + 0.0, v[2] + 0.0].map(f64::to_bits);
        let id = *lookup.entry(key).or_insert_with(|| { positions.extend(v.iter().map(|&x| x as f32)); (positions.len() / 3 - 1) as u32 });
        indices.push(id);
    }
    Ok(Mesh { positions, indices: Some(indices), normals: None, slack: None })
}

// ---------------- Rasterizzazione ----------------

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Grid { pub nx: usize, pub ny: usize, pub cell: f64, pub ox: f64, pub oy: f64 }
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Raster { #[serde(serialize_with = "f32s")] pub top: Vec<f32>, #[serde(serialize_with = "f32s")] pub bottom: Vec<f32> }

/// Rasterizza i modelli su una griglia XY: per ogni cella la quota massima (sopra) e minima (sotto) incontrate da una
/// retta verticale. Le celle senza materiale restano ±∞.
pub fn rasterize<'a>(models: impl IntoIterator<Item = (&'a Mesh, &'a ModelTransform)>, grid: &Grid) -> Raster {
    let Grid { nx, ny, cell, ox, oy } = *grid;
    let (mut top, mut bottom) = (vec![f32::NEG_INFINITY; nx * ny], vec![f32::INFINITY; nx * ny]);
    for (mesh, t) in models {
        let map = point_mapper(*t);
        for tri in 0..triangle_count(mesh) {
            let [a, b, c] = corners(mesh, tri).map(|i| map(vertex(&mesh.positions, i)));
            let area = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
            if area.abs() < 1e-12 { continue; }
            let lo = |v: f64, o: f64| js::max(&[0.0, ((v - o) / cell - 0.5).ceil()]);
            let hi = |v: f64, o: f64, n: usize| js::min(&[(n as f64) - 1.0, ((v - o) / cell - 0.5).floor()]);
            let (i0, i1) = (lo(js::min(&[a[0], b[0], c[0]]), ox), hi(js::max(&[a[0], b[0], c[0]]), ox, nx));
            let (j0, j1) = (lo(js::min(&[a[1], b[1], c[1]]), oy), hi(js::max(&[a[1], b[1], c[1]]), oy, ny));
            let mut j = j0;
            while j <= j1 {
                let py = oy + (j + 0.5) * cell;
                let mut i = i0;
                while i <= i1 {
                    let px = ox + (i + 0.5) * cell;
                    let w0 = ((b[0] - px) * (c[1] - py) - (c[0] - px) * (b[1] - py)) / area;
                    let w1 = ((c[0] - px) * (a[1] - py) - (a[0] - px) * (c[1] - py)) / area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 >= -1e-9 && w1 >= -1e-9 && w2 >= -1e-9 {
                        let (z, k) = (w0 * a[2] + w1 * b[2] + w2 * c[2], j as usize * nx + i as usize);
                        if z > top[k] as f64 { top[k] = z as f32; }
                        if z < bottom[k] as f64 { bottom[k] = z as f32; }
                    }
                    i += 1.0;
                }
                j += 1.0;
            }
        }
    }
    Raster { top, bottom }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn stl_ascii_and_binary_agree() {
        let ascii = b"solid t\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 -0\nendloop\nendfacet\nendsolid\n";
        let a = parse_stl(ascii).unwrap();
        let mut bin = vec![0u8; 80];
        bin.extend(1u32.to_le_bytes());
        bin.extend([0f32; 3].iter().chain(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]).flat_map(|v| v.to_le_bytes()));
        bin.extend([0u8; 2]);
        assert_eq!(parse_stl(&bin).unwrap(), a);
        assert_eq!(parse_stl(b"ciao"), Err("STL non valido".into()));
    }
}
