//! Lettura dei file modello (`modelImport.ts`): STL con il lettore del nucleo, STEP con il kernel
//! solidcore di Solidcraft (lettura, B-rep e tessellazione) nello stesso processo, al posto di tm-step.

use tm_nc::collide::Bvh;
use tm_nc::i18n::tr;
use tm_nc::models::{Mesh, parse_stl};
use tm_nc::trf;

pub const MODEL_EXTENSIONS: [&str; 6] = ["step", "stp", "iges", "igs", "brep", "stl"];
pub const MAX_MODEL_BYTES: u64 = 300 * 1024 * 1024;

pub struct ReadModel {
    pub mesh: Mesh,
    pub format: &'static str,
    pub units: &'static str,
}

/// La fase mostrata nella barra di stato mentre si legge (`onPhase`).
pub fn phase(name: &str) -> &'static str {
    if name.to_ascii_lowercase().ends_with(".stl") { tr("lettura stl") } else { tr("tessellazione step") }
}

pub fn read_model(name: &str, bytes: &[u8]) -> Result<ReadModel, String> {
    let ext = name.rsplit('.').next().unwrap_or("").to_ascii_lowercase();
    match ext.as_str() {
        "stl" => Ok(ReadModel { mesh: parse_stl(bytes)?, format: "STL", units: "mm (assunti)" }),
        "step" | "stp" => Ok(ReadModel { mesh: step_mesh(&String::from_utf8_lossy(bytes))?, format: "STEP", units: "mm" }),
        "iges" | "igs" | "brep" => Err(tr("IGES e BREP non sono ancora supportati: esporta il modello in STEP o STL").into()),
        _ => Err(tr("Formato non supportato: usa STEP o STL").into()),
    }
}

/// Legge un file in un thread con lo stack grande che serve al kernel (valuta le superfici in ricorsione);
/// un errore interno del kernel diventa un messaggio, non la chiusura dell'app.
pub fn read_in_background(name: String, bytes: Vec<u8>) -> std::thread::JoinHandle<Result<ReadModel, String>> {
    std::thread::Builder::new()
        .stack_size(64 << 20)
        .spawn(move || {
            std::panic::catch_unwind(|| read_model(&name, &bytes)).unwrap_or_else(|_| Err(tr("Errore interno del lettore STEP su questo file").into()))
        })
        .expect("thread di lettura")
}

const MAX_BODIES: usize = 512;
const MAX_TRIANGLES: usize = 2_000_000;
/// Facce fitte: corda di 0,01 mm, perché nel confronto col pezzo finito un errore di pochi centesimi su un foro o un albero
/// si veda; più larga se i triangoli del file sono troppi, e in fondo quella della vista. I modelli salvati di un programma
/// stanno in 50 MB (`Store::models_write`), e 250 000 triangoli ne prendono 19.
const FINE_CHORDS: [f64; 3] = [0.01, 0.015, 0.05];
const FINE_TRIANGLES: usize = 250_000;
/// Triangoli stimati oltre i quali le facce fitte non si provano nemmeno: su un pezzo enorme riempirebbero la memoria prima
/// che `FINE_TRIANGLES` possa fermarle.
const MAX_WORK: f64 = 5e6;
/// Punti al più in cui si misura una faccia (`straying`): qualche secondo.
const MAX_SAMPLES: usize = 10_000_000;

/// I solidi del file, già piazzati dall'assieme, tessellati con facce fitte (`FINE_CHORDS`) o, se sono troppe, come li mostra Solidcraft (corda di un millesimo della parte).
/// Come tm-step: un solido non leggibile rifiuta tutto il file (un pezzo con un buco nasconderebbe collisioni) e le
/// superfici aperte contano solo se il file non ha solidi.
fn step_mesh(text: &str) -> Result<Mesh, String> {
    use solidcraft_kernel_solidcore::{FaceKind, MeshTolerance, display_tolerance, face_kinds, step_import};
    type Loose = std::collections::BTreeMap<(usize, u32), Vec<usize>>;
    // shortcut: con i nomi brevi ISO del contesto (`GUAC(...)`) solidcore non trova le unità e legge mm; da segnalare a solidcore se servisse.
    let import = step_import(text).map_err(|e| trf!("File STEP non valido: {}", e))?;
    if let Some(b) = import.bodies.iter().find(|b| b.refused.is_some()) {
        return Err(trf!("Corpo «{}» non leggibile: {}", b.name, b.refused.as_deref().unwrap_or_default()));
    }
    let has_solids = import.bodies.iter().any(|b| b.closed);
    let bodies: Vec<_> = import.bodies.iter().filter(|b| b.closed || !has_solids).collect();
    if bodies.is_empty() {
        return Err(tr("Il file STEP non contiene solidi leggibili").into());
    }
    if bodies.len() > MAX_BODIES {
        return Err(trf!("Modello con troppi corpi (massimo {})", MAX_BODIES));
    }
    let kinds: Vec<Vec<FaceKind>> = bodies.iter().map(|b| face_kinds(&b.body)).collect();
    let ruled = |k: &FaceKind| matches!(k, FaceKind::Plane | FaceKind::PlaneThrough | FaceKind::Cylinder | FaceKind::Cone);
    // Dove le normali ai vertici dicono quanto una faccia si scosta: altrove possono essere parallele su un'onda intera.
    let plain = |k: &FaceKind| ruled(k) || matches!(k, FaceKind::Sphere | FaceKind::BallPatch | FaceKind::Torus | FaceKind::Mesh);
    let read = |chord: f64, most: usize| {
        // `loose`: i triangoli delle facce, per corpo e faccia, che le normali non bastano a giudicare.
        let (mut positions, mut normals, mut indices, mut loose, mut work) = (vec![], vec![], vec![], Loose::new(), 0.0);
        for (n, (b, kinds)) in bodies.iter().zip(&kinds).enumerate() {
            let view = display_tolerance(b.body.size());
            // Sotto un centomillesimo della misura del corpo solidcore lascia sulle sfere facce sbagliate anche di metri, senza dirlo.
            let chord = view.chord.min(if kinds.iter().all(ruled) { chord } else { chord.max(view.chord * 0.02) });
            let m = b.body.mesh(&MeshTolerance { chord, ..view }).map_err(|e| trf!("Corpo «{}»: {}", b.name, e))?;
            for i in 0..m.triangles.len() {
                let face = m.tri_face.get(i).copied().unwrap_or(u32::MAX);
                if !kinds.get(face as usize).is_some_and(plain) { loose.entry((n, face)).or_default().push(indices.len() / 3 + i); }
            }
            work += m.triangles.len() as f64 * view.chord;
            let base = (positions.len() / 3) as u32;
            positions.extend(m.positions.iter().flat_map(|p| [p.x as f32, p.y as f32, p.z as f32]));
            normals.extend(m.normals.iter().flat_map(|n| [n.x as f32, n.y as f32, n.z as f32]));
            indices.extend(m.triangles.iter().flatten().map(|i| base + i));
            if indices.len() / 3 > most { return Err(tr("Modello troppo grande (massimo 2 milioni di triangoli)").to_string()); }
        }
        // Uno STEP già fatto di triangoli ha le normali delle facce, non della superficie: vale come un STL.
        let normals = (normals.len() == positions.len() && !kinds.iter().flatten().any(|k| *k == FaceKind::Mesh)).then_some(normals);
        Ok((Mesh { positions, indices: Some(indices), normals, slack: Some(vec![]) }, loose, work))
    };
    // Su una superficie a doppia curvatura, il caso peggiore, i triangoli crescono come l'inverso della corda.
    let (coarse, coarse_loose, work) = read(f64::INFINITY, MAX_TRIANGLES)?;
    let fine = FINE_CHORDS.iter().filter(|c| work / **c <= MAX_WORK).find_map(|c| read(*c, FINE_TRIANGLES).ok());
    let (mut mesh, loose) = fine.map_or((coarse, coarse_loose), |m| (m.0, m.1));
    let mut slack = vec![0f32; if loose.is_empty() { 0 } else { tm_nc::models::triangle_count(&mesh) }];
    let corner = |t: usize| [0, 1, 2].map(|k| { let i = mesh.indices.as_ref().map_or(0, |ix| ix[t * 3 + k] as usize); [0, 1, 2].map(|k| f64::from(mesh.positions[i * 3 + k])) });
    for ((n, face), tris) in loose {
        let body = &bodies[n].body;
        // Quella che non si riesce a misurare vale quanto la corda della vista: il confronto la darà per incerta.
        let stray = straying(body, face as usize, &Bvh::new(tris.iter().map(|t| corner(*t)).collect())).map_or(display_tolerance(body.size()).chord, |d| d * 1.2);
        for t in tris { slack[t] = stray as f32; }
    }
    mesh.slack = Some(slack);
    Ok(mesh)
}

/// Quanto la superficie esatta di una faccia si scosta al più dai suoi triangoli, mm. Il tassellatore non lo garantisce:
/// guarda in pochi punti, e una fossetta fra l'uno e l'altro sparisce. Qui se ne prendono due per ogni intervallo fra i nodi
/// della spline: sulla cima dell'onda più stretta possibile ne perdono al più un settimo, e chi chiama ne tiene conto. Solo
/// dove la faccia c'è: dove è tagliata i triangoli distano quanto il pezzo che manca. `None` se non si può valutare.
fn straying(body: &solidcraft_kernel_solidcore::Body, face: usize, tris: &Bvh) -> Option<f64> {
    use rayon::prelude::*;
    use solidcraft_geom::tess::EvalSurface;
    let f = body.record().faces.get(face)?;
    let surface = solidcore_ops::face_surface::eval_surface(f.parameters(), f.domain).ok()?.0;
    let (knots, spline) = match &surface {
        EvalSurface::Plane { .. } => return Some(0.0),
        EvalSurface::Nurbs { knots, .. } => (knots.concat(), true),
        EvalSurface::Revolved { profile, .. } => (profile.knots.clone(), false),
    };
    let steps = |lo: f64, hi: f64| {
        let mut cuts: Vec<f64> = [lo, hi].into_iter().chain(knots.iter().copied().filter(|k| *k > lo && *k < hi)).collect();
        cuts.sort_by(f64::total_cmp);
        cuts.dedup();
        let each = 32usize.div_ceil(cuts.len().max(2) - 1).max(2);
        // Non a metà: il tassellatore divide in due, e su un suo vertice lo scostamento è zero.
        cuts.windows(2).flat_map(|w| (0..each).map(|i| w[0] + (w[1] - w[0]) * (i as f64 + 0.382) / each as f64)).collect::<Vec<f64>>()
    };
    let far = |points: Vec<[f64; 3]>| points.par_iter().map(|p| tris.distance(*p)).reduce(|| 0.0, f64::max);
    let [us, vs] = f.domain.map(|d| steps(d[0], d[1]));
    if us.len().saturating_mul(vs.len()) > MAX_SAMPLES { return None; }
    // Una faccia non tagliata: tutti i punti sono suoi, e su una rete grande i tratti di `v_spans` costano 7 ms per linea.
    if spline && solidcore_ops::face_surface::rectangular_trim(f, f.domain) {
        return Some(far(us.par_iter().flat_map_iter(|&u| vs.iter().map(move |&v| (u, v))).map(|(u, v)| { let p = surface.eval(u, v).0; [p.x, p.y, p.z] }).collect()));
    }
    let points = body.with_trimmed_face(face, |t| {
        let [u, v] = t.uv_bounds();
        let (us, vs) = (steps(u[0], u[1]), steps(v[0], v[1]));
        if us.len().saturating_mul(vs.len()) > MAX_SAMPLES { return None; }
        let mut out = vec![];
        for u in us {
            let spans = t.v_spans(u)?;
            for v in vs.iter().filter(|v| spans.iter().any(|s| (s[0]..=s[1]).contains(*v))) { out.push(t.sample([u, *v])?.point); }
        }
        Some(out)
    }).ok()???;
    (!points.is_empty()).then(|| far(points))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// La piastra con 100 fori dei test di conformità STEP di Solidcraft: lo stesso ingombro di tm-step.
    #[test]
    fn step_plate_reads_like_tm_step() {
        let bytes = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/plate_100_holes.step")).unwrap();
        let read = read_in_background("piastra.step".into(), bytes).join().unwrap().unwrap();
        assert_eq!((read.format, read.units), ("STEP", "mm"));
        let b = tm_nc::models::model_bounds(&read.mesh, &Default::default(), true);
        for i in 0..3 {
            assert!((b.min[i] - [0.0, 0.0, 0.0][i]).abs() < 1e-3 && (b.max[i] - [100.0, 100.0, 10.0][i]).abs() < 1e-3, "{:?} {:?}", b.min, b.max);
        }
        assert_eq!(tm_nc::models::triangle_count(&read.mesh), 57_500);
        // Un solido con due facce non ricostruibili rifiuta il file, con il motivo.
        let rod = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/rod_doubled_edge.step")).unwrap();
        let err = read_in_background("rod.step".into(), rod).join().unwrap().err().unwrap_or_default();
        assert!(err.starts_with("Corpo «Rod» non leggibile"), "{err}");
        assert!(read_model("x.igs", b"").err().is_some_and(|e| e.starts_with("IGES e BREP")));
    }
    /// Le pareti spline portano quanto si scostano, le facce piane zero; un pezzo di soli piani e cilindri niente.
    #[test]
    fn spline_walls_carry_their_error() {
        use solidcraft_kernel_solidcore as k;
        use cad_values::{Loop2, Plane, Seg2, Vec2, Vec3};
        let square = |z: f64, h: f64| {
            let at = |i: usize| { let q = [[-h, -h], [h, -h], [h, h], [-h, h]][i % 4]; Vec2::new(q[0], q[1]) };
            (Plane { origin: Vec3::new(0.0, 0.0, z), ..Plane::XY }, Loop2 { segs: (0..4).map(|i| Seg2::Line { a: at(i), b: at(i + 1) }).collect() })
        };
        let body = k::loft(&[square(0.0, 40.0), square(50.0, 60.0), square(100.0, 40.0)]).unwrap();
        let read = |b: &k::Body| read_in_background("p.step".into(), k::step_export(&[b], "p").unwrap().into_bytes()).join().unwrap().unwrap().mesh;
        let m = read(&body);
        let (p, slack) = (&m.positions, m.slack.as_ref().unwrap());
        assert_eq!(slack.len(), tm_nc::models::triangle_count(&m));
        for (t, s) in m.indices.as_ref().unwrap().chunks_exact(3).zip(slack) {
            let z = [0, 1, 2].map(|k| p[t[k] as usize * 3 + 2]);
            if z == [z[0]; 3] { assert_eq!(*s, 0.0, "{z:?}") } else { assert!(*s > 0.002 && *s < 0.02, "{z:?} {s}") }
        }
        assert_eq!(read(&k::cylinder(Vec3::new(0.0, 0.0, 0.0), Vec3::new(0.0, 0.0, 1.0), 20.0, 50.0).unwrap()).slack, Some(vec![]));
    }
    /// Una fossetta larga quattro intervalli di una spline di sessanta, che due triangoli piani non vedono, si misura;
    /// una piana no.
    #[test]
    fn a_dimple_between_the_samples_is_measured() {
        use solidcraft_geom::bspline::{HPoint, NurbsSurface};
        let sheet = |deep: f64| {
            let n = 60usize;
            let knots: Vec<f64> = (0..n + 4).map(|i| i.clamp(3, n) as f64 - 3.0).collect();
            let at = |i: usize| (0..3).map(|k| knots[i + 1 + k]).sum::<f64>() / 3.0;
            let ctrl = (0..n * n).map(|k| HPoint { x: at(k / n), y: at(k % n), z: if k == 20 * n + 33 { -deep } else { 0.0 }, w: 1.0 }).collect();
            solidcraft_kernel_solidcore::nurbs_sheet(&NurbsSurface::from_homogeneous([3, 3], [knots.clone(), knots], ctrl).unwrap()).unwrap()
        };
        let flat = |w: f64| Bvh::new(vec![[[0.0; 3], [w, 0.0, 0.0], [w, 57.0, 0.0]], [[0.0; 3], [w, 57.0, 0.0], [0.0, 57.0, 0.0]]]);
        // In cima una sola quota di controllo vale (2/3)² di quanto è spostata.
        let d = straying(&sheet(0.3), 0, &flat(57.0)).unwrap();
        assert!(d * 1.2 > 0.3 * 4.0 / 9.0 && d < 0.3 * 4.0 / 9.0 + 1e-6, "{d}");
        assert!(straying(&sheet(0.0), 0, &flat(57.0)).unwrap() < 1e-9);
        assert_eq!(straying(&sheet(0.0), 7, &flat(57.0)), None);
    }
    /// Di una parete chiusa e alta resta una striscia: la superficie tagliata via, di fronte lungo la normale, non conta.
    #[test]
    fn a_cut_wall_counts_only_where_it_is() {
        use {cad_values::{Loop2, Plane, Vec2, Vec3}, solidcraft_kernel_solidcore as k};
        let ring = |z: f64, r: f64| (Plane { origin: Vec3::new(0.0, 0.0, z), ..Plane::XY }, Loop2::circle(Vec2::new(0.0, 0.0), r));
        let cut = |a: k::Body, lo: [f64; 3], hi: [f64; 3]| k::boolean(&a, &k::box_solid(Vec3::new(lo[0], lo[1], lo[2]), Vec3::new(hi[0], hi[1], hi[2])).unwrap(), k::BoolOp::Cut).unwrap().unwrap();
        let body = cut(cut(k::loft(&[ring(-200.0, 30.0), ring(-50.0, 45.0), ring(100.0, 25.0)]).unwrap(), [-99.0, -99.0, -180.0], [5.0, 99.0, 200.0]), [-99.0, -99.0, -180.0], [99.0, 5.0, 200.0]);
        let mesh = read_in_background("p.step".into(), k::step_export(&[&body], "p").unwrap().into_bytes()).join().unwrap().unwrap().mesh;
        let most = mesh.slack.unwrap().into_iter().fold(0.0, f32::max);
        assert!(most > 0.002 && most < 0.02, "{most}");
    }
    /// Uno STEP già fatto di triangoli non porta normali: sarebbero quelle delle facce, e una curva passerebbe per esatta.
    #[test]
    fn a_tessellated_step_is_like_an_stl() {
        let head = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/third_party/solidcraft/crates/kernel-solidcore/embedded/tests/step-conformance/washer.step")).unwrap();
        let text = format!("{}#200=COORDINATES_LIST('',4,((0.,0.,0.),(9.,0.,0.),(0.,9.,0.),(0.,0.,9.)));\n#201=TRIANGULATED_SURFACE_SET('t',#200,4,(),(),((1,3,2),(1,2,4),(2,3,4),(3,1,4)));\n\
            #202=CARTESIAN_POINT('',(0.,0.,0.));\n#203=DIRECTION('',(0.,0.,1.));\n#204=DIRECTION('',(1.,0.,0.));\n#205=AXIS2_PLACEMENT_3D('',#202,#203,#204);\n\
            #206=TESSELLATED_SHAPE_REPRESENTATION('',(#205,#201),#5);\n#207=SHAPE_DEFINITION_REPRESENTATION(#13,#206);\nENDSEC;\nEND-ISO-10303-21;\n", &head[..head.find("#14=").unwrap()]);
        let mesh = read_in_background("t.step".into(), text.into_bytes()).join().unwrap().unwrap().mesh;
        assert_eq!((tm_nc::models::triangle_count(&mesh), mesh.normals, mesh.slack), (4, None, Some(vec![])));
    }
    /// Un file con troppe facce a 0,01 mm si legge con facce più larghe, ma non quanto quelle della vista.
    #[test]
    fn huge_curved_part_falls_back() {
        use solidcraft_kernel_solidcore as k;
        let ball = k::sphere(cad_values::Vec3::new(0.0, 0.0, 0.0), 500.0).unwrap();
        let text = k::step_export(&[&ball], "palla").unwrap().into_bytes();
        let read = tm_nc::models::triangle_count(&read_in_background("palla.step".into(), text).join().unwrap().unwrap().mesh);
        let view = k::display_tolerance(ball.size());
        let count = |chord: f64| ball.mesh(&k::MeshTolerance { chord, ..view }).unwrap().triangles.len();
        assert!(count(0.01) > FINE_TRIANGLES && read <= FINE_TRIANGLES && read > 5 * count(view.chord), "{read} {} {}", count(0.01), count(view.chord));
        // Una sfera da 100 m chiederebbe decine di milioni di triangoli: resta quella della vista, senza provarci.
        let ball = k::sphere(cad_values::Vec3::new(0.0, 0.0, 0.0), 50_000.0).unwrap();
        let text = k::step_export(&[&ball], "palla").unwrap().into_bytes();
        let read = tm_nc::models::triangle_count(&read_in_background("palla.step".into(), text).join().unwrap().unwrap().mesh);
        assert!(read < 10_000, "{read}");
        // Una corda troppo piccola per la misura del corpo romperebbe la sfera: 6 mm in meno e facce 240 mm all'interno.
        let ball = k::sphere(cad_values::Vec3::new(0.0, 0.0, 0.0), 950.0).unwrap();
        let text = k::step_export(&[&ball], "palla").unwrap().into_bytes();
        let mesh = read_in_background("palla.step".into(), text).join().unwrap().unwrap().mesh;
        let out = mesh.positions.chunks_exact(3).map(|p| f64::from(p[0])).fold(0.0, f64::min) + 950.0;
        let (p, ix) = (&mesh.positions, mesh.indices.as_ref().unwrap());
        let inside = ix.chunks_exact(3).map(|t| 950.0 - (0..3).map(|k| (t.iter().map(|i| f64::from(p[*i as usize * 3 + k])).sum::<f64>() / 3.0).powi(2)).sum::<f64>().sqrt()).fold(0.0, f64::max);
        assert!(out < 0.01 && inside < 2.0, "{out} {inside}");
    }
}
