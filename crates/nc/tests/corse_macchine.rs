//! Le macchine di base con modello percorrono ogni corsa senza che i corpi in `[collisioni]` si tocchino: stesse mesh
//! alleggerite e stessa tolleranza del controllo dell'app (`src/machine_check.rs`).

use std::path::Path;

use tm_nc::collide::{Bvh, hits};
use tm_nc::package::{load_meshes, read_package, simplify};

/// Coppie già a contatto con gli assi a zero (guide e vite della Z sul basamento): l'app non le controlla mai.
/// Una coppia nuova qui dentro è un corpo che si crede controllato e non lo è.
const EXCLUDED: [(&str, &str, &str); 4] = [
    ("base-3d-lathe-flat", "z_carriage", "base_link"),
    ("base-3d-lathe-slant-c", "z_carriage", "base_link"),
    ("base-3d-vmc-3x", "spindle_head", "base_link"),
    ("base-3d-vmc-4x-a", "spindle_head", "base_link"),
];

// shortcut: un asse alla volta con gli altri a zero; gli urti che nascono solo da due assi insieme (la testa bassa sul
// divisore della 4 assi) sono veri e li trova l'app lungo il programma.
#[test]
fn base_machines_travel_without_hits() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("macchine");
    let mut ids: Vec<String> = std::fs::read_dir(&root).unwrap().map(|e| e.unwrap()).filter(|e| e.path().is_dir()).map(|e| e.file_name().into_string().unwrap()).collect();
    ids.sort();
    assert_eq!(ids.len(), 8, "{ids:?}");
    let (mut excluded, mut bad) = (Vec::new(), Vec::new());
    for id in &ids {
        let p = read_package(&root.join(id), id).unwrap();
        let meshes = load_meshes(&root.join(id), &p.urdf).unwrap();
        let bodies = |names: &[String]| -> Vec<(String, Bvh)> {
            names.iter().map(|n| {
                let mesh = &meshes.iter().find(|(l, _)| l == n).unwrap_or_else(|| panic!("{id}: {n} senza mesh")).1;
                (n.clone(), Bvh::from_mesh(&simplify(mesh, 2.0), &|q| q))
            }).collect()
        };
        let (tool, work) = (bodies(&p.tool_side), bodies(&p.work_side));
        // La prima posa è a zero; poi ogni asse da min a max (20 mm o 5°) e ogni stazione della torretta.
        let mut poses = vec![("zero".to_string(), p.joints(&[0.0; 6]))];
        for a in &p.machine.axes {
            let k = "XYZABC".find(a.name.as_str()).unwrap();
            let n = ((a.max - a.min) / if k > 2 { 5.0 } else { 20.0 }).ceil() as usize;
            for i in 0..=n {
                let mut c = [0.0; 6];
                c[k] = a.min + (a.max - a.min) * i as f64 / n as f64;
                poses.push((format!("{}{:.0}", a.name, c[k]), p.joints(&c)));
            }
        }
        if let Some((_, step)) = &p.turret {
            for station in 1..=(std::f64::consts::TAU / step).round() as usize {
                let mut q = p.joints(&[0.0; 6]);
                q.extend(p.turret_at(station as f64));
                poses.push((format!("stazione {station}"), q));
            }
        }
        for (a, ba) in &tool {
            for (b, bb) in &work {
                let mut at = poses.iter().filter(|(_, q)| hits(ba, bb, &p.urdf.pose(a, q).inverse().mul(&p.urdf.pose(b, q)), 0.05)).map(|(n, _)| n.as_str());
                match at.next() {
                    None => {}
                    Some("zero") => excluded.push((id.clone(), a.clone(), b.clone())),
                    Some(first) => bad.push(format!("{id}: {a} contro {b} a {first} e in altre {} pose", at.count())),
                }
            }
        }
    }
    assert!(bad.is_empty(), "{bad:#?}");
    assert_eq!(excluded.iter().map(|(m, a, b)| (m.as_str(), a.as_str(), b.as_str())).collect::<Vec<_>>(), EXCLUDED);
}
