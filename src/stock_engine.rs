//! Simulazione del grezzo a mesh: `MeshStockBackend.cxx` (inviluppi convessi dell'utensile sottratti con le booleane
//! di Manifold) e la regia di `OcctSimulation.ts` (checkpoint, collisioni, grezzo all'istante mostrato), in Rust con
//! manifold-rust. Il processo separato del motore diventa due thread: il precalcolo (checkpoint e collisioni su tutto il
//! programma) e la vista (il grezzo al tempo richiesto, dal checkpoint precedente più le passate fino all'utensile).

use std::collections::HashMap;
use std::hash::Hasher;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

use manifold_rust::cross_section::CrossSection;
use manifold_rust::linalg::{Vec2, Vec3 as V};
use rayon::prelude::*;
use manifold_rust::manifold::Manifold;
use manifold_rust::types::{MeshGL, MeshGL64, OpType};
use tm_nc::Vec3;
use tm_nc::collide::{Bvh, Tri};
use tm_nc::engine_cuts::{CutArc, CutPlan, EngineCut, PartKind};
use tm_nc::gcode::Program;
use tm_nc::i18n::tr;

const PI: f64 = std::f64::consts::PI;
/// Passate accodate prima di una sottrazione (le unioni si fanno ad albero, la sottrazione una volta sola).
const BATCH_LIMIT: usize = 96;
const CHECKPOINT_CUTS: usize = 256;
const TILT_CHECKPOINT_CUTS: usize = 64;
/// Con più di tanti triangoli nel grezzo, un checkpoint ogni tante passate inclinate.
const HEAVY_TRIS: usize = 40_000;
const HEAVY_CHECKPOINT_CUTS: usize = 128;
/// Passate di taglio al più fra due checkpoint: il thread della vista ne sottrae al più tante per mostrare un istante.
const RENDER_CUTS: usize = 96;
/// Passate disegnate dalla GPU oltre l'ultimo checkpoint calcolato (`AHEAD_CUTS`).
const AHEAD_CUTS: usize = 512;
/// Passate in più che un lotto prende per finire l'arco in corso.
const ARC_CUTS: usize = 64;
/// Tempo massimo per cui in riproduzione si tiene la stessa superficie (nei test di più: misurano attese su computer carichi).
const HOLD: std::time::Duration = std::time::Duration::from_millis(if cfg!(test) { 6000 } else { 500 });
/// Memoria minima dei checkpoint (`frame_budget`); la prima versione teneva `max(256, min(768, GB di RAM · 48))` MB.
const MIN_FRAME_BUDGET: usize = 384 << 20;
/// shortcut: memoria stimata per triangolo di un solido di Manifold (lati, normali, BVH), non misurata; misurarla se il diradamento sbaglia.
const BYTES_PER_TRI: usize = 200;

// ---------------------------------------------------------------- geometria dell'utensile

/// Segmenti per giro di un cerchio di raggio `r`: poligono inscritto, multiplo di 4 (un lato parallelo al moto).
fn segments(tol: f64, r: f64) -> usize {
    let c = (1.0 / (1.0 + tol / 4.0 / r.max(1e-6))).clamp(-1.0, 1.0);
    let n = (PI / c.acos().max(1e-3)).ceil() as usize;
    n.clamp(16, 512).div_ceil(4) * 4
}

/// Geometria del tagliente: raggio, angolo della punta (0 = nessun cono), raggio di raccordo; `cap`: testa chiusa in
/// cima con lo stesso raccordo (frese per sottosquadri), invece della colonna fino al cielo.
#[derive(Clone, Copy)]
struct Cutter { radius: f64, tip_angle: f64, corner: f64, cap: bool }

impl Cutter {
    fn of(c: &EngineCut) -> Cutter { Cutter { radius: c.radius, tip_angle: c.tip_angle, corner: c.corner_radius, cap: c.undercut } }
    fn cylinder(radius: f64) -> Cutter { Cutter { radius, tip_angle: 0.0, corner: 0.0, cap: false } }
    /// L'utensile ristretto di `s` su tutta la superficie (la punta va alzata di `s` lungo l'asse): solo per i contatti.
    fn shrunk(self, s: f64) -> Cutter { Cutter { radius: self.radius - s, corner: (self.corner - s).max(0.0), ..self } }

    /// Vertici del mezzo profilo (u radiale ≥ 0, h lungo l'asse) dalla punta al cielo `ceiling` (`halfProfile`).
    /// Un cielo sotto la fine del raccordo o del cono tronca il profilo al primo vertice che non gli sta sotto.
    fn half_profile(&self, ceiling: f64, tol: f64) -> Vec<(f64, f64)> {
        let (r, top) = (self.radius, ceiling.max(1e-3));
        let mut v = vec![(0.0, 0.0)];
        let side = if self.tip_angle > 0.0 {
            let h = r / (self.tip_angle.to_radians() / 2.0).tan();
            v.push((r, h));
            h
        } else if self.corner > 1e-9 {
            let (rc, inner) = (self.corner, r - self.corner);
            let m = (segments(tol, rc) / 2).max(6);
            if inner > 1e-9 { v.push((inner, 0.0)); }
            for j in 1..=m {
                let a = PI / 2.0 * j as f64 / m as f64;
                v.push((inner + rc * a.sin(), rc - rc * a.cos()));
            }
            rc
        } else {
            v.push((r, 0.0));
            0.0
        };
        if top < side - 1e-9 {
            let keep = v.iter().skip(1).take_while(|p| p.1 < top).count();
            v.truncate((keep + 2).min(v.len()));
            let last = v[v.len() - 1].1;
            v.push((0.0, last));
            return v;
        }
        if self.cap && self.corner > 1e-9 {
            let (rc, m) = (self.corner, (segments(tol, self.corner) / 2).max(6));
            v.extend((0..=m).map(|j| { let a = PI / 2.0 * j as f64 / m as f64; (r - rc + rc * a.cos(), top - rc + rc * a.sin()) }));
        } else {
            v.push((r, top));
        }
        v.push((0.0, top));
        v
    }
}

/// Posa dell'utensile: punta e asse (versore).
#[derive(Clone, Copy, Debug)]
struct Pose { p: Vec3, axis: Vec3 }

impl Pose {
    fn vertical(p: Vec3) -> Pose { Pose { p, axis: [0.0, 0.0, 1.0] } }
    fn is_vertical(&self) -> bool { self.axis[0].abs() < 1e-12 && self.axis[1].abs() < 1e-12 && self.axis[2] > 0.0 }
    fn along(&self, h: f64) -> Vec3 { [self.p[0] + self.axis[0] * h, self.p[1] + self.axis[1] * h, self.p[2] + self.axis[2] * h] }
}

fn dot(a: Vec3, b: Vec3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }

/// Base ortonormale (asse, e1, e2); con l'asse verticale è Z, X, Y.
fn axes_of(axis: Vec3) -> (Vec3, Vec3, Vec3) {
    let l = dot(axis, axis).sqrt();
    let a = if l > 0.0 { axis.map(|x| x / l) } else { [0.0, 0.0, 1.0] };
    let r = if a[0].abs() > 0.9 { [0.0, 1.0, 0.0] } else { [1.0, 0.0, 0.0] };
    let d = dot(r, a);
    let e1 = [r[0] - a[0] * d, r[1] - a[1] * d, r[2] - a[2] * d];
    let n = dot(e1, e1).sqrt();
    let e1 = e1.map(|x| x / n);
    (a, e1, [a[1] * e1[2] - a[2] * e1[1], a[2] * e1[0] - a[0] * e1[2], a[0] * e1[1] - a[1] * e1[0]])
}

/// Volume spazzato in linea retta fra due pose: inviluppo convesso dell'utensile tassellato nei due estremi (ogni
/// utensile è convesso, quindi è esatto a meno della tassellazione). `len_*`: altezza del cielo lungo l'asse.
fn sweep(t: Cutter, a: Pose, b: Pose, len_a: f64, len_b: f64, tol: f64) -> Manifold {
    let m = [b.p[0] - a.p[0], b.p[1] - a.p[1], b.p[2] - a.p[2]];
    // Con l'asse che gira ogni lato in più pesa sulle unioni, e qui metà della tolleranza è libera: è quella delle passate
    // unite e degli archi (`CutPlanOptions::tolerance`), che con l'asse che gira non si uniscono. I lati ne prendono una
    // parte (freccia tol/2 invece di tol/4). `half_profile` divide un quarto di giro in n/2 parti, il doppio dei lati: per la
    // stessa freccia ne bastano la metà.
    let turning = a.axis != b.axis;
    let (tol, rings) = if turning { (tol * 2.0, tol * 8.0) } else { (tol, tol) };
    let n = segments(tol, t.radius);
    let mut points = Vec::with_capacity(1024);
    for (pose, len) in [(a, len_a), (b, len_b)] {
        let (axis, e1, e2) = axes_of(pose.axis);
        // Un lato del poligono parallelo al moto: le pareti laterali restano piane. Se invece l'asse gira, il poligono dipende
        // solo dalla posa: due passate di seguito hanno gli stessi vertici nella posa in comune. Orientato secondo il moto
        // cambierebbe appena dall'una all'altra, e le due sfere quasi uguali si incrocerebbero in migliaia di schegge.
        let (u, v) = (dot(m, e1), dot(m, e2));
        let phase = if !turning && u.hypot(v) > 1e-9 { v.atan2(u) } else { 0.0 };
        for (pu, ph) in t.half_profile(len, rings) {
            let at = |x: f64, y: f64| {
                let q = [0, 1, 2].map(|i| pose.p[i] + e1[i] * x + e2[i] * y + axis[i] * ph);
                V::new(q[0], q[1], q[2])
            };
            if pu < 1e-9 { points.push(at(0.0, 0.0)); continue; }
            let sides = n.min(segments(tol, pu));
            for i in 0..sides {
                let ang = phase + 2.0 * PI * (i as f64 + 0.5) / sides as f64;
                points.push(at(pu * ang.cos(), pu * ang.sin()));
            }
        }
    }
    Manifold::hull(&points)
}

/// Tornio: la regione del piano (x, z) spazzata dalla sagoma della passata fino alla frazione `f`, ruotata attorno
/// all'asse Z del programma con `turn` lati (gli stessi del grezzo, così le facce combaciano). La parte oltre l'asse
/// (x < 0, sfacciatura oltre il centro) si taglia: è la stessa rivoluzione.
/// Un filetto è fatto di anelli: la sagoma ferma a ogni passo dall'inizio del filetto e alla sua fine, da dove si ritira.
// shortcut: anelli, non un'elica: di fianco il profilo è quello vero, ma le creste non salgono; per il filetto vero serve
// spazzare la sagoma lungo l'elica del passo.
fn turned(c: &EngineCut, f: f64, turn: usize) -> Manifold {
    if let Some(t) = &c.thread {
        let turns = |z: f64| (z - t.from).abs() / t.pitch;
        let (a, b, dz) = (turns(c.from[2]), turns(c.to[2]), c.to[2] - c.from[2]);
        let at = |u: f64| c.silhouette.iter().map(|p| Vec2::new(c.from[0] + (c.to[0] - c.from[0]) * u + p[0], c.from[2] + dz * u + p[1])).collect::<Vec<_>>();
        let revolve = |rings: Vec<Vec<Vec2>>| Manifold::revolve(&rings, turn as i32, 360.0);
        let teeth: Vec<f64> = ((a - 1e-6).ceil() as i64..=(a + (b - a) * f + 1e-6).floor() as i64).map(|k| (k as f64 - a) / (b - a)).collect();
        // I denti vicini si toccano: una rivoluzione per ogni gruppo di denti distanti fra loro più della sagoma.
        let (lo, hi) = c.silhouette.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| (lo.min(p[1]), hi.max(p[1])));
        let stride = ((hi - lo) / t.pitch) as usize + 1;
        let mut rings: Vec<Manifold> = (0..stride.min(teeth.len())).map(|k| revolve(teeth.iter().skip(k).step_by(stride).map(|u| at(*u)).collect())).collect();
        // Solo a passata finita: la vista somma i tratti parziali, e una sagoma a metà passo cancellerebbe una cresta.
        if f >= 1.0 && (c.to[2] - t.to).abs() < 1e-6 { rings.push(revolve(vec![at(1.0)])); }
        return unite(rings).unwrap_or_default();
    }
    Manifold::revolve(&vec![turned_region(c, f)], turn as i32, 360.0)
}
/// La regione del piano (x, z) di una passata da tornio che non filetta.
fn turned_region(c: &EngineCut, f: f64) -> Vec<Vec2> {
    let to = [0, 2].map(|i| c.from[i] + (c.to[i] - c.from[i]) * f);
    tm_nc::lathe_tools::swept(&c.silhouette, [c.from[0], c.from[2]], to).iter().map(|p| Vec2::new(p[0], p[1])).collect()
}
/// Più passate da tornio insieme: si uniscono nel piano e si ruotano una volta sola, invece di unire le rivoluzioni.
fn turned_run(run: &[(EngineCut, f64)], turn: usize) -> Manifold {
    let section = CrossSection::new(run.iter().map(|(c, f)| turned_region(c, *f)).collect());
    // Oltre l'asse si taglia qui: `revolve` lo fa contorno per contorno, e uno concavo può attraversarlo più volte.
    let mut half = section.bounds();
    let section = if half.min.x < 0.0 { half.min.x = 0.0; section.intersection(&CrossSection::from_rect(&half)) } else { section };
    Manifold::revolve(&section.to_polygons(), turn as i32, 360.0)
}
/// Raggio minimo e quote Z della regione spazzata da una passata da tornio: la rivoluzione è un anello da quel raggio.
fn turned_span(c: &EngineCut) -> (f64, f64, f64) {
    let (mut r, mut lo, mut hi) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY);
    for p in [c.from, c.to] { for q in &c.silhouette { r = r.min((p[0] + q[0]).max(0.0)); lo = lo.min(p[2] + q[1]); hi = hi.max(p[2] + q[1]); } }
    // Una passata che attraversa l'asse arriva al centro.
    if c.from[0].min(c.to[0]) < 0.0 && c.from[0].max(c.to[0]) > 0.0 { r = 0.0; }
    (r, lo, hi)
}
/// Barra del tornio: cilindro attorno a Z di raggio `r` da `z0` a `z1`, con i lati per giro che usano le passate.
pub fn lathe_bar(r: f64, z0: f64, z1: f64, tol: f64) -> Manifold {
    let section = vec![vec![Vec2::new(0.0, z0), Vec2::new(r, z0), Vec2::new(r, z1), Vec2::new(0.0, z1)]];
    Manifold::revolve(&section, segments(tol, r) as i32, 360.0)
}

/// Cilindro (parte non tagliente) da `z0` a `z0 + height` sopra la punta, spazzato fra due pose.
fn part(radius: f64, a: Pose, b: Pose, z0: f64, height: f64, tol: f64) -> Manifold {
    let shift = |p: Pose| Pose { p: p.along(z0), axis: p.axis };
    sweep(Cutter::cylinder(radius), shift(a), shift(b), height, height, tol)
}

/// Le facce di un solido, in ordine antiorario viste da fuori. In f64: su una faccia sottilissima l'arrotondamento a f32
/// ruoterebbe il piano di decimi di millimetro, e `may_meet_convex` scarterebbe contatti veri.
fn triangles(m: &Manifold) -> Vec<Tri> {
    let gl = m.get_mesh_gl64(-1);
    let np = gl.num_prop as usize;
    gl.tri_verts.as_chunks::<3>().0.iter().map(|t| t.map(|v| [0, 1, 2].map(|i| gl.vert_properties[v as usize * np + i]))).collect()
}

/// Unione ad albero bilanciato, ogni livello in parallelo: le passate vicine nell'ordine del programma si uniscono fra
/// loro prima di toccare il grezzo, e tutti i core lavorano (l'unione in blocco di Manifold ne usava circa tre).
fn unite(mut parts: Vec<Manifold>) -> Option<Manifold> {
    if parts.len() < 2 { return parts.pop(); }
    let right = parts.split_off(parts.len() / 2);
    let (x, y) = rayon::join(|| unite(parts), || unite(right));
    Some(x?.boolean(&y?, OpType::Add))
}

#[derive(Clone, Copy, Debug)]
struct Aabb { min: Vec3, max: Vec3 }

impl Aabb {
    fn of(m: &Manifold) -> Aabb {
        let b = m.bounding_box();
        Aabb { min: [b.min.x, b.min.y, b.min.z], max: [b.max.x, b.max.y, b.max.z] }
    }
    fn overlaps(&self, o: &Aabb) -> bool { (0..3).all(|i| o.min[i] < self.max[i] && o.max[i] > self.min[i]) }
    /// Il tratto (0..1) in cui un riquadro che va in linea retta da `a` a `b` incontra questo; tutto se per gli
    /// arrotondamenti non lo incontra mai.
    fn met_by(&self, a: &Aabb, b: &Aabb) -> [f64; 2] {
        let (mut from, mut to) = (0.0f64, 1.0f64);
        for i in 0..3 {
            // Serve gap(s) = p + (q − p)·s ≤ 0: il lato basso sotto il massimo e quello alto sopra il minimo.
            for (p, q) in [(a.min[i] - self.max[i], b.min[i] - self.max[i]), (self.min[i] - a.max[i], self.min[i] - b.max[i])] {
                if p > 0.0 && q > 0.0 { return [0.0, 1.0]; }
                if p > 0.0 { from = from.max(p / (p - q)); } else if q > 0.0 { to = to.min(p / (p - q)); }
            }
        }
        if from < to { [from, to] } else { [0.0, 1.0] }
    }
}

/// Ingombro del tratto di utensile da h0 a h1 lungo l'asse fra due pose (`mayTouch`): verticale = riquadro esatto,
/// inclinato = cubi di lato 2·raggio attorno agli estremi (prudente).
fn envelope(radius: f64, a: &Pose, b: &Pose, h0: f64, h1: f64) -> Aabb {
    let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    if a.is_vertical() && b.is_vertical() {
        for i in 0..2 { min[i] = a.p[i].min(b.p[i]) - radius; max[i] = a.p[i].max(b.p[i]) + radius; }
        min[2] = a.p[2].min(b.p[2]) + h0;
        max[2] = a.p[2].max(b.p[2]) + h1;
        return Aabb { min, max };
    }
    for pose in [a, b] {
        for h in [h0, h1] {
            let q = pose.along(h);
            for i in 0..3 { min[i] = min[i].min(q[i] - radius); max[i] = max[i].max(q[i] + radius); }
        }
    }
    Aabb { min, max }
}

// ---------------------------------------------------------------- grezzo

/// Tipo di contatto rilevato dal motore (il gambo e il portautensile contano solo con la verifica del portautensile).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ContactKind { Rapid, Shank, Holder, Fixture, FixtureHolder }

impl ContactKind {
    pub fn label(self) -> &'static str {
        match self {
            ContactKind::Rapid => tr("Rapido nel materiale"),
            ContactKind::Shank => tr("Collo o gambo nel materiale"),
            ContactKind::Holder => tr("Portautensile nel materiale"),
            ContactKind::Fixture => tr("Utensile contro lo staffaggio"),
            ContactKind::FixtureHolder => tr("Gambo o portautensile contro lo staffaggio"),
        }
    }
}

/// Il grezzo che si consuma: il solido, il suo riquadro e le passate accodate per la prossima sottrazione.
struct Stock {
    solid: Manifold,
    bbox: Aabb,
    /// Quota massima del grezzo iniziale: il cielo dei volumi spazzati ad asse verticale.
    top: f64,
    tol: f64,
    /// Passate accodate con il loro utensile (base 1).
    pending: Vec<(EngineCut, f64)>,
    skipped: u32,
    /// Utensile che ha creato le facce di ogni gruppo sottratto (id originale di Manifold → utensile, base 1).
    origins: Arc<Mutex<HashMap<i32, u32>>>,
    /// Tornio: lati per giro delle rivoluzioni, quelli della barra (`lathe_bar`) del raggio del grezzo iniziale.
    turn: usize,
    /// Le facce del grezzo in un albero, per escludere in fretta un contatto ([`suspects`]), e se sono ancora quelle di
    /// `solid`: quelle di prima valgono lo stesso, con qualche dubbio in più.
    faces: Option<Bvh>,
    fresh: bool,
}

impl Stock {
    fn new(solid: Manifold, tol: f64, origins: Arc<Mutex<HashMap<i32, u32>>>) -> Stock {
        let bbox = Aabb::of(&solid);
        let turn = segments(tol, bbox.max[0].max(-bbox.min[0]));
        Stock { top: bbox.max[2], bbox, solid, tol, pending: vec![], skipped: 0, origins, turn, faces: None, fresh: false }
    }
    /// I solidi si costruiscono nel flush, in parallelo: fino ad allora il riquadro del grezzo non cambia, quindi sono
    /// gli stessi che si avrebbero subito.
    fn queue(&mut self, c: &EngineCut, f: f64) { self.pending.push((c.clone(), f)); }
    fn set(&mut self, solid: Manifold) {
        self.bbox = if solid.is_empty() { Aabb { min: [0.0; 3], max: [0.0; 3] } } else { Aabb::of(&solid) };
        self.solid = solid;
        self.fresh = false;
    }
    fn refresh(&mut self) {
        if !self.fresh { (self.faces, self.fresh) = (Some(Bvh::new(triangles(&self.solid))), true); }
    }
    fn touches(&self, env: &Aabb) -> bool { !self.solid.is_empty() && self.bbox.overlaps(env) }
    /// Tornio: la passata arriva dentro il raggio del grezzo, alle sue quote Z.
    fn turn_touches(&self, c: &EngineCut) -> bool {
        let (r, lo, hi) = turned_span(c);
        let b = &self.bbox;
        !self.solid.is_empty() && r < b.max[0].max(-b.min[0]).max(b.max[1]).max(-b.min[1]) && lo < b.max[2] && hi > b.min[2]
    }
    /// Altezza lungo l'asse oltre la quale l'utensile esce dal grezzo.
    fn reach(&self, p: &Pose, radius: f64) -> f64 {
        let b = &self.bbox;
        let mut best: f64 = 0.0;
        for x in [b.min[0], b.max[0]] { for y in [b.min[1], b.max[1]] { for z in [b.min[2], b.max[2]] {
            best = best.max((x - p.p[0]) * p.axis[0] + (y - p.p[1]) * p.axis[1] + (z - p.p[2]) * p.axis[2]);
        } } }
        best + radius + 1.0
    }
    /// Il riquadro della parte di grezzo dentro `tool`; None se non si toccano.
    fn overlap(&self, tool: &Manifold) -> Option<Aabb> {
        let both = self.solid.boolean(tool, OpType::Intersect);
        (both.volume() > 1e-6).then(|| Aabb::of(&both))
    }

    /// Come `overlap`, con il grezzo dopo le passate in attesa: si tolgono solo da lì, senza toccare il grezzo.
    fn overlap_now(&self, tool: &Manifold) -> Option<Aabb> {
        let both = self.solid.boolean(tool, OpType::Intersect);
        if both.volume() <= 1e-6 { return None; }
        let at = Aabb::of(&both);
        let near: Vec<(EngineCut, f64)> = self.pending.iter().filter(|(c, f)| {
            // Una passata da tornio toglie un anello intero, non dove sta la punta.
            if !c.silhouette.is_empty() { return true; }
            let (a, b) = poses(c, *f);
            let top = if c.axis.is_some() { self.reach(&a, c.radius).max(self.reach(&b, c.radius)) } else { self.top + c.radius + 1.0 - a.p[2].min(b.p[2]) };
            at.overlaps(&envelope(c.radius.max(c.shank_radius), &a, &b, 0.0, top))
        }).cloned().collect();
        let left = match self.union(&near) { Some(tools) => both.boolean(&tools, OpType::Subtract), None => both };
        (left.volume() > 1e-6).then(|| Aabb::of(&left))
    }

    /// Volume spazzato dal tagliente di una passata (fino a `f` della sua lunghezza); None se sotto non c'è grezzo.
    fn cut_solid(&self, c: &EngineCut, f: f64, heights: Option<&Heights>) -> Option<Manifold> {
        if !c.silhouette.is_empty() { return Some(turned(c, f, self.turn)); }
        let (a, b) = poses(c, f);
        if c.undercut { return Some(self.undercut_solid(c, a, b)); }
        let t = Cutter::of(c);
        if !a.is_vertical() || !b.is_vertical() {
            return Some(sweep(t, a, b, self.reach(&a, t.radius), self.reach(&b, t.radius), self.tol));
        }
        let (p, q) = (a.p, b.p);
        let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
        let l2 = dx * dx + dy * dy;
        // Distanza in pianta dal tratto della punta.
        let segment = |x: f64, y: f64| {
            let k = if l2 > 0.0 { (((x - p[0]) * dx + (y - p[1]) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (x - p[0] - k * dx).hypot(y - p[1] - k * dy)
        };
        let (r, lo, hi) = (t.radius, [p[0].min(q[0]), p[1].min(q[1])], [p[0].max(q[0]), p[1].max(q[1])]);
        let length = heights.and_then(|h| clearance(&t, p[2].min(q[2]), [lo[0] - r, lo[1] - r], [hi[0] + r, hi[1] + r], segment, h));
        if length.is_some_and(|l| l < 0.0) { return None; }
        let ceiling = |p: &Pose| length.unwrap_or(p.p[2].max(self.top) + t.radius + 1.0 - p.p[2]);
        Some(sweep(t, a, b, ceiling(&a), ceiling(&b), self.tol))
    }

    /// Fresa per sottosquadri: la testa chiusa e il collo fino al cielo, due scafi convessi uniti (lo scafo dell'utensile
    /// intero riempirebbe il sottosquadro). Il collo parte dentro la testa, dove comincia il raccordo alto.
    // shortcut: niente accorciamento sopra il grezzo (`clearance`) né archi come rivoluzioni; utensili rari, se servisse velocità.
    fn undercut_solid(&self, c: &EngineCut, a: Pose, b: Pose) -> Manifold {
        let head = sweep(Cutter::of(c), a, b, c.cutting_length, c.cutting_length, self.tol);
        let base = c.cutting_length - c.corner_radius;
        let up = |p: Pose| Pose { p: p.along(base), axis: p.axis };
        let len = |p: &Pose| if p.is_vertical() { p.p[2].max(self.top) + c.radius + 1.0 - p.p[2] } else { self.reach(p, c.radius) } - base;
        let (la, lb) = (len(&a), len(&b));
        if la.max(lb) <= 1e-6 { return head; }
        head.boolean(&sweep(Cutter::cylinder(c.shank_radius), up(a), up(b), la.max(1e-3), lb.max(1e-3), self.tol), OpType::Add)
    }

    /// Solidi di una serie di passate accodate (`buildSolids` del C++): le corde di un arco (`same_arc`) come solidi di
    /// rivoluzione a tratti di al più mezzo giro, più l'utensile agli estremi; ogni altra passata come scafo.
    fn run_solids(&self, run: &[(EngineCut, f64)], heights: Option<&Heights>) -> Vec<Manifold> {
        if run.len() > 1 && in_profile(&run[0]) { return vec![turned_run(run, self.turn)]; }
        // Con poche corde gli scafi costano meno (la vista ne sottrae una o due per fotogramma).
        if run.len() < 4 { return run.iter().filter_map(|(c, f)| self.cut_solid(c, *f, heights)).collect(); }
        let c = &run[0].0;
        let (arc, t) = (c.arc.expect("corda di un arco"), Cutter::of(c));
        let (a, b) = (c.from, run[run.len() - 1].0.to);
        let rr = (a[0] - arc.cx).hypot(a[1] - arc.cy);
        let r = t.radius + rr;
        let ring = |x: f64, y: f64| ((x - arc.cx).hypot(y - arc.cy) - rr).abs();
        let length = heights.and_then(|h| clearance(&t, a[2].min(b[2]), [arc.cx - r, arc.cy - r], [arc.cx + r, arc.cy + r], ring, h));
        if length.is_some_and(|l| l < 0.0) { return vec![]; }
        let len = |p: Vec3| length.unwrap_or(p[2].max(self.top) + t.radius + 1.0 - p[2]);
        let tool = |p: Vec3| sweep(t, Pose::vertical(p), Pose::vertical(p), len(p), len(p), self.tol);
        let mut out = vec![];
        let mut k = 0;
        while k < run.len() {
            // Tratto di al più mezzo giro: un'elica di un giro non si richiude su sé stessa.
            let (mut e, mut turn) = (k, 0.0);
            while e < run.len() && (turn + run[e].0.arc.map_or(0.0, |x| x.sweep)).abs() <= PI + 1e-9 { turn += run[e].0.arc.map_or(0.0, |x| x.sweep); e += 1; }
            let e = e.max(k + 1);
            let piece = &run[k..e];
            let (from, to) = (piece[0].0.from, piece[piece.len() - 1].0.to);
            let dz = to[2] - from[2];
            // La sezione scende con l'elica: il cielo deve bastare a tutti e due gli estremi.
            match arc_sweep(t, from, arc.cx, arc.cy, turn, dz, len(from).max(len(to)), self.tol) {
                None => out.extend(piece.iter().map(|(c, _)| { let (p, q) = poses(c, 1.0); sweep(t, p, q, len(p.p), len(q.p), self.tol) })),
                Some(s) => {
                    out.push(s);
                    out.push(tool(from));
                    if e == run.len() { out.push(tool(to)); }
                    // Elica: la sezione ruotata ignora l'utensile poco più avanti, già più basso, che con un fondo piatto
                    // arriva anche in questo meridiano. Il materiale perso sta entro `slab` dalla punta: quella fetta
                    // dell'utensile si spazza a corde; le pareti restano della rivoluzione.
                    if dz.abs() > 1e-9 {
                        let slope = dz.abs() / (turn.abs() * rr);
                        let flat = if t.tip_angle > 0.0 { 0.0 } else { t.radius - t.corner };
                        let bend = if t.tip_angle > 0.0 { (t.tip_angle.to_radians() / 2.0).tan().max(1.0) } else { 1.0 };
                        if slope * flat + slope * slope * t.radius * bend / 2.0 > self.tol / 8.0 {
                            let curved = if t.tip_angle > 0.0 { t.radius / (t.tip_angle.to_radians() / 2.0).tan() } else { t.corner };
                            let reach = if t.radius < rr { (t.radius / rr).asin() } else { PI };
                            let slab = (curved + dz.abs() / turn.abs() * reach + self.tol).min(length.unwrap_or(f64::INFINITY));
                            out.extend(piece.iter().map(|(c, _)| { let (p, q) = poses(c, 1.0); sweep(t, p, q, slab, slab, self.tol) }));
                        }
                    }
                }
            }
            k = e;
        }
        out
    }

    /// La passata asporta materiale? (`queue` del C++, con il riquadro attuale del grezzo.)
    fn removes(&self, c: &EngineCut) -> bool {
        if !c.cutting { return false; }
        if !c.silhouette.is_empty() { return self.turn_touches(c); }
        let (a, b) = poses(c, 1.0);
        if c.axis.is_some() {
            let h = self.reach(&a, c.radius).max(self.reach(&b, c.radius));
            return self.touches(&envelope(c.radius, &a, &b, 0.0, h));
        }
        let low = c.from[2].min(c.to[2]);
        low < self.top - 1e-7 && self.touches(&envelope(c.radius, &a, &b, 0.0, self.top + c.radius + 1.0 - low))
    }

    /// Contatto di una passata con il grezzo prima di asportarla: rapido nel materiale, gambo o portautensile (questi
    /// due solo con `holder`, la verifica del portautensile), e in quale tratto della passata.
    /// shortcut: il tratto è quello in cui i riquadri si incontrano, un po' più lungo del vero nelle passate oblique e
    /// attorno alle cavità.
    fn contact(&mut self, c: &EngineCut, holder: bool) -> Option<(ContactKind, [f64; 2])> {
        // shortcut: sul tornio solo i rapidi nel grezzo, non il portautensile; da aggiungere con la sua forma.
        if !c.silhouette.is_empty() {
            if c.cutting || !self.turn_touches(c) { return None; }
            self.flush();
            // Un rapido che torna sulla superficie appena tornita la sfiora soltanto: l'unione nel piano (`turned_run`)
            // arrotonda a 1e-8 mm, e su un diametro grande basta a dare volume. La regione, convessa, si stringe di poco.
            let region = turned_region(c, 1.0);
            let n = region.len().max(1) as f64;
            let mid = region.iter().fold([0.0; 2], |m, p| [m[0] + p.x / n, m[1] + p.y / n]);
            let region = region.iter().map(|p| Vec2::new(p.x + (mid[0] - p.x) * 1e-5, p.y + (mid[1] - p.y) * 1e-5)).collect();
            let mut both = self.overlap(&Manifold::revolve(&vec![region], self.turn as i32, 360.0))?;
            // Il pezzo gira: contano solo il raggio e la Z.
            (both.min[0], both.min[1], both.max[1]) = (f64::NEG_INFINITY, f64::NEG_INFINITY, f64::INFINITY);
            let tool = |p: Vec3| c.silhouette.iter().fold(Aabb { min: [f64::INFINITY, 0.0, f64::INFINITY], max: [f64::NEG_INFINITY, 0.0, f64::NEG_INFINITY] }, |b, q| Aabb {
                min: [b.min[0].min(p[0] + q[0]), 0.0, b.min[2].min(p[2] + q[1])], max: [b.max[0].max(p[0] + q[0]), 0.0, b.max[2].max(p[2] + q[1])],
            });
            return Some((ContactKind::Rapid, both.met_by(&tool(c.from), &tool(c.to))));
        }
        self.refresh();
        let bodies = suspects(self.faces.as_ref()?, self.bbox, c, holder);
        if bodies.is_empty() { return None; }
        let (a, b) = poses(c, 1.0);
        // Il poligono dell'utensile è orientato secondo il moto: salendo da un taglio obliquo i suoi vertici sporgono dalla
        // parete appena tagliata. Conta solo quello che entra nel grezzo più della tolleranza (meno, sugli utensili sottili).
        let tol = self.tol;
        let thin = |r: f64| tol.min(r / 4.0);
        let s = thin(c.radius).min(c.cutting_length / 4.0);
        let lift = |p: Pose| Pose { p: p.along(s), axis: p.axis };
        let span = |both: Aabb, r: f64, z0: f64, z1: f64| both.met_by(&envelope(r, &a, &a, z0, z1), &envelope(r, &b, &b, z0, z1));
        for (r, z0, z1, kind) in bodies {
            let body = if kind == ContactKind::Rapid { sweep(Cutter::of(c).shrunk(s), lift(a), lift(b), c.cutting_length - 2.0 * s, c.cutting_length - 2.0 * s, tol) } else { part(r - thin(r), a, b, z0, z1 - z0, tol) };
            if let Some(both) = self.overlap_now(&body) { return Some((kind, span(both, r, z0, z1))); }
        }
        None
    }

    /// Le passate accodate si uniscono per utensile (ogni gruppo con un id originale, per i colori della superficie) e
    /// si sottraggono in una volta.
    fn flush(&mut self) {
        let pending = std::mem::take(&mut self.pending);
        if let Some(tools) = self.union(&pending) { self.subtract(&tools); }
    }
    fn subtract(&mut self, tools: &Manifold) {
        let next = self.solid.boolean(tools, OpType::Subtract);
        if !matches!(next.status(), manifold_rust::types::Error::NoError) { self.skipped += 1; return; }
        self.set(next);
    }
    /// Il volume che tolgono insieme queste passate.
    fn union(&self, pending: &[(EngineCut, f64)]) -> Option<Manifold> {
        let mut groups = vec![];
        // La griglia costa una lettura di tutto il grezzo: vale per i lotti del precalcolo con utensili a fondo curvo (con
        // le frese piane accorcia solo le passate nel vuoto, già quasi tutte scartate), non per le poche passate che la
        // vista sottrae a ogni fotogramma.
        let heights = (pending.iter().filter(|(c, _)| c.silhouette.is_empty() && c.axis.is_none() && !c.undercut && (c.tip_angle > 0.0 || c.corner_radius > 0.0)).count() >= 16).then(|| Heights::of(&self.solid)).flatten();
        // Corde complete e consecutive dello stesso arco: un solido di rivoluzione invece di uno scafo per corda. Lo stesso
        // per le passate da tornio dello stesso utensile.
        let mut runs: Vec<&[(EngineCut, f64)]> = vec![];
        let mut i = 0;
        while i < pending.len() {
            let mut j = i + 1;
            while j < pending.len() && (same_arc(&pending[j - 1], &pending[j]) || same_profile(&pending[j - 1], &pending[j])) { j += 1; }
            runs.push(&pending[i..j]);
            i = j;
        }
        let solids: Vec<(u32, Vec<Manifold>)> = runs.par_iter().map(|run| (run[0].0.tool_index | if sculpted(&run[0].0) { SCULPTED } else { 0 }, self.run_solids(run, heights.as_ref()))).collect();
        let mut pending = solids.into_iter().peekable();
        while let Some((tool, first)) = pending.next() {
            let mut same = first;
            while let Some((_, m)) = pending.next_if(|(t, _)| *t == tool) { same.extend(m); }
            let Some(group) = unite(same) else { continue };
            let group = group.as_original();
            self.origins.lock().unwrap().insert(group.original_id(), tool);
            groups.push(group);
        }
        unite(groups)
    }
}

/// Le parti di una passata che possono toccare il grezzo di facce `faces` (raggio, inizio e fine lungo l'asse, contatto).
/// Il grezzo può essere quello di qualche passata prima: le passate tolgono soltanto, e chi non lo tocca non lo tocca
/// nemmeno dopo.
fn suspects(faces: &Bvh, bbox: Aabb, c: &EngineCut, holder: bool) -> Vec<(f64, f64, f64, ContactKind)> {
    let (a, b) = poses(c, 1.0);
    let mut bodies = vec![];
    if !c.cutting { bodies.push((c.radius, 0.0, c.cutting_length, ContactKind::Rapid)); }
    if holder { bodies.extend(parts_of(c).into_iter().map(|(r, z0, h, kind)| (r, z0, z0 + h, kind))); }
    // Prima il riquadro, poi un prisma di pochi lati che contiene il cilindro (il poligono di 16 lati circoscritto): se non
    // tocca lui, il corpo vero nemmeno.
    bodies.retain(|&(r, z0, z1, _)| bbox.overlaps(&envelope(r, &a, &b, z0, z1)) && faces.may_meet_convex(&triangles(&part(r / (PI / 16.0).cos(), a, b, z0, z1 - z0, f64::INFINITY))));
    bodies
}

/// Quota massima del grezzo per cella del piano XY all'inizio di un flush (`Heights` del C++): le passate del flush la
/// possono solo abbassare, quindi resta un limite superiore valido per tutte.
struct Heights { x0: f64, y0: f64, cell: f64, nx: usize, ny: usize, top: Vec<f32> }

impl Heights {
    fn of(solid: &Manifold) -> Option<Heights> {
        if solid.is_empty() { return None; }
        let gl: MeshGL = solid.get_mesh_gl(-1);
        let np = gl.num_prop as usize;
        let p = |v: usize| [0, 1, 2].map(|i| f64::from(gl.vert_properties[v * np + i]));
        let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for v in 0..gl.vert_properties.len() / np.max(1) {
            let q = p(v);
            for i in 0..2 { lo[i] = lo[i].min(q[i]); hi[i] = hi[i].max(q[i]); }
        }
        // Senza tetto alla cella: un grezzo di centinaia di metri (quote senza il punto) chiederebbe decine di GB.
        let cell = ((hi[0] - lo[0]).max(hi[1] - lo[1]) / 384.0).max(0.2);
        let (nx, ny) = (((hi[0] - lo[0]) / cell) as usize + 1, ((hi[1] - lo[1]) / cell) as usize + 1);
        let mut top = vec![f32::NEG_INFINITY; nx * ny];
        for t in gl.tri_verts.chunks_exact(3) {
            let [a, b, c] = [p(t[0] as usize), p(t[1] as usize), p(t[2] as usize)];
            // Coordinate f32: un margine di 1e-3 mm copre l'arrotondamento.
            let high = (a[2].max(b[2]).max(c[2]) + 1e-3) as f32;
            let at = |o: f64, n: usize, v: f64| (((v - o) / cell) as usize).min(n - 1);
            let (i0, i1) = (at(lo[0], nx, a[0].min(b[0]).min(c[0])), at(lo[0], nx, a[0].max(b[0]).max(c[0])));
            let (j0, j1) = (at(lo[1], ny, a[1].min(b[1]).min(c[1])), at(lo[1], ny, a[1].max(b[1]).max(c[1])));
            for j in j0..=j1 { for i in i0..=i1 { let x = &mut top[j * nx + i]; *x = x.max(high); } }
        }
        Some(Heights { x0: lo[0], y0: lo[1], cell, nx, ny, top })
    }

    /// Quota massima delle celle del rettangolo `lo`–`hi` il cui grezzo sale sopra `floor(centro, mezza diagonale)`;
    /// -inf se nessuna.
    fn max(&self, lo: [f64; 2], hi: [f64; 2], floor: impl Fn(f64, f64, f64) -> f64) -> f64 {
        let range = |a: f64, b: f64, o: f64, n: usize| (((a - o) / self.cell).floor().max(0.0) as i64, (((b - o) / self.cell).floor() as i64).min(n as i64 - 1));
        let ((i0, i1), (j0, j1)) = (range(lo[0], hi[0], self.x0, self.nx), range(lo[1], hi[1], self.y0, self.ny));
        let mut best = f64::NEG_INFINITY;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let h = f64::from(self.top[j as usize * self.nx + i as usize]);
                if h > best && h > floor(self.x0 + (i as f64 + 0.5) * self.cell, self.y0 + (j as f64 + 0.5) * self.cell, self.cell * 0.7072) { best = h; }
            }
        }
        best
    }
}

/// Lunghezza dell'utensile lungo l'asse per una passata verticale da `a` a `b` (`clearance` del C++): dalla punta più
/// bassa a poco sopra il grezzo che sta sotto la passata. Oltre, l'utensile attraversa solo aria: la calotta di una
/// sferica e il gambo non entrano nel volume spazzato (meno triangoli, unioni più leggere). Conta solo il grezzo che sale
/// sopra il fondo dell'utensile nella sua colonna, stimato per difetto. None: il cielo di sempre (il grezzo sale oltre il
/// raccordo o il cono, dove accorciare non fa risparmiare); negativo: sotto la passata non c'è grezzo.
fn clearance(t: &Cutter, low: f64, lo: [f64; 2], hi: [f64; 2], distance: impl Fn(f64, f64) -> f64, h: &Heights) -> Option<f64> {
    let r = t.radius;
    let cone = (t.tip_angle.to_radians() / 2.0).tan();
    let curved = if t.tip_angle > 0.0 { r / cone } else { t.corner };
    // Quota del fondo dell'utensile alla distanza ρ dall'asse (infinita fuori).
    let bottom = |rho: f64| {
        if rho > r { return f64::INFINITY; }
        if t.tip_angle > 0.0 { return rho / cone; }
        let inner = r - t.corner;
        if rho <= inner { return 0.0; }
        let d = rho - inner;
        t.corner - (t.corner * t.corner - d * d).max(0.0).sqrt()
    };
    let high = 0.02 + h.max(lo, hi, |x, y, half| low + bottom((distance(x, y) - half).max(0.0)));
    if !(high > low) { return Some(-1.0); }
    if high - low >= curved { return None; }
    Some(high - low)
}

/// Passata da tornio che non filetta: la sua rivoluzione è tutta nella regione del piano (x, z).
fn in_profile(a: &(EngineCut, f64)) -> bool { !a.0.silhouette.is_empty() && a.0.thread.is_none() }
fn same_profile(a: &(EngineCut, f64), b: &(EngineCut, f64)) -> bool { in_profile(a) && in_profile(b) && a.0.tool_index == b.0.tool_index }

/// `b` continua `a` sullo stesso arco: corde complete e contigue di un arco (`chord_arcs`) con lo stesso utensile e lo
/// stesso passo (un'elica di entrata seguita da un giro piano sullo stesso centro sono due rivoluzioni: in una sola la
/// quota interpolata starebbe alta sul raccordo).
fn same_arc(a: &(EngineCut, f64), b: &(EngineCut, f64)) -> bool {
    let (Some(x), Some(y)) = (a.0.arc, b.0.arc) else { return false };
    let pitch = |c: &EngineCut, sweep: f64| (c.to[2] - c.from[2]) / sweep;
    a.1 == 1.0 && b.1 == 1.0 && a.0.axis.is_none() && b.0.axis.is_none() && !a.0.undercut && x.cx == y.cx && x.cy == y.cy && x.sweep.signum() == y.sweep.signum()
        && a.0.to == b.0.from && a.0.tool_index == b.0.tool_index && a.0.radius == b.0.radius
        // Le quote delle corde di un arco differiscono negli ultimi bit: tolleranza, non uguaglianza.
        && (pitch(&a.0, x.sweep) - pitch(&b.0, y.sweep)).abs() <= 1e-9
}

/// Arco orizzontale o elica di centro (cx, cy) da `a`, di angolo `turn` (al più mezzo giro) e salita `dz` (`arcSweep` del
/// C++): il mezzo profilo dell'utensile, dai due lati, ruota attorno al centro; pareti cilindriche e raccordi toroidali
/// veri, chiusi da tappi piani interni agli utensili agli estremi (li aggiunge il chiamante). `len`: cielo sopra la punta.
/// None se l'arco è più stretto dell'utensile (il centro cadrebbe nel volume) o nullo: lì restano le corde.
#[allow(clippy::too_many_arguments)]
fn arc_sweep(t: Cutter, a: Vec3, cx: f64, cy: f64, turn: f64, dz: f64, len: f64, tol: f64) -> Option<Manifold> {
    let radius = (a[0] - cx).hypot(a[1] - cy);
    if radius - t.radius < tol.max(1e-3) || turn.abs() < 1e-9 || turn.abs() > PI + 1e-9 { return None; }
    // Sezione nel piano ρ-z, antioraria: lato esterno dalla punta al cielo, lato interno dal cielo alla punta (i punti
    // sull'asse dell'utensile una volta sola).
    let profile = t.half_profile(len, tol);
    let mut section: Vec<(f64, f64)> = profile.iter().map(|&(u, h)| (radius + u, a[2] + h)).collect();
    section.extend(profile.iter().rev().filter(|p| p.0 > 1e-12).map(|&(u, h)| (radius - u, a[2] + h)));
    section.dedup_by(|x, y| (x.0 - y.0).abs() < 1e-12 && (x.1 - y.1).abs() < 1e-12);
    let n = section.len();
    if n < 3 { return None; }
    let step = (PI / 18.0).min(2.0 * (1.0 - tol / 2.0 / (radius + t.radius)).clamp(-1.0, 1.0).acos());
    let m = ((turn.abs() / step).ceil() as usize).max(2);
    let start = (a[1] - cy).atan2(a[0] - cx);
    let mut gl = MeshGL64 { num_prop: 3, ..Default::default() };
    for k in 0..=m {
        let th = start + turn * k as f64 / m as f64;
        for &(rho, z) in &section {
            gl.vert_properties.extend([cx + rho * th.cos(), cy + rho * th.sin(), z + dz * k as f64 / m as f64]);
        }
    }
    let id = |j: usize, k: usize| (k * n + j) as u64;
    let mut tri = |x: u64, y: u64, z: u64| gl.tri_verts.extend(if turn > 0.0 { [x, y, z] } else { [x, z, y] });
    for j in 0..n {
        let j1 = (j + 1) % n;
        for k in 0..m {
            tri(id(j, k), id(j, k + 1), id(j1, k + 1));
            tri(id(j, k), id(j1, k + 1), id(j1, k));
        }
    }
    for q in 1..n - 1 {
        tri(id(0, 0), id(q, 0), id(q + 1, 0));
        tri(id(0, m), id(q + 1, m), id(q, m));
    }
    let solid = Manifold::from_mesh_gl64(&gl);
    (matches!(solid.status(), manifold_rust::types::Error::NoError) && !solid.is_empty() && solid.volume() > 0.0).then_some(solid)
}

/// Pose agli estremi di una passata, fino alla frazione `f` (asse interpolato e rinormalizzato).
fn poses(c: &EngineCut, f: f64) -> (Pose, Pose) {
    let to = [0, 1, 2].map(|i| c.from[i] + (c.to[i] - c.from[i]) * f);
    match c.axis {
        None => (Pose::vertical(c.from), Pose::vertical(to)),
        Some(ax) => {
            let mid = [0, 1, 2].map(|i| ax.from[i] + (ax.to[i] - ax.from[i]) * f);
            let l = dot(mid, mid).sqrt();
            // Ad asse fermo lo stesso versore, bit per bit: `sweep` da lì sa che non gira.
            let mid = if ax.from == ax.to { ax.from } else if l > 0.0 { mid.map(|x| x / l) } else { ax.to };
            (Pose { p: c.from, axis: ax.from }, Pose { p: to, axis: mid })
        }
    }
}

/// Parti non taglienti (raggio, quota, altezza, tipo); senza definizione, un collo e un portautensile presunti.
fn parts_of(c: &EngineCut) -> Vec<(f64, f64, f64, ContactKind)> {
    let kind = |k: PartKind| if k == PartKind::Holder { ContactKind::Holder } else { ContactKind::Shank };
    if !c.parts.is_empty() { return c.parts.iter().map(|p| (p.radius, p.z0, p.height, kind(p.kind))).collect(); }
    let mut out = vec![];
    if c.shoulder_length > c.cutting_length { out.push((c.shank_radius, c.cutting_length, c.shoulder_length - c.cutting_length, ContactKind::Shank)); }
    out.push((c.radius * 1.6, c.shoulder_length, c.radius * 3.0, ContactKind::Holder));
    out
}

/// Gli archi orizzontali del piano (`arcs: true`, come OcctSimulation.ts con il motore mesh) in corde con freccia `tol/4`
/// e al più 10°, come `chords()` del motore C++: le corde del parser (0,005 mm) più la semplificazione a metà
/// tolleranza supererebbero metà tolleranza alle tolleranze strette. Il tempo si divide fra le corde. Vista, tempi e
/// collisioni lavorano sulle corde; il grezzo rifà il solido di rivoluzione delle corde consecutive di un arco.
pub fn chord_arcs(plan: CutPlan, program: &Program, tol: f64) -> CutPlan {
    let mut out = CutPlan { cuts: vec![], moves: vec![], last_move: vec![], end: vec![] };
    for (i, c) in plan.cuts.into_iter().enumerate() {
        let (m, last, end) = (plan.moves[i], plan.last_move[i], plan.end[i]);
        let Some(arc) = c.arc else {
            out.cuts.push(c);
            out.moves.push(m);
            out.last_move.push(last);
            out.end.push(end);
            continue;
        };
        let r = (c.from[0] - arc.cx).hypot(c.from[1] - arc.cy);
        let sag = tol / 4.0;
        let step = (2.0 * (1.0 - sag / r.max(1e-6)).clamp(-1.0, 1.0).acos()).clamp(1e-4, PI / 18.0);
        // Al più 2000 corde per arco come MAX_ARC_CHORDS del parser: un'elica di migliaia di giri non riempie la memoria.
        let n = ((arc.sweep.abs() / step).ceil().min(2000.0) as usize).max(1);
        let a0 = (c.from[1] - arc.cy).atan2(c.from[0] - arc.cx);
        let at = |k: usize| if k == n { c.to } else {
            let (a, f) = (a0 + arc.sweep * k as f64 / n as f64, k as f64 / n as f64);
            [arc.cx + r * a.cos(), arc.cy + r * a.sin(), c.from[2] + (c.to[2] - c.from[2]) * f]
        };
        let t0 = program.moves[m as usize].t0;
        for k in 1..=n {
            // Ogni corda tiene il suo arco: il flush ne rifà il solido di rivoluzione (`Stock::run_solids`).
            out.cuts.push(EngineCut { from: at(k - 1), to: at(k), arc: Some(CutArc { sweep: arc.sweep / n as f64, ..arc }), ..c.clone() });
            out.moves.push(m);
            out.last_move.push(last);
            out.end.push(t0 + (end - t0) * k as f64 / n as f64);
        }
    }
    out
}

/// Solido chiuso dai triangoli dei modelli (9 coordinate per triangolo); `None` se la mesh non è un solido valido.
pub fn closed_solid(soup: Vec<f32>) -> Option<Manifold> {
    let mut gl = MeshGL { num_prop: 3, tri_verts: (0..(soup.len() / 3) as u32).collect(), vert_properties: soup, ..Default::default() };
    gl.merge();
    let m = Manifold::from_mesh_gl(&gl);
    (matches!(m.status(), manifold_rust::types::Error::NoError) && !m.is_empty()).then_some(m)
}

// ---------------------------------------------------------------- staffaggi

/// Triangoli degli staffaggi in una griglia XY, per il contatto con i cilindri dell'utensile (`cylinderIntersects`).
pub struct Fixtures {
    tris: Vec<[Vec3; 3]>,
    bbox: Aabb,
    cell: f64,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
    /// Tornio: gli staffaggi girano con il pezzo, contano gli anelli che spazzano (vuoto sulle frese).
    rings: Vec<crate::jaws::Ring>,
    /// Frese: dove finiscono i triangoli di ogni staffaggio, per dire quale è stato toccato.
    ends: Vec<usize>,
}

impl Fixtures {
    /// `soup`: 9 coordinate per triangolo, in coordinate pezzo (`triangle_soup`). `lathe`: girano con il mandrino.
    /// `ends`: quanti triangoli ci sono fino a ogni staffaggio compreso.
    pub fn new(soup: &[f32], ends: Vec<usize>, lathe: bool) -> Option<Fixtures> {
        let tris: Vec<[Vec3; 3]> = soup.chunks_exact(9).map(|t| [0, 1, 2].map(|c| [0, 1, 2].map(|i| f64::from(t[c * 3 + i])))).collect();
        if tris.is_empty() { return None; }
        let (mut min, mut max) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
        for p in tris.iter().flatten() { for i in 0..3 { min[i] = min[i].min(p[i]); max[i] = max[i].max(p[i]); } }
        let cell = ((max[0] - min[0]).max(max[1] - min[1]) / 128.0).max(0.5);
        let (nx, ny) = (((max[0] - min[0]) / cell) as usize + 1, ((max[1] - min[1]) / cell) as usize + 1);
        let mut cells = vec![vec![]; nx * ny];
        for (k, t) in tris.iter().enumerate() {
            let lo = |i: usize| t.iter().map(|p| p[i]).fold(f64::INFINITY, f64::min);
            let hi = |i: usize| t.iter().map(|p| p[i]).fold(f64::NEG_INFINITY, f64::max);
            let (i0, i1) = (((lo(0) - min[0]) / cell) as usize, (((hi(0) - min[0]) / cell) as usize).min(nx - 1));
            let (j0, j1) = (((lo(1) - min[1]) / cell) as usize, (((hi(1) - min[1]) / cell) as usize).min(ny - 1));
            for j in j0..=j1 { for i in i0..=i1 { cells[j * nx + i].push(k as u32); } }
        }
        let rings = if lathe { crate::jaws::rings(tris.iter().copied()) } else { vec![] };
        Some(Fixtures { tris, bbox: Aabb { min, max }, cell, nx, ny, cells, rings, ends })
    }

    /// Aggiunge a `found` gli staffaggi la cui superficie incontra un cilindro verticale (base `c`, raggio, altezza).
    fn cylinder_intersects(&self, c: Vec3, radius: f64, height: f64, found: &mut Vec<usize>) {
        let env = Aabb { min: [c[0] - radius, c[1] - radius, c[2]], max: [c[0] + radius, c[1] + radius, c[2] + height] };
        if (0..3).any(|i| env.min[i] > self.bbox.max[i] || env.max[i] < self.bbox.min[i]) { return; }
        let cell = |v: f64, o: f64, n: usize| (((v - o) / self.cell).max(0.0) as usize).min(n - 1);
        let (i0, i1) = (cell(env.min[0], self.bbox.min[0], self.nx), cell(env.max[0], self.bbox.min[0], self.nx));
        let (j0, j1) = (cell(env.min[1], self.bbox.min[1], self.ny), cell(env.max[1], self.bbox.min[1], self.ny));
        let clip = |poly: Vec<Vec3>, z: f64, above: bool| -> Vec<Vec3> {
            let mut out = Vec::with_capacity(poly.len() + 2);
            for k in 0..poly.len() {
                let (a, b) = (poly[k], poly[(k + 1) % poly.len()]);
                let (ai, bi) = if above { (a[2] >= z, b[2] >= z) } else { (a[2] <= z, b[2] <= z) };
                if ai { out.push(a); }
                if ai != bi { let s = (z - a[2]) / (b[2] - a[2]); out.push([a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, z]); }
            }
            out
        };
        for j in j0..=j1 {
            for i in i0..=i1 {
                'tri: for &k in &self.cells[j * self.nx + i] {
                    if found.len() >= self.ends.len().max(1) { return; }
                    let t = &self.tris[k as usize];
                    let lo = |q: usize| t.iter().map(|p| p[q]).fold(f64::INFINITY, f64::min);
                    let hi = |q: usize| t.iter().map(|p| p[q]).fold(f64::NEG_INFINITY, f64::max);
                    if (0..3).any(|q| hi(q) < env.min[q] || lo(q) > env.max[q]) { continue; }
                    let owner = self.ends.partition_point(|e| *e <= k as usize);
                    if found.contains(&owner) { continue; }
                    let poly = clip(clip(t.to_vec(), c[2], true), c[2] + height, false);
                    let mut inside = false;
                    for e in 0..poly.len() {
                        let (a, b) = (poly[e], poly[(e + 1) % poly.len()]);
                        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                        let l2 = if dx * dx + dy * dy == 0.0 { 1.0 } else { dx * dx + dy * dy };
                        let s = (((c[0] - a[0]) * dx + (c[1] - a[1]) * dy) / l2).clamp(0.0, 1.0);
                        let (px, py) = (a[0] + s * dx - c[0], a[1] + s * dy - c[1]);
                        if px * px + py * py < radius * radius { found.push(owner); continue 'tri; }
                        if (a[1] > c[1]) != (b[1] > c[1]) && c[0] < (b[0] - a[0]) * (c[1] - a[1]) / (b[1] - a[1]) + a[0] { inside = !inside; }
                    }
                    if inside { found.push(owner); }
                }
            }
        }
    }

    /// Contatti di una passata con gli staffaggi: cilindri del tagliente e (con `holder`) delle parti definite,
    /// campionati lungo il percorso. Le passate inclinate non si verificano, come nella prima versione.
    /// Uno per ogni tratto della passata a contatto, sulle frese con il suo staffaggio.
    fn hits(&self, c: &EngineCut, holder: bool) -> Vec<Hit> {
        let mut out: Vec<Hit> = vec![];
        let (a, b) = (c.from, c.to);
        let distance = tm_nc::js::hypot(&[b[0] - a[0], b[1] - a[1], b[2] - a[2]]);
        // Tornio: la sagoma spazzata dall'utensile contro gli anelli degli staffaggi che girano.
        // shortcut: sul tornio solo la sagoma dell'utensile; portautensile e torretta li vede il controllo della macchina.
        if !c.silhouette.is_empty() {
            let region = tm_nc::lathe_tools::swept(&c.silhouette, [c.from[0], c.from[2]], [c.to[0], c.to[2]]);
            if !crate::jaws::region_hits(&region, &self.rings) { return out; }
            // A contatto: in quali tratti da mezzo millimetro.
            let n = ((distance / 0.5).ceil() as usize).clamp(1, 1000);
            let at = |k: usize| [0, 2].map(|i| a[i] + (b[i] - a[i]) * k as f64 / n as f64);
            for k in 0..n {
                if crate::jaws::region_hits(&tm_nc::lathe_tools::swept(&c.silhouette, at(k), at(k + 1)), &self.rings) { extend(&mut out, ContactKind::Fixture, None, [k as f64 / n as f64, (k + 1) as f64 / n as f64]); }
            }
            if out.is_empty() { out.push((ContactKind::Fixture, None, [0.0, 1.0])); }
            return out;
        }
        if c.axis.is_some() || c.from[2].min(c.to[2]) >= self.bbox.max[2] { return out; }
        let samples = ((distance / c.radius.mul_add(0.2, 0.0).clamp(0.05, 0.5)).ceil() as usize).clamp(1, 100_000);
        let margin = distance / samples as f64 / 2.0;
        let parts: Vec<_> = if holder { c.parts.iter().map(|p| (p.radius, p.z0, p.height)).collect() } else { vec![] };
        let mut found = vec![];
        for step in 0..=samples {
            let s = step as f64 / samples as f64;
            let p = [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s - margin];
            found.clear();
            self.cylinder_intersects(p, c.radius + margin, c.cutting_length + 2.0 * margin, &mut found);
            let cutter = found.len();
            for &(r, z0, h) in &parts { self.cylinder_intersects([p[0], p[1], p[2] + z0], r + margin, h + 2.0 * margin, &mut found); }
            let half = 0.5 / samples as f64;
            for (i, &n) in found.iter().enumerate() {
                extend(&mut out, if i < cutter { ContactKind::Fixture } else { ContactKind::FixtureHolder }, Some(n), [(s - half).max(0.0), (s + half).min(1.0)]);
            }
        }
        // Uno staffaggio toccato anche dal tagliente è un urto solo, dell'utensile.
        let cut: Vec<_> = out.iter().filter(|h| h.0 == ContactKind::Fixture).map(|h| h.1).collect();
        for h in &mut out { if cut.contains(&h.1) { h.0 = ContactKind::Fixture; } }
        out
    }
}

/// Un contatto: tipo, staffaggio (nell'ordine di `Session::fixtures`) e tratto della passata, da 0 a 1.
type Hit = (ContactKind, Option<usize>, [f64; 2]);

/// Allunga l'ultimo tratto di quello staffaggio, se questo gli è attaccato, o ne comincia un altro.
fn extend(out: &mut Vec<Hit>, kind: ContactKind, fixture: Option<usize>, [from, to]: [f64; 2]) {
    match out.iter_mut().rev().find(|h| h.1 == fixture).filter(|h| from <= h.2[1] + 1e-9) {
        Some(h) => { h.2[1] = to; if kind == ContactKind::Fixture { h.0 = kind; } }
        None => out.push((kind, fixture, [from, to])),
    }
}

// ---------------------------------------------------------------- simulazione

/// Evento di collisione (consecutive dello stesso tipo e utensile unite), come `Collision` di nc-core.
#[derive(Clone, Debug)]
pub struct Collision {
    pub kind: ContactKind,
    pub move_index: usize,
    pub end_move: usize,
    pub line: usize,
    pub end_line: usize,
    pub time: f64,
    pub tool: i64,
    /// Lo staffaggio toccato, nell'ordine di `Session::fixtures`.
    pub fixture: Option<usize>,
    /// I tratti di tempo a contatto, in ordine.
    pub contacts: Vec<(f64, f64)>,
}

/// Grezzo all'istante di un checkpoint.
#[derive(Clone)]
struct Frame { cut: usize, time: f64, solid: Arc<Manifold>, volume: f64, tris: usize }

/// Superficie del grezzo pronta per la scena: triangoli sciolti (normali piane) e, per triangolo, l'utensile che l'ha
/// lavorata (base 1; 0 = faccia del grezzo iniziale).
pub struct StockMesh {
    pub positions: Vec<[f32; 3]>,
    pub tool: Vec<u32>,
    /// Per triangolo: faccia di una passata scolpita ([`sculpted`]).
    pub sculpted: Vec<bool>,
    /// Normale liscia di ogni vertice ([`smooth_normals`]).
    pub normals: Vec<[f32; 3]>,
    /// Spigoli vivi della superficie ([`feature_edges`]); vuoti per un checkpoint per la GPU (contorni nello shader).
    pub edges: Vec<[[f32; 3]; 2]>,
    pub volume: f64,
    /// Superficie per la GPU (`request` non esatta): prima passata non completa, tempo, superficie con il suo albero.
    pub checkpoint: Option<(usize, f64, Arc<crate::stock_gpu::Surface>)>,
}

/// Passata di una superficie scolpita: punta sferica o asse che gira. Fra una passata e l'altra restano creste che non sono
/// spigoli del pezzo, e i tratti del percorso fanno strisce che non sono facce.
pub(crate) fn sculpted(c: &EngineCut) -> bool {
    c.silhouette.is_empty() && (c.corner_radius > 0.0 && c.corner_radius >= c.radius - 1e-6 || c.axis.as_ref().is_some_and(|a| a.from != a.to))
}
/// Nei valori di `origins`: la faccia è di una passata scolpita.
const SCULPTED: u32 = 1 << 31;

/// Normali dei vertici come nel modello di partenza: attorno a ogni vertice si mediano, pesate con il loro angolo lì (così non
/// conta come sono divise in triangoli), le facce che piegano di meno di 15° e che possono essere strisce della stessa curva:
/// una faccia larga w piegata di θ sul vicino lo è se la freccia w·θ/8 sta in una tolleranza. Le strisce di un cilindro, di
/// uno smusso curvo o di una pala diventano una superficie sola; un piano, uno smusso, una parete e una cresta restano vivi.
// shortcut: la larghezza è del triangolo, non della faccia; un triangolo sottile di un piano può sfumare sul vicino.
fn smooth_normals(positions: &[[f32; 3]]) -> Vec<[f32; 3]> {
    let limit = 15f32.to_radians().cos();
    const SAG: f32 = 0.06;
    // Per triangolo: normale, larghezza e angolo a ogni vertice, 0 per una scheggia: lì la normale è solo rumore delle
    // coordinate.
    let faces: Vec<([f32; 3], f32, [f32; 3])> = positions.par_chunks_exact(3).map(|t| {
        let side = |i: usize, j: usize| [0, 1, 2].map(|k| t[j][k] - t[i][k]);
        let dot = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let (u, v, w) = (side(0, 1), side(0, 2), side(1, 2));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let l = dot(n, n).sqrt();
        let angle = |i: usize| if l > 1e-6 { l.atan2(dot(side(i, (i + 1) % 3), side(i, (i + 2) % 3))) } else { 0.0 };
        let long = dot(u, u).max(dot(v, v)).max(dot(w, w)).sqrt();
        (if l > 0.0 { n.map(|x| x / l) } else { [0.0, 0.0, 1.0] }, l / long.max(1e-12), [angle(0), angle(1), angle(2)])
    }).collect();
    // I vertici nello stesso punto, uno accanto all'altro. `+ 0.0` toglie il segno a −0.
    let mut at: Vec<([u32; 3], u32)> = positions.par_iter().enumerate().map(|(i, p)| (p.map(|x| (x + 0.0).to_bits()), i as u32)).collect();
    at.par_sort_unstable();
    let mut out: Vec<(u32, [f32; 3])> = at.par_chunk_by(|a, b| a.0 == b.0).flat_map_iter(|group| group.iter().map(|&(_, i)| {
        let (n, width, angles) = faces[i as usize / 3];
        let mut sum = n.map(|x| x * angles[i as usize % 3]);
        // Un ventaglio enorme (il centro di una faccia tonda) è piano o quasi: ne bastano alcune.
        for &(_, j) in group.iter().step_by(group.len().div_ceil(64)) {
            let (m, _, angles) = faces[j as usize / 3];
            let d = n[0] * m[0] + n[1] * m[1] + n[2] * m[2];
            if j != i && d > limit && width * (2.0 * (1.0 - d)).max(0.0).sqrt() / 8.0 <= SAG { for k in 0..3 { sum[k] += m[k] * angles[j as usize % 3]; } }
        }
        let l = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt();
        (i, if l > 0.0 { sum.map(|x| x / l) } else { n })
    })).collect();
    out.par_sort_unstable_by_key(|x| x.0);
    out.into_iter().map(|x| x.1).collect()
}

/// Linee di una mesh come quelle di uno STEP: pieghe oltre 30°, bordi aperti, il confine fra una faccia piana vera e
/// una superficie curva tassellata, anche tangente (dove inizia un raggio), e fra due facce piane vere oltre 5°. Dentro
/// un raggio o una superficie a sfaccettature piccole (le passate di una sferica) nessuna linea, e nemmeno fra le
/// strisce larghe di un cilindro grande (tornio: Ø500 a 316 lati, strisce di 5 mm a 1,1° l'una dall'altra).
// shortcut: «faccia piana vera» = regione complanare (entro 0,5°) larga più di FACE_WIDTH mm (area/diagonale); un raggio
// tassellato a strisce più larghe (raggi molto grandi con precisione grossolana) perde le linee tangenti e uno
// spallamento piano più stretto pure; due facce piane vere a meno di 5° restano senza linea, e un cilindro grosso a
// strisce larghe e meno di 72 lati (precisione molto grossolana) la tiene fra le strisce. Se serve, ricavare le facce
// dagli id di Manifold invece che dalla geometria.
/// `turned`: superficie di rivoluzione attorno a Z (grezzo del tornio). Le strisce dello stesso cilindro, cono o raggio
/// attorno all'asse (stessa pendenza nel profilo) sono una faccia, vera se nel profilo è lunga più di FACE_WIDTH: così
/// coni e smussi hanno le linee alle estremità e i raccordi le linee tangenti, anche se ogni striscia è sottile.
/// `made`: l'utensile che ha fatto un triangolo (0 nessuno) e se è una faccia scolpita ([`sculpted`]). Fra facce
/// scolpite dello stesso utensile le creste e i confini delle strisce non sono linee; una piega fra due facce piane vere sì.
pub fn feature_edges(tris: impl IntoIterator<Item = [[f32; 3]; 3]>, turned: bool, made: impl Fn(usize) -> (u32, bool)) -> Vec<[[f32; 3]; 2]> {
    const FACE_WIDTH: f64 = 2.0;
    const MICRO_STEP: f64 = 0.1;
    let ridge = 60f64.to_radians().cos();
    let (sharp, flat, bend) = (30f64.to_radians().cos(), 0.5f64.to_radians().cos(), 5f64.to_radians().cos());
    let tris: Vec<[[f32; 3]; 3]> = tris.into_iter().collect();
    let key = |q: [f32; 3]| q.map(|x| (f64::from(x) * 1e4).round() as i64);
    let mut normal = vec![[0.0f64; 3]; tris.len()];
    let mut area = vec![0.0f64; tris.len()];
    // Lati orientati ancora senza gemello: (triangolo, estremi).
    let mut open: HashMap<([i64; 3], [i64; 3]), (u32, [[f32; 3]; 2])> = HashMap::new();
    let mut pairs: Vec<(u32, u32, [[f32; 3]; 2])> = vec![];
    for (t, p) in tris.iter().enumerate() {
        let h = p.map(key);
        if h[0] == h[1] || h[1] == h[2] || h[2] == h[0] { continue; }
        let q = p.map(|v| v.map(f64::from));
        let (u, v) = ([0, 1, 2].map(|k| q[1][k] - q[0][k]), [0, 1, 2].map(|k| q[2][k] - q[0][k]));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        area[t] = l / 2.0;
        if l > 0.0 { normal[t] = n.map(|x| x / l); }
        for j in 0..3 {
            let k = (j + 1) % 3;
            match open.remove(&(h[k], h[j])) {
                Some((o, _)) => pairs.push((o, t as u32, [p[j], p[k]])),
                None => { open.insert((h[j], h[k]), (t as u32, [p[j], p[k]])); }
            }
        }
    }
    let dot = |a: u32, b: u32| { let (m, n) = (normal[a as usize], normal[b as usize]); m[0] * n[0] + m[1] * n[1] + m[2] * n[2] };
    // Facce piane: triangoli complanari connessi (unione per ranghi semplice con compressione dei cammini).
    let mut parent: Vec<u32> = (0..tris.len() as u32).collect();
    fn root(p: &mut [u32], mut i: u32) -> u32 { while p[i as usize] != i { p[i as usize] = p[p[i as usize] as usize]; i = p[i as usize]; } i }
    // Tornio: stessa pendenza nel profilo (Z della normale) e normali vicine attorno all'asse (lati della rivoluzione).
    let around = |a: u32, b: u32| {
        let (m, n) = (normal[a as usize], normal[b as usize]);
        let h = (m[0] * m[0] + m[1] * m[1]).sqrt() * (n[0] * n[0] + n[1] * n[1]).sqrt();
        (m[2] - n[2]).abs() < 1e-3 && h > 1e-3 && m[0] * n[0] + m[1] * n[1] > h * 15f64.to_radians().cos()
    };
    let mut ringed: Vec<u32> = vec![];
    for &(a, b, _) in &pairs {
        let ring = turned && around(a, b);
        if dot(a, b) > flat || ring {
            let (ra, rb) = (root(&mut parent, a), root(&mut parent, b));
            parent[ra as usize] = rb;
            if ring { ringed.push(a); }
        }
    }
    let ringed: std::collections::HashSet<u32> = ringed.into_iter().map(|t| root(&mut parent, t)).collect();
    // Per gruppo: area, riquadro, Z della normale, raggio minimo e massimo dall'asse Z.
    let mut stats: HashMap<u32, (f64, [f64; 3], [f64; 3], f64, [f64; 2])> = HashMap::new();
    for (t, p) in tris.iter().enumerate() {
        let e = stats.entry(root(&mut parent, t as u32)).or_insert((0.0, [f64::MAX; 3], [f64::MIN; 3], normal[t][2], [f64::MAX, f64::MIN]));
        e.0 += area[t];
        for v in p {
            for c in 0..3 { e.1[c] = e.1[c].min(f64::from(v[c])); e.2[c] = e.2[c].max(f64::from(v[c])); }
            let r = f64::from(v[0]).hypot(f64::from(v[1]));
            e.4 = [e.4[0].min(r), e.4[1].max(r)];
        }
    }
    // Gradino: faccia non orizzontale alta meno di MICRO_STEP, come pareti e smussi minuscoli fra le corde di un arco
    // che scende in Z (elica); lo spigolo vero lo segna il contorno della GPU.
    // shortcut: gradini solo lungo Z (3 assi); con l'asse inclinato restano le loro linee.
    let real: HashMap<u32, (bool, bool)> = stats.into_iter().map(|(r, (a, lo, hi, nz, rr))| {
        let diag = (0..3).map(|c| (hi[c] - lo[c]).powi(2)).sum::<f64>().sqrt();
        let wide = if ringed.contains(&r) { (rr[1] - rr[0]).hypot(hi[2] - lo[2]) > FACE_WIDTH } else { a > diag.max(1e-9) * FACE_WIDTH };
        (r, (wide, nz.abs() < 0.99 && hi[2] - lo[2] < MICRO_STEP))
    }).collect();
    // Lati di triangoli quasi nulli: la normale non vale, niente linea.
    let solid = |t: u32| area[t as usize] > 1e-8;
    let mut out: Vec<[[f32; 3]; 2]> = open.into_values().map(|(_, e)| e).collect();
    for (a, b, e) in pairs {
        if !solid(a) || !solid(b) { continue; }
        let d = dot(a, b);
        let (ga, gb) = (root(&mut parent, a), root(&mut parent, b));
        // Dentro la stessa faccia di rivoluzione nessuna linea, nemmeno fra strisce larghe.
        if ga == gb && ringed.contains(&ga) { continue; }
        let ((ra, ma), (rb, mb)) = (real[&ga], real[&gb]);
        let ((ta, sa), (tb, sb)) = (made(a as usize), made(b as usize));
        if sa && sb && ta == tb && d > ridge && !(ra && rb && d <= sharp) { continue; }
        // Il bordo di un gradino fra facce piccole non è uno spigolo del pezzo: niente linea.
        if !ra && !rb && (ma || mb) { continue; }
        if d <= sharp || (d < flat && ra != rb) || (ra && rb && d < bend) { out.push(e); }
    }
    out
}

#[derive(Default)]
struct State {
    frames: Vec<Frame>,
    collisions: Vec<Collision>,
    cursor: usize,
    done: bool,
    error: Option<String>,
    build_ms: f64,
    skipped: u32,
    initial: f64,
    /// Tempo richiesto dalla vista e superficie mostrata (con il suo tempo e la sua versione).
    want: Option<f64>,
    /// Superficie esatta al tempo richiesto (grezzo trasparente) o solo il checkpoint, al resto pensa la GPU.
    exact: bool,
    /// Con le linee di spigoli e raggi (a riproduzione ferma).
    lines: bool,
    /// Riproduzione: la superficie mostrata si tiene finché la GPU può sottrarre da sola le passate dopo (vedi `view`).
    hold: bool,
    shown: Option<(f64, Arc<StockMesh>)>,
    shown_lines: bool,
    version: u64,
    /// La richiesta (tempo, esatta, linee) su cui la vista ha avuto un errore interno: la sua superficie non arriverà.
    failed: Option<(f64, bool, bool)>,
    /// Prove: la vista si rompe a questo istante.
    #[cfg(test)]
    breaks: Option<f64>,
}

struct Shared { state: Mutex<State>, wake: Condvar, cancel: AtomicBool }

/// La simulazione in corso: due thread che lavorano finché esiste.
pub struct StockSim {
    shared: Arc<Shared>,
    pub cut_count: usize,
    pub precision: f64,
    pub plan: Arc<CutPlan>,
    pub program: Arc<Program>,
}

/// Opzioni del precalcolo: verifiche e staffaggi.
pub struct SimOptions {
    pub holder: bool,
    pub fixtures: Option<Fixtures>,
    /// Simulazione completa su disco: si rilegge se c'è, si scrive a calcolo finito.
    pub cache: Option<RunCache>,
}

impl Drop for StockSim {
    fn drop(&mut self) {
        self.shared.cancel.store(true, Ordering::Relaxed);
        self.shared.wake.notify_all();
    }
}

/// Inizio della passata k nel tempo del programma (`cutStart`).
fn cut_start(plan: &CutPlan, program: &Program, k: usize) -> f64 {
    let m = plan.moves[k] as usize;
    if k > 0 && plan.moves[k - 1] as usize == m { plan.end[k - 1] } else { program.moves[m].t0 }
}

/// Passate complete prima del tempo t e frazione di quella in corso.
fn locate(plan: &CutPlan, program: &Program, t: f64) -> (usize, f64) {
    let k = plan.end.partition_point(|&e| e <= t + 1e-9);
    if k >= plan.cuts.len() { return (plan.cuts.len(), 0.0); }
    let (s, e) = (cut_start(plan, program, k), plan.end[k]);
    (k, if e > s { ((t - s) / (e - s)).clamp(0.0, 1.0) } else { 0.0 })
}

fn edges_of(m: &StockMesh, turned: bool) -> Vec<[[f32; 3]; 2]> {
    feature_edges(m.positions.chunks_exact(3).map(|t| [t[0], t[1], t[2]]), turned, |i| (m.tool[i], m.sculpted[i]))
}

#[cfg(test)]
fn mesh_of(solid: &Manifold, origins: &Mutex<HashMap<i32, u32>>) -> StockMesh {
    let mut m = mesh_of_inner(solid, origins);
    m.edges = edges_of(&m, false);
    m
}

fn mesh_of_inner(solid: &Manifold, origins: &Mutex<HashMap<i32, u32>>) -> StockMesh {
    let gl: MeshGL = solid.get_mesh_gl(-1);
    let np = gl.num_prop as usize;
    let pos = |v: u32| { let o = v as usize * np; [gl.vert_properties[o], gl.vert_properties[o + 1], gl.vert_properties[o + 2]] };
    let ntri = gl.tri_verts.len() / 3;
    let (mut tool, mut sculpted) = (vec![0; ntri], vec![false; ntri]);
    let origins = origins.lock().unwrap();
    for (r, id) in gl.run_original_id.iter().enumerate() {
        let Some(&t) = origins.get(&(*id as i32)) else { continue };
        let (a, b) = (gl.run_index[r] as usize / 3, gl.run_index.get(r + 1).map_or(ntri, |&x| x as usize / 3));
        let run = a.min(ntri)..b.min(ntri);
        tool[run.clone()].fill(t & !SCULPTED);
        sculpted[run].fill(t & SCULPTED != 0);
    }
    let positions: Vec<[f32; 3]> = gl.tri_verts.iter().map(|&v| pos(v)).collect();
    let normals = smooth_normals(&positions);
    StockMesh { positions, tool, sculpted, normals, edges: vec![], volume: solid.volume(), checkpoint: None }
}

/// Il grezzo al tempo `time` (passate complete fino a `cut`) come superficie per la GPU: senza spigoli, con l'albero.
fn checkpoint_mesh(cut: usize, time: f64, solid: &Manifold, origins: &Mutex<HashMap<i32, u32>>) -> StockMesh {
    let mut m = mesh_of_inner(solid, origins);
    m.checkpoint = Some((cut, time, Arc::new(crate::stock_gpu::surface(&m.positions, &m.normals, &m.tool, &m.sculpted))));
    m
}

impl StockSim {
    /// Avvia precalcolo e vista sul grezzo `solid` (riquadro o modelli) con il piano dei tagli del programma. `prepare` fa le
    /// opzioni nel thread del grezzo: finché non finisce il calcolo risulta fermo all'inizio.
    pub fn start(program: Arc<Program>, plan: Arc<CutPlan>, solid: Manifold, precision: f64, prepare: impl FnOnce() -> SimOptions + Send + 'static) -> StockSim {
        // Il piano va costruito con gli archi come corde (`chord_arcs`): ognuna tiene il suo arco.
        debug_assert!(plan.cuts.iter().all(|c| c.arc.is_none_or(|a| a.sweep.abs() <= PI / 18.0 + 1e-9)));
        let solid = solid.as_original();
        let initial = solid.volume();
        let origins = Arc::new(Mutex::new(HashMap::new()));
        let shared = Arc::new(Shared { state: Mutex::new(State { initial, ..Default::default() }), wake: Condvar::new(), cancel: AtomicBool::new(false) });
        let tris = solid.num_tri();
        shared.state.lock().unwrap().frames.push(Frame { cut: 0, time: 0.0, solid: Arc::new(solid.clone()), volume: initial, tris });
        let sim = StockSim { shared: shared.clone(), cut_count: plan.cuts.len(), precision, plan: plan.clone(), program: program.clone() };
        let tol = precision;
        // La vista parte dopo la lettura della cache, così il primo grezzo mostrato parte già dai checkpoint salvati.
        spawn("tm-grezzo", move || {
            // Un pool suo per la vista e uno per il precalcolo: né la vista né il resto dell'app (pool globale di rayon) aspettano
            // dietro alle code del precalcolo. Quello della vista alla sua classe: a computer carico i pezzi presi da un thread
            // del pool globale restavano in attesa del processore, e la superficie con loro.
            let pool = |name: &'static str| rayon::ThreadPoolBuilder::new().thread_name(move |i| format!("{name}-{i}")).stack_size(64 << 20);
            let opts = std::panic::catch_unwind(std::panic::AssertUnwindSafe(prepare));
            // Come nel precalcolo: un errore interno si dice, e la riproduzione non lo aspetta per sempre.
            let Ok(opts) = opts else { return finish(&shared, true) };
            if shared.cancel.load(Ordering::Relaxed) { return; }
            let loaded = opts.cache.as_ref().is_some_and(|c| c.load_into(&shared, plan.cuts.len(), &origins));
            {
                let (shared, program, plan, solid, origins) = (shared.clone(), program.clone(), plan.clone(), solid.clone(), origins.clone());
                let pool = pool("tm-vista").start_handler(|_| raise_priority()).build();
                spawn("tm-grezzo-vista", move || {
                    raise_priority();
                    let run = || view(&shared, &program, &plan, Stock::new(solid, tol, origins));
                    match pool { Ok(p) => p.install(run), Err(_) => run() }
                });
            }
            if loaded { return; }
            let cache = opts.cache.clone();
            let run = || precompute(&shared, &program, &plan, Stock::new(solid, tol, origins.clone()), opts);
            match pool("tm-precalcolo").build() { Ok(p) => p.install(run), Err(_) => run() }
            if let Some(c) = cache { c.save(&shared, &origins); }
        });
        sim
    }

    /// Chiede il grezzo al tempo t: la vista lo prepara in background (vale l'ultima richiesta). `exact`: la superficie
    /// con i suoi spigoli, per il disegno della CPU; altrimenti per la GPU, che sottrae le passate fra la superficie
    /// pronta e il tempo mostrato.
    /// `lines`: anche le linee di spigoli e raggi (l'app le chiede sempre; i test no).
    pub fn request(&self, t: f64, exact: bool, lines: bool) {
        let mut s = self.shared.state.lock().unwrap();
        if s.want != Some(t) || s.exact != exact || s.lines != lines { s.want = Some(t); s.exact = exact; s.lines = lines; s.failed = None; self.shared.wake.notify_all(); }
    }

    /// In riproduzione la superficie si può tenere per un po'; da chiamare prima di `request`.
    pub fn hold(&self, on: bool) {
        let mut s = self.shared.state.lock().unwrap();
        if s.hold != on { s.hold = on; self.shared.wake.notify_all(); }
    }

    /// Prima passata oltre la finestra del checkpoint che parte dalla passata `cut`, mostrato al tempo `t`: quella del
    /// checkpoint dopo la passata in corso a t (il checkpoint mostrato può essere indietro di più checkpoint), o
    /// `AHEAD_CUTS` passate oltre; mai più di `AHEAD_CUTS` oltre `cut` (`renderSpan`).
    pub fn span_end(&self, cut: usize, t: f64) -> usize {
        let k = locate(&self.plan, &self.program, t).0.max(cut);
        let s = self.shared.state.lock().unwrap();
        s.frames.iter().map(|f| f.cut).find(|&c| c > k).unwrap_or(k + AHEAD_CUTS).min(cut + AHEAD_CUTS).min(self.cut_count)
    }

    /// Le passate da `from` a quella in corso al tempo `t`.
    pub fn begun(&self, from: usize, t: f64) -> impl Iterator<Item = &EngineCut> {
        let to = (locate(&self.plan, &self.program, t).0 + 1).min(self.cut_count);
        self.plan.cuts[from.min(to)..to].iter()
    }

    /// Inizio della passata k nel tempo del programma.
    pub fn cut_start(&self, k: usize) -> f64 { cut_start(&self.plan, &self.program, k) }

    /// Superficie mostrata, con la sua versione (cambia a ogni nuova superficie).
    pub fn shown(&self) -> (u64, Option<Arc<StockMesh>>) {
        let s = self.shared.state.lock().unwrap();
        (s.version, s.shown.as_ref().map(|x| x.1.clone()))
    }

    /// Tempo della superficie mostrata (−1 se non ce n'è ancora una).
    pub fn shown_time(&self) -> f64 { self.shared.state.lock().unwrap().shown.as_ref().map_or(-1.0, |x| x.0) }
    pub fn collisions(&self) -> Vec<Collision> { self.shared.state.lock().unwrap().collisions.clone() }
    pub fn collision_count(&self) -> usize { self.shared.state.lock().unwrap().collisions.len() }

    /// Il volume a programma finito; niente se il calcolo non è arrivato in fondo o ha saltato delle passate.
    pub fn final_volume(&self) -> Option<f64> {
        let s = self.shared.state.lock().unwrap();
        s.frames.last().filter(|_| s.done && s.error.is_none() && s.skipped == 0).map(|f| f.volume)
    }

    /// La superficie richiesta non arriverà: un errore interno mentre la si preparava. Si riprova quando cambia la richiesta.
    pub fn failed(&self) -> bool {
        let s = self.shared.state.lock().unwrap();
        s.failed.is_some() && s.failed == s.want.map(|t| (t, s.exact, s.lines))
    }

    /// Precalcolo finito e superficie mostrata al tempo richiesto: niente da ridisegnare finché non cambia il tempo.
    pub fn settled(&self) -> bool {
        let failed = self.failed();
        let s = self.shared.state.lock().unwrap();
        s.done && failed || s.done && s.shown_lines == s.lines && s.shown.as_ref().is_some_and(|x| Some(x.0) == s.want && x.1.checkpoint.is_none() == s.exact)
    }

    /// Tempo di programma coperto dall'ultimo checkpoint (la riproduzione non lo supera finché il precalcolo lavora).
    pub fn built_time(&self, total: f64) -> f64 {
        let s = self.shared.state.lock().unwrap();
        if s.done { total } else { s.frames.last().map_or(0.0, |f| f.time) }
    }

    pub fn status(&self) -> SimStatus {
        let s = self.shared.state.lock().unwrap();
        let n = self.cut_count;
        SimStatus {
            done: s.done, progress: if n == 0 { 1.0 } else { (s.cursor as f64 / n as f64).min(1.0) }, build_ms: s.build_ms,
            frames: s.frames.len(), bytes: s.frames.iter().map(|f| f.tris * BYTES_PER_TRI).sum(), skipped: s.skipped, initial: s.initial,
            error: s.error.clone(),
        }
    }
}

pub struct SimStatus {
    pub done: bool,
    pub progress: f64,
    pub build_ms: f64,
    pub frames: usize,
    pub bytes: usize,
    pub skipped: u32,
    pub initial: f64,
    pub error: Option<String>,
}

/// Il kernel ricorre in profondità: 64 MiB come il lettore STEP.
/// La vista sopra il precalcolo: ogni fotogramma aspetta la sua superficie (QoS user-initiated su macOS). Il precalcolo
/// resta alla classe predefinita, sotto l'interfaccia di ogni app, così non blocca il computer: utility lo rallentava
/// del 25–40% su un M5 anche a macchina ferma.
/// Su Windows la vista sta un gradino sopra il precalcolo, per lo stesso motivo, e sotto l'interfaccia (`full_speed`).
/// shortcut: niente su Linux, dove alzare la priorità chiede un permesso.
fn raise_priority() {
    #[cfg(target_os = "macos")]
    // SAFETY: cambia solo la classe del thread corrente.
    unsafe {
        libc::pthread_set_qos_class_self_np(libc::qos_class_t::QOS_CLASS_USER_INITIATED, 0);
    }
    #[cfg(windows)]
    // SAFETY: cambia solo la priorità del thread corrente.
    unsafe {
        use windows_sys::Win32::System::Threading::{GetCurrentThread, SetThreadPriority, THREAD_PRIORITY_ABOVE_NORMAL};
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
    }
}

/// Windows 11 abbassa la classe dei processi con la finestra coperta o ridotta, e a batteria li mette sui core
/// efficienti: il precalcolo continua mentre si lavora in un'altra finestra, quindi si chiede sempre HighQoS. Senza
/// calcoli da fare l'app non consuma comunque. Si chiama dal thread dell'interfaccia, che va sopra la vista: il suo pool ha
/// un thread per core e altrimenti le toglierebbe il processore.
pub(crate) fn full_speed() {
    #[cfg(windows)]
    // SAFETY: il sistema legge solo `state`, della lunghezza indicata; se la versione non lo conosce rifiuta e basta.
    unsafe {
        use windows_sys::Win32::System::Threading::{
            GetCurrentProcess, PROCESS_POWER_THROTTLING_CURRENT_VERSION, PROCESS_POWER_THROTTLING_EXECUTION_SPEED,
            PROCESS_POWER_THROTTLING_STATE, ProcessPowerThrottling, SetProcessInformation, GetCurrentThread, SetThreadPriority,
            THREAD_PRIORITY_HIGHEST,
        };
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
        let state = PROCESS_POWER_THROTTLING_STATE {
            Version: PROCESS_POWER_THROTTLING_CURRENT_VERSION, ControlMask: PROCESS_POWER_THROTTLING_EXECUTION_SPEED, StateMask: 0,
        };
        SetProcessInformation(GetCurrentProcess(), ProcessPowerThrottling, (&raw const state).cast(), size_of_val(&state) as u32);
    }
}

/// Memoria per i checkpoint in RAM: un ottavo di quella installata, fra 384 MB e 4 GB. Più checkpoint, partenze più
/// vicine quando si sposta il tempo.
fn frame_budget() -> usize {
    static BUDGET: std::sync::OnceLock<usize> = std::sync::OnceLock::new();
    *BUDGET.get_or_init(|| (installed_ram() / 8).clamp(MIN_FRAME_BUDGET, 4 << 30))
}

/// RAM installata in byte; 0 se il sistema non lo dice (vale il minimo di `frame_budget`).
fn installed_ram() -> usize {
    #[cfg(target_os = "macos")]
    // SAFETY: sysconf legge solo una costante del sistema.
    return unsafe { (libc::sysconf(libc::_SC_PHYS_PAGES).max(0) as usize).saturating_mul(libc::sysconf(libc::_SC_PAGESIZE).max(0) as usize) };
    #[cfg(windows)]
    // SAFETY: GlobalMemoryStatusEx scrive solo in `s`, che dichiara la sua lunghezza.
    return unsafe {
        use windows_sys::Win32::System::SystemInformation::{GlobalMemoryStatusEx, MEMORYSTATUSEX};
        let mut s = MEMORYSTATUSEX { dwLength: size_of::<MEMORYSTATUSEX>() as u32, ..Default::default() };
        if GlobalMemoryStatusEx(&mut s) == 0 { 0 } else { usize::try_from(s.ullTotalPhys).unwrap_or(usize::MAX) }
    };
    #[cfg(not(any(target_os = "macos", windows)))]
    return std::fs::read_to_string("/proc/meminfo").map_or(0, |t| mem_total(&t));
}

/// La riga `MemTotal:` di `/proc/meminfo`, in byte.
#[cfg(any(test, not(any(target_os = "macos", windows))))]
fn mem_total(meminfo: &str) -> usize {
    let kb = meminfo.lines().find_map(|l| l.strip_prefix("MemTotal:")?.split_whitespace().next()?.parse::<usize>().ok());
    kb.map_or(0, |kb| kb.saturating_mul(1024))
}

pub(crate) fn spawn(name: &str, f: impl FnOnce() + Send + 'static) {
    std::thread::Builder::new().name(name.into()).stack_size(64 << 20).spawn(f).expect("thread della simulazione");
}

fn precompute(shared: &Shared, program: &Program, plan: &CutPlan, mut stock: Stock, opts: SimOptions) {
    let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let n = plan.cuts.len();
        // Finestra di un checkpoint: al più RENDER_CUTS passate che asportano, al più CHECKPOINT_CUTS in tutto.
        let tilted = |k: usize| plan.cuts[k..n.min(k + CHECKPOINT_CUTS)].iter().any(|c| c.axis.is_some());
        // Il grezzo di partenza: quello che le passate inclinate di una finestra tolgono si prepara da qui, in anticipo e
        // sempre uguale. Con un grezzo più alto del vero i volumi arrivano solo più in su.
        let whole = Stock::new(stock.solid.clone(), stock.tol, stock.origins.clone());
        let ahead = |k: usize, size: usize| {
            let cuts = &plan.cuts[k..n.min(k + size)];
            if !tilted(k) || shared.cancel.load(Ordering::Relaxed) || !cuts.iter().all(|c| !c.cutting || c.axis.is_some()) { return None; }
            whole.union(&cuts.iter().filter(|c| whole.removes(c)).map(|c| (c.clone(), 1.0)).collect::<Vec<_>>())
        };
        // Una sottrazione costa quanto tutto il grezzo, non quanto la passata: su un grezzo fitto se ne fanno meno, più grandi.
        // I checkpoint in meno non si vedono: con grezzi così la memoria ne tiene comunque uno ogni tanto (`thin`).
        let size = |stock: &Stock| if stock.solid.num_tri() > HEAVY_TRIS { HEAVY_CHECKPOINT_CUTS } else { TILT_CHECKPOINT_CUTS };
        // Le unioni costano più di tutto e le ultime di ognuna vanno su un core solo: se ne fanno molte insieme, mentre si
        // sottraggono quelle già pronte. Con thread loro: la sottrazione, che aspetta i suoi pezzi, altrimenti si prende in
        // carico un'unione intera.
        let threads = rayon::current_num_threads();
        let crew = rayon::ThreadPoolBuilder::new().thread_name(|i| format!("tm-anticipo-{i}")).stack_size(64 << 20).num_threads(threads).build().expect("thread della simulazione");
        crew.in_place_scope_fifo(|s| {
            let (mut k, mut planned) = (0, 0);
            let mut queue = std::collections::VecDeque::new();
            while k < n && !shared.cancel.load(Ordering::Relaxed) {
                while queue.len() < threads * 2 && planned < n && tilted(planned) {
                    let ((from, size), (tx, rx), ahead) = ((planned, size(&stock)), std::sync::mpsc::channel(), &ahead);
                    s.spawn_fifo(move |_| { tx.send(ahead(from, size)).ok(); });
                    planned += size;
                    queue.push_back((planned, size, rx));
                }
                k = match queue.pop_front() {
                    Some((end, size, rx)) => {
                        // Niente: un errore interno di là, che arriva qui alla fine.
                        let Ok(tools) = rx.recv() else { return };
                        // Finire un arco può aver preso passate da qui: si arriva comunque a `end`, o tutte le unioni già in
                        // coda sarebbero di altre passate. Togliere di nuovo quelle già tolte non cambia niente.
                        if end <= k { continue; }
                        advance(shared, program, plan, &mut stock, &opts, k, end - k, size, tools)
                    }
                    None => advance(shared, program, plan, &mut stock, &opts, k, CHECKPOINT_CUTS, RENDER_CUTS, None),
                };
                planned = planned.max(k);
            }
        });
    }));
    finish(shared, run.is_err());
}

/// Un checkpoint: contatti e asportazione delle passate da `k`, al più `window`, di cui al più `most` che asportano. `tools`:
/// quello che tolgono tutte insieme, se già pronto. Dà la prima passata non fatta; `k` se la simulazione è annullata.
#[allow(clippy::too_many_arguments)]
fn advance(shared: &Shared, program: &Program, plan: &CutPlan, stock: &mut Stock, opts: &SimOptions, mut k: usize, window: usize, most: usize, tools: Option<Manifold>) -> usize {
    let n = plan.cuts.len();
    if shared.cancel.load(Ordering::Relaxed) { return k; }
    let began = Instant::now();
    let (from, mut drawn, mut changed) = (k, 0, false);
    let mut hits = vec![];
    // Chi non può toccare il grezzo d'inizio finestra, cercato su tutti i core: gli altri si guardano uno alla volta.
    if stock.faces.is_none() { stock.refresh(); }
    let look = |stock: &Stock, doubt: &[bool]| -> Vec<bool> {
        let Some(faces) = &stock.faces else { return doubt.to_vec() };
        plan.cuts[from..].par_iter().zip(doubt).map(|(c, d)| *d && (!c.silhouette.is_empty() || !suspects(faces, stock.bbox, c, opts.holder).is_empty())).collect()
    };
    // Un arco non si divide fra due sottrazioni: le sue due metà non combacerebbero al millesimo, e lì si vedrebbe una linea.
    let inside_arc = |k: usize| k > from && k - from < window + ARC_CUTS && plan.cuts[k - 1].arc.is_some_and(|a| plan.cuts[k].arc.is_some_and(|b| (a.cx, a.cy) == (b.cx, b.cy)));
    let mut doubt = look(stock, &vec![true; (window + ARC_CUTS).min(n - from)]);
    // L'albero nuovo costa come centinaia di queste ricerche: solo se quello vecchio lascia dubbi.
    if !stock.fresh && doubt.contains(&true) { stock.refresh(); doubt = look(stock, &doubt); }
    while k < n && (k - from < window || tools.is_none() && inside_arc(k)) {
        let c = &plan.cuts[k];
        let removes = stock.removes(c);
        if removes && k > from && drawn + 1 > most && !inside_arc(k) { break; }
        if doubt[k - from] {
            if let Some((kind, at)) = stock.contact(c, opts.holder) { hits.push((k, (kind, None, at))); }
        }
        if let Some(f) = &opts.fixtures { hits.extend(f.hits(c, opts.holder).into_iter().map(|h| (k, h))); }
        if removes {
            stock.queue(c, 1.0);
            drawn += 1;
            changed = true;
            if tools.is_none() && stock.pending.len() >= BATCH_LIMIT && !(k + 1 < n && inside_arc(k + 1)) { stock.flush(); }
        }
        k += 1;
    }
    match tools.filter(|_| !stock.pending.is_empty()) {
        Some(tools) => { stock.pending.clear(); stock.subtract(&tools); }
        None => stock.flush(),
    }
    // Prima del blocco: la vista e l'interfaccia non aspettano la copia e il volume.
    let made = changed.then(|| (Arc::new(stock.solid.clone()), stock.solid.volume()));
    let mut s = shared.state.lock().unwrap();
    for (k, hit) in hits { add_collision(&mut s.collisions, program, plan, k, hit); }
    let time = if k >= n { program.stats.total_time } else { plan.end[k - 1] };
    let (solid, volume) = made.unwrap_or_else(|| { let f = s.frames.last().expect("il grezzo iniziale c'è sempre"); (f.solid.clone(), f.volume) });
    s.frames.push(Frame { cut: k, time, tris: solid.num_tri(), solid, volume });
    thin(&mut s.frames);
    s.cursor = k;
    s.skipped = stock.skipped;
    s.build_ms += began.elapsed().as_secs_f64() * 1000.0;
    drop(s);
    shared.wake.notify_all();
    k
}

/// Fine del calcolo, anche per un errore interno.
fn finish(shared: &Shared, failed: bool) {
    let mut s = shared.state.lock().unwrap();
    s.done = true;
    if failed { s.error = Some(tr("Errore interno della simulazione del grezzo").into()); }
    drop(s);
    shared.wake.notify_all();
}

// ---------------------------------------------------------------- cache su disco

/// Versione del formato e del calcolo: cambiarla quando cambia il motore, così le voci vecchie non si leggono più.
const RUN_CACHE_VERSION: u64 = 8;
const RUN_CACHE_MAGIC: &[u8; 8] = b"TMRUN-RS";
/// Spazio della cartella (`RUN_CACHE_MAX_BYTES` × 2 della prima versione): oltre si eliminano le voci lette meno di recente.
const RUN_CACHE_CAP: u64 = 512 << 20;

/// Impronta della chiave: FNV-1a per il nome del file (stabile fra le versioni di Rust) e SipHash per la verifica nel
/// file (se cambia con Rust la voce manca, non è mai sbagliata). Si scrive come un `io::Write`.
pub struct KeyHasher(u64, std::hash::DefaultHasher);

impl KeyHasher {
    pub fn new() -> KeyHasher {
        let mut h = KeyHasher(0xcbf2_9ce4_8422_2325, std::hash::DefaultHasher::new());
        std::io::Write::write_all(&mut h, &RUN_CACHE_VERSION.to_le_bytes()).ok();
        h
    }
}

impl std::io::Write for KeyHasher {
    fn write(&mut self, b: &[u8]) -> std::io::Result<usize> {
        self.0 = b.iter().fold(self.0, |h, &x| (h ^ u64::from(x)).wrapping_mul(0x0100_0000_01b3));
        self.1.write(b);
        Ok(b.len())
    }
    fn flush(&mut self) -> std::io::Result<()> { Ok(()) }
}

/// Simulazioni complete su disco (`runStore.ts` + `runCache.ts`): un file per chiave in `dir`, scritto a calcolo finito
/// in modo atomico; ogni checkpoint è il solido di Manifold (MeshGL) con gli utensili delle sue facce.
#[derive(Clone)]
pub struct RunCache { dir: PathBuf, name: u64, check: u64 }

#[derive(serde::Serialize, serde::Deserialize)]
struct RunMeta { skipped: u32, origins: Vec<(u32, u32)>, collisions: Vec<(u8, usize, usize, usize, usize, f64, i64, Option<usize>, Vec<(f64, f64)>)>, frames: Vec<FrameMeta> }

/// Un checkpoint: i vettori piccoli di MeshGL qui, quelli grandi (vertici, triangoli, facce) in coda al file.
#[derive(serde::Serialize, serde::Deserialize)]
struct FrameMeta {
    cut: usize, time: f64, volume: f64, same: bool, num_prop: u32, verts: usize, tris: usize, faces: usize,
    merge_from: Vec<u32>, merge_to: Vec<u32>, run_index: Vec<u32>, run_original_id: Vec<u32>, run_transform: Vec<f32>, tolerance: f32,
}

const KINDS: [ContactKind; 5] = [ContactKind::Rapid, ContactKind::Shank, ContactKind::Holder, ContactKind::Fixture, ContactKind::FixtureHolder];

impl RunCache {
    pub fn new(dir: PathBuf, key: KeyHasher) -> RunCache { RunCache { dir, name: key.0, check: key.1.finish() } }
    fn path(&self) -> PathBuf { self.dir.join(format!("{:016x}.bin", self.name)) }

    fn save(&self, shared: &Shared, origins: &Mutex<HashMap<i32, u32>>) {
        let s = shared.state.lock().unwrap();
        if !s.done || s.error.is_some() || shared.cancel.load(Ordering::Relaxed) { return; }
        let (frames, collisions, skipped) = (s.frames.clone(), s.collisions.clone(), s.skipped);
        drop(s);
        let origins = origins.lock().unwrap().iter().map(|(&id, &t)| (id as u32, t)).collect();
        let bytes = self.encode(&frames, &collisions, skipped, origins);
        if bytes.len() as u64 > RUN_CACHE_CAP / 2 || std::fs::create_dir_all(&self.dir).is_err() { return; }
        // Scrittura atomica: un file a metà non diventa mai una voce valida.
        let (path, temp) = (self.path(), self.dir.join(format!("{:016x}.{}.tmp", self.name, std::process::id())));
        if std::fs::write(&temp, bytes).and_then(|()| std::fs::rename(&temp, &path)).is_err() { std::fs::remove_file(&temp).ok(); return; }
        self.evict();
    }

    fn encode(&self, frames: &[Frame], collisions: &[Collision], skipped: u32, origins: Vec<(u32, u32)>) -> Vec<u8> {
        let mut tail = vec![];
        let mut metas = vec![];
        for (i, f) in frames.iter().enumerate() {
            let same = i > 0 && Arc::ptr_eq(&f.solid, &frames[i - 1].solid);
            let gl = if same { MeshGL::default() } else { f.solid.get_mesh_gl(-1) };
            for x in &gl.vert_properties { tail.extend(x.to_le_bytes()); }
            for x in gl.tri_verts.iter().chain(&gl.face_id) { tail.extend(x.to_le_bytes()); }
            metas.push(FrameMeta {
                cut: f.cut, time: f.time, volume: f.volume, same, num_prop: gl.num_prop, verts: gl.vert_properties.len(), tris: gl.tri_verts.len(),
                faces: gl.face_id.len(), merge_from: gl.merge_from_vert, merge_to: gl.merge_to_vert, run_index: gl.run_index,
                run_original_id: gl.run_original_id, run_transform: gl.run_transform, tolerance: gl.tolerance,
            });
        }
        let collisions = collisions.iter().map(|c| (c.kind as u8, c.move_index, c.end_move, c.line, c.end_line, c.time, c.tool, c.fixture, c.contacts.clone())).collect();
        let meta = serde_json::to_vec(&RunMeta { skipped, origins, collisions, frames: metas }).unwrap_or_default();
        let mut out = RUN_CACHE_MAGIC.to_vec();
        out.extend(self.check.to_le_bytes());
        out.extend((meta.len() as u64).to_le_bytes());
        out.extend(meta);
        out.extend(tail);
        out
    }

    /// Legge la voce e la mette nello stato (checkpoint, collisioni, fine del calcolo); false se manca o non è valida.
    fn load_into(&self, shared: &Shared, cut_count: usize, origins: &Mutex<HashMap<i32, u32>>) -> bool {
        let path = self.path();
        let Ok(bytes) = std::fs::read(&path) else { return false };
        let Some((frames, collisions, skipped, ids)) = self.decode(&bytes, cut_count) else { return false };
        // Ultimo uso: l'eliminazione per spazio parte dalle voci lette meno di recente.
        std::fs::File::options().write(true).open(&path).and_then(|f| f.set_modified(std::time::SystemTime::now())).ok();
        origins.lock().unwrap().extend(ids);
        let mut s = shared.state.lock().unwrap();
        s.frames = frames;
        s.collisions = collisions;
        s.skipped = skipped;
        s.cursor = cut_count;
        s.done = true;
        drop(s);
        shared.wake.notify_all();
        true
    }

    /// Decodifica con controlli completi: file troncato, alterato o di un'altra chiave → None. Gli id originali delle
    /// facce si rinnovano (quelli salvati potrebbero coincidere con id già dati in questo processo).
    #[allow(clippy::type_complexity)]
    fn decode(&self, bytes: &[u8], cut_count: usize) -> Option<(Vec<Frame>, Vec<Collision>, u32, HashMap<i32, u32>)> {
        let rest = bytes.strip_prefix(RUN_CACHE_MAGIC)?;
        let (check, rest) = rest.split_at_checked(8)?;
        if u64::from_le_bytes(check.try_into().ok()?) != self.check { return None; }
        let (len, rest) = rest.split_at_checked(8)?;
        let (meta, mut tail) = rest.split_at_checked(usize::try_from(u64::from_le_bytes(len.try_into().ok()?)).ok()?)?;
        let meta: RunMeta = serde_json::from_slice(meta).ok()?;
        let saved: HashMap<u32, u32> = meta.origins.into_iter().collect();
        let (mut fresh, mut ids) = (HashMap::new(), HashMap::new());
        // Prima la lettura in ordine, poi i solidi tutti insieme (quasi tutto il tempo): (passata, tempo, volume, mesh se nuova).
        let mut read: Vec<(usize, f64, f64, Option<MeshGL>)> = vec![];
        for f in meta.frames {
            let ok = f.cut <= cut_count && read.last().is_none_or(|p| p.0 <= f.cut) && f.time.is_finite() && f.volume.is_finite();
            if !ok { return None; }
            if f.same { read.push((f.cut, f.time, f.volume, None)); continue; }
            let mut take = |n: usize| -> Option<&[u8]> { let (a, b) = tail.split_at_checked(n.checked_mul(4)?)?; tail = b; Some(a) };
            let words = |b: &[u8]| b.chunks_exact(4).map(|c| [c[0], c[1], c[2], c[3]]).collect::<Vec<_>>();
            let vert_properties: Vec<f32> = words(take(f.verts)?).into_iter().map(f32::from_le_bytes).collect();
            let tri_verts: Vec<u32> = words(take(f.tris)?).into_iter().map(u32::from_le_bytes).collect();
            let face_id: Vec<u32> = words(take(f.faces)?).into_iter().map(u32::from_le_bytes).collect();
            if !vert_properties.iter().all(|x| x.is_finite()) { return None; }
            let run_original_id = f.run_original_id.iter().map(|id| *fresh.entry(*id).or_insert_with(|| {
                let new = Manifold::reserve_ids(1);
                if let Some(&t) = saved.get(id) { ids.insert(new as i32, t); }
                new
            })).collect();
            let gl = MeshGL {
                num_prop: f.num_prop, vert_properties, tri_verts, face_id, merge_from_vert: f.merge_from, merge_to_vert: f.merge_to,
                run_index: f.run_index, run_original_id, run_transform: f.run_transform, tolerance: f.tolerance, ..Default::default()
            };
            read.push((f.cut, f.time, f.volume, Some(gl)));
        }
        if !tail.is_empty() || read.is_empty() { return None; }
        let solids: Vec<Option<Arc<Manifold>>> = read.par_iter().map(|r| r.3.as_ref().map(|gl| Arc::new(Manifold::from_mesh_gl(gl)))).collect();
        let mut frames: Vec<Frame> = vec![];
        for ((cut, time, volume, _), solid) in read.into_iter().zip(solids) {
            let solid = match solid { Some(s) => s, None => frames.last()?.solid.clone() };
            if !matches!(solid.status(), manifold_rust::types::Error::NoError) { return None; }
            frames.push(Frame { cut, time, tris: solid.num_tri(), solid, volume });
        }
        let collisions = meta.collisions.into_iter().map(|(k, move_index, end_move, line, end_line, time, tool, fixture, contacts)| {
            Some(Collision { kind: *KINDS.get(usize::from(k))?, move_index, end_move, line, end_line, time, tool, fixture, contacts })
        }).collect::<Option<Vec<_>>>()?;
        Some((frames, collisions, meta.skipped, ids))
    }

    /// Oltre `RUN_CACHE_CAP` si eliminano le voci usate meno di recente.
    fn evict(&self) {
        let Ok(list) = std::fs::read_dir(&self.dir) else { return };
        let mut files: Vec<(std::time::SystemTime, u64, PathBuf)> = list.flatten()
            .filter(|e| e.path().extension().is_some_and(|x| x == "bin"))
            .filter_map(|e| { let m = e.metadata().ok()?; Some((m.modified().ok()?, m.len(), e.path())) }).collect();
        let mut total: u64 = files.iter().map(|f| f.1).sum();
        files.sort();
        for (_, len, path) in files {
            if total <= RUN_CACHE_CAP { break; }
            if std::fs::remove_file(&path).is_ok() { total -= len; }
        }
    }
}

/// Oltre il budget di memoria si tengono il primo, l'ultimo e un checkpoint su due.
fn thin(frames: &mut Vec<Frame>) {
    let bytes = |f: &[Frame]| f.iter().map(|x| x.tris * BYTES_PER_TRI).sum::<usize>();
    while bytes(frames) > frame_budget() && frames.len() > 3 {
        let n = frames.len();
        let mut i = 0;
        frames.retain(|_| { let keep = i == 0 || i == n - 1 || i % 2 == 0; i += 1; keep });
    }
}

/// Aggiunge un contatto della passata `k`, o allunga l'urto dello stesso tipo, utensile e staffaggio che arriva fin lì.
fn add_collision(list: &mut Vec<Collision>, program: &Program, plan: &CutPlan, k: usize, (kind, fixture, at): Hit) {
    let (m, end) = (plan.moves[k] as usize, plan.last_move[k] as usize);
    let mv = &program.moves[m];
    let start = cut_start(plan, program, k);
    let [from, to] = at.map(|s| start * (1.0 - s) + plan.end[k] * s);
    if let Some(c) = list.iter_mut().filter(|c| c.kind == kind && c.fixture == fixture).max_by_key(|c| c.end_move) && m.saturating_sub(c.end_move) <= 1 && c.tool == mv.tool {
        c.end_move = end;
        c.end_line = program.moves[end].line;
        match c.contacts.last_mut().filter(|c| from <= c.1 + 1e-6) { Some(c) => c.1 = c.1.max(to), None => c.contacts.push((from, to)) }
        return;
    }
    list.push(Collision { kind, move_index: m, end_move: end, line: mv.line, end_line: program.moves[end].line, time: from, tool: mv.tool, fixture, contacts: vec![(from, to)] });
    list.sort_by(|a, b| a.time.total_cmp(&b.time));
}

/// Il grezzo al tempo richiesto: dal checkpoint più vicino (o dallo stato attuale, se si va avanti) più le passate che
/// mancano, l'ultima fino alla posizione dell'utensile.
fn view(shared: &Shared, program: &Program, plan: &CutPlan, mut stock: Stock) {
    // Passate già sottratte dallo stato attuale: (complete, frazione della successiva).
    let mut at: Option<(usize, f64)> = None;
    let mut done_for: Option<(f64, bool, bool)> = None;
    // Passata in corso all'istante dell'ultima superficie, e quando è uscita.
    let (mut shown, mut since) = (0, Instant::now());
    let turned = plan.cuts.iter().any(|c| !c.silhouette.is_empty());
    loop {
        let (t, exact, base) = {
            let mut s = shared.state.lock().unwrap();
            loop {
                if shared.cancel.load(Ordering::Relaxed) { return; }
                if s.want.is_none() || s.want.map(|w| (w, s.exact, s.lines)) == done_for { s = shared.wake.wait(s).unwrap(); continue; }
                // La GPU sottrae da sola le passate dopo la superficie: la si rifà quando sono tante o dopo mezzo secondo.
                let left = HOLD.saturating_sub(since.elapsed());
                let can = |t: f64, to: f64| {
                    let (a, b) = (locate(plan, program, t).0, locate(plan, program, to).0);
                    b - a <= AHEAD_CUTS && plan.cuts[a..b].iter().filter(|c| stock.removes(c)).count() < RENDER_CUTS
                };
                if !s.hold || s.exact || turned || left.is_zero() || !done_for.zip(s.want).is_some_and(|(d, w)| (d.1, d.2) == (false, s.lines) && w >= d.0 && can(d.0, w)) { break; }
                s = shared.wake.wait_timeout(s, left).unwrap().0;
            }
            let t = s.want.unwrap_or(0.0);
            let (k, f) = locate(plan, program, t);
            // Checkpoint più avanzato non oltre il bersaglio: si parte da lì se lo stato attuale è oltre o più indietro.
            let frame = s.frames.iter().rev().find(|fr| fr.cut <= k).map(|fr| (fr.cut, fr.time, fr.solid.clone()));
            let base = match (at, frame) {
                (Some(cur), Some((fc, ..))) if cur <= (k, f) && cur.0 >= fc => None,
                (_, frame) => frame,
            };
            (t, (s.exact, s.lines), base)
        };
        let (exact, lines) = exact;
        let (k, f) = locate(plan, program, t);
        // Una superficie pronta: vale per il tempo `t`, con la passata `k` in corso. Per la GPU `k` resta nella finestra: la
        // sottrae di nuovo dall'inizio. Le linee anche in riproduzione: ~0,3 µs a triangolo, poco accanto alla superficie.
        let publish = |stock: &Stock, k: usize, t: f64| {
            let mut mesh = if exact { mesh_of_inner(&stock.solid, &stock.origins) } else { checkpoint_mesh(k, t, &stock.solid, &stock.origins) };
            if lines { mesh.edges = edges_of(&mesh, turned); }
            let mut s = shared.state.lock().unwrap();
            s.shown = Some((t, Arc::new(mesh)));
            s.version += 1;
            s.shown_lines = lines;
        };
        if let Some((fc, time, solid)) = base {
            stock.set((*solid).clone());
            at = Some((fc, 0.0));
            // Superficie mostrata troppo indietro, a computer carico o dopo un salto: intanto il checkpoint com'è, che le passate
            // dopo di lui le toglie la GPU.
            if !exact && k.abs_diff(shown) > AHEAD_CUTS / 2 && k - fc <= AHEAD_CUTS {
                publish(&stock, fc, time);
                (shown, done_for) = (fc, Some((time, exact, lines)));
            }
        }
        let Some((mut cur, _)) = at else { done_for = Some((t, exact, lines)); continue };
        // Ogni 64 passate si guarda se conviene cambiare strada: un checkpoint più avanti (il tempo intanto corre), il tempo
        // richiesto ora prima di qui o, per il disegno della CPU, un altro. Con poche passate davanti si finisce comunque:
        // trascinando la barra arriva sempre qualche superficie.
        let worth = |cur: usize| {
            if k - cur < RENDER_CUTS { return true; }
            let s = shared.state.lock().unwrap();
            let now = s.want.map_or(k, |w| locate(plan, program, w).0);
            let back = s.want != Some(t) && (exact || now < cur);
            !back && !s.frames.iter().any(|fr| fr.cut <= now && fr.cut >= cur + 64)
        };
        let run = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            #[cfg(test)]
            assert!(shared.state.lock().unwrap().breaks != Some(t), "rottura voluta");
            // La passata in corso si riprende intera: un tratto più lungo contiene quello già sottratto.
            while cur < k {
                if shared.cancel.load(Ordering::Relaxed) || !worth(cur) { return false; }
                let end = k.min(cur + 64);
                for c in &plan.cuts[cur..end] { if stock.removes(c) { stock.queue(c, 1.0); } }
                stock.flush();
                cur = end;
            }
            if k < plan.cuts.len() && f > 0.0 && stock.removes(&plan.cuts[k]) {
                stock.queue(&plan.cuts[k], f);
                stock.flush();
            }
            true
        }));
        match run {
            // Si riparte dallo stato raggiunto, o dal checkpoint più avanti.
            Ok(false) => { at = Some((cur, 0.0)); continue; }
            Err(_) => { at = None; done_for = Some((t, exact, lines)); shared.state.lock().unwrap().failed = done_for; continue; }
            Ok(true) => {}
        }
        at = Some((k, f));
        publish(&stock, k, t);
        shown = k;
        done_for = Some((t, exact, lines));
        since = Instant::now();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tm_nc::engine_cuts::{CutPlanOptions, build_cut_plan};

    #[test]
    fn ram_is_read() {
        assert_eq!(mem_total("MemTotal:       16318412 kB\nMemFree:  10 kB\n"), 16_318_412 * 1024);
        assert_eq!(mem_total("MemFree:  10 kB\n"), 0);
        assert!(installed_ram() >= 1 << 30);
    }

    fn block(min: Vec3, max: Vec3) -> Manifold {
        Manifold::cube(V::new(max[0] - min[0], max[1] - min[1], max[2] - min[2]), false).translate(V::new(min[0], min[1], min[2]))
    }

    /// `text` sul blocco 80×80×10 come nell'app: piano dei tagli a metà tolleranza (archi come corde), utensile
    /// tassellato alla tolleranza. La superficie finale con l'utensile di ogni triangolo.
    fn carve(text: &str, precision: f64) -> StockMesh {
        let program = tm_nc::gcode::parse_program(text, "prova.nc", Default::default());
        let plan = chord_arcs(build_cut_plan(&program, &[], &CutPlanOptions { tolerance: precision * 0.5, arcs: true, ..Default::default() }), &program, precision);
        let origins = Arc::new(Mutex::new(HashMap::new()));
        let mut stock = Stock::new(block([0.0; 3], [80.0, 80.0, 10.0]).as_original(), precision, origins.clone());
        for c in &plan.cuts { if stock.removes(c) { stock.queue(c, 1.0); } }
        stock.flush();
        mesh_of(&stock.solid, &origins)
    }

    fn face_normal(t: &[[f32; 3]]) -> [f64; 3] {
        let v = |k: usize| t[k].map(f64::from);
        let (a, b, c) = (v(0), v(1), v(2));
        let (e1, e2) = ([0, 1, 2].map(|i| b[i] - a[i]), [0, 1, 2].map(|i| c[i] - a[i]));
        let n = [e1[1] * e2[2] - e1[2] * e2[1], e1[2] * e2[0] - e1[0] * e2[2], e1[0] * e2[1] - e1[1] * e2[0]];
        let l = dot(n, n).sqrt().max(1e-30);
        n.map(|x| x / l)
    }

    /// Pareti di una fresa piana r2 su retta e arco tangente R10 (`deviation.test.ts`): sovrataglio e sottotaglio
    /// rispetto al percorso vero, sotto i limiti del motore C++.
    #[test]
    fn wall_deviation() {
        let text = "(T1 D=4 CR=0 - FRESA PIANA)\nT1 M6\nG0 X20 Y50 Z12\nG1 Z8 F100\nG1 X40\nG2 X50 Y40 I0 J-10\nG0 Z12\n";
        let mut path = vec![[20.0, 50.0], [40.0, 50.0]];
        for k in 1..=4000 { let th = std::f64::consts::FRAC_PI_2 * (1.0 - f64::from(k) / 4000.0); path.push([40.0 + 10.0 * th.cos(), 40.0 + 10.0 * th.sin()]); }
        let distance = |x: f64, y: f64| path.windows(2).map(|w| {
            let ([ax, ay], [bx, by]) = (w[0], w[1]);
            let (dx, dy) = (bx - ax, by - ay);
            let l2 = dx * dx + dy * dy;
            let u = if l2 > 0.0 { (((x - ax) * dx + (y - ay) * dy) / l2).clamp(0.0, 1.0) } else { 0.0 };
            (x - ax - u * dx).hypot(y - ay - u * dy)
        }).fold(f64::INFINITY, f64::min);
        for (precision, over, under) in [(0.05, 0.03, 0.04), (0.02, 0.012, 0.018), (0.005, 0.004, 0.005)] {
            let m = carve(text, precision);
            let (mut worst_over, mut worst_under, mut samples) = (0f64, 0f64, 0);
            for (t, tool) in m.positions.chunks_exact(3).zip(&m.tool) {
                if *tool == 0 || face_normal(t)[2].abs() > 1e-3 { continue; }
                let v = |k: usize| [f64::from(t[k][0]), f64::from(t[k][1])];
                let mid = |a: [f64; 2], b: [f64; 2]| [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
                let centre = [(v(0)[0] + v(1)[0] + v(2)[0]) / 3.0, (v(0)[1] + v(1)[1] + v(2)[1]) / 3.0];
                for [x, y] in [centre, mid(v(0), v(1)), mid(v(1), v(2))] {
                    let d = distance(x, y) - 2.0;
                    if d.abs() > 0.5 { continue; }
                    worst_over = worst_over.max(d);
                    worst_under = worst_under.max(-d);
                    samples += 1;
                }
            }
            eprintln!("PARETI tol={precision} campioni={samples} sopra={worst_over:.5} sotto={worst_under:.5}");
            assert!(samples > 100 && worst_over < over && worst_under < under, "tolleranza {precision}: {samples} campioni, sovrataglio {worst_over}, sottotaglio {worst_under}");
        }
    }

    /// Fondo di frese sferica, torica e a punta su rampa ed elica (`deviation.test.ts`, «fondo 3D»): lo scostamento in
    /// direzione normale dal fondo vero del volume spazzato resta entro metà tolleranza.
    #[test]
    fn bottom_deviation() {
        let tools = [("sferica", "D=6 CR=3 - FRESA SFERICA", 3.0, 3.0, 0.0), ("torica", "D=8 CR=1 - FRESA TORICA", 4.0, 1.0, 0.0), ("a punta", "D=8 - SMUSSATORE 90DEG", 4.0, 0.0, 90.0)];
        for precision in [0.05, 0.02, 0.005] {
            for (name, comment, radius, corner, tip) in tools {
                let text = format!("(T1 {comment})\nT1 M6\nG0 X10 Y20 Z12\nG1 Z7 F100\nG1 X60 Y25 Z4\nG0 Z12\nG0 X55 Y55\nG1 Z6\nG3 X35 Y55 Z5 I-10 J0\nG0 Z12\n");
                let m = carve(&text, precision);
                let bottom = |rho: f64| -> f64 {
                    if rho > radius { return f64::INFINITY; }
                    if tip > 0.0 { return rho / (tip * PI / 360.0).tan(); }
                    let inner = radius - corner;
                    if rho <= inner { 0.0 } else { corner - (corner * corner - (rho - inner).powi(2)).max(0.0).sqrt() }
                };
                let along = |path: usize, u: f64| -> [f64; 3] {
                    if path == 0 { [10.0 + 50.0 * u, 20.0 + 5.0 * u, 7.0 - 3.0 * u] } else { [45.0 + 10.0 * (PI * u).cos(), 55.0 + 10.0 * (PI * u).sin(), 6.0 - u] }
                };
                let steps = [2500usize, 1600];
                let cell = radius;
                let mut buckets: HashMap<(i64, i64), Vec<(usize, usize)>> = HashMap::new();
                for (path, &n) in steps.iter().enumerate() {
                    for k in 0..=n {
                        let [x, y, _] = along(path, k as f64 / n as f64);
                        buckets.entry(((x / cell).floor() as i64, (y / cell).floor() as i64)).or_default().push((path, k));
                    }
                }
                let at = |x: f64, y: f64, path: usize, u: f64| { let [tx, ty, tz] = along(path, u); tz + bottom((x - tx).hypot(y - ty)) };
                let floor = |x: f64, y: f64| -> f64 {
                    let (mut best, mut best_path, mut best_k) = (f64::INFINITY, usize::MAX, 0);
                    let (i, j) = ((x / cell).floor() as i64, (y / cell).floor() as i64);
                    for di in -1..=1 { for dj in -1..=1 {
                        for &(path, k) in buckets.get(&(i + di, j + dj)).map_or(&[][..], Vec::as_slice) {
                            let f = at(x, y, path, k as f64 / steps[path] as f64);
                            if f < best { best = f; best_path = path; best_k = k; }
                        }
                    } }
                    if best_path == usize::MAX { return best; }
                    let n = steps[best_path] as f64;
                    let (mut lo, mut hi) = (best_k.saturating_sub(1) as f64 / n, (best_k + 1).min(steps[best_path]) as f64 / n);
                    for _ in 0..40 {
                        let (m1, m2) = (lo + (hi - lo) / 3.0, hi - (hi - lo) / 3.0);
                        if at(x, y, best_path, m1) < at(x, y, best_path, m2) { hi = m2; } else { lo = m1; }
                    }
                    best.min(at(x, y, best_path, (lo + hi) / 2.0))
                };
                let tris: Vec<&[[f32; 3]]> = m.positions.chunks_exact(3).zip(&m.tool).filter(|(_, t)| **t != 0).map(|(t, _)| t).collect();
                let stride = (tris.len() / 20000).max(1);
                let (mut above, mut below, mut samples) = (0f64, 0f64, 0);
                for t in tris.iter().step_by(stride) {
                    if !(face_normal(t)[2].abs() > 0.5) { continue; }
                    let v = |k: usize| t[k].map(f64::from);
                    let avg = |ids: &[usize]| { let mut p = [0.0; 3]; for &k in ids { for c in 0..3 { p[c] += v(k)[c] / ids.len() as f64; } } p };
                    for [x, y, z] in [avg(&[0, 1, 2]), avg(&[0, 1]), avg(&[1, 2]), avg(&[2, 0])] {
                        let f = floor(x, y);
                        if !f.is_finite() || z > 9.99 { continue; }
                        let h = 0.01;
                        let (gx, gy) = ((floor(x + h, y) - floor(x - h, y)) / (2.0 * h), (floor(x, y + h) - floor(x, y - h)) / (2.0 * h));
                        if !(gx.hypot(gy) < 1.0) { continue; }
                        let d = (z - f) / (1.0 + gx * gx + gy * gy).sqrt();
                        above = above.max(d);
                        below = below.max(-d);
                        samples += 1;
                    }
                }
                eprintln!("FONDO {name} tol={precision} campioni={samples} sopra={above:.5} sotto={below:.5}");
                assert!(samples > 100 && above < precision / 2.0 && below < precision / 2.0, "{name} a {precision}: {samples} campioni, sopra {above}, sotto {below}");
            }
        }
    }

    /// Cache su disco: la seconda simulazione con la stessa chiave rilegge checkpoint, collisioni e utensili delle facce
    /// senza calcolare; una chiave diversa non trova nulla.
    #[test]
    fn run_cache_round_trip() {
        let dir = std::env::temp_dir().join(format!("tm-runs-{}", std::process::id()));
        let text = "(T1 D=10 CR=0 - FRESA PIANA)\nT1 M6\nG0 X0 Y0 Z5\nG1 Z-3 F100\nG1 X40\nG0 Z5\nG0 X60 Y0\nG0 Z-2\nG0 X80\nG0 Z5\n";
        let program = Arc::new(tm_nc::gcode::parse_program(text, "cava.nc", Default::default()));
        let plan = Arc::new(build_cut_plan(&program, &[], &CutPlanOptions { tolerance: 0.01, ..Default::default() }));
        let cache = |seed: u8| { let mut k = KeyHasher::new(); std::io::Write::write_all(&mut k, &[seed]).ok(); Some(RunCache::new(dir.clone(), k)) };
        let run = |seed: u8| {
            let cache = cache(seed);
            let sim = StockSim::start(program.clone(), plan.clone(), block([-20.0, -20.0, -10.0], [100.0, 20.0, 0.0]), 0.05, || SimOptions { holder: true, fixtures: None, cache });
            let t = Instant::now();
            while !sim.status().done { assert!(t.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(5)); }
            sim.request(program.stats.total_time, true, false);
            while sim.shown().1.is_none() { assert!(t.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(5)); }
            let (m, st) = (sim.shown().1.unwrap(), sim.status());
            let s = sim.shared.state.lock().unwrap();
            let cut = m.tool.iter().filter(|&&t| t == 1).count();
            (s.frames.len(), s.collisions.iter().map(|c| (c.kind, c.line)).collect::<Vec<_>>(), m.volume, cut, st.build_ms)
        };
        let first = run(1);
        assert!(first.3 > 0 && !first.1.is_empty(), "facce della fresa e rapido nel materiale: {first:?}");
        let again = run(1);
        assert_eq!((again.0, &again.1, again.3), (first.0, &first.1, first.3));
        // MeshGL è in f32: il volume riletto cambia di 1e-10 in proporzione.
        assert!((again.2 - first.2).abs() < first.2 * 1e-8 && again.4 == 0.0, "riletta senza calcolo: {again:?} {first:?}");
        assert!(run(2).4 > 0.0, "un'altra chiave ricalcola");
        std::fs::remove_dir_all(&dir).ok();
    }

    /// Finché si preparano le opzioni il calcolo non risulta finito né avanti; se la preparazione si rompe lo si dice.
    #[test]
    fn preparing_is_not_done() {
        let program = Arc::new(tm_nc::gcode::parse_program("T1 M6\nG0 X0 Y0 Z5\nG1 Z-3 F100\nG1 X40\n", "t.nc", Default::default()));
        let plan = Arc::new(build_cut_plan(&program, &[], &CutPlanOptions::default()));
        let total = program.stats.total_time;
        for breaks in [false, true] {
            let (go, wait) = std::sync::mpsc::channel::<()>();
            let sim = StockSim::start(program.clone(), plan.clone(), block([-20.0, -20.0, -10.0], [60.0, 20.0, 0.0]), 0.05, move || {
                wait.recv().unwrap();
                assert!(!breaks, "rottura voluta");
                SimOptions { holder: true, fixtures: None, cache: None }
            });
            sim.request(0.0, true, false);
            std::thread::sleep(std::time::Duration::from_millis(50));
            assert!(!sim.status().done && sim.status().progress == 0.0 && sim.built_time(total) == 0.0 && !sim.settled());
            go.send(()).unwrap();
            let t = Instant::now();
            while !sim.status().done { assert!(t.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(5)); }
            assert_eq!((sim.status().error.is_some(), sim.built_time(total)), (breaks, total));
        }
    }

    /// Un errore interno mentre si prepara la superficie: la vista lo dice invece di farla aspettare, e riprova dopo.
    #[test]
    fn failed_surface_is_told() {
        let program = Arc::new(tm_nc::gcode::parse_program("T1 M6\nG0 X0 Y0 Z5\nG1 Z-3 F100\nG1 X40\n", "t.nc", Default::default()));
        let plan = Arc::new(build_cut_plan(&program, &[], &CutPlanOptions::default()));
        let sim = StockSim::start(program.clone(), plan, block([-20.0, -20.0, -10.0], [60.0, 20.0, 0.0]), 0.05, || SimOptions { holder: true, fixtures: None, cache: None });
        let wait = |ok: &dyn Fn() -> bool| { let t = Instant::now(); while !ok() { assert!(t.elapsed().as_secs() < 600); std::thread::sleep(std::time::Duration::from_millis(5)); } };
        let total = program.stats.total_time;
        sim.shared.state.lock().unwrap().breaks = Some(total);
        sim.request(total, true, false);
        wait(&|| sim.failed());
        wait(&|| sim.settled());
        // Un altro istante: la superficie arriva.
        sim.request(total * 0.9, true, false);
        assert!(!sim.failed());
        wait(&|| sim.settled());
        assert!(!sim.failed() && sim.shown_time() == total * 0.9);
        // Lo stesso, se intanto l'errore non c'è più.
        sim.shared.state.lock().unwrap().breaks = None;
        sim.request(total, true, false);
        wait(&|| sim.settled());
        assert!(!sim.failed() && sim.shown_time() == total);
    }

    /// Tempi e volumi del motore sugli esempi (`cargo test --release -- --ignored engine_times --nocapture`), da
    /// confrontare con `tests/bench.test.ts` del motore C++ (TM_BENCH=1): a dicembre 2026 su un M5, a 0,02, piastra 2,1 s
    /// contro 3,5 s, archi 0,36 contro 0,40, due pezzi 1,1 contro 0,9, foratura 1,1 contro 0,9; volumi entro 0,6 mm³
    /// (1,5 a 0,05).
    #[test]
    #[ignore]
    fn engine_times() {
        for precision in [0.05, 0.02] {
            for s in tm_nc::samples::SAMPLES.iter().filter(|s| s.rotary.is_none()) {
                let program = Arc::new(tm_nc::gcode::parse_program(&s.text, s.file, Default::default()));
                let b = tm_nc::setup::auto_stock(&program);
                let plan = build_cut_plan(&program, &[], &CutPlanOptions { tolerance: precision * 0.5, arcs: true, ..Default::default() });
                let plan = Arc::new(chord_arcs(plan, &program, precision));
                let t = Instant::now();
                let sim = StockSim::start(program.clone(), plan.clone(), block(b.min, b.max), precision, || SimOptions { holder: true, fixtures: None, cache: None });
                while !sim.status().done { std::thread::sleep(std::time::Duration::from_millis(5)); }
                let vol = sim.shared.state.lock().unwrap().frames.last().map_or(0.0, |f| f.volume);
                eprintln!("TEMPO {} tol={precision} passate={} {:.2}s volume={vol:.4}", s.id, plan.cuts.len(), t.elapsed().as_secs_f64());
            }
        }
    }

    /// Arco e mezza elica come solido di rivoluzione più gli utensili agli estremi (`run_solids`): lo stesso volume
    /// dell'unione degli scafi di corde fitte, con fresa piana, sferica e torica.
    #[test]
    fn arc_sweep_matches_fine_chords() {
        let stock = Stock::new(block([-50.0; 3], [50.0, 50.0, 0.0]), 0.01, Default::default());
        for (corner, dz) in [(0.0, 0.0), (3.0, 0.0), (1.0, -2.0)] {
            let c0 = EngineCut {
                radius: 3.0, tip_angle: 0.0, corner_radius: corner, cutting_length: 20.0, shoulder_length: 30.0, shank_radius: 3.0, parts: vec![],
                from: [20.0, 0.0, -5.0], to: [0.0; 3], cutting: true, operation_index: 1, tool_index: 1, arc: None, axis: None, undercut: false, silhouette: vec![], thread: None,
            };
            let chords = |n: usize| -> Vec<(EngineCut, f64)> {
                let at = |k: usize| { let a = PI * k as f64 / n as f64; [20.0 * a.cos(), 20.0 * a.sin(), -5.0 + dz * k as f64 / n as f64] };
                (1..=n).map(|k| (EngineCut { from: at(k - 1), to: at(k), arc: Some(CutArc { cx: 0.0, cy: 0.0, sweep: PI / n as f64 }), ..c0.clone() }, 1.0)).collect()
            };
            let run = chords(18);
            let removed = |m: Manifold| stock.solid.boolean(&m, OpType::Intersect).volume();
            let arc = removed(unite(stock.run_solids(&run, None)).unwrap());
            let fine = removed(unite(chords(720).iter().map(|(c, _)| stock.cut_solid(c, 1.0, None).unwrap()).collect()).unwrap());
            assert!((arc - fine).abs() < 2e-3 * fine, "raccordo {corner} salita {dz}: rivoluzione {arc}, corde {fine}");
            // Rivoluzione e due utensili; l'elica aggiunge le corde della fetta vicino alla punta.
            assert!(dz != 0.0 || stock.run_solids(&run, None).len() == 3, "non è una rivoluzione");
        }
    }

    /// Elica di entrata (passo 1 mm a giro) e poi un quarto di giro piano sul fondo, stesso centro: non diventano una sola
    /// rivoluzione con la quota interpolata male al raccordo.
    #[test]
    fn helix_then_flat_arc() {
        let stock = Stock::new(block([-50.0; 3], [50.0, 50.0, 0.0]), 0.01, Default::default());
        let c0 = EngineCut {
            radius: 3.0, tip_angle: 0.0, corner_radius: 0.0, cutting_length: 20.0, shoulder_length: 30.0, shank_radius: 3.0, parts: vec![],
            from: [10.0, 0.0, -5.0], to: [0.0; 3], cutting: true, operation_index: 1, tool_index: 1, arc: None, axis: None, undercut: false, silhouette: vec![], thread: None,
        };
        let path = |n: usize| -> Vec<(EngineCut, f64)> {
            // Quota lungo il percorso: scende di 0,25 nel primo quarto di giro, poi resta.
            let at = |k: usize| { let a = PI * k as f64 / n as f64; [10.0 * a.cos(), 10.0 * a.sin(), -5.0 - 0.25 * (2.0 * k as f64 / n as f64).min(1.0)] };
            (1..=n).map(|k| (EngineCut { from: at(k - 1), to: at(k), arc: Some(CutArc { cx: 0.0, cy: 0.0, sweep: PI / n as f64 }), ..c0.clone() }, 1.0)).collect()
        };
        // Attraverso il flush, che raggruppa le corde in archi (`same_arc`).
        let mut carved = Stock::new(stock.solid.clone(), 0.01, Default::default());
        for (c, f) in path(18) { carved.queue(&c, f); }
        carved.flush();
        let arc = stock.solid.volume() - carved.solid.volume();
        let fine = stock.solid.boolean(&unite(path(720).iter().map(|(c, _)| stock.cut_solid(c, 1.0, None).unwrap()).collect()).unwrap(), OpType::Intersect).volume();
        assert!((arc - fine).abs() < 2e-3 * fine, "rivoluzione {arc}, corde {fine}");
    }

    /// Fresa a T (testa Ø20 × 5, collo Ø8) e lollipop (sfera Ø10, collo Ø4) attraverso il blocco a 20 mm di profondità:
    /// la testa scava il sottosquadro, sopra resta solo il passaggio del collo (una fresa piana toglierebbe la colonna
    /// intera). Il collo nel materiale è un contatto; in una cava già aperta no.
    #[test]
    fn undercut_tools_leave_the_undercut() {
        let tool = |radius: f64, corner: f64, head: f64, neck: f64| EngineCut {
            radius, tip_angle: 0.0, corner_radius: corner, cutting_length: head, shoulder_length: 30.0, shank_radius: neck, parts: vec![],
            from: [-80.0, 0.0, -20.0], to: [80.0, 0.0, -20.0], cutting: true, operation_index: 1, tool_index: 1, arc: None, axis: None, undercut: true, silhouette: vec![], thread: None,
        };
        let removed = |cuts: &[EngineCut]| {
            let mut s = Stock::new(block([-50.0; 3], [50.0, 50.0, 0.0]), 0.01, Default::default());
            for c in cuts { s.queue(c, 1.0); }
            s.flush();
            1e6 / 2.0 - s.solid.volume()
        };
        let near = |got: f64, want: f64| assert!((got - want).abs() < 2e-3 * want, "{got} invece di {want}");
        let t = tool(10.0, 0.0, 5.0, 4.0);
        near(removed(std::slice::from_ref(&t)), 20.0 * 100.0 * 5.0 + 8.0 * 100.0 * 15.0);
        let (r, rn) = (5.0f64, 2.0f64);
        let overlap = rn * (r * r - rn * rn).sqrt() + r * r * (rn / r).asin();
        near(removed(&[tool(r, r, 2.0 * r, rn)]), 100.0 * (PI * r * r + 2.0 * rn * 15.0 - overlap));
        // Cava a T circolare (corde di 1° come da `chord_arcs`): due anelli, non un cilindro pieno.
        let n = 360;
        let at = |k: usize| { let a = 2.0 * PI * k as f64 / n as f64; [25.0 * a.cos(), 25.0 * a.sin(), -20.0] };
        let ring: Vec<EngineCut> = (1..=n).map(|k| EngineCut { from: at(k - 1), to: at(k), arc: Some(CutArc { cx: 0.0, cy: 0.0, sweep: 2.0 * PI / n as f64 }), ..t.clone() }).collect();
        near(removed(&ring), PI * (35.0 * 35.0 - 15.0 * 15.0) * 5.0 + PI * (29.0 * 29.0 - 21.0 * 21.0) * 15.0);
        // Contatti: il collo attraversa il pieno; dopo una cava larga 10 fino alla testa passa libero.
        let mut s = Stock::new(block([-50.0; 3], [50.0, 50.0, 0.0]), 0.01, Default::default());
        assert_eq!(s.contact(&t, true).map(|c| c.0), Some(ContactKind::Shank));
        s.queue(&EngineCut { radius: 5.0, cutting_length: 20.0, shank_radius: 5.0, undercut: false, from: [-80.0, 0.0, -15.0], to: [80.0, 0.0, -15.0], ..t.clone() }, 1.0);
        assert_eq!(s.contact(&t, true), None);
    }

    /// Il calcolo con le unioni preparate in anticipo dà gli stessi urti e, a ogni checkpoint, lo stesso volume di una passata
    /// alla volta. Dà gli urti.
    fn ahead_matches_one_by_one(cuts: Vec<EngineCut>, slack: f64) -> Vec<(usize, ContactKind)> {
        let text: String = (0..cuts.len()).map(|k| format!("G1 X{k} F100\n")).collect();
        let program = tm_nc::gcode::parse_program(&format!("(T1 D=8 CR=4 - FRESA SFERICA)\nT1 M6\nG0 X-1 Y0 Z5\n{text}"), "s.nc", Default::default());
        let n = program.moves.len() - cuts.len();
        let moves: Vec<_> = (0..cuts.len()).map(|k| (k + n) as u32).collect();
        let plan = CutPlan { end: moves.iter().map(|&m| program.moves[m as usize].t1).collect(), last_move: moves.clone(), moves, cuts };
        let start = block([-50.0, -30.0, -30.0], [50.0, 30.0, 0.0]).as_original();
        let shared = Shared { state: Mutex::new(State { frames: vec![Frame { cut: 0, time: 0.0, solid: Arc::new(start.clone()), volume: start.volume(), tris: start.num_tri() }], ..Default::default() }), wake: Condvar::new(), cancel: AtomicBool::new(false) };
        precompute(&shared, &program, &plan, Stock::new(start.clone(), 0.05, Default::default()), SimOptions { holder: true, fixtures: None, cache: None });
        let s = shared.state.lock().unwrap();
        assert!(s.done && s.error.is_none() && s.skipped == 0 && s.cursor == plan.cuts.len());
        let mut one = Stock::new(start, 0.05, Default::default());
        let (mut hits, mut frames) = (vec![], s.frames.iter().peekable());
        for (k, c) in plan.cuts.iter().enumerate() {
            if let Some((kind, _)) = one.contact(c, true) { hits.push((k, kind)); }
            if one.removes(c) { one.queue(c, 1.0); }
            if k % 8 == 7 { one.flush(); }
            while frames.next_if(|f| f.cut <= k).is_some() {}
            if let Some(f) = frames.peek().filter(|f| f.cut == k + 1) { one.flush(); assert!((f.volume - one.solid.volume()).abs() < slack, "passata {k}: {} e {}", f.volume, one.solid.volume()); }
        }
        // Gli urti in elenco uniscono le passate vicine.
        let listed: Vec<(usize, ContactKind)> = (0..plan.cuts.len()).filter_map(|k| s.collisions.iter().find(|c| (c.move_index - n..=c.end_move - n).contains(&k)).map(|c| (k, c.kind))).collect();
        assert_eq!(listed, hits);
        hits
    }

    /// Con l'asse che gira le unioni si preparano in anticipo e in parallelo: il grezzo di ogni checkpoint è quello di una
    /// passata alla volta, e il portautensile che scende dove le passate in attesa hanno già tolto non è un urto.
    #[test]
    fn tilted_cuts_ahead_match_one_by_one() {
        let turn = |k: usize| { let a = 0.35 * (k as f64 * 0.21).sin(); [a.sin(), 0.0, a.cos()] };
        let at = |k: usize| [-40.0 + 80.0 * k as f64 / 700.0, 18.0 * (k as f64 * 0.09).sin(), -9.0 - 6.0 * (k as f64 * 0.013).cos()];
        let cut = |k: usize, cutting| EngineCut {
            radius: 4.0, tip_angle: 0.0, corner_radius: 4.0, cutting_length: 16.0, shoulder_length: 18.0, shank_radius: 3.5, parts: vec![], from: at(k), to: at(k + 1), cutting,
            operation_index: 1, tool_index: 1, arc: None, axis: Some(tm_nc::engine_cuts::CutAxis { from: turn(k), to: turn(k + 1) }), undercut: false, silhouette: vec![], thread: None,
        };
        // Ogni tanto un rapido: sul percorso appena fatto è libero, più avanti è nel pieno.
        let cuts: Vec<EngineCut> = (0..700).map(|k| if k % 150 == 149 { EngineCut { from: at(k - 3), to: at(k - 2), ..cut(k, false) } } else if k == 400 { EngineCut { from: at(480), to: at(481), ..cut(k, false) } } else { cut(k, true) }).collect();
        let hits = ahead_matches_one_by_one(cuts, 0.5);
        assert!(hits.contains(&(400, ContactKind::Rapid)) && hits.len() > 20 && hits.len() < 400);
    }

    /// Un arco verticale a cavallo di due finestre allunga la prima: quelle inclinate che seguono restano allineate alle loro
    /// unioni, e le ultime passate non si perdono.
    #[test]
    fn arcs_keep_windows_aligned() {
        let on = |k: usize| { let a = (k as f64 * 7.0).to_radians(); [15.0 * a.cos(), 15.0 * a.sin(), -6.0] };
        let at = |k: usize| [-40.0 + 80.0 * k as f64 / 300.0, 18.0 * (k as f64 * 0.09).sin(), -12.0];
        let cut = |from, to| EngineCut {
            radius: 4.0, tip_angle: 0.0, corner_radius: 4.0, cutting_length: 16.0, shoulder_length: 18.0, shank_radius: 3.5, parts: vec![], from, to, cutting: true,
            operation_index: 1, tool_index: 1, arc: None, axis: None, undercut: false, silhouette: vec![], thread: None,
        };
        let axis = Some(tm_nc::engine_cuts::CutAxis { from: [0.2f64.sin(), 0.0, 0.2f64.cos()], to: [0.2f64.sin(), 0.0, 0.2f64.cos()] });
        let mut cuts: Vec<EngineCut> = (0..40).map(|k| EngineCut { axis, ..cut(at(k), at(k + 1)) }).collect();
        cuts.extend((0..50).map(|k| EngineCut { arc: Some(CutArc { cx: 0.0, cy: 0.0, sweep: 7f64.to_radians() }), ..cut(on(k), on(k + 1)) }));
        cuts.extend((40..210).map(|k| EngineCut { axis, ..cut(at(k), at(k + 1)) }));
        ahead_matches_one_by_one(cuts, 3.0);
    }

    /// Normali lisce dentro un cilindro, piatte fra facce che piegano di più: come nel modello di partenza.
    #[test]
    fn normals_are_smooth_on_curves_only() {
        let bar = mesh_of(&Manifold::cylinder(10.0, 5.0, 5.0, 48), &Default::default());
        for (p, n) in bar.positions.iter().zip(&bar.normals) {
            let radial = (p[0] * n[0] + p[1] * n[1]) / 5.0;
            assert!(n[2].abs() > 0.9999 || radial > 0.9999, "{p:?} {n:?}");
        }
        let cube = mesh_of(&block([0.0; 3], [10.0; 3]), &Default::default());
        assert!(cube.normals.iter().all(|n| n.iter().filter(|x| x.abs() > 0.9999).count() == 1));
    }

    /// Passate parallele di una sferica R4 a passo 3 mm: le creste (44°) non sono spigoli, il bordo della tasca sì.
    #[test]
    fn cusps_are_not_edges() {
        let mut text = String::from("(T1 D=8 CR=4 - FRESA SFERICA)\nT1 M6\nG0 X20 Y20 Z12\n");
        for k in 0..8 { let y = 20 + 3 * k; text += &format!("G0 X20 Y{y} Z12\nG1 Z6 F100\nG1 X60\nG0 Z12\n"); }
        let edges = carve(&text, 0.02).edges;
        // Dentro, lontano dai bordi: nessuna linea.
        assert_eq!(edges.iter().filter(|e| e.iter().all(|p| p[0] > 25.0 && p[0] < 55.0 && p[1] > 20.5 && p[1] < 40.5 && p[2] > 5.9 && p[2] < 9.9)).count(), 0);
        assert!(edges.iter().any(|e| e.iter().all(|p| p[2] > 9.99 && p[0] > 16.0 && p[0] < 64.0 && p[1] > 10.0 && p[1] < 50.0)));
    }

    /// Un piano grande accanto a una rampa di 10° resta piatto, e lo spigolo a 45° fra due pareti di una sferica resta.
    #[test]
    fn wide_faces_stay_flat() {
        let wedge = Manifold::hull(&[[0.0, 0.0, 0.0], [60.0, 0.0, 0.0], [0.0, 40.0, 0.0], [60.0, 40.0, 0.0], [0.0, 0.0, 10.0], [30.0, 0.0, 10.0], [0.0, 40.0, 10.0], [30.0, 40.0, 10.0], [60.0, 0.0, 4.71], [60.0, 40.0, 4.71]].map(|p| V::new(p[0], p[1], p[2])));
        let m = mesh_of(&wedge, &Default::default());
        for (t, n) in m.positions.chunks_exact(3).zip(m.normals.chunks_exact(3)) {
            let f = face_normal(t);
            assert!(n.iter().all(|n| (0..3).map(|k| f64::from(n[k]) * f[k]).sum::<f64>() > 0.99999), "{t:?} {n:?}");
        }
        let tris: Vec<[[f32; 3]; 3]> = m.positions.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect();
        let cut = Manifold::hull(&[[0.0, 0.0], [20.0, 0.0], [34.0, 14.0], [0.0, 14.0]].iter().flat_map(|p| [0.0, 8.0].map(|z| V::new(p[0], p[1], z))).collect::<Vec<_>>());
        let cut: Vec<[[f32; 3]; 3]> = mesh_of(&cut, &Default::default()).positions.chunks_exact(3).map(|t| [t[0], t[1], t[2]]).collect();
        assert_eq!(feature_edges(cut, false, |_| (1, true)).len(), 12);
        assert_eq!(feature_edges(tris, false, |_| (0, false)).len(), 15);
    }

    /// Tornitura in attesa e poi un utensile motorizzato nell'anello già tolto, dal lato opposto alla punta: non è un urto.
    #[test]
    fn waiting_turning_clears_the_whole_ring() {
        let mut s = Stock::new(lathe_bar(50.0, -60.0, 0.0, 0.05), 0.05, Default::default());
        let mill = EngineCut {
            radius: 4.0, tip_angle: 0.0, corner_radius: 0.0, cutting_length: 6.0, shoulder_length: 6.0, shank_radius: 4.0, parts: vec![], from: [-60.0, 0.0, -15.0], to: [-42.0, 0.0, -15.0], cutting: false,
            operation_index: 1, tool_index: 2, arc: None, axis: Some(tm_nc::engine_cuts::CutAxis { from: [-1.0, 0.0, 0.0], to: [-1.0, 0.0, 0.0] }), undercut: false, silhouette: vec![], thread: None,
        };
        assert_eq!(s.contact(&mill, false).map(|c| c.0), Some(ContactKind::Rapid));
        s.queue(&EngineCut { radius: 1.0, from: [40.0, 0.0, 2.0], to: [40.0, 0.0, -30.0], cutting: true, tool_index: 1, axis: None, silhouette: vec![[0.0, 0.0], [12.0, 0.0], [12.0, 4.0], [0.0, 4.0]], ..mill.clone() }, 1.0);
        assert_eq!(s.contact(&mill, false).map(|c| c.0), None);
    }

    /// Il filtro dei contatti non scarta mai un corpo che il controllo esatto trova nel grezzo: rapidi inclinati quasi lungo
    /// l'asse, con i fianchi dell'inviluppo sottilissimi, che sfiorano uno spigolo.
    #[test]
    fn quick_check_never_drops_a_contact() {
        let mut seed = 11u64;
        let mut random = |lo: f64, hi: f64| { seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); lo + (hi - lo) * ((seed >> 33) as f64 / (1u64 << 31) as f64) };
        let mm = |x: f64| (x * 1000.0).round() / 1000.0;
        let (mut hit, mut clear) = (0, 0);
        for _ in 0..150 {
            let (a, c) = (random(0.1, 1.2), random(0.0, 6.0));
            let axis = [a.sin() * c.cos(), a.sin() * c.sin(), a.cos()];
            let at = [random(150.0, 400.0), random(150.0, 400.0), random(150.0, 400.0)].map(mm);
            let to = [0, 1, 2].map(|i| mm(at[i] + axis[i] * 50.0));
            // Un blocco con lo spigolo a pochi decimi dal fianco del cilindro.
            let side = axes_of(axis).1;
            let edge = [0, 1, 2].map(|i| at[i] + axis[i] * 30.0 + side[i] * (25.0 + random(-0.6, 0.4)));
            let (lo, hi) = ([0, 1, 2].map(|i| if side[i] >= 0.0 { edge[i] } else { edge[i] - 20.0 }), [0, 1, 2].map(|i| if side[i] >= 0.0 { edge[i] + 20.0 } else { edge[i] }));
            let solid = block(lo, hi);
            let (p, q) = (Pose { p: at, axis }, Pose { p: to, axis });
            let real = solid.boolean(&part(25.0, p, q, 0.0, 10.0, 0.05), OpType::Intersect).volume() > 1e-6;
            let maybe = Bvh::new(triangles(&solid)).may_meet_convex(&triangles(&part(25.0 / (PI / 16.0).cos(), p, q, 0.0, 10.0, f64::INFINITY)));
            assert!(maybe || !real, "{at:?} {axis:?}");
            hit += usize::from(real);
            clear += usize::from(!maybe);
        }
        assert!(hit > 30 && clear > 5, "{hit} {clear}");
    }

    /// Smusso a 45° attorno a un arco: le linee ai due bordi restano.
    #[test]
    fn chamfer_keeps_its_edges() {
        let text = "(T1 D=8 CR=0 - FRESA PIANA)\nT1 M6\nG0 X26 Y40 Z12\nG1 Z4 F100\nG2 I14 J0\nG0 Z12\n(T2 D=10 - SMUSSATORE 90DEG)\nT2 M6\nG0 X28 Y40 Z12\nG1 Z7 F100\nG2 I12 J0\nG0 Z12\n";
        let m = carve(text, 0.02);
        let ring = |r: f64, z: f64| m.edges.iter().filter(|e| e.iter().all(|p| (f64::from(p[2]) - z).abs() < 0.02 && ((f64::from(p[0]) - 40.0).hypot(f64::from(p[1]) - 40.0) - r).abs() < 0.03)).count();
        // L'isola ha raggio 10. La punta del cono gira a raggio 12, Z7: toglie da raggio 9 in cima a Z9 sulla parete.
        assert!(m.tool.contains(&2) && ring(9.0, 10.0) > 30 && ring(10.0, 9.0) > 30, "{} {}", ring(9.0, 10.0), ring(10.0, 9.0));
    }

    /// Un blocco ha i suoi 12 spigoli (le diagonali delle facce sono complanari); una tasca ne aggiunge 12: bordo, fondo e
    /// pareti.
    #[test]
    fn stock_feature_edges() {
        let origins = Mutex::new(HashMap::new());
        let plate = block([0.0; 3], [40.0, 30.0, 10.0]);
        assert_eq!(mesh_of(&plate, &origins).edges.len(), 12);
        let pocket = plate.boolean(&block([10.0, 10.0, 5.0], [30.0, 20.0, 11.0]), OpType::Subtract);
        assert_eq!(mesh_of(&pocket, &origins).edges.len(), 24);
    }

    /// Scala di dieci gradini da 1 mm: con alzate di 0,05 (le corde di un'elica) nessuna linea sui gradini, con alzate di
    /// 0,5 sì.
    #[test]
    fn turned_profile_edges() {
        // Albero: faccia, smusso 45°, cilindro, spallamento, raggio R3 tangente, cilindro, cono di 21,8°, cilindro,
        // spallamento, cilindro, faccia. Le linee: un cerchio a ogni spigolo e ai due capi tangenti del raggio, nessuna
        // dentro il raggio né fra le strisce.
        let mut profile = vec![(0.0, -90.0), (30.0, -90.0), (30.0, -75.0), (25.0, -75.0), (25.0, -65.0), (21.0, -55.0), (21.0, -43.0)];
        profile.extend((1..9).map(|k| { let a = f64::from(k) * 10f64.to_radians(); (18.0 + 3.0 * a.cos(), -43.0 + 3.0 * a.sin()) }));
        profile.extend([(18.0, -40.0), (15.0, -40.0), (15.0, -2.0), (13.0, 0.0), (0.0, 0.0)]);
        let shaft = Manifold::revolve(&vec![profile.iter().map(|&(r, z)| Vec2::new(r, z)).collect()], 176, 360.0);
        let edges = edges_of(&mesh_of(&shaft, &Mutex::new(HashMap::new())), true);
        let mut rings: Vec<(i64, i64)> = edges.iter().map(|[a, b]| {
            let r = |p: [f32; 3]| f64::from(p[0]).hypot(f64::from(p[1]));
            assert!((a[2] - b[2]).abs() < 1e-3 && (r(*a) - r(*b)).abs() < 1e-3, "linea non su un cerchio: {a:?} {b:?}");
            (f64::from(a[2]).round() as i64, r(*a).round() as i64)
        }).collect();
        rings.sort_unstable();
        rings.dedup();
        assert_eq!(rings.len(), 10, "{rings:?}");
        for want in [(-90, 30), (-75, 30), (-75, 25), (-65, 25), (-55, 21), (-43, 21), (-40, 18), (-40, 15), (-2, 15), (0, 13)] {
            assert!(rings.contains(&want), "manca {want:?}: {rings:?}");
        }
        assert_eq!(edges.len(), 10 * 176);
    }

    #[test]
    fn wide_lathe_strips_have_no_edges() {
        // Ø500 a 316 lati: strisce di 5 mm, ognuna una faccia piana «vera»; le linee sono solo i due bordi circolari.
        let bar = lathe_bar(250.0, -40.0, 0.0, 0.05);
        let edges = mesh_of(&bar, &Mutex::new(HashMap::new())).edges;
        assert!(edges.iter().all(|[a, b]| (a[2] - b[2]).abs() < 1e-3), "{} linee non orizzontali", edges.iter().filter(|[a, b]| (a[2] - b[2]).abs() >= 1e-3).count());
        assert_eq!(edges.len(), 2 * segments(0.05, 250.0));
    }

    #[test]
    fn micro_steps_have_no_edges() {
        let stairs = |rise: f64| {
            let mut m = block([0.0; 3], [10.0, 10.0, 1.0]);
            for i in 1..10 { m = m.boolean(&block([f64::from(i), 0.0, 0.0], [10.0, 10.0, 1.0 + rise * f64::from(i)]), OpType::Add); }
            mesh_of(&m, &Mutex::new(HashMap::new())).edges.iter().filter(|[a, b]| a[0] > 0.5 && a[0] < 9.5 && (a[0] - b[0]).abs() < 1e-4 && a[2] > 0.5 && b[2] > 0.5 && (a[1] - b[1]).abs() > 1.0).count()
        };
        assert_eq!(stairs(0.05), 0);
        assert!(stairs(0.5) >= 9 * 2);
    }

    /// Blocco 30×20×10 con gli spigoli verticali raggiati R3 (16 lati per giro): le linee tangenti dove i quattro raggi
    /// incontrano le pareti piane (8 verticali), nessuna dentro i raggi; sopra e sotto il contorno intero.
    #[test]
    fn fillet_tangent_edges() {
        let mut points = vec![];
        for (cx, cy, a0) in [(27.0, 17.0, 0.0), (3.0, 17.0, 0.5), (3.0, 3.0, 1.0), (27.0, 3.0, 1.5)] {
            for i in 0..=4 {
                let a = PI * (a0 + 0.5 * f64::from(i) / 4.0);
                for z in [0.0, 10.0] { points.push(V::new(cx + 3.0 * a.cos(), cy + 3.0 * a.sin(), z)); }
            }
        }
        let edges = mesh_of(&Manifold::hull(&points), &Mutex::new(HashMap::new())).edges;
        let vertical = edges.iter().filter(|[a, b]| (a[0] - b[0]).abs() < 1e-4 && (a[1] - b[1]).abs() < 1e-4).count();
        assert_eq!(vertical, 8, "{edges:?}");
        // Contorno sopra e sotto: 4 lati dritti + 4 archi da 4 segmenti, per due.
        assert_eq!(edges.len() - vertical, 2 * (4 + 4 * 4));
    }

    /// Fresa piana Ø10 che scava una cava di 40 mm profonda 3: volume L·D·p + π r² p, entro la tolleranza.
    #[test]
    fn slot_volume_and_rapid_contact() {
        let text = "(T1 D=10 CR=0 - FRESA PIANA)\nT1 M6\nG0 X0 Y0 Z5\nG1 Z-3 F100\nG1 X40\nG0 Z5\nG0 X60 Y0\nG0 Z-2\nG0 X80\nG0 Z5\n";
        let program = tm_nc::gcode::parse_program(text, "cava.nc", Default::default());
        let plan = build_cut_plan(&program, &[], &CutPlanOptions { tolerance: 0.01, ..Default::default() });
        let solid = block([-20.0, -20.0, -10.0], [100.0, 20.0, 0.0]);
        let mut stock = Stock::new(solid.clone(), 0.02, Default::default());
        let (mut rapid, mut hits) = (0, 0);
        for c in &plan.cuts {
            if let Some((k, _)) = stock.contact(c, true) { hits += 1; if k == ContactKind::Rapid { rapid += 1; } }
            if stock.removes(c) { stock.queue(c, 1.0); }
        }
        stock.flush();
        let removed = solid.volume() - stock.solid.volume();
        let want = 40.0 * 10.0 * 3.0 + PI * 25.0 * 3.0;
        assert!((removed - want).abs() / want < 2e-3, "asportati {removed}, attesi {want}");
        assert!(rapid >= 1 && hits >= rapid, "rapido nel materiale non visto ({rapid}/{hits})");
    }

    /// La risalita da una passata obliqua, con ogni forma di fresa, non è un rapido nel materiale; un rapido che entra di
    /// un decimo nella parete sì.
    #[test]
    fn retract_from_a_slanted_cut_is_free() {
        for tool in ["D=10 CR=0 - FRESA PIANA", "D=10 CR=5 - FRESA SFERICA", "D=10 CR=1 - FRESA TORICA", "D=10 - SMUSSATORE 90DEG", "D=0.2 CR=0 - FRESA PIANA"] {
            for (side, want) in [("", 0), ("G0 X40.1\n", 1)] {
                let program = tm_nc::gcode::parse_program(&format!("(T1 {tool})\nT1 M6\nG0 X10 Y10 Z2\nG1 Z-5 F300\nG1 X40 Y27\n{side}G0 Z2\n"), "obliqua.nc", Default::default());
                let plan = build_cut_plan(&program, &[], &CutPlanOptions { tolerance: 0.01, ..Default::default() });
                let mut stock = Stock::new(block([-10.0, -10.0, -20.0], [90.0, 60.0, 0.0]), 0.02, Default::default());
                let mut lines = std::collections::BTreeSet::new();
                for (c, m) in plan.cuts.iter().zip(&plan.moves) {
                    if stock.contact(c, true).map(|c| c.0) == Some(ContactKind::Rapid) { lines.insert(program.moves[*m as usize].line); }
                    if stock.removes(c) { stock.queue(c, 1.0); }
                }
                assert!(if want == 0 { lines.is_empty() } else { lines.contains(&5) }, "{tool} {side}: {lines:?}");
            }
        }
    }

    /// Filetto M20×2 del tornio: il fondo a ogni passo dall'inizio della passata, anche oltre i tratti da 8 mm, e fra un
    /// fondo e l'altro le creste intere; la risalita a fine filetto non tocca, e le passate parziali della vista non
    /// cancellano creste.
    #[test]
    fn threads_have_crests() {
        let options = tm_nc::gcode::ParseOptions { lathe: Some(Default::default()), ..Default::default() };
        let program = tm_nc::gcode::parse_program("T0101 (FILETTATORE 60 GRADI)\nG97 S1000 M3\nG0 X24. Z4.\nG92 X18.6 Z-21. F2.\nX17.546\nG0 X30.\n", "filetto.nc", options);
        let defs: Vec<_> = program.tools.iter().map(|t| tm_nc::lathe_tools::lathe_tool_from_comment(&t.hint)).collect();
        let plan = build_cut_plan(&program, &defs, &CutPlanOptions { tolerance: 0.01, lathe: true, ..Default::default() });
        assert!(plan.cuts.iter().filter(|c| c.thread.is_some()).count() > 6);
        let tol = 0.02;
        let mut stock = Stock::new(lathe_bar(10.0, -40.0, 0.0, tol), tol, Default::default());
        for c in &plan.cuts {
            assert_eq!(stock.contact(c, false), None, "{:?} → {:?}", c.from, c.to);
            if stock.removes(c) { for f in [0.37, 0.81, 1.0] { stock.queue(c, f); } }
        }
        stock.flush();
        // Raggio del pezzo alla quota z: quello del cerchio che resta affettandolo lì.
        let radius = |z: f64| Aabb::of(&stock.solid.boolean(&block([-20.0, -20.0, z - 1e-3], [20.0, 20.0, z + 1e-3]), OpType::Intersect)).max[0];
        for k in 2..12 {
            let root = 4.0 - 2.0 * f64::from(k);
            assert!((radius(root) - 8.773).abs() < 0.02, "fondo a Z{root}: {}", radius(root));
            assert!((radius(root - 1.0) - 10.0).abs() < 0.02, "cresta a Z{}: {}", root - 1.0, radius(root - 1.0));
        }
        assert!((radius(-21.0) - 8.773).abs() < 0.02 && (radius(-25.0) - 10.0).abs() < 0.02);
    }

    /// Il grezzo da modello: un cubo chiuso diventa un solido del suo volume, uno senza una faccia no.
    #[test]
    fn model_stock_needs_a_closed_mesh() {
        let soup = soup_of(&crate::scene::box_mesh([0.0; 3], [10.0, 20.0, 5.0]));
        assert!(closed_solid(soup.clone()).is_some_and(|m| (m.volume() - 1000.0).abs() < 1e-6));
        assert!(closed_solid(soup[..soup.len() - 18].to_vec()).is_none());
    }

    /// Un grezzo di 300 × 200 m (quote senza il punto) non chiede una griglia da gigabyte.
    #[test]
    fn huge_stock_keeps_a_small_grid() {
        let h = Heights::of(&Manifold::cube(V::new(300_000.0, 200_000.0, 50.0), false)).unwrap();
        assert!(h.top.len() < 200_000 && h.max([0.0, 0.0], [10.0, 10.0], |_, _, _| 0.0) >= 50.0);
    }

    /// Il caso di `sim.test.ts` («staffaggio»): attraversa il blocco = contatto; sopra, anche con il gambo, no.
    #[test]
    fn fixture_hits_like_the_first_version() {
        let f = Fixtures::new(&soup_of(&crate::scene::box_mesh([0.0; 3], [10.0, 10.0, 5.0])), vec![], false).unwrap();
        let cut = |radius: f64, cutting_length: f64, z: f64, parts: Vec<tm_nc::engine_cuts::EnginePart>| EngineCut {
            radius, tip_angle: 0.0, corner_radius: 0.0, cutting_length, shoulder_length: cutting_length, shank_radius: radius, parts,
            from: [-5.0, 5.0, z], to: [15.0, 5.0, z], cutting: true, operation_index: 1, tool_index: 1, arc: None, axis: None, undercut: false, silhouette: vec![], thread: None,
        };
        let shaft = tm_nc::engine_cuts::EnginePart { radius: 4.0, z0: 3.0, height: 10.0, kind: PartKind::Shaft };
        let hits: Vec<bool> = [cut(2.0, 10.0, 2.0, vec![]), cut(2.0, 10.0, 8.0, vec![]), cut(1.0, 3.0, 8.0, vec![shaft])].iter().map(|c| !f.hits(c, true).is_empty()).collect();
        assert_eq!(hits, [true, false, false]);
    }

    /// Due staffaggi toccati di seguito sono due urti, ognuno con i suoi tratti: nella stessa passata e in due di fila,
    /// come passate di taglio o in rapido. Le due ganasce dello stesso sono un urto solo, spento in mezzo.
    #[test]
    fn two_fixtures_in_a_row_are_two_hits() {
        let boxes = [([20.0, -5.0, -20.0], [30.0, 5.0, 0.0]), ([50.0, -5.0, -20.0], [60.0, 5.0, 0.0]), ([80.0, -5.0, -20.0], [90.0, 5.0, 0.0])];
        let soup: Vec<f32> = boxes.iter().flat_map(|b| soup_of(&crate::scene::box_mesh(b.0, b.1))).collect();
        let per_box = soup.len() / 9 / 3;
        let f = Fixtures::new(&soup, vec![2 * per_box, 3 * per_box], false).unwrap();
        for path in ["G0 X200", "G1 X200 F1000", "G1 X70 F1000\nX200", "G0 X85\nG0 X200"] {
            let program = tm_nc::gcode::parse_program(&format!("(T1 D=10 CR=0 - FRESA PIANA)\nT1 M6\nG0 X0 Y0 Z5\nG1 Z-1 F100\n{path}\n"), "s.nc", Default::default());
            let plan = build_cut_plan(&program, &[], &CutPlanOptions { tolerance: 0.01, ..Default::default() });
            let mut list = vec![];
            for (k, c) in plan.cuts.iter().enumerate() { for h in f.hits(c, false) { add_collision(&mut list, &program, &plan, k, h); } }
            let x = |t: f64| tm_nc::gcode::pose_at(&program, t).unwrap().x;
            let got: Vec<_> = list.iter().map(|c| (c.fixture, c.contacts.iter().map(|c| [x(c.0), x(c.1)]).collect::<Vec<_>>())).collect();
            let want = [(Some(0), vec![[15.0, 35.0], [45.0, 65.0]]), (Some(1), vec![[75.0, 95.0]])];
            let near = got.len() == 2 && got.iter().zip(&want).all(|(g, w)| g.0 == w.0 && g.1.len() == w.1.len() && g.1.iter().flatten().zip(w.1.iter().flatten()).all(|(a, b)| (a - b).abs() < 1.0));
            assert!(near && list.iter().all(|c| c.time == c.contacts[0].0), "{path}: {got:?}");
        }
    }

    /// Un modello STEP letto come all'importazione diventa un grezzo chiuso, più piccolo del suo riquadro (ha i fori).
    #[test]
    fn step_model_becomes_stock() {
        let bytes = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/plate_100_holes.step")).unwrap();
        let mesh = crate::model_import::read_model("plate_100_holes.step", &bytes).unwrap_or_else(|e| panic!("{e}")).mesh;
        let solid = closed_solid(tm_nc::engine_cuts::triangle_soup([(&mesh, &tm_nc::models::ModelTransform::default())]).0).expect("solido chiuso");
        assert!(solid.volume() > 50_000.0 && solid.volume() < 100.0 * 100.0 * 10.0, "{}", solid.volume());
    }

    fn soup_of(mesh: &cad_mesh::Mesh) -> Vec<f32> {
        mesh.triangles.iter().flatten().flat_map(|&v| { let p = mesh.positions[v as usize]; [p.x as f32, p.y as f32, p.z as f32] }).collect()
    }

    #[test]
    fn fixture_contact() {
        let program = tm_nc::gcode::parse_program("(T1 D=10 CR=0 - FRESA PIANA)\nT1 M6\nG0 X0 Y0 Z5\nG1 Z-1 F100\nG1 X50\n", "s.nc", Default::default());
        let plan = build_cut_plan(&program, &[], &CutPlanOptions::default());
        let f = Fixtures::new(&soup_of(&crate::scene::box_mesh([30.0, -5.0, -20.0], [40.0, 5.0, 0.0])), vec![], false).unwrap();
        // La fresa (raggio 5) tocca il blocco solo nei tratti che arrivano oltre X25.
        for c in &plan.cuts {
            let near = c.from[0].max(c.to[0]) > 25.0 && c.from[2].min(c.to[2]) < 0.0;
            assert_eq!(!f.hits(c, false).is_empty(), near, "{:?} → {:?}", c.from, c.to);
        }
        assert!(plan.cuts.iter().any(|c| f.hits(c, false).iter().any(|h| (h.0, h.1) == (ContactKind::Fixture, Some(0)))));
    }

    /// Precalcolo e vista sulla piastra di esempio: checkpoint fino alla fine e grezzo mostrato a metà e alla fine.
    #[test]
    fn sample_plate_runs_to_the_end() {
        let s = &tm_nc::samples::SAMPLES[0];
        let program = Arc::new(tm_nc::gcode::parse_program(&s.text, s.file, Default::default()));
        let b = tm_nc::setup::auto_stock(&program);
        let plan = Arc::new(build_cut_plan(&program, &[], &CutPlanOptions { tolerance: 0.025, ..Default::default() }));
        let sim = StockSim::start(program.clone(), plan, block(b.min, b.max), 0.05, || SimOptions { holder: true, fixtures: None, cache: None });
        let total = program.stats.total_time;
        let wait = |cond: &dyn Fn() -> bool| { let t = Instant::now(); while !cond() { assert!(t.elapsed().as_secs() < 600, "tempo scaduto"); std::thread::sleep(std::time::Duration::from_millis(20)); } };
        wait(&|| sim.status().done);
        let st = sim.status();
        assert!(st.error.is_none() && st.skipped == 0 && st.frames > 2, "{:?} {} {}", st.error, st.skipped, st.frames);
        // Un checkpoint mostrato indietro di più checkpoint: la finestra della GPU arriva oltre la passata in corso.
        let k = locate(&sim.plan, &program, total / 2.0).0;
        assert!(sim.span_end(0, total / 2.0) > k.min(AHEAD_CUTS - 1) && sim.span_end(0, total / 2.0) <= AHEAD_CUTS);
        sim.request(total, true, false);
        wait(&|| sim.shown().1.is_some_and(|m| m.volume < st.initial - 1000.0));
        let end = sim.shown().1.unwrap();
        // Facce lavorate da più utensili e facce del grezzo iniziale.
        let tools: std::collections::BTreeSet<u32> = end.tool.iter().copied().collect();
        assert!(tools.contains(&0) && tools.len() >= 3, "{tools:?}");
        sim.request(total / 2.0, true, false);
        wait(&|| sim.shown().1.is_some_and(|m| m.volume > end.volume + 1.0));
        // Per la GPU: lo stesso grezzo, senza spigoli, con l'albero e il tempo da cui sottrae lo shader.
        let half = sim.shown().1.unwrap();
        sim.request(total / 2.0, false, false);
        wait(&|| sim.shown().1.is_some_and(|m| m.checkpoint.is_some()));
        let gpu = sim.shown().1.unwrap();
        let (cut, time, surface) = gpu.checkpoint.clone().unwrap();
        assert!(gpu.edges.is_empty() && (gpu.volume - half.volume).abs() < 1e-3 * half.volume, "{} {}", gpu.volume, half.volume);
        assert!(time == total / 2.0 && cut < sim.cut_count && surface.tris.len() == gpu.positions.len() / 3 * 4);
        // In riproduzione la superficie resta quella andando poco avanti; indietro, oltre la finestra e in pausa si rifà
        // senza aspettare `HOLD`, e scaduto quello si rifà comunque.
        let ask = |t: f64| { sim.request(t, false, false); let start = Instant::now(); wait(&|| sim.shown_time() == t); start.elapsed() };
        let from = total / 2.0;
        sim.hold(true);
        // Più tentativi: a computer carico una sottrazione può durare quanto `HOLD`.
        let quick = |t: f64| (0..5).any(|k| { if k > 0 { ask(total / 4.0); } ask(t) < HOLD / 2 });
        assert!(quick(from - 2.0) && quick(total) && quick(from - 1.0));
        assert!(locate(&sim.plan, &program, total).0 - locate(&sim.plan, &program, from - 2.0).0 > AHEAD_CUTS);
        let version = sim.shown().0;
        sim.request(from - 0.99, false, false);
        std::thread::sleep(std::time::Duration::from_millis(200));
        assert_eq!(sim.shown().0, version);
        sim.hold(false);
        assert!(quick(from - 0.99));
        sim.hold(true);
        assert!(ask(from - 0.98) > HOLD / 2);
        sim.hold(false);
        // Lontano dalla superficie mostrata esce prima quella del checkpoint, poi quella dell'istante; vicino solo questa.
        ask(0.0);
        for (t, made) in [(total * 0.9, 2), (total * 0.9 + 0.01, 1)] {
            let version = sim.shown().0;
            ask(t);
            assert_eq!(sim.shown().0 - version, made, "{t}");
        }
        // Un ripensamento a metà strada non lascia la superficie del checkpoint sbagliato.
        for ms in [0, 1, 2, 4, 8, 16, 32] {
            ask(0.0);
            sim.request(total * 0.9, false, false);
            std::thread::sleep(std::time::Duration::from_millis(ms));
            ask(0.0);
        }
    }

    /// Il tornio verticale di esempio (Ø500) non ha rapidi nel grezzo: tornano sulla superficie appena tornita.
    #[test]
    fn turned_sample_has_no_collisions() {
        let mut session = crate::session::Session::new(crate::store::temp_store("tornio-verticale-urti"));
        session.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "vtl").unwrap());
        let start = Instant::now();
        loop {
            session.poll_engine();
            if let Some(sim) = session.sim.as_ref().filter(|sim| sim.status().done) { assert_eq!(sim.collision_count(), 0); break; }
            assert!(start.elapsed().as_secs() < 300, "tempo scaduto");
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
    }

    /// Chiesta la fine di un programma lungo e subito dopo l'inizio, l'inizio arriva senza aspettare la fine del calcolo.
    #[test]
    fn going_back_does_not_wait() {
        let mut text = String::from("(T1 D=6 CR=0 - FRESA PIANA)\nT1 M6\nS1000 M3\nG0 X-48 Y-48 Z5\n");
        for k in 0..4000 { text += &format!("G1 X{} Y{} Z{:.2} F2000\n", (k * 7) % 97 - 48, (k * 13) % 95 - 47, -0.5 - f64::from(k % 40) * 0.1); }
        let program = Arc::new(tm_nc::gcode::parse_program(&text, "lungo.nc", Default::default()));
        let plan = Arc::new(build_cut_plan(&program, &[], &CutPlanOptions { tolerance: 0.025, ..Default::default() }));
        let sim = StockSim::start(program.clone(), plan, block([-50.0, -50.0, -20.0], [50.0, 50.0, 0.0]), 0.05, || SimOptions { holder: true, fixtures: None, cache: None });
        let begin = program.moves[20].t1;
        for exact in [false, true] {
            sim.request(program.stats.total_time, exact, false);
            std::thread::sleep(std::time::Duration::from_millis(200));
            sim.request(begin, exact, false);
            while sim.shown_time() != begin { assert!(!sim.status().done, "arrivato solo a calcolo finito"); std::thread::sleep(std::time::Duration::from_millis(2)); }
        }
    }

    /// Tornio: una passata esterna da Ø50 a Ø40 per 20 mm asporta l'anello π(25² − 20²)·20 (meno la sfaccettatura e il
    /// raggio di punta); la sfacciatura oltre il centro non lascia un grezzo vuoto né rotto.
    #[test]
    fn turning_removes_rings() {
        let tool = tm_nc::lathe_tools::insert_silhouette("turning", &tm_nc::lathe_tools::Insert { shape: "C".into(), nose_radius: 0.4, edge: 12.0, lead: 95.0, width: 0.0, internal: false });
        let cut = |from: [f64; 3], to: [f64; 3]| EngineCut {
            radius: 6.0, tip_angle: 0.0, corner_radius: 0.0, cutting_length: 12.0, shoulder_length: 12.0, shank_radius: 6.0, parts: vec![],
            from, to, cutting: true, operation_index: 1, tool_index: 1, arc: None, axis: None, undercut: false, silhouette: tool.clone(), thread: None,
        };
        let tol = 0.01;
        let mut s = Stock::new(lathe_bar(25.0, -60.0, 0.0, tol), tol, Default::default());
        let v0 = s.solid.volume();
        // Poligono inscritto con freccia tol/4: perde circa 2·freccia/raggio del volume.
        assert!((v0 - PI * 625.0 * 60.0).abs() < v0 * 3e-4, "{v0}");
        assert!(s.removes(&cut([20.0, 0.0, 2.0], [20.0, 0.0, -20.0])) && !s.removes(&cut([30.0, 0.0, 2.0], [30.0, 0.0, -20.0])));
        s.queue(&cut([20.0, 0.0, 2.0], [20.0, 0.0, -20.0]), 1.0);
        s.flush();
        let ring = PI * (625.0 - 400.0) * 20.0;
        let removed = v0 - s.solid.volume();
        // Il tagliente a 95° lascia sullo spallamento un cuneo di 5° alto 5 mm (al raggio medio 22,5): come sulla macchina.
        let wedge = 2.0 * PI * 22.5 * 0.5 * 25.0 * 5f64.to_radians().tan();
        assert!(((ring - wedge) - removed).abs() < ring * 2e-3, "{removed} {ring} {wedge}");
        // Rapido dentro il grezzo: contatto.
        assert_eq!(s.contact(&EngineCut { cutting: false, ..cut([22.0, 0.0, -30.0], [22.0, 0.0, -40.0]) }, false).map(|c| c.0), Some(ContactKind::Rapid));
        assert_eq!(s.contact(&EngineCut { cutting: false, ..cut([30.0, 0.0, -30.0], [30.0, 0.0, -40.0]) }, false), None);
        // Sfacciatura di 1 mm fino a X-0,8 (oltre l'asse).
        let before = s.solid.volume();
        s.queue(&cut([27.0, 0.0, -1.0], [-0.8, 0.0, -1.0]), 1.0);
        s.flush();
        let face = before - s.solid.volume();
        assert!(s.skipped == 0 && (face - PI * 400.0).abs() < PI * 400.0 * 0.01, "{face}");
        // Sfacciature oltre l'asse, sgrossatura a gradini, cono e gola in una volta sola o una per volta: stesso pezzo.
        let mut passes = vec![cut([27.0, 0.0, -1.0], [-0.8, 0.0, -1.0]), cut([27.0, 0.0, -2.0], [-0.8, 0.0, -2.0])];
        passes.extend((0..8).flat_map(|k| { let (r, z) = (24.0 - 1.5 * f64::from(k), 4.0 * f64::from(k) - 50.0); [cut([r, 0.0, 2.0], [r, 0.0, z]), cut([r, 0.0, z], [r + 1.0, 0.0, z + 1.0])] }));
        passes.extend([cut([12.0, 0.0, 0.0], [20.0, 0.0, -30.0]), cut([26.0, 0.0, -56.0], [15.0, 0.0, -56.0])]);
        let volume = |batch: usize| {
            let mut s = Stock::new(lathe_bar(25.0, -60.0, 0.0, tol), tol, Default::default());
            for b in passes.chunks(batch) { for c in b { s.queue(c, 1.0); } s.flush(); }
            assert!(s.skipped == 0);
            s.solid.volume()
        };
        let (one, all) = (volume(1), volume(passes.len()));
        assert!(all > 0.2 * v0 && (one - all).abs() < 1e-6 * v0, "{one} {all}");
    }
}
