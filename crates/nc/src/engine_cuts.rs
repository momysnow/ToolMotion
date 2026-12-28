//! Conversione del programma NC nelle passate del simulatore del grezzo (`engine-cuts.ts`).
//! L'inviluppo è quello esatto dell'utensile: cilindro (piana, a spianare), sfera (sferica), toro (torica) e cono
//! (punta, svasatore). Le parti non taglienti (gambo, portautensile) servono alla verifica delle collisioni.

use std::collections::{HashMap, HashSet};

use serde::{Deserialize, Serialize};

use crate::gcode::{ARC, ArcSpan, FEED, Move, Program, SimToolType, tool_kind};
use crate::kinematics::{is_vertical, lerp_rot, radial_axis, rot_sweep, tool_axis};
use crate::machine_kinematics::{KinematicConfig, KinematicJoint, KinematicModel, RotaryMode, move_tip};
use crate::models::{Mesh, ModelTransform, point_mapper, triangle_count};
use crate::tools::{Tool, holder_by_id, is_undercut, neck_of, shank_radius};
use crate::Vec3;

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct EnginePart { pub radius: f64, pub z0: f64, pub height: f64, pub kind: PartKind }

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PartKind { Shaft, Holder }

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CutArc { pub cx: f64, pub cy: f64, pub sweep: f64 }

#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CutAxis { pub from: Vec3, pub to: Vec3 }

/// Filetto da tornio: passo e quote Z di inizio e fine di tutta la passata, non del tratto in cui è divisa: i denti
/// restano in fase da un tratto all'altro e da una passata all'altra.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Thread { pub pitch: f64, pub from: f64, pub to: f64 }

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct EngineCut {
    pub radius: f64,
    pub tip_angle: f64,
    pub corner_radius: f64,
    pub cutting_length: f64,
    pub shoulder_length: f64,
    pub shank_radius: f64,
    pub parts: Vec<EnginePart>,
    pub from: Vec3,
    pub to: Vec3,
    /// Provenienza del taglio, base 1: 0 resta alle superfici mai toccate dall'utensile.
    pub cutting: bool,
    pub operation_index: u32,
    pub tool_index: u32,
    /// Arco orizzontale (G17) da `from` a `to` attorno a (cx, cy); sweep con segno, positivo antiorario.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub arc: Option<CutArc>,
    /// Asse utensile (versori nel sistema del pezzo) all'inizio e alla fine; assente = verticale.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub axis: Option<CutAxis>,
    /// Fresa per sottosquadri: la testa (alta `cutting_length`, raccordo `corner_radius` sopra e sotto) e il collo di
    /// raggio `shank_radius` fino a `shoulder_length`, più stretto: niente colonna dell'utensile sopra la testa.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub undercut: bool,
    /// Tornio: sagoma dell'utensile nel piano (x sul raggio, z) attorno alla punta. Il pezzo gira: la passata asporta
    /// la regione spazzata dalla sagoma, ruotata attorno all'asse Z del programma.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub silhouette: Vec<[f64; 2]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub thread: Option<Thread>,
}

const MIN_HEIGHT: f64 = 0.01;
const MIN_CORNER: f64 = 1e-3;
const DEFAULT_DRILL_ANGLE: f64 = 118.0;
/// Se la definizione manca, l'utensile ha solo il tagliente: nessun gambo né portautensile da verificare.
const BARE_LENGTH_FACTOR: f64 = 3.0;

/// Parti non taglienti dal basso: collo, gambo, tratti del portautensile (cilindri sopra la punta).
pub fn engine_parts(def: Option<&Tool>) -> Vec<EnginePart> {
    let Some(def) = def else { return vec![] };
    let mut parts = vec![];
    let stick = def.stickout.max(def.cutting_length);
    let shoulder = def.shoulder_length.max(def.cutting_length).min(stick);
    let (neck, z0) = neck_of(def);
    if shoulder - z0 > MIN_HEIGHT { parts.push(EnginePart { radius: neck, z0, height: shoulder - z0, kind: PartKind::Shaft }); }
    if stick - shoulder > MIN_HEIGHT { parts.push(EnginePart { radius: shank_radius(def), z0: shoulder, height: stick - shoulder, kind: PartKind::Shaft }); }
    let mut z = stick;
    for s in &holder_by_id(Some(&def.holder_id)).segments {
        if s.h > MIN_HEIGHT { parts.push(EnginePart { radius: s.d1.max(s.d2) / 2.0, z0: z, height: s.h, kind: PartKind::Holder }); }
        z += s.h;
    }
    parts.truncate(16);
    parts
}

fn engine_tool(program: &Program, index: usize, def: Option<&Tool>, lathe: bool) -> EngineCut {
    let t = &program.tools[index].hint;
    let radius = (t.dia / 2.0).max(0.01);
    let cone = matches!(t.kind, SimToolType::Drill | SimToolType::Chamfer);
    let tip_angle = if cone { (if t.angle > 0.0 { t.angle } else { DEFAULT_DRILL_ANGLE }).clamp(60.0, 175.0) } else { 0.0 };
    let corner = match tool_kind(t.kind) { 1 => radius, 2 => t.cr.max(0.0).min(radius), _ => 0.0 };
    let corner_radius = if cone || corner < MIN_CORNER { 0.0 } else { corner };
    let cutting_length = def.map_or((radius * BARE_LENGTH_FACTOR).max(1.0), |d| d.cutting_length.max(MIN_HEIGHT));
    let shoulder_length = def.map_or(cutting_length, |d| cutting_length.max(d.shoulder_length));
    let shank_radius = def.map_or(radius, |d| neck_of(d).0.max(0.01));
    EngineCut {
        radius, tip_angle, corner_radius, cutting_length, shoulder_length, shank_radius, parts: engine_parts(def),
        from: [0.0; 3], to: [0.0; 3], cutting: false, operation_index: 0, tool_index: 0, arc: None, axis: None,
        undercut: def.is_some_and(|d| is_undercut(&d.kind) && d.neck_diameter.is_some()),
        // Sul tornio una punta o una fresa sull'asse taglia con il suo corpo intero (il pezzo le gira attorno).
        silhouette: match (lathe, def.and_then(|d| d.insert.as_ref().map(|i| (d, i)))) {
            (false, _) => vec![],
            (true, Some((d, i))) => crate::lathe_tools::insert_silhouette(&d.kind, i),
            (true, None) => crate::lathe_tools::axial_silhouette(radius, tip_angle, corner_radius, shoulder_length),
        },
        thread: None,
    }
}

/// Operazione di ogni movimento (indice nell'elenco `program.operations`).
pub fn move_operations(program: &Program) -> Vec<u16> {
    let mut out = vec![0u16; program.moves.len()];
    for (i, op) in program.operations.iter().enumerate() {
        for k in op.start_move..op.end_move.min(out.len()) { out[k] = i.min(65535) as u16; }
    }
    out
}

pub struct CutPlan {
    pub cuts: Vec<EngineCut>,
    /// Primo movimento del programma da cui nasce ciascuna passata.
    pub moves: Vec<u32>,
    /// Ultimo movimento coperto dalla passata (uguale a `moves` se non è stata unita ad altre).
    pub last_move: Vec<u32>,
    /// Tempo di programma al termine di ciascuna passata.
    pub end: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct CutPlanOptions {
    /// I tagli più lunghi si dividono in tratti di questa lunghezza massima, mm.
    pub max_segment: f64,
    /// Scarto massimo, mm, con cui si uniscono movimenti di taglio consecutivi (0 = nessuna unione).
    pub tolerance: f64,
    /// Archi G17 come passate uniche (`arc`); senza, gli archi restano le corde del programma.
    pub arcs: bool,
    /// Assi rotativi: l'asse utensile segue gli angoli A B C dei movimenti.
    pub tilt: bool,
    /// Assi rotativi che la macchina possiede: gli altri sono ignorati.
    pub axes: Vec<String>,
    /// Cinematica della macchina: nei movimenti senza TCP la punta nel pezzo si calcola.
    pub kinematics: Option<KinematicConfig>,
    /// Forma ridotta: assi di tavola letti sempre a giunti, con i centri A, B, C relativi all'origine pezzo.
    pub joint: Vec<String>,
    pub centers: Vec<Vec3>,
    pub max_tilt_step: f64,
    /// Tornio: ogni passata porta la sagoma del suo utensile (`EngineCut::silhouette`).
    pub lathe: bool,
}

impl Default for CutPlanOptions {
    fn default() -> Self {
        CutPlanOptions { max_segment: 8.0, tolerance: 0.0, arcs: false, tilt: false, axes: vec!["A".into(), "B".into(), "C".into()], kinematics: None, joint: vec![], centers: vec![], max_tilt_step: 1.0, lathe: false }
    }
}

/// Arco del programma utilizzabile come passata unica: piano XY (G17), anche elicoidale.
pub fn horizontal_arcs(program: &Program) -> HashMap<usize, &ArcSpan> {
    program.arcs.iter().filter(|a| a.plane == 17).map(|a| (a.first, a)).collect()
}

/// Indici dei vertici da tenere (Douglas–Peucker, iterativo): nessun vertice scartato dista più di `eps` dalla corda.
fn simplify(points: &[Vec3], eps: f64) -> Vec<usize> {
    let mut keep = vec![false; points.len()];
    keep[0] = true;
    keep[points.len() - 1] = true;
    let mut stack = vec![(0, points.len() - 1)];
    while let Some((a, b)) = stack.pop() {
        if b - a < 2 { continue; }
        let (pa, pb) = (points[a], points[b]);
        let (dx, dy, dz) = (pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]);
        let len2 = dx * dx + dy * dy + dz * dz;
        let (mut worst, mut far) = (0, 0.0);
        for (k, p) in points.iter().enumerate().take(b).skip(a + 1) {
            let t = if len2 > 0.0 { (((p[0] - pa[0]) * dx + (p[1] - pa[1]) * dy + (p[2] - pa[2]) * dz) / len2).clamp(0.0, 1.0) } else { 0.0 };
            let d = crate::js::hypot(&[p[0] - pa[0] - t * dx, p[1] - pa[1] - t * dy, p[2] - pa[2] - t * dz]);
            if d > far { far = d; worst = k; }
        }
        if far > eps { keep[worst] = true; stack.push((a, worst)); stack.push((worst, b)); }
    }
    keep.iter().enumerate().filter(|(_, k)| **k).map(|(i, _)| i).collect()
}

/// Passate dell'intero programma. I tagli consecutivi con lo stesso utensile si uniscono entro `tolerance` e i tratti
/// lunghi si dividono in parti di al più `max_segment` mm, così il grezzo mostrato segue l'utensile.
pub fn build_cut_plan(program: &Program, defs: &[Option<Tool>], o: &CutPlanOptions) -> CutPlan {
    let kin: Option<KinematicConfig> = o.kinematics.clone().or_else(|| (!o.joint.is_empty()).then(|| KinematicConfig {
        mode: RotaryMode::Joint, gauge: vec![],
        model: KinematicModel {
            head: vec![],
            table: o.joint.iter().filter_map(|n| ["A", "B", "C"].iter().position(|x| x == n).map(|k| KinematicJoint { name: n.clone(), k, center: o.centers.get(k).copied().unwrap_or([0.0; 3]) })).collect(),
        },
    }));
    let moving = kin.as_ref().is_some_and(|k| !k.model.table.is_empty() || !k.model.head.is_empty());
    let ops = move_operations(program);
    let moves = &program.moves;
    let spans = if o.arcs { horizontal_arcs(program) } else { HashMap::new() };
    let mut plan = CutPlan { cuts: vec![], moves: vec![], last_move: vec![], end: vec![] };
    let mask = |r: Vec3| -> Vec3 { let mut out = [0.0; 3]; for (k, n) in ["A", "B", "C"].iter().enumerate() { if o.axes.iter().any(|a| a == n) { out[k] = r[k]; } } out };
    let rot_at = |i: usize| -> (Vec3, Vec3) { (mask(if i > 0 { moves[i - 1].rot } else { [0.0; 3] }), mask(moves[i].rot)) };
    let rotates = |i: usize| { let (r0, r1) = rot_at(i); r0.iter().chain(&r1).any(|&v| v != 0.0) };
    // Radiale in un movimento, radiale sempre: si avvicina spesso prima del ciclo o di G19 e torna a casa con il motore fermo.
    let across: HashSet<i64> = moves.iter().filter(|m| m.modal.radial()).map(|m| m.tool).collect();
    let radial = |m: &Move| across.contains(&m.tool);
    let mut geometry: HashMap<(i64, bool), EngineCut> = HashMap::new();
    let mut base_of = |i: usize| -> EngineCut {
        let m = &moves[i];
        let def = defs.get(m.tool as usize).and_then(Option::as_ref);
        // Tornio con il mandrino fermo (asse C): punte e frese sono motorizzate e tagliano come su una fresa.
        let turning = o.lathe && !((m.modal.live || radial(m)) && def.is_none_or(|d| d.insert.is_none()));
        let g = geometry.entry((m.tool, turning)).or_insert_with(|| engine_tool(program, m.tool as usize, def, turning)).clone();
        EngineCut {
            from: [m.x0, m.y0, m.z0], to: [m.x1, m.y1, m.z1], cutting: m.kind == FEED || m.kind == ARC,
            operation_index: (u32::from(ops[i]) + 1).min(65535), tool_index: ((m.tool + 1) as u32).min(65535), ..g
        }
    };
    #[allow(clippy::too_many_arguments)]
    let push = |plan: &mut CutPlan, base: &EngineCut, from: Vec3, to: Vec3, start_move: usize, end_move: usize, t0: f64, t1: f64, rot: Option<(Vec3, Vec3)>| {
        let mv = &moves[start_move];
        let length = crate::js::hypot(&[to[0] - from[0], to[1] - from[1], to[2] - from[2]]);
        let mut n = if base.cutting && length > o.max_segment { ((length / o.max_segment).ceil() as usize).min(256) } else { 1 };
        // Anche una rotazione in rapido si spezza (a passi più larghi): a giunti la punta percorre un arco, non la corda.
        if let Some((r0, r1)) = rot { n = n.max(((rot_sweep(r0, r1) / if base.cutting { o.max_tilt_step } else { o.max_tilt_step * 5.0 }).ceil() as usize).min(720)); }
        for k in 1..=n {
            let (a, b) = ((k - 1) as f64 / n as f64, k as f64 / n as f64);
            let at = |s: f64| [from[0] + (to[0] - from[0]) * s, from[1] + (to[1] - from[1]) * s, from[2] + (to[2] - from[2]) * s];
            let (pa, pb) = (at(a), at(b));
            let (ra, rb) = (rot.map(|(r0, r1)| lerp_rot(r0, r1, a)), rot.map(|(r0, r1)| lerp_rot(r0, r1, b)));
            let tip = |p: Vec3, r: Option<Vec3>| match (r, &kin) { (Some(r), Some(k)) if moving => move_tip(k, mv, p, r), _ => p };
            let mut cut = EngineCut { from: tip(pa, ra), to: tip(pb, rb), ..base.clone() };
            if let (Some(ra), Some(rb)) = (ra, rb) {
                let (s, e) = (tool_axis(ra), tool_axis(rb));
                if !is_vertical(s) || !is_vertical(e) || s[2] < 0.0 || e[2] < 0.0 { cut.axis = Some(CutAxis { from: s, to: e }); }
            }
            // Tornio, utensile motorizzato radiale: l'asse è lungo X, girato di C.
            if radial(mv) { cut.axis = Some(CutAxis { from: radial_axis(ra.unwrap_or(mv.rot)), to: radial_axis(rb.unwrap_or(mv.rot)) }); }
            plan.cuts.push(cut);
            plan.moves.push(start_move as u32);
            plan.last_move.push(end_move as u32);
            plan.end.push(t0 + (t1 - t0) * b);
        }
    };
    let mut i = 0;
    while i < moves.len() {
        let m = &moves[i];
        let mut base = base_of(i);
        // Rotazione pura con avanzamento: l'utensile gira a punta ferma e può tagliare.
        if o.tilt && m.rotary && m.code == 1.0 && { let (r0, r1) = rot_at(i); rot_sweep(r0, r1) > 0.0 } { base.cutting = true; }
        // La tornitura è una rivoluzione: l'angolo di C non la cambia.
        let oriented = o.tilt && rotates(i) && base.silhouette.is_empty();
        if let Some(span) = spans.get(&i).filter(|_| base.cutting && !oriented) {
            let e = &moves[span.last];
            plan.cuts.push(EngineCut { from: [m.x0, m.y0, m.z0], to: [e.x1, e.y1, e.z1], arc: Some(CutArc { cx: m.x0 + span.du, cy: m.y0 + span.dv, sweep: span.sweep }), ..base });
            plan.moves.push(i as u32);
            plan.last_move.push(span.last as u32);
            plan.end.push(e.t1);
            i = span.last + 1;
            continue;
        }
        let pitch = if base.silhouette.is_empty() { 0.0 } else { thread_pitch(program, defs, i) };
        let mut j = i;
        if o.tolerance > 0.0 && base.cutting && !oriented {
            // Percorso continuo di tagli con lo stesso utensile e la stessa operazione.
            while j + 1 < moves.len() {
                let (a, b) = (&moves[j], &moves[j + 1]);
                if !(b.kind == FEED || b.kind == ARC) || b.tool != m.tool || b.modal.live != m.modal.live || radial(b) != radial(m) || ops[j + 1] != ops[i] || (o.lathe && (thread_pitch(program, defs, j + 1) - pitch).abs() > 1e-6) || (o.tilt && rotates(j + 1)) { break; }
                if crate::js::hypot(&[b.x0 - a.x1, b.y0 - a.y1, b.z0 - a.z1]) > 1e-9 || spans.contains_key(&(j + 1)) { break; }
                j += 1;
            }
        }
        // shortcut: oltre 150 creste (o con il filetto sulla faccia) il filetto resta un cilindro liscio al fondo, i triangoli
        // crescono con le creste; alzare il limite se il motore regge grezzi più pesanti.
        let (z0, z1) = (m.z0, moves[j].z1);
        if pitch > 0.0 && (z1 - z0).abs() > (moves[j].x1 - m.x0).abs() && (z1 - z0).abs() / pitch <= 150.0 { base.thread = Some(Thread { pitch, from: z0, to: z1 }); }
        if j == i {
            push(&mut plan, &base, [m.x0, m.y0, m.z0], [m.x1, m.y1, m.z1], i, i, m.t0, m.t1, oriented.then(|| rot_at(i)));
            i += 1;
            continue;
        }
        let points: Vec<Vec3> = std::iter::once([m.x0, m.y0, m.z0]).chain(moves[i..=j].iter().map(|k| [k.x1, k.y1, k.z1])).collect();
        let kept = simplify(&points, o.tolerance);
        for w in kept.windows(2) {
            let (v0, v1) = (w[0], w[1]);
            push(&mut plan, &base, points[v0], points[v1], i + v0, i + v1 - 1, moves[i + v0].t0, moves[i + v1 - 1].t1, None);
        }
        i = j + 1;
    }
    plan
}

/// Passo della filettatura del movimento `k` (G32, G76, G92 con un utensile da filettare a giri fissi); 0 = non è un filetto.
fn thread_pitch(program: &Program, defs: &[Option<Tool>], k: usize) -> f64 {
    let m = &program.moves[k];
    let tool = defs.get(m.tool as usize).and_then(Option::as_ref).is_some_and(|d| d.kind == "threading");
    if m.kind == FEED && [32.0, 76.0, 92.0].contains(&m.code) && tool && !m.modal.css { m.feed / m.modal.spindle.max(1.0) } else { 0.0 }
}

/// Triangoli dei modelli in coordinate mondo (9 numeri per triangolo) con normali piane per vertice.
pub fn triangle_soup<'a>(models: impl IntoIterator<Item = (&'a Mesh, &'a ModelTransform)>) -> (Vec<f32>, Vec<f32>) {
    let (mut positions, mut normals) = (vec![], vec![]);
    for (mesh, transform) in models {
        let (src, map) = (&mesh.positions, point_mapper(*transform));
        for t in 0..triangle_count(mesh) {
            let at = positions.len();
            for c in 0..3 {
                let v = mesh.indices.as_ref().map_or(t * 3 + c, |ix| ix[t * 3 + c] as usize);
                let p = map([f64::from(src[v * 3]), f64::from(src[v * 3 + 1]), f64::from(src[v * 3 + 2])]);
                positions.extend(p.map(|x| x as f32));
            }
            let q = |k: usize| f64::from(positions[at + k]);
            let (ux, uy, uz) = (q(3) - q(0), q(4) - q(1), q(5) - q(2));
            let (vx, vy, vz) = (q(6) - q(0), q(7) - q(1), q(8) - q(2));
            let n = [uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx];
            let l = crate::js::hypot(&n);
            let l = if l == 0.0 { 1.0 } else { l };
            for _ in 0..3 { normals.extend(n.map(|x| (x / l) as f32)); }
        }
    }
    (positions, normals)
}
