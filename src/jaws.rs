//! Griffe del tornio come staffaggi, nel sistema del pezzo (che gira con il mandrino): Z lungo l'asse, lontano
//! dall'autocentrante. Quelle standard si chiudono sul diametro di presa; una griffa importata (ruolo «Griffa») si
//! ripete attorno all'asse, un set intero (il suo riquadro circonda l'asse) resta com'è.

use std::cmp::Reverse;
use std::collections::BinaryHeap;

use tm_nc::machines::Chuck;
use tm_nc::models::{Mesh, Model, ModelRole, ModelTransform, point_mapper};

type Tri = [[f64; 3]; 3];

/// Griffe standard a gradini, la prima in alto (+Y), le altre ogni 360°/n. Ognuna prende il cilindro di raggio `r` con una
/// faccia ad arco, il gradino più alto, e va dalla faccia dell'autocentrante (`face - altezza`) alla faccia delle griffe
/// `face`. Sulle barre grandi, dove uscirebbero dall'autocentrante, sono montate rovesciate: i gradini bassi con la vite
/// restano sulla griffa di base, sotto la barra.
pub fn standard(chuck: Chuck, r: f64, face: f64) -> Vec<Model> {
    let lo = face - chuck.height;
    let (l, w) = size(chuck);
    let [s0, s1, s2] = [face, lo + 0.72 * chuck.height, lo + 0.44 * chuck.height];
    let (third, edge) = (l / 3.0, 0.04 * chuck.diameter);
    // Il profilo: quote X delle sezioni con la cima prima e dopo; `true` è la faccia di presa.
    let mut profile: Vec<Section> = vec![];
    if r + l <= chuck.diameter / 2.0 {
        profile.push((r, true, lo, s0));
        step(&mut profile, r + third, s0, s1);
        step(&mut profile, r + 2.0 * third, s1, s2);
        step(&mut profile, r + l, s2, lo);
    } else {
        // Il gradino alto comincia alla barra. La barra entra al più 20 mm sotto `face`: il gradino basso (0,44) le sta sotto.
        // shortcut: con griffe alte meno di 36 mm la barra lo attraversa, solo a vista; abbassarlo se arriva una macchina così.
        let out = (chuck.diameter / 2.0).max(r + third);
        let inner = out - l;
        // La faccia ad arco arretra ai lati: sotto `edge` di gradino libero si parte direttamente dalla presa.
        let low = r * (0.5 * w / r).min(1.0).asin().min(std::f64::consts::FRAC_PI_4).cos() - inner > edge;
        if low { profile.push((inner, false, lo, s2)); }
        profile.push((r, true, if low { s2 } else { lo }, s0));
        let mid = out - r - third > edge;
        step(&mut profile, r + third, s0, if mid { s1 } else { lo });
        if mid { step(&mut profile, out, s1, lo); }
    }
    around(chuck.jaws, &body(chuck.jaws, r, w / 2.0, lo, profile))
}

/// Griffe tenere: un blocco pieno con la pianta e l'arco di presa di quelle a gradini, che non esce dall'autocentrante.
/// `stop`: quota della battuta su cui poggia il fondo della barra; sotto, la griffa stringe di 3 mm sul raggio.
pub fn soft(chuck: Chuck, r: f64, face: f64, stop: Option<f64>) -> Vec<Model> {
    let lo = face - chuck.height;
    let (l, w) = size(chuck);
    let mut profile: Vec<Section> = vec![];
    // Sotto Ø6 il risalto si riduce, altrimenti arriverebbe all'asse.
    if let Some(z) = stop { profile.push(((r - 3.0).max(r / 2.0), true, lo, z)); }
    profile.push((r, true, stop.unwrap_or(lo), face));
    step(&mut profile, (r + l).min((chuck.diameter / 2.0).max(r + l / 3.0)), face, lo);
    around(chuck.jaws, &body(chuck.jaws, r, w / 2.0, lo, profile))
}

/// Lunghezza e larghezza di una griffa. Sui grandi diametri non crescono più con l'autocentrante.
fn size(chuck: Chuck) -> (f64, f64) { ((0.3 * chuck.diameter).min(135.0), (0.16 * chuck.diameter).min(80.0)) }

/// La griffa ripetuta attorno all'asse, la prima in alto.
fn around(n: u32, tris: &[Tri]) -> Vec<Model> {
    (0..n).map(|k| jaw_model(k, turned(tris, 90.0 + 360.0 * f64::from(k) / f64::from(n)))).collect()
}

/// Sezione di una griffa: quota X, se è ad arco (la presa, preceduta dalla battuta se c'è), cima subito prima e subito dopo.
type Section = (f64, bool, f64, f64);

/// Fine di un gradino a quota `x`, dalla cima `z` a `next`, con lo spigolo smussato.
fn step(profile: &mut Vec<Section>, x: f64, z: f64, next: f64) {
    const BEVEL: f64 = 1.5;
    profile.extend([(x - BEVEL, false, z, z), (x, false, z - BEVEL, next)]);
}

/// Il corpo di una griffa (X sul raggio, Y di traverso) in un guscio solo: file di punti di traverso, una per sezione, tutte
/// con lo stesso numero di punti, e pareti spezzate alle quote delle cime. Così le facce combaciano lato per lato e non
/// restano righe di giunta. I gradini più bassi del primo hanno al centro una vite incassata, se ci sta.
fn body(n: u32, r: f64, half: f64, lo: f64, mut profile: Vec<Section>) -> Vec<Tri> {
    const CHORDS: i32 = 8;
    let sector = std::f64::consts::PI / f64::from(n);
    let gap = 0.5f64.min(0.2 * r);
    // Mezza larghezza alla quota x: con tre griffe o più resta nel suo settore, altrimenti al centro si toccherebbero.
    let width = |x: f64| if n < 3 { half } else { half.min(x * sector.tan() - gap / sector.cos()) };
    // Faccia di presa: arco fino a 45° per parte (oltre abbraccerebbe la barra), poi dritta. Le corde toccano la barra a metà.
    let wedge = if n < 3 { sector } else { sector - (gap / r).asin() };
    let arc = (half / r).min(1.0).asin().min(wedge).min(std::f64::consts::FRAC_PI_4);
    let outer = r / (arc / f64::from(CHORDS)).cos();
    let mut front: Vec<[f64; 2]> = (0..=CHORDS).map(|i| { let (s, c) = (arc * f64::from(2 * i - CHORDS) / f64::from(CHORDS)).sin_cos(); [outer * c, outer * s] }).collect();
    let [x, y] = front[CHORDS as usize];
    if width(x) > y + 1e-6 { front.insert(0, [x, -width(x)]); front.push([x, width(x)]); }
    let (last, side) = (front.len() - 1, width(x).max(y));
    // Una sezione in più dove il cuneo arriva a tutta larghezza, se cade dentro la griffa; mai fra la battuta e la presa.
    let full = (half + gap / sector.cos()) / sector.tan();
    let start = if profile[0].1 { x } else { profile[0].0 };
    if n > 2 && full > start + 1e-3 && profile.iter().all(|s| (s.0 - full).abs() > 1e-3) {
        let i = profile.iter().position(|s| s.0 > full).unwrap_or(profile.len()).max(1).max(profile.iter().take_while(|s| s.1).count());
        if let (a, Some(b)) = (profile[i - 1], profile.get(i)) {
            let z = a.3 + (b.2 - a.3) * ((full - a.0) / (b.0 - a.0)).max(0.0);
            profile.insert(i, (full, false, z, z));
        }
    }
    let grip = profile.iter().rposition(|s| s.1).unwrap_or(0);
    // La battuta è lo stesso arco più vicino all'asse: in scala resta nel suo settore.
    let rows: Vec<Vec<[f64; 2]>> = profile.iter().enumerate().map(|(i, s)| if s.1 { let k = s.0 / r; front.iter().map(|q| q.map(|v| v * k)).collect() } else {
        front.iter().map(|q| [if i < grip { q[0].min(s.0) } else { q[0].max(s.0) }, q[1] / side * width(s.0)]).collect()
    }).collect();
    let mut levels: Vec<f64> = profile.iter().flat_map(|s| [s.2, s.3]).chain([lo]).collect();
    levels.sort_by(f64::total_cmp);
    levels.dedup();

    let mut out = Vec::new();
    let quad = |out: &mut Vec<Tri>, a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3]| {
        out.extend([[a, b, c], [a, c, d]].into_iter().filter(|t| t[0] != t[1] && t[1] != t[2] && t[2] != t[0]));
    };
    let up = |q: [f64; 2], z: f64| [q[0], q[1], z];
    let wall = |out: &mut Vec<Tri>, a: [f64; 2], b: [f64; 2], z0: f64, z1: f64| for w in levels.windows(2).filter(|w| w[0] >= z0 && w[1] <= z1) {
        quad(out, up(a, w[0]), up(b, w[0]), up(b, w[1]), up(a, w[1]));
    };
    // Alzate: verso l'asse quelle che salgono, verso fuori quelle che scendono.
    for (row, s) in rows.iter().zip(&profile) {
        for k in 0..last { if s.3 > s.2 { wall(&mut out, row[k + 1], row[k], s.2, s.3) } else { wall(&mut out, row[k], row[k + 1], s.3, s.2) } }
    }
    for (i, w) in rows.windows(2).enumerate() {
        let (a, b, za, zb) = (&w[0], &w[1], profile[i].3, profile[i + 1].2);
        for k in 0..last { quad(&mut out, up(a[k], lo), up(a[k + 1], lo), up(b[k + 1], lo), up(b[k], lo)); }
        // Fianchi: fino alla cima più bassa, poi il triangolo sotto lo smusso.
        let z = za.min(zb);
        wall(&mut out, a[0], b[0], lo, z);
        wall(&mut out, b[last], a[last], lo, z);
        if za != zb {
            let (p, q) = if za > zb { (a, za) } else { (b, zb) };
            out.extend([[up(a[0], z), up(b[0], z), up(p[0], q)], [up(b[last], z), up(a[last], z), up(p[last], q)]]);
        }
    }
    // Cime: un piano per gradino (anche su più sezioni), con la vite dove ci sta; il resto a strisce.
    let (hole, tall) = (0.4 * half, profile[grip].3);
    let mut i = 0;
    while i + 1 < rows.len() {
        let z = profile[i].3;
        let mut j = i + 1;
        while j + 1 < rows.len() && [profile[j].2, profile[j].3, profile[j + 1].2] == [z; 3] { j += 1; }
        let (x0, x1) = (rows[i][last / 2][0].max(rows[i][0][0]), rows[j][0][0]);
        let c = (x0 + x1) / 2.0;
        if profile[j].2 == z && z < tall && x1 - x0 > 2.2 * hole && width(c - hole) > 1.1 * hole {
            let rim: Vec<[f64; 3]> = rows[i..=j].iter().map(|r| r[0]).chain(rows[j][1..=last].iter().copied())
                .chain(rows[i..j].iter().rev().map(|r| r[last])).chain(rows[i][1..last].iter().rev().copied()).map(|q| up(q, z)).collect();
            screw(&mut out, &rim, [c, 0.0], hole, 0.36 * (z - lo));
        } else {
            for m in i..j { for k in 0..last {
                let (a, b) = (&rows[m], &rows[m + 1]);
                quad(&mut out, up(a[k], z), up(b[k], profile[m + 1].2), up(b[k + 1], profile[m + 1].2), up(a[k + 1], z));
            } }
        }
        i = j;
    }
    out
}

/// Vite a brugola incassata nel piano di contorno `rim`: lamatura di raggio `r` profonda `depth`, testa più bassa del piano,
/// esagono scavato. Contorni successivi cuciti uno all'altro, così il guscio resta chiuso.
fn screw(out: &mut Vec<Tri>, rim: &[[f64; 3]], c: [f64; 2], r: f64, depth: f64) {
    let z = rim[0][2];
    let ring = |n: u32, r: f64, d: f64| (0..n).map(|i| { let (s, k) = (std::f64::consts::TAU * f64::from(i) / f64::from(n)).sin_cos(); [c[0] + r * k, c[1] + r * s, z - d] }).collect::<Vec<_>>();
    let mut from = rim.to_vec();
    for (n, k, d) in [(32, 1.0, 0.0), (32, 1.0, 1.0), (32, 0.84, 1.0), (32, 0.84, 0.25), (6, 0.45, 0.25), (6, 0.45, 0.75)] {
        let to = ring(n, k * r, d * depth);
        stitch(out, &from, &to, c);
        from = to;
    }
    out.extend((2..from.len()).map(|i| [from[0], from[i - 1], from[i]]));
}

/// Striscia fra due contorni antiorari attorno a `c`, quello di fuori e quello di dentro (o quello sotto).
fn stitch(out: &mut Vec<Tri>, a: &[[f64; 3]], b: &[[f64; 3]], c: [f64; 2]) {
    let angle = |q: &[f64; 3]| (q[1] - c[1]).atan2(q[0] - c[0]);
    // Dal punto con l'angolo minore, e in fondo di nuovo il primo un giro dopo.
    let open = |p: &[[f64; 3]]| {
        let i = (0..p.len()).min_by(|i, j| angle(&p[*i]).total_cmp(&angle(&p[*j]))).unwrap_or(0);
        let mut v: Vec<([f64; 3], f64)> = p[i..].iter().chain(&p[..i]).map(|q| (*q, angle(q))).collect();
        v.push((v[0].0, v[0].1 + std::f64::consts::TAU));
        v
    };
    let (a, b) = (open(a), open(b));
    let (mut i, mut j) = (0, 0);
    while i + 1 < a.len() || j + 1 < b.len() {
        // Avanza il lato che ha la mezzeria prima: ogni punto resta collegato a quelli che vede.
        if j + 1 == b.len() || i + 1 < a.len() && a[i].1 + a[i + 1].1 <= b[j].1 + b[j + 1].1 { out.push([a[i].0, a[i + 1].0, b[j].0]); i += 1; }
        else { out.push([a[i].0, b[j + 1].0, b[j].0]); j += 1; }
    }
}

/// Le griffe importate: il modello già nel sistema del pezzo, ripetuto `n` volte attorno all'asse se è una griffa sola.
pub fn from_model(m: &Model, n: u32) -> Vec<Model> {
    let map = point_mapper(m.transform);
    let p = &m.mesh.positions;
    let tris: Vec<[[f64; 3]; 3]> = triangles(&m.mesh).map(|t| t.map(|i| map([0, 1, 2].map(|k| f64::from(p[i * 3 + k]))))).collect();
    let (lo, hi) = tris.iter().flatten().fold(([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]), |(lo, hi), q| ([lo[0].min(q[0]), lo[1].min(q[1])], [hi[0].max(q[0]), hi[1].max(q[1])]));
    let whole = lo[0] < 0.0 && hi[0] > 0.0 && lo[1] < 0.0 && hi[1] > 0.0;
    let copies = if whole { 1 } else { n.max(1) };
    (0..copies).map(|k| jaw_model(k, turned(&tris, 360.0 * f64::from(k) / f64::from(copies)))).collect()
}

/// Anello spazzato girando: da `z0` a `z1`, fra i raggi `r0` e `r1` (mm, sistema del pezzo).
pub type Ring = (f64, f64, f64, f64);

/// Il solido che i triangoli spazzano girando attorno a Z, come anelli per tratti di Z: in ogni tratto dal raggio
/// minimo al massimo di chi lo copre. Tratti ordinati; dove non c'è nulla, nessun anello.
pub fn rings(tris: impl Iterator<Item = [[f64; 3]; 3]>) -> Vec<Ring> {
    let mut spans: Vec<Ring> = tris.map(|t| {
        let z = t.map(|q| q[2]);
        (z.iter().copied().fold(f64::INFINITY, f64::min), z.iter().copied().fold(f64::NEG_INFINITY, f64::max), axis_distance(t), t.iter().map(|q| q[0].hypot(q[1])).fold(0.0, f64::max))
    }).collect();
    // Si spezza alle quote dei triangoli; un triangolo piano in Z (una faccia di testa) non copre nessun tratto.
    let mut cuts: Vec<f64> = spans.iter().flat_map(|s| [s.0, s.1]).collect();
    cuts.sort_by(f64::total_cmp);
    cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    // Salendo, i triangoli già cominciati, con in cima il raggio minimo e il massimo; quelli finiti si tolgono quando ci arrivano.
    // I raggi non sono mai negativi: i loro bit sono in ordine.
    spans.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (mut next, mut near, mut far) = (0, BinaryHeap::new(), BinaryHeap::new());
    let mut out: Vec<Ring> = Vec::new();
    for w in cuts.windows(2) {
        let mid = (w[0] + w[1]) / 2.0;
        while let Some(s) = spans.get(next).filter(|s| s.0 <= mid) { near.push((Reverse(s.2.to_bits()), next)); far.push((s.3.to_bits(), next)); next += 1; }
        while near.peek().is_some_and(|t| spans[t.1].1 < mid) { near.pop(); }
        while far.peek().is_some_and(|t| spans[t.1].1 < mid) { far.pop(); }
        let (Some(&(_, a)), Some(&(_, b))) = (near.peek(), far.peek()) else { continue };
        let (r0, r1) = (spans[a].2, spans[b].3);
        match out.last_mut() { Some(last) if last.1 == w[0] && last.2 == r0 && last.3 == r1 => last.1 = w[1], _ => out.push((w[0], w[1], r0, r1)) }
    }
    out
}

/// Distanza dall'asse Z del triangolo proiettato sul piano XY: 0 se lo copre.
pub fn axis_distance(t: [[f64; 3]; 3]) -> f64 {
    let p = t.map(|q| [q[0], q[1]]);
    let side = |a: [f64; 2], b: [f64; 2]| (b[0] - a[0]) * (-a[1]) - (b[1] - a[1]) * (-a[0]);
    let s = [side(p[0], p[1]), side(p[1], p[2]), side(p[2], p[0])];
    // Una parete verticale proiettata è un segmento: se è radiale i tre segni sono zero, ma non copre l'asse.
    if s.iter().sum::<f64>().abs() > 1e-9 && (s.iter().all(|v| *v >= 0.0) || s.iter().all(|v| *v <= 0.0)) { return 0.0; }
    (0..3).map(|i| {
        let (a, b) = (p[i], p[(i + 1) % 3]);
        let d = [b[0] - a[0], b[1] - a[1]];
        let l = d[0] * d[0] + d[1] * d[1];
        let k = if l > 0.0 { (-(a[0] * d[0] + a[1] * d[1]) / l).clamp(0.0, 1.0) } else { 0.0 };
        (a[0] + d[0] * k).hypot(a[1] + d[1] * k)
    }).fold(f64::INFINITY, f64::min)
}

/// La regione (x sul raggio, z) spazzata dall'utensile, convessa, entra negli anelli? Un millesimo di gioco: toccare
/// non è urtare.
pub fn region_hits(region: &[[f64; 2]], rings: &[Ring]) -> bool {
    const EPS: f64 = 1e-3;
    rings.iter().any(|&(z0, z1, r0, r1)| {
        let Some((a, b)) = x_span_in_slab(region, z0 + EPS, z1 - EPS) else { return false };
        // Oltre l'asse (x < 0) è lo stesso raggio dall'altra parte.
        let (lo, hi) = if b <= 0.0 { (-b, -a) } else if a < 0.0 { (0.0, b.max(-a)) } else { (a, b) };
        lo < r1 - EPS && hi > r0 + EPS
    })
}

/// Le x del poligono convesso fra le quote z0 e z1 (lati compresi), se ci entra.
fn x_span_in_slab(poly: &[[f64; 2]], z0: f64, z1: f64) -> Option<(f64, f64)> {
    if poly.is_empty() || z1 < z0 { return None; }
    let (mut lo, mut hi) = (f64::INFINITY, f64::NEG_INFINITY);
    let mut take = |x: f64| { lo = lo.min(x); hi = hi.max(x); };
    for i in 0..poly.len() {
        let (a, b) = (poly[i], poly[(i + 1) % poly.len()]);
        if (z0..=z1).contains(&a[1]) { take(a[0]); }
        // Dove il lato attraversa le due quote.
        for z in [z0, z1] {
            if (a[1] - z) * (b[1] - z) < 0.0 { take(a[0] + (b[0] - a[0]) * (z - a[1]) / (b[1] - a[1])); }
        }
    }
    (lo <= hi).then_some((lo, hi))
}

/// Triangoli degli anelli, con `n` lati per giro (per il controllo degli urti della macchina).
pub fn ring_tris(rings: &[Ring], n: usize) -> Vec<[[f64; 3]; 3]> {
    let at = |r: f64, k: usize, z: f64| { let a = std::f64::consts::TAU * k as f64 / n as f64; [r * a.cos(), r * a.sin(), z] };
    let mut out = Vec::new();
    for &(z0, z1, r0, r1) in rings {
        for k in 0..n {
            let quad = |a: [f64; 3], b: [f64; 3], c: [f64; 3], d: [f64; 3], out: &mut Vec<[[f64; 3]; 3]>| { out.push([a, b, c]); out.push([a, c, d]); };
            quad(at(r1, k, z0), at(r1, k + 1, z0), at(r1, k + 1, z1), at(r1, k, z1), &mut out);
            quad(at(r0, k, z0), at(r0, k, z1), at(r0, k + 1, z1), at(r0, k + 1, z0), &mut out);
            quad(at(r0, k, z0), at(r0, k + 1, z0), at(r1, k + 1, z0), at(r1, k, z0), &mut out);
            quad(at(r0, k, z1), at(r1, k, z1), at(r1, k + 1, z1), at(r0, k + 1, z1), &mut out);
        }
    }
    out
}

/// Triangoli dei modelli, nel sistema del pezzo.
pub fn model_tris(models: &[Model]) -> impl Iterator<Item = [[f64; 3]; 3]> + '_ {
    models.iter().flat_map(|m| {
        let map = point_mapper(m.transform);
        triangles(&m.mesh).map(move |t| t.map(|i| map([0, 1, 2].map(|k| f64::from(m.mesh.positions[i * 3 + k])))))
    })
}

fn jaw_model(k: u32, tris: Vec<[[f64; 3]; 3]>) -> Model {
    let positions = tris.iter().flatten().flat_map(|q| q.map(|v| v as f32)).collect();
    Model { id: format!("griffa-{k}"), name: format!("griffa {}", k + 1), role: ModelRole::Fixture, format: "STL".into(), units: "mm".into(),
        mesh: Mesh { positions, indices: None, normals: None, slack: None }, visible: true, transparent: false, transform: ModelTransform::default(), shape: None }
}

fn triangles(m: &Mesh) -> impl Iterator<Item = [usize; 3]> + '_ {
    let n = m.indices.as_ref().map_or(m.positions.len() / 3, Vec::len) / 3;
    (0..n).map(move |t| m.indices.as_ref().map_or([t * 3, t * 3 + 1, t * 3 + 2], |ix| [0, 1, 2].map(|k| ix[t * 3 + k] as usize)))
}

/// Triangoli girati attorno a Z di `deg` gradi.
fn turned(tris: &[[[f64; 3]; 3]], deg: f64) -> Vec<[[f64; 3]; 3]> {
    let (s, c) = deg.to_radians().sin_cos();
    tris.iter().map(|t| t.map(|[x, y, z]| [x * c - y * s, x * s + y * c, z])).collect()
}

/// Prisma sulla pianta convessa `plan` (antioraria vista da +Z) fra le quote `z0` e `z1`.
#[cfg(test)]
fn prism(out: &mut Vec<Tri>, plan: &[[f64; 2]], z0: f64, z1: f64) {
    let p = |i: usize, z: f64| { let q = plan[i % plan.len()]; [q[0], q[1], z] };
    for i in 0..plan.len() {
        out.extend([[p(i, z0), p(i + 1, z0), p(i + 1, z1)], [p(i, z0), p(i + 1, z1), p(i, z1)]]);
        if i > 1 { out.extend([[p(0, z1), p(i - 1, z1), p(i, z1)], [p(0, z0), p(i, z0), p(i - 1, z0)]]); }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Tre griffe che toccano il Ø60 e arrivano alla faccia; il profilo spazzato va da 30 al raggio esterno.
    #[test]
    fn standard_jaws_close_on_the_bar() {
        let chuck = Chuck { jaws: 3, diameter: 250.0, height: 50.0 };
        let jaws = standard(chuck, 30.0, -70.0);
        assert_eq!(jaws.len(), 3);
        // La prima griffa sta in alto.
        assert!(jaws[0].mesh.positions.chunks(3).all(|q| q[1] > 0.0));
        let env = rings(model_tris(&jaws));
        assert_eq!((env.first().unwrap().0, env.last().unwrap().1), (-120.0, -70.0));
        // L'anello parte dalla faccia di presa; verso la faccia delle griffe il gradino più alto è un terzo della lunghezza.
        assert!(env.iter().all(|r| (r.2 - 30.0).abs() < 1e-3));
        assert!(env.last().unwrap().3 < env[0].3);
        // Utensile (quadrato di 4 mm) davanti alla faccia: libero; dentro le griffe a raggio 50: urto; nel foro (r < 30)
        // in mezzo alle griffe: libero, come un bareno.
        let tool = |x: f64, z: f64| [[x, z], [x + 4.0, z], [x + 4.0, z + 4.0], [x, z + 4.0]];
        assert!(!region_hits(&tool(50.0, -70.0), &env));
        assert!(region_hits(&tool(50.0, -90.0), &env));
        assert!(!region_hits(&tool(10.0, -100.0), &env));
        // Sopra i due gradini bassi (cime a -84 e -98) si passa, dentro no.
        for (x, over, inside) in [(70.0, -82.0, -92.0), (90.0, -92.0, -110.0)] {
            assert!(!region_hits(&tool(x, over), &env) && region_hits(&tool(x, inside), &env), "{x}: {env:?}");
        }
        assert!(region_hits(&tool(-60.0, -90.0), &env));
        assert!(!ring_tris(&env, 16).is_empty());
    }

    /// Guscio chiuso, con le normali in fuori.
    fn closed(tris: &[Tri], what: &str) {
        let id = |q: [f64; 3]| q.map(f64::to_bits);
        let mut sides = std::collections::HashMap::new();
        for t in tris { for k in 0..3 { *sides.entry((id(t[k]), id(t[(k + 1) % 3]))).or_insert(0) += 1; } }
        assert!(sides.iter().all(|(&(a, b), &c)| c == 1 && sides.get(&(b, a)) == Some(&1)), "{what}: guscio aperto");
        let vol: f64 = tris.iter().map(|[a, b, c]| (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6.0).sum();
        assert!(vol > 0.0, "{what}: {vol}");
    }

    /// Con 2–8 griffe, dalla barra minuscola a quella più grande dell'autocentrante: gusci chiusi con le normali in fuori,
    /// ogni griffa nel suo settore, presa sul raggio giusto e altezze esatte.
    #[test]
    fn standard_jaws_are_solid_and_apart() {
        for n in 2..=8 {
            for r in [0.3, 5.0, 10.0, 20.0, 30.0, 60.0, 125.0] {
                let jaws = standard(Chuck { jaws: n, diameter: 250.0, height: 50.0 }, r, 0.0);
                let tris: Vec<Tri> = model_tris(&jaws[..1]).collect();
                closed(&tris, &format!("{n} griffe, r {r}"));
                let sector = std::f64::consts::PI / f64::from(n);
                // La prima griffa è attorno a +Y: l'angolo da lì sta sotto mezzo settore.
                assert!(tris.iter().flatten().all(|q| q[0].abs().atan2(q[1]) < sector), "{n} griffe, r {r}: fuori settore");
                // La presa è il gradino più alto; quelli rovesciati sotto la barra restano sotto i 20 mm che lei occupa.
                let env = rings(tris.iter().copied());
                assert!((env.last().unwrap().2 - r).abs() < 1e-3, "{n} griffe, r {r}: {env:?}");
                assert!(env.iter().all(|e| e.2 > r - 1e-3 || e.1 < -20.0), "{n} griffe, r {r}: {env:?}");
                assert_eq!((env[0].0, env[env.len() - 1].1), (-50.0, 0.0));
                // Larghezza piena in fondo: con due griffe nessun taglio, con più griffe il cuneo è solo in punta.
                let wide = tris.iter().flatten().map(|q| q[0].abs()).fold(0.0, f64::max);
                assert!((wide - 20.0).abs() < 0.1, "{n} griffe, r {r}: {wide}");
            }
        }
    }

    /// Griffe tenere, con e senza battuta, dalla barra minuscola a quella più grande dell'autocentrante: gli stessi gusci
    /// chiusi nel loro settore, presa a `r` nella sede e 3 mm in meno sotto.
    #[test]
    fn soft_jaws_are_solid_with_a_seat() {
        for n in 2..=8 {
            for r in [0.3, 5.0, 10.0, 20.0, 30.0, 48.0, 60.0, 125.0] {
                for stop in [None, Some(-12.5)] {
                    let what = format!("{n} griffe, r {r}, battuta {stop:?}");
                    let jaws = soft(Chuck { jaws: n, diameter: 250.0, height: 50.0 }, r, 0.0, stop);
                    assert_eq!(jaws.len(), n as usize);
                    let tris: Vec<Tri> = model_tris(&jaws[..1]).collect();
                    closed(&tris, &what);
                    let sector = std::f64::consts::PI / f64::from(n);
                    assert!(tris.iter().flatten().all(|q| q[0].abs().atan2(q[1]) < sector), "{what}: fuori settore");
                    let env = rings(tris.iter().copied());
                    assert_eq!((env[0].0, env[env.len() - 1].1), (-50.0, 0.0), "{what}");
                    for e in &env {
                        let want = if stop.is_some_and(|z| e.1 <= z) { (r - 3.0).max(r / 2.0) } else { r };
                        assert!((e.2 - want).abs() < 1e-3 && e.3 < (r + 25.0).max(125.0) + 2.5, "{what}: {env:?}");
                    }
                    assert!(stop.is_none_or(|z| env.iter().any(|e| e.1 == z)), "{what}: {env:?}");
                }
            }
        }
    }

    /// Tornio verticale Ø800 che prende Ø500: le griffe non escono dalla piattaforma.
    #[test]
    fn big_chuck_jaws_stay_on_it() {
        let env = rings(model_tris(&standard(Chuck { jaws: 4, diameter: 800.0, height: 100.0 }, 250.0, 0.0)));
        assert!(env.iter().all(|r| r.3 < 400.0), "{env:?}");
    }

    /// Autocentrante Ø250 con barra Ø200: griffe rovesciate, che restano sull'autocentrante; alla Ø100 sono ancora dritte.
    #[test]
    fn big_bar_turns_the_jaws_around() {
        let env = |d: f64| rings(model_tris(&standard(Chuck { jaws: 3, diameter: 250.0, height: 50.0 }, d / 2.0, 0.0)));
        let reach = |e: &[Ring]| (e.iter().map(|r| r.2).fold(f64::INFINITY, f64::min), e.iter().map(|r| r.3).fold(0.0, f64::max));
        let (lo, hi) = reach(&env(200.0));
        assert!((lo - 50.0).abs() < 1e-3 && hi < 127.0, "{lo} {hi}");
        let (lo, hi) = reach(&env(100.0));
        assert!((lo - 50.0).abs() < 1e-3 && hi < 127.0, "{lo} {hi}");
        assert!(env(100.0).last().unwrap().3 < 80.0 && env(200.0).last().unwrap().2 > 99.0);
    }

    /// Gli stessi anelli del conto diretto, ogni tratto con tutti i triangoli: griffe e triangoli a caso, anche piatti in Z.
    #[test]
    fn rings_match_the_direct_count() {
        let direct = |tris: &[Tri]| {
            let z = |t: &Tri, f: fn(f64, f64) -> f64| t.iter().map(|q| q[2]).reduce(f).unwrap();
            let mut cuts: Vec<f64> = tris.iter().flat_map(|t| [z(t, f64::min), z(t, f64::max)]).collect();
            cuts.sort_by(f64::total_cmp);
            cuts.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
            let mut out: Vec<Ring> = vec![];
            for w in cuts.windows(2) {
                let mid = (w[0] + w[1]) / 2.0;
                let over: Vec<&Tri> = tris.iter().filter(|t| z(t, f64::min) <= mid && mid <= z(t, f64::max)).collect();
                if over.is_empty() { continue; }
                let (r0, r1) = (over.iter().map(|t| axis_distance(**t)).fold(f64::INFINITY, f64::min), over.iter().flat_map(|t| t.iter()).map(|q| q[0].hypot(q[1])).fold(0.0, f64::max));
                match out.last_mut() { Some(l) if l.1 == w[0] && l.2 == r0 && l.3 == r1 => l.1 = w[1], _ => out.push((w[0], w[1], r0, r1)) }
            }
            out
        };
        let mut seed = 1u32;
        let mut any = |k: f64| { seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); f64::from(seed >> 8) / f64::from(1 << 24) * k };
        for n in 0..60 {
            // Quote a passi di 2 mm in metà delle prove: tante uguali; e due gruppi lontani, con un vuoto in mezzo.
            let tris: Vec<Tri> = (0..80).map(|i| { let up = if i % 2 == 0 { 0.0 } else { 90.0 }; [0; 3].map(|_| { let z = any(60.0); [any(100.0) - 50.0, any(100.0) - 50.0, up + if n % 2 == 0 { z } else { (z / 2.0).round() * 2.0 }] }) }).collect();
            assert_eq!(rings(tris.iter().copied()), direct(&tris), "{n}");
        }
        let jaws: Vec<Tri> = model_tris(&standard(Chuck { jaws: 3, diameter: 250.0, height: 50.0 }, 30.0, -70.0)).collect();
        assert_eq!(rings(jaws.iter().copied()), direct(&jaws));
        assert!(rings(std::iter::empty()).is_empty());
    }

    /// Una griffa importata si ripete; un set che circonda l'asse no.
    #[test]
    fn imported_jaw_copies() {
        let mut one = Vec::new();
        prism(&mut one, &[[20.0, -10.0], [60.0, -10.0], [60.0, 10.0], [20.0, 10.0]], -40.0, 0.0);
        let mesh = |t: &[[[f64; 3]; 3]]| Mesh { positions: t.iter().flatten().flat_map(|q| q.map(|v| v as f32)).collect(), indices: None, normals: None, slack: None };
        let mut m = jaw_model(0, vec![]);
        m.mesh = mesh(&one);
        assert_eq!(from_model(&m, 3).len(), 3);
        let mut set = one.clone();
        set.extend(turned(&one, 180.0));
        m.mesh = mesh(&set);
        assert_eq!(from_model(&m, 3).len(), 1);
    }
}
