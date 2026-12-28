//! Collisioni fra mesh rigide: un albero di scatole allineate (BVH) per mesh e la prova triangolo-triangolo con gli
//! assi separatori. Due triangoli si toccano se ognuno attraversa il piano dell'altro di più di `eps`: facce che
//! strisciano l'una sull'altra (guide, appoggi) non contano.

use crate::Vec3;
use crate::package::Xf;

pub type Tri = [Vec3; 3];
type Aabb = (Vec3, Vec3);

#[derive(Clone, Copy, Debug)]
struct Node { lo: Vec3, hi: Vec3, leaf: bool, a: u32, b: u32 }

/// Triangoli in un albero di scatole: foglie di pochi triangoli, figli divisi a metà lungo l'asse più lungo.
#[derive(Clone, Debug, Default)]
pub struct Bvh { tris: Vec<Tri>, nodes: Vec<Node> }

const LEAF: usize = 8;

fn bounds(tris: &[Tri]) -> Aabb {
    let mut lo = [f64::INFINITY; 3];
    let mut hi = [f64::NEG_INFINITY; 3];
    for t in tris { for p in t { for k in 0..3 { lo[k] = lo[k].min(p[k]); hi[k] = hi[k].max(p[k]); } } }
    (lo, hi)
}

impl Bvh {
    pub fn new(mut tris: Vec<Tri>) -> Bvh {
        let mut nodes = Vec::new();
        if !tris.is_empty() { let n = tris.len(); build(&mut tris, 0, n, &mut nodes); }
        Bvh { tris, nodes }
    }
    /// Dai triangoli di una mesh di ToolMotion, ogni punto passato per `map`.
    pub fn from_mesh(m: &crate::models::Mesh, map: &dyn Fn(Vec3) -> Vec3) -> Bvh {
        let p = |i: u32| map([0, 1, 2].map(|k| f64::from(m.positions[i as usize * 3 + k])));
        let n = (m.positions.len() / 3) as u32;
        let idx = m.indices.clone().unwrap_or_else(|| (0..n).collect());
        Bvh::new(idx.chunks_exact(3).map(|t| [p(t[0]), p(t[1]), p(t[2])]).collect())
    }
    pub fn is_empty(&self) -> bool { self.tris.is_empty() }
    pub fn bounds(&self) -> Option<(Vec3, Vec3)> { self.nodes.first().map(|n| (n.lo, n.hi)) }
    /// `b` (portato qui da `b_in_a`) sta tutto dentro questo solido, senza toccarne le facce? È il caso che `hits` non vede.
    /// shortcut: si guardano 16 suoi punti, e il solido deve essere chiuso.
    pub fn holds(&self, b: &Bvh, b_in_a: &Xf) -> bool {
        !b.is_empty() && b.tris.iter().step_by(b.tris.len().div_ceil(16)).all(|t| self.encloses(b_in_a.apply(t[0])))
    }
    /// Il solido può toccare il corpo convesso di triangoli `hull` (normali in fuori)? Falso solo se è certo: ogni faccia di
    /// qui sta tutta fuori da un piano del convesso, e il convesso non sta dentro il solido. Vale anche per un pezzo staccato
    /// che starebbe tutto nel convesso.
    pub fn may_meet_convex(&self, hull: &[Tri]) -> bool {
        // Margine, mm: gli arrotondamenti dei vertici non devono far scartare un contatto.
        const SLACK: f64 = 1e-4;
        let Some(first) = hull.first().filter(|_| !self.is_empty()) else { return false };
        let planes: Vec<(Vec3, f64)> = hull.iter().map(|t| { let n = cross(sub(t[1], t[0]), sub(t[2], t[0])); (n, dot(n, t[0]) + SLACK * dot(n, n).sqrt()) }).collect();
        // Anche i lati del riquadro sono piani che separano: scartano subito quasi tutto.
        let near = bounds(hull);
        let mut stack = vec![0u32];
        while let Some(i) = stack.pop() {
            let n = &self.nodes[i as usize];
            // L'angolo della scatola più indietro lungo la normale: se è fuori lui, lo è tutta.
            let out = |(p, d): &(Vec3, f64)| (0..3).map(|k| p[k] * if p[k] > 0.0 { n.lo[k] } else { n.hi[k] }).sum::<f64>() > *d;
            if !boxes_meet((n.lo, n.hi), near, 0.0) || planes.iter().any(out) { continue; }
            if !n.leaf { stack.extend([n.a, n.b]); continue; }
            if self.tris[n.a as usize..n.b as usize].iter().any(|t| !planes.iter().any(|(p, d)| t.iter().all(|v| dot(*p, *v) > *d))) { return true; }
        }
        // Nessuna faccia lo attraversa: è tutto dentro o tutto fuori. Due vertici, se i raggi del primo passano per uno spigolo.
        self.encloses(first[0]) || self.encloses(first[1])
    }
    /// Il punto è dentro? Un raggio storto conta le facce da cui esce meno quelle in cui entra: vale anche per solidi
    /// che si sovrappongono o con tutte le facce rovesciate, purché chiusi. Se passa per uno spigolo se ne prova un altro.
    pub fn encloses(&self, p: Vec3) -> bool {
        const RAYS: [Vec3; 5] = [[0.5377, 0.2193, 0.8141], [-0.3719, 0.6827, 0.6289], [0.7213, -0.5531, 0.4169], [-0.6173, -0.4327, -0.6571], [0.1931, 0.8317, -0.5207]];
        self.bounds().is_some_and(|b| boxes_meet(b, (p, p), 0.0)) && RAYS.iter().find_map(|d| self.winding(p, *d)).is_some_and(|n| n != 0)
    }
    /// Facce da cui il raggio esce meno quelle in cui entra; `None` se passa troppo vicino a uno spigolo per dirlo.
    fn winding(&self, p: Vec3, d: Vec3) -> Option<i32> {
        // Margine delle scatole (mm) e degli spigoli (frazione del triangolo), sopra l'arrotondamento.
        const PAD: f64 = 1e-6;
        const EDGE: f64 = 1e-7;
        let (mut sum, mut stack) = (0, vec![0u32]);
        while let Some(i) = stack.pop() {
            let n = self.nodes[i as usize];
            let (mut from, mut to) = (0.0f64, f64::INFINITY);
            for k in 0..3 {
                let (a, b) = ((n.lo[k] - PAD - p[k]) / d[k], (n.hi[k] + PAD - p[k]) / d[k]);
                (from, to) = (from.max(a.min(b)), to.min(a.max(b)));
            }
            if from > to { continue; }
            if !n.leaf { stack.extend([n.a, n.b]); continue; }
            for t in &self.tris[n.a as usize..n.b as usize] {
                let (e1, e2, s) = (sub(t[1], t[0]), sub(t[2], t[0]), sub(p, t[0]));
                let (h, q) = (cross(d, e2), cross(s, e1));
                let det = dot(e1, h);
                if det == 0.0 { continue; }
                let (u, v) = (dot(s, h) / det, dot(d, q) / det);
                let inner = u.min(v).min(1.0 - u - v);
                if inner < -EDGE || dot(e2, q) / det <= 0.0 { continue; }
                if inner < EDGE { return None; }
                sum += if det > 0.0 { -1 } else { 1 };
            }
        }
        Some(sum)
    }
    /// Distanza di `p` dalla faccia più vicina; infinita senza facce.
    pub fn distance(&self, p: Vec3) -> f64 {
        let gap = |i: u32| { let n = &self.nodes[i as usize]; (0..3).map(|k| (n.lo[k] - p[k]).max(p[k] - n.hi[k]).max(0.0).powi(2)).sum::<f64>() };
        let mut best = f64::INFINITY;
        let mut stack = if self.is_empty() { vec![] } else { vec![(0u32, gap(0))] };
        while let Some((i, near)) = stack.pop() {
            if near >= best { continue; }
            let n = self.nodes[i as usize];
            if n.leaf { best = self.tris[n.a as usize..n.b as usize].iter().map(|t| gap_to(p, t)).fold(best, f64::min); continue; }
            // Il figlio più vicino si guarda per primo: quasi sempre scarta l'altro.
            let mut pair = [(n.a, gap(n.a)), (n.b, gap(n.b))];
            if pair[0].1 < pair[1].1 { pair.swap(0, 1); }
            stack.extend(pair);
        }
        best.sqrt()
    }
}

/// Quadrato della distanza di `p` dal triangolo: dal suo piano se ci cade dentro, altrimenti dal lato più vicino.
fn gap_to(p: Vec3, t: &Tri) -> f64 {
    let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
    let sides = [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    if dot(n, n) > 0.0 && sides.iter().all(|(a, b)| dot(cross(sub(*b, *a), sub(p, *a)), n) >= 0.0) { return dot(sub(p, t[0]), n).powi(2) / dot(n, n); }
    sides.iter().map(|(a, b)| {
        let (e, s) = (sub(*b, *a), sub(p, *a));
        let k = (dot(s, e) / dot(e, e).max(f64::MIN_POSITIVE)).clamp(0.0, 1.0);
        let r = [0, 1, 2].map(|i| s[i] - e[i] * k);
        dot(r, r)
    }).fold(f64::INFINITY, f64::min)
}

fn build(tris: &mut [Tri], start: usize, end: usize, nodes: &mut Vec<Node>) -> u32 {
    let (lo, hi) = bounds(&tris[start..end]);
    let at = nodes.len();
    nodes.push(Node { lo, hi, leaf: true, a: start as u32, b: end as u32 });
    if end - start <= LEAF { return at as u32; }
    let centre = |t: &Tri, k: usize| t[0][k] + t[1][k] + t[2][k];
    let k = (0..3).max_by(|&i, &j| (hi[i] - lo[i]).total_cmp(&(hi[j] - lo[j]))).unwrap();
    let mid = (start + end) / 2;
    tris[start..end].select_nth_unstable_by(mid - start, |a, b| centre(a, k).total_cmp(&centre(b, k)));
    let left = build(tris, start, mid, nodes);
    let right = build(tris, mid, end, nodes);
    nodes[at] = Node { lo, hi, leaf: false, a: left, b: right };
    at as u32
}

/// La scatola `lo..hi` di un sistema portata in un altro da `x`: la scatola allineata che la contiene.
fn moved_box(x: &Xf, lo: Vec3, hi: Vec3) -> Aabb {
    let c = x.apply([0, 1, 2].map(|k| (lo[k] + hi[k]) / 2.0));
    let h = [0, 1, 2].map(|k| (hi[k] - lo[k]) / 2.0);
    let e = [0, 1, 2].map(|i| (0..3).map(|j| x.r[i][j].abs() * h[j]).sum::<f64>());
    ([0, 1, 2].map(|k| c[k] - e[k]), [0, 1, 2].map(|k| c[k] + e[k]))
}
/// Lo stesso criterio di `tri_tri` sugli assi delle scatole: chi si sovrappone per meno di `eps` è separato. Così le guide
/// appoggiate si scartano qui, senza guardarne i triangoli.
fn boxes_meet(a: Aabb, b: Aabb, eps: f64) -> bool { (0..3).all(|k| a.1[k] >= b.0[k] + eps && b.1[k] >= a.0[k] + eps) }
/// Il triangolo può toccare qualcosa nella scatola? La sua la incontra e il suo piano la attraversa: una faccia grande e
/// inclinata (il bancale a 45°) ha una scatola quasi tutta vuota.
fn may_touch(t: &Tri, b: Aabb, eps: f64) -> bool {
    if !boxes_meet(bounds(std::slice::from_ref(t)), b, eps) { return false; }
    let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
    let d: f64 = (0..3).map(|k| n[k] * ((b.0[k] + b.1[k]) / 2.0 - t[0][k])).sum();
    d.abs() + eps * dot(n, n).sqrt() <= (0..3).map(|k| n[k].abs() * (b.1[k] - b.0[k]) / 2.0).sum::<f64>()
}

/// `a` e `b` (portato nel sistema di `a` da `b_in_a`) si compenetrano?
/// shortcut: guarda solo le superfici, un corpo tutto dentro l'altro senza attraversarne una faccia non conta; basta
/// finché i campioni lungo i movimenti sono più fitti dello spessore delle parti.
pub fn hits(a: &Bvh, b: &Bvh, b_in_a: &Xf, eps: f64) -> bool {
    if a.is_empty() || b.is_empty() { return false; }
    let a_in_b = b_in_a.inverse();
    let mut stack = vec![(0u32, 0u32)];
    while let Some((ia, ib)) = stack.pop() {
        let (na, nb) = (a.nodes[ia as usize], b.nodes[ib as usize]);
        let (box_a, box_b) = ((na.lo, na.hi), moved_box(b_in_a, nb.lo, nb.hi));
        if !boxes_meet(box_a, box_b, eps) { continue; }
        let (tris_a, tris_b) = (|| &a.tris[na.a as usize..na.b as usize], || &b.tris[nb.a as usize..nb.b as usize]);
        // Una foglia che non arriva all'altro nodo chiude il ramo.
        if na.leaf && !tris_a().iter().any(|t| may_touch(t, box_b, eps)) { continue; }
        if nb.leaf && { let near = moved_box(&a_in_b, na.lo, na.hi); !tris_b().iter().any(|t| may_touch(t, near, eps)) } { continue; }
        match (na.leaf, nb.leaf) {
            (true, true) => {
                for tb in tris_b() {
                    let tb = tb.map(|p| b_in_a.apply(p));
                    if !may_touch(&tb, box_a, eps) { continue; }
                    let bb = bounds(std::slice::from_ref(&tb));
                    if tris_a().iter().any(|ta| may_touch(ta, bb, eps) && tri_tri(ta, &tb, eps)) { return true; }
                }
            }
            // Si scende nel nodo più grande (o in quello che non è foglia).
            (false, true) => { stack.push((na.a, ib)); stack.push((na.b, ib)); }
            (true, false) => { stack.push((ia, nb.a)); stack.push((ia, nb.b)); }
            (false, false) => {
                let size = |n: &Node| (0..3).map(|k| n.hi[k] - n.lo[k]).sum::<f64>();
                if size(&na) >= size(&nb) { stack.push((na.a, ib)); stack.push((na.b, ib)); } else { stack.push((ia, nb.a)); stack.push((ia, nb.b)); }
            }
        }
    }
    false
}

fn sub(a: Vec3, b: Vec3) -> Vec3 { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn cross(a: Vec3, b: Vec3) -> Vec3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn dot(a: Vec3, b: Vec3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }

/// Assi separatori: normali, prodotti degli spigoli e, per i triangoli complanari, le normali degli spigoli nel piano.
/// Separati se su un asse gli intervalli si sovrappongono per meno di `eps` (mm).
pub fn tri_tri(a: &Tri, b: &Tri, eps: f64) -> bool {
    let ea = [sub(a[1], a[0]), sub(a[2], a[1]), sub(a[0], a[2])];
    let eb = [sub(b[1], b[0]), sub(b[2], b[1]), sub(b[0], b[2])];
    let (na, nb) = (cross(ea[0], ea[1]), cross(eb[0], eb[1]));
    let apart = |ax: Vec3| {
        let l = dot(ax, ax).sqrt();
        if l < 1e-12 { return false; }
        let ax = ax.map(|v| v / l);
        let (pa, pb) = (a.map(|p| dot(p, ax)), b.map(|p| dot(p, ax)));
        let (lo_a, hi_a) = (pa[0].min(pa[1]).min(pa[2]), pa[0].max(pa[1]).max(pa[2]));
        let (lo_b, hi_b) = (pb[0].min(pb[1]).min(pb[2]), pb[0].max(pb[1]).max(pb[2]));
        hi_a < lo_b + eps || hi_b < lo_a + eps
    };
    // Un asse alla volta: quasi sempre basta uno dei primi due.
    !(apart(na) || apart(nb) || ea.iter().any(|x| eb.iter().any(|y| apart(cross(*x, *y))))
        || ea.iter().any(|x| apart(cross(na, *x))) || eb.iter().any(|y| apart(cross(nb, *y))))
}

/// I triangoli di un parallelepipedo.
pub fn box_tris(lo: Vec3, hi: Vec3) -> Vec<Tri> {
    let p = |i: usize| [if i & 1 == 0 { lo[0] } else { hi[0] }, if i & 2 == 0 { lo[1] } else { hi[1] }, if i & 4 == 0 { lo[2] } else { hi[2] }];
    [[0, 1, 3, 2], [4, 6, 7, 5], [0, 4, 5, 1], [2, 3, 7, 6], [0, 2, 6, 4], [1, 5, 7, 3]]
        .iter().flat_map(|f| [[p(f[0]), p(f[1]), p(f[2])], [p(f[0]), p(f[2]), p(f[3])]]).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn crossing_touching_apart() {
        let a: Tri = [[0.0, 0.0, 0.0], [10.0, 0.0, 0.0], [0.0, 10.0, 0.0]];
        // Attraversa il piano di a dentro il triangolo.
        assert!(tri_tri(&a, &[[2.0, 2.0, -1.0], [2.0, 2.0, 1.0], [3.0, 3.0, 1.0]], 0.01));
        // Complanare e sovrapposto: è contatto, non compenetrazione.
        assert!(!tri_tri(&a, &[[1.0, 1.0, 0.0], [5.0, 1.0, 0.0], [1.0, 5.0, 0.0]], 0.01));
        // Sopra, staccato.
        assert!(!tri_tri(&a, &[[2.0, 2.0, 0.5], [2.0, 2.0, 1.0], [3.0, 3.0, 1.0]], 0.01));
        // Fuori dal triangolo (oltre l'ipotenusa) pur attraversando il piano.
        assert!(!tri_tri(&a, &[[8.0, 8.0, -1.0], [8.0, 8.0, 1.0], [9.0, 9.0, 1.0]], 0.01));
    }

    /// Scendere negli alberi dà lo stesso esito che provare tutte le coppie di triangoli, anche con facce grandi e inclinate.
    #[test]
    fn bvh_agrees_with_every_pair() {
        let a: Vec<Tri> = (0..12).flat_map(|i| box_tris([f64::from(i) * 25.0, 0.0, 0.0], [f64::from(i) * 25.0 + 20.0, 300.0, 8.0])).collect();
        let b: Vec<Tri> = box_tris([0.0; 3], [250.0, 6.0, 90.0]).into_iter().chain(box_tris([10.0, 20.0, 5.0], [22.0, 32.0, 60.0])).collect();
        let (ta, tb) = (Bvh::new(a.clone()), Bvh::new(b.clone()));
        let mut found = 0;
        for i in 0..400 {
            let f = f64::from(i);
            let x = Xf { t: [f * 7.3 % 700.0 - 250.0, f * 11.9 % 700.0 - 200.0, f * 3.7 % 70.0 - 55.0], ..Xf::turn([1.0, 0.0, 0.0], 0.785).mul(&Xf::turn([0.0, 0.0, 1.0], f * 0.31)) };
            let all = b.iter().any(|t| { let t = t.map(|p| x.apply(p)); a.iter().any(|u| tri_tri(u, &t, 0.05)) });
            assert_eq!(hits(&ta, &tb, &x, 0.05), all, "{x:?}");
            found += usize::from(all);
        }
        assert!((50..350).contains(&found), "{found}");
    }

    #[test]
    fn boxes_collide_through_bvh() {
        let a = Bvh::new(box_tris([0.0; 3], [100.0, 100.0, 10.0]));
        let b = Bvh::new(box_tris([0.0; 3], [10.0, 10.0, 10.0]));
        // Appoggiato sopra: nessuna collisione; abbassato di 2 mm: sì; spostato a lato e ruotato di 45°: no.
        assert!(!hits(&a, &b, &Xf::at([20.0, 20.0, 10.0]), 0.01));
        assert!(hits(&a, &b, &Xf::at([20.0, 20.0, 8.0]), 0.01));
        let turned = Xf { t: [200.0, 0.0, 5.0], ..Xf::turn([0.0, 0.0, 1.0], 0.785) };
        assert!(!hits(&a, &b, &turned, 0.01));
        assert!(hits(&a, &b, &Xf { t: [95.0, 50.0, 5.0], ..turned }, 0.01));
    }

    /// L'albero scarta solo ciò che non si tocca: stesso esito della prova di tutti i triangoli contro tutti, in 400 pose.
    #[test]
    fn tree_agrees_with_every_pair() {
        // Quattro blocchi storti per corpo: più foglie e facce inclinate.
        let body = |k: f64| -> Vec<Tri> {
            (0..4).flat_map(|i| {
                let x = Xf { t: [25.0 * f64::from(i), 3.0 * k, 0.0], ..Xf::turn([0.0, 0.6, 0.8], k + f64::from(i)) };
                box_tris([0.0; 3], [18.0, 12.0, 8.0]).into_iter().map(move |t| t.map(|p| x.apply(p)))
            }).collect()
        };
        let (a, b) = (body(0.3), body(1.1));
        let (ta, tb) = (Bvh::new(a.clone()), Bvh::new(b.clone()));
        let mut touching = 0;
        for i in 0..400 {
            let f = |n: f64| (f64::from(i) * n).fract() - 0.5;
            let x = Xf { t: [f(0.618) * 160.0, f(0.414) * 60.0, f(0.732) * 60.0], ..Xf::turn([0.48, 0.6, 0.64], f(0.236) * 6.0) };
            let every = b.iter().any(|t| { let t = t.map(|p| x.apply(p)); a.iter().any(|s| tri_tri(s, &t, 1e-9)) });
            assert_eq!(hits(&ta, &tb, &x, 1e-9), every, "posa {i}");
            touching += usize::from(every);
        }
        assert!(touching > 40 && touching < 360, "{touching}");
    }

    /// Un corpo tutto dentro un altro, senza facce che si attraversano; anche dove due solidi si sovrappongono.
    #[test]
    fn buried_body_is_held() {
        let mut two = box_tris([0.0; 3], [100.0, 100.0, 60.0]);
        two.extend(box_tris([40.0, 0.0, 0.0], [160.0, 100.0, 60.0]));
        let (a, b) = (Bvh::new(two), Bvh::new(box_tris([0.0; 3], [10.0, 10.0, 10.0])));
        for (at, held) in [([20.0, 20.0, 20.0], true), ([70.0, 20.0, 20.0], true), ([20.0, 20.0, 61.0], false), ([20.0, 20.0, 55.0], false), ([200.0, 20.0, 20.0], false)] {
            assert_eq!(a.holds(&b, &Xf::at(at)), held, "{at:?}");
            assert!(!held || !hits(&a, &b, &Xf::at(at), 0.01));
        }
    }
    /// «Dentro» e distanza scendendo l'albero come guardando ogni triangolo, in punti a caso; una sfera a facce piane dice
    /// anche il valore vero. Rovesciata è lo stesso solido, e i raggi per vertici e spigoli non sbagliano.
    #[test]
    fn inside_and_distance_agree_with_every_triangle() {
        // Sfera di raggio 10 centrata in c, `n` spicchi; i poli e i meridiani stanno sugli assi.
        let ball = |c: Vec3, n: usize| -> Vec<Tri> {
            let at = |i: usize, j: usize| {
                let (a, b) = (std::f64::consts::PI * i as f64 / n as f64, std::f64::consts::TAU * (j % (2 * n)) as f64 / (2 * n) as f64);
                let r = if i == 0 || i == n { 0.0 } else { a.sin() };
                [c[0] + 10.0 * r * b.cos(), c[1] + 10.0 * r * b.sin(), c[2] + 10.0 * a.cos()]
            };
            let quad = |i: usize, j: usize| {
                let (a, b, c, d) = (at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1));
                [(i + 1 < n).then_some([a, b, c]), (i > 0).then_some([a, c, d])]
            };
            (0..n * 2 * n).flat_map(|k| quad(k / (2 * n), k % (2 * n))).flatten().collect()
        };
        let mut seed = 7u64;
        let mut random = |lo: f64, hi: f64| { seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17; lo + (hi - lo) * (seed >> 11) as f64 / (1u64 << 53) as f64 };
        let radius = |p: Vec3, c: Vec3| { let q = sub(p, c); dot(q, q).sqrt() };
        const C: Vec3 = [9.0, 3.0, -2.0];
        let mut two = ball([0.0; 3], 24);
        two.extend(ball(C, 17));
        let turned: Vec<Tri> = two.iter().map(|t| [t[0], t[2], t[1]]).collect();
        let (single, tree, back) = (Bvh::new(ball([0.0; 3], 24)), Bvh::new(two.clone()), Bvh::new(turned));
        // Lontano dalla superficie più della freccia delle facce si sa la risposta vera.
        let held = |p: Vec3| { let (r, q) = (radius(p, [0.0; 3]), radius(p, C)); ((r - 10.0).abs() > 0.2 && (q - 10.0).abs() > 0.2).then_some(r < 10.0 || q < 10.0) };
        let mut inside = 0;
        for _ in 0..4000 {
            let p = [random(-15.0, 25.0), random(-15.0, 18.0), random(-16.0, 14.0)];
            let every = two.iter().map(|t| gap_to(p, t)).fold(f64::INFINITY, f64::min).sqrt();
            assert!((tree.distance(p) - every).abs() < 1e-12, "{p:?}");
            assert!((single.distance(p) - (radius(p, [0.0; 3]) - 10.0).abs()).abs() < 0.1, "{p:?}");
            if let Some(held) = held(p) {
                assert!(tree.encloses(p) == held && back.encloses(p) == held, "{p:?}");
                inside += usize::from(held);
            }
        }
        assert!(inside > 500, "{inside}");
        // A due centesimi dalle facce, dove il confronto con il pezzo finito decide il segno: come il conto su ogni triangolo.
        let every = |tris: &[Tri], p: Vec3| {
            const D: Vec3 = [0.4421, -0.6137, 0.6541];
            tris.iter().map(|t| {
                let (e1, e2, s) = (sub(t[1], t[0]), sub(t[2], t[0]), sub(p, t[0]));
                let (h, q) = (cross(D, e2), cross(s, e1));
                let det = dot(e1, h);
                let (u, v) = (dot(s, h) / det, dot(D, q) / det);
                if u < 0.0 || v < 0.0 || u + v > 1.0 || dot(e2, q) / det <= 0.0 { 0 } else { -det.signum() as i32 }
            }).sum::<i32>() != 0
        };
        let mut sides = [0; 2];
        for _ in 0..1500 {
            let t = two[(random(0.0, two.len() as f64) as usize).min(two.len() - 1)];
            let n = cross(sub(t[1], t[0]), sub(t[2], t[0]));
            // Un punto a caso della faccia, anche vicino ai suoi lati.
            let (a, b) = (random(0.0, 1.0), random(0.0, 1.0));
            let (a, b) = if a + b > 1.0 { (1.0 - a, 1.0 - b) } else { (a, b) };
            for off in [-0.05, -0.02, 0.02, 0.05] {
                let p = [0, 1, 2].map(|k| t[0][k] + (t[1][k] - t[0][k]) * a + (t[2][k] - t[0][k]) * b + n[k] * off / dot(n, n).sqrt());
                let held = every(&two, p);
                assert!(tree.encloses(p) == held && back.encloses(p) == held, "{p:?}");
                sides[usize::from(held)] += 1;
            }
        }
        assert!(sides.iter().all(|n| *n > 1000), "{sides:?}");
        // Punti da cui il primo o il secondo raggio incontra un vertice o il mezzo di uno spigolo.
        for d in [[0.5377, 0.2193, 0.8141], [-0.3719, 0.6827, 0.6289]] {
            for t in &two {
                for q in [t[0], [0, 1, 2].map(|k| (t[0][k] + t[1][k]) / 2.0)] {
                    let p = [0, 1, 2].map(|k| q[k] - 3.0 * d[k]);
                    if let Some(held) = held(p) { assert_eq!(tree.encloses(p), held, "{p:?}"); }
                }
            }
        }
        assert!(Bvh::default().distance([0.0; 3]).is_infinite() && !Bvh::default().encloses([0.0; 3]));
    }

    /// Un prisma convesso contro due cubi: dice di no solo quando il volume in comune, contato a parte, è nullo; mai di no
    /// con un cubo tutto dentro il prisma, il prisma tutto dentro un cubo o una faccia attraversata.
    #[test]
    fn convex_check_never_misses_a_contact() {
        let mut seed = 7u64;
        let mut random = |lo: f64, hi: f64| { seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407); lo + (hi - lo) * ((seed >> 33) as f64 / (1u64 << 31) as f64) };
        let cubes = [([0.0; 3], [10.0; 3]), ([14.0, 0.0, 0.0], [16.0, 2.0, 2.0])];
        let solid = Bvh::new(cubes.iter().flat_map(|(a, b)| box_tris(*a, *b)).collect());
        let (mut hit, mut clear) = (0, 0);
        for _ in 0..4000 {
            // Un parallelepipedo girato attorno a Z; `box_tris` ha le normali in dentro, si voltano.
            let (half, c, a) = ([0, 1, 2].map(|_| random(0.2, 5.0)), [random(-6.0, 22.0), random(-6.0, 16.0), random(-6.0, 16.0)], random(0.0, 3.0));
            let place = |q: Vec3| [c[0] + q[0] * a.cos() - q[1] * a.sin(), c[1] + q[0] * a.sin() + q[1] * a.cos(), c[2] + q[2]];
            let hull: Vec<Tri> = box_tris(half.map(|h| -h), half).iter().map(|t| [t[0], t[2], t[1]].map(place)).collect();
            // Punti fitti del parallelepipedo: uno dentro un cubo basta.
            let steps = || (0..=12).map(|i| f64::from(i) / 6.0 - 1.0);
            let inside = steps().any(|x| steps().any(|y| steps().any(|z| { let q = place([x * half[0], y * half[1], z * half[2]]); cubes.iter().any(|(lo, hi)| (0..3).all(|k| q[k] > lo[k] && q[k] < hi[k])) })));
            let says = solid.may_meet_convex(&hull);
            assert!(says || !inside, "{c:?} {half:?} {a}");
            hit += usize::from(inside);
            clear += usize::from(!says);
        }
        assert!(hit > 500 && clear > 500, "{hit} {clear}");
    }
}
