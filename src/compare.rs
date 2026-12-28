//! Confronto fra il pezzo lavorato e i modelli «Pezzo finito»: quanto ogni punto della superficie del grezzo sta fuori
//! (materiale in più) o dentro (materiale mancante) il modello. Si calcola in un thread a riproduzione ferma; i colori si
//! scelgono dopo, dalle distanze, così cambiare la tolleranza non rifà il conto.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, OnceLock};

use rayon::prelude::*;
use tm_nc::i18n::tr;
use tm_nc::{Vec3, trf};
use tm_nc::collide::Bvh;
use tm_nc::engine_cuts::triangle_soup;
use tm_nc::models::{Mesh, Model};

use crate::format::n;
use crate::stock_engine::{StockMesh, closed_solid, spawn};

/// Triangoli aggiunti al più per suddividere una superficie (i bordi delle zone rifinite ne aggiungono pochi): è ciò che la vista ricarica quando il confronto è pronto.
const MAX_ADDED: usize = 200_000;

type P = [f32; 3];
fn sub(a: Vec3, b: Vec3) -> Vec3 { [0, 1, 2].map(|k| a[k] - b[k]) }
fn dot(a: Vec3, b: Vec3) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: Vec3, b: Vec3) -> Vec3 { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn normal(t: &[Vec3; 3]) -> Vec3 { cross(sub(t[1], t[0]), sub(t[2], t[0])) }
fn len(a: Vec3) -> f64 { dot(a, a).sqrt() }

/// I modelli finiti pronti per le misure.
pub struct Parts {
    parts: Vec<(Bvh, Vec<P>)>,
    closed: bool,
    /// Facce che stanno per una superficie curva, del modello e del grezzo se viene da un modello: di quanto se ne scostano
    /// e l'albero di quelle con uno scostamento simile.
    curves: Vec<(f64, Bvh)>,
    /// Le più larghe vengono da uno STEP?
    step: bool,
    /// Uno STEP è stato letto da una versione precedente: non si sa quanto si scostano le facce che sembrano piane.
    old: bool,
}

impl Parts {
    fn new(models: &[Model], stock: &[Model]) -> Parts {
        let soup = |m: &Model| triangle_soup([(&m.mesh, &m.transform)]).0;
        let mut curves = std::collections::BTreeMap::<i32, (f64, Vec<[Vec3; 3]>)>::new();
        let mut widest = (0.0, false);
        for m in models.iter().chain(stock) {
            // Dove le normali non bastano lo dice chi ha letto il file.
            let slack = |i: usize| m.mesh.slack.as_ref().and_then(|s| s.get(i)).map_or(0.0, |s| f64::from(*s));
            for (i, (t, e)) in soup(m).as_chunks::<3>().0.as_chunks::<3>().0.iter().zip(facet_errors(&m.mesh)).enumerate() {
                let e = e.max(slack(i)) * m.transform.scale.abs();
                if e < 1e-4 { continue; }
                if e > widest.0 { widest = (e, m.mesh.normals.is_some()); }
                let group = curves.entry((e.log2() * 4.0).ceil() as i32).or_default();
                *group = (group.0.max(e), { group.1.push(corners(t)); std::mem::take(&mut group.1) });
            }
        }
        Parts {
            step: widest.1,
            // Anche un numero di valori diverso da quello dei triangoli non dice nulla.
            old: models.iter().chain(stock).any(|m| m.mesh.slack.as_ref().map_or(m.mesh.normals.is_some(), |s| !s.is_empty() && s.len() != tm_nc::models::triangle_count(&m.mesh))),
            closed: models.iter().all(|m| closed_solid(soup(m)).is_some()),
            curves: curves.into_values().map(|(e, tris)| (e, Bvh::new(tris))).collect(),
            parts: models.iter().map(|m| { let p = oriented(soup(m).as_chunks::<3>().0.to_vec()); (tree(&p), p) }).collect(),
        }
    }
    // shortcut: contano anche le facce interne fra due corpi che si toccano o si sovrappongono: lì una distanza può
    // risultare più piccola del vero; unire i modelli prima se capita.
    fn distance(&self, p: Vec3) -> f64 { self.parts.iter().map(|m| m.0.distance(p)).fold(f64::INFINITY, f64::min) }
    /// Un modello alla volta: uno rovesciato sopra uno dritto, contati insieme, si annullerebbero.
    fn holds(&self, p: Vec3) -> bool { self.parts.iter().any(|m| m.0.encloses(p)) }
    /// La distanza `d` misurata in `p` può venire solo dalle facce piane di una superficie curva lì accanto?
    // shortcut: su una curva un errore vero più piccolo della freccia delle facce non si distingue (`Outcome::facets`: resta
    // grigio se supera la tolleranza), e uno più grande si legge con quella in più; misurare dalla superficie curva, con le
    // normali degli STEP, se non basta.
    fn faceted(&self, p: Vec3, d: f64, precision: f64) -> bool { self.curves.iter().any(|(e, tree)| d <= precision + e && tree.distance(p) <= precision + e) }
    /// Per un punto che dista `d`: la freccia più larga fra le facce curve lì accanto che possono nasconderne lo scostamento.
    fn facet(&self, p: Vec3, d: f64, precision: f64) -> f64 { self.curves.iter().rev().find(|(e, tree)| d <= precision + e && tree.distance(p) <= precision + e).map_or(0.0, |c| c.0) }
    fn bounds(&self) -> (Vec3, Vec3) { self.parts.iter().filter_map(|m| m.0.bounds()).fold(NOWHERE, grown) }
}
const NOWHERE: (Vec3, Vec3) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
fn grown(a: (Vec3, Vec3), b: (Vec3, Vec3)) -> (Vec3, Vec3) { ([0, 1, 2].map(|k| a.0[k].min(b.0[k])), [0, 1, 2].map(|k| a.1[k].max(b.1[k]))) }

fn corners(t: &[P; 3]) -> [Vec3; 3] { t.map(|p| p.map(f64::from)) }
fn centre(t: &[P; 3]) -> Vec3 { let t = corners(t); [0, 1, 2].map(|k| (t[0][k] + t[1][k] + t[2][k]) / 3.0) }
fn tree(soup: &[P]) -> Bvh { Bvh::new(soup.as_chunks::<3>().0.iter().map(corners).collect()) }

/// A quale gruppo appartiene ognuno degli `n` elementi, uniti a coppie.
fn groups(n: usize, pairs: impl IntoIterator<Item = (usize, usize)>) -> Vec<usize> {
    fn root(up: &mut [usize], mut i: usize) -> usize { while up[i] != i { up[i] = up[up[i]]; i = up[i]; } i }
    let mut up: Vec<usize> = (0..n).collect();
    for (a, b) in pairs { let (a, b) = (root(&mut up, a), root(&mut up, b)); up[a] = b; }
    (0..n).map(|i| root(&mut up, i)).collect()
}
/// Un punto come chiave: gli stessi numeri, lo stesso vertice.
fn key(p: &P) -> [u32; 3] { p.map(|x| (x + 0.0).to_bits()) }

/// Più corpi nello stesso file, alcuni con le facce rovesciate: girati come gli altri, altrimenti dove si sovrappongono si
/// annullano. Una superficie rovesciata tutta dentro un altro corpo è un vuoto, e resta com'è.
fn oriented(mut soup: Vec<P>) -> Vec<P> {
    let tris = soup.as_chunks::<3>().0;
    let (mut open, mut pairs) = (std::collections::HashMap::new(), vec![]);
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (key(&t[k]), key(&t[(k + 1) % 3]));
            match open.remove(&(b, a)) { Some(j) => pairs.push((i, j)), None => if open.insert((a, b), i).is_some() { return soup } }
        }
    }
    // Con lati spaiati non si sa che cosa sia un corpo.
    if !open.is_empty() { return soup; }
    let mut bodies = std::collections::BTreeMap::<usize, (f64, Vec<usize>)>::new();
    for (i, g) in groups(tris.len(), pairs).into_iter().enumerate() {
        let (t, o) = (corners(&tris[i]), tris[g][0].map(f64::from));
        let body = bodies.entry(g).or_default();
        body.0 += dot(sub(t[0], o), cross(sub(t[1], o), sub(t[2], o)));
        body.1.push(i);
    }
    if bodies.values().all(|b| b.0 >= 0.0) || bodies.values().all(|b| b.0 <= 0.0) { return soup; }
    let mut bodies: Vec<_> = bodies.into_values().collect();
    bodies.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
    // Dal più grande: verso trovato, verso giusto, albero.
    let mut done: Vec<(bool, bool, Bvh)> = vec![];
    let mut flip = vec![];
    for (volume, list) in bodies {
        let (out, tree) = (volume > 0.0, Bvh::new(list.iter().map(|&i| corners(&tris[i])).collect()));
        let right = done.iter().rev().find(|d| d.2.holds(&tree, &tm_nc::package::Xf::ID)).is_none_or(|d| (d.0 == out) == d.1);
        if right != out { flip.extend(list); }
        done.push((out, right, tree));
    }
    for i in flip { soup.swap(i * 3 + 1, i * 3 + 2); }
    soup
}

/// Per ogni triangolo, quanto si scosta dalla superficie curva da cui viene, mm (0 su una faccia piana vera): su un lato
/// fra due punti distanti d con le normali n₀ e n₁ è d·(n₁−n₀)/8 su un cilindro, /6 al centro di un triangolo di una sfera.
/// Gli STEP hanno le normali vere. Negli STL una curva è una serie di almeno quattro facce che piegano dalla stessa parte
/// di angoli simili: due o tre facce piane vere, anche a pochi gradi, non lo sono, e nemmeno un cono accanto a un cilindro.
// shortcut: da un STL un prisma non si distingue da un cilindro. Oltre 35° fra una faccia e l'altra (meno di 11 lati al
// giro) vale come prisma: un foro giusto esportato così grossolano risulta fuori tolleranza. Sotto, un prisma vero o smussi
// piani in serie valgono come una curva: lì un errore più piccolo della freccia resta grigio; abbassare la soglia per le
// facce larghe se capita.
fn facet_errors(m: &Mesh) -> Vec<f64> {
    let at = |a: &[f32], i: usize| [0, 1, 2].map(|k| f64::from(a[i * 3 + k]));
    let tris = crate::scene::triangles_of(m);
    let sides = |t: &[usize; 3]| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])];
    let smooth = |a: Vec3, b: Vec3| dot(a, b) > 35f64.to_radians().cos();
    if let Some(n) = &m.normals {
        return tris.iter().map(|t| sides(t).iter().map(|&(a, b)| (at(n, a), at(n, b), sub(at(&m.positions, b), at(&m.positions, a))))
            .filter(|(a, b, _)| smooth(*a, *b)).map(|(a, b, d)| dot(d, sub(b, a)).abs() / 6.0).fold(0.0, f64::max)).collect();
    }
    let normals: Vec<Vec3> = tris.iter().map(|t| normal(&t.map(|i| at(&m.positions, i)))).collect();
    let area: Vec<f64> = normals.iter().map(|n| len(*n)).collect();
    let unit = |t: usize| normals[t].map(|x| x / area[t]);
    // I lati fra due triangoli: complanari, o piegati (triangoli, salto della normale, larghezza del più stretto).
    let (mut open, mut flat, mut bends) = (std::collections::HashMap::new(), vec![], vec![]);
    for (t, ix) in tris.iter().enumerate().filter(|(t, _)| area[*t] > 0.0) {
        for (a, b) in sides(ix) {
            let (p, q) = (at(&m.positions, a), at(&m.positions, b));
            let (a, b) = (p.map(|x| (x + 0.0).to_bits()), q.map(|x| (x + 0.0).to_bits()));
            let Some(o) = open.remove(&(b, a)) else { open.insert((a, b), t); continue };
            let turn = sub(unit(t), unit(o));
            if len(turn) < 1e-3 { flat.push((o, t)) } else if smooth(unit(t), unit(o)) { bends.push(([o, t], turn, area[t].min(area[o]) / len(sub(q, p)))) }
        }
    }
    let face = groups(tris.len(), flat);
    let mut size = vec![0.0; tris.len()];
    for (t, f) in face.iter().enumerate() { size[*f] += area[t]; }
    bends.retain(|(t, ..)| face[t[0]] != face[t[1]]);
    let mut around = std::collections::HashMap::<usize, Vec<usize>>::new();
    for (i, (t, ..)) in bends.iter().enumerate() { for t in t { around.entry(face[*t]).or_default().push(i); } }
    // I lati dall'altra parte della stessa faccia che continuano la piega; di una faccia con molti lati se ne guarda un campione.
    let away = |i: usize, f: usize| if face[bends[i].0[0]] == f { bends[i].1 } else { bends[i].1.map(|x| -x) };
    let next = |i: usize, end: usize| {
        let f = face[bends[i].0[end]];
        let (list, a) = (&around[&f], away(i, f));
        list.iter().copied().step_by(list.len() / 256 + 1).filter(move |&j| { let b = away(j, f); let k = len(a) / len(b); j != i && dot(a, b) < -0.3 * len(a) * len(b) && k > 0.4 && k < 2.5 })
    };
    let inner: Vec<bool> = (0..bends.len()).map(|i| (0..2).all(|end| next(i, end).next().is_some())).collect();
    let mut error = vec![0f64; tris.len()];
    for (i, (t, turn, width)) in bends.iter().enumerate() {
        if !inner[i] && !(0..2).any(|end| next(i, end).any(|j| inner[j])) { continue; }
        // Il piano grande da cui parte un raccordo resta un piano.
        for (a, b) in [(face[t[0]], face[t[1]]), (face[t[1]], face[t[0]])] { if size[a] <= 4.0 * size[b] { error[a] = error[a].max(width * len(*turn) / 6.0); } }
    }
    face.into_iter().map(|f| error[f]).collect()
}

/// Divide a metà i lati scelti da `cut`. La scelta dipende solo dal lato, uguale per i due triangoli che lo hanno in
/// comune: nessuna fessura.
fn split(soup: &[P], cut: impl Fn(P, P) -> bool) -> Vec<P> {
    let mid = |a: P, b: P| [0, 1, 2].map(|k| (a[k] + b[k]) / 2.0);
    let mut out = Vec::with_capacity(soup.len());
    for &[a, b, c] in soup.as_chunks::<3>().0 {
        let cuts = [cut(a, b), cut(b, c), cut(c, a)];
        // Girato in modo che i lati divisi siano i primi.
        let [a, b, c] = match cuts { [false, true, _] => [b, c, a], [_, false, true] => [c, a, b], _ => [a, b, c] };
        let (d, e, f) = (mid(a, b), mid(b, c), mid(c, a));
        match cuts.iter().filter(|c| **c).count() {
            0 => out.extend([a, b, c]),
            1 => out.extend([a, d, c, d, b, c]),
            2 => out.extend([d, b, e, a, d, e, a, e, c]),
            _ => out.extend([a, d, f, d, b, e, f, e, c, d, e, f]),
        }
    }
    out
}
fn long(side: f32) -> impl Fn(P, P) -> bool { move |a, b| (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f32>() > side * side }
/// Ogni lato più corto di un tetto uguale per tutti, il più piccolo che sta in `MAX_ADDED` triangoli in più. Conta la
/// lunghezza e non la distanza ai vertici: un rilievo in mezzo a una faccia grande li ha tutti a zero.
// shortcut: un dettaglio più piccolo del lato (circa la radice di area/50 000: 0,7 mm su 100×100×20) può non avere un
// colore suo, ma i massimi della legenda lo misurano dal modello; per pixel servirebbero le distanze nello shader.
fn refine(soup: &[P]) -> Vec<P> {
    let area: f64 = soup.as_chunks::<3>().0.iter().map(|t| len(normal(&corners(t))) / 2.0).sum();
    let mut side = (4.0 * area / MAX_ADDED as f64).sqrt().max(0.05) as f32;
    loop {
        let mut out = soup.to_vec();
        while out.len() / 3 <= soup.len() / 3 + MAX_ADDED {
            let next = split(&out, long(side));
            if next.len() == out.len() { return out; }
            out = next;
        }
        side *= 1.2;
    }
}

/// Le distanze, mm: positive fuori dal modello (materiale in più), negative dentro (mancante).
#[derive(Default)]
pub struct Outcome {
    /// Superficie del grezzo suddivisa e, per triangolo, la distanza del suo centro.
    pub positions: Vec<P>,
    pub distance: Vec<f32>,
    /// Per triangolo, la freccia delle facce curve da cui la distanza è misurata: fin lì, più `least`, non si sa.
    pub facets: Vec<f32>,
    /// Le più grandi oltre `least` e dove, misurate anche dal modello verso il grezzo: un rilievo tolto del tutto o una
    /// tasca stretta non ancora fatta sulla superficie del grezzo sembrerebbero più piccoli.
    pub extra: f64,
    pub missing: f64,
    at: [Vec3; 2],
    /// Con un modello non chiuso dentro e fuori non esistono: le distanze sono tutte positive.
    pub closed: bool,
    /// Tolleranza più piccola che ha senso: l'errore della simulazione.
    pub least: f64,
    /// Quanto le facce piane dei modelli si scostano al più dalle superfici curve per cui stanno.
    pub curved: f64,
    /// Quelle facce sono di uno STEP.
    pub step: bool,
    /// Uno STEP importato con una versione precedente: oggi si legge più fitto, e dicendo dove le sue facce sono incerte.
    pub old: bool,
    /// Tornio: la Z dove finisce il modello, se la barra continua verso le griffe. Oltre non conta nei massimi.
    pub bar: Option<f64>,
    pub lathe: bool,
    /// Il modello è altrove: i riquadri non si toccano.
    pub apart: bool,
}

impl Outcome {
    /// Le facce dei modelli possono nascondere un errore oltre la tolleranza?
    pub fn unsure(&self, tolerance: f64) -> bool { self.curved > 0.0 && self.least + self.curved > tolerance }
    /// La fascia di un triangolo: `UNSURE` dove sembra in tolleranza ma non è detto.
    pub fn band(&self, i: usize, tolerance: f64) -> i32 {
        let (band, facet) = (band(f64::from(self.distance[i]), tolerance), f64::from(self.facets[i]));
        if band == 0 && facet > 0.0 && self.least + facet > tolerance { UNSURE } else { band }
    }
    /// Quanto materiale in più e quanto mancante: il valore con il segno (0 in tolleranza), le parole e dove.
    pub fn summary(&self, tolerance: f64) -> Vec<(f64, String, String)> {
        let line = |what: &str, v: f64, p: Vec3| {
            if v.abs() <= tolerance {
                let sure = || format!("{}\u{a0}mm", n(((self.least + self.curved) * 1000.0).ceil() / 1000.0, 3));
                return (0.0, if self.unsure(tolerance) { trf!("{}: nessuno oltre {}", what, sure()) } else { trf!("{}: nessuno", what) }, String::new());
            }
            let q = |v: f64| n(v, 1).replace('-', "−");
            let place = if self.lathe { format!("Ø {}  Z {}", q(2.0 * p[0].hypot(p[1])), q(p[2])) } else { format!("X {}  Y {}  Z {}", q(p[0]), q(p[1]), q(p[2])) };
            (v, trf!("{}: fino a {} mm", what, n(v.abs(), if v.abs() < 1.0 { 3 } else { 2 })), place)
        };
        if self.closed { vec![line(tr("Materiale in più"), self.extra, self.at[0]), line(tr("Mancante"), -self.missing, self.at[1])] } else { vec![line(tr("Scostamento"), self.extra, self.at[0])] }
    }
    /// Ciò che serve sapere per leggere i numeri; `asked`: la tolleranza scelta.
    pub fn notes(&self, asked: f64) -> Vec<String> {
        let mut out = vec![];
        if self.apart { out.push(tr("Il modello non è sul pezzo: controlla la posizione in Setup › Modelli.").into()); }
        if !self.closed { out.push(tr("Il modello non è chiuso: non si può dire se il materiale manca o avanza.").into()); }
        if let Some(z) = self.bar { out.push(trf!("La barra oltre il pezzo finito (sotto Z {}) non conta nei massimi.", n(z, 1).replace('-', "−"))); }
        if asked < self.least { out.push(trf!("Tolleranza usata: {} mm. Più stretta non si può: è la precisione della simulazione.", n(self.least, 3))); }
        if self.old { out.push(tr("Il file STEP è stato importato con una versione precedente: importalo di nuovo, le facce saranno più fitte e il confronto più sicuro.").into()); }
        if self.unsure(asked.max(self.least)) {
            out.push(trf!("In grigio non è certo: le curve del modello sono fatte di facce piane e i valori possono sbagliare di {} mm.", n((self.curved * 1000.0).ceil() / 1000.0, 3)));
            if !self.step { out.push(tr("Esporta il modello con facce più fitte, oppure importa uno STEP con le superfici esatte.").into()); }
            else if !self.old { out.push(trf!("Da una tolleranza di {} mm in su è certo.", n(((self.least + self.curved) * 1000.0).ceil() / 1000.0, 3))); }
        }
        out
    }
}

/// `None` se annullato.
fn compare(stock: &[P], parts: &Parts, precision: f64, lathe: bool, cancel: &AtomicBool) -> Option<Outcome> {
    let ((lo, hi), (from, to)) = (parts.bounds(), stock.iter().fold(NOWHERE, |b, p| grown(b, (p.map(f64::from), p.map(f64::from)))));
    // La simulazione di un tornio ha al più 512 lati al giro (`segments`): su diametri grandi l'errore è quello.
    let precision = if lathe { precision.max(to[0] * (1.0 - (std::f64::consts::PI / 512.0).cos())) } else { precision };
    let least = (precision * 1000.0).ceil() / 1000.0;
    let stop = || cancel.load(Ordering::Relaxed);
    let each = |points: Vec<Vec3>, f: &(dyn Fn(Vec3) -> f64 + Sync)| -> Option<Vec<f64>> { points.par_iter().map(|p| (!stop()).then(|| f(*p))).collect() };
    // Le distanze dei vertici che non ci sono ancora.
    let vertices = |soup: &[P], known: &mut std::collections::HashMap<[u32; 3], f64>, f: &(dyn Fn(Vec3) -> f64 + Sync)| -> Option<()> {
        let mut fresh: Vec<P> = soup.iter().filter(|p| !known.contains_key(&key(p))).copied().collect();
        fresh.par_sort_unstable_by_key(key);
        fresh.dedup_by_key(|p| key(p));
        known.extend(fresh.iter().map(key).zip(each(fresh.iter().map(|p| p.map(f64::from)).collect(), f)?));
        Some(())
    };
    // Non resta materiale: niente da misurare.
    if stock.is_empty() { return Some(Outcome { closed: parts.closed, least, lathe, ..Default::default() }); }
    let bar = (lathe && from[2] < lo[2] - least).then_some(lo[2]);
    let beyond = |p: Vec3| bar.is_some_and(|z| p[2] <= z + least);
    // Uno scostamento che può venire dalle facce piane di una curva vale zero.
    let sharp = |p: Vec3, d: f64| if d > least && parts.faceted(p, d, precision) { 0.0 } else { d };
    // Il segno solo dove conta: la tolleranza non scende sotto `least`.
    let from_model = |p: Vec3| { let d = sharp(p, parts.distance(p)); if d > least && parts.closed && parts.holds(p) { -d } else { d } };
    let mut positions = refine(stock);
    // Le distanze ai vertici: per i massimi (i centri non arrivano alle punte) e per rifinire di otto volte il bordo delle
    // fasce, che altrimenti è a denti di sega.
    let mut tips = std::collections::HashMap::new();
    for round in 0..4 {
        vertices(&positions, &mut tips, &from_model)?;
        if round == 3 { break; }
        let value = |p: P| tips[&key(&p)].abs().max(least);
        let coarse = long(0.05);
        // Anche dove la distanza raddoppia lungo un lato: lì passa il confine fra due fasce, qualunque sia la tolleranza.
        let steep = |a: P, b: P| { let (a, b) = (value(a), value(b)); (a > least) != (b > least) || a > 2.0 * b || b > 2.0 * a };
        let next = split(&positions, |a, b| coarse(a, b) && steep(a, b));
        // Con creste alte quanto la tolleranza il bordo è dappertutto: ci si ferma prima.
        if next.len() / 3 > stock.len() / 3 + 2 * MAX_ADDED { break; }
        positions = next;
    }
    let distance = each(positions.as_chunks::<3>().0.iter().map(centre).collect(), &from_model)?;
    let facets = positions.as_chunks::<3>().0.par_iter().zip(&distance).map(|(t, d)| (!stop()).then(|| parts.facet(centre(t), d.abs(), precision) as f32)).collect::<Option<_>>()?;
    let (mut extra, mut missing) = ((0f64, [0.0; 3]), (0f64, [0.0; 3]));
    // Il più grande oltre `least`, se la prova `real` lo conferma.
    let mut take = |d: f64, p: Vec3, real: &dyn Fn() -> bool| {
        let best = if d > 0.0 { &mut extra } else { &mut missing };
        if d.abs() > least && d.abs() > best.0 && !(d > 0.0 && beyond(p)) && real() { *best = (d.abs(), p); }
    };
    for (t, &d) in positions.as_chunks::<3>().0.iter().zip(&distance) {
        take(d, centre(t), &|| true);
        for p in t { take(tips[&key(p)], p.map(f64::from), &|| true); }
    }
    if stop() { return None; }
    let solid = tree(stock);
    let from_stock = |p: Vec3| { let d = sharp(p, solid.distance(p)); if d > least && parts.closed && !solid.encloses(p) { -d } else { d } };
    for (_, soup) in &parts.parts {
        if stop() { return None; }
        let soup = refine(soup);
        let mut tips = std::collections::HashMap::new();
        vertices(&soup, &mut tips, &from_stock)?;
        let tris = soup.as_chunks::<3>().0;
        for (t, d) in tris.iter().zip(each(tris.iter().map(centre).collect(), &from_stock)?) {
            if stop() { return None; }
            let (c, n) = (centre(t), normal(&corners(t)));
            // Una faccia interna, fra due corpi che si toccano o si sovrappongono, non è superficie del pezzo. Di un vertice
            // si guarda appena dentro il suo triangolo.
            let outer = |p: Vec3| {
                let beside = |k: f64| parts.holds([0, 1, 2].map(|i| p[i] + (c[i] - p[i]) * 0.05 + n[i] * k / len(n).max(f64::MIN_POSITIVE)));
                let (over, under) = (beside(0.01), beside(-0.01));
                over != under || !over && !parts.closed
            };
            take(d, c, &|| outer(c));
            for p in t { take(tips[&key(p)], p.map(f64::from), &|| outer(p.map(f64::from))); }
        }
    }
    Some(Outcome {
        positions, facets, step: parts.step, old: parts.old, distance: distance.iter().map(|d| *d as f32).collect(), extra: extra.0, missing: missing.0, at: [extra.1, missing.1], closed: parts.closed, least,
        curved: parts.curves.iter().map(|c| c.0).fold(0.0, f64::max), bar, lathe, apart: (0..3).any(|k| hi[k] < from[k] || to[k] < lo[k]),
    })
}

/// Fasce di colore, in tolleranze: verde fino a una, poi tre gradini blu (in più) o rossi (mancante).
pub const STEPS: [f64; 3] = [1.0, 2.0, 5.0];
/// La fascia di una distanza: 0 in tolleranza, da 1 a 3 in più, da −1 a −3 mancante.
pub fn band(distance: f64, tolerance: f64) -> i32 { STEPS.iter().filter(|k| distance.abs() > **k * tolerance).count() as i32 * if distance < 0.0 { -1 } else { 1 } }
/// Fuori dalle altre: sembra in tolleranza, ma le facce del modello sono troppo larghe per dirlo.
pub const UNSURE: i32 = 4;
/// Verde chiaro e rossi e blu sempre più scuri: chi confonde rosso e verde li distingue dalla luminosità.
/// Senza dentro e fuori, viola: né in più né mancante.
pub fn color(band: i32, closed: bool) -> u32 {
    const EXTRA: [u32; 3] = [0x6aaef7, 0x2468e0, 0x0c2f8f];
    const MISSING: [u32; 3] = [0xf58a6e, 0xd9291c, 0x7d0b0b];
    const UNSIGNED: [u32; 3] = [0xc79bf0, 0x9146d6, 0x4f1a85];
    let k = band.unsigned_abs() as usize;
    if k == 0 { 0xa6e3ad } else if band == UNSURE { 0x5f6368 } else if !closed { UNSIGNED[k - 1] } else if band > 0 { EXTRA[k - 1] } else { MISSING[k - 1] }
}

/// I modelli finiti di un setup e quelli da cui viene il grezzo, copiati una volta, con ciò che serve per misurarli: lo
/// prepara il primo confronto.
pub struct Finished { models: Vec<Model>, stock: Vec<Model>, lathe: bool, ready: OnceLock<Parts> }
impl Finished {
    pub fn new(models: &[&Model], stock: &[&Model], lathe: bool) -> Finished {
        let copy = |list: &[&Model]| list.iter().map(|m| (*m).clone()).collect();
        Finished { models: copy(models), stock: copy(stock), lathe, ready: OnceLock::new() }
    }
    /// Gli stessi modelli nello stesso posto?
    pub fn same(&self, models: &[&Model], stock: &[&Model], lathe: bool) -> bool {
        let same = |a: &[Model], b: &[&Model]| a.len() == b.len() && a.iter().zip(b).all(|(a, b)| a.transform == b.transform && a.mesh == b.mesh);
        self.lathe == lathe && same(&self.models, models) && same(&self.stock, stock)
    }
}

/// Il confronto di una superficie, in corso o finito; tolto di mezzo si annulla.
pub struct Compare { pub surface: Arc<StockMesh>, pub parts: Arc<Finished>, cancel: Arc<AtomicBool>, out: Arc<OnceLock<Option<Outcome>>> }

impl Compare {
    pub fn start(surface: Arc<StockMesh>, parts: Arc<Finished>, precision: f64) -> Compare {
        let job = Compare { surface, parts, cancel: Arc::default(), out: Arc::default() };
        let (surface, parts, cancel, out) = (job.surface.clone(), job.parts.clone(), job.cancel.clone(), job.out.clone());
        spawn("tm-confronto", move || {
            let run = || {
                if cancel.load(Ordering::Relaxed) { return None; }
                // Un modello grande si prepara in secondi e intanto altri confronti possono partire ed essere annullati: il
                // pool e il resto solo dopo, per chi serve ancora.
                let ready = parts.ready.get_or_init(|| Parts::new(&parts.models, &parts.stock));
                if cancel.load(Ordering::Relaxed) { return None; }
                // Metà dei processori, in un pool suo: finestra e grezzo non aspettano.
                let threads = std::thread::available_parallelism().map_or(1, |n| n.get().div_ceil(2));
                let pool = rayon::ThreadPoolBuilder::new().num_threads(threads).stack_size(64 << 20).build().ok()?;
                pool.install(|| compare(&surface.positions, ready, precision, parts.lathe, &cancel))
            };
            let done = std::panic::catch_unwind(std::panic::AssertUnwindSafe(run));
            out.set(done.unwrap_or(None)).ok();
        });
        job
    }
    /// `None` finché lavora; `Some(None)` se non è riuscito.
    pub fn outcome(&self) -> Option<Option<&Outcome>> { self.out.get().map(Option::as_ref) }
}
impl Drop for Compare {
    fn drop(&mut self) { self.cancel.store(true, Ordering::Relaxed); }
}

#[cfg(test)]
mod tests {
    use super::*;
    use manifold_rust::{linalg::Vec3 as V, manifold::Manifold};
    use tm_nc::models::{ModelRole, ModelTransform, create_model, point_mapper};

    fn block(lo: Vec3, hi: Vec3) -> Manifold { Manifold::cube(V::new(hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]), false).translate(V::new(lo[0], lo[1], lo[2])) }
    /// Cilindro attorno a Z con la geometria scritta qui, non quella del motore: `n` lati.
    fn rod(r: f64, z0: f64, z1: f64, n: usize) -> Vec<P> {
        let at = |k: usize, z: f64| { let a = std::f64::consts::TAU * (k % n) as f64 / n as f64; [(r * a.cos()) as f32, (r * a.sin()) as f32, z as f32] };
        (0..n).flat_map(|k| {
            let (a, b, c, d) = (at(k, z0), at(k + 1, z0), at(k + 1, z1), at(k, z1));
            [a, b, c, a, c, d, [0.0, 0.0, z0 as f32], b, a, [0.0, 0.0, z1 as f32], d, c]
        }).collect()
    }
    fn soup(m: &Manifold) -> Vec<P> {
        let g = m.get_mesh_gl(-1);
        g.tri_verts.iter().map(|&v| { let o = v as usize * g.num_prop as usize; [0, 1, 2].map(|k| g.vert_properties[o + k]) }).collect()
    }
    /// Modello con i vertici uniti, come li legge `parse_stl`.
    fn model(soup: &[P]) -> Model {
        let mut seen = std::collections::HashMap::new();
        let mut positions = vec![];
        let indices = soup.iter().map(|p| *seen.entry(p.map(|x| (x + 0.0).to_bits())).or_insert_with(|| { positions.extend(p); positions.len() as u32 / 3 - 1 })).collect();
        create_model("finito", Mesh { positions, indices: Some(indices), normals: None, slack: None }, ModelRole::Part)
    }
    fn measure(stock: &[P], models: &[Model]) -> Outcome { compare(stock, &Parts::new(models, &[]), 0.02, false, &AtomicBool::new(false)).unwrap() }
    /// Le distanze dei triangoli il cui centro soddisfa `at`.
    fn values(o: &Outcome, at: impl Fn(Vec3) -> bool) -> Vec<f64> {
        let v: Vec<f64> = o.positions.as_chunks::<3>().0.iter().zip(&o.distance).filter(|(t, _)| at(centre(t))).map(|(_, d)| f64::from(*d)).collect();
        assert!(v.len() > 20, "{}", v.len());
        v
    }
    fn near(v: f64, want: f64, by: f64) -> bool { (v - want).abs() < by }

    /// Piastra 100×80×20 con una tasca 40×30 profonda `deep`.
    fn pocket(deep: f64) -> Manifold { block([0.0; 3], [100.0, 80.0, 20.0]).difference(&block([30.0, 25.0, 20.0 - deep], [70.0, 55.0, 25.0])) }
    fn floor(p: Vec3) -> bool { p[0] > 31.0 && p[0] < 69.0 && p[1] > 26.0 && p[1] < 54.0 && p[2] < 14.0 && p[2] > 1.0 }

    #[test]
    fn pocket_depth_has_sign_and_value() {
        let want = [model(&soup(&pocket(8.0)))];
        let good = measure(&soup(&pocket(8.0)), &want);
        assert!(good.closed && good.least == 0.02 && (good.extra, good.missing) == (0.0, 0.0) && good.distance.iter().all(|d| *d < 1e-4));
        // Troppo profonda: manca materiale. Troppo bassa: ce n'è in più. Il resto del pezzo resta in tolleranza.
        let deep = measure(&soup(&pocket(8.2)), &want);
        assert!(values(&deep, floor).iter().all(|d| near(*d, -0.2, 1e-4)) && near(deep.missing, 0.2, 1e-4) && deep.extra == 0.0);
        let shallow = measure(&soup(&pocket(7.8)), &want);
        assert!(values(&shallow, floor).iter().all(|d| near(*d, 0.2, 1e-4)) && near(shallow.extra, 0.2, 1e-4) && shallow.missing == 0.0);
        for o in [&deep, &shallow] { assert!(values(o, |p| p[2] > 19.99 || p[2] < 0.01).iter().all(|d| d.abs() < 1e-4)); }
        assert_eq!([0.01, -0.05, 0.06, -0.2, 0.3].map(|d| band(d, 0.05)), [0, 0, 1, -2, 3]);
        assert_eq!(band(-0.2, 0.25), 0);
    }

    /// Un rilievo tolto in mezzo a una faccia di due soli triangoli, con i vertici tutti a distanza zero: si vede, e
    /// il massimo è la sua altezza, non la distanza dal suo fianco. Lo stesso con una tasca stretta non fatta.
    #[test]
    fn missing_boss_and_uncut_slot_are_seen() {
        let plate = block([0.0; 3], [100.0, 80.0, 20.0]);
        let boss = plate.union(&block([48.0, 38.0, 19.0], [52.0, 42.0, 30.0]));
        let o = measure(&soup(&plate), &[model(&soup(&boss))]);
        let top = values(&o, |p| p[2] > 19.99 && p[0] > 48.2 && p[0] < 51.8 && p[1] > 38.2 && p[1] < 41.8);
        assert!(top.iter().all(|d| *d < -0.15) && top.iter().any(|d| *d < -1.5), "{top:?}");
        assert!(near(o.missing, 10.0, 1e-3) && o.extra == 0.0, "{} {}", o.missing, o.extra);
        let slot = plate.difference(&block([49.0, 10.0, 12.0], [51.0, 70.0, 25.0]));
        let o = measure(&soup(&plate), &[model(&soup(&slot))]);
        assert!(near(o.extra, 8.0, 1e-3) && o.missing == 0.0, "{} {}", o.missing, o.extra);
    }

    #[test]
    fn moved_turned_and_reversed_models_measure_the_same() {
        let t = ModelTransform { position: [12.0, -7.0, 30.0], rotation: [20.0, 35.0, -50.0], scale: 2.0 };
        // Il pezzo sta dove lo porta la trasformazione; il modello è nel suo sistema, dritto e con le facce rovesciate.
        let map = point_mapper(t);
        let stock: Vec<P> = soup(&pocket(8.1)).iter().map(|p| map(p.map(f64::from)).map(|x| x as f32)).collect();
        let straight = soup(&pocket(8.0));
        let reversed: Vec<P> = straight.as_chunks::<3>().0.iter().flat_map(|t| [t[0], t[2], t[1]]).collect();
        for soup in [straight, reversed] {
            let o = measure(&stock, &[Model { transform: t, ..model(&soup) }]);
            assert!(o.closed && near(o.missing, 0.2, 1e-3) && o.extra == 0.0, "{} {}", o.missing, o.extra);
            assert!(o.distance.iter().all(|d| f64::from(*d) > -0.2001 && f64::from(*d) <= o.least));
        }
    }

    #[test]
    fn open_model_has_no_sign() {
        let mut open = soup(&pocket(8.0));
        open.truncate(open.len() - 3);
        let o = measure(&soup(&pocket(8.2)), &[model(&open)]);
        assert!(!o.closed && o.missing == 0.0 && o.distance.iter().all(|d| *d >= 0.0));
        assert!(values(&o, floor).iter().all(|d| near(*d, 0.2, 1e-4)));
    }

    /// Diametro tornito 40,3 contro 40: 0,15 in più sul raggio. Con meno facce del grezzo un albero giusto resta in
    /// tolleranza: lo scarto può venire dalle facce del modello, e si dice quanto.
    #[test]
    fn turned_diameter() {
        let want = [model(&rod(20.0, 0.0, 60.0, 90))];
        let sag = 20.0 * (1.0 - (std::f64::consts::PI / 90.0).cos());
        let good = measure(&rod(20.0, 0.0, 60.0, 316), &want);
        assert!((good.extra, good.missing, good.notes(0.05).len()) == (0.0, 0.0, 0), "{} {}", good.extra, good.missing);
        for n in [12, 24, 48] {
            let sag = 20.0 * (1.0 - (std::f64::consts::PI / f64::from(n)).cos());
            let good = measure(&rod(20.0, 0.0, 60.0, 316), &[model(&rod(20.0, 0.0, 60.0, n as usize))]);
            assert!(good.least == 0.02 && good.curved > sag && good.curved < 1.4 * sag, "{n}: {} {sag}", good.curved);
            assert!((good.extra, good.missing) == (0.0, 0.0) && good.notes(0.05).is_empty() != good.unsure(0.05), "{n}: {} {}", good.extra, good.missing);
        }
        let big = measure(&rod(20.15, 0.0, 60.0, 316), &want);
        assert!(near(big.extra, 0.15, sag + 0.001) && big.missing == 0.0, "{}", big.extra);
        assert!(values(&big, |p| p[0].hypot(p[1]) > 20.0 && p[2] > 1.0 && p[2] < 59.0).iter().all(|d| near(*d, 0.15, sag + 0.001)));
        let small = measure(&rod(19.85, 0.0, 60.0, 316), &want);
        assert!(near(small.missing, 0.15, sag + 0.001) && small.extra == 0.0, "{}", small.missing);
    }

    /// Due modelli insieme, staccati, appoggiati e sovrapposti (uno rovesciato): il pezzo giusto è la loro unione, e le
    /// facce rimaste dentro non sono materiale in più.
    #[test]
    fn two_models_together() {
        let a = block([0.0; 3], [40.0, 40.0, 20.0]);
        for x in [60.0, 40.0, 25.0] {
            let b = block([x, 5.0, 0.0], [x + 40.0, 35.0, 20.0]);
            let reversed: Vec<P> = soup(&b).as_chunks::<3>().0.iter().flat_map(|t| [t[0], t[2], t[1]]).collect();
            let models = [model(&soup(&a)), model(&reversed)];
            let good = measure(&soup(&a.union(&b)), &models);
            assert!(good.closed && (good.extra, good.missing) == (0.0, 0.0), "{x}: {} {}", good.extra, good.missing);
            let cut = measure(&soup(&a.union(&b).difference(&block([-1.0, -1.0, 19.7], [120.0, 50.0, 30.0]))), &models);
            assert!(near(cut.missing, 0.3, 1e-3) && cut.extra == 0.0, "{x}: {} {}", cut.extra, cut.missing);
        }
        // Nello stesso file, come i corpi di uno STEP.
        let both: Vec<P> = [soup(&a), soup(&block([40.0, 5.0, 0.0], [80.0, 35.0, 20.0]))].concat();
        let good = measure(&soup(&a.union(&block([40.0, 5.0, 0.0], [80.0, 35.0, 20.0]))), &[model(&both)]);
        assert!(good.closed && (good.extra, good.missing) == (0.0, 0.0), "{} {} {}", good.closed, good.extra, good.missing);
    }

    fn cone(r: f64, h: f64, x: f64, y: f64, z: f64) -> Manifold { Manifold::cylinder(h, r, 0.0, 64).translate(V::new(x, y, z)) }

    /// Facce piane vere a pochi gradi l'una dall'altra non sono una curva: una tasca o un diametro sbagliati si vedono
    /// lo stesso, vicino e lontano.
    #[test]
    fn shallow_planes_hide_nothing() {
        let wedge = Manifold::cube(V::new(30.0, 160.0, 50.0), false).rotate(0.0, -10.0, 0.0).translate(V::new(85.0, -40.0, 19.0));
        let part = |deep: f64| pocket(deep).difference(&wedge);
        let o = measure(&soup(&part(8.1)), &[model(&soup(&part(8.0)))]);
        assert!(o.curved == 0.0 && near(o.missing, 0.1, 1e-3) && o.extra == 0.0, "{} {} {}", o.curved, o.missing, o.extra);
        // Un tetto a due falde di 5°, tutto 0,1 troppo basso.
        let roof = |z: f64| { let slope = |a: f64, x: f64| Manifold::cube(V::new(200.0, 160.0, 50.0), true).translate(V::new(0.0, 0.0, 25.0)).rotate(0.0, a, 0.0).translate(V::new(x, 40.0, z)); block([0.0; 3], [100.0, 80.0, 40.0]).difference(&slope(5.0, 50.0)).difference(&slope(-5.0, 50.0)) };
        let o = measure(&soup(&roof(19.9)), &[model(&soup(&roof(20.0)))]);
        assert!(o.curved == 0.0 && near(o.missing, 0.1, 1e-2) && o.extra == 0.0, "{} {} {}", o.curved, o.missing, o.extra);
        // Albero con un cono di 10°: il cilindro ha solo l'errore dei suoi lati.
        let shaft = |r: f64| Manifold::cylinder(60.0, r, r, 180).union(&Manifold::cylinder(60.0, 20.0, 20.0 + 60.0 * 10f64.to_radians().tan(), 180).translate(V::new(0.0, 0.0, 60.0)));
        let o = measure(&soup(&shaft(20.1)), &[model(&soup(&shaft(20.0)))]);
        assert!(o.curved < 0.01 && near(o.extra, 0.1, 5e-3) && o.missing == 0.0, "{} {} {}", o.curved, o.missing, o.extra);
    }

    /// Con lo stack che serve al kernel.
    fn deep(run: impl FnOnce() + Send + 'static) { std::thread::Builder::new().stack_size(256 << 20).spawn(run).unwrap().join().unwrap(); }
    use {cad_values::Vec3 as K, solidcraft_kernel_solidcore as k};
    fn k_box(lo: Vec3, hi: Vec3) -> k::Body { k::box_solid(K::new(lo[0], lo[1], lo[2]), K::new(hi[0], hi[1], hi[2])).unwrap() }
    fn k_rod(at: Vec3, r: f64, h: f64) -> k::Body { k::cylinder(K::new(at[0], at[1], at[2]), K::new(0.0, 0.0, 1.0), r, h).unwrap() }
    fn k_cut(a: &k::Body, b: &k::Body) -> k::Body { k::boolean(a, b, k::BoolOp::Cut).unwrap().unwrap() }
    /// Scritto e riletto come un file importato.
    fn step(b: &k::Body) -> Model {
        let text = k::step_export(&[b], "prova").unwrap().into_bytes();
        create_model("p", crate::model_import::read_in_background("p.step".into(), text).join().unwrap().unwrap().mesh, ModelRole::Part)
    }
    /// Con le facce larghe che aveva uno STEP importato con le versioni precedenti.
    fn old_step(b: &k::Body) -> Model {
        let m = b.mesh(&k::display_tolerance(b.size())).unwrap();
        let flat = |v: &[K]| v.iter().flat_map(|p| [p.x as f32, p.y as f32, p.z as f32]).collect::<Vec<_>>();
        create_model("p", Mesh { positions: flat(&m.positions), indices: Some(m.triangles.concat()), normals: Some(flat(&m.normals)), slack: None }, ModelRole::Part)
    }
    /// Quanta area, da 0 a 1, dei triangoli scelti da `at` è in una fascia `want` con la tolleranza di 0,05.
    fn share(o: &Outcome, want: impl Fn(i32) -> bool, at: impl Fn(Vec3) -> bool) -> f64 {
        let (mut some, mut all) = (0.0, 0.0);
        for (i, t) in o.positions.as_chunks::<3>().0.iter().enumerate().filter(|(_, t)| at(centre(t))) {
            let area = len(normal(&corners(t)));
            all += area;
            if want(o.band(i, 0.05)) { some += area; }
        }
        some / all
    }

    /// Le facce larghe di un foro grande di uno STEP valgono lì accanto e non sulla tasca lontana; il foro giusto non è
    /// fuori tolleranza, ma nemmeno certo.
    #[test]
    fn step_curves_count_only_nearby() {
        deep(|| {
            let plate = k_cut(&k_box([0.0; 3], [300.0, 200.0, 30.0]), &k_rod([100.0, 100.0, -5.0], 50.0, 50.0));
            let want = [old_step(&k_cut(&plate, &k_box([200.0, 50.0, 20.0], [280.0, 150.0, 60.0])))];
            let part = |deep: f64| block([0.0; 3], [300.0, 200.0, 30.0]).difference(&Manifold::cylinder(50.0, 50.0, 50.0, 720).translate(V::new(100.0, 100.0, -5.0))).difference(&block([200.0, 50.0, 30.0 - deep], [280.0, 150.0, 60.0]));
            let good = measure(&soup(&part(10.0)), &want);
            assert!((good.extra, good.missing) == (0.0, 0.0) && good.curved > 0.1 && good.step && good.notes(0.05).len() == 2, "{} {} {}", good.extra, good.missing, good.curved);
            assert!(good.summary(0.05).iter().all(|s| s.1.contains("nessuno oltre 0,")), "{:?}", good.summary(0.05));
            assert!(share(&good, |b| b == UNSURE, |p| (p[0] - 100.0).hypot(p[1] - 100.0) < 50.01) > 0.999 && share(&good, |b| b == 0, |p| p[0] > 160.0) > 0.999);
            // Con una tolleranza più larga del dubbio il verde torna certo.
            assert!(!good.unsure(0.5) && good.summary(0.5)[0].1.ends_with(": nessuno") && (0..good.distance.len()).all(|i| good.band(i, 0.5) == 0));
            let deep = measure(&soup(&part(10.15)), &want);
            assert!(deep.extra == 0.0 && near(deep.missing, 0.15, 1e-3), "{} {}", deep.extra, deep.missing);
        });
    }

    /// Facce che sembrano piane ma stanno per una superficie ondulata (`Mesh::slack`): mai verdi di certo, né rosse per un
    /// errore che può venire da loro; oltre si vede. Le altre facce dello stesso modello restano verdi. Un modello di una
    /// versione precedente, che non lo dice, va importato di nuovo.
    #[test]
    fn slack_faces_are_never_surely_right() {
        let plate = |h: f64| soup(&block([0.0; 3], [100.0, 80.0, h]));
        let mut want = model(&plate(20.0));
        let flat: Vec<P> = plate(20.0);
        want.mesh = Mesh {
            positions: flat.concat(), indices: None,
            normals: Some(flat.as_chunks::<3>().0.iter().flat_map(|t| { let n = normal(&corners(t)); [n.map(|x| (x / len(n)) as f32); 3].concat() }).collect()),
            slack: Some(flat.as_chunks::<3>().0.iter().map(|t| if t.iter().all(|p| p[2] == 20.0) { 0.4 } else { 0.0 }).collect()),
        };
        let top = |p: Vec3| p[2] > 19.0 && (1.0..99.0).contains(&p[0]) && (1.0..79.0).contains(&p[1]);
        for h in [20.0, 20.3, 19.7] {
            let o = measure(&plate(h), std::slice::from_ref(&want));
            assert!(o.unsure(0.05) && share(&o, |b| b == UNSURE, top) > 0.999 && share(&o, |b| b == 0, |p| p[2] < 18.0) > 0.999, "{h}");
            assert!((o.extra, o.missing) == (0.0, 0.0) && o.notes(0.05)[1].starts_with("Da una tolleranza di 0,42"), "{h}: {} {} {:?}", o.extra, o.missing, o.notes(0.05));
        }
        let o = measure(&plate(20.6), std::slice::from_ref(&want));
        assert!(near(o.extra, 0.6, 1e-3) && share(&o, |b| b > 0, top) > 0.999, "{}", o.extra);
        want.mesh.slack = None;
        let o = measure(&plate(20.0), &[want]);
        assert!(!o.unsure(0.05) && o.notes(0.05).len() == 1 && o.notes(0.05)[0].contains("importalo di nuovo"), "{:?}", o.notes(0.05));
    }

    /// Alberi, fori e un raggio grande da STEP: un decimo in più o in meno sul raggio si vede su tutta la superficie, e ciò
    /// che è giusto è tutto verde, di certo.
    #[test]
    fn step_shafts_and_holes_show_a_tenth() {
        deep(|| {
            // Le facce del modello, dentro un albero e fuori da un foro, si aggiungono all'errore di al più tanto.
            let slack = 0.012;
            let check = |name: &str, o: &Outcome, e: f64, on: &dyn Fn(Vec3) -> bool| {
                // Un decimo è il confine fra due fasce: conta che siano dalla parte giusta.
                let right = share(o, |b| b.signum() == band(e, 0.05).signum(), on);
                assert!(!o.unsure(0.05) && o.notes(0.05).is_empty() && right > 0.999, "{name}: {:?} {right}", o.summary(0.05));
                for (got, want) in [(o.extra, e.max(0.0)), (o.missing, (-e).max(0.0))] { assert!(if want == 0.0 { got == 0.0 } else { near(got, want, slack) }, "{name}: {got} {want}"); }
            };
            for (r, h, errors) in [(20.0, 150.0, vec![0.0, -0.1, -0.15, 0.1]), (100.0, 40.0, vec![0.0, -0.1, 0.1]), (400.0, 100.0, vec![0.0, -0.1, 0.1])] {
                let want = step(&k_rod([0.0; 3], r, h));
                for e in errors { check(&format!("albero R{r} {e:+}"), &measure(&rod(r + e, 0.0, h, 720), std::slice::from_ref(&want)), e, &|p| p[2] > 0.5 && p[2] < h - 0.5); }
            }
            // Più stretta di così non è certo nemmeno con le facce fitte: importare di nuovo non servirebbe.
            let o = measure(&rod(20.0, 0.0, 150.0, 720), &[step(&k_rod([0.0; 3], 20.0, 150.0))]);
            assert!(o.unsure(0.02) && share(&o, |b| b == 0, |_| true) > 0.999 && o.band(0, 0.02) == UNSURE && o.notes(0.02)[1].starts_with("Da una tolleranza di 0,029 mm"), "{:?}", o.notes(0.02));
            for (x, y, r) in [(200.0, 150.0, 15.0), (300.0, 200.0, 25.0), (600.0, 400.0, 60.0)] {
                let want = step(&k_cut(&k_box([0.0; 3], [x, y, 20.0]), &k_rod([x / 2.0, y / 2.0, -5.0], r, 40.0)));
                for e in [0.0, 0.1] {
                    let part = block([0.0; 3], [x, y, 20.0]).difference(&Manifold::cylinder(40.0, r - e, r - e, 720).translate(V::new(x / 2.0, y / 2.0, -5.0)));
                    check(&format!("foro R{r} {e:+}"), &measure(&soup(&part), std::slice::from_ref(&want)), e, &|p| p[2] > 0.5 && p[2] < 19.5 && (p[0] - x / 2.0).hypot(p[1] - y / 2.0) < r + 0.01);
                }
            }
        });
    }

    /// I massimi arrivano alle punte, anche su un pezzo grande dove i triangoli del confronto sono larghi, e dicono dove.
    #[test]
    fn maxima_reach_the_tips() {
        for size in [100.0, 1000.0] {
            let plate = block([0.0; 3], [size, size, 20.0]);
            let o = measure(&soup(&plate), &[model(&soup(&plate.union(&cone(3.0, 12.0, size / 2.0, size / 2.0, 19.0))))]);
            assert!(near(o.missing, 11.0, 1e-3) && o.extra == 0.0 && o.at[1] == [size / 2.0, size / 2.0, 31.0], "{size}: {} {:?}", o.missing, o.at);
            assert_eq!(o.summary(0.05)[1].1, "Mancante: fino a 11 mm");
        }
    }

    /// Un modello a cui manca un triangolo non ha dentro e fuori, ma quanto è lontano dal pezzo si misura lo stesso.
    #[test]
    fn open_model_measures_the_whole_boss() {
        let plate = block([0.0; 3], [100.0, 80.0, 20.0]);
        // Un'intaccatura di un decimo sul fondo, senza uno dei triangoli del suo fondello.
        let want = plate.union(&block([48.0, 38.0, 19.0], [52.0, 42.0, 30.0])).difference(&block([10.0, 10.0, -1.0], [10.2, 10.2, 0.1]));
        let mut want = soup(&want);
        let at = want.as_chunks::<3>().0.iter().position(|t| t.iter().all(|p| (p[2] - 0.1).abs() < 1e-6)).unwrap();
        want.drain(at * 3..at * 3 + 3);
        let o = measure(&soup(&plate), &[model(&want)]);
        assert!(!o.closed && near(o.extra, 10.0, 1e-3) && o.missing == 0.0, "{} {}", o.extra, o.missing);
    }

    /// Un grezzo da un modello a pochi lati: la superficie mai lavorata è giusta come quella del suo modello. Dove si è
    /// tagliato troppo si vede.
    #[test]
    fn coarse_stock_model() {
        let (raw, want) = (rod(50.0, 0.0, 60.0, 48), model(&rod(50.0, 0.0, 60.0, 360)));
        let parts = Parts::new(std::slice::from_ref(&want), &[model(&raw)]);
        let run = |stock: &[P]| compare(stock, &parts, 0.02, false, &AtomicBool::new(false)).unwrap();
        let good = run(&raw);
        assert!((good.extra, good.missing) == (0.0, 0.0) && good.curved > 0.1, "{} {} {}", good.extra, good.missing, good.curved);
        assert!(measure(&raw, &[want]).missing > 0.1);
        let cut = run(&soup(&closed_solid(raw.concat()).unwrap().difference(&block([-10.0, -60.0, 59.0], [10.0, 60.0, 70.0]))));
        assert!(near(cut.missing, 1.0, 1e-2) && cut.extra == 0.0, "{} {}", cut.extra, cut.missing);
    }

    /// Nello stesso file un corpo rovesciato sopra uno dritto è materiale; una superficie rovesciata tutta dentro è un vuoto.
    #[test]
    fn reversed_body_and_cavity_in_one_file() {
        let back = |s: Vec<P>| -> Vec<P> { s.as_chunks::<3>().0.iter().flat_map(|t| [t[0], t[2], t[1]]).collect() };
        let (a, b) = (block([0.0; 3], [60.0, 40.0, 20.0]), block([30.0, 5.0, -5.0], [90.0, 35.0, 25.0]));
        let hole = block([40.0, 10.0, 10.0], [50.0, 30.0, 40.0]);
        for file in [[soup(&a), back(soup(&b))].concat(), [back(soup(&a)), soup(&b)].concat()] {
            let want = [model(&file)];
            let good = measure(&soup(&a.union(&b)), &want);
            assert!(good.closed && (good.extra, good.missing) == (0.0, 0.0), "{} {}", good.extra, good.missing);
            let cut = measure(&soup(&a.union(&b).difference(&hole)), &want);
            assert!(near(cut.missing, 10.0, 1e-3) && cut.extra == 0.0, "{} {}", cut.extra, cut.missing);
        }
        let hollow = soup(&a.difference(&block([10.0, 10.0, 6.0], [30.0, 30.0, 14.0])));
        for file in [hollow.clone(), back(hollow)] {
            let o = measure(&soup(&a), &[model(&file)]);
            assert!(o.closed && near(o.extra, 10.0, 1e-3) && o.missing == 0.0, "{} {}", o.extra, o.missing);
        }
    }

    /// Tornio: la barra oltre il pezzo finito non conta, un diametro sbagliato sì. Sulla fresa conta tutto.
    #[test]
    fn bar_beyond_the_part() {
        let parts = Parts::new(&[model(&rod(20.0, -60.0, 0.0, 180))], &[]);
        let stock = soup(&Manifold::cylinder(60.0, 20.15, 20.15, 316).translate(V::new(0.0, 0.0, -60.0)).union(&Manifold::cylinder(30.0, 30.0, 30.0, 316).translate(V::new(0.0, 0.0, -90.0))));
        let run = |lathe: bool| compare(&stock, &parts, 0.02, lathe, &AtomicBool::new(false)).unwrap();
        let o = run(true);
        assert!(o.bar == Some(-60.0) && near(o.extra, 0.15, 5e-3) && o.missing == 0.0, "{:?} {} {}", o.bar, o.extra, o.missing);
        assert!(run(false).extra > 29.0);
    }

    /// Non resta materiale: niente numeri infiniti. Un modello altrove si dice.
    #[test]
    fn nothing_left_and_model_elsewhere() {
        let want = [model(&soup(&pocket(8.0)))];
        let none = measure(&[], &want);
        assert!(none.positions.is_empty() && (none.extra, none.missing) == (0.0, 0.0));
        let far = [Model { transform: ModelTransform { position: [300.0, 0.0, 0.0], ..Default::default() }, ..want[0].clone() }];
        assert!(measure(&soup(&pocket(8.0)), &far).apart && !measure(&soup(&pocket(8.0)), &want).apart);
    }

    /// La suddivisione tiene la superficie e non apre fessure: ogni lato ha il suo gemello, come prima.
    #[test]
    fn split_has_no_cracks() {
        let whole = soup(&pocket(8.0));
        let fine = refine(&whole);
        assert!(fine.len() / 3 > 80_000 && fine.len() / 3 <= whole.len() / 3 + MAX_ADDED, "{}", fine.len() / 3);
        let mut sides = std::collections::HashMap::<_, i32>::new();
        let key = |p: P| p.map(f32::to_bits);
        for t in fine.as_chunks::<3>().0 { for k in 0..3 {
            let (a, b) = (key(t[k]), key(t[(k + 1) % 3]));
            if a < b { *sides.entry((a, b)).or_default() += 1 } else { *sides.entry((b, a)).or_default() -= 1 }
        } }
        assert!(sides.values().all(|n| *n == 0));
        let area = |s: &[P]| s.as_chunks::<3>().0.iter().map(|t| len(normal(&corners(t))) / 2.0).sum::<f64>();
        assert!(near(area(&fine), area(&whole), 1e-2));
    }

    /// La piastra STEP con 100 fori: le facce del modello si scostano dai fori veri di quanto dice `facet_errors`, molto
    /// meno del limite della tessellazione, e il modello risulta chiuso.
    #[test]
    fn step_model_knows_its_facets() {
        let bytes = std::fs::read(concat!(env!("CARGO_MANIFEST_DIR"), "/testdata/plate_100_holes.step")).unwrap();
        let mesh = crate::model_import::read_in_background("piastra.step".into(), bytes).join().unwrap().unwrap().mesh;
        // Fori Ø6 e angoli R4: il mezzo di ogni lato contro il cilindro che passa per i suoi estremi, con le loro normali.
        let at = |a: &[f32], i: usize| [0, 1, 2].map(|k| f64::from(a[i * 3 + k]));
        let normals = mesh.normals.clone().unwrap();
        let sag = crate::scene::triangles_of(&mesh).iter().flat_map(|t| [(t[0], t[1]), (t[1], t[2]), (t[2], t[0])]).map(|(a, b)| {
            let (p, q, turn) = (at(&mesh.positions, a), at(&mesh.positions, b), len(sub(at(&normals, b), at(&normals, a))));
            if turn < 1e-3 { return 0.0; }
            let r = (p[0] - q[0]).hypot(p[1] - q[1]) / turn;
            assert!((r - 3.0).abs() < 0.01 || (r - 4.0).abs() < 0.01, "{r}");
            r * (1.0 - (1.0 - turn * turn / 4.0).sqrt())
        }).fold(0.0, f64::max);
        // Le facce piane no.
        let errors = facet_errors(&mesh);
        let (worst, flat) = (errors.iter().fold(0f64, |a, e| a.max(*e)), errors.iter().filter(|e| **e < 1e-4).count());
        assert!(worst > sag && worst < 1.5 * sag && sag < 0.05 && flat > 100, "{worst} {sag} {flat}");
        assert!(Parts::new(&[create_model("piastra", mesh, ModelRole::Part)], &[]).closed);
    }

    /// Creste da sferica alte poco più della tolleranza minima: il bordo delle zone fuori è dappertutto e la suddivisione
    /// si ferma al tetto.
    #[test]
    fn scallops_stay_under_the_limit() {
        const N: usize = 260;
        let at = |i: usize, j: usize| { let (x, y) = (i as f64 * 0.4, j as f64 * 0.4); [x as f32, y as f32, (0.022 + 0.02 * (x * 2.0).sin() * (y * 2.0).cos()) as f32] };
        let stock: Vec<P> = (0..N * N).flat_map(|k| { let (i, j) = (k / N, k % N); [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j), at(i + 1, j + 1), at(i, j + 1)] }).collect();
        let o = measure(&stock, &[model(&soup(&block([-5.0, -5.0, -10.0], [110.0, 110.0, 0.0])))]);
        let n = o.distance.len();
        assert!(n > stock.len() / 3 && n <= stock.len() / 3 + 2 * MAX_ADDED, "{n}");
    }

    #[test]
    fn a_dropped_job_stops() {
        let want = [model(&soup(&pocket(8.0)))];
        assert!(compare(&soup(&pocket(8.0)), &Parts::new(&want, &[]), 0.02, false, &AtomicBool::new(true)).is_none());
    }
}
