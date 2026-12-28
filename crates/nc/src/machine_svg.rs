//! Anteprima 2D della macchina generata dalla sua definizione.
//! Vista isometrica dal davanti a destra; frecce doppie sul componente che si muove per ogni asse; assi rotativi sul
//! componente che ruota, nel piano perpendicolare al loro asse; terna dei versi positivi di programmazione.
//! L'SVG usa le classi `ms-*`: i colori li dà chi lo disegna.

use crate::js;
use crate::machines::{axis, rotary_axes_for, Axis, AxisKind, Machine};
use std::sync::atomic::{AtomicU64, Ordering};

type P3 = [f64; 3];
type P2 = [f64; 2];
#[derive(Clone, Copy, PartialEq)]
enum Dir { X, Y, Z }
#[derive(Clone, Copy, PartialEq)]
enum T { Poly, Hull, Dash, Grid, Line, Arc }
struct Item { t: T, cls: String, pts: Vec<P3>, color: &'static str, both: bool, label: String, label_at: f64, label_pt: Option<P3> }
fn item(t: T, cls: String, pts: Vec<P3>) -> Item { Item { t, cls, pts, color: "", both: false, label: String::new(), label_at: 0.5, label_pt: None } }

const AXIS_COLOR: [(&str, &str); 4] = [("X", "#ff453a"), ("Y", "#30d158"), ("Z", "#0a84ff"), ("R", "#ff9500")];
fn color(name: &str) -> &'static str { AXIS_COLOR.iter().find(|(k, _)| *k == name).unwrap().1 }
fn project([x, y, z]: P3) -> P2 {
    let (r, s6) = (std::f64::consts::FRAC_1_SQRT_2, 6f64.sqrt());
    let u = [-1.0 / s6, 1.0 / s6, 2.0 / s6];
    [x * r + y * r, -(x * u[0] + y * u[1] + z * u[2])]
}
fn unit(d: Dir) -> P3 { match d { Dir::X => [1.0, 0.0, 0.0], Dir::Y => [0.0, 1.0, 0.0], Dir::Z => [0.0, 0.0, 1.0] } }
fn add(a: P3, b: P3, k: f64) -> P3 { [a[0] + b[0] * k, a[1] + b[1] * k, a[2] + b[2] * k] }
fn clamp(v: f64, a: f64, b: f64) -> f64 { js::max(&[a, js::min(&[b, v])]) }
fn basis(d: Dir) -> (P3, P3) { match d { Dir::X => (unit(Dir::Y), unit(Dir::Z)), Dir::Y => (unit(Dir::Z), unit(Dir::X)), Dir::Z => (unit(Dir::X), unit(Dir::Y)) } }
fn circle(center: P3, d: Dir, r: f64, n: usize) -> Vec<P3> {
    let (e1, e2) = basis(d);
    (0..n).map(|k| { let t = k as f64 / n as f64 * std::f64::consts::PI * 2.0; add(add(center, e1, r * js::cos(t)), e2, r * js::sin(t)) }).collect()
}
fn hull(points: &[P2]) -> Vec<P2> {
    let mut p = points.to_vec();
    p.sort_by(|a, b| { let d = a[0] - b[0]; if d != 0.0 && !d.is_nan() { d } else { a[1] - b[1] }.partial_cmp(&0.0).unwrap_or(std::cmp::Ordering::Equal) });
    let cross = |o: P2, a: P2, b: P2| (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
    let chain = |pts: &mut dyn Iterator<Item = P2>| {
        let mut out: Vec<P2> = Vec::new();
        for q in pts { while out.len() > 1 && cross(out[out.len() - 2], out[out.len() - 1], q) <= 0.0 { out.pop(); } out.push(q); }
        out.pop();
        out
    };
    let mut h = chain(&mut p.iter().copied());
    h.extend(chain(&mut p.iter().rev().copied()));
    h
}
static SEQ: AtomicU64 = AtomicU64::new(0);

/// Raccoglie forme 3D, poi le proietta e le adatta alla dimensione richiesta. L'ordine è quello di disegno.
#[derive(Default)]
struct Scene { items: Vec<Item>, legend: Option<[P3; 3]> }
impl Scene {
    fn boxed(&mut self, [x0, y0, z0]: P3, [x1, y1, z1]: P3, cls: &str) {
        // Facce visibili da (+X, −Y, +Z): davanti, destra, sopra.
        self.items.push(item(T::Poly, format!("{cls} ms-front"), vec![[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]]));
        self.items.push(item(T::Poly, format!("{cls} ms-side"), vec![[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]]));
        self.items.push(item(T::Poly, format!("{cls} ms-top"), vec![[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]]));
    }
    /// Cilindro con asse lungo x/y/z: fianco (inviluppo convesso) e base visibile.
    fn cylinder(&mut self, center: P3, d: Dir, radius: f64, length: f64, cls: &str) {
        let (a, b) = (circle(center, d, radius, 36), circle(add(center, unit(d), length), d, radius, 36));
        self.items.push(item(T::Hull, format!("{cls} ms-side"), [a.clone(), b.clone()].concat()));
        // Base rivolta all'osservatore: verso +X, −Y o +Z.
        let front = if d == Dir::Y { if length < 0.0 { b } else { a } } else if length > 0.0 { b } else { a };
        self.items.push(item(T::Poly, format!("{cls} ms-top"), front));
    }
    /// Parallelepipedo da `o` lungo gli spigoli `a`, `b`, `c` comunque orientati: le facce rivolte all'osservatore.
    fn obox(&mut self, o: P3, a: P3, b: P3, c: P3, cls: &str) {
        let p = |i: f64, j: f64, k: f64| add(add(add(o, a, i), b, j), c, k);
        let mid = p(0.5, 0.5, 0.5);
        for f in [[p(0., 0., 1.), p(1., 0., 1.), p(1., 1., 1.), p(0., 1., 1.)], [p(0., 0., 0.), p(0., 1., 0.), p(1., 1., 0.), p(1., 0., 0.)],
                  [p(1., 0., 0.), p(1., 1., 0.), p(1., 1., 1.), p(1., 0., 1.)], [p(0., 0., 0.), p(0., 0., 1.), p(0., 1., 1.), p(0., 1., 0.)],
                  [p(0., 1., 0.), p(0., 1., 1.), p(1., 1., 1.), p(1., 1., 0.)], [p(0., 0., 0.), p(1., 0., 0.), p(1., 0., 1.), p(0., 0., 1.)]] {
            // Normale verso fuori: dal centro del corpo al centro della faccia; l'osservatore è verso (+X, −Y, +Z).
            let n = [0, 1, 2].map(|i| (f[0][i] + f[2][i]) / 2.0 - mid[i]);
            if n[0] - n[1] + n[2] <= 1e-9 { continue; }
            let side = if n[2] >= n[0].abs().max(n[1].abs()) { "ms-top" } else if -n[1] >= n[0] { "ms-front" } else { "ms-side" };
            self.items.push(item(T::Poly, format!("{cls} {side}"), f.to_vec()));
        }
    }
    fn travel(&mut self, a: P3, b: P3, name: &str, label: String, label_at: f64) {
        self.items.push(Item { color: color(name), both: true, label, label_at, ..item(T::Line, String::new(), vec![a, b]) });
    }
    /// Arco con freccia nel piano perpendicolare all'asse (verso positivo: mano destra). `sign` −1: asse macchina
    /// opposto all'asse del disegno.
    fn rotation(&mut self, center: P3, d: Dir, radius: f64, label: String, label_dir: Option<P3>, sign: f64) {
        let (e1, e2) = basis(d);
        let mut pts: Vec<P3> = (0..=40).map(|k| { let t = (35.0 + k as f64 / 40.0 * 285.0) * std::f64::consts::PI / 180.0; add(add(center, e1, radius * js::cos(t)), e2, radius * js::sin(t)) }).collect();
        if sign < 0.0 { pts.reverse(); }
        let label_pt = Some(add(center, label_dir.unwrap_or(e1), radius * 1.35));
        self.items.push(Item { color: color("R"), label, label_pt, ..item(T::Arc, String::new(), pts) });
    }
    fn dashed(&mut self, [x0, y0, z0]: P3, [x1, y1, z1]: P3) {
        let c = [[x0, y0, z0], [x1, y0, z0], [x1, y1, z0], [x0, y1, z0], [x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]];
        for (i, j) in [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)] { self.items.push(item(T::Dash, String::new(), vec![c[i], c[j]])); }
    }

    /// compact: anteprime piccole, solo la lettera dell'asse oltre l'estremo positivo, senza fondo.
    fn render(&self, width: f64, height: f64, margin: f64, labels: bool, compact: bool) -> String {
        let id = format!("ms{}", SEQ.fetch_add(1, Ordering::Relaxed) + 1);
        let proj: Vec<Vec<P2>> = self.items.iter().map(|it| it.pts.iter().map(|&p| project(p)).collect()).collect();
        let (mut min_x, mut min_y, mut max_x, mut max_y) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
        for &[x, y] in proj.iter().flatten() { if x < min_x { min_x = x; } if y < min_y { min_y = y; } if x > max_x { max_x = x; } if y > max_y { max_y = y; } }
        let pad = if labels { if compact { 8.0 } else { 14.0 } } else { 4.0 };
        let or1 = |v: f64| if v == 0.0 || v.is_nan() { 1.0 } else { v };
        let s = js::min(&[(width - 2.0 * (margin + pad)) / or1(max_x - min_x), (height - 2.0 * (margin + pad)) / or1(max_y - min_y)]);
        let (ox, oy) = ((width - (max_x - min_x) * s) / 2.0 - min_x * s, (height - (max_y - min_y) * s) / 2.0 - min_y * s);
        let tr = |[x, y]: P2| -> P2 { [js::num(&js::fixed(x * s + ox, 1)), js::num(&js::fixed(y * s + oy, 1))] };
        let pts = |arr: &[P2]| arr.iter().map(|&p| { let [x, y] = tr(p); format!("{},{}", js::fmt(x), js::fmt(y)) }).collect::<Vec<_>>().join(" ");
        let k = if compact { "4.2" } else { "6.5" };
        let marker = |name: &str, c: &str| format!(r#"<marker id="{id}{name}" viewBox="0 0 10 10" refX="8.5" refY="5" markerWidth="{k}" markerHeight="{k}" orient="auto-start-reverse"><path d="M0 0.5L10 5L0 9.5z" fill="{c}"/></marker>"#);
        // Solidi nell'ordine di inserimento (dal fondo verso l'osservatore), poi annotazioni sempre visibili.
        let (mut body, mut over, mut text) = (String::new(), String::new(), String::new());
        let mut placed: Vec<(f64, f64, f64)> = Vec::new();
        let mut put = |text: &mut String, x: f64, y: f64, value: &str, c: &str| *text += &label(x, y, value, c, &mut placed, width, height, compact);
        let seg = |cls: &str, p: &[P2]| { let (a, b) = (tr(p[0]), tr(p[1])); format!(r#"<line class="{cls}" x1="{}" y1="{}" x2="{}" y2="{}"/>"#, js::fmt(a[0]), js::fmt(a[1]), js::fmt(b[0]), js::fmt(b[1])) };
        for (it, p) in self.items.iter().zip(&proj) {
            match it.t {
                T::Poly => body += &format!(r#"<polygon class="ms-f {}" points="{}"/>"#, it.cls, pts(p)),
                T::Hull => body += &format!(r#"<polygon class="ms-f {}" points="{}"/>"#, it.cls, pts(&hull(p))),
                T::Grid => body += &seg("ms-grid", p),
                T::Dash => over += &seg("ms-dash", p),
                T::Line => {
                    let (a, b) = (tr(p[0]), tr(p[1]));
                    let key = AXIS_COLOR.iter().find(|(_, c)| *c == it.color).unwrap().0;
                    let start = if it.both { format!(r#" marker-start="url(#{id}{key})""#) } else { String::new() };
                    over += &format!(r#"<line class="ms-axis" x1="{}" y1="{}" x2="{}" y2="{}" stroke="{}" marker-end="url(#{id}{key})"{start}/>"#, js::fmt(a[0]), js::fmt(a[1]), js::fmt(b[0]), js::fmt(b[1]), it.color);
                    if labels && !it.label.is_empty() {
                        let k = if compact { 1.0 + 9.0 / js::max(&[1.0, (b[0] - a[0]).hypot(b[1] - a[1])]) } else { it.label_at };
                        put(&mut text, a[0] + (b[0] - a[0]) * k, a[1] + (b[1] - a[1]) * k, &it.label, it.color);
                    }
                }
                T::Arc => {
                    over += &format!(r#"<polyline class="ms-axis" points="{}" stroke="{}" fill="none" marker-end="url(#{id}R)"/>"#, pts(p), it.color);
                    if let (true, false, Some(lp)) = (labels, it.label.is_empty(), it.label_pt) { let [lx, ly] = tr(project(lp)); put(&mut text, lx, ly, &it.label, it.color); }
                }
            }
        }
        // Terna dei versi positivi di programmazione, fissa in alto a sinistra.
        if let Some(legend) = self.legend {
            let o = [margin + 6.0, margin + 30.0];
            for (n, v) in ["X", "Y", "Z"].into_iter().zip(legend) {
                let [dx, dy] = project(v);
                let c = color(n);
                over += &format!(r#"<line class="ms-axis" x1="{}" y1="{}" x2="{}" y2="{}" stroke="{c}" marker-end="url(#{id}{n})"/>"#,
                    js::fmt(o[0]), js::fmt(o[1]), js::fixed(o[0] + dx * 20.0, 1), js::fixed(o[1] + dy * 20.0, 1));
                text += &format!(r#"<text class="ms-legend" x="{}" y="{}" fill="{c}" text-anchor="middle">{n}</text>"#, js::fixed(o[0] + dx * 31.0, 1), js::fixed(o[1] + dy * 31.0 + 3.5, 1));
            }
        }
        let defs: String = AXIS_COLOR.iter().map(|(k, c)| marker(k, c)).collect();
        format!("<svg viewBox=\"0 0 {} {}\" class=\"machine-svg{}\" role=\"img\" aria-label=\"Schema della macchina\">\n      <defs>{defs}</defs>{body}{over}{text}</svg>",
            js::fmt(width), js::fmt(height), if compact { " ms-compact" } else { "" })
    }
}

/// Etichetta con fondo; se tocca un'etichetta già messa prova posizioni vicine (sopra, sotto, ai lati).
#[allow(clippy::too_many_arguments)]
fn label(x0: f64, y0: f64, value: &str, c: &str, placed: &mut Vec<(f64, f64, f64)>, width: f64, height: f64, compact: bool) -> String {
    let n = js::len(value) as f64;
    let (w, h) = if compact { (n * 6.0 + 2.0, 11.0) } else { (n * 6.1 + 8.0, 15.0) };
    let hits = |placed: &[(f64, f64, f64)], x: f64, y: f64| placed.iter().any(|&(bx, by, bw)| (bx - x).abs() < (bw + w) / 2.0 + 2.0 && (by - y).abs() < h + 1.0);
    let fit = |x: f64, y: f64| (clamp(x, w / 2.0 + 1.0, width - w / 2.0 - 1.0), clamp(y, h / 2.0 + 1.0, height - h / 2.0 - 1.0));
    let (mut x, mut y) = (x0, y0);
    for (dx, dy) in [(0.0, 0.0), (0.0, -h - 2.0), (0.0, h + 2.0), (w * 0.6, 0.0), (-w * 0.6, 0.0), (0.0, -2.0 * h - 4.0), (0.0, 2.0 * h + 4.0), (w * 0.6, -h - 2.0), (-w * 0.6, h + 2.0)] {
        (x, y) = fit(x0 + dx, y0 + dy);
        if !hits(placed, x, y) { break; }
    }
    placed.push((x, y, w));
    format!(r#"<g class="ms-label"><rect x="{}" y="{}" width="{}" height="15" rx="4"/><text x="{}" y="{}" fill="{c}" text-anchor="middle">{value}</text></g>"#,
        js::fixed(x - w / 2.0, 1), js::fixed(y - 8.0, 1), js::fixed(w, 1), js::fixed(x, 1), js::fixed(y + 3.5, 1))
}

fn fmt(v: f64) -> String { if v.is_finite() { js::fmt(js::round(v)).replacen('-', "−", 1) } else { "—".into() } }
/// Valore positivo finito o ripiego: l'anteprima si aggiorna mentre si digita (campi vuoti o parziali).
fn pos(v: f64, d: f64) -> f64 { if v.is_finite() && v > 0.0 { v } else { d } }
/// `v || d` di JavaScript per i numeri.
fn or(v: f64, d: f64) -> f64 { if v == 0.0 || v.is_nan() { d } else { v } }
fn on_head(a: &Axis) -> bool { matches!(&a.kind, AxisKind::Rotary { on, .. } if on == "head") }
fn rot_label(a: &Axis, detail: bool) -> String {
    if !detail { a.name.clone() } else if matches!(a.kind, AxisKind::Rotary { continuous: true, .. }) { format!("{} ∞", a.name) } else { format!("{} {}…{}°", a.name, fmt(a.min), fmt(a.max)) }
}
fn get<'a>(list: &[&'a Axis], n: &str) -> Option<&'a Axis> { list.iter().copied().find(|a| a.name == n) }

struct Ctx<'a> { tx: f64, ty: f64, tz: f64, big: f64, rot: Vec<&'a Axis>, detail: bool, router: bool, table_x: f64, table_y: f64 }
impl Ctx<'_> {
    fn lab(&self, n: &str, v: f64) -> String { if self.detail { format!("{n} {}", fmt(v)) } else { n.into() } }
    fn split(&self) -> (Vec<&Axis>, Vec<&Axis>) { self.rot.iter().copied().partition(|a| !on_head(a)) }
}

/// Schema della macchina. `detail` (predefinito: larghezza ≥ 220) aggiunge corse in mm, limiti dei rotativi,
/// inviluppo di lavoro e terna di programmazione.
pub fn machine_svg(m: &Machine, width: f64, height: f64, detail: Option<bool>) -> String {
    let detail = detail.unwrap_or(width >= 220.0);
    let mut sc = Scene::default();
    let travel = |n: &str| axis(m, n).map_or(0.0, |a| pos(a.max - a.min, 0.0));
    let (tx, ty, tz) = (js::max(&[50.0, travel("X")]), js::max(&[50.0, travel("Y")]), js::max(&[30.0, travel("Z")]));
    let rot = rotary_axes_for(&m.kinematics).iter().filter_map(|n| axis(m, n)).filter(|a| a.is_rotary()).collect();
    let c = Ctx { tx, ty, tz, big: js::max(&[tx, ty]), rot, detail, router: m.structure == "router", table_x: pos(m.table.x, 0.0), table_y: pos(m.table.y, 0.0) };
    match m.structure.as_str() {
        _ if crate::machines::is_lathe(m) => lathe(&mut sc, m, &c),
        "horizontal" => horizontal(&mut sc, &c),
        "gantry" | "router" => gantry(&mut sc, &c),
        _ => vertical(&mut sc, &c),
    }
    sc.render(width, height, if detail { 10.0 } else { 4.0 }, true, !detail)
}

/// Tornio, come il modello 3D della vista: mandrino lungo X con l'autocentrante a sinistra e la slitta X verso il davanti
/// (bancale piano) o in alto e indietro a 45° (inclinato); verticale con la piattaforma in basso e lo slittone dall'alto.
/// Misure dal raggio dell'autocentrante, le corse sono nelle frecce.
fn lathe(sc: &mut Scene, m: &Machine, c: &Ctx) {
    let r = clamp(m.chuck.map_or(250.0, |ch| ch.diameter) / 2.0, 40.0, 600.0);
    let spin = axis(m, "C").filter(|a| a.is_rotary());
    if m.structure == "lathe-vertical" {
        sc.boxed([-1.7 * r, -1.7 * r, -1.2 * r], [3.6 * r, 2.4 * r, -0.6 * r], "ms-base");
        sc.boxed([-1.7 * r, 1.6 * r, -0.6 * r], [-1.2 * r, 2.2 * r, 3.4 * r], "ms-col");
        sc.boxed([-1.2 * r, 1.6 * r, 2.4 * r], [3.1 * r, 2.0 * r, 3.0 * r], "ms-col");
        sc.boxed([3.1 * r, 1.6 * r, -0.6 * r], [3.6 * r, 2.2 * r, 3.4 * r], "ms-col");
        sc.boxed([0.45 * r, 0.3 * r, 2.3 * r], [1.35 * r, 1.6 * r, 3.1 * r], "ms-saddle");
        sc.cylinder([0.0, 0.0, -0.6 * r], Dir::Z, 1.15 * r, 0.3 * r, "ms-saddle");
        sc.cylinder([0.0, 0.0, -0.3 * r], Dir::Z, r, 0.3 * r, "ms-rot");
        sc.cylinder([0.0, 0.0, 0.0], Dir::Z, 0.32 * r, r, "ms-table");
        sc.boxed([0.6 * r, -0.3 * r, 1.3 * r], [1.2 * r, 0.3 * r, 3.3 * r], "ms-head");
        sc.cylinder([0.9 * r, 0.0, 1.0 * r], Dir::Z, 0.08 * r, 0.3 * r, "ms-tool");
        sc.travel([0.2 * r, 0.3 * r, 3.2 * r], [2.6 * r, 0.3 * r, 3.2 * r], "X", c.lab("X", c.tx), 0.8);
        sc.travel([1.3 * r, -0.3 * r, 1.4 * r], [1.3 * r, -0.3 * r, 3.0 * r], "Z", c.lab("Z", c.tz), 0.5);
        if let Some(a) = spin { sc.rotation([0.0, 0.0, 0.05 * r], Dir::Z, 1.35 * r, rot_label(a, c.detail), None, 1.0); }
        return;
    }
    // Nel sistema della macchina: x sul raggio (verso la torretta), z lungo il mandrino; `k`: lato del bancale in y.
    let (xs, zs) = if m.structure == "lathe-flat" { ([0.0, -1.0, 0.0], [1.0, 0.0, 0.0]) } else { ([0.0, std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2], [1.0, 0.0, 0.0]) };
    let ys = [zs[1] * xs[2] - zs[2] * xs[1], zs[2] * xs[0] - zs[0] * xs[2], zs[0] * xs[1] - zs[1] * xs[0]];
    let k = if ys[2] > 0.0 { -1.0 } else { 1.0 };
    let at = |x: f64, y: f64, z: f64| add(add(add([0.0; 3], xs, x), ys, k * y), zs, z);
    let obox = |sc: &mut Scene, lo: P3, hi: P3, cls: &str| sc.obox(at(lo[0], lo[1], lo[2]), add([0.0; 3], xs, hi[0] - lo[0]), add([0.0; 3], ys, k * (hi[1] - lo[1])), add([0.0; 3], zs, hi[2] - lo[2]), cls);
    let (pf, pb) = { let (a, b) = (at(-r, 1.25 * r, 0.0), at(3.6 * r, 1.25 * r, 0.0)); if a[1] < b[1] { (a, b) } else { (b, a) } };
    let zt = js::min(&[pf[2], pb[2]]);
    let (x0, x1) = (-3.4 * r, 4.6 * r);
    sc.boxed([x0, js::min(&[pf[1], -1.35 * r]) - 0.3 * r, zt - 1.2 * r], [x1, js::max(&[pb[1], 1.35 * r]) + 0.2 * r, zt], "ms-base");
    if pb[2] > zt + 1.0 {
        sc.items.push(item(T::Poly, "ms-base ms-top".into(), vec![[x0, pf[1], pf[2]], [x1, pf[1], pf[2]], [x1, pb[1], pb[2]], [x0, pb[1], pb[2]]]));
        sc.items.push(item(T::Poly, "ms-base ms-side".into(), vec![[x1, pf[1], zt], [x1, pb[1], zt], [x1, pb[1], pb[2]]]));
    }
    // Inclinato: la testa arriva indietro fino al piano del bancale.
    let back = if ys[1].abs() > 0.1 { js::max(&[1.35 * r, (k * 1.25 * r - ys[2] * 1.4 * r) / ys[1]]) } else { 1.35 * r };
    sc.boxed([-3.2 * r, -1.35 * r, zt], [-0.9 * r, back, 1.4 * r], "ms-col");
    let spindle = |sc: &mut Scene| {
        sc.cylinder([-0.9 * r, 0.0, 0.0], Dir::X, r, 0.5 * r, "ms-rot");
        sc.cylinder([-0.4 * r, 0.0, 0.0], Dir::X, 0.32 * r, 2.2 * r, "ms-table");
    };
    // La torretta davanti al pezzo (bancale piano) si disegna dopo.
    if k > 0.0 { spindle(sc); }
    obox(sc, [-0.8 * r, 0.95 * r, 0.2 * r], [3.4 * r, 1.25 * r, 1.8 * r], "ms-saddle");
    obox(sc, [1.2 * r, 0.75 * r, 0.3 * r], [2.6 * r, 0.95 * r, 1.7 * r], "ms-saddle");
    obox(sc, [1.45 * r, -0.45 * r, 0.75 * r], [2.35 * r, 0.75 * r, 1.6 * r], "ms-head");
    sc.cylinder(at(1.9 * r, 0.0, 0.75 * r), Dir::X, 0.75 * r, -0.4 * r, "ms-rot");
    obox(sc, [0.32 * r, -0.08 * r, 0.4 * r], [1.15 * r, 0.08 * r, 0.55 * r], "ms-tool");
    if k < 0.0 { spindle(sc); }
    sc.travel([-0.3 * r, pf[1], pf[2]], [4.0 * r, pf[1], pf[2]], "Z", c.lab("Z", c.tz), 0.5);
    sc.travel(at(0.6 * r, 0.95 * r, 0.1 * r), at(3.2 * r, 0.95 * r, 0.1 * r), "X", c.lab("X", c.tx), 0.8);
    if let Some(a) = spin { sc.rotation([-0.38 * r, 0.0, 0.0], Dir::X, 1.25 * r, rot_label(a, c.detail), Some([0.0, -0.7, 0.7]), 1.0); }
}

/// Centro verticale a montante: tavola X/Y (sella), testa Z sul montante.
fn vertical(sc: &mut Scene, c: &Ctx) {
    let (tx, ty, tz) = (c.tx, c.ty, c.tz);
    let (table_rot, head_rot) = c.split();
    let cradle = trunnion(&table_rot, c, tx);
    // Con la culla la tavola è il piatto C: la slitta X porta i due supporti.
    let tx_ = cradle.as_ref().map_or_else(|| js::max(&[or(c.table_x, tx * 1.25), tx * 0.6]), |t| t.l);
    let ty_ = cradle.as_ref().map_or_else(|| js::max(&[or(c.table_y, ty * 1.1), ty * 0.6]), |t| t.w);
    let th = clamp(ty_ * 0.1, 30.0, 120.0);
    let (sh, bh) = (th * 0.9, th * 1.4);
    let (gap, col_d, col_w) = (clamp(ty * 0.18, 60.0, 260.0), clamp(ty * 0.7, 220.0, 900.0), clamp(tx_ * 0.42, 220.0, 1100.0));
    let cf = ty_ / 2.0 + gap; // faccia anteriore del montante
    let sr = clamp(c.big * 0.045, 35.0, 95.0);
    let (sp_len, h_h, h_w) = (sr * 2.2, clamp(tz * 0.45, 180.0, 600.0), col_w * 0.72);
    let fixture_h = match &cradle { Some(t) => t.top, None if !table_rot.is_empty() => clamp(ty_ * 0.35, 120.0, 380.0), None => 0.0 };
    let nose = fixture_h + clamp(tz * 0.35, 90.0, 420.0);
    let head_z0 = nose + sp_len;
    let col_top = head_z0 + js::max(&[h_h, tz]) + 60.0;
    let z_base = -th - sh;
    let wide = js::max(&[tx_, col_w]);
    sc.boxed([-wide * 0.62, -ty_ * 0.75, z_base - bh], [wide * 0.62, cf + col_d, z_base], "ms-base");
    sc.boxed([-col_w / 2.0, cf, z_base], [col_w / 2.0, cf + col_d, col_top], "ms-col");
    sc.boxed([-tx_ * 0.3, -ty_ * 0.55, z_base], [tx_ * 0.3, ty_ * 0.55, -th], "ms-saddle");
    sc.boxed([-tx_ / 2.0, -ty_ / 2.0, -th], [tx_ / 2.0, ty_ / 2.0, 0.0], "ms-table");
    if c.detail && table_rot.is_empty() { sc.dashed([-tx / 2.0, -ty / 2.0, 0.0], [tx / 2.0, ty / 2.0, js::min(&[tz, nose * 0.95])]); }
    // Corse: X sulla tavola, Y sulla sella, Z sulla testa.
    sc.travel([-tx / 2.0, -ty_ / 2.0, -th * 0.5], [tx / 2.0, -ty_ / 2.0, -th * 0.5], "X", c.lab("X", tx), if cradle.is_some() { 0.15 } else { 0.5 });
    sc.travel([tx_ * 0.3, -ty / 2.0, -th - sh * 0.5], [tx_ * 0.3, ty / 2.0, -th - sh * 0.5], "Y", c.lab("Y", ty), 0.8);
    match &cradle { Some(t) => draw_trunnion(sc, t, 0.0, c.detail), None => table_rotary(sc, &table_rot, tx_, ty_, 0.0, fixture_h, c.detail) }
    sc.boxed([-h_w / 2.0, -sr * 1.7, head_z0], [h_w / 2.0, cf, head_z0 + h_h], "ms-head");
    // La testa scorre sul montante: la corsa Z è sulla sua faccia destra.
    sc.travel([col_w / 2.0, cf + col_d * 0.18, head_z0], [col_w / 2.0, cf + col_d * 0.18, head_z0 + tz], "Z", c.lab("Z", tz), 0.5);
    spindle_down(sc, &head_rot, 0.0, 0.0, head_z0, nose, sr, c.detail);
    if c.detail { sc.legend = Some([unit(Dir::X), unit(Dir::Y), unit(Dir::Z)]); }
}

/// Centro orizzontale: mandrino lungo Z orizzontale, Y verticale, pallet girevole B.
fn horizontal(sc: &mut Scene, c: &Ctx) {
    // Assi macchina → mondo: X = x, Y = verticale, Z = profondità (verso il montante = Z+).
    let (tx, ty, tz) = (c.tx, c.ty, c.tz);
    let p = clamp(js::min(&[or(c.table_x, tx), or(c.table_y, tx)]), 200.0, 2000.0);
    let (th, gap) = (clamp(p * 0.35, 120.0, 600.0), clamp(tz * 0.35, 120.0, 700.0));
    let (col_w, col_d) = (clamp(tx * 0.5, 300.0, 1400.0), clamp(p * 0.8, 300.0, 1200.0));
    let col_h = th + ty + p * 0.6;
    let (cf, sr, h_h) = (p / 2.0 + gap + tz * 0.4, clamp(p * 0.09, 40.0, 110.0), clamp(ty * 0.35, 200.0, 500.0));
    let h_w = col_w * 0.7;
    let wide = js::max(&[p, tx]);
    sc.boxed([-wide * 0.7, -p * 0.8, -160.0], [wide * 0.7, cf + col_d + 60.0, 0.0], "ms-base");
    sc.boxed([-col_w / 2.0, cf, 0.0], [col_w / 2.0, cf + col_d, col_h], "ms-col");
    let (sy, hp) = (th + p * 0.5, clamp(gap * 0.45, 80.0, 400.0));
    sc.boxed([-h_w / 2.0, cf - hp, sy - h_h / 2.0], [h_w / 2.0, cf, sy + h_h / 2.0], "ms-head");
    sc.cylinder([0.0, cf - hp, sy], Dir::Y, sr, -gap * 0.45, "ms-spindle");
    sc.cylinder([0.0, cf - hp - gap * 0.45, sy], Dir::Y, sr * 0.22, -gap * 0.25, "ms-tool");
    sc.travel([-tx / 2.0, cf - 10.0, 0.0], [tx / 2.0, cf - 10.0, 0.0], "X", c.lab("X", tx), 0.85);
    sc.travel([col_w / 2.0, cf + col_d * 0.25, th], [col_w / 2.0, cf + col_d * 0.25, th + ty], "Y", c.lab("Y", ty), 0.5);
    sc.travel([wide * 0.7, cf - tz * 0.6, -80.0], [wide * 0.7, cf + tz * 0.4, -80.0], "Z", c.lab("Z", tz), 0.5);
    // Tavola girevole con pallet: B ruota attorno all'asse verticale (Y macchina).
    sc.cylinder([0.0; 3], Dir::Z, p * 0.42, th * 0.85, "ms-saddle");
    sc.boxed([-p / 2.0, -p / 2.0, th * 0.85], [p / 2.0, p / 2.0, th], "ms-table");
    for a in &c.rot {
        match a.name.as_str() {
            "B" => sc.rotation([0.0, 0.0, th + p * 0.12], Dir::Z, p * 0.62, rot_label(a, c.detail), Some([-0.7, -0.7, 0.0]), 1.0),
            "A" => sc.rotation([p * 0.62, 0.0, sy], Dir::X, p * 0.25, rot_label(a, c.detail), None, -1.0),
            _ => sc.rotation([0.0, -p * 0.62, sy], Dir::Y, p * 0.25, rot_label(a, c.detail), None, 1.0),
        }
    }
    // ISO 841: Z+ = l'utensile si allontana dal pezzo (verso il montante); Y+ in alto; X+ verso sinistra per l'operatore.
    if c.detail { sc.legend = Some([[-1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0, 0.0]]); }
}

/// Portale e pantografo: X ponte sul basamento, Y carro sulla traversa, Z slittone.
fn gantry(sc: &mut Scene, c: &Ctx) {
    let (tx, ty, tz, router) = (c.tx, c.ty, c.tz, c.router);
    let (tx_, ty_) = (js::max(&[or(c.table_x, tx), tx * 0.8]), js::max(&[or(c.table_y, ty), ty * 0.8]));
    let th = if router { clamp(ty_ * 0.06, 40.0, 120.0) } else { clamp(ty_ * 0.12, 80.0, 300.0) };
    let (leg_w, leg_d) = (clamp(tx_ * if router { 0.05 } else { 0.08 }, 70.0, 350.0), clamp(ty_ * 0.1, 80.0, 300.0));
    let (table_rot, head_rot) = c.split();
    let cradle = trunnion(&table_rot, c, js::min(&[tx_, ty_]) * 0.5);
    let fixture_h = match &cradle { Some(t) => t.top, None if !table_rot.is_empty() => clamp(ty_ * 0.25, 120.0, 500.0), None => 0.0 };
    let sr = clamp(c.big * if router { 0.02 } else { 0.03 }, 30.0, 110.0);
    let sp_len = sr * 2.2;
    let nose = fixture_h + clamp(tz * 0.35, 40.0, 500.0);
    let (beam_z0, beam_h, beam_w) = (nose + sp_len + tz * 0.75 + 80.0, clamp(ty_ * if router { 0.1 } else { 0.16 }, 80.0, 500.0), leg_w * 1.1);
    let y_leg = ty_ / 2.0 + leg_d * 0.8;
    sc.boxed([-tx_ / 2.0 - leg_w, -y_leg - leg_d, -th - th * 1.2], [tx_ / 2.0 + leg_w, y_leg + leg_d, -th], "ms-base");
    sc.boxed([-leg_w / 2.0, y_leg, -th], [leg_w / 2.0, y_leg + leg_d, beam_z0], "ms-col");
    sc.boxed([-tx_ / 2.0, -ty_ / 2.0, -th], [tx_ / 2.0, ty_ / 2.0, 0.0], "ms-table");
    if router {
        for k in 1..10 {
            let x = -tx_ / 2.0 + tx_ * k as f64 / 10.0;
            sc.items.push(item(T::Grid, String::new(), vec![[x, -ty_ / 2.0, 0.0], [x, ty_ / 2.0, 0.0]]));
        }
    }
    match &cradle { Some(t) => draw_trunnion(sc, t, 0.0, c.detail), None => table_rotary(sc, &table_rot, tx_, ty_, 0.0, fixture_h, c.detail) }
    sc.travel([-tx / 2.0, -y_leg - leg_d, -th * 1.6], [tx / 2.0, -y_leg - leg_d, -th * 1.6], "X", c.lab("X", tx), 0.5);
    sc.boxed([-leg_w / 2.0, -y_leg - leg_d, -th], [leg_w / 2.0, -y_leg, beam_z0], "ms-col");
    sc.boxed([-beam_w / 2.0, -y_leg - leg_d, beam_z0], [beam_w / 2.0, y_leg + leg_d, beam_z0 + beam_h], "ms-col");
    sc.travel([beam_w / 2.0, -ty / 2.0, beam_z0 + beam_h * 0.5], [beam_w / 2.0, ty / 2.0, beam_z0 + beam_h * 0.5], "Y", c.lab("Y", ty), 0.5);
    let (cw, cx) = (clamp(beam_w * 1.4, 120.0, 600.0), beam_w / 2.0);
    sc.boxed([cx, -cw / 2.0, beam_z0 - beam_h * 0.3], [cx + cw * 0.5, cw / 2.0, beam_z0 + beam_h * 1.05], "ms-saddle");
    let (rx, ram_w) = (cx + cw * 0.25 + sr * 1.3, sr * 2.4);
    sc.boxed([rx - ram_w / 2.0, -ram_w / 2.0, nose + sp_len], [rx + ram_w / 2.0, ram_w / 2.0, beam_z0 + beam_h * 1.3], "ms-head");
    sc.travel([rx + ram_w / 2.0, 0.0, nose + sp_len + 10.0], [rx + ram_w / 2.0, 0.0, nose + sp_len + 10.0 + tz], "Z", c.lab("Z", tz), 0.5);
    spindle_down(sc, &head_rot, rx, 0.0, nose + sp_len, nose, sr, c.detail);
    if c.detail { sc.legend = Some([unit(Dir::X), unit(Dir::Y), unit(Dir::Z)]); }
}

/// Culla basculante A/C o B/C: piatto C di diametro D, culla sotto il piatto, due supporti alle estremità dell'asse
/// di basculamento (A lungo X, B lungo Y). Misure relative a D.
struct Trunnion<'a> { d: f64, tilt: &'static str, gap: f64, sup_w: f64, zc: f64, along: Dir, l: f64, w: f64, top: f64, list: Vec<&'a Axis> }
fn trunnion<'a>(list: &[&'a Axis], c: &Ctx, fallback: f64) -> Option<Trunnion<'a>> {
    let has = |n: &str| list.iter().any(|a| a.name == n);
    if !has("C") || !(has("A") || has("B")) { return None; }
    let d = clamp(js::min(&[or(c.table_x, fallback), or(c.table_y, fallback)]), 150.0, 2000.0);
    let tilt = if has("A") { "A" } else { "B" };
    let (gap, sup_w, zc) = (d * 0.05, d * 0.2, d * 0.62);
    Some(Trunnion { d, tilt, gap, sup_w, zc, along: if tilt == "A" { Dir::X } else { Dir::Y }, l: d + 2.0 * (gap + sup_w) + d * 0.12, w: d * 1.05, top: zc + d * 0.16, list: list.to_vec() })
}
fn draw_trunnion(sc: &mut Scene, t: &Trunnion, z: f64, detail: bool) {
    let Trunnion { d, gap, sup_w, zc, along, .. } = *t;
    let at = |u: f64, v: f64, w: f64| -> P3 { if along == Dir::X { [u, v, z + w] } else { [v, u, z + w] } };
    let boxed = |sc: &mut Scene, (u0, v0, w0): (f64, f64, f64), (u1, v1, w1): (f64, f64, f64), cls: &str| {
        let (a, b) = (at(u0, v0, w0), at(u1, v1, w1));
        sc.boxed([js::min(&[a[0], b[0]]), js::min(&[a[1], b[1]]), a[2]], [js::max(&[a[0], b[0]]), js::max(&[a[1], b[1]]), b[2]], cls);
    };
    let half = d / 2.0 + gap;
    let sup = |sc: &mut Scene, side: f64| boxed(sc, (side * half, -d * 0.32, 0.0), (side * (half + sup_w), d * 0.32, zc + d * 0.16), "ms-rot");
    // Il supporto lontano dall'osservatore va disegnato per primo: −X per A, +Y per B.
    let far = if along == Dir::X { -1.0 } else { 1.0 };
    sup(sc, far);
    boxed(sc, (-half, -d * 0.4, zc - d * 0.36), (half, d * 0.4, zc - d * 0.1), "ms-rot");
    sc.cylinder([0.0, 0.0, z + zc - d * 0.1], Dir::Z, d / 2.0, d * 0.1, "ms-table");
    sup(sc, -far);
    let end = at(-far * (half + sup_w + d * 0.02), 0.0, zc);
    sc.rotation(end, along, d * 0.2, rot_label(get(&t.list, t.tilt).unwrap(), detail), Some(if along == Dir::X { [1.0, 0.0, -0.5] } else { [0.0, -1.0, -0.5] }), 1.0);
    sc.rotation([0.0, 0.0, z + zc + 4.0], Dir::Z, d * 0.56, rot_label(get(&t.list, "C").unwrap(), detail), Some([-0.7, -0.7, 0.0]), 1.0);
}

/// Assi rotativi sulla tavola: divisore A o B, tavola girevole C.
fn table_rotary(sc: &mut Scene, list: &[&Axis], tx_: f64, ty_: f64, z: f64, h: f64, detail: bool) {
    if list.is_empty() { return; }
    let tilt = ["A", "B"].into_iter().find(|n| get(list, n).is_some());
    let platter = get(list, "C");
    if let (Some(tilt), None) = (tilt, platter) {
        // Divisore orizzontale: corpo, piattello e contropunta lungo l'asse di rotazione.
        let along = if tilt == "A" { Dir::X } else { Dir::Y };
        let (l, w) = if along == Dir::X { (tx_, ty_) } else { (ty_, tx_) };
        let r = clamp(js::min(&[h * 0.5, w * 0.3]), 50.0, 260.0);
        let (zc, body) = (z + r * 1.25, l * 0.16);
        let at = |u: f64, v: f64, w: f64| -> P3 { if along == Dir::X { [u, v, w] } else { [v, u, w] } };
        let s = if along == Dir::X { 1.0 } else { -1.0 }; // il piattello guarda verso l'osservatore
        let c0 = -s * l * 0.42;
        sc.boxed(at(c0 - body / 2.0, -r * 1.1, z), at(c0 + body / 2.0, r * 1.1, zc + r * 1.1), "ms-rot");
        sc.cylinder(at(c0 + s * body / 2.0, 0.0, zc), along, r * 0.9, s * r * 0.25, "ms-rot");
        let tail = s * l * 0.38;
        sc.boxed(at(tail - body * 0.3, -r * 0.6, z), at(tail + body * 0.3, r * 0.6, zc + r * 0.5), "ms-rot");
        sc.rotation(at(c0 + s * (body / 2.0 + r * 0.35), 0.0, zc), along, r * 1.25, rot_label(get(list, tilt).unwrap(), detail), None, 1.0);
        return;
    }
    // Sola tavola girevole C.
    let pr = js::min(&[tx_, ty_]) * 0.36;
    let ph = js::max(&[h * 0.35, pr * 0.2]);
    sc.cylinder([0.0, 0.0, z], Dir::Z, pr, ph, "ms-rot");
    sc.rotation([0.0, 0.0, z + ph + 5.0], Dir::Z, pr * 1.15, rot_label(platter.unwrap(), detail), None, 1.0);
}

/// Mandrino verticale; con assi rotativi in testa: snodo B (attorno a Y) o forcella A/C.
#[allow(clippy::too_many_arguments)]
fn spindle_down(sc: &mut Scene, head_rot: &[&Axis], x: f64, y: f64, top: f64, nose: f64, sr: f64, detail: bool) {
    let len = top - nose;
    let (a, b, c) = (get(head_rot, "A"), get(head_rot, "B"), get(head_rot, "C"));
    if let (Some(a), Some(c)) = (a, c) {
        // Forcella: C attorno a Z sul corpo, A attorno a X tra i bracci.
        sc.cylinder([x, y, top - len * 0.25], Dir::Z, sr * 1.5, len * 0.25, "ms-rot");
        sc.boxed([x - sr * 1.6, y - sr * 0.9, nose + len * 0.2], [x - sr * 1.0, y + sr * 0.9, top - len * 0.25], "ms-rot");
        sc.cylinder([x, y, nose], Dir::Z, sr * 0.85, len * 0.75, "ms-spindle");
        sc.boxed([x + sr * 1.0, y - sr * 0.9, nose + len * 0.2], [x + sr * 1.6, y + sr * 0.9, top - len * 0.25], "ms-rot");
        sc.rotation([x, y, top + 4.0], Dir::Z, sr * 2.2, rot_label(c, detail), None, 1.0);
        sc.rotation([x + sr * 1.7, y, nose + len * 0.5], Dir::X, sr * 0.9, rot_label(a, detail), None, 1.0);
    } else if let Some(b) = b {
        // Testa basculante B: snodo orizzontale lungo Y sopra il mandrino.
        sc.cylinder([x, y + sr * 1.2, top - sr * 0.8], Dir::Y, sr * 1.1, -sr * 2.4, "ms-rot");
        sc.cylinder([x, y, nose], Dir::Z, sr * 0.85, len - sr * 1.6, "ms-spindle");
        sc.rotation([x, y - sr * 1.25, top - sr * 0.8], Dir::Y, sr * 1.6, rot_label(b, detail), None, 1.0);
    } else { sc.cylinder([x, y, nose], Dir::Z, sr, len, "ms-spindle"); }
    sc.cylinder([x, y, nose - sr * 1.4], Dir::Z, sr * 0.22, sr * 1.4, "ms-tool");
}
