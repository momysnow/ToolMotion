// Sottrazione continua del grezzo sulla GPU: da `viewer/ContinuousStock.ts` (tracciamento dei volumi spazzati) e
// di `viewer/StockSurfacePass.ts` (immagine intermedia e contorni) della prima versione.
//
// Tre passaggi: `fs_front` scrive per ogni pixel il punto e il triangolo del checkpoint che ha davanti; `fs_g`, su tutta
// l'immagine, ne ricava una sola volta per pixel colore, normale e punto visibile dopo le passate iniziate dal checkpoint;
// `fs_scene` ridisegna i triangoli del checkpoint nella scena di Solidcraft (copertura multicampione, profondità condivisa)
// e prende da quell'immagine colore, profondità e contorni.
//
// Volumi spazzati (tutti convessi: utensile convesso traslato lungo un segmento), coordinate con a.z <= b.z:
// - piana: capsula verticale (cilindro spazzato) con fondo inclinato;
// - sferica: piana sui centri della sfera ∪ capsula 3D di raggio r;
// - torica: piana di raggio R sui centri del raccordo ∪ somma di Minkowski fra disco R−rc spazzato e sfera rc
//   (distanza esatta, intersezione per sphere tracing);
// - punta conica: cono al punto iniziale più cilindro (fori in tuffo);
// - fresa per sottosquadri: testa chiusa (disco o sfera con raccordo sopra e sotto, per sphere tracing) e collo piano
//   più stretto fino al soffitto, due volumi separati: la loro unione non è convessa.

struct U {
    view_proj: mat4x4<f32>,
    inv_view_proj: mat4x4<f32>,
    eye: vec4<f32>,     // occhio; w = 1 in prospettiva
    back: vec4<f32>,    // verso l'occhio; w = 1 se il bersaglio vuole luce lineare
    low: vec4<f32>,     // riquadro delle passate (minimo); w = tempo dall'inizio della finestra
    high: vec4<f32>,    // riquadro delle passate (massimo); w = soffitto sopra ogni utensile
    params: vec4<f32>,  // epsilon, passo del tracciamento, quota alta e bassa del grezzo
    counts: vec4<u32>,  // nodi della superficie, passate iniziate, nodi delle passate, modo colore (0 materiale, 1 utensile, 2 profondità)
    stock: vec4<f32>,   // colore del grezzo iniziale (lineare); w = 1 profondità rovesciata
    cut: vec4<f32>,     // colore delle facce lavorate (lineare); w = 1 contorni
    ink: vec4<f32>,     // colore dei contorni (lineare); w = colori nella tavolozza
    g: vec4<f32>,       // dimensioni dell'immagine intermedia (xy) e del fotogramma (zw)
    palette: array<vec4<f32>, 16>,
    up: vec4<f32>,      // verso l'alto della stanza nel sistema del pezzo (come `sky` di Solidcraft)
};

@group(0) @binding(0) var<uniform> u: U;
// Albero della superficie: per nodo (minimo, salto) (massimo, primo triangolo) (conteggio).
@group(0) @binding(1) var<storage, read> nodes: array<vec4<f32>>;
// Per triangolo: (a, normale liscia in a) (b, utensile) (c, normale liscia in c) (normale, normale liscia in b). Utensile
// con ,25 in più: faccia scolpita.
@group(0) @binding(2) var<storage, read> tris: array<vec4<f32>>;
// Per passata sei vec4, come i texel di `ContinuousStock.update`.
@group(0) @binding(3) var<storage, read> cuts: array<vec4<f32>>;
// Albero delle passate: (minimo, salto) (massimo, prima passata) (conteggio, primo inizio, asse di divisione, 0).
@group(0) @binding(4) var<storage, read> cut_nodes: array<vec4<f32>>;

@group(1) @binding(0) var g_color: texture_2d<f32>;
@group(1) @binding(1) var g_normal: texture_2d<f32>;
@group(1) @binding(2) var g_pos: texture_2d<f32>;
// Punto del checkpoint davanti al pixel; w: il suo triangolo + 1, 0 se non ce n'è.
@group(1) @binding(3) var front: texture_2d<f32>;
// Mappe dell'occlusione ambientale del renderer (viewport.wgsl): qui serve solo il termine sfocato.
@group(2) @binding(1) var ao_map: texture_2d<f32>;

fn eps() -> f32 { return u.params.x; }
fn trace() -> f32 { return u.params.y; }
fn now() -> f32 { return u.low.w; }
fn ceiling() -> f32 { return u.high.w; }

struct Range { lo: f32, hi: f32, normal: vec3<f32>, kind: f32 };
fn empty_range() -> Range { return Range(1e30, -1e30, vec3<f32>(0.0), 1.0); }
fn open_range() -> Range { return Range(-1e30, 1e30, vec3<f32>(0.0), 1.0); }

fn plane(r: ptr<function, Range>, o: vec3<f32>, d: vec3<f32>, n: vec3<f32>, limit: f32) {
    let v = dot(d, n);
    let s = limit - dot(o, n);
    if (abs(v) < 1e-12) {
        if (s < 0.0) { *r = empty_range(); }
        return;
    }
    let t = s / v;
    if (v > 0.0) {
        if (t < (*r).hi) { (*r).hi = t; (*r).normal = n; (*r).kind = 1.0; }
    } else {
        (*r).lo = max((*r).lo, t);
    }
}
fn slab(r: ptr<function, Range>, o: vec3<f32>, d: vec3<f32>, low: f32, high: f32) {
    plane(r, o, d, vec3<f32>(0.0, 0.0, -1.0), -low);
    plane(r, o, d, vec3<f32>(0.0, 0.0, 1.0), high);
}
fn circle(o: vec3<f32>, d: vec3<f32>, center: vec2<f32>, radius: f32, shear: vec2<f32>, z0: f32) -> Range {
    let q = o.xy - center - shear * (o.z - z0);
    let v = d.xy - shear * d.z;
    let a = dot(v, v);
    let b = dot(q, v);
    let c = dot(q, q) - radius * radius;
    if (a < 1e-20) {
        if (c <= 0.0) { return open_range(); }
        return empty_range();
    }
    let disc = b * b - a * c;
    if (disc < 0.0) { return empty_range(); }
    let root = sqrt(max(0.0, disc));
    var r = Range((-b - root) / a, (-b + root) / a, vec3<f32>(0.0), 2.0);
    let n = q + v * r.hi;
    r.normal = normalize(vec3<f32>(n, -dot(n, shear)));
    return r;
}
// Unione di intervalli dello stesso volume convesso: il raggio lo attraversa in un solo intervallo.
fn unite(a: ptr<function, Range>, b: Range) {
    if (b.lo > b.hi) { return; }
    if ((*a).lo > (*a).hi) { *a = b; return; }
    (*a).lo = min((*a).lo, b.lo);
    if (b.hi > (*a).hi) { (*a).hi = b.hi; (*a).normal = b.normal; (*a).kind = b.kind; }
}
fn capsule(o: vec3<f32>, d: vec3<f32>, a: vec3<f32>, b: vec3<f32>, radius: f32, low: f32, high: f32) -> Range {
    let delta = b.xy - a.xy;
    let len = length(delta);
    var r = circle(o, d, a.xy, radius, vec2<f32>(0.0), 0.0);
    slab(&r, o, d, low, high);
    if (len < 1e-7) { return r; }
    var cap = circle(o, d, b.xy, radius, vec2<f32>(0.0), 0.0);
    slab(&cap, o, d, low, high);
    unite(&r, cap);
    let axis = vec3<f32>(delta / len, 0.0);
    let side = vec3<f32>(-axis.y, axis.x, 0.0);
    var bx = open_range();
    plane(&bx, o - a, d, -axis, 0.0);
    plane(&bx, o - a, d, axis, len);
    plane(&bx, o - a, d, side, radius);
    plane(&bx, o - a, d, -side, radius);
    slab(&bx, o, d, low, high);
    unite(&r, bx);
    return r;
}
// Fresa piana di raggio r spazzata da a a b (a.z <= b.z), fino al soffitto.
fn flat_sweep(o: vec3<f32>, d: vec3<f32>, a: vec3<f32>, b: vec3<f32>, r: f32) -> Range {
    var result = capsule(o, d, a, b, r, b.z, ceiling());
    let dz = b.z - a.z;
    if (dz > 1e-7) {
        var low = circle(o, d, a.xy, r, vec2<f32>(0.0), 0.0);
        slab(&low, o, d, a.z, b.z);
        unite(&result, low);
        var incline = circle(o, d, a.xy, r, (b.xy - a.xy) / dz, a.z);
        slab(&incline, o, d, a.z, b.z);
        unite(&result, incline);
        let len = length(b.xy - a.xy);
        if (len > 1e-7) {
            let axis = vec3<f32>((b.xy - a.xy) / len, 0.0);
            let side = vec3<f32>(-axis.y, axis.x, 0.0);
            var wedge = open_range();
            plane(&wedge, o - a, d, -axis, 0.0);
            plane(&wedge, o - a, d, vec3<f32>(axis.xy, -len / dz), 0.0);
            plane(&wedge, o - a, d, side, r);
            plane(&wedge, o - a, d, -side, r);
            slab(&wedge, o, d, a.z, b.z);
            unite(&result, wedge);
        }
    }
    return result;
}
fn sphere(o: vec3<f32>, d: vec3<f32>, c: vec3<f32>, r: f32) -> Range {
    let q = o - c;
    let a = dot(d, d);
    let b = dot(q, d);
    let k = dot(q, q) - r * r;
    let disc = b * b - a * k;
    if (disc < 0.0) { return empty_range(); }
    let s = sqrt(disc);
    var res = Range((-b - s) / a, (-b + s) / a, vec3<f32>(0.0), 2.0);
    res.normal = normalize(q + d * res.hi);
    return res;
}
// Cilindro di raggio r attorno al segmento a-b (orientamento qualsiasi), limitato dai piani delle basi.
fn tube(o: vec3<f32>, d: vec3<f32>, a: vec3<f32>, b: vec3<f32>, r: f32) -> Range {
    var axis = b - a;
    let len = length(axis);
    if (len < 1e-7) { return empty_range(); }
    axis = axis / len;
    let q = o - a;
    let qp = q - axis * dot(q, axis);
    let dp = d - axis * dot(d, axis);
    let aa = dot(dp, dp);
    let bb = dot(qp, dp);
    let cc = dot(qp, qp) - r * r;
    var res: Range;
    if (aa < 1e-20) {
        if (cc > 0.0) { return empty_range(); }
        res = open_range();
    } else {
        let disc = bb * bb - aa * cc;
        if (disc < 0.0) { return empty_range(); }
        let s = sqrt(disc);
        res = Range((-bb - s) / aa, (-bb + s) / aa, vec3<f32>(0.0), 2.0);
        res.normal = normalize(qp + dp * res.hi);
    }
    plane(&res, q, d, -axis, 0.0);
    plane(&res, q, d, axis, len);
    return res;
}
// Distanza dalla somma di Minkowski fra il cilindro di raggio inner e semialtezza half (half = 0: disco orizzontale),
// spazzato da a a b, e la sfera corner. Per un moto inclinato la distanza dal cilindro al variare del parametro è
// convessa: sezione aurea.
fn disk_distance2(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>, inner: f32, half: f32, t: f32) -> f32 {
    let c = mix(a, b, t);
    let s = max(0.0, length(p.xy - c.xy) - inner);
    let h = max(0.0, abs(p.z - c.z) - half);
    return s * s + h * h;
}
fn bull(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>, inner: f32, corner: f32, half: f32) -> f32 {
    let e = b - a;
    if (abs(e.z) < 1e-7) {
        let l2 = dot(e.xy, e.xy);
        var t = 0.0;
        if (l2 > 1e-14) { t = clamp(dot(p.xy - a.xy, e.xy) / l2, 0.0, 1.0); }
        return sqrt(disk_distance2(p, a, b, inner, half, t)) - corner;
    }
    var lo = 0.0;
    var hi = 1.0;
    for (var i = 0; i < 14; i++) {
        let m1 = mix(lo, hi, 0.381966);
        let m2 = mix(lo, hi, 0.618034);
        if (disk_distance2(p, a, b, inner, half, m1) < disk_distance2(p, a, b, inner, half, m2)) { hi = m2; } else { lo = m1; }
    }
    return sqrt(disk_distance2(p, a, b, inner, half, (lo + hi) * 0.5)) - corner;
}
// Passo di avvicinamento a un volume convesso da fuori, con distanza s, dopo un passo lungo back dalla distanza s_back
// (0: il primo). Lungo il raggio la distanza da un convesso è una funzione convessa: la retta per gli ultimi due punti
// arriva a zero prima di lei, quindi la secante non entra nel volume e nei raggi radenti converge in pochi passi.
fn approach(s: f32, s_back: f32, back: f32) -> f32 { return select(s, max(s, s * back / max(s_back - s, 1e-12)), s < s_back); }
fn inverse_dir(d: vec3<f32>) -> vec3<f32> {
    return 1.0 / (sign(d + vec3<f32>(1e-30)) * max(abs(d), vec3<f32>(1e-30)));
}
fn torus_sweep(o: vec3<f32>, d: vec3<f32>, a: vec3<f32>, b: vec3<f32>, inner: f32, corner: f32, half: f32) -> Range {
    let reach = inner + corner;
    let low = min(a, b) - vec3<f32>(reach, reach, corner + half);
    let high = max(a, b) + vec3<f32>(reach, reach, corner + half);
    let inv = inverse_dir(d);
    let p0 = (low - o) * inv;
    let p1 = (high - o) * inv;
    let n0 = min(p0, p1);
    let n1 = max(p0, p1);
    let t0 = max(max(n0.x, n0.y), n0.z);
    let t1 = min(min(n1.x, n1.y), n1.z);
    if (t0 > t1) { return empty_range(); }
    var lo = t0;
    var hi = t1;
    var hit = false;
    var step = 0.0;
    var before = 0.0;
    for (var i = 0; i < 64; i++) {
        let s = bull(o + d * lo, a, b, inner, corner, half);
        if (s < trace()) { hit = true; break; }
        // Convessa: se si allontana non torna più.
        if (i > 0 && s > before + trace()) { break; }
        step = approach(s, before, step);
        before = s;
        lo += step;
        if (lo > t1) { break; }
    }
    if (!hit) { return empty_range(); }
    before = 0.0;
    for (var i = 0; i < 64; i++) {
        let s = bull(o + d * hi, a, b, inner, corner, half);
        if (s < trace()) { break; }
        step = approach(s, before, step);
        before = s;
        hi -= step;
        if (hi < lo) { hi = lo; break; }
    }
    let p = o + d * hi;
    let h = max(trace(), 1e-4);
    var n = vec3<f32>(
        bull(p + vec3<f32>(h, 0.0, 0.0), a, b, inner, corner, half) - bull(p - vec3<f32>(h, 0.0, 0.0), a, b, inner, corner, half),
        bull(p + vec3<f32>(0.0, h, 0.0), a, b, inner, corner, half) - bull(p - vec3<f32>(0.0, h, 0.0), a, b, inner, corner, half),
        bull(p + vec3<f32>(0.0, 0.0, h), a, b, inner, corner, half) - bull(p - vec3<f32>(0.0, 0.0, h), a, b, inner, corner, half));
    if (length(n) > 1e-20) { n = normalize(n); } else { n = vec3<f32>(0.0, 0.0, -1.0); }
    return Range(lo, hi, n, select(2.0, 1.0, abs(n.z) > 0.9999));
}
// Convesso, cono di vertice tip verso +z, troncato alla sezione della punta. Il cilindro sopra è a parte.
fn cone(o_in: vec3<f32>, d: vec3<f32>, tip: vec3<f32>, slope: f32, high: f32) -> Range {
    let o = o_in - tip;
    var sl = open_range();
    slab(&sl, o, d, 0.0, high);
    let a = dot(d.xy, d.xy) - slope * slope * d.z * d.z;
    let b = dot(o.xy, d.xy) - slope * slope * o.z * d.z;
    let c = dot(o.xy, o.xy) - slope * slope * o.z * o.z;
    var r = sl;
    if (abs(a) < 1e-12) {
        if (abs(b) < 1e-12) {
            if (c > 0.0) { return empty_range(); }
        } else {
            let t = -c / (2.0 * b);
            if (b > 0.0) { r.hi = min(r.hi, t); } else { r.lo = max(r.lo, t); }
        }
    } else {
        let disc = b * b - a * c;
        if (disc < 0.0) {
            if (a > 0.0) { return empty_range(); }
        } else {
            let x = (-b - sqrt(max(0.0, disc))) / a;
            let y = (-b + sqrt(max(0.0, disc))) / a;
            let lo = min(x, y);
            let hi = max(x, y);
            if (a > 0.0) { r.lo = max(r.lo, lo); r.hi = min(r.hi, hi); }
            else if (sl.lo <= lo) { r.hi = min(r.hi, lo); }
            else { r.lo = max(r.lo, hi); }
        }
    }
    let p = o + d * r.hi;
    let planar = abs(r.hi - sl.hi) < 1e-5;
    if (planar) { r.normal = sl.normal; r.kind = sl.kind; } else { r.normal = normalize(vec3<f32>(p.xy, -slope * slope * p.z)); r.kind = 2.0; }
    return r;
}
// Cono (punta in basso, raggio slope·altezza fino a high) spazzato da a a b (a.z <= b.z).
fn cone_sweep(o: vec3<f32>, d: vec3<f32>, a: vec3<f32>, b: vec3<f32>, slope: f32, high: f32) -> Range {
    var result = cone(o, d, a, slope, high);
    let e = b.xy - a.xy;
    let len = length(e);
    let dz = b.z - a.z;
    if (len < 1e-7 && dz < 1e-7) { return result; }
    unite(&result, cone(o, d, b, slope, high));
    if (len < 1e-7) { return result; }
    let axis = vec3<f32>(e / len, 0.0);
    let side = vec3<f32>(-axis.y, axis.x, 0.0);
    let rise = dz / len;
    var wedge = open_range();
    plane(&wedge, o - a, d, -axis, 0.0);
    plane(&wedge, o - a, d, axis, len);
    plane(&wedge, o - a, d, normalize(side + axis * (slope * rise) - vec3<f32>(0.0, 0.0, slope)), 0.0);
    plane(&wedge, o - a, d, normalize(-side + axis * (slope * rise) - vec3<f32>(0.0, 0.0, slope)), 0.0);
    let top = vec3<f32>(-axis.xy * rise, 1.0);
    plane(&wedge, o - a, d, top / length(top), high / length(top));
    slab(&wedge, o, d, a.z, ceiling());
    unite(&result, wedge);
    return result;
}

// Passata al tempo corrente: a è la punta più bassa, b la più alta (raggio 0 = non ancora iniziata).
// head > 0: fresa per sottosquadri, testa alta head e collo di raggio neck (fino a neck_top lungo l'asse inclinato).
struct Cut { a: vec3<f32>, b: vec3<f32>, radius: f32, origin: vec2<f32>, tip: f32, corner: f32, head: f32, neck: f32, neck_top: f32 };
fn cut_at(i: u32) -> Cut {
    let p = cuts[i * 6u];
    let q = cuts[i * 6u + 1u];
    let t = cuts[i * 6u + 2u];
    var c: Cut;
    c.a = p.xyz;
    let progress = clamp((now() - q.w) / max(1e-12, t.x - q.w), 0.0, 1.0);
    c.b = mix(c.a, q.xyz, progress);
    c.radius = p.w;
    c.origin = t.zw;
    c.tip = t.y;
    let shape = cuts[i * 6u + 3u];
    c.corner = shape.x;
    c.head = shape.y;
    c.neck = shape.z;
    c.neck_top = shape.w;
    if (now() <= q.w) { c.radius = 0.0; }
    if (cuts[i * 6u + 4u].w < 0.5 && c.a.z > c.b.z) { let s = c.a; c.a = c.b; c.b = s; }
    return c;
}
fn tilted(i: u32) -> bool { return cuts[i * 6u + 4u].w > 0.5; }
struct Tilt { axis_a: vec3<f32>, axis_b: vec3<f32>, len: f32 };
fn tilt_axes(i: u32) -> Tilt {
    let p4 = cuts[i * 6u + 4u];
    let p5 = cuts[i * 6u + 5u];
    let q = cuts[i * 6u + 1u];
    let t = cuts[i * 6u + 2u];
    let progress = clamp((now() - q.w) / max(1e-12, t.x - q.w), 0.0, 1.0);
    return Tilt(normalize(p4.xyz), normalize(mix(p4.xyz, p5.xyz, progress)), p5.w);
}
// Pezzo convesso dell'utensile lungo l'asse: cilindro di raggio r da h0 a h1 con il fondo arrotondato (raggio corner)
// e, con cap, anche la cima (la testa di una fresa per sottosquadri).
struct Piece { r: f32, corner: f32, h0: f32, h1: f32, cap: f32 };
fn head_piece(c: Cut, tl: Tilt) -> Piece {
    if (c.head > 0.0) { return Piece(c.radius, c.corner, 0.0, c.head, 1.0); }
    return Piece(c.radius, c.corner, 0.0, tl.len, 0.0);
}
fn neck_piece(c: Cut) -> Piece { return Piece(c.neck, 0.0, c.head - c.corner, c.neck_top, 0.0); }
// Distanza (conservativa fuori dal solido) dal pezzo pc con la punta in tip e l'asse verso il portautensile.
fn tool_sdf(p: vec3<f32>, tip: vec3<f32>, axis: vec3<f32>, pc: Piece) -> f32 {
    let w = p - tip;
    let h = dot(w, axis);
    let rho = length(w - axis * h);
    let inner = max(pc.r - pc.corner, 0.0);
    let lo = pc.h0 + pc.corner;
    let hi = select(pc.h1, pc.h1 - pc.corner, pc.cap > 0.5);
    if (pc.corner > 0.0 && rho > inner && (h < lo || (pc.cap > 0.5 && h > hi))) { return length(vec2<f32>(rho - inner, h - clamp(h, lo, hi))) - pc.corner; }
    return max(rho - pc.r, max(pc.h0 - h, h - pc.h1));
}
fn tilt_at(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>, tl: Tilt, pc: Piece, t: f32) -> f32 {
    return tool_sdf(p, mix(a, b, t), normalize(mix(tl.axis_a, tl.axis_b, t)), pc);
}
// Fresa sferica: la posa più vicina a p è quella della semiretta (centro della sfera, asse) più vicina. Ad asse fermo il
// minimo è in forma chiusa; se l'asse gira si ripete con asse e altezza trovati (pochi gradi a passata).
fn ball_distance(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>, tl: Tilt, pc: Piece) -> f32 {
    let w = p - a;
    var t = 0.5;
    for (var i = 0; i < 3; i++) {
        let axis = normalize(mix(tl.axis_a, tl.axis_b, t));
        let h = max(dot(w - (b - a) * t, axis), pc.corner);
        let e = b - a + (tl.axis_b - tl.axis_a) * h;
        let ep = e - axis * dot(e, axis);
        let from_a = w - tl.axis_a * h;
        t = clamp(dot(from_a, ep) / max(dot(ep, ep), 1e-12), 0.0, 1.0);
        if (dot(w - (b - a) * t, normalize(mix(tl.axis_a, tl.axis_b, t))) < pc.corner) {
            let c = b - a + (tl.axis_b - tl.axis_a) * pc.corner;
            t = clamp(dot(w - tl.axis_a * pc.corner, c) / max(dot(c, c), 1e-12), 0.0, 1.0);
        }
    }
    return tilt_at(p, a, b, tl, pc, t);
}
// Distanza dall'unione delle pose lungo la passata: minimo su t (quasi convesso per tratti di pochi gradi).
fn tilt_distance(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>, tl: Tilt, pc: Piece) -> f32 {
    if (pc.cap < 0.5 && pc.corner >= pc.r - 1e-7) { return ball_distance(p, a, b, tl, pc); }
    var best = min(tilt_at(p, a, b, tl, pc, 0.0), tilt_at(p, a, b, tl, pc, 1.0));
    var lo = 0.0;
    var hi = 1.0;
    var m1 = 0.381966;
    var m2 = 0.618034;
    var f1 = tilt_at(p, a, b, tl, pc, m1);
    var f2 = tilt_at(p, a, b, tl, pc, m2);
    for (var i = 0; i < 11; i++) {
        best = min(best, min(f1, f2));
        if (f1 < f2) {
            hi = m2; m2 = m1; f2 = f1; m1 = mix(lo, hi, 0.381966); f1 = tilt_at(p, a, b, tl, pc, m1);
        } else {
            lo = m1; m1 = m2; f1 = f2; m2 = mix(lo, hi, 0.618034); f2 = tilt_at(p, a, b, tl, pc, m2);
        }
    }
    return min(best, min(f1, f2));
}
// after: conta solo un intervallo che contiene il punto corrente (appena dopo after): basta sapere se quel punto è
// dentro il volume e trovarne l'uscita.
fn tilt_sweep(o: vec3<f32>, d: vec3<f32>, after: f32, a: vec3<f32>, b: vec3<f32>, tl: Tilt, pc: Piece) -> Range {
    let low = min(min(a, b), min(a + tl.axis_a * pc.h1, b + tl.axis_b * pc.h1)) - vec3<f32>(pc.r);
    let high = max(max(a, b), max(a + tl.axis_a * pc.h1, b + tl.axis_b * pc.h1)) + vec3<f32>(pc.r);
    let inv = inverse_dir(d);
    let p0 = (low - o) * inv;
    let p1 = (high - o) * inv;
    let n0 = min(p0, p1);
    let n1 = max(p0, p1);
    let t0 = max(max(n0.x, n0.y), n0.z);
    let t1 = min(min(n1.x, n1.y), n1.z);
    let lo = max(t0, after);
    var hi = t1;
    if (t0 > t1 || lo > after + 2.0 * eps() || hi < lo) { return empty_range(); }
    if (tilt_distance(o + d * lo, a, b, tl, pc) >= trace()) { return empty_range(); }
    // Con l'asse che gira il volume è convesso solo quasi: se la secante entra, si torna indietro e si va a distanza.
    var step = 0.0;
    var before = 0.0;
    var secant = true;
    for (var i = 0; i < 64; i++) {
        let s = tilt_distance(o + d * hi, a, b, tl, pc);
        if (secant && step > before && (hi < lo || s < -trace())) {
            hi += step - before;
            step = before;
            secant = false;
            continue;
        }
        if (s < trace()) { break; }
        step = select(s, approach(s, before, step), secant);
        before = s;
        hi -= step;
        if (hi < lo && step <= s) { hi = lo; break; }
    }
    let p = o + d * hi;
    let h = max(trace(), 1e-4);
    let k = vec2<f32>(1.0, -1.0);
    var n = k.xyy * tilt_distance(p + k.xyy * h, a, b, tl, pc) + k.yyx * tilt_distance(p + k.yyx * h, a, b, tl, pc)
        + k.yxy * tilt_distance(p + k.yxy * h, a, b, tl, pc) + k.xxx * tilt_distance(p + k.xxx * h, a, b, tl, pc);
    if (length(n) > 1e-20) { n = normalize(n); } else { n = -normalize(tl.axis_b); }
    return Range(lo, hi, n, select(2.0, 1.0, abs(dot(n, tl.axis_b)) > 0.9999));
}

// Punto entro il cilindro spazzato di una fresa piana con il fondo sulla retta a-b.
fn inside_flat(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>, radius: f32) -> bool {
    if (p.z <= a.z + eps()) { return false; }
    let delta = b.xy - a.xy;
    let len = length(delta);
    if (len < 1e-7) { return length(p.xy - a.xy) <= radius; }
    let axis = delta / len;
    let q = p.xy - a.xy;
    let s = dot(q, axis);
    let v = dot(q, vec2<f32>(-axis.y, axis.x));
    if (abs(v) > radius) { return false; }
    let reach = sqrt(max(0.0, radius * radius - v * v));
    let first = max(0.0, s - reach);
    let last = min(len, s + reach);
    return first <= last && p.z > mix(a.z, b.z, first / len) + eps();
}
fn segment_distance(p: vec3<f32>, a: vec3<f32>, b: vec3<f32>) -> f32 {
    let e = b - a;
    let l2 = dot(e, e);
    var t = 0.0;
    if (l2 > 1e-14) { t = clamp(dot(p - a, e) / l2, 0.0, 1.0); }
    return length(p - a - e * t);
}
// Punto entro la passata verticale di una fresa piana, sferica o torica, allargata di `margin`.
fn inside_mill(p: vec3<f32>, c: Cut, margin: f32) -> bool {
    let radius = max(0.0, c.radius + margin);
    if (c.corner <= 0.0) { return inside_flat(p, c.a, c.b, radius); }
    let a = c.a + vec3<f32>(0.0, 0.0, c.corner);
    let b = c.b + vec3<f32>(0.0, 0.0, c.corner);
    if (inside_flat(p, a, b, radius)) { return true; }
    if (c.corner >= c.radius - 1e-7) { return segment_distance(p, a, b) <= radius; }
    return bull(p, a, b, c.radius - c.corner, c.corner, 0.0) <= margin;
}
fn contains_with_margin(p: vec3<f32>, margin: f32) -> bool {
    let padding = vec3<f32>(max(0.0, margin), max(0.0, margin), 0.0);
    if (any(p < u.low.xyz - padding) || any(p > u.high.xyz + padding)) { return false; }
    var index = 0u;
    let count_nodes = u.counts.z;
    while (index < count_nodes) {
        let low = cut_nodes[index * 3u];
        let high = cut_nodes[index * 3u + 1u];
        let info = cut_nodes[index * 3u + 2u];
        if (info.y >= now() || any(p < low.xyz - padding) || any(p > high.xyz + padding)) { index = u32(low.w); continue; }
        let count = u32(info.x);
        if (count == 0u) { index++; continue; }
        for (var j = 0u; j < count; j++) {
            let i = u32(high.w) + j;
            let c = cut_at(i);
            let r = c.radius;
            if (r > 0.0 && tilted(i)) {
                let tl = tilt_axes(i);
                if (tilt_distance(p, c.a, c.b, tl, head_piece(c, tl)) <= margin) { return true; }
                if (c.head > 0.0 && tilt_distance(p, c.a, c.b, tl, neck_piece(c)) <= margin) { return true; }
                continue;
            }
            if (r <= 0.0 || p.z <= c.a.z + eps() || p.z > ceiling() + eps()) { continue; }
            if (c.head > 0.0) {
                let mid = vec3<f32>(0.0, 0.0, c.head * 0.5);
                if (bull(p, c.a + mid, c.b + mid, max(r - c.corner, 0.0), c.corner, c.head * 0.5 - c.corner) <= margin) { return true; }
                let lift = vec3<f32>(0.0, 0.0, c.head - c.corner);
                if (inside_flat(p, c.a + lift, c.b + lift, max(0.0, c.neck + margin))) { return true; }
                continue;
            }
            if (c.tip > 0.0) {
                // Punta più vicina in pianta lungo la passata: in piano è esatto, in verticale resta la punta più bassa.
                let e = c.b.xy - c.a.xy;
                let l2 = dot(e, e);
                var s = 0.0;
                if (l2 > 1e-14) { s = clamp(dot(p.xy - c.a.xy, e) / l2, 0.0, 1.0); }
                let m = mix(c.a, c.b, s);
                let h = r / tan(radians(c.tip * 0.5));
                let allowed = r * clamp((p.z - m.z) / h, 0.0, 1.0);
                if (p.z > m.z + eps() && length(p.xy - m.xy) <= max(0.0, allowed + margin)) { return true; }
                continue;
            }
            if (inside_mill(p, c, margin)) { return true; }
        }
        index = u32(low.w);
    }
    return false;
}
fn contains(p: vec3<f32>) -> bool { return contains_with_margin(p, eps()); }

fn box_hit(o: vec3<f32>, d: vec3<f32>, low: vec3<f32>, high: vec3<f32>, after: f32, limit: f32) -> bool {
    let inv = inverse_dir(d);
    let a = (low - o) * inv;
    let b = (high - o) * inv;
    let lo = min(a, b);
    let hi = max(a, b);
    return max(max(lo.x, lo.y), max(lo.z, max(0.0, after))) <= min(min(hi.x, hi.y), min(hi.z, limit));
}
struct Interval { r: Range, origin: vec2<f32> };
// Dei due volumi di una fresa per sottosquadri conta quello che contiene il punto corrente (appena dopo after), con
// l'uscita più lontana: unirli riempirebbe l'aria fra testa e collo. Il ciclo di chiusura di `ray` li concatena.
fn pick(x: Range, y: Range, after: f32) -> Range {
    let in_x = x.lo <= x.hi && x.lo <= after + 2.0 * eps() && x.hi >= after;
    let in_y = y.lo <= y.hi && y.lo <= after + 2.0 * eps() && y.hi >= after;
    if (in_x && (!in_y || x.hi >= y.hi)) { return x; }
    if (in_y) { return y; }
    return empty_range();
}
fn interval(index: u32, o: vec3<f32>, d: vec3<f32>, after: f32) -> Interval {
    let c = cut_at(index);
    let r = c.radius;
    if (r <= 0.0) { return Interval(empty_range(), c.origin); }
    // Un volume convesso allunga l'uscita solo se contiene il punto appena oltre: fra passate fitte quasi nessuno, e la
    // prova costa molto meno dell'intervallo. Il punto è un poco più in alto perché il fondo non lo escluda per epsilon.
    // Con il raggio d'angolo il margine è la tolleranza di `torus_sweep`, che prende per interni i punti entro `trace()`.
    let slack = select(eps(), trace() + 2.0 * eps(), c.corner > 0.0);
    if (!tilted(index) && c.head <= 0.0 && c.tip <= 0.0 && !inside_mill(o + d * (after + 2.0 * eps()) + vec3<f32>(0.0, 0.0, 2.0 * eps()), c, slack)) {
        return Interval(empty_range(), c.origin);
    }
    if (tilted(index)) {
        let tl = tilt_axes(index);
        var res = tilt_sweep(o, d, after, c.a, c.b, tl, head_piece(c, tl));
        if (c.head > 0.0) { res = pick(res, tilt_sweep(o, d, after, c.a, c.b, tl, neck_piece(c)), after); }
        return Interval(res, c.origin);
    }
    let a = c.a;
    let b = c.b;
    if (!box_hit(o, d, min(a, b) - vec3<f32>(r, r, 0.0), vec3<f32>(max(a.xy, b.xy) + vec2<f32>(r), ceiling()), after, 1e30)) {
        return Interval(empty_range(), c.origin);
    }
    if (c.head > 0.0) {
        let mid = vec3<f32>(0.0, 0.0, c.head * 0.5);
        let head = torus_sweep(o, d, a + mid, b + mid, max(r - c.corner, 0.0), c.corner, c.head * 0.5 - c.corner);
        let lift = vec3<f32>(0.0, 0.0, c.head - c.corner);
        return Interval(pick(head, flat_sweep(o, d, a + lift, b + lift, c.neck), after), c.origin);
    }
    if (c.tip > 0.0) {
        let h = r / tan(radians(c.tip * 0.5));
        var result = cone_sweep(o, d, a, b, r / h, min(h, ceiling() - a.z));
        let lift = vec3<f32>(0.0, 0.0, h);
        if (ceiling() > a.z + h) { unite(&result, flat_sweep(o, d, a + lift, b + lift, r)); }
        return Interval(result, c.origin);
    }
    var result: Range;
    if (c.corner > 0.0) {
        let lift = vec3<f32>(0.0, 0.0, c.corner);
        let ca = a + lift;
        let cb = b + lift;
        result = flat_sweep(o, d, ca, cb, r);
        if (c.corner >= r - 1e-7) {
            unite(&result, sphere(o, d, ca, r));
            unite(&result, sphere(o, d, cb, r));
            unite(&result, tube(o, d, ca, cb, r));
        } else {
            unite(&result, torus_sweep(o, d, ca, cb, r - c.corner, c.corner, 0.0));
        }
    } else {
        result = flat_sweep(o, d, a, b, r);
    }
    return Interval(result, c.origin);
}

// origin: (operazione della passata, o meno il triangolo del checkpoint contato da 1; utensile).
struct Hit { distance: f32, normal: vec3<f32>, origin: vec2<f32>, ok: bool };
// A distanze grandi un incremento fisso può ricadere sullo stesso float32: si avanza di più ULP.
fn after_of(distance: f32) -> f32 { return distance + max(eps(), abs(distance) * 4e-7); }
fn nearest(o: vec3<f32>, d: vec3<f32>, after: f32) -> Hit {
    var hit = Hit(1e30, vec3<f32>(0.0), vec2<f32>(0.0), false);
    var index = 0u;
    let count_nodes = u.counts.x;
    while (index < count_nodes) {
        let lo = nodes[index * 3u];
        let hi = nodes[index * 3u + 1u];
        let count = u32(nodes[index * 3u + 2u].x);
        if (!box_hit(o, d, lo.xyz, hi.xyz, after, hit.distance)) { index = u32(lo.w); continue; }
        if (count == 0u) { index++; continue; }
        for (var j = 0u; j < count; j++) {
            let offset = (u32(hi.w) + j) * 4u;
            let a = tris[offset];
            let b = tris[offset + 1u];
            let c = tris[offset + 2u].xyz;
            let e = b.xyz - a.xyz;
            let f = c - a.xyz;
            let h = cross(d, f);
            let det = dot(e, h);
            if (abs(det) < 1e-12) { continue; }
            let q = o - a.xyz;
            let s = dot(q, h) / det;
            let v = cross(q, e);
            let w = dot(d, v) / det;
            let t = dot(f, v) / det;
            if (s < -1e-6 || w < -1e-6 || s + w > 1.0 + 1e-6 || t <= after || t >= hit.distance) { continue; }
            hit = Hit(t, normalize(tris[offset + 3u].xyz), vec2<f32>(-f32(offset / 4u + 1u), b.w), true);
        }
        index = u32(lo.w);
    }
    return hit;
}

// shortcut: tetti sui cicli (superfici attraversate 256, chiusure 128) contro i blocchi della GPU; la prima versione non li aveva.
fn ray(o: vec3<f32>, d: vec3<f32>, start: f32) -> Hit {
    var at = start;
    let closures = min(u.counts.y + 1u, 128u);
    var exit = at;
    var normal = vec3<f32>(0.0);
    var origin = vec2<f32>(0.0);
    var covered = false;
    for (var surface = 0; surface < 256; surface++) {
        // Entrati nel grezzo prima dell'uscita già trovata (sempre, partendo appena fuori dalla superficie) vale ancora quella.
        let known = covered && exit > at + eps();
        if (!known) { exit = at; normal = vec3<f32>(0.0); origin = vec2<f32>(0.0); covered = false; }
        // Un'unione può concatenare intervalli sovrapposti: ogni aumento stretto raggiunge la fine di un altro volume
        // convesso, quindi bastano al più cutCount+1 scansioni.
        for (var closure = select(0u, closures, known); closure < closures; closure++) {
            let previous = exit;
            var index = 0u;
            var stack_size = 0u;
            var stack: array<u32, 32>;
            // Figli visitati nell'ordine del raggio: una catena densa cresce di più foglie per passata.
            loop {
                if (index >= u.counts.z) { break; }
                let low = cut_nodes[index * 3u];
                let high = cut_nodes[index * 3u + 1u];
                let info = cut_nodes[index * 3u + 2u];
                if (info.y >= now() || !box_hit(o, d, low.xyz, high.xyz, exit - eps(), 1e30)) {
                    if (stack_size == 0u) { break; }
                    stack_size--;
                    index = stack[stack_size];
                    continue;
                }
                let count = u32(info.x);
                let axis = u32(info.z);
                if (count == 0u) {
                    let left = index + 1u;
                    let right = u32(cut_nodes[(index + 1u) * 3u].w);
                    let reverse = d[axis] < 0.0;
                    if (stack_size < 32u) { stack[stack_size] = select(right, left, reverse); stack_size++; }
                    index = select(left, right, reverse);
                    continue;
                }
                for (var j = 0u; j < count; j++) {
                    let i = u32(high.w) + select(j, count - 1u - j, d[axis] < 0.0);
                    let iv = interval(i, o, d, exit - eps());
                    let r = iv.r;
                    if (r.lo <= exit + eps() && r.hi >= exit - eps() && r.lo <= r.hi) {
                        covered = true;
                        if (r.hi > exit) { exit = r.hi; normal = r.normal; origin = iv.origin; }
                    }
                }
                if (stack_size == 0u) { break; }
                stack_size--;
                index = stack[stack_size];
            }
            if (exit <= previous + eps()) { break; }
        }
        let next = nearest(o, d, after_of(at));
        if (covered && exit < next.distance - eps() && exit > at + eps()) {
            return Hit(exit, -normalize(normal), origin, true);
        }
        if (!next.ok) { return next; }
        at = next.distance;
        // Su una parete coincidente fra grezzo e fresa decide il materiale subito DOPO l'intersezione.
        if (dot(next.normal, d) < 0.0 && !contains_with_margin(o + d * (at + 4.0 * eps()), 0.0)) { return next; }
        // Uscita dal grezzo dentro un volume di taglio: si riparte dall'ingresso successivo.
        if (dot(next.normal, d) >= 0.0) {
            let entry = nearest(o, d, after_of(at));
            if (!entry.ok) { return entry; }
            at = entry.distance;
            if (!contains_with_margin(o + d * (at + 4.0 * eps()), 0.0)) { return entry; }
        }
    }
    return Hit(1e30, vec3<f32>(0.0), vec2<f32>(0.0), false);
}

// ---- Colore e luce (come `lit_color` di Solidcraft per una faccia senza finitura) ----

fn srgb_decode(c: vec3<f32>) -> vec3<f32> {
    return select(c / 12.92, pow((c + vec3<f32>(0.055)) / vec3<f32>(1.055), vec3<f32>(2.4)), c > vec3<f32>(0.04045));
}
fn srgb_encode(c: vec3<f32>) -> vec3<f32> {
    return select(c * 12.92, 1.055 * pow(c, vec3<f32>(1.0 / 2.4)) - vec3<f32>(0.055), c > vec3<f32>(0.0031308));
}
/// Colore sRGB nello spazio del bersaglio.
fn out_rgb(c: vec3<f32>) -> vec3<f32> { return select(c, srgb_decode(c), u.back.w > 0.5); }
// Rampa della profondità (`cadRamp`): blu, verde, giallo, rosso.
fn ramp(t_in: f32) -> vec3<f32> {
    let t = clamp(t_in, 0.0, 0.999) * 3.0;
    let i = i32(t);
    let f = t - f32(i);
    let c0 = vec3<f32>(0.039, 0.518, 1.0);
    let c1 = vec3<f32>(0.188, 0.82, 0.345);
    let c2 = vec3<f32>(1.0, 0.839, 0.039);
    let c3 = vec3<f32>(1.0, 0.271, 0.227);
    if (i == 0) { return mix(c0, c1, f); }
    if (i == 1) { return mix(c1, c2, f); }
    return mix(c2, c3, f);
}
// Colore di base (lineare) del punto p lavorato dall'utensile `tool` (base 1; 0 = faccia del grezzo iniziale).
fn base_color(p: vec3<f32>, tool: f32) -> vec3<f32> {
    if (tool < 0.25) { return u.stock.rgb; }
    let mode = u.counts.w;
    if (mode == 1u && tool >= 1.0) {
        let k = (u32(tool + 0.5) - 1u) % max(u32(u.ink.w), 1u);
        return mix(u.palette[k].rgb, u.cut.rgb, 0.22);
    }
    if (mode == 2u) { return mix(ramp((u.params.z - p.z) / max(u.params.z - u.params.w, 1e-3)), u.cut.rgb, 0.15); }
    return u.cut.rgb;
}
fn shade(p: vec3<f32>, normal: vec3<f32>, tool: f32) -> vec3<f32> {
    let base = srgb_encode(clamp(base_color(p, tool), vec3<f32>(0.0), vec3<f32>(1.0)));
    let v = normalize(u.back.xyz);
    var n = normalize(normal);
    if (dot(n, v) < 0.0) { n = -n; }
    let key = key_light(v);
    let diff = max(dot(n, key), 0.0);
    let fill = max(dot(n, v), 0.0);
    let h = normalize(key + v);
    let spec = pow(max(dot(n, h), 0.0), 40.0) * 0.25;
    let k = 0.42 + 0.38 * diff + 0.25 * fill;
    return out_rgb(min(base * k + vec3<f32>(spec), vec3<f32>(1.0)));
}
fn key_light(v: vec3<f32>) -> vec3<f32> { return normalize(v * 0.8 + u.up.xyz * 0.6 - cross(u.up.xyz, v) * 0.36); }
/// Il colore `c` già in luce con la sola parte ambiente ridotta dell'occlusione, come `lit_color`: qui e non in
/// `fs_g`, perché l'immagine intermedia si rifà solo a riquadri.
fn occluded(c: vec3<f32>, normal: vec3<f32>, pos: vec2<f32>) -> vec3<f32> {
    let size = vec2<f32>(textureDimensions(ao_map));
    // Senza occlusione la mappa è un segnaposto di un texel.
    if (size.x < 2.0 || size.y < 2.0) { return c; }
    let visible = textureLoad(ao_map, vec2<i32>(min(floor(pos / u.g.zw * size), size - vec2<f32>(1.0))), 0).x;
    let v = normalize(u.back.xyz);
    var n = normalize(normal);
    if (dot(n, v) < 0.0) { n = -n; }
    let ambient = 0.42 + 0.25 * max(dot(n, v), 0.0);
    let k = ambient + 0.38 * max(dot(n, key_light(v)), 0.0);
    let f = (k - ambient * (1.0 - visible)) / k;
    if (u.back.w > 0.5) { return srgb_decode(srgb_encode(c) * f); }
    return c * f;
}

// ---- Passaggi ----

struct VOut {
    @invariant @builtin(position) pos: vec4<f32>,
    @location(0) wp: vec3<f32>,
    @location(1) @interpolate(flat) n: vec3<f32>,
    @location(2) @interpolate(flat) tool: f32,
    @location(3) @interpolate(flat) id: f32,
};
@vertex
fn vs(@builtin(vertex_index) vi: u32) -> VOut {
    let t = vi / 3u;
    let p = tris[t * 4u + vi % 3u].xyz;
    var o: VOut;
    o.pos = u.view_proj * vec4<f32>(p, 1.0);
    o.wp = p;
    o.n = tris[t * 4u + 3u].xyz;
    o.tool = tris[t * 4u + 1u].w;
    // shortcut: un f32 conta esatto fino a 16,7 milioni di triangoli; oltre, una texture a parte per l'indice.
    o.id = f32(t + 1u);
    return o;
}
@fragment
fn fs_front(i: VOut) -> @location(0) vec4<f32> { return vec4<f32>(i.wp, i.id); }
/// Un triangolo che copre tutta l'immagine: le passate si seguono una volta sola per pixel. Disegnando i triangoli del
/// checkpoint, dove sono più piccoli di un pixel la scheda grafica rifarebbe lo stesso conto per ognuno dei loro bordi.
@vertex
fn vs_full(@builtin(vertex_index) vi: u32) -> @builtin(position) vec4<f32> {
    return vec4<f32>(select(-1.0, 3.0, vi == 1u), select(-1.0, 3.0, vi == 2u), 0.0, 1.0);
}

fn ray_dir(p: vec3<f32>) -> vec3<f32> {
    if (u.eye.w > 0.5) { return normalize(p - u.eye.xyz); }
    return -normalize(u.back.xyz);
}

struct GOut {
    @location(0) color: vec4<f32>,
    // Normale visibile (0..1); w: 1 grezzo, 0,875 grezzo scolpito (`SCULPTED`), 0,5 asportato fino in fondo, 0 nessun triangolo (pulito).
    @location(1) normal: vec4<f32>,
    // Punto visibile e la sua profondità.
    @location(2) pos: vec4<f32>,
};
@fragment
fn fs_g(@builtin(position) at: vec4<f32>) -> GOut {
    let seen = textureLoad(front, vec2<i32>(at.xy), 0);
    if (seen.w == 0.0) { return GOut(vec4<f32>(0.0), vec4<f32>(0.0), vec4<f32>(0.0)); }
    let t = u32(seen.w) - 1u;
    var p = seen.xyz;
    var n = smooth_at(t, p);
    var tool = tris[t * 4u + 1u].w;
    if (u.counts.y > 0u && contains(p)) {
        let d = ray_dir(p);
        // Si parte appena prima della superficie rasterizzata: t resta locale al pezzo (niente cancellazione float32).
        let o = p - d * (4.0 * eps());
        let hit = ray(o, d, 0.0);
        if (!hit.ok) { return GOut(vec4<f32>(0.0), vec4<f32>(0.0, 0.0, 0.0, 0.5), vec4<f32>(0.0)); }
        p = o + d * hit.distance;
        n = hit.normal;
        if (hit.origin.x < 0.0) { n = smooth_at(u32(-hit.origin.x) - 1u, p); }
        tool = hit.origin.y;
    }
    let clip = u.view_proj * vec4<f32>(p, 1.0);
    return GOut(vec4<f32>(shade(p, n, tool), 1.0), vec4<f32>(normalize(n) * 0.5 + 0.5, select(1.0, 0.875, fract(tool) > 0.1)), vec4<f32>(p, clip.z / clip.w));
}

/// Normale scritta da `packed` (stock_gpu.rs).
fn unpacked(v: f32) -> vec3<f32> {
    let k = u32(v) - 1u;
    let e = vec2<f32>(f32(k % 4096u), f32(k / 4096u)) / 4095.0 * 2.0 - 1.0;
    var n = vec3<f32>(e, 1.0 - abs(e.x) - abs(e.y));
    if (n.z < 0.0) { n = vec3<f32>((vec2<f32>(1.0) - abs(n.yx)) * select(vec2<f32>(-1.0), vec2<f32>(1.0), n.xy >= vec2<f32>(0.0)), n.z); }
    return normalize(n);
}
/// Normale liscia nel punto p del triangolo t (da 0): quelle dei tre vertici mescolate.
fn smooth_at(t: u32, p: vec3<f32>) -> vec3<f32> {
    let a = tris[t * 4u];
    let b = tris[t * 4u + 1u].xyz;
    let c = tris[t * 4u + 2u];
    let flat_n = tris[t * 4u + 3u];
    let n = cross(b - a.xyz, c.xyz - a.xyz);
    let l = dot(n, n);
    if (l < 1e-20) { return flat_n.xyz; }
    let v = clamp(dot(cross(p - a.xyz, c.xyz - a.xyz), n) / l, 0.0, 1.0);
    let w = clamp(dot(cross(b - a.xyz, p - a.xyz), n) / l, 0.0, 1.0);
    let s = normalize(unpacked(a.w) * max(1.0 - v - w, 0.0) + unpacked(flat_n.w) * v + unpacked(c.w) * w);
    // Una faccia vista di striscio resta rivolta all'osservatore: `shade` volterebbe la normale, con un salto di luce.
    let back = normalize(u.back.xyz);
    let away = dot(s, back) - 0.01;
    if (dot(flat_n.xyz, back) > 0.0 && away < 0.0) { return normalize(s - back * away); }
    return s;
}

fn ndc_of(p: vec3<f32>) -> vec3<f32> {
    let c = u.view_proj * vec4<f32>(p, 1.0);
    return c.xyz / c.w;
}
fn position_at(ndc: vec3<f32>) -> vec3<f32> {
    let p = u.inv_view_proj * vec4<f32>(ndc, 1.0);
    return p.xyz / p.w;
}
/// Spigoli vivi, salti di profondità e bordi come contorni di un texel (StockSurfacePass): i bordi verso il vuoto dal
/// lato del grezzo, pieghe e salti solo verso destra e in basso, così la linea non raddoppia.
fn edge_at(texel: vec2<i32>, n: vec3<f32>, p: vec3<f32>, sculpted: bool) -> f32 {
    let size = vec2<i32>(u.g.xy);
    let q = ndc_of(p);
    let px = vec2<f32>(2.0 / u.g.x, 2.0 / u.g.y);
    let scale = max(length(position_at(q + vec3<f32>(px.x, 0.0, 0.0)) - p), length(position_at(q + vec3<f32>(0.0, px.y, 0.0)) - p));
    var edge = 0.0;
    for (var k = 0; k < 4; k++) {
        var off = vec2<i32>(1, 0);
        if (k == 1) { off = vec2<i32>(-1, 0); } else if (k == 2) { off = vec2<i32>(0, 1); } else if (k == 3) { off = vec2<i32>(0, -1); }
        let o = clamp(texel + off, vec2<i32>(0), size - vec2<i32>(1));
        let other = textureLoad(g_normal, o, 0);
        if (other.w < 0.75) { edge = 1.0; continue; }
        if (k == 1 || k == 3) { continue; }
        let n2 = normalize(other.xyz * 2.0 - 1.0);
        let delta = textureLoad(g_pos, o, 0).xyz - p;
        // Fra due facce scolpite le creste fra una passata e l'altra non sono spigoli: solo pieghe oltre 60° circa.
        let bend = 1.0 - dot(n, n2);
        let crease = select(smoothstep(0.08, 0.2, bend), smoothstep(0.4, 0.55, bend), sculpted && other.w < 0.95);
        let jump = smoothstep(0.5, 1.5, min(abs(dot(n, delta)), abs(dot(n2, delta))) / max(scale, 1e-6));
        edge = max(edge, max(crease, jump));
    }
    return edge;
}

/// Profondità scritta dallo shader, spinta indietro come le facce di Solidcraft (`pushed`: FACE_BIAS non vale qui).
fn pushed(z: f32, slope: f32) -> f32 {
    let reversed = u.stock.w > 0.5;
    let step = select(1.0 / 16777216.0, abs(z) * 1.1920929e-7, reversed);
    let push = slope * 1.0 + step * 8.0;
    return clamp(z - select(-push, push, reversed), 0.0, 1.0);
}

struct SOut { @location(0) color: vec4<f32>, @builtin(frag_depth) depth: f32 };
@fragment
fn fs_scene(i: VOut) -> SOut {
    let texel = vec2<i32>(min(floor(i.pos.xy * u.g.xy / u.g.zw), u.g.xy - vec2<f32>(1.0)));
    let gn = textureLoad(g_normal, texel, 0);
    let gp = textureLoad(g_pos, texel, 0);
    let z = select(i.pos.z, gp.w, gn.w > 0.75);
    // Pendenza prima di ogni ramo (le derivate vogliono un flusso uniforme).
    let slope = max(abs(dpdx(z)), abs(dpdy(z)));
    if (gn.w > 0.25 && gn.w < 0.75) { discard; }
    if (gn.w < 0.25) {
        // Centro del pixel fuori dal grezzo (bordo con copertura parziale): la faccia del checkpoint com'è.
        return SOut(vec4<f32>(occluded(shade(i.wp, i.n, i.tool), i.n, i.pos.xy), 1.0), pushed(i.pos.z, slope));
    }
    var c = occluded(textureLoad(g_color, texel, 0).rgb, gn.xyz * 2.0 - 1.0, i.pos.xy);
    if (u.cut.w > 0.5) {
        let e = edge_at(texel, normalize(gn.xyz * 2.0 - 1.0), gp.xyz, gn.w < 0.95);
        c = mix(c, select(srgb_encode(u.ink.rgb), u.ink.rgb, u.back.w > 0.5), e);
    }
    return SOut(vec4<f32>(c, 1.0), pushed(z, slope));
}

struct OOut { @location(0) bits: u32, @location(1) normal: vec4<f32>, @builtin(frag_depth) depth: f32 };
/// Profondità e normale nel passaggio preliminare dell'occlusione, le cui mappe possono essere più piccole del fotogramma.
@fragment
fn fs_occlude(i: VOut) -> OOut {
    let q = ndc_of(i.wp);
    let uv = vec2<f32>(q.x * 0.5 + 0.5, 0.5 - q.y * 0.5);
    let texel = vec2<i32>(clamp(floor(uv * u.g.xy), vec2<f32>(0.0), u.g.xy - vec2<f32>(1.0)));
    let gn = textureLoad(g_normal, texel, 0);
    if (gn.w > 0.25 && gn.w < 0.75) { discard; }
    let hit = gn.w > 0.75;
    let z = select(i.pos.z, textureLoad(g_pos, texel, 0).w, hit);
    let n = select(i.n * 0.5 + 0.5, gn.xyz, hit);
    return OOut(bitcast<u32>(z), vec4<f32>(n, 1.0), z);
}
