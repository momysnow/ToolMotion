//! Sottrazione continua del grezzo sulla GPU, come `viewer/ContinuousStock.ts` e `StockSurfacePass.ts` della
//! prima versione: il motore dà checkpoint esatti del grezzo; fra un checkpoint e il tempo mostrato la GPU sottrae per pixel i
//! volumi spazzati dalle passate già iniziate, in un disegno di Solidcraft (`CustomPass`) con la profondità della scena.
//! È solo visualizzazione: volume, collisioni e provenienza definitivi restano quelli del motore.

use std::sync::{Arc, Mutex};

use solidcraft_viewport_gpu::view::{CustomPass, CustomView, GpuTarget, depth_compare, far_depth};
use tm_nc::engine_cuts::EngineCut;

use crate::{Count, count};

/// Superficie di un checkpoint: albero di riquadri in ordine di visita (ogni nodo sa dove saltare) e triangoli nelle
/// foglie, contigui. Nodo: (minimo, salto) (massimo, primo triangolo) (conteggio). Triangolo: (a, na) (b, utensile) (c, nc)
/// (normale, nb), con le normali lisce dei vertici scritte da `packed` e l'utensile più `SCULPTED` sulle facce scolpite.
pub struct Surface {
    pub nodes: Vec<[f32; 4]>,
    pub tris: Vec<[f32; 4]>,
}

const LEAF: usize = 8;
/// Si somma al numero dell'utensile, che lo shader arrotonda: faccia o passata scolpita (`stock_engine::sculpted`).
const SCULPTED: f32 = 0.25;
/// Larghezza di un triangolo, mm, oltre cui non può essere una cresta.
const WIDE: f32 = 2.0;

/// Un versore in un f32: ottaedro a 12 bit per lato più 1, esatto fino a 2^24.
fn packed(n: [f32; 3]) -> f32 {
    let l = n[0].abs() + n[1].abs() + n[2].abs();
    let [x, y, z] = n.map(|v| v / l.max(1e-30));
    let (x, y) = if z < 0.0 { ((1.0 - y.abs()) * 1f32.copysign(x), (1.0 - x.abs()) * 1f32.copysign(y)) } else { (x, y) };
    let q = |v: f32| ((v * 0.5 + 0.5).clamp(0.0, 1.0) * 4095.0).round() as u32;
    (q(x) + q(y) * 4096 + 1) as f32
}

/// Limiti allargati quanto basta a restare prudenti anche dopo la conversione a f32 (`renderCutTree`).
fn padded(lo: [f32; 3], hi: [f32; 3]) -> ([f32; 3], [f32; 3]) {
    let pad = |i: usize| (lo[i].abs().max(hi[i].abs()) * 5e-7).max(1e-4);
    ([0, 1, 2].map(|i| lo[i] - pad(i)), [0, 1, 2].map(|i| hi[i] + pad(i)))
}

/// Albero di riquadri su `items` (indice, minimo, massimo): nodi in ordine di visita, foglie di al più `LEAF`, divise a
/// metà lungo l'asse dove i centri sono più sparsi. `extra(items)` dà il quarto valore del terzo vec4 di ciascun nodo.
fn tree(items: &mut [(u32, [f32; 3], [f32; 3])], nodes: &mut Vec<[f32; 4]>, order: &mut Vec<u32>, info: &dyn Fn(&[(u32, [f32; 3], [f32; 3])]) -> f32) -> usize {
    let at = nodes.len() / 3;
    nodes.extend([[0.0; 4]; 3]);
    let (mut lo, mut hi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    let (mut clo, mut chi) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    for (_, a, b) in items.iter() {
        for i in 0..3 {
            lo[i] = lo[i].min(a[i]);
            hi[i] = hi[i].max(b[i]);
            let c = (a[i] + b[i]) * 0.5;
            clo[i] = clo[i].min(c);
            chi[i] = chi[i].max(c);
        }
    }
    let (lo, hi) = padded(lo, hi);
    let spread = [0, 1, 2].map(|i| chi[i] - clo[i]);
    let axis = if spread[1] > spread[0] { 1 } else { 0 };
    let split = if spread[2] > spread[axis] { 2 } else { axis };
    let centre = |x: &(u32, [f32; 3], [f32; 3])| x.1[split] + x.2[split];
    items.sort_by(|a, b| centre(a).total_cmp(&centre(b)).then(a.0.cmp(&b.0)));
    let (first, count) = if items.len() <= LEAF {
        let first = order.len();
        order.extend(items.iter().map(|x| x.0));
        (first, items.len())
    } else {
        let middle = items.len() / 2;
        let (left, right) = items.split_at_mut(middle);
        tree(left, nodes, order, info);
        tree(right, nodes, order, info);
        (0, 0)
    };
    let skip = (nodes.len() / 3) as f32;
    nodes[at * 3] = [lo[0], lo[1], lo[2], skip];
    nodes[at * 3 + 1] = [hi[0], hi[1], hi[2], first as f32];
    nodes[at * 3 + 2] = [count as f32, info(items), split as f32, 0.0];
    at
}

/// Superficie di un checkpoint dai suoi triangoli sciolti, dalle normali lisce dei loro vertici e, per ciascuno, l'utensile
/// che l'ha lavorato (base 1) e se è scolpito.
pub fn surface(positions: &[[f32; 3]], normals: &[[f32; 3]], tool: &[u32], sculpted: &[bool]) -> Surface {
    let mut items: Vec<(u32, [f32; 3], [f32; 3])> = positions
        .chunks_exact(3)
        .enumerate()
        .map(|(i, t)| (i as u32, [0, 1, 2].map(|k| t[0][k].min(t[1][k]).min(t[2][k])), [0, 1, 2].map(|k| t[0][k].max(t[1][k]).max(t[2][k]))))
        .collect();
    let (mut nodes, mut order) = (vec![], vec![]);
    if !items.is_empty() {
        tree(&mut items, &mut nodes, &mut order, &|_| 0.0);
    }
    let mut tris = Vec::with_capacity(order.len() * 4);
    for &i in &order {
        let t = &positions[i as usize * 3..i as usize * 3 + 3];
        let (u, v) = ([0, 1, 2].map(|k| t[1][k] - t[0][k]), [0, 1, 2].map(|k| t[2][k] - t[0][k]));
        let n = [u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0]];
        let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt();
        let n = if l > 0.0 { n.map(|x| x / l) } else { [0.0, 0.0, 1.0] };
        // Una faccia larga è una parete, non una cresta fra due passate: i suoi spigoli si segnano.
        let long = [0, 1, 2].map(|k| (0..3).map(|c| (t[k][c] - t[(k + 1) % 3][c]).powi(2)).sum::<f32>().sqrt()).into_iter().fold(0.0, f32::max);
        let tool = tool.get(i as usize).copied().unwrap_or(0) as f32 + if sculpted.get(i as usize) == Some(&true) && l < WIDE * long { SCULPTED } else { 0.0 };
        let [na, nb, nc] = [0, 1, 2].map(|k| packed(normals.get(i as usize * 3 + k).copied().unwrap_or(n)));
        tris.extend([[t[0][0], t[0][1], t[0][2], na], [t[1][0], t[1][1], t[1][2], tool], [t[2][0], t[2][1], t[2][2], nc], [n[0], n[1], n[2], nb]]);
    }
    Surface { nodes, tris }
}

/// Passate da sottrarre sopra un checkpoint (`RenderSpan`): sei vec4 per passata nell'ordine dell'albero, tempi relativi
/// all'inizio della finestra, e gli inizi in ordine per sapere quante sono iniziate.
pub struct Span {
    pub cuts: Vec<[f32; 4]>,
    pub nodes: Vec<[f32; 4]>,
    pub low: [f32; 3],
    pub high: [f32; 3],
    pub start: f64,
    pub ceiling: f64,
    starts: Vec<f64>,
    /// Riquadro, inizio e fine (assoluti) di ogni passata: i pixel che cambiano fra due tempi.
    boxes: Vec<([f32; 3], [f32; 3], f64, f64)>,
}

impl Span {
    /// Passate iniziate al tempo t (assoluto).
    pub fn started(&self, t: f64) -> usize { self.starts.partition_point(|&s| s < t) }
}

/// Riquadro di una passata inclinata: punta e fine del tagliente alle due pose, allargati del raggio.
fn tilted_bounds(c: &EngineCut) -> ([f32; 3], [f32; 3]) {
    let a = c.axis.as_ref().expect("passata inclinata");
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for (p, d) in [(c.from, a.from), (c.to, a.to)] {
        for h in [0.0, if c.undercut { c.shoulder_length.max(c.cutting_length) } else { c.cutting_length }] {
            for i in 0..3 {
                let v = p[i] + d[i] * h;
                lo[i] = lo[i].min(v - c.radius);
                hi[i] = hi[i].max(v + c.radius);
            }
        }
    }
    (lo.map(|x| x as f32), hi.map(|x| x as f32))
}

/// Riquadro dove la passata può togliere materiale: verticale fino al soffitto `ceiling`.
pub fn cut_bounds(c: &EngineCut, ceiling: f64) -> ([f32; 3], [f32; 3]) {
    if c.axis.is_some() { return tilted_bounds(c); }
    (
        [c.from[0].min(c.to[0]) - c.radius, c.from[1].min(c.to[1]) - c.radius, c.from[2].min(c.to[2])].map(|x| x as f32),
        [c.from[0].max(c.to[0]) + c.radius, c.from[1].max(c.to[1]) + c.radius, ceiling].map(|x| x as f32),
    )
}

/// La finestra di passate `list` (passata, inizio, fine) sopra un checkpoint al tempo `start`, sotto il soffitto `ceiling`.
// shortcut: niente `coalesceRenderCuts` né pareti d'arco (`cadArcWall`): il piano arriva con gli archi già in corde.
pub fn span(list: &[(&EngineCut, f64, f64)], start: f64, ceiling: f64) -> Span {
    let boxes: Vec<(u32, [f32; 3], [f32; 3])> = list
        .iter()
        .enumerate()
        .map(|(i, (c, _, _))| { let (lo, hi) = cut_bounds(c, ceiling); (i as u32, lo, hi) })
        .collect();
    let (mut low, mut high) = ([f32::INFINITY; 3], [f32::NEG_INFINITY; 3]);
    for (_, a, b) in &boxes {
        for i in 0..3 {
            low[i] = low[i].min(a[i]);
            high[i] = high[i].max(b[i]);
        }
    }
    let (mut nodes, mut order) = (vec![], vec![]);
    let first_start = |items: &[(u32, [f32; 3], [f32; 3])]| items.iter().map(|x| (list[x.0 as usize].1 - start) as f32).fold(f32::INFINITY, f32::min);
    let cut_boxes = boxes.iter().map(|(i, lo, hi)| (*lo, *hi, list[*i as usize].1, list[*i as usize].2)).collect();
    let mut items = boxes;
    if !items.is_empty() {
        tree(&mut items, &mut nodes, &mut order, &first_start);
    }
    let mut cuts = Vec::with_capacity(order.len() * 6);
    for &i in &order {
        let (c, s, e) = list[i as usize];
        let f = |v: f64| v as f32;
        let (af, at) = c.axis.as_ref().map_or(([0.0; 3], [0.0; 3]), |a| (a.from, a.to));
        cuts.extend([
            [f(c.from[0]), f(c.from[1]), f(c.from[2]), f(c.radius)],
            [f(c.to[0]), f(c.to[1]), f(c.to[2]), f(s - start)],
            [f(e - start), f(c.tip_angle), c.operation_index as f32, c.tool_index as f32 + if crate::stock_engine::sculpted(c) { SCULPTED } else { 0.0 }],
            // Fresa per sottosquadri: testa, raggio del collo e sua fine lungo l'asse (passate inclinate).
            // shortcut: inclinato, il collo arriva alla spalla e non oltre il grezzo come nella CPU; 5 assi con frese a T rari.
            if c.undercut { [f(c.corner_radius), f(c.cutting_length), f(c.shank_radius), f(c.shoulder_length)] } else { [f(c.corner_radius), 0.0, 0.0, 0.0] },
            [f(af[0]), f(af[1]), f(af[2]), if c.axis.is_some() { 1.0 } else { 0.0 }],
            [f(at[0]), f(at[1]), f(at[2]), f(c.cutting_length)],
        ]);
    }
    let mut starts: Vec<f64> = list.iter().map(|x| x.1).collect();
    starts.sort_by(f64::total_cmp);
    Span { cuts, nodes, low, high, start, ceiling, starts, boxes: cut_boxes }
}

/// Inversa di una matrice 4×4 per colonne (Gauss-Jordan con pivot): None se singolare.
fn invert(m: [[f64; 4]; 4]) -> Option<[[f64; 4]; 4]> {
    // Righe [A | I] con A[r][c] = m[c][r].
    let mut a = [[0.0; 8]; 4];
    for (r, row) in a.iter_mut().enumerate() {
        for c in 0..4 {
            row[c] = m[c][r];
        }
        row[4 + r] = 1.0;
    }
    for c in 0..4 {
        let p = (c..4).max_by(|&x, &y| a[x][c].abs().total_cmp(&a[y][c].abs()))?;
        if a[p][c].abs() < 1e-300 {
            return None;
        }
        a.swap(c, p);
        let d = a[c][c];
        a[c].iter_mut().for_each(|v| *v /= d);
        for r in 0..4 {
            if r != c {
                let k = a[r][c];
                for j in 0..8 {
                    a[r][j] -= k * a[c][j];
                }
            }
        }
    }
    let mut out = [[0.0; 4]; 4];
    for (c, col) in out.iter_mut().enumerate() {
        for (r, v) in col.iter_mut().enumerate() {
            *v = a[r][4 + c];
        }
    }
    Some(out)
}

/// Ciò che il disegno mostra: superficie e finestra con le loro versioni, tempo e stile.
#[derive(Default)]
pub struct Inputs {
    pub surface: Option<(u64, Arc<Surface>)>,
    pub span: Option<(u64, Arc<Span>)>,
    /// Tempo di programma mostrato.
    pub time: f64,
    pub precision: f64,
    /// Quote alta e bassa del grezzo (rampa della profondità).
    pub top: f64,
    pub bottom: f64,
    /// 0 materiale, 1 utensile, 2 profondità.
    pub mode: u32,
    /// Colori lineari: grezzo iniziale, facce lavorate, contorni, tavolozza degli utensili.
    pub stock: [f32; 3],
    pub cut: [f32; 3],
    pub ink: [f32; 3],
    pub palette: Vec<[f32; 3]>,
    pub contours: bool,
    /// Verso l'alto della stanza nel sistema del pezzo.
    pub up: [f32; 3],
}

/// Il disegno del grezzo per Solidcraft: gli ingressi li scrive l'app, le risorse le crea `prepare`.
#[derive(Default)]
pub struct StockGpu {
    pub inputs: Mutex<Inputs>,
    gpu: Mutex<Option<Gpu>>,
}

/// Immagine intermedia: colore, normale, punto visibile, profondità; punto e triangolo del checkpoint davanti a ogni pixel.
struct GTargets {
    size: [u32; 2],
    views: [wgpu::TextureView; 5],
    bind: wgpu::BindGroup,
    /// Quello che legge il passaggio delle passate: il solo `tm_stock_front`.
    front: wgpu::BindGroup,
}

struct Gpu {
    target: (wgpu::TextureFormat, Option<wgpu::TextureFormat>, u32),
    layout0: wgpu::BindGroupLayout,
    layout1: wgpu::BindGroupLayout,
    front_layout: wgpu::BindGroupLayout,
    front_pipe: wgpu::RenderPipeline,
    g_pipe: wgpu::RenderPipeline,
    scene_pipe: wgpu::RenderPipeline,
    occlude_pipe: wgpu::RenderPipeline,
    uniform: wgpu::Buffer,
    /// Nodi e triangoli della superficie, passate e loro nodi.
    buffers: [wgpu::Buffer; 4],
    bind: wgpu::BindGroup,
    surface_v: Option<u64>,
    span_v: Option<u64>,
    vertices: u32,
    g: Option<GTargets>,
    /// Chiave di tutto ciò che non è il tempo e tempo dell'ultima immagine intermedia: con la stessa chiave si rifanno
    /// solo i pixel delle passate avanzate nel frattempo.
    last: Option<(u64, f64)>,
}

const G_FORMATS: [wgpu::TextureFormat; 3] = [wgpu::TextureFormat::Rgba16Float, wgpu::TextureFormat::Rgba16Float, wgpu::TextureFormat::Rgba32Float];
const FRONT_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba32Float;
const G_DEPTH: wgpu::TextureFormat = wgpu::TextureFormat::Depth32Float;
/// Pixel dell'immagine intermedia al più (come `FULL_PIXELS` di StockSurfacePass).
const G_PIXELS: f64 = 4.0 * 1024.0 * 1024.0;
const UNIFORM_BYTES: u64 = 64 * 2 + 16 * 10 + 16 * 16 + 16;

fn storage(device: &wgpu::Device, data: &[[f32; 4]], label: &str) -> wgpu::Buffer {
    use wgpu::util::DeviceExt as _;
    // Un buffer di memoria non può essere vuoto: almeno un vec4.
    let bytes: Vec<u8> = if data.is_empty() { vec![0; 16] } else { data.iter().flatten().flat_map(|v| v.to_le_bytes()).collect() };
    device.create_buffer_init(&wgpu::util::BufferInitDescriptor { label: Some(label), contents: &bytes, usage: wgpu::BufferUsages::STORAGE })
}

fn bind0(device: &wgpu::Device, layout: &wgpu::BindGroupLayout, uniform: &wgpu::Buffer, b: &[wgpu::Buffer; 4]) -> wgpu::BindGroup {
    fn entry(i: u32, buf: &wgpu::Buffer) -> wgpu::BindGroupEntry<'_> { wgpu::BindGroupEntry { binding: i, resource: buf.as_entire_binding() } }
    device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("tm_stock"),
        layout,
        entries: &[entry(0, uniform), entry(1, &b[0]), entry(2, &b[1]), entry(3, &b[2]), entry(4, &b[3])],
    })
}

impl Gpu {
    fn new(device: &wgpu::Device, target: &GpuTarget) -> Gpu {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor { label: Some("tm_stock"), source: wgpu::ShaderSource::Wgsl(include_str!("stock_gpu.wgsl").into()) });
        let vis = wgpu::ShaderStages::VERTEX | wgpu::ShaderStages::FRAGMENT;
        let buf = |i: u32, ty: wgpu::BufferBindingType| wgpu::BindGroupLayoutEntry {
            binding: i,
            visibility: vis,
            ty: wgpu::BindingType::Buffer { ty, has_dynamic_offset: false, min_binding_size: None },
            count: None,
        };
        let ro = wgpu::BufferBindingType::Storage { read_only: true };
        let layout0 = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tm_stock"),
            entries: &[buf(0, wgpu::BufferBindingType::Uniform), buf(1, ro), buf(2, ro), buf(3, ro), buf(4, ro)],
        });
        let tex = |i: u32| wgpu::BindGroupLayoutEntry {
            binding: i,
            visibility: wgpu::ShaderStages::FRAGMENT,
            ty: wgpu::BindingType::Texture { sample_type: wgpu::TextureSampleType::Float { filterable: false }, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false },
            count: None,
        };
        let layout1 = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("tm_stock_g"), entries: &[tex(0), tex(1), tex(2)] });
        let reversed = target.reversed_depth();
        let front_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor { label: Some("tm_stock_front"), entries: &[tex(3)] });
        let pipeline = |layouts: &[Option<&wgpu::BindGroupLayout>], vertex: &str, fragment: &str, targets: &[Option<wgpu::ColorTargetState>], depth: Option<wgpu::DepthStencilState>, samples: u32| {
            let layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor { label: Some("tm_stock"), bind_group_layouts: layouts, immediate_size: 0 });
            device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
                label: Some("tm_stock"),
                layout: Some(&layout),
                vertex: wgpu::VertexState { module: &module, entry_point: Some(vertex), compilation_options: Default::default(), buffers: &[] },
                fragment: Some(wgpu::FragmentState { module: &module, entry_point: Some(fragment), compilation_options: Default::default(), targets }),
                primitive: wgpu::PrimitiveState::default(),
                depth_stencil: depth,
                multisample: wgpu::MultisampleState { count: samples, mask: !0, alpha_to_coverage_enabled: false },
                multiview_mask: None,
                cache: None,
            })
        };
        let g_depth = wgpu::DepthStencilState { format: G_DEPTH, depth_write_enabled: Some(true), depth_compare: Some(depth_compare(reversed, wgpu::CompareFunction::Less)), stencil: Default::default(), bias: Default::default() };
        let solid = |format| Some(wgpu::ColorTargetState { format, blend: None, write_mask: wgpu::ColorWrites::ALL });
        // A pari profondità (lo spigolo fra due facce) vince l'ultimo triangolo, come nel disegno della scena.
        let front_depth = wgpu::DepthStencilState { depth_compare: Some(depth_compare(reversed, wgpu::CompareFunction::LessEqual)), ..g_depth.clone() };
        let front_pipe = pipeline(&[Some(&layout0)], "vs", "fs_front", &[solid(FRONT_FORMAT)], Some(front_depth), 1);
        let g_pipe = pipeline(&[Some(&layout0), Some(&front_layout)], "vs_full", "fs_g", &G_FORMATS.map(solid), None, 1);
        let scene_depth = wgpu::DepthStencilState {
            format: target.depth.unwrap_or(wgpu::TextureFormat::Depth24PlusStencil8),
            depth_write_enabled: Some(true),
            depth_compare: Some(depth_compare(reversed, wgpu::CompareFunction::LessEqual)),
            stencil: Default::default(),
            bias: Default::default(),
        };
        // Come `ao::Resources::layout` del renderer: wgpu tratta due layout uguali come lo stesso, e il gruppo 2 è già messo.
        let ao = |i: u32, sample_type| wgpu::BindGroupLayoutEntry { ty: wgpu::BindingType::Texture { sample_type, view_dimension: wgpu::TextureViewDimension::D2, multisampled: false }, ..tex(i) };
        let layout2 = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("tm_stock_ao"),
            entries: &[ao(0, wgpu::TextureSampleType::Uint), tex(1), tex(2)],
        });
        let occlude_pipe = pipeline(&[Some(&layout0), Some(&layout1)], "vs", "fs_occlude", &[wgpu::TextureFormat::R32Uint, wgpu::TextureFormat::Rgba8Unorm].map(solid), Some(g_depth), 1);
        let scene_pipe = pipeline(
            &[Some(&layout0), Some(&layout1), Some(&layout2)],
            "vs",
            "fs_scene",
            &[solid(target.format)],
            Some(scene_depth),
            target.samples.max(1),
        );
        let uniform = device.create_buffer(&wgpu::BufferDescriptor { label: Some("tm_stock_u"), size: UNIFORM_BYTES, usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST, mapped_at_creation: false });
        let buffers = ["tm_stock_nodes", "tm_stock_tris", "tm_stock_cuts", "tm_stock_cut_nodes"].map(|l| storage(device, &[], l));
        let bind = bind0(device, &layout0, &uniform, &buffers);
        Gpu {
            target: (target.format, target.depth, target.samples),
            layout0,
            layout1,
            front_layout,
            front_pipe,
            g_pipe,
            scene_pipe,
            occlude_pipe,
            uniform,
            buffers,
            bind,
            surface_v: None,
            span_v: None,
            vertices: 0,
            g: None,
            last: None,
        }
    }

    fn g_targets(&mut self, device: &wgpu::Device, size: [u32; 2]) {
        if self.g.as_ref().is_some_and(|g| g.size == size) {
            return;
        }
        let texture = |format, label| {
            device
                .create_texture(&wgpu::TextureDescriptor {
                    label: Some(label),
                    size: wgpu::Extent3d { width: size[0], height: size[1], depth_or_array_layers: 1 },
                    mip_level_count: 1,
                    sample_count: 1,
                    dimension: wgpu::TextureDimension::D2,
                    format,
                    usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::TEXTURE_BINDING,
                    view_formats: &[],
                })
                .create_view(&Default::default())
        };
        let views = [texture(G_FORMATS[0], "tm_stock_color"), texture(G_FORMATS[1], "tm_stock_normal"), texture(G_FORMATS[2], "tm_stock_pos"), texture(G_DEPTH, "tm_stock_depth"), texture(FRONT_FORMAT, "tm_stock_front")];
        fn entry(i: u32, v: &wgpu::TextureView) -> wgpu::BindGroupEntry<'_> { wgpu::BindGroupEntry { binding: i, resource: wgpu::BindingResource::TextureView(v) } }
        let bind = device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("tm_stock_g"), layout: &self.layout1, entries: &[entry(0, &views[0]), entry(1, &views[1]), entry(2, &views[2])] });
        let front = device.create_bind_group(&wgpu::BindGroupDescriptor { label: Some("tm_stock_front"), layout: &self.front_layout, entries: &[entry(3, &views[4])] });
        self.g = Some(GTargets { size, views, bind, front });
    }
}

/// Rettangolo dell'immagine intermedia `g` (x, y, larghezza, altezza) dove cadono i riquadri `boxes` visti con
/// `view_proj`, allargato di due texel per i contorni; None se un vertice è dietro l'osservatore (vale tutta l'immagine).
fn screen_rect(view_proj: &[[f32; 4]; 4], boxes: impl Iterator<Item = ([f32; 3], [f32; 3])>, g: [u32; 2]) -> Option<[u32; 4]> {
    let (mut lo, mut hi) = ([f32::INFINITY; 2], [f32::NEG_INFINITY; 2]);
    for (a, b) in boxes {
        for k in 0..8 {
            let p = [if k & 1 == 0 { a[0] } else { b[0] }, if k & 2 == 0 { a[1] } else { b[1] }, if k & 4 == 0 { a[2] } else { b[2] }];
            let c = |r: usize| view_proj[0][r] * p[0] + view_proj[1][r] * p[1] + view_proj[2][r] * p[2] + view_proj[3][r];
            let w = c(3);
            if w <= 1e-6 {
                return None;
            }
            let s = [(c(0) / w * 0.5 + 0.5) * g[0] as f32, (0.5 - c(1) / w * 0.5) * g[1] as f32];
            for i in 0..2 {
                lo[i] = lo[i].min(s[i]);
                hi[i] = hi[i].max(s[i]);
            }
        }
    }
    if lo[0] > hi[0] {
        return Some([0, 0, 0, 0]);
    }
    let x0 = (lo[0] - 2.0).floor().clamp(0.0, g[0] as f32) as u32;
    let y0 = (lo[1] - 2.0).floor().clamp(0.0, g[1] as f32) as u32;
    let x1 = (hi[0] + 3.0).ceil().clamp(0.0, g[0] as f32) as u32;
    let y1 = (hi[1] + 3.0).ceil().clamp(0.0, g[1] as f32) as u32;
    Some([x0, y0, x1.saturating_sub(x0), y1.saturating_sub(y0)])
}

/// Byte dell'uniforme (`struct U` dello shader).
fn uniform_bytes(i: &Inputs, view: &CustomView, reversed: bool, g: [u32; 2], started: u32, nodes: u32, cut_nodes: u32, span: Option<&Span>) -> Vec<u8> {
    let mut f: Vec<f32> = view.view_proj.iter().flatten().copied().collect();
    let vp = view.view_proj.map(|c| c.map(f64::from));
    let inv = invert(vp).unwrap_or([[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]);
    f.extend(inv.iter().flatten().map(|&v| v as f32));
    f.extend(view.eye);
    f.extend([view.back[0], view.back[1], view.back[2], if view.linear { 1.0 } else { 0.0 }]);
    let (low, high, start, ceiling) = span.map_or(([0.0; 3], [0.0; 3], 0.0, 0.0), |s| (s.low, s.high, s.start, s.ceiling));
    f.extend([low[0], low[1], low[2], (i.time - start) as f32]);
    f.extend([high[0], high[1], high[2], ceiling as f32]);
    let epsilon = (i.precision * 0.001).max(1e-5);
    f.extend([epsilon as f32, (i.precision * 0.02).max(epsilon) as f32, i.top as f32, i.bottom as f32]);
    let mut bytes: Vec<u8> = f.iter().flat_map(|v| v.to_le_bytes()).collect();
    bytes.extend([nodes, started, cut_nodes, i.mode].iter().flat_map(|v| v.to_le_bytes()));
    let mut f: Vec<f32> = vec![];
    f.extend([i.stock[0], i.stock[1], i.stock[2], if reversed { 1.0 } else { 0.0 }]);
    f.extend([i.cut[0], i.cut[1], i.cut[2], if i.contours { 1.0 } else { 0.0 }]);
    f.extend([i.ink[0], i.ink[1], i.ink[2], i.palette.len().min(16) as f32]);
    f.extend([g[0] as f32, g[1] as f32, view.frame_px[0] as f32, view.frame_px[1] as f32]);
    for k in 0..16 {
        let c = i.palette.get(k).copied().unwrap_or([0.0; 3]);
        f.extend([c[0], c[1], c[2], 0.0]);
    }
    f.extend([i.up[0], i.up[1], i.up[2], 0.0]);
    bytes.extend(f.iter().flat_map(|v| v.to_le_bytes()));
    debug_assert_eq!(bytes.len() as u64, UNIFORM_BYTES);
    bytes
}

impl CustomPass for StockGpu {
    fn prepare(&self, device: &wgpu::Device, queue: &wgpu::Queue, encoder: &mut wgpu::CommandEncoder, target: &GpuTarget, view: &CustomView) {
        let inputs = self.inputs.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let mut slot = self.gpu.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let key = (target.format, target.depth, target.samples);
        if slot.as_ref().is_none_or(|g| g.target != key) {
            *slot = Some(Gpu::new(device, target));
        }
        let Some(gpu) = slot.as_mut() else { return };
        let mut rebind = false;
        let surface_v = inputs.surface.as_ref().map(|s| s.0);
        if gpu.surface_v != surface_v {
            let s = inputs.surface.as_ref().map(|s| s.1.clone());
            gpu.buffers[0] = storage(device, s.as_ref().map_or(&[], |s| &s.nodes), "tm_stock_nodes");
            gpu.buffers[1] = storage(device, s.as_ref().map_or(&[], |s| &s.tris), "tm_stock_tris");
            gpu.vertices = s.as_ref().map_or(0, |s| (s.tris.len() / 4 * 3) as u32);
            count(Count::StockTriangles, gpu.vertices as usize / 3);
            gpu.surface_v = surface_v;
            rebind = true;
        }
        let span_v = inputs.span.as_ref().map(|s| s.0);
        if gpu.span_v != span_v {
            let s = inputs.span.as_ref().map(|s| s.1.clone());
            gpu.buffers[2] = storage(device, s.as_ref().map_or(&[], |s| &s.cuts), "tm_stock_cuts");
            gpu.buffers[3] = storage(device, s.as_ref().map_or(&[], |s| &s.nodes), "tm_stock_cut_nodes");
            gpu.span_v = span_v;
            rebind = true;
        }
        if rebind {
            gpu.bind = bind0(device, &gpu.layout0, &gpu.uniform, &gpu.buffers);
        }
        let frame = view.frame_px.map(|v| v.max(1));
        let scale = (G_PIXELS / (f64::from(frame[0]) * f64::from(frame[1]))).sqrt().min(1.0);
        let max = device.limits().max_texture_dimension_2d;
        let g = frame.map(|v| ((f64::from(v) * scale).floor() as u32).clamp(1, max));
        gpu.g_targets(device, g);
        let span = inputs.span.as_ref().map(|s| s.1.as_ref());
        let started = span.map_or(0, |s| s.started(inputs.time)) as u32;
        let nodes = inputs.surface.as_ref().map_or(0, |s| s.1.nodes.len() / 3) as u32;
        let cut_nodes = span.map_or(0, |s| s.nodes.len() / 3) as u32;
        let reversed = target.reversed_depth();
        let bytes = uniform_bytes(&inputs, view, reversed, g, started, nodes, cut_nodes, span);
        queue.write_buffer(&gpu.uniform, 0, &bytes);
        // Tutto l'uniforme tranne il tempo (`low.w`, byte 172..176) e le passate iniziate (`counts.y`, 212..216), più le
        // versioni dei dati.
        let key = bytes.iter().enumerate().filter(|(k, _)| !(172..176).contains(k) && !(212..216).contains(k)).fold(0xcbf2_9ce4_8422_2325u64, |h, (_, &b)| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3));
        let key = key ^ surface_v.unwrap_or(0).rotate_left(21) ^ span_v.unwrap_or(0).rotate_left(42);
        // Stessa vista e stessi dati: cambiano solo i pixel delle passate attive fra il tempo di prima e quello di ora.
        let region = match (gpu.last, span) {
            (Some((k, before)), Some(sp)) if k == key => {
                let (a, b) = (before.min(inputs.time), before.max(inputs.time));
                screen_rect(&view.view_proj, sp.boxes.iter().filter(|x| x.2 <= b && x.3 >= a).map(|x| (x.0, x.1)), g)
            }
            (Some((k, _)), None) if k == key => Some([0, 0, 0, 0]),
            _ => None,
        };
        gpu.last = Some((key, inputs.time));
        if region.is_some_and(|r| r[2] == 0 || r[3] == 0) {
            return;
        }
        let Some(t) = gpu.g.as_ref() else { return };
        count(if region.is_none() { Count::StockFull } else { Count::StockPartial }, 1);
        let far = wgpu::Operations { load: wgpu::LoadOp::Clear(far_depth(reversed)), store: wgpu::StoreOp::Discard };
        if region.is_none() {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("tm_stock_front"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment { view: &t.views[4], depth_slice: None, resolve_target: None, ops: wgpu::Operations { load: wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT), store: wgpu::StoreOp::Store } })],
                depth_stencil_attachment: Some(wgpu::RenderPassDepthStencilAttachment { view: &t.views[3], depth_ops: Some(far), stencil_ops: None }),
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            if gpu.vertices > 0 {
                pass.set_pipeline(&gpu.front_pipe);
                pass.set_bind_group(0, &gpu.bind, &[]);
                pass.draw(0..gpu.vertices, 0..1);
            }
        }
        let load = if region.is_some() { wgpu::LoadOp::Load } else { wgpu::LoadOp::Clear(wgpu::Color::TRANSPARENT) };
        let color = |v| Some(wgpu::RenderPassColorAttachment { view: v, depth_slice: None, resolve_target: None, ops: wgpu::Operations { load, store: wgpu::StoreOp::Store } });
        let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
            label: Some("tm_stock_g"),
            color_attachments: &[color(&t.views[0]), color(&t.views[1]), color(&t.views[2])],
            depth_stencil_attachment: None,
            timestamp_writes: None,
            occlusion_query_set: None,
            multiview_mask: None,
        });
        pass.set_pipeline(&gpu.g_pipe);
        pass.set_bind_group(0, &gpu.bind, &[]);
        pass.set_bind_group(1, &t.front, &[]);
        if let Some(r) = region {
            pass.set_scissor_rect(r[0], r[1], r[2], r[3]);
        }
        pass.draw(0..3, 0..1);
    }

    fn draw(&self, pass: &mut wgpu::RenderPass<'static>) { self.paint(pass, |g| &g.scene_pipe) }
    fn occlude(&self, pass: &mut wgpu::RenderPass<'_>) { self.paint(pass, |g| &g.occlude_pipe) }
}

impl StockGpu {
    fn paint(&self, pass: &mut wgpu::RenderPass<'_>, pipe: fn(&Gpu) -> &wgpu::RenderPipeline) {
        let slot = self.gpu.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        let Some(gpu) = slot.as_ref() else { return };
        let Some(g) = gpu.g.as_ref() else { return };
        if gpu.vertices == 0 {
            return;
        }
        pass.set_pipeline(pipe(gpu));
        pass.set_bind_group(0, &gpu.bind, &[]);
        pass.set_bind_group(1, &g.bind, &[]);
        pass.draw(0..gpu.vertices, 0..1);
    }
}

/// Il disegno da mettere (o togliere) nella vista `slot` di Solidcraft prima del suo fotogramma: una richiamata vuota
/// aggiunta prima di quella della vista, perché egui prepara le richiamate nell'ordine in cui sono state aggiunte.
pub struct SetPass(pub u64, pub Option<(u64, Arc<dyn CustomPass>)>);

impl egui_wgpu::CallbackTrait for SetPass {
    fn prepare(&self, _: &wgpu::Device, _: &wgpu::Queue, _: &egui_wgpu::ScreenDescriptor, _: &mut wgpu::CommandEncoder, resources: &mut egui_wgpu::CallbackResources) -> Vec<wgpu::CommandBuffer> {
        if let Some(r) = resources.get_mut::<solidcraft_viewport_gpu::view::Renderer>() {
            r.set_custom_pass(self.0, self.1.clone());
        }
        Vec::new()
    }
    fn paint(&self, _: egui::PaintCallbackInfo, _: &mut wgpu::RenderPass<'static>, _: &egui_wgpu::CallbackResources) {}
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shader_is_valid_wgsl() {
        let module = naga::front::wgsl::parse_str(include_str!("stock_gpu.wgsl")).unwrap_or_else(|e| panic!("{}", e.emit_to_string(include_str!("stock_gpu.wgsl"))));
        naga::valid::Validator::new(naga::valid::ValidationFlags::all(), naga::valid::Capabilities::all()).validate(&module).unwrap_or_else(|e| panic!("{e:?}"));
    }

    /// Il riquadro unitario visto da una proiezione che lo porta su tutto lo schermo copre tutta l'immagine; dietro
    /// l'osservatore non si limita nulla; senza riquadri non c'è niente da rifare.
    #[test]
    fn screen_rect_bounds_the_boxes() {
        let id = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
        assert_eq!(screen_rect(&id, [([0.0, 0.0, 0.0], [0.5, 0.5, 0.0])].into_iter(), [100, 100]), Some([48, 23, 30, 30]));
        let behind = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, -1.0], [0.0, 0.0, 0.0, 0.0]];
        assert_eq!(screen_rect(&behind, [([0.0; 3], [1.0; 3])].into_iter(), [100, 100]), None);
        assert_eq!(screen_rect(&id, std::iter::empty(), [100, 100]), Some([0, 0, 0, 0]));
    }

    #[test]
    fn inverse_undoes_the_matrix() {
        let m = [[2.0, 0.0, 0.0, 0.0], [0.0, 0.5, 0.3, 0.0], [0.1, 0.0, 1.5, -1.0], [3.0, -2.0, 4.0, 1.0]];
        let inv = invert(m).unwrap();
        for c in 0..4 {
            for r in 0..4 {
                let v: f64 = (0..4).map(|k| m[k][r] * inv[c][k]).sum();
                assert!((v - if r == c { 1.0 } else { 0.0 }).abs() < 1e-12, "{c} {r} {v}");
            }
        }
    }

    /// Ogni triangolo sta in una sola foglia; ogni salto porta oltre il sottoalbero; i riquadri contengono i figli.
    #[test]
    fn surface_tree_covers_every_triangle() {
        let mut positions = vec![];
        for i in 0..100 {
            let x = (i % 10) as f32;
            let y = (i / 10) as f32;
            positions.extend([[x, y, 0.0], [x + 1.0, y, 0.0], [x, y + 1.0, (i % 3) as f32]]);
        }
        let s = surface(&positions, &[], &vec![1; 100], &[]);
        assert_eq!(s.tris.len(), 400);
        let n = s.nodes.len() / 3;
        let mut seen = vec![0; 100];
        for k in 0..n {
            let (lo, hi, info) = (s.nodes[k * 3], s.nodes[k * 3 + 1], s.nodes[k * 3 + 2]);
            assert!(lo[3] as usize > k && lo[3] as usize <= n);
            for j in 0..info[0] as usize {
                let t = (hi[3] as usize + j) * 4;
                for v in 0..3 {
                    for a in 0..3 {
                        assert!(s.tris[t + v][a] >= lo[a] && s.tris[t + v][a] <= hi[a]);
                    }
                }
                seen[t / 4] += 1;
            }
        }
        assert!(seen.iter().all(|&c| c == 1));
    }

    /// `packed` riletta come fa `unpacked` nello shader: entro un decimo di grado, e mai oltre gli interi esatti di un f32.
    #[test]
    fn normals_survive_packing() {
        for i in 0..2000 {
            let (z, a) = (1.0 - 2.0 * (i as f32 + 0.5) / 2000.0, i as f32 * 2.399_963);
            let n = [(1.0 - z * z).sqrt() * a.cos(), (1.0 - z * z).sqrt() * a.sin(), z];
            let v = packed(n);
            assert!((1.0..=16_777_216.0).contains(&v));
            let k = v as u32 - 1;
            let [x, y] = [k % 4096, k / 4096].map(|q| q as f32 / 4095.0 * 2.0 - 1.0);
            let mut m = [x, y, 1.0 - x.abs() - y.abs()];
            if m[2] < 0.0 { (m[0], m[1]) = ((1.0 - y.abs()) * if x >= 0.0 { 1.0 } else { -1.0 }, (1.0 - x.abs()) * if y >= 0.0 { 1.0 } else { -1.0 }); }
            let l = (m[0] * m[0] + m[1] * m[1] + m[2] * m[2]).sqrt();
            assert!((0..3).map(|k| m[k] / l * n[k]).sum::<f32>() > 0.1f32.to_radians().cos() - 1e-6, "{n:?} {m:?}");
        }
    }
}
