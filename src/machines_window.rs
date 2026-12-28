//! Libreria macchine (`MachinesWindow.tsx`): schede con lo schema della macchina, dati e editor.

use std::collections::HashMap;

use egui::{Align2, Color32, Context, Id, Rect, Sense, Stroke, TextureHandle, pos2, vec2};
use serde_json::Value;
use tm_nc::i18n::tr;
use crate::plugins::is_library;
use tm_nc::js;
use tm_nc::machine_svg::machine_svg;
use tm_nc::machines::{
    AxisKind, BASE_MACHINE_LIBRARIES, BASE_MACHINES, CONTROLS, KINEMATICS, LATHE_KINEMATICS, LATHE_STRUCTURES, Library, Machine, STRUCTURES, TAPERS,
    copy_machine, export_machines, import_machines_json, is_base_machine, is_lathe, kinematics_label, machine_summary, new_machine, structure_label,
    sync_axes, validate_machine,
};
use tm_nc::{tk, trf};

use crate::App;
use crate::format::n;
use crate::forms::{self, Btn, Form, Modal};
use crate::machine_view::Kinematics;
use crate::theme::{Pal, mix};
use crate::tools_window::{Nav, Sel, dash, file_name, lib_nav_item, lib_sec, link_btn, mini_plus, props, read_text, write_atomic};
use crate::ui::{self, Cx, Seg, font, text_clip};
use crate::windows::{Then, Win};

/// Schema rasterizzato di una scheda e le sue scritte (disegnate con egui: resvg qui non ha i caratteri).
/// Miniature in preparazione o pronte per chiave della scheda: dimensioni e RGBA; `[0, 0]` se non si è potuto.
type Pictures = std::sync::Arc<std::sync::Mutex<HashMap<(String, i64, bool), Option<([usize; 2], Vec<u8>)>>>>;
struct Art { tex: TextureHandle, texts: Vec<(f32, f32, String, Color32)> }

pub struct Machines {
    view: String,
    selected: Option<String>,
    /// Ultima scelta portata in vista: all'apertura la lista scorre fino alla macchina in uso.
    revealed: Option<String>,
    search: String,
    notice: String,
    art: HashMap<(String, i64, bool), Art>,
    /// Miniature del modello vero delle macchine da cartella, fatte in un thread: dimensioni e RGBA (o niente se non si
    /// è potuto, e allora resta lo schema).
    pictures: Pictures,
    kin: Kinematics,
}

impl Machines {
    pub fn new(user: &[Machine], active: &str) -> Machines {
        let view = user.iter().find(|m| m.id == active).map_or_else(|| BASE_MACHINE_LIBRARIES[0].0.to_owned(), |m| m.library_id.clone());
        Machines { view, selected: Some(active.to_owned()), revealed: None, search: String::new(), notice: String::new(), art: HashMap::new(), pictures: Default::default(), kin: Kinematics::new(3) }
    }
}

/// I colori di `.machine-svg` (variabili `--ms-*` e `color-mix`) scritti per esteso: usvg non risolve le variabili CSS.
fn svg_style(dark: bool, pal: &Pal) -> String {
    let (edge, light, parts): (&str, &str, [(&str, &str); 8]) = if dark {
        ("rgba(0,0,0,0.6)", "#c8ccd2", [("base", "#3b3d42"), ("col", "#6a6d74"), ("saddle", "#55585e"), ("table", "#6d7884"), ("head", "#82868d"), ("rot", "#4f7896"), ("spindle", "#2f3135"), ("tool", "#c5a151")])
    } else {
        ("rgba(0,0,0,0.32)", "#ffffff", [("base", "#8e9299"), ("col", "#c9ccd2"), ("saddle", "#a9adb4"), ("table", "#b8c3cf"), ("head", "#dfe2e6"), ("rot", "#8fb8d4"), ("spindle", "#6d7178"), ("tool", "#c5a151")])
    };
    let css = |c: Color32| format!("#{:02x}{:02x}{:02x}", c.r(), c.g(), c.b());
    let mut s = format!(".ms-f{{stroke:{edge};stroke-width:0.75;stroke-linejoin:round}}");
    for (name, c) in parts {
        let base = parse_hex(c);
        s += &format!(".ms-{name}{{fill:{}}}.ms-{name}.ms-top{{fill:{}}}.ms-{name}.ms-side{{fill:{}}}", css(base), css(mix(base, parse_hex(light), 0.28)), css(mix(base, Color32::BLACK, 0.2)));
    }
    s += &format!(".ms-grid{{stroke:{edge};stroke-width:0.6;opacity:0.55}}.ms-dash{{stroke:{};stroke-width:0.9;stroke-dasharray:3 3;fill:none;opacity:0.8}}", css(pal.text2));
    s += ".ms-axis{stroke-width:1.5;stroke-linecap:round;stroke-linejoin:round;fill:none}.ms-label rect{display:none}";
    s
}

/// `#rrggbb` (o `#rgb`) dei colori scritti nello schema; nero se non si legge.
fn parse_hex(s: &str) -> Color32 {
    let h = s.trim_start_matches('#');
    let h = if h.len() == 3 { h.chars().flat_map(|c| [c, c]).collect() } else { h.to_owned() };
    u32::from_str_radix(&h, 16).map_or(Color32::BLACK, |v| Color32::from_rgb((v >> 16) as u8, (v >> 8) as u8, v as u8))
}

/// Le scritte dello schema: `<text x y fill>valore</text>`.
fn svg_texts(svg: &str) -> Vec<(f32, f32, String, Color32)> {
    let attr = |tag: &str, k: &str| tag.split(&format!(" {k}=\"")).nth(1).and_then(|r| r.split('"').next()).map(str::to_owned);
    svg.split("<text").skip(1).filter_map(|t| {
        let (tag, rest) = t.split_once('>')?;
        let content = rest.split("</text>").next()?.to_owned();
        let x = attr(tag, "x")?.parse().ok()?;
        let y = attr(tag, "y")?.parse().ok()?;
        Some((x, y, content, parse_hex(&attr(tag, "fill").unwrap_or_default())))
    }).collect()
}

fn render_art(ctx: &Context, m: &Machine, pal: &Pal, w: f32, h: f32) -> Option<Art> {
    let svg = machine_svg(m, f64::from(w), f64::from(h), None);
    let styled = svg.replacen("<defs>", &format!("<style>{}</style><defs>", svg_style(pal.dark, pal)), 1).replacen("<svg ", &format!("<svg xmlns=\"http://www.w3.org/2000/svg\" width=\"{w}\" height=\"{h}\" "), 1);
    let tree = resvg::usvg::Tree::from_str(&styled, &resvg::usvg::Options::default()).ok()?;
    let ppp = ctx.pixels_per_point();
    let (pw, ph) = ((w * ppp).round() as u32, (h * ppp).round() as u32);
    let mut pixmap = resvg::tiny_skia::Pixmap::new(pw, ph)?;
    resvg::render(&tree, resvg::tiny_skia::Transform::from_scale(ppp, ppp), &mut pixmap.as_mut());
    let image = egui::ColorImage::from_rgba_premultiplied([pw as usize, ph as usize], pixmap.data());
    let tex = ctx.load_texture(format!("machine-{}-{}", m.id, m.revision), image, egui::TextureOptions::LINEAR);
    Some(Art { tex, texts: svg_texts(&svg) })
}

/// Aspetto delle miniature: da alzare quando cambiano luci, colori o spigoli del disegno, o i modelli di base.
const PICTURE_LOOK: u32 = 3;

/// Il modello della cartella (URDF o mesh) è più recente della miniatura: la macchina è stata modificata.
fn older_than_model(picture: &std::path::Path, dir: &std::path::Path) -> bool {
    let time = |p: &std::path::Path| p.metadata().and_then(|m| m.modified()).ok();
    let Some(made) = time(picture) else { return false };
    [dir.to_path_buf(), dir.join("meshes")].iter().filter_map(|d| std::fs::read_dir(d).ok()).flatten().flatten().map(|f| f.path())
        .filter(|f| f.extension().is_some_and(|e| ["urdf", "stl", "xacro"].iter().any(|x| e.eq_ignore_ascii_case(x))))
        .any(|f| time(&f).is_some_and(|t| t > made))
}

/// La miniatura del modello vero di una macchina da cartella: dal PNG salvato nella sua cartella, se no fatta in un
/// thread e salvata. `None`: non è una macchina da cartella o non si è potuto (si usa lo schema); `Some(None)`: in arrivo.
fn machine_picture(ctx: &Context, pictures: &Pictures, m: &Machine, key: &(String, i64, bool), pal: &Pal) -> Option<Option<Art>> {
    // Nei dati dell'app anche per le macchine di base: la cartella del programma non si scrive.
    let dir = crate::store::data_dir().join("machines").join(m.package.as_deref()?);
    let kind = if pal.dark { "anteprima-scura" } else { "anteprima-chiara" };
    // Il nome cambia con la versione del programma (che porta le macchine di base) e con l'aspetto del disegno: una
    // miniatura vecchia non copre il modello nuovo.
    let file = dir.join(format!("{kind}-{}-{PICTURE_LOOK}.png", env!("CARGO_PKG_VERSION")));
    let art = |size: [usize; 2], rgba: &[u8]| Art { tex: ctx.load_texture(format!("machine-pic-{}-{}", m.id, pal.dark), egui::ColorImage::from_rgba_unmultiplied(size, rgba), egui::TextureOptions::LINEAR), texts: vec![] };
    if !older_than_model(&file, &crate::store::machine_dir(m.package.as_deref()?)) && let Ok(img) = image::open(&file) {
        let img = img.to_rgba8();
        return Some(Some(art([img.width() as usize, img.height() as usize], img.as_raw())));
    }
    let mut all = pictures.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    match all.get(key) {
        // Dimensioni nulle: non si è potuto, resta lo schema.
        Some(Some((size, _))) if size[0] == 0 => None,
        Some(Some((size, rgba))) => Some(Some(art(*size, rgba))),
        Some(None) => Some(None),
        None => {
            all.insert(key.clone(), None);
            let (pictures, m, key, dark, ctx) = (pictures.clone(), m.clone(), key.clone(), pal.dark, ctx.clone());
            std::thread::spawn(move || {
                let (w, h) = (300u32, 192u32);
                match crate::machine_view::package_picture(&m, dark, w, h) {
                    Ok(rgba) => {
                        // Via le miniature di prima con lo stesso tema.
                        for old in file.parent().and_then(|d| std::fs::read_dir(d).ok()).into_iter().flatten().flatten().filter(|f| f.file_name().to_string_lossy().starts_with(kind)) { let _ = std::fs::remove_file(old.path()); }
                        if let Err(e) = file.parent().map_or(Ok(()), std::fs::create_dir_all).map_err(image::ImageError::IoError)
                            .and_then(|()| image::save_buffer(&file, &rgba, w, h, image::ExtendedColorType::Rgba8)) { eprintln!("Miniatura della macchina: {e}"); }
                        pictures.lock().unwrap_or_else(std::sync::PoisonError::into_inner).insert(key, Some(([w as usize, h as usize], rgba)));
                    }
                    Err(e) => { eprintln!("Miniatura della macchina: {e}"); pictures.lock().unwrap_or_else(std::sync::PoisonError::into_inner).insert(key, Some(([0, 0], vec![]))); }
                }
                ctx.request_repaint();
            });
            Some(None)
        }
    }
}

fn axis_line(a: &tm_nc::machines::Axis) -> String {
    match &a.kind {
        AxisKind::Linear { .. } => format!("{} … {} mm · {} m/min", n(a.min, 3), n(a.max, 3), n(a.rapid / 1000.0, 1)),
        AxisKind::Rotary { continuous: true, .. } => trf!("continuo · {} giri/min", n(a.rapid / 360.0, 0)),
        AxisKind::Rotary { .. } => format!("{}° … {}°", n(a.min, 3), n(a.max, 3)),
    }
}

/// Righe della tabella `.props` di una macchina.
pub fn machine_props(m: &Machine) -> Vec<(String, String)> {
    let lathe = is_lathe(m);
    let mut rows = vec![(tr("Struttura").to_owned(), tr(structure_label(&m.structure)).to_owned()), (tr("Cinematica").into(), tr(kinematics_label(&m.kinematics)).to_owned()), (tr("Controllo##cnc").into(), tr(&m.control).to_owned())];
    // Tornio: la quota macchina X è la posizione vera della slitta, sul raggio.
    rows.extend(m.axes.iter().map(|a| (if lathe && a.name == "X" { trf!("Asse {} · sul raggio", a.name) } else { trf!("Asse {}", a.name) }, axis_line(a))));
    rows.push((tr("Mandrino").into(), trf!("{}–{} giri/min · {} kW", n(m.spindle.min_rpm, 0), n(m.spindle.max_rpm, 0), n(m.spindle.power, 3))));
    if lathe {
        rows.push((tr("Torretta").into(), trf!("{} posizioni · cambio {} s", js::fmt(m.tool_changer.pockets), n(m.tool_changer.change_time, 3))));
        rows.push((tr("Zero pezzo predefinito").into(), format!("X {} · Z {}", n(m.g54[0], 3), n(m.g54[2], 3))));
    } else {
        rows.extend([
            (tr("Attacco##mandrino").into(), tr(&m.spindle.taper).to_owned()),
            (tr("Magazzino").into(), trf!("{} posti · cambio {} s", js::fmt(m.tool_changer.pockets), n(m.tool_changer.change_time, 3))),
            (tr("Tavola").into(), format!("{} × {} mm · {} kg", n(m.table.x, 3), n(m.table.y, 3), n(m.table.load, 3))),
            (tr("G54 predefinito").into(), m.g54.iter().map(|v| n(*v, 3)).collect::<Vec<_>>().join(" · ")),
        ]);
    }
    rows.push((tr("Descrizione").into(), dash(tr(&m.description))));
    rows
}

enum Act { NewLibrary, ImportFolder, Export(String, Vec<Machine>), Confirm(Then, &'static str, String), Import, Edit(Machine, &'static str), Use(Machine) }

impl App {
    pub fn open_machines(&mut self) {
        let w = Machines::new(&self.s.machines.machines, &self.s.setup.machine_id);
        self.push_window(Win::Machines(Box::new(w)));
    }

    fn target_machine_lib(&self, view: &str) -> String {
        let libs = &self.s.machines.libraries;
        let own = |l: &&Library| !is_library(&l.id);
        libs.iter().filter(own).find(|l| l.id == view).or(libs.iter().find(own)).map_or_else(|| "my-machines".into(), |l| l.id.clone())
    }

    /// `saveMachine`: revisione +1; se è la macchina del setup la si aggiorna senza avvisi.
    fn save_machine(&mut self, mut m: Machine) {
        // La copia di una macchina di un plugin prende anche il modello: tolto il plugin resta intera.
        if let Some(from) = m.package.as_deref().and_then(|p| crate::plugins::machine_dir(&crate::plugins::dir(), p).filter(|from| *from == crate::store::machine_dir(p))) {
            match import_folder(&from) { Ok(copy) => m.package = copy.package, Err(e) => self.s.toast(e, crate::session::ToastKind::Warning) }
        }
        let mut data = self.s.machines.clone();
        let saved = match data.machines.iter_mut().find(|x| x.id == m.id) {
            Some(x) => { *x = Machine { revision: x.revision + 1, ..m }; x.clone() }
            None => { let x = Machine { revision: 0, ..m }; data.machines.push(x.clone()); x }
        };
        self.s.save_machines(data);
        self.lib_nav = Some(Nav { view: Some(saved.library_id.clone()), selected: Some(Some(Sel::Lib(saved.id.clone()))), notice: None });
        if self.s.setup.machine_id == saved.id {
            self.s.set_machine(saved, true);
        }
    }

    pub fn delete_machine_library(&mut self, id: &str) {
        let mut data = self.s.machines.clone();
        data.libraries.retain(|l| l.id != id);
        if data.libraries.iter().all(|l| is_library(&l.id)) {
            data.libraries.push(Library { id: "my-machines".into(), name: tk!("Le mie macchine").into() });
        }
        self.s.save_machines(data);
        self.lib_nav = Some(Nav { view: Some(BASE_MACHINE_LIBRARIES[0].0.into()), selected: None, notice: None });
    }

    pub fn delete_machine(&mut self, id: &str) {
        let mut data = self.s.machines.clone();
        data.machines.retain(|m| m.id != id);
        self.s.save_machines(data);
        self.lib_nav = Some(Nav { view: None, selected: Some(None), notice: None });
    }

    pub fn machines_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, w: &mut Machines) -> bool {
        if let Some(nav) = self.lib_nav.take() {
            if let Some(v) = nav.view { w.view = v; }
            if let Some(s) = nav.selected { w.selected = s.and_then(|s| if let Sel::Lib(x) = s { Some(x) } else { None }); }
            if let Some(n) = nav.notice { w.notice = n; }
        }
        let pal = cx.pal;
        let gpu = self.view.gpu;
        let user = self.s.machines.clone();
        let active = self.s.setup.machine_id.clone();
        let all: Vec<&Machine> = BASE_MACHINES.iter().chain(&user.machines).collect();
        let sel = w.selected.as_ref().and_then(|s| all.iter().find(|m| m.id == *s)).map(|m| (*m).clone());
        let fixed = |m: &Machine| is_base_machine(&m.id) || is_library(&m.library_id);
        let base = sel.as_ref().is_some_and(fixed);
        let user_lib = user.libraries.iter().find(|l| l.id == w.view && !is_library(&l.id)).cloned();
        let is_base_view = BASE_MACHINE_LIBRARIES.iter().any(|l| l.0 == w.view);
        let target = self.target_machine_lib(&w.view);
        let q = w.search.trim().to_lowercase();
        let rows: Vec<&Machine> = all.iter().copied().filter(|m| m.library_id == w.view
            && (q.is_empty() || format!("{} {} {} {} {}", tr(&m.name), m.manufacturer, m.model, tr(&m.control), tr(kinematics_label(&m.kinematics))).to_lowercase().contains(&q))).collect();
        let count = |lib: &str| all.iter().filter(|m| m.library_id == lib).count();
        let mut acts = vec![];
        let mut close = false;
        let m = Modal { title: tr("Libreria macchine"), subtitle: None, width: 1240.0, height: 780.0, foot: true, side: None };
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            let p = ui.painter().clone();
            p.hline(body.x_range(), body.top() + 0.5, Stroke::new(1.0, pal.sep));
            let body = Rect::from_min_max(pos2(body.left(), body.top() + 1.0), body.max);
            let side = Rect::from_min_max(body.min, pos2(body.left() + 220.0, body.bottom()));
            let insp = Rect::from_min_max(pos2(body.right() - 340.0, body.top()), body.max);
            let center = Rect::from_min_max(pos2(side.right(), body.top()), pos2(insp.left(), body.bottom()));
            p.rect_filled(center, 0.0, pal.bg_content);
            p.vline(side.right() - 0.5, side.y_range(), Stroke::new(1.0, pal.sep));
            p.vline(insp.left() + 0.5, insp.y_range(), Stroke::new(1.0, pal.sep));

            // ----- Colonna sinistra -----
            let search = Rect::from_min_size(pos2(side.left() + 10.0, side.top() + 10.0), vec2(side.width() - 20.0, 26.0));
            forms::search_field(ui, cx, search, id.with("search"), &mut w.search, tr("Cerca"));
            let mut y = search.bottom() + 8.0;
            lib_sec(ui, pal, side, &mut y, true, tr("Libreria di base"), Some(tr("sola lettura")));
            for (lid, name) in BASE_MACHINE_LIBRARIES {
                if lib_nav_item(ui, cx, side, id, &mut y, lid, w.view == lid, tr(name), count(lid), "lock") { w.view = lid.into(); }
            }
            lib_sec(ui, pal, side, &mut y, false, tr("Le mie macchine"), None);
            if mini_plus(ui, cx, side, y, id.with("new-lib")) { acts.push(Act::NewLibrary); }
            for l in &user.libraries {
                if lib_nav_item(ui, cx, side, id, &mut y, &l.id, w.view == l.id, tr(&l.name), count(&l.id), if is_library(&l.id) { "lock" } else { "folder" }) { w.view = l.id.clone(); }
            }
            if let Some(lib) = &user_lib {
                let fy = side.bottom() - 10.0 - 17.0;
                ui.painter().hline(side.left() + 8.0..=side.right() - 8.0, fy - 8.0 + 0.5, Stroke::new(1.0, pal.sep));
                let (c, bw) = link_btn(ui, pal, pos2(side.left() + 8.0, fy), id.with("export"), tr("Esporta"), false, true);
                if c { acts.push(Act::Export(lib.name.clone(), user.machines.iter().filter(|m| m.library_id == lib.id).cloned().collect())); }
                let empty = !user.machines.iter().any(|m| m.library_id == lib.id);
                if link_btn(ui, pal, pos2(side.left() + 8.0 + bw + 4.0, fy), id.with("del-lib"), tr("Elimina"), true, empty).0 {
                    acts.push(Act::Confirm(Then::DeleteMachineLibrary(lib.id.clone()), tr("Elimina libreria"), trf!("Eliminare «{}»?", tr(&lib.name))));
                }
            }

            // ----- Centro: barra, titolo, schede -----
            let bar = Rect::from_min_size(center.min, vec2(center.width(), 42.0));
            ui.painter().hline(bar.x_range(), bar.bottom() - 0.5, Stroke::new(1.0, pal.sep));
            let mut x = bar.left() + 10.0;
            let mut icon = |key: &str, tip: &str, icon: &'static str, enabled: bool| {
                let r = ui::icon_btn(ui, cx, Rect::from_min_size(pos2(x, bar.top() + 7.0), vec2(28.0, 26.0)), key, icon, false, enabled).on_hover_text(tip);
                x += 32.0;
                r.clicked()
            };
            if icon("m-import", tr("Importa macchine (.json)"), "import", true) { acts.push(Act::Import); }
            if icon("m-folder", tr("Importa cartella macchina (macchina.tmm, URDF, mesh)"), "folder", true) { acts.push(Act::ImportFolder); }
            if icon("m-new", tr("Nuova macchina"), "plus", true) { acts.push(Act::Edit(new_machine(&target), tr("Nuova macchina"))); }
            if icon("m-edit", tr("Modifica"), "edit", sel.is_some() && !base) && let Some(s) = &sel { acts.push(Act::Edit(s.clone(), tr("Modifica macchina"))); }
            if icon("m-copy", if base { tr("Copia nelle mie macchine") } else { tr("Duplica") }, "copy", sel.is_some()) && let Some(s) = &sel { acts.push(Act::Edit(copy_machine(s, &target), tr("Copia macchina"))); }
            if icon("m-del", tr("Elimina"), "trash", sel.is_some() && !base) && let Some(s) = &sel {
                acts.push(Act::Confirm(Then::DeleteMachine(s.id.clone()), tr("Elimina macchina"), trf!("Eliminare «{}»?", tr(&s.name))));
            }
            if icon("m-export", tr("Esporta selezionata"), "download", sel.is_some()) && let Some(s) = &sel { acts.push(Act::Export(s.name.clone(), vec![s.clone()])); }
            let title = BASE_MACHINE_LIBRARIES.iter().map(|l| (l.0, l.1)).chain(user.libraries.iter().map(|l| (l.id.as_str(), l.name.as_str()))).find(|l| l.0 == w.view).map_or("", |l| tr(l.1));
            let y = bar.bottom();
            let head = ui.painter().text(pos2(center.left() + 16.0, y + 12.0 + 18.0), Align2::LEFT_BOTTOM, title, font(15.0, 600), pal.text);
            ui.painter().text(pos2(head.right() + 10.0, y + 12.0 + 17.0), Align2::LEFT_BOTTOM, if rows.len() == 1 { trf!("{} macchina", 1) } else { trf!("{} macchine", rows.len()) }, font(12.0, 400), pal.text2);
            // `.lib-cards`: griglia di colonne da almeno 250, spazio 10.
            let cards = Rect::from_min_max(pos2(center.left(), y + 36.0), center.max);
            let mut child = ui.new_child(egui::UiBuilder::new().max_rect(cards).id_salt(id.with("cards")));
            child.set_clip_rect(cards.intersect(ui.clip_rect()));
            egui::ScrollArea::vertical().id_salt(id.with("cards-scroll")).auto_shrink([false, false]).show(&mut child, |ui| {
                let top = ui.cursor().top() + 6.0;
                let inner = cards.width() - 28.0;
                let cols = (((inner + 10.0) / 260.0).floor() as usize).max(1);
                let cw = (inner - 10.0 * (cols - 1) as f32) / cols as f32;
                for (k, mc) in rows.iter().enumerate() {
                    let r = Rect::from_min_size(pos2(cards.left() + 14.0 + (k % cols) as f32 * (cw + 10.0), top + (k / cols) as f32 * (112.0 + 10.0)), vec2(cw, 112.0));
                    let resp = ui.interact(r, id.with(("card", &mc.id)), Sense::click());
                    let on = w.selected.as_deref() == Some(mc.id.as_str());
                    if on && w.revealed != w.selected { w.revealed = w.selected.clone(); ui.scroll_to_rect(r, None); }
                    let p = ui.painter();
                    if on {
                        p.rect(r, 12.0, pal.accent_softer, Stroke::new(2.0, pal.accent), egui::StrokeKind::Outside);
                    } else if resp.hovered() {
                        p.rect_filled(r, 12.0, pal.fill2);
                    }
                    let art = Rect::from_min_size(pos2(r.left() + 8.0, r.top() + 8.0), vec2(150.0, 96.0));
                    p.rect_filled(art, 8.0, pal.bg_content);
                    let key = (mc.id.clone(), mc.revision, pal.dark);
                    if !w.art.contains_key(&key) && let Some(a) = machine_picture(ui.ctx(), &w.pictures, mc, &key, pal).unwrap_or_else(|| render_art(ui.ctx(), mc, pal, 150.0, 96.0)) { w.art.insert(key.clone(), a); }
                    if let Some(a) = w.art.get(&key) {
                        p.image(a.tex.id(), art, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), Color32::WHITE);
                        for (tx, ty, t, c) in &a.texts {
                            p.text(pos2(art.left() + tx, art.top() + ty + 1.5), Align2::CENTER_BOTTOM, t, font(10.0, 700), *c);
                        }
                    }
                    let tx = art.right() + 10.0;
                    let tw = r.right() - 8.0 - tx;
                    let in_use = active == mc.id;
                    let galley = p.layout(tr(&mc.name).to_owned(), font(13.0, 600), pal.text, tw);
                    let gh = galley.size().y;
                    let lines_h = gh + 2.0 + 14.0 + 2.0 + 14.0 + if in_use { 4.0 + 18.0 } else { 0.0 };
                    let mut ty = r.center().y - lines_h / 2.0;
                    p.galley(pos2(tx, ty), galley, pal.text);
                    ty += gh + 2.0;
                    text_clip(p, pos2(tx, ty + 7.0), Align2::LEFT_CENTER, &machine_summary(mc), font(11.0, 400), pal.text2, tw);
                    ty += 16.0;
                    text_clip(p, pos2(tx, ty + 7.0), Align2::LEFT_CENTER, &trf!("{} · {} · {} giri/min", tr(&mc.control), tr(&mc.spindle.taper), n(mc.spindle.max_rpm, 0)), font(11.0, 400), pal.text2, tw);
                    ty += 16.0;
                    if in_use {
                        let tag = Rect::from_min_size(pos2(tx, ty + 4.0), vec2(ui::text_width(p, tr("In uso"), font(10.5, 600)) + 14.0, 18.0));
                        p.rect_filled(tag, 9.0, pal.green.gamma_multiply(0.15));
                        p.text(tag.center(), Align2::CENTER_CENTER, tr("In uso"), font(10.5, 600), pal.green);
                    }
                    if resp.clicked() { w.selected = Some(mc.id.clone()); }
                    if resp.double_clicked() {
                        acts.push(if fixed(mc) { Act::Edit(copy_machine(mc, &target), tr("Copia macchina")) } else { Act::Edit((*mc).clone(), tr("Modifica macchina")) });
                    }
                }
                let n_rows = rows.len().div_ceil(cols);
                ui.allocate_space(vec2(cards.width() - 12.0, 6.0 + n_rows as f32 * 122.0 + 4.0));
                if rows.is_empty() {
                    let msg = if is_base_view { tr("Nessun risultato") } else { tr("Nessuna macchina · copiane una dalla libreria di base o creane una nuova") };
                    ui.painter().text(pos2(cards.center().x, top + 30.0), Align2::CENTER_CENTER, msg, font(12.5, 400), pal.text2);
                }
            });

            // ----- Ispettore -----
            let ib = Rect::from_min_max(pos2(insp.left() - 6.0, insp.top() + 10.0 - 4.0), pos2(insp.right() + 6.0, insp.bottom()));
            let mut sub = ui.new_child(egui::UiBuilder::new().max_rect(ib).id_salt(id.with("insp")));
            forms::body(&mut sub, cx, id.with("insp"), ib, |f| match &sel {
                Some(s) => {
                    let p = f.ui.painter().clone();
                    f.y += 2.0;
                    text_clip(&p, pos2(f.left + 2.0, f.y + 7.0), Align2::LEFT_CENTER, if base { tr("Libreria di base") } else { tr("Le mie macchine") }, font(11.0, 400), pal.text2, f.width());
                    f.y += 16.0;
                    f.y += ui::text_wrap(&p, pos2(f.left + 2.0, f.y), tr(&s.name), font(13.5, 600), pal.text, f.width() - 4.0, 1.3) + 10.0;
                    f.y = w.kin.compact(f.ui, cx, f.left, f.right, f.y, s, gpu);
                    props(f, &machine_props(s));
                }
                None => {
                    f.ui.painter().text(pos2((f.left + f.right) / 2.0, f.y + 14.0 + 8.0), Align2::CENTER_CENTER, tr("Seleziona una macchina"), font(12.0, 400), pal.text2);
                    f.y += 44.0;
                }
            });

            let foot = foot.unwrap();
            let (clicked, right) = forms::foot_buttons(ui, cx, foot, id, &[(tr("Chiudi"), Btn::Plain, true), (tr("Usa nel setup"), Btn::Primary, sel.is_some())]);
            let status = if w.notice.is_empty() { trf!("{} di base · {} personali", BASE_MACHINES.len(), user.machines.iter().filter(|m| !is_library(&m.library_id)).count()) } else { w.notice.clone() };
            forms::foot_status(ui, pal, foot, right, &status, false);
            match clicked {
                Some(0) => close = true,
                Some(1) => if let Some(s) = &sel { acts.push(Act::Use(s.clone())); },
                _ => {}
            }
        });
        for a in acts {
            match a {
                Act::NewLibrary => {
                    let mut data = self.s.machines.clone();
                    let nid = js::uid();
                    data.libraries.push(Library { id: nid.clone(), name: trf!("Macchine {}", data.libraries.len() + 1) });
                    self.s.save_machines(data);
                    w.view = nid;
                }
                Act::Export(name, list) => {
                    let dialog = rfd::FileDialog::new().set_file_name(format!("{name}.json")).add_filter("JSON", &["json"]);
                    if let Some(path) = dialog.save_file() {
                        w.notice = match write_atomic(&path, &export_machines(&list)) { Ok(()) => trf!("Esportata in «{}»", file_name(&path)), Err(e) => e };
                    }
                }
                Act::Confirm(then, title, message) => self.confirm(title, message, tr("Elimina"), true, then),
                Act::Import => {
                    let Some(path) = rfd::FileDialog::new().set_title(tr("Importa macchine")).add_filter("JSON", &["json"]).pick_file() else { continue };
                    match read_text(&path).and_then(|t| import_machines_json(&t, &target)) {
                        Ok(list) => {
                            let mut data = self.s.machines.clone();
                            w.selected = list.first().map(|m| m.id.clone());
                            w.notice = if list.len() == 1 { trf!("{} macchina importata", 1) } else { trf!("{} macchine importate", list.len()) };
                            data.machines.extend(list);
                            self.s.save_machines(data);
                            w.view = target.clone();
                        }
                        Err(e) => w.notice = e,
                    }
                }
                Act::ImportFolder => {
                    let Some(dir) = rfd::FileDialog::new().set_title(tr("Importa cartella macchina")).pick_folder() else { continue };
                    match import_folder(&dir) {
                        Ok(mut m) => {
                            m.library_id = target.clone();
                            let mut data = self.s.machines.clone();
                            w.selected = Some(m.id.clone());
                            w.notice = trf!("Importata «{}»", tr(&m.name));
                            data.machines.push(m);
                            self.s.save_machines(data);
                            w.view = target.clone();
                        }
                        Err(e) => w.notice = e,
                    }
                }
                Act::Edit(m, title) => self.push_window(Win::MachineEditor(Box::new(MachineEditor::new(m, title, 0)))),
                Act::Use(m) => {
                    self.s.set_machine(m, false);
                    close = true;
                }
            }
        }
        !(closed || close)
    }

    pub fn machine_editor_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, e: &mut MachineEditor) -> bool {
        let pal = cx.pal;
        let gpu = self.view.gpu;
        let libraries: Vec<(String, String)> = self.s.machines.libraries.iter().filter(|l| !is_library(&l.id)).map(|l| (l.id.clone(), l.name.clone())).collect();
        let m = Modal { title: e.title, subtitle: None, width: 1180.0, height: 780.0, foot: true, side: None };
        let mut answer = None;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            let p = ui.painter().clone();
            p.hline(body.x_range(), body.top() + 0.5, Stroke::new(1.0, pal.sep));
            let prev = Rect::from_min_max(pos2(body.right() - 470.0, body.top() + 1.0), body.max);
            p.rect_filled(prev, 0.0, pal.bg_side);
            p.vline(prev.left() + 0.5, prev.y_range(), Stroke::new(1.0, pal.sep));
            let main = Rect::from_min_max(pos2(body.left(), body.top() + 1.0), pos2(prev.left(), body.bottom()));
            let tabs = Rect::from_min_size(pos2(main.left() + 18.0, main.top() + 12.0), vec2(main.width() - 36.0, 28.0));
            let items = [Seg::Text(tr("Generale")), Seg::Text(tr("Assi")), Seg::Text(tr("Mandrino")), Seg::Text(tr("Tavola e origine"))];
            if let Some(i) = ui::segmented(ui, cx, tabs, "me-tabs", &items, e.tab, 12.0) { e.tab = i; }
            let fields = Rect::from_min_max(pos2(main.left() + 2.0, tabs.bottom() + 8.0 - 4.0), pos2(main.right() - 2.0, main.bottom()));
            forms::body(ui, cx, id.with(("me", e.tab)), fields, |f| self.machine_fields(f, cx, id, e, &libraries));
            let preview = validate_machine(&serde_json::to_value(&e.m).unwrap_or(Value::Null)).unwrap_or_else(|_| e.m.clone());
            // `.te-preview`: vista cinematica sopra, riepilogo sotto (`.note`).
            let summary = machine_summary(&preview);
            let nh = ui::text_height(&p, &summary, font(11.5, 400), prev.width() - 24.0, 1.45);
            ui::text_wrap(&p, pos2(prev.left() + 12.0, prev.bottom() - 12.0 - nh), &summary, font(11.5, 400), pal.text2, prev.width() - 24.0, 1.45);
            let mk = Rect::from_min_max(pos2(prev.left() + 12.0, prev.top() + 12.0), pos2(prev.right() - 12.0, prev.bottom() - 12.0 - nh - 6.0));
            let focus = e.focus.clone();
            e.kin.full(ui, cx, mk, &preview, focus.as_deref(), gpu);
            let foot = foot.unwrap();
            let (clicked, right) = forms::foot_buttons(ui, cx, foot, id, &[(tr("Annulla"), Btn::Plain, true), (tr("Salva macchina"), Btn::Primary, true)]);
            forms::foot_status(ui, pal, foot, right, &e.error, true);
            answer = clicked;
        });
        if answer == Some(1) {
            match validate_machine(&serde_json::to_value(&e.m).unwrap_or(Value::Null)) {
                Ok(m) => { self.save_machine(m); return false; }
                Err(err) => e.error = err,
            }
        }
        !(closed || answer == Some(0))
    }

    fn machine_fields(&mut self, f: &mut Form, cx: &Cx, id: Id, e: &mut MachineEditor, libraries: &[(String, String)]) {
        let nf = |f: &mut Form, label: &str, unit: &str, value: &mut f64, key: &str| {
            let r = f.row_unit(label, None, (!unit.is_empty()).then_some(unit));
            if let Some(v) = forms::num_input(f.ui, cx, r, id.with(("nf", key)), *value, 6, false, "", true) { *value = v; }
        };
        let m = &mut e.m;
        match e.tab {
            0 => {
                let r = f.row(tr("Libreria"), None);
                let names: Vec<String> = libraries.iter().map(|l| tr(&l.1).to_owned()).collect();
                let cur = libraries.iter().position(|l| l.0 == m.library_id).unwrap_or(0);
                if let Some(i) = self.select(f.ui, cx, r, id.with("lib"), &names, cur, true) { m.library_id = libraries[i].0.clone(); }
                for (label, key, value) in [(tr("Nome"), "name", &mut m.name), (tr("Costruttore"), "maker", &mut m.manufacturer), (tr("Modello##macchina"), "model", &mut m.model)] {
                    let r = f.row(label, None);
                    forms::text_input(f.ui, cx, r, id.with(key), value, "", true);
                }
                let r = f.row(tr("Controllo##cnc"), None);
                let names: Vec<String> = CONTROLS.iter().map(|c| tr(c).to_owned()).collect();
                if let Some(i) = self.select(f.ui, cx, r, id.with("control"), &names, CONTROLS.iter().position(|c| *c == m.control).unwrap_or(0), true) { m.control = CONTROLS[i].into(); }
                let r = f.row(tr("Struttura"), None);
                // Una macchina resta fresa o tornio: le scelte sono quelle del suo tipo.
                let (structures, kinematics): (&[(&str, &str)], &[(&str, &str)]) = if is_lathe(m) { (&LATHE_STRUCTURES, &LATHE_KINEMATICS) } else { (&STRUCTURES, &KINEMATICS) };
                let names: Vec<String> = structures.iter().map(|c| tr(c.1).to_owned()).collect();
                if let Some(i) = self.select(f.ui, cx, r, id.with("structure"), &names, structures.iter().position(|c| c.0 == m.structure).unwrap_or(0), true) { m.structure = structures[i].0.into(); }
                let r = f.row(tr("Cinematica"), None);
                let names: Vec<String> = kinematics.iter().map(|c| tr(c.1).to_owned()).collect();
                if let Some(i) = self.select(f.ui, cx, r, id.with("kin"), &names, kinematics.iter().position(|c| c.0 == m.kinematics).unwrap_or(0), true) {
                    m.kinematics = kinematics[i].0.into();
                    *m = sync_axes(m);
                }
                let r = f.row(tr("Descrizione"), None);
                forms::text_input(f.ui, cx, r, id.with("desc"), &mut m.description, "", true);
            }
            1 => self.axes_table(f, cx, id, e),
            2 => {
                nf(f, tr("Velocità minima"), tr("giri/min"), &mut m.spindle.min_rpm, "min");
                nf(f, tr("Velocità massima"), tr("giri/min"), &mut m.spindle.max_rpm, "max");
                nf(f, tr("Potenza"), "kW", &mut m.spindle.power, "power");
                let lathe = is_lathe(m);
                if !lathe {
                    let r = f.row(tr("Attacco##mandrino"), None);
                    let names: Vec<String> = TAPERS.iter().map(|c| tr(c).to_owned()).collect();
                    if let Some(i) = self.select(f.ui, cx, r, id.with("taper"), &names, TAPERS.iter().position(|c| *c == m.spindle.taper).unwrap_or(0), true) { m.spindle.taper = TAPERS[i].into(); }
                }
                let mut pockets = m.tool_changer.pockets;
                nf(f, if lathe { tr("Posizioni torretta") } else { tr("Posti magazzino") }, "", &mut pockets, "pockets");
                m.tool_changer.pockets = js::round(pockets);
                nf(f, tr("Tempo cambio utensile"), "s", &mut m.tool_changer.change_time, "change");
                f.note(tr("Il tempo di cambio utensile è sommato alla stima del tempo ciclo. Una S oltre il massimo genera un avviso."));
            }
            _ => {
                let lathe = is_lathe(m);
                if !lathe {
                    nf(f, tr("Tavola X"), "mm", &mut m.table.x, "tx");
                    nf(f, tr("Tavola Y"), "mm", &mut m.table.y, "ty");
                    nf(f, tr("Carico massimo"), "kg", &mut m.table.load, "load");
                }
                f.group_title(tr("Posizione predefinita di G54 (coordinate macchina)"));
                for (k, a) in ["X", "Y", "Z"].into_iter().enumerate().filter(|(_, a)| !lathe || *a != "Y") {
                    nf(f, a, "mm", &mut m.g54[k], a);
                }
                f.note(tr("Usata come proposta nel setup: la posizione reale dell’origine pezzo si imposta per ogni setup."));
            }
        }
    }

    /// `.axes-table`: una riga per asse (min, max, rapido, continuo) e, per i rotativi, il centro o il perno.
    fn axes_table(&mut self, f: &mut Form, cx: &Cx, id: Id, e: &mut MachineEditor) {
        let pal = cx.pal;
        let p = f.ui.painter().clone();
        let sub = |a: &tm_nc::machines::Axis| match &a.kind {
            AxisKind::Linear { .. } => tr("lineare · mm").to_owned(),
            AxisKind::Rotary { axis, on, .. } => if on == "head" { trf!("rotativo attorno a {} · testa", axis) } else { trf!("rotativo attorno a {} · tavola", axis) },
        };
        // I campi partono dopo la descrizione più larga, che cambia con la lingua.
        let shift = e.m.axes.iter().map(|a| ui::text_width(&p, &sub(a), font(10.5, 400))).fold(128.0, f32::max) - 128.0;
        let cols = [f.left + 4.0, f.left + 140.0 + shift, f.left + 240.0 + shift, f.left + 340.0 + shift, f.left + 470.0 + shift];
        f.y += 4.0;
        for (k, h) in [tr("Asse"), tr("Min"), tr("Max"), tr("Rapido")].iter().enumerate() {
            p.text(pos2(cols[k], f.y + 12.0), Align2::LEFT_CENTER, *h, font(11.0, 600), pal.text2);
        }
        f.y += 24.0;
        let mut focus = None;
        for (i, a) in e.m.axes.iter_mut().enumerate() {
            let row_top = f.y;
            p.hline(f.left..=f.right, f.y + 0.5, Stroke::new(1.0, pal.sep));
            let cy = f.y + 5.0 + 16.0;
            p.text(pos2(cols[0], cy - 7.0), Align2::LEFT_CENTER, &a.name, ui::mono(13.0, 600), pal.text);
            let (unit, continuous) = match &a.kind {
                AxisKind::Linear { .. } => ("mm/min", false),
                AxisKind::Rotary { continuous, .. } => ("°/min", *continuous),
            };
            p.text(pos2(cols[0], cy + 8.0), Align2::LEFT_CENTER, sub(a), font(10.5, 400), pal.text2);
            let field = |x: f32| Rect::from_min_size(pos2(x, cy - 13.0), vec2(92.0, 26.0));
            if let Some(v) = forms::num_input(f.ui, cx, field(cols[1]), id.with(("ax-min", i)), a.min, 6, false, "", !continuous) { a.min = v; }
            if let Some(v) = forms::num_input(f.ui, cx, field(cols[2]), id.with(("ax-max", i)), a.max, 6, false, "", !continuous) { a.max = v; }
            if let Some(v) = forms::num_input(f.ui, cx, field(cols[3]), id.with(("ax-rapid", i)), a.rapid, 6, false, "", true) { a.rapid = v; }
            p.text(pos2(cols[3] + 96.0, cy), Align2::LEFT_CENTER, unit, font(10.5, 400), pal.text2);
            f.y += 42.0;
            if let AxisKind::Rotary { continuous, center, on, .. } = &mut a.kind {
                let sw = Rect::from_min_size(pos2(cols[4], cy - 10.0), vec2(34.0, 20.0));
                ui::switch(f.ui, cx, sw, &format!("ax-cont-{i}"), continuous);
                p.text(pos2(sw.right() + 8.0, cy), Align2::LEFT_CENTER, tr("Continuo"), font(12.0, 400), pal.text);
                let label = if on == "head" { tr("Perno X Y Z (rispetto al naso mandrino)") } else { tr("Centro di rotazione X Y Z (rispetto all’origine pezzo G54)") };
                let lr = p.text(pos2(cols[0], f.y + 13.0), Align2::LEFT_CENTER, label, font(11.0, 400), pal.text2);
                for (k, c) in center.iter_mut().enumerate() {
                    let r = Rect::from_min_size(pos2(lr.right() + 8.0 + k as f32 * 84.0, f.y), vec2(80.0, 26.0));
                    if let Some(v) = forms::num_input(f.ui, cx, r, id.with(("ax-c", i, k)), *c, 6, false, "", true) { *c = v; }
                }
                f.y += 26.0 + 5.0;
            }
            let row = Rect::from_min_max(pos2(f.left, row_top), pos2(f.right, f.y));
            if f.ui.rect_contains_pointer(row) { focus = Some(a.name.clone()); }
        }
        e.focus = focus;
        f.end_rows();
        f.note(tr("Le corse sono verificate sulle quote vere degli assi: con TCP (G43.4, M128, TRAORI, piano inclinato) la macchina compensa centri e perno, senza TCP le quote programmate sono quelle degli assi e il pezzo gira (tavola) o la punta oscilla attorno al perno (testa). Centro di tavola: punto dell’asse misurato dall’origine pezzo. Perno di testa: punto dell’asse misurato dal naso del mandrino (lunghezza perno in Z). Passa sopra una riga per vederne l’asse nel modello."));
    }
}

pub struct MachineEditor { m: Machine, title: &'static str, tab: usize, focus: Option<String>, error: String, kin: Kinematics }

impl MachineEditor {
    pub fn new(m: Machine, title: &'static str, tab: usize) -> MachineEditor { MachineEditor { m, title, tab, focus: None, error: String::new(), kin: Kinematics::new(4) } }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn svg_texts_reads_axis_letters() {
        let m = &BASE_MACHINES[0];
        let svg = machine_svg(m, 150.0, 96.0, None);
        let texts = svg_texts(&svg);
        assert!(texts.iter().any(|t| t.2 == "X"), "{texts:?}");
        assert!(texts.iter().all(|t| t.0 > 0.0 && t.0 < 150.0 && t.1 > 0.0 && t.1 < 96.0));
    }
}

/// Copia nei dati dell'app i file della cartella macchina che servono e restituisce la macchina letta dalla copia.
fn import_folder(dir: &std::path::Path) -> Result<Machine, String> {
    use tm_nc::package::{package_files, read_package};
    let name = js::uid();
    // Senza modello (nessun urdf in macchina.tmm): una macchina come quelle di base, niente file da copiare.
    let text = std::fs::read_to_string(dir.join(tm_nc::package::MACHINE_FILE)).map_err(|e| format!("{}: {e}", tm_nc::package::MACHINE_FILE))?;
    if let Some(m) = tm_nc::package::read_machine(&text, &name, "my-machines")? { return Ok(m); }
    let p = read_package(dir, &name)?;
    let dest = crate::store::data_dir().join("machines").join(&name);
    let copy = || -> Result<Machine, String> {
        for f in package_files(dir, &p) {
            let to = dest.join(&f);
            if let Some(parent) = to.parent() { std::fs::create_dir_all(parent).map_err(|e| e.to_string())?; }
            // Niente collegamenti simbolici: si copia solo ciò che sta davvero nella cartella.
            if std::fs::symlink_metadata(dir.join(&f)).is_ok_and(|m| m.file_type().is_symlink()) { return Err(trf!("{}: è un collegamento, non un file", f)); }
            std::fs::copy(dir.join(&f), &to).map_err(|e| format!("{f}: {e}"))?;
        }
        Ok(read_package(&dest, &name)?.machine)
    };
    // Una copia a metà non resta nei dati: la cartella è nuova, creata qui.
    copy().inspect_err(|_| { let _ = std::fs::remove_dir_all(&dest); })
}

#[cfg(test)]
mod real_import {
    /// Miniatura del modello vero delle macchine importate in `TM_DATA_DIR`: qualche pixel pieno, il resto trasparente.
    #[test]
    fn real_pictures() {
        let (Some(_), Some(out)) = (std::env::var_os("TM_DATA_DIR"), std::env::var_os("TM_PICTURES")) else { return };
        let raw = std::fs::read_to_string(crate::store::data_dir().join("libraries/machines.json")).unwrap();
        let lib: tm_nc::machines::MachineLibraryData = serde_json::from_str(&raw).unwrap();
        for m in lib.machines.iter().filter(|m| m.package.is_some()) {
            let t = std::time::Instant::now();
            let rgba = crate::machine_view::package_picture(m, false, 300, 192).unwrap();
            let full = rgba.chunks_exact(4).filter(|p| p[3] > 0).count();
            println!("{}: {:?}, {} pixel pieni su {}", m.name, t.elapsed(), full, 300 * 192);
            image::save_buffer(std::path::Path::new(&out).join(format!("{}.png", m.name.replace(' ', "_"))), &rgba, 300, 192, image::ExtendedColorType::Rgba8).unwrap();
            assert!(full > 3000 && full < 300 * 192);
        }
    }
    /// Import vero: `TM_DATA_DIR=… TM_PACKAGES=dir1:dir2 cargo test import_real_folders -- --nocapture` (scrive la libreria).
    #[test]
    fn import_real_folders() {
        let (Some(dirs), Some(_)) = (std::env::var_os("TM_PACKAGES"), std::env::var_os("TM_DATA_DIR")) else { return };
        let mut data = tm_nc::machines::empty_machine_library();
        for dir in std::env::split_paths(&dirs) {
            let mut m = super::import_folder(&dir).unwrap();
            m.library_id = "my-machines".into();
            println!("{} → {:?}", m.name, m.package);
            data.machines.push(m);
        }
        let path = crate::store::data_dir().join("libraries/machines.json");
        std::fs::create_dir_all(path.parent().unwrap()).unwrap();
        std::fs::write(&path, serde_json::to_string(&data).unwrap()).unwrap();
        println!("{}", path.display());
    }
}
