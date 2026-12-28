//! Libreria utensili (`ToolsWindow.tsx`) ed editor utensile (`ToolEditor.tsx`).

use std::cmp::Ordering;
use std::collections::HashMap;
use std::sync::mpsc::Sender;
use std::sync::{Arc, Mutex};

use egui::{Align2, Color32, Context, Id, Pos2, Rect, Sense, Stroke, Ui, pos2, vec2};
use serde_json::Value;
use tm_nc::i18n::tr;
use tm_nc::js;
use tm_nc::tools::{
    BASE_HOLDERS, BASE_LATHE_ID, BASE_LIBRARY_ID, BASE_TOOLS, COOLANTS, HOLDER_TYPES, Tool, ToolLibrary, base_libraries, copy_tool, cutting_metrics,
    add_plugin_tools, default_holder_for, export_library, holder_by_id, import_library_json, is_base_tool, is_undercut, new_tool, next_tool_number, tool_types,
    tool_name, type_label, validate_tool,
};
use tm_nc::gcode::describe_tool;
use tm_nc::lathe_tools::{insert_angle, insert_caption, is_bar, is_lathe_tool, lathe_tool_from_comment};
use tm_nc::{tk, trf};

use crate::App;
use crate::format::{n, parse_field};
use crate::forms::{self, Btn, Form, Modal};
use crate::menu::{Action, Item, Menu};
use crate::scene::ToolPreview;
use crate::session::Session;
use crate::theme::{Pal, tool_color};
use crate::ui::{self, Cx, Seg, font, text_clip, text_width};
use crate::windows::{Then, Win};

#[derive(Clone, PartialEq)]
pub enum Sel { Program(usize), Lib(String) }

/// Dove portare la libreria dopo un'azione fatta in un'altra finestra (editor, conferma, importazione).
#[derive(Default)]
pub struct Nav { pub view: Option<String>, pub selected: Option<Option<Sel>>, pub notice: Option<String> }

pub struct Tools {
    view: String,
    selected: Option<Sel>,
    search: String,
    types: Vec<&'static str>,
    min: String,
    max: String,
    filters: bool,
    desc: bool,
    assign_for: Option<usize>,
    notice: String,
    preview: ToolPreview,
}

impl Tools {
    pub fn new(focus: Option<usize>) -> Tools {
        Tools {
            view: if focus.is_some() { "program".into() } else { BASE_LIBRARY_ID.into() },
            selected: focus.map(Sel::Program),
            search: String::new(), types: vec![], min: String::new(), max: String::new(),
            filters: false, desc: false, assign_for: None, notice: String::new(), preview: ToolPreview::new(1),
        }
    }
    /// `TM_WINDOW=tools:<id>` per le catture: la libreria aperta su un utensile di base.
    pub fn on_base(id: &str) -> Tools {
        let t = BASE_TOOLS.iter().find(|t| t.id == id).unwrap_or(&BASE_TOOLS[0]);
        Tools { view: t.library_id.clone(), selected: Some(Sel::Lib(t.id.clone())), ..Tools::new(None) }
    }
    fn go(&mut self, view: &str) {
        self.view = view.into();
        self.selected = None;
    }
    fn filter(&self, t: &Tool) -> bool {
        let q = self.search.trim().to_lowercase();
        let (lo, hi) = (parse_field(&self.min), parse_field(&self.max));
        (self.types.is_empty() || self.types.iter().any(|k| *k == t.kind))
            && (self.min.is_empty() || !(lo > t.diameter))
            && (self.max.is_empty() || !(hi < t.diameter))
            && (q.is_empty() || format!("{} {} {} {} {}", tool_name(&t.name), t.tool_number, t.vendor, t.product_id, type_label(&t.kind)).to_lowercase().contains(&q))
    }
}

/// `localeCompare(…, 'it', { numeric: true })`: senza maiuscole, le cifre per valore.
pub fn natural_cmp(a: &str, b: &str) -> Ordering {
    fn chunks(s: &str) -> Vec<(bool, String)> {
        let mut out: Vec<(bool, String)> = vec![];
        for c in s.to_lowercase().chars() {
            let digit = c.is_ascii_digit();
            match out.last_mut() {
                Some((d, text)) if *d == digit => text.push(c),
                _ => out.push((digit, c.to_string())),
            }
        }
        out
    }
    let (ca, cb) = (chunks(a), chunks(b));
    for (x, y) in ca.iter().zip(&cb) {
        let o = match (x.0, y.0) {
            (true, true) => {
                let (p, q) = (x.1.trim_start_matches('0'), y.1.trim_start_matches('0'));
                p.len().cmp(&q.len()).then_with(|| p.cmp(q))
            }
            // shortcut: ordine dei caratteri Unicode, non la collazione italiana completa (accenti); basta per nomi di utensili.
            _ => x.1.cmp(&y.1),
        };
        if o != Ordering::Equal {
            return o;
        }
    }
    ca.len().cmp(&cb.len()).then_with(|| a.cmp(b))
}

struct ProgItem { index: usize, num: f64, tool: Tool, library: bool, color: Color32 }

fn program_items(s: &Session) -> Vec<ProgItem> {
    s.program.tools.iter().zip(&s.defs).enumerate()
        .map(|(index, (t, d))| ProgItem { index, num: t.hint.num, tool: d.clone(), library: t.source.as_deref() == Some("library"), color: tool_color(index) })
        .collect()
}

fn lib_name(libs: &[ToolLibrary], id: &str) -> String { libs.iter().find(|l| l.id == id).map_or_else(String::new, |l| l.name.clone()) }

// ---------- Tabella (`.lib-table`) ----------

pub enum Cell { Text(String), Icon(Option<egui::TextureHandle>), Chip(String, Color32), Tag(&'static str, bool) }

#[derive(Default)]
pub struct TableOut { clicked: Option<usize>, double: Option<usize>, head: Option<usize> }

/// Tabella con intestazione fissa e righe che scorrono; le colonne si allargano in proporzione al contenuto
/// (come `table-layout: auto` con `width: 100%`). Se non ci stanno l'icona si riduce alla testa dell'utensile, poi spariscono
/// le colonne `spare`, le meno necessarie, e infine la colonna `name` si stringe con «…».
#[allow(clippy::too_many_arguments)]
fn table(ui: &mut Ui, cx: &Cx, id: Id, rect: Rect, heads: &[&str], rows: &[Vec<Cell>], selected: Option<usize>, compact: bool, name: usize, spare: &[usize]) -> TableOut {
    let pal = cx.pal;
    let size = if compact { 12.0 } else { 12.5 };
    let (pad_y, head_size) = if compact { (4.0, 12.0) } else { (6.0, 11.0) };
    let row_h = if compact { 4.0 + 15.0 + 4.0 } else { 5.0 + 22.0 + 5.0 + 1.0 };
    let head_h = pad_y * 2.0 + head_size * 1.25 + 1.0;
    let p = ui.painter().with_clip_rect(rect.intersect(ui.clip_rect()));
    let cell_w = |c: &Cell| match c {
        Cell::Text(t) => text_width(&p, t, font(size, 400)) + 16.0,
        Cell::Icon(_) => ICON.x + 16.0,
        Cell::Chip(t, _) => (text_width(&p, t, font(10.5, 600)) + 10.0).max(26.0) + 16.0,
        Cell::Tag(t, _) => text_width(&p, t, font(10.5, 600)) + 14.0 + 16.0,
    };
    let mut widths: Vec<f32> = heads.iter().map(|h| if h.is_empty() { 30.0 } else { text_width(&p, h, font(head_size, 600)) + 16.0 }).collect();
    for r in rows {
        for (k, c) in r.iter().enumerate() {
            widths[k] = widths[k].max(cell_w(c));
        }
    }
    widths[name] = widths[name].min(320.0);
    let avail = rect.width();
    let icon = rows.first().and_then(|r| r.iter().position(|c| matches!(c, Cell::Icon(_))));
    if let Some(k) = icon {
        widths[k] = (widths[k] - (widths.iter().sum::<f32>() - avail).max(0.0)).max(ICON.y + 16.0);
    }
    for &k in spare {
        if widths.iter().sum::<f32>() - avail > (widths[name] - 150.0).max(0.0) { widths[k] = 0.0; }
    }
    let total: f32 = widths.iter().sum();
    if total < avail {
        let flex: f32 = widths.iter().enumerate().filter(|(k, _)| heads[*k].is_empty().then_some(()).is_none()).map(|(_, w)| w).sum();
        for (k, w) in widths.iter_mut().enumerate() {
            if !heads[k].is_empty() {
                *w += (avail - total) * *w / flex;
            }
        }
    } else {
        widths[name] = (widths[name] - (total - avail)).max(60.0);
    }
    let mut out = TableOut::default();
    // Intestazione.
    let mut x = rect.left();
    for (k, h) in heads.iter().enumerate() {
        let r = Rect::from_min_size(pos2(x, rect.top()), vec2(widths[k], head_h));
        if !h.is_empty() && widths[k] > 0.0 {
            text_clip(&p, pos2(r.left() + 8.0, r.center().y), Align2::LEFT_CENTER, h, font(head_size, 600), pal.text2, r.width() - 10.0);
            if ui.interact(r, id.with(("th", k)), Sense::click()).clicked() {
                out.head = Some(k);
            }
        }
        x += widths[k];
    }
    p.hline(rect.left()..=rect.right(), rect.top() + head_h - 0.5, Stroke::new(1.0, pal.sep));
    let body = Rect::from_min_max(pos2(rect.left(), rect.top() + head_h), rect.max);
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(body).id_salt(id.with("rows")));
    child.set_clip_rect(body.intersect(ui.clip_rect()));
    egui::ScrollArea::vertical().id_salt(id.with("scroll")).auto_shrink([false, false]).show(&mut child, |ui| {
        let top = ui.cursor().top();
        for (i, r) in rows.iter().enumerate() {
            let row = Rect::from_min_size(pos2(rect.left(), top + i as f32 * row_h), vec2(rect.width(), row_h - if compact { 0.0 } else { 1.0 }));
            let resp = ui.interact(row, id.with(("tr", i)), Sense::click());
            let on = selected == Some(i);
            let p = ui.painter();
            let bg = if on { pal.accent } else if resp.hovered() { pal.fill } else if i % 2 == 1 { pal.fill2 } else { Color32::TRANSPARENT };
            p.rect_filled(row, 6.0, bg);
            let fg = if on { pal.on_accent } else { pal.text };
            let mut x = rect.left();
            for (k, c) in r.iter().enumerate() {
                let w = widths[k];
                if w == 0.0 { continue; }
                let cy = row.center().y;
                match c {
                    Cell::Text(t) => {
                        text_clip(p, pos2(x + 8.0, cy), Align2::LEFT_CENTER, t, font(size, 400), fg, w - 16.0);
                    }
                    Cell::Icon(tex) => if let Some(tex) = tex {
                        // Stretta, si vede la testa: la punta è a sinistra.
                        let iw = ICON.x.min(w - 16.0);
                        let r = Rect::from_min_size(pos2(x + 8.0, cy - ICON.y / 2.0), vec2(iw, ICON.y));
                        p.image(tex.id(), r, Rect::from_min_max(pos2(0.0, 0.0), pos2(iw / ICON.x, 1.0)), Color32::WHITE);
                    },
                    Cell::Chip(t, color) => {
                        crate::inspector::chip(p, pos2(x + 8.0, cy), t, *color);
                    }
                    Cell::Tag(t, ok) => {
                        let tw = text_width(p, t, font(10.5, 600));
                        let tag = Rect::from_min_size(pos2(x + 8.0, cy - 9.0), vec2(tw + 14.0, 18.0));
                        let c = if *ok { pal.green } else { pal.orange };
                        let (bg, fg) = if on { (Color32::from_white_alpha(56), pal.on_accent) } else { (c.gamma_multiply(0.15), c) };
                        p.rect_filled(tag, 9.0, bg);
                        p.text(tag.center(), Align2::CENTER_CENTER, t, font(10.5, 600), fg);
                    }
                }
                x += w;
            }
            if resp.clicked() {
                out.clicked = Some(i);
            }
            if resp.double_clicked() {
                out.double = Some(i);
            }
        }
        ui.allocate_space(vec2(rect.width() - 12.0, rows.len() as f32 * row_h));
    });
    out
}

/// Icona di un utensile nelle liste, in punti: la testa coricata, con la punta a sinistra e il gambo che sfuma.
const ICON: egui::Vec2 = vec2(72.0, 24.0);

/// Le icone degli utensili, miniature del modello 3D disegnate da un thread e tenute finché l'app è aperta.
#[derive(Default)]
struct ToolIcons { textures: HashMap<String, Option<egui::TextureHandle>>, worker: Option<Sender<(String, Tool, bool, [u32; 2])>> }

/// L'icona di `t` se è pronta; la prima volta la chiede.
// shortcut: le icone di misure non più usate restano in memoria (30 KB l'una); una pulizia se si modificano migliaia di utensili.
fn tool_icon(ctx: &Context, pal: &Pal, t: &Tool) -> Option<egui::TextureHandle> {
    let shared = ctx.data_mut(|d| d.get_temp_mut_or_default::<Arc<Mutex<ToolIcons>>>(Id::unique("tool-icons")).clone());
    let px = ICON * ctx.pixels_per_point();
    let size = [px.x.round().max(1.0) as u32, px.y.round().max(1.0) as u32];
    // Solo ciò che si vede (il portautensile no): rinominare un utensile non rifà l'icona.
    let shape = (&t.kind, t.diameter, t.corner_radius, t.shank_diameter, t.cutting_length, t.shoulder_length, t.stickout, t.flutes, t.tip_angle, t.neck_diameter, &t.insert);
    let key = format!("{shape:?}{}{size:?}", pal.dark);
    let mut icons = shared.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
    if let Some(done) = icons.textures.get(&key) { return done.clone(); }
    icons.textures.insert(key.clone(), None);
    let worker = icons.worker.get_or_insert_with(|| {
        let (tx, rx) = std::sync::mpsc::channel::<(String, Tool, bool, [u32; 2])>();
        let (shared, ctx) = (shared.clone(), ctx.clone());
        std::thread::spawn(move || {
            let gpu = match solidcraft_viewport_gpu::capture::headless(Default::default()) { Ok(g) => g, Err(e) => return eprintln!("Icone degli utensili: {e}") };
            for (key, tool, dark, [w, h]) in rx {
                let pal = if dark { crate::theme::dark() } else { crate::theme::light() };
                match crate::scene::tool_icon_picture(&gpu, &tool, &pal, w, h) {
                    Ok(rgba) => {
                        let img = egui::ColorImage::from_rgba_unmultiplied([w as usize, h as usize], &rgba);
                        let tex = ctx.load_texture("tool-icon", img, egui::TextureOptions::LINEAR);
                        shared.lock().unwrap_or_else(std::sync::PoisonError::into_inner).textures.insert(key, Some(tex));
                        ctx.request_repaint();
                    }
                    Err(e) => eprintln!("Icona di «{}»: {e}", tool.name),
                }
            }
        });
        tx
    });
    let _ = worker.send((key, t.clone(), pal.dark, size));
    None
}

/// `.props`: etichetta a sinistra (44%), valore a destra, filo tra le righe.
pub fn props(f: &mut Form, rows: &[(String, String)]) {
    let pal = f.cx.pal;
    let p = f.ui.painter().clone();
    f.y += 10.0;
    for (k, (label, value)) in rows.iter().enumerate() {
        if k > 0 {
            p.hline(f.left..=f.right, f.y + 0.5, Stroke::new(1.0, pal.sep));
        }
        let cy = f.y + 12.5;
        // L'etichetta usa anche il posto che il valore lascia libero.
        let lw = (f.width() * 0.44).max(f.width() - text_width(&p, value, font(12.0, 400)) - 1.0);
        text_clip(&p, pos2(f.left, cy), Align2::LEFT_CENTER, label, font(12.0, 400), pal.text2, lw - 8.0);
        text_clip(&p, pos2(f.right, cy), Align2::RIGHT_CENTER, value, font(12.0, 400), pal.text, f.width() - lw);
        f.y += 25.0;
    }
}

/// `.lib-sec`: titolo di sezione della colonna delle librerie, con nota a destra.
pub fn lib_sec(ui: &Ui, pal: &Pal, side: Rect, y: &mut f32, first: bool, label: &str, small: Option<&str>) {
    *y += if first { 2.0 } else { 12.0 };
    let r = Rect::from_min_size(pos2(side.left() + 16.0, *y), vec2(side.width() - 32.0, 14.0));
    let p = ui.painter();
    let title = p.text(pos2(r.left(), r.center().y), Align2::LEFT_CENTER, label, font(11.0, 600), pal.text3);
    // La nota sparisce se nella lingua scelta non ci sta accanto al titolo.
    if let Some(s) = small && title.right() + 8.0 + text_width(p, s, font(11.0, 500)) <= r.right() {
        p.text(pos2(r.right(), r.center().y), Align2::RIGHT_CENTER, s, font(11.0, 500), pal.text3);
    }
    *y += 14.0 + 4.0;
}

/// `.lib-nav-item`: icona, nome, conteggio; restituisce il clic.
#[allow(clippy::too_many_arguments)]
pub fn lib_nav_item(ui: &Ui, cx: &Cx, side: Rect, id: Id, y: &mut f32, key: &str, active: bool, label: &str, count: usize, icon: &'static str) -> bool {
    let pal = cx.pal;
    let r = Rect::from_min_size(pos2(side.left() + 8.0, *y), vec2(side.width() - 16.0, 30.0));
    let resp = ui.interact(r, id.with(("nav", key)), Sense::click());
    let p = ui.painter();
    if active { p.rect_filled(r, 7.0, pal.fill); } else if resp.hovered() { p.rect_filled(r, 7.0, pal.fill2); }
    cx.icons.paint(p, icon, pos2(r.left() + 8.0 + 8.0, r.center().y), 16.0, pal.accent);
    let cw = text_width(p, &count.to_string(), font(11.0, 400));
    p.text(pos2(r.right() - 8.0, r.center().y), Align2::RIGHT_CENTER, count.to_string(), font(11.0, 400), pal.text3);
    text_clip(p, pos2(r.left() + 32.0, r.center().y), Align2::LEFT_CENTER, label, font(13.0, if active { 500 } else { 400 }), pal.text, r.width() - 48.0 - cw);
    *y += 31.0;
    resp.clicked()
}

/// `+` piccolo (`.mini-btn`) a destra del titolo di sezione appena disegnato.
pub fn mini_plus(ui: &Ui, cx: &Cx, side: Rect, y: f32, id: Id) -> bool {
    let plus = Rect::from_center_size(pos2(side.right() - 16.0 - 10.0, y - 4.0 - 7.0), vec2(20.0, 20.0));
    let pr = ui.interact(plus, id, Sense::click());
    if pr.hovered() { ui.painter().rect_filled(plus, 5.0, cx.pal.fill); }
    cx.icons.paint(ui.painter(), "plus", plus.center(), 13.0, if pr.hovered() { cx.pal.text } else { cx.pal.text2 });
    pr.clicked()
}

/// `.link-btn`: testo 11/500 in `--accent` (rosso se `danger`), fondo al passaggio.
pub fn link_btn(ui: &Ui, pal: &Pal, left: Pos2, id: Id, label: &str, danger: bool, enabled: bool) -> (bool, f32) {
    let w = text_width(ui.painter(), label, font(11.0, 500)) + 8.0;
    let rect = Rect::from_min_size(left, vec2(w, 17.0));
    let r = ui.interact(rect, id, if enabled { Sense::click() } else { Sense::hover() });
    if enabled && r.hovered() {
        ui.painter().rect_filled(rect, 5.0, pal.accent_softer);
    }
    let c = if danger { pal.red } else { pal.accent };
    ui.painter().text(rect.center(), Align2::CENTER_CENTER, label, font(11.0, 500), if enabled { c } else { c.gamma_multiply(0.4) });
    (r.clicked(), w)
}

impl App {
    pub fn open_tools(&mut self, focus: Option<usize>) { self.push_window(Win::Tools(Box::new(Tools::new(focus)))); }

    fn persist_tools(&mut self, data: tm_nc::tools::ToolLibraryData) { self.s.save_tools(data); }

    /// `saveLibraryTool`: numero unico nella libreria, revisione +1, poi la libreria si apre sull'utensile.
    fn save_library_tool(&mut self, tool: Tool) -> Result<(), String> {
        let user = &self.s.tools;
        if user.tools.iter().any(|t| t.library_id == tool.library_id && t.tool_number == tool.tool_number && t.id != tool.id) {
            return Err(tr("Numero utensile già usato in questa libreria").into());
        }
        let mut data = user.clone();
        match data.tools.iter_mut().find(|t| t.id == tool.id) {
            Some(t) => *t = Tool { revision: t.revision + 1, ..tool.clone() },
            None => data.tools.push(Tool { revision: 0, ..tool.clone() }),
        }
        self.persist_tools(data);
        self.lib_nav = Some(Nav { view: Some(tool.library_id.clone()), selected: Some(Some(Sel::Lib(tool.id))), notice: None });
        Ok(())
    }

    pub fn delete_tool_library(&mut self, id: &str) {
        let mut data = self.s.tools.clone();
        data.libraries.retain(|l| l.id != id);
        if data.libraries.is_empty() {
            data.libraries.push(ToolLibrary { id: js::uid(), name: tk!("I miei utensili").into(), base: None });
        }
        self.persist_tools(data);
        self.lib_nav = Some(Nav { view: Some(BASE_LIBRARY_ID.into()), selected: Some(None), notice: None });
    }

    pub fn delete_tool(&mut self, id: &str) {
        let mut data = self.s.tools.clone();
        data.tools.retain(|t| t.id != id);
        self.persist_tools(data);
        self.lib_nav = Some(Nav { view: None, selected: Some(None), notice: None });
    }

    fn target_lib(&self, view: &str) -> String {
        let libs = &self.s.tools.libraries;
        libs.iter().find(|l| l.id == view).or(libs.first()).map_or_else(|| "my-tools".into(), |l| l.id.clone())
    }

    pub fn import_tools_json(&mut self) {
        let Some(path) = rfd::FileDialog::new().set_title(tr("Importa libreria utensili")).add_filter("JSON", &["json"]).pick_file() else { return };
        let notice = match read_text(&path).and_then(|text| import_library_json(&text, &self.s.tools)) {
            Ok(res) => {
                let view = res.data.libraries.last().map(|l| l.id.clone());
                self.persist_tools(res.data);
                self.lib_nav = Some(Nav { view, selected: Some(None), notice: None });
                if res.count == 1 { trf!("{} utensile importato", res.count) } else { trf!("{} utensili importati", res.count) }
            }
            Err(e) => e,
        };
        self.lib_nav.get_or_insert_default().notice = Some(notice);
    }

    pub fn import_tools_plugin(&mut self, id: &str, dest: String) {
        let plugin = crate::plugins::load(&crate::plugins::dir().join(id));
        let file = match &plugin {
            Ok(p) => rfd::FileDialog::new().set_title(trf!("Importa utensili · {}", p.name)).add_filter(&p.name, &p.extensions).pick_file(),
            Err(_) => Some(Default::default()),
        };
        if let Some(file) = file { self.import_with_plugin(plugin, &file, dest); }
    }
    pub fn import_with_plugin(&mut self, plugin: Result<crate::plugins::Plugin, String>, file: &std::path::Path, dest: String) {
        let first = self.s.tools.tools.len();
        let read = plugin.and_then(|p| crate::plugins::run(&p, file)).and_then(|text| add_plugin_tools(&text, &self.s.tools, &dest));
        let notice = match read {
            Ok((data, warnings)) => {
                let (added, lib) = (data.tools.len() - first, lib_name(&data.libraries, &dest));
                let selected = data.tools.get(first).map(|t| Sel::Lib(t.id.clone()));
                self.persist_tools(data);
                self.lib_nav = Some(Nav { view: Some(dest), selected: Some(selected), notice: None });
                let more = if warnings.len() > 1 { trf!(" (e altri {} avvisi)", warnings.len() - 1) } else { String::new() };
                trf!("{} in {}. {}", if added == 1 { trf!("{} utensile importato", 1) } else { trf!("{} utensili importati", added) }, tr(&lib), format!("{}{more}", warnings.first().map_or("", String::as_str)))
            }
            Err(e) => trf!("Niente importato: {}", e),
        };
        self.lib_nav.get_or_insert_default().notice = Some(notice);
    }

    fn export_tools(&mut self, lib: &ToolLibrary) -> String {
        let dialog = rfd::FileDialog::new().set_file_name(format!("{}.json", lib.name)).add_filter("JSON", &["json"]);
        let Some(path) = dialog.save_file() else { return String::new() };
        match write_atomic(&path, &export_library(&self.s.tools, Some(&lib.id))) {
            Ok(()) => trf!("Esportata in «{}»", file_name(&path)),
            Err(e) => e,
        }
    }

    pub fn tools_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, t: &mut Tools) -> bool {
        if let Some(nav) = self.lib_nav.take() {
            if let Some(v) = nav.view { t.view = v; }
            if let Some(s) = nav.selected { t.selected = s; }
            if let Some(n) = nav.notice { t.notice = n; }
        }
        let pal = cx.pal;
        let user = self.s.tools.clone();
        let items = program_items(&self.s);
        let base_libs = base_libraries();
        let is_base_view = base_libs.iter().any(|l| l.id == t.view);
        let user_lib = user.libraries.iter().find(|l| l.id == t.view).cloned();
        let count_in = |lib: &str| if base_libs.iter().any(|l| l.id == lib) { BASE_TOOLS.iter().filter(|x| x.library_id == lib).count() } else { user.tools.iter().filter(|x| x.library_id == lib).count() };
        let mut rows: Vec<&Tool> = if t.view == "program" { vec![] } else {
            let src: &[Tool] = if is_base_view { &BASE_TOOLS } else { &user.tools };
            src.iter().filter(|x| x.library_id == t.view && t.filter(x)).collect()
        };
        rows.sort_by(|a, b| { let o = natural_cmp(&tool_name(&a.name), &tool_name(&b.name)).then(a.tool_number.cmp(&b.tool_number)); if t.desc { o.reverse() } else { o } });
        let prog_rows: Vec<&ProgItem> = if t.view == "program" { items.iter().filter(|p| t.filter(&p.tool)).collect() } else { vec![] };
        let shown = if t.view == "program" { prog_rows.len() } else { rows.len() };
        // C'è sempre un utensile scelto, se la lista ne ha: l'ispettore non resta vuoto. Non mentre si assegna: «Assegna»
        // aspetta una scelta dell'utente.
        if t.selected.is_none() && t.assign_for.is_none() { t.selected = prog_rows.first().map(|p| Sel::Program(p.index)).or_else(|| rows.first().map(|x| Sel::Lib(x.id.clone()))); }
        let target_lib = self.target_lib(&t.view);
        let assign_item = t.assign_for.and_then(|i| items.iter().find(|p| p.index == i));
        let prog_sel = match &t.selected { Some(Sel::Program(i)) => items.iter().find(|p| p.index == *i), _ => None };
        let lib_tool: Option<Tool> = match &t.selected { Some(Sel::Lib(tid)) => BASE_TOOLS.iter().chain(&user.tools).find(|x| x.id == *tid).cloned(), _ => None };
        let shown_tool = prog_sel.map(|p| p.tool.clone()).or_else(|| lib_tool.clone());

        let mut close = false;
        let mut acts: Vec<ToolsAct> = vec![];
        let m = Modal { title: tr("Libreria utensili"), subtitle: None, width: 1240.0, height: 780.0, foot: true, side: None };
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            let p = ui.painter().clone();
            p.hline(body.x_range(), body.top() + 0.5, Stroke::new(1.0, pal.sep));
            let body = Rect::from_min_max(pos2(body.left(), body.top() + 1.0), body.max);
            let side = Rect::from_min_max(body.min, pos2(body.left() + 220.0, body.bottom()));
            let insp = Rect::from_min_max(pos2(body.right() - 300.0, body.top()), body.max);
            let center = Rect::from_min_max(pos2(side.right(), body.top()), pos2(insp.left(), body.bottom()));
            p.rect_filled(center, 0.0, pal.bg_content);
            p.vline(side.right() - 0.5, side.y_range(), Stroke::new(1.0, pal.sep));
            p.vline(insp.left() + 0.5, insp.y_range(), Stroke::new(1.0, pal.sep));

            // ----- Colonna sinistra: ricerca, librerie -----
            let search = Rect::from_min_size(pos2(side.left() + 10.0, side.top() + 10.0), vec2(side.width() - 20.0, 26.0));
            forms::search_field(ui, cx, search, id.with("search"), &mut t.search, tr("Cerca"));
            let mut y = search.bottom() + 8.0;
            lib_sec(ui, pal, side, &mut y, true, tr("Programma"), None);
            if lib_nav_item(ui, cx, side, id, &mut y, "program", t.view == "program", tr("Utensili del programma"), items.len(), "doc") { t.go("program"); }
            lib_sec(ui, pal, side, &mut y, false, tr("Libreria di base"), Some(tr("sola lettura")));
            for l in &base_libs {
                if lib_nav_item(ui, cx, side, id, &mut y, &l.id, t.view == l.id, tr(&l.name), count_in(&l.id), "lock") { t.go(&l.id); }
            }
            lib_sec(ui, pal, side, &mut y, false, tr("Le mie librerie"), None);
            if mini_plus(ui, cx, side, y, id.with("new-lib")) { acts.push(ToolsAct::LibraryName(None)); }
            for l in &user.libraries {
                if lib_nav_item(ui, cx, side, id, &mut y, &l.id, t.view == l.id, tr(&l.name), count_in(&l.id), "folder") { t.go(&l.id); }
            }
            if let Some(lib) = &user_lib {
                let fy = side.bottom() - 10.0 - 17.0;
                ui.painter().hline(side.left() + 8.0..=side.right() - 8.0, fy - 8.0 + 0.5, Stroke::new(1.0, pal.sep));
                let mut x = side.left() + 8.0;
                let (c, w) = link_btn(ui, pal, pos2(x, fy), id.with("rename"), tr("Rinomina"), false, true);
                if c { acts.push(ToolsAct::LibraryName(Some(lib.id.clone()))); }
                x += w + 4.0;
                let (c, w) = link_btn(ui, pal, pos2(x, fy), id.with("export"), tr("Esporta"), false, true);
                if c { acts.push(ToolsAct::Export(lib.clone())); }
                x += w + 4.0;
                let empty = !user.tools.iter().any(|x| x.library_id == lib.id);
                let (c, _) = link_btn(ui, pal, pos2(x, fy), id.with("del-lib"), tr("Elimina"), true, empty);
                if c { acts.push(ToolsAct::Confirm(Then::DeleteToolLibrary(lib.id.clone()), tr("Elimina libreria"), trf!("Eliminare la libreria vuota «{}»?", tr(&lib.name)), tr("Elimina"))); }
            }

            // ----- Centro: barra, tabella, dati di taglio -----
            let mut y = center.top();
            if let Some(a) = assign_item {
                let banner = Rect::from_min_size(center.min, vec2(center.width(), 34.0));
                ui.painter().rect_filled(banner, 0.0, pal.accent_soft);
                cx.icons.paint(ui.painter(), "info", pos2(banner.left() + 14.0 + 8.0, banner.center().y), 16.0, pal.accent);
                let w = text_width(ui.painter(), tr("Annulla"), font(11.0, 500)) + 8.0;
                text_clip(ui.painter(), pos2(banner.left() + 46.0, banner.center().y), Align2::LEFT_CENTER, &trf!("Scegli l’utensile per T{} · doppio clic o «Assegna»", js::fmt(a.num)), font(12.5, 400), pal.text, banner.width() - 46.0 - 14.0 - w - 12.0);
                if link_btn(ui, pal, pos2(banner.right() - 14.0 - w, banner.center().y - 8.5), id.with("cancel-assign"), tr("Annulla"), false, true).0 {
                    t.view = "program".into();
                    t.selected = Some(Sel::Program(a.index));
                    t.assign_for = None;
                }
                y = banner.bottom();
            }
            let bar = Rect::from_min_size(pos2(center.left(), y), vec2(center.width(), 42.0));
            ui.painter().hline(bar.x_range(), bar.bottom() - 0.5, Stroke::new(1.0, pal.sep));
            let mut x = bar.left() + 10.0;
            let by = bar.top() + 8.0;
            let icon = |ui: &Ui, x: &mut f32, key: &str, tip: &str, icon: &'static str, enabled: bool| -> egui::Response {
                let r = ui::icon_btn(ui, cx, Rect::from_min_size(pos2(*x, by - 1.0), vec2(28.0, 26.0)), key, icon, false, enabled);
                *x += 28.0 + 4.0;
                r.on_hover_text(tip)
            };
            if t.view == "program" {
                let w = forms::button_width(ui, tr("Scegli dalla libreria"), true);
                if forms::button(ui, cx, Rect::from_min_size(pos2(x, by), vec2(w, 26.0)), id.with("pick-lib"), Some("library"), tr("Scegli dalla libreria"), Btn::Plain, prog_sel.is_some()).clicked()
                    && let Some(ps) = prog_sel
                {
                    t.assign_for = Some(ps.index);
                    let base = if ps.tool.insert.is_some() { BASE_LATHE_ID } else { BASE_LIBRARY_ID };
                    t.view = user.libraries.first().filter(|_| !user.tools.is_empty()).map_or_else(|| base.into(), |l| l.id.clone());
                    t.selected = None;
                }
                x += w + 4.0;
                if icon(ui, &mut x, "pe", tr("Modifica"), "edit", prog_sel.is_some()).clicked() { acts.push(ToolsAct::EditProgram); }
                if icon(ui, &mut x, "ps", tr("Salva nella mia libreria"), "download", prog_sel.is_some()).clicked()
                    && let Some(ps) = prog_sel
                {
                    let dest = user.libraries.first().map_or_else(|| "my-tools".into(), |l| l.id.clone());
                    let src = Tool { library_id: dest.clone(), ..ps.tool.clone() };
                    if let Ok(draft) = copy_tool(&src, &dest, next_tool_number(&user.tools, &dest) as f64) {
                        acts.push(ToolsAct::Edit(draft, tr("Salva nella mia libreria").into(), Target::Library));
                    }
                }
                if icon(ui, &mut x, "pr", tr("Ripristina dal commento"), "undo", prog_sel.is_some_and(|p| p.library)).clicked()
                    && let Some(ps) = prog_sel
                {
                    acts.push(ToolsAct::Reset(ps.index, ps.num));
                }
            } else {
                let r = icon(ui, &mut x, "imp", tr("Importa…"), "import", true);
                if r.clicked() {
                    let mut items = vec![Item::detailed(tr("Libreria ToolMotion (.json)…"), tr("Esportata da questa finestra"), Some("doc"), Action::ImportToolsJson)];
                    items.extend(crate::plugins::list(&crate::plugins::dir()).into_iter().map(|(id, p)| {
                        let (label, detail) = match p { Ok(p) => (format!("{}…", p.name), p.description), Err(_) => (id.clone(), tr("Plugin da sistemare: sceglilo per sapere perché").into()) };
                        Item::detailed(label, detail, Some("import"), Action::ImportToolsPlugin(id, target_lib.clone()))
                    }));
                    items.extend([Item::Sep, Item::detailed(tr("Cartella dei plugin"), tr("Metti qui i plugin per altri formati"), Some("folder"), Action::PluginsFolder)]);
                    acts.push(ToolsAct::Menu(Menu::down(r.rect, items, 300.0)));
                }
                if icon(ui, &mut x, "new", tr("Nuovo utensile"), "plus", true).clicked()
                    && let Ok(draft) = validate_tool(&new_tool(&target_lib, next_tool_number(&user.tools, &target_lib) as f64, None, None))
                {
                    acts.push(ToolsAct::Edit(draft, tr("Nuovo utensile").into(), Target::Library));
                }
                if icon(ui, &mut x, "edit", tr("Modifica"), "edit", lib_tool.is_some() && !is_base_view).clicked() { acts.push(ToolsAct::EditLib); }
                if icon(ui, &mut x, "copy", if is_base_view { tr("Copia nella mia libreria") } else { tr("Duplica") }, "copy", lib_tool.is_some()).clicked() { acts.push(ToolsAct::Copy); }
                if icon(ui, &mut x, "del", tr("Elimina"), "trash", lib_tool.is_some() && !is_base_view).clicked()
                    && let Some(lt) = &lib_tool
                {
                    acts.push(ToolsAct::Confirm(Then::DeleteTool(lt.id.clone()), tr("Elimina utensile"), trf!("Eliminare «{}» dalla libreria?", tool_name(&lt.name)), tr("Elimina definitivamente")));
                }
                if let Some(a) = assign_item {
                    let label = trf!("Assegna a T{}", js::fmt(a.num));
                    let w = forms::button_width(ui, &label, true);
                    let r = Rect::from_min_size(pos2(bar.right() - 10.0 - w, by), vec2(w, 26.0));
                    if forms::button(ui, cx, r, id.with("assign"), Some("check"), &label, Btn::Primary, lib_tool.is_some()).clicked() { acts.push(ToolsAct::Assign); }
                }
            }
            y = bar.bottom();
            // Titolo.
            let title = if t.view == "program" { tr("Utensili del programma").to_owned() } else {
                let name = base_libs.iter().chain(&user.libraries).find(|l| l.id == t.view).map_or("", |l| l.name.as_str());
                if is_base_view { format!("{} · {}", tr(name), tr("Libreria di base")) } else { tr(name).to_owned() }
            };
            let title_rect = ui.painter().text(pos2(center.left() + 16.0, y + 12.0 + 18.0), Align2::LEFT_BOTTOM, &title, font(15.0, 600), pal.text);
            ui.painter().with_clip_rect(center).text(pos2(title_rect.right() + 10.0, y + 12.0 + 17.0), Align2::LEFT_BOTTOM, if shown == 1 { trf!("{} utensile", shown) } else { trf!("{} utensili", shown) }, font(12.0, 400), pal.text2);
            y += 12.0 + 18.0 + 6.0;
            // Dati di taglio: in basso, al più il 34% del centro.
            let presets = shown_tool.as_ref().map_or(0, |x| x.presets.len());
            let cut_h = if shown_tool.is_some() { 29.0 + 24.0 + presets as f32 * 23.0 + 8.0 } else { 29.0 + 43.0 };
            let cut_h = cut_h.min(center.height() * 0.34);
            let cut = Rect::from_min_max(pos2(center.left(), center.bottom() - cut_h), center.max);
            // Tabella.
            let wrap = Rect::from_min_max(pos2(center.left() + 8.0, y), pos2(center.right() - 8.0, cut.top() - 8.0));
            let sel_row;
            let out = if t.view == "program" {
                let cells: Vec<Vec<Cell>> = prog_rows.iter().map(|p| vec![
                    Cell::Icon(tool_icon(ui.ctx(), pal, &p.tool)), Cell::Chip(format!("T{}", js::fmt(p.num)), p.color), Cell::Text(tool_name(&p.tool.name)),
                    // Tornio: niente diametro né sporgenza, il portautensile è la stazione della torretta.
                    Cell::Text(if p.tool.insert.is_some() { "—".into() } else { n(p.tool.diameter, 3) }), Cell::Text(n(p.tool.cutting_length, 3)),
                    Cell::Text(if p.tool.insert.is_some() { "—".into() } else { n(p.tool.stickout, 3) }),
                    Cell::Text(if p.tool.insert.is_some() { tr("Torretta").into() } else { tr(&holder_by_id(Some(&p.tool.holder_id)).name).into() }), Cell::Tag(if p.library { tr("Definito") } else { tr("Dal commento") }, p.library),
                ]).collect();
                sel_row = prog_rows.iter().position(|p| t.selected == Some(Sel::Program(p.index)));
                table(ui, cx, id.with("prog"), wrap, &["", "T", tr("Nome"), "Ø", tr("Tagliente##lunghezza"), tr("Sporgenza"), tr("Portautensile"), tr("Origine##provenienza")], &cells, sel_row, false, 2, &[6, 5, 4])
            } else {
                let cells: Vec<Vec<Cell>> = rows.iter().map(|x| vec![
                    Cell::Icon(tool_icon(ui.ctx(), pal, x)), Cell::Text(format!("{} · {}", x.tool_number, tool_name(&x.name))),
                    // Tornio: la didascalia dell'inserto al posto di raggio e diametro.
                    Cell::Text(x.insert.as_ref().map_or_else(|| format!("{} mm", n(x.corner_radius, 3)), |i| insert_caption(&x.kind, i))),
                    Cell::Text(if x.insert.is_some() { "—".into() } else { format!("{} mm", n(x.diameter, 3)) }), Cell::Text(format!("{} mm", n(x.cutting_length, 3))),
                ]).collect();
                sel_row = rows.iter().position(|x| t.selected == Some(Sel::Lib(x.id.clone())));
                let sort = format!("{} {}", tr("Nome"), if t.desc { "⌄" } else { "⌃" });
                table(ui, cx, id.with("lib"), wrap, &["", &sort, tr("Raggio"), tr("Diametro"), tr("Tagliente##lunghezza")], &cells, sel_row, false, 1, &[2, 4])
            };
            if out.head == Some(1) && t.view != "program" { t.desc = !t.desc; }
            if let Some(i) = out.clicked {
                t.selected = Some(if t.view == "program" { Sel::Program(prog_rows[i].index) } else { Sel::Lib(rows[i].id.clone()) });
                t.filters = false;
            }
            if out.double.is_some() { acts.push(ToolsAct::Double); }
            if shown == 0 {
                let msg = if t.view == "program" { tr("Nessun utensile nel programma") } else if is_base_view { tr("Nessun risultato") } else { tr("Libreria vuota · crea un utensile o copialo dalla libreria di base") };
                ui::text_wrap(ui.painter(), pos2(wrap.left() + 16.0, wrap.top() + 26.0 + 30.0), msg, font(12.5, 400), pal.text2, wrap.width() - 32.0, 1.4);
            }
            ui.painter().hline(cut.x_range(), cut.top() + 0.5, Stroke::new(1.0, pal.sep));
            ui.painter().text(pos2(cut.left() + 16.0, cut.top() + 10.0 + 7.5), Align2::LEFT_CENTER, tr("Dati di taglio"), font(12.0, 600), pal.text);
            let ct = Rect::from_min_max(pos2(cut.left() + 8.0, cut.top() + 29.0), pos2(cut.right() - 8.0, cut.bottom() - 8.0));
            match &shown_tool {
                Some(st) => {
                    let cells: Vec<Vec<Cell>> = st.presets.iter().map(|p| {
                        let m = cutting_metrics(st.diameter, st.flutes as f64, p.spindle, p.feed);
                        vec![
                            // Tornio: la velocità di taglio dipende dal diametro del pezzo, quindi non c'è.
                            // shortcut: per un inserto «Per dente» è l'avanzamento per giro (un tagliente); un'intestazione propria se i torni ne avranno bisogno.
                            Cell::Text(tr(&p.name).into()), Cell::Text(format!("{} {}", js::round(p.spindle), tr("giri/min"))),
                            Cell::Text(if st.insert.is_some() { "—".into() } else { format!("{} m/min", n(m.surface_speed, 1)) }),
                            Cell::Text(format!("{} mm/min", n(p.feed, 1))), Cell::Text(format!("{} mm", n(m.feed_per_tooth, 4))),
                            Cell::Text(COOLANTS.iter().find(|c| c.0 == p.coolant).map_or(p.coolant.clone(), |c| tr(c.1).to_owned())),
                        ]
                    }).collect();
                    table(ui, cx, id.with("cut"), ct, &[tr("Preset"), tr("Mandrino"), tr("Vel. superficie"), tr("Avanzamento"), tr("Per dente"), tr("Refrigerante")], &cells, None, true, 0, &[2, 4]);
                }
                None => {
                    ui.painter().text(pos2(ct.center().x, ct.top() + 14.0 + 7.5), Align2::CENTER_CENTER, tr("Seleziona un utensile"), font(12.0, 400), pal.text2);
                }
            }

            // ----- Ispettore: Info / Filtri -----
            let seg = Rect::from_min_size(pos2(insp.left() + 12.0, insp.top() + 10.0), vec2(insp.width() - 24.0, 28.0));
            if let Some(i) = ui::segmented(ui, cx, seg, "lib-tab", &[Seg::Text(tr("Info")), Seg::Text(tr("Filtri"))], usize::from(t.filters), 12.0) { t.filters = i == 1; }
            let ib = Rect::from_min_max(pos2(insp.left() - 6.0, seg.bottom() + 10.0 - 4.0), pos2(insp.right() + 6.0, insp.bottom()));
            let mut sub = ui.new_child(egui::UiBuilder::new().max_rect(ib).id_salt(id.with("insp")));
            forms::body(&mut sub, cx, id.with("insp"), ib, |f| {
                if !t.filters {
                    let where_ = match (&prog_sel, &lib_tool) {
                        (Some(ps), _) => trf!("Programma › T{}", js::fmt(ps.num)),
                        (_, Some(lt)) if is_base_tool(&lt.id) => trf!("Libreria di base › {}", tr(&lib_name(&base_libs, &lt.library_id))),
                        (_, Some(lt)) => trf!("Le mie librerie › {}", tr(&lib_name(&user.libraries, &lt.library_id))),
                        _ => String::new(),
                    };
                    let head = match (&shown_tool, &prog_sel) {
                        (Some(st), Some(ps)) => format!("T{} · {}", js::fmt(ps.num), tool_name(&st.name)),
                        (Some(st), None) => format!("{} · {}", st.tool_number, tool_name(&st.name)),
                        _ => tr("Informazioni utensile").into(),
                    };
                    let p = f.ui.painter().clone();
                    f.y += 2.0;
                    if !where_.is_empty() {
                        text_clip(&p, pos2(f.left + 2.0, f.y + 7.0), Align2::LEFT_CENTER, &where_, font(11.0, 400), pal.text2, f.width() - 4.0);
                        f.y += 14.0 + 2.0;
                    }
                    f.y += ui::text_wrap(&p, pos2(f.left + 2.0, f.y), &head, font(13.5, 600), pal.text, f.width() - 4.0, 1.3) + 10.0;
                    if let Some(st) = &shown_tool {
                        t.preview.show(f.ui, pal, Rect::from_min_size(pos2(f.left, f.y), vec2(f.width(), 210.0)), Some(st), self.view.gpu);
                        f.y += 210.0;
                        let h = holder_by_id(Some(&st.holder_id));
                        let mm = |v: f64| format!("{} mm", n(v, 3));
                        let mut rows = vec![(tr("Tipo").to_owned(), type_label(&st.kind).to_owned())];
                        if let Some(i) = &st.insert {
                            let (turn, boring) = (matches!(st.kind.as_str(), "turning" | "boring"), is_bar(st));
                            rows.push((tr("Inserto").into(), insert_caption(&st.kind, i)));
                            if st.kind != "threading" { rows.push(((if !turn { tr("Profondità della lama") } else if i.shape == "R" { tr("Diametro inserto") } else { tr("Tagliente") }).into(), mm(i.edge))); }
                            if turn && i.shape != "R" { rows.push((tr("Registrazione κr").into(), format!("{}°", n(i.lead, 3)))); }
                            rows.extend([((if boring { tr("Diametro barra") } else { tr("Sezione stelo") }).into(), mm(st.shank_diameter)), ((if boring { tr("Lunghezza barra") } else { tr("Lunghezza stelo") }).into(), mm(st.overall_length))]);
                        } else {
                            rows.extend([(tr("Diametro").into(), mm(st.diameter)), (tr("Raggio angolo").into(), mm(st.corner_radius))]);
                            if let Some(a) = st.tip_angle.filter(|a| *a != 0.0) { rows.push((tr("Angolo punta").into(), format!("{}°", n(a, 3)))); }
                            if let Some(d) = st.neck_diameter { rows.push((tr("Diametro collo").into(), mm(d))); }
                            let undercut = is_undercut(&st.kind);
                            rows.extend([
                                (tr("Diametro gambo").into(), mm(st.shank_diameter)), ((if st.kind == "t-slot" { tr("Spessore testa") } else { tr("Lunghezza tagliente") }).into(), mm(st.cutting_length)),
                                ((if undercut { tr("Sbraccio (punta–gambo)") } else { tr("Lunghezza spalla") }).into(), mm(st.shoulder_length)),
                                (tr("Lunghezza totale").into(), mm(st.overall_length)), (tr("Sporgenza").into(), mm(st.stickout)), (tr("Portautensile").into(), tr(&h.name).into()), (tr("Numero taglienti").into(), st.flutes.to_string()),
                            ]);
                        }
                        rows.extend([(tr("Fornitore").into(), dash(&st.vendor)), (tr("ID prodotto").into(), dash(&st.product_id)), (tr("Descrizione").into(), dash(tr(&st.description)))]);
                        props(f, &rows);
                        f.note(tr("Anteprima dimensionale schematica: taglienti e portautensile non sono modelli di fabbrica."));
                    }
                } else {
                    let p = f.ui.painter().clone();
                    f.y += 4.0;
                    p.text(pos2(f.left + 2.0, f.y + 7.5), Align2::LEFT_CENTER, tr("Tipo utensile"), font(12.0, 600), pal.text);
                    f.y += 15.0 + 10.0;
                    for &(k, label) in tool_types() {
                        let mut on = t.types.contains(&k);
                        let sw = Rect::from_min_size(pos2(f.left + 2.0, f.y), vec2(34.0, 20.0));
                        if ui::switch(f.ui, cx, sw, &format!("type-{k}"), &mut on) {
                            if on { t.types.push(k); } else { t.types.retain(|x| *x != k); }
                        }
                        p.text(pos2(sw.right() + 8.0, sw.center().y), Align2::LEFT_CENTER, tr(label), font(13.0, 400), pal.text);
                        f.y += 20.0 + 10.0;
                    }
                    for (k, label) in [tr("Diametro minimo · mm"), tr("Diametro massimo · mm")].into_iter().enumerate() {
                        p.text(pos2(f.left + 2.0, f.y + 7.0), Align2::LEFT_CENTER, label, font(11.5, 400), pal.text2);
                        f.y += 14.0 + 4.0;
                        let r = Rect::from_min_size(pos2(f.left + 2.0, f.y), vec2(f.width() - 4.0, 26.0));
                        let v = if k == 0 { &mut t.min } else { &mut t.max };
                        forms::text_input(f.ui, cx, r, id.with(("range", k)), v, "", true);
                        f.y += 26.0 + 10.0;
                    }
                    let any = !t.types.is_empty() || !t.min.is_empty() || !t.max.is_empty() || !t.search.is_empty();
                    if forms::button(f.ui, cx, Rect::from_min_size(pos2(f.left + 2.0, f.y), vec2(f.width() - 4.0, 28.0)), id.with("clear"), None, tr("Cancella filtri"), Btn::Plain, any).clicked() {
                        t.types.clear();
                        t.min.clear();
                        t.max.clear();
                        t.search.clear();
                    }
                    f.y += 28.0;
                    f.note(tr("Più tipi selezionati vengono combinati. Nessun tipo selezionato mostra tutti gli utensili."));
                }
            });

            let foot = foot.unwrap();
            let (clicked, right) = forms::foot_buttons(ui, cx, foot, id, &[(tr("Chiudi"), Btn::Plain, true)]);
            let status = if t.notice.is_empty() { trf!("{} base · {} personali · mm", BASE_TOOLS.len(), user.tools.len()) } else { t.notice.clone() };
            forms::foot_status(ui, pal, foot, right, &status, false);
            close = clicked.is_some();
        });

        for a in acts {
            self.tools_act(a, t, prog_sel.map(|p| (p.index, p.num, p.tool.clone())), lib_tool.as_ref(), &target_lib, is_base_view);
        }
        !(closed || close)
    }

    fn tools_act(&mut self, a: ToolsAct, t: &mut Tools, prog: Option<(usize, f64, Tool)>, lib_tool: Option<&Tool>, target_lib: &str, is_base_view: bool) {
        let edit_program = |app: &mut App| if let Some((index, num, tool)) = &prog {
            let mut draft = Tool { tool_number: *num as i64, library_id: "program".into(), name: tool_name(&tool.name), description: tr(&tool.description).into(), ..tool.clone() };
            for p in &mut draft.presets { p.name = tr(&p.name).into(); }
            app.push_window(Win::ToolEditor(Box::new(ToolEditor::new(draft, trf!("Utensile T{} del programma", js::fmt(*num)), Target::Program(*index, *num)))));
        };
        let copy = |app: &mut App| if let Some(lt) = lib_tool
            && let Ok(mut draft) = copy_tool(lt, target_lib, next_tool_number(&app.s.tools.tools, target_lib) as f64)
        {
            if !is_base_tool(&lt.id) {
                draft.name = trf!("{} · copia", draft.name).chars().take(120).collect();
            }
            app.push_window(Win::ToolEditor(Box::new(ToolEditor::new(draft, tr("Copia utensile").into(), Target::Library))));
        };
        match a {
            ToolsAct::LibraryName(lib) => {
                let name = lib.as_ref().map_or_else(String::new, |id| tr(&lib_name(&self.s.tools.libraries, id)).to_owned());
                self.push_window(Win::LibraryName(LibraryName { lib, name, error: String::new() }));
            }
            ToolsAct::Export(lib) => t.notice = self.export_tools(&lib),
            ToolsAct::Confirm(then, title, message, label) => self.confirm(title, message, label, true, then),
            ToolsAct::Menu(m) => self.toggle_menu(m),
            ToolsAct::Edit(tool, title, target) => self.push_window(Win::ToolEditor(Box::new(ToolEditor::new(tool, title, target)))),
            ToolsAct::EditProgram => edit_program(self),
            ToolsAct::EditLib => if let Some(lt) = lib_tool.filter(|x| !is_base_tool(&x.id)) {
                self.push_window(Win::ToolEditor(Box::new(ToolEditor::new(lt.clone(), tr("Modifica utensile").into(), Target::Library))));
            },
            ToolsAct::Copy => copy(self),
            ToolsAct::Reset(index, num) => {
                self.s.reset_tool(index);
                t.notice = trf!("T{} ripristinato dal commento", js::fmt(num));
            }
            ToolsAct::Assign => self.assign_tool(t, lib_tool),
            ToolsAct::Double => {
                if t.assign_for.is_some() && lib_tool.is_some() {
                    self.assign_tool(t, lib_tool);
                } else if prog.is_some() {
                    edit_program(self);
                } else if lib_tool.is_some_and(|x| is_base_tool(&x.id)) {
                    copy(self);
                } else if let Some(lt) = lib_tool {
                    self.push_window(Win::ToolEditor(Box::new(ToolEditor::new(lt.clone(), tr("Modifica utensile").into(), Target::Library))));
                }
                let _ = is_base_view;
            }
        }
    }

    /// `assign`: copia dell'utensile di libreria come utensile del programma, con il numero del programma.
    fn assign_tool(&mut self, t: &mut Tools, lib_tool: Option<&Tool>) {
        let (Some(index), Some(tool)) = (t.assign_for, lib_tool) else { return };
        let num = self.s.program.tools[index].hint.num;
        let mut v = serde_json::to_value(Tool { id: js::uid(), library_id: "program".into(), tool_number: num as i64, revision: 0, ..tool.clone() }).unwrap_or(Value::Null);
        if let Some(o) = v.as_object_mut() { o.remove("sourceId"); }
        if let Ok(def) = validate_tool(&v) {
            self.s.assign_tool(index, &def);
        }
        t.notice = format!("T{} ← {}", js::fmt(num), tool_name(&tool.name));
        t.assign_for = None;
        t.view = "program".into();
        t.selected = Some(Sel::Program(index));
    }

    pub fn library_name_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, l: &mut LibraryName) -> bool {
        let title = if l.lib.is_some() { tr("Rinomina libreria") } else { tr("Nuova libreria") };
        let m = Modal { title, subtitle: None, width: 400.0, height: 0.0, foot: true, side: None };
        let mut answer = None;
        let mut enter = false;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                let r = f.row(tr("Nome"), None);
                let resp = forms::text_input(f.ui, cx, r, id.with("name"), &mut l.name, tr("Frese alluminio"), true);
                if !resp.has_focus() && !resp.lost_focus() && ui_first_frame(f.ui, id) { resp.request_focus(); }
                enter = resp.lost_focus() && f.ui.input(|i| i.key_pressed(egui::Key::Enter));
            });
            let foot = foot.unwrap();
            let (clicked, right) = forms::foot_buttons(ui, cx, foot, id, &[(tr("Annulla"), Btn::Plain, true), (tr("Salva libreria"), Btn::Primary, true)]);
            forms::foot_status(ui, cx.pal, foot, right, &l.error, true);
            answer = clicked;
        });
        if answer == Some(1) || enter {
            let v = l.name.trim().to_owned();
            let libs = &self.s.tools.libraries;
            if v.is_empty() || libs.iter().any(|x| (x.name == v || tr(&x.name) == v) && Some(&x.id) != l.lib.as_ref()) {
                l.error = tr("Nome vuoto o già usato").into();
                return true;
            }
            let mut data = self.s.tools.clone();
            match &l.lib {
                Some(lid) => if let Some(x) = data.libraries.iter_mut().find(|x| x.id == *lid) { x.name = v; },
                None => {
                    let nid = js::uid();
                    data.libraries.push(ToolLibrary { id: nid.clone(), name: v, base: None });
                    self.lib_nav = Some(Nav { view: Some(nid), selected: Some(None), notice: None });
                }
            }
            self.persist_tools(data);
            return false;
        }
        !(closed || answer == Some(0))
    }

    pub fn tool_editor_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, e: &mut ToolEditor) -> bool {
        let pal = cx.pal;
        let libraries: Vec<(String, String)> = self.s.tools.libraries.iter().map(|l| (l.id.clone(), l.name.clone())).collect();
        let program_copy = matches!(e.target, Target::Program(..));
        let m = Modal { title: &e.title.clone(), subtitle: None, width: 860.0, height: 640.0, foot: true, side: None };
        let mut answer = None;
        let gpu = self.view.gpu;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            let p = ui.painter().clone();
            p.hline(body.x_range(), body.top() + 0.5, Stroke::new(1.0, pal.sep));
            let prev = Rect::from_min_max(pos2(body.right() - 300.0, body.top() + 1.0), body.max);
            p.vline(prev.left() + 0.5, prev.y_range(), Stroke::new(1.0, pal.sep));
            let main = Rect::from_min_max(pos2(body.left(), body.top() + 1.0), pos2(prev.left(), body.bottom()));
            let tabs = Rect::from_min_size(pos2(main.left() + 18.0, main.top() + 12.0), vec2(main.width() - 36.0, 28.0));
            if let Some(i) = ui::segmented(ui, cx, tabs, "te-tabs", &[Seg::Text(tr("Utensile")), Seg::Text(tr("Portautensile")), Seg::Text(tr("Dati di taglio"))], e.tab, 12.0) { e.tab = i; }
            let fields = Rect::from_min_max(pos2(main.left() + 2.0, tabs.bottom() + 8.0 - 4.0), pos2(main.right() - 2.0, main.bottom()));
            forms::body(ui, cx, id.with(("te", e.tab)), fields, |f| self.tool_fields(f, cx, id, e, &libraries, program_copy));
            // Anteprima.
            let pr = Rect::from_min_max(pos2(prev.left() + 12.0, prev.top() + 12.0), pos2(prev.right() - 12.0, prev.bottom() - 12.0 - 6.0 - 32.0));
            let preview_tool = validate_tool(&serde_json::to_value(&e.tool).unwrap_or(Value::Null)).ok()
                .or_else(|| (e.tool.diameter.is_finite() && e.tool.diameter > 0.0).then(|| e.tool.clone()));
            e.preview.show(ui, pal, pr, preview_tool.as_ref(), gpu);
            let caption = match &e.tool.insert {
                Some(i) => format!("{} · {}", type_label(&e.tool.kind), insert_caption(&e.tool.kind, i)),
                None => trf!("{} · Ø{} · sporgenza {} mm", type_label(&e.tool.kind), n(e.tool.diameter, 3), n(e.tool.stickout, 3)),
            };
            ui::text_wrap(&p, pos2(pr.left(), pr.bottom() + 6.0), &caption, font(11.5, 400), pal.text2, pr.width(), 1.45);
            let foot = foot.unwrap();
            let (clicked, right) = forms::foot_buttons(ui, cx, foot, id, &[(tr("Annulla"), Btn::Plain, true), (tr("Salva utensile"), Btn::Primary, true)]);
            forms::foot_status(ui, pal, foot, right, &e.error, true);
            answer = clicked;
        });
        if answer == Some(1) {
            let doc = validate_tool(&serde_json::to_value(&e.tool).unwrap_or(Value::Null));
            let saved = doc.and_then(|doc| match e.target {
                Target::Library => self.save_library_tool(doc),
                Target::Program(index, num) => {
                    self.s.assign_tool(index, &doc);
                    self.lib_nav = Some(Nav { view: None, selected: None, notice: Some(trf!("T{} aggiornato", js::fmt(num))) });
                    Ok(())
                }
            });
            match saved {
                Ok(()) => return false,
                Err(err) => e.error = err,
            }
        }
        !(closed || answer == Some(0))
    }

    fn tool_fields(&mut self, f: &mut Form, cx: &Cx, id: Id, e: &mut ToolEditor, libraries: &[(String, String)], program_copy: bool) {
        let tool = &mut e.tool;
        let num = |f: &mut Form, label: &str, unit: &str, value: f64, decimals: i32, enabled: bool, key: &str| -> Option<f64> {
            let r = f.row_unit(label, None, (!unit.is_empty()).then_some(unit));
            forms::num_input(f.ui, cx, r, id.with(("num", key)), value, decimals, false, "", enabled)
        };
        match e.tab {
            0 => {
                if !program_copy {
                    let r = f.row(tr("Libreria"), None);
                    let names: Vec<String> = libraries.iter().map(|l| tr(&l.1).to_owned()).collect();
                    let cur = libraries.iter().position(|l| l.0 == tool.library_id).unwrap_or(0);
                    if let Some(i) = self.select(f.ui, cx, r, id.with("lib"), &names, cur, true) { tool.library_id = libraries[i].0.clone(); }
                }
                let r = f.row(tr("Nome"), None);
                forms::text_input(f.ui, cx, r, id.with("name"), &mut tool.name, "", true);
                if let Some(v) = num(f, if program_copy { tr("Numero (dal programma)") } else { tr("Numero utensile") }, "", tool.tool_number as f64, 0, !program_copy, "num") { tool.tool_number = js::round(v) as i64; }
                let r = f.row(tr("Tipo"), None);
                let types: Vec<String> = tool_types().map(|t| tr(t.1).to_owned()).collect();
                let cur = tool_types().position(|t| t.0 == tool.kind).unwrap_or(0);
                if let Some(i) = self.select(f.ui, cx, r, id.with("type"), &types, cur, true) && let Some(&(k, _)) = tool_types().nth(i) { set_type(tool, k); }
                if let Some(i) = tool.insert.as_mut() {
                    // Tornio: l'inserto e lo stelo; diametro, tagliente e sporgenza li ricava la validazione dall'inserto.
                    let kind = tool.kind.as_str();
                    let (turn, boring) = (matches!(kind, "turning" | "boring"), kind == "boring" || i.internal);
                    if !turn {
                        let r = f.row(tr("Lavorazione"), None);
                        if let Some(k) = self.select(f.ui, cx, r, id.with("side"), &[tr("Esterna").into(), tr("Interna").into()], usize::from(i.internal), true) { i.internal = k == 1; }
                    }
                    if turn {
                        let r = f.row(tr("Forma inserto"), None);
                        let names: Vec<String> = INSERT_SHAPES.iter().map(|s| tr(s.1).to_owned()).collect();
                        let cur = INSERT_SHAPES.iter().position(|s| s.0 == i.shape).unwrap_or(0);
                        if let Some(k) = self.select(f.ui, cx, r, id.with("shape"), &names, cur, true) { set_shape(i, INSERT_SHAPES[k].0); }
                        if let Some(v) = num(f, if i.shape == "R" { tr("Diametro inserto") } else { tr("Lunghezza tagliente") }, "mm", i.edge, 4, true, "edge") { i.edge = v; }
                    }
                    if kind == "grooving" && let Some(v) = num(f, tr("Larghezza"), "mm", i.width, 4, true, "width") { i.width = v; }
                    if kind == "grooving" && let Some(v) = num(f, tr("Profondità della lama"), "mm", i.edge, 4, true, "edge") { i.edge = v; }
                    if i.shape != "R" && let Some(v) = num(f, tr("Raggio di punta"), "mm", i.nose_radius, 4, true, "nose") { i.nose_radius = v; }
                    if turn && i.shape != "R" && let Some(v) = num(f, tr("Angolo di registrazione κr"), "°", i.lead, 4, true, "lead") { i.lead = v; }
                    if let Some(v) = num(f, if boring { tr("Diametro barra") } else { tr("Sezione stelo") }, "mm", tool.shank_diameter, 4, true, "shank") { tool.shank_diameter = v; }
                    if let Some(v) = num(f, if boring { tr("Lunghezza barra") } else { tr("Lunghezza stelo") }, "mm", tool.overall_length, 4, true, "oal") { tool.overall_length = v; }
                } else {
                let lollipop = tool.kind == "lollipop";
                if let Some(v) = num(f, tr("Diametro"), "mm", tool.diameter, 4, true, "dia") {
                    tool.diameter = v;
                    if tool.kind == "ball-mill" || lollipop { tool.corner_radius = v / 2.0; }
                    if lollipop { tool.cutting_length = v; }
                }
                if tool.kind == "drill" || tool.kind == "chamfer-mill" {
                    if let Some(v) = num(f, tr("Angolo punta"), "°", tool.tip_angle.unwrap_or(f64::NAN), 4, true, "tip") { tool.tip_angle = Some(v); }
                }
                if (tool.kind == "bull-nose" || tool.kind == "t-slot") && let Some(v) = num(f, tr("Raggio angolo"), "mm", tool.corner_radius, 4, true, "cr") { tool.corner_radius = v; }
                let undercut = is_undercut(&tool.kind);
                if undercut && let Some(v) = num(f, tr("Diametro collo"), "mm", tool.neck_diameter.unwrap_or(f64::NAN), 4, true, "neck") { tool.neck_diameter = Some(v); }
                if let Some(v) = num(f, tr("Diametro gambo"), "mm", tool.shank_diameter, 4, true, "shank") { tool.shank_diameter = v; }
                // Lollipop: la testa è la sfera, lunga quanto il diametro.
                let cut_label = if tool.kind == "t-slot" { tr("Spessore testa") } else { tr("Lunghezza tagliente") };
                if let Some(v) = num(f, cut_label, "mm", tool.cutting_length, 4, !lollipop, "cut") { tool.cutting_length = v; }
                if let Some(v) = num(f, if undercut { tr("Sbraccio (punta–gambo)") } else { tr("Lunghezza spalla") }, "mm", tool.shoulder_length, 4, true, "shoulder") { tool.shoulder_length = v; }
                if let Some(v) = num(f, tr("Lunghezza totale"), "mm", tool.overall_length, 4, true, "oal") { tool.overall_length = v; }
                if let Some(v) = num(f, tr("Numero taglienti"), "", tool.flutes as f64, 0, true, "flutes") { tool.flutes = js::round(v) as i64; }
                }
                for (label, key, value, ph) in [(tr("Fornitore"), "vendor", &mut tool.vendor, ""), (tr("ID prodotto"), "pid", &mut tool.product_id, ""), (tr("Collegamento prodotto"), "url", &mut tool.product_url, "https://…"), (tr("Descrizione"), "desc", &mut tool.description, "")] {
                    let r = f.row(label, None);
                    forms::text_input(f.ui, cx, r, id.with(key), value, ph, true);
                }
            }
            1 if tool.insert.is_some() => {
                f.note(tr("Sul tornio l’utensile si monta su una stazione della torretta: portautensile e posizione della punta vengono dalla macchina."));
            }
            1 => {
                let r = f.row(tr("Portautensile"), None);
                let names: Vec<String> = BASE_HOLDERS.iter().map(|h| tr(&h.name).to_owned()).collect();
                let cur = BASE_HOLDERS.iter().position(|h| h.id == tool.holder_id).unwrap_or(0);
                if let Some(i) = self.select(f.ui, cx, r, id.with("holder"), &names, cur, true) { tool.holder_id = BASE_HOLDERS[i].id.clone(); }
                if let Some(v) = num(f, tr("Sporgenza"), "mm", tool.stickout, 4, true, "stick") { tool.stickout = v; }
                f.note(tr("Sporgenza: distanza tra punta e naso del portautensile. Usata nella simulazione per verificare gambo e portautensile contro grezzo e staffaggio."));
                let h = holder_by_id(Some(&tool.holder_id));
                if !h.segments.is_empty() {
                    let mut rows = vec![(tr("Tipo").to_owned(), HOLDER_TYPES.iter().find(|x| x.0 == h.kind).map_or("", |x| tr(x.1)).to_owned())];
                    rows.extend(h.segments.iter().enumerate().map(|(i, s)| (trf!("Tratto {}", i + 1), format!("Ø{} → Ø{} · h {} mm", n(s.d1, 3), n(s.d2, 3), n(s.h, 3)))));
                    props(f, &rows);
                }
                f.note(tr("Portautensili schematici di base. Nell’app definitiva: libreria portautensili con profili reali."));
            }
            _ => {
                e.preset = e.preset.min(tool.presets.len().saturating_sub(1));
                // `.te-presets`: scelta del preset e due bottoni.
                f.y += 6.0;
                let (w_add, w_del) = (forms::button_width(f.ui, tr("Aggiungi preset"), false), forms::button_width(f.ui, tr("Elimina"), false));
                let sel = Rect::from_min_max(pos2(f.left + 2.0, f.y + 1.0), pos2(f.right - 2.0 - w_add - w_del - 12.0, f.y + 27.0));
                let names: Vec<String> = tool.presets.iter().map(|p| tr(&p.name).to_owned()).collect();
                if let Some(i) = self.select(f.ui, cx, sel, id.with("preset"), &names, e.preset, true) { e.preset = i; }
                let add = Rect::from_min_size(pos2(sel.right() + 6.0, f.y), vec2(w_add, 28.0));
                if forms::button(f.ui, cx, add, id.with("add-preset"), None, tr("Aggiungi preset"), Btn::Plain, tool.presets.len() < 50).clicked() {
                    let p = tm_nc::tools::CutPreset { id: js::uid(), name: trf!("Preset {}", tool.presets.len() + 1), ..tool.presets[e.preset].clone() };
                    tool.presets.push(p);
                    e.preset = tool.presets.len() - 1;
                }
                let del = Rect::from_min_size(pos2(add.right() + 6.0, f.y), vec2(w_del, 28.0));
                if forms::button(f.ui, cx, del, id.with("del-preset"), None, tr("Elimina"), Btn::Plain, tool.presets.len() > 1).clicked() {
                    tool.presets.remove(e.preset);
                    e.preset = 0;
                }
                f.y += 28.0 + 8.0;
                f.end_rows();
                let (dia, flutes, lathe) = (tool.diameter, tool.flutes as f64, tool.insert.is_some());
                let preset = &mut tool.presets[e.preset];
                let r = f.row(tr("Nome preset"), None);
                forms::text_input(f.ui, cx, r, id.with(("pname", e.preset)), &mut preset.name, "", true);
                let field = |f: &mut Form, label: &str, unit: &str, value: &mut f64, key: &str| {
                    let r = f.row_unit(label, None, Some(unit));
                    if let Some(v) = forms::num_input(f.ui, cx, r, id.with(("p", key, e.preset)), *value, 6, false, "", true) { *value = v; }
                };
                let optional = |f: &mut Form, label: &str, unit: &str, value: &mut Option<f64>, key: &str, ph: &str| {
                    let r = f.row_unit(label, None, Some(unit));
                    if let Some(v) = forms::num_input(f.ui, cx, r, id.with(("p", key, e.preset)), value.unwrap_or(f64::NAN), 6, true, ph, true) { *value = (!v.is_nan()).then_some(v); }
                };
                field(f, tr("Mandrino"), tr("giri/min"), &mut preset.spindle, "spindle");
                let ph = js::fmt(preset.spindle);
                optional(f, tr("Mandrino in rampa"), tr("giri/min"), &mut preset.ramp_spindle, "rs", &ph);
                field(f, tr("Avanzamento"), "mm/min", &mut preset.feed, "feed");
                optional(f, tr("Svincolo in entrata"), "mm/min", &mut preset.lead_in_feed, "li", "");
                optional(f, tr("Svincolo in uscita"), "mm/min", &mut preset.lead_out_feed, "lo", "");
                optional(f, tr("Transizione"), "mm/min", &mut preset.transition_feed, "tr", "");
                optional(f, tr("Rampa"), "mm/min", &mut preset.ramp_feed, "rf", "");
                field(f, tr("Affondamento"), "mm/min", &mut preset.plunge_feed, "plunge");
                let r = f.row(tr("Refrigerante"), None);
                let names: Vec<String> = COOLANTS.iter().map(|c| tr(c.1).to_owned()).collect();
                let cur = COOLANTS.iter().position(|c| c.0 == preset.coolant).unwrap_or(0);
                if let Some(i) = self.select(f.ui, cx, r, id.with("coolant"), &names, cur, true) { preset.coolant = COOLANTS[i].0.into(); }
                let m = cutting_metrics(dia, flutes, preset.spindle, preset.feed);
                f.note(&if lathe { trf!("Avanzamento per giro: {} mm · la velocità di taglio dipende dal diametro del pezzo.", n(m.feed_per_tooth, 4)) } else {
                    trf!("Velocità superficie: {} m/min · avanzamento per dente: {} mm.", n(m.surface_speed, 2), n(m.feed_per_tooth, 4))
                });
                f.note(if program_copy { tr("Le modifiche riguardano solo l’utensile di questo programma.") } else { tr("I preset sono dati della libreria; verifica i valori in base a utensile e materiale.") });
            }
        }
    }
}

pub fn dash(s: &str) -> String { if s.is_empty() { "—".into() } else { s.into() } }

/// `setType`: raggio d'angolo e angolo di punta coerenti con il tipo; per le frese per sottosquadri anche testa e collo.
fn set_type(tool: &mut Tool, kind: &str) {
    if is_lathe_tool(kind) {
        // Inserto e stelo di partenza dal riconoscitore dei commenti; fra esterno e interno l'inserto resta.
        let keyword = match kind { "boring" => "BARENO", "grooving" => "GOLA", "threading" => "FILETTO", _ => "" };
        let d = lathe_tool_from_comment(&describe_tool(1.0, keyword)).expect("utensile da tornio");
        let turn = |k: &str| k == "turning" || k == "boring";
        if tool.insert.is_none() { (tool.shank_diameter, tool.overall_length, tool.flutes) = (d.shank_diameter, d.overall_length, 1); }
        if !(tool.insert.is_some() && turn(&tool.kind) && turn(kind)) { tool.insert = d.insert; }
        (tool.corner_radius, tool.neck_diameter, tool.holder_id) = (0.0, None, "none".into());
        tool.kind = kind.into();
        return;
    }
    if let Some(i) = tool.insert.take() {
        // Da tornio a fresa: il tagliente diventa il diametro e torna un portautensile da fresa.
        tool.diameter = i.edge;
        tool.holder_id = default_holder_for(kind, tool.shank_diameter).into();
    }
    let d = tool.diameter;
    match kind {
        "lollipop" => tool.cutting_length = d,
        "t-slot" if !is_undercut(&tool.kind) => tool.cutting_length = (d / 4.0).max(1.0),
        _ => {}
    }
    tool.shoulder_length = tool.shoulder_length.max(tool.cutting_length);
    tool.neck_diameter = is_undercut(kind).then(|| tool.neck_diameter.unwrap_or(d * if kind == "t-slot" { 0.5 } else { 0.6 }));
    tool.corner_radius = match kind {
        "ball-mill" | "lollipop" => tool.diameter / 2.0,
        "t-slot" => tool.corner_radius.min(tool.cutting_length / 2.0),
        "bull-nose" => (if tool.corner_radius != 0.0 { tool.corner_radius } else { tool.diameter * 0.1 }).min(tool.diameter / 2.0),
        _ => 0.0,
    };
    tool.tip_angle = match kind {
        "drill" => Some(tool.tip_angle.unwrap_or(118.0)),
        "chamfer-mill" => Some(tool.tip_angle.unwrap_or(90.0)),
        _ => None,
    };
    tool.kind = kind.into();
}

/// Forma dell'inserto con una registrazione ancora valida per il suo angolo; il tondo non ne ha, e la lascia com'è.
fn set_shape(i: &mut tm_nc::lathe_tools::Insert, shape: &str) {
    i.shape = shape.into();
    if shape != "R" { i.lead = i.lead.min(180.0 - insert_angle(shape)); }
}

/// Vero solo al primo fotogramma in cui la finestra `id` è aperta (per l'`autoFocus`).
fn ui_first_frame(ui: &Ui, id: Id) -> bool {
    let key = id.with("opened");
    let first = ui.ctx().data(|d| d.get_temp::<bool>(key)).is_none();
    ui.ctx().data_mut(|d| d.insert_temp(key, true));
    first
}

enum ToolsAct {
    LibraryName(Option<String>),
    Export(ToolLibrary),
    Confirm(Then, &'static str, String, &'static str),
    Menu(Menu),
    Edit(Tool, String, Target),
    EditProgram,
    EditLib,
    Copy,
    Reset(usize, f64),
    Assign,
    Double,
}

pub enum Target { Library, Program(usize, f64) }

/// Forme ISO degli inserti da tornitura, nell'ordine del menu.
const INSERT_SHAPES: [(&str, &str); 7] = [
    ("C", tk!("C · rombo 80°")), ("D", tk!("D · rombo 55°")), ("V", tk!("V · rombo 35°")), ("T", tk!("T · triangolo 60°")), ("W", tk!("W · trigono 80°")), ("S", tk!("S · quadrato 90°")), ("R", tk!("R · tondo")),
];

pub struct ToolEditor { tool: Tool, title: String, target: Target, tab: usize, preset: usize, error: String, preview: ToolPreview }

impl ToolEditor {
    pub fn new(mut tool: Tool, title: String, target: Target) -> ToolEditor {
        if tool.tip_angle.is_none() && (tool.kind == "drill" || tool.kind == "chamfer-mill") {
            tool.tip_angle = Some(if tool.kind == "drill" { 118.0 } else { 90.0 });
        }
        ToolEditor { tool, title, target, tab: 0, preset: 0, error: String::new(), preview: ToolPreview::new(2) }
    }
}

pub struct LibraryName { pub lib: Option<String>, pub name: String, pub error: String }

pub fn file_name(path: &std::path::Path) -> String { path.file_name().map_or_else(String::new, |n| n.to_string_lossy().into_owned()) }

/// `readText`: solo file, al massimo 80 MB, UTF-8 con sostituzione dei caratteri non validi.
pub fn read_text(path: &std::path::Path) -> Result<String, String> {
    let m = std::fs::metadata(path).map_err(|e| e.to_string())?;
    if !m.is_file() { return Err(tr("Non è un file").into()); }
    if m.len() > 80 * 1024 * 1024 { return Err(tr("File troppo grande (massimo 80 MB)").into()); }
    std::fs::read(path).map(|b| String::from_utf8_lossy(&b).into_owned()).map_err(|e| e.to_string())
}

/// `writeText`: file temporaneo accanto e rinomina, così un errore non lascia un file a metà.
pub fn write_atomic(path: &std::path::Path, text: &str) -> Result<(), String> {
    let temp = path.with_extension(format!("{}.tmp", std::process::id()));
    std::fs::write(&temp, text).and_then(|()| std::fs::rename(&temp, path)).map_err(|e| e.to_string())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn natural_order_like_locale_compare_numeric() {
        let mut v = vec!["Fresa 10", "fresa 2", "Fresa 1", "Alesatore", "fresa 02b"];
        v.sort_by(|a, b| natural_cmp(a, b));
        assert_eq!(v, ["Alesatore", "Fresa 1", "fresa 2", "fresa 02b", "Fresa 10"]);
    }

    #[test]
    fn set_type_keeps_radius_and_tip_consistent() {
        let mut t = validate_tool(&new_tool("my-tools", 1.0, None, None)).unwrap();
        t.diameter = 10.0;
        set_type(&mut t, "ball-mill");
        assert_eq!((t.corner_radius, t.tip_angle), (5.0, None));
        set_type(&mut t, "drill");
        assert_eq!((t.corner_radius, t.tip_angle), (0.0, Some(118.0)));
        set_type(&mut t, "bull-nose");
        assert_eq!((t.corner_radius, t.tip_angle), (1.0, None));
        set_type(&mut t, "lollipop");
        assert_eq!((t.corner_radius, t.cutting_length, t.neck_diameter), (5.0, 10.0, Some(6.0)));
        set_type(&mut t, "end-mill");
        assert_eq!((t.corner_radius, t.neck_diameter), (0.0, None));
        set_type(&mut t, "t-slot");
        assert_eq!((t.cutting_length, t.neck_diameter), (2.5, Some(5.0)));
        t.overall_length = t.overall_length.max(t.shoulder_length + 10.0);
        assert!(validate_tool(&serde_json::to_value(&t).unwrap()).is_ok());
        // Tornio: inserto e stelo di partenza, poi l'inserto passa da esterno a interno e sparisce tornando a una fresa.
        let valid = |t: &Tool| validate_tool(&serde_json::to_value(t).unwrap());
        set_type(&mut t, "turning");
        assert_eq!((t.insert.as_ref().map(|i| i.shape.as_str()), t.holder_id.as_str(), t.shank_diameter), (Some("C"), "none", 20.0));
        let lathe = valid(&t).unwrap();
        assert_eq!((lathe.diameter, lathe.tip_angle, lathe.flutes), (12.0, Some(80.0), 1));
        t.insert.as_mut().unwrap().shape = "D".into();
        set_type(&mut t, "boring");
        assert_eq!(t.insert.as_ref().unwrap().shape, "D");
        // Passando dal tondo la registrazione resta; tornando a un rombo si adatta al suo angolo.
        let i = t.insert.as_mut().unwrap();
        for (shape, lead) in [("R", 95.0), ("C", 95.0), ("V", 95.0), ("S", 90.0)] { set_shape(i, shape); assert_eq!(i.lead, lead, "{shape}"); }
        set_type(&mut t, "grooving");
        assert_eq!(valid(&t).unwrap().insert.unwrap().width, 3.0);
        set_type(&mut t, "end-mill");
        assert_eq!((t.insert.is_none(), t.diameter, t.holder_id.as_str()), (true, 20.0, "er32-sk40"));
    }
}
