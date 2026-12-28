//! I mattoni dell'interfaccia di ToolMotion in egui: caratteri, icone e i controlli di app.css
//! (icon-btn, tb-btn, pane-btn, segmented, switch, group/row, field). Le misure sono quelle del CSS
//! in punti (1 px CSS = 1 punto egui).

use std::cell::RefCell;
use std::collections::HashMap;

use egui::epaint::text::VariationCoords;
use egui::{Align2, Color32, CornerRadius, FontData, FontDefinitions, FontFamily, FontId, FontTweak, Painter, Pos2, Rect, Response, Sense, Shadow, Stroke, Ui, pos2, vec2};

use crate::theme::Pal;

// ---------- Caratteri ----------

/// I pesi usati dal CSS (400, 500, 600) e il grassetto dell'editor (700).
const WEIGHTS: [u16; 4] = [400, 500, 600, 700];

/// I caratteri dello stack CSS presi dal sistema, che non si possono ridistribuire: SF Pro e SF Mono su macOS (un font
/// variabile, tre pesi), Segoe UI e Cascadia Code o Consolas su Windows, DejaVu su Linux. Senza file, quelli di egui.
/// `chinese`: anche i caratteri cinesi del sistema in coda, per i segni che gli altri non hanno (da 10 a 50 MB in memoria:
/// solo quando servono).
pub fn install_fonts(ctx: &egui::Context, chinese: bool) {
    let mut defs = FontDefinitions::default();
    let cjk = if chinese { chinese_fonts().into_iter().find_map(|(path, index)| std::fs::read(path).ok().map(|b| (b, index))) } else { None };
    let has_cjk = cjk.is_some();
    if let Some((bytes, index)) = cjk {
        let mut data = FontData::from_owned(bytes);
        data.index = index;
        defs.font_data.insert("cjk".into(), data.into());
    }
    let fallback = defs.families.get(&FontFamily::Proportional).cloned().unwrap_or_default();
    let mono_fallback = defs.families.get(&FontFamily::Monospace).cloned().unwrap_or_default();
    let mut files: std::collections::HashMap<String, Option<std::sync::Arc<Vec<u8>>>> = std::collections::HashMap::new();
    for (prefix, fall) in [("ui", &fallback), ("mono", &mono_fallback)] {
        for w in WEIGHTS {
            let name = format!("{prefix}{w}");
            let mut list = Vec::new();
            let found = font_files(prefix, w).into_iter().find_map(|(path, variable)| {
                files.entry(path.clone()).or_insert_with(|| std::fs::read(&path).ok().map(std::sync::Arc::new)).clone().map(|b| (b, variable))
            });
            if let Some((bytes, variable)) = found {
                let blob: egui::epaint::text::Blob = bytes;
                let mut data = FontData::from_blob(blob, 0);
                // SF Pro: dimensione ottica 17 (la «Text» che macOS usa sotto i 20 punti), non 28 (Display).
                let coords = match (variable, prefix) {
                    (false, _) => VariationCoords::default(),
                    (true, "ui") => VariationCoords::new([(b"wght", f32::from(w)), (b"opsz", 17.0)]),
                    (true, _) => VariationCoords::new([(b"wght", f32::from(w))]),
                };
                data.tweak = FontTweak { coords, ..Default::default() };
                defs.font_data.insert(name.clone(), data.into());
                list.push(name.clone());
            }
            list.extend(fall.iter().cloned());
            if has_cjk { list.push("cjk".into()); }
            defs.families.insert(FontFamily::Name(name.into()), list);
        }
    }
    // Anche i testi senza un carattere scelto, come i segnaposto dei campi.
    if has_cjk {
        for f in [FontFamily::Proportional, FontFamily::Monospace] { defs.families.entry(f).or_default().push("cjk".into()); }
        let down = baseline_gap(&defs);
        if let Some(data) = defs.font_data.get_mut("cjk") { std::sync::Arc::make_mut(data).tweak.y_offset_factor = down; }
    }
    ctx.set_fonts(defs);
}

/// Di quanto i segni cinesi stanno più in alto di quelli latini, in frazioni della misura: egui centra le righe dei due
/// caratteri, e quelle cinesi hanno spesso molto spazio sotto.
fn baseline_gap(defs: &FontDefinitions) -> f32 {
    let mut fonts = egui::epaint::text::Fonts::new(Default::default(), defs.clone());
    let galley = fonts.with_pixels_per_point(1.0).layout_no_wrap("A中".into(), font(100.0, 400), Color32::BLACK);
    let base: Vec<f32> = galley.rows.iter().flat_map(|r| &r.glyphs).map(|g| g.font_face_ascent - g.font_face_height / 2.0).collect();
    if let [latin, chinese] = base[..] { (latin - chinese) / 100.0 } else { 0.0 }
}

/// Caratteri cinesi semplificati di ogni sistema, con il numero del carattere nella raccolta.
fn chinese_fonts() -> Vec<(String, u32)> {
    if cfg!(target_os = "macos") {
        return ["Hiragino Sans GB.ttc", "STHeiti Medium.ttc"].iter().map(|f| (format!("/System/Library/Fonts/{f}"), 0)).collect();
    }
    if cfg!(windows) {
        return ["msyh.ttc", "simhei.ttf", "simsun.ttc"].iter().map(|f| (windows_fonts() + f, 0)).collect();
    }
    // Nelle raccolte Noto CJK il terzo carattere è il cinese semplificato.
    let mut all: Vec<(String, u32)> = ["/usr/share/fonts/opentype/noto/", "/usr/share/fonts/noto-cjk/", "/usr/share/fonts/google-noto-cjk/", "/usr/share/fonts/google-noto-sans-cjk-fonts/"]
        .iter().map(|d| (format!("{d}NotoSansCJK-Regular.ttc"), 2)).collect();
    all.extend(["/usr/share/fonts/truetype/wqy/wqy-microhei.ttc", "/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc", "/usr/share/fonts/truetype/droid/DroidSansFallbackFull.ttf"].map(|f| (f.into(), 0)));
    all
}

fn windows_fonts() -> String { std::env::var("WINDIR").unwrap_or_else(|_| r"C:\Windows".into()) + r"\Fonts\" }

/// Finestra come su macOS (barra dei menu di sistema, semafori nella barra dell'app) o come su Windows e Linux (barra del
/// titolo del sistema e menu nella finestra). `TM_CHROME=windows` per vedere la seconda su un Mac.
pub fn mac_style() -> bool {
    static MAC: std::sync::LazyLock<bool> = std::sync::LazyLock::new(|| cfg!(target_os = "macos") && std::env::var_os("TM_CHROME").is_none());
    *MAC
}
/// I tasti di un comando come li scrive questo sistema (`menu_bar::keys_label`).
pub fn keys_label(accelerator: &str) -> String { crate::menu_bar::keys_label(accelerator, mac_style()) }

/// File candidati per famiglia e peso, nell'ordine dello stack CSS: (percorso, font variabile con l'asse `wght`). I file
/// statici seguono la scelta del browser: 500 prende il regolare, 600 il semigrassetto.
fn font_files(prefix: &str, w: u16) -> Vec<(String, bool)> {
    if cfg!(target_os = "macos") {
        return vec![(if prefix == "ui" { "/System/Library/Fonts/SFNS.ttf" } else { "/System/Library/Fonts/SFNSMono.ttf" }.into(), true)];
    }
    if cfg!(windows) {
        let dir = windows_fonts();
        let files: &[(&str, bool)] = match (prefix, w) {
            ("ui", 400 | 500) => &[("segoeui.ttf", false)],
            ("ui", 600) => &[("seguisb.ttf", false)],
            ("ui", _) => &[("segoeuib.ttf", false)],
            (_, 700) => &[("CascadiaCode.ttf", true), ("consolab.ttf", false)],
            _ => &[("CascadiaCode.ttf", true), ("consola.ttf", false)],
        };
        return files.iter().map(|(f, v)| (format!("{dir}{f}"), *v)).collect();
    }
    let bold = w >= 600;
    // Ubuntu e Noto Sans, se ci sono, sono più vicini al disegno dell'app; DejaVu c'è quasi ovunque.
    let mut all: Vec<(String, bool)> = if prefix == "ui" { vec![("/usr/share/fonts/truetype/ubuntu/Ubuntu[wdth,wght].ttf".into(), true)] } else { vec![] };
    let noto = match (prefix, bold) { ("ui", false) => "NotoSans-Regular.ttf", ("ui", true) => "NotoSans-Bold.ttf", (_, false) => "NotoSansMono-Regular.ttf", (_, true) => "NotoSansMono-Bold.ttf" };
    all.extend(["/usr/share/fonts/truetype/noto/", "/usr/share/fonts/noto/", "/usr/share/fonts/google-noto/"].map(|d| (format!("{d}{noto}"), false)));
    let name = match (prefix, bold) { ("ui", false) => "DejaVuSans.ttf", ("ui", true) => "DejaVuSans-Bold.ttf", (_, false) => "DejaVuSansMono.ttf", (_, true) => "DejaVuSansMono-Bold.ttf" };
    all.extend(["/usr/share/fonts/truetype/dejavu/", "/usr/share/fonts/dejavu/", "/usr/share/fonts/TTF/", "/usr/share/fonts/dejavu-sans-fonts/", "/usr/share/fonts/dejavu-sans-mono-fonts/"]
        .map(|d| (format!("{d}{name}"), false)));
    all
}

/// SF Pro a `size` punti, peso 400, 500 o 600.
pub fn font(size: f32, weight: u16) -> FontId {
    FontId::new(size, FontFamily::Name(format!("ui{weight}").into()))
}

/// SF Mono a `size` punti.
pub fn mono(size: f32, weight: u16) -> FontId {
    FontId::new(size, FontFamily::Name(format!("mono{weight}").into()))
}

// ---------- Icone ----------

/// Le icone di ToolMotion (tratto bianco), rasterizzate alla dimensione in pixel che servono e
/// tinte al disegno.
pub struct Icons {
    trees: HashMap<&'static str, resvg::usvg::Tree>,
    textures: RefCell<HashMap<(&'static str, u32), egui::TextureHandle>>,
}

impl Icons {
    pub fn new() -> Icons {
        let opt = resvg::usvg::Options::default();
        let trees = crate::icon_data::ICONS
            .iter()
            .filter_map(|(name, svg)| resvg::usvg::Tree::from_str(svg, &opt).ok().map(|t| (*name, t)))
            .collect();
        Icons { trees, textures: RefCell::new(HashMap::new()) }
    }

    /// L'icona `name` di lato `size` punti, centrata in `center`, nel colore `color`.
    pub fn paint(&self, painter: &Painter, name: &'static str, center: Pos2, size: f32, color: Color32) {
        let Some(tree) = self.trees.get(name) else { return };
        let ppp = painter.ctx().pixels_per_point();
        let px = (size * ppp).round().max(1.0) as u32;
        let mut textures = self.textures.borrow_mut();
        let tex = textures.entry((name, px)).or_insert_with(|| {
            let mut pixmap = resvg::tiny_skia::Pixmap::new(px, px).unwrap_or_else(|| resvg::tiny_skia::Pixmap::new(1, 1).expect("1×1"));
            let s = px as f32 / tree.size().width();
            resvg::render(tree, resvg::tiny_skia::Transform::from_scale(s, s), &mut pixmap.as_mut());
            let image = egui::ColorImage::from_rgba_premultiplied([px as usize, px as usize], pixmap.data());
            painter.ctx().load_texture(format!("icon-{name}-{px}"), image, egui::TextureOptions::LINEAR)
        });
        let rect = Rect::from_center_size(center, vec2(size, size));
        painter.image(tex.id(), rect, Rect::from_min_max(pos2(0.0, 0.0), pos2(1.0, 1.0)), color);
    }
}

// ---------- Disegno ----------

/// Quello che ogni controllo deve sapere: i colori e le icone.
pub struct Cx<'a> {
    pub pal: &'a Pal,
    pub icons: &'a Icons,
}

pub fn text_width(painter: &Painter, text: &str, font: FontId) -> f32 {
    painter.layout_no_wrap(text.to_owned(), font, Color32::WHITE).size().x
}

/// Testo a una riga, tagliato con «…» se supera `max` punti (`text-overflow: ellipsis`).
pub fn text_clip(painter: &Painter, pos: Pos2, align: Align2, text: &str, font: FontId, color: Color32, max: f32) -> Rect {
    if text_width(painter, text, font.clone()) <= max {
        return painter.text(pos, align, text, font, color);
    }
    // Un carattere è più largo di un punto: oltre `max` caratteri non serve misurare.
    let mut cut: String = text.chars().take(max as usize).collect();
    while !cut.is_empty() && text_width(painter, &format!("{cut}..."), font.clone()) > max {
        cut.pop();
    }
    painter.text(pos, align, format!("{}...", cut.trim_end()), font, color)
}

/// Testo che va a capo entro `width`, con interlinea `line` (in multipli della dimensione).
/// Altezza di `text_wrap` senza disegnare.
pub fn text_height(painter: &Painter, text: &str, font: FontId, width: f32, line: f32) -> f32 {
    let mut job = egui::text::LayoutJob::single_section(text.to_owned(), egui::TextFormat { font_id: font.clone(), line_height: Some(font.size * line), ..Default::default() });
    job.wrap.max_width = width;
    painter.ctx().fonts_mut(|f| f.layout_job(job)).size().y
}

pub fn text_wrap(painter: &Painter, pos: Pos2, text: &str, font: FontId, color: Color32, width: f32, line: f32) -> f32 {
    let mut job = egui::text::LayoutJob::single_section(text.to_owned(), egui::TextFormat { font_id: font.clone(), color, line_height: Some(font.size * line), ..Default::default() });
    job.wrap.max_width = width;
    let galley = painter.ctx().fonts_mut(|f| f.layout_job(job));
    let h = galley.size().y;
    painter.galley(pos, galley, color);
    h
}

/// Ombra di un pannello in vetro (`--shadow-float`).
pub fn float_shadow(painter: &Painter, pal: &Pal, rect: Rect, radius: f32) {
    let r = CornerRadius::same(radius as u8);
    painter.add(Shadow { offset: [0, 8], blur: 28, spread: 0, color: pal.shadow }.as_shape(rect, r));
    painter.add(Shadow { offset: [0, 1], blur: 3, spread: 0, color: pal.shadow.gamma_multiply(0.7) }.as_shape(rect, r));
}

/// `.glass`: fondo traslucido, bordo da mezzo punto, ombra.
pub fn glass(painter: &Painter, pal: &Pal, rect: Rect, radius: f32) {
    float_shadow(painter, pal, rect, radius);
    // shortcut: niente sfocatura di quello che c'è dietro (backdrop-filter); il vetro è al 72%.
    painter.rect(rect, radius, pal.glass, Stroke::new(0.5, pal.glass_border), egui::StrokeKind::Inside);
}

fn hit(ui: &Ui, rect: Rect, id: &str) -> Response {
    ui.interact(rect, ui.scope_id().with(id), Sense::click())
}

/// `.icon-btn` (32×28, icona 18) o `.icon-btn.small` (28×26, icona 17).
pub fn icon_btn(ui: &Ui, cx: &Cx, rect: Rect, id: &str, icon: &'static str, on: bool, enabled: bool) -> Response {
    let r = hit(ui, rect, id);
    let p = ui.painter();
    let hot = enabled && r.hovered();
    if hot {
        p.rect_filled(rect, 7.0, if r.is_pointer_button_down_on() { cx.pal.fill_hover } else { cx.pal.fill });
    }
    let color = if on { cx.pal.accent } else if hot { cx.pal.text } else { cx.pal.text2 };
    let size = if rect.width() < 30.0 { 17.0 } else { 18.0 };
    cx.icons.paint(p, icon, rect.center(), size, if enabled { color } else { color.gamma_multiply(0.35) });
    r
}

/// `.tb-btn`: icona 17, testo 13/500, alto 28; restituisce la risposta e la larghezza.
pub fn tb_btn(ui: &Ui, cx: &Cx, left: Pos2, id: &str, icon: &'static str, label: &str) -> (Response, f32) {
    let p = ui.painter();
    let w = 8.0 + 17.0 + 6.0 + text_width(p, label, font(13.0, 500)) + 10.0;
    let rect = Rect::from_min_size(left, vec2(w, 28.0));
    let r = hit(ui, rect, id);
    if r.hovered() {
        p.rect_filled(rect, 7.0, cx.pal.fill);
    }
    cx.icons.paint(p, icon, pos2(rect.left() + 8.0 + 8.5, rect.center().y), 17.0, cx.pal.text2);
    p.text(pos2(rect.left() + 31.0, rect.center().y), Align2::LEFT_CENTER, label, font(13.0, 500), cx.pal.text);
    (r, w)
}

/// `.pane-btn`: icona 15, testo 12/500, alto 26, freccia facoltativa.
pub fn pane_btn(ui: &Ui, cx: &Cx, left: Pos2, id: &str, icon: &'static str, label: &str, chevron: bool) -> (Response, f32) {
    let p = ui.painter();
    // Senza etichetta (barra stretta, `@container code (max-width: 470px)`) resta solo l'icona.
    let compact = label.is_empty();
    let tw = text_width(p, label, font(12.0, 500));
    let w = if compact { 6.0 + 15.0 + 6.0 } else { 7.0 + 15.0 + 5.0 + tw + if chevron { 5.0 - 1.0 + 11.0 } else { 0.0 } + 8.0 };
    let rect = Rect::from_min_size(left, vec2(w, 26.0));
    let r = hit(ui, rect, id);
    if r.hovered() {
        p.rect_filled(rect, 7.0, cx.pal.fill);
    }
    let y = rect.center().y;
    if compact {
        cx.icons.paint(p, icon, rect.center(), 15.0, cx.pal.text2);
        return (r, w);
    }
    cx.icons.paint(p, icon, pos2(rect.left() + 7.0 + 7.5, y), 15.0, cx.pal.text2);
    p.text(pos2(rect.left() + 27.0, y), Align2::LEFT_CENTER, label, font(12.0, 500), cx.pal.text);
    if chevron {
        cx.icons.paint(p, "chevron-down", pos2(rect.left() + 27.0 + tw + 4.0 + 5.5, y), 11.0, cx.pal.text3);
    }
    (r, w)
}

pub enum Seg<'a> {
    Icon(&'static str),
    Text(&'a str),
}

/// `.segmented`: fondo `--fill`, raggio 8, 2 di margine; il bottone attivo è `--seg-on` con
/// ombra. Le voci si dividono `rect` in parti uguali. Restituisce la voce cliccata.
pub fn segmented(ui: &Ui, cx: &Cx, rect: Rect, id: &str, items: &[Seg], active: usize, text_size: f32) -> Option<usize> {
    let p = ui.painter();
    p.rect_filled(rect, 8.0, cx.pal.fill);
    let n = items.len() as f32;
    let inner = rect.shrink(2.0);
    let w = (inner.width() - 2.0 * (n - 1.0)) / n;
    let mut clicked = None;
    for (i, item) in items.iter().enumerate() {
        let b = Rect::from_min_size(pos2(inner.left() + i as f32 * (w + 2.0), inner.top()), vec2(w, inner.height()));
        let r = hit(ui, b, &format!("{id}-{i}"));
        let on = i == active;
        if on {
            p.add(Shadow { offset: [0, 1], blur: 2, spread: 0, color: cx.pal.seg_shadow }.as_shape(b, CornerRadius::same(6)));
            p.rect(b, 6.0, cx.pal.seg_on, Stroke::new(0.5, cx.pal.sep), egui::StrokeKind::Outside);
        }
        let color = if on || r.hovered() { cx.pal.text } else { cx.pal.text2 };
        match item {
            Seg::Icon(name) => cx.icons.paint(p, name, b.center(), 16.0, color),
            Seg::Text(label) => {
                text_clip(p, b.center(), Align2::CENTER_CENTER, label, font(text_size, 500), color, b.width() - 2.0);
            }
        }
        if r.clicked() {
            clicked = Some(i);
        }
    }
    clicked
}

/// `.switch`: 34×20, verde se acceso.
pub fn switch(ui: &Ui, cx: &Cx, rect: Rect, id: &str, on: &mut bool) -> bool {
    let clicked = hit(ui, rect, id).clicked();
    if clicked {
        *on = !*on;
    }
    let p = ui.painter();
    p.rect_filled(rect, 10.0, if *on { cx.pal.green } else { cx.pal.fill_hover });
    let c = pos2(rect.left() + 10.0 + if *on { 14.0 } else { 0.0 }, rect.center().y);
    p.add(Shadow { offset: [0, 1], blur: 3, spread: 0, color: Color32::from_black_alpha(64) }.as_shape(Rect::from_center_size(c, vec2(16.0, 16.0)), CornerRadius::same(8)));
    p.circle_filled(c, 8.0, Color32::WHITE);
    clicked
}

/// Il filo fra due righe di un gruppo (`box-shadow: inset 0 1px 0 var(--sep)`).
pub fn row_sep(painter: &Painter, pal: &Pal, left: f32, right: f32, y: f32) {
    painter.hline(left..=right, y + 0.5, Stroke::new(1.0, pal.sep));
}

/// Un menu a tendina chiuso come lo disegna Chromium su macOS: alto 26, testo 13, triangolo pieno.
pub fn select(ui: &Ui, cx: &Cx, rect: Rect, id: &str, value: &str) -> Response {
    let r = hit(ui, rect, id);
    let painter = ui.painter();
    painter.rect(rect, 6.0, cx.pal.bg_content, Stroke::new(1.0, cx.pal.sep_strong), egui::StrokeKind::Inside);
    painter.text(pos2(rect.left() + 8.0, rect.center().y), Align2::LEFT_CENTER, value, font(13.0, 400), cx.pal.text);
    let c = pos2(rect.right() - 13.0, rect.center().y + 0.5);
    let tri = vec![pos2(c.x - 4.5, c.y - 2.5), pos2(c.x + 4.5, c.y - 2.5), pos2(c.x, c.y + 2.5)];
    painter.add(egui::Shape::convex_polygon(tri, cx.pal.text2, Stroke::NONE));
    r
}

/// Campo numerico che comunica il valore solo a modifica conclusa (`NumCommit`): Invio o perdita del fuoco,
/// Esc annulla. Mostra il valore con virgola e al più tre decimali.
pub fn num_commit(ui: &mut Ui, cx: &Cx, rect: Rect, id: &str, value: f64, enabled: bool) -> Option<f64> {
    let pal = cx.pal;
    let show = crate::format::n(value, 3);
    if !enabled {
        ui.painter().text(pos2(rect.right() - 6.0, rect.center().y), Align2::RIGHT_CENTER, show, mono(11.5, 400), pal.text3);
        return None;
    }
    let key = ui.scope_id().with(("num", id));
    let mut text: String = ui.data_mut(|d| d.get_temp::<String>(key)).unwrap_or(show.clone());
    let p = ui.painter().clone();
    let te = egui::TextEdit::singleline(&mut text).id(key).frame(egui::Frame::NONE).font(mono(11.5, 400)).text_color(pal.text)
        .align(Align2::RIGHT_CENTER).margin(vec2(0.0, 0.0));
    // Il rientro di 6 è nel rettangolo: TextEdit non applica il margine a destra (come in `forms::num_input`).
    let r = ui.put(rect.shrink2(vec2(6.0, 0.0)), te);
    let ring = if r.has_focus() { Stroke::new(1.0, pal.accent) } else { Stroke::new(1.0, pal.sep_strong) };
    if r.has_focus() {
        p.rect_stroke(rect.expand(3.0), 9.0, Stroke::new(3.0, pal.accent_soft), egui::StrokeKind::Inside);
    }
    p.rect_stroke(rect, 6.0, ring, egui::StrokeKind::Inside);
    if r.gained_focus()
        && let Some(mut state) = egui::TextEdit::load_state(ui.ctx(), key)
    {
        state.cursor.set_char_range(Some(egui::text::CCursorRange::two(egui::text::CCursor::new(0), egui::text::CCursor::new(text.chars().count()))));
        state.store(ui.ctx(), key);
    }
    if r.has_focus() {
        ui.data_mut(|d| d.insert_temp(key, text.clone()));
        return None;
    }
    ui.data_mut(|d| d.remove::<String>(key));
    if r.lost_focus() && !ui.input(|i| i.key_pressed(egui::Key::Escape)) {
        let v = crate::format::parse_field(&text);
        // Contro il testo mostrato: uscire dal campo senza toccarlo non arrotonda il valore.
        if v.is_finite() && v != crate::format::parse_field(&show) { return Some(v); }
    }
    None
}

/// `.btn.btn-small`: bottone in rilievo alto 24.
pub fn small_btn(ui: &Ui, cx: &Cx, left: Pos2, id: &str, icon: Option<&'static str>, label: &str) -> (Response, f32) {
    let p = ui.painter();
    let w = 10.0 + icon.map_or(0.0, |_| 15.0 + 6.0) + text_width(p, label, font(12.0, 500)) + 10.0;
    let rect = Rect::from_min_size(left, vec2(w, 24.0));
    let r = hit(ui, rect, id);
    let hot = r.hovered();
    p.add(Shadow { offset: [0, 1], blur: 2, spread: 0, color: Color32::from_black_alpha(20) }.as_shape(rect, CornerRadius::same(7)));
    let bg = if hot { crate::theme::mix(cx.pal.bg_elevated, cx.pal.text, 0.92) } else { cx.pal.bg_elevated };
    p.rect(rect, 7.0, bg, Stroke::new(0.5, cx.pal.sep_strong), egui::StrokeKind::Outside);
    let mut x = rect.left() + 10.0;
    if let Some(icon) = icon {
        cx.icons.paint(p, icon, pos2(x + 7.5, rect.center().y), 15.0, cx.pal.text);
        x += 21.0;
    }
    p.text(pos2(x, rect.center().y), Align2::LEFT_CENTER, label, font(12.0, 500), cx.pal.text);
    (r, w)
}

#[cfg(test)]
mod tests {
    use egui::*;

    /// Nella finestra della libreria macchine il pannello a destra scorre con la rotella.
    #[test]
    fn modal_panel_scrolls() {
        let ctx = Context::default();
        let pal = crate::theme::light();
        let icons = crate::ui::Icons::new();
        let mut kin = crate::machine_view::Kinematics::new(9);
        let m = tm_nc::machines::BASE_MACHINES.iter().find(|m| m.kinematics == "table-ac").unwrap().clone();
        let mut tops = vec![];
        for frame in 0..8 {
            let mut input = RawInput { screen_rect: Some(Rect::from_min_size(Pos2::ZERO, vec2(1400.0, 900.0))), ..Default::default() };
            input.events.push(Event::PointerMoved(pos2(1100.0, 700.0)));
            if frame >= 3 { input.events.push(Event::MouseWheel { unit: MouseWheelUnit::Point, delta: vec2(0.0, -50.0), modifiers: Modifiers::NONE, phase: TouchPhase::Move, source: MouseWheelSource::Wheel }); }
            let mut out = ctx.run_ui(input, |ui| {
                let cx = crate::ui::Cx { pal: &pal, icons: &icons };
                let modal = crate::forms::Modal { title: "Libreria macchine", subtitle: None, width: 1240.0, height: 780.0, foot: true, side: None };
                crate::forms::modal(ui.ctx(), &cx, Id::unique("win"), true, &modal, |ui, body, _| {
                    let insp = Rect::from_min_max(pos2(body.right() - 320.0, body.top()), body.max);
                    let mut sub = ui.new_child(UiBuilder::new().max_rect(insp).id_salt("insp"));
                    crate::forms::body(&mut sub, &cx, Id::unique("insp"), insp, |f| {
                        tops.push(f.y);
                        f.y = kin.compact(f.ui, &cx, f.left, f.right, f.y, &m, false);
                        crate::tools_window::props(f, &crate::machines_window::machine_props(&m));
                    });
                });
            });
            out.textures_delta.clear();
        }
        assert!(tops.last().unwrap() < &(tops[0] - 50.0), "{tops:?}");
    }
}
