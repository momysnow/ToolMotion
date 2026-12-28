//! Finestre modali (`Modal.tsx`) e campi dei moduli (`forms.tsx`): etichetta a sinistra, controllo a destra.

use egui::{Align2, Color32, Context, Id, LayerId, Order, Rect, Response, Sense, Stroke, Ui, pos2, vec2};

use crate::theme::Pal;
use crate::ui::{Cx, font, mono, text_clip, text_width, text_wrap};

const HEAD_H: f32 = 12.0 + 20.0 + 10.0;
const FOOT_H: f32 = 1.0 + 10.0 + 28.0 + 12.0;

/// Una finestra modale: fondo scurito, intestazione con titolo e chiusura, corpo, piede facoltativo.
pub struct Modal<'a> {
    pub title: &'a str,
    pub subtitle: Option<&'a str>,
    pub width: f32,
    /// 0 = alta quanto il contenuto (misurato al fotogramma precedente).
    pub height: f32,
    pub foot: bool,
    /// Senza sfondo scurito e allineata a sinistra (`.win-place`, il posizionamento guarda il viewport).
    /// Finestra laterale (`.win-place`): distanza dal bordo sinistro, senza velo, il viewport resta visibile. Si sposta
    /// trascinandone l'intestazione.
    pub side: Option<f32>,
}

/// Disegna la finestra; `content` riceve il corpo e il piede. Restituisce `true` se va chiusa (×, Esc, clic fuori).
pub fn modal(ctx: &Context, cx: &Cx, id: Id, top: bool, m: &Modal, content: impl FnOnce(&mut Ui, Rect, Option<Rect>)) -> bool {
    let pal = cx.pal;
    let screen = ctx.content_rect();
    let mut close = false;
    let content_h = ctx.data(|d| d.get_temp::<f32>(id.with("h"))).unwrap_or(120.0);
    let foot_h = if m.foot { FOOT_H } else { 0.0 };
    let h = if m.height > 0.0 { m.height } else { HEAD_H + content_h + foot_h };
    let size = vec2(m.width.min(screen.width() - 48.0), h.min(screen.height() - 48.0));
    let rect = if let Some(left) = m.side {
        // Trascinata per l'intestazione, che resta sullo schermo.
        let at = pos2(screen.left() + left, screen.center().y - size.y / 2.0) + ctx.data(|d| d.get_temp::<egui::Vec2>(id.with("moved"))).unwrap_or_default();
        let (low, high) = (screen.min, (screen.max - vec2(size.x, HEAD_H)).max(screen.min));
        Rect::from_min_size(at.clamp(low, high), size)
    } else {
        Rect::from_center_size(screen.center(), size)
    };
    // L'area deve coprire ciò che mostra: egui decide su quale livello è il puntatore (e quindi a chi va la rotella)
    // dal rettangolo dell'area, e qui tutto è disegnato a posizioni fisse senza allocare.
    let covers = if m.side.is_none() { screen } else { rect };
    egui::Area::new(id).order(Order::Foreground).fixed_pos(covers.min).show(ctx, |ui| {
        ui.set_clip_rect(screen);
        ui.expand_to_include_rect(covers);
        let p = ui.painter().clone();
        if m.side.is_none() {
            p.rect_filled(screen, 0.0, Color32::from_black_alpha(46));
            let back = ui.interact(screen, id.with("backdrop"), Sense::click());
            if back.clicked() {
                close = true;
            }
        }
        p.add(egui::Shadow { offset: [0, 18], blur: 50, spread: 0, color: Color32::from_black_alpha(if pal.dark { 140 } else { 46 }) }.as_shape(rect, egui::CornerRadius::same(14)));
        p.rect(rect, 14.0, pal.bg_side, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Outside);
        if m.side.is_some() {
            p.rect_stroke(rect.expand(1.0), 15.0, Stroke::new(3.0, pal.accent_soft), egui::StrokeKind::Outside);
        }
        ui.interact(rect, id.with("win"), Sense::click());
        if let Some(left) = m.side {
            let head = ui.interact(rect.with_max_y(rect.top() + HEAD_H), id.with("head"), Sense::drag());
            if head.dragged() {
                // Fuori da `data_mut`: `drag_delta` legge lo stesso contesto, che lì è bloccato.
                let moved = rect.min + head.drag_delta() - pos2(screen.left() + left, screen.center().y - size.y / 2.0);
                ctx.data_mut(|d| d.insert_temp(id.with("moved"), moved));
            }
        }
        let ty = rect.top() + 12.0 + 10.0;
        let close_rect = Rect::from_min_size(pos2(rect.right() - 12.0 - 28.0, ty - 13.0), vec2(28.0, 26.0));
        let tr = text_clip(&p, pos2(rect.left() + 18.0, ty), Align2::LEFT_CENTER, m.title, font(14.0, 600), pal.text, close_rect.left() - rect.left() - 28.0);
        if let Some(sub) = m.subtitle {
            text_clip(&p, pos2(tr.right() + 10.0, ty + 1.0), Align2::LEFT_CENTER, sub, font(12.0, 400), pal.text2, (close_rect.left() - tr.right() - 20.0).max(0.0));
        }
        if crate::ui::icon_btn(ui, cx, close_rect, "win-close", "x", false, true).clicked() {
            close = true;
        }
        let body = Rect::from_min_max(pos2(rect.left(), rect.top() + HEAD_H), pos2(rect.right(), rect.bottom() - foot_h));
        let foot = m.foot.then(|| {
            let f = Rect::from_min_max(pos2(rect.left(), rect.bottom() - foot_h), rect.max);
            p.hline(f.x_range(), f.top() + 0.5, Stroke::new(1.0, pal.sep));
            f
        });
        let mut inner = ui.new_child(egui::UiBuilder::new().max_rect(rect).id_salt(id.with("inner")));
        inner.set_clip_rect(rect);
        content(&mut inner, body, foot);
    });
    ctx.move_to_top(LayerId::new(Order::Foreground, id));
    if top && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
        close = true;
    }
    close
}

/// Corpo con scorrimento e i margini di `.win-body` (4 sopra, 18 ai lati, 16 sotto); misura l'altezza per le finestre automatiche.
pub fn body(ui: &mut Ui, cx: &Cx, id: Id, rect: Rect, f: impl FnOnce(&mut Form)) {
    let mut child = ui.new_child(egui::UiBuilder::new().max_rect(rect).id_salt(id.with("body")));
    child.set_clip_rect(rect.intersect(ui.clip_rect()));
    let mut height = 0.0;
    egui::ScrollArea::vertical().id_salt(id.with("scroll")).auto_shrink([false, false]).show(&mut child, |ui| {
        let top = ui.cursor().top();
        let mut form = Form { ui, cx, left: rect.left() + 18.0, right: rect.right() - 18.0, y: top + 4.0, rows: 0 };
        f(&mut form);
        height = form.y - top + 16.0;
        form.ui.allocate_space(vec2(rect.width() - 12.0, height));
    });
    let old = ui.ctx().data(|d| d.get_temp::<f32>(id.with("h")));
    if old != Some(height) {
        ui.ctx().data_mut(|d| d.insert_temp(id.with("h"), height));
        ui.ctx().request_repaint();
    }
}

/// Un modulo dall'alto verso il basso: righe `.f-row`, note, titoli di gruppo.
pub struct Form<'u, 'c> {
    pub ui: &'u mut Ui,
    pub cx: &'c Cx<'c>,
    pub left: f32,
    pub right: f32,
    pub y: f32,
    rows: usize,
}

impl Form<'_, '_> {
    pub fn width(&self) -> f32 { self.right - self.left }

    /// `.f-row`: etichetta (con nota sotto) a sinistra nel 40%, controllo alto 26 a destra; restituisce il riquadro del controllo.
    pub fn row(&mut self, label: &str, hint: Option<&str>) -> Rect { self.row_unit(label, hint, None) }
    pub fn row_unit(&mut self, label: &str, hint: Option<&str>, unit: Option<&str>) -> Rect {
        let pal = self.cx.pal;
        let p = self.ui.painter().clone();
        let h = if hint.is_some() { 48.0 } else { 38.0 };
        if self.rows > 0 {
            p.hline(self.left..=self.right, self.y + 0.5, Stroke::new(1.0, pal.sep));
        }
        self.rows += 1;
        let label_w = (self.width() * 0.4).max(120.0);
        let cy = self.y + h / 2.0;
        match hint {
            Some(hint) => {
                text_clip(&p, pos2(self.left + 2.0, cy - 8.0), Align2::LEFT_CENTER, label, font(13.0, 400), pal.text, label_w);
                text_clip(&p, pos2(self.left + 2.0, cy + 9.0), Align2::LEFT_CENTER, hint, font(11.0, 400), pal.text2, label_w);
            }
            None => {
                text_clip(&p, pos2(self.left + 2.0, cy), Align2::LEFT_CENTER, label, font(13.0, 400), pal.text, label_w);
            }
        }
        let mut right = self.right - 2.0;
        if let Some(unit) = unit {
            let w = text_width(&p, unit, font(11.5, 400)).max(46.0);
            p.text(pos2(right - w, cy), Align2::LEFT_CENTER, unit, font(11.5, 400), pal.text2);
            right -= w + 8.0;
        }
        self.y += h;
        Rect::from_min_max(pos2(self.left + 2.0 + label_w + 12.0, cy - 13.0), pos2(right, cy + 13.0))
    }
    /// Fine di un gruppo di righe: la prossima riga non ha il filo sopra.
    pub fn end_rows(&mut self) { self.rows = 0; }
    /// `.note`: 11,5, `--text-2`, interlinea 1,45, 10 sopra.
    pub fn note(&mut self, text: &str) {
        if text.is_empty() { return; }
        let p = self.ui.painter().clone();
        self.y += 10.0 + text_wrap(&p, pos2(self.left, self.y + 10.0), text, font(11.5, 400), self.cx.pal.text2, self.width(), 1.45);
        self.rows = 0;
    }
    /// `.win-text`: 13, interlinea 1,5, 4 sopra e sotto.
    pub fn text(&mut self, text: &str) {
        let p = self.ui.painter().clone();
        self.y += 4.0 + text_wrap(&p, pos2(self.left, self.y + 4.0), text, font(13.0, 400), self.cx.pal.text, self.width(), 1.5) + 4.0;
    }
    /// `.f-group-title`: 14 sopra, 11/600.
    pub fn group_title(&mut self, text: &str) {
        let p = self.ui.painter().clone();
        p.text(pos2(self.left + 2.0, self.y + 14.0 + 7.0), Align2::LEFT_CENTER, text, font(11.0, 600), self.cx.pal.text2);
        self.y += 14.0 + 14.0 + 2.0;
        self.rows = 0;
    }
    pub fn gap(&mut self, h: f32) { self.y += h; }
}

/// `.f-input`: campo di testo alto 26 con bordo e anello di fuoco. Restituisce `true` se il testo è cambiato.
pub fn text_input(ui: &mut Ui, cx: &Cx, rect: Rect, id: Id, value: &mut String, placeholder: &str, enabled: bool) -> Response {
    input_frame(ui, cx.pal, rect, id, enabled);
    let te = egui::TextEdit::singleline(value).id(id).frame(egui::Frame::NONE).font(font(12.5, 400)).text_color(cx.pal.text)
        .hint_text(egui::RichText::new(placeholder).color(cx.pal.text3)).align(Align2::LEFT_CENTER).margin(vec2(0.0, 0.0));
    // Il rientro di 8 è nel rettangolo: il margine di TextEdit non si applica con un testo segnaposto.
    ui.add_enabled_ui(enabled, |ui| ui.put(rect.shrink2(vec2(8.0, 0.0)), te)).inner
}

/// `.search`: fondo `--fill-2`, lente a sinistra; con il fuoco fondo del contenuto e anello.
pub fn search_field(ui: &mut Ui, cx: &Cx, rect: Rect, id: Id, value: &mut String, placeholder: &str) -> Response {
    let pal = cx.pal;
    let focused = ui.ctx().memory(|m| m.has_focus(id));
    let p = ui.painter();
    if focused {
        p.rect_filled(rect.expand(3.0), 10.0, pal.accent_soft);
        p.rect(rect, 7.0, pal.bg_content, Stroke::new(1.0, pal.accent), egui::StrokeKind::Inside);
    } else {
        p.rect_filled(rect, 7.0, pal.fill2);
    }
    cx.icons.paint(p, "search", pos2(rect.left() + 8.0 + 7.0, rect.center().y), 14.0, pal.text3);
    let field = Rect::from_min_max(pos2(rect.left() + 8.0 + 14.0 + 6.0, rect.top()), pos2(rect.right() - 4.0, rect.bottom()));
    let te = egui::TextEdit::singleline(value).id(id).frame(egui::Frame::NONE).font(font(12.5, 400)).text_color(pal.text)
        .hint_text(egui::RichText::new(placeholder).color(pal.text3)).align(Align2::LEFT_CENTER).margin(vec2(0.0, 0.0));
    ui.put(field, te)
}

/// `NumInput`: numero con virgola o punto, comunicato appena è valido; con `empty` un campo vuoto vale NaN.
pub fn num_input(ui: &mut Ui, cx: &Cx, rect: Rect, id: Id, value: f64, decimals: i32, empty: bool, placeholder: &str, enabled: bool) -> Option<f64> {
    let show = |v: f64| if v.is_nan() { String::new() } else { crate::format::n(v, decimals) };
    let key = id.with("text");
    let focused = ui.ctx().memory(|m| m.has_focus(id));
    let mut text = if focused { ui.ctx().data(|d| d.get_temp::<String>(key)).unwrap_or_else(|| show(value)) } else { show(value) };
    input_frame(ui, cx.pal, rect, id, enabled);
    let te = egui::TextEdit::singleline(&mut text).id(id).frame(egui::Frame::NONE).font(mono(12.0, 400)).text_color(if enabled { cx.pal.text } else { cx.pal.text3 })
        .hint_text(egui::RichText::new(placeholder).color(cx.pal.text3)).align(Align2::RIGHT_CENTER).margin(vec2(0.0, 0.0));
    let r = ui.add_enabled_ui(enabled, |ui| ui.put(rect.shrink2(vec2(8.0, 0.0)), te)).inner;
    if r.has_focus() {
        ui.ctx().data_mut(|d| d.insert_temp(key, text.clone()));
    } else {
        ui.ctx().data_mut(|d| d.remove::<String>(key));
    }
    if !r.changed() {
        return None;
    }
    if empty && text.trim().is_empty() {
        return Some(f64::NAN);
    }
    let v = crate::format::parse_field(&text);
    v.is_finite().then_some(v)
}

fn input_frame(ui: &Ui, pal: &Pal, rect: Rect, id: Id, enabled: bool) {
    let p = ui.painter();
    let focused = ui.ctx().memory(|m| m.has_focus(id));
    if !enabled {
        p.rect_filled(rect, 6.0, pal.fill2);
        return;
    }
    p.rect_filled(rect, 6.0, pal.bg_content);
    if focused {
        p.rect_stroke(rect.expand(3.0), 9.0, Stroke::new(3.0, pal.accent_soft), egui::StrokeKind::Inside);
    }
    p.rect_stroke(rect, 6.0, Stroke::new(1.0, if focused { pal.accent } else { pal.sep_strong }), egui::StrokeKind::Inside);
}

/// `.f-select` chiuso: valore e due tratti a V. Il menu con le voci lo apre l'app (`App::select`).
pub fn select_box(ui: &Ui, cx: &Cx, rect: Rect, id: Id, value: &str, enabled: bool) -> Response {
    let pal = cx.pal;
    let r = ui.interact(rect, id, if enabled { Sense::click() } else { Sense::hover() });
    let p = ui.painter();
    if enabled {
        p.rect(rect, 6.0, pal.bg_content, Stroke::new(1.0, pal.sep_strong), egui::StrokeKind::Inside);
    } else {
        p.rect_filled(rect, 6.0, pal.fill2);
    }
    text_clip(p, pos2(rect.left() + 8.0, rect.center().y), Align2::LEFT_CENTER, value, font(12.5, 400), if enabled { pal.text } else { pal.text3 }, rect.width() - 32.0);
    let c = pos2(rect.right() - 11.0, rect.center().y + 1.0);
    let stroke = Stroke::new(1.3, pal.text2);
    p.line_segment([pos2(c.x - 3.5, c.y - 2.0), pos2(c.x, c.y + 1.5)], stroke);
    p.line_segment([pos2(c.x, c.y + 1.5), pos2(c.x + 3.5, c.y - 2.0)], stroke);
    r
}

#[derive(Clone, Copy, PartialEq)]
pub enum Btn { Plain, Primary, Danger }

pub fn button_width(ui: &Ui, label: &str, icon: bool) -> f32 { 12.0 + if icon { 15.0 + 6.0 } else { 0.0 } + text_width(ui.painter(), label, font(12.5, 500)) + 12.0 }

/// `.btn`: alto 28 (26 nelle barre), raggio 7, primario in `--accent`, distruttivo in rosso.
pub fn button(ui: &Ui, cx: &Cx, rect: Rect, id: Id, icon: Option<&'static str>, label: &str, kind: Btn, enabled: bool) -> Response {
    let pal = cx.pal;
    let r = ui.interact(rect, id, if enabled { Sense::click() } else { Sense::hover() });
    let p = ui.painter();
    let hot = enabled && r.hovered();
    let (bg, fg) = match kind {
        Btn::Plain => (if hot { crate::theme::mix(pal.bg_elevated, pal.text, 0.92) } else { pal.bg_elevated }, pal.text),
        Btn::Primary => (if hot { crate::theme::mix(pal.accent, Color32::BLACK, 0.88) } else { pal.accent }, pal.on_accent),
        Btn::Danger => (if hot { crate::theme::mix(pal.red, Color32::BLACK, 0.88) } else { pal.red }, Color32::WHITE),
    };
    let fade = if enabled { 1.0 } else { 0.45 };
    if kind == Btn::Plain {
        p.add(egui::Shadow { offset: [0, 1], blur: 2, spread: 0, color: Color32::from_black_alpha(20) }.as_shape(rect, egui::CornerRadius::same(7)));
        p.rect(rect, 7.0, bg.gamma_multiply(fade), Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Outside);
    } else {
        p.rect_filled(rect, 7.0, bg.gamma_multiply(fade));
    }
    let tw = text_width(p, label, font(12.5, 500));
    let total = tw + if icon.is_some() { 21.0 } else { 0.0 };
    let mut x = rect.center().x - total / 2.0;
    if let Some(icon) = icon {
        cx.icons.paint(p, icon, pos2(x + 7.5, rect.center().y), 15.0, fg.gamma_multiply(fade));
        x += 21.0;
    }
    p.text(pos2(x, rect.center().y), Align2::LEFT_CENTER, label, font(12.5, 500), fg.gamma_multiply(fade));
    r
}

/// Bottoni del piede allineati a destra (`.win-foot`), dal primo all'ultimo; restituisce l'indice cliccato e il margine sinistro libero.
pub fn foot_buttons(ui: &Ui, cx: &Cx, foot: Rect, id: Id, buttons: &[(&str, Btn, bool)]) -> (Option<usize>, f32) {
    let mut x = foot.right() - 14.0;
    let y = foot.top() + 1.0 + 10.0;
    let mut clicked = None;
    for (i, (label, kind, enabled)) in buttons.iter().enumerate().rev() {
        let w = button_width(ui, label, false);
        x -= w;
        if button(ui, cx, Rect::from_min_size(pos2(x, y), vec2(w, 28.0)), id.with(("foot", i)), None, label, *kind, *enabled).clicked() {
            clicked = Some(i);
        }
        x -= 8.0;
    }
    (clicked, x)
}

/// `.win-status` o `.win-error` nel piede, a sinistra dei bottoni.
pub fn foot_status(ui: &Ui, pal: &Pal, foot: Rect, right: f32, text: &str, error: bool) {
    let p = ui.painter();
    let (f, c) = if error { (font(12.0, 400), pal.red) } else { (font(11.5, 400), pal.text2) };
    text_clip(p, pos2(foot.left() + 18.0, foot.top() + 1.0 + 10.0 + 14.0), Align2::LEFT_CENTER, text, f, c, (right - foot.left() - 26.0).max(0.0));
}

/// `.place-box`: riquadro con fondo `--bg-content`; si disegna lo sfondo dopo, quando l'altezza è nota.
pub fn place_box(form: &mut Form, f: impl FnOnce(&mut Form)) {
    let idx = form.ui.painter().add(egui::Shape::Noop);
    let top = form.y;
    let (left, right) = (form.left, form.right);
    form.left += 12.0;
    form.right -= 12.0;
    form.y += 12.0;
    f(form);
    form.y += 12.0;
    form.left = left;
    form.right = right;
    let rect = Rect::from_min_max(pos2(left, top), pos2(right, form.y));
    let pal = form.cx.pal;
    form.ui.painter().set(idx, egui::Shape::rect_filled(rect, 10.0, pal.bg_content));
    form.ui.painter().rect_stroke(rect, 10.0, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Outside);
}

/// `.place-axis`: lettera a sinistra (14), controllo a destra; restituisce il riquadro del controllo alto 22.
pub fn place_axis(form: &mut Form, letter: &str) -> Rect {
    let p = form.ui.painter().clone();
    p.text(pos2(form.left, form.y + 11.0), Align2::LEFT_CENTER, letter, font(11.0, 600), form.cx.pal.text2);
    let r = Rect::from_min_max(pos2(form.left + 14.0 + 8.0, form.y), pos2(form.right, form.y + 22.0));
    form.y += 22.0 + 8.0;
    r
}
