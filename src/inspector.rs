//! L'ispettore (`components/Inspector.tsx`): Setup, Vista, Info e Statistiche sui dati della sessione.

use egui::{Align2, Color32, Painter, Rect, Shape, Stroke, Ui, pos2, vec2};
use tm_nc::i18n::{Lang, dec, lang, tr};
use tm_nc::machines::{Axis, AxisKind};
use tm_nc::models::{ModelRole, model_bounds};
use tm_nc::nc::dialect::{DIALECTS, Dialect};
use tm_nc::setup::{JawKind, StockMode, amount};
use tm_nc::{tk, trf};

use crate::format::{f1, f3, fmt_len, fmt_time, num};
use crate::menu::{Action, Item, Menu};
use crate::scene::{ColorMode, PathMode, ViewSettings};
use crate::session::{Outcome, Reading};
use crate::theme::Pal;
use crate::ui::{self, Cx, Seg, font, mono, text_clip, text_wrap};
use crate::{App, Tab};

/// Una pagina dell'ispettore: titoli, gruppi con righe, note, dall'alto verso il basso.
pub struct Page<'u, 'c> {
    pub ui: &'u mut Ui,
    pub cx: &'c Cx<'c>,
    pub left: f32,
    pub right: f32,
    pub y: f32,
    group: Option<(egui::layers::ShapeIdx, f32)>,
    rows: usize,
    gap: bool,
}

impl<'u, 'c> Page<'u, 'c> {
    pub fn new(ui: &'u mut Ui, cx: &'c Cx<'c>, left: f32, right: f32, y: f32) -> Self { Page { ui, cx, left, right, y, group: None, rows: 0, gap: false } }
    pub fn painter(&self) -> Painter { self.ui.painter().clone() }
    fn pal(&self) -> &Pal { self.cx.pal }
    pub fn inner(&self) -> f32 { self.right - self.left - 20.0 }

    /// `.group-title`: 16 sopra, 6 sotto, 11/600; il conteggio e il link a destra se ci sono. Restituisce il clic sul link.
    /// `text` si traduce qui: com'è nel codice fa da id.
    pub fn title(&mut self, text: &str, count: Option<String>, link: Option<&str>) -> bool {
        let h = if link.is_some() { 19.2 } else { 15.2 };
        let cy = self.y + 16.0 + h / 2.0;
        let p = self.painter();
        let r = p.text(pos2(self.left + 4.0, cy), Align2::LEFT_CENTER, tr(text), font(11.0, 600), self.pal().text2);
        if let Some(c) = count {
            p.text(pos2(r.right() + 4.0, cy), Align2::LEFT_CENTER, c, font(11.0, 500), self.pal().text3);
        }
        let mut clicked = false;
        if let Some(link) = link {
            let lr = p.text(pos2(self.right - 8.0, cy), Align2::RIGHT_CENTER, link, font(11.0, 500), self.pal().accent);
            clicked = self.ui.interact(lr.expand(3.0), self.ui.scope_id().with(("link", text)), egui::Sense::click()).clicked();
        }
        self.y += 16.0 + h + 6.0;
        clicked
    }
    /// `.foot-note`: 11 px, `--text-3`, interlinea 1,45, 14 sopra.
    pub fn foot(&mut self, text: &str) {
        self.y += 14.0 + text_wrap(&self.painter(), pos2(self.left + 6.0, self.y + 14.0), text, font(11.0, 400), self.pal().text3, self.right - self.left - 12.0, 1.45);
    }
    /// Apre un `.group`: lo sfondo si disegna alla chiusura, quando l'altezza è nota.
    pub fn begin(&mut self) {
        let idx = self.ui.painter().add(Shape::Noop);
        self.group = Some((idx, self.y));
        self.rows = 0;
    }
    pub fn end(&mut self) {
        if let Some((idx, top)) = self.group.take() {
            let rect = Rect::from_min_max(pos2(self.left, top), pos2(self.right, self.y));
            self.ui.painter().set(idx, Shape::rect_filled(rect, 10.0, self.pal().bg_content));
            self.ui.painter().rect_stroke(rect, 10.0, Stroke::new(0.5, self.pal().sep_strong), egui::StrokeKind::Outside);
        }
    }
    /// Filo fra le righe del gruppo.
    pub fn sep(&mut self) {
        if self.rows > 0 {
            ui::row_sep(&self.painter(), self.pal(), self.left, self.right, self.y);
        }
        self.rows += 1;
    }
    /// `.row`: etichetta a sinistra, valore a destra, alta 34.
    pub fn row(&mut self, label: &str, value: &str) {
        self.sep();
        let p = self.painter();
        let cy = self.y + 17.0;
        let lr = p.text(pos2(self.left + 12.0, cy), Align2::LEFT_CENTER, label, font(13.0, 400), self.pal().text);
        text_clip(&p, pos2(self.right - 12.0, cy), Align2::RIGHT_CENTER, value, font(13.0, 400), self.pal().text2, (self.right - 12.0 - lr.right() - 12.0).max(20.0));
        self.y += 34.0;
    }
    /// Un asse della macchina: nome, quota, quanto manca al finecorsa e la posizione fra i due.
    fn travel(&mut self, label: &str, axis: &Axis, value: Option<f64>) {
        self.sep();
        let (p, pal, cy) = (self.painter(), self.cx.pal, self.y + 8.0 + 8.0);
        let left = p.text(pos2(self.left + 12.0, cy), Align2::LEFT_CENTER, label, font(13.0, 400), pal.text).right();
        let (text, over) = value.map_or((String::new(), false), |v| left_to_limit(axis, v));
        let right = p.text(pos2(self.right - 12.0, cy), Align2::RIGHT_CENTER, &text, font(11.0, if over { 600 } else { 400 }), if over { pal.red } else { pal.text2 }).left();
        let unit = if axis.is_rotary() { "°" } else { "" };
        let shown = value.map_or("—".into(), |v| format!("{}{unit}", num(v, 2)));
        // La quota in colonna, a metà riga; se il testo a destra è lungo gli lascia il posto.
        let x = (self.left + 0.56 * (self.right - self.left)).min(if text.is_empty() { self.right - 12.0 } else { right - 8.0 }).max(left + 8.0 + ui::text_width(&p, &shown, mono(12.0, 400)));
        p.text(pos2(x, cy), Align2::RIGHT_CENTER, &shown, mono(12.0, 400), if over { pal.red } else { pal.text2 });
        self.y += 8.0 + 16.0;
        if !endless(axis) {
            let track = Rect::from_min_max(pos2(self.left + 12.0, self.y + 5.0), pos2(self.right - 12.0, self.y + 8.0));
            p.rect_filled(track, 1.5, pal.fill_hover);
            if let Some(v) = value {
                let k = ((v - axis.min) / (axis.max - axis.min).max(1e-9)).clamp(0.0, 1.0) as f32;
                p.rect_filled(Rect::from_center_size(pos2(track.left() + 1.5 + (track.width() - 3.0) * k, track.center().y), vec2(3.0, 9.0)), 1.5, if over { pal.red } else { pal.accent });
            }
            self.y += 8.0;
        }
        self.y += 8.0;
    }
    /// Riga con interruttore; restituisce il nuovo valore se cambiato. `label` si traduce qui: com'è nel codice fa da id.
    pub fn switch(&mut self, label: &str, on: bool) -> Option<bool> {
        self.sep();
        let p = self.painter();
        text_clip(&p, pos2(self.left + 12.0, self.y + 17.0), Align2::LEFT_CENTER, tr(label), font(13.0, 400), self.pal().text, self.right - self.left - 24.0 - 34.0 - 12.0);
        let mut v = on;
        let changed = ui::switch(self.ui, self.cx, Rect::from_min_size(pos2(self.right - 12.0 - 34.0, self.y + 7.0), vec2(34.0, 20.0)), &format!("sw-{label}"), &mut v);
        self.y += 34.0;
        changed.then_some(v)
    }
    /// Riga con una misura da scrivere; restituisce il valore nuovo.
    fn field(&mut self, label: &str, id: &str, value: f64) -> Option<f64> {
        self.sep();
        text_clip(&self.painter(), pos2(self.left + 12.0, self.y + 17.0), Align2::LEFT_CENTER, label, font(13.0, 400), self.pal().text, self.right - self.left - 24.0 - 84.0 - 8.0);
        let v = ui::num_commit(self.ui, self.cx, Rect::from_min_size(pos2(self.right - 12.0 - 84.0, self.y + 5.0), vec2(84.0, 24.0)), id, value, true);
        self.y += 34.0;
        v
    }
    /// `.row-stack`: elementi in colonna, 8 sopra e sotto, 6 fra l'uno e l'altro.
    pub fn stack(&mut self) {
        self.sep();
        self.y += 8.0;
        self.gap = false;
    }
    pub fn stack_end(&mut self) { self.y += 8.0; }
    fn next(&mut self) {
        if self.gap { self.y += 6.0; }
        self.gap = true;
    }
    pub fn label(&mut self, label: &str, value: Option<&str>) {
        self.next();
        let p = self.painter();
        let left = self.left + 12.0;
        let cy = self.y + 9.0;
        let end = value.map_or(self.right - 12.0, |v| p.text(pos2(self.right - 12.0, cy), Align2::RIGHT_CENTER, v, font(13.0, 400), self.pal().text2).left() - 8.0);
        // Un'etichetta lunga (il nome della macchina) va a capo dentro il riquadro.
        let text = p.layout(label.to_owned(), font(13.0, 400), self.pal().text, end - left);
        let (h, row) = (text.size().y, text.size().y / text.rows.len() as f32);
        p.galley(pos2(left, cy - row / 2.0), text, self.pal().text);
        self.y += 18.0 + h - row;
    }
    pub fn segmented(&mut self, id: &str, items: &[&str], active: usize) -> Option<usize> {
        self.next();
        let rect = Rect::from_min_size(pos2(self.left + 10.0, self.y), vec2(self.inner(), 26.0));
        let segs: Vec<Seg> = items.iter().map(|t| Seg::Text(t)).collect();
        // Quattro voci in un pannello stretto: testo un po' più piccolo invece che tagliato.
        let widest = items.iter().map(|t| ui::text_width(&self.painter(), t, font(11.5, 500))).fold(1.0, f32::max);
        let room = (rect.width() - 2.0) / items.len() as f32 - 5.0;
        let r = ui::segmented(self.ui, self.cx, rect, id, &segs, active, 11.5 * (room / widest).clamp(0.8, 1.0));
        self.y += 26.0;
        r
    }
    /// Menu a tendina chiuso: restituisce il suo rettangolo se cliccato (per ancorarci il menu).
    pub fn select(&mut self, id: &str, value: &str) -> Option<Rect> {
        self.next();
        let rect = Rect::from_min_size(pos2(self.left + 10.0, self.y), vec2(self.inner(), 26.0));
        let r = ui::select(self.ui, self.cx, rect, id, value);
        self.y += 26.0;
        r.clicked().then_some(rect)
    }
    pub fn small(&mut self, text: &str) { self.note(text, false); }
    /// Come `small`, in rosso se è un errore.
    fn note(&mut self, text: &str, error: bool) {
        self.next();
        let color = if error { self.pal().red } else { self.pal().text2 };
        self.y += text_wrap(&self.painter(), pos2(self.left + 10.0, self.y), text, font(11.0, 400), color, self.inner(), 1.4);
    }
    /// Cursore 0–100 a tutta larghezza; restituisce il valore durante il trascinamento e se è stato rilasciato.
    pub fn slider(&mut self, id: &str, value: f64) -> (f64, bool) {
        self.next();
        let rect = Rect::from_min_size(pos2(self.left + 10.0, self.y + 2.0), vec2(self.inner(), 14.0));
        let out = slider(self.ui, self.cx, rect, id, value);
        self.y += 18.0;
        out
    }
}

fn endless(axis: &Axis) -> bool { matches!(axis.kind, AxisKind::Rotary { continuous: true, .. }) }

/// Quanto manca al finecorsa più vicino, o di quanto lo si è passato (`true`).
fn left_to_limit(axis: &Axis, v: f64) -> (String, bool) {
    if endless(axis) { return (tr("continuo").into(), false); }
    let left = (v - axis.min).min(axis.max - v);
    if left <= -tm_nc::setup::LEAST_OVER { (trf!("oltre di {}", amount(-left, axis.is_rotary())), true) } else { (trf!("mancano {}", amount(left.max(0.0), axis.is_rotary())), false) }
}

/// `input[type=range]`: binario alto 4, pallino bianco da 14. Restituisce il valore e se il trascinamento è finito.
pub fn slider(ui: &Ui, cx: &Cx, rect: Rect, id: &str, value: f64) -> (f64, bool) {
    let r = ui.interact(rect, ui.scope_id().with(("slider", id)), egui::Sense::click_and_drag());
    let mut v = value;
    if let Some(pos) = r.interact_pointer_pos().filter(|_| r.dragged() || r.clicked() || r.drag_started()) {
        v = (f64::from((pos.x - rect.left() - 7.0) / (rect.width() - 14.0)) * 100.0).clamp(0.0, 100.0);
    }
    let p = ui.painter();
    let track = Rect::from_center_size(rect.center(), vec2(rect.width(), 4.0));
    p.rect_filled(track, 2.0, cx.pal.fill_hover);
    let x = rect.left() + 7.0 + (rect.width() - 14.0) * (v / 100.0).clamp(0.0, 1.0) as f32;
    let c = pos2(x, rect.center().y);
    p.add(egui::Shadow { offset: [0, 1], blur: 3, spread: 0, color: Color32::from_black_alpha(77) }.as_shape(Rect::from_center_size(c, vec2(14.0, 14.0)), egui::CornerRadius::same(7)));
    p.circle(c, 7.0, Color32::WHITE, Stroke::new(0.5, Color32::from_black_alpha(26)));
    (v, r.drag_stopped() || r.clicked())
}

/// Precisione della simulazione, scala logaritmica 0–100 ↔ 0,5–0,005 mm (`simulationPrecision`).
pub fn precision_from_slider(v: f64) -> f64 { tm_nc::js::round(500.0 * 0.01f64.powf(v.clamp(0.0, 100.0) / 100.0)) / 1000.0 }
pub fn slider_from_precision(mm: f64) -> f64 { tm_nc::js::round((0.5 / mm).ln() / 100f64.ln() * 100.0) }
pub fn precision_label(mm: f64) -> String { format!("{} mm", dec(tm_nc::js::fixed(mm, 3))) }

const VISE_LABEL: &str = tk!("Morsa pronta");
const ROLE_ICON: [(ModelRole, &str, &str); 4] = [(ModelRole::Stock, "stock", tk!("Grezzo")), (ModelRole::Fixture, "model", tk!("Staffaggio")), (ModelRole::Part, "cube", tk!("Pezzo finito")), (ModelRole::Jaw, "model", tk!("Griffa"))];
fn role_of(r: ModelRole) -> (&'static str, &'static str, Color32) {
    let (_, icon, label) = ROLE_ICON.iter().find(|x| x.0 == r).copied().unwrap_or(ROLE_ICON[0]);
    let color = match r { ModelRole::Stock => 0xb9bec6, ModelRole::Fixture => 0x7d8a99, ModelRole::Part => 0x34c759, ModelRole::Jaw => 0x7d8a99 };
    (icon, tr(label), crate::theme::hex(color))
}

impl App {
    /// Il pannello a destra con le schede.
    pub fn inspector_panel(&mut self, ui: &mut Ui, pal: &Pal, rect: Rect) {
        let p = ui.painter().clone();
        p.rect_filled(rect, 0.0, pal.bg_side);
        p.vline(rect.left() + 0.5, rect.y_range(), Stroke::new(1.0, pal.sep));
        let icons = self.icons.clone();
        let cx = Cx { pal, icons: &icons };
        let tabs = Rect::from_min_size(pos2(rect.left() + 12.0, rect.top() + 10.0), vec2(rect.width() - 24.0, 28.0));
        let items = [Seg::Text(tr("Setup")), Seg::Text(tr("Info")), Seg::Text(tr("Statistiche"))];
        let all = [Tab::Setup, Tab::Info, Tab::Stats];
        if let Some(i) = ui::segmented(ui, &cx, tabs, "tabs", &items, all.iter().position(|t| *t == self.prefs.tab).unwrap_or(0), 11.5) {
            self.prefs.tab = all[i];
            self.s.store.set("tab", all[i]);
        }
        let body = Rect::from_min_max(pos2(rect.left() + 1.0, tabs.bottom() + 8.0), rect.max);
        let mut child = ui.new_child(egui::UiBuilder::new().max_rect(body));
        egui::ScrollArea::vertical().id_salt(("inspector", self.prefs.tab as u8)).auto_shrink([false, false]).show(&mut child, |ui| {
            let left = body.left() + 11.0;
            let width = body.width() - 23.0;
            let top = ui.cursor().top() + 2.0;
            let mut page = Page::new(ui, &cx, left, left + width, top);
            match self.prefs.tab {
                Tab::Setup => self.setup_page(&mut page),
                Tab::Info => self.info_page(&mut page),
                Tab::Stats => self.stats_page(&mut page),
            }
            // Le caselle di testo (`ui.put`) spostano il cursore: lo spazio si dichiara dall'inizio della pagina, non dopo.
            let h = page.y - top;
            ui.expand_to_include_rect(egui::Rect::from_min_size(pos2(left, top), vec2(width, h + 20.0)));
        });
    }

    // ================= Setup =================

    fn setup_page(&mut self, pg: &mut Page) {
        // --- Macchina ---
        if pg.title(tk!("Macchina"), None, Some(tr("Libreria…"))) { self.open_window(crate::Window::Machines); }
        pg.begin();
        pg.stack();
        pg.label(tr(&self.s.machine.name), None);
        pg.small(&self.s.machine_line());
        if let Some((text, link, id)) = self.s.other_machine() {
            pg.small(tr(text));
            pg.next();
            let clicked = crate::tools_window::link_btn(pg.ui, pg.pal(), pos2(pg.left + 6.0, pg.y), pg.ui.scope_id().with("other-machine"), tr(link), false, true).0;
            if clicked && !self.refused_while_placing() { self.s.set_machine(tm_nc::machines::find_machine(Some(id), &self.s.machines), false); }
            pg.y += 17.0;
        }
        pg.stack_end();
        pg.stack();
        // Macchina da cartella o tornio: il pezzo si posiziona rispetto al centro del piano (o alle griffe), la G54 ne segue.
        let lathe = tm_nc::machines::is_lathe(&self.s.machine);
        let table = (self.s.package.is_some() || lathe).then_some(self.s.machine.g54);
        let label_y = pg.y;
        pg.label(if table.is_some() { tr("Posizione del pezzo") } else { tr("Origine G54 · coordinate macchina") }, None);
        if table.is_some() && !self.s.g54_auto {
            let auto = if lathe { tr("Automatica") } else { tr("Centra") };
            let w = ui::text_width(&pg.painter(), auto, font(11.0, 500)) + 8.0;
            if crate::tools_window::link_btn(pg.ui, pg.pal(), pos2(pg.right - 12.0 - w, label_y + 4.5), pg.ui.scope_id().with("center-table"), auto, false, true).0 { self.s.center_on_table(); }
        }
        pg.next();
        // Sul tornio il pezzo sta sull'asse: X e Y solo se un setup le ha spostate.
        let first = if lathe && !self.s.off_axis() { 2 } else { 0 };
        let cell = (pg.inner() + 6.0) / (3 - first) as f32 - 6.0;
        let base = table.unwrap_or([0.0; 3]);
        for (i, a) in ["X", "Y", "Z"].iter().enumerate().skip(first) {
            let x0 = pg.left + 10.0 + (i - first) as f32 * (cell + 6.0);
            pg.painter().text(pos2(x0, pg.y + 12.0), Align2::LEFT_CENTER, *a, font(11.0, 600), pg.pal().text2);
            let r = Rect::from_min_size(pos2(x0 + 14.0, pg.y), vec2(cell - 14.0, 24.0));
            let id = format!("{}{i}", if table.is_some() { "table" } else { "g54" });
            if let Some(v) = ui::num_commit(pg.ui, pg.cx, r, &id, self.s.setup.g54[i] - base[i], true) { self.s.set_g54(i, base[i] + v); }
        }
        pg.y += 24.0;
        if table.is_some() {
            let g = self.s.setup.g54;
            let at = match (lathe, self.s.g54_auto) {
                (true, _) if self.s.off_axis() => tr("Spostato dall'asse").into(),
                (true, _) if self.s.bar_in_jaws() > 0.0 => trf!("Barra nell'autocentrante, Z0 a {} mm dalla faccia delle griffe", f3(g[2] - base[2])),
                (true, _) => trf!("Z0 a {} mm dalla faccia delle griffe", f3(g[2] - base[2])),
                (false, true) if self.s.on_divider() => tr("Barra nel divisore, Y0 e Z0 sull'asse A").into(),
                (false, true) => tr("Appoggiato al centro del piano").into(),
                (false, false) => tr("Spostato rispetto al centro del piano").into(),
            };
            pg.small(&trf!("{}. G54 sul controllo: {}", at, crate::windows::point_text(g, false)));
        }
        pg.stack_end();
        if self.s.package.as_ref().is_some_and(|p| p.tailstock.is_some()) && let Some(v) = pg.switch(tk!("Contropunta in presa"), self.s.setup.tailstock) {
            self.s.set_tailstock(v);
        }
        if self.s.own_jaws() {
            pg.stack();
            let label_y = pg.y;
            let imported = self.s.setup.models.iter().any(|m| m.role == ModelRole::Jaw);
            pg.label(if imported { tr("Griffe da modello") } else { tr("Griffe · Ø di presa") }, None);
            let kind = self.s.setup.jaw_kind.unwrap_or_default();
            if imported {
                pg.small(&trf!("La griffa importata si ripete {} volte attorno all'asse; un set intero (che circonda l'asse) resta com'è.", self.s.machine.chuck.map_or(3, |c| c.jaws)));
            } else {
                let bar = 2.0 * self.s.stock.max[0];
                if self.s.setup.jaw_diameter.is_some() {
                    let w = ui::text_width(&pg.painter(), tr("Barra##grezzo"), font(11.0, 500)) + 8.0;
                    if crate::tools_window::link_btn(pg.ui, pg.pal(), pos2(pg.right - 12.0 - w, label_y + 4.5), pg.ui.scope_id().with("jaw-bar"), tr("Barra##grezzo"), false, true).0 { self.s.set_jaw_diameter(None); }
                }
                pg.next();
                let r = Rect::from_min_size(pos2(pg.left + 10.0, pg.y), vec2(pg.inner(), 24.0));
                if let Some(v) = ui::num_commit(pg.ui, pg.cx, r, "jawd", self.s.setup.jaw_diameter.unwrap_or(bar), true) { self.s.set_jaw_diameter(Some(v)); }
                pg.y += 24.0;
                pg.small(&if self.s.setup.jaw_diameter.is_some() { trf!("Scelto a mano; la barra è Ø{}.", f3(bar)) } else { tr("Chiuse sul diametro della barra.").into() });
                if let Some((text, error)) = self.s.jaw_note() { pg.note(tr(text), error); }
                if let Some(i) = pg.segmented("jaws", &[tr("A gradini"), tr("Tenere##griffe")], usize::from(kind != JawKind::Stepped))
                    && (i == 1) != (kind != JawKind::Stepped) { self.s.set_jaw_kind([JawKind::Stepped, JawKind::Soft][i]); }
            }
            pg.stack_end();
            if !imported && kind != JawKind::Stepped {
                if let Some(on) = pg.switch(tk!("Battuta in fondo"), kind == JawKind::SoftStop) { self.s.set_jaw_kind(if on { JawKind::SoftStop } else { JawKind::Soft }); }
                if kind == JawKind::SoftStop && !self.s.stop_fits() && self.s.bar_in_jaws() > 0.0 {
                    pg.note(tr("La barra passa oltre le griffe: nessuna battuta."), false);
                    pg.stack_end();
                }
            }
        }
        pg.end();

        // --- Lettura programma ---
        pg.title(tk!("Lettura programma"), None, None);
        let r = self.s.reading;
        let (lang, reason) = self.s.language_line();
        pg.begin();
        pg.stack();
        pg.label(tr("Linguaggio"), Some(tr(&lang)));
        let dialect = DIALECTS.iter().find(|d| d.0 == r.dialect).map_or(tr("Automatico"), |d| tr(d.1));
        if let Some(anchor) = pg.select("dialect", dialect) {
            let items = DIALECTS.iter().map(|(d, l)| Item::entry(if *d == r.dialect { format!("✓ {}", tr(l)) } else { tr(l).into() }, None, Action::Dialect(*d))).collect();
            self.toggle_menu(Menu::down(anchor, items, anchor.width()));
        }
        pg.small(&if r.dialect == Dialect::Auto { trf!("Riconosciuto: {} · regole ISO dal controllo della macchina", tr(&reason)) } else { tr("Scelto a mano · regole ISO dal controllo della macchina").into() });
        pg.stack_end();
        let mut next = r;
        if let Some(v) = pg.switch(tk!("Salta i blocchi con /"), r.block_skip) { next.block_skip = v; }
        pg.end();
        if next != r { self.set_reading(next); }
        pg.foot(tr("Compensazione raggio (G41/G42, RL/RR) e assi rotativi (TCP con G43.4, G234, M128, TRAORI) seguono il programma. Le macchine importate da cartella prendono linguaggio, quote senza punto e compensazione dal loro controllo.tmc."));

        // --- Modelli ---
        if pg.title(tk!("Modelli"), None, Some(tr("Importa…"))) { self.import_models(); }
        pg.begin();
        if self.s.setup.models.is_empty() {
            pg.sep();
            let text = if lathe { tr("Importa il modello delle griffe o di uno staffaggio (STEP, STL) per simulare con il setup reale.") } else { tr("Importa il modello del grezzo e dello staffaggio (STEP, STL) per simulare con il setup reale.") };
            let th = text_wrap(&pg.painter(), pos2(pg.left + 12.0, pg.y + 12.0), text, font(12.0, 400), pg.pal().text2, pg.right - pg.left - 24.0, 1.45);
            let (r, w) = ui::small_btn(pg.ui, pg.cx, pos2(pg.left + 12.0, pg.y + 12.0 + th + 8.0), "import", Some("import"), tr("Importa modello…"));
            if r.clicked() { self.import_models(); }
            pg.y += 12.0 + th + 8.0;
            // A capo se accanto non ci sta (ispettore stretto).
            let mut x = pg.left + 12.0 + w + 8.0;
            if self.can_add_vise() && x + 20.0 + ui::text_width(&pg.painter(), tr(VISE_LABEL), font(12.0, 500)) > pg.right - 12.0 { (x, pg.y) = (pg.left + 12.0, pg.y + 24.0 + 8.0); }
            self.vise_button(pg, x, pg.y);
            pg.y += 24.0 + 12.0;
        } else {
            let models: Vec<_> = self.s.setup.models.iter().map(|m| (m.id.clone(), m.name.clone(), m.role, m.format.clone(), m.visible, model_bounds(&m.mesh, &m.transform, true), m.shape)).collect();
            for (id, name, role, format, visible, b, shape) in models {
                pg.sep();
                let (icon, label, color) = role_of(role);
                let p = pg.painter();
                let h = 7.0 + 30.0 + 7.0;
                let cy = pg.y + h / 2.0;
                let fade = if visible { 1.0 } else { 0.45 };
                let sq = Rect::from_center_size(pos2(pg.left + 12.0 + 11.0, cy), vec2(22.0, 22.0));
                p.rect_filled(sq, 6.0, color.gamma_multiply(0.18 * fade));
                pg.cx.icons.paint(&p, icon, sq.center(), 15.0, color.gamma_multiply(fade));
                let tx = sq.right() + 8.0;
                let tw = pg.right - 6.0 - 2.0 * (28.0 + 8.0) - tx;
                text_clip(&p, pos2(tx, cy - 8.0), Align2::LEFT_CENTER, tr(&name), font(13.0, 500), pg.pal().text.gamma_multiply(fade), tw);
                let size = (0..3).map(|i| f1(b.max[i] - b.min[i])).collect::<Vec<_>>().join(" × ");
                let detail = match shape {
                    None => format!("{label} · {} · {size} mm", tr(&format)),
                    Some(_) if !self.s.vise_fits() => tr("Non usata con l’autocentrante").into(),
                    Some(tm_nc::models::Shape::Vise { axis, grip, .. }) => trf!("Chiusa in {} · presa {} mm", format!("{axis:?}"), f1(grip)),
                };
                text_clip(&p, pos2(tx, cy + 8.0), Align2::LEFT_CENTER, &detail, font(11.0, 400), pg.pal().text2.gamma_multiply(fade), tw);
                let more = Rect::from_min_size(pos2(pg.right - 6.0 - 28.0, cy - 13.0), vec2(28.0, 26.0));
                let eye = more.translate(vec2(-36.0, 0.0));
                if ui::icon_btn(pg.ui, pg.cx, eye, &format!("eye{id}"), if visible { "eye" } else { "eye-off" }, false, true).clicked() { self.s.toggle_model(&id); }
                if ui::icon_btn(pg.ui, pg.cx, more, &format!("more{id}"), "more", false, true).clicked() {
                    let mut items = vec![Item::entry(tr("Posiziona…"), Some("origin"), Action::ModelPlace(id.clone()))];
                    // La morsa pronta resta uno staffaggio: da grezzo si chiuderebbe su se stessa.
                    if shape.is_none() { items.extend([Item::entry(tr("Duplica"), Some("copy"), Action::ModelDuplicate(id.clone())), Item::Sep, Item::Header(tr("Ruolo").into())]); }
                    items.extend(ROLE_ICON.iter().filter(|r| shape.is_none() && r.0 != if lathe { ModelRole::Stock } else { ModelRole::Jaw }).map(|(r, icon, l)| Item::entry(if *r == role { format!("✓ {}", tr(l)) } else { tr(l).into() }, Some(icon), Action::ModelRole(id.clone(), *r))));
                    items.extend([Item::Sep, Item::entry(tr("Rimuovi dal setup"), Some("trash"), Action::ModelRemove(id.clone()))]);
                    self.toggle_menu(Menu { anchor: more, items, up: false, right: true, min_width: 210.0 });
                }
                pg.y += h;
                if let Some(text) = shape.filter(|_| self.s.vise_fits()).and_then(|s| self.s.vise_warning(s)) {
                    pg.y += text_wrap(&pg.painter(), pos2(pg.left + 12.0, pg.y), &text, font(11.0, 400), pg.pal().red, pg.right - pg.left - 24.0, 1.4) + 8.0;
                }
            }
            if self.can_add_vise() {
                pg.sep();
                self.vise_button(pg, pg.left + 12.0, pg.y + 10.0);
                pg.y += 10.0 + 24.0 + 10.0;
            }
        }
        pg.end();

        // --- Grezzo ---
        pg.title(tk!("Grezzo"), None, None);
        let setup = &self.s.setup;
        let has_stock_model = setup.models.iter().any(|m| m.role == ModelRole::Stock);
        // Sul tornio il grezzo è sempre una barra: «Modello» vale come «Auto».
        let mode = if lathe && setup.stock_mode == StockMode::Model { StockMode::Auto } else { setup.stock_mode };
        let model = mode == StockMode::Model && has_stock_model;
        let stock = self.s.stock;
        pg.begin();
        pg.stack();
        let modes = [StockMode::Auto, StockMode::Box, StockMode::Model];
        let names = if lathe { vec![tr("Auto"), tr("Misure##grezzo")] } else { vec![tr("Auto"), tr("Riquadro##grezzo"), tr("Modello")] };
        if let Some(i) = pg.segmented("stock", &names, modes.iter().position(|m| *m == mode).unwrap_or(0)) { self.s.set_stock_mode(modes[i]); }
        pg.stack_end();
        if lathe {
            // Il diametro da X massimo, come il motore: i riquadri di prima possono non essere simmetrici.
            let [d, length, face] = [2.0 * stock.max[0], stock.max[2] - stock.min[2], stock.max[2]];
            if let Some(v) = pg.field(tr("Ø barra"), "bar-d", d) { self.s.set_bar(v, length, face); }
            if let Some(v) = pg.field(tr("Lunghezza"), "bar-l", length) { self.s.set_bar(d, v, face); }
            if let Some(v) = pg.field(tr("Sovrametallo in faccia"), "bar-f", face) { self.s.set_bar(d, length, v); }
            if let Some(v) = pg.field(tr("Sporgenza dalle griffe"), "bar-out", self.s.stickout()) { self.s.set_stickout(v); }
            let held = self.s.bar_in_jaws();
            pg.gap = false;
            let short = held < 5.0;
            pg.note(&if short { trf!("Nelle griffe: {} mm · allunga la barra o riduci la sporgenza", f3(held)) } else { trf!("Nelle griffe: {} mm", f3(held)) }, short);
            pg.stack_end();
        } else if !model {
            pg.sep();
            let col = (pg.right - pg.left - 24.0 - 18.0 - 16.0) / 2.0;
            let c1 = pg.left + 12.0 + 18.0 + 8.0;
            let c2 = c1 + col + 8.0;
            let p = pg.painter();
            p.text(pos2(c1 + col / 2.0, pg.y + 10.0 + 7.0), Align2::CENTER_CENTER, tr("Min"), font(10.5, 600), pg.pal().text3);
            p.text(pos2(c2 + col / 2.0, pg.y + 10.0 + 7.0), Align2::CENTER_CENTER, tr("Max"), font(10.5, 600), pg.pal().text3);
            for (i, a) in ["X", "Y", "Z"].iter().enumerate() {
                let fy = pg.y + 10.0 + 14.0 + 6.0 + i as f32 * 30.0;
                p.text(pos2(pg.left + 12.0, fy + 12.0), Align2::LEFT_CENTER, *a, font(11.0, 600), pg.pal().text2);
                if let Some(v) = ui::num_commit(pg.ui, pg.cx, Rect::from_min_size(pos2(c1, fy), vec2(col, 24.0)), &format!("smin{i}"), stock.min[i], true) { self.s.set_stock_value(i, 0, v); }
                if let Some(v) = ui::num_commit(pg.ui, pg.cx, Rect::from_min_size(pos2(c2, fy), vec2(col, 24.0)), &format!("smax{i}"), stock.max[i], true) { self.s.set_stock_value(i, 1, v); }
            }
            pg.y += 10.0 + 14.0 + 3.0 * 30.0 + 10.0;
        }
        if mode == StockMode::Model {
            pg.sep();
            let text = if model { tr("Il grezzo è la forma dei modelli con ruolo «Grezzo».") } else { tr("Nessun modello con ruolo «Grezzo»: uso il riquadro automatico. Importa un modello o cambia ruolo.") };
            pg.y += 6.0;
            pg.y += text_wrap(&pg.painter(), pos2(pg.left + 12.0, pg.y + 2.0), text, font(11.0, 400), pg.pal().text2, pg.right - pg.left - 24.0, 1.4) + 4.0 + 6.0;
        }
        if !lathe { pg.row(tr("Dimensioni"), &format!("{} mm", (0..3).map(|i| f1(stock.max[i] - stock.min[i])).collect::<Vec<_>>().join(" × "))); }
        pg.stack();
        let tolerance = self.s.sim.as_ref().map(|sim| trf!("tolleranza {} mm", f3(sim.precision)));
        pg.label(tr("Precisione"), Some(tolerance.as_deref().unwrap_or("—")));
        let (v, done) = pg.slider("precision", self.precision_draft.unwrap_or_else(|| slider_from_precision(self.prefs.precision)));
        self.precision_draft = Some(v);
        if done {
            self.precision_draft = None;
            let mm = precision_from_slider(v);
            if mm != self.prefs.precision {
                self.prefs.precision = mm;
                self.s.store.set("precisionMm", mm);
                // Solo al rilascio: ogni passo del trascinamento non avvia un motore.
                let before = self.s.sim_precision();
                self.s.precision = mm;
                // Un esempio può averne una minima: se vale quella, il calcolo in corso è già giusto.
                if self.s.sim_precision() != before { self.s.rebuild_sim(); }
            }
        } else if !pg.ui.ctx().egui_is_using_pointer() {
            self.precision_draft = None;
        }
        pg.small(&precision_label(precision_from_slider(v)));
        pg.stack_end();
        pg.end();

        // --- Origini pezzo ---
        pg.title(tk!("Origini pezzo"), None, None);
        pg.begin();
        let w = pg.right - pg.left;
        let cols = (w - 12.0 - 6.0 - 62.0 - 28.0 - 4.0 * 5.0) / 3.0;
        let colx = |i: usize, left: f32| left + 12.0 + 62.0 + 5.0 + i as f32 * (cols + 5.0);
        let p = pg.painter();
        p.text(pos2(pg.left + 12.0 + 31.0, pg.y + 6.0 + 7.0), Align2::CENTER_CENTER, tr("Origine"), font(10.5, 600), pg.pal().text3);
        for (i, a) in ["X", "Y", "Z"].iter().enumerate() {
            p.text(pos2(colx(i, pg.left) + cols / 2.0, pg.y + 6.0 + 7.0), Align2::CENTER_CENTER, *a, font(10.5, 600), pg.pal().text3);
        }
        pg.y += 6.0 + 14.0;
        pg.rows = 0;
        let used = self.s.program.used_wcs.clone();
        let defined = self.s.program.defined_origins.clone();
        for l in self.s.wcs_labels() {
            pg.sep();
            pg.y += 7.0;
            let is_ref = l == "G54";
            let v = if is_ref { [0.0; 3] } else { self.s.setup.wcs.get(&l).copied().unwrap_or([0.0; 3]) };
            let small = if defined.contains_key(&l) { Some(tr("dal programma")) } else if is_ref { Some(tr("riferimento")) } else if used.contains(&l) { None } else { Some(tr("non usata")) };
            let p = pg.painter();
            match small {
                Some(sm) => {
                    p.text(pos2(pg.left + 12.0, pg.y + 6.0), Align2::LEFT_CENTER, &l, mono(11.5, 600), pg.pal().text);
                    text_clip(&p, pos2(pg.left + 12.0, pg.y + 20.0), Align2::LEFT_CENTER, sm, font(10.0, 500), pg.pal().text3, 65.0);
                }
                None => { p.text(pos2(pg.left + 12.0, pg.y + 13.0), Align2::LEFT_CENTER, &l, mono(11.5, 600), pg.pal().text); }
            }
            for (i, value) in v.iter().enumerate() {
                let r = Rect::from_min_size(pos2(colx(i, pg.left), pg.y + 1.0), vec2(cols, 24.0));
                if let Some(x) = ui::num_commit(pg.ui, pg.cx, r, &format!("wcs{l}{i}"), *value, !is_ref) { self.s.set_wcs_value(&l, i, x); }
            }
            if ui::icon_btn(pg.ui, pg.cx, Rect::from_min_size(pos2(pg.right - 6.0 - 28.0, pg.y), vec2(28.0, 26.0)), &format!("wcs-origin{l}"), "origin", false, true).clicked() {
                self.open_origin(&l);
            }
            pg.y += 26.0 + 7.0;
        }
        pg.end();
        pg.foot(tr("Spostamento di ogni origine rispetto a G54. Il pulsante accanto la mette su un punto cliccato nella vista, o su uno spigolo, un centro o una faccia di un modello."));

        // --- Verifica ---
        pg.title(tk!("Verifica"), None, None);
        let c = self.s.setup.checks;
        pg.begin();
        if let Some(v) = pg.switch(tk!("Gambo e portautensile"), c.holder) { self.s.set_check("holder", v); }
        if let Some(v) = pg.switch(tk!("Staffaggio"), c.fixture) { self.s.set_check("fixture", v); }
        if let Some(v) = pg.switch(tk!("Corse e giri del mandrino"), c.travel) { self.s.set_check("travel", v); }
        if self.s.machine.package.is_some() && let Some(v) = pg.switch(tk!("Collisioni della macchina"), c.collisions()) { self.s.set_check("collisions", v); }
        pg.end();
        pg.foot(tr("Con assi rotativi la simulazione usa il motore mesh e l’utensile segue A, B, C con la cinematica della macchina (centri della tavola, perno della testa). Le corse sono verificate sulle quote vere degli assi. Con l’utensile inclinato o il pezzo capovolto gli staffaggi sono verificati solo sulle macchine con modello 3D."));
        pg.title(tk!("Ferma su"), None, None);
        pg.begin();
        let mut stop = self.prefs.stop;
        for (label, on) in stop.choices() { if let Some(v) = pg.switch(label, *on) { *on = v; } }
        pg.end();
        self.set_stop(stop);
        self.path_and_color(pg);
    }

    fn can_add_vise(&self) -> bool { self.s.vise_fits() && !self.s.setup.models.iter().any(|m| m.shape.is_some()) }
    /// «Morsa pronta»: un clic e la morsa è chiusa sul grezzo, senza file.
    fn vise_button(&mut self, pg: &mut Page, x: f32, y: f32) {
        if self.can_add_vise() && ui::small_btn(pg.ui, pg.cx, pos2(x, y), "vise", None, tr(VISE_LABEL)).0.clicked() && !self.refused_while_placing() {
            self.s.add_vise();
            self.fit_setup(pg.pal(), pg.ui.input(|i| i.time));
        }
    }
    /// Adatta la vista al setup appena cambiato, che la scena non ha ancora letto.
    pub fn fit_setup(&mut self, pal: &Pal, now: f64) {
        self.view.sync(&self.s, &self.prefs.view, pal, now);
        self.view.fit(now);
    }

    fn set_reading(&mut self, r: Reading) {
        self.s.set_reading(r);
    }

    /// In fondo a Setup: percorso utensile e colore del grezzo (il resto della vista è nella barra del viewport).
    fn path_and_color(&mut self, pg: &mut Page) {
        let mut v: ViewSettings = self.prefs.view;
        let sw = |pg: &mut Page, label: &str, b: &mut bool| { if let Some(x) = pg.switch(label, *b) { *b = x; } };
        pg.title(tk!("Percorso utensile"), None, None);
        pg.begin();
        sw(pg, tk!("Mostra percorso"), &mut v.show_path);
        pg.stack();
        let modes = [PathMode::All, PathMode::Done, PathMode::Operation];
        if let Some(i) = pg.segmented("pathmode", &[tr("Tutto"), tr("Eseguito"), tr("Operazione")], modes.iter().position(|m| *m == v.path_mode).unwrap_or(0)) { v.path_mode = modes[i]; }
        pg.stack_end();
        sw(pg, tk!("Movimenti rapidi"), &mut v.show_rapids);
        pg.end();
        pg.title(tk!("Colore grezzo"), None, None);
        pg.begin();
        pg.stack();
        let colors = [ColorMode::Material, ColorMode::Tool, ColorMode::Depth, ColorMode::Compare];
        if let Some(i) = pg.segmented("colormode", &[tr("Materiale"), tr("Utensile"), tr("Profondità"), tr("Confronto")], colors.iter().position(|m| *m == v.color_mode).unwrap_or(1)) { v.color_mode = colors[i]; }
        // I massimi anche qui: la legenda sta nella vista, che può essere chiusa.
        if v.color_mode == ColorMode::Compare {
            pg.small(&match self.compared() {
                Ok(o) if v.show_stock => o.summary(crate::scene::tolerance(&v, o)).into_iter().map(|s| s.1).collect::<Vec<_>>().join(" · "),
                Ok(_) => tr("Il grezzo è nascosto.").into(),
                Err(why) => tr(why).into(),
            });
        }
        pg.stack_end();
        if v.color_mode == ColorMode::Compare {
            if let Some(mm) = pg.field(tr("Tolleranza (mm)"), "compare-tol", f64::from(v.tolerance) / 1000.0) { v.tolerance = (mm.clamp(0.001, 100.0) * 1000.0).round() as u32; }
            if let Ok(o) = self.compared() {
                for note in o.notes(f64::from(v.tolerance) / 1000.0) {
                    pg.gap = false;
                    pg.small(&note);
                    pg.stack_end();
                }
            }
        }
        pg.end();
        if v != self.prefs.view {
            self.prefs.view = v;
            self.s.store.set("view", v);
        }
    }

    // ================= Info =================

    fn info_page(&mut self, pg: &mut Page) {
        let info = self.s.info();
        let pal = pg.cx.pal;
        let p = pg.painter();
        // .hero-dro
        let hero = Rect::from_min_size(pos2(pg.left, pg.y + 6.0), vec2(pg.right - pg.left, 12.0 + 90.0 + 10.0 + 40.0 + 12.0));
        p.rect(hero, 10.0, pal.bg_content, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Outside);
        for (k, a) in ["X", "Y", "Z"].iter().enumerate() {
            let cy = hero.top() + 12.0 + 30.0 * k as f32 + 15.0;
            let v = info.as_ref().map_or(0.0, |i| [i.x, i.y, i.z][k]);
            p.text(pos2(hero.left() + 14.0, cy + 3.0), Align2::LEFT_CENTER, *a, font(12.0, 600), pal.text3);
            p.text(pos2(hero.right() - 14.0, cy), Align2::RIGHT_CENTER, num(v, 3), mono(22.0, 500), pal.text);
        }
        let chips_top = hero.top() + 12.0 + 90.0 + 10.0;
        let cw = (hero.width() - 28.0 - 8.0) / 2.0;
        for (k, (label, unit, value)) in [("F", "mm/min", info.as_ref().map(|i| i.f.clone())), ("S", tr("giri/min"), info.as_ref().map(|i| i.s.clone()))].iter().enumerate() {
            let chip = Rect::from_min_size(pos2(hero.left() + 14.0 + k as f32 * (cw + 8.0), chips_top), vec2(cw, 40.0));
            p.rect_filled(chip, 8.0, pal.fill2);
            // Il di più («180 m/min», «motorizzato») a destra e piccolo; dove non ci sta prende il posto dell'unità, in alto.
            let (value, more) = value.as_deref().unwrap_or("—").split_once(" · ").unwrap_or((value.as_deref().unwrap_or("—"), ""));
            p.text(pos2(chip.left() + 9.0, chip.top() + 6.0 + 14.0 + 8.0), Align2::LEFT_CENTER, value, mono(13.0, 500), pal.text);
            let fits = ui::text_width(&p, value, mono(13.0, 500)) + 6.0 + ui::text_width(&p, more, font(10.5, 400)) <= chip.width() - 18.0;
            let label = if fits { format!("{label} · {unit}") } else { (*label).into() };
            p.text(pos2(chip.left() + 9.0, chip.top() + 6.0 + 7.0), Align2::LEFT_CENTER, label, font(10.5, 400), pal.text2);
            p.text(pos2(chip.right() - 9.0, chip.top() + 6.0 + if fits { 14.0 + 8.0 } else { 7.0 }), Align2::RIGHT_CENTER, more, font(10.5, 400), pal.text2);
        }
        pg.y = hero.bottom() + 12.0;
        pg.begin();
        // Quote macchina, un asse per riga; la X del tornio è sul raggio.
        let (axes, lathe) = (self.s.axes_now(), tm_nc::machines::is_lathe(&self.s.machine));
        for a in &self.s.machine.axes {
            let Some(k) = ["X", "Y", "Z", "A", "B", "C"].iter().position(|n| *n == a.name) else { continue };
            pg.travel(if lathe && k == 0 { tr("X (raggio)") } else { &a.name }, a, axes.map(|q| q[k]));
        }
        pg.end();
        pg.title(tk!("Blocco corrente"), None, None);
        pg.begin();
        pg.sep();
        let text = info.as_ref().map_or(String::new(), |i| i.line_text.clone());
        let job = crate::editor::highlight_wrapped(&text, &pal, pg.right - pg.left - 24.0);
        let galley = p.ctx().fonts_mut(|f| f.layout_job(job));
        let bh = galley.size().y.max(18.0) + 20.0;
        p.rect_filled(Rect::from_min_size(pos2(pg.left, pg.y), vec2(pg.right - pg.left, bh)), egui::CornerRadius { nw: 10, ne: 10, sw: 0, se: 0 }, pal.fill2);
        p.galley(pos2(pg.left + 12.0, pg.y + 10.0), galley, pal.text);
        pg.y += bh;
        pg.row(tr("Riga##programma"), info.as_ref().map_or("—", |i| &i.line));
        pg.row(tr("Movimento"), info.as_ref().map_or("—", |i| &i.motion));
        pg.end();
        pg.title(tk!("Operazione"), None, None);
        pg.begin();
        pg.row(tr("Nome"), info.as_ref().map_or("—", |i| &i.op));
        pg.row(tr("Utensile"), info.as_ref().map_or("—", |i| &i.tool));
        pg.row(tr("Avanzamento"), info.as_ref().map_or("—", |i| &i.op_progress));
        pg.end();
        // Prima l'esito: se il controllo finisce in mezzo, un elenco letto prima darebbe un falso verde.
        let verdict = self.s.verdict();
        let events = self.s.event_list();
        let mut go = None;
        // Problema precedente e successivo, nel titolo.
        let top = pg.y + 16.0 + 7.6 - 11.0;
        for (k, (id, icon, tip)) in [("event-prev", "chevron-up", tr("Problema precedente")), ("event-next", "chevron-down", tr("Problema successivo"))].into_iter().enumerate() {
            if events.is_empty() { break; }
            let near = self.s.next_event(k == 1);
            let r = Rect::from_min_size(pos2(pg.right - 52.0 + 26.0 * k as f32, top), vec2(26.0, 22.0));
            if ui::icon_btn(pg.ui, pg.cx, r, id, icon, false, near.is_some()).on_hover_text(tip).clicked() { go = near; }
        }
        pg.title(tk!("Verifica"), (!events.is_empty()).then(|| events.len().to_string()), None);
        pg.begin();
        // Il verde solo a controllo finito, senza errori e con tutte le verifiche accese.
        let status = match &verdict.outcome {
            Outcome::Done if !verdict.off.is_empty() => Some(("info", pal.text3)),
            Outcome::Done if events.is_empty() => Some(("check", pal.green)),
            Outcome::Done => None,
            Outcome::Empty | Outcome::Off => Some(("info", pal.text3)),
            Outcome::Running(_) => Some(("speed", pal.accent)),
            Outcome::Incomplete(_) => Some(("warning", pal.orange)),
        };
        if let Some((icon, color)) = status {
            let text = verdict.text(events.len(), self.s.blank());
            pg.sep();
            let p = pg.painter();
            pg.cx.icons.paint(&p, icon, pos2(pg.left + 12.0 + 7.0, pg.y + 17.0), 14.0, color);
            let h = text_wrap(&p, pos2(pg.left + 32.0, pg.y + 9.0), &text, font(12.0, 400), pal.text2, pg.right - pg.left - 44.0, 1.35);
            pg.y += h.max(16.0) + 18.0;
        }
        const SHOWN: usize = 200;
        for (k, e) in events.iter().take(SHOWN).enumerate() {
            pg.sep();
            // Il messaggio va a capo: corpi e valore sono in fondo.
            let p = pg.painter();
            let time = fmt_time(e.time);
            let tw = pg.right - 12.0 - ui::text_width(&p, &time, mono(11.5, 400)) - 10.0 - (pg.left + 30.0);
            let text = p.layout(e.label.clone(), font(13.0, 400), pal.text, tw);
            let h = 8.0 + text.size().y + 15.0 + 8.0;
            let row = Rect::from_min_size(pos2(pg.left, pg.y), vec2(pg.right - pg.left, h));
            let r = pg.ui.interact(row, pg.ui.scope_id().with(("event", k)), egui::Sense::click());
            if r.hovered() { p.rect_filled(row, 0.0, pal.fill2); }
            let cy = row.center().y;
            let d = 4.0 * std::f32::consts::SQRT_2;
            let c = pos2(pg.left + 12.0 + 4.0, cy);
            if e.travel {
                p.add(Shape::convex_polygon(vec![pos2(c.x, c.y - d), pos2(c.x + d, c.y), pos2(c.x, c.y + d), pos2(c.x - d, c.y)], pal.orange, Stroke::NONE));
            } else {
                p.circle_filled(c, 4.0, pal.red);
            }
            p.text(pos2(pg.right - 12.0, cy), Align2::RIGHT_CENTER, &time, mono(11.5, 400), pal.text2);
            let below = pg.y + 8.0 + text.size().y + 7.5;
            p.galley(pos2(pg.left + 30.0, pg.y + 8.0), text, pal.text);
            text_clip(&p, pos2(pg.left + 30.0, below), Align2::LEFT_CENTER, &e.detail, font(11.0, 400), pal.text2, tw);
            if r.clicked() { go = Some((e.time, e.line)); }
            pg.y += h;
        }
        if events.len() > SHOWN { pg.row(&trf!("Altri {} non mostrati", events.len() - SHOWN), ""); }
        pg.end();
        let save = ui::small_btn(pg.ui, pg.cx, pos2(pg.left, pg.y + 8.0), "report", Some("download"), tr("Salva rapporto…")).0.clicked();
        pg.y += 8.0 + 24.0;
        let lists = [(tr("Controllati"), &verdict.checked), (tr("Non controllati"), &verdict.unchecked)];
        let notes: Vec<String> = lists.iter().filter(|(_, l)| !l.is_empty()).map(|(t, l)| format!("{t}: {}.", l.iter().map(|x| tr(x)).collect::<Vec<_>>().join("; "))).collect();
        if !notes.is_empty() { pg.foot(&notes.join("\n")); }
        pg.title(tk!("Stato modale"), None, None);
        pg.begin();
        pg.row(tr("Piano##modale"), info.as_ref().map_or("—", |i| &i.plane));
        pg.row(tr("Quote##modale"), info.as_ref().map_or("—", |i| &i.abs));
        pg.row(tr("Origine pezzo"), info.as_ref().map_or("—", |i| &i.wcs));
        pg.row(tr("Refrigerante"), info.as_ref().map_or("—", |i| &i.coolant));
        pg.row(tr("Compensazione raggio"), info.as_ref().map_or("—", |i| &i.comp));
        pg.end();
        if let Some((time, line)) = go {
            self.s.goto_event(time);
            self.editor.reveal(line);
        }
        if save { self.save_report(); }
    }

    // ================= Statistiche =================

    fn stats_page(&mut self, pg: &mut Page) {
        let pal = pg.cx.pal;
        let program = &self.s.program;
        let st = &program.stats;
        // I cambi sono già nel tempo totale (`retime`).
        let change = program.change_time * program.operations.len() as f64;
        let total = if st.total_time > 0.0 { st.total_time } else { 1.0 };
        let p = pg.painter();
        // La legenda va a capo se non sta in una riga.
        let legend = [(tr("Lavoro##tempo"), st.cut_time, pal.accent), (tr("Rapidi"), st.rapid_time, pal.orange), (tr("Cambi##utensile"), change, crate::theme::hex(0xaf52de))];
        let item_w = |label: &str, t: f64| 13.0 + ui::text_width(&p, label, font(11.0, 400)) + 4.0 + ui::text_width(&p, &fmt_time(t), font(11.0, 400));
        let more = if legend.iter().map(|(l, t, _)| item_w(l, *t)).sum::<f32>() + 2.0 * 14.0 > pg.right - pg.left - 28.0 { 18.0 } else { 0.0 };
        let hero = Rect::from_min_size(pos2(pg.left, pg.y + 6.0), vec2(pg.right - pg.left, 14.0 + 13.0 + 4.0 + 33.0 + 4.0 + 14.0 + 4.0 + 14.0 + 14.0 + more));
        p.rect(hero, 10.0, pal.bg_content, Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Outside);
        let mut y = hero.top() + 14.0;
        p.text(pos2(hero.left() + 14.0, y + 6.5), Align2::LEFT_CENTER, tr("Tempo stimato"), font(11.0, 500), pal.text2);
        y += 13.0 + 4.0;
        p.text(pos2(hero.left() + 14.0, y + 16.5), Align2::LEFT_CENTER, fmt_time(st.total_time), font(30.0, 600), pal.text);
        y += 33.0 + 4.0 + 8.0;
        let bar = Rect::from_min_size(pos2(hero.left() + 14.0, y), vec2(hero.width() - 28.0, 6.0));
        p.rect_filled(bar, 3.0, pal.fill);
        let parts = [(st.cut_time, pal.accent), (st.rapid_time, pal.orange), (change, crate::theme::hex(0xaf52de))];
        let usable = bar.width() - 4.0;
        let mut x = bar.left();
        for (t, c) in parts {
            let w = usable * (t / total) as f32;
            if w > 0.0 { p.rect_filled(Rect::from_min_size(pos2(x, bar.top()), vec2(w, 6.0)), 0.0, c); }
            x += w + 2.0;
        }
        y += 6.0 + 4.0;
        let mut lx = hero.left() + 14.0;
        for (label, t, c) in legend {
            if lx + item_w(label, t) > hero.right() - 13.0 { (lx, y) = (hero.left() + 14.0, y + 18.0); }
            let cy = y + 7.0;
            p.rect_filled(Rect::from_min_size(pos2(lx, cy - 4.0), vec2(8.0, 8.0)), 2.0, c);
            let r = p.text(pos2(lx + 13.0, cy), Align2::LEFT_CENTER, label, font(11.0, 400), pal.text2);
            let r2 = p.text(pos2(r.right() + 4.0, cy), Align2::LEFT_CENTER, fmt_time(t), font(11.0, 400), pal.text);
            lx = r2.right() + 14.0;
        }
        pg.y = hero.bottom();

        pg.title(tk!("Tempo per utensile"), None, None);
        pg.begin();
        let max_time = program.tools.iter().map(|t| t.time).fold(1e-9, f64::max);
        for (i, t) in program.tools.iter().enumerate() {
            pg.sep();
            let p = pg.painter();
            let color = crate::theme::tool_color(i);
            let cy = pg.y + 8.0 + 9.0;
            let chip = chip(&p, pos2(pg.left + 12.0, cy), &format!("T{}", tm_nc::js::fmt(t.hint.num)), color);
            let em = p.text(pos2(pg.right - 12.0, cy), Align2::RIGHT_CENTER, fmt_time(t.time), font(13.0, 400), pal.text2);
            text_clip(&p, pos2(chip.right() + 10.0, cy), Align2::LEFT_CENTER, &tm_nc::tools::tool_name(&self.s.defs[i].name), font(13.0, 400), pal.text, em.left() - 10.0 - chip.right() - 10.0);
            let track = Rect::from_min_max(pos2(chip.right() + 10.0, cy + 9.0 + 4.0), pos2(pg.right - 12.0, cy + 9.0 + 8.0));
            p.rect_filled(track, 2.0, pal.fill);
            p.rect_filled(Rect::from_min_size(track.min, vec2(track.width() * (t.time / max_time) as f32, 4.0)), 2.0, color);
            pg.y += 8.0 + 18.0 + 4.0 + 4.0 + 8.0;
        }
        pg.end();
        pg.title(tk!("Percorso##utensile"), None, None);
        pg.begin();
        pg.row(tr("Lunghezza in lavoro"), &fmt_len(st.cut_length));
        pg.row(tr("Lunghezza in rapido"), &fmt_len(st.rapid_length));
        pg.row(tr("Movimenti"), &f1(st.moves as f64));
        pg.row(tr("Righe##programma"), &f1(program.lines.len() as f64));
        pg.row(tr("Cambi utensile"), &f1(program.operations.len() as f64));
        pg.end();
        pg.title(tk!("Ingombro percorso"), None, None);
        pg.begin();
        let b = st.bounds;
        for (i, a) in ["X", "Y", "Z"].iter().enumerate() {
            pg.row(a, &if b.min[i] < f64::INFINITY { format!("{} … {}", num(b.min[i], 2), num(b.max[i], 2)) } else { "—".into() });
        }
        pg.end();
        let sim = self.s.sim.as_ref().map(|sim| (sim.status(), sim.shown().1.map(|m| m.volume), sim.cut_count));
        let vol = |mm3: f64| format!("{} cm³", f1(mm3 / 1000.0));
        pg.title(tk!("Materiale"), None, None);
        pg.begin();
        let (v0, cut) = sim.as_ref().map_or((0.0, 0.0), |(st, shown, _)| (st.initial, shown.map_or(0.0, |v| (st.initial - v).max(0.0))));
        let some = sim.is_some();
        pg.row(tr("Volume iniziale"), &if some { vol(v0) } else { "—".into() });
        pg.row(tr("Asportato"), &if some { format!("{} · {}%", vol(cut), f1(if v0 > 0.0 { cut / v0 * 100.0 } else { 0.0 })) } else { "—".into() });
        pg.row(tr("Restante"), &if some { vol(v0 - cut) } else { "—".into() });
        pg.end();
        pg.title(tk!("Simulazione"), None, None);
        pg.begin();
        match &sim {
            Some((st, _, cuts)) => {
                pg.row(tr("Motore##simulazione"), tr("Mesh nativa"));
                pg.row(tr("Passate##tagli"), &f1(*cuts as f64));
                let pre = if st.error.is_some() { tr("Interrotto").into() } else if st.done { format!("{} ms", st.build_ms.round()) } else { format!("{}%", (st.progress * 100.0).round()) };
                pg.row(tr("Precalcolo"), &pre);
                pg.row(tr("Fotogrammi"), &format!("{} · {} MB", f1(st.frames as f64), f1((st.bytes as f64 / 1_048_576.0).round())));
            }
            None => {
                pg.row(tr("Motore##simulazione"), "—");
                pg.row(tr("Precalcolo"), "—");
            }
        }
        pg.end();
    }
}

/// Un nome in mezzo alla frase: minuscolo, ma non in tedesco.
pub fn lower(s: &str) -> String { if lang() == Lang::De { s.into() } else { s.to_lowercase() } }

/// `.chip`: etichetta T1 bianca sul colore dell'utensile, alta 20, larga almeno 26.
pub fn chip(p: &Painter, left_center: egui::Pos2, text: &str, color: Color32) -> Rect {
    let galley = p.layout_no_wrap(text.to_owned(), font(10.5, 600), Color32::WHITE);
    let r = Rect::from_min_size(pos2(left_center.x, left_center.y - 10.0), vec2((galley.size().x + 10.0).max(26.0), 20.0));
    p.rect(r, 6.0, color, Stroke::new(0.5, Color32::from_black_alpha(31)), egui::StrokeKind::Inside);
    p.galley(r.center() - galley.size() / 2.0, galley, Color32::WHITE);
    r
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Corse residue: dentro, sul limite, oltre; e fuori corsa lo stesso valore dell'avviso.
    #[test]
    fn travel_left() {
        let machine = tm_nc::machines::find_machine(Some("base-3d-5x-ac"), &tm_nc::machines::empty_machine_library());
        let of = |name: &str, f: &dyn Fn(&Axis) -> f64| { let a = tm_nc::machines::axis(&machine, name).unwrap(); left_to_limit(a, f(a)) };
        assert_eq!(of("Z", &|a| a.max - 38.0), ("mancano 38 mm".into(), false));
        assert_eq!(of("Z", &|a| a.min + 0.05), ("mancano 0,05 mm".into(), false));
        assert_eq!((of("Z", &|a| a.max), of("Z", &|a| a.min)), (("mancano 0 mm".into(), false), ("mancano 0 mm".into(), false)));
        assert_eq!(of("X", &|a| a.max + 0.0004), ("mancano 0 mm".into(), false));
        assert_eq!(of("Z", &|a| a.min - 3.2), ("oltre di 3,2 mm".into(), true));
        assert_eq!(of("A", &|a| a.max + 5.0), ("oltre di 5°".into(), true));
        assert_eq!(of("C", &|_| 4000.0), ("continuo".into(), false));

        let mut s = crate::session::Session::new(crate::store::temp_store("travel-left"));
        s.set_machine(machine.clone(), true);
        s.open_program("G0 X0. Y0. Z50.\nX5000.\nX0.\n".into(), "x.nc".into(), None, None);
        let t = s.program.moves[s.program.line_last[1] as usize].t1;
        s.set_time(t - 1e-9);
        let (text, over) = left_to_limit(tm_nc::machines::axis(&s.machine, "X").unwrap(), s.axes_now().unwrap()[0]);
        assert!(over && s.issues.iter().any(|i| i.message == format!("X oltre il finecorsa positivo di {}", text.strip_prefix("oltre di ").unwrap())), "{text} {:?}", s.issues);
    }
}
