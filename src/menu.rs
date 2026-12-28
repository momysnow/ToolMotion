//! Menu a comparsa ancorato a un controllo (`components/Menu.tsx`): intestazioni, separatori, voci con icona,
//! descrizione e scorciatoia. Una voce scelta restituisce la sua azione; l'app la esegue dopo il disegno.

use egui::{Align2, Color32, Order, Pos2, Rect, Sense, Stroke, Ui, pos2, vec2};

use crate::menu_bar::Entry;
use crate::ui::{Cx, font, text_clip, text_width};

/// Azioni dei menu e dei controlli che cambiano lo stato dell'app (eseguite da `App::run`).
#[derive(Clone, Debug, PartialEq)]
pub enum Action {
    OpenSample(usize),
    OpenFile,
    Dialect(tm_nc::nc::dialect::Dialect),
    Nc(&'static str),
    Renumber,
    GotoWarning(usize),
    StopOn(crate::session::StopOn),
    ModelPlace(String),
    ModelRole(String, tm_nc::models::ModelRole),
    ModelDuplicate(String),
    ModelRemove(String),
    CompareOriginal,
    CompareSaved,
    CompareFile,
    CompareSample(usize),
    /// Voce di un menu a tendina (`App::select`).
    Pick(egui::Id, usize),
    ImportToolsJson,
    /// Importa utensili con il plugin di quella cartella, nella libreria indicata.
    ImportToolsPlugin(String, String),
    PluginsFolder,
    /// Un comando della barra dei menu, con il suo id.
    Command(String),
}
impl Action {
    /// Tocca i modelli del setup, o li cambia tutti aprendo un altro programma.
    pub fn changes_models(&self) -> bool {
        matches!(self, Action::ModelPlace(_) | Action::ModelRole(..) | Action::ModelDuplicate(_) | Action::ModelRemove(_) | Action::OpenSample(_) | Action::OpenFile)
    }
}

pub enum Item {
    Header(String),
    Sep,
    Entry { label: String, detail: Option<String>, icon: Option<&'static str>, shortcut: Option<String>, action: Action },
}

impl Item {
    pub fn entry(label: impl Into<String>, icon: Option<&'static str>, action: Action) -> Item {
        Item::Entry { label: label.into(), detail: None, icon, shortcut: None, action }
    }
    pub fn detailed(label: impl Into<String>, detail: impl Into<String>, icon: Option<&'static str>, action: Action) -> Item {
        Item::Entry { label: label.into(), detail: Some(detail.into()), icon, shortcut: None, action }
    }
}

pub struct Menu {
    /// Il controllo che l'ha aperto: un clic lì lo richiude (lo gestisce il controllo).
    pub anchor: Rect,
    pub items: Vec<Item>,
    pub up: bool,
    pub right: bool,
    pub min_width: f32,
}

impl Menu {
    pub fn down(anchor: Rect, items: Vec<Item>, min_width: f32) -> Menu { Menu { anchor, items, up: false, right: false, min_width } }
}

/// Le voci di un menu della riga in cima; un sottomenu diventa un gruppo con la sua intestazione.
pub fn bar_items(entries: Vec<Entry>) -> Vec<Item> {
    entries.into_iter().flat_map(|e| match e {
        Entry::Sep => vec![Item::Sep],
        Entry::Item { id, label, key } => vec![Item::Entry { label, detail: None, icon: None, shortcut: key.map(crate::ui::keys_label), action: Action::Command(id) }],
        Entry::Sub(title, v) => [Item::Sep, Item::Header(title)].into_iter().chain(bar_items(v).into_iter().filter(|i| !matches!(i, Item::Sep))).collect(),
    }).collect()
}

pub enum Outcome { Open, Close, Chosen(Action) }

const PAD: f32 = 5.0;

/// Larghezza massima: le etichette più lunghe (gli avvisi di lettura) vanno a capo.
const MAX_WIDTH: f32 = 560.0;

fn shortcut_width(p: &egui::Painter, shortcut: Option<&str>) -> f32 { shortcut.map_or(0.0, |k| 10.0 + text_width(p, k, font(11.0, 500))) }

/// L'etichetta di una voce in un menu largo `width` e la sua altezza (16 punti per riga).
fn label_galley(p: &egui::Painter, label: &str, shortcut: Option<&str>, width: f32, color: Color32) -> (std::sync::Arc<egui::Galley>, f32) {
    let g = p.layout(label.to_owned(), font(13.0, 500), color, width - 38.0 - shortcut_width(p, shortcut) - 10.0);
    let h = 16.0 * g.rows.len() as f32;
    (g, h)
}

fn height(p: &egui::Painter, it: &Item, width: f32) -> f32 {
    match it {
        Item::Header(_) => 6.0 + 14.0 + 4.0,
        Item::Sep => 11.0,
        Item::Entry { label, detail, shortcut, .. } => 7.0 + label_galley(p, label, shortcut.as_deref(), width, Color32::WHITE).1 + if detail.is_some() { 1.0 + 14.0 } else { 0.0 } + 7.0,
    }
}

/// Dove sta un menu che vorrebbe essere grande `total`: sempre dentro lo schermo, più basso (e con scorrimento) se non ci sta.
fn place(menu: &Menu, total: egui::Vec2, screen: Rect) -> Rect {
    let size = vec2(total.x, total.y.min(screen.height() - 16.0));
    let left = if menu.right { menu.anchor.right() - size.x } else { menu.anchor.left() };
    let top = if menu.up { menu.anchor.top() - size.y - 6.0 } else { (menu.anchor.bottom() + 6.0).min(screen.bottom() - size.y - 8.0) };
    Rect::from_min_size(pos2(left.min(screen.right() - size.x - 8.0).max(8.0), top.max(8.0)), size)
}

/// Disegna il menu sopra tutto e ne gestisce clic ed Esc.
pub fn show(ui: &Ui, cx: &Cx, menu: &Menu) -> Outcome {
    let pal = cx.pal;
    let screen = ui.ctx().content_rect();
    let p = ui.painter();
    let mut width = menu.min_width.max(260.0) - 2.0 * PAD;
    for it in &menu.items {
        if let Item::Entry { label, detail, shortcut, .. } = it {
            let text = text_width(p, label, font(13.0, 500)).max(detail.as_deref().map_or(0.0, |d| text_width(p, d, font(11.0, 400))));
            // Un punto in più: con la larghezza esatta l'arrotondamento manderebbe a capo l'ultima parola.
            width = width.max(10.0 + 18.0 + 10.0 + text + shortcut_width(p, shortcut.as_deref()) + 10.0 + 1.0);
        }
    }
    let width = width.min(MAX_WIDTH).min(screen.width() - 26.0);
    let inner = menu.items.iter().map(|it| height(p, it, width)).sum::<f32>();
    let rect = place(menu, vec2(width + 2.0 * PAD, inner + 2.0 * PAD), screen);
    let mut outcome = Outcome::Open;
    egui::Area::new(ui.scope_id().with("tm-menu")).order(Order::Tooltip).fixed_pos(rect.min).show(ui.ctx(), |ui| {
        // L'area copre il menu: la rotella non deve finire al codice o alla vista sotto.
        ui.expand_to_include_rect(rect);
        let p = ui.painter();
        p.add(egui::Shadow { offset: [0, 18], blur: 50, spread: 0, color: Color32::from_black_alpha(if pal.dark { 140 } else { 41 }) }.as_shape(rect, egui::CornerRadius::same(12)));
        p.rect(rect, 12.0, crate::theme::mix(pal.glass, pal.bg_elevated, 0.0).gamma_multiply(1.0), Stroke::new(0.5, pal.glass_border), egui::StrokeKind::Inside);
        // Il vetro del menu è quasi opaco: sopra al codice e alla vista resta leggibile.
        p.rect_filled(rect.shrink(0.5), 12.0, pal.bg_elevated.gamma_multiply(0.94));
        let mut list = ui.new_child(egui::UiBuilder::new().max_rect(rect.shrink2(vec2(0.0, PAD))));
        egui::ScrollArea::vertical().auto_shrink([false, false]).show(&mut list, |ui| {
            let p = ui.painter().clone();
            let mut y = ui.cursor().top();
            ui.allocate_space(vec2(rect.width(), inner));
            let (x0, x1) = (rect.left() + PAD, rect.right() - PAD);
            for (i, it) in menu.items.iter().enumerate() {
                let h = height(&p, it, width);
                let row = Rect::from_x_y_ranges(x0..=x1, y..=y + h);
                match it {
                    Item::Header(text) => {
                        p.text(pos2(x0 + 10.0, y + 6.0 + 7.0), Align2::LEFT_CENTER, text, font(11.0, 600), pal.text3);
                    }
                    Item::Sep => {
                        p.hline(x0 + 8.0..=x1 - 8.0, y + 5.5, Stroke::new(1.0, pal.sep_strong));
                    }
                    Item::Entry { label, detail, icon, shortcut, action } => {
                        let r = ui.interact(row, ui.scope_id().with(("item", i)), Sense::click());
                        let hot = r.hovered();
                        if hot {
                            p.rect_filled(row, 7.0, pal.accent);
                        }
                        let (fg, fg2) = if hot { (pal.on_accent, pal.on_accent.gamma_multiply(0.85)) } else { (pal.text, pal.text2) };
                        if let Some(icon) = icon {
                            cx.icons.paint(&p, icon, pos2(x0 + 10.0 + 8.0, row.center().y), 16.0, fg2);
                        }
                        let tx = x0 + 10.0 + 18.0 + 10.0;
                        let (g, gh) = label_galley(&p, label, shortcut.as_deref(), width, fg);
                        p.galley(pos2(tx, y + 7.0 + (gh - g.size().y) / 2.0), g, fg);
                        if let Some(d) = detail { text_clip(&p, pos2(tx, y + 7.0 + gh + 1.0 + 7.0), Align2::LEFT_CENTER, d, font(11.0, 400), fg2, x1 - 10.0 - tx); }
                        if let Some(k) = shortcut {
                            p.text(pos2(x1 - 10.0, row.center().y), Align2::RIGHT_CENTER, k, font(11.0, 500), if hot { fg2 } else { pal.text3 });
                        }
                        if r.clicked() {
                            outcome = Outcome::Chosen(action.clone());
                        }
                    }
                }
                y += h;
            }
        });
    });
    if !matches!(outcome, Outcome::Open) {
        return outcome;
    }
    let pressed_outside = ui.input(|i| i.pointer.any_pressed() && i.pointer.interact_pos().is_some_and(|q: Pos2| !rect.contains(q) && !menu.anchor.contains(q)));
    if pressed_outside || ui.input(|i| i.key_pressed(egui::Key::Escape)) {
        return Outcome::Close;
    }
    outcome
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Un avviso più largo della finestra (e una lista più alta) non fa cadere l'app: il menu va a capo e resta dentro.
    #[test]
    fn long_warnings_stay_on_screen() {
        let ctx = egui::Context::default();
        let (pal, icons) = (crate::theme::light(), crate::ui::Icons::new());
        let screen = Rect::from_min_size(Pos2::ZERO, vec2(760.0, 520.0));
        let anchor = Rect::from_min_size(pos2(300.0, 498.0), vec2(70.0, 20.0));
        for rows in [1, 40] {
            let items = (0..rows).map(|_| Item::detailed("Assi rotativi A/B/C ".repeat(20), "Riga 1", Some("warning"), Action::GotoWarning(0))).collect();
            let menu = Menu { anchor, items, up: true, right: true, min_width: 320.0 };
            let input = egui::RawInput { screen_rect: Some(screen), ..Default::default() };
            ctx.run_ui(input, |ui| {
                let p = ui.painter();
                let h = height(p, &menu.items[0], MAX_WIDTH);
                assert!(h > 7.0 + 2.0 * 16.0 + 15.0 + 7.0, "va a capo: {h}");
                assert!(screen.contains_rect(place(&menu, vec2(MAX_WIDTH, h * rows as f32), screen)));
                assert!(matches!(show(ui, &Cx { pal: &pal, icons: &icons }, &menu), Outcome::Open));
            }).textures_delta.clear();
        }
        assert_eq!(place(&Menu::down(anchor, vec![], 0.0), vec2(1300.0, 100.0), screen).left(), 8.0);
    }

    /// Fermate mentre si posiziona un modello; i menu della finestra stessa (`Pick`) restano.
    #[test]
    fn actions_stopped_while_placing() {
        let id = String::new;
        assert!([Action::ModelPlace(id()), Action::ModelRole(id(), Default::default()), Action::ModelDuplicate(id()), Action::ModelRemove(id()), Action::OpenSample(0), Action::OpenFile].iter().all(Action::changes_models));
        assert!(![Action::Pick(egui::Id::NULL, 0), Action::Renumber].iter().any(Action::changes_models));
    }
}
