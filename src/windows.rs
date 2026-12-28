//! Le finestre dell'app (`WindowsHost.tsx`): pila di finestre modali sopra la finestra principale.

use egui::{Context, Id, Rect, Ui};
use serde::{Deserialize, Serialize};
use tm_nc::models::{Bounds, Model, ModelRole, ModelTransform, ROLES, Shape, ViseAxis, box_point, model_bounds};
use tm_nc::feeds::{Scaled, scale_feeds};
use tm_nc::i18n::{dec, tr};
use tm_nc::nc_commands::{Context as NcContext, RenumberOptions, references, renumber, renumber_program};
use tm_nc::setup::StockMode;
use tm_nc::{tk, trf};

use crate::App;
use crate::format::{f1, f3};
use crate::forms::{self, Btn, Form, Modal};
use crate::menu::{Action, Item, Menu};
use crate::scene::{Picked, Spot};
use crate::session::{Session, ToastKind};
use crate::theme::Pal;
use crate::ui::{Cx, Seg};

pub enum Win {
    Confirm(Confirm),
    Tools(Box<crate::tools_window::Tools>),
    ToolEditor(Box<crate::tools_window::ToolEditor>),
    LibraryName(crate::tools_window::LibraryName),
    Machines(Box<crate::machines_window::Machines>),
    MachineEditor(Box<crate::machines_window::MachineEditor>),
    Renumber(RenumberPrefs),
    Feeds(Box<Feeds>),
    Origin(Origin),
    Placement(Box<Placement>),
    About,
    Settings,
}

/// Domanda di conferma (`session.confirm`) e quello che si fa se la risposta è sì.
pub struct Confirm { pub title: String, pub message: String, pub confirm: String, pub destructive: bool, pub then: Then }

pub enum Then {
    RemoveModel(String),
    DeleteToolLibrary(String),
    DeleteTool(String),
    DeleteMachineLibrary(String),
    DeleteMachine(String),
    Open { text: String, name: String, sample: Option<usize>, file: Option<(std::path::PathBuf, bool)> },
    /// Chiudere la finestra senza salvare.
    Quit,
}

/// Opzioni salvate nella preferenza `renumber`.
#[derive(Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase", default)]
pub struct RenumberPrefs { pub start: f64, pub step: f64, pub digits: f64, pub skip_comments: bool, pub only_missing: bool }
impl Default for RenumberPrefs {
    fn default() -> Self { RenumberPrefs { start: 10.0, step: 10.0, digits: 0.0, skip_comments: true, only_missing: false } }
}

/// Avanzamenti e giri in percentuale: si parte sempre da 100, e `seen` è l'esito mostrato, per quelle percentuali e quel testo.
pub struct Feeds { pub feed: f64, pub speed: f64, seen: Option<((f64, f64, u64), Result<Scaled, String>)> }

pub struct Origin {
    pub label: String, pub model_id: String, pub ix: u8, pub iy: u8, pub iz: u8,
    /// Si aspetta un clic nella vista: intanto la finestra è nascosta.
    pub picking: bool,
    /// Il punto cliccato, nel sistema del pezzo, e se è un vertice; vale al posto di quello del modello.
    pub clicked: Option<([f64; 3], bool)>,
}

/// Posizionamento di un modello (`PlacementWindow.tsx`); il modello in lavorazione è `Session::preview`.
pub struct Placement {
    is_new: bool,
    /// Copia di un modello del setup, che ci entra solo con «Aggiungi al setup».
    copy: bool,
    before_role: ModelRole,
    before_name: String,
    start: ModelTransform,
    name: String,
    role: ModelRole,
    inches: bool,
    rot: [f64; 3],
    align: bool,
    ix: u8,
    iy: u8,
    iz: u8,
    target: String,
    off: [f64; 3],
    /// La morsa pronta: qui si cambiano le sue misure, il posto è quello del grezzo.
    shape: Option<Shape>,
    applied: String,
}

/// Allineamento salvato nella preferenza `placement`.
#[derive(Clone, Serialize, Deserialize)]
#[serde(default)]
struct PlacePrefs { ix: u8, iy: u8, iz: u8, target: String }
impl Default for PlacePrefs { fn default() -> Self { PlacePrefs { ix: 1, iy: 1, iz: 2, target: "G54".into() } } }

impl Placement {
    fn new(model: &Model, is_new: bool, s: &Session) -> Placement {
        let saved: PlacePrefs = s.store.get("placement", PlacePrefs::default());
        let target = if s.wcs_labels().contains(&saved.target) { saved.target } else { "G54".into() };
        let role = if is_new { proposed_role(&model.name, tm_nc::machines::is_lathe(&s.machine)) } else { model.role };
        Placement {
            is_new, copy: false, before_role: model.role, before_name: model.name.clone(), start: model.transform, name: tr(&model.name).into(), role,
            inches: model.transform.scale == 25.4, rot: model.transform.rotation, align: false, ix: saved.ix, iy: saved.iy, iz: saved.iz, target, off: [0.0; 3],
            shape: model.shape, applied: String::new(),
        }
    }

    /// Una copia di `model` accanto all'originale: stessa mesh e stessa posizione, spostata in X della sua larghezza.
    fn copy_of(model: &Model, s: &Session) -> (Model, Placement) {
        let id = tm_nc::js::uid();
        let m = Model { name: s.free_name(&model.name, &id), id, visible: true, ..model.clone() };
        let b = model_bounds(&m.mesh, &m.transform, true);
        let w = Placement { copy: true, off: [b.max[0] - b.min[0], 0.0, 0.0], ..Placement::new(&m, false, s) };
        (m, w)
    }

    /// Porta nel modello i valori della finestra, sempre a partire dalla trasformazione iniziale.
    fn apply(&self, s: &Session, m: &mut Model) {
        let name: String = self.name.trim().chars().take(120).collect();
        m.name = if name.is_empty() || name == tr(&self.before_name) { self.before_name.clone() } else { name };
        m.role = self.role;
        if let Some(shape) = self.shape { (m.shape, m.mesh) = (self.shape, shape.mesh(&s.stock)); return; }
        let same_unit = self.inches == (self.start.scale == 25.4);
        m.transform = ModelTransform { rotation: self.rot, scale: if same_unit { self.start.scale } else if self.inches { 25.4 } else { 1.0 }, ..self.start };
        if self.align {
            s.align_model_to(m, self.ix, self.iy, self.iz, &self.target);
        } else {
            // Rotazione e unità tengono fermo il centro; in un file nuovo l'unità scala anche la distanza dallo zero.
            let from = ModelTransform { scale: if self.is_new { m.transform.scale } else { self.start.scale }, ..self.start };
            let [a, b] = [from, m.transform].map(|t| box_point(&model_bounds(&m.mesh, &t, false), 1, 1, 1));
            for i in 0..3 { m.transform.position[i] += a[i] - b[i]; }
        }
        for i in 0..3 { m.transform.position[i] += self.off[i]; }
    }

    /// Il grezzo sotto cui mettere il modello, se ha spessore e non è il modello stesso.
    fn stock_above(&self, s: &Session) -> Option<Bounds> {
        let itself = self.role == ModelRole::Stock || (!self.is_new && self.before_role == ModelRole::Stock && s.setup.stock_mode == StockMode::Model);
        (!itself && (0..3).all(|i| s.stock.max[i] > s.stock.min[i])).then_some(s.stock)
    }

    /// Sopra del modello sul fondo del grezzo, centrato in XY: restano numeri da correggere a mano.
    fn under(&mut self, stock: &Bounds) {
        (self.align, self.ix, self.iy, self.iz, self.target) = (true, 1, 1, 2, "G54".into());
        self.off = box_point(stock, 1, 1, 0);
    }
}

/// Il primo (grezzo da modello) è solo delle frese, l'ultimo (griffa da ripetere attorno all'asse) solo dei torni.
const ROLE_ORDER: [ModelRole; 4] = [ModelRole::Stock, ModelRole::Fixture, ModelRole::Part, ModelRole::Jaw];

/// Ruolo proposto per un file appena importato, dal nome e dal tipo di macchina.
fn proposed_role(name: &str, lathe: bool) -> ModelRole {
    let name = name.to_lowercase();
    // «raw» solo a inizio parola: è anche dentro «drawing».
    let raw = name.split(|c: char| !c.is_alphanumeric()).any(|w| w.starts_with("raw"));
    let stock = raw || ["grezzo", "stock", "rohteil"].iter().any(|k| name.contains(k));
    match (stock, lathe) {
        // La barra del tornio viene dal programma: un suo modello si guarda soltanto, da griffa darebbe urti falsi.
        (true, true) => ModelRole::Part,
        (true, false) => ModelRole::Stock,
        (false, true) => ModelRole::Jaw,
        (false, false) => ModelRole::Fixture,
    }
}

/// Le quote di un punto; `only_z`: sul tornio conta la sola Z.
pub fn point_text(p: [f64; 3], only_z: bool) -> String {
    // `f3` scrive «-0», come Intl, anche per −1e-14.
    let [x, y, z] = p.map(|v| Some(f3(v)).filter(|t| t != "-0").unwrap_or("0".into()));
    if only_z { format!("Z {z}") } else { format!("X {x} · Y {y} · Z {z}") }
}

/// La misura fra due punti, in due righe: tre decimali solo fra due vertici di modelli importati, altrove la superficie è
/// approssimata.
/// Tornio: il diametro viene dal raggio, perché si clicca a un angolo qualunque; la distanza resta quella in linea retta.
pub fn measure_text((a, corner_a, on_a): Spot, (b, corner_b, on_b): Spot, lathe: bool) -> String {
    let exact = corner_a && corner_b && [on_a, on_b] == [Picked::Model; 2];
    let mm = |v: f64| {
        let t = dec(tm_nc::js::fixed(v.abs(), if exact { 3 } else { 2 }));
        if v < 0.0 && t.contains(|c| matches!(c, '1'..='9')) { format!("−{t}") } else { t }
    };
    let d = [0, 1, 2].map(|k| b[k] - a[k]);
    let across = if lathe { format!("ΔØ {}", mm(2.0 * (b[0].hypot(b[1]) - a[0].hypot(a[1])))) } else { format!("ΔX {} · ΔY {}", mm(d[0]), mm(d[1])) };
    format!("{}{}\n{across} · ΔZ {}", if exact { "" } else { "≈ " }, trf!("Distanza {} mm", mm(d[0].hypot(d[1]).hypot(d[2]))), mm(d[2]))
}

pub const MIN_MID_MAX: [&str; 3] = [tk!("Min"), tk!("Centro"), tk!("Max")];
pub const Z_POS: [&str; 3] = [tk!("Sotto"), tk!("Centro"), tk!("Sopra")];

impl App {
    pub fn push_window(&mut self, w: Win) {
        // Le finestre tengono indici del programma: non deve cambiare sotto.
        self.flush_editor();
        // Con una finestra aperta Esc non arriva alla misura.
        self.stop_measure();
        static SERIAL: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        self.windows.push((SERIAL.fetch_add(1, std::sync::atomic::Ordering::Relaxed), w));
    }

    pub fn confirm(&mut self, title: &str, message: String, confirm: &str, destructive: bool, then: Then) {
        self.push_window(Win::Confirm(Confirm { title: title.into(), message, confirm: confirm.into(), destructive, then }));
    }

    /// La finestra sta per chiudersi (pulsante, ⌘Q): con modifiche non salvate la chiusura si ferma e si chiede conferma,
    /// come la finestra `close` della prima versione.
    pub fn close_requested(&mut self) {
        if self.closing { return; }
        self.flush_editor();
        if !self.s.dirty() { return; }
        self.ctx.send_viewport_cmd(egui::ViewportCommand::CancelClose);
        if self.windows.iter().any(|(_, w)| matches!(w, Win::Confirm(c) if matches!(c.then, Then::Quit))) { return; }
        let name = if self.s.file_name.is_empty() { tr("programma") } else { &self.s.file_name };
        let message = trf!("Le modifiche a «{}» non sono state salvate. Se chiudi adesso andranno perse.", name);
        self.confirm(tr("Modifiche non salvate"), message, tr("Chiudi senza salvare"), true, Then::Quit);
    }

    /// Apre un programma; se quello aperto ha modifiche non salvate chiede prima conferma (`openProgram`).
    pub fn open_program(&mut self, text: String, name: String, sample: Option<usize>, file: Option<(std::path::PathBuf, bool)>) {
        self.flush_editor();
        if self.s.dirty() {
            let message = trf!("Le modifiche a «{}» andranno perse.", self.s.file_name);
            self.confirm(tr("Modifiche non salvate"), message, tr("Apri comunque"), true, Then::Open { text, name, sample, file });
        } else {
            self.s.open_program(text, name, sample, file);
        }
    }

    pub fn open_renumber(&mut self) { self.push_window(Win::Renumber(self.s.store.get("renumber", RenumberPrefs::default()))); }

    pub fn open_feeds(&mut self, feed: f64, speed: f64) { self.push_window(Win::Feeds(Box::new(Feeds { feed, speed, seen: None }))); }

    pub fn open_origin(&mut self, label: &str) {
        if self.refused_while_placing() { return; }
        let models = || self.s.setup.models.iter().filter(|m| !self.s.idle(m));
        let first = models().find(|m| m.role == tm_nc::models::ModelRole::Stock).or(models().next());
        if first.is_none() && self.s.sim.is_none() {
            self.s.toast(tr("Manca il grezzo: apri un programma o importa un modello"),ToastKind::Info);
            return;
        }
        self.push_window(Win::Origin(Origin { label: label.into(), model_id: first.map_or(String::new(), |m| m.id.clone()), ix: 0, iy: 0, iz: 2, picking: false, clicked: None }));
    }
    pub fn origin(&mut self) -> Option<&mut Origin> { self.windows.iter_mut().find_map(|(_, w)| if let Win::Origin(o) = w { Some(o) } else { None }) }
    /// L'origine che aspetta un clic nella vista.
    pub fn picking(&self) -> Option<&Origin> { self.windows.iter().find_map(|(_, w)| match w { Win::Origin(o) if o.picking => Some(o), _ => None }) }
    /// Il punto cliccato per l'origine aperta, e se è un vertice.
    pub fn clicked_point(&self) -> Option<([f64; 3], bool)> {
        self.windows.iter().find_map(|(_, w)| match w { Win::Origin(o) => o.clicked, _ => None })
    }

    /// Menu a tendina: disegna il campo e apre le voci in un menu; restituisce la voce scelta.
    pub fn select(&mut self, ui: &Ui, cx: &Cx, rect: Rect, id: Id, options: &[String], current: usize, enabled: bool) -> Option<usize> {
        let r = forms::select_box(ui, cx, rect, id, options.get(current).map_or("", String::as_str), enabled);
        if r.clicked() {
            let items = options.iter().enumerate().map(|(i, o)| Item::entry(if i == current { format!("✓ {o}") } else { o.clone() }, None, Action::Pick(id, i))).collect();
            self.toggle_menu(Menu::down(rect, items, rect.width()));
        }
        ui.ctx().data_mut(|d| d.remove_temp::<usize>(id.with("pick")))
    }

    /// Disegna la pila di finestre, dall'ultima aperta in cima.
    pub fn windows_ui(&mut self, ctx: &Context, pal: &Pal) {
        let mut stack = std::mem::take(&mut self.windows);
        let n = stack.len();
        let mut keep = Vec::with_capacity(n);
        for (i, (serial, mut w)) in stack.drain(..).enumerate() {
            let top = i + 1 == n && self.menu.is_none();
            // L'id segue la finestra, non la sua posizione: altezza misurata e fuoco iniziale non passano a un'altra.
            let id = Id::unique(("tm-window", serial));
            if self.window_ui(ctx, pal, id, top, &mut w) {
                keep.push((serial, w));
            }
        }
        // Le finestre aperte da una finestra (editor, conferme) vanno sopra.
        keep.append(&mut self.windows);
        self.windows = keep;
    }

    /// Una finestra; `false` se è stata chiusa.
    fn window_ui(&mut self, ctx: &Context, pal: &Pal, id: Id, top: bool, w: &mut Win) -> bool {
        let icons = self.icons.clone();
        let cx = Cx { pal, icons: &icons };
        match w {
            Win::Confirm(c) => self.confirm_ui(ctx, &cx, id, top, c),
            Win::Renumber(o) => self.renumber_ui(ctx, &cx, id, top, o),
            Win::Feeds(o) => self.feeds_ui(ctx, &cx, id, top, o),
            Win::Origin(o) => self.origin_ui(ctx, &cx, id, top, o),
            Win::Placement(p) => self.placement_ui(ctx, &cx, id, top, p),
            Win::Tools(t) => self.tools_ui(ctx, &cx, id, top, t),
            Win::ToolEditor(e) => self.tool_editor_ui(ctx, &cx, id, top, e),
            Win::LibraryName(l) => self.library_name_ui(ctx, &cx, id, top, l),
            Win::Machines(m) => self.machines_ui(ctx, &cx, id, top, m),
            Win::MachineEditor(e) => self.machine_editor_ui(ctx, &cx, id, top, e),
            Win::About => self.about_ui(ctx, &cx, id, top),
            Win::Settings => self.settings_ui(ctx, &cx, id, top),
        }
    }

    fn confirm_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, c: &mut Confirm) -> bool {
        let m = Modal { title: &c.title, subtitle: None, width: 400.0, height: 0.0, foot: true, side: None };
        let unsaved = matches!(c.then, Then::Quit | Then::Open { .. });
        let mut answer = None;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| f.text(&c.message));
            let kind = if c.destructive { Btn::Danger } else { Btn::Primary };
            let buttons = [(tr("Annulla"), Btn::Plain, true), (c.confirm.as_str(), kind, true), (tr("Salva"), Btn::Primary, true)];
            answer = forms::foot_buttons(ui, cx, foot.unwrap(), id, &buttons[..if unsaved { 3 } else { 2 }]).0;
        });
        // Invio è la scelta sicura: salva, e non conferma mai ciò che distrugge. Su un pulsante a fuoco (Tab) è già il suo clic.
        if top && answer.is_none() && !closed && ctx.input(|i| i.key_pressed(egui::Key::Enter)) {
            if unsaved { answer = Some(2) } else if !c.destructive { answer = Some(1) }
        }
        if answer == Some(2) {
            self.save(false);
            // Annullato o non riuscito: la domanda resta.
            if self.s.dirty() { return true; }
        }
        if matches!(answer, Some(1 | 2)) {
            let then = std::mem::replace(&mut c.then, Then::RemoveModel(String::new()));
            match then {
                // Il file si rilegge: può essere proprio quello appena salvato, e il testo letto prima è quello vecchio.
                Then::Open { file: Some((path, _)), .. } if answer == Some(2) => self.open_path(path),
                then => self.confirmed(then),
            }
            return false;
        }
        !(closed || answer == Some(0))
    }

    fn confirmed(&mut self, then: Then) {
        match then {
            Then::RemoveModel(id) => self.s.remove_model(&id),
            Then::DeleteToolLibrary(id) => self.delete_tool_library(&id),
            Then::DeleteTool(id) => self.delete_tool(&id),
            Then::DeleteMachineLibrary(id) => self.delete_machine_library(&id),
            Then::DeleteMachine(id) => self.delete_machine(&id),
            Then::Open { text, name, sample, file } => self.s.open_program(text, name, sample, file),
            Then::Quit => {
                self.closing = true;
                self.ctx.send_viewport_cmd(egui::ViewportCommand::Close);
            }
        }
    }

    /// `AboutWindow`: nome e versione, la nota sulle licenze, «Chiudi».
    fn about_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool) -> bool {
        let m = Modal { title: tr("Informazioni su ToolMotion"), subtitle: None, width: 400.0, height: 0.0, foot: true, side: None };
        let mut answer = None;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                let p = f.ui.painter().clone();
                let y = f.y + 4.0 + 9.75;
                let r = p.text(egui::pos2(f.left, y), egui::Align2::LEFT_CENTER, "ToolMotion", crate::ui::font(13.0, 700), cx.pal.text);
                p.text(egui::pos2(r.right(), y), egui::Align2::LEFT_CENTER, format!(" · {}", trf!("versione {}", env!("CARGO_PKG_VERSION"))),crate::ui::font(13.0, 400), cx.pal.text);
                f.y += 4.0 + 19.5 + 4.0;
                f.note(tr("Lettura, modifica e simulazione di programmi CNC. Le licenze delle librerie incluse sono nel file ThirdPartyNotices distribuito con l’applicazione."));
            });
            answer = forms::foot_buttons(ui, cx, foot.unwrap(), id, &[(tr("Chiudi"),Btn::Primary, true)]).0;
        });
        !(closed || answer.is_some() || (top && ctx.input(|i| i.key_pressed(egui::Key::Enter))))
    }

    fn renumber_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, o: &mut RenumberPrefs) -> bool {
        let m = Modal { title: tr("Rinumera blocchi"), subtitle: None, width: 400.0, height: 0.0, foot: true, side: None };
        let mut answer = None;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                for (k, (label, hint)) in [(tr("Primo numero"), None), (tr("Incremento"), None), (tr("Cifre minime"), Some(tr("0 = nessuno zero iniziale")))].into_iter().enumerate() {
                    let r = f.row(label, hint);
                    let v = match k { 0 => &mut o.start, 1 => &mut o.step, _ => &mut o.digits };
                    if let Some(x) = forms::num_input(f.ui, cx, r, id.with(("n", k)), *v, 0, false, "", true) { *v = x; }
                }
                let r = f.row(tr("Salta righe di solo commento"), None);
                crate::ui::switch(f.ui, cx, Rect::from_min_size(egui::pos2(r.left(), r.center().y - 10.0), egui::vec2(34.0, 20.0)), "rn-skip", &mut o.skip_comments);
                let r = f.row(tr("Solo righe senza numero"), None);
                crate::ui::switch(f.ui, cx, Rect::from_min_size(egui::pos2(r.left(), r.center().y - 10.0), egui::vec2(34.0, 20.0)), "rn-missing", &mut o.only_missing);
                f.note(tr("Si applica alla selezione, oppure all’intero programma se non c’è selezione. Le righe vuote, % e O… non vengono numerate. I richiami (GOTO, M97, M99 P, P e Q dei profili di tornitura) seguono i numeri nuovi."));
            });
            answer = forms::foot_buttons(ui, cx, foot.unwrap(), id, &[(tr("Annulla"), Btn::Plain, true), (tr("Rinumera"), Btn::Primary, true)]).0;
        });
        if answer == Some(1) || (top && answer.is_none() && !closed && ctx.input(|i| i.key_pressed(egui::Key::Enter))) {
            let o = RenumberPrefs {
                start: tm_nc::js::round(o.start).max(0.0),
                step: if tm_nc::js::round(o.step) >= 1.0 { tm_nc::js::round(o.step) } else { 10.0 },
                digits: tm_nc::js::round(o.digits).clamp(0.0, 8.0),
                ..*o
            };
            self.s.store.set("renumber", o);
            let options = RenumberOptions { start: o.start, step: o.step, digits: o.digits as usize, skip_comments: o.skip_comments, only_missing: o.only_missing };
            if let Some((changed, scope)) = self.transform_numbers(|lines| renumber(lines, options), |lines, c| renumber_program(lines, options, c)) {
                self.s.toast(trf!("Rinumerazione: {} righe ({}) · {} per annullare", f1(changed as f64), scope, crate::ui::keys_label("CmdOrCtrl+Z")),ToastKind::Info);
            }
            return false;
        }
        !(closed || answer == Some(0))
    }

    fn feeds_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, o: &mut Feeds) -> bool {
        let c = self.nc_context();
        // Fuori da 10–300 non è una correzione, è uno sbaglio di battitura.
        let ok = [o.feed, o.speed].iter().all(|v| (10.0..=300.0).contains(v));
        let key = (o.feed, o.speed, self.s.version);
        if ok && o.seen.as_ref().is_none_or(|(k, _)| *k != key) {
            let (a, b) = self.editor.rows(false);
            o.seen = Some((key, scale_feeds(self.editor.lines(), a..b + 1, o.feed, o.speed, &c)));
        }
        let seen = o.seen.as_ref().filter(|_| ok).map(|(_, r)| r);
        let ready = matches!(seen, Some(Ok(r)) if r.feeds + r.speeds > 0);
        let selection = self.editor.has_selection();
        let m = Modal { title: tr("Avanzamenti e giri"), subtitle: None, width: 400.0, height: 0.0, foot: true, side: None };
        let mut answer = None;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                for (k, (label, hint)) in [(tr("Avanzamenti F"), tr("100 = come adesso")), (tr("Giri S"), tr("Anche la velocità di taglio"))].into_iter().enumerate() {
                    let r = f.row_unit(label, Some(hint), Some("%"));
                    let v = if k == 0 { &mut o.feed } else { &mut o.speed };
                    if let Some(x) = forms::num_input(f.ui, cx, r, id.with(("n", k)), *v, 1, true, "", true) { *v = x; }
                }
                f.note(&match seen {
                    None => tr("Scrivi percentuali fra 10 e 300.").into(),
                    Some(Err(e)) => trf!("Non si può fare: {}.", e),
                    Some(Ok(r)) => feeds_note(r, selection),
                });
                f.note(tr("Una F o una S vale fino alla successiva, quindi anche oltre la selezione. Ricontrolla i giri con il massimo del mandrino."));
            });
            answer = forms::foot_buttons(ui, cx, foot.unwrap(), id, &[(tr("Annulla"), Btn::Plain, true), (tr("Applica"), Btn::Primary, ready)]).0;
        });
        // Invio su un pulsante a fuoco (Tab) è già il suo clic.
        let enter = top && answer.is_none() && !closed && ctx.input(|i| i.key_pressed(egui::Key::Enter));
        if ready && (answer == Some(1) || enter) {
            // L'ultima cifra e Invio possono arrivare insieme: si applica solo un esito già mostrato per queste percentuali.
            if o.seen.as_ref().is_none_or(|(k, _)| *k != (o.feed, o.speed, self.s.version)) { ctx.request_repaint(); return true; }
            let Some((_, Ok(r))) = o.seen.take() else { return true };
            let (a, b) = self.editor.rows(false);
            let (_, scope) = self.transform_text(|_| r.lines[a..=b].to_vec());
            let left = if r.kept.is_empty() { String::new() } else { format!(" · {}", trf!("{} lasciate", r.kept.len())) };
            self.s.toast(trf!("F al {}%, S al {}%: cambiate {} F e {} S ({}){} · {} per annullare", f1(o.feed), f1(o.speed), f1(r.feeds as f64), f1(r.speeds as f64), scope, left, crate::ui::keys_label("CmdOrCtrl+Z")), ToastKind::Info);
            return false;
        }
        !(closed || answer == Some(0))
    }

    fn origin_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, o: &mut Origin) -> bool {
        let reference = o.label == "G54";
        if o.picking {
            if top && ctx.input(|i| i.key_pressed(egui::Key::Escape)) {
                o.picking = false;
                // Un clic ancora in attesa non deve finire al percorso.
                self.view.clicked = None;
                ctx.request_repaint();
            }
            return true;
        }
        // Sul tornio la barra resta sull'asse: conta la sola Z.
        let only_z = tm_nc::machines::is_lathe(&self.s.machine);
        let title = trf!("{} su un punto", o.label);
        // Il velo coprirebbe il punto appena scelto.
        let m = Modal { title: &title, subtitle: None, width: 400.0, height: 0.0, foot: true, side: Some(self.window_left(ctx)) };
        let models: Vec<(String, String)> = self.s.setup.models.iter().filter(|m| !self.s.idle(m)).map(|m| (m.id.clone(), format!("{} · {}", tr(&m.name), tr(tm_nc::machines::label(&ROLES, role_key(m.role)))))).collect();
        let clicked = o.clicked.map(|c| c.0);
        let point = clicked.or(self.s.setup.models.iter().find(|m| m.id == o.model_id).map(|m| box_point(&model_bounds(&m.mesh, &m.transform, true), o.ix, o.iy, o.iz)))
            .map(|p| p.map(|v| tm_nc::js::round(v * 1e4) / 1e4));
        let (mut answer, mut pick) = (None, false);
        let labels: Vec<String> = models.iter().map(|(_, l)| l.clone()).collect();
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                let r = Rect::from_min_size(egui::pos2(f.left, f.y + 4.0), egui::vec2(f.width(), 28.0));
                pick = forms::button(f.ui, cx, r, id.with("pick"), Some("target"), if clicked.is_some() { tr("Clicca un altro punto") } else { tr("Clicca un punto nella vista") },if point.is_none() { Btn::Primary } else { Btn::Plain }, true).clicked();
                f.gap(4.0 + 28.0);
                if !models.is_empty() {
                    f.note(tr("Oppure un punto di un modello:"));
                    let r = f.row(tr("Modello"), None);
                    let current = models.iter().position(|(mid, _)| *mid == o.model_id).unwrap_or(0);
                    if let Some(i) = self.select(f.ui, cx, r, id.with("model"), &labels, current, true) { o.model_id = models[i].0.clone(); o.clicked = None; }
                    f.gap(10.0);
                    forms::place_box(f, |f| {
                        for (k, (letter, labels)) in [("X", MIN_MID_MAX), ("Y", MIN_MID_MAX), ("Z", Z_POS)].into_iter().enumerate().skip(if only_z { 2 } else { 0 }) {
                            let r = forms::place_axis(f, letter);
                            let segs: Vec<Seg> = labels.iter().map(|l| Seg::Text(tr(l))).collect();
                            let v = match k { 0 => &mut o.ix, 1 => &mut o.iy, _ => &mut o.iz };
                            if let Some(i) = crate::ui::segmented(f.ui, cx, r, &format!("org{k}"), &segs, if clicked.is_some() { segs.len() } else { *v as usize }, 11.5) { *v = i as u8; o.clicked = None; }
                        }
                        f.y -= 8.0;
                    });
                }
                // Un grezzo automatico tornerebbe sul programma: da modello resta lì, altrimenti diventa un riquadro.
                let auto = !self.s.stock_from_models() && self.s.setup.stock_mode != StockMode::Box;
                let alone = clicked.is_none() && self.s.setup.models.iter().any(|m| m.id == o.model_id && m.shape.is_none());
                f.note(&if !reference { trf!("Lo spostamento di {} rispetto a G54 diventa la posizione del punto scelto.", o.label) } else if auto && alone {
                    if only_z { tr("I modelli si spostano lungo l’asse: il punto scelto diventa Z0 del programma (G54). Il grezzo automatico resta fermo.") }
                    else { tr("I modelli si spostano: il punto scelto diventa lo zero del programma (G54). Il grezzo automatico resta fermo.") }.into()
                } else {
                    let text = if only_z { tr("Grezzo e modelli si spostano insieme lungo l’asse: il punto scelto diventa Z0 del programma (G54).") }
                        else { tr("Grezzo e modelli si spostano insieme: il punto scelto diventa lo zero del programma (G54).") };
                    if auto { format!("{text} {}", tr("Il grezzo passa a «Riquadro».")) } else { text.into() }
                });
                f.note(&point.map_or(String::new(), |p| {
                    let p = point_text(p, only_z);
                    if clicked.is_some() { trf!("Punto cliccato: {}", p) } else { trf!("Punto: {}", p) }
                }));
            });
            answer = forms::foot_buttons(ui, cx, foot.unwrap(), id, &[(tr("Annulla"), Btn::Plain, true), (tr("Imposta"), Btn::Primary, point.is_some())]).0;
        });
        if pick {
            o.picking = true;
            // Il punto vale a simulazione ferma, e serve la vista.
            self.s.play(false);
            self.close_diff();
            if self.prefs.layout == crate::Layout::Code { self.set_layout(crate::Layout::Split); }
        }
        if answer == Some(1) {
            match clicked {
                Some(p) => self.s.set_origin(&o.label, p, true),
                None => self.s.apply_origin(&o.label, &o.model_id, o.ix, o.iy, o.iz),
            }
            // Il pezzo si è spostato, e chi ha ingrandito per cliccare non lo vedrebbe più.
            if reference { self.fit_setup(cx.pal, ctx.input(|i| i.time)); }
            return false;
        }
        !(closed || answer == Some(0))
    }

    /// Il posto delle finestre che lasciano vedere la vista: a destra della barra laterale.
    fn window_left(&self, ctx: &Context) -> f32 {
        let (sidebar_w, _) = crate::panel_widths(ctx.content_rect().width());
        if self.prefs.sidebar && ctx.content_rect().width() > 980.0 { sidebar_w + 12.0 } else { 16.0 }
    }

    pub fn placing(&self) -> bool { self.windows.iter().any(|(_, w)| matches!(w, Win::Placement(_) | Win::Origin(_))) }

    /// Posizionamento e origine lasciano libero il resto dell'app ma lavorano sui modelli: intanto il setup non cambia sotto.
    pub fn refused_while_placing(&mut self) -> bool {
        if self.placing() { self.s.toast(tr("Chiudi prima la finestra aperta"),ToastKind::Warning); }
        self.placing()
    }

    /// Apre il posizionamento di `model` (nuovo: appena importato, non ancora nel setup).
    pub fn open_placement(&mut self, model: Model, is_new: bool) {
        let w = Placement::new(&model, is_new, &self.s);
        self.s.preview_model(Some(model));
        self.push_window(Win::Placement(Box::new(w)));
    }
    /// «Duplica»: la copia si posiziona come un modello del setup.
    pub fn open_copy(&mut self, id: &str) {
        let Some(m) = self.s.setup.models.iter().find(|m| m.id == id) else { return };
        let (model, w) = Placement::copy_of(m, &self.s);
        self.s.preview_model(Some(model));
        self.push_window(Win::Placement(Box::new(w)));
    }

    fn placement_ui(&mut self, ctx: &Context, cx: &Cx, id: Id, top: bool, w: &mut Placement) -> bool {
        // Applica i valori al modello e aggiorna l'anteprima.
        let key = format!("{:?}", (&w.name, role_key(w.role), w.inches, w.rot, w.align, w.ix, w.iy, w.iz, &w.target, w.off, w.shape, self.s.stock));
        if key != w.applied && let Some(mut m) = self.s.preview.take() {
            w.applied = key;
            w.apply(&self.s, &mut m);
            self.s.preview_model(Some(m));
        }
        let Some(model) = self.s.preview.as_ref() else { return false };
        let b = model_bounds(&model.mesh, &model.transform, true);
        let d = |a: [f64; 3]| a.map(f1).join("; ");
        let dims = trf!("Dimensioni {} mm · da ({}) a ({})",[0, 1, 2].map(|i| f1(b.max[i] - b.min[i])).join(" × "), d(b.min), d(b.max));
        let (subtitle, stl) = (tr(&model.name).to_owned(), model.format == "STL");
        let labels = self.s.wcs_labels();
        let left = self.window_left(ctx);
        let title = if w.copy { tr("Posiziona la copia") } else if w.is_new { tr("Posiziona il modello importato") } else { tr("Posiziona modello") };
        let m = Modal { title, subtitle: Some(&subtitle), width: if w.shape.is_some() { 380.0 } else { 560.0 }, height: 0.0, foot: true, side: Some(left) };
        let pal = cx.pal;
        let mut answer = None;
        let closed = forms::modal(ctx, cx, id, top, &m, |ui, body, foot| {
            forms::body(ui, cx, id, body, |f| {
                if let Some(shape) = &mut w.shape {
                    let r = f.row(tr("Nome"), None);
                    forms::text_input(f.ui, cx, r, id.with("name"), &mut w.name, "", true);
                    let Shape::Vise { axis, grip, rise } = shape;
                    let r = f.row(tr("Si chiude in"), None);
                    if let Some(i) = crate::ui::segmented(f.ui, cx, r, "vise-axis", &[Seg::Text("X"), Seg::Text("Y")], usize::from(*axis == ViseAxis::Y), 11.5) { *axis = [ViseAxis::X, ViseAxis::Y][i]; }
                    for (k, (label, hint, v, min)) in [(tr("Presa##morsa"), tr("Altezza delle ganasce"), grip, 0.5), (tr("Rialzo##morsa"), tr("Paralleli, 0 = senza"), rise, 0.0)].into_iter().enumerate() {
                        let r = f.row_unit(label, Some(hint), Some("mm"));
                        if let Some(x) = forms::num_input(f.ui, cx, r, id.with(("vise", k)), *v, 3, false, "", true) { *v = x.clamp(min, 500.0); }
                    }
                    if let Some(text) = self.s.vise_warning(*shape) {
                        f.y += 10.0 + crate::ui::text_wrap(&f.ui.painter().clone(), egui::pos2(f.left, f.y + 10.0), &text, crate::ui::font(11.5, 400), pal.red, f.width(), 1.45);
                    }
                    f.note(&dims);
                    return;
                }
                let r = f.row(tr("Ruolo"), None);
                let roles = &ROLE_ORDER[usize::from(tm_nc::machines::is_lathe(&self.s.machine))..][..3];
                let segs: Vec<Seg> = roles.iter().map(|r| Seg::Text(tr(tm_nc::machines::label(&ROLES, role_key(*r))))).collect();
                // Un ruolo fuori dalle scelte (grezzo portato su un tornio) resta com'è: nessun segmento acceso.
                let cur = roles.iter().position(|r| *r == w.role).unwrap_or(roles.len());
                if let Some(i) = crate::ui::segmented(f.ui, cx, r, "place-role", &segs, cur, 11.5) { w.role = roles[i]; }
                let r = f.row(tr("Nome"), None);
                forms::text_input(f.ui, cx, r, id.with("name"), &mut w.name, "", true);
                let r = f.row(tr("Unità del file"), stl.then(|| tr("STL non dichiara le unità")));
                if let Some(i) = self.select(f.ui, cx, r, id.with("unit"), &[tr("Millimetri").into(), tr("Pollici").into()], usize::from(w.inches), true) { w.inches = i == 1; }
                f.end_rows();
                f.gap(14.0);
                // `.place-grid`: due riquadri affiancati, alti uguali.
                let p = f.ui.painter().clone();
                let (l, r) = (f.left, f.right);
                let col = (r - l - 14.0) / 2.0;
                let top = f.y;
                let backs = [p.add(egui::Shape::Noop), p.add(egui::Shape::Noop)];
                let strong = |f: &mut Form, text: &str| {
                    p.text(egui::pos2(f.left, f.y + 8.0), egui::Align2::LEFT_CENTER, text, crate::ui::font(12.0, 600), pal.text);
                    f.y += 16.0 + 8.0;
                };
                // Rotazione
                (f.left, f.right, f.y) = (l + 12.0, l + col - 12.0, top + 12.0);
                strong(f, tr("Rotazione"));
                for (k, a) in ["X", "Y", "Z"].into_iter().enumerate() {
                    p.text(egui::pos2(f.left, f.y + 13.0), egui::Align2::LEFT_CENTER, a, crate::ui::font(11.0, 600), pal.text2);
                    let ir = Rect::from_min_max(egui::pos2(f.left + 22.0, f.y), egui::pos2(f.right - 18.0, f.y + 26.0));
                    if let Some(v) = forms::num_input(f.ui, cx, ir, id.with(("rot", k)), w.rot[k], 3, false, "", true) { w.rot[k] = v; }
                    p.text(egui::pos2(f.right, f.y + 13.0), egui::Align2::RIGHT_CENTER, "°", crate::ui::font(12.0, 400), pal.text2);
                    f.y += 26.0 + 8.0;
                }
                // `.place-rot`: bottoni piccoli che vanno a capo.
                let mut x = f.left;
                for k in 0..4 {
                    let label = if k < 3 { format!("{} +90°", ["X", "Y", "Z"][k]) } else { tr("Azzera").to_owned() };
                    let bw = crate::ui::text_width(&p, &label, crate::ui::font(12.5, 500)) + 16.0;
                    if x + bw > f.right { x = f.left; f.y += 24.0 + 4.0; }
                    if forms::button(f.ui, cx, Rect::from_min_size(egui::pos2(x, f.y), egui::vec2(bw, 24.0)), id.with(("rotb", k)), None, &label, Btn::Plain, true).clicked() {
                        if k < 3 { w.rot[k] = (w.rot[k] + 90.0) % 360.0 } else { w.rot = [0.0; 3] }
                    }
                    x += bw + 4.0;
                }
                let bottom_l = f.y + 24.0 + 12.0;
                // Posizione
                (f.left, f.right, f.y) = (l + col + 14.0 + 12.0, r - 12.0, top + 12.0);
                strong(f, tr("Posizione"));
                let seg = Rect::from_min_max(egui::pos2(f.left, f.y), egui::pos2(f.right, f.y + 26.0));
                if let Some(i) = crate::ui::segmented(f.ui, cx, seg, "place-mode", &[Seg::Text(if w.is_new { tr("Come nel file") } else if w.copy { tr("Dall’originale") } else { tr("Dov’è ora") }), Seg::Text(tr("Allinea a origine"))], usize::from(w.align), 11.5) && w.align != (i == 1) {
                    // Lo spostamento vale per il modo in cui è stato scritto: «Dov’è ora» riporta davvero lì.
                    (w.align, w.off) = (i == 1, [0.0; 3]);
                }
                f.y += 26.0 + 8.0;
                if !tm_nc::machines::is_lathe(&self.s.machine) {
                    let stock = w.stock_above(&self.s);
                    let b = Rect::from_min_max(egui::pos2(f.left, f.y), egui::pos2(f.right, f.y + 24.0));
                    if forms::button(f.ui, cx, b, id.with("under"), None, tr("Metti sotto il grezzo"),Btn::Plain, stock.is_some()).clicked() && let Some(b) = stock { w.under(&b); }
                    f.y += 24.0 + 8.0;
                }
                if w.align {
                    for (k, (letter, names)) in [("X", MIN_MID_MAX), ("Y", MIN_MID_MAX), ("Z", Z_POS)].into_iter().enumerate() {
                        let r = forms::place_axis(f, letter);
                        let segs: Vec<Seg> = names.iter().map(|l| Seg::Text(tr(l))).collect();
                        let v = match k { 0 => &mut w.ix, 1 => &mut w.iy, _ => &mut w.iz };
                        if let Some(i) = crate::ui::segmented(f.ui, cx, r, &format!("place{k}"), &segs, *v as usize, 11.5) { *v = i as u8; }
                    }
                    let r = forms::place_axis(f, "");
                    let r = Rect::from_min_max(r.min, egui::pos2(r.right(), r.top() + 26.0));
                    f.y += 4.0;
                    let names: Vec<String> = labels.iter().map(|l| trf!("sull’origine {}", l)).collect();
                    let cur = labels.iter().position(|l| *l == w.target).unwrap_or(0);
                    if let Some(i) = self.select(f.ui, cx, r, id.with("target"), &names, cur, true) { w.target = labels[i].clone(); }
                }
                // `.f-group-title` e `.xyz`
                f.y += 14.0 - 8.0;
                p.text(egui::pos2(f.left + 2.0, f.y + 7.0), egui::Align2::LEFT_CENTER, tr("Spostamento aggiuntivo · mm"), crate::ui::font(11.0, 600), pal.text2);
                f.y += 14.0 + 2.0 + 8.0;
                // Uno per riga: affiancati tagliavano quote come −118,8125.
                for (k, a) in ["X", "Y", "Z"].into_iter().enumerate() {
                    let ir = forms::place_axis(f, a).expand2(egui::vec2(0.0, 1.0));
                    if let Some(v) = forms::num_input(f.ui, cx, ir, id.with(("off", k)), w.off[k], 3, false, "", true) { w.off[k] = v; }
                }
                let bottom = bottom_l.max(f.y - 8.0 + 12.0);
                for (k, x0) in [l, l + col + 14.0].into_iter().enumerate() {
                    let rect = Rect::from_min_max(egui::pos2(x0, top), egui::pos2(x0 + col, bottom));
                    p.set(backs[k], egui::Shape::rect_filled(rect, 10.0, pal.bg_content));
                    p.rect_stroke(rect, 10.0, egui::Stroke::new(0.5, pal.sep_strong), egui::StrokeKind::Outside);
                }
                (f.left, f.right, f.y) = (l, r, bottom + 14.0);
                f.y += crate::ui::text_wrap(&p, egui::pos2(f.left, f.y), &dims, crate::ui::mono(12.0, 400), pal.text2, f.width(), 1.35);
            });
            let foot = foot.unwrap();
            let buttons = [(if w.is_new { tr("Non importare") } else { tr("Annulla") }, Btn::Plain, true), (if w.is_new || w.copy { tr("Aggiungi al setup") } else { tr("Applica") }, Btn::Primary, true)];
            let (clicked, right) = forms::foot_buttons(ui, cx, foot, id, &buttons);
            forms::foot_status(ui, pal, foot, right, tr("Anteprima nel viewport in azzurro"),false);
            answer = clicked;
        });
        if answer == Some(1) && let Some(model) = self.s.preview.take() {
            self.s.store.set("placement", PlacePrefs { ix: w.ix, iy: w.iy, iz: w.iz, target: w.target.clone() });
            self.s.commit_placement(model, (!w.is_new).then_some(w.before_role));
            self.s.version += 1;
            self.fit_setup(pal, ctx.input(|i| i.time));
            return false;
        }
        if closed || answer == Some(0) {
            self.s.preview_model(None);
            return false;
        }
        true
    }

    /// Applica una trasformazione alle righe selezionate o all'intero testo (annullabile con ⌘Z);
    /// restituisce quante righe sono cambiate e su cosa valeva.
    pub fn transform_text(&mut self, f: impl FnOnce(&[String]) -> Vec<String>) -> (usize, &'static str) {
        let (changed, selection) = self.editor.transform(false, f);
        self.flush_editor();
        (changed, if selection { tr("selezione") } else { tr("file") })
    }

    /// Come il testo di adesso viene letto.
    pub fn nc_context(&mut self) -> NcContext {
        self.flush_editor();
        let d = &self.s.program.language.detected;
        NcContext { language: d.language, flavor: d.flavor, lathe: tm_nc::machines::is_lathe(&self.s.machine) }
    }

    /// Come `transform_text` per i numeri N: sul file con `program`, che segue i richiami; sulla selezione con `part`, solo
    /// se il programma non ne ha. `None`: testo lasciato com'era, e un avviso dice perché.
    pub fn transform_numbers(&mut self, part: impl FnOnce(&[String]) -> Vec<String>, program: impl FnOnce(&[String], &NcContext) -> Result<Vec<String>, String>) -> Option<(usize, &'static str)> {
        let c = self.nc_context();
        let mut failed = None;
        let done = if self.editor.has_selection() {
            match references(self.editor.lines(), &c) {
                Ok(r) if r.is_empty() => self.transform_text(part),
                Ok(r) => { failed = Some(trf!("riga {}: richiama blocchi N, togli la selezione",r[0].line + 1)); (0, "") }
                Err(e) => { failed = Some(e); (0, "") }
            }
        } else {
            self.transform_text(|lines| program(lines, &c).unwrap_or_else(|e| { failed = Some(e); lines.to_vec() }))
        };
        let Some(e) = failed else { return Some(done) };
        self.s.toast(trf!("Numeri N non cambiati · {}", e), ToastKind::Warning);
        None
    }
}

/// Quante F e S cambiano, e quali restano: per motivo, con le prime righe.
fn feeds_note(r: &Scaled, selection: bool) -> String {
    let (f, s) = (f1(r.feeds as f64), f1(r.speeds as f64));
    let text = if selection { trf!("Cambiano {} F e {} S nella selezione.", f, s) } else { trf!("Cambiano {} F e {} S nel programma.", f, s) };
    let mut why: Vec<&str> = vec![];
    for (_, w) in &r.kept { if !why.contains(w) { why.push(w); } }
    if why.is_empty() { return text; }
    let list: Vec<String> = why.iter().map(|w| {
        let mut rows: Vec<usize> = r.kept.iter().filter(|k| k.1 == *w).map(|k| k.0 + 1).collect();
        rows.dedup();
        let first = rows.iter().take(4).map(usize::to_string).collect::<Vec<_>>().join(", ");
        match rows.len() {
            1 => trf!("{} (riga {})", tr(w), first),
            2..=4 => trf!("{} (righe {})", tr(w), first),
            n => trf!("{} (righe {} e altre {})", tr(w), first, n - 4),
        }
    }).collect();
    format!("{text} {}", trf!("Restano come sono: {}.", list.join("; ")))
}

pub fn role_key(r: tm_nc::models::ModelRole) -> &'static str {
    match r { tm_nc::models::ModelRole::Stock => "stock", tm_nc::models::ModelRole::Fixture => "fixture", tm_nc::models::ModelRole::Part => "part", tm_nc::models::ModelRole::Jaw => "jaw" }
}

#[cfg(test)]
mod tests {
    use super::*;
    use tm_nc::models::{box_mesh, create_model};

    /// L'esempio «plate» aperto, con i dati in una cartella temporanea.
    fn plate(name: &str) -> Session {
        let mut s = Session::new(crate::store::temp_store(&format!("place-{name}")));
        s.open_sample(0);
        s
    }

    #[test]
    fn a_point_has_no_minus_zero() {
        assert_eq!(point_text([-0.0, -1e-14, -0.5], false), "X 0 · Y 0 · Z -0,5");
        assert_eq!(point_text([0.0, 0.0, -0.0001], true), "Z 0");
    }

    /// Tre decimali solo fra due vertici da file; sul tornio il diametro da punti a un angolo qualunque.
    #[test]
    fn measure_between_two_points() {
        let text = |a: (f64, f64, f64), b: (f64, f64, f64), on: [(bool, Picked); 2], lathe| measure_text((a.into(), on[0].0, on[0].1), (b.into(), on[1].0, on[1].1), lathe);
        let (file, free, stock, vise) = ((true, Picked::Model), (false, Picked::Model), (true, Picked::Stock), (true, Picked::Fixture));
        let (a, b) = ((1.0, 2.0, 0.0), (4.0, -2.0, 0.0004));
        assert_eq!(text(a, b, [file; 2], false), "Distanza 5,000 mm\nΔX 3,000 · ΔY −4,000 · ΔZ 0,000");
        for other in [free, stock, vise] {
            for on in [[file, other], [other, file], [other; 2]] { assert_eq!(text(a, b, on, false), "≈ Distanza 5,00 mm\nΔX 3,00 · ΔY −4,00 · ΔZ 0,00", "{on:?}"); }
        }
        assert_eq!(text((10.0, 0.0, 0.0), (0.0, 15.0, -20.0), [stock; 2], true), "≈ Distanza 26,93 mm\nΔØ 10,00 · ΔZ −20,00");
        assert_eq!(text((0.0, 0.0, 0.0), (0.0, 0.0, -0.001), [stock; 2], true), "≈ Distanza 0,00 mm\nΔØ 0,00 · ΔZ 0,00");
    }

    #[test]
    fn reopening_and_applying_changes_nothing() {
        let s = plate("same");
        let mut m = s.setup.models[0].clone();
        assert!(m.name == "Morsa" && s.setup.models.len() > 1);
        for t in [m.transform, ModelTransform { position: [12.3456789, -7.1, 0.1], rotation: [10.0, -90.0, 33.3], scale: 25.4 }, ModelTransform { scale: 2.0, ..m.transform }] {
            m.transform = t;
            let mut after = m.clone();
            Placement::new(&m, false, &s).apply(&s, &mut after);
            assert_eq!(after, m);
        }
    }

    fn near(a: [f64; 3], b: [f64; 3]) { assert!((0..3).all(|i| (a[i] - b[i]).abs() < 1e-6), "{a:?} {b:?}"); }
    fn center(m: &Model) -> [f64; 3] { box_point(&model_bounds(&m.mesh, &m.transform, true), 1, 1, 1) }

    /// Un modello disegnato lontano dal suo zero non vola via girandolo.
    #[test]
    fn rotation_keeps_the_centre() {
        let s = plate("centre");
        let mut m = create_model("morsa", box_mesh([300.0, 200.0, 50.0], [420.0, 260.0, 90.0]), ModelRole::Fixture);
        for is_new in [true, false] {
            for z in [0.0, -90.0, 30.0] {
                m.transform = if is_new { ModelTransform::default() } else { ModelTransform { position: [5.0, -3.0, 2.0], rotation: [0.0, 0.0, z], scale: 1.0 } };
                let mut w = Placement::new(&m, is_new, &s);
                for turn in 1..=4 {
                    w.rot[2] = (w.rot[2] + 90.0) % 360.0;
                    let mut after = m.clone();
                    w.apply(&s, &mut after);
                    near(center(&after), center(&m));
                    if turn == 4 { near(after.transform.position, m.transform.position); }
                }
            }
        }
        // Pollici: il modello già nel setup resta dov'è, un file nuovo scala anche la distanza dallo zero.
        m.transform = ModelTransform::default();
        for (is_new, k) in [(false, 1.0), (true, 25.4)] {
            let mut w = Placement::new(&m, is_new, &s);
            w.inches = true;
            let mut after = m.clone();
            w.apply(&s, &mut after);
            assert_eq!(after.transform.scale, 25.4);
            near(center(&after), center(&m).map(|v| v * k));
        }
    }

    #[test]
    fn role_proposed_from_name_and_machine() {
        use ModelRole::*;
        for (name, mill, lathe) in [("morsa.stl", Fixture, Jaw), ("grezzo.step", Stock, Part), ("Stock_01.stl", Stock, Part), ("Rohteil", Stock, Part), ("part-RAW", Stock, Part), ("drawing.step", Fixture, Jaw)] {
            assert_eq!((proposed_role(name, false), proposed_role(name, true)), (mill, lathe), "{name}");
        }
        let mut s = plate("role");
        let m = create_model("morsa", box_mesh([0.0; 3], [1.0; 3]), Stock);
        // Il ruolo si propone solo per i nuovi.
        assert_eq!([true, false].map(|new| Placement::new(&m, new, &s).role), [Fixture, Stock]);
        // Tornio: la barra importata non prende il posto delle griffe dell'autocentrante.
        s.open_sample(tm_nc::samples::SAMPLES.iter().position(|x| x.id == "lathe").unwrap());
        let jaws = s.jaws.clone();
        let mut bar = create_model("grezzo", box_mesh([-25.0, -25.0, -100.0], [25.0, 25.0, 0.0]), Fixture);
        Placement::new(&bar, true, &s).apply(&s, &mut bar);
        s.commit_placement(bar, None);
        assert!(s.setup.models.len() == 1 && !jaws.is_empty() && s.jaws == jaws);
    }

    /// Copia: stessa mesh, accanto all'originale; nel setup entra solo confermandola.
    #[test]
    fn copy_enters_the_setup_only_when_confirmed() {
        let mut s = plate("copy");
        let mut m = create_model("Staffa", box_mesh([0.0; 3], [30.0, 10.0, 5.0]), ModelRole::Fixture);
        m.transform = ModelTransform { position: [70.0, 5.0, -3.0], rotation: [0.0, 0.0, 90.0], scale: 2.0 };
        m.visible = false;
        s.commit_placement(m.clone(), None);
        let before = s.setup.models.clone();
        let (mut copy, w) = Placement::copy_of(&m, &s);
        w.apply(&s, &mut copy);
        // Girato di 90° e in scala 2 il modello è largo 20.
        near(copy.transform.position, [90.0, 5.0, -3.0]);
        assert_eq!((copy.name.as_str(), copy.role, copy.transform.rotation, copy.transform.scale, &copy.mesh, copy.visible), ("Staffa (2)", m.role, m.transform.rotation, 2.0, &m.mesh, true));
        assert!(copy.id != m.id);
        // «Annulla».
        s.preview_model(Some(copy.clone()));
        s.preview_model(None);
        assert!(s.setup.models == before && s.preview.is_none());
        let mode = s.setup.stock_mode;
        s.commit_placement(copy.clone(), Some(w.before_role));
        assert!(s.setup.models.len() == before.len() + 1 && s.setup.models[..before.len()] == before && s.setup.stock_mode == mode);
        // Lo stesso file importato due volte: un altro nome, o nell'elenco degli urti e in rosso sarebbero lo stesso staffaggio.
        s.commit_placement(create_model("Staffa", m.mesh.clone(), ModelRole::Fixture), None);
        s.commit_placement(m.clone(), Some(m.role));
        assert_eq!(s.setup.models.iter().rev().take(3).rev().map(|m| m.name.as_str()).collect::<Vec<_>>(), ["Staffa", "Staffa (2)", "Staffa (3)"]);
        s.setup.models.pop();
        for (of, name) in [(&m, "Staffa (3)"), (&copy, "Staffa (3)")] { assert_eq!(Placement::copy_of(of, &s).0.name, name); }
    }

    #[test]
    fn model_goes_under_the_stock() {
        let mut s = plate("under");
        s.stock = Bounds { min: [-10.0, 20.0, -33.5], max: [90.0, 61.0, 2.0] };
        let m = create_model("morsa", box_mesh([300.0, 200.0, 50.0], [420.0, 260.0, 90.0]), ModelRole::Fixture);
        let mut w = Placement::new(&m, true, &s);
        (w.ix, w.iz, w.target) = (0, 0, "G55".into());
        w.under(&w.stock_above(&s).unwrap());
        for z in [0.0, 90.0] {
            w.rot[2] = z;
            let mut after = m.clone();
            w.apply(&s, &mut after);
            near(box_point(&model_bounds(&after.mesh, &after.transform, true), 1, 1, 2), [40.0, 40.5, -33.5]);
        }
        // Mai sotto se stesso, né sotto un grezzo senza spessore.
        w.role = ModelRole::Stock;
        assert!(w.stock_above(&s).is_none());
        w.role = ModelRole::Fixture;
        s.stock.max[2] = s.stock.min[2];
        assert!(w.stock_above(&s).is_none());
    }
}
