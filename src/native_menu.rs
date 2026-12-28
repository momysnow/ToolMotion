//! La barra dei menu di macOS con le voci di `menu_bar`. Le scorciatoie stanno nel menu, quindi su macOS arrivano da qui e
//! non da `keys`. Taglia, Copia, Incolla e Seleziona tutto sono voci nostre (con il ruolo di sistema non avrebbero un
//! destinatario in winit): l'app le trasforma negli eventi che egui riceve dalla tastiera.

use std::sync::mpsc::{Receiver, channel};

use muda::accelerator::Accelerator;
use muda::{IsMenuItem, Menu, MenuEvent, MenuItem, PredefinedMenuItem as P, Submenu};
use tm_nc::i18n::tr;

use crate::menu_bar::{Entry, menus};

pub struct NativeMenu {
    menu: Menu,
    events: Receiver<String>,
}

fn item(id: &str, label: &str, key: Option<&str>) -> MenuItem {
    MenuItem::with_id(id, label, true, key.map(|k| k.parse::<Accelerator>().expect("scorciatoia del menu")))
}

fn sub(title: &str, entries: &[Entry], more: &[&dyn IsMenuItem]) -> Result<Submenu, String> {
    let e = |e: muda::Error| e.to_string();
    let menu = Submenu::new(title, true);
    for x in entries {
        match x {
            Entry::Sep => menu.append(&P::separator()).map_err(e)?,
            Entry::Item { id, label, key } => menu.append(&item(id, label, *key)).map_err(e)?,
            Entry::Sub(title, v) => menu.append(&sub(title, v, &[])?).map_err(e)?,
        }
    }
    menu.append_items(more).map_err(e)?;
    Ok(menu)
}

impl NativeMenu {
    pub fn new(ctx: &egui::Context) -> Result<NativeMenu, String> {
        let (tx, rx) = channel();
        let ctx = ctx.clone();
        // muda tiene il primo gestore: i menu rifatti in un'altra lingua usano lo stesso.
        MenuEvent::set_event_handler(Some(move |e: MenuEvent| {
            let _ = tx.send(e.id.0);
            ctx.request_repaint();
        }));
        Ok(NativeMenu { menu: build()?, events: rx })
    }

    /// Le voci nella lingua di adesso.
    pub fn retranslate(&mut self) {
        match build() { Ok(m) => self.menu = m, Err(e) => eprintln!("menu: {e}") }
    }

    /// I comandi scelti dall'ultimo fotogramma.
    pub fn events(&self) -> Vec<String> { self.events.try_iter().collect() }
}

fn build() -> Result<Menu, String> {
    let sep = P::separator;
    let menu = Menu::new();
    let add = |m: Submenu| menu.append(&m).map_err(|e| e.to_string());
    add(sub("ToolMotion", &[], &[
        &item("help.about", tr("Informazioni su ToolMotion"), None), &sep(),
        &item("app.settings", tr("Impostazioni…"), Some("CmdOrCtrl+,")), &sep(),
        &P::services(Some(tr("Servizi"))), &sep(),
        &P::hide(Some(tr("Nascondi ToolMotion"))), &P::hide_others(Some(tr("Nascondi altre"))), &P::show_all(Some(tr("Mostra tutte"))), &sep(),
        // Non `P::quit`: terminerebbe l'app senza la richiesta di chiusura, cioè senza chiedere delle modifiche.
        &item("app.quit", tr("Esci da ToolMotion"), Some("CmdOrCtrl+Q")),
    ])?)?;
    for (i, (title, entries)) in menus(true).iter().enumerate() {
        let (gap, full) = (sep(), P::fullscreen(Some(tr("Schermo intero"))));
        let more: [&dyn IsMenuItem; 2] = [&gap, &full];
        add(sub(title, entries, if i == 2 { &more } else { &[] })?)?;
    }
    let window: [&dyn IsMenuItem; 4] = [&P::minimize(Some(tr("Riduci a icona"))), &P::maximize(Some("Zoom")), &sep(), &P::bring_all_to_front(Some(tr("Porta tutto in primo piano")))];
    add(sub(tr("Finestra"), &[], &window)?)?;
    menu.init_for_nsapp();
    Ok(menu)
}
