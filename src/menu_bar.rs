//! Le voci dei menu, una volta sola per tutti i sistemi: su macOS le prende la barra di sistema (`native_menu`), su Windows
//! e Linux la riga dentro la finestra. Ogni voce manda all'app l'id del suo comando (`App::command`).

use tm_nc::i18n::tr;
use tm_nc::samples::SAMPLES;

pub enum Entry { Sep, Item { id: String, label: String, key: Option<&'static str> }, Sub(String, Vec<Entry>) }
use Entry::Sep;

fn item(id: &str, label: &str, key: Option<&'static str>) -> Entry { Entry::Item { id: id.into(), label: label.into(), key } }

/// Ogni menu con il suo titolo. `mac`: Impostazioni, Informazioni, Esci e lo schermo intero stanno nei menu di sistema.
pub fn menus(mac: bool) -> Vec<(String, Vec<Entry>)> {
    let mut samples = vec![];
    for (i, s) in SAMPLES.iter().enumerate() {
        if s.id == "four" { samples.push(Sep); }
        samples.push(item(&format!("file.sample.{i}"), tr(s.name), None));
    }
    let mut file = vec![
        item("file.open", tr("Apri…"), Some("CmdOrCtrl+O")), Entry::Sub(tr("Programmi di esempio").into(), samples), Sep,
        item("file.save", tr("Salva"), Some("CmdOrCtrl+S")), item("file.saveAs", tr("Salva con nome…"), Some("CmdOrCtrl+Shift+S")), Sep,
        item("file.report", tr("Salva rapporto della simulazione…"), None),
    ];
    let edit = vec![
        item("edit.undo", tr("Annulla##modifica"), Some("CmdOrCtrl+Z")), item("edit.redo", tr("Ripeti"), Some("CmdOrCtrl+Shift+Z")), Sep,
        item("edit.cut", tr("Taglia"), Some("CmdOrCtrl+X")), item("edit.copy", tr("Copia"), Some("CmdOrCtrl+C")),
        item("edit.paste", tr("Incolla"), Some("CmdOrCtrl+V")), item("edit.selectAll", tr("Seleziona tutto"), Some("CmdOrCtrl+A")), Sep,
        item("edit.find", tr("Cerca e sostituisci…"), Some("CmdOrCtrl+F")), item("edit.gotoLine", tr("Vai alla riga…"), Some("Ctrl+G")), Sep,
        item("edit.nc.renumber", tr("Rinumera blocchi…"), Some("CmdOrCtrl+Alt+N")), item("edit.nc.removeNumbers", tr("Rimuovi numeri N"), Some("CmdOrCtrl+Alt+R")),
        item("edit.nc.scaleFeeds", tr("Avanzamenti e giri in percentuale…"), None), item("edit.compare", tr("Confronta con…"), None),
    ];
    let mut view = vec![
        item("view.layout.code", tr("Solo programma"), Some("CmdOrCtrl+1")), item("view.layout.split", tr("Programma e simulazione"), Some("CmdOrCtrl+2")),
        item("view.layout.view", tr("Solo simulazione"), Some("CmdOrCtrl+3")), Sep,
        item("view.sidebar", tr("Barra laterale"), Some("CmdOrCtrl+Alt+S")), item("view.inspector", tr("Ispettore"), Some("CmdOrCtrl+Alt+I")),
        item("view.theme", tr("Aspetto chiaro / scuro"), None), Sep,
        item("view.fit", tr("Adatta alla finestra"), None), item("view.iso", tr("Isometrica"), None), item("view.top", tr("Dall’alto"), None),
        item("view.front", tr("Frontale"), None), item("view.right", tr("Destra##vista"), None),
    ];
    let sim = vec![
        item("sim.play", tr("Riproduci / pausa"), None), item("sim.start", tr("Vai all’inizio"), None), item("sim.end", tr("Vai alla fine"), None), Sep,
        item("sim.stepBack", tr("Blocco precedente"), None), item("sim.stepForward", tr("Blocco successivo"), None),
        item("sim.opBack", tr("Operazione precedente"), None), item("sim.opForward", tr("Operazione successiva"), None),
    ];
    let mut tools = vec![
        item("tools.tools", tr("Libreria utensili…"), Some("CmdOrCtrl+Alt+T")), item("tools.machines", tr("Libreria macchine…"), Some("CmdOrCtrl+Alt+M")), Sep,
        item("tools.importModel", tr("Importa modello (grezzo, staffaggio)…"), None),
    ];
    if !mac {
        file.extend([Sep, item("app.quit", tr("Esci"), Some("CmdOrCtrl+Q"))]);
        view.extend([Sep, item("view.fullscreen", tr("Schermo intero"), Some("F11"))]);
        tools.extend([Sep, item("app.settings", tr("Impostazioni…"), Some("CmdOrCtrl+,"))]);
    }
    let mut all = vec![(tr("File##menu").into(), file), (tr("Modifica##menu").into(), edit), (tr("Visualizza").into(), view), (tr("Simulazione").into(), sim), (tr("Strumenti").into(), tools)];
    if !mac { all.push((tr("Aiuto").into(), vec![item("help.about", tr("Informazioni su ToolMotion"), None)])); }
    all
}

/// I tasti di un comando come li scrive il sistema: `CmdOrCtrl+Shift+Z` è ⇧⌘Z su macOS e Ctrl+Shift+Z altrove.
pub fn keys_label(accelerator: &str, mac: bool) -> String {
    if !mac { return accelerator.replace("CmdOrCtrl", "Ctrl"); }
    let mut parts: Vec<&str> = accelerator.split('+').collect();
    let key = parts.pop().unwrap_or_default();
    [("Ctrl", "⌃"), ("Alt", "⌥"), ("Shift", "⇧"), ("CmdOrCtrl", "⌘")].iter().filter(|(n, _)| parts.contains(n)).map(|(_, s)| *s).collect::<String>() + key
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keys_of_each_system() {
        assert_eq!((keys_label("CmdOrCtrl+Shift+Z", true), keys_label("CmdOrCtrl+Shift+Z", false)), ("⇧⌘Z".into(), "Ctrl+Shift+Z".into()));
        assert_eq!((keys_label("Ctrl+G", true), keys_label("F11", false)), ("⌃G".into(), "F11".into()));
        // Senza la barra di sistema nessun comando resta irraggiungibile.
        fn ids(v: &[Entry], out: &mut Vec<String>) { for e in v { match e { Entry::Item { id, .. } => out.push(id.clone()), Entry::Sub(_, v) => ids(v, out), Sep => {} } } }
        let all = |mac| { let mut o = vec![]; for (_, v) in menus(mac) { ids(&v, &mut o); } o };
        assert!(all(true).iter().all(|id| all(false).contains(id)) && ["app.quit", "app.settings", "help.about"].iter().all(|id| all(false).iter().any(|x| x == id)));
    }
}
