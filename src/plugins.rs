//! Plugin: programmi esterni che leggono formati di altri, e macchine che non stanno nell'app. Uno per cartella in `<dati>/plugins/` (vedi FORMATO_PLUGIN.md).
//! Aprendo un menu si legge solo `plugin.json`; il programma parte quando l'utente sceglie la voce e un file.

use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::process::{Command, Stdio};
use std::sync::mpsc;
use std::time::{Duration, Instant};

use serde::Deserialize;
use tm_nc::i18n::tr;
use tm_nc::machines::{Library, Machine, MachineLibraryData};
use tm_nc::trf;

const MANIFEST: &str = "plugin.json";
/// shortcut: l'app aspetta il plugin senza ridisegnarsi, al più questo tempo; con plugin lenti va su un altro thread.
const TIMEOUT: Duration = Duration::from_secs(20);
const MAX_OUTPUT: u64 = 16 * 1024 * 1024;

#[derive(Deserialize)]
#[serde(rename_all = "camelCase")]
struct Manifest { format: String, version: u32, name: String, #[serde(default)] description: String, tool_import: Option<ToolImport> }
#[derive(Deserialize)]
struct ToolImport { extensions: Vec<String>, program: String }

/// Un plugin che importa utensili.
#[derive(Clone, Debug, PartialEq)]
pub struct Plugin { pub name: String, pub description: String, pub extensions: Vec<String>, program: PathBuf, dir: PathBuf }

/// Percorso assoluto: il plugin parte dalla sua cartella, e uno relativo (`TM_DATA_DIR=dati`) non si troverebbe più.
pub fn dir() -> PathBuf { let d = crate::store::data_dir().join("plugins"); std::path::absolute(&d).unwrap_or(d) }

/// Le cartelle dei plugin in ordine di nome.
fn folders(root: &Path) -> Vec<(String, PathBuf)> {
    let mut all: Vec<_> = std::fs::read_dir(root).into_iter().flatten().flatten().filter(|e| e.path().is_dir())
        .map(|e| (e.file_name().to_string_lossy().into_owned(), e.path())).filter(|(id, _)| !id.starts_with('.')).collect();
    all.sort_by(|a, b| a.0.cmp(&b.0));
    all
}

/// I plugin che importano utensili, con quello che c'è scritto nel manifesto o perché non si possono usare.
pub fn list(root: &Path) -> Vec<(String, Result<Plugin, String>)> {
    folders(root).into_iter().filter(|(_, dir)| manifest(dir).map_or(true, |m| m.tool_import.is_some())).map(|(id, dir)| (id, load(&dir))).collect()
}

const MACHINES: &str = "machines";
const LIBRARY: &str = "plugin-";
/// Una libreria di macchine che viene da un plugin: si usa e si copia, non si modifica né si salva con quelle dell'utente.
pub fn is_library(id: &str) -> bool { id.starts_with(LIBRARY) }

/// Aggiunge a `data` le macchine dei plugin: una libreria per plugin, una cartella macchina per ognuna in `machines/`. Il nome
/// della cartella fa l'id della macchina: rinominarla la stacca dai programmi che la usano.
pub fn add_machines(root: &Path, data: &mut MachineLibraryData) {
    for (id, dir) in folders(root) {
        let Ok(m) = manifest(&dir) else { continue };
        let library = format!("{LIBRARY}{id}");
        let mut found: Vec<Machine> = vec![];
        for (name, path) in folders(&dir.join(MACHINES)) {
            match tm_nc::package::read_package(&path, &name) {
                // Il nome finisce nei percorsi, e quello di una macchina di base porterebbe al modello dell'app.
                Ok(p) if p.machine.package.is_none() || tm_nc::machines::is_base_package(&name) => eprintln!("Plugin {id}, macchina {name}: la cartella deve avere un altro nome (lettere, cifre, - e _, al più 80)"),
                Ok(p) if data.machines.iter().all(|x| x.id != p.machine.id) => found.push(Machine { library_id: library.clone(), ..p.machine }),
                Ok(_) => eprintln!("Plugin {id}, macchina {name}: un altro plugin ha già una macchina con questo nome di cartella"),
                Err(e) => eprintln!("Plugin {id}, macchina {name}: {e}"),
            }
        }
        if found.is_empty() { continue; }
        found.sort_by(|a, b| a.name.cmp(&b.name));
        data.libraries.push(Library { id: library, name: m.name });
        data.machines.extend(found);
    }
}
/// Quello che si salva: le macchine dell'utente, senza quelle dei plugin.
pub fn without_machines(data: &MachineLibraryData) -> MachineLibraryData {
    MachineLibraryData { libraries: data.libraries.iter().filter(|l| !is_library(&l.id)).cloned().collect(), machines: data.machines.iter().filter(|m| !is_library(&m.library_id)).cloned().collect() }
}
/// La cartella di una macchina di un plugin: la stessa che ha letto `add_machines`.
pub fn machine_dir(root: &Path, package: &str) -> Option<PathBuf> {
    folders(root).into_iter().filter(|(_, d)| manifest(d).is_ok()).map(|(_, d)| d.join(MACHINES).join(package)).find(|d| tm_nc::package::read_package(d, package).is_ok())
}

fn manifest(dir: &Path) -> Result<Manifest, String> {
    let text = std::fs::read_to_string(dir.join(MANIFEST)).map_err(|e| format!("{MANIFEST}: {e}"))?;
    let m: Manifest = serde_json::from_str(text.trim_start_matches('\u{feff}')).map_err(|e| format!("{MANIFEST}: {e}"))?;
    if m.format != "toolmotion-plugin" || m.version != 1 { return Err(trf!("{}: servono format «toolmotion-plugin» e version 1", MANIFEST)); }
    Ok(m)
}

pub fn load(dir: &Path) -> Result<Plugin, String> {
    let m = manifest(dir)?;
    let import = m.tool_import.filter(|t| !m.name.trim().is_empty() && !t.extensions.is_empty()).ok_or_else(|| trf!("{}: manca il nome o un’estensione", MANIFEST))?;
    // Il programma sta nella cartella del plugin: niente percorsi assoluti né «..».
    let program = Path::new(&import.program);
    if import.program.is_empty() || !program.components().all(|c| matches!(c, Component::Normal(_))) { return Err(trf!("{}: il programma deve stare nella cartella del plugin", MANIFEST)); }
    let program = dir.join(program);
    // Su Windows lo stesso manifesto trova programma.exe o programma.cmd.
    let suffixes: &[&str] = if cfg!(windows) { &[".exe", ".cmd", ""] } else { &[""] };
    let program = suffixes.iter().map(|s| { let mut p = program.clone().into_os_string(); p.push(s); PathBuf::from(p) }).find(|p| p.is_file())
        .ok_or_else(|| trf!("manca il programma «{}»", import.program))?;
    let extensions = import.extensions.iter().map(|e| e.trim_start_matches('.').to_string()).collect();
    Ok(Plugin { name: m.name, description: m.description, extensions, program, dir: dir.into() })
}

/// Avvia il plugin su `file` e restituisce quello che ha scritto in uscita; se fallisce, il messaggio che ha dato.
pub fn run(p: &Plugin, file: &Path) -> Result<String, String> { run_within(p, file, TIMEOUT) }

fn run_within(p: &Plugin, file: &Path, limit: Duration) -> Result<String, String> {
    let mut cmd = Command::new(&p.program);
    cmd.arg(file).current_dir(&p.dir).stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
    // CREATE_NO_WINDOW: niente finestra nera della console.
    let hidden = |cmd: &mut Command| {
        #[cfg(windows)]
        std::os::windows::process::CommandExt::creation_flags(cmd, 0x0800_0000);
        let _ = cmd;
    };
    hidden(&mut cmd);
    // Un gruppo suo: fermandolo si fermano anche i programmi che ha avviato.
    #[cfg(unix)]
    std::os::unix::process::CommandExt::process_group(&mut cmd, 0);
    let mut child = cmd.spawn().map_err(|e| trf!("il plugin non parte: {}", e))?;
    let end = Instant::now() + limit;
    // Le due uscite si leggono insieme, o un plugin che ne riempie una si ferma. Non si aspetta la fine dei thread: un processo
    // lasciato aperto dal plugin può tenere l'uscita anche dopo che lui è finito.
    fn drain(from: impl Read + Send + 'static) -> mpsc::Receiver<Vec<u8>> {
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || { let mut b = Vec::new(); let _ = from.take(MAX_OUTPUT + 1).read_to_end(&mut b); let _ = tx.send(b); });
        rx
    }
    let (out, err) = (drain(child.stdout.take().unwrap()), drain(child.stderr.take().unwrap()));
    let id = child.id();
    let kill_all = || {
        // shortcut: su Windows, se il plugin è già finito, i programmi che ha lasciato aperti restano; serve un «job object» se capita.
        let mut kill = Command::new(if cfg!(windows) { "taskkill" } else { "/bin/kill" });
        if cfg!(windows) { kill.args(["/T", "/F", "/PID", &id.to_string()]); } else { kill.args(["-KILL", "--", &format!("-{id}")]); }
        hidden(&mut kill);
        let _ = kill.stdout(Stdio::null()).stderr(Stdio::null()).status();
    };
    let left = || end.saturating_duration_since(Instant::now());
    let late = || trf!("il plugin non ha risposto entro {} secondi", limit.as_secs());
    let status = loop {
        match child.try_wait() {
            Ok(Some(s)) => break s,
            Ok(None) if !left().is_zero() => std::thread::sleep(Duration::from_millis(15)),
            Ok(None) => { kill_all(); let _ = child.kill(); let _ = child.wait(); return Err(late()); }
            Err(e) => return Err(e.to_string()),
        }
    };
    // Finito con un errore: un processo rimasto in sottofondo terrebbe chiuso il suo messaggio.
    if !status.success() { kill_all(); }
    let out = out.recv_timeout(left().max(Duration::from_millis(200))).map_err(|_| { kill_all(); late() })?;
    if out.len() as u64 > MAX_OUTPUT { return Err(tr("il plugin ha scritto più di 16 MB").into()); }
    if !status.success() {
        let err = err.recv_timeout(Duration::from_millis(200)).unwrap_or_default();
        let message: String = String::from_utf8_lossy(&err).split_whitespace().collect::<Vec<_>>().join(" ").chars().take(400).collect();
        return Err(if message.is_empty() { trf!("il plugin è finito con un errore ({})", status) } else { message });
    }
    String::from_utf8(out).map_err(|_| tr("il plugin non ha scritto testo UTF-8").into())
}

/// Apre la cartella dei plugin nel gestore dei file, creandola se manca.
pub fn open_dir() -> Result<(), String> {
    let dir = dir();
    std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
    let opener = if cfg!(target_os = "macos") { "open" } else if cfg!(windows) { "explorer" } else { "xdg-open" };
    let mut child = Command::new(opener).arg(&dir).spawn().map_err(|e| e.to_string())?;
    std::thread::spawn(move || child.wait());
    Ok(())
}

#[cfg(all(test, unix))]
mod tests {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    /// Una cartella di plugin con un solo plugin, il cui programma è lo script `body`.
    fn plugin(name: &str, program: &str, body: &str) -> PathBuf {
        let root = std::env::temp_dir().join(format!("tm-plugin-{name}-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let dir = root.join("prova");
        std::fs::create_dir_all(&dir).unwrap();
        std::fs::write(dir.join("plugin.json"), serde_json::json!({ "format": "toolmotion-plugin", "version": 1, "name": "Prova", "toolImport": { "extensions": [".csv"], "program": program } }).to_string()).unwrap();
        std::fs::write(dir.join("importa"), format!("#!/bin/sh\n{body}\n")).unwrap();
        std::fs::set_permissions(dir.join("importa"), std::fs::Permissions::from_mode(0o755)).unwrap();
        root
    }
    fn go(name: &str, body: &str, file: &Path) -> Result<String, String> {
        let root = plugin(name, "importa", body);
        let p = list(&root).remove(0).1.unwrap();
        assert_eq!((p.name.as_str(), p.extensions.as_slice()), ("Prova", &["csv".to_string()][..]));
        let r = run_within(&p, file, Duration::from_secs(3));
        std::fs::remove_dir_all(&root).unwrap();
        r
    }

    /// Un plugin di sole macchine: una libreria in più, fuori dal salvataggio e dal menu Importa; la cartella si ritrova.
    #[test]
    fn a_plugin_brings_machines() {
        let root = std::env::temp_dir().join(format!("tm-plugin-macchine-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&root);
        let to = root.join("officina/machines/abc-1");
        std::fs::create_dir_all(&to).unwrap();
        std::fs::write(root.join("officina/plugin.json"), r#"{ "format": "toolmotion-plugin", "version": 1, "name": "Officina" }"#).unwrap();
        let from = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/crates/nc/macchine/base-3d-vmc-3x"));
        for f in std::fs::read_dir(from).unwrap().flatten().filter(|f| f.path().is_file()) { std::fs::copy(f.path(), to.join(f.file_name())).unwrap(); }
        std::fs::create_dir_all(root.join("officina/machines/rotta")).unwrap();
        // Nomi che non vanno, e un plugin prima in ordine con la stessa cartella ma il manifesto sbagliato.
        for other in ["officina/machines/con spazio", "officina/machines/base-3d-vmc-3x", "a/machines/abc-1"] {
            std::fs::create_dir_all(root.join(other)).unwrap();
            for f in std::fs::read_dir(&to).unwrap().flatten() { std::fs::copy(f.path(), root.join(other).join(f.file_name())).unwrap(); }
        }
        std::fs::write(root.join("a/plugin.json"), "{}").unwrap();
        let user = tm_nc::machines::empty_machine_library();
        let mut all = user.clone();
        add_machines(&root, &mut all);
        assert_eq!((all.libraries.len(), all.machines.len()), (user.libraries.len() + 1, 1));
        let m = &all.machines[0];
        assert!(m.id == "pkg-abc-1" && m.package.as_deref() == Some("abc-1") && is_library(&m.library_id) && all.libraries.last().unwrap().name == "Officina");
        assert_eq!(without_machines(&all), user);
        assert_eq!((machine_dir(&root, "abc-1"), machine_dir(&root, "altra")), (Some(to), None));
        std::fs::remove_dir_all(root.join("a")).unwrap();
        assert!(list(&root).is_empty());
        // Una macchina dell'utente con lo stesso id resta la sua.
        let mine = Machine { library_id: user.libraries[0].id.clone(), ..m.clone() };
        let mut all = MachineLibraryData { machines: vec![mine.clone()], ..user };
        add_machines(&root, &mut all);
        assert_eq!(all.machines, [mine]);
        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn a_plugin_reads_the_chosen_file_or_says_why_not() {
        let file = std::env::temp_dir().join(format!("tm utensili è {}.csv", std::process::id()));
        std::fs::write(&file, "ciao").unwrap();
        assert_eq!(go("ok", "cat \"$1\"", &file).unwrap(), "ciao");
        std::fs::remove_file(&file).unwrap();
        assert_eq!(go("fallito", "sleep 30 & echo 'formato' >&2; echo sconosciuto >&2; exit 3", &file).unwrap_err(), "formato sconosciuto");
        assert!(go("muto", "exit 3", &file).unwrap_err().contains("finito con un errore"));
        // Tanto testo sull'uscita degli errori non blocca il plugin.
        assert_eq!(go("rumoroso", "head -c 300000 /dev/zero >&2; echo fatto", &file).unwrap(), "fatto\n");
        assert!(go("lungo", "head -c 20000000 /dev/zero; exit 1", &file).unwrap_err().contains("16 MB"));
        // Un processo figlio che resta vivo non tiene ferma l'app oltre il limite.
        for body in ["sleep 31.7; echo", "sleep 31.7 & exit 0"] {
            let t = Instant::now();
            assert!(go("lento", body, &file).unwrap_err().contains("non ha risposto"), "{body}");
            assert!(t.elapsed() < Duration::from_secs(6), "{body}");
            assert!(!Command::new("pgrep").args(["-f", "^sleep 31.7"]).stdout(Stdio::null()).status().unwrap().success(), "{body}: il figlio è rimasto vivo");
        }
    }

    #[test]
    fn a_broken_plugin_is_listed_with_the_reason() {
        for program in ["../importa", "/bin/sh", "", "manca"] {
            let root = plugin("rotto", program, "");
            assert!(list(&root)[0].1.is_err(), "{program}");
            std::fs::remove_dir_all(&root).unwrap();
        }
        assert!(list(Path::new("/non/esiste")).is_empty());
    }
}
