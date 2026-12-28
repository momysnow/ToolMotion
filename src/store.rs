//! Dati locali nella stessa cartella e negli stessi file della prima versione:
//! `settings.json` per le preferenze e i dati per programma, `libraries/<tipo>.json` per le librerie personali.
//! Scritture atomiche (file temporaneo + rename) con copia di sicurezza `.bak`. Nessun dato lascia il dispositivo.

use serde::de::DeserializeOwned;
use serde::Serialize;
use serde_json::{Map, Value};
use std::path::{Path, PathBuf};
use tm_nc::i18n::tr;
use tm_nc::models::Model;

const MAX_BYTES: usize = 50 * 1024 * 1024;

/// Cartella dei dati utente della prima versione (`app.getPath('userData')` con il nome ToolMotion). `TM_DATA_DIR` la sostituisce
/// (prove e catture: mai i dati veri).
pub fn data_dir() -> PathBuf {
    if let Some(dir) = std::env::var_os("TM_DATA_DIR") { return dir.into(); }
    let home = || PathBuf::from(std::env::var_os("HOME").unwrap_or_default());
    if cfg!(target_os = "macos") { home().join("Library/Application Support/ToolMotion") }
    else if cfg!(windows) { PathBuf::from(std::env::var_os("APPDATA").unwrap_or_default()).join("ToolMotion") }
    else { std::env::var_os("XDG_CONFIG_HOME").map_or_else(|| home().join(".config"), PathBuf::from).join("ToolMotion") }
}

/// La cartella di una macchina con modello: quelle di base stanno con il programma, le importate nei dati dell'app.
pub fn machine_dir(package: &str) -> PathBuf {
    if tm_nc::machines::is_base_package(package) { base_machines_dir().join(package) } else {
        let own = data_dir().join("machines").join(package);
        // Nei dati dell'app c'è una cartella anche per le macchine dei plugin, con la sola miniatura.
        if own.join(tm_nc::package::MACHINE_FILE).is_file() { own } else { crate::plugins::machine_dir(&crate::plugins::dir(), package).unwrap_or(own) }
    }
}

/// Le macchine di base con modello: nel pacchetto macOS in `Contents/Resources/macchine`, su Windows e Linux nella
/// cartella `macchine` accanto all'eseguibile, in sviluppo nel sorgente.
fn base_machines_dir() -> PathBuf {
    let exe = std::env::current_exe().ok();
    let beside = exe.as_deref().and_then(Path::parent);
    [beside.and_then(Path::parent).map(|d| d.join("Resources/macchine")), beside.map(|d| d.join("macchine"))]
        .into_iter().flatten().find(|d| d.is_dir())
        .unwrap_or_else(|| PathBuf::from(concat!(env!("CARGO_MANIFEST_DIR"), "/crates/nc/macchine")))
}

fn read_json<T: DeserializeOwned>(path: &Path) -> Option<T> {
    // File danneggiato o assente: si prova la copia di sicurezza.
    [path.to_path_buf(), bak(path)].iter().find_map(|p| serde_json::from_str(&std::fs::read_to_string(p).ok()?).ok())
}
fn bak(path: &Path) -> PathBuf { let mut s = path.as_os_str().to_owned(); s.push(".bak"); s.into() }
fn write_json(path: &Path, value: &impl Serialize) -> Result<(), String> {
    let text = serde_json::to_string(value).map_err(|e| e.to_string())?;
    if text.len() > MAX_BYTES { return Err(tr("Dati troppo grandi").into()); }
    std::fs::create_dir_all(path.parent().unwrap()).map_err(|e| e.to_string())?;
    let mut temp = path.as_os_str().to_owned();
    temp.push(format!(".{}.tmp", std::process::id()));
    let temp = PathBuf::from(temp);
    let mut options = std::fs::OpenOptions::new();
    options.write(true).create(true).truncate(true);
    #[cfg(unix)]
    std::os::unix::fs::OpenOptionsExt::mode(&mut options, 0o600);
    std::io::Write::write_all(&mut options.open(&temp).map_err(|e| e.to_string())?, text.as_bytes()).map_err(|e| e.to_string())?;
    let _ = std::fs::copy(path, bak(path)); // prima scrittura: niente da copiare
    std::fs::rename(&temp, path).map_err(|e| e.to_string())
}

pub struct Store { dir: PathBuf, settings: Map<String, Value> }

impl Store {
    pub fn open(dir: PathBuf) -> Store {
        let settings = match read_json(&dir.join("settings.json")) { Some(Value::Object(m)) => m, _ => Map::new() };
        Store { dir, settings }
    }

    pub fn get<T: DeserializeOwned>(&self, key: &str, fallback: T) -> T {
        self.settings.get(key).filter(|v| !v.is_null()).and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or(fallback)
    }
    /// Valore nullo = voce rimossa. Un errore di scrittura (disco pieno, cartella non scrivibile) lascia il dato in memoria.
    pub fn set(&mut self, key: &str, value: impl Serialize) {
        match serde_json::to_value(value).unwrap_or(Value::Null) {
            Value::Null => { self.settings.remove(key); }
            v => { self.settings.insert(key.into(), v); }
        }
        // shortcut: si scrive a ogni modifica (la prima versione raggruppa ogni 300 ms); va bene finché i file restano piccoli.
        if let Err(e) = write_json(&self.dir.join("settings.json"), &Value::Object(self.settings.clone())) { eprintln!("settings.json: {e}"); }
    }

    /// Mappa nome → valore legata al nome del programma (`keyedPrefs`).
    pub fn keyed<T: DeserializeOwned>(&self, key: &str, name: &str) -> Option<T> {
        self.settings.get(key)?.get(name).filter(|v| !v.is_null()).and_then(|v| serde_json::from_value(v.clone()).ok())
    }
    /// Al più `limit` voci, le più recenti: la voce scritta passa in fondo, le prime escono.
    pub fn set_keyed(&mut self, key: &str, name: &str, value: Option<impl Serialize>, limit: usize) {
        let mut all = match self.settings.get(key) { Some(Value::Object(m)) => m.clone(), _ => Map::new() };
        all.remove(name);
        if let Some(v) = value.and_then(|v| serde_json::to_value(v).ok()).filter(|v| !v.is_null()) { all.insert(name.into(), v); }
        while all.len() > limit { let first = all.keys().next().unwrap().clone(); all.remove(&first); }
        self.set(key, Value::Object(all));
    }

    pub fn library_read(&self, kind: &str) -> Option<Value> { read_json(&self.dir.join("libraries").join(format!("{kind}.json"))) }
    pub fn library_write(&self, kind: &str, data: &Value) -> Result<(), String> { write_json(&self.dir.join("libraries").join(format!("{kind}.json")), data) }

    /// I modelli del setup di un programma (`models/<impronta del nome>.json`): le mesh sono troppo grandi per settings.json.
    fn models_path(&self, program: &str) -> PathBuf {
        // FNV-1a, stabile fra le versioni di Rust (DefaultHasher non lo garantisce).
        let hash = program.bytes().fold(0xcbf2_9ce4_8422_2325_u64, |h, b| (h ^ u64::from(b)).wrapping_mul(0x0100_0000_01b3));
        self.dir.join("models").join(format!("{hash:016x}.json"))
    }
    pub fn models_read(&self, program: &str) -> Option<Vec<Model>> {
        read_json::<(String, Vec<Model>)>(&self.models_path(program)).filter(|(name, _)| name == program).map(|(_, m)| m)
    }
    /// shortcut: JSON scritto per intero a ogni modifica dei modelli e al più MAX_BYTES (circa 350 000 triangoli), un
    /// formato binario se capitano modelli più grandi; i file dei programmi non più usati restano nella cartella.
    pub fn models_write(&self, program: &str, models: &[Model]) -> Result<(), String> { write_json(&self.models_path(program), &(program, models)) }
}

/// Windows-1252, byte 0x80–0x9F: gli altri byte sono il carattere con lo stesso numero, e così i cinque non definiti.
const CP1252: [char; 32] = ['€', '\u{81}', '‚', 'ƒ', '„', '…', '†', '‡', 'ˆ', '‰', 'Š', '‹', 'Œ', '\u{8d}', 'Ž', '\u{8f}',
    '\u{90}', '‘', '’', '“', '”', '•', '–', '—', '˜', '™', 'š', '›', 'œ', '\u{9d}', 'ž', 'Ÿ'];

/// Testo di un programma e se era in Windows-1252 (CAM e controlli vecchi) invece che in UTF-8.
pub fn decode_text(bytes: Vec<u8>) -> (String, bool) {
    let (text, latin) = match String::from_utf8(bytes) {
        Ok(t) => (t, false),
        Err(e) => (e.as_bytes().iter().map(|&b| if (0x80..0xa0).contains(&b) { CP1252[usize::from(b - 0x80)] } else { char::from(b) }).collect(), true),
    };
    // Fine riga solo CR (certi controlli e trasmissioni DNC): lettura ed editor vedrebbero una riga sola.
    (if text.contains('\n') { text } else { text.replace('\r', "\n") }, latin)
}
/// Il testo in Windows-1252, o il primo carattere che non ci sta.
pub fn encode_1252(text: &str) -> Result<Vec<u8>, char> {
    text.chars().map(|c| match CP1252.iter().position(|&x| x == c) {
        Some(k) => Ok(0x80 + k as u8),
        None => u8::try_from(c).ok().filter(|b| !(0x80..0xa0).contains(b)).ok_or(c),
    }).collect()
}

#[cfg(test)]
pub fn temp_store(name: &str) -> Store {
    let dir = std::env::temp_dir().join(format!("tm-store-{name}-{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    Store::open(dir)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn keyed_values_keep_the_most_recent() {
        let mut s = temp_store("keyed");
        for k in ["a", "b", "c"] { s.set_keyed("setups", k, Some(k), 2); }
        s.set_keyed("setups", "b", Some("b2"), 2);
        let again = Store::open(s.dir.clone());
        assert_eq!(again.keyed::<String>("setups", "a"), None);
        assert_eq!(again.keyed::<String>("setups", "b").as_deref(), Some("b2"));
        assert_eq!(again.get("setups", Map::new()).keys().collect::<Vec<_>>(), ["c", "b"]);
        s.set("layout", "code");
        assert!(bak(&s.dir.join("settings.json")).exists());
    }
}

#[cfg(test)]
mod encodings {
    use super::*;
    #[test]
    fn windows_1252_round_trips() {
        let all: Vec<u8> = (0..=255).collect();
        let (text, latin) = decode_text(all.clone());
        assert!(latin && text.contains('Ø') && text.contains('€'));
        assert_eq!(encode_1252(&text), Ok(all));
        assert_eq!(encode_1252("Ø10 ≤ 5"), Err('≤'));
        assert_eq!(encode_1252("\u{80}"), Err('\u{80}'));
        assert_eq!(decode_text("Ø10 45°".into()), ("Ø10 45°".into(), false));
        assert_eq!(["G0\rX1\r", "G0\r\nX1\r\r\n"].map(|t| decode_text(t.into()).0), ["G0\nX1\n", "G0\r\nX1\r\r\n"]);
    }
}

#[cfg(test)]
mod base_machine_dirs {
    /// Ogni macchina di base con modello trova la sua cartella, si legge e ha le mesh dei corpi.
    #[test]
    fn base_packages_load() {
        for m in tm_nc::machines::BASE_MACHINES.iter() {
            let Some(pkg) = m.package.as_deref() else { continue };
            let dir = super::machine_dir(pkg);
            let p = tm_nc::package::read_package(&dir, pkg).unwrap_or_else(|e| panic!("{pkg}: {e}"));
            let parts = tm_nc::package::load_visuals(&dir, &p.urdf).unwrap_or_else(|e| panic!("{pkg}: {e}"));
            assert!(parts.len() >= 5 && parts.iter().all(|(_, v)| v.iter().all(|(c, _)| c.is_some())), "{pkg}");
        }
    }
}
