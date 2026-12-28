//! Su Windows mette l'icona dentro ToolMotion.exe: `assets/icon.ico` diventa un file di risorse (.res) per il linker.

fn main() {
    println!("cargo:rerun-if-changed=assets/icon.ico");
    if std::env::var("CARGO_CFG_TARGET_ENV").as_deref() != Ok("msvc") { return; }
    let ico = std::fs::read("assets/icon.ico").expect("assets/icon.ico");
    let u16_at = |i: usize| u16::from_le_bytes([ico[i], ico[i + 1]]);
    let u32_at = |i: usize| u32::from_le_bytes(ico[i..i + 4].try_into().unwrap()) as usize;
    let mut res = vec![];
    // La prima risorsa, vuota, dice che il file è a 32 bit.
    resource(&mut res, 0, 0, &[]);
    let mut group = ico[..6].to_vec();
    for k in 0..usize::from(u16_at(4)) {
        let entry = 6 + 16 * k;
        let (size, at) = (u32_at(entry + 8), u32_at(entry + 12));
        resource(&mut res, 3, k as u16 + 1, &ico[at..at + size]);
        // Nella risorsa al posto della posizione nel file c'è il numero dell'immagine.
        group.extend_from_slice(&ico[entry..entry + 12]);
        group.extend_from_slice(&(k as u16 + 1).to_le_bytes());
    }
    resource(&mut res, 14, 1, &group);
    let out = std::path::Path::new(&std::env::var("OUT_DIR").unwrap()).join("icon.res");
    std::fs::write(&out, res).unwrap();
    println!("cargo:rustc-link-arg-bins={}", out.display());
}

/// Intestazione RESOURCEHEADER con tipo e nome numerici, poi i dati allineati a 4 byte.
fn resource(out: &mut Vec<u8>, kind: u16, name: u16, data: &[u8]) {
    for v in [data.len() as u32, 32] { out.extend_from_slice(&v.to_le_bytes()); }
    let flags = if kind == 0 { 0 } else { 0x1010 };
    for v in [0xffff, kind, 0xffff, name, 0, 0, flags, 0, 0, 0, 0, 0] { out.extend_from_slice(&u16::to_le_bytes(v)); }
    out.extend_from_slice(data);
    while out.len() % 4 != 0 { out.push(0); }
}
