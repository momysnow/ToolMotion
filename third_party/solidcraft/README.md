# Solidcraft (copia parziale)

La scena 3D di ToolMotion viene da **SolidCraft** (<https://github.com/tangency-labs/solidcraft>), sotto
licenza **MIT OR Apache-2.0** (`LICENSE-MIT`, `LICENSE-APACHE`, `NOTICE`). Qui ci sono solo i crate che
l'app usa, copiati con `git archive` dal commit `4729001a504b27168362ba05543282bb6ffd1bba`, con la
stessa struttura di cartelle e i manifest originali.

## Cosa c'è

- `crates/`: color, geom, kernel-api, kernel/services, kernel-solidcore, math, profile, smlib, viewport,
  viewport-egui, viewport-gpu.
- `solidcore/`: il kernel B-rep (port in Rust di NVIDIA SMLib, Apache-2.0; `solidcore/LICENSE`,
  `solidcore/NOTICE`) con i crate cad-* e solidcore-* che servono a leggere STEP e tassellare.
- `vendor/egui`, `vendor/winit`: le copie di egui e winit con le correzioni di Solidcraft (egui MIT OR
  Apache-2.0, winit Apache-2.0; i caratteri di `epaint_default_fonts` hanno le loro licenze accanto ai file).
- I file di licenza e di avviso di ogni livello e `THIRD-PARTY-LICENSES.txt`; di `ATTRIBUTION.md` solo le righe dei file
  presenti qui.

Tolti: le cartelle `tests/`, `benches/` ed `examples/` dei crate, tutto il resto del repository e il
materiale del marchio SolidCraft (nome, logo, icone: `LICENSE-BRAND`), che l'app non usa. Ne fa parte
`crates/viewport/src/app_icon.rs`, il logo disegnato in codice, tolto con la sua riga in `src/lib.rs`.

## Modifiche di ToolMotion

Aggiunti i quattro file STEP che lo script di build di `kernel-solidcore` incorpora (`crates/kernel-solidcore/embedded/`, come nel pacchetto pubblicato). Modificati tre file di `crates/viewport-gpu`:

- `src/view.rs` (segnato in testa): `CustomPass`, un disegno dell'host nel passaggio opaco della vista
  (il grezzo) e in quello preliminare dell'occlusione ambientale (`occlude`), e `CustomView::frame_px`;
- `src/view/ao.rs`: il disegno dell'host dopo quello del modello nel passaggio preliminare;
- `shaders/viewport.wgsl`, `lit_color`: la luce principale segue l'alto della stanza (`sky`) invece di Z,
  e il bit 3 di `sky.w` toglie i riflessi e lascia solo un'ombra leggera (il confronto col pezzo finito, dove il colore è una misura).

In `vendor/egui/crates/egui-winit/Cargo.toml` la feature `wayland` non chiede più `arboard?/wayland-data-control`: bastano gli
appunti di `smithay-clipboard`, senza altri crate.

## Aggiornare

Dal repository di Solidcraft, al nuovo commit: ripetere `git archive <commit> <percorsi>` in questa
cartella (l'elenco dei percorsi è quello sopra), togliere di nuovo test ed esempi e riapplicare le
modifiche qui sopra.
