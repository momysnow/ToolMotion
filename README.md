<p align="center">
  <img src="assets/icon.svg" width="128" alt="ToolMotion logo">
</p>

<h1 align="center">ToolMotion</h1>

<p align="center">
  A CNC program editor and simulator for milling and turning, written in Rust.
</p>

![A milling program from start to finish: the active line moves through the editor while the stock is machined](docs/media/fresatura.webp)

Open a program, press play and watch the part take shape: each surface takes the color of the tool that cut it, and the
editor follows the line being machined. The red dots are detected collisions: here, the drill also goes through the
parallels under the part.

**[Download](https://github.com/momysnow/ToolMotion/releases/latest)** for macOS, Windows and Linux.

The interface is in English by default; Italian, German, French, Spanish, Portuguese and Chinese can be chosen in the
settings.

## Features

### The machine really moves

Tilting tables, heads and turrets follow the program using the kinematics of the selected machine, with checks for
collisions and axis overtravel.

With a model of the finished part, the view can color the machined stock by its distance from it: in tolerance, excess
material, missing material.

![A turbocharger impeller machined on a 5-axis center with an A/C tilting table: roughing in blue, finishing in orange, then the finished part](docs/media/girante.webp)

### Turning, C axis and live tools

Profile roughing and finishing, grooves, threads and tailstock; on lathes with a C axis, also face and radial milling and
drilling.

![Slant-bed lathe with C axis: turning, a milled hexagon and holes, with the turret changing tools](docs/media/tornio.webp)

### Machines and tools

Eighteen built-in machines, both mills and lathes, eight of them with a full 3D model. More can be imported from a folder
([format](FORMATO_MACCHINA.md), in Italian).

Plugins add machines, or tool imports from other formats: a plugin is a folder with a manifest and, for imports, a program
in any language ([format](FORMATO_PLUGIN.md), in Italian; [example](esempi/plugin-csv)). That program runs with your
permissions: install only plugins you trust.

| Machine library | Vertical lathe |
|---|---|
| ![Machine library with the 3D preview and axis travels](docs/media/macchine.webp) | ![Vertical lathe machining a flange](docs/media/tornio-verticale.webp) |
| **Tool editor** | **Version comparison** |
| ![Editing a turning tool, with the insert shape](docs/media/utensili.webp) | ![Two versions of the same program side by side with the changed lines highlighted](docs/media/confronto.webp) |

### Languages

ISO G-code (Fanuc and similar), Siemens Sinumerik and Heidenhain. Stock and fixture models can be imported from STEP
and STL.

The 3D scene uses the [SolidCraft](https://github.com/tangency-labs/solidcraft) renderer; STEP models are read with the
solidcore kernel.

### Limits and safety

ToolMotion helps you find mistakes before you get to the machine. It does not replace the prove-out: always check
origins, tools, fixtures and the first part on the real control. It comes without any warranty, as the
[license](LICENSE) says. Known limits:

- the machine models are generic: collisions are checked against them, not against your
  machine, unless you import its model;
- cutter compensation (G41/G42) is off by default for ISO and Siemens milling, and not simulated on lathes;
- lathe programs are read in Fanuc and Haas ISO only; G107 and sub-spindles are not simulated;
- collisions are not checked while a magazine changes the tool, nor for the tools parked on a turret.

## Build and run

You need Rust 1.95 or later. On Debian or Ubuntu, first install the libraries the release build uses:
`sudo apt-get install libxkbcommon-dev libwayland-dev libx11-dev libxcursor-dev libxi-dev libxrandr-dev libgl1-mesa-dev`.

```bash
cargo run --release
cargo test --workspace
```

- `TM_SHOT=file.png` saves the window (1470×845) and exits; `TM_SHOT_DARK=1` uses the dark theme.
- `scripts/media.sh` regenerates the images and animations on this page (requires `ffmpeg` and `img2webp`).
- `TM_DATA_DIR=folder` uses a different folder for preferences and libraries (for tests and screenshots).
- Fonts are read from the system and not redistributed: SF Pro and SF Mono on macOS, Segoe UI and Cascadia Code or
  Consolas on Windows, Ubuntu, Noto or DejaVu on Linux; if they are missing, egui's own fonts are used.

## Packages

GitHub Actions (`.github/workflows/release.yml`) builds a release for every `v*` tag:

- **macOS** (`.dmg`, Apple silicon only; on an Intel Mac, build from source): open it and drag ToolMotion onto
  Applications.
- **Windows** (`-setup.exe`): installs for the current user, no administrator rights needed. A `.zip` is there too.
- **Linux** (`.deb` for Ubuntu 24.04, Debian 13 or later; `.tar.gz` for the others).

Each one has `LICENSE`, `NOTICE`, `ThirdPartyNotices.txt` and the built-in machines. The packages are not signed with a
paid certificate, so the first launch needs one more step:

- **macOS**: try to open the app, then choose System Settings > Privacy & Security > Open Anyway.
- **Windows**: in the SmartScreen window choose More info > Run anyway.

To build locally on macOS, run `scripts/package-macos.sh` (ad hoc signature; set `TM_SIGN_IDENTITY` to sign for
distribution, then notarize). The `.deb` is made by the release workflow with `scripts/package-deb.sh`.

## Project layout

- `src/`: the app (interface, scene, session, editor).
- `crates/nc/`: program parsing, machines, tools, simulation. `crates/nc/macchine/`: the built-in machines, generic
  models made for this project.
- `crates/nc/i18n/`: the translations, one JSON file per language; the Italian text in the code is the key.
- `packaging/`: the Windows installer and the Linux desktop entry.
- `third_party/solidcraft/`: the parts of SolidCraft and solidcore used by the app, with their licenses.
- `FORMATO_MACCHINA.md`: the machine folder format (URDF + `macchina.tmm` + `controllo.tmc`), in Italian.
- `FORMATO_PLUGIN.md`, `esempi/plugin-csv/`: the plugin format, in Italian, and an example.

## Reporting problems

Open a [GitHub issue](https://github.com/momysnow/ToolMotion/issues), in English or Italian, with the program and the
machine you were using. The comments in the code are in Italian.

## Trademarks

Manufacturer and control names (Haas, Fanuc, Heidenhain, Siemens, Mazak, Okuma…) are used only to identify the languages
the program reads. They belong to their respective owners, and ToolMotion is not affiliated with them.

## License

[Apache-2.0](LICENSE). Third-party notices and components: [NOTICE](NOTICE).
