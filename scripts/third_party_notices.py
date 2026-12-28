#!/usr/bin/env python3
"""Avvisi di terze parti dell'app: i crate che finiscono nell'eseguibile per il target (dipendenze normali
raggiungibili da toolmotion, senza quelle di build e di test), con licenza, sorgente e i testi di licenza del pacchetto.

Uso: python3 scripts/third_party_notices.py [--target aarch64-apple-darwin] [-o ThirdPartyNotices.txt]
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys

NAMES = ("LICENSE", "LICENCE", "COPYING", "NOTICE", "UNLICENSE", "COPYRIGHT")


# Testi standard presi da un crate che li include per intero (crate, file).
STANDARD = {"Apache-2.0": ("wgpu", "LICENSE.APACHE"), "MIT": ("wgpu", "LICENSE.MIT"), "BSL-1.0": ("clipper2-rust", "LICENSE")}


def license_files(folder: str, p: dict) -> list[str]:
    files = sorted(f for f in os.listdir(folder) if f.upper().startswith(NAMES) and os.path.isfile(os.path.join(folder, f)))
    # Caratteri incorporati (egui: Ubuntu, Hack, Noto Emoji): le loro licenze stanno accanto ai file in fonts/.
    fonts = os.path.join(folder, "fonts")
    if os.path.isdir(fonts):
        files += sorted(os.path.join("fonts", f) for f in os.listdir(fonts) if f.lower().endswith(".txt"))
    lf = p.get("license_file")
    if lf and os.path.basename(lf) not in files and os.path.isfile(os.path.join(folder, lf)):
        files.append(lf)
    return files


def host_target() -> str:
    out = subprocess.run(["rustc", "-vV"], capture_output=True, text=True, check=True).stdout
    return next(line.split(": ", 1)[1] for line in out.splitlines() if line.startswith("host: "))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--target", default=None)
    ap.add_argument("-o", "--output", default="ThirdPartyNotices.txt")
    args = ap.parse_args()
    target = args.target or host_target()
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    meta = json.loads(subprocess.run(["cargo", "metadata", "--format-version", "1", "--locked", "--filter-platform", target],
                                     cwd=here, capture_output=True, text=True, check=True).stdout)
    packages = {p["id"]: p for p in meta["packages"]}
    nodes = {n["id"]: n for n in meta["resolve"]["nodes"]}
    members = set(meta["workspace_members"])
    root = next(i for i in members if packages[i]["name"] == "toolmotion")
    # Solo le dipendenze normali: quelle di build (macro, build.rs) e di test non si distribuiscono.
    seen, stack = set(), [root]
    while stack:
        for d in nodes[stack.pop()]["deps"]:
            if any(k["kind"] is None for k in d["dep_kinds"]) and d["pkg"] not in seen:
                seen.add(d["pkg"])
                stack.append(d["pkg"])
    shipped = sorted((packages[i] for i in seen - members), key=lambda p: (p["name"], p["version"]))
    texts: dict[str, str] = {}
    where: dict[tuple[str, str], str] = {}
    out = [f"ToolMotion — avvisi di terze parti ({target})", "",
           f"L'app include {len(shipped)} componenti di terze parti, elencati qui con la loro licenza.",
           "Ogni testo di licenza compare una volta; i componenti successivi con lo stesso testo vi rimandano.", ""]
    missing = []
    for p in shipped:
        src = p.get("repository") or (p.get("source") or "").split("+", 1)[-1]
        out += ["=" * 100, f"{p['name']} {p['version']}", f"Licenza: {p.get('license') or 'vedi il testo'}", f"Sorgente: {src}", ""]
        folder = os.path.dirname(p["manifest_path"])
        files = license_files(folder, p)
        # Crate di un repository git o copiati in third_party (Solidcraft, solidcore, egui): i testi e gli avvisi
        # stanno alla radice del loro repository o workspace.
        up = folder
        copied = os.sep + "third_party" + os.sep in folder
        while not files and ((p.get("source") or "").startswith("git+") or copied) and not os.path.exists(os.path.join(up, ".cargo-ok")):
            if copied and os.path.basename(os.path.dirname(up)) == "third_party":
                break
            if os.path.dirname(up) == up:
                break
            up = os.path.dirname(up)
            files = license_files(up, {})
            folder = up
        if not files:
            missing.append(p["name"])
            out += [f"(Il pacchetto non contiene il testo: vale il testo standard di {p.get('license')}, in fondo.)", ""]
        for f in files:
            with open(os.path.join(folder, f), encoding="utf-8", errors="replace") as fh:
                text = fh.read().strip()
            key = hashlib.sha256(text.encode()).hexdigest()
            if key in texts:
                out += [f"--- {f}: stesso testo di {texts[key]}", ""]
            else:
                texts[key] = f"{p['name']} {p['version']} ({f})"
                out += [f"--- {f}", text, ""]
            where[(p["name"], f)] = texts[key]
    if missing:
        out += ["=" * 100, "Testi standard per i componenti che non li includono", ""]
        for name, (crate, f) in STANDARD.items():
            ref = where.get((crate, f))
            out += [f"--- {name}: " + (f"vedi il testo di {ref}" if ref else "testo su https://spdx.org/licenses/" + name + ".html"), ""]
    # Il codice adattato da altri progetti dentro i crate copiati: i pacchetti non hanno la cartella third_party.
    with open(os.path.join(here, "third_party", "solidcraft", "ATTRIBUTION.md"), encoding="utf-8") as fh:
        out += ["=" * 100, "SolidCraft (third_party/solidcraft/ATTRIBUTION.md)", "", fh.read().strip(), ""]
    with open(args.output, "w", encoding="utf-8") as fh:
        fh.write("\n".join(out) + "\n")
    print(f"{args.output}: {len(shipped)} componenti, {len(texts)} testi; senza testo nel pacchetto: {', '.join(missing) or 'nessuno'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
