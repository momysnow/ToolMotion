#!/usr/bin/env python3
"""Scrive il .DS_Store del DMG: finestra a icone grandi, ToolMotion a sinistra e Applicazioni a destra, da trascinare lì.

A mano perché chiederlo al Finder non funziona senza schermo né permessi (GitHub Actions). Il formato è un albero B dentro un
allocatore «buddy»: qui basta una foglia sola. Uso: dmg_layout.py <cartella del DMG>
"""
import plistlib
import struct
import sys


def record(name, code, kind, data):
    return struct.pack(">I", len(name)) + name.encode("utf-16-be") + code + kind + data


def blob(b):
    return struct.pack(">I", len(b)) + b


def place(x, y):
    return blob(struct.pack(">IIII", x, y, 0xFFFFFFFF, 0xFFFF0000))


window = plistlib.dumps({
    "ContainerShowSidebar": False, "ShowPathbar": False, "ShowSidebar": False, "ShowStatusBar": False, "ShowTabView": False,
    "ShowToolbar": False, "SidebarWidth": 0, "WindowBounds": "{{300, 300}, {560, 340}}",
}, fmt=plistlib.FMT_BINARY)
icons = plistlib.dumps({
    "arrangeBy": "none", "backgroundColorBlue": 1.0, "backgroundColorGreen": 1.0, "backgroundColorRed": 1.0, "backgroundType": 1,
    "gridOffsetX": 0.0, "gridOffsetY": 0.0, "gridSpacing": 100.0, "iconSize": 128.0, "labelOnBottom": True, "showIconPreview": True,
    "showItemInfo": False, "textSize": 13.0, "viewOptionsVersion": 1,
}, fmt=plistlib.FMT_BINARY)
# In ordine di nome e poi di codice.
records = [
    record(".", b"bwsp", b"blob", blob(window)),
    record(".", b"icvp", b"blob", blob(icons)),
    record(".", b"vSrn", b"long", struct.pack(">I", 1)),
    record("Applications", b"Iloc", b"blob", place(410, 150)),
    record("ToolMotion.app", b"Iloc", b"blob", place(150, 150)),
]
leaf = struct.pack(">II", 0, len(records)) + b"".join(records)
assert len(leaf) <= 4096

# Blocchi (posizione, log2 della misura): 0 indice, 1 descrizione dell'albero, 2 foglia.
blocks = [(2048, 11), (32, 5), (4096, 12)]
root = struct.pack(">II", len(blocks), 0)
root += b"".join(struct.pack(">I", at | size) for at, size in blocks) + bytes(4 * (256 - len(blocks)))
root += struct.pack(">I", 1) + b"\x04DSDB" + struct.pack(">I", 1)
used = {size for _, size in blocks}
for size in range(32):
    free = [1 << size] if 5 < size < 31 and size not in used else []
    root += struct.pack(">I", len(free)) + b"".join(struct.pack(">I", at) for at in free)
assert len(root) <= 2048

space = bytearray(8192)
space[0:32] = b"Bud1" + struct.pack(">III", 2048, 2048, 2048) + bytes.fromhex("0000100c000000870000200b00000000")
space[32:52] = struct.pack(">IIIII", 2, 0, len(records), 1, 4096)
space[2048:2048 + len(root)] = root
space[4096:4096 + len(leaf)] = leaf
with open(sys.argv[1] + "/.DS_Store", "wb") as f:
    f.write(struct.pack(">I", 1) + space)
