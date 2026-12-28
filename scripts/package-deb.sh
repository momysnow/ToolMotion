#!/bin/bash
# Pacchetto .deb per Debian e Ubuntu a 64 bit. L'app sta in /usr/lib/toolmotion (l'eseguibile con accanto `macchine`), il
# comando `toolmotion` è un collegamento.
# Uso: scripts/package-deb.sh <cartella con ToolMotion, macchine e licenze> <versione> <cartella di uscita>
set -euo pipefail
src=$1 version=$2 out=$3
here=$(cd "$(dirname "$0")/.." && pwd)
root=$(mktemp -d)
trap 'rm -rf "$root"' EXIT
chmod 755 "$root"
install -d "$root/DEBIAN" "$root/usr/bin" "$root/usr/lib/toolmotion" "$root/usr/share/applications" "$root/usr/share/doc/toolmotion" "$root/usr/share/icons/hicolor/512x512/apps" "$root/usr/share/icons/hicolor/scalable/apps"
install -m 755 "$src/ToolMotion" "$root/usr/lib/toolmotion/toolmotion"
cp -R "$src/macchine" "$root/usr/lib/toolmotion/"
ln -s ../lib/toolmotion/toolmotion "$root/usr/bin/toolmotion"
install -m 644 "$here/packaging/toolmotion.desktop" "$root/usr/share/applications/"
install -m 644 "$here/assets/icon-512.png" "$root/usr/share/icons/hicolor/512x512/apps/toolmotion.png"
install -m 644 "$here/assets/icon.svg" "$root/usr/share/icons/hicolor/scalable/apps/toolmotion.svg"
install -m 644 "$src/LICENSE" "$root/usr/share/doc/toolmotion/copyright"
install -m 644 "$src/NOTICE" "$src/ThirdPartyNotices.txt" "$root/usr/share/doc/toolmotion/"
chmod -R u=rwX,go=rX "$root/usr"
# Le librerie che la finestra e la scheda grafica aprono da sole all'avvio, non quelle che si vedono con ldd.
cat > "$root/DEBIAN/control" <<CONTROL
Package: toolmotion
Version: $version
Architecture: amd64
Maintainer: ToolMotion <momysnow@users.noreply.github.com>
Installed-Size: $(du -sk "$root/usr" | cut -f1)
Depends: libc6 (>= 2.39), libgcc-s1, libxkbcommon0, libxkbcommon-x11-0, libwayland-client0, libx11-6, libx11-xcb1, libxcb1, libxcursor1, libxi6, libxrandr2, libvulkan1, libegl1
Recommends: mesa-vulkan-drivers, xdg-desktop-portal, fonts-noto-core | fonts-dejavu-core
Suggests: fonts-noto-cjk
Section: science
Priority: optional
Homepage: https://github.com/momysnow/ToolMotion
Description: CNC program editor and simulator
 Reads milling and turning programs, shows the machine moving in 3D and
 removes the material, checking collisions and axis overtravel.
CONTROL
mkdir -p "$out"
dpkg-deb --root-owner-group --build "$root" "$out/ToolMotion-$version-linux-x64.deb"
