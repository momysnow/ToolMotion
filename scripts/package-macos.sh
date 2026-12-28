#!/bin/bash
# .app e DMG dell'app per macOS: build release, pacchetto con
# icona e avvisi di terze parti, firma e DMG compresso con il collegamento ad Applicazioni.
# Firma: ad hoc (gira su questo Mac). Con TM_SIGN_IDENTITY="Developer ID Application: …" firma con hardened runtime
# per la distribuzione; la notarizzazione (xcrun notarytool) va fatta dopo, con l'account Apple.
# Uso: scripts/package-macos.sh → target/package/ToolMotion.app e ToolMotion-<versione>.dmg
set -euo pipefail
cd "$(dirname "$0")/.."
version=$(sed -n 's/^version = "\(.*\)"/\1/p' Cargo.toml | head -1)
cargo build --release --locked
out=target/package
app="$out/ToolMotion.app"
rm -rf "$app" "$out/dmg"
mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
cp target/release/toolmotion "$app/Contents/MacOS/ToolMotion"
cp assets/icon.icns "$app/Contents/Resources/ToolMotion.icns"
# Le macchine di base con modello (cartelle con macchina.tmm, URDF e STL): l'app le cerca in Resources/macchine.
mkdir -p "$app/Contents/Resources/macchine"
for d in crates/nc/macchine/*/; do cp -R "${d%/}" "$app/Contents/Resources/macchine/"; done
python3 -I scripts/third_party_notices.py -o "$app/Contents/Resources/ThirdPartyNotices.txt"
cp LICENSE NOTICE "$app/Contents/Resources/"
cat > "$app/Contents/Info.plist" <<PLIST
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
  <key>CFBundleDevelopmentRegion</key><string>en</string>
  <key>CFBundleLocalizations</key><array><string>en</string><string>it</string><string>de</string><string>fr</string><string>es</string><string>pt</string><string>zh-Hans</string></array>
  <key>CFBundleName</key><string>ToolMotion</string>
  <key>CFBundleDisplayName</key><string>ToolMotion</string>
  <key>CFBundleIdentifier</key><string>it.toolmotion.app</string>
  <key>CFBundleExecutable</key><string>ToolMotion</string>
  <key>CFBundleIconFile</key><string>ToolMotion</string>
  <key>CFBundlePackageType</key><string>APPL</string>
  <key>CFBundleVersion</key><string>${version}</string>
  <key>CFBundleShortVersionString</key><string>${version}</string>
  <key>LSApplicationCategoryType</key><string>public.app-category.developer-tools</string>
  <key>LSMinimumSystemVersion</key><string>11.0</string>
  <key>NSHighResolutionCapable</key><true/>
  <key>NSSupportsAutomaticGraphicsSwitching</key><true/>
</dict>
</plist>
PLIST
if [ -n "${TM_SIGN_IDENTITY:-}" ]; then
  codesign --force --options runtime --timestamp --sign "$TM_SIGN_IDENTITY" "$app"
else
  codesign --force --sign - "$app"
fi
codesign --verify --strict "$app"
mkdir -p "$out/dmg"
cp -R "$app" "$out/dmg/"
ln -s /Applications "$out/dmg/Applications"
python3 -I scripts/dmg_layout.py "$out/dmg"
hdiutil create -quiet -volname ToolMotion -srcfolder "$out/dmg" -ov -format UDZO "$out/ToolMotion-$version.dmg"
rm -rf "$out/dmg"
echo "$app"
echo "$out/ToolMotion-$version.dmg"
