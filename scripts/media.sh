#!/bin/bash
# Immagini e animazioni del README (docs/media), catturate dall'app sugli esempi e sulle macchine di base.
# Usa una cartella dati vuota: macchine, programmi e preferenze personali non compaiono. Servono ffmpeg e img2webp.
# Uso: scripts/media.sh [nome…]   (senza nomi le rifà tutte; l'app si apre e si chiude da sola)
set -euo pipefail
cd "$(dirname "$0")/.."
cargo build --release --locked
work=$(mktemp -d); trap 'rm -r "$work"' EXIT
out=docs/media; mkdir -p "$out"
only=" $* "

# scatto <nome> <esempio> <preferenze> [VAR=valore…]: $work/<nome>.png, o la sequenza <nome>_000.png…
scatto() {
  local name=$1 sample=$2 prefs=$3; shift 3
  mkdir -p "$work/$name"; printf '%s' "$prefs" > "$work/$name/settings.json"
  env TM_DATA_DIR="$work/$name" TM_SHOT="$work/$name.png" TM_SAMPLE="$sample" "$@" target/release/toolmotion
}
serve() { [[ "$only" == "  " || "$only" == *" $1 "* ]]; }
# foto <nome> <esempio> <preferenze> <filtro ffmpeg> [VAR=valore…]
foto() {
  serve "$1" || return 0
  scatto "$1" "$2" "$3" "${@:5}"
  ffmpeg -v error -y -i "$work/$1.png" -vf "$4" -c:v libwebp -quality 88 "$out/$1.webp"
}
# film <nome> <esempio> <preferenze> <filtro ffmpeg> [VAR=valore…]: 15 fotogrammi al secondo, l'ultimo resta 2 secondi.
film() {
  serve "$1" || return 0
  scatto "$1" "$2" "$3" TM_FRAMES=110 "${@:5}"
  ffmpeg -v error -y -i "$work/$1_%03d.png" -vf "$4" "$work/$1-r_%03d.png"
  local frames=("$work/$1"-r_*.png) last
  last=${frames[${#frames[@]}-1]}
  # Ogni fotogramma completo: con i soli cambiamenti restano ombre a blocchi dove si muove la macchina intera.
  # Dove si muove solo l'utensile KMAX=9 non si nota e pesa un terzo.
  img2webp -loop 0 -kmin 0 -kmax "${KMAX:-1}" -lossy -q 70 -m 4 -d 67 "${frames[@]}" -d 2000 "$last" -o "$out/$1.webp" > /dev/null
}

# La girante in quattro riprese unite da dissolvenze: macchina, sgrossatura, finitura e un giro attorno al pezzo finito.
girante() {
  serve girante || return 0
  local view="{\"theme\":\"light\",$solo3d,\"view\":{$scena,\"showMachineFrame\":false}}" k=0 take
  # La prima foto aspetta il calcolo intero (un paio di minuti), le riprese lo ritrovano pronto.
  scatto girante impeller "$view" TM_TIME=1
  for take in "0.030..0.062 38,-2,2.4..46,0,1.9" "0.300..0.330 50,2,1.35..62,4,1.1" "0.800..0.830 38,8,0.95..52,8,0.75" "1..1 40,10,0.95..130,4,0.6"; do
    env TM_DATA_DIR="$work/girante" TM_SHOT="$work/girante-$k.png" TM_SAMPLE=impeller TM_FRAMES=48 TM_TIME="${take% *}" TM_CAMERA="${take#* }" target/release/toolmotion
    k=$((k + 1))
  done
  # Senza barre e pannelli.
  local taglia='crop=2140:1204:330:230,scale=1000:-2:flags=lanczos,format=yuv444p,settb=1/15'
  ffmpeg -v error -y -framerate 15 -i "$work/girante-0_%03d.png" -framerate 15 -i "$work/girante-1_%03d.png" -framerate 15 -i "$work/girante-2_%03d.png" -framerate 15 -i "$work/girante-3_%03d.png" \
    -filter_complex "[0]$taglia[a];[1]$taglia[b];[2]$taglia[c];[3]$taglia[d];[a][b]xfade=duration=0.4:offset=2.8[x];[x][c]xfade=duration=0.4:offset=5.6[y];[y][d]xfade=duration=0.4:offset=8.4" "$work/girante-r_%03d.png"
  local frames=("$work"/girante-r_*.png) last
  last=${frames[${#frames[@]}-1]}
  img2webp -loop 0 -kmin 0 -kmax 1 -lossy -q 72 -m 4 -d 67 "${frames[@]}" -d 2000 "$last" -o "$out/girante.webp" > /dev/null
}

scena='"showPath":false,"showRapids":false,"showWcs":false,"showEnvelope":false,"showMachine":true'
solo3d='"layout":"view","sidebar":false,"inspector":false,"showDro":false'
taglio='crop=2940:1538:0:104,scale=1000:-2:flags=lanczos'   # senza barra del titolo e barra di stato

KMAX=9 film fresatura plate '{"theme":"dark","inspector":false}' 'scale=1200:-2:flags=lanczos' TM_TIME=0..1
girante
film tornio cflange "{$solo3d,\"view\":{$scena,\"showMachineFrame\":true,\"machineFrameTransparent\":true}}" "$taglio" TM_TIME=0.02..0.98 TM_ZOOM=2
foto tornio-verticale vtl "{$solo3d,\"view\":{$scena,\"showMachineFrame\":true,\"machineFrameTransparent\":false}}" "$taglio" TM_TIME=0.5 TM_ZOOM=2.5
foto macchine plate '{"inspector":false}' 'scale=1400:-2:flags=lanczos' TM_WINDOW=machines:16
foto utensili lathe '{"inspector":false}' 'scale=1400:-2:flags=lanczos' TM_WINDOW=tool-editor
foto confronto plate '{"inspector":false}' 'scale=1400:-2:flags=lanczos' TM_WINDOW=compare
ls -lh "$out"
