#!/usr/bin/env bash
# Przykladowe nagranie z Livox Mid-360 jako sesja w przegladarce (budynek "Przykład Livox") - zeby przed dostawa
# Mid-360S sprawdzic cala droge liczenia na prawdziwych danych z Livoxa.
#   bash ~/GOLlidar/l2/przyklad_livox.sh [Office1] [Dormitory1 ...]      # nazwy nagran ze zbioru (bez .bag)
#   bash ~/GOLlidar/l2/przyklad_livox.sh /sciezka/do/wlasnego.bag        # dowolny rosbag ROS 1 ze sterownika Livox
# Zrodlo domyslne: Elevator LIO Dataset (Hugging Face, xiaofan0100/Elevator-LIO-Dataset, licencja CC BY 4.0) - budynki
# biurowe, akademik, kampus, galeria; Mid-360 z wbudowanym IMU. Nagrania zawieraja jazdy winda, w ktorych odometria
# sie gubi, wiec domyslnie bierzemy wycinek do pierwszej windy (LIVOX_CALOSC=1 = cale nagranie; LIVOX_DO=180 = pierwsze
# 180 s). Pobrany plik zostaje w ~/livox_przyklady (kolejne uruchomienie nie pobiera ponownie).
# Liczenie mapy: L2_LICZ=1 (zlecenie do przegladarki) albo przycisk "Policz mape L2" na stronie.
set -euo pipefail
DANE="${LIDAR_DIR:-$HOME/skany-lidar}"
PORT="${PORT:-8150}"
SKLAD="$HOME/livox_przyklady"; mkdir -p "$SKLAD"
URL="https://huggingface.co/datasets/xiaofan0100/Elevator-LIO-Dataset/resolve/main"
MM="$HOME/.local/bin/micromamba"; export MAMBA_ROOT_PREFIX="$HOME/.micromamba"
TU="$(cd "$(dirname "$0")" && pwd)"
PY() { if [ -x "$MM" ] && [ -d "$HOME/ros1_l2" ]; then "$MM" run -p "$HOME/ros1_l2" python "$@"; else python3 "$@"; fi; }
[ $# -gt 0 ] || set -- Office1
for X in "$@"; do
  if [ -f "$X" ]; then SRC="$X"; NAZ="$(basename "$X" .bag | tr -c 'A-Za-z0-9\n' _ | cut -c1-30)"
  else
    NAZ="$X"; SRC="$SKLAD/$NAZ.bag"
    if [ ! -s "$SRC" ]; then
      echo "pobieram $NAZ.bag (zwykle ok. 1 GB)..."
      curl -fL --retry 3 -C - -o "$SRC.czesc" "$URL/$NAZ.bag" && mv "$SRC.czesc" "$SRC" || { echo "nie udalo sie pobrac $URL/$NAZ.bag"; continue; }
    fi
  fi
  ISTN="$(ls -d "$DANE"/*_Przyklad_Livox_"$NAZ" 2>/dev/null | head -1 || true)"
  K="${ISTN:-$DANE/$(date +%Y%m%d_%H%M%S)_Przyklad_Livox_$NAZ}"
  mkdir -p "$K/_wynik/l2"
  ARG=(); [ "${LIVOX_CALOSC:-0}" = 1 ] || ARG+=(--do-windy); [ -z "${LIVOX_DO:-}" ] || ARG+=(--do "$LIVOX_DO")
  PY "$TU/livox_obcy_bag.py" "$SRC" "$K/l2.bag" "${ARG[@]}" | tee "$K/_wynik/l2/przyklad.log"
  echo livox > "$K/czujnik.txt"
  SEK="$(grep -o '[0-9]* s$' "$K/_wynik/l2/przyklad.log" | tail -1 | tr -dc '0-9' || true)"
  T0="$(date +%s)"; START="$(date -d "@$T0" -Iseconds | cut -c1-19)"
  {
    echo "nazwa=Przyklad_Livox_$NAZ"; echo "budynek=Przykład Livox"; echo "kondygnacja=$NAZ (Mid-360, cudze nagranie)"
    echo "start=$START"
    [ -n "$SEK" ] && echo "koniec=$(date -d "@$((T0 + SEK))" -Iseconds | cut -c1-19)"
    echo "l2=rosbag Livox Mid-360: $NAZ"
  } > "$K/info.txt"
  echo "sesja: $K ($(du -sh "$K/l2.bag" | cut -f1), ${SEK:-?} s)"
  if [ "${L2_LICZ:-0}" = 1 ]; then
    curl -fsS -X POST "http://127.0.0.1:$PORT/api/l2_licz?n=$(basename "$K")" && echo "  zlecono liczenie mapy"
  fi
done
