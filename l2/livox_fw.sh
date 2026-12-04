#!/bin/bash
# Aktualizacja oprogramowania Livox Mid-360S z maliny (po SSH), przez Livox-SDK2 / multi_lidars_upgrade.
# Uzycie:  bash ~/skaner/l2/livox_fw.sh [plik.bin]      (domyslnie ~/skaner/l2/firmware/LIVOX_MID360S_FW_35.01.0113.bin)
# Czujnik musi byc juz na kablu pod 192.168.2.1XX (livox_ustaw.py --ip auto), malina 192.168.2.2 na eth0.
# Aktualizacja idzie w tle (nohup) - zerwanie SSH jej nie przerywa. Log: ~/livox_fw.log
set -e
FW="${1:-$HOME/skaner/l2/firmware/LIVOX_MID360S_FW_35.01.0113.bin}"
HOST_IP="${LIVOX_HOST:-192.168.2.2}"
SDK="$HOME/Livox-SDK2"
BIN="$SDK/build/samples/multi_lidars_upgrade/multi_lidars_upgrade"
LOG="$HOME/livox_fw.log"
CFG="$HOME/livox_fw_cfg.json"

if [ "$1" = "--w-tle" ]; then   # wewnetrzne: wlasciwy przebieg w tle
  FW="$2"
  echo "== $(date '+%F %T') start, plik $FW"
  sudo systemctl stop skaner || true
  sudo "$BIN" "$CFG" "$FW" > "$HOME/livox_fw_sdk.log" 2>&1 &
  PID=$!
  KONIEC=$(( $(date +%s) + 900 ))          # max 15 min
  WYNIK=brak
  while [ "$(date +%s)" -lt "$KONIEC" ]; do
    sleep 2
    grep -a "Upgrade Progress" "$HOME/livox_fw_sdk.log" | tail -1
    if grep -aq "progress: 100" "$HOME/livox_fw_sdk.log"; then WYNIK=ok; break; fi
    if grep -aqE "state: (6|7)" "$HOME/livox_fw_sdk.log"; then WYNIK=blad; break; fi
    if ! kill -0 $PID 2>/dev/null; then WYNIK=przerwane; break; fi
  done
  sleep 5
  sudo kill $PID 2>/dev/null || true
  echo "== wynik: $WYNIK"
  if [ "$WYNIK" = ok ]; then
    echo "== czekam 60 s na restart czujnika..."
    sleep 60
    # SDK2 zostawia cele danych na multicast 224.1.1.5 - przywracamy jak dla rejestratora
    sudo python3 "$HOME/skaner/l2/livox_ustaw.py" --cel --tryb idle || true
    sleep 2
    sudo python3 "$HOME/skaner/l2/livox_ustaw.py" || true
  else
    echo "== NIE wylaczaj czujnika. Pelny log SDK: ~/livox_fw_sdk.log - wklej go Claude."
  fi
  echo "== $(date '+%F %T') koniec. Rejestrator: sudo systemctl start skaner"
  exit 0
fi

[ -f "$FW" ] || { echo "Brak pliku oprogramowania: $FW  (skopiuj go np. WinSCP do /home/$USER/)"; exit 1; }
ip -4 addr show eth0 | grep -q "inet $HOST_IP/" || { echo "eth0 nie ma adresu $HOST_IP - czujnik na kablu?"; exit 1; }

# 1. SDK2 (raz): pobranie i kompilacja samego programu aktualizacji
if [ ! -x "$BIN" ]; then
  echo "== Kompiluje Livox-SDK2 (raz, ok. 10-20 min na Pi 3B+)..."
  sudo apt-get install -y cmake build-essential git
  [ -d "$SDK" ] || git clone --depth 1 https://github.com/Livox-SDK/Livox-SDK2.git "$SDK"
  mkdir -p "$SDK/build" && cd "$SDK/build"
  cmake .. -DCMAKE_BUILD_TYPE=Release
  make -j2 multi_lidars_upgrade
fi

# 2. Konfiguracja: malina 192.168.2.2 jako host
cat > "$CFG" <<JSON
{
  "Mid360s": {
    "lidar_net_info": {"cmd_data_port": 56100, "push_msg_port": 56200, "point_data_port": 56300,
                       "imu_data_port": 56400, "log_data_port": 56500},
    "host_net_info": [{"host_ip": "$HOST_IP", "multicast_ip": "224.1.1.5",
                       "cmd_data_port": 56101, "push_msg_port": 56201, "point_data_port": 56301,
                       "imu_data_port": 56401, "log_data_port": 56501}]
  }
}
JSON

# 3. Przebieg w tle
echo "== Aktualizacja startuje w tle (log: $LOG). Nie odlaczaj zasilania czujnika!"
nohup bash "$0" --w-tle "$FW" > "$LOG" 2>&1 &
sleep 1
echo "== Podglad logu (Ctrl+C konczy tylko podglad, aktualizacja idzie dalej):"
tail -f "$LOG"
