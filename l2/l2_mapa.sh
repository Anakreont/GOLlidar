#!/usr/bin/env bash
# Wywolywane przez ~/bin/l2_mapa wewnatrz srodowiska ~/ros1_l2.  Argumenty: <ws> <bag> [wynik]
set -eo pipefail
WS="$1"; WE="$(realpath "$2")"; TU="$(cd "$(dirname "$0")" && pwd)"
BAG_TYMCZ=0
if [ -d "$WE" ] && [ ! -s "$WE/l2.bin" ] && [ -s "$WE/l2.bag" ]; then   # sesja z gotowym rosbagiem (np. przyklad Unitree) - bez dekodowania
  WY="$(realpath -m "${3:-$WE/_wynik/l2}")"; mkdir -p "$WY"
  BAG="$WE/l2.bag"
elif [ -d "$WE" ]; then                   # katalog sesji skanera z l2.bin -> najpierw rosbag
  [ -f "$WE/l2.bin" ] || { echo "brak $WE/l2.bin"; exit 1; }
  # twarze w klatkach kamery i zdjeciach - zamazane na stale (kamera_anon.bin, _anon/), systemowy python z OpenCV
  /usr/bin/python3 "$TU/twarze.py" "$WE" || echo "UWAGA: zamazywanie twarzy nie wyszlo (pip install --user opencv-python-headless)"
  WY="$(realpath -m "${3:-$WE/_wynik/l2}")"; mkdir -p "$WY"
  BAG="$WY/l2.bag"; BAG_TYMCZ=1
  python "$TU/l2_bag.py" "$WE" "$BAG"
else
  BAG="$WE"; WY="$(realpath -m "${3:-$(dirname "$BAG")/l2_wynik}")"; mkdir -p "$WY"
fi
source "$WS/devel/setup.bash"
# wlasny wolny port ROS na kazde liczenie (2.12: dwa liczenia na wspolnym 11411 psuly sobie nawzajem Point-LIO)
PORT_ROS=$(python3 -c 'import socket;s=socket.socket();s.bind(("127.0.0.1",0));print(s.getsockname()[1])')
export ROS_MASTER_URI=http://localhost:$PORT_ROS ROS_HOSTNAME=localhost
PCD="$WS/src/point_lio_unilidar/PCD/scans.pcd"; rm -f "$PCD"
roscore -p $PORT_ROS > "$WY/roscore.log" 2>&1 & RC=$!
sleep 4
# parametry Point-LIO z GOLlidar (point_lio_l2.launch, domyslne jak u Unitree); strojenie: L2_PL="filter_size_surf:=0.2 ..."
echo "== Point-LIO: ${L2_PL:-parametry domyslne}"
roslaunch "$TU/point_lio_l2.launch" $L2_PL > "$WY/pointlio.log" 2>&1 & PL=$!
sleep 4
# zapis wyniku Point-LIO (trasa + skany w ukladzie mapy) do zamykania petli (l2_petle.py); kasowany po uzyciu
RB=""
if [ "${L2_PETLE:-1}" = 1 ]; then
  rosbag record -O "$WY/pointlio_wynik.bag" /pointlio/odom /pointlio/cloud_registered __name:=zapis_wyniku > "$WY/zapis.log" 2>&1 & RB=$!
  sleep 2
fi
TEMPO="${L2_TEMPO:-1}"                    # L2_TEMPO=2 -> odtwarzanie 2x szybciej (Point-LIO musi nadazyc)
echo "== odtwarzam $BAG (tempo x$TEMPO wzgledem czasu nagrania)"
rosbag play --quiet -r "$TEMPO" "$BAG" > "$WY/rosbag.log" 2>&1
sleep 5
if [ -n "$RB" ]; then kill -INT $RB; wait $RB || true; fi
kill -INT $PL; wait $PL || true         # Point-LIO zapisuje mape (scans.pcd) przy zamknieciu
kill -INT $RC; wait $RC || true
[ -f "$PCD" ] || { echo "brak $PCD - zobacz $WY/pointlio.log"; exit 1; }
cp "$PCD" "$WY/chmura.pcd"
# trasa (wysokosc glowicy) -> podzial jednego nagrania na kondygnacje (parter + pietro + poddasze bez zatrzymywania)
# znaczniki "Jestem tu" z rejestratora -> nazwy pomieszczen na rzucie L2
ZN=""; if [ -d "$WE" ] && [ -f "$WE/znaczniki.txt" ]; then ZN="--znaczniki $WE/znaczniki.txt"; fi
TR=""
if [ -n "$RB" ] && [ -f "$WY/pointlio_wynik.bag" ] && python "$TU/l2_trasa.py" "$WY/pointlio_wynik.bag" "$WY/trasa.csv"; then TR="--trasa $WY/trasa.csv"; fi
python "$TU/l2_rzut.py" "$WY/chmura.pcd" "$WY" $TR $ZN
# kontrola jakosci przed strojeniem (czas, osie, montaz): kontrola_l2.txt/json - blad nie przerywa
if [ -n "$TR" ]; then python "$TU/l2_kontrola.py" "$WY/chmura.pcd" "$WY/trasa.csv" "$WY" --log "$WY/pointlio.log" || echo "kontrola L2 nieudana"; fi
# druga wersja mapy: z zamknieciem petli (mapa bez petli zostaje w $WY, z petlami w $WY/petle) - blad nie psuje wyniku
if [ -n "$RB" ] && [ -f "$WY/pointlio_wynik.bag" ]; then
  echo "== zamykanie petli"
  # petle/trasa.csv = trasa po petlach i korekcie Z (dryf w pionie) - kondygnacje liczone z niej
  # gesta chmura z surowych skanow l2.bag (Point-LIO zapisuje tylko przerzedzone) - dla obu wersji mapy
  if python "$TU/l2_petle.py" "$WY/pointlio_wynik.bag" "$WY/petle" --surowe "$BAG" --gesta-bez "$WY/chmura_gesta.pcd" && \
     TRP="$TR" && { [ -s "$WY/petle/trasa.csv" ] && TRP="--trasa $WY/petle/trasa.csv" || true; } && \
     python "$TU/l2_rzut.py" "$WY/petle/chmura.pcd" "$WY/petle" $TRP $ZN; then
    echo "== wynik z petlami: $WY/petle"
    python "$TU/l2_kontrola.py" "$WY/petle/chmura.pcd" "${TRP#--trasa }" "$WY/petle" || echo "kontrola L2 (petle) nieudana"
  else
    echo "zamykanie petli nieudane - zostaje mapa bez petli"; mkdir -p "$WY/petle"; echo "zamykanie petli nieudane - szczegoly w przebieg.log" > "$WY/petle/blad.txt"
  fi
  if [ -s "$WY/chmura_gesta.pcd" ]; then               # mapa bez petli: gesta chmura zamiast scans.pcd -> rzut jeszcze raz
    echo "== mapa bez petli z gesta chmura"
    mv -f "$WY/chmura_gesta.pcd" "$WY/chmura.pcd"
    python "$TU/l2_rzut.py" "$WY/chmura.pcd" "$WY" $TR $ZN || echo "rzut z gesta chmura nieudany"
    if [ -n "$TR" ]; then python "$TU/l2_kontrola.py" "$WY/chmura.pcd" "$WY/trasa.csv" "$WY" --log "$WY/pointlio.log" || true; fi
  fi
  if [ "${L2_ZOSTAW_BAG:-0}" != 1 ]; then rm -f "$WY/pointlio_wynik.bag"; fi
fi
# rosbag zrobiony z l2.bin jest tak duzy jak nagranie i da sie go odtworzyc w kazdej chwili - kasujemy (miejsce na dysku)
if [ "$BAG_TYMCZ" = 1 ] && [ "${L2_ZOSTAW_BAG:-0}" != 1 ]; then rm -f "$BAG"; fi
# lekki podglad chmury do strony (zakladka L2 -> Chmura 3D); przegladarka zrobi go sama, gdy go nie ma
# + gesty podglad na komputer (2 cm, do 2,5 mln pkt, ok. 15 MB)
for D in "$WY" "$WY/petle"; do
  [ -f "$D/chmura.pcd" ] || continue
  python "$TU/l2_podglad3d.py" "$D/chmura.pcd" "$D/podglad3d.bin" || echo "podglad 3D nieudany ($D)"
  python "$TU/l2_podglad3d.py" "$D/chmura.pcd" "$D/podglad3d_gesty.bin" --voxel 0.02 --max 2500000 || echo "gesty podglad 3D nieudany ($D)"
done
echo "== wynik: $WY (rzut.png, rzut.dxf, wysokosci.txt)"
