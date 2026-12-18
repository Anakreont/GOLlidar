#!/usr/bin/env bash
# Wywolywane przez ~/bin/l2_mapa wewnatrz srodowiska ~/ros1_l2.  Argumenty: <ws> <bag> [wynik]
set -eo pipefail
WS="$1"; WE="$(realpath "$2")"; TU="$(cd "$(dirname "$0")" && pwd)"
BAG_TYMCZ=0
# 4.12.2026: czasy etapow w przebieg.log ("[czas] ...") - do przyspieszania liczenia
TL=$SECONDS
czas() { echo "[czas] $1: $((SECONDS - TL)) s (od startu $SECONDS s)"; TL=$SECONDS; }
# twarze (kamera_anon.bin, _anon/) w tle, rownolegle z dekodowaniem i SLAM - nic dalej ich nie potrzebuje
TW=""
twarze_w_tle() { /usr/bin/python3 "$TU/twarze.py" "$WE" > "$WY/twarze.log" 2>&1 || echo "UWAGA: zamazywanie twarzy nie wyszlo - $WY/twarze.log" >> "$WY/twarze.log" & TW=$!; }
# 6.12.2026: ustawienia liczenia JEDNEGO nagrania - plik l2_env.txt w katalogu sesji (wiersze L2_NAZWA=wartosc, # = komentarz).
# Dziala takze przy "Policz mape od nowa" z przegladarki (liczenie obok przegladarki klocilo sie z jej automatem wznawiania).
if [ -d "$WE" ] && [ -f "$WE/l2_env.txt" ]; then
  while IFS='=' read -r K V; do
    case "$K" in L2_[A-Z0-9_]*) export "$K=$V"; echo "== ustawienie nagrania (l2_env.txt): $K=$V";; esac
  done < <(grep -v '^[[:space:]]*#' "$WE/l2_env.txt" | tr -d '\r')
fi
# czujnik: Livox Mid-360S (livox.bin z rejestratora) albo Unitree L2 (l2.bin) - ta sama dalsza droga (rosbag -> SLAM -> rzut)
CZUJNIK=l2
if [ -d "$WE" ] && [ -s "$WE/livox.bin" ] && [ "$(stat -c %s "$WE/livox.bin")" -gt "$(stat -c %s "$WE/l2.bin" 2>/dev/null || echo 0)" ]; then
  CZUJNIK=livox
fi
if [ "$CZUJNIK" = livox ]; then           # sesja z Livox Mid-360S -> rosbag (/livox/cloud, /livox/imu)
  WY="$(realpath -m "${3:-$WE/_wynik/l2}")"; mkdir -p "$WY"
  twarze_w_tle
  BAG="$WY/l2.bag"; BAG_TYMCZ=1
  python "$TU/livox_bag.py" "$WE" "$BAG"
  czas "livox.bin -> rosbag"
  # polozenie lidaru w ukladzie IMU (do gestej chmury w l2_petle.py) - instrukcja Mid-360S
  export L2_EXT_T="-0.011,-0.02329,0.04412"
elif [ -d "$WE" ] && [ ! -s "$WE/l2.bin" ] && [ -s "$WE/l2.bag" ]; then   # sesja z gotowym rosbagiem (np. przyklad Unitree) - bez dekodowania
  WY="$(realpath -m "${3:-$WE/_wynik/l2}")"; mkdir -p "$WY"
  BAG="$WE/l2.bag"
  # gotowy rosbag z Livoxa (przyklad_livox.sh: czujnik.txt = livox) - tematy /livox/..., polozenie IMU jak w Mid-360
  if [ "$(tr -d '[:space:]' < "$WE/czujnik.txt" 2>/dev/null)" = livox ]; then
    CZUJNIK=livox; export L2_EXT_T="-0.011,-0.02329,0.04412"
  fi
elif [ -d "$WE" ]; then                   # katalog sesji skanera z l2.bin -> najpierw rosbag
  [ -f "$WE/l2.bin" ] || { echo "brak $WE/l2.bin"; exit 1; }
  # twarze w klatkach kamery i zdjeciach - zamazane na stale (kamera_anon.bin, _anon/), systemowy python z OpenCV
  WY="$(realpath -m "${3:-$WE/_wynik/l2}")"; mkdir -p "$WY"
  twarze_w_tle
  BAG="$WY/l2.bag"; BAG_TYMCZ=1
  python "$TU/l2_bag.py" "$WE" "$BAG"
else
  BAG="$WE"; WY="$(realpath -m "${3:-$(dirname "$BAG")/l2_wynik}")"; mkdir -p "$WY"
fi
# 6.12.2026 (decyzja Piotra 21:38 po obejrzeniu testu 3, doprecyzowane 22:00 probami na tescie 3 i 5): dla Livoxa wyrownanie
# trasy BEZ wiezu "lokalny sufit / podloga sa poziome" (L2_WYR_NORM=0) i z mocniejszym pionem z akcelerometru (okno 5 s,
# sigma 0,5 st.). Ten wiez utrwalal w garazu przechyl ok. 5 st. odziedziczony ze SLAM. Wiez wspolnego poziomu kondygnacji
# ZOSTAJE (bez niego obejscie budynku z zewnatrz rozjezdza sie w pionie - test 5). Powrot do dawnego: L2_WYR_NORM=1
# L2_PION_OKNO=1.5 L2_PION_SIGMA=1.2 (w srodowisku albo w l2_env.txt nagrania). Unitree L2 bez zmian.
if [ "$CZUJNIK" = livox ]; then
  export L2_WYR_NORM="${L2_WYR_NORM:-0}" L2_PION_OKNO="${L2_PION_OKNO:-5}" L2_PION_SIGMA="${L2_PION_SIGMA:-0.5}"
  echo "== wyrownanie Livox: L2_WYR_NORM=$L2_WYR_NORM L2_PION_OKNO=$L2_PION_OKNO L2_PION_SIGMA=$L2_PION_SIGMA"
  # 6.12.2026 23:50 (Piotr 23:17: "sprawdz efekty, jak beda dobre - wdroz"): wygladzanie gestej chmury do lokalnych plaszczyzn.
  # Test 3 / test 1: lico scian 31,0 / 23,1 -> 13,3 / 11,6 mm, sufit i podloga 17,8 / 15,5 -> 6,7 / 5,8 mm (czujnik nieruchomy
  # 5-9 mm), +14-38 s liczenia; wymiary i poziomy bez zmian. Wylaczenie: L2_GLADZ=0 (srodowisko albo l2_env.txt nagrania).
  export L2_GLADZ="${L2_GLADZ:-1}"; echo "== gesta chmura Livox: L2_GLADZ=$L2_GLADZ"
fi
source "$WS/devel/setup.bash"
# wlasny wolny port ROS na kazde liczenie (2.12: dwa liczenia na wspolnym 11411 psuly sobie nawzajem Point-LIO)
PORT_ROS=$(python3 -c 'import socket;s=socket.socket();s.bind(("127.0.0.1",0));print(s.getsockname()[1])')
export ROS_MASTER_URI=http://localhost:$PORT_ROS ROS_HOSTNAME=localhost
# program liczacy trase: Point-LIO (domyslnie) albo FAST-LIO2 (L2_SLAM=fastlio, po l2/instaluj_fastlio.sh) - reszta bez zmian
SLAM="${L2_SLAM:-pointlio}"
if [ "$SLAM" = fastlio ]; then
  PCD="$WS/src/FAST_LIO/PCD/scans.pcd"; LAUNCH="$TU/fast_lio_$CZUJNIK.launch"; TEMATY="/Odometry /cloud_registered"
else
  PCD="$WS/src/point_lio_unilidar/PCD/scans.pcd"; LAUNCH="$TU/point_lio_$CZUJNIK.launch"; TEMATY="/pointlio/odom /pointlio/cloud_registered"
fi
echo "== czujnik: $CZUJNIK, program: $SLAM ($(basename "$LAUNCH"))"
# 3.12.2026: odtwarzanie domyslnie 2x szybciej (L2_TEMPO=1 = jak dawniej). Proba na 07:41 i 16:28: wynik przy 2x identyczny
# z 1x co do skanu (te same petle, ta sama ocena mapy), calosc 915 -> 625 s i 440 -> 329 s. Zabezpieczenie: gdy SLAM nie
# nadazy (obciazony serwer) i przetworzy mniej niz 97 % chmur nagrania, liczenie jest powtarzane w tempie 1x.
slam() {
  TEMPO="$1"
  rm -f "$PCD"
  roscore -p $PORT_ROS > "$WY/roscore.log" 2>&1 & RC=$!
  czekaj_ros() { for _ in $(seq 1 60); do rosnode list 2>/dev/null | grep -q "$1" && return 0; sleep 0.25; done; return 1; }   # 4.12: zamiast stalych pauz
  czekaj_ros /rosout || sleep 2
  # parametry Point-LIO z GOLlidar (point_lio_l2.launch, domyslne jak u Unitree); strojenie: L2_PL="filter_size_surf:=0.2 ..."
  echo "== $SLAM: ${L2_PL:-parametry domyslne}"
  roslaunch "$LAUNCH" $L2_PL > "$WY/pointlio.log" 2>&1 & PL=$!
  czekaj_ros /laserMapping && sleep 1 || sleep 4                 # wezel jest - chwila na subskrypcje tematow
  # zapis wyniku Point-LIO (trasa + skany w ukladzie mapy) do zamykania petli (l2_petle.py); kasowany po uzyciu
  RB=""
  if [ "${L2_PETLE:-1}" = 1 ]; then
    rosbag record -O "$WY/pointlio_wynik.bag" $TEMATY __name:=zapis_wyniku > "$WY/zapis.log" 2>&1 & RB=$!
    czekaj_ros /zapis_wyniku && sleep 0.5 || sleep 2
  fi
  echo "== odtwarzam $BAG (tempo x$TEMPO wzgledem czasu nagrania)"
  rosbag play --quiet -r "$TEMPO" "$BAG" > "$WY/rosbag.log" 2>&1
  # 4.12: zamiast stalych 5 s - czekam, az SLAM przerobi zaleglosci (zapis wyniku przestaje rosnac 2 s, max 120 s).
  # Przy x8 SLAM bywa w tyle; urwanie po 5 s dawalo "nie nadazyl" i powtorke w x4 (livox test 5: +73 s).
  if [ -n "$RB" ]; then
    R0=-1; ST=0
    for _ in $(seq 1 240); do
      R1=$(stat -c %s "$WY/pointlio_wynik.bag.active" 2>/dev/null || echo 0)
      if [ "$R1" = "$R0" ]; then ST=$((ST + 1)); [ $ST -ge 4 ] && break; else ST=0; fi
      R0=$R1; sleep 0.5
    done
  else
    sleep 5
  fi
  if [ -n "$RB" ]; then kill -INT $RB; wait $RB || true; fi
  kill -INT $PL; wait $PL || true         # Point-LIO zapisuje mape (scans.pcd) przy zamknieciu
  kill -INT $RC; wait $RC || true
}
ile_skanow() {  # ile chmur w nagraniu i ile pozycji oddal SLAM (z indeksu rosbagow - bez czytania danych)
  python - "$BAG" "$WY/pointlio_wynik.bag" <<'PY' 2>/dev/null || echo "0 0"
import sys
from pathlib import Path
from rosbags.highlevel import AnyReader
def n(p, f):
    with AnyReader([Path(p)]) as r:
        return sum(c.msgcount for c in r.connections if f(c))
print(n(sys.argv[1], lambda c: c.msgtype.endswith('PointCloud2')), n(sys.argv[2], lambda c: c.msgtype.endswith('Odometry')))
PY
}
# 4.12.2026: Livox przy x2 przerobil 1650/1654 chmur (100 s na 167 s nagrania) - domyslnie x4, zapas x2, potem x1
T0="${L2_TEMPO:-$([ "$CZUJNIK" = livox ] && echo 8 || echo 2)}"   # 4.12: x4 tez 1650/1654 (59 s)
slam "$T0"
czas "SLAM (tempo x$TEMPO)"
while [ "$TEMPO" != 1 ] && [ -n "$RB" ] && [ -f "$WY/pointlio_wynik.bag" ]; do
  read NCH NPOZ <<< "$(ile_skanow)"
  echo "== chmur w nagraniu $NCH, pozycji ze SLAM $NPOZ (tempo x$TEMPO)"
  if [ "${NCH:-0}" -gt 0 ] && [ $((NPOZ * 100)) -lt $((NCH * 97)) ]; then
    NT=$([ "$TEMPO" -gt 4 ] && echo 4 || { [ "$TEMPO" -gt 2 ] && echo 2 || echo 1; })
    echo "== SLAM nie nadazyl przy tempie x$TEMPO - powtarzam w tempie x$NT"
    rm -f "$WY/pointlio_wynik.bag"; slam "$NT"
    czas "SLAM powtorka x$NT"
  else
    break
  fi
done
# 6.12.2026: ile chmur SLAM zgubil (dotad do 3 % przepadalo bez sladu, a przy tempie x1 nikt nie liczyl) -> ostrzezenia.txt
rm -f "$WY/ostrzezenia.txt"
if [ -n "$RB" ] && [ -f "$WY/pointlio_wynik.bag" ]; then
  read NCH NPOZ <<< "$(ile_skanow)"
  echo "== SLAM: chmur w nagraniu ${NCH:-0}, pozycji ${NPOZ:-0} (tempo x$TEMPO)"
  if [ "${NCH:-0}" -gt 0 ] && [ $((NPOZ * 1000)) -lt $((NCH * 995)) ]; then
    echo "SLAM zgubil $((NCH - NPOZ)) z $NCH chmur nagrania (tempo x$TEMPO) - trasa moze miec dziury; przelicz przy mniej zajetym serwerze albo z L2_TEMPO=2" >> "$WY/ostrzezenia.txt"
  fi
fi
[ -f "$PCD" ] || { echo "brak $PCD - zobacz $WY/pointlio.log"; exit 1; }
cp "$PCD" "$WY/chmura.pcd"
# trasa (wysokosc glowicy) -> podzial jednego nagrania na kondygnacje (parter + pietro + poddasze bez zatrzymywania)
# znaczniki "Jestem tu" z rejestratora -> nazwy pomieszczen na rzucie L2
ZN=""; if [ -d "$WE" ] && [ -f "$WE/znaczniki.txt" ]; then ZN="--znaczniki $WE/znaczniki.txt"; fi
TR=""
if [ -n "$RB" ] && [ -f "$WY/pointlio_wynik.bag" ] && python "$TU/l2_trasa.py" "$WY/pointlio_wynik.bag" "$WY/trasa.csv"; then TR="--trasa $WY/trasa.csv"; fi
# 3.12.2026: mapa "bez petli" (rzut, kontrola, gesta chmura, podglad 3D) liczona tylko na zyczenie (L2_BEZ_PETLI=1), gdy petle
# sa wylaczone albo gdy wyrownanie sie nie uda - wersja wyrownana jest lepsza, a druga podwajala czas tych etapow.
BEZ="${L2_BEZ_PETLI:-0}"; [ -n "$RB" ] || BEZ=1
rzut_bez() {
  python "$TU/l2_rzut.py" "$WY/chmura.pcd" "$WY" $TR $ZN
  # kontrola jakosci przed strojeniem (czas, osie, montaz): kontrola_l2.txt/json - blad nie przerywa
  if [ -n "$TR" ]; then python "$TU/l2_kontrola.py" "$WY/chmura.pcd" "$WY/trasa.csv" "$WY" --log "$WY/pointlio.log" || echo "kontrola L2 nieudana"; fi
}
czas "trasa"
if [ "$BEZ" = 1 ]; then rzut_bez; czas "rzut bez petli"; else
  # stare wyniki wersji bez petli z poprzedniego liczenia nie pasowalyby do nowej mapy
  rm -f "$WY"/plan.json "$WY"/rzut.png "$WY"/rzut.dxf "$WY"/rzut_dxf.pkl "$WY"/podglad3d.bin "$WY"/podglad3d_gesty.bin "$WY"/chmura_gesta.pcd "$WY"/kontrola_l2.txt "$WY"/kontrola_l2.json "$WY"/otwory.json "$WY"/otwory.csv "$WY"/pomieszczenia.json "$WY"/pomieszczenia.csv "$WY"/skosy.json
fi
# druga wersja mapy: z zamknieciem petli (mapa bez petli zostaje w $WY, z petlami w $WY/petle) - blad nie psuje wyniku
if [ -n "$RB" ] && [ -f "$WY/pointlio_wynik.bag" ]; then
  echo "== zamykanie petli"
  rm -f "$WY/petle/"*.oryg.pcd                # oryginaly do wycinania sa z poprzedniego liczenia - nowe chmury je zastapia
  # petle/trasa.csv = trasa po petlach i korekcie Z (dryf w pionie) - kondygnacje liczone z niej
  # gesta chmura z surowych skanow l2.bag (Point-LIO zapisuje tylko przerzedzone) - dla obu wersji mapy
  # 3.12.2026: rzut mapy z petlami liczony z GESTEJ chmury (wszystkie pomiary + promienie.npz -> otwory); L2_RZUT_GESTA=0 = jak dawniej
  GB=""; [ "$BEZ" = 1 ] && GB="--gesta-bez $WY/chmura_gesta.pcd"
  if python "$TU/l2_petle.py" "$WY/pointlio_wynik.bag" "$WY/petle" --surowe "$BAG" $GB && czas "petle + gesta chmura" && \
     TRP="$TR" && { [ -s "$WY/petle/trasa.csv" ] && TRP="--trasa $WY/petle/trasa.csv" || true; } && \
     { RZP="$WY/petle/chmura.pcd"; [ "${L2_RZUT_GESTA:-1}" = 1 ] && [ -s "$WY/petle/chmura_gesta.pcd" ] && RZP="$WY/petle/chmura_gesta.pcd"; true; } && \
     python "$TU/l2_rzut.py" "$RZP" "$WY/petle" $TRP $ZN; then
    czas "rzut z petlami"
    # 4.12.2026: automatyczne przyciecie chmury do obrysu budynku (odbicia, widok przez okna, pod podloga) + reczne
    # obszary z "Wytnij" (l2_wytnij.py); gdy cos ubylo - rzut jeszcze raz z czystej chmury
    WYC=$(python "$TU/l2_wytnij.py" "$WY/petle" zastosuj 2>&1 | tail -1) || WYC="blad wycinania: $WYC"; echo "wycinanie: $WYC"
    # 4.12: drugi rzut tylko gdy z chmury rzutu ubylo co najmniej L2_PRZYTNIJ_PROG % (domyslnie 0 = kazde przyciecie) - drobne przyciecie
    # (pojedyncze odbicia) nie zmienia scian, a rzut to 20-85 s; reczne obszary "Wytnij" zawsze licza rzut od nowa
    PROC=$(python -c 'import json,sys
try: d=json.loads(sys.argv[1])
except Exception: print(0); raise SystemExit
w=d.get("wyciete_punkty",{}); r=sys.argv[2]
print(100 if d.get("obszarow") else w.get(r+" %",w.get("chmura.pcd %",0)))' "$WYC" "$(basename "$RZP")" 2>/dev/null || echo 0)
    echo "wyciete z chmury rzutu: $PROC %"
    # 4.12 22:50: domyslnie jak dawniej - drugi rzut przy KAZDYM przycieciu (Piotr: przy progu 1 % linie scian gorsze)
    if python -c 'import sys;p,g=float(sys.argv[1]),float(sys.argv[2]);sys.exit(0 if p>0 and p>=g else 1)' "$PROC" "${L2_PRZYTNIJ_PROG:-0}"; then
      python "$TU/l2_rzut.py" "$RZP" "$WY/petle" $TRP $ZN > "$WY/petle/rzut2.log" 2>&1 || echo "rzut po przycieciu nieudany - $WY/petle/rzut2.log"
      czas "przyciecie do budynku + rzut"
    fi
    echo "== wynik z petlami: $WY/petle"
    python "$TU/l2_kontrola.py" "$WY/petle/chmura.pcd" "${TRP#--trasa }" "$WY/petle" || echo "kontrola L2 (petle) nieudana"
  else
    echo "zamykanie petli nieudane - zostaje mapa bez petli"; mkdir -p "$WY/petle"; echo "zamykanie petli nieudane - szczegoly w przebieg.log" > "$WY/petle/blad.txt"
    if [ "$BEZ" != 1 ]; then BEZ=1; rzut_bez; fi
  fi
  if [ "${L2_ZOSTAW_BAG:-0}" != 1 ]; then rm -f "$WY/pointlio_wynik.bag"; fi
fi
# rosbag zrobiony z l2.bin jest tak duzy jak nagranie i da sie go odtworzyc w kazdej chwili - kasujemy (miejsce na dysku)
if [ "$BAG_TYMCZ" = 1 ] && [ "${L2_ZOSTAW_BAG:-0}" != 1 ]; then rm -f "$BAG"; fi
# lekki podglad chmury do strony (zakladka L2 -> Chmura 3D); przegladarka zrobi go sama, gdy go nie ma
# + gesty podglad na komputer (2 cm, do 6 mln pkt, ok. 36 MB; strona pokazuje domyslnie polowe - suwak 'punkty')
for D in "$WY" "$WY/petle"; do
  [ -f "$D/chmura.pcd" ] || continue
  [ "$D" = "$WY" ] && [ "$BEZ" != 1 ] && [ -f "$WY/petle/plan.json" ] && continue      # wersja bez petli nieliczona
  G3="$D/chmura.pcd"; [ -s "$D/chmura_gesta.pcd" ] && G3="$D/chmura_gesta.pcd"   # gesta (wszystkie punkty) tylko do podgladu
  [ -s "$D/chmura_pelna.pcd" ] && G3="$D/chmura_pelna.pcd"                        # z postojami: podglad bez odchudzania
  python "$TU/l2_podglad3d.py" "$G3" "$D/podglad3d.bin" || echo "podglad 3D nieudany ($D)"
  PMAX="${L2_PODGLAD_MAX:-6000000}"            # 4.12.2026: 12 mln za ciezkie w przegladarce - zostaje 6
  python "$TU/l2_podglad3d.py" "$G3" "$D/podglad3d_gesty.bin" --voxel 0.02 --max "$PMAX" && echo "$PMAX" > "$D/podglad3d_gesty.max" || echo "gesty podglad 3D nieudany ($D)"
done
czas "kontrola + podglad 3D"
if [ -n "$TW" ]; then wait $TW || true; czas "czekanie na twarze (w tle)"; fi
# 17.12.2026: kolory z kamery plecaka (od 17.12 wieczorem: polozenie kamery z krawedzi, start z _kalibracja/kamera_livox.json) - systemowy python bez PYTHONPATH srodowiska ROS (numpy 3.11 psul import) (chmura_kolor.npz -> w przegladarce 3D od razu kolory zdjec); L2_KOLOR=0 wylacza
if [ "${L2_KOLOR:-1}" = 1 ] && [ -s "$WE/kamera_anon.bin" ] && [ -s "$WY/petle/pozy.npz" ]; then
  env -u PYTHONPATH -u PYTHONHOME -u VIRTUAL_ENV /usr/bin/python3 "$TU/kamera_kolor.py" "$WE" > "$WY/petle/kolor.log" 2>&1 || echo "kolorowanie z kamery nieudane - $WY/petle/kolor.log"
  # 18.12.2026: kolory podgladu i scisniete wersje od razu, zeby pierwsze otwarcie 3D nie czekalo
  for B3 in "$WY/petle/podglad3d_gesty.bin" "$WY/petle/podglad3d.bin"; do
    [ -s "$B3" ] && [ -s "$WY/petle/chmura_kolor.npz" ] && for X3 in "--kolory $B3 $WY/petle/chmura_kolor.npz" "--przesylanie $B3" "--przesylanie $B3 $B3.rgb"; do
      env -u PYTHONPATH -u PYTHONHOME -u VIRTUAL_ENV /usr/bin/python3 "$TU/l2_podglad3d.py" $X3 || true; done
  done
  czas "kolory z kamery"
  # 17.12.2026 wieczorem: sciany/podlogi/sufity z tekstura ze zdjec (przegladarka 3D: "powierzchnie"); L2_POW=0 wylacza
  # 17.12.2026 wieczorem: model z tekstura (siatka) i obiekty ze zdjec (okna, drzwi, oprawy, grzejniki) - srodowisko ~/venv-det
  # (torch, transformers, open3d); L2_SIATKA=0 / L2_OBIEKTY=0 wylaczaja; najdluzsze kroki, wiec na koncu
  VD="$HOME/venv-det/bin/python"; CZYSTE="env -u PYTHONPATH -u PYTHONHOME -u LD_LIBRARY_PATH"   # 18.12: PYTHONPATH z ROS psul import numpy
  if [ -x "$VD" ] && [ "${L2_SIATKA:-1}" = 1 ]; then $CZYSTE "$VD" "$TU/kolor_siatka.py" "$WE" > "$WY/petle/siatka.log" 2>&1 || echo "model z tekstura nieudany - $WY/petle/siatka.log"; czas "model z tekstura"; fi
  if [ -x "$VD" ] && [ "${L2_OBIEKTY:-1}" = 1 ] && [ -s "$WY/petle/kamery.json" ] && ! grep -q '"teren":{' "$WY/petle/plan.json" 2>/dev/null; then $CZYSTE "$VD" "$TU/obiekty.py" "$WE" --watki 6 > "$WY/petle/obiekty.log" 2>&1 || echo "obiekty ze zdjec nieudane - $WY/petle/obiekty.log"; czas "obiekty ze zdjec"; fi
  if [ "${L2_POW:-1}" = 1 ]; then env -u PYTHONPATH -u PYTHONHOME -u VIRTUAL_ENV /usr/bin/python3 "$TU/kolor_plaszczyzny.py" "$WE" > "$WY/petle/plaszczyzny.log" 2>&1 || echo "powierzchnie z tekstura nieudane - $WY/petle/plaszczyzny.log"; czas "powierzchnie z tekstura"; fi
fi
echo "== wynik: $WY (rzut.png, rzut.dxf, wysokosci.txt)"
