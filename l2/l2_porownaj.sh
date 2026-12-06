#!/usr/bin/env bash
# Porownanie wariantow wyrownania i gestej chmury na JEDNYM istniejacym nagraniu (6.12.2026).
#   bash ~/GOLlidar/l2/l2_porownaj.sh <katalog_sesji> [katalog_wyjscia] [--rzut]
# SLAM liczony RAZ (wynik zostaje w <wyjscie>/baza), potem kazdy wariant liczy petle + wyrownanie + gesta chmure z TEGO SAMEGO
# wyniku SLAM - roznice miedzy wariantami nie pochodza z niepowtarzalnosci SLAM. Niczego nie zmienia w nagraniu ani w jego
# mapie w przegladarce (wszystko w katalogu wyjscia, domyslnie ~/l2_test/porownanie/<sesja>).
# Warianty (przelaczniki z 6.12.2026, wszystkie domyslnie wylaczone):
#   L2_PETLE_GESTE=1   petle dopasowywane na gestych podmapach z surowych chmur
#   L2_PETLE_WAGA=1    waga petli z samego dopasowania (slabe kierunki mniej wazne)
#   L2_GESTA_BLIND=0.3 strefa martwa gestej chmury 0,3 m zamiast 0,5 m
#   L2_KAT_PADANIA=75  pomiary slizgajace sie po powierzchni odkladane
#   L2_WYR_NIEBO=1     na zewnatrz (nic nad glowa) grunt nie jest traktowany jak podloga kondygnacji
# --rzut: dodatkowo rzut (sciany, pomieszczenia) kazdego wariantu i porownanie z wymiarami kontrolnymi nagrania.
# Wlasna lista: WARIANTY="nazwa|ZMIENNA=1 ZMIENNA2=x;nazwa2|..." bash l2_porownaj.sh ...
set -uo pipefail
SES="$(realpath "$1")"; shift
OUT=""; RZUT=0
for A in "$@"; do [ "$A" = "--rzut" ] && RZUT=1 || OUT="$A"; done
OUT="$(realpath -m "${OUT:-$HOME/l2_test/porownanie/$(basename "$SES")}")"
TU="$(cd "$(dirname "$0")" && pwd)"
MM="$HOME/.local/bin/micromamba"; export MAMBA_ROOT_PREFIX="$HOME/.micromamba"; CEL="${CEL:-$HOME/ros1_l2}"
py() { "$MM" run -p "$CEL" python "$@"; }
mkdir -p "$OUT"
if [ ! -s "$OUT/baza/pointlio_wynik.bag" ] || [ ! -s "$OUT/baza/l2.bag" ]; then
  echo "== $(date +%H:%M) SLAM (raz) -> $OUT/baza"
  L2_ZOSTAW_BAG=1 "$HOME/bin/l2_mapa" "$SES" "$OUT/baza" > "$OUT/baza.log" 2>&1 || { echo "blad liczenia bazy - $OUT/baza.log"; exit 1; }
fi
[ -s "$SES/livox.bin" ] && export L2_EXT_T="-0.011,-0.02329,0.04412"
WARIANTY="${WARIANTY:-jak_dotad|;geste_podmapy|L2_PETLE_GESTE=1;waga|L2_PETLE_WAGA=1;geste+waga|L2_PETLE_GESTE=1 L2_PETLE_WAGA=1;geste+waga+blind03|L2_PETLE_GESTE=1 L2_PETLE_WAGA=1 L2_GESTA_BLIND=0.3;geste+waga+kat75|L2_PETLE_GESTE=1 L2_PETLE_WAGA=1 L2_KAT_PADANIA=75;wszystko|L2_PETLE_GESTE=1 L2_PETLE_WAGA=1 L2_GESTA_BLIND=0.3 L2_KAT_PADANIA=75}"
IFS=';' read -ra LISTA <<< "$WARIANTY"
for W in "${LISTA[@]}"; do
  N="${W%%|*}"; ENVW="${W#*|}"; D="$OUT/$N"; mkdir -p "$D"
  echo "== $(date +%H:%M) wariant $N  [$ENVW]"
  T0=$SECONDS
  ( for Z in $ENVW; do export "$Z"; done
    py "$TU/l2_petle.py" "$OUT/baza/pointlio_wynik.bag" "$D" --surowe "$OUT/baza/l2.bag" > "$D/petle.log" 2>&1 || { echo "   blad - $D/petle.log"; exit 0; }
    CH="$D/chmura_gesta.pcd"; [ -s "$CH" ] || CH="$D/chmura.pcd"
    py "$TU/l2_ocena_mapy.py" "$CH" "$D/trasa.csv" --opis "$N" --zapisz > "$D/ocena.log" 2>&1 || echo "   ocena nieudana - $D/ocena.log"
    if [ "$RZUT" = 1 ]; then
      ZN=""; [ -f "$SES/znaczniki.txt" ] && ZN="--znaczniki $SES/znaczniki.txt"
      py "$TU/l2_rzut.py" "$CH" "$D" --trasa "$D/trasa.csv" $ZN > "$D/rzut.log" 2>&1 || echo "   rzut nieudany - $D/rzut.log"
    fi )
  echo "$((SECONDS - T0))" > "$D/czas_s.txt"
done
KONTR="$SES/wymiary_kontrolne.csv"
py - "$OUT" "$TU" "$KONTR" "${LISTA[@]}" <<'PY' | tee "$OUT/porownanie.txt"
import json, os, sys
out, tu, kontr = sys.argv[1:4]; war = [w.split('|')[0] for w in sys.argv[4:]]
sys.path.insert(0, tu)
def cz(p):
    try:
        return json.load(open(p, encoding='utf-8'))
    except (OSError, ValueError):
        return None
print(f'POROWNANIE WARIANTOW: {os.path.basename(out)}')
print(f"{'wariant':22s} {'czas':>5s} {'petli':>5s} {'schody':>6s} {'poprawka':>9s} | kondygnacje: podloga / sufit pod trasa p10-p90 cm / sciany p50 / p90 cm")
for n in war:
    d = os.path.join(out, n); pe = cz(os.path.join(d, 'petle.json')) or {}; oc = cz(os.path.join(d, 'ocena_mapy.json')) or []
    try:
        t = open(os.path.join(d, 'czas_s.txt')).read().strip()
    except OSError:
        t = '-'
    pr = pe.get('przebieg_2') or pe.get('przebieg_1') or {}
    pp = lambda r, n_: ((r.get('plaskosc') or {}).get(n_) or {}).get('p10_p90_cm', '-')
    kon = '; '.join(f"k{r.get('kondygnacja')}: {pp(r, 'podloga')} / {pp(r, 'sufit')} / {r.get('sciany_p50_cm', '-')} / {r.get('sciany_p90_cm', '-')}" for r in oc)
    print(f"{n:22s} {t:>5s} {str(pe.get('petli', '-')):>5s} {str(pr.get('petle_miedzy_kondygnacjami', '-')):>6s} {str(pe.get('srednie_przesuniecie_trasy_cm', '-')):>9s} | {kon}")
    for o in pe.get('ostrzezenia') or []:
        print(f"{'':22s}   UWAGA: {o}")
    pl = cz(os.path.join(d, 'plan.json'))
    pj = os.path.join(d, 'pomieszczenia.json')
    if pl:
        pm = {k.get('nr'): len(k.get('pomieszczenia') or []) for k in (cz(pj) or {}).get('kondygnacje', [])}
        print(f"{'':22s}   rzut: " + '; '.join(f"k{k.get('nr')}: odcinkow scian {len(k.get('sciany') or [])}, pomieszczen {pm.get(k.get('nr'), '-')}" for k in pl.get('kondygnacje', [])))
    if os.path.isfile(kontr) and os.path.isfile(pj):
        import l2_kontrolne as LK
        _, P = LK.porownaj(LK.wczytaj(kontr), LK.pomieszczenia(pj))
        print(f"{'':22s}   dalmierz: dobranych {P['dobranych']}/{P['wierszy']}, boki srednio {P['boki_srednio_cm']} cm (max {P['boki_max_cm']}), wysokosc srednio {P['wys_srednio_cm']} cm")
print('Mniej = lepiej: podloga / sufit pod trasa (rozrzut wysokosci w kratkach 2 m; sufit pod skosami bywa z natury nierowny), sciany p50 / p90 (grubosc warstwy punktow; p90 rosnie przy podwojnych scianach).')
PY
echo "== wynik: $OUT/porownanie.txt"
