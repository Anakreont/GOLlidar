#!/usr/bin/env bash
# Porownanie wariantow parametrow Point-LIO na jednym nagraniu (strojenie, 2.12.2026). Kazdy wariant = pelne
# l2_mapa (Point-LIO w czasie rzeczywistym + petle + przechyl + korekta Z), wynik w <wyjscie>/<nazwa>, na koniec
# tabela z kontroli jakosci (kontrola_l2.txt bez petli i z petlami) -> <wyjscie>/porownanie.txt.
#   bash l2_warianty.sh <katalog_sesji> <wyjscie> "nazwa1|param:=x param2:=y" "nazwa2|..." ...
set -u
SES="$1"; OUT="$2"; shift 2
mkdir -p "$OUT"
for W in "$@"; do
  N="${W%%|*}"; PAR="${W#*|}"
  echo "== $(date +%H:%M) wariant $N: $PAR"
  L2_PL="$PAR" L2_ZOSTAW_BAG=0 "$HOME/bin/l2_mapa" "$SES" "$OUT/$N" > "$OUT/$N.log" 2>&1 || echo "   blad - $OUT/$N.log"
done
{
  echo "porownanie wariantow Point-LIO: $(basename "$SES")  ($(date '+%Y-%m-%d %H:%M'))"
  for W in "$@"; do
    N="${W%%|*}"
    for V in "" petle; do
      K="$OUT/$N/$V/kontrola_l2.txt"; [ -f "$K" ] || continue
      echo "--- $N ${V:-bez petli}  [${W#*|}]"
      grep -E "zamkniecie trasy|kondygnacja [0-9]+ \(podloga" "$K" | sed 's/^/   /'
    done
    grep -h "korekta przechylu\|korekta Z\|petli przyjetych" "$OUT/$N.log" | sed 's/^/   /'
  done
} > "$OUT/porownanie.txt"
cat "$OUT/porownanie.txt"
