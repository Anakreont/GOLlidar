#!/usr/bin/env python3
"""Wymiary kontrolne z dalmierza kontra mapa (6.12.2026).

    python3 l2_kontrolne.py <wymiary_kontrolne.csv> <pomieszczenia.json> [--json]

CSV (srednik, naglowek): pomieszczenie;dl_cm;szer_cm;wys_cm  - dlugosc i szerokosc w swietle scian, wysokosc w swietle;
puste pole = nie mierzono. Pomieszczenie mapy dobierane po nazwie (znacznik "Jestem tu" / nazwa wpisana w przegladarce),
a gdy nazwy brak - po najblizszych wymiarach (oba boki w granicach 15 %). Wynik: roznica mapa - dalmierz w cm.
Te same wymiary sluza do kazdego nagrania i kazdego przeliczenia tego samego budynku.
"""
import csv, json, os, sys, unicodedata

POLA = ('pomieszczenie', 'dl_cm', 'szer_cm', 'wys_cm')


def _norm(s):
    s = unicodedata.normalize('NFKD', str(s or '').replace('ł', 'l').replace('Ł', 'L')).encode('ascii', 'ignore').decode()
    return ' '.join(s.lower().split())


def _f(x):
    try:
        v = float(str(x).replace(',', '.').strip())
        return v if v > 0 else None
    except (ValueError, TypeError):
        return None


def wczytaj(plik):
    if not os.path.isfile(plik):
        return []
    out = []
    with open(plik, encoding='utf-8-sig', newline='') as f:
        for w in csv.DictReader(f, delimiter=';'):
            n = (w.get('pomieszczenie') or '').strip()
            r = {'pomieszczenie': n, 'dl_cm': _f(w.get('dl_cm')), 'szer_cm': _f(w.get('szer_cm')), 'wys_cm': _f(w.get('wys_cm'))}
            if n or any(r[k] for k in POLA[1:]):
                out.append(r)
    return out


def zapisz(plik, wiersze):
    with open(plik, 'w', encoding='utf-8', newline='') as f:
        w = csv.writer(f, delimiter=';'); w.writerow(POLA)
        for r in wiersze:
            n = str(r.get('pomieszczenie') or '').strip()[:60]
            v = [_f(r.get(k)) for k in POLA[1:]]
            if n or any(v):
                w.writerow([n] + ['' if x is None else (f'{x:.1f}'.rstrip('0').rstrip('.')) for x in v])


def pomieszczenia(plik_json):
    try:
        d = json.load(open(plik_json, encoding='utf-8'))
    except (OSError, ValueError):
        return []
    out = []
    for kd in d.get('kondygnacje', []):
        for p in kd.get('pomieszczenia', []):
            if p.get('dl_m') and p.get('szer_m'):
                out.append({'kond': kd.get('nr'), 'nr': p.get('nr'), 'nazwa': p.get('nazwa') or '', 'dl_cm': p['dl_m'] * 100, 'szer_cm': p['szer_m'] * 100,
                            'wys_cm': p['wys_m'] * 100 if p.get('wys_m') else None})
    return out


def porownaj(wiersze, pom):
    """-> (lista wierszy z roznicami, podsumowanie). Roznica = mapa - dalmierz [cm]."""
    wolne = list(range(len(pom))); wyn = []
    def boki(a, b):
        v = sorted([x for x in (a, b) if x], reverse=True)
        return v
    # 1. po nazwie, 2. po wymiarach
    dob = [None] * len(wiersze)
    for i, r in enumerate(wiersze):
        n = _norm(r['pomieszczenie'])
        if not n:
            continue
        kand = [j for j in wolne if _norm(pom[j]['nazwa']) and (_norm(pom[j]['nazwa']) == n or n in _norm(pom[j]['nazwa']) or _norm(pom[j]['nazwa']) in n)]
        if len(kand) == 1:
            dob[i] = (kand[0], 'nazwa'); wolne.remove(kand[0])
    for i, r in enumerate(wiersze):
        if dob[i] is not None:
            continue
        b = boki(r['dl_cm'], r['szer_cm'])
        if len(b) < 2:
            continue
        naj = None
        for j in wolne:
            m = boki(pom[j]['dl_cm'], pom[j]['szer_cm'])
            e = max(abs(m[0] - b[0]) / b[0], abs(m[1] - b[1]) / b[1])
            if naj is None or e < naj[0]:
                naj = (e, j)
        if naj and naj[0] < 0.15:
            dob[i] = (naj[1], 'wymiary'); wolne.remove(naj[1])
    roz = []
    for r, d in zip(wiersze, dob):
        w = dict(r, mapa=None, dobor=None, roznica_cm={})
        if d is not None:
            p = pom[d[0]]; w['dobor'] = d[1]
            w['mapa'] = {'kond': p['kond'], 'nr': p['nr'], 'nazwa': p['nazwa'], 'dl_cm': round(p['dl_cm'], 1), 'szer_cm': round(p['szer_cm'], 1),
                         'wys_cm': None if p['wys_cm'] is None else round(p['wys_cm'], 1)}
            b = boki(r['dl_cm'], r['szer_cm']); m = boki(p['dl_cm'], p['szer_cm'])
            if len(b) == 2:
                w['roznica_cm']['dl'] = round(m[0] - b[0], 1); w['roznica_cm']['szer'] = round(m[1] - b[1], 1)
            elif len(b) == 1:                                   # jeden bok zmierzony - blizszy bok mapy
                q = min(m, key=lambda x: abs(x - b[0])); w['roznica_cm']['dl'] = round(q - b[0], 1)
            if r['wys_cm'] and p['wys_cm']:
                w['roznica_cm']['wys'] = round(p['wys_cm'] - r['wys_cm'], 1)
            roz += [abs(v) for k, v in w['roznica_cm'].items() if k != 'wys']
        wyn.append(w)
    wys = [abs(w['roznica_cm']['wys']) for w in wyn if 'wys' in w['roznica_cm']]
    pods = {'wierszy': len(wiersze), 'dobranych': sum(d is not None for d in dob),
            'boki_srednio_cm': round(sum(roz) / len(roz), 1) if roz else None, 'boki_max_cm': round(max(roz), 1) if roz else None,
            'wys_srednio_cm': round(sum(wys) / len(wys), 1) if wys else None, 'wys_max_cm': round(max(wys), 1) if wys else None}
    return wyn, pods


def main():
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    W, P = porownaj(wczytaj(sys.argv[1]), pomieszczenia(sys.argv[2]))
    if '--json' in sys.argv:
        print(json.dumps({'wiersze': W, 'podsumowanie': P}, ensure_ascii=False)); return
    for w in W:
        m = w['mapa']
        print(f"{w['pomieszczenie'][:24]:24s} dalmierz {w['dl_cm'] or '-'} x {w['szer_cm'] or '-'} / {w['wys_cm'] or '-'} | "
              + (f"mapa {m['dl_cm']} x {m['szer_cm']} / {m['wys_cm']} ({w['dobor']}: {m['nazwa'] or m['nr']}) | roznica {w['roznica_cm']}" if m else 'brak pomieszczenia na mapie'))
    print('PODSUMOWANIE:', P)


if __name__ == '__main__':
    main()
