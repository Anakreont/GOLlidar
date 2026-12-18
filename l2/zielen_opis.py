"""Inwentaryzacja zieleni: opisy roslin wpisane w przegladarce (zielen_opis.json obok plan.json) laczone z roslinami wykrytymi
w chmurze (l2_teren.py). 18.12.2026. Opis trzymany w ukladzie mapy (bez obrotu planu), wiec przetrwa obrot i ponowne liczenie.
Kolumny tabeli jak we wzorach inwentaryzacji (ZZW Warszawa, ZDM Poznan): nr, gatunek pl / lac., obwod 5 i 130 cm, korona,
wysokosc, powierzchnia krzewow, stan, uwagi, postepowanie."""
import json, math, os

PLIK = 'zielen_opis.json'
POLA = ('gatunek', 'lacina', 'odmiana', 'rodzaj', 'obwod5_cm', 'obwod130_cm', 'stan', 'uwagi', 'postepowanie', 'pewnosc', 'zrodlo')


def wczytaj(wy):
    try:
        return json.load(open(os.path.join(wy, PLIK), encoding='utf-8')).get('rosliny', [])
    except (OSError, ValueError, AttributeError):
        return []


def _obroc(x, y, st):
    a = math.radians(st); return x * math.cos(a) - y * math.sin(a), x * math.sin(a) + y * math.cos(a)


def polacz(zielen, opisy, obrot=0.0):
    """Kazda roslina dostaje nr i pola opisu; oznaczone 'usunieta' (to nie roslina) wypadaja."""
    wyn = [dict(z) for z in zielen]; wolne = set(range(len(wyn))); precz = set()
    for o in sorted(opisy, key=lambda q: q.get('nr') or 1e9):
        x, y = _obroc(o['x'], o['y'], obrot)
        k = [(math.hypot(wyn[i]['x'] - x, wyn[i]['y'] - y), i) for i in wolne]
        if not k:
            break
        d, i = min(k)
        if d > max(0.8, 0.3 * wyn[i]['sred_m']):
            continue
        wolne.discard(i)
        if o.get('usunieta'):
            precz.add(i); continue
        wyn[i].update({p: o[p] for p in POLA if o.get(p) not in (None, '')})
        if o.get('typ') in ('drzewo', 'krzew'):
            wyn[i]['typ'] = o['typ']
        if o.get('nr'):
            wyn[i]['nr'] = int(o['nr'])
    for i in precz:
        wyn[i]['_precz'] = True                                        # numer zostaje zajety - skreslenie nie przesuwa pozostalych
    zaj = {z['nr'] for z in wyn if 'nr' in z}; n = 1
    for z in sorted((z for z in wyn if 'nr' not in z), key=lambda z: (z['typ'] != 'drzewo', round(-z['y'] / 3), z['x'])):
        while n in zaj:
            n += 1
        z['nr'] = n; zaj.add(n)
    return sorted((z for z in wyn if not z.get('_precz')), key=lambda z: z['nr'])


def zapisz(wy, r, obrot=0.0):
    """Dopisuje / podmienia opis jednej rosliny; r: x, y w ukladzie planu + pola (albo usunieta=1)."""
    L = wczytaj(wy); x, y = _obroc(float(r['x']), float(r['y']), -obrot); r = {k: v for k, v in r.items() if k in POLA + ('nr', 'typ', 'usunieta')}
    L = [o for o in L if math.hypot(o['x'] - x, o['y'] - y) > 0.35]
    L.append(dict(r, x=round(x, 3), y=round(y, 3))); p = os.path.join(wy, PLIK)
    with open(p + '.tmp', 'w', encoding='utf-8') as f:
        json.dump({'rosliny': L}, f, ensure_ascii=False, indent=1)
    os.replace(p + '.tmp', p)
    try:
        os.utime(os.path.join(wy, 'rzut_dxf.pkl'))                  # rzut.dxf zrobi sie od nowa z opisami
    except OSError:
        pass
