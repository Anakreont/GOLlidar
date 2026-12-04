#!/usr/bin/env python3
"""Eksport planu z L2/Livoxa (plan.json z l2_rzut.py) do gbXML dla ArCADia-TERMOCAD 11.

    python l2_gbxml.py <plan.json> <wynik.xml> [--polnoc 0] [--gr-zewn 0.40] [--strop 0.30] [--temp 20] [--nazwa ...] [--adres ...]

Budowa pliku odtworzona z SP162_TERMOCAD.xml (24.11.2026) - jedynej wersji, ktora TERMOCAD zaimportowal: minimalny plik
zgodny ze schematem konczyl sie bledem "Object reference not set to an instance of an object". Potrzebne: Location
z CADModelAzimuth, BuildingStorey z PlanarGeometry, Space z PlanarGeometry + ShellGeometry + SpaceBoundary + CADObjectId
+ Temperature, Surface z RectangularGeometry + PlanarGeometry + CADObjectId, Opening z RectangularGeometry, Construction /
Layer / Material, WindowType, Zone, DocumentHistory; identyfikatory niepowtarzalne w calym pliku.

Zasady Piotra: powierzchnia pomieszczenia netto (z planu), przegrody w wymiarach zewnetrznych - sciana zewnetrzna do lica
zewnetrznego, przy scianie wewnetrznej do jej osi; wysokosc sciany = wysokosc kondygnacji. Os Y planu = polnoc po obrocie
o --polnoc (azymut osi +Y planu, stopnie od polnocy w prawo). Przegrody dostaja kody SZ1, SW1, SP1, PG1, DS1, OZ1, DZ1
z warstwami "do uzupelnienia" - skaner nie widzi materialu.
Czego ta wersja NIE robi: skosow dachu (dach jako plaski strop nad najwyzsza kondygnacja), podlog nad przejazdem / wykuszy
(wypisywane jako uwaga), drzwi wewnetrznych."""
import argparse, json, math, os, sys, datetime
import numpy as np
from shapely.geometry import Polygon, Point, LineString, box
from shapely.ops import unary_union
from shapely.prepared import prep

KROK = 0.20          # probkowanie krawedzi pomieszczenia [m]
SZUK = 0.80          # jak daleko za sciana szukac sasiedniego pomieszczenia [m]
SZUK_WEWN = 2.0      # to samo, gdy punkt za sciana lezy wewnatrz obrysu kondygnacji
DOMKN = 0.80         # promien domkniecia obrysu kondygnacji (zamyka odstepy miedzy pomieszczeniami do 1,6 m)
MIN_ODC = 0.40       # najkrotszy osobny odcinek sciany [m]


def z_poprawkami(j, katalog):
    """4.12.2026: gdy sa reczne poprawki pomieszczen (pomieszczenia_poprawione.json z l2_pom_edycja.py), to one zastepuja
    automatyczne pomieszczenia w plan.json - eksport TERMOCAD i rysunek dostaja poprawione obrysy, m2, m3, nazwy."""
    pp = os.path.join(katalog, 'pomieszczenia_poprawione.json')
    if not os.path.exists(pp):
        return otwory_z_edytora(j, katalog)
    try:
        POP = json.load(open(pp, encoding='utf-8'))
    except Exception:
        return otwory_z_edytora(j, katalog)
    por = {k['nr']: [p for p in k.get('pomieszczenia', []) if len(p.get('obrys') or []) >= 3] for k in POP.get('kondygnacje', [])}
    for k in j.get('kondygnacje', []):
        if por.get(k['nr']):
            k['pomieszczenia'] = por[k['nr']]
    j['pomieszczenia_poprawione'] = True
    return otwory_z_edytora(j, katalog)


def otwory_z_edytora(j, katalog):
    """4.12.2026: okna i drzwi wstawione w edytorze rzutu (rzut_edytor.json) zastepuja wykryte automatycznie (plan.json 'otwory')
    na kondygnacjach, ktore maja zapisany rzut z edytora."""
    pe = os.path.join(katalog, 'rzut_edytor.json')
    if not os.path.exists(pe):
        return j
    try:
        ED = json.load(open(pe, encoding='utf-8'))
    except Exception:
        return j
    for k in j.get('kondygnacje', []):
        z = ED.get(str(k['nr']))
        if not z or 'otwory' not in z:
            continue
        W = {w['id']: (w['x'], w['y']) for w in z.get('wezly', [])}; S = {s['id']: s for s in z.get('sciany', [])}
        nowe = []
        for o in z['otwory']:
            s = S.get(o['s'])
            if not s or s['a'] not in W or s['b'] not in W or o.get('typ') == 'otwor':
                continue
            A, B = np.array(W[s['a']], float), np.array(W[s['b']], float); L = float(np.hypot(*(B - A)))
            if L < 1e-6:
                continue
            d = (B - A) / L; c = A + d * float(o['t']); h = float(o['szer']) / 2
            p0, p1 = c - d * h, c + d * h; n = np.array([-d[1], d[0]]) * (o.get('str') or 1)
            nowe.append({'typ': o['typ'], 'x0': round(float(p0[0]), 3), 'y0': round(float(p0[1]), 3), 'x1': round(float(p1[0]), 3), 'y1': round(float(p1[1]), 3),
                         'nx': round(float(n[0]), 3), 'ny': round(float(n[1]), 3), 'szer': float(o['szer']), 'wys': float(o['wys']),
                         'parapet': float(o.get('parapet') or 0), 'zrodlo': 'edytor'})
        k['otwory'] = nowe
    return j


def wczytaj(plik):
    j = z_poprawkami(json.load(open(plik, encoding='utf-8')), os.path.dirname(os.path.abspath(plik)))
    kond = sorted(j['kondygnacje'], key=lambda k: k['podl'])
    return j, kond


def wielokat(obrys):
    p = Polygon(obrys)
    if not p.is_valid:
        p = p.buffer(0)
    if p.geom_type == 'MultiPolygon':
        p = max(p.geoms, key=lambda g: g.area)
    p = p.simplify(0.02)
    if p.exterior.is_ccw is False:
        p = Polygon(list(p.exterior.coords)[::-1])
    return p


def kierunek_glowny(wielokaty):
    """Glowny kierunek scian kondygnacji [rad, 0..pi/2): srednia kolowa katow krawedzi (mod 90 st.) wazona dlugoscia."""
    sx = sy = 0.0
    for w in wielokaty:
        c = np.asarray(w.simplify(0.10).exterior.coords)
        d = np.diff(c, axis=0); L = np.hypot(d[:, 0], d[:, 1]); k = np.arctan2(d[:, 1], d[:, 0]) * 4
        sx += float((L * L * np.cos(k)).sum()); sy += float((L * L * np.sin(k)).sum())
    return (math.atan2(sy, sx) / 4) % (math.pi / 2)


def prostuj(w, kat0, minb=0.40):
    """Obrys pomieszczenia z rastra (dziesiatki zabkow od mebli i brakow w chmurze) -> wielokat o scianach rownoleglych
    do glownego kierunku kondygnacji i prostopadlych do niego. W ukladzie obroconym krawedzie sa na przemian poziome
    i pionowe; najkrotsza krawedz krotsza niz minb jest usuwana, a jej dwie sasiadki lacza sie w jedna (polozenie =
    srednia wazona dlugoscia), az nie zostanie zaden uskok ponizej minb. Sciany skosne w rzucie sa w tej wersji
    prostowane do osi. Gdy wynik odbiega od oryginalu (pole, odleglosc) - zostaje obrys tylko uproszczony."""
    u = w.simplify(0.05)
    if u.geom_type != 'Polygon' or len(u.exterior.coords) < 5:
        return w
    c0, s0 = math.cos(-kat0), math.sin(-kat0)
    c = np.asarray(u.exterior.coords)[:-1]
    if not u.exterior.is_ccw: c = c[::-1]
    c = np.c_[c[:, 0] * c0 - c[:, 1] * s0, c[:, 0] * s0 + c[:, 1] * c0]
    E = []                                                    # [orientacja 'H'/'V', wspolrzedna stala, dlugosc, zwrot]
    n = len(c)
    for i in range(n):
        a, b = c[i], c[(i + 1) % n]; d = b - a
        if np.hypot(*d) < 1e-6: continue
        if abs(d[0]) >= abs(d[1]): E.append(['H', (a[1] + b[1]) / 2, abs(d[0]), 1 if d[0] > 0 else -1])
        else: E.append(['V', (a[0] + b[0]) / 2, abs(d[1]), 1 if d[1] > 0 else -1])
    def sklej(E):                                             # sasiednie o tej samej orientacji -> jedna
        zm = True
        while zm and len(E) > 4:
            zm = False
            for i in range(len(E)):
                x, y = E[i], E[(i + 1) % len(E)]
                if x[0] == y[0]:
                    dl = x[2] + y[2]; x[1] = (x[1] * x[2] + y[1] * y[2]) / dl
                    x[2] = abs(x[2] * x[3] + y[2] * y[3]) or 1e-3; x[3] = 1 if (x[2] * x[3] + y[2] * y[3]) >= 0 else -1
                    del E[(i + 1) % len(E)]; zm = True; break
        return E
    def wierzcholki(E):
        P = []
        for i in range(len(E)):
            x, y = E[i], E[(i + 1) % len(E)]
            P.append((y[1], x[1]) if x[0] == 'H' else (x[1], y[1]))
        return np.asarray(P)
    E = sklej(E)
    for _ in range(400):
        if len(E) <= 4: break
        P = wierzcholki(E); m = len(E)
        dl = np.array([np.hypot(*(P[i] - P[i - 1])) for i in range(m)])     # krawedz i biegnie od P[i-1] do P[i]
        i = int(np.argmin(dl))
        if dl[i] >= minb: break
        a_, b_ = E[i - 1], E[(i + 1) % m]
        wa, wb = max(dl[i - 1], 1e-3), max(dl[(i + 1) % m], 1e-3)
        a_[1] = (a_[1] * wa + b_[1] * wb) / (wa + wb)
        for k in sorted([i, (i + 1) % m], reverse=True): del E[k]
        E = sklej(E)
    if len(E) < 4: return u
    P = wierzcholki(E)
    P = np.c_[P[:, 0] * c0 + P[:, 1] * s0, -P[:, 0] * s0 + P[:, 1] * c0]
    try:
        g = Polygon(P)
        if not g.is_valid: g = g.buffer(0)
        if g.geom_type == 'MultiPolygon': g = max(g.geoms, key=lambda q: q.area)
        if g.is_empty or g.geom_type != 'Polygon' or not (0.8 < g.area / w.area < 1.25) or g.hausdorff_distance(u) > 1.2:
            return u
        return g if g.exterior.is_ccw else Polygon(list(g.exterior.coords)[::-1])
    except Exception:
        return u


def krawedzie(p, kat=3.0):
    """Krawedzie obrysu (CCW) po sklejeniu prawie wspolliniowych: [(a, b)]."""
    c = np.asarray(p.exterior.coords)[:-1]
    n = len(c); zost = []
    for i in range(n):
        a, b, d = c[i - 1], c[i], c[(i + 1) % n]
        u, v = b - a, d - b
        lu, lv = np.hypot(*u), np.hypot(*v)
        if lu < 1e-6 or lv < 1e-6:
            continue
        if abs(math.degrees(math.atan2(u[0] * v[1] - u[1] * v[0], u @ v))) > kat:
            zost.append(b)
    if len(zost) < 3:
        zost = list(c)
    return [(np.asarray(zost[i]), np.asarray(zost[(i + 1) % len(zost)])) for i in range(len(zost))]


def sasiedzi_krawedzi(a, b, ja, pokoje, prepy, obrys=None):
    """Podzial krawedzi a->b na odcinki wg tego, co jest za sciana: [(t0, t1, nr_sasiada albo None, szczelina)]."""
    L = float(np.hypot(*(b - a)))
    if L < 0.05:
        return []
    t = (b - a) / L; n = np.array([t[1], -t[0]])           # normalna na zewnatrz (obrys CCW)
    m = max(1, int(round(L / KROK))); probki = []
    for i in range(m):
        s = (i + 0.5) / m; q = a + (b - a) * s; kto, ile = None, None
        wewn = obrys is not None and obrys.contains(Point(*(q + n * 0.30)))     # 30 cm za licem nadal w obrysie kondygnacji
        for d in np.arange(0.08, (SZUK_WEWN if wewn else SZUK) + 1e-9, 0.04):
            pt = Point(*(q + n * d))
            for k, pr in prepy.items():
                if k != ja and pr.contains(pt):
                    kto, ile = k, float(d); break
            if kto is not None:
                break
        if kto is None and wewn:
            kto, ile = -1, 0.24                              # sciana wewnetrzna do przestrzeni bez pomieszczenia (szacht, klatka, brak skanu)
        probki.append((kto, ile))
    odc = []; i0 = 0
    for i in range(1, m + 1):
        if i == m or probki[i][0] != probki[i0][0]:
            sz = [x[1] for x in probki[i0:i] if x[1] is not None]
            odc.append([i0 / m, i / m, probki[i0][0], float(np.median(sz)) if sz else None]); i0 = i
    k = 0
    while len(odc) > 1 and k < len(odc):                    # krotkie odcinki dolaczamy do dluzszego sasiada
        if (odc[k][1] - odc[k][0]) * L < MIN_ODC:
            j_ = k - 1 if k > 0 and (k == len(odc) - 1 or odc[k - 1][1] - odc[k - 1][0] >= odc[k + 1][1] - odc[k + 1][0]) else k + 1
            lo, hi = min(k, j_), max(k, j_)
            odc[lo] = [odc[lo][0], odc[hi][1], odc[j_][2], odc[j_][3]]; del odc[hi]; k = 0
        else:
            k += 1
    sc = []                                                 # sklejenie sasiednich odcinkow o tym samym sasiedzie
    for o in odc:
        if sc and sc[-1][2] == o[2]:
            sc[-1][1] = o[1]
            if o[3] is not None: sc[-1][3] = o[3] if sc[-1][3] is None else (sc[-1][3] + o[3]) / 2
        else:
            sc.append(list(o))
    return [tuple(o) for o in sc]


def _uprosc_profil(ss, hh, tol=0.02):
    """Indeksy punktow lamanej (s, h), ktore trzeba zostawic (Douglas-Peucker) - gorna krawedz sciany szczytowej."""
    def dp(i, j):
        if j <= i + 1: return [i, j]
        a = np.array([ss[i], hh[i]]); b = np.array([ss[j], hh[j]]); ab = b - a; L = np.hypot(*ab) or 1e-9
        d = np.abs(ab[0] * (hh[i + 1:j] - a[1]) - ab[1] * (ss[i + 1:j] - a[0])) / L
        k = int(np.argmax(d))
        if d[k] <= tol: return [i, j]
        return dp(i, i + 1 + k)[:-1] + dp(i + 1 + k, j)
    return dp(0, len(ss) - 1)


def przeciecie(p1, t1, p2, t2):
    den = t1[0] * t2[1] - t1[1] * t2[0]
    if abs(den) < 0.15:
        return None
    s = ((p2[0] - p1[0]) * t2[1] - (p2[1] - p1[1]) * t2[0]) / den
    return p1 + t1 * s


def brutto(kraw, odsun):
    """Obrys w wymiarach zewnetrznych: kazda krawedz odsunieta na zewnatrz o odsun[i]; narozniki = przeciecia prostych."""
    n = len(kraw); linie = []
    for (a, b), o in zip(kraw, odsun):
        t = (b - a) / np.hypot(*(b - a)); nn = np.array([t[1], -t[0]])
        linie.append((a + nn * o, b + nn * o, t))
    nar = []
    for i in range(n):
        a0, b0, t0 = linie[i - 1]; a1, b1, t1 = linie[i]
        x = przeciecie(a0, t0, a1, t1)
        if x is None or np.hypot(*(x - b0)) > 1.5:
            x = (b0 + a1) / 2
        nar.append(x)
    return [(nar[i], nar[(i + 1) % n]) for i in range(n)]


def poddasze(k, kat0, pokoje_zewn, gr_zewn, gr_dach, wys, log=print, kolankowa=None, skos=None):
    """Poddasze ze skosami z konturow wysokosci 1,40 i 2,20 m (plan.json 'skosy'): okapy (scianka kolankowa + polac),
    szczyty, obrys w wymiarach zewnetrznych. Zwraca None, gdy kondygnacja nie ma skosow.
    Kat polaci: tg = 0,80 m / odstep konturow. Wysokosc scianki kolankowej od srodka: 1,40 - e*tg, gdzie e = odleglosc lica
    sciany (krawedz pomieszczenia z planu) od konturu 1,40; bez sciany w planie - mediana z pozostalych okapow.
    Wymiary zewnetrzne: polac przedluzona do zewnetrznego lica sciany i podniesiona o grubosc dachu - wysokosc scianki
    kolankowej z zewnatrz = h0 - gr_zewn*tg + gr_dach/cos; polac konczy sie na wysokosci plaskiego sufitu + gr_dach."""
    sk = k.get('skosy') or {}
    def petle(klucz):
        out = []
        for c in sk.get(klucz) or sk.get(str(float(klucz))) or []:
            if len(c) >= 4:
                g = Polygon(c)
                if not g.is_valid: g = g.buffer(0)
                if g.geom_type == 'MultiPolygon': g = max(g.geoms, key=lambda q: q.area)
                if g.geom_type == 'Polygon' and g.area > 4: out.append(g)
        return max(out, key=lambda q: q.area) if out else None
    P14, P22 = petle('1.4'), petle('2.2')
    if P14 is None or P22 is None:
        return None
    R14 = None                                            # kontur 1,40 jest poszarpany (meble, braki skanu) - coraz mocniejsze wygladzanie
    for domk, minb in ((0.4, 0.8), (0.8, 1.2), (1.2, 1.6), (2.0, 2.4)):
        r = prostuj(P14.buffer(domk, join_style=2).buffer(-domk, join_style=2), kat0, minb=minb)
        if r.geom_type == 'Polygon' and len(r.exterior.coords) <= 17:
            R14 = r; break
    if R14 is None:
        return None
    b22 = P22.exterior; kr = krawedzie(R14); E = []
    sciany_pl = [LineString([a, b]) for (a, b) in pokoje_zewn]
    for a, b in kr:
        L = float(np.hypot(*(b - a))); t = (b - a) / L; n = np.array([t[1], -t[0]]); D = []
        for u in np.arange(0.3, L - 0.29, 0.25) if L > 0.9 else [L / 2]:
            q = a + t * u; g = LineString([q + n * 0.3, q - n * 4.5]).intersection(b22)
            if not g.is_empty:
                D.append(min(Point(*q).distance(x) for x in (g.geoms if hasattr(g, 'geoms') else [g])))
        d = float(np.median(D)) if len(D) >= max(1, 0.5 * L / 0.25) else None
        okap = d is not None and 0.35 < d < 4.0 and (len(D) < 3 or np.percentile(D, 25) > 0.25)
        e = None; mid = (a + b) / 2                       # lico sciany z planu: rownolegla krawedz pomieszczenia tuz za konturem
        for ls in sciany_pl:
            (x0, y0), (x1, y1) = ls.coords; tt = np.array([x1 - x0, y1 - y0]); lt = np.hypot(*tt)
            if lt < 0.8 or abs((tt / lt) @ t) < 0.95: continue
            o = (np.array([(x0 + x1) / 2, (y0 + y1) / 2]) - mid) @ n
            if -0.1 < o < 0.6 and ls.distance(LineString([a + n * o, b + n * o])) < 0.3:
                e = o if e is None else min(e, o)
        E.append({'a': a, 'b': b, 't': t, 'n': n, 'L': L, 'okap': bool(okap), 'd': d, 'e': e})
    okapy = [x for x in E if x['okap']]
    if not okapy:
        return None
    # jeden kat polaci i jedna wysokosc scianki kolankowej na budynek (mediana wazona dlugoscia okapu) - pojedyncze
    # okapy z konturow sa za malo pewne; wartosci zmierzone tasma (kolankowa, skos) maja pierwszenstwo
    def med_w(v, w):
        o = np.argsort(v); v = np.asarray(v)[o]; c = np.cumsum(np.asarray(w)[o]); return float(v[np.searchsorted(c, c[-1] / 2)])
    for x in okapy:
        x['tg'] = 0.8 / x['d']
    tg_sk = med_w([x['tg'] for x in okapy], [x['L'] for x in okapy])
    hh_ = [(1.4 - max(x['e'], 0.0) * tg_sk, x['L']) for x in okapy if x['e'] is not None]
    hh_ = [(h, l) for h, l in hh_ if 0.3 < h <= 1.4]
    h0_sk = med_w([h for h, _ in hh_], [l for _, l in hh_]) if hh_ else 1.4
    h0 = float(kolankowa) if kolankowa else h0_sk
    if skos and 0 < (wys - h0) / float(skos) < 0.98:
        tg = math.tan(math.asin((wys - h0) / float(skos)))
    else:
        tg = tg_sk
    al = math.atan(tg); hk = max(0.2, h0 - gr_zewn * tg + gr_dach / math.cos(al))
    info = {'h0_skan': h0_sk, 'alfa_skan': math.degrees(math.atan(tg_sk)), 'skos_skan': (wys - h0_sk) / math.sin(math.atan(tg_sk)),
            'h0': h0, 'alfa': math.degrees(al), 'skos': (wys - h0) / math.sin(al), 'hk': hk, 'okapy': len(okapy)}
    for x in E:
        if x['okap']:
            # lico scianki kolankowej: ze sciany w planie, a gdy jej nie ma - od konturu 2,20 (pewniejszy niz 1,40)
            if x['e'] is None or not (-0.1 < x['e'] < 1.2):
                x['e'] = min(1.2, max(0.0, (2.2 - h0) / tg - x['d']))
            x['tg'] = tg; x['h0'] = h0; x['alfa'] = math.degrees(al); x['hk'] = hk
            x['zasieg'] = max(0.3, (wys + gr_dach - hk) / tg)             # rzut polaci do krawedzi plaskiego sufitu
        else:
            x['e'] = x['e'] if x['e'] is not None else 0.10
    zew = brutto(kr, [x['e'] + gr_zewn for x in E])
    Ag = Polygon([q[0] for q in zew])
    if not Ag.is_valid: Ag = Ag.buffer(0)
    if Ag.geom_type != 'Polygon' or Ag.is_empty:
        return None
    pasy = []; zajete = None
    for x, (q0, q1) in zip(E, zew):
        x['q0'], x['q1'] = q0, q1; x['W'] = float(np.hypot(*(q1 - q0)))
        if x['okap'] and x['W'] > 0.3:
            pas = Polygon([q0, q1, q1 - x['n'] * x['zasieg'], q0 - x['n'] * x['zasieg']]).intersection(Ag)
            if zajete is not None: pas = pas.difference(zajete)
            x['pas'] = pas; zajete = pas if zajete is None else zajete.union(pas); pasy.append(x)
    log(f"  poddasze: {len(okapy)} okapy; ze skanu: scianka kolankowa {info['h0_skan']:.2f} m, polac {info['alfa_skan']:.0f} st., skos {info['skos_skan']:.2f} m"
        + (f"; PRZYJETO z pomiaru: kolankowa {h0:.2f} m, polac {info['alfa']:.0f} st., skos {info['skos']:.2f} m" if (kolankowa or skos) else '')
        + f"; w wymiarach zewnetrznych: scianka kolankowa {hk:.2f} m, skos {(wys + gr_dach - hk) / math.sin(al):.2f} m")
    def gora(pt):                                         # wysokosc gornej krawedzi sciany w punkcie obrysu
        h = wys + gr_dach; P_ = Point(*pt)
        for x in pasy:
            if x['pas'].distance(P_) < 0.06:
                u = float((x['q0'] - np.asarray(pt)) @ x['n']); h = min(h, x['hk'] + max(u, 0.0) * x['tg'])
        return h
    return {'E': E, 'Ag': Ag, 'pasy': pasy, 'gora': gora, 'plaski': wys + gr_dach, 'info': info}


class Dok:
    """Skladanie tekstu XML (bez bibliotek) - znaczniki i kolejnosc jak w SP162_TERMOCAD.xml."""
    def __init__(self): self.w = []
    def __call__(self, s): self.w.append(s)
    def tekst(self): return '\n'.join(self.w) + '\n'


def esc(s):
    return str(s).replace('&', '&amp;').replace('<', '&lt;').replace('>', '&gt;').replace('"', '&quot;')


def pt(x, y, z):
    return f'<CartesianPoint><Coordinate>{x:.4f}</Coordinate><Coordinate>{y:.4f}</Coordinate><Coordinate>{z:.4f}</Coordinate></CartesianPoint>'


def petla(pkt):
    return '<PolyLoop>' + ''.join(pt(*p) for p in pkt) + '</PolyLoop>'


PRZEGRODY = {   # kod: (nazwa, U, [(material, grubosc m, lambda, gestosc, cp)]) - wartosci zastepcze, DO UZUPELNIENIA w TERMOCAD
    'SZ1': ('SZ1 – Ściana zewnętrzna – DO UZUPEŁNIENIA (warstwy zastępcze)', [('Mur – do uzupełnienia', 0.40, 0.77, 1800, 880)]),
    'SW1': ('SW1 – Ściana wewnętrzna – DO UZUPEŁNIENIA', [('Mur – do uzupełnienia', 0.12, 0.77, 1800, 880)]),
    'SW2': ('SW2 – Ściana wewnętrzna do przestrzeni bez pomieszczenia (szacht, klatka, brak skanu) – SPRAWDZIĆ', [('Mur – do uzupełnienia', 0.12, 0.77, 1800, 880)]),
    'SP1': ('SP1 – Strop międzykondygnacyjny – DO UZUPEŁNIENIA', [('Strop – do uzupełnienia', 0.30, 1.70, 2400, 840)]),
    'PG1': ('PG1 – Podłoga na gruncie – DO UZUPEŁNIENIA', [('Podłoga – do uzupełnienia', 0.30, 1.70, 2400, 840)]),
    'DS1': ('DS1 – Dach / stropodach / połać dachu (skos) – DO UZUPEŁNIENIA', [('Dach – do uzupełnienia', 0.30, 0.50, 1200, 840)]),
    'DS2': ('DS2 – Strop / sufit pod dachem (płaska część nad poddaszem) – DO UZUPEŁNIENIA', [('Strop – do uzupełnienia', 0.30, 0.50, 1200, 840)]),
    'DZ1': ('DZ1 – Drzwi zewnętrzne – DO UZUPEŁNIENIA', [('Drzwi – do uzupełnienia', 0.05, 0.10, 500, 1600)]),
}
OPOR = {'SZ1': (0.13, 0.04), 'SW1': (0.13, 0.13), 'SW2': (0.13, 0.13), 'SP1': (0.10, 0.10), 'PG1': (0.17, 0.0), 'DS1': (0.10, 0.04), 'DS2': (0.10, 0.10), 'DZ1': (0.13, 0.04)}


def generuj(plik, wynik, polnoc=0.0, gr_zewn=0.40, strop=0.30, temp=20.0, nazwa='Budynek', adres='', miasto='', log=print, prostuj_obrysy=True, zwroc_model=False, gr_dach=0.30, skosy=True, kolankowa=None, skos=None, temp_pom=None):
    j, kond = wczytaj(plik)
    temp_pom = temp_pom or []                 # [{'k': nr kondygnacji, 'srodek': [x, y], 't': st. C}] - z Planu w przegladarce
    # ---------------------------------------------------------------- pomieszczenia i poziomy
    K = []
    for ki, k in enumerate(kond):
        pok = []
        for p in k.get('pomieszczenia') or []:
            if not p.get('obrys') or len(p['obrys']) < 3:
                continue
            w = wielokat(p['obrys'])
            if w.is_empty or w.area < 1.0:
                continue
            tp = [float(t['t']) for t in temp_pom if int(t.get('k', -99)) == int(k.get('nr', ki)) and w.buffer(0.02).contains(Point(t['srodek'][0], t['srodek'][1]))]
            pok.append({'nr': p.get('nr'), 'nazwa': p.get('nazwa') or '', 'w': w, 'pow': float(p.get('pow_m2') or w.area), 'temp': tp[-1] if tp else None,
                        'wys': float(p.get('wys_m') or k['wys']), 'kub': float(p.get('kub_m3') or 0) or None})
        z0 = float(k['podl'])
        K.append({'k': k, 'pok': pok, 'z0': z0, 'nazwa': k.get('nazwa') or f"Kondygnacja {ki}", 'ki': ki})
    K = [x for x in K if x['pok']]
    if not K:
        raise SystemExit('plan.json nie ma pomieszczen z obrysem - najpierw popraw pomieszczenia w planie')
    if prostuj_obrysy:                                         # obrysy z rastra -> proste sciany (inaczej setki skrawkow scian)
        for x in K:
            k0 = kierunek_glowny([p['w'] for p in x['pok']]); x['kat0'] = k0
            for p in x['pok']:
                p['surowy'] = p['w']; g = prostuj(p['w'], k0)
                if len(g.exterior.coords) > 13:                # nie wyszlo (waskie wciecia) - domkniecie wciec i druga proba
                    d = p['w'].buffer(0.3, join_style=2).buffer(-0.3, join_style=2)
                    if d.geom_type == 'Polygon' and not d.is_empty:
                        g2 = prostuj(d, k0, minb=0.6)
                        if len(g2.exterior.coords) < len(g.exterior.coords): g = g2
                p['w'] = g
    for i, x in enumerate(K):
        if i + 1 < len(K) and 2.2 < K[i + 1]['z0'] - x['z0'] < 6.0:
            x['H'] = K[i + 1]['z0'] - x['z0']
        else:
            x['H'] = float(x['k']['wys']) + strop
    lsp = 0; lsu = 0
    for x in K:
        for p in x['pok']:
            lsp += 1; p['id'] = f'sp{lsp:03d}'; p['etyk'] = f"{x['ki']}/{p['nr']}" + (f" {p['nazwa']}" if p['nazwa'] else '')
    # ---------------------------------------------------------------- sciany
    pow_ = []      # powierzchnie: slowniki
    uwagi = []; uwagi_pd = []
    def azymut(n):
        return (math.degrees(math.atan2(n[0], n[1])) + polnoc) % 360.0
    for x in K:
        pok = x['pok']; prepy = {i: prep(p['w']) for i, p in enumerate(pok)}
        obrys = prep(unary_union([p['w'] for p in pok]).buffer(DOMKN, join_style=2).buffer(-DOMKN, join_style=2))
        z0, H = x['z0'], x['H']
        for i, p in enumerate(pok):
            kr = krawedzie(p['w']); podz = [sasiedzi_krawedzi(a, b, i, pok, prepy, obrys) for a, b in kr]
            ods = []
            for (a, b), pz in zip(kr, podz):
                L = np.hypot(*(b - a)); naj = max(pz, key=lambda o: o[1] - o[0]) if pz else None
                ods.append(gr_zewn if (naj is None or naj[2] is None) else max(0.03, (naj[3] or 0.2) / 2))
            br = brutto(kr, ods)
            p['kr'], p['br'] = kr, br
            g = Polygon([q[0] for q in br])
            if not g.is_valid: g = g.buffer(0)
            if g.is_empty or g.geom_type != 'Polygon' or g.area < p['w'].area:
                g = p['w'].buffer(0.05)
                if g.geom_type != 'Polygon': g = p['w']
            p['g'] = g
            for (a, b), (ga, gb), pz in zip(kr, br, podz):
                t = (b - a) / np.hypot(*(b - a)); n = np.array([t[1], -t[0]])
                for (t0, t1, kto, szcz) in pz:
                    q0 = ga + (gb - ga) * t0; q1 = ga + (gb - ga) * t1
                    W = float(np.hypot(*(q1 - q0)))
                    if W < 0.10:
                        continue
                    if kto is not None and 0 <= kto < i:
                        continue                     # sciane miedzy pomieszczeniami wypisuje pomieszczenie o nizszym numerze
                    pow_.append({'typ': 'ExteriorWall' if kto is None else 'InteriorWall', 'kod': 'SZ1' if kto is None else ('SW2' if kto < 0 else 'SW1'),
                                 'sp': [p['id']] + ([pok[kto]['id']] if kto is not None and kto >= 0 else []),
                                 'etyk': p['etyk'].split(' ')[0] + ('' if kto is None or kto < 0 else ' / ' + pok[kto]['etyk'].split(' ')[0]),
                                 'az': azymut(n), 'tilt': 90.0, 'p0': (q0[0], q0[1], z0), 'W': W, 'H': H,
                                 'petla': [(q0[0], q0[1], z0), (q1[0], q1[1], z0), (q1[0], q1[1], z0 + H), (q0[0], q0[1], z0 + H)],
                                 'q0': q0, 'q1': q1, 'n': n, 'wew0': a + (b - a) * t0, 'wew1': a + (b - a) * t1, 'kond': x, 'otw': []})
    # ---------------------------------------------------------------- poddasze ze skosami (najwyzsza kondygnacja)
    PD = None; xg = K[-1]
    if skosy and (xg['k'].get('skosy') or {}):
        zewn_pl = [(s_['wew0'], s_['wew1']) for s_ in pow_ if s_.get('kond') is xg and s_['typ'] == 'ExteriorWall']
        try:
            PD = poddasze(xg['k'], xg.get('kat0', 0.0), zewn_pl, gr_zewn, gr_dach, float(xg['k']['wys']), log=lambda t_: uwagi_pd.append(t_), kolankowa=kolankowa, skos=skos)
        except Exception as e_:
            PD = None; uwagi.append(f'poddasze: skosow nie udalo sie odtworzyc ({e_}) - dach wpisany jako plaski')
    if PD:
        z0 = xg['z0']; xg['H'] = PD['plaski']
        pow_[:] = [s_ for s_ in pow_ if not (s_.get('kond') is xg and (s_['typ'] == 'ExteriorWall' or s_['kod'] == 'SW2'))]
        for s_ in pow_:
            if s_.get('kond') is xg and s_['typ'] == 'InteriorWall':
                s_['H'] = PD['plaski']; s_['petla'] = [(a_, b_, min(c_, z0 + PD['plaski'])) for a_, b_, c_ in s_['petla']]
        # pomieszczenia rosna do obrysu poddasza (plan obcina je tam, gdzie sufit jest nisko)
        Ag = PD['Ag']; pok = xg['pok']
        for p in pok:
            p['g'] = p['g'].intersection(Ag); p['g'] = p['g'] if p['g'].geom_type == 'Polygon' and not p['g'].is_empty else p['w'].intersection(Ag)
        wolne = Ag.difference(unary_union([p['g'] for p in pok]))
        for _ in range(20):
            if wolne.is_empty or wolne.area < 0.05: break
            for p in pok:
                d_ = p['g'].buffer(0.2, join_style=2).intersection(wolne)
                if not d_.is_empty and d_.area > 1e-4:
                    p['g'] = p['g'].union(d_); wolne = wolne.difference(d_)
        for p in pok:
            g_ = p['g'].buffer(0.02, join_style=2).buffer(-0.02, join_style=2)
            if g_.geom_type == 'MultiPolygon': g_ = max(g_.geoms, key=lambda q: q.area)
            p['g'] = g_.intersection(Ag) if g_.geom_type == 'Polygon' else p['g']
        prepg = [prep(p['g'].buffer(0.05)) for p in pok]
        for x_ in PD['E']:
            q0, q1, W = x_['q0'], x_['q1'], x_['W']
            if W < 0.2: continue
            t = (q1 - q0) / W; n = x_['n']; m = max(1, int(round(W / 0.2))); kto = []
            for i_ in range(m):
                pt_ = Point(*(q0 + t * ((i_ + 0.5) * W / m) - n * 0.25))
                kto.append(next((j_ for j_, pr in enumerate(prepg) if pr.contains(pt_)), None))
            odc = []; i0 = 0
            for i_ in range(1, m + 1):
                if i_ == m or kto[i_] != kto[i0]:
                    odc.append((i0 / m, i_ / m, kto[i0])); i0 = i_
            for (t0, t1, j_) in odc:
                if j_ is None or (t1 - t0) * W < 0.15: continue
                a_ = q0 + t * (t0 * W); b_ = q0 + t * (t1 * W); Wo = float(np.hypot(*(b_ - a_)))
                ss = np.linspace(0, Wo, max(2, int(Wo / 0.05) + 1)); hh = np.array([PD['gora'](a_ + t * s_) for s_ in ss])
                pole = float(((hh[1:] + hh[:-1]) / 2 * np.diff(ss)).sum()); Heq = pole / Wo
                idx = _uprosc_profil(ss, hh)
                petla_ = [(a_[0], a_[1], z0), (b_[0], b_[1], z0)] + [((a_ + t * ss[i_])[0], (a_ + t * ss[i_])[1], z0 + hh[i_]) for i_ in idx[::-1]]
                pok_ = pok[j_]
                pow_.append({'typ': 'ExteriorWall', 'kod': 'SZ1', 'sp': [pok_['id']], 'etyk': pok_['etyk'].split(' ')[0] + (' kolankowa' if x_['okap'] else ' szczyt'),
                             'az': azymut(n), 'tilt': 90.0, 'p0': (a_[0], a_[1], z0), 'W': Wo, 'H': Heq, 'petla': petla_, 'pole': pole,
                             'q0': a_, 'q1': b_, 'n': n, 'wew0': a_ - n * gr_zewn, 'wew1': b_ - n * gr_zewn, 'kond': xg, 'otw': [], 'Hmin': float(hh.min())})
    # ---------------------------------------------------------------- okna i drzwi zewnetrzne
    lop = 0; pominiete = 0
    for x in K:
        sc = [s for s in pow_ if s['typ'] == 'ExteriorWall' and s['kond'] is x]
        for o in x['k'].get('otwory') or []:
            m = np.array([(o['x0'] + o['x1']) / 2, (o['y0'] + o['y1']) / 2]); kier = np.array([o['x1'] - o['x0'], o['y1'] - o['y0']])
            lk = np.hypot(*kier)
            if lk < 1e-6: continue
            kier = kier / lk; naj, dn = None, 0.75
            for s in sc:
                t = (s['wew1'] - s['wew0']); Ls = np.hypot(*t); t = t / Ls
                if abs(t @ kier) < 0.9: continue
                u = (m - s['wew0']) @ t; d = abs((m - s['wew0']) @ s['n'])
                if -0.2 < u < Ls + 0.2 and d < dn:
                    naj, dn = s, d
            if naj is None:
                pominiete += (o['typ'] == 'okno'); continue          # drzwi wewnetrzne i otwory poza scianami zewnetrznymi
            s = naj; t = (s['q1'] - s['q0']) / s['W']
            szer = min(float(o['szer']), s['W'] - 0.10); par = float(o.get('parapet') or 0.0) if o['typ'] == 'okno' else 0.0
            wys = min(float(o['wys']), s.get('Hmin', s['H']) - par - 0.05)
            if szer < 0.3 or wys < 0.3: continue
            u0 = float(np.clip((m - s['q0']) @ t - szer / 2, 0.05, s['W'] - szer - 0.05))
            if any(u0 < u1 + sz1 and u1 < u0 + szer for (u1, sz1) in [(q['u'], q['szer']) for q in s['otw']]):
                continue
            lop += 1
            s['otw'].append({'id': f'op{lop:04d}', 'typ': o['typ'], 'u': u0, 'par': par, 'szer': szer, 'wys': wys,
                             'nazwa': ('O' if o['typ'] == 'okno' else 'Dz') + f"{x['ki']}.{lop}"})
    # ---------------------------------------------------------------- podlogi, stropy, dach
    def plaska(typ, kod, sp, etyk, wielok, z, tilt):
        czesci = [wielok] if wielok.geom_type == 'Polygon' else [g for g in getattr(wielok, 'geoms', []) if g.geom_type == 'Polygon']
        for g in czesci:
            if g.area < 0.5: continue
            g = g.simplify(0.02); c = list(g.exterior.coords)[:-1]
            if Polygon(c).exterior.is_ccw != (tilt < 90): c = c[::-1]       # dach / strop: normalna w gore; podloga na gruncie: w dol
            x0, y0, x1, y1 = g.bounds
            mr = list(g.minimum_rotated_rectangle.exterior.coords)       # Width x Height = pole przegrody (budynek bywa obrocony, a pomieszczenia nieprostokatne)
            Wp = max(math.dist(mr[0], mr[1]), math.dist(mr[1], mr[2]), 0.1)
            pow_.append({'typ': typ, 'kod': kod, 'sp': sp, 'etyk': etyk, 'az': 0.0, 'tilt': tilt, 'p0': (x0, y0, z), 'W': Wp, 'H': g.area / Wp,
                         'petla': [(a, b, z) for a, b in c], 'otw': [], 'pole': g.area})
    for i, x in enumerate(K):
        for p in x['pok']:
            if i == 0:
                plaska('SlabOnGrade', 'PG1', [p['id']], p['etyk'].split(' ')[0], p['g'], x['z0'], 180.0)
            else:
                dol = K[i - 1]; reszta = p['g']
                for d in dol['pok']:
                    w = p['g'].intersection(d['g'])
                    if not w.is_empty and w.area >= 0.5:
                        plaska('InteriorFloor', 'SP1', [d['id'], p['id']], d['etyk'].split(' ')[0] + ' / ' + p['etyk'].split(' ')[0], w, x['z0'], 0.0)
                    reszta = reszta.difference(d['g'])
                if reszta.area > 1.0:
                    uwagi.append(f"{p['etyk']}: {reszta.area:.1f} m² podłogi nie leży nad żadnym pomieszczeniem niższej kondygnacji – nie wpisane, sprawdzić")
            if i == len(K) - 1 and PD:
                reszta_d = p['g']
                for o_ in PD['pasy']:
                    cz = p['g'].intersection(o_['pas'])
                    for g_ in ([cz] if cz.geom_type == 'Polygon' else [q_ for q_ in getattr(cz, 'geoms', []) if q_.geom_type == 'Polygon']):
                        if g_.area < 0.3: continue
                        al = math.atan(o_['tg']); c_ = list(g_.simplify(0.02).exterior.coords)[:-1]
                        if not Polygon(c_).exterior.is_ccw: c_ = c_[::-1]
                        uu = [float((o_['q0'] - np.array(q_)) @ o_['n']) for q_ in c_]; ww = [float((np.array(q_) - o_['q0']) @ o_['t']) for q_ in c_]
                        Wd = max(ww) - min(ww); pole = g_.area / math.cos(al)
                        pocz = o_['q0'] + o_['t'] * min(ww) - o_['n'] * min(uu)
                        pow_.append({'typ': 'Roof', 'kod': 'DS1', 'sp': [p['id']], 'etyk': p['etyk'].split(' ')[0] + ' skos', 'az': azymut(o_['n']), 'tilt': math.degrees(al),
                                     'p0': (pocz[0], pocz[1], x['z0'] + o_['hk'] + max(min(uu), 0.0) * o_['tg']), 'W': Wd, 'H': pole / max(Wd, 0.1),
                                     'petla': [(q_[0], q_[1], x['z0'] + o_['hk'] + max(u_, 0.0) * o_['tg']) for q_, u_ in zip(c_, uu)], 'otw': [], 'pole': pole})
                    reszta_d = reszta_d.difference(o_['pas'])
                plaska('Roof', 'DS2', [p['id']], p['etyk'].split(' ')[0] + ' sufit', reszta_d, x['z0'] + PD['plaski'], 0.0)
            elif i == len(K) - 1:
                plaska('Roof', 'DS1', [p['id']], p['etyk'].split(' ')[0], p['g'], x['z0'] + x['H'], 0.0)
            else:
                gora = unary_union([g_['g'] for g_ in K[i + 1]['pok']]); odkryte = p['g'].difference(gora.buffer(0.05))
                if odkryte.area > 1.0:
                    plaska('Roof', 'DS1', [p['id']], p['etyk'].split(' ')[0], odkryte, x['z0'] + x['H'], 0.0)
    for s in pow_:
        lsu += 1; s['id'] = f'su{lsu:05d}'
    # ---------------------------------------------------------------- XML
    D = Dok()
    D('<?xml version="1.0" encoding="UTF-8"?>')
    D('<gbXML xmlns="http://www.gbxml.org/schema" xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance" temperatureUnit="C" lengthUnit="Meters" areaUnit="SquareMeters" volumeUnit="CubicMeters" useSIUnitsForResults="true" version="0.37">')
    D(' <Campus id="aim0001">')
    D(f'  <Location><ZipcodeOrPostalCode>00-000</ZipcodeOrPostalCode><Longitude>19.9600</Longitude><Latitude>50.0600</Latitude><Elevation>200.0</Elevation><CADModelAzimuth>0</CADModelAzimuth><Name>{esc(miasto or "Polska")}</Name></Location>')
    D('  <Building id="aim0002" buildingType="Unknown">')
    D(f'   <StreetAddress>{esc(adres or nazwa)}</StreetAddress>')
    D(f"   <Area>{sum(p['pow'] for x in K for p in x['pok']):.2f}</Area>")
    for i, x in enumerate(K):
        x0, y0, x1, y1 = unary_union([p['g'] for p in x['pok']]).bounds; z = x['z0']
        D(f"   <BuildingStorey id=\"st{i}\"><Name>{esc(x['nazwa'])}</Name><Level>{z:.2f}</Level>")
        D('    <PlanarGeometry>' + petla([(x0, y0, z), (x1, y0, z), (x1, y1, z), (x0, y1, z)]) + '</PlanarGeometry>')
        D('   </BuildingStorey>')
    for i, x in enumerate(K):
        z0, z1 = x['z0'], x['z0'] + x['H']
        for p in x['pok']:
            c = list(p['w'].exterior.coords)[:-1]
            D(f"   <Space id=\"{p['id']}\" conditionType=\"Heated\" zoneIdRef=\"zone1\" buildingStoreyIdRef=\"st{i}\">")
            D(f"    <Name>{esc(p['etyk'])}</Name>")
            D(f"    <Description>{esc(p['nazwa'] or p['etyk'])}</Description>")
            D(f"    <Area>{p['pow']:.2f}</Area>")
            D(f'    <Temperature unit="C">{(p["temp"] if p.get("temp") is not None else temp):.1f}</Temperature>')
            D(f"    <Volume>{p.get('kub') or p['pow'] * p['wys']:.2f}</Volume>")
            D('    <PlanarGeometry>' + petla([(a, b, z0) for a, b in c]) + '</PlanarGeometry>')
            sh = [petla([(a, b, z0) for a, b in c[::-1]]), petla([(a, b, z1) for a, b in c])]
            for k_ in range(len(c)):
                a, b = c[k_], c[(k_ + 1) % len(c)]
                sh.append(petla([(a[0], a[1], z0), (b[0], b[1], z0), (b[0], b[1], z1), (a[0], a[1], z1)]))
            D(f"    <ShellGeometry id=\"sh_{p['id']}\" unit=\"Meters\"><ClosedShell>" + ''.join(sh) + '</ClosedShell></ShellGeometry>')
            for s in pow_:
                if p['id'] in s['sp']:
                    D(f"    <SpaceBoundary isSecondLevelBoundary=\"false\" surfaceIdRef=\"{s['id']}\"><PlanarGeometry>" + petla(s['petla']) + '</PlanarGeometry></SpaceBoundary>')
            D(f"    <CADObjectId>Room: {esc(p['etyk'].split(' ')[0])} [{p['id'][2:]}]</CADObjectId>")
            D('   </Space>')
    D('  </Building>')
    for s in pow_:
        D(f"  <Surface id=\"{s['id']}\" surfaceType=\"{s['typ']}\" constructionIdRef=\"{s['kod']}\" exposedToSun=\"{'true' if s['typ'] in ('ExteriorWall', 'Roof') else 'false'}\">")
        D(f"   <Name>{s['kod']} {esc(s['etyk'])}</Name>")
        for a in s['sp']: D(f'   <AdjacentSpaceId spaceIdRef="{a}" />')
        D(f"   <RectangularGeometry><Azimuth>{s['az']:.2f}</Azimuth>{pt(*s['p0'])}<Tilt>{s['tilt']:.2f}</Tilt><Width>{s['W']:.4f}</Width><Height>{s['H']:.4f}</Height></RectangularGeometry>")
        D('   <PlanarGeometry>' + petla(s['petla']) + '</PlanarGeometry>')
        for o in s['otw']:
            t = (s['q1'] - s['q0']) / s['W']; a = s['q0'] + t * o['u']; b = a + t * o['szer']; zz = s['p0'][2] + o['par']
            okno = o['typ'] == 'okno'
            D(f"   <Opening id=\"{o['id']}\" openingType=\"{'OperableWindow' if okno else 'NonSlidingDoor'}\" " + ('windowTypeIdRef="OZ1"' if okno else 'constructionIdRef="DZ1"') + '>')
            D(f"    <RectangularGeometry><CartesianPoint><Coordinate>{o['u']:.4f}</Coordinate><Coordinate>{o['par']:.4f}</Coordinate></CartesianPoint><Width>{o['szer']:.4f}</Width><Height>{o['wys']:.4f}</Height></RectangularGeometry>")
            D('    <PlanarGeometry>' + petla([(a[0], a[1], zz), (b[0], b[1], zz), (b[0], b[1], zz + o['wys']), (a[0], a[1], zz + o['wys'])]) + '</PlanarGeometry>')
            D(f"    <Name>{o['nazwa']}</Name>")
            D(f"    <CADObjectId>{'Window' if okno else 'Door'}: {o['nazwa']} [{o['id']}]</CADObjectId>")
            D('   </Opening>')
        D(f"   <CADObjectId>{s['kod']}: {s['kod']} {esc(s['etyk'])} [{s['id'][2:]}]</CADObjectId>")
        D('  </Surface>')
    D(' </Campus>')
    for kod, (naz, war) in PRZEGRODY.items():
        rsi, rse = OPOR[kod]; R = rsi + rse + sum(g / l for _, g, l, _, _ in war)
        D(f' <Construction id="{kod}"><U-value unit="WPerSquareMeterK">{1 / R:.3f}</U-value><Absorptance unit="Fraction" type="ExtIR">0.9</Absorptance><Absorptance unit="Fraction" type="ExtSolar">0.7</Absorptance><Roughness value="MediumRough" /><LayerId layerIdRef="L_{kod}" /><Name>{esc(naz)}</Name><Description>{esc(naz)} – wartości zastępcze z eksportu skanera</Description></Construction>')
    for kod, (naz, war) in PRZEGRODY.items():
        D(f' <Layer id="L_{kod}">' + ''.join(f'<MaterialId materialIdRef="M_{kod}_{i}" />' for i in range(len(war))) + '</Layer>')
    for kod, (naz, war) in PRZEGRODY.items():
        for i, (mn, g, l, ro, cp) in enumerate(war):
            D(f' <Material id="M_{kod}_{i}"><Name>{esc(mn)}</Name><R-value unit="SquareMeterKPerW">{g / l:.3f}</R-value><Thickness unit="Meters">{g:.4f}</Thickness><Conductivity unit="WPerMeterK">{l:.3f}</Conductivity><Density unit="KgPerCubicM">{ro}</Density><SpecificHeat unit="JPerKgK">{cp}</SpecificHeat></Material>')
    D(' <WindowType id="OZ1"><Name>OZ1 – okno – DO UZUPEŁNIENIA</Name><Description>Wartości zastępcze: Uw=1,30 W/m2K, g=0,67 – uzupełnić wg oględzin</Description><U-value unit="WPerSquareMeterK">1.300</U-value><SolarHeatGainCoeff unit="Fraction">0.67</SolarHeatGainCoeff><Transmittance unit="Fraction" type="Visible">0.78</Transmittance><Glaze id="G_OZ1"><Name>Szyba zespolona 4/16/4</Name><Thickness unit="Meters">0.024</Thickness><Conductivity unit="WPerMeterK">1.0</Conductivity></Glaze></WindowType>')
    D(f' <Zone id="zone1"><Name>Strefa ogrzewana</Name><DesignHeatT unit="C">{temp:.0f}</DesignHeatT><DesignCoolT unit="C">24</DesignCoolT></Zone>')
    D(f' <DocumentHistory><CreatedBy programId="prog1" date="{datetime.datetime.now().strftime("%Y-%m-%dT%H:%M:%S")}" personId="p1" /><ProgramInfo id="prog1"><CompanyName>GOLTECH</CompanyName><ProductName>GOLlidar - gbXML z chmury punktow</ProductName><Version>1</Version><Platform>Python</Platform></ProgramInfo><PersonInfo id="p1"><FirstName>Piotr</FirstName><LastName>Gola</LastName></PersonInfo></DocumentHistory>')
    D('</gbXML>')
    open(wynik, 'w', encoding='utf-8').write(D.tekst())
    # ---------------------------------------------------------------- podsumowanie
    def pole(s): return s.get('pole', s['W'] * s['H'])
    pods = {}
    for s in pow_:
        e = pods.setdefault(s['typ'], [0, 0.0]); e[0] += 1; e[1] += pole(s)
    okna = [o for s in pow_ for o in s['otw'] if o['typ'] == 'okno']; drzwi = [o for s in pow_ for o in s['otw'] if o['typ'] == 'drzwi']
    wg = {}
    for s in pow_:
        for o in s['otw']:
            if o['typ'] == 'okno':
                kier = 'N E S W'.split()[int(((s['az'] + 45) % 360) // 90)]; wg[kier] = wg.get(kier, 0) + 1
    log(f"gbXML: {wynik}")
    for x in K:
        log(f"  {x['nazwa']} (poziom {x['z0']:+.2f}, wysokosc kondygnacji {x['H']:.2f}): {len(x['pok'])} pomieszczen, {sum(p['pow'] for p in x['pok']):.2f} m2 netto, {sum(p.get('kub') or p['pow'] * p['wys'] for p in x['pok']):.2f} m3")
    nazwy = {'ExteriorWall': 'sciany zewnetrzne', 'InteriorWall': 'sciany wewnetrzne', 'SlabOnGrade': 'podloga na gruncie', 'InteriorFloor': 'stropy', 'Roof': 'dach'}
    for t, (n, a) in pods.items():
        log(f"  {nazwy.get(t, t)}: {n} szt., {a:.1f} m2")
    log(f"  okna: {len(okna)} ({sum(o['szer'] * o['wys'] for o in okna):.1f} m2) wg stron: {wg}; drzwi zewnetrzne: {len(drzwi)}; okna z planu nieprzypisane do sciany zewnetrznej: {pominiete}")
    for u in uwagi_pd: log(u)
    for u in uwagi: log('  UWAGA: ' + u)
    return {'powierzchnie': pods, 'okna': len(okna), 'drzwi': len(drzwi), 'uwagi': uwagi, 'poddasze': (PD or {}).get('info'), **({'PD': PD} if zwroc_model else {}), **({'K': K, 'pow': pow_} if zwroc_model else {})}


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description='plan.json -> gbXML dla ArCADia-TERMOCAD')
    ap.add_argument('plan'); ap.add_argument('wynik')
    ap.add_argument('--polnoc', type=float, default=0.0, help='azymut osi +Y planu [st. od polnocy w prawo]')
    ap.add_argument('--gr-zewn', type=float, default=0.40, help='grubosc scian zewnetrznych [m] (skaner jej nie widzi)')
    ap.add_argument('--strop', type=float, default=0.30, help='grubosc stropu, gdy nie wynika z poziomow kondygnacji [m]')
    ap.add_argument('--bez-prostowania', action='store_true', help='obrysy pomieszczen bez prostowania scian')
    ap.add_argument('--gr-dach', type=float, default=0.30, help='grubosc dachu i stropu nad poddaszem [m]')
    ap.add_argument('--kolankowa', type=float, default=None, help='wysokosc scianki kolankowej od srodka [m] (z pomiaru; domyslnie ze skanu)')
    ap.add_argument('--skos', type=float, default=None, help='dlugosc skosu od scianki kolankowej do plaskiego sufitu, od srodka [m]')
    ap.add_argument('--bez-skosow', action='store_true', help='dach plaski nad najwyzsza kondygnacja')
    ap.add_argument('--ustawienia', help='budynek_ustawienia.json z przegladarki: temperatury pomieszczen (polnoc i temp. domyslna podaje serwer)')
    ap.add_argument('--temp', type=float, default=20.0); ap.add_argument('--nazwa', default='Budynek'); ap.add_argument('--adres', default=''); ap.add_argument('--miasto', default='')
    a = ap.parse_args()
    tp_ = []
    if a.ustawienia and os.path.isfile(a.ustawienia):
        try:
            tp_ = (json.load(open(a.ustawienia, encoding='utf-8')) or {}).get('temp') or []
        except ValueError:
            tp_ = []
    generuj(a.plan, a.wynik, a.polnoc, a.gr_zewn, a.strop, a.temp, a.nazwa, a.adres, a.miasto, prostuj_obrysy=not a.bez_prostowania, gr_dach=a.gr_dach, skosy=not a.bez_skosow, kolankowa=a.kolankowa, skos=a.skos, temp_pom=tp_)
