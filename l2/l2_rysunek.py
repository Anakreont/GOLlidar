#!/usr/bin/env python3
"""Rysunek rzutu jak od kreslarza: sciany jako figury o jednej grubosci, narozniki proste, otwory, wymiary, opisy.

    python l2_rysunek.py <wynik_l2> [--gr-zewn 0.40] [--bez-wymiarow]
        -> rysunek.dxf (wszystkie kondygnacje obok siebie, jak rzut.dxf; metry, skala 1:1, warstwy),
           rysunek_k<nr>.png (podglad, budynek ustawiony scianami do osi kartki), rysunek.json (figury i liczby)

Wejscie: plan.json z l2_rzut.py (pomieszczenia, punkty scian, otwory, trasa). Zasady (Piotr, 28.11 i 3.12.2026):
  - sciany maja zazwyczaj katy proste; narozniki sa domkniete;
  - sciana ma jedna grubosc na calej dlugosci (grubosc widac w drzwiach - dalej jest taka sama);
  - otwory drzwiowe i ich oscieza nie wchodza do powierzchni pomieszczen;
  - krotki skosny odcinek przy otworze to otwarte skrzydlo drzwi.
Metoda ("od pomieszczen"):
  1. obrys kazdego pomieszczenia -> wielokat prostokatny w ukladzie scian (l2_gbxml.prostuj);
  2. kazda krawedz dosuwana do lica sciany: pierwszy gesty pas punktow scian liczac od wnetrza pomieszczenia;
  3. krawedzie tego samego lica (w roznych pomieszczeniach) dostaja jedna wspolrzedna;
  4. dwa lica naprzeciw siebie = sciana; sciany lezace na jednej osi dostaja jedna grubosc (mediana wazona dlugoscia);
  5. sciany = (pomieszczenia + przerwy miedzy nimi, powiekszone o grubosc scian zewnetrznych) - pomieszczenia;
  6. otwory: okna i drzwi z plan.json (promienie) oraz KAZDE przejscie trasy operatora przez sciane (tam na pewno
     jest otwor); szerokosc z przerwy w punktach sciany; skrzydlo drzwi, gdy widac je w punktach;
  7. wymiary w swietle pomieszczen, lancuchy wymiarowe na zewnatrz, opis: numer / nazwa, powierzchnia, wysokosc.
Grubosci scian zewnetrznych skaner z wnetrza nie widzi - podaje ja uzytkownik (--gr-zewn).
"""
import argparse, json, math, os, sys
import numpy as np
from shapely.geometry import Polygon, MultiPolygon, LineString, Point, box
from shapely.ops import unary_union
from shapely import affinity

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)

GR_MIN, GR_MAX = 0.06, 0.65          # grubosc sciany miedzy dwoma pomieszczeniami [m]
ZASIEG_LICA = (-0.12, 0.30)          # gdzie szukac lica wzgledem krawedzi obrysu: do wnetrza / na zewnatrz [m]
SZUM = 0.02                          # polowa grubosci pasa punktow jednego lica [m]


def _zasieg():
    """Zasieg szukania lica: L2_RYS_LICO = 'a,b' [m] (do wnetrza ujemne, na zewnatrz dodatnie)."""
    v = os.environ.get('L2_RYS_LICO', '')
    try:
        a, b = (float(x) for x in v.split(','))
        return (a, b)
    except Exception:
        return ZASIEG_LICA


# ----------------------------------------------------------------------------------------------- uklad scian
def obrot(P, kat):
    """Punkty (N x 2) obrocone o kat [rad]."""
    P = np.asarray(P, float).reshape(-1, 2)
    c, s = math.cos(kat), math.sin(kat)
    return P @ np.array([[c, -s], [s, c]]).T


class Pokoj:
    """Pomieszczenie jako wielokat prostokatny w ukladzie scian: krawedzie na przemian poziome ('H', stala y)
    i pionowe ('V', stala x), obieg przeciwny do wskazowek zegara."""

    def __init__(self, nr, dane, wiel):
        self.nr, self.dane, self.oryg = nr, dane, wiel
        self.E = None                                   # [ori, c, zwrot_na_zewnatrz]
        c = np.asarray(wiel.exterior.coords)[:-1]
        if not wiel.exterior.is_ccw:
            c = c[::-1]
        E = []
        n = len(c)
        for i in range(n):
            a, b = c[i], c[(i + 1) % n]; d = b - a
            if np.hypot(*d) < 1e-6:
                continue
            if abs(d[1]) < 0.02 * max(abs(d[0]), 1e-9) or abs(d[1]) < 0.005:
                E.append(['H', (a[1] + b[1]) / 2, -1.0 if d[0] > 0 else 1.0])
            elif abs(d[0]) < 0.02 * max(abs(d[1]), 1e-9) or abs(d[0]) < 0.005:
                E.append(['V', (a[0] + b[0]) / 2, 1.0 if d[1] > 0 else -1.0])
            else:
                return                                  # nieprostokatny - zostaje jak jest
        if len(E) >= 4 and len(E) % 2 == 0 and all(E[i][0] != E[(i + 1) % len(E)][0] for i in range(len(E))):
            self.E = E

    def wierzch(self, E=None):
        E = E or self.E
        P = []
        for i in range(len(E)):
            x, y = E[i], E[(i + 1) % len(E)]
            P.append((y[1], x[1]) if x[0] == 'H' else (x[1], y[1]))
        return np.asarray(P)

    def zakresy(self):
        """Dla kazdej krawedzi (a, b) wzdluz niej, a < b."""
        P = self.wierzch(); out = []
        for i, e in enumerate(self.E):
            p, q = P[i - 1], P[i]
            j = 0 if e[0] == 'H' else 1
            out.append((min(p[j], q[j]), max(p[j], q[j])))
        return out

    def wielokat(self):
        if self.E is None:
            return self.oryg
        g = Polygon(self.wierzch())
        if not g.is_valid:
            g = g.buffer(0)
        if g.geom_type == 'MultiPolygon':
            g = max(g.geoms, key=lambda q: q.area)
        return g


def prostuj_luzno(w, minb=0.30):
    """Obrys (juz w ukladzie scian), ktorego l2_gbxml.prostuj nie przyjal (poszarpany meblami): kazda krawedz
    uproszczonego obrysu staje sie pozioma albo pionowa, sasiednie tej samej orientacji lacza sie (srednia wazona
    dlugoscia), najkrotsze uskoki ponizej minb znikaja. Bez kontroli podobienstwa - reszte robi bez_uskokow."""
    u = w.simplify(0.06)
    if u.geom_type != 'Polygon':
        return None
    c = np.asarray(u.exterior.coords)[:-1]
    if not u.exterior.is_ccw:
        c = c[::-1]
    E = []
    for i in range(len(c)):
        a, b = c[i], c[(i + 1) % len(c)]; d = b - a
        if np.hypot(*d) < 1e-6:
            continue
        if abs(d[0]) >= abs(d[1]):
            E.append(['H', (a[1] + b[1]) / 2, d[0]])
        else:
            E.append(['V', (a[0] + b[0]) / 2, d[1]])

    def sklej(E):
        zm = True
        while zm and len(E) > 4:
            zm = False
            for i in range(len(E)):
                j = (i + 1) % len(E)
                x, y = E[i], E[j]
                if x[0] == y[0]:
                    wx, wy = abs(x[2]) + 1e-6, abs(y[2]) + 1e-6
                    x[1] = (x[1] * wx + y[1] * wy) / (wx + wy); x[2] = x[2] + y[2]
                    if abs(x[2]) < 1e-6:
                        x[2] = 1e-3
                    del E[j]; zm = True; break
        return E

    def wierzch(E):
        P = []
        for i in range(len(E)):
            x, y = E[i], E[(i + 1) % len(E)]
            P.append((y[1], x[1]) if x[0] == 'H' else (x[1], y[1]))
        return np.asarray(P)
    E = sklej(E)
    for _ in range(600):
        if len(E) <= 4:
            break
        P = wierzch(E); m = len(E)
        dl = np.array([np.hypot(*(P[i] - P[i - 1])) for i in range(m)])
        i = int(np.argmin(dl))
        if dl[i] >= minb:
            break
        a_, b_ = E[i - 1], E[(i + 1) % m]
        wa, wb = max(dl[i - 1], 1e-3), max(dl[(i + 1) % m], 1e-3)
        a_[1] = (a_[1] * wa + b_[1] * wb) / (wa + wb)
        for q in sorted([i, (i + 1) % m], reverse=True):
            del E[q]
        E = sklej(E)
    if len(E) < 4 or len(E) % 2:
        return None
    g = Polygon(wierzch(E))
    if not g.is_valid:
        g = g.buffer(0)
        if g.geom_type == 'MultiPolygon':
            g = max(g.geoms, key=lambda q: q.area)
    if g.is_empty or g.geom_type != 'Polygon' or not 0.6 < g.area / w.area < 1.5:
        return None
    return g


def lico(W, ori, c, a, b, zw, log=None, zasieg=None):
    """Polozenie lica sciany przy krawedzi (ori, c) na odcinku a..b: pierwszy gesty pas punktow scian W liczac
    od wnetrza pomieszczenia (zw = zwrot na zewnatrz). Zwraca (wspolrzedna, pewnosc 0..1) albo (None, 0)."""
    L = b - a
    if L < 0.25 or not len(W):
        return None, 0.0
    ZASIEG_LICA = zasieg or _zasieg()
    if ZASIEG_LICA[1] <= ZASIEG_LICA[0]:
        return None, 0.0
    j, i = (0, 1) if ori == 'H' else (1, 0)
    m = (W[:, j] > a + 0.04) & (W[:, j] < b - 0.04)
    s = (W[m, i] - c) * zw
    s = s[(s > ZASIEG_LICA[0] - 0.05) & (s < ZASIEG_LICA[1] + 0.05)]
    if len(s) < 6:
        return None, 0.0
    kr = 0.01
    h, br = np.histogram(s, bins=np.arange(ZASIEG_LICA[0] - 0.05, ZASIEG_LICA[1] + 0.05 + kr, kr))
    h = np.convolve(h, [1, 2, 3, 2, 1], 'same') / 9.0
    # pelne lico: punkty co 2 cm (co drugi) wzdluz sciany, pas ~4-6 cm -> ok. 5-8 punktow na 1 cm pasa i metr dlugosci
    prog = max(0.30 * h.max(), 1.2 * L)
    nad = np.nonzero(h >= prog)[0]
    if not len(nad):
        return None, 0.0
    k0_ = k = nad[0]
    while k + 1 < len(h) and h[k + 1] > h[k] and k - k0_ < 8:      # szczyt pierwszego pasa = powierzchnia sciany
        k += 1
    # pokrycie dlugosci krawedzi punktami tego pasa (lico z dziurami na otwory nadal jest licem)
    s0 = br[k] + kr / 2
    wz = W[m, j][((W[m, i] - c) * zw > s0 - 0.05) & ((W[m, i] - c) * zw < s0 + 0.05)]
    pokr = len(np.unique(np.floor((wz - a) / 0.10))) / max(1.0, L / 0.10)
    if pokr < 0.25:
        return None, 0.0
    return c + zw * s0, float(min(1.0, pokr))


def lico_linie(SL, ori, c, a, b, zw, zasieg=(-0.10, 0.20)):
    """Lico z LINII SCIAN rzutu (odcinki SL w ukladzie scian: [ori, wsp, a, b]) zamiast z histogramu punktow:
    linie rownolegle do krawedzi, w zasiegu od niej, pokrywajace co najmniej 30 % jej dlugosci (lacznie); wybierana
    wspolrzedna o najwiekszym pokryciu, przy remisie blizsza wnetrza. Zwraca (wspolrzedna, pewnosc) albo (None, 0)."""
    L = b - a
    if L < 0.25:
        return None, 0.0
    try:
        zasieg = tuple(float(x) for x in os.environ['L2_RYS_LINIE_ZAS'].split(','))
    except Exception:
        pass
    K = []
    for o_, c_, a_, b_ in SL:
        if o_ != ori:
            continue
        s_ = (c_ - c) * zw
        if zasieg[0] <= s_ <= zasieg[1]:
            n_ = min(b, b_) - max(a, a_)
            if n_ > 0.05:
                K.append((s_, n_))
    if not K:
        return None, 0.0
    K.sort()
    best = None
    for s0, _ in K:                                      # grupa linii w pasie 4 cm od s0
        g = [(s_, n_) for s_, n_ in K if s0 - 1e-9 <= s_ <= s0 + 0.04]
        n = sum(n_ for _, n_ in g)
        if best is None or n > best[0] * 1.25:           # dalsza grupa musi pokrywac wyraznie wiecej niz blizsza wnetrza
            best = (n, sum(s_ * n_ for s_, n_ in g) / n)
    if best[0] < 0.30 * L:
        return None, 0.0
    return c + zw * best[1], float(min(1.0, best[0] / L))


def linie_w_ukladzie(S, kat, tol=math.radians(8)):
    """Polilinie scian planu -> odcinki osiowe [ori, wsp, a, b] w ukladzie obroconym o -kat."""
    out = []
    for q in S:
        q = obrot(q, -kat)
        for p0, p1 in zip(q[:-1], q[1:]):
            d = p1 - p0; L = float(np.hypot(*d))
            if L < 0.10:
                continue
            k = math.atan2(d[1], d[0]) % math.pi
            if min(k, math.pi - k) < tol:
                out.append(('H', float((p0[1] + p1[1]) / 2), float(min(p0[0], p1[0])), float(max(p0[0], p1[0]))))
            elif abs(k - math.pi / 2) < tol:
                out.append(('V', float((p0[0] + p1[0]) / 2), float(min(p0[1], p1[1])), float(max(p0[1], p1[1]))))
    return out


def grubosc_pkt(W, ori, os_, a, b, zasieg=0.30, prog=0.30):
    """Grubosc sciany z rozkladu punktow scian w poprzek (dwa lica skanowane z dwoch stron daja dwa pasy): szerokosc
    ciaglego obszaru wokol osi, gdzie wygladzona gestosc >= prog * maksimum, pomniejszona o szum lica (2 x 1,5 cm).
    Zwraca (srodek, grubosc) albo (None, None)."""
    if not len(W) or b - a < 0.3:
        return None, None
    j, i = (0, 1) if ori == 'H' else (1, 0)
    s = W[(W[:, j] > a) & (W[:, j] < b), i] - os_
    s = s[np.abs(s) < zasieg]
    if len(s) < 30:
        return None, None
    kr = 0.01
    h, br = np.histogram(s, bins=np.arange(-zasieg, zasieg + kr, kr))
    h = np.convolve(h, [1, 2, 1], 'same') / 4.0
    k0 = int(np.argmin(np.abs(br[:-1] + kr / 2)))
    lo_, hi_ = max(0, k0 - 6), min(len(h), k0 + 7)
    k = lo_ + int(np.argmax(h[lo_:hi_]))                  # szczyt w poblizu osi (+-6 cm)
    pr = prog * h[max(0, k - 12):k + 13].max()
    if h[k] < pr:
        return None, None
    l = r = k
    while l > 0 and h[l - 1] >= pr:
        l -= 1
    while r + 1 < len(h) and h[r + 1] >= pr:
        r += 1
    t = (r - l + 1) * kr - 0.03
    return float(br[l] + (r - l + 1) * kr / 2 + os_), float(t)


def grubosc_2szczyty(W, ori, os_, a, b, zasieg=0.22):
    """8.12.2026: grubosc cienkiej scianki z DWOCH szczytow rozkladu punktow w poprzek (kazde lico skanowane ze swojej
    strony daje osobny pas): dwa najwyzsze lokalne maksima w odleglosci 5-30 cm, dolina miedzy nimi < 60 % nizszego,
    nizszy >= 35 % wyzszego. Zwraca (srodek, grubosc) albo (None, None)."""
    if not len(W) or b - a < 0.3:
        return None, None
    j, i = (0, 1) if ori == 'H' else (1, 0)
    s = W[(W[:, j] > a) & (W[:, j] < b), i] - os_
    s = s[np.abs(s) < zasieg]
    if len(s) < 40:
        return None, None
    kr = 0.01
    h, br = np.histogram(s, bins=np.arange(-zasieg, zasieg + kr, kr))
    h = np.convolve(h, [1, 2, 3, 2, 1], 'same') / 9.0
    mx = [k for k in range(1, len(h) - 1) if h[k] >= h[k - 1] and h[k] > h[k + 1] and h[k] > 0.15 * h.max()]
    best = None
    for x in range(len(mx)):
        for y in range(x + 1, len(mx)):
            k1, k2 = mx[x], mx[y]; d = (k2 - k1) * kr
            if not 0.05 <= d <= 0.30:
                continue
            lo_ = min(h[k1], h[k2])
            if lo_ < 0.35 * max(h[k1], h[k2]) or h[k1:k2 + 1].min() > 0.6 * lo_:
                continue
            sr = (br[k1] + br[k2]) / 2 + kr / 2
            if abs(sr) > 0.08:                                   # para musi obejmowac os sciany
                continue
            w_ = h[k1] + h[k2]
            if best is None or w_ > best[0]:
                best = (w_, sr + os_, d)
    return (best[1], best[2]) if best else (None, None)


def bez_uskokow(p, W, maks=1.0, maks_pewny=0.30):
    """Uskoki obrysu bez pokrycia w punktach scian (meble, braki w chmurze) znikaja: krawedz krotsza niz `maks`,
    przy ktorej nie ma lica, jest usuwana, a jej dwie sasiadki (rownolegle do siebie) lacza sie w jedna - w polozeniu
    tej, ktora ma lepsze pokrycie. Krawedzie z licem zostaja, chyba ze sa krotsze niz `maks_pewny`."""
    for _ in range(200):
        if p.E is None or len(p.E) <= 4:
            return
        Z = p.zakresy()
        oc = [lico(W, e[0], e[1], a, b, e[2]) for (a, b), e in zip(Z, p.E)]
        dl = np.array([b - a for a, b in Z])
        kand = [i for i in range(len(p.E)) if (oc[i][1] == 0 and dl[i] < maks) or dl[i] < maks_pewny]
        if not kand:
            return
        i = min(kand, key=lambda q: dl[q])
        n = len(p.E); l, r = (i - 1) % n, (i + 1) % n
        wl, wr = dl[l] * (0.15 + oc[l][1]), dl[r] * (0.15 + oc[r][1])
        nowe = [list(e) for e in p.E]
        if p.E[l][2] != p.E[r][2]:                      # wystep waski jak sciana (zwroty przeciwne): znika razem z sasiadka
            if len(p.E) <= 6:
                return
            kr = l if dl[l] <= dl[r] else r
            dalej = (kr - 1) % n if kr == l else (kr + 1) % n
            usun = sorted({i, kr, }, reverse=True)
            # po usunieciu i oraz krotszej sasiadki zostaja dwie krawedzie tej samej orientacji co i -> sklej
            for q in usun:
                del nowe[q]
            nowe = _sklej(nowe)
        else:
            nowe[l][1] = p.E[l][1] if wl >= wr else p.E[r][1]
            for q in sorted([i, r], reverse=True):
                del nowe[q]
            nowe = _sklej(nowe)
        if nowe is None or len(nowe) < 4:
            return
        g = Polygon(p.wierzch(nowe))
        if not g.is_valid or g.area < 0.7 * p.oryg.area or g.area > 1.35 * p.oryg.area:
            return
        p.E = nowe


def _sklej(E):
    """Sasiednie krawedzie tej samej orientacji -> jedna (zostaje pierwsza). None, gdy uklad sie nie domyka."""
    zm = True
    while zm and len(E) > 4:
        zm = False
        for i in range(len(E)):
            j = (i + 1) % len(E)
            if E[i][0] == E[j][0]:
                del E[j]; zm = True; break
    if len(E) % 2 or any(E[i][0] == E[(i + 1) % len(E)][0] for i in range(len(E))):
        return None
    return E


def dosun(pokoje, W, log=print, SL=None):
    """Kroki 2-4: lica, wspolne wspolrzedne, jedna grubosc sciany. Zmienia p.E na miejscu."""
    kraw = []                                           # [pokoj, indeks, ori, c, a, b, zw, pewnosc]
    n0 = sum(len(p.E) for p in pokoje if p.E is not None)
    for p in pokoje:
        bez_uskokow(p, W)
    log(f'  uskoki bez pokrycia w punktach scian: krawedzi {n0} -> {sum(len(p.E) for p in pokoje if p.E is not None)}')
    for p in pokoje:
        if p.E is None:
            continue
        for i, ((a, b), e) in enumerate(zip(p.zakresy(), p.E)):
            c, pw = (None, 0.0)
            if SL and os.environ.get('L2_RYS_LINIE', '1') == '1':      # najpierw linie scian rzutu, potem punkty
                c, pw = lico_linie(SL, e[0], e[1], a, b, e[2])
                if c is not None and os.environ.get('L2_RYS_LINIE_PKT', '0') == '1':
                    # linia sciany cienkiej scianki bywa jedna na oba lica (srodek) - dokladne lico: pierwszy pas punktow
                    # od strony wnetrza tuz przy tej linii
                    try:
                        zz = tuple(float(x) for x in os.environ['L2_RYS_LINIE_PKT_ZAS'].split(','))
                    except Exception:
                        zz = (-0.10, 0.05)
                    c2, pw2 = lico(W, e[0], c, a, b, e[2], zasieg=zz)
                    if c2 is not None:
                        c, pw = c2, max(pw, pw2)
            if c is None:
                c, pw = lico(W, e[0], e[1], a, b, e[2])
            kraw.append([p, i, e[0], e[1] if c is None else c, a, b, e[2], pw])
    n_lic = sum(1 for k in kraw if k[7] > 0)
    # 3. to samo lico -> jedna wspolrzedna: ta sama orientacja i zwrot, roznica do 5 cm, odstep wzdluz do 1,5 m
    TOL_L = float(os.environ.get('L2_RYS_TOL', '0.05')); ODST_L = float(os.environ.get('L2_RYS_ODST', '1.5'))
    for ori in 'HV':
        for zw in (-1.0, 1.0):
            G = sorted([k for k in kraw if k[2] == ori and k[6] == zw], key=lambda k: k[3])
            uzyte = [False] * len(G)
            for i, k in enumerate(G):
                if uzyte[i]:
                    continue
                grupa = [k]; uzyte[i] = True
                for j in range(i + 1, len(G)):
                    q = G[j]
                    if q[3] - k[3] > TOL_L:
                        break
                    if not uzyte[j] and any(min(q[5], g[5]) - max(q[4], g[4]) > -ODST_L for g in grupa):
                        grupa.append(q); uzyte[j] = True
                if len(grupa) > 1:
                    w = np.array([(g[5] - g[4]) * (0.2 + g[7]) for g in grupa])
                    c = float(np.sum(w * np.array([g[3] for g in grupa])) / w.sum())
                    for g in grupa:
                        g[3] = c
    # 4. sciany: dwa lica naprzeciw siebie
    pary = []                                           # [ori, k1 (zw +1, mniejsza wsp.), k2 (zw -1), a, b]
    for ori in 'HV':
        A = [k for k in kraw if k[2] == ori and k[6] > 0]
        B = [k for k in kraw if k[2] == ori and k[6] < 0]
        for k1 in A:
            for k2 in B:
                if k1[0] is k2[0]:
                    continue
                t = k2[3] - k1[3]
                a, b = max(k1[4], k2[4]), min(k1[5], k2[5])
                if -0.10 <= t <= GR_MAX and b - a > 0.30:
                    pary.append([ori, k1, k2, a, b])
    # sciany na jednej osi (do 8 cm, odstep wzdluz do 2 m) -> jedna os i jedna grubosc
    grub = []
    for ori in 'HV':
        G = sorted([q for q in pary if q[0] == ori], key=lambda q: (q[1][3] + q[2][3]) / 2)
        uzyte = [False] * len(G)
        for i, q in enumerate(G):
            if uzyte[i]:
                continue
            os0 = (q[1][3] + q[2][3]) / 2
            grupa = [q]; uzyte[i] = True
            for j in range(i + 1, len(G)):
                r = G[j]
                if (r[1][3] + r[2][3]) / 2 - os0 > 0.08:
                    break
                if not uzyte[j] and any(min(r[4], g[4]) - max(r[3], g[3]) > -2.0 for g in grupa):
                    grupa.append(r); uzyte[j] = True
            dl = np.array([g[4] - g[3] for g in grupa])
            # pewne pary (oba lica znalezione w punktach) decyduja; gdy ich nie ma - wszystkie
            pw = np.array([min(g[1][7], g[2][7]) for g in grupa])
            w = dl * (0.05 + pw)
            tt = np.array([g[2][3] - g[1][3] for g in grupa]); oo = np.array([(g[2][3] + g[1][3]) / 2 for g in grupa])
            kol = np.argsort(tt); cs = np.cumsum(w[kol]); t = float(tt[kol][np.searchsorted(cs, cs[-1] / 2)])
            t = round(min(max(t, GR_MIN), GR_MAX), 2)
            os_ = float(np.sum(w * oo) / w.sum())
            tryb = os.environ.get('L2_RYS_GRUB', 'pewne')
            if os.environ.get('L2_RYS_GRUB_PKT', '1') == '1' and W is not None and t < float(os.environ.get('L2_RYS_CIENKA', '0.10')):
                # lica z linii scian: cienka scianka ma czesto jedna linie na oba lica -> grubosc z punktow w poprzek
                a_g, b_g = min(g[3] for g in grupa), max(g[4] for g in grupa)
                sr_, t_p = (None, None)
                if os.environ.get('L2_RYS_2SZCZYTY', '0') == '1':
                    sr_, t_p = grubosc_2szczyty(W, ori, os_, a_g, b_g)
                if t_p is None:
                    sr_, t_p = grubosc_pkt(W, ori, os_, a_g, b_g)
                if t_p is not None and t < t_p <= 0.30 and t_p >= GR_MIN:
                    t = round(t_p, 2); os_ = sr_
                    for g in grupa:
                        g[1][3] = os_ - t / 2; g[2][3] = os_ + t / 2
                    grub.append({'ori': ori, 'os': round(os_, 3), 'gr': t, 'a': round(float(a_g), 2), 'b': round(float(b_g), 2), 'pewna': True, 'zrodlo': 'punkty'})
                    continue
            for g in grupa:
                if tryb == 'nie':                                   # lica zostaja tam, gdzie sa (grubosc tylko do raportu)
                    continue
                if tryb == 'pewne' and min(g[1][7], g[2][7]) > 0.5 and abs((g[2][3] - g[1][3]) - t) < 0.06:
                    continue                                        # oba lica dobrze pomierzone i grubosc zgodna - nie ruszamy
                if tryb == 'pewne' and abs(g[1][7] - g[2][7]) > 0.3:
                    # jedno lico pewne: ono zostaje, drugie z odsuniecia o grubosc (rada z konsultacji 7.12.2026)
                    if g[1][7] > g[2][7]:
                        g[2][3] = g[1][3] + t
                    else:
                        g[1][3] = g[2][3] - t
                    continue
                g[1][3] = os_ - t / 2; g[2][3] = os_ + t / 2
            grub.append({'ori': ori, 'os': round(os_, 3), 'gr': t, 'a': round(float(min(g[3] for g in grupa)), 2),
                         'b': round(float(max(g[4] for g in grupa)), 2), 'pewna': bool(pw.max() > 0)})
    # 8.12.2026: elewacja = jedno lico. Krawedzie bez sciany naprzeciw (zewnetrzne), ta sama orientacja i zwrot, rozrzut
    # do L2_RYS_ELEW m -> wspolna wspolrzedna (mediana wazona dlugoscia). 0 = wylaczone.
    tol_e = float(os.environ.get('L2_RYS_ELEW', '0.10'))
    if tol_e > 0:
        w_parze = {id(q[1]) for q in pary} | {id(q[2]) for q in pary}
        for ori in 'HV':
            for zw in (-1.0, 1.0):
                G = sorted([k for k in kraw if k[2] == ori and k[6] == zw and id(k) not in w_parze and k[5] - k[4] > 0.5], key=lambda k: k[3])
                i = 0
                while i < len(G):
                    j = i
                    while j + 1 < len(G) and G[j + 1][3] - G[i][3] <= tol_e:
                        j += 1
                    if j > i:
                        cc = np.array([g[3] for g in G[i:j + 1]]); ww = np.array([g[5] - g[4] for g in G[i:j + 1]])
                        kol = np.argsort(cc); cs = np.cumsum(ww[kol]); c = float(cc[kol][np.searchsorted(cs, cs[-1] / 2)])
                        for g in G[i:j + 1]:
                            g[3] = c
                    i = j + 1
    # zapis do pomieszczen; pomieszczenie, ktore po zmianach sie zepsulo, wraca do obrysu wyjsciowego
    stare = {id(p): [list(e) for e in p.E] for p in pokoje if p.E is not None}
    for k in kraw:
        k[0].E[k[1]][1] = k[3]
    cof = 0
    for p in pokoje:
        if p.E is None:
            continue
        g = Polygon(p.wierzch())
        if (not g.is_valid) or g.area < 0.6 * p.oryg.area or g.area > 1.5 * p.oryg.area:
            p.E = stare[id(p)]; cof += 1
    log(f'  lica: {n_lic} z {len(kraw)} krawedzi dosunietych do punktow scian; scian miedzy pomieszczeniami: {len(grub)}'
        + (f'; {cof} pomieszczen bez zmian (dosuniecie psulo obrys)' if cof else ''))
    return grub


def skosy_proste(sk, kat, wiel, min_udzial=0.6, maks_rozrzut=0.25):
    """7.12.2026: izolinie wysokosci 1,40 / 2,20 m pod skosem jako PROSTE (jak u kreslarza). Kontur z mapy sufitu jest
    poszarpany (meble, szum); w pomieszczeniu prostokatnym izolinia biegnie rownolegle do scianki kolankowej, wiec
    w kazdym pomieszczeniu: fragment konturu biegnacy wzdluz jednej osi przez >= min_udzial szerokosci pokoju ->
    odcinek na medianie wspolrzednej poprzecznej, od sciany do sciany. Reszta konturow (lukarny, wykusze) bez zmian.
    Zwraca {'linie': [(prog, a, b)], 'reszta': [polilinie], 'pom': {indeks pokoju: {prog: odleglosc izolinii od blizszej
    sciany rownoleglej [m]}}} w ukladzie scian."""
    if not sk:
        return None
    linie, reszta, pom = [], [], {}
    for prog, kont in sk.items():
        for c in kont:
            c = obrot(c, -kat)
            if len(c) < 2:
                continue
            ls = LineString(c); uzyte = []
            for n, g in enumerate(wiel):
                try:
                    cz = ls.intersection(g.buffer(-0.03))
                except Exception:
                    continue
                for q in ([cz] if cz.geom_type == 'LineString' else list(getattr(cz, 'geoms', []))):
                    if q.geom_type != 'LineString' or q.length < 0.5:
                        continue
                    xy = np.asarray(q.coords); x0, y0, x1, y1 = g.bounds
                    # gesto probkowany fragment
                    t = np.linspace(0, q.length, max(8, int(q.length / 0.05)))
                    xy = np.array([q.interpolate(v).coords[0] for v in t])
                    for os_, lo, hi, plo, phi in ((0, x0, x1, y0, y1), (1, y0, y1, x0, x1)):
                        wzdl, poprz = xy[:, os_], xy[:, 1 - os_]
                        med = float(np.median(poprz)); m = np.abs(poprz - med) < maks_rozrzut
                        pokr = len(np.unique(np.floor((wzdl[m] - lo) / 0.10))) * 0.10 / max(hi - lo, 0.1)
                        if pokr >= min_udzial:
                            # odcinek na cala szerokosc pokoju na wysokosci med (przyciety do pokoju)
                            a_ = [lo - 1, med] if os_ == 0 else [med, lo - 1]; b_ = [hi + 1, med] if os_ == 0 else [med, hi + 1]
                            sg = LineString([a_, b_]).intersection(g)
                            for h_ in ([sg] if sg.geom_type == 'LineString' else list(getattr(sg, 'geoms', []))):
                                if h_.geom_type == 'LineString' and h_.length > 0.3:
                                    cc = np.asarray(h_.coords); linie.append((prog, cc[0], cc[-1]))
                            pom.setdefault(n, {}).setdefault(str(prog), []).append(
                                {'os': os_, 'wsp': round(med, 3), 'strona': -1 if med - plo < phi - med else 1,
                                 'od_sciany': round(min(med - plo, phi - med), 3)})
                            uzyte.append(q); break
            rest = ls
            for q in uzyte:
                rest = rest.difference(q.buffer(0.02))
            for q in ([rest] if rest.geom_type == 'LineString' else list(getattr(rest, 'geoms', []))):
                if q.geom_type == 'LineString' and q.length > 0.4:
                    reszta.append(np.asarray(q.coords))
    # skosy jednej kondygnacji biegna w jednym kierunku (kalenica): linie w poprzek tego kierunku to meble / szum
    dl = [0.0, 0.0]
    for _, a_, b_ in linie:
        d_ = np.abs(np.asarray(b_) - np.asarray(a_)); dl[0 if d_[0] >= d_[1] else 1] += float(d_.max())
    gl = 0 if dl[0] >= dl[1] else 1
    if min(dl) > 0:
        linie = [(pr, a_, b_) for pr, a_, b_ in linie if (0 if abs(b_[0] - a_[0]) >= abs(b_[1] - a_[1]) else 1) == gl]
        for n in list(pom):
            pom[n] = {pr: [l for l in v if l['os'] == gl] for pr, v in pom[n].items()}
            pom[n] = {pr: v for pr, v in pom[n].items() if v}
            if not pom[n]:
                del pom[n]
    # w pomieszczeniach, ktore maja juz prosta izolinie, poszarpane resztki konturow (meble pod skosem) znikaja
    if pom:
        zaj = unary_union([wiel[n].buffer(0.05) for n in pom])
        r2 = []
        for c in reszta:
            q = LineString(c).difference(zaj)
            for h_ in ([q] if q.geom_type == 'LineString' else list(getattr(q, 'geoms', []))):
                if h_.geom_type == 'LineString' and h_.length > 0.4:
                    r2.append(np.asarray(h_.coords))
        reszta = r2
    return {'linie': linie, 'reszta': reszta, 'pom': pom}


def pow_uzytkowa(g, linie_pom):
    """Powierzchnia uzytkowa pomieszczenia pod skosem z prostych izolinii (PN-ISO 9836:1997: >= 2,20 m 100 %,
    1,40-2,20 m 50 %, < 1,40 m 0 %). linie_pom = wynik skosy_proste()['pom'][n]. Zwraca (Pu, pow < 1,40, pow 1,40-2,20)."""
    x0, y0, x1, y1 = g.bounds; D = 1e3
    def poza(l):                                         # czesc pokoju od izolinii w strone scianki kolankowej
        if l['os'] == 0:
            return box(x0 - D, l['wsp'] - D, x1 + D, l['wsp']) if l['strona'] < 0 else box(x0 - D, l['wsp'], x1 + D, l['wsp'] + D)
        return box(l['wsp'] - D, y0 - D, l['wsp'], y1 + D) if l['strona'] < 0 else box(l['wsp'], y0 - D, l['wsp'] + D, y1 + D)
    n14 = unary_union([poza(l) for l in linie_pom.get('1.4', [])]) if linie_pom.get('1.4') else None
    n22 = unary_union([poza(l) for l in linie_pom.get('2.2', [])]) if linie_pom.get('2.2') else None
    a14 = g.intersection(n14).area if n14 is not None else 0.0
    a22 = g.intersection(n22).area if n22 is not None else a14
    a22 = max(a22, a14)
    return g.area - a14 - 0.5 * (a22 - a14), a14, a22 - a14


# ----------------------------------------------------------------------------------------------- sciany i otwory
def czesci(g):
    if g.is_empty:
        return []
    if g.geom_type == 'Polygon':
        return [g]
    return [q for q in getattr(g, 'geoms', []) if q.geom_type == 'Polygon' and q.area > 1e-6]


def mury(wiel, gr_zewn, szpara=0.35):
    """Krok 5: figura scian. Pomieszczenia sklejone przez przerwy do 2 x szpara (sciany dzialowe), powiekszone
    o grubosc scian zewnetrznych; od tego odjete pomieszczenia. Dziury (nieobjete skanem) zostaja puste."""
    J = dict(join_style=2, mitre_limit=5.0)
    u = unary_union([w.buffer(szpara, **J) for w in wiel]).buffer(-szpara, **J)
    u = unary_union([u] + list(wiel))
    zewn = u.buffer(gr_zewn, **J)
    # male dziury w srodku (szachty, kominy, szpary do 1 m2) = mur
    zewn = unary_union([Polygon(q.exterior, [r for r in q.interiors if Polygon(r).area > 1.0]) for q in czesci(zewn)])
    m = zewn.difference(unary_union(wiel))
    return m, zewn


def grubosc_w(m, pt, ori, zasieg=0.9):
    """Przedzial muru na prostej prostopadlej do sciany przez punkt pt (ori = orientacja sciany). (c0, c1) lub None."""
    if ori == 'H':
        l = LineString([(pt[0], pt[1] - zasieg), (pt[0], pt[1] + zasieg)]); j = 1
    else:
        l = LineString([(pt[0] - zasieg, pt[1]), (pt[0] + zasieg, pt[1])]); j = 0
    x = m.intersection(l)
    best = None
    for s in ([x] if x.geom_type == 'LineString' else getattr(x, 'geoms', [])):
        if s.geom_type != 'LineString' or s.is_empty:
            continue
        c = np.asarray(s.coords)[:, j]; c0, c1 = c.min(), c.max()
        d = 0.0 if c0 - 0.03 <= pt[j] <= c1 + 0.03 else min(abs(pt[j] - c0), abs(pt[j] - c1))
        if best is None or d < best[0]:
            best = (d, c0, c1)
    if best is None or best[0] > 0.45:
        return None
    return best[1], best[2]


def przerwa(W, ori, c0, c1, p, min_szer=0.6, max_szer=2.4, domysl=0.85):
    """Szerokosc przerwy w punktach sciany (pas c0..c1) wokol polozenia p wzdluz sciany -> (a, b)."""
    j, i = (0, 1) if ori == 'H' else (1, 0)
    m = (W[:, i] > c0 - 0.05) & (W[:, i] < c1 + 0.05) & (np.abs(W[:, j] - p) < max_szer)
    kr = 0.04
    h, br = np.histogram(W[m, j], bins=np.arange(p - max_szer, p + max_szer + kr, kr))
    pelne = h >= 2
    k = int(np.searchsorted(br, p)) - 1
    l = k
    while l > 0 and not pelne[l - 1]:
        l -= 1
    r = k
    while r < len(pelne) - 1 and not pelne[r + 1]:
        r += 1
    a, b = br[l], br[r + 1]
    if pelne[k] or b - a < min_szer or b - a > max_szer - 0.1:
        return p - domysl / 2, p + domysl / 2, False
    return float(a), float(b), True


def skrzydlo(W, m_mur, a, b, c0, c1, ori):
    """Otwarte skrzydlo drzwi: pas punktow odchodzacy od jednego z oscierzy na dlugosc ok. szerokosci otworu.
    Zwraca (zawias xy, koniec xy) albo None."""
    szer = b - a
    j, i = (0, 1) if ori == 'H' else (1, 0)
    best = None
    if not 0.6 <= szer <= 1.25:
        return None
    import shapely
    sr = np.zeros(2); sr[j] = (a + b) / 2; sr[i] = (c0 + c1) / 2
    W = W[np.hypot(*(W - sr).T) < szer + 0.5]
    if len(W):
        W = W[~shapely.contains_xy(m_mur.buffer(0.07, join_style=2), W[:, 0], W[:, 1])]
    if len(W) < 10:
        return None
    os_sc = 0.0 if ori == 'H' else 90.0
    for zaw_wz in (a, b):
        for cc in (c0, c1):
            z = np.zeros(2); z[j] = zaw_wz; z[i] = cc
            d = W - z; r = np.hypot(d[:, 0], d[:, 1])
            mm = (r > 0.15) & (r < szer + 0.08)
            # bez punktow samej sciany
            mm &= ~((W[:, i] > c0 - 0.05) & (W[:, i] < c1 + 0.05))
            if mm.sum() < 8:
                continue
            kat = np.degrees(np.arctan2(d[mm, 1], d[mm, 0])); rr = r[mm]
            h, br = np.histogram(kat, bins=np.arange(-180, 181, 6))
            k = int(np.argmax(h)); k0 = br[k] + 3
            w = np.abs((kat - k0 + 180) % 360 - 180) < 6
            zasieg = len(np.unique(np.floor(rr[w] / 0.08))) / max(1.0, (szer - 0.15) / 0.08)
            od_sc = abs((k0 - os_sc + 90) % 180 - 90)   # skrzydlo w plaszczyznie sciany = zamkniete drzwi, nie rysujemy
            if zasieg > 0.75 and od_sc > 15 and w.sum() >= 14 and w.sum() > 0.5 * mm.sum() and (best is None or w.sum() > best[0]):
                kk = math.radians(float(np.median(kat[w])))
                best = (int(w.sum()), z.copy(), z + szer * np.array([math.cos(kk), math.sin(kk)]))
    return None if best is None else (best[1], best[2])


def otwory_kondygnacji(k, kat, W, m, zewn, trasa, log=print):
    """Krok 6. Zwraca liste otworow w ukladzie scian: {typ, ori, a, b, c0, c1, zrodlo, skrzydlo?, parapet?, wys?}."""
    out = []

    def dodaj(typ, ori, a, b, c0, c1, zrodlo, **kw):
        for o in out:                                   # ten sam otwor z dwoch zrodel
            if o['ori'] == ori and abs((o['c0'] + o['c1']) / 2 - (c0 + c1) / 2) < 0.3 and min(o['b'], b) - max(o['a'], a) > -0.15:
                if typ == 'okno' and o['typ'] != 'okno':
                    return
                if o['zrodlo'] == 'trasa' and zrodlo != 'trasa':
                    o.update(kw)
                return
        out.append(dict(typ=typ, ori=ori, a=float(a), b=float(b), c0=float(c0), c1=float(c1), zrodlo=zrodlo, **kw))

    # a) przejscia trasy przez mur - tu na pewno jest otwor
    if trasa is not None and len(trasa) > 1:
        T = obrot(trasa, -kat)
        tl = LineString(T)
        x = tl.intersection(m)
        for s in ([x] if x.geom_type == 'LineString' else getattr(x, 'geoms', [])):
            if s.geom_type != 'LineString' or s.length < 0.03 or s.length > 1.2:
                continue
            c = np.asarray(s.coords); pt = (c[0] + c[-1]) / 2; d = c[-1] - c[0]
            ori = 'H' if abs(d[1]) >= abs(d[0]) else 'V'          # idzie w poprzek sciany
            g = grubosc_w(m, pt, ori)
            if g is None or g[1] - g[0] > GR_MAX + 0.15:
                ori2 = 'V' if ori == 'H' else 'H'
                g2 = grubosc_w(m, pt, ori2)
                if g2 is None or g2[1] - g2[0] > GR_MAX + 0.15:
                    continue
                ori, g = ori2, g2
            p = pt[0] if ori == 'H' else pt[1]
            a, b, pewna = przerwa(W, ori, g[0], g[1], p)
            zew = not zewn.buffer(-0.02).contains(Point(*((pt[0], g[0] - 0.05) if ori == 'H' else (g[0] - 0.05, pt[1])))) or \
                not zewn.buffer(-0.02).contains(Point(*((pt[0], g[1] + 0.05) if ori == 'H' else (g[1] + 0.05, pt[1]))))
            dodaj('drzwi', ori, a, b, g[0], g[1], 'trasa', szer_pewna=bool(pewna), zewn=bool(zew))
    # b) okna i drzwi z promieni (plan.json)
    for o in k.get('otwory', []):
        if 'x0' not in o:
            continue
        q = obrot([[o['x0'], o['y0']], [o['x1'], o['y1']]], -kat)
        d = q[1] - q[0]
        ori = 'H' if abs(d[0]) >= abs(d[1]) else 'V'
        pt = (q[0] + q[1]) / 2
        g = grubosc_w(m, pt, ori)
        if g is None or g[1] - g[0] > GR_MAX + 0.15:
            continue
        j = 0 if ori == 'H' else 1
        dodaj('okno' if o.get('typ') == 'okno' else 'drzwi', ori, min(q[0][j], q[1][j]), max(q[0][j], q[1][j]), g[0], g[1],
              'promienie', parapet=o.get('parapet'), wys=o.get('wys'))
    for o in out:
        if o['typ'] == 'drzwi':
            s = skrzydlo(W, m, o['a'], o['b'], o['c0'], o['c1'], o['ori'])
            if s is not None:
                o['skrzydlo'] = [s[0].round(3).tolist(), s[1].round(3).tolist()]
    return out


def wytnij(m, otw):
    rs = []
    for o in otw:
        if o['typ'] != 'drzwi':
            continue
        e = 0.005
        rs.append(box(o['a'], o['c0'] - e, o['b'], o['c1'] + e) if o['ori'] == 'H' else box(o['c0'] - e, o['a'], o['c1'] + e, o['b']))
    return m.difference(unary_union(rs)) if rs else m


# ----------------------------------------------------------------------------------------------- rysunek (prymitywy)
class Rys:
    """Prymitywy w ukladzie scian kondygnacji: wielokaty (wypelnienie), linie, luki, teksty - z nazwa warstwy."""

    def __init__(self):
        self.wiel, self.linie, self.luki, self.teksty, self.punkty = [], [], [], [], []

    def linia(self, w, *p, typ=None):
        self.linie.append((w, np.asarray(p, float), typ))

    def tekst(self, w, xy, s, h=0.12, kat=0.0, wyr='MC'):
        self.teksty.append((w, (float(xy[0]), float(xy[1])), str(s), h, kat, wyr))

    def luk(self, w, c, r, k0, k1):
        self.luki.append((w, (float(c[0]), float(c[1])), float(r), float(k0), float(k1)))

    def wymiar(self, p0, p1, odsun, tekst=None, h=0.10, w='WYMIARY'):
        """Wymiar liniowy miedzy p0 i p1 (rownolegly do osi), linia odsunieta o `odsun` w lewo od kierunku p0->p1."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        d = p1 - p0; L = float(np.hypot(*d))
        if L < 0.05:
            return
        t = d / L; n = np.array([-t[1], t[0]])
        a, b = p0 + n * odsun, p1 + n * odsun
        self.linia(w, a - t * 0.06, b + t * 0.06)
        zn = np.sign(odsun) or 1.0
        for q, r in ((p0, a), (p1, b)):
            if abs(odsun) > 0.12:
                self.linia(w, q + n * zn * 0.05, r + n * zn * 0.06)
            self.linia(w, r - (t + n) * 0.045, r + (t + n) * 0.045)
        kat = math.degrees(math.atan2(t[1], t[0]))
        if kat > 90.01 or kat <= -89.99:
            kat += 180; n = -n
        s = tekst if tekst is not None else f'{L * 100:.0f}'
        self.tekst(w, (a + b) / 2 + (n if np.dot(n, np.array([-t[1], t[0]])) > 0 else -n) * 0 + np.array([-math.sin(math.radians(kat)), math.cos(math.radians(kat))]) * (h * 0.75),
                   s, h=h, kat=kat)


def przedzial_w(g, pt, ori):
    """Przedzial wielokata g na prostej poziomej (ori 'H') / pionowej przez punkt pt, zawierajacy pt."""
    mnx, mny, mxx, mxy = g.bounds
    l = LineString([(mnx - 1, pt[1]), (mxx + 1, pt[1])]) if ori == 'H' else LineString([(pt[0], mny - 1), (pt[0], mxy + 1)])
    x = g.intersection(l); j = 0 if ori == 'H' else 1
    best = None
    for s in ([x] if x.geom_type == 'LineString' else getattr(x, 'geoms', [])):
        if s.geom_type != 'LineString' or s.is_empty:
            continue
        c = np.asarray(s.coords)[:, j]
        if c.min() - 1e-6 <= pt[j] <= c.max() + 1e-6 or best is None:
            best = (c.min(), c.max())
            if c.min() - 1e-6 <= pt[j] <= c.max() + 1e-6:
                break
    return best


def rysuj_kondygnacje(k, kat, pokoje, wiel, m, zewn, otw, W, wymiary=True):
    R = Rys()
    for g in czesci(m):
        R.wiel.append(('SCIANY', g))
    R.punkty = W
    # otwory
    for o in otw:
        a, b, c0, c1 = o['a'], o['b'], o['c0'], o['c1']
        P = (lambda u, v: (u, v)) if o['ori'] == 'H' else (lambda u, v: (v, u))
        if o['typ'] == 'okno':
            cm = (c0 + c1) / 2
            R.linia('OKNA', P(a, c0), P(b, c0), P(b, c1), P(a, c1), P(a, c0))
            R.linia('OKNA', P(a, cm - 0.02), P(b, cm - 0.02)); R.linia('OKNA', P(a, cm + 0.02), P(b, cm + 0.02))
        else:
            R.linia('DRZWI', P(a, c0), P(a, c1)); R.linia('DRZWI', P(b, c0), P(b, c1))
            if o.get('skrzydlo'):
                z, e = np.array(o['skrzydlo'][0]), np.array(o['skrzydlo'][1])
                R.linia('DRZWI', z, e)
                # luk od skrzydla do zamknietego polozenia (drugie oscieze po tej samej stronie sciany)
                zamk = np.array(P(b if abs((z[0] if o['ori'] == 'H' else z[1]) - a) < 1e-6 else a, z[1] if o['ori'] == 'H' else z[0]))
                k0 = math.degrees(math.atan2(*(e - z)[::-1])); k1 = math.degrees(math.atan2(*(zamk - z)[::-1]))
                if (k1 - k0) % 360 > 180:
                    k0, k1 = k1, k0
                R.luk('DRZWI', z, b - a, k0, k1)
            else:
                R.linia('DRZWI', P(a, c0), P(b, c0), typ='prog'); R.linia('DRZWI', P(a, c1), P(b, c1), typ='prog')
    # skosy poddasza (izolinie wysokosci)
    proste = skosy_proste(k.get('skosy') or {}, kat, wiel) if os.environ.get('L2_RYS_SKOSY', '1') == '1' else None
    if proste is not None:
        for (wys, a_, b_) in proste['linie']:
            R.linia('SKOSY', a_, b_, typ='kreski')
            R.tekst('SKOSY', (np.asarray(a_) + np.asarray(b_)) / 2 + [0, 0.06], f'h = {float(wys) * 100:.0f}', h=0.07)
        for c in proste['reszta']:
            R.linia('SKOSY', *c, typ='kreski')
        R.skosy_pom = proste['pom']
        for n, g in enumerate(wiel):
            if n in proste['pom']:
                pu, a14, a50 = pow_uzytkowa(g, proste['pom'][n])
                pokoje[n].pu = (round(pu, 2), round(a14, 2), round(a50, 2))
    else:
        for wys, kont in (k.get('skosy') or {}).items():
            for c in kont:
                c = obrot(c, -kat)
                if len(c) > 1:
                    R.linia('SKOSY', *c, typ='kreski')
    # opisy i wymiary w swietle
    for p, g in zip(pokoje, wiel):
        d = p.dane
        pt = np.asarray(g.representative_point().coords[0]) if not g.contains(g.centroid) else np.asarray(g.centroid.coords[0])
        naz = (d.get('nazwa') or '').strip()
        R.tekst('OPISY', pt + [0, 0.20], f"{d.get('nr', '')}" + (f' {naz}' if naz else ''), h=0.16)
        pu = getattr(p, 'pu', None)
        R.tekst('OPISY', pt, (f'{g.area:.2f} m²' if not pu else f'Af {g.area:.2f} m² / Pu {pu[0]:.2f} m²').replace('.', ','), h=0.12)
        if d.get('wys_m'):
            R.tekst('OPISY', pt - [0, 0.18], f"h = {float(d['wys_m']) * 100:.0f}", h=0.10)
        if wymiary and g.area > 1.0:
            ph = przedzial_w(g, pt - [0, 0.45], 'H') or przedzial_w(g, pt, 'H')
            pv = przedzial_w(g, pt + [0.0, 0], 'V')
            yy = pt[1] - 0.45 if przedzial_w(g, pt - [0, 0.45], 'H') else pt[1]
            if ph and ph[1] - ph[0] > 0.5:
                R.wymiar((ph[0], yy), (ph[1], yy), 0.0)
            xx = pt[0] + min(0.9, max(0.3, (ph[1] - ph[0]) * 0.3 if ph else 0.5))
            pv = przedzial_w(g, (xx, pt[1]), 'V') or pv
            if pv and pv[1] - pv[0] > 0.5:
                R.wymiar((xx, pv[0]), (xx, pv[1]), 0.0)
    # lancuchy zewnetrzne: obrys calosci + otwory w scianach zewnetrznych
    if wymiary and not zewn.is_empty:
        mnx, mny, mxx, mxy = zewn.bounds
        zo = [o for o in otw if o.get('zewn') or o['typ'] == 'okno']
        for strona in ('D', 'G', 'L', 'P'):
            poz = strona in 'DG'
            lim = (mnx, mxx) if poz else (mny, mxy)
            pkt = {round(lim[0], 3), round(lim[1], 3)}
            for o in zo:
                if (o['ori'] == 'H') != poz:
                    continue
                cm = (o['c0'] + o['c1']) / 2
                # otwor nalezy do tej strony, gdy za nim (w strone `strona`) nie ma juz pomieszczen
                kier = {'D': (0, -1), 'G': (0, 1), 'L': (-1, 0), 'P': (1, 0)}[strona]
                sr = np.array([(o['a'] + o['b']) / 2, cm]) if poz else np.array([cm, (o['a'] + o['b']) / 2])
                za = LineString([sr + np.array(kier) * (abs(o['c1'] - o['c0']) / 2 + 0.05), sr + np.array(kier) * 60.0])
                if any(w_.intersects(za) for w_ in wiel):
                    continue
                pkt |= {round(o['a'], 3), round(o['b'], 3)}
            pkt = sorted(pkt)
            zn = -1.0 if strona in 'DL' else 1.0
            baza = (mny if strona == 'D' else mxy) if poz else (mnx if strona == 'L' else mxx)
            for poziom, lista in ((1, pkt), (2, [pkt[0], pkt[-1]])):
                if poziom == 1 and len(pkt) <= 2:
                    continue
                c = baza + zn * (0.45 * poziom + 0.15)
                for u, v in zip(lista[:-1], lista[1:]):
                    if v - u < 0.03:
                        continue
                    if poz:
                        R.wymiar((u, c), (v, c), 0.0)
                    else:
                        R.wymiar((c, u), (c, v), 0.0)
    return R


# ----------------------------------------------------------------------------------------------- zapis
WARSTWY = (('SCIANY', 7), ('SCIANY_WYP', 8), ('OKNA', 4), ('DRZWI', 3), ('WYMIARY', 1), ('OPISY', 2), ('SKOSY', 6),
           ('PUNKTY_SCIAN', 9))


def zapisz_dxf(plik, rysunki):
    """rysunki: [(Rys, kat, dx)] - prymitywy wracaja z ukladu scian do ukladu planu (obrot o kat) i przesuniecie dx."""
    import ezdxf
    from l2_ciecia import nowy_dxf
    d = nowy_dxf(WARSTWY); msp = d.modelspace()
    try:
        d.layers.get('PUNKTY_SCIAN').off()
    except Exception:
        pass
    if 'KRESKI' not in d.linetypes:
        d.linetypes.add('KRESKI', pattern=[0.3, 0.2, -0.1])
    for R, kat, dx in rysunki:
        T = lambda P: obrot(P, kat) + [dx, 0.0]
        for w, g in R.wiel:
            h = msp.add_hatch(color=8, dxfattribs={'layer': 'SCIANY_WYP'})
            h.paths.add_polyline_path([tuple(q) for q in T(np.asarray(g.exterior.coords)[:-1])], is_closed=True, flags=ezdxf.const.BOUNDARY_PATH_EXTERNAL)
            msp.add_lwpolyline([tuple(q) for q in T(np.asarray(g.exterior.coords)[:-1])], close=True, dxfattribs={'layer': w, 'lineweight': 50})
            for r in g.interiors:
                h.paths.add_polyline_path([tuple(q) for q in T(np.asarray(r.coords)[:-1])], is_closed=True, flags=ezdxf.const.BOUNDARY_PATH_OUTERMOST)
                msp.add_lwpolyline([tuple(q) for q in T(np.asarray(r.coords)[:-1])], close=True, dxfattribs={'layer': w, 'lineweight': 50})
        for w, P, typ in R.linie:
            at = {'layer': w}
            if typ == 'kreski':
                at['linetype'] = 'KRESKI'
            msp.add_lwpolyline([tuple(q) for q in T(P)], dxfattribs=at)
        for w, c, r, k0, k1 in R.luki:
            cc = T([c])[0]
            msp.add_arc(tuple(cc), r, k0 + math.degrees(kat), k1 + math.degrees(kat), dxfattribs={'layer': w})
        for w, xy, s, h, kt, wyr in R.teksty:
            q = T([xy])[0]
            kk = (kt + math.degrees(kat) + 180) % 360 - 180
            if kk > 90.01 or kk <= -89.99:
                kk += 180
            t = msp.add_text(s, dxfattribs={'layer': w, 'height': h, 'rotation': kk})
            t.set_placement(tuple(q), align=ezdxf.enums.TextEntityAlignment.MIDDLE_CENTER)
        if len(R.punkty):
            for q in T(R.punkty[::2]):
                msp.add_point((float(q[0]), float(q[1])), dxfattribs={'layer': 'PUNKTY_SCIAN'})
    d.saveas(plik)


def zapisz_png(plik, R, tytul='', punkty=True):
    import matplotlib; matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import PathPatch, Arc
    from matplotlib.path import Path
    xs = np.concatenate([np.asarray(g.exterior.coords) for _, g in R.wiel] + [p for _, p, _ in R.linie]) if (R.wiel or R.linie) else np.zeros((1, 2))
    mn, mx = xs.min(0) - 0.6, xs.max(0) + 0.6
    sk = 0.55                                           # cale na metr
    fig = plt.figure(figsize=(max(4, (mx[0] - mn[0]) * sk), max(4, (mx[1] - mn[1]) * sk)))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(mn[0], mx[0]); ax.set_ylim(mn[1], mx[1]); ax.set_aspect('equal'); ax.axis('off')
    if punkty and len(R.punkty):
        ax.plot(R.punkty[:, 0], R.punkty[:, 1], ',', color='#e8a0a0', zorder=1)
    for w, g in R.wiel:
        v, c = [], []
        for r in [g.exterior] + list(g.interiors):
            q = np.asarray(r.coords); v += q.tolist(); c += [Path.MOVETO] + [Path.LINETO] * (len(q) - 2) + [Path.CLOSEPOLY]
        ax.add_patch(PathPatch(Path(v, c), facecolor='#3a3a3a' if not punkty else (0.2, 0.2, 0.2, 0.55), edgecolor='k', lw=0.8, zorder=2))
    kol = {'OKNA': '#0077cc', 'DRZWI': '#008800', 'WYMIARY': '#cc0000', 'OPISY': 'k', 'SKOSY': '#aa00aa'}
    for w, P, typ in R.linie:
        ax.plot(P[:, 0], P[:, 1], '-' if typ != 'kreski' else '--', color=kol.get(w, 'k'), lw=0.5 if w == 'WYMIARY' or typ else 1.0, zorder=3)
    for w, c, r, k0, k1 in R.luki:
        ax.add_patch(Arc(c, 2 * r, 2 * r, theta1=k0, theta2=k1, color=kol.get(w, 'k'), lw=0.6, zorder=3))
    pt_na_m = sk * 72
    for w, xy, s, h, kt, wyr in R.teksty:
        ax.text(xy[0], xy[1], s, fontsize=h * pt_na_m * 0.95, rotation=kt, ha='center', va='center', color=kol.get(w, 'k'), zorder=4,
                rotation_mode='anchor')
    if tytul:
        ax.text(mn[0] + 0.2, mx[1] - 0.25, tytul, fontsize=11, va='top')
    fig.savefig(plik, dpi=110); plt.close(fig)


# ----------------------------------------------------------------------------------------------- calosc
def rysunek(wy, gr_zewn=0.40, wymiary=True, log=print, png=True):
    from l2_gbxml import wielokat, kierunek_glowny, prostuj, z_poprawkami
    pl = z_poprawkami(json.load(open(os.path.join(wy, 'plan.json'), encoding='utf-8')), wy)   # reczne poprawki pomieszczen maja pierwszenstwo
    kond = sorted(pl['kondygnacje'], key=lambda k: k['podl'])
    tr = np.asarray(pl.get('trasa') or np.zeros((0, 5)), float)
    rys, raport = [], {'kondygnacje': []}
    kat0 = None
    for k in kond:
        pom = [p for p in k.get('pomieszczenia', []) if len(p.get('obrys') or []) >= 4]
        if not pom:
            log(f"kondygnacja {k['nr']}: brak pomieszczen - pomijam"); continue
        wl = [wielokat(p['obrys']) for p in pom]
        kat = kierunek_glowny(wl)
        S = [np.asarray(q, float) for q in k.get('sciany') or [] if len(q) >= 2]
        if S:                                           # dokladniej: z odcinkow scian (dlugosc jako waga)
            d = np.array([q[-1] - q[0] for q in S]); L = np.hypot(d[:, 0], d[:, 1]); kk = np.arctan2(d[:, 1], d[:, 0])
            ks = (math.atan2(float((L * np.sin(4 * kk)).sum()), float((L * np.cos(4 * kk)).sum())) / 4) % (math.pi / 2)
            if abs(((ks - kat + math.pi / 4) % (math.pi / 2)) - math.pi / 4) < math.radians(5):
                kat = ks
        if kat0 is not None and abs(((kat - kat0 + math.pi / 4) % (math.pi / 2)) - math.pi / 4) < math.radians(3):
            kat = kat0                                  # kondygnacje nad soba: jeden uklad scian
        kat0 = kat if kat0 is None else kat0
        log(f"kondygnacja {k['nr']}: {len(pom)} pomieszczen, kierunek scian {math.degrees(kat):.1f} st.")
        W = obrot(k.get('sciany_pkt') or np.zeros((0, 2)), -kat)
        pokoje = []
        for p, w in zip(pom, wl):
            g = prostuj(w, kat, float(os.environ.get('L2_RYS_MINB', '0.40')))
            pk = Pokoj(p.get('nr'), p, affinity.rotate(g, -math.degrees(kat), origin=(0, 0)))
            if pk.E is None:
                g2 = prostuj_luzno(affinity.rotate(w, -math.degrees(kat), origin=(0, 0)))
                if g2 is not None:
                    pk2 = Pokoj(p.get('nr'), p, g2)
                    if pk2.E is not None:
                        pk2.oryg = pk.oryg; pk = pk2
            pokoje.append(pk)
        npr = sum(1 for p in pokoje if p.E is None)
        if npr:
            log(f'  {npr} pomieszczen nie dalo sie wyprostowac do osi - zostaja z obrysem z rastra')
        grub = dosun(pokoje, W, log, linie_w_ukladzie(S, kat))
        wiel = [p.wielokat() for p in pokoje]
        # pomieszczenia nie moga na siebie zachodzic (po dosunieciu): wieksze ustepuje mniejszemu
        for i in np.argsort([-g.area for g in wiel]):
            inne = unary_union([wiel[j].buffer(GR_MIN / 2, join_style=2) for j in range(len(wiel)) if j != i and wiel[j].area < wiel[i].area])
            if not inne.is_empty and wiel[i].intersects(inne):
                g = wiel[i].difference(inne)
                g = max(czesci(g), key=lambda q: q.area) if czesci(g) else wiel[i]
                wiel[i] = g
        m, zewn = mury(wiel, gr_zewn)
        T = tr[tr[:, 4] == kond.index(k)][:, 1:3] if len(tr) and tr.shape[1] >= 5 else None
        if T is not None and len(T) < 2:
            T = tr[:, 1:3] if len(tr) else None
        otw = otwory_kondygnacji(k, kat, W, m, zewn, T, log)
        m2 = wytnij(m, otw)
        nd = sum(1 for o in otw if o['typ'] == 'drzwi'); no = len(otw) - nd
        log(f"  mur {m2.area:.1f} m2, drzwi/przejsc {nd} (z trasy {sum(1 for o in otw if o['zrodlo'] == 'trasa')}, ze skrzydlem "
            f"{sum(1 for o in otw if o.get('skrzydlo'))}), okien {no}; powierzchnia pomieszczen {sum(g.area for g in wiel):.2f} m2")
        R = rysuj_kondygnacje(k, kat, pokoje, wiel, m2, zewn, otw, W, wymiary)
        rys.append((R, kat, float(k.get('dx') or 0.0)))
        if png:
            zapisz_png(os.path.join(wy, f"rysunek_k{k['nr']}.png"), R, tytul=f"Kondygnacja {k['nr']} {k.get('nazwa') or ''}")
        raport['kondygnacje'].append({
            'nr': k['nr'], 'kat': round(math.degrees(kat), 2), 'sciany_wewn': grub,
            'pomieszczenia': [{'nr': p.nr, 'pow_m2': round(g.area, 2), 'pow_uzytkowa_m2': (getattr(p, 'pu', None) or [None])[0],
                               'skosy': (getattr(R, 'skosy_pom', None) or {}).get(pokoje.index(p)), 'obrys': np.round(obrot(np.asarray(g.exterior.coords), kat), 3).tolist(),
                               'prostokatne': p.E is not None} for p, g in zip(pokoje, wiel)],
            'mur': [np.round(obrot(np.asarray(g.exterior.coords), kat), 3).tolist() for g in czesci(m2)],
            'otwory': otw})
    if not rys:
        raise SystemExit('brak pomieszczen w plan.json - przelicz rzut L2')
    zapisz_dxf(os.path.join(wy, 'rysunek.dxf'), rys)
    json.dump(raport, open(os.path.join(wy, 'rysunek.json'), 'w', encoding='utf-8'), ensure_ascii=False, separators=(',', ':'))
    log(f'zapisano rysunek.dxf, rysunek.json' + (', rysunek_k*.png' if png else ''))
    return raport


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wynik'); ap.add_argument('--gr-zewn', type=float, default=0.40)
    ap.add_argument('--bez-wymiarow', action='store_true'); ap.add_argument('--bez-png', action='store_true')
    a = ap.parse_args()
    rysunek(a.wynik, a.gr_zewn, not a.bez_wymiarow, png=not a.bez_png)


if __name__ == '__main__':
    main()
