"""Rzut kondygnacji z chmury 3D (Point-LIO / Unitree L2).

    python l2_rzut.py <chmura.pcd> <katalog_wyniku> [--siatka 0.02] [--trasa trasa.csv]

- z --trasa (l2_trasa.py): jedno nagranie przez kilka kondygnacji -> osobny rzut kazdej (poziomy, na ktorych
  chodzil operator), kondygnacje obok siebie na arkuszu; na najwyzszej kondygnacji skosy (poddasze): linie
  h=1,40 i 2,20 m, powierzchnia wg PN-ISO 9836 (100 % / 50 % / pomijana), kubatura -> skosy.json,
- podloga i sufit z histogramu wysokosci (najnizsze i najwyzsze duze skupisko),
- SCIANY: pas 15-45 cm pod sufitem (meble tam nie siegaja) -> czysty obrys,
- CIECIE_1M: pas 1,0-1,2 m nad podloga (okna jako przerwy w scianie, meble, drzwi),
- wysokosc w swietle = sufit - podloga,
- OKNA / DRZWI: otwory w scianach na calej wysokosci (funkcja otwory(); --bez-otworow wylacza).
Wynik: rzut.png, rzut.dxf (metry; warstwy SCIANY, SCIANY_PUNKTY, CIECIE_1M, OKNA, DRZWI, OTWORY_OPIS, OPIS, SKALA),
wysokosci.txt, otwory.json i otwory.csv (szerokosc, wysokosc, parapet, nadproze, wspolrzedne).
"""
import argparse, os, sys
import numpy as np
from scipy import ndimage

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(TU, '..', 'mapa')); sys.path.insert(0, os.path.join(TU, '..'))


def czytaj_pcd(plik):
    """Minimalny czytnik PCD (ascii / binary), zwraca x, y, z."""
    with open(plik, 'rb') as f:
        nag = {}
        while True:
            l = f.readline().decode('ascii', 'replace').strip()
            if not l or l.startswith('#'): continue
            k, *v = l.split(); nag[k.upper()] = v
            if k.upper() == 'DATA': break
        pola = nag['FIELDS']; roz = list(map(int, nag['SIZE'])); typ = nag['TYPE']; ile = list(map(int, nag.get('COUNT', ['1'] * len(pola))))
        n = int(nag['POINTS'][0])
        if nag['DATA'][0] == 'ascii':
            A = np.loadtxt(f, dtype=float, ndmin=2)
            ix = [sum(ile[:pola.index(c)]) for c in 'xyz']
            return A[:, ix]
        if nag['DATA'][0] != 'binary':
            raise SystemExit('PCD binary_compressed - zapisz jako binary')
        mapa = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4', ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}
        dt = np.dtype([(p if p != '_' else f'_{i}', mapa[(t, s)], (c,) if c > 1 else ()) for i, (p, t, s, c) in enumerate(zip(pola, typ, roz, ile))])
        A = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
        return np.stack([A['x'], A['y'], A['z']], 1).astype(float)


def poziomy(z, krok=0.02):
    """Podloga = najnizsze duze skupisko wysokosci, sufit = najwyzsze."""
    h, e = np.histogram(z, bins=np.arange(np.percentile(z, 0.5) - 0.2, np.percentile(z, 99.5) + 0.2, krok))
    h = ndimage.uniform_filter1d(h.astype(float), 3)
    prog = 0.25 * h.max()
    piki = [i for i in range(1, len(h) - 1) if h[i] >= prog and h[i] >= h[i - 1] and h[i] >= h[i + 1]]
    if len(piki) < 2:
        return float(np.percentile(z, 2)), float(np.percentile(z, 98))
    return float(e[piki[0]] + krok / 2), float(e[piki[-1]] + krok / 2)


def raster(P, kom, min_pkt):
    o = P.min(0) - 1
    ij = ((P - o) / kom).astype(int)
    G = np.zeros(ij.max(0) + 2, int); np.add.at(G, (ij[:, 0], ij[:, 1]), 1)
    return G >= min_pkt, o


def segmenty(sciany, min_dl=0.5):
    """Odcinki scian (kolejne wierzcholki polilinii) dluzsze niz min_dl."""
    out = []
    for pl in sciany:
        for a, b in zip(pl[:-1], pl[1:]):
            if np.hypot(*(b - a)) >= min_dl:
                out.append((np.asarray(a, float), np.asarray(b, float)))
    return out


def otwory(P, sciany, podl, suf, kom=0.08, tol=0.07):
    """Okna i drzwi w scianach. Dla kazdego odcinka sciany (z pasa pod sufitem) siatka w plaszczyznie sciany:
    wzdluz x wysokosc (kom x kom). Komorka 'otwarta' = brak punktow w plaszczyznie (+-tol) i brak przeszkody tuz
    przed sciana od strony pomieszczenia (meble zaslaniajace sciane to nie otwor); punkty ZA sciana (inne
    pomieszczenie, ulica za szyba) potwierdzaja otwor. Spojne obszary otwarte -> prostokaty:
    drzwi = od podlogi, wys. >= 1,7 m; okno = parapet >= 0,3 m. Zwraca liste slownikow (metry, wzgl. podlogi)."""
    wyn = []
    H = suf - podl
    nz = int(np.ceil(H / kom))
    for a, b in segmenty(sciany):
        t = (b - a) / np.hypot(*(b - a)); n = np.array([-t[1], t[0]])
        s = (P[:, :2] - a) @ t; d = (P[:, :2] - a) @ n; z = P[:, 2] - podl
        L = float(np.hypot(*(b - a)))
        wok = (s > -0.05) & (s < L + 0.05) & (z > 0.02) & (z < H - 0.02) & (np.abs(d) < 3.0)
        s, d, z = s[wok], d[wok], z[wok]
        if len(s) < 50:
            continue
        pas = np.abs(d) < 0.3                                          # dokladna plaszczyzna: mediana d punktow bliskich
        if pas.sum() > 20:
            d = d - np.median(d[pas & (np.abs(d) < 0.15)]) if (pas & (np.abs(d) < 0.15)).any() else d
        strona = 1.0 if ((d > 0.15) & (d < 1.5)).sum() >= ((d < -0.15) & (d > -1.5)).sum() else -1.0
        d = d * strona                                                 # + = pomieszczenie (przed sciana), - = za sciana
        ns = max(1, int(np.ceil(L / kom)))
        i_s = np.clip((s / kom).astype(int), 0, ns - 1); i_z = np.clip((z / kom).astype(int), 0, nz - 1)
        def siatka(m):
            G = np.zeros((ns, nz), int); np.add.at(G, (i_s[m], i_z[m]), 1); return G
        sc = siatka(np.abs(d) < tol)
        przed = siatka((d >= tol) & (d < 0.8))
        za = siatka(d <= -tol)
        ok_sciana = sc > 0
        otw = ~ok_sciana & ((przed == 0) | (za > 0))
        otw = ndimage.binary_opening(otw, np.ones((3, 3)))
        lab, nl = ndimage.label(otw)
        for k in range(1, nl + 1):
            ii, jj = np.nonzero(lab == k)
            s0, s1 = ii.min() * kom, (ii.max() + 1) * kom
            z0, z1 = jj.min() * kom, (jj.max() + 1) * kom
            # dokladne krawedzie z punktow sciany (siatka kom zaokragla i zjada brzeg)
            w = np.abs(d) < tol
            sm, zm = (s0 + s1) / 2, (z0 + z1) / 2
            pz = w & (z > z0 + 0.1) & (z < z1 - 0.1)
            l_ = s[pz & (s < sm) & (s > s0 - 0.3)]; r_ = s[pz & (s > sm) & (s < s1 + 0.3)]
            if len(l_): s0 = float(np.percentile(l_, 98))
            if len(r_): s1 = float(np.percentile(r_, 2))
            ps = w & (s > s0 + 0.1) & (s < s1 - 0.1)
            g_ = z[ps & (z > zm) & (z < z1 + 0.3)]; d_ = z[ps & (z < zm) & (z > z0 - 0.3)]
            if len(g_): z1 = float(np.percentile(g_, 2))
            z0 = float(np.percentile(d_, 98)) if len(d_) else (0.0 if z0 < 0.15 else z0)
            szer, wys = s1 - s0, z1 - z0
            wypel = len(ii) / ((ii.max() - ii.min() + 1) * (jj.max() - jj.min() + 1))
            if szer < 0.5 or szer > 4.5 or wys < 0.5 or wypel < 0.6 or s0 < 0.05 or s1 > L - 0.05:
                continue
            if z1 > H - 0.25:                                          # siega pod sufit = nie otwor (brak sciany/korytarz)
                continue
            if z0 < 0.15 and wys >= 1.7:
                typ = 'drzwi'
            elif z0 >= 0.3:
                typ = 'okno'
            else:
                continue
            p0, p1 = a + t * s0, a + t * s1
            wyn.append({'typ': typ, 'szer': round(szer, 2), 'wys': round(wys, 2), 'parapet': round(z0, 2) if typ == 'okno' else 0.0,
                        'nadproze': round(z1, 2), 'za_sciana': int(za[lab == k].sum()),
                        'x0': round(float(p0[0]), 3), 'y0': round(float(p0[1]), 3), 'x1': round(float(p1[0]), 3), 'y1': round(float(p1[1]), 3),
                        'nx': round(float(n[0] * strona), 3), 'ny': round(float(n[1] * strona), 3)})
    return wyn


def odszumiaj(P, kom=0.10, min_pkt=6):
    """Pojedyncze, odosobnione punkty (odbicia od szyb i luster, przechodzacy ludzie, 'latajace' punkty na krawedziach)
    psuly rzut: rdzen scian przepuszczal samotna komorke (sama byla swoim maksimum) i pomieszczenia mialy kolce do pustych
    miejsc (Piotr 2.12, test233). Woksele 10 cm: punkt zostaje, gdy w jego wokselu i 26 sasiednich jest >= min_pkt
    punktow. Prawdziwe powierzchnie z calego nagrania sa wielokrotnie gestsze. L2_ODSZUM=0 wylacza."""
    if len(P) == 0 or os.environ.get('L2_ODSZUM', '1') == '0':
        return P
    q = np.floor(P / kom).astype(np.int64); q -= q.min(0)
    sh = q.max(0) + 3
    if np.prod(sh.astype(float)) > 4e8:                                # chmura rozjechana - za duza siatka, bez filtra
        return P
    G = np.zeros(tuple(sh.tolist()), np.int32)
    np.add.at(G, (q[:, 0] + 1, q[:, 1] + 1, q[:, 2] + 1), 1)
    S = ndimage.uniform_filter(G.astype(np.float32), 3, mode='constant') * 27
    ok = S[q[:, 0] + 1, q[:, 1] + 1, q[:, 2] + 1] >= min_pkt - 0.5
    return P[ok]


def czytaj_trase(plik):
    if not plik or not os.path.exists(plik):
        return None
    A = np.loadtxt(plik, delimiter=';', skiprows=1, ndmin=2)
    return A if len(A) >= 10 else None


INFO_WYS = {}


def wysokosc_kolumnowa(P, zl, trl=None, gora=None, kom=0.2, log=print):
    """Poziom kondygnacji z SUFITU i wysokosc z kolumn (2.12.2026, zalecenie 1 po walidacji domu: te same nagrania dawaly
    2,41-2,68 m przy 2,66 z dalmierza). L2 patrzy w gore - sufit widzi wszedzie, podloge slabo, a mapa ma fale wysokosci
    (podloga korytarza 15-20 cm wyzej niz w pokojach), wiec pojedynczy pik histogramu trafial raz w korytarz, raz w pokoj.
    Tu: w kazdej kolumnie kom x kom wolnej na wysokosci glowicy (nie sciana) pierwsza powierzchnia nad glowica (sufit)
    i pierwsza pod nia (podloga albo mebel); roznica H nie zalezy od fali, bo ta przesuwa sufit i podloge razem.
    Wysokosc = NAJWIEKSZY wyrazny pik H (meble i skosy daja mniejsze H, sufit pietra nizej przez klatke ma maly zasieg),
    sufit = mediana sufitu kolumn tego piku, podloga = sufit - H. Zwraca (podl, suf, info) albo None."""
    z = P[:, 2]
    zg = zl + 2.6 if gora is None else gora
    m = (z > zl - 2.9) & (z < zg)
    Q = P[m]
    if trl is not None and len(trl) and len(Q):
        from scipy.spatial import cKDTree
        dd, _ = cKDTree(trl[::max(1, len(trl) // 400)]).query(Q[:, :2], distance_upper_bound=4.0)
        if np.isfinite(dd).sum() > 500:
            Q = Q[np.isfinite(dd)]
    if len(Q) < 500:
        return None
    ij = np.floor((Q[:, :2] - Q[:, :2].min(0)) / kom).astype(np.int64)
    W = int(ij[:, 0].max()) + 1
    c = ij[:, 0] + W * ij[:, 1]
    n = int(c.max()) + 1
    zz = Q[:, 2]
    sr = np.bincount(c[(zz > zl - 0.6) & (zz < zl + 0.25)], minlength=n)   # sciana/slup na wysokosci glowicy
    gm = zz > zl + 0.35; dm = zz < zl - 0.9
    zc = np.full(n, np.inf); np.minimum.at(zc, c[gm], zz[gm])               # pierwsza powierzchnia nad glowica
    zf = np.full(n, -np.inf); np.maximum.at(zf, c[dm], zz[dm])              # pierwsza powierzchnia pod glowica
    # skrajny punkt jest zanizony/zawyzony o szum pomiaru (2-3 sigma) - poziom powierzchni = srednia warstwy 12 cm od skrajnego
    wg = gm & (zz < zc[c] + 0.12); wd = dm & (zz > zf[c] - 0.12)
    ng = np.bincount(c[wg], minlength=n); nd = np.bincount(c[wd], minlength=n)
    zc = np.where(ng > 0, np.bincount(c[wg], zz[wg], minlength=n) / np.maximum(ng, 1), np.inf)
    zf = np.where(nd > 0, np.bincount(c[wd], zz[wd], minlength=n) / np.maximum(nd, 1), -np.inf)
    ok = (sr <= 1) & (ng >= 3) & (nd >= 3) & np.isfinite(zc) & np.isfinite(zf)
    if ok.sum() < 30:
        return None
    H = zc[ok] - zf[ok]
    H_ok = (H > 1.8) & (H < 4.5)
    if H_ok.sum() < 30:
        return None
    h, e = np.histogram(H[H_ok], bins=np.arange(1.8, 4.52, 0.02))
    hs = ndimage.uniform_filter1d(h.astype(float), 5)
    pk = [i for i in range(2, len(hs) - 2) if hs[i] >= 0.25 * hs.max() and hs[i] * 5 >= 25 and hs[i] == hs[i - 2:i + 3].max()]
    if not pk:
        return None
    i = max(pk)
    w = (np.abs(H - (e[i] + 0.01)) < 0.06) & H_ok
    Hm = float(np.median(H[w]))
    suf = float(np.median(zc[ok][w])); podl = suf - Hm
    info = dict(kolumn=int(w.sum()), H=round(Hm, 3), rozrzut_sufitu_cm=round(float(np.percentile(zc[ok][w], 90) - np.percentile(zc[ok][w], 10)) * 100, 1),
                piki=[round(float(e[q] + 0.01), 2) for q in pk])
    log(f'  wysokosc z kolumn: H {Hm:.3f} m z {int(w.sum())} kolumn (piki {info["piki"]}), sufit {suf:+.3f}, podloga {podl:+.3f}, '
        f'rozrzut sufitu (10-90 %) {info["rozrzut_sufitu_cm"]} cm')
    return podl, suf, info


def kondygnacje(P, trasa=None):
    """Kondygnacje [(podloga, sufit, zt)] - z poziomow trasy operatora (jedno nagranie przez kilka pieter) albo,
    bez trasy, jedna kondygnacja z histogramu wysokosci (jak dawniej). Sufit ostatniej kondygnacji moze byc
    skosny (dach) - wtedy 'sufit' to plaska czesc, jesli jest; skosy liczy funkcja skosy()."""
    z = P[:, 2]
    if trasa is None:
        podl, suf = poziomy(z)
        return [(podl, suf, None)]
    zt = trasa[:, 3]
    h, e = np.histogram(zt, bins=np.arange(zt.min() - 0.25, zt.max() + 0.35, 0.1))
    # 3.12.2026: trasa bez korekty dryfuje w pionie (nagranie 07:41: 1 m w 80 s na dolnym poziomie) - poziom rozmywa sie
    # na wiele przedzialow i zaden nie mial 5 % probek. Dlatego: wygladzenie 0,7 m, a prog liczony z +-0,5 m wokol piku.
    hs = ndimage.uniform_filter1d(h.astype(float), 7, mode='constant')
    okol = ndimage.uniform_filter1d(h.astype(float), 11, mode='constant') * 11
    piki = [i for i in range(len(h)) if okol[i] >= 0.10 * len(zt) and hs[i] > 0 and hs[i] == hs[max(0, i - 6):i + 7].max()]
    h = hs
    lv = []
    for i in sorted(piki, key=lambda i: -h[i]):                  # poziomy operatora co najmniej 1,5 m od siebie
        zc = e[i] + 0.05
        blisko = zt[np.abs(zt - zc) < 0.5]                       # pik szerokiego wygladzenia bywa przesuniety - srodek z probek
        if len(blisko):
            zc = float(np.median(blisko))
        if all(abs(zc - q) > 1.5 for q in lv):
            lv.append(zc)
    lv.sort()
    wyn = []
    for j, zl in enumerate(lv):
        okno = z[(z > zl - 2.7) & (z < zl - 1.0)]                # podloga: 1,0-2,7 m pod glowica
        if len(okno) < 200:
            continue
        hh, ee = np.histogram(okno, bins=np.arange(okno.min(), okno.max() + 0.02, 0.02))
        hh = ndimage.uniform_filter1d(hh.astype(float), 3)
        pk = [i for i in range(1, len(hh) - 1) if hh[i] >= 0.4 * hh.max() and hh[i] >= hh[i - 1] and hh[i] >= hh[i + 1]]
        # podloga = pozioma plaszczyzna o NAJWIEKSZYM zasiegu w rzucie (lozko/stol/kanapa sa male; sufit pietra nizej
        # widoczny przez klatke schodowa tez). Dawniej: najwyzszy duzy pik - L2 trzymany nisko bral lozko (test2 2.12: +41 cm)
        # 2.12 (parter + poddasze jednym nagraniem): tylko punkty w zasiegu 3 m od trasy NA TYM poziomie (L2 slabo widzi
        # podloge tuz pod soba, ale widzi ja kilka metrow dalej), a z plaszczyzn o duzym zasiegu (>= 50 % najwiekszej)
        # NAJWYZSZA - sufit pietra nizej (z tej samej chmury) lezy pod podloga, lozko ma maly zasieg.
        Pw = P[(z > zl - 2.7) & (z < zl - 1.0)]
        trl = trasa[np.abs(zt - zl) < 0.6][:, 1:3]
        if len(trl) and len(Pw):
            from scipy.spatial import cKDTree
            dd, _ = cKDTree(trl[::max(1, len(trl) // 400)]).query(Pw[:, :2], distance_upper_bound=3.0)
            if np.isfinite(dd).sum() > 200:
                Pw = Pw[np.isfinite(dd)]
        hh, ee = np.histogram(Pw[:, 2], bins=np.arange(Pw[:, 2].min(), Pw[:, 2].max() + 0.02, 0.02))
        hh = ndimage.uniform_filter1d(hh.astype(float), 3)
        pk = [i for i in range(1, len(hh) - 1) if hh[i] >= 0.25 * hh.max() and hh[i] >= hh[i - 1] and hh[i] >= hh[i + 1]]
        kand = pk or [int(np.argmax(hh))]
        def zasieg(i):
            zc = ee[i] + 0.01
            m = np.abs(Pw[:, 2] - zc) < 0.03
            return len(np.unique(np.floor(Pw[m, :2] / 0.1).astype(np.int64), axis=0)) if m.any() else 0
        pola = np.array([zasieg(i) for i in kand])
        duze = [i for i, pl in zip(kand, pola) if pl >= 0.5 * pola.max()]
        podl = float(ee[max(duze)] + 0.01)
        gora = (lv[j + 1] - 1.0) if j + 1 < len(lv) else z.max() + 0.01
        okno = z[(z > zl) & (z < gora)]
        suf = None
        if j + 1 < len(lv) and len(trl):
            # miedzy pietrami: spod stropu = NAJNIZSZA plaszczyzna o zasiegu >= 60 % najwiekszej, 0,9 m nad glowica
            # i wyzej, w zasiegu 3 m od trasy tego poziomu. L2 (pole widzenia gl. w gore) widzi sufit bardzo dobrze,
            # podloge slabo; wierzch podlogi pietra wyzej z tej samej chmury lezy wyzej niz spod stropu (test233: -2,39 vs -2,13).
            Pg = P[(z > zl + 0.9) & (z < gora)]
            if len(Pg) > 200:
                from scipy.spatial import cKDTree
                dd, _ = cKDTree(trl[::max(1, len(trl) // 400)]).query(Pg[:, :2], distance_upper_bound=3.0)
                if np.isfinite(dd).sum() > 200:
                    Pg = Pg[np.isfinite(dd)]
                hh, ee = np.histogram(Pg[:, 2], bins=np.arange(Pg[:, 2].min(), Pg[:, 2].max() + 0.02, 0.02))
                pk = [i for i in range(1, len(hh) - 1) if hh[i] >= 0.08 * hh.max() and hh[i] >= hh[i - 1] and hh[i] >= hh[i + 1]]
                if pk:
                    def zas(i):
                        m = np.abs(Pg[:, 2] - (ee[i] + 0.01)) < 0.03
                        return len(np.unique(np.floor(Pg[m, :2] / 0.1).astype(np.int64), axis=0)) if m.any() else 0
                    pz = np.array([zas(i) for i in pk])
                    suf = float(ee[min(i for i, q in zip(pk, pz) if q >= 0.6 * pz.max())] + 0.01)
        if suf is None and len(okno) > 200:
            hh, ee = np.histogram(okno, bins=np.arange(okno.min(), okno.max() + 0.02, 0.02))
            hh = ndimage.uniform_filter1d(hh.astype(float), 3)
            pk = [i for i in range(1, len(hh) - 1) if hh[i] >= 0.25 * hh.max() and hh[i] >= hh[i - 1] and hh[i] >= hh[i + 1]]
            if pk:
                suf = float(ee[pk[0] if j + 1 < len(lv) else pk[-1]] + 0.01)   # miedzy pietrami: spod stropu = najnizszy duzy pik
        if suf is None or suf - podl < 1.8:
            suf = float(np.percentile(okno, 99)) if len(okno) else podl + 2.5
        if os.environ.get('L2_WYS_KOLUMNY', '1') != '0':               # poziom z sufitu, wysokosc z kolumn (stare: L2_WYS_KOLUMNY=0)
            try:
                wk = wysokosc_kolumnowa(P, zl, trl, gora if j + 1 < len(lv) else None)
            except Exception as ex:
                wk = None; print('  wysokosc z kolumn pominieta:', ex)
            if wk and wk[2]['kolumn'] >= 40:
                if abs(wk[0] - podl) > 0.03 or abs(wk[1] - suf) > 0.03:
                    print(f'  kondygnacja {j}: dawna metoda podloga {podl:+.2f}, sufit {suf:+.2f} (H {suf - podl:.2f}) -> z kolumn '
                          f'{wk[0]:+.2f}, {wk[1]:+.2f} (H {wk[1] - wk[0]:.2f})')
                podl, suf = wk[0], wk[1]; INFO_WYS[j] = wk[2]
        wyn.append((podl, suf, float(zl)))
    for j in range(1, len(wyn)):                                    # podloga pietra nie nizej niz spod stropu ponizej
        if wyn[j][0] < wyn[j - 1][1] + 0.05:
            print(f'kondygnacja {j}: podloga {wyn[j][0]:+.2f} ponizej sufitu kondygnacji nizej {wyn[j - 1][1]:+.2f} - '
                  f'sprawdz (korekta reczna w panelu planu)')
    return wyn or [(*poziomy(z), None)]


def mapa_sufitu(P, podl, kom=0.15):
    """Wysokosc stropu/dachu nad kazda komorka: najwyzsza warstwa punktow (mediana punktow do 15 cm pod drugim najwyzszym
    komorki), wiec gorna plyta szafy pod widocznym sufitem nie jest brana za sufit. Luki - najblizsza znana komorka.
    Zwraca (siatka z [m n.p.m. ukladu], poczatek, kom, maska znanych)."""
    Q = P[P[:, 2] > podl + 1.0]
    o = P[:, :2].min(0) - 0.5
    sh = tuple(((P[:, :2].max(0) - o) / kom).astype(int) + 2)
    ij = ((Q[:, :2] - o) / kom).astype(int)
    idk = ij[:, 0] * sh[1] + ij[:, 1]; zz = Q[:, 2]
    k_ = np.lexsort((zz, idk)); idk, zz = idk[k_], zz[k_]
    u, st, n_ = np.unique(idk, return_index=True, return_counts=True)
    S = np.full(sh, np.nan); ile = np.zeros(sh, int)
    g = zz[st + np.maximum(n_ - 2, 0)]                                # drugi najwyzszy punkt (pojedynczy odstajacy nie wystarczy);
    # sufitu nad szafa jest w komorce malo (1-2 punkty na 5 cm) wobec setek z boku szafy - percentyl trafialby w szafe
    gg = np.repeat(g, n_)
    m = np.add.reduceat((zz > gg - 0.15).astype(int), st)           # ile punktow w gornej warstwie (na koncu - posortowane)
    S.flat[u] = zz[st + n_ - m + (m - 1) // 2]; ile.flat[u] = n_    # mediana gornej warstwy
    znane = ile >= 2
    _, (ii, jj) = ndimage.distance_transform_edt(~znane, return_indices=True)
    return np.where(znane, S, S[ii, jj]), o, kom, znane


def punkty_scian(P, podl, M, pas_z=None):
    """Punkty scian: pionowa powierzchnia od ~1 m nad podloga do samego sufitu/dachu nad nia (pas 5-25 cm pod lokalnym
    sufitem + ciaglosc w dol). Szafy, regaly i komody maja nad soba szczeline (widac sufit) - nie sa scianami; lampy i
    kanaly pod sufitem nie maja ciaglosci w dol."""
    S, o, kom, _ = M
    ij = np.clip(((P[:, :2] - o) / kom).astype(int), 0, np.array(S.shape) - 1)
    c = S[ij[:, 0], ij[:, 1]]
    pas = (P[:, 2] > c - 0.25) & (P[:, 2] < c - 0.05) & (P[:, 2] > podl + 0.3)
    gora = pas
    if pas_z is not None:                                       # te same sciany, ale inny pas wysokosci (np. 1,0-1,9 m:
        # drzwi jako otwory, nadproza pominiete); pod skosem pas schodzi nizej (scianka kolankowa), a sam dach odpada
        pas = (P[:, 2] > np.maximum(podl + 0.3, np.minimum(podl + pas_z[0], c - 0.8))) & (P[:, 2] < np.minimum(podl + pas_z[1], c - 0.05))
    dol = (P[:, 2] > np.maximum(podl + 0.3, c - 0.7)) & (P[:, 2] < c - 0.3)   # ta sama pionowa powierzchnia 30-70 cm pod
    # sufitem (scianka kolankowa tez); mebel ponizej ma tam pusta szczeline;
    # sam skos dachu w komorce nie ma punktow 30 cm pod soba - nie jest sciana
    G = np.zeros(S.shape, bool); G[ij[dol, 0], ij[dol, 1]] = True
    G = ndimage.binary_dilation(G)                                  # sciana moze byc lekko nachylona / szum
    if pas_z is not None:                                           # inny pas: komorka musi miec tez punkty tuz pod sufitem
        Gg = np.zeros(S.shape, bool); Gg[ij[gora, 0], ij[gora, 1]] = True   # (wysoka szafa ma ciaglosc, ale nie siega sufitu)
        G &= ndimage.binary_dilation(Gg)
    return P[pas & G[ij[:, 0], ij[:, 1]], :2]


def punkty_scian_pion(P, podl, M, pas_z=None, kom=0.02, kz=0.10, min_udzial=0.45, log=None, z_gora=False):
    """Punkty scian z CIAGLOSCI PIONOWEJ (3.12.2026, R2 - dla gestej chmury). Dawna metoda (pas 5-25 cm pod lokalnym
    sufitem + punkty 30-70 cm nizej) zalezala od gestosci i pod skosami oraz przy meblach zaznaczala cale plamy.
    Tu sciana = komorka rzutu (2 cm), w ktorej punkty zajmuja >= 45 % przedzialow wysokosci (co 10 cm) miedzy 0,3 m nad
    podloga a lokalnym sufitem/dachem (zajetosc liczona z sasiednimi komorkami - szum pomiaru rozklada lico na 2-3 komorki)
    i ktora ma punkty w gornych 40 cm pod sufitem. Mebel nie siega sufitu, lampa i skos dachu zajmuja 1-2 przedzialy,
    okno zostawia sciane nad i pod soba. Miara jest udzialem, nie liczba punktow - nie zalezy od gestosci chmury.
    Z komorek spelniajacych warunek zostaje rdzen (>= 35 % lokalnego maksimum liczby zajetych przedzialow) - cienkie lico.
    pas_z=(a, b): tylko komorki majace punkty w pasie a..b nad podloga (drzwi jako otwory). Zwraca N x 2.
    z_gora=True: zwraca tez komorki 'pionowe pod sufitem' (>= 3 z 5 przedzialow w gornych 50 cm) - nadproza drzwi i sciana
    nad szafa; same nie sa sciana (belki, zabudowy), ale lacza odcinki tej samej prostej (scal_odcinki, most=)."""
    S, o_s, kom_s, _ = M
    Q = P[(P[:, 2] > podl + 0.3)]
    if len(Q) < 100:
        return np.zeros((0, 2))
    o = Q[:, :2].min(0) - 0.2
    ij = np.floor((Q[:, :2] - o) / kom).astype(np.int64); sh = tuple((ij.max(0) + 3).tolist())
    # lokalny sufit kazdej komorki 2 cm (z mapy 15 cm)
    gx = np.clip(((np.arange(sh[0]) * kom + o[0] - o_s[0]) / kom_s).astype(int), 0, S.shape[0] - 1)
    gy = np.clip(((np.arange(sh[1]) * kom + o[1] - o_s[1]) / kom_s).astype(int), 0, S.shape[1] - 1)
    C = S[np.ix_(gx, gy)] - podl                                         # wysokosc sufitu nad podloga
    zb = np.floor((Q[:, 2] - podl) / kz).astype(np.int64)
    nb = int(np.nanmax(C) / kz) + 2
    ok = (zb >= 3) & (zb < nb) & (Q[:, 2] - podl < C[ij[:, 0], ij[:, 1]] - 0.03)
    Z3 = np.zeros(sh + (nb,), bool); Z3[ij[ok, 0], ij[ok, 1], zb[ok]] = True
    surowe = Z3.sum(2)                                                  # zajete przedzialy w samej komorce
    Zd = ndimage.maximum_filter(Z3, size=(3, 3, 1))                     # z sasiadami (+-2 cm)
    ile = Zd.sum(2).astype(np.float32)
    nb_lok = np.clip(np.floor((C - 0.03) / kz) - 3, 1, None)            # ile przedzialow miedzy 0,3 m a sufitem
    gb = np.clip(np.floor((C - 0.03) / kz).astype(int), 4, nb)          # gorne 4 przedzialy pod sufitem
    idx = np.clip(gb[:, :, None] - 1 - np.arange(4)[None, None, :], 0, nb - 1)
    gora = np.take_along_axis(Zd, idx, 2).sum(2)
    sc = (ile / nb_lok >= min_udzial) & (gora >= 2) & (nb_lok >= 6) & (surowe > 0)
    sc &= surowe >= 0.35 * ndimage.maximum_filter(np.where(sc, surowe, 0), 9)
    if pas_z is not None:
        a_, b_ = int(pas_z[0] / kz), int(np.ceil(pas_z[1] / kz))
        sc &= Zd[:, :, a_:b_].any(2)
    if log:
        log(f'  sciany z ciaglosci pionowej: {int(sc.sum())} komorek (2 cm)')
    A = np.argwhere(sc) * kom + o + kom / 2
    if z_gora:
        idx5 = np.clip(gb[:, :, None] - 1 - np.arange(5)[None, None, :], 0, nb - 1)
        g5 = (np.take_along_axis(Zd, idx5, 2).sum(2) >= 3) & (surowe > 0)
        return A, np.argwhere(g5) * kom + o + kom / 2
    return A


def skosy(P, podl, suf, kom=0.10):
    """Mapa wysokosci pod stropem/dachem kondygnacji. Gdy czesc pomieszczen jest nizsza niz plaski sufit (poddasze),
    zwraca slownik: powierzchnie wg PN-ISO 9836 (>= 2,20 m w 100 %, 1,40-2,20 m w 50 %, < 1,40 m pomijana),
    kubature, kontury 1,40 i 2,20 m. Bez skosow - None."""
    Q = P[(P[:, 2] > podl - 0.1) & (P[:, 2] < suf + 0.6)]
    Sm, o, _, znane = mapa_sufitu(Q, podl, kom)
    sh = Sm.shape
    ij = ((Q[:, :2] - o) / kom).astype(int)
    pod = np.zeros(sh, bool); f = np.abs(Q[:, 2] - podl) < 0.06; pod[ij[f, 0], ij[f, 1]] = True
    wnetrze = ndimage.binary_fill_holes(ndimage.binary_closing(pod, iterations=3))
    if (wnetrze & znane).sum() < 50:
        return None
    Hf = np.where(wnetrze, Sm - podl, np.nan)
    plaski = suf - podl
    nisko = np.nanmean(Hf[wnetrze] < plaski - 0.3)
    if nisko < 0.08:
        return None
    a = kom * kom
    w = Hf[wnetrze]
    A100, A50, A0 = float((w >= 2.2).sum() * a), float(((w >= 1.4) & (w < 2.2)).sum() * a), float((w < 1.4).sum() * a)
    from skimage.measure import find_contours
    kont = {}
    for prog in (1.4, 2.2):
        M = np.where(wnetrze, Hf, 0.0)
        kont[prog] = [c * kom + o + kom / 2 for c in find_contours(np.pad(M, 1), prog) if len(c) > 8]
        kont[prog] = [c - kom for c in kont[prog]]
    return {'pow_100': round(A100, 2), 'pow_50': round(A50, 2), 'pow_pominieta': round(A0, 2),
            'pow_uzytkowa_pn_iso_9836': round(A100 + 0.5 * A50, 2), 'pow_rzutu': round(A100 + A50 + A0, 2),
            'kubatura_m3': round(float(np.nansum(w) * a), 1), 'wys_max_m': round(float(np.nanmax(w)), 2),
            'kontury': kont}


def _dp(pts, tol, i0=0):
    """Douglas-Peucker: indeksy zostawionych wierzcholkow."""
    if len(pts) < 3:
        return [i0, i0 + len(pts) - 1]
    a, b = pts[0], pts[-1]; ab = b - a; L = np.hypot(*ab); r = pts - a
    d = np.abs(ab[0] * r[:, 1] - ab[1] * r[:, 0]) / L if L > 1e-9 else np.hypot(r[:, 0], r[:, 1])
    i = int(np.argmax(d))
    if d[i] <= tol:
        return [i0, i0 + len(pts) - 1]
    return _dp(pts[:i + 1], tol, i0)[:-1] + _dp(pts[i:], tol, i0 + i)


def kierunek_scian(sciany, tol=0.12, min_dl=0.6):
    """Dominujacy kierunek scian (rad, modulo 90 st.): kierunki glowne (PCA) punktow dlugich odcinkow polilinii."""
    a_, w_ = [], []
    for pl in sciany:
        pl = np.asarray(pl, float)
        if len(pl) < 3: continue
        ix = _dp(pl, tol)
        for i, j in zip(ix[:-1], ix[1:]):
            Q = pl[i:j + 1]; L = np.hypot(*(Q[-1] - Q[0]))
            if L < min_dl: continue
            if len(Q) >= 4:
                C = np.cov((Q - Q.mean(0)).T); ev, evec = np.linalg.eigh(C); u = evec[:, 1]
            else:                                          # polilinia juz uproszczona (szkielet) - kierunek z koncow
                u = (Q[-1] - Q[0]) / L
            a_.append(np.arctan2(u[1], u[0]) % (np.pi / 2)); w_.append(L)
    if not a_:
        return 0.0
    h, e = np.histogram(a_, bins=90, range=(0, np.pi / 2), weights=w_)
    h = np.convolve(np.r_[h[-3:], h, h[:3]], np.ones(5), 'same')[3:-3]
    k = int(np.argmax(h)); m = (np.abs(((np.array(a_) - (e[k] + e[1] / 2) + np.pi / 4) % (np.pi / 2)) - np.pi / 4) < np.radians(4))
    if m.any():                                            # srednia wazona w otoczeniu piku (bez skoku przez 0/90)
        d = ((np.array(a_)[m] - e[k] + np.pi / 4) % (np.pi / 2)) - np.pi / 4
        return float((e[k] + np.average(d, weights=np.array(w_)[m])) % (np.pi / 2))
    return float(e[k] + e[1] / 2)


def prostuj_sciany(sciany, kat=None, tol=0.10, max_odch=np.radians(15)):
    """Prostowanie scian rzutu L2 do dwoch glownych kierunkow budynku: polilinia dzielona na odcinki (Douglas-Peucker
    10 cm), odcinek bliski kierunkowi (+-15 st.) -> prosta o kierunku dokladnie rownoleglym/prostopadlym, polozona
    w sredniej punktow odcinka (odporne na szum), wierzcholki = przeciecia sasiednich prostych (narozniki proste).
    Odcinki ukosne (wykusz, skos) zostaja jak byly."""
    if kat is None:
        kat = kierunek_scian(sciany)
    kier = [np.array([np.cos(kat), np.sin(kat)]), np.array([-np.sin(kat), np.cos(kat)])]
    wyn = []
    for pl in sciany:
        pl = np.asarray(pl, float)
        if len(pl) < 2:
            continue
        ix = _dp(pl, tol)
        lin = []                                    # (punkt na prostej, kierunek, poczatek, koniec)
        for i, j in zip(ix[:-1], ix[1:]):
            Q = pl[i:j + 1]; a, b = Q[0], Q[-1]; d = b - a; L = np.hypot(*d)
            if L < 1e-6: continue
            u = d / L; best = None
            for v in kier:
                c = abs(float(u @ v))
                if c >= np.cos(max_odch) and (best is None or c > best[0]):
                    best = (c, v if u @ v > 0 else -v)
            if best:
                u = best[1]; m = Q.mean(0)
            else:
                m = (a + b) / 2
            lin.append((m, u, a, b))
        if not lin:
            continue
        rz = lambda m, u, x: m + u * float((x - m) @ u)
        pkt = [rz(lin[0][0], lin[0][1], lin[0][2])]
        for (m1, u1, a1, b1), (m2, u2, a2, b2) in zip(lin[:-1], lin[1:]):
            M = np.array([u1, -u2]).T
            if abs(np.linalg.det(M)) > 0.25:            # rozne kierunki - naroznik w przecieciu prostych
                t = np.linalg.solve(M, m2 - m1); X = m1 + u1 * t[0]
                if np.hypot(*(X - b1)) < 0.4:
                    pkt.append(X); continue
            pkt.append(rz(m1, u1, b1)); pkt.append(rz(m2, u2, a2))   # rownolegle (uskok) albo daleko
        pkt.append(rz(lin[-1][0], lin[-1][1], lin[-1][3]))
        P_ = [pkt[0]]
        for x in pkt[1:]:
            if np.hypot(*(x - P_[-1])) > 0.01:
                P_.append(x)
        Z = [P_[0]]                                     # wierzcholki na prostej (2 odcinki tej samej sciany) - usun
        for i in range(1, len(P_) - 1):
            a, b, c = Z[-1], P_[i], P_[i + 1]; ac = c - a; L = np.hypot(*ac)
            if L > 1e-9 and abs(ac[0] * (b - a)[1] - ac[1] * (b - a)[0]) / L < 0.01 and (b - a) @ (c - b) > 0:
                continue
            Z.append(b)
        Z.append(P_[-1])
        if len(Z) >= 2:
            wyn.append(np.array(Z))
    return wyn, kat


# ---------------------------------------------------------------------------------------------- sciany jako proste
# 3.12.2026 (prosba Piotra: "sciany, jedna prosta na sciane"): dotad szkielet rastra + prostowanie kazdej polilinii osobno
# dawal 150-260 krotkich odcinkow na kondygnacje. Tu proste wyznaczane globalnie z punktow scian. L2_SCIANY_PROSTE=0
# przywraca dawna metode.
def kierunek_punktow(W):
    """Dominujacy kierunek scian z samych punktow (modulo 90 st.): kat, przy ktorym histogramy wspolrzednych sa najostrzejsze."""
    best = None
    X = W - W.mean(0)
    for zakres, krok in (((0.0, 90.0), 1.0), (None, 0.1)):
        if zakres is None:
            zakres = (best[1] - 1.0, best[1] + 1.0)
        for a in np.arange(zakres[0], zakres[1] + 1e-9, krok):
            c, s = np.cos(np.radians(a)), np.sin(np.radians(a)); sc = 0.0
            for u in (X @ [c, s], X @ [-s, c]):
                h, _ = np.histogram(u, bins=np.arange(u.min(), u.max() + 0.04, 0.04)); sc += float((h.astype(float) ** 2).sum())
            if best is None or sc > best[0]:
                best = (sc, a)
    return np.radians(best[1] % 90.0)


def _proste_jeden_kierunek(W, kat=None, kom=0.02, min_dl=0.40, przerwa=0.16, pas=3, log=print):
    """W: punkty scian (N x 2, komorki rastra 2 cm). Zwraca (odcinki [(a, b)], kat, pokrycie):
    - uklad obrocony do kierunku scian; w kazdym pasie 3 wierszy rastra (6 cm) ciagi zajetych komorek wzdluz sciany
      (przerwy do 16 cm domykane) dluzsze niz 40 cm = kandydaci; sciana prostopadla daje ciag o dlugosci swojej
      grubosci, wiec odpada;
    - kandydaci z sasiednich wierszy pokrywajacy sie wzdluz sciany = ta sama sciana -> jedna prosta w medianie
      punktow (dwa lica cienkiej sciany, odlegle o >= 8 cm, zostaja osobno);
    - konce odcinkow dociagane do prostopadlych scian w zasiegu 25 cm (narozniki pod katem prostym).
    Punkty niepokryte (sciany ukosne) zostaja do dotychczasowej metody."""
    W = np.asarray(W, float)
    if kat is None:
        kat = kierunek_punktow(W)
    c, s = np.cos(kat), np.sin(kat); R = np.array([[c, s], [-s, c]])        # swiat -> uklad scian
    U = W @ R.T
    o = U.min(0) - 0.5
    ij = np.floor((U - o) / kom).astype(int); sh = ij.max(0) + 26
    G = np.zeros(sh, bool); G[ij[:, 0], ij[:, 1]] = True
    seg = []                                                               # (os, wspolrzedna poprzeczna, s0, s1)
    npr = int(round(przerwa / kom)); nmin = int(round(min_dl / kom))
    for os_ in (0, 1):                                                     # os_=0: sciany wzdluz osi 1 (stale x'), os_=1: wzdluz osi 0
        A = G if os_ == 0 else G.T
        B = ndimage.maximum_filter1d(A.astype(np.uint8), pas, axis=0).astype(bool)      # pas 3 wierszy
        B = ndimage.binary_closing(B, np.ones((1, npr + 1)))                             # domkniecie przerw wzdluz sciany
        lab, n = ndimage.label(B, structure=[[0, 0, 0], [1, 1, 1], [0, 0, 0]])           # ciagi w wierszach
        if not n:
            continue
        obj = ndimage.find_objects(lab)
        kand = []
        for k, sl in enumerate(obj):
            r = sl[0].start; a, b = sl[1].start, sl[1].stop
            if b - a >= nmin:
                zaj = int(A[max(0, r - 1):r + 2, a:b].any(0).sum())
                if zaj < 0.55 * (b - a):
                    continue
                # sciana jest CIENKA: obok niej (6-14 cm) przynajmniej z jednej strony ma byc pusto. Rozsiane plamy
                # (skosy, meble, kuchnia) maja podobne zapelnienie we wszystkich wierszach - odpadaja.
                g1 = A[max(0, r - 7):max(0, r - 3), a:b]; g2 = A[r + 4:r + 8, a:b]
                bok = min(g1.mean() if g1.size else 0.0, g2.mean() if g2.size else 0.0)
                srodek = A[max(0, r - 1):r + 2, a:b].mean()
                if srodek >= 3.0 * bok and bok < 0.12:
                    kand.append((r, a, b, zaj))
        kand.sort(key=lambda t: -t[3])
        uzyte = np.zeros(len(kand), bool)
        for i, (r, a, b, zaj) in enumerate(kand):                          # najdluzsze najpierw; sasiednie wiersze = ta sama sciana
            if uzyte[i]:
                continue
            uzyte[i] = True; a0, b0 = a, b; wiersze = [r]
            for j in range(i + 1, len(kand)):
                if uzyte[j]:
                    continue
                r2, a2, b2, _ = kand[j]
                if abs(r2 - r) <= 3 and min(b0, b2) - max(a0, a2) > 0.5 * min(b0 - a0, b2 - a2):
                    uzyte[j] = True; wiersze.append(r2)
                    if abs(r2 - r) <= 1:
                        a0, b0 = min(a0, a2), max(b0, b2)
            r0, r1 = min(wiersze) - 1, max(wiersze) + 2
            ii, jj = np.nonzero(A[max(0, r0):r1, a0:b0])
            if len(ii) < nmin // 2:
                continue
            # polozenie poprzeczne: mediana zajetych komorek liczona w kolumnach (kazdy cm sciany wazy tyle samo)
            poz = (np.median(ii) + max(0, r0) + 0.5) * kom + o[os_]
            seg.append([os_, float(poz), float(a0 * kom + o[1 - os_]), float(b0 * kom + o[1 - os_])])
    # dociaganie koncow do scian prostopadlych (narozniki, polaczenia T)
    for sg in seg:
        for kon in (2, 3):
            e = sg[kon]; best = None
            for t in seg:
                if t[0] == sg[0]:
                    continue
                d = t[1] - e                                               # prostopadla lezy na wspolrzednej t[1] wzdluz naszej osi
                if abs(d) <= 0.25 and t[2] - 0.25 <= sg[1] <= t[3] + 0.25:
                    if best is None or abs(d) < abs(best):
                        best = d
            if best is not None:
                sg[kon] = e + best
    for sg in seg:                                                         # i przedluzenie prostopadlej, jesli nie siega naroznika
        for t in seg:
            if t[0] == sg[0]:
                continue
            for kon in (2, 3):
                if abs(sg[kon] - t[1]) < 1e-6:
                    if sg[1] < t[2] and t[2] - sg[1] <= 0.25: t[2] = sg[1]
                    if sg[1] > t[3] and sg[1] - t[3] <= 0.25: t[3] = sg[1]
    out = []
    for os_, poz, s0, s1 in seg:
        if s1 - s0 < min_dl * 0.8:
            continue
        a = np.array([poz, s0]) if os_ == 0 else np.array([s0, poz]); b = np.array([poz, s1]) if os_ == 0 else np.array([s1, poz])
        out.append((a @ R, b @ R))                                         # uklad scian -> swiat (R ortogonalna: odwrotna = transpozycja)
    # pokrycie: jaki ulamek punktow lezy do 6 cm od ktoregos odcinka
    pok = np.zeros(len(W), bool)
    for os_, poz, s0, s1 in seg:
        pok |= (np.abs(U[:, os_] - poz) < 0.06) & (U[:, 1 - os_] > s0 - 0.05) & (U[:, 1 - os_] < s1 + 0.05)
    return out, kat, pok


def _liniowe(R, promien=0.25, stosunek=12.0):
    """Punkty, ktorych otoczenie (25 cm) jest wydluzone - leza na scianie, a nie w rozsianej plamie."""
    from scipy.spatial import cKDTree
    if len(R) < 20:
        return np.zeros(len(R), bool)
    # 4.12.2026: wektorowo (dawniej np.cov + eigvalsh w petli po punktach - 10 s na kondygnacje); wynik ten sam:
    # kowariancja 2x2 z sum po sasiadach (wzgledem punktu srodkowego), wartosci wlasne wzorem
    kd = cKDTree(R); ok = np.zeros(len(R), bool)
    nb = kd.query_ball_point(R, promien)
    ln = np.fromiter((len(x) for x in nb), np.int64, len(nb))
    m = ln >= 8
    if not m.any():
        return ok
    ii = np.flatnonzero(m); lm = ln[m]
    fl = np.fromiter((j for i in ii for j in nb[i]), np.int64, int(lm.sum()))
    D = R[fl, :2] - np.repeat(R[ii, :2], lm, axis=0)
    st = np.concatenate([[0], np.cumsum(lm)[:-1]])
    sx, sy = np.add.reduceat(D[:, 0], st), np.add.reduceat(D[:, 1], st)
    sxx, syy, sxy = np.add.reduceat(D[:, 0] ** 2, st), np.add.reduceat(D[:, 1] ** 2, st), np.add.reduceat(D[:, 0] * D[:, 1], st)
    n = lm.astype(float)
    a_ = (sxx - sx * sx / n) / (n - 1); c_ = (syy - sy * sy / n) / (n - 1); b_ = (sxy - sx * sy / n) / (n - 1)
    sr = (a_ + c_) / 2; r_ = np.sqrt(np.maximum(((a_ - c_) / 2) ** 2 + b_ ** 2, 0))
    ok[ii] = (sr + r_) > stosunek * np.maximum(sr - r_, 1e-8)
    return ok


def _odl_od_odcinkow(P, odc):
    d = np.full(len(P), np.inf)
    for a, b in odc:
        ab = b - a; L2 = float(ab @ ab)
        t = np.clip(((P - a) @ ab) / max(L2, 1e-12), 0, 1)
        d = np.minimum(d, np.hypot(*(P - (a + t[:, None] * ab)).T))
    return d


def sciany_proste(W, kat=None, log=print, **kw):
    """Jedna prosta na sciane. Najpierw glowny kierunek budynku; potem - jesli zostaly niepokryte punkty ukladajace sie
    w linie o innym kierunku (drugie skrzydlo budynku, sciana ukosna, mapa lekko wygieta) - kolejne przebiegi na tych
    punktach z ich wlasnym kierunkiem. Krotkie 'schodki' pierwszego przebiegu lezace na dluzszym odcinku innego kierunku
    sa usuwane."""
    W = np.asarray(W, float)
    out, kat, pok = _proste_jeden_kierunek(W, kat, **kw)
    grupy = [(kat, out)]
    for _ in range(2):
        # kandydaci: punkty niepokryte oraz pokryte tylko krotkimi schodkami (ta sama sciana widziana pod zlym katem)
        krotkie = [(a, b) for a, b in out if np.hypot(*(b - a)) < 1.5]
        dlugie = [(a, b) for a, b in out if np.hypot(*(b - a)) >= 1.5]
        przy_dlugich = _odl_od_odcinkow(W, dlugie) < 0.06 if dlugie else np.zeros(len(W), bool)
        m2 = ~przy_dlugich
        R = W[m2]; lin = _liniowe(R)
        if lin.sum() < 150:
            break
        # kierunek z histogramu lokalnych kierunkow (PCA 25 cm) punktow liniowych - bez kierunkow juz uzytych
        from scipy.spatial import cKDTree
        kd = cKDTree(R); kk = []
        for i in np.flatnonzero(lin)[::3]:
            nb = kd.query_ball_point(R[i], 0.3)
            ev, evec = np.linalg.eigh(np.cov((R[nb] - R[nb].mean(0)).T)); u = evec[:, 1]
            kk.append(np.arctan2(u[1], u[0]) % (np.pi / 2))
        kk = np.array(kk)
        # 3.12.2026 (Piotr: "klin" - sciany rozchodzace sie wachlarzem): kierunek rozniacy sie o kilka stopni od juz uzytego to nie
        # inna sciana, tylko przekatna przez grubosc tej samej (pas punktow 10 cm na 1,5 m = 4 st.). Kolejny kierunek tylko
        # dla scian naprawde ukosnych (>= 8 st.); L2_SCIANY_KAT_MIN zmienia prog.
        kat_min = np.radians(float(os.environ.get('L2_SCIANY_KAT_MIN', '8')))
        for q, _ in grupy:
            kk = kk[np.abs(((kk - q + np.pi / 4) % (np.pi / 2)) - np.pi / 4) > kat_min]
        if len(kk) < 40:
            break
        h, e = np.histogram(kk, bins=90, range=(0, np.pi / 2)); hs = np.convolve(np.r_[h[-3:], h, h[:3]], np.ones(5), 'same')[3:-3]
        j = int(np.argmax(hs))
        if hs[j] < max(20, 0.2 * len(kk)):
            break
        sel = np.abs(((kk - (e[j] + e[1] / 2) + np.pi / 4) % (np.pi / 2)) - np.pi / 4) < np.radians(2.5)
        k2 = float((e[j] + e[1] / 2 + np.mean(((kk[sel] - (e[j] + e[1] / 2) + np.pi / 4) % (np.pi / 2)) - np.pi / 4)) % (np.pi / 2))
        o2, _, p2 = _proste_jeden_kierunek(W[m2], k2, **kw)
        # sciana ukosna jest dluga i cienka; przekatne przez grube plamy punktow sa krotkie - nowy kierunek tylko, gdy ma
        # odcinki >= 2 m o lacznej dlugosci >= 5 m, i tylko jego odcinki >= 1,5 m
        o2 = [(a, b) for a, b in o2 if np.hypot(*(b - a)) >= 1.5]
        if sum(np.hypot(*(b - a)) for a, b in o2 if np.hypot(*(b - a)) >= 2.0) < 5.0:
            break
        # schodki glownego kierunku lezace na dluzszym odcinku nowego kierunku - precz
        zost = []
        for a, b in out:
            L = np.hypot(*(b - a))
            if L < 1.5 and _odl_od_odcinkow(np.array([a, b, (a + b) / 2]), [o for o in o2 if np.hypot(*(o[1] - o[0])) > L]).max() < 0.10:
                continue
            zost.append((a, b))
        out = zost + o2; grupy.append((k2, o2))
        pok = _odl_od_odcinkow(W, out) < 0.06
    log(f'sciany proste: {len(out)} odcinkow, kierunki {[round(float(np.degrees(q)), 1) for q, _ in grupy]} st., pokrycie punktow scian {pok.mean() * 100:.0f} %')
    return out, kat, pok


def scal_odcinki(odc, tol_poprz=0.04, przerwa=0.30, tol_kat=1.5, min_samotny=0.8, styk=0.20, log=print, most=None, most_max=4.0):
    """Porzadkowanie odcinkow scian (3.12.2026, R2): (1) odcinki lezace na tej samej prostej (kierunek do 1,5 st.,
    przesuniecie poprzeczne do 4 cm) z przerwa do 30 cm albo zachodzace na siebie -> jeden odcinek w sredniej wazonej
    dlugoscia; (2) krotkie (< 0,8 m) odcinki, ktorych zaden koniec nie styka sie (20 cm) z innym odcinkiem - usuwane
    (pojedyncze kreski od mebli, skosow, odbic). most = punkty 'pionowe pod sufitem' (nadproza, sciana nad szafa): przerwa
    do 4 m miedzy odcinkami tej samej prostej jest zamykana, gdy >= 70 % jej dlugosci ma takie punkty do 5 cm od prostej -
    sciana biegnie nad drzwiami i za szafa, a otwor wykrywaja potem promienie. Zwraca liste (a, b)."""
    kd_most = None
    if most is not None and len(most) > 10:
        from scipy.spatial import cKDTree
        kd_most = cKDTree(np.asarray(most, float))
    def zmostkowana(p_, q_):
        L_ = float(np.hypot(*(q_ - p_)))
        if kd_most is None or L_ > most_max:
            return False
        if L_ < 0.05:
            return True
        X = p_ + (q_ - p_) * ((np.arange(max(2, int(L_ / 0.04))) + 0.5) / max(2, int(L_ / 0.04)))[:, None]
        d_, _ = kd_most.query(X, distance_upper_bound=0.05)
        return float(np.isfinite(d_).mean()) >= 0.7
    S = [(np.asarray(a, float), np.asarray(b, float)) for a, b in odc if np.hypot(*(np.asarray(b, float) - np.asarray(a, float))) > 1e-6]
    if len(S) < 2:
        return S
    zmiana = True
    while zmiana:
        zmiana = False
        S.sort(key=lambda q: -np.hypot(*(q[1] - q[0])))
        uz = [False] * len(S); out = []
        for i, (a, b) in enumerate(S):
            if uz[i]:
                continue
            uz[i] = True
            L = np.hypot(*(b - a)); t = (b - a) / L; n = np.array([-t[1], t[0]])
            s0, s1 = 0.0, L; sw = L; sd = 0.0                               # zakres wzdluz, suma wag, suma przesuniec
            dalej = True
            while dalej:
                dalej = False
                for j, (c, d) in enumerate(S):
                    if uz[j]:
                        continue
                    Lj = np.hypot(*(d - c)); tj = (d - c) / Lj
                    if abs(float(t @ tj)) < np.cos(np.radians(tol_kat)):
                        continue
                    dc, dd = float((c - a) @ n), float((d - a) @ n)
                    if max(abs(dc - sd / sw), abs(dd - sd / sw)) > tol_poprz:
                        continue
                    u = sorted([float((c - a) @ t), float((d - a) @ t)])
                    if u[0] > s1 + przerwa or u[1] < s0 - przerwa:
                        off_ = n * (sd / sw)                                # dalej niz 30 cm: tylko przez nadproze / sciane nad meblem
                        if u[0] > s1 and not zmostkowana(a + t * s1 + off_, a + t * u[0] + off_):
                            continue
                        if u[1] < s0 and not zmostkowana(a + t * u[1] + off_, a + t * s0 + off_):
                            continue
                    uz[j] = True; s0, s1 = min(s0, u[0]), max(s1, u[1]); sd += (dc + dd) / 2 * Lj; sw += Lj
                    dalej = True; zmiana = True
            off = n * (sd / sw)
            out.append((a + t * s0 + off, a + t * s1 + off))
        S = out
    # samotne krotkie
    kon = np.array([p_ for q in S for p_ in q])
    zost = []
    for i, (a, b) in enumerate(S):
        if np.hypot(*(b - a)) >= min_samotny:
            zost.append((a, b)); continue
        inne = [q for j, q in enumerate(S) if j != i]
        if inne and min(_odl_od_odcinkow(np.array([a]), inne)[0], _odl_od_odcinkow(np.array([b]), inne)[0]) <= styk:
            zost.append((a, b))
    log(f'  porzadkowanie odcinkow: {len(odc)} -> {len(S)} po scaleniu -> {len(zost)} bez samotnych krotkich')
    return zost


POZ = {}                              # nr kondygnacji -> [a, b, x0, y0] poziomowania (z -= a(x-x0)+b(y-y0)) dla 3D


def _plaszczyzna(Pk, zc, trl):
    """Plaszczyzna z = a(x-x0) + b(y-y0) + c wokol poziomu zc (pas +-6 cm, potem dobieranie punktow wokol dopasowania)."""
    from scipy.spatial import cKDTree
    kd = cKDTree(trl[::max(1, len(trl) // 400)]) if trl is not None and len(trl) else None
    def wybierz(m_):
        Q = Pk[m_]
        if kd is not None and len(Q):
            dd, _ = kd.query(Q[:, :2], distance_upper_bound=4.0); Q = Q[np.isfinite(dd)]
        return Q[np.random.default_rng(0).choice(len(Q), min(len(Q), 60000), replace=False)] if len(Q) else Q
    Q = wybierz(np.abs(Pk[:, 2] - zc) < 0.06)
    if len(Q) < 2000:
        return None
    x0, y0 = Q[:, 0].mean(), Q[:, 1].mean()
    for it in range(3):
        m = np.ones(len(Q), bool)
        for _ in range(4):
            A = np.c_[Q[m, 0] - x0, Q[m, 1] - y0, np.ones(m.sum())]
            (a, b, c), *_ = np.linalg.lstsq(A, Q[m, 2], rcond=None)
            r = Q[:, 2] - (a * (Q[:, 0] - x0) + b * (Q[:, 1] - y0) + c)
            m = np.abs(r) < max(0.01, 2.5 * np.std(r[m]))
        if it < 2:
            Q = wybierz(np.abs(Pk[:, 2] - (a * (Pk[:, 0] - x0) + b * (Pk[:, 1] - y0) + c)) < 0.06)
            if len(Q) < 2000:
                return None
    if m.sum() < 1500 or min(np.ptp(Q[m, :2], 0)) < 2.0:
        return None
    return float(a), float(b), float(x0), float(y0)


def poziomuj(Pk, podl, suf, trl=None, min_kat=0.05, max_kat=3.0, zgodnosc=0.35):
    """Przechyl kondygnacji: plaszczyzny sufitu i podlogi dopasowane osobno; poprawiamy tylko, gdy obie sa i zgadzaja
    sie (roznica nachylen < 0,35 st.) - wtedy srednia. Na poddaszu (skosy przy plaskim sufice) albo przy falowaniu
    podlogi sufit i podloga sie nie zgadzaja -> bez poprawki (bezpieczniej). Zwraca (a, b, x0, y0, kat_st, opis) albo None."""
    S_ = _plaszczyzna(Pk, suf, trl); F_ = _plaszczyzna(Pk, podl, trl)
    kat = lambda p: float(np.degrees(np.arctan(np.hypot(p[0], p[1]))))
    roz = float(np.degrees(np.arctan(np.hypot(S_[0] - F_[0], S_[1] - F_[1])))) if (S_ and F_) else None
    if not S_ or not F_ or roz > zgodnosc:
        # 2.12.2026 (zalecenie 1-2): odniesieniem jest SUFIT - L2 widzi go wszedzie, podloge slabo i z fala. Gdy podlogi
        # brak albo sie nie zgadza, poziomujemy samym sufitem (dopasowanie wymaga plaskiej czesci >= 2 m w obu kierunkach).
        if S_ and min_kat <= kat(S_) <= max_kat and os.environ.get('L2_POZIOM_SUFIT', '1') != '0':
            return S_[0], S_[1], S_[2], S_[3], kat(S_), (f'sam sufit {kat(S_):.2f} st.' + (f', podloga {kat(F_):.2f} st. niezgodna' if F_ else ', podlogi brak'))
        print('  poziomowanie: ' + ('brak sufitu' if not S_ else f'sufit {kat(S_):.2f} st. poza zakresem') + ' - bez poprawki')
        return None
    a, b = (S_[0] + F_[0]) / 2, (S_[1] + F_[1]) / 2; x0, y0 = (S_[2] + F_[2]) / 2, (S_[3] + F_[3]) / 2
    k = float(np.degrees(np.arctan(np.hypot(a, b))))
    if not min_kat <= k <= max_kat:
        return None
    return a, b, x0, y0, k, f'sufit {kat(S_):.2f}, podloga {kat(F_):.2f} st.'


WYR = {}                              # nr kondygnacji -> (obrot st., os [x, y]) z wyrownania do parteru (dla podgladu 3D)
KAT_OST = [None]                      # kierunek scian ostatnio liczonej kondygnacji (rad, mod 90 st.)


def rzut_kondygnacji(P, podl, suf, siatka, bez_otworow=False, sk=None, pr=None):
    MOST = None
    """Sciany, ciecie 1 m i otwory jednej kondygnacji (P - punkty tej kondygnacji)."""
    try:
        if os.environ.get('L2_SCIANY_PION', '1') != '0':
            A, MOST = punkty_scian_pion(P, podl, mapa_sufitu(P, podl), log=print, z_gora=True)
            if len(A) < 300:
                A = punkty_scian(P, podl, mapa_sufitu(P, podl)); MOST = None
        else:
            A = punkty_scian(P, podl, mapa_sufitu(P, podl))       # sciany dochodzace do sufitu/dachu (bez szaf, lamp)
    except Exception as e:
        print('sciany wg mapy sufitu pominiete:', e); A = np.zeros((0, 2))
    if len(A) < 100:
        A = P[(P[:, 2] > suf - 0.45) & (P[:, 2] < suf - 0.15), :2]      # zapas: pas pod plaskim sufitem
    B = P[(P[:, 2] > podl + 1.0) & (P[:, 2] < podl + 1.2), :2]       # ciecie 1 m
    if len(A) < 100:
        A = P[(P[:, 2] > podl + 1.6) & (P[:, 2] < podl + 2.0), :2]  # niski sufit / brak sufitu - pas 1,6-2,0 m
    G0, oa = raster(A, siatka, 1)
    ij = ((A - oa) / siatka).astype(int); H = np.zeros(G0.shape, int); np.add.at(H, (ij[:, 0], ij[:, 1]), 1)
    prog = max(1, int(np.percentile(H[H > 0], 30)))
    Ga = ndimage.binary_closing(H >= prog, np.ones((3, 3)))        # rzadkie punkty sciany -> ciagla linia
    from skimage.morphology import remove_small_objects
    Ga = remove_small_objects(Ga, max_size=12) & (H > 0)
    ia, ja = np.nonzero(Ga); Wp = np.stack([ia, ja], 1) * siatka + oa + siatka / 2
    sciany = []
    try:
        from eksport_dxf import szkielet
        sciany = szkielet(Wp, kom=0.03, katy=False)
    except Exception as e:
        print('szkielet scian pominiety:', e)
    surowe = sciany
    if sciany and os.environ.get('L2_PROSTUJ', '1') != '0':
        try:
            sciany, kat = prostuj_sciany(sciany)
            KAT_OST[0] = kat
            print(f'sciany wyprostowane do kierunku {np.degrees(kat):.1f} st. ({len(surowe)} polilinii)')
        except Exception as e:
            print('prostowanie scian pominiete:', e); sciany = surowe
    dawne = sciany
    if len(Wp) >= 200 and os.environ.get('L2_SCIANY_PROSTE', '1') != '0':
        try:
            odc, kat, _ = sciany_proste(Wp)
            if os.environ.get('L2_SCAL_ODCINKI', '1') != '0':
                odc = scal_odcinki(odc, most=MOST)
            if sum(np.hypot(*(b - a)) for a, b in odc) >= 4.0:
                sciany = [np.array([a, b]) for a, b in odc]; KAT_OST[0] = kat
                print(f'  (dawna metoda: {len(dawne)} polilinii, {sum(len(pl) - 1 for pl in dawne)} odcinkow)')
        except Exception as e:
            print('sciany proste pominiete:', e); sciany = dawne
    ot, przejscia = [], []
    if not bez_otworow:
        sc_ot = sciany if sciany is not dawne else surowe
        if pr is not None and os.environ.get('L2_OTWORY_PROMIENIE', '1') != '0':
            # R3 (3.12.2026): otwory z promieni - promien, ktory przeszedl przez plaszczyzne sciany, dowodzi otworu
            try:
                import l2_promienie as PRM
                wszystkie = PRM.otwory_z_promieni(pr, sc_ot, podl, suf)
                ot = [o for o in wszystkie if o['typ'] in ('okno', 'drzwi')]
                przejscia = [o for o in wszystkie if o['typ'] == 'przejscie']
            except Exception as e:
                print('otwory z promieni pominiete:', e); pr = None
        if pr is None or os.environ.get('L2_OTWORY_PROMIENIE', '1') == '0':
            ot = otwory(P, sc_ot, podl, suf)
    return {'Wp': Wp, 'A': A, 'B': B, 'sciany': sciany, 'sciany_surowe': surowe, 'sciany_dawne': dawne, 'otwory': ot, 'przejscia': przejscia}


def sale_l2(plik_zn, trasa, zt):
    """Znaczniki "Jestem tu" (SALA <nazwa>) z rejestratora -> punkty na trasie tej kondygnacji (czas maliny w ns =
    czas trasy w s; trasa z l2_trasa.py). Zwraca liste {'rodzaj':'sala','opis','x','y'}."""
    if not plik_zn or not os.path.exists(plik_zn) or trasa is None:
        return []
    wyn = []
    for l in open(plik_zn, encoding='utf-8'):
        k = l.rstrip('\n').split('\t')
        if len(k) < 2 or not k[0].isdigit() or not k[1].startswith('SALA'):
            continue
        t = int(k[0]) / 1e9; nz = (k[1][4:].strip() or (k[2] if len(k) > 2 else '')).strip()
        if not (trasa[0, 0] - 2 <= t <= trasa[-1, 0] + 2):
            continue
        i = int(np.clip(np.searchsorted(trasa[:, 0], t), 0, len(trasa) - 1))
        if zt is not None and abs(trasa[i, 3] - zt) > 0.8:          # znacznik z innej kondygnacji
            continue
        wyn.append({'rodzaj': 'sala', 'opis': nz, 'x': float(trasa[i, 1]), 'y': float(trasa[i, 2])})
    return wyn


def pomieszczenia_kondygnacji(r, trasa, plik_zn=None, log=print):
    """Podzial kondygnacji L2 na pomieszczenia tym samym algorytmem co D500 (mapa/pomieszczenia.py): przeszkody = tylko
    sciany dochodzace do sufitu (bez szaf), trasa operatora = punkty widzenia. Na poddaszu powierzchnia kazdego
    pomieszczenia takze wg PN-ISO 9836 (z mapy wysokosci pod dachem) i kubatura z rzeczywistej wysokosci."""
    import pomieszczenia as PM
    zt = r.get('zt')
    if trasa is not None:
        tk = trasa if zt is None else trasa[np.abs(trasa[:, 3] - zt) < 0.8]
        tr = tk[:, 1:3]
    else:
        tr = np.zeros((0, 2))
    if len(tr) < 10:                                         # bez trasy: srodek kazdej wolnej przestrzeni nie jest znany
        log(f'kondygnacja {r["nr"]}: brak trasy - pomieszczenia pominiete'); return None
    # przeszkody do podzialu: sciany dochodzace do sufitu (bez szaf, lamp), ale ich punkty z pasa 1,0-1,9 m nad podloga -
    # wtedy drzwi sa otworami z osciezami (jak w D500), a nie zamkniete nadprozem
    try:
        if os.environ.get('L2_POM_PION', '0') == '1':                  # proba 3.12: scisle sciany zlewaly pomieszczenia (7 -> 5)
            A = punkty_scian_pion(r['P'], r['podl'], mapa_sufitu(r['P'], r['podl']), pas_z=(1.0, 1.9))
        else:
            A = punkty_scian(r['P'], r['podl'], mapa_sufitu(r['P'], r['podl']), pas_z=(1.0, 1.9))
    except Exception:
        A = r.get('A', r['Wp'])
    # rdzen sciany: komorki 2 cm z liczba punktow >= 35 % lokalnego maksimum (szum L2 2-3 cm rozmywa lico; ogon rozkladu
    # pogrubialby sciany i zmniejszal pomieszczenia)
    q = np.round(A / 0.02).astype(np.int64); q0 = q.min(0); sh = tuple((q.max(0) - q0 + 1).tolist())
    Hc = np.zeros(sh, np.int32); np.add.at(Hc, (q[:, 0] - q0[0], q[:, 1] - q0[1]), 1)
    rdzen = (Hc >= 2) & (Hc >= 0.35 * ndimage.maximum_filter(Hc, 9))     # >= 2 pkt: samotny punkt nie jest sciana
    A = (np.argwhere(rdzen) + q0) * 0.02
    k = {'nr': r['nr'], 'chmura_cm': np.round(A * 100).astype(int).ravel().tolist(), 'lico_m': 0.04,
         'sciany': [np.asarray(pl).tolist() for pl in r['sciany']], 'trasa': tr[::3].tolist(),
         'wysokosc_m': round(float(r['wys']), 2), 'wysokosc_zrodlo': 'L2: podloga i sufit z chmury',
         'znaczniki': sale_l2(plik_zn, trasa, zt)}
    w = PM.podziel(k, log)
    w['nr'] = r['nr']
    # 7.12.2026: pomieszczenia z linii scian rzutu (proste boki do lica, jak w "Popraw pomieszczenia"); podzial z rastra
    # (watershed) zostaje tylko jako podpowiedz, gdzie w przerwach linii sa osobne pokoje. L2_POM_LINIE=0 = jak dawniej.
    if os.environ.get('L2_POM_LINIE', '1') != '0' and r.get('sciany') and w.get('pomieszczenia'):
        try:
            import l2_pom_edycja as PE
            PLk = {'nr': r['nr'], 'podl': r['podl'], 'wys': r['wys'], 'sciany': [np.asarray(pl).tolist() for pl in r['sciany']],
                   'min': r['P'][:, :2].min(0).tolist(), 'max': r['P'][:, :2].max(0).tolist()}
            Dk = PE.dane_kond(r['P'], PLk)
            Dk['drz'] = [[o['x0'], o['y0'], o['x1'], o['y1'], o.get('szer', 9.9), o.get('typ', 'przejscie')]
                         for o in list(r.get('otwory', [])) + list(r.get('przejscia', [])) if o.get('typ', 'przejscia') != 'okno' and 'x0' in o]
            nowe, dom = PE.pom_auto(PLk, Dk, w['pomieszczenia'], tr, log=log)
            pw_n = sum(p['pow_m2'] for p in nowe); pw_s = sum(p['pow_m2'] for p in w['pomieszczenia'])
            if nowe and pw_n > 1.4 * pw_s + 10:
                # 7.12.2026: nagranie z zewnatrz (test 5: 603 m2 zamiast ok. 100) - obszary z linii obejmuja podworko
                log(f'pomieszczenia z linii scian odrzucone: {pw_n:.0f} m2 wobec {pw_s:.0f} m2 z rastra (nagranie z zewnatrz?)'); nowe = []
            if nowe:
                w['pomieszczenia_raster'] = w['pomieszczenia']; w['pomieszczenia'] = nowe; w['domkniecia'] = dom
                for d_ in w.get('drzwi', []):                   # numery pokoi z podzialu rastrowego juz nie pasuja
                    d_['a'] = d_['b'] = None
        except Exception as e:
            log(f'pomieszczenia z linii scian pominiete ({e}) - zostaje podzial z rastra')
    # wysokosc kazdego pomieszczenia z mapy sufitu (mediana), skosy wg PN-ISO 9836
    try:
        from matplotlib.path import Path
        S_, o, kom, _ = mapa_sufitu(r['P'], r['podl'], 0.10)
        ii, jj = np.mgrid[0:S_.shape[0], 0:S_.shape[1]]
        C = np.c_[ii.ravel(), jj.ravel()] * kom + o + kom / 2
        H = (S_ - r['podl']).ravel()
        for p in w['pomieszczenia']:
            m = Path(np.asarray(p['obrys'])).contains_points(C)
            if m.sum() < 5:
                continue
            h = H[m]; a = kom * kom; skala = p['pow_m2'] / (m.sum() * a)     # raster -> dokladny obrys
            p['wys_m'] = round(float(np.median(h)), 2)
            p['kub_m3'] = round(float(np.sum(np.clip(h, 0, None)) * a * skala), 1)
            if np.mean(h < r['wys'] - 0.3) > 0.08:                          # pomieszczenie pod skosem
                A100 = float((h >= 2.2).sum() * a * skala); A50 = float(((h >= 1.4) & (h < 2.2)).sum() * a * skala)
                p['pow_pn_iso_9836'] = round(A100 + 0.5 * A50, 2)
                p['pow_ponizej_1_40'] = round(float((h < 1.4).sum() * a * skala), 2)
                p['wys_max_m'] = round(float(np.percentile(h, 98)), 2)
    except Exception as e:
        log(f'wysokosci pomieszczen pominiete: {e}')
    return w


OBROT_G = [0.0]   # obrot calego rzutu (st., wokol 0,0) - zapisywany w plan.json dla 3D i narzedzi (l2_ciecia.chmura)


def cKDTree_(X):
    from scipy.spatial import cKDTree
    return cKDTree(X)


def zapisz_plan(wyj, wyniki, dxs, trasa=None):
    """plan.json dla interaktywnego planu w przegladarce (bez przesuniec dx - uklad chmury; dx podany osobno,
    zeby przekroje mozna bylo dorysowac do rzut.dxf w tym samym miejscu)."""
    import json
    zaokr = lambda A, n=3: np.round(np.asarray(A, float), n).tolist()
    kd = []
    for r, dx in zip(wyniki, dxs):
        Gb, ob = raster(r['B'], 0.04, 1); ib, jb = np.nonzero(Gb)
        B = np.stack([ib, jb], 1) * 0.04 + ob + 0.02 if len(ib) else np.zeros((0, 2))
        pom = []
        for p in (r.get('pom') or {}).get('pomieszczenia', []):
            pom.append({k: (zaokr(p[k], 3) if k in ('obrys', 'srodek') else p.get(k)) for k in
                        ('nr', 'nazwa', 'typ', 'pow_m2', 'wys_m', 'kub_m3', 'ocena', 'obrys', 'srodek', 'pow_pn_iso_9836') if k in p})
        kd.append({'nr': r['nr'], 'nazwa': r.get('nazwa') or '', 'wyr': WYR.get(r['nr']), 'poz': POZ.get(r['nr']), 'podl': round(r['podl'], 3), 'suf': round(r['suf'], 3), 'wys': round(r['wys'], 3), 'zt': r['zt'], 'dx': round(float(dx), 3),
                   'min': zaokr(r['P'][:, :2].min(0), 2), 'max': zaokr(r['P'][:, :2].max(0), 2),
                   'sciany': [zaokr(pl, 3) for pl in r['sciany']], 'sciany_pkt': zaokr(r['Wp'][::2], 2), 'ciecie_1m': zaokr(B, 2),
                   'otwory': [{k: (round(float(v), 3) if isinstance(v, (float, np.floating)) else v) for k, v in o.items()} for o in r['otwory']],
                   'przejscia': [{k: (round(float(v), 3) if isinstance(v, (float, np.floating)) else v) for k, v in o.items()} for o in r.get('przejscia', [])],
                   'pomieszczenia': pom, 'pom_domkniecia': (r.get('pom') or {}).get('domkniecia', []),
                   'teren': {k_: v_ for k_, v_ in r['teren'].items() if not k_.startswith('_')} if r.get('teren') else None,
                   'skosy': {str(k): [zaokr(c[::2], 2) for c in v] for k, v in (r['sk'] or {}).get('kontury', {}).items()} if r['sk'] else {}})
    tr = []
    if trasa is not None:
        T = trasa[::max(1, len(trasa) // 4000)]
        zts = [r['zt'] for r in wyniki]
        for t, x, y, z in T[:, :4]:
            k = int(np.argmin([abs(z - q) if q is not None else 0 for q in zts])) if any(q is not None for q in zts) else 0
            tr.append([round(float(t), 2), round(float(x), 2), round(float(y), 2), round(float(z), 2), k])
    with open(os.path.join(wyj, 'plan.json'), 'w', encoding='utf-8') as f:
        json.dump({'wersja': 1, 'obrot': OBROT_G[0], 'kondygnacje': kd, 'trasa': tr}, f, ensure_ascii=False, separators=(',', ':'))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd'); ap.add_argument('wyjscie')
    ap.add_argument('--siatka', type=float, default=0.02)
    ap.add_argument('--trasa', help='trasa.csv z l2_trasa.py - podzial nagrania na kondygnacje')
    ap.add_argument('--bez-otworow', action='store_true', help='nie szukaj okien i drzwi')
    ap.add_argument('--znaczniki', help='znaczniki.txt z rejestratora (SALA <nazwa> -> nazwy pomieszczen)')
    ap.add_argument('--bez-pomieszczen', action='store_true')
    a = ap.parse_args()
    os.makedirs(a.wyjscie, exist_ok=True)
    P = czytaj_pcd(a.pcd)
    P = P[np.isfinite(P).all(1)]
    n0 = len(P); P = odszumiaj(P)
    print(f'chmura: {len(P)} punktow (odosobnionych usunietych {n0 - len(P)}), zakres {np.ptp(P, 0).round(1).tolist()} m')
    TR = czytaj_trase(a.trasa)
    rp = os.path.join(a.wyjscie, 'kondygnacje_reczne.json')        # korekty z przegladarki (dalmierz, obrot, nazwy)
    RK = {}
    if os.path.exists(rp):
        import json as _j
        try:
            RK = _j.load(open(rp, encoding='utf-8'))
        except ValueError:
            RK = {}
    OBROT = float(RK.get('obrot') or 0.0)
    OBROT_G[0] = OBROT
    if OBROT:                                                       # obrot calego rzutu wokol (0,0) - plan.json, DXF i trasa razem
        c_, s_ = np.cos(np.radians(OBROT)), np.sin(np.radians(OBROT)); Rm = np.array([[c_, -s_], [s_, c_]])
        P[:, :2] = P[:, :2] @ Rm.T
        if TR is not None:
            TR = TR.copy(); TR[:, 1:3] = TR[:, 1:3] @ Rm.T
        print(f'rzut obrocony o {OBROT:+.2f} st.')
    PRM_ = None                                                     # promienie pomiarow (l2_petle.gesta_chmura) - obok chmury
    try:
        import l2_promienie as PRM
        PRM_ = PRM.wczytaj(os.path.join(os.path.dirname(os.path.abspath(a.pcd)), 'promienie.npz'))
        if PRM_ is not None:
            if OBROT:
                PRM_ = PRM.przeksztalc(PRM_, Rm)
            print(f'promienie: {len(PRM_[0])}')
    except Exception as e:
        print('promienie pominiete:', e); PRM_ = None
    # 18.12.2026: nagranie na zewnatrz (Piotr: teren - inny algorytm niz wnetrze). Plan terenu: dom, ogrodzenie, zielen, grunt; bez
    # pomieszczen (widok przez okna i brame dawal falszywe) - wnetrze z osobnego nagrania albo po przelaczeniu na 'wnetrze'. kondygnacje_reczne.json 'tryb':
    # 'teren' / 'wnetrze' wymusza; bez wpisu - automat (ponad polowa drogi bez sufitu nad glowa).
    TER, WEW = None, True
    if TR is not None and os.environ.get('L2_PLAN_TEREN', '1') != '0' and RK.get('tryb') != 'wnetrze':
        try:
            import l2_teren as LT
            tak, pod_ = LT.czy_teren(P, TR)
            if tak or RK.get('tryb') == 'teren':
                TER = LT.plan_terenu(P, TR, pod_)
            if TER:
                WEW = False
        except Exception as e:
            import traceback; traceback.print_exc(); print('plan terenu pominiety:', e); TER = None; WEW = True
    KD = kondygnacje(P, TR) if WEW else [(TER['grunt_z0'], TER['grunt_z0'] + 2.5, float(np.median(TR[:, 3])))]
    if RK:
        for nr, (podl, suf, zt) in enumerate(list(KD)):
            r_ = RK.get(str(nr)) or {}
            if r_.get('l2_wys') and zt is not None:
                podl = zt - float(r_['l2_wys'])                         # glowica L2 tyle nad podloga
            if r_.get('podl') is not None:
                podl = float(r_['podl'])
            if r_.get('h'):
                suf = podl + float(r_['h'])                             # wysokosc pomieszczenia z dalmierza
            if (podl, suf) != KD[nr][:2]:
                print(f'kondygnacja {nr}: korekta reczna podloga {podl:+.2f}, sufit {suf:+.2f} m')
            KD[nr] = (podl, suf, zt)
    wyniki = []
    kat0 = None
    for nr, (podl, suf, zt) in enumerate(KD):
        gora = KD[nr + 1][0] - 0.05 if nr + 1 < len(KD) else np.inf
        Pk = P[(P[:, 2] > podl - 0.15) & (P[:, 2] < gora)]
        # Wyrownanie kondygnacji: Point-LIO (bez kompasu) gubi troche kursu na schodach, wiec pietro wychodzi obrocone
        # wzgledem parteru o kilka stopni. Sciany pieter sa rownolegle, wiec obracamy kondygnacje do kierunku scian
        # kondygnacji 0 wokol miejsca wejscia ze schodow (punkt trasy tego poziomu najblizszy w czasie poprzedniemu).
        if nr > 0 and kat0 is not None and zt is not None and TR is not None and os.environ.get('L2_WYROWNAJ', '1') != '0':
            try:
                rzut_kondygnacji(Pk, podl, suf, a.siatka, True, None); kk = KAT_OST[0]
                d = ((kat0 - kk + np.pi / 4) % (np.pi / 2)) - np.pi / 4 if kk is not None else 0.0
                if np.radians(0.3) < abs(d) < np.radians(12):
                    ten = np.abs(TR[:, 3] - zt) < 0.6; pop = np.abs(TR[:, 3] - KD[nr - 1][2]) < 0.6
                    if ten.any() and pop.any():
                        it = np.where(ten)[0]; ip = np.where(pop)[0]
                        j = it[np.argmin(np.abs(TR[it, 0][:, None] - TR[ip, 0][None, :]).min(1))]
                        c0 = TR[j, 1:3].copy()
                        c_, s_ = np.cos(d), np.sin(d); Rm = np.array([[c_, -s_], [s_, c_]])
                        Pk = Pk.copy(); Pk[:, :2] = (Pk[:, :2] - c0) @ Rm.T + c0
                        TR = TR.copy(); TR[ten, 1:3] = (TR[ten, 1:3] - c0) @ Rm.T + c0
                        WYR[nr] = (float(np.degrees(d)), c0.tolist())
                        print(f'kondygnacja {nr}: obrocona o {np.degrees(d):+.2f} st. do kierunku scian kondygnacji 0 '
                              f'(wokol {c0.round(2).tolist()})')
            except Exception as e:
                print('wyrownanie kondygnacji pominiete:', e)
        # Poziomowanie kondygnacji: plaski sufit (L2 widzi go najlepiej) albo podloga powinny byc poziome. Przechyl
        # (Point-LIO, IMU niewypoziomowane na starcie) usuwamy scinajac z: z -= a(x-x0) + b(y-y0). L2_POZIOM=0 wylacza.
        if os.environ.get('L2_POZIOM', '1') != '0' and not TER:
            try:
                pz = poziomuj(Pk, podl, suf, TR[np.abs(TR[:, 3] - zt) < 0.6][:, 1:3] if (TR is not None and zt is not None) else None)
                if pz:
                    a_, b_, x0_, y0_, kat_, zr = pz
                    Pk = Pk.copy(); Pk[:, 2] -= a_ * (Pk[:, 0] - x0_) + b_ * (Pk[:, 1] - y0_)
                    POZ[nr] = [a_, b_, x0_, y0_]
                    print(f'kondygnacja {nr}: wypoziomowana ({zr}) - przechyl {kat_:.2f} st.')
            except Exception as e:
                print('poziomowanie pominiete:', e)
        sk = skosy(Pk, podl, suf) if nr == len(KD) - 1 and not TER else None    # skosy szukamy na najwyzszej kondygnacji
        print(f'kondygnacja {nr}: podloga {podl:+.2f} m, sufit {suf:+.2f} m, wysokosc w swietle {suf - podl:.2f} m'
              + (f", skosy: pow. wg PN-ISO 9836 {sk['pow_uzytkowa_pn_iso_9836']} m2 z {sk['pow_rzutu']} m2 rzutu" if sk else ''))
        prk = None
        if PRM_ is not None:                                            # promienie tej kondygnacji w jej ukladzie (obrot, poziom)
            prk = PRM.kondygnacja(PRM_, podl - 0.2, gora)
            if nr in WYR:
                d_ = np.radians(WYR[nr][0]); c_, s_ = np.cos(d_), np.sin(d_)
                prk = PRM.przeksztalc(prk, np.array([[c_, -s_], [s_, c_]]), WYR[nr][1])
            if nr in POZ:
                prk = PRM.przeksztalc(prk, poziom=POZ[nr])
        r = rzut_kondygnacji(Pk, podl, suf, a.siatka, a.bez_otworow, sk, prk) if WEW else {'Wp': np.zeros((0, 2)), 'B': np.zeros((0, 2)), 'sciany': [], 'otwory': [], 'przejscia': []}
        if not a.bez_otworow and WEW:                                           # okna tylko w scianach zewnetrznych, drzwi z trasy
            try:
                import l2_otwory as OTW
                tk_ = TR[np.abs(TR[:, 3] - zt) < 0.8][:, 1:3] if (TR is not None and zt is not None) else None
                r['otwory'] = OTW.popraw(r['otwory'], r['sciany'], r['Wp'], tk_)
            except Exception as e:
                print('porzadki w otworach pominiete:', e)
        if nr == 0:
            kat0 = KAT_OST[0]
        r.update(nr=nr, podl=podl, suf=suf, wys=suf - podl, sk=sk, P=Pk, zt=zt, nazwa=str((RK.get(str(nr)) or {}).get('nazwa') or ''))
        r['pom'] = None if a.bez_pomieszczen or not WEW else pomieszczenia_kondygnacji(r, TR, a.znaczniki)
        if TER:
            r['teren'] = TER
            r['P'] = P[cKDTree_(TR[:, 1:3]).query(P[:, :2], distance_upper_bound=15.0)[0] < 15]; r['B'] = TER['_ciecie']
            lin_ = [np.asarray(d['obrys']) for d in TER['domy']] + [np.array([s['a'], s['b']]) for s in TER['ogrodzenie']]
            pk_ = [pl[i] + (pl[i + 1] - pl[i]) * t for pl in lin_ for i in range(len(pl) - 1) for t in np.linspace(0, 1, max(2, int(np.hypot(*(pl[i + 1] - pl[i])) / 0.1)))]
            r['Wp'] = np.concatenate([r['Wp'], np.array(pk_)]) if pk_ else r['Wp']
        wyniki.append(r)
    import json
    ot_all = [dict({k: (float(v) if isinstance(v, np.floating) else v) for k, v in o.items()}, kondygnacja=r['nr']) for r in wyniki for o in r['otwory']]
    with open(os.path.join(a.wyjscie, 'otwory.json'), 'w', encoding='utf-8') as f:
        json.dump(ot_all, f, ensure_ascii=False, indent=1)
    with open(os.path.join(a.wyjscie, 'otwory.csv'), 'w', encoding='utf-8') as f:
        f.write('nr;kondygnacja;typ;szerokosc_cm;wysokosc_cm;parapet_cm;nadproze_cm;x0_m;y0_m;x1_m;y1_m\n')
        for i, o in enumerate(ot_all, 1):
            f.write(f"{i};{o['kondygnacja']};{o['typ']};{o['szer'] * 100:.0f};{o['wys'] * 100:.0f};{o['parapet'] * 100:.0f};{o['nadproze'] * 100:.0f};{o['x0']};{o['y0']};{o['x1']};{o['y1']}\n".replace('.', ','))
    print(f"otwory: {sum(o['typ'] == 'okno' for o in ot_all)} okien, {sum(o['typ'] == 'drzwi' for o in ot_all)} drzwi")
    with open(os.path.join(a.wyjscie, 'wysokosci.txt'), 'w', encoding='utf-8') as f:
        r0 = wyniki[0]
        f.write(f"podloga_m={r0['podl']:.3f}\nsufit_m={r0['suf']:.3f}\nwysokosc_w_swietle_m={r0['wys']:.3f}\npunktow={len(P)}\n"
                f"kondygnacji={len(wyniki)}\n")
        for r in wyniki:
            f.write(f"k{r['nr']}_podloga_m={r['podl']:.3f}\nk{r['nr']}_sufit_m={r['suf']:.3f}\nk{r['nr']}_wysokosc_w_swietle_m={r['wys']:.3f}\n")
            if r['sk']:
                for k_, v in r['sk'].items():
                    if k_ != 'kontury':
                        f.write(f"k{r['nr']}_skosy_{k_}={v}\n")
    if any(r['sk'] for r in wyniki):
        with open(os.path.join(a.wyjscie, 'skosy.json'), 'w', encoding='utf-8') as f:
            json.dump({r['nr']: {k_: v for k_, v in r['sk'].items() if k_ != 'kontury'} for r in wyniki if r['sk']}, f, indent=1)
    POMW = [r['pom'] for r in wyniki if r.get('pom')]
    if POMW:
        import pomieszczenia as PM
        PM.zapisz(a.wyjscie, {'sesja': os.path.basename(os.path.dirname(os.path.abspath(a.wyjscie)))}, POMW)
        with open(os.path.join(a.wyjscie, 'pomieszczenia.csv'), 'a', encoding='utf-8') as f:
            pod = [(w['nr'], p) for w in POMW for p in w['pomieszczenia'] if 'pow_pn_iso_9836' in p]
            if pod:
                f.write('\npomieszczenia pod skosami (PN-ISO 9836: >= 2,20 m w 100 %, 1,40-2,20 m w 50 %, < 1,40 m pomijane)\n'
                        'kondygnacja;nr;nazwa;powierzchnia rzutu m2;powierzchnia PN-ISO 9836 m2;ponizej 1,40 m m2;wys. max m;kubatura m3\n')
                for kn, p in pod:
                    f.write(f"{kn};{p['nr']};{p['nazwa']};{p['pow_m2']:.2f};{p['pow_pn_iso_9836']:.2f};{p['pow_ponizej_1_40']:.2f};"
                            f"{p['wys_max_m']:.2f};{p['kub_m3']:.1f}\n".replace('.', ','))
        print('pomieszczenia: ' + ', '.join(f"k{w['nr']}: {len(w['pomieszczenia'])} ({sum(p['pow_m2'] for p in w['pomieszczenia']):.1f} m2)" for w in POMW))
    # kondygnacje obok siebie na arkuszu (odstep 5 m), ta sama skala
    dxs, x = [], 0.0
    for r in wyniki:
        lo, hi = r['P'][:, :2].min(0), r['P'][:, :2].max(0)
        dxs.append(x - lo[0]); x += (hi[0] - lo[0]) + 5.0
    zapisz_plan(a.wyjscie, wyniki, dxs, TR)
    # obraz
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    ext = np.array([x, max(np.ptp(r['P'][:, 1]) for r in wyniki)])
    fig, ax = plt.subplots(figsize=(min(30, 4 + ext[0] / 3), min(24, 3 + ext[1] / 3)))
    for r, dx in zip(wyniki, dxs):
        ax.scatter(r['B'][::2, 0] + dx, r['B'][::2, 1], s=0.3, c='tab:red', lw=0, label='cięcie 1,0–1,2 m (okna, meble)' if r['nr'] == 0 else None)
        ax.scatter(r['Wp'][:, 0] + dx, r['Wp'][:, 1], s=1.5, c='k', lw=0, label='ściany' if r['nr'] == 0 else None)
        for pl in r['sciany']: ax.plot(pl[:, 0] + dx, pl[:, 1], '-', color='tab:blue', lw=0.8)
        for i, o in enumerate(r['otwory'], 1):
            kol = 'tab:cyan' if o['typ'] == 'okno' else 'tab:green'
            ax.plot([o['x0'] + dx, o['x1'] + dx], [o['y0'], o['y1']], '-', color=kol, lw=4, solid_capstyle='butt')
        for d_ in (r.get('teren') or {}).get('domy', []):
            q_ = np.array(d_['obrys']); ax.plot(q_[:, 0] + dx, q_[:, 1], 'k', lw=3)
        for s_ in (r.get('teren') or {}).get('ogrodzenie', []):
            ax.plot([s_['a'][0] + dx, s_['b'][0] + dx], [s_['a'][1], s_['b'][1]], color='#8a4b08', lw=2)
        for z_ in (r.get('teren') or {}).get('zielen', []):
            q_ = np.array(z_['obrys']); ax.fill(q_[:, 0] + dx, q_[:, 1], color='#2e9e4f', alpha=0.35, lw=0)
        if r['sk']:
            for prog, kol in ((1.4, 'tab:orange'), (2.2, 'tab:purple')):
                for c in r['sk']['kontury'][prog]:
                    ax.plot(c[:, 0] + dx, c[:, 1], '--', color=kol, lw=1, label=f'skos h={prog:.2f} m'.replace('.', ',') if c is r['sk']['kontury'][prog][0] else None)
        if r.get('pom'):
            for p in r['pom']['pomieszczenia']:
                o_ = np.asarray(p['obrys']); ax.fill(o_[:, 0] + dx, o_[:, 1], alpha=0.18, color='tab:green', lw=0)
                ax.text(p['srodek'][0] + dx, p['srodek'][1], (f"{p['nr']} {p['nazwa']}\n{p['pow_m2']:.2f} m²" +
                        (f"\nPN-ISO {p['pow_pn_iso_9836']:.2f}" if 'pow_pn_iso_9836' in p else '')).replace('.', ','), ha='center', va='center', fontsize=8)
        opis = (r.get('nazwa') or f"kondygnacja {r['nr']}") + f": h {r['wys'] * 100:.0f} cm" + (f" | PN-ISO 9836: {r['sk']['pow_uzytkowa_pn_iso_9836']:.2f} m²" if r['sk'] else '')
        ax.text(r['P'][:, 0].min() + dx, r['P'][:, 1].max() + 0.5, opis.replace('.', ','), fontsize=10, color='g')
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(loc='upper right', markerscale=10)
    ax.set_title(f'{os.path.basename(a.pcd)}: {len(wyniki)} kondygnacji')
    fig.tight_layout(); fig.savefig(os.path.join(a.wyjscie, 'rzut.png'), dpi=110); plt.close(fig)
    # DXF: dane rysunku do rzut_dxf.pkl, sam rzut.dxf przy pierwszej potrzebie (rzut_dxf.py; 4.12.2026 - zapis 100 tys.
    # punktow trwal 10-13 s przy kazdym rzucie); L2_DXF_OD_RAZU=1 - od razu jak dawniej
    import rzut_dxf as RD
    kond = []
    for r in wyniki:
        Gb, ob = raster(r['B'], a.siatka, 2); ib, jb = np.nonzero(Gb)
        kond.append({'pom': r.get('pom'), 'sciany': [np.asarray(pl) for pl in r['sciany']], 'Wp2': np.asarray(r['Wp'])[::2],
                     'Bp2': (np.stack([ib, jb], 1) * a.siatka + ob)[::2], 'otwory': r['otwory'], 'przejscia': r.get('przejscia', []),
                     'sk': r['sk'], 'nazwa': r.get('nazwa'), 'nr': r['nr'], 'wys': r['wys'], 'teren': r.get('teren'),
                     'm0': r['P'][:, :2].min(0), 'ymax': float(r['P'][:, 1].max())})
    RD.zapisz_dane(a.wyjscie, {'kond': kond, 'dxs': list(dxs)})
    if os.environ.get('L2_DXF_OD_RAZU', '0') == '1':
        RD.zapewnij(a.wyjscie)
    print('zapisano rzut.png, rzut.dxf, wysokosci.txt, otwory.json, otwory.csv' + (', pomieszczenia.json/csv' if any(r.get('pom') for r in wyniki) else '') + (', skosy.json' if any(r['sk'] for r in wyniki) else ''))


if __name__ == '__main__':
    main()
