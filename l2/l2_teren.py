"""Plan TERENU z chmury (nagranie na zewnatrz): dom, ogrodzenie, zielen, grunt - 18.12.2026 (Piotr: "dom wewnatrz inny algorytm,
teren zewnetrzny inny"). Trasa i chmura 3D licza sie tak samo; inne jest tylko rysowanie planu 2D.

    python l2_teren.py <chmura.pcd> <trasa.csv> [wyjscie.png]         # samodzielnie (podglad)
    l2_rzut.py wola: czy_teren(...) i plan_terenu(...)

1. grunt: najnizsza warstwa w kratkach 25 cm (otwarcie morfologiczne usuwa dom i krzewy), dalej licza sie wysokosci NAD GRUNTEM;
2. otoczenie kazdego punktu (40 sasiadow): plaska plama pionowa = sciana / plot, plaska pozioma lub skosna wysoko = dach / okap,
   brak plaszczyzny = zielen;
3. dom = zwarty obszar plaszczyzn > 2 m nad gruntem; obrys na prostych z dlugich scian (katy proste);
4. ogrodzenie = dlugie proste poza domem; 5. zielen = korony z mapy wysokosci (lokalne szczyty), wysokosc i srednica;
6. obiekty = reszta zwartych rzeczy z plaszczyznami (altana, trampolina, auto)."""
import json, os, sys
import numpy as np
from scipy import ndimage as nd
from scipy.spatial import cKDTree

TU = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, TU)
KOM_G = 0.25


def grunt(P, kom=KOM_G):
    """(mapa wysokosci gruntu, poczatek xy, czy komorka widziana)."""
    o = P[:, :2].min(0) - 2 * kom; ij = np.floor((P[:, :2] - o) / kom).astype(np.int64); sh = tuple(ij.max(0) + 3)
    kl = ij[:, 0] * sh[1] + ij[:, 1]; kol = np.lexsort((P[:, 2], kl)); ks, zs = kl[kol], P[kol, 2]
    u, st, n = np.unique(ks, return_index=True, return_counts=True)
    z = np.full(sh, np.nan); z.flat[u] = zs[st + (n * 0.10).astype(int)]
    ile = np.zeros(sh, int); ile.flat[u] = n; z[ile < 3] = np.nan
    ix = nd.distance_transform_edt(np.isnan(z), return_distances=False, return_indices=True); zf = z[tuple(ix)]
    op = nd.grey_opening(nd.median_filter(zf, 3), size=(49, 49))                  # 12 m - szerzej niz typowy dom widziany z boku
    op = nd.gaussian_filter(op, 6)
    m = np.abs(zf - op) < 0.45                                                   # komorki przy gruncie; pod domem - z otoczenia
    ix = nd.distance_transform_edt(~m, return_distances=False, return_indices=True)
    g = nd.gaussian_filter(nd.median_filter(zf[tuple(ix)], 7), 1.5)
    return g, o, m & ~np.isnan(z)


def _na(g, o, X, kom=KOM_G):
    ij = np.clip(np.floor((X[:, :2] - o) / kom).astype(int), 0, np.array(g.shape) - 1); return g[ij[:, 0], ij[:, 1]]


def cechy(Q, k=40, r=0.5):
    """Odchylenia glowne (3) i normalna otoczenia kazdego punktu."""
    kd = cKDTree(Q); S, N, ok = [], [], []
    for i in range(0, len(Q), 100000):
        d, I = kd.query(Q[i:i + 100000], k, distance_upper_bound=r, workers=-1); w = np.isfinite(d)
        ok.append(w[:, 15]); I[~w] = 0; M = Q[I]; w = w[..., None].astype(np.float32); n = w.sum(1)
        c = (M * w).sum(1) / n; D = (M - c[:, None]) * w; ev, V = np.linalg.eigh(np.einsum('nki,nkj->nij', D, D) / n[..., None])
        S.append(np.sqrt(np.maximum(ev, 0)).astype(np.float32)); N.append(V[:, :, 0].astype(np.float32))
    return np.concatenate(S), np.concatenate(N), np.concatenate(ok)


def pod_dachem(P, T, r=0.6, dz=(0.4, 4.5)):
    """Dla kazdej pozycji trasy: czy nad glowa jest zwarta powierzchnia (sufit). T: N x 4 (t, x, y, z)."""
    k = 0.2; o = P[:, :2].min(0) - 1; T = np.asarray(T)
    zm = float(np.median(T[:, 3])); W = P[(P[:, 2] > zm + dz[0] - 1.5)]
    ij = np.floor((W[:, :2] - o) / k).astype(int); kd = cKDTree(W[:, :2]) if len(W) else None
    out = np.zeros(len(T), bool)
    if kd is None:
        return out
    G = np.stack(np.meshgrid(np.arange(-r, r + .01, k), np.arange(-r, r + .01, k)), -1).reshape(-1, 2)
    ix = np.arange(0, len(T), max(1, len(T) // 600)); w = []
    for j in ix:
        I = kd.query_ball_point(T[j, 1:3], r * 1.5); z = W[I, 2] - T[j, 3]; q = W[I][(z > dz[0]) & (z < dz[1])]
        w.append(len(np.unique(np.floor((q[:, :2] - T[j, 1:3] + r) / k).astype(int).clip(-1, int(2 * r / k) + 1), axis=0)) >= 0.6 * len(G) if len(q) else False)
    w = nd.median_filter(np.array(w, np.uint8), 9) > 0
    return w[np.clip(np.searchsorted(ix, np.arange(len(T)), side='right') - 1, 0, len(ix) - 1)]


def czy_teren(P, T, log=print):
    """(czy rysowac jako teren, maska pozycji pod dachem)."""
    w = pod_dachem(P, T); X = T[:, 1:3]
    d = np.r_[0, np.hypot(*np.diff(X, axis=0).T)]; uz = float(d[~w].sum() / max(d.sum(), 1e-6))
    roz = float(np.hypot(*np.ptp(X[~w], 0))) if (~w).any() else 0.0
    log(f'teren: {uz * 100:.0f} % drogi bez sufitu nad glowa, rozpietosc na zewnatrz {roz:.0f} m')
    return uz > 0.5 and roz > 12, w


def _obrys(maska, kom, o):
    from skimage.measure import find_contours
    return [(q - 1 + 0.5) * kom + o for q in find_contours(np.pad(maska, 1).astype(float), 0.5) if len(q) >= 5]


def _pole(p):
    x, y = np.asarray(p).T; return 0.5 * abs(float(x @ np.roll(y, -1) - y @ np.roll(x, -1)))


def _raster_odc(S, sh, kom, o, gr=1):
    from skimage.draw import line
    M = np.zeros(sh, bool)
    for a, b in S:
        p, q = (np.round((np.asarray(v) - o) / kom - 0.5).astype(int) for v in (a, b))
        i, j = line(*p, *q); m = (i >= 0) & (j >= 0) & (i < sh[0]) & (j < sh[1]); M[i[m], j[m]] = True
    return nd.maximum_filter(M.astype(np.uint8), gr) > 0 if gr > 1 else M


def obrys_domu(XY, S, szc, kat, wn=None, log=print, luka=7.0, k=0.05):
    """Obrys domu z punktow wysokich scian (XY) w ukladzie scian: domkniecie luk do 5 m, wnetrze wypelnione, potem krawedzie
    na prostych z wykrytych scian (S). -> wielokat N x 2 albo None."""
    from shapely.geometry import box, Polygon
    from shapely.ops import unary_union
    R = np.array([[np.cos(kat), np.sin(kat)], [-np.sin(kat), np.cos(kat)]]); U = XY @ R.T
    n = int(luka / k); o = U.min(0) - (n + 10) * k; sh = tuple(np.ceil((U.max(0) - o) / k).astype(int) + n + 12)
    M = np.zeros(sh, np.int32); ij = np.floor((U - o) / k).astype(int); np.add.at(M, (ij[:, 0], ij[:, 1]), 1); M = M > 0
    lb, m = nd.label(nd.binary_dilation(M, iterations=4)); pw = nd.sum(M, lb, range(1, m + 1)); M &= np.isin(lb, 1 + np.flatnonzero(pw >= 25))   # bez pojedynczych plamek
    st = n | 1                                                                  # domkniecie kwadratem wzdluz osi scian (zachowuje narozniki)
    C = nd.minimum_filter1d(nd.minimum_filter1d(nd.maximum_filter1d(nd.maximum_filter1d(M.astype(np.uint8), st, 0), st, 1), st, 0), st, 1) > 0
    if wn is not None and len(wn):                                             # obszar pod dachem bez pasa okapu (1,6 m) na pewno nalezy do domu
        i_ = np.floor((wn @ R.T - o) / k).astype(int); i_ = i_[(i_ >= 2).all(1) & (i_ < np.array(sh) - 3).all(1)]; D = np.zeros(sh, bool); D[i_[:, 0], i_[:, 1]] = True
        C |= nd.maximum_filter(D.astype(np.uint8), 3) > 0
    W = nd.binary_fill_holes(C); q = int(1.2 / k) | 1
    W = nd.maximum_filter1d(nd.maximum_filter1d(nd.minimum_filter1d(nd.minimum_filter1d(W.astype(np.uint8), q, 0), q, 1), q, 0), q, 1) > 0
    lb, m = nd.label(W)
    if not m:
        return None
    W = lb == 1 + int(np.argmax(nd.sum(W, lb, range(1, m + 1))))
    lin = ([], [])
    for (a, b), t in zip(S, szc):
        L = np.hypot(*(b - a)); u, v = R @ a, R @ b; os_ = 0 if abs(u[0] - v[0]) < abs(u[1] - v[1]) else 1
        if L >= 0.8 and t > 1.8 and abs(u[os_] - v[os_]) < 0.06 * L + 0.03:
            lin[os_].append((u[os_] + v[os_]) / 2)
    # krawedzie maski tez sa liniami podzialu (gdy na danym boku nie wykryto prostej)
    ii = np.argwhere(W); e = [o + ii.min(0) * k, o + (ii.max(0) + 1) * k]
    ln = []
    for os_ in (0, 1):
        c = sorted(lin[os_])
        for g, zn in ((e[0][os_], -1), (e[1][os_], 1)):
            if not any(abs(x - g) < 0.45 for x in c):
                c.append(g)
        ln.append(sorted(set(np.round(c, 3))))
    I = np.pad(W.astype(np.int64).cumsum(0).cumsum(1), ((1, 0), (1, 0))); G = lambda x, i: int(np.clip(round((x - o[i]) / k), 0, sh[i]))
    pola = []
    for x0, x1 in zip(ln[0][:-1], ln[0][1:]):
        for y0, y1 in zip(ln[1][:-1], ln[1][1:]):
            i0, i1, j0, j1 = G(x0, 0), G(x1, 0), G(y0, 1), G(y1, 1); A = (i1 - i0) * (j1 - j0)
            if A > 0 and (I[i1, j1] - I[i0, j1] - I[i1, j0] + I[i0, j0]) > 0.5 * A:
                pola.append(box(x0, y0, x1, y1))
    if not pola:
        return None
    g = unary_union([p_.buffer(0.01, join_style=2) for p_ in pola]).buffer(-0.01, join_style=2)
    g = g.buffer(0.2, join_style=2).buffer(-0.4, join_style=2).buffer(0.2, join_style=2)          # bez schodkow do 0,4 m
    if g.is_empty:
        return None
    if g.geom_type != 'Polygon':
        g = max(g.geoms, key=lambda q_: q_.area)
    g = _bez_przybudowek(Polygon(g.exterior), cKDTree(U))
    return np.array(g.simplify(0.03).exterior.coords) @ R


def _bez_przybudowek(g, kd, szer=6.0):
    """Wysteg wezszy niz 6 m (pergola, daszek nad wejsciem) odpada, gdy sciana stoi ZA nim, a nie na jego obrysie."""
    from shapely.geometry import Polygon
    rdz = g.buffer(-szer / 2, join_style=2)
    if rdz.is_empty:
        return g
    rdz = rdz.buffer(szer / 2, join_style=2).intersection(g); wys = g.difference(rdz.buffer(0.01, join_style=2))
    def oparcie(lin):
        n = max(3, int(lin.length / 0.1)); X = np.array([lin.interpolate((i + .5) / n, normalized=True).coords[0] for i in range(n)])
        return float(np.isfinite(kd.query(X, distance_upper_bound=0.25)[0]).mean())
    for w in (getattr(wys, 'geoms', None) or [wys]):
        if w.is_empty or w.area < 0.3:
            continue
        zew = w.boundary.intersection(g.boundary.buffer(0.03)); wew = w.boundary.difference(g.boundary.buffer(0.03))
        if wew.length > 0.3 and zew.length > 0.3 and oparcie(wew) > oparcie(zew) + 0.1:
            g = g.difference(w.buffer(0.02, join_style=2)).buffer(0)
    g = max(g.geoms, key=lambda q: q.area) if g.geom_type != 'Polygon' else g
    return Polygon(g.exterior)


def plan_terenu(P, T, pod=None, log=print, wok=0.08):
    """P: chmura N x 3, T: trasa (t, x, y, z). -> slownik do plan.json ('teren') albo None."""
    from skimage.draw import polygon as wielokat
    from skimage.segmentation import watershed
    from skimage.morphology import h_maxima
    from shapely.geometry import Polygon, LineString, Point
    from l2_rzut import sciany_proste, scal_odcinki, kierunek_punktow, _proste_jeden_kierunek
    P = np.asarray(P, np.float32)[:, :3]; T = np.asarray(T, float); o = P.min(0) - 0.5; Pel = P
    k = np.floor((P - o) / wok).astype(np.int64); P = P[np.unique((k[:, 0] << 40) | (k[:, 1] << 20) | k[:, 2], return_index=True)[1]]
    dt, _ = cKDTree(T[:, 1:3]).query(P[:, :2], distance_upper_bound=25.0); P = P[np.isfinite(dt)]
    G, og, wid = grunt(P); h = P[:, 2] - _na(G, og, P); m = h > 0.20; Q, hq = P[m], h[m]
    S, N, ok = cechy(Q); nz = np.abs(N[:, 2]); pl = ok & (S[:, 0] < 0.05) & (S[:, 0] < 0.36 * S[:, 1])
    # dalej wszystko w ukladzie scian domu (katy proste wzdluz osi siatki) - wynik obracany z powrotem na koncu
    wy_ = pl & (nz < 0.25) & (hq > 1.9) & (hq < 5); wy_ = wy_ if wy_.sum() > 800 else pl & (nz < 0.25)
    if wy_.sum() < 200:
        return None
    k0 = float(kierunek_punktow(Q[wy_][:, :2])); k0 = k0 - np.pi / 2 if k0 > np.pi / 4 else k0
    Ru = np.array([[np.cos(k0), np.sin(k0)], [-np.sin(k0), np.cos(k0)]])
    P = P.copy(); P[:, :2] = P[:, :2] @ Ru.T; Q[:, :2] = Q[:, :2] @ Ru.T; T = T.copy(); T[:, 1:3] = T[:, 1:3] @ Ru.T; G, og, wid = grunt(P)
    pion = pl & (nz < 0.25); sko = pl & (nz >= 0.25); log(f'teren: {len(P)} pkt, nad gruntem {len(Q)}, plaskich pionowych {pion.sum()}, skosnych/poziomych {sko.sum()}')
    # dach / okap: zwarte plaszczyzny wysoko
    kom = 0.10; o2 = P[:, :2].min(0) - 1.0; sh = tuple(np.ceil((P[:, :2].max(0) + 1.0 - o2) / kom).astype(int))
    def R_(mm, prog=1):
        ij = np.floor((Q[mm, :2] - o2) / kom).astype(int); A = np.zeros(sh, np.int32); np.add.at(A, (ij[:, 0], ij[:, 1]), 1); return A >= prog
    wys = R_(pl & (hq > 2.0)); lic = nd.uniform_filter(R_(pl & (hq > 2.0)).astype(float), 5); roz = nd.uniform_filter(R_(~pl & ok & (hq > 2.0)).astype(float), 5)
    B = wys & (lic > 0.8 * roz); lb_, m_ = nd.label(nd.binary_dilation(B, iterations=3)); B &= np.isin(lb_, 1 + np.flatnonzero(nd.sum(B, lb_, range(1, m_ + 1)) >= 40))
    # sciana domu = komorki z punktami na calej wysokosci 0,8-3,2 m (co najmniej 7 z 8 pieter po 30 cm; plot i zywoplot nizsze), ulozone w prosty, cienki pas
    # >= 0,9 m wzdluz osi domu. Wszystkie punkty, nie tylko plaskie: sciana widziana z kilku przejsc ma kilka cm grubosci.
    kIq = np.clip(np.floor((Q[:, :2] - o2) / kom).astype(int), 0, np.array(sh) - 1); pas = np.zeros(sh + (8,), bool); wp = (hq > 0.8) & (hq < 3.2)
    pas[kIq[wp, 0], kIq[wp, 1], ((hq[wp] - 0.8) / 0.3).astype(int).clip(0, 7)] = True
    cal = np.stack([nd.maximum_filter(pas[..., i_].astype(np.uint8), 3) for i_ in range(8)], -1).sum(-1) >= 7
    cal &= nd.maximum_filter(pas.any(-1).astype(np.uint8), 1) > 0
    sciana = np.zeros(sh, bool)
    for ks in ((9, 1), (1, 9)):
        pr_ = nd.binary_closing(cal, np.ones((5, 1) if ks[0] == 9 else (1, 5))); pr_ = nd.binary_opening(pr_, np.ones(ks))
        sciana |= pr_ & (nd.uniform_filter(cal.astype(float), (1, 13) if ks[0] == 9 else (13, 1)) < 0.5)
    B |= sciana & nd.binary_dilation(B, iterations=40)
    # wysokie proste sciany wzdluz osi domu tez naleza do domu (dach z ziemi bywa niewidoczny)
    mw = pion & (hq > 0.8) & (hq < 2.8); kW = cKDTree(Q[pion][:, :2]); hP = hq[pion]
    sw, _, _ = _proste_jeden_kierunek(_zagesc((np.unique(np.floor(Q[mw, :2] / 0.02).astype(np.int64), axis=0) + 0.5) * 0.02), 0.0, log=lambda *a: None, min_dl=0.9, przerwa=0.6, pas=5)
    wysokie = [(a, b) for a, b in sw if np.median([hP[I].max() if len(I) else 0 for I in kW.query_ball_point(a + (b - a) * np.linspace(.05, .95, 8)[:, None], 0.15)]) > 2.6]
    B |= _raster_odc(wysokie, sh, kom, o2, 2)
    kr = int(0.8 / kom); n_ = int(5.0 / kom) | 1; B = np.pad(B, n_ + 3)
    B = nd.minimum_filter(nd.maximum_filter(B.astype(np.uint8), n_), n_) > 0; B = nd.binary_fill_holes(B); B = nd.binary_opening(B, np.ones((kr + 1,) * 2)); B = B[n_ + 3:-n_ - 3, n_ + 3:-n_ - 3]
    lab, n = nd.label(B); pw = nd.sum(B, lab, range(1, n + 1)) * kom * kom if n else np.array([])
    # proste pionowe
    mp = pion & (hq > 0.3) & (hq < 2.8); ij = np.unique(np.floor(Q[mp, :2] / 0.02).astype(np.int64), axis=0); W = (ij + 0.5) * 0.02
    if len(W) < 200:
        return None
    blis = nd.binary_dilation(B, iterations=5); wB = blis[tuple(np.clip(np.floor((W - o2) / kom).astype(int), 0, np.array(sh) - 1).T)]
    cisza = lambda *a: None
    kat = kierunek_punktow(W[wB] if wB.sum() > 500 else W); odc = []
    for grupa, przerwa in ((W[wB], 0.4), (W[~wB], 0.8)):
        if len(grupa) < 100:
            odc.append([]); continue
        s, _, _ = sciany_proste(_zagesc(grupa), kat if grupa is not W and wB.sum() > 500 and len(odc) == 0 else None, log=cisza, min_dl=0.6, przerwa=przerwa, pas=5)
        odc.append(scal_odcinki(s, tol_poprz=0.12, przerwa=1.2, tol_kat=2.5, min_samotny=1.0, log=cisza))
    kdW = cKDTree(Q[pion][:, :2]); hW = hq[pion]
    def szczyt(a, b):
        L = np.hypot(*(b - a)); X = a + (b - a) * np.linspace(0.05, 0.95, max(3, int(L / 0.3)))[:, None]; z = [hW[I].max() if len(I) else 0 for I in kdW.query_ball_point(X, 0.15)]
        return float(np.median(z)), float(np.mean(np.array(z) > 0.4))
    domy, zaj = [], []
    for j in np.argsort(-pw):
        if pw[j] < 12:
            break
        blob = lab == j + 1; bl = nd.binary_dilation(blob, iterations=25)
        SB = [(a, b) for a, b in odc[0] if bl[tuple(np.clip(np.floor(((a + b) / 2 - o2) / kom).astype(int), 0, np.array(sh) - 1))]]
        wn = np.argwhere(nd.binary_erosion(blob, np.ones((int(3.2 / kom) | 1,) * 2))) * kom + o2 + kom / 2
        wn = np.concatenate([wn + np.array([i, j_]) * kom / 2 - kom / 4 for i in (0, 1) for j_ in (0, 1)]) if len(wn) else wn
        wsb = sciana[kIq[:, 0], kIq[:, 1]] & (hq > 0.8) & (hq < 2.6) & nd.binary_dilation(blob, iterations=20)[kIq[:, 0], kIq[:, 1]]
        ob = obrys_domu(Q[wsb][:, :2], SB, [szczyt(a, b)[0] for a, b in SB], kat, wn, log) if wsb.sum() > 300 else None; zr = 'sciany'
        if ob is None or _pole(ob) < 0.4 * pw[j]:
            log('teren: za malo widocznych scian - obrys domu z okapu'); ob, zr = np.array(Polygon(max(_obrys(blob, kom, o2), key=_pole)).simplify(0.25).exterior.coords), 'dach'
        if ob is None or _pole(ob) < 8:
            continue
        ok_ = max(_obrys(blob, kom, o2), key=_pole); ok_ = np.array(Polygon(ok_).simplify(0.2).exterior.coords)
        g = Polygon(ob); hd = hq[pl & (hq > 2)][blob[tuple(np.clip(np.floor((Q[pl & (hq > 2), :2] - o2) / kom).astype(int), 0, np.array(sh) - 1).T)]]
        domy.append({'obrys': ob, 'okap': ok_, 'zrodlo': zr, 'pow_m2': round(g.area, 2), 'obwod_m': round(g.length, 2), 'wys_m': round(float(np.percentile(hd, 99.5)), 2) if len(hd) else None})
        zaj.append(g.union(Polygon(ok_).buffer(0)).buffer(0.2))
    # tylko prawdziwe budynki: sciany na >= 5 m dlugosci i dach >= 2,8 m (nie trampolina, altana, zywoplot)
    ok_d = []
    for d in domy:
        dl = sciana & (nd.binary_dilation(_raster_odc(list(zip(np.array(d['obrys'])[:-1], np.array(d['obrys'])[1:])), sh, kom, o2, 1), iterations=4))
        ok_d.append(d['zrodlo'] == 'sciany' and _raster_dl(dl) * kom >= 5 and (d['wys_m'] or 0) >= 2.8 and d['pow_m2'] >= 15 or (d['zrodlo'] == 'dach' and d['pow_m2'] >= 40))
    domy, zaj = [d for d, q_ in zip(domy, ok_d) if q_], [z for z, q_ in zip(zaj, ok_d) if q_]
    log(f"teren: domow {len(domy)} " + ', '.join(f"{d['pow_m2']} m2 ({d['zrodlo']})" for d in domy))
    # ogrodzenie i murki: dlugie proste poza domem
    plot = []
    for a, b in odc[0] + odc[1]:
        L = float(np.hypot(*(b - a))); l = LineString([a, b])
        if L < 1.5 or any(z.buffer(0.15).intersection(l).length > 0.4 * L for z in zaj):
            continue
        top, peln = szczyt(a, b)
        if top < 0.4 or peln < 0.5:
            continue
        plot.append([a, b, top])
    plot = _laczenie_plotu(plot)
    plot = [p for p in plot if np.hypot(*(p[1] - p[0])) >= 2.0]
    LP = [LineString([a, b]) for a, b, _ in plot]
    log(f'teren: ogrodzenie / murki {len(plot)} odcinkow, {sum(l.length for l in LP):.0f} m')
    # zielen i obiekty: co zostalo
    M = np.zeros(sh, np.uint8)
    for z in zaj:
        for g in (getattr(z, 'geoms', None) or [z]):
            c = (np.array(g.buffer(0.35).exterior.coords) - o2) / kom - 0.5; M[wielokat(c[:, 0], c[:, 1], sh)] = 1
    ML = _raster_odc([(a, b) for a, b, _ in plot], sh, kom, o2, 5)
    ij = np.floor((Q[:, :2] - o2) / kom).astype(int); poza = (M[ij[:, 0], ij[:, 1]] == 0) & (hq > 0.35) & (cKDTree(T[:, 1:3]).query(Q[:, :2], distance_upper_bound=14.0)[0] < 14)
    poza &= ~(ML[ij[:, 0], ij[:, 1]] & (pion | (hq < 2.2)))
    top = np.zeros(sh, np.float32); np.maximum.at(top, (ij[poza, 0], ij[poza, 1]), hq[poza]); il = np.zeros(sh); np.add.at(il, (ij[poza, 0], ij[poza, 1]), 1)
    dom2 = None                                                                # resztki okapu i dachu wiszace przy domu to nie drzewa
    if zaj:
        from shapely.ops import unary_union
        dom2 = unary_union([z.buffer(1.5) for z in zaj]); nis = np.zeros(sh, bool); q_ = poza & (hq < 1.6); nis[ij[q_, 0], ij[q_, 1]] = True
    ilp = np.zeros(sh); qq = poza & pl; np.add.at(ilp, (ij[qq, 0], ij[qq, 1]), 1)
    gest = nd.uniform_filter(il, 5) * 25; K = nd.binary_opening(nd.binary_closing(gest > 6, np.ones((3, 3))), np.ones((3, 3)))
    gl = nd.gaussian_filter(np.where(K, nd.maximum_filter(top, 3), 0), 2.5)
    lab, n = nd.label(K); ziel, obi = [], []; Qz, hz, ijz = Q[poza], hq[poza], ij[poza]; kdz = cKDTree(Qz[:, :2]) if len(Qz) else None
    for j, sl in enumerate(nd.find_objects(lab), 1):
        mk = lab[sl] == j; A = mk.sum() * kom * kom
        if A < 0.12:
            continue
        g = np.where(mk, gl[sl], 0); mx = h_maxima(g, 0.45).astype(bool) & (g > 0.35); zn, nn = nd.label(mx, np.ones((3, 3)))   # osobna roslina = szczyt co najmniej 45 cm nad siodlem
        if nn > 1:                                                             # wododzial od szczytow koron
            zn = watershed(-g, zn, mask=mk)
        else:
            zn = mk.astype(int); nn = 1
        for q in range(1, nn + 1):
            z = zn == q; A = z.sum() * kom * kom
            if A < 0.25:
                continue
            x = np.argwhere(z); t = top[sl][z]; t = t[t > 0]
            if not len(t):
                continue
            hh = float(np.percentile(t, 95)); pp = ilp[sl][z].sum() / max(1, il[sl][z].sum()); oo = o2 + np.array([sl[0].start, sl[1].start]) * kom
            zp = np.pad(z, 1); c = max(_obrys(zp, kom, oo - kom), key=_pole, default=None)
            if c is None or len(c) < 6:
                continue
            sr = x.mean(0) * kom + oo + kom / 2; r = {'x': sr[0], 'y': sr[1], 'wys_m': round(hh, 2), 'sred_m': round(2 * np.sqrt(A / np.pi), 2), 'obrys': np.array(Polygon(c).simplify(0.08).exterior.coords)}
            if dom2 is not None and hh > 2.2 and dom2.contains(Point(sr)) and nis[sl][z].mean() < 0.25:
                continue
            b_ = (ij >= [sl[0].start, sl[1].start]).all(1) & (ij < [sl[0].stop, sl[1].stop]).all(1) & poza if kdz is None else kdz.query_ball_point(sr, float(np.sqrt(((x * kom + oo + kom / 2 - sr) ** 2).sum(1).max())) + 0.1)
            b_ = np.asarray(b_, int); ik = ijz[b_] - [sl[0].start, sl[1].start]; w_ = (ik >= 0).all(1) & (ik < z.shape).all(1); w_[w_] = z[ik[w_, 0], ik[w_, 1]]
            rodz = _nie_roslina(Qz[b_[w_]], hz[b_[w_]])
            if rodz or (pp > 0.5 and A > 0.4):
                r['typ'] = rodz or 'obiekt'; obi.append(r)
            elif hh >= 0.5:
                r['typ'] = 'drzewo' if hh >= 2.5 else 'krzew'; ziel.append(r)
                if hh >= 2.5:                                                  # korona drzewa bez krzewow rosnacych pod nim: komorki powyzej 1/3 wysokosci
                    kor = z & (nd.maximum_filter(top[sl], 3) > max(1.4, 0.35 * hh)); A = kor.sum() * kom * kom
                    if A > 0.2:
                        r['sred_m'] = round(2 * np.sqrt(A / np.pi), 2); r['x'], r['y'] = np.argwhere(kor).mean(0) * kom + oo + kom / 2
    log(f"teren: drzew {sum(z['typ'] == 'drzewo' for z in ziel)}, krzewow {sum(z['typ'] == 'krzew' for z in ziel)}, innych obiektow {len(obi)}")
    # pien: wysokosc podstawy korony i obwod na 1,3 m (gdzie pien jest goly i widziany) - z pelnej chmury, nie przerzedzonej
    PR = Pel @ np.array([[Ru[0, 0], Ru[1, 0], 0], [Ru[0, 1], Ru[1, 1], 0], [0, 0, 1]], np.float32); kdp = None
    if any(z['typ'] == 'drzewo' for z in ziel):
        hp = PR[:, 2] - _na(G, og, PR); w_ = (hp > 1.15) & (hp < 1.45); PR = PR[w_]; kdp = cKDTree(PR[:, :2]) if w_.sum() else None
    for z in ziel:
        z['pow_m2'] = round(float(_pole(z['obrys'])), 2)
        if z['typ'] == 'drzewo' and kdp is not None:
            z.update(_pien(PR[kdp.query_ball_point([z['x'], z['y']], max(0.5, 0.35 * z['sred_m'])), :2], z['sred_m']))
    # rzedne gruntu: co 5 m, tylko widziane; zero = grunt przy domu (albo mediana)
    if domy:
        c = np.array(Polygon(domy[0]['obrys']).buffer(0.8).exterior.coords); z0 = float(np.median(_na(G, og, c)))
    else:
        z0 = float(np.median(G[wid]))
    rz = []; w2 = nd.uniform_filter(wid.astype(float), 5) > 0.6; kr = int(5 / KOM_G)
    for i in range(kr // 2, G.shape[0], kr):
        for j in range(kr // 2, G.shape[1], kr):
            x = og + (np.array([i, j]) + 0.5) * KOM_G
            if w2[i, j] and not any(z.contains(Point(x)) for z in zaj):
                rz.append([round(float(x[0]), 2), round(float(x[1]), 2), int(round((G[i, j] - z0) * 100))])
    zk = lambda A, n=3: np.round(np.asarray(A, float) @ Ru, n).tolist()
    for z in ziel + obi:
        z['x'], z['y'] = np.array([z['x'], z['y']]) @ Ru
    for q_ in rz:
        q_[:2] = zk(q_[:2], 2)
    return {'wersja': 1, 'grunt_z0': round(z0, 3), 'domy': [dict(d, obrys=zk(d['obrys']), okap=zk(d['okap'], 2)) for d in domy],
            'ogrodzenie': [{'a': zk(a), 'b': zk(b), 'dl_m': round(float(np.hypot(*(b - a))), 2), 'wys_m': round(t, 2)} for a, b, t in plot],
            'zielen': [dict(z, x=round(z['x'], 2), y=round(z['y'], 2), obrys=zk(z['obrys'], 2)) for z in ziel],
            'obiekty': [dict(z, x=round(z['x'], 2), y=round(z['y'], 2), obrys=zk(z['obrys'], 2)) for z in obi], 'rzedne_cm': rz,
            '_ciecie': _ciecie(Q[(hq > 0.9) & (hq < 1.1), :2] @ Ru)}


def _nie_roslina(X, h):
    """Slup / latarnia (waska w calej wysokosci) albo plaska plyta (panele PV, daszek): nazwa rodzaju, inaczej ''."""
    if len(X) < 25:
        return ''
    g = X[h > 1.2]
    if len(g) >= 12 and np.ptp(h) > 1.5:
        r = np.hypot(*(g[:, :2] - np.median(g[:, :2], 0)).T)
        if np.percentile(r, 85) < 0.22 and h.max() > 2.2:
            return 'slup'
    if len(X) < 120:
        return ''
    rng = np.random.default_rng(3); Y = X[rng.choice(len(X), min(len(X), 3000), replace=False)]; naj = 0; pk = None
    for _ in range(120):
        a, b, c = Y[rng.choice(len(Y), 3, replace=False)]; n = np.cross(b - a, c - a); L = np.linalg.norm(n)
        if L < 0.05:
            continue
        n = n / L; m = np.abs((Y - a) @ n) < 0.05
        if m.sum() > naj:
            naj = int(m.sum()); pk = (a, n, m)
    if pk is None or naj < 0.42 * len(Y):
        return ''
    Z = Y[pk[2]]; e = np.linalg.eigh(np.cov(Z.T))[1]; U = Z @ e[:, 1:]; k = np.unique(np.floor(U / 0.2).astype(int), axis=0)
    return 'plyta' if len(k) * 0.04 > 1.2 and len(k) * 0.04 > 0.5 * np.prod(np.percentile(U, 97, 0) - np.percentile(U, 3, 0)) else ''


def _pien(X, kor):
    """Okrag dopasowany do przekroju pnia na 1,15-1,45 m. Tylko gdy wokol pnia jest pusto (korona zaczyna sie wyzej)."""
    if len(X) < 25:
        return {}
    kd = cKDTree(X); il = np.array([len(q) for q in kd.query_ball_point(X, 0.10)]); c = X[int(np.argmax(il))]
    for _ in range(5):
        d = np.hypot(*(X - c).T); w = d < 0.30
        if w.sum() < 20:
            return {}
        c = np.median(X[w], 0)
    d = np.hypot(*(X - c).T)
    if (d < 0.30).sum() < 0.7 * (d < 0.65).sum():
        return {}                                                               # galezie do ziemi, kilka pni - bez pomiaru
    Y = X[d < 0.30]; rng = np.random.default_rng(5); naj = (0, None)
    for _ in range(300):
        p = Y[rng.choice(len(Y), 3, replace=False)]; A = np.c_[2 * p, np.ones(3)]
        if abs(np.linalg.det(A)) < 1e-5:
            continue
        s = np.linalg.solve(A, (p ** 2).sum(1)); r = float(np.sqrt(max(0, s[2] + s[0] ** 2 + s[1] ** 2)))
        if not 0.03 < r < 0.30:
            continue
        m = np.abs(np.hypot(*(Y - s[:2]).T) - r) < 0.02
        if m.sum() > naj[0]:
            naj = (int(m.sum()), m)
    if naj[1] is None or naj[0] < 0.45 * len(Y):
        return {}
    p = Y[naj[1]]; s = np.linalg.lstsq(np.c_[2 * p, np.ones(len(p))], (p ** 2).sum(1), rcond=None)[0]; r = float(np.sqrt(max(1e-6, s[2] + s[0] ** 2 + s[1] ** 2)))
    v = p - s[:2]; luk = len(np.unique(np.floor(np.degrees(np.arctan2(v[:, 1], v[:, 0])) / 30)))
    return {'obwod130_cm': int(round(2 * np.pi * r * 100)), 'pien_luk_st': int(luk * 30)} if luk >= 8 and 0.03 < r < 0.30 else {}


def _raster_dl(M):
    """Dlugosc [komorki] cienkiego pasa: wieksza z liczb zajetych wierszy / kolumn, sumowana po plamach."""
    lb, n = nd.label(M, np.ones((3, 3))); return sum(max(M[s][lb[s] == i + 1].size and (lb[s] == i + 1).any(1).sum(), (lb[s] == i + 1).any(0).sum()) for i, s in enumerate(nd.find_objects(lb)))


def _zagesc(W):
    """Punkty co 8 cm (woksele) -> raster 2 cm bez dziur wzdluz sciany: kazdy punkt rozsiany na krzyz o +-4 cm."""
    X = [W + np.array(d) * 0.02 for d in ((0, 0), (1, 0), (-1, 0), (0, 1), (0, -1))]
    return (np.unique(np.floor(np.concatenate(X) / 0.02).astype(np.int64), axis=0) + 0.5) * 0.02


def _laczenie_plotu(S, luka=2.5, kat=4.0, bok=0.35):
    """Przesla na jednej linii (przerwy do 2,5 m, np. krzew przed plotem) -> jeden odcinek; rownolegle dublety znikaja."""
    S = sorted(S, key=lambda q: -np.hypot(*(q[1] - q[0]))); zm = True
    while zm:
        zm = False
        for i in range(len(S)):
            a, b, t = S[i]; L = np.hypot(*(b - a)); u = (b - a) / L; n = np.array([-u[1], u[0]])
            for j in range(i + 1, len(S)):
                c, d, t2 = S[j]; L2 = np.hypot(*(d - c))
                if abs(u @ (d - c)) / L2 < np.cos(np.radians(kat if L2 > 3 else 2 * kat)) or max(abs((c - a) @ n), abs((d - a) @ n)) > bok:
                    continue
                s = sorted([(c - a) @ u, (d - a) @ u])
                if s[0] > L + luka or s[1] < -luka:
                    continue
                X = np.array([a, b, c, d]); w = np.array([L, L, L2, L2]); m = (X * w[:, None]).sum(0) / w.sum()
                ev, V = np.linalg.eigh(((X - m) * w[:, None]).T @ (X - m)); v = V[:, 1]; p = (X - m) @ v
                S[i] = [m + v * p.min(), m + v * p.max(), (t * L + t2 * L2) / (L + L2)]; S.pop(j); zm = True; break
            if zm:
                break
    return S


def _ciecie(X):
    return (np.unique(np.floor(X / 0.06).astype(np.int64), axis=0) + 0.5) * 0.06 if len(X) else np.zeros((0, 2))


def rysuj_png(D, plik, T=None):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    f, ax = plt.subplots(figsize=(13, 18))
    for d in D['domy']:
        p = np.array(d['obrys']); ax.fill(*p.T, color='#d9d9d9'); ax.plot(*p.T, 'k', lw=3); ax.plot(*np.array(d['okap']).T, '--', color='.5', lw=1); m = p[:-1].mean(0)
        ax.text(*m, f"{d['pow_m2']:.1f} m²\nh {d['wys_m']} m", ha='center')
        for a, b in zip(p[:-1], p[1:]):
            if np.hypot(*(b - a)) > .5: ax.text(*(a + b) / 2, f'{np.hypot(*(b - a)) * 100:.0f}', color='b', fontsize=8)
    for s in D['ogrodzenie']:
        ax.plot([s['a'][0], s['b'][0]], [s['a'][1], s['b'][1]], color='#8a4b08', lw=2); ax.text((s['a'][0] + s['b'][0]) / 2, (s['a'][1] + s['b'][1]) / 2, f"{s['dl_m']:.1f}/{s['wys_m']:.1f}", fontsize=7, color='#8a4b08')
    for z in D['zielen']:
        ax.fill(*np.array(z['obrys']).T, color='#2e9e4f' if z['typ'] == 'drzewo' else '#9bd3a5', alpha=.55); ax.text(z['x'], z['y'], f"{z['wys_m']:.1f}", fontsize=6, ha='center')
    for z in D['obiekty']:
        ax.fill(*np.array(z['obrys']).T, color='tab:orange', alpha=.5)
    for x, y, c in D['rzedne_cm']:
        ax.text(x, y, f'{c:+d}', fontsize=6, color='.4', ha='center')
    if T is not None: ax.plot(T[:, 1], T[:, 2], 'r', lw=.4)
    ax.set_aspect('equal'); ax.grid(alpha=.2); f.tight_layout(); f.savefig(plik, dpi=70); plt.close(f)


if __name__ == '__main__':
    import time
    from l2_rzut import czytaj_pcd, czytaj_trase
    t0 = time.time()
    P = np.load(sys.argv[1])['P'].astype(np.float32) / 200 if sys.argv[1].endswith('.npz') else czytaj_pcd(sys.argv[1]); T = czytaj_trase(sys.argv[2])
    tak, pod = czy_teren(P, T); print('teren' if tak else 'wnetrze', round(time.time() - t0, 1), 's')
    if tak or '--mimo' in sys.argv:
        D = plan_terenu(P, T, pod); print(round(time.time() - t0, 1), 's')
        if len(sys.argv) > 3 and D: rysuj_png(D, sys.argv[3], T)
