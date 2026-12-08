#!/usr/bin/env python3
"""Reczne poprawianie pomieszczen L2 (Plan / 3D w przegladarce).

Pomieszczenie = obszar "zalany" od punktu wskazanego przez uzytkownika (ziarno) do scian dochodzacych do sufitu
(te same co dla automatycznego podzialu: pas 1,0-1,9 m nad podloga, bez szaf). Przejscia wezsze niz 2*r_drzwi
(domyslnie 1,1 m) sa domykane automatycznie; wnek drzwiowych nie wlicza sie do powierzchni (zasada Piotra).
Uzytkownik moze dorysowac sciane (kreska), podzielic, polaczyc, usunac, nazwac.

    python l2_pom_edycja.py <wynik_l2> start                       # przejmij pomieszczenia z automatu (gdy brak edycji)
    python l2_pom_edycja.py <wynik_l2> dodaj  --k NR --x X --y Y   # nowe pomieszczenie od punktu
    python l2_pom_edycja.py <wynik_l2> sciana --k NR --x X --y Y --x2 X --y2 Y   # dorysowana sciana / domkniecie drzwi
    python l2_pom_edycja.py <wynik_l2> podziel --k NR --x .. --y .. --x2 .. --y2 ..  # sciana + nowe ziarno po drugiej stronie
    python l2_pom_edycja.py <wynik_l2> polacz --k NR --id A --id2 B
    python l2_pom_edycja.py <wynik_l2> usun   --k NR --id A
    python l2_pom_edycja.py <wynik_l2> usun_sciane --k NR --id I
    python l2_pom_edycja.py <wynik_l2> nazwa  --k NR --id A --nazwa "Sala 12"
    python l2_pom_edycja.py <wynik_l2> drzwi  --r 0.55             # polowa najszerszego domykanego przejscia [m]
    python l2_pom_edycja.py <wynik_l2> reset                       # usun reczne poprawki

Pliki w <wynik_l2>: pomieszczenia_edycja.json (poprawki), pom_dane.npz (pamiec podreczna scian i sufitu),
pomieszczenia_poprawione.json / .csv, rzut_poprawiony.dxf (rzut z poprawionymi pomieszczeniami).
"""
import argparse, json, os, sys, time

import numpy as np
from scipy import ndimage

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(TU, '..', 'mapa')); sys.path.insert(0, TU)
KOM = 0.03                 # komorka siatki [m]
R_DRZWI = 0.55             # domykane przejscia do 2*R [m]
R_OBRYS = 1.0              # obrys budynku: domkniecie dziur do 2*R (okna, drzwi zewnetrzne) [m]
MIN_POW = 0.5              # mniejsze kawalki pomijane przy podziale [m2]


# ---------------------------------------------------------------- dane (pamiec podreczna)
def wczytaj(wy, nazwa, dom):
    p = os.path.join(wy, nazwa)
    return json.load(open(p, encoding='utf-8')) if os.path.exists(p) else dom


def zapisz_json(wy, nazwa, obj):
    tmp = os.path.join(wy, nazwa + '.tmp')
    with open(tmp, 'w', encoding='utf-8') as f:
        json.dump(obj, f, ensure_ascii=False, separators=(',', ':') if nazwa.endswith('poprawione.json') else (', ', ': '),
                  indent=None if nazwa.endswith('poprawione.json') else 1)
    os.replace(tmp, os.path.join(wy, nazwa))


def dane(wy, PL):
    """Na kazda kondygnacje: raster scian do sufitu (KOM) i mapa wysokosci pod sufitem (0,10 m). Liczone raz z chmury."""
    npz = os.path.join(wy, 'pom_dane.npz')
    zr = [os.path.join(wy, 'chmura.pcd'), os.path.join(wy, 'plan.json')]
    if os.path.exists(npz) and all(os.path.getmtime(npz) >= os.path.getmtime(p) for p in zr if os.path.exists(p)):
        Z = np.load(npz)
        if any(f.startswith('sc_') for f in Z.files):
            return dolacz_drzwi({int(k[4:]): {x: Z[f'{x}_{k[4:]}'] for x in ('prz', 'o', 'H', 'oh', 'sc')} for k in Z.files if k.startswith('kond')}, PL)
    from l2_ciecia import chmura
    from l2_rzut import punkty_scian, mapa_sufitu
    P = chmura(wy).astype(float)
    KD = PL['kondygnacje']; wyn = {}; zap = {}
    for i, k in enumerate(KD):
        podl = k['podl']; gora = KD[i + 1]['podl'] - 0.05 if i + 1 < len(KD) else np.inf
        Pk = P[(P[:, 2] > podl - 0.15) & (P[:, 2] < gora)]
        wyn[k['nr']] = dane_kond(Pk, k)
        zap.update({f'kond{k["nr"]}': np.zeros(1)})
        zap.update({f'{x}_{k["nr"]}': wyn[k['nr']][x] for x in ('prz', 'o', 'H', 'oh', 'sc')})
    np.savez_compressed(npz, **zap)
    return dolacz_drzwi(wyn, PL)


def dane_kond(Pk, k):
    """Raster scian do sufitu, linie scian rzutu i mapa wysokosci jednej kondygnacji (k: slownik kondygnacji z plan.json
    albo rownowazny z l2_rzut: podl, min, max, sciany). 7.12.2026: wydzielone z dane() - uzywa tez l2_rzut (pom_auto)."""
    from l2_rzut import punkty_scian, mapa_sufitu
    if True:
        podl = k['podl']
        mn = np.array(k['min']) - 1.0; mx = np.array(k['max']) + 1.0
        Pk = Pk[((Pk[:, :2] >= mn) & (Pk[:, :2] <= mx)).all(1)]
        M = mapa_sufitu(Pk, podl, 0.10)
        try:
            A = punkty_scian(Pk, podl, M, pas_z=(1.0, 1.9))
        except Exception:
            A = np.zeros((0, 2))
        if len(A) < 100:
            A = Pk[(Pk[:, 2] > podl + 1.0) & (Pk[:, 2] < podl + 1.9), :2]
        # rdzen sciany (jak w l2_rzut.pomieszczenia_kondygnacji): szum L2 nie pogrubia scian
        q = np.floor((A - mn) / 0.02).astype(np.int64); sh2 = tuple((q.max(0) + 1).tolist()) if len(q) else (1, 1)
        Hc = np.zeros(sh2, np.int32)
        if len(q):
            np.add.at(Hc, (q[:, 0], q[:, 1]), 1)
        rd = (Hc > 0) & (Hc >= 0.35 * ndimage.maximum_filter(Hc, 9))
        A = (np.argwhere(rd) + 0.5) * 0.02 + mn
        sh = tuple(np.ceil((mx - mn) / KOM).astype(int) + 1)
        prz = np.zeros(sh, bool)
        ij = np.floor((A - mn) / KOM).astype(int); ij = ij[((ij >= 0) & (ij < sh)).all(1)]
        prz[ij[:, 0], ij[:, 1]] = True
        # sciany rzutu (pas pod sufitem) przechodza nad oknami i drzwiami (nadproza) - osobno; do przeszkod tylko na obrysie
        # zewnetrznym (zamykaja okna), wewnatrz nie (drzwi miedzy pomieszczeniami musza zostac otwarte)
        sc = np.zeros(sh, bool)
        for pl in k.get('sciany', []):
            rysuj(sc, mn, pl)
        S, oh, _, zn_ = M
        H = (S - podl).astype(np.float32)
        # 7.12.2026 (nadproza): punkty miedzy wysokoscia nadproza drzwi a lokalnym sufitem - drzwi maja tu sciane (nadproze),
        # otwarte przejscie / korytarz nie (rada z konsultacji: granica pokoju tylko z dowodem). 'nadok' = komorki, gdzie
        # sufit jest znany i dosc wysoki, zeby brak punktow cos znaczyl.
        ij_ = np.clip(((Pk[:, :2] - np.asarray(oh)) / 0.10).astype(int), 0, np.array(S.shape) - 1)
        c_ = S[ij_[:, 0], ij_[:, 1]]
        sel = (Pk[:, 2] > podl + 2.10) & (Pk[:, 2] < c_ - 0.08) & (c_ - podl >= 2.30)
        nad = np.zeros(sh, bool)
        q_ = np.floor((Pk[sel, :2] - mn) / KOM).astype(int); q_ = q_[((q_ >= 0) & (q_ < sh)).all(1)]
        nad[q_[:, 0], q_[:, 1]] = True
        ii_, jj_ = np.mgrid[0:sh[0], 0:sh[1]]
        X_ = (np.stack([ii_, jj_], -1) + 0.5) * KOM + mn
        ijS = np.clip(((X_ - np.asarray(oh)) / 0.10).astype(int), 0, np.array(S.shape) - 1)
        nadok = zn_[ijS[..., 0], ijS[..., 1]] & (S[ijS[..., 0], ijS[..., 1]] - podl >= 2.30)
        return {'prz': prz, 'o': mn, 'H': H, 'oh': np.asarray(oh), 'sc': sc, 'nad': nad, 'nadok': nadok}


def dolacz_drzwi(wyn, PL):
    """4.12.2026 18:45: linie scian rzutu maja przerwy w drzwiach (zielone kreski na planie), wiec w trybie linii scian
    pokoje laczyly sie przez drzwi (13 automatycznych -> 6 poprawionych). Odcinki drzwi i waskich przejsc z planu domykaja je."""
    for k in PL.get('kondygnacje', []):
        if k['nr'] in wyn:
            wyn[k['nr']]['drz'] = [[o['x0'], o['y0'], o['x1'], o['y1'], o.get('szer', 9.9), o.get('typ', 'przejscie')]
                                   for o in list(k.get('otwory', [])) + list(k.get('przejscia', []))
                                   if o.get('typ', 'przejscie') != 'okno' and 'x0' in o]
    return wyn


def rysuj(G, o, pl, grub=1):
    """Polilinia (metry) na raster G (KOM, poczatek o)."""
    pl = np.asarray(pl, float)
    for a, b in zip(pl[:-1], pl[1:]):
        n = int(np.ceil(np.hypot(*(b - a)) / (KOM / 2))) + 1
        t = np.linspace(0, 1, n)[:, None]
        ij = np.floor((a + (b - a) * t - o) / KOM).astype(int)
        ij = ij[((ij >= 0) & (ij < G.shape)).all(1)]
        G[ij[:, 0], ij[:, 1]] = True
    if grub > 1:
        pass


def domkniecie(X, r_kom):
    """Obrys budynku: dylatacja kolem r_kom komorek, wypelnienie dziur, erozja (przez transformate odleglosci - szybko)."""
    pd = int(np.ceil(r_kom)) + 3                            # zapas: brzeg siatki nie moze "zjadac" domkniecia
    Xp = np.pad(X, pd)
    dil = ndimage.distance_transform_edt(~Xp) <= r_kom
    # wypelnienie PRZED erozja: przerwy w cienkich scianach (okna, drzwi zewn. < 2r) sa zamkniete pasem dylatacji,
    # wnetrze wypelnione, erozja cofa juz tylko zewnetrzny brzeg (2 komorki zapasu za licem zewnetrznym)
    dil = ndimage.binary_fill_holes(dil)
    return (ndimage.distance_transform_edt(dil) > r_kom - 2)[pd:-pd, pd:-pd]


def maski(D, sc_uz, r_drzwi):
    """Podzial wolnej przestrzeni na obszary pomieszczen:
    1) rdzenie = wolna przestrzen dalej niz r_drzwi od scian (waskie przejscia, np. drzwi, rozdzielaja rdzenie),
    2) kazda komorka w zasiegu r od rdzenia nalezy do najblizszego rdzenia (odbudowa do lica),
    3) reszta (zaokraglone narozniki, wneki, przejscia): skladowa stykajaca sie z jednym pomieszczeniem nalezy do niego,
       z dwoma lub wiecej - to przejscie/wneka drzwiowa i nie wchodzi do zadnego (zasada: wnek drzwiowych nie liczymy)."""
    prz = D['prz'].copy(); o = D['o']
    uz = np.zeros(prz.shape, bool)
    for s_ in sc_uz:
        rysuj(uz, o, [s_[:2], s_[2:]])
    uz = ndimage.binary_dilation(uz)
    prz_d = ndimage.binary_dilation(prz)                    # zatyka szczeliny 1 komorki miedzy punktami
    budynek = domkniecie(prz_d | uz, R_OBRYS / KOM)
    if 'sc' in D:                                           # linie scian rzutu przy obrysie zewnetrznym = zamkniete okna
        zew = ndimage.distance_transform_edt(budynek) <= 0.5 / KOM
        prz_d = prz_d | ndimage.binary_dilation(D['sc'] & zew)
    # brzeg obrysu (2 komorki) jako przeszkoda: zamyka okna i drzwi zewnetrzne, ktorych nie objely linie scian rzutu
    prz_d = prz_d | (budynek & (ndimage.distance_transform_edt(budynek) <= 2))
    wolne = budynek & ~prz_d & ~uz
    if 'sc' in D and D['sc'].any() and os.environ.get('L2_POM_PUNKTY', '0') != '1':
        # 4.12.2026 (Livox): pomieszczenia od LINII SCIAN rzutu (te same, ktore widac na planie, z nadprozami nad drzwiami),
        # a nie od surowych punktow 1,0-1,9 m - meble i graty w gestej chmurze Livoxa dzielily pokoje na "kleksy",
        # a rdzen > r_drzwi gubil waskie pomieszczenia (WC, korytarzyk < 1,1 m: "brak - punkt w scianie").
        # Surowe punkty wyznaczaja tylko obrys budynku. Przerwa w liniach = pomieszczenia sie lacza -> "Domknij sciane".
        dz = np.zeros(prz.shape, bool)
        for x0, y0, x1, y1, sz, typ in D.get('drz', []):
            if typ == 'drzwi' or sz <= 2 * r_drzwi + 1e-6:          # drzwi zawsze, przejscia bez nadproza do 2 r
                a_, b_ = np.array([x0, y0], float), np.array([x1, y1], float)
                t_ = (b_ - a_) / max(np.hypot(*(b_ - a_)), 1e-6)
                rysuj(dz, o, [a_ - 0.08 * t_, b_ + 0.08 * t_])       # 8 cm w glab oscieza - styka sie z linia sciany
        sc_d = ndimage.binary_dilation(D['sc'] | dz, iterations=1)
        wolne = budynek & ~sc_d & ~uz & ~(budynek & (ndimage.distance_transform_edt(budynek) <= 2))
        r_o = max(1, int(round(0.12 / KOM)))               # szczeliny miedzy licami jednej sciany (< ok. 25 cm) odpadaja
        yy, xx = np.ogrid[-r_o:r_o + 1, -r_o:r_o + 1]
        rdzen = ndimage.binary_opening(wolne, structure=(xx * xx + yy * yy) <= r_o * r_o)
        rl, n = ndimage.label(rdzen)
        lab = np.zeros(prz.shape, np.int32)
        if n:
            d2, idx = ndimage.distance_transform_edt(~rdzen, return_indices=True)
            wl, _ = ndimage.label(wolne)                    # odbudowa do lica tylko w tej samej spojnej czesci (nie przez sciane)
            odb = wolne & (d2 <= r_o + 1) & (wl == wl[idx[0], idx[1]])
            lab[odb] = rl[idx[0], idx[1]][odb]
        drzwi = np.zeros(prz.shape, bool)                   # wneki drzwiowe to osobne kawalki miedzy licami - bez ziarna
        return {'prz': D['sc'] | dz, 'lico': True, 'prz_d': sc_d | (prz_d & ~wolne), 'uz': uz, 'drzwi': drzwi, 'budynek': budynek,
                'lab': lab, 'o': o}
    rk = max(1.0, r_drzwi / KOM)
    dist = ndimage.distance_transform_edt(wolne)
    rdzen = dist > rk
    rl, n = ndimage.label(rdzen)
    lab = np.zeros(prz.shape, np.int32)
    if n:
        d2, idx = ndimage.distance_transform_edt(~rdzen, return_indices=True)
        bl = rl[idx[0], idx[1]]
        odb = wolne & (d2 <= rk + 1)
        lab[odb] = bl[odb]
    reszta = wolne & (lab == 0)
    rr, nr = ndimage.label(reszta)
    drzwi = np.zeros(prz.shape, bool)
    if nr:
        for i_, sl in enumerate(ndimage.find_objects(rr), 1):
            sl2 = tuple(slice(max(0, x.start - 2), x.stop + 2) for x in sl)
            m = rr[sl2] == i_
            sas = np.unique(lab[sl2][ndimage.binary_dilation(m, iterations=2) & ~m])
            sas = sas[sas > 0]
            if len(sas) == 1:
                lab[sl2][m] = sas[0]
            elif len(sas) >= 2:
                drzwi[sl2] |= m
    return {'prz': prz, 'prz_d': prz_d, 'uz': uz, 'drzwi': drzwi, 'budynek': budynek, 'lab': lab, 'o': o}


def do_kom(Mk, x, y, szukaj=0.6):
    """Punkt (m) -> etykieta obszaru; gdy punkt w scianie/drzwiach - najblizsza wolna komorka do szukaj m."""
    o = Mk['o']; lab = Mk['lab']
    i, j = int((x - o[0]) / KOM), int((y - o[1]) / KOM)
    if not (0 <= i < lab.shape[0] and 0 <= j < lab.shape[1]):
        return 0
    if lab[i, j]:
        return int(lab[i, j])
    r = int(szukaj / KOM)
    w = lab[max(0, i - r):i + r + 1, max(0, j - r):j + r + 1]
    ii, jj = np.nonzero(w)
    if not len(ii):
        return 0
    d = (ii + max(0, i - r) - i) ** 2 + (jj + max(0, j - r) - j) ** 2
    m = np.argmin(d)
    return int(w[ii[m], jj[m]])


# ---------------------------------------------------------------- pomieszczenia z ziaren
def kierunek(PLk):
    sx = sy = 0.0
    for pl in PLk.get('sciany', []):
        pl = np.asarray(pl, float)
        d = np.diff(pl, axis=0); L = np.hypot(*d.T); a = 4 * np.arctan2(d[:, 1], d[:, 0])
        sx += (L * np.cos(a)).sum(); sy += (L * np.sin(a)).sum()
    return np.arctan2(sy, sx) / 4 if (sx or sy) else 0.0


def opis_pom(mask, Mk, D, PLk, kat):
    from skimage import measure
    o = Mk['o']
    sl = ndimage.find_objects(mask.astype(int))[0]
    m = ndimage.binary_fill_holes(mask[sl])
    pad = np.pad(m, 1)
    cs = measure.find_contours(pad.astype(float), 0.5)
    c = max(cs, key=len)
    c = measure.approximate_polygon(c, tolerance=1.2)
    xy = (c - 1 + np.array([sl[0].start, sl[1].start]) + 0.5) * KOM + o
    x, y = xy[:, 0], xy[:, 1]
    pow_ = float(abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1))) / 2)
    dt = ndimage.distance_transform_edt(np.pad(m, 1))[1:-1, 1:-1]       # 7.12: brzeg wycinka to nie wnetrze
    # 4.12.2026 19:04: opis w srodku pomieszczenia - z komorek prawie najdalej od scian (>= 85 % maks.) ta najblizej ich srodka
    # (argmax bral pierwsza komorke grzbietu = koniec pokoju, przy obroconym rzucie opis lezal przy scianie)
    kk = np.argwhere(dt >= 0.85 * dt.max()); ci = kk[np.argmin(((kk - kk.mean(0)) ** 2).sum(1))]
    sr = (np.array(ci) + [sl[0].start, sl[1].start] + 0.5) * KOM + o
    R = np.array([[np.cos(-kat), -np.sin(-kat)], [np.sin(-kat), np.cos(-kat)]]); q = xy @ R.T
    dl, sz = sorted(np.ptp(q, 0))[::-1]
    # wysokosc z mapy sufitu (0,10 m)
    ii, jj = np.nonzero(m); C = (np.c_[ii + sl[0].start, jj + sl[1].start] + 0.5) * KOM + o
    hi = np.clip(((C - D['oh']) / 0.10).astype(int), 0, np.array(D['H'].shape) - 1)
    h = D['H'][hi[:, 0], hi[:, 1]]
    if Mk.get('lico'):                                     # granica rastra lezy srednio pol komorki przed licem (linia sciany)
        obw = float(np.hypot(*np.diff(np.vstack([xy, xy[:1]]), axis=0).T).sum())
        pow_ += obw * KOM / 2; dl += KOM; sz += KOM
    wynik = {'obrys': np.round(xy, 3).tolist(), 'srodek': np.round(sr, 3).tolist(), 'pow_m2': round(pow_, 2),
             'dl_m': round(float(dl), 2), 'szer_m': round(float(sz), 2)}
    if len(h):
        a = pow_ / max(1e-9, m.sum() * KOM * KOM)             # raster -> dokladny obrys
        wynik['wys_m'] = round(float(np.median(h)), 2)
        wynik['kub_m3'] = round(float(np.clip(h, 0, None).sum() * KOM * KOM * a), 1)
        if np.mean(h < PLk['wys'] - 0.3) > 0.08:            # pod skosem - PN-ISO 9836
            A100 = float((h >= 2.2).sum()) * KOM * KOM * a; A50 = float(((h >= 1.4) & (h < 2.2)).sum()) * KOM * KOM * a
            wynik['pow_pn_iso_9836'] = round(A100 + 0.5 * A50, 2)
            wynik['pow_ponizej_1_40'] = round(float((h < 1.4).sum()) * KOM * KOM * a, 2)
            wynik['wys_max_m'] = round(float(np.percentile(h, 98)), 2)
    return wynik


def w_wielokacie(o, x, y):
    """Punkty (x, y) wewnatrz wielokata o (N x 2) - parzystosc przeciec."""
    o = np.asarray(o, float); x = np.asarray(x, float); y = np.asarray(y, float)
    w = np.zeros(x.shape, bool)
    for a, b in zip(o, np.roll(o, 1, axis=0)):
        if a[1] == b[1]:
            continue
        m = ((a[1] > y) != (b[1] > y)) & (x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0])
        w ^= m
    return w


def lico_boku(D, kat, os_, w, a, b, do_srodka, zasieg=0.15, krok=0.01):
    """Bok obrysu (uklad scian: os 'h' -> y = w, x od a do b; 'v' -> x = w, y od a do b) dosuniety do lica sciany:
    szukamy w pasie +-zasieg polozenia, od ktorego (idac od wnetrza pomieszczenia) raster scian jest wypelniony
    w co najmniej polowie najlepszego pokrycia. Zwraca poprawke [m] albo None, gdy przy boku nie ma wyraznej sciany."""
    prz = D['prz']; o = np.asarray(D['o'], float)
    lo, hi = min(a, b) + 0.10, max(a, b) - 0.10
    if hi - lo < 0.2:
        return None
    u = np.arange(lo, hi, KOM); T = np.arange(-zasieg, zasieg + 1e-9, krok)
    c, s_ = np.cos(kat), np.sin(kat)
    pok = []
    for t in T:
        X, Y = (u, np.full_like(u, w + t)) if os_ == 'h' else (np.full_like(u, w + t), u)
        wx, wy = X * c - Y * s_, X * s_ + Y * c                    # z ukladu scian do ukladu planu
        i = np.floor((wx - o[0]) / KOM).astype(int); j = np.floor((wy - o[1]) / KOM).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < prz.shape[0]) & (j < prz.shape[1])
        pok.append(float(prz[i[ok], j[ok]].mean()) if ok.any() else 0.0)
    pok = np.array(pok)
    if pok.max() < 0.3:
        return None
    kol = np.argsort(-T * do_srodka)                                 # od wnetrza na zewnatrz
    for k in kol:
        if pok[k] >= 0.5 * pok.max():
            return float(T[k])
    return None


def prostuj_obrys(pts, kat, prog_st=25.0, min_uskok=0.05, D=None, info=None):
    """Recznie przeklikany obrys -> katy proste w ukladzie scian (kat [rad]). Bok odchylony od osi o mniej niz prog_st
    staje sie pozioma / pionowa linia przez srodek swoich koncow; boki naprawde ukosne zostaja. Dwa kolejne boki tej
    samej osi rozniace sie o mniej niz min_uskok lacza sie w jeden, wieksza roznica daje uskok (dodatkowy naroznik)."""
    P = np.asarray(pts, float)
    if len(P) < 3:
        return P
    c, s_ = np.cos(-kat), np.sin(-kat); R = np.array([[c, -s_], [s_, c]]); Q = P @ R.T
    n = len(Q); os_, wsp = [], []
    for i in range(n):
        a, b = Q[i], Q[(i + 1) % n]; d = b - a; k = np.degrees(np.arctan2(abs(d[1]), abs(d[0])))
        if k <= prog_st:
            os_.append('h'); wsp.append((a[1] + b[1]) / 2)
        elif k >= 90 - prog_st:
            os_.append('v'); wsp.append((a[0] + b[0]) / 2)
        else:
            os_.append('u'); wsp.append(None)
    if D is not None:                                    # boki proste dosuwane do lica sciany w rastrze scian
        sr = Q.mean(0); ile = 0
        for i in range(n):
            if os_[i] == 'u':
                continue
            a_, b_ = (Q[i][0], Q[(i + 1) % n][0]) if os_[i] == 'h' else (Q[i][1], Q[(i + 1) % n][1])
            do_sr = np.sign((sr[1] if os_[i] == 'h' else sr[0]) - wsp[i]) or 1.0
            t = lico_boku(D, kat, os_[i], wsp[i], a_, b_, do_sr)
            if t is not None:
                wsp[i] += t; ile += 1
        if info is not None:
            info['dosuniete'] = ile; info['boki'] = n
    for i in range(n):                                   # boki tej samej osi jeden za drugim, prawie na jednej linii -> wspolna linia
        j = (i + 1) % n
        if os_[i] == os_[j] != 'u' and abs(wsp[i] - wsp[j]) < min_uskok:
            wsp[i] = wsp[j] = (wsp[i] + wsp[j]) / 2
    out = []
    for i in range(n):                                   # naroznik i lezy miedzy bokiem i-1 a bokiem i
        p, q = (i - 1) % n, i; v = Q[i].copy()
        if os_[p] == 'h' and os_[q] == 'v' or os_[p] == 'v' and os_[q] == 'h':
            out.append([wsp[q], wsp[p]] if os_[q] == 'v' else [wsp[p], wsp[q]])
        elif os_[p] == os_[q] and os_[p] in 'hv':
            if abs(wsp[p] - wsp[q]) < 1e-9:
                continue                                 # ten sam bok dalej - naroznik zbedny
            out += ([[v[0], wsp[p]], [v[0], wsp[q]]] if os_[p] == 'h' else [[wsp[p], v[1]], [wsp[q], v[1]]])
        else:                                            # przy boku ukosnym: naroznik na linii boku prostego
            for b_ in (p, q):
                if os_[b_] == 'h':
                    v[1] = wsp[b_]
                elif os_[b_] == 'v':
                    v[0] = wsp[b_]
            out.append(v.tolist())
    O = np.asarray(out, float)
    if len(O) < 3:
        return P
    return O @ R                                          # obrot z powrotem (R^-1 = R.T, a mnozymy wierszami)


def pom_z_obrysu(p, D, PLk, kat):
    """Pomieszczenie obrysowane recznie (p['obrys']): powierzchnia z wielokata, wysokosc i kubatura z mapy sufitu."""
    xy = np.asarray(p['obrys'], float)
    # 4.12.2026 19:11: obrys z petla (klikniecie wokol cudzego naroznika) -> poprawny wielokat; opis w biegunie niedostepnosci
    sr_ = [float(p['seed'][0]), float(p['seed'][1])]
    try:
        from shapely.geometry import Polygon
        from shapely.ops import polylabel
        G = Polygon(xy)
        if not G.is_valid:
            G = G.buffer(0)
            if G.geom_type == 'MultiPolygon':
                G = max(G.geoms, key=lambda g: g.area)
            xy = np.asarray(G.exterior.coords, float)[:-1]
        c_ = polylabel(G, tolerance=0.02); sr_ = [c_.x, c_.y]
    except Exception:
        pass
    x, y = xy[:, 0], xy[:, 1]
    pow_ = float(abs(np.dot(x, np.roll(y, 1)) - np.dot(y, np.roll(x, 1))) / 2)
    R = np.array([[np.cos(-kat), -np.sin(-kat)], [np.sin(-kat), np.cos(-kat)]]); q = xy @ R.T
    dl, sz = sorted(np.ptp(q, 0))[::-1]
    r = {'id': p['id'], 'ids': [p['id']], 'nazwa': p.get('nazwa', ''), 'seed': p['seed'], 'reczny': True,
         'obrys': np.round(xy, 3).tolist(), 'srodek': [round(sr_[0], 3), round(sr_[1], 3)],
         'pow_m2': round(pow_, 2), 'dl_m': round(float(dl), 2), 'szer_m': round(float(sz), 2), 'ocena': 'ok'}
    H = D['H']; oh = np.asarray(D['oh'], float)
    i0 = np.clip(np.floor((xy.min(0) - oh) / 0.10).astype(int), 0, np.array(H.shape) - 1)
    i1 = np.clip(np.ceil((xy.max(0) - oh) / 0.10).astype(int) + 1, 1, np.array(H.shape))
    if (i1 > i0).all():
        ii, jj = np.meshgrid(np.arange(i0[0], i1[0]), np.arange(i0[1], i1[1]), indexing='ij')
        cx = (ii + 0.5) * 0.10 + oh[0]; cy = (jj + 0.5) * 0.10 + oh[1]
        m = w_wielokacie(xy, cx, cy)
        h = H[ii[m], jj[m]]; h = h[np.isfinite(h) & (h > 0.3)]
        if len(h):
            r['wys_m'] = round(float(np.median(h)), 2)
            r['kub_m3'] = round(float(np.mean(h)) * pow_, 1)
            if np.mean(h < PLk['wys'] - 0.3) > 0.08:        # pod skosem - PN-ISO 9836
                r['pow_pn_iso_9836'] = round(pow_ * float(np.mean(h >= 2.2) + 0.5 * np.mean((h >= 1.4) & (h < 2.2))), 2)
                r['pow_ponizej_1_40'] = round(pow_ * float(np.mean(h < 1.4)), 2)
                r['wys_max_m'] = round(float(np.percentile(h, 98)), 2)
    return r


def policz_kond(PLk, D, E):
    """E = edycja kondygnacji {'sciany': [[x0,y0,x1,y1]], 'pom': [{'id','seed','nazwa','grupa'}]} -> lista pomieszczen."""
    Mk = maski(D, E['sciany'], E.get('_r', R_DRZWI))
    kat = kierunek(PLk)
    grupy = {}; wyn = []; zajete = {}
    for p in E['pom']:
        if p.get('obrys'):                                  # obrysowane recznie - bez wyznaczania z chmury
            wyn.append(pom_z_obrysu(p, D, PLk, kat))
        else:
            grupy.setdefault(p.get('grupa') or p['id'], []).append(p)
    for g, ps in grupy.items():
        ety = sorted({e for e in (do_kom(Mk, *p['seed']) for p in ps) if e})
        if not ety:
            wyn.append({'id': ps[0]['id'], 'ids': [p['id'] for p in ps], 'nazwa': ps[0].get('nazwa', ''), 'ocena': 'brak – punkt w ścianie',
                        'seed': ps[0]['seed']}); continue
        mask = np.isin(Mk['lab'], ety)
        if len(ps) > 1:                                     # polaczone: domknij przejscie miedzy czesciami
            czesci = np.isin(Mk['lab'], ety)
            zamk = ndimage.binary_closing(np.pad(mask, 40), iterations=int(0.6 / KOM))[40:-40, 40:-40] & Mk['budynek']
            mask = zamk & ~Mk['prz_d'] | czesci
            # 8.12.2026 (Piotr: "dalem polacz i nie polaczylo", "sciana wewnetrzna zostaje"): sciana MIEDZY laczonymi
            # czesciami znika - kawalki domkniecia (takze komorki scian i drzwi) stykajace sie z co najmniej dwiema
            # czesciami wchodza do pomieszczenia. Dotad zostawaly dwie rozlaczne plamy i liczona byla tylko wieksza.
            most, nm = ndimage.label(zamk & ~czesci)
            if nm:
                lc, _ = ndimage.label(czesci)
                for b_ in range(1, nm + 1):
                    mb = most == b_
                    if len(set(np.unique(lc[ndimage.binary_dilation(mb, iterations=1)])) - {0}) >= 2:
                        mask |= mb
        # obrys do lica: oddaj komorke poszerzenia scian
        mask = ndimage.binary_dilation(mask, iterations=2 if Mk.get('lico') else 1) & ~Mk['prz'] & ~Mk['drzwi'] & ~Mk['uz'] | mask
        if len(ps) > 1 and ndimage.label(mask)[1] > 1:
            r_uw = 'części nie stykają się – połączona jest tylko największa'
        else:
            r_uw = None
        # otwarte = pomieszczenie styka sie z obrysem budynku tam, gdzie nie ma sciany (przerwa > ok. 2 m), na >= 0,6 m
        bez_sc = ~ndimage.binary_dilation(Mk['prz_d'], iterations=3)
        styk = ndimage.binary_dilation(mask, iterations=2) & ~Mk['budynek'] & bez_sc
        otw = bool(styk.sum() * KOM / 2 >= 0.6)
        dub = [zajete[e] for e in ety if e in zajete]
        for e in ety:
            zajete.setdefault(e, ps[0]['id'])
        p0 = ps[0]
        r = {'id': p0['id'], 'ids': [p['id'] for p in ps], 'nazwa': p0.get('nazwa', ''), 'seed': p0['seed']}
        r.update(opis_pom(mask, Mk, D, PLk, kat))
        r['polaczone'] = len(ps) > 1
        r['ocena'] = r_uw if r_uw else 'otwarte – domknij ścianę' if otw else ('to samo co nr ' + ','.join(map(str, dub)) + ' – podziel kreską' if dub else 'ok')
        wyn.append(r)
    wyn.sort(key=lambda r: r['id'])
    for i, r in enumerate(wyn, 1):
        r['nr'] = i
    return wyn, Mk



# ---------------------------------------------------------------- automatyczny podzial z linii scian (7.12.2026)
def _domkniecia(PLk, W, o, maks=2.4):
    """Proste odcinki od koncow linii scian wzdluz sciany do najblizszej sciany (do maks m) - kandydaci na domkniecie
    drzwi i otworow. Dwa przebiegi: w drugim konce bez domkniecia trafiaja tez w domkniecia z pierwszego (drzwi przy
    narozniku, gdzie schodza sie trzy pokoje)."""
    sh = W.shape; K = []
    for przebieg in (0, 1):
        Wd = ndimage.binary_dilation(W)
        if przebieg:
            for a_, b_ in K:
                rysuj(Wd, o, [a_, b_])
            Wd = ndimage.binary_dilation(Wd)
        mam = {(round(a_[0], 3), round(a_[1], 3)) for a_, b_ in K}; nowe = []
        for pl in PLk.get('sciany', []):
            pl = np.asarray(pl, float)
            if len(pl) < 2 or np.hypot(*(pl[-1] - pl[0])) < 0.25:
                continue
            for kon, sas in ((pl[0], pl[1]), (pl[-1], pl[-2])):
                d_ = kon - sas; L_ = np.hypot(*d_)
                if L_ < 1e-6 or (round(kon[0], 3), round(kon[1], 3)) in mam:
                    continue
                t_ = d_ / L_
                for s_ in np.arange(0.08, maks, KOM / 2):
                    p_ = kon + t_ * s_; i_, j_ = np.floor((p_ - o) / KOM).astype(int)
                    if not (0 <= i_ < sh[0] and 0 <= j_ < sh[1]):
                        break
                    if Wd[i_, j_]:
                        if s_ > 0.12:
                            nowe.append((kon, p_ + t_ * 0.06))       # trafienie w poszerzona sciane - 6 cm dalej, bez szczeliny
                        break
        K += nowe
    return K


def _klasa_domkniec(K, Dk, o, log=print):
    """7.12.2026: kazde domkniecie (przerwa w liniach scian) -> 'drzwi' (nad nim nadproze: punkty 2,10 m .. sufit),
    'otwarte' (sufit widoczny, nadproza brak - korytarz / przejscie bez scian) albo '?' (brak danych).
    Zwraca liste (klasa, udzial nadproza)."""
    nad = Dk.get('nad'); ok = Dk.get('nadok')
    if nad is None or ok is None:
        return [('?', 0.0)] * len(K)
    nad_d = ndimage.binary_dilation(nad, iterations=2)         # +-6 cm w poprzek (lico, szum)
    # sciana w pasie 1,0-1,9 m pod domknieciem = to nie otwor, tylko brak linii przy istniejacej scianie (szafa, rzadkie
    # punkty) - wtedy "nadproze" nic nie znaczy (pierwsza proba 7.12: 73 z 96 domkniec wychodzilo jako drzwi)
    dol_d = ndimage.binary_dilation(Dk['prz'], iterations=2)
    sh = nad.shape; wyn = []
    for a_, b_ in K:
        a_ = np.asarray(a_, float); b_ = np.asarray(b_, float); L_ = np.hypot(*(b_ - a_))
        if L_ < 0.3:
            wyn.append(('?', 0.0)); continue
        t = np.linspace(0.10 / L_, 1 - 0.10 / L_, max(4, int(L_ / KOM)))[:, None]
        ij = np.floor((a_ + (b_ - a_) * t - o) / KOM).astype(int); ij = ij[((ij >= 0) & (ij < sh)).all(1)]
        if not len(ij):
            wyn.append(('?', 0.0)); continue
        fn = float(nad_d[ij[:, 0], ij[:, 1]].mean()); fs = float(ok[ij[:, 0], ij[:, 1]].mean())
        fd = float(dol_d[ij[:, 0], ij[:, 1]].mean())
        k = 'sciana' if fd >= 0.5 else 'drzwi' if (fn >= 0.5 and fd < 0.25) else ('otwarte' if fn < 0.15 and fd < 0.25 and fs >= 0.7 else '?')
        wyn.append((k, round(fn, 2)))
    return wyn


def pom_auto(PLk, Dk, pom_ws, trasa_xy, amin=1.0, a_ws=3.0, f_ws=0.5, log=print):
    """Pomieszczenia z LINII SCIAN rzutu (jak w 'Popraw pomieszczenia' - Piotr akceptuje taki podzial: proste boki do lica),
    a nie z rastra punktow. Gdzie linie maja przerwy (drzwi bez wykrytego otworu) i obszar obejmuje kilka pokoi
    z podzialu dotychczasowego (pom_ws, watershed l2_rzut), dzielimy go prostymi odcinkami od koncow scian
    (_domkniecia); gdy tak sie nie da - zostaje w calosci. Kawalki za scianami zewnetrznymi, nieodwiedzone, i waskie
    szczeliny odpadaja. Zwraca (pomieszczenia jak w pomieszczenia.json, odcinki domkniec rozdzielajace pokoje)."""
    from matplotlib.path import Path
    Mk = maski(Dk, [], R_DRZWI); lab = Mk['lab']; o = np.asarray(Mk['o'], float); sh = lab.shape
    # pokoje dotychczasowego podzialu na tej siatce
    ii, jj = np.mgrid[0:sh[0], 0:sh[1]]; C = (np.c_[ii.ravel(), jj.ravel()] + 0.5) * KOM + o
    LW = np.zeros(sh, int)
    for n, p in enumerate(pom_ws, 1):
        q = np.asarray(p['obrys'], float); lo, hi = q.min(0), q.max(0)
        idx = np.flatnonzero((C[:, 0] >= lo[0]) & (C[:, 0] <= hi[0]) & (C[:, 1] >= lo[1]) & (C[:, 1] <= hi[1]))
        LW.ravel()[idx[Path(q).contains_points(C[idx])]] = n
    nw = len(pom_ws); pw_ws = np.bincount(LW.ravel(), minlength=nw + 1) * KOM ** 2
    sc = ndimage.binary_dilation(Dk['sc'], iterations=2)
    hull = ndimage.binary_fill_holes(domkniecie(sc, 1.0 / KOM)) if sc.any() else np.ones(sh, bool)
    odw = np.zeros(sh, bool)
    if len(trasa_xy):
        ti = np.floor((np.asarray(trasa_xy, float) - o) / KOM).astype(int); ok = ((ti >= 0) & (ti < sh)).all(1)
        odw[ti[ok, 0], ti[ok, 1]] = True
    odw = ndimage.binary_dilation(odw, iterations=3)
    K = _domkniecia(PLk, Mk['prz'], o)
    NADP = os.environ.get('L2_POM_NADPROZE', '0') == '1'      # do oceny: domyslnie wylaczone
    KL = _klasa_domkniec(K, Dk, o) if NADP else [('?', 0.0)] * len(K)
    if NADP and K:
        log('domkniecia: ' + ', '.join(f'{c}' for c in ('drzwi', 'otwarte', 'sciana', '?')) + ' = ' +
            ', '.join(str(sum(1 for k_ in KL if k_[0] == c)) for c in ('drzwi', 'otwarte', 'sciana', '?')))
    KRs = []
    for a_, b_ in K:                                         # kazde domkniecie osobno (jak dorysowana sciana w maski())
        x_ = np.zeros(sh, bool); rysuj(x_, o, [a_, b_]); KRs.append(ndimage.binary_dilation(x_))
    uzyte = []
    nowy = np.zeros(sh, np.int32); n_ = 0; info = {'podzielone': 0, 'poza': 0, 'waskie': 0, 'bez_podzialu': 0}
    for e in np.unique(lab[lab > 0]):
        m = lab == e; a = m.sum() * KOM ** 2
        if a < amin:
            continue
        if 2 * ndimage.distance_transform_edt(np.pad(m, 1)).max() * KOM < 0.55:       # szczelina miedzy licami, nie pokoj
            info['waskie'] += 1; continue
        if not odw[m].any() and (m & hull).sum() < 0.6 * m.sum():                    # za sciana zewnetrzna, nieodwiedzone
            info['poza'] += 1; continue
        cnt = np.bincount(LW[m], minlength=nw + 1) * KOM ** 2; cnt[0] = 0
        ws = [w for w in range(1, nw + 1) if cnt[w] >= a_ws and cnt[w] >= f_ws * pw_ws[w]]
        # 7.12.2026: obszar, ktory podzial rastrowy widzial jako jeden pokoj, tez dzielimy - ale tylko domknieciami
        # z nadprozem (drzwi), np. dwa pokoje polaczone przez przerwe w liniach scian
        tylko_drzwi = NADP and os.environ.get('L2_POM_NADPROZE_DZIEL', '0') == '1' and len(ws) <= 1 and any(KL[i_][0] == 'drzwi' and KL[i_][1] >= 0.6 and (KRs[i_] & m).any()
                                                    for i_ in range(len(K)))
        if len(ws) > 1 or tylko_drzwi:
            # domkniecia w tym obszarze; usuwamy kolejno te, po ktorych obu stronach jest ten sam pokoj (albo kawalek bez
            # pokoju) - zostaja tylko rozdzielajace rozne pokoje, wiec edytor (te odcinki jako sciany) da ten sam podzial
            Km = [i_ for i_ in range(len(K)) if (KRs[i_] & m).any() and
                  (not tylko_drzwi or (KL[i_][0] == 'drzwi' and KL[i_][1] >= 0.6))]
            while True:
                R_ = np.zeros(sh, bool)
                for i_ in Km:
                    R_ |= KRs[i_]
                cz, ncz = ndimage.label(m & ~R_)
                wl = {}
                for c_ in range(1, ncz + 1):
                    v = np.bincount(LW[cz == c_], minlength=nw + 1); v[0] = 0
                    wl[c_] = int(np.argmax(v)) if v.max() > 0 and int(np.argmax(v)) in ws else -c_
                bez = []; zle = None
                for i_ in Km:
                    a_, b_ = K[i_]; t_ = b_ - a_; L_ = np.hypot(*t_); nr_ = np.array([-t_[1], t_[0]]) / max(L_, 1e-9)
                    P_ = np.linspace(a_, b_, max(3, int(L_ / KOM)))[1:-1]; st = []
                    for zn in (1, -1):
                        c_ = set()
                        for off in (0.10, 0.16, 0.24):                    # za sasiednim domknieciem / licem - dalej
                            ij = np.floor((P_ + zn * nr_ * off - o) / KOM).astype(int); ok = ((ij >= 0) & (ij < sh)).all(1)
                            v = cz[ij[ok, 0], ij[ok, 1]]; v = v[v > 0]
                            if len(v) >= 0.5 * len(P_):
                                bc = np.bincount(v); c_ = {int(x) for x in np.flatnonzero(bc >= 0.15 * len(v))}; break
                        st.append(c_)
                    if not st[0] or not st[1] or st[0] == st[1]:
                        bez.append(i_)                                     # wzdluz sciany albo nic nie rozdziela
                    elif zle is None and KL[i_][0] != 'drzwi' and (len({wl[c] for c in st[0] | st[1]}) == 1 or KL[i_][0] == 'otwarte' or
                                          (L_ > 1.25 and max((cz == c).sum() for c in st[0] | st[1]) * KOM ** 2 < 8.0)):
                        # 7.12.2026: domkniecie z nadprozem (drzwi) zostaje zawsze; bez nadproza przy widocznym suficie
                        # (korytarz, otwarte przejscie) - laczymy, nawet gdy podzial rastrowy widzial tam dwa pokoje
                        # ... albo przejscie szersze niz drzwi miedzy dwoma malymi kawalkami = ciag korytarza
                        if os.environ.get('L2_POM_DEBUG'):
                            log(f'    usuwam {np.round(K[i_][0],2).tolist()}-{np.round(K[i_][1],2).tolist()}: czesci {st} pokoj {wl[min(st[0])]}')
                        zle = i_                                           # po obu stronach ten sam pokoj - laczymy
                    # kawalek bez pokoju (wneka drzwiowa w grubosci sciany, resztka) zostaje odciety - wnek nie liczymy
                if os.environ.get('L2_POM_DEBUG'):
                    log(f'  obszar {a:.1f} m2, pokoje {ws}, czesci {ncz} -> {[wl[c] for c in range(1, ncz + 1)]}, domkniec {len(Km)}, bez {len(bez)}, zle {zle if zle is None else [np.round(K[zle][0],2).tolist(), np.round(K[zle][1],2).tolist()]}')
                if bez:
                    Km = [x for x in Km if x not in bez]; continue
                if zle is None:
                    break
                Km.remove(zle)
            przyp = {}
            for c_ in range(1, ncz + 1):
                ac = (cz == c_).sum() * KOM ** 2
                if (wl[c_] > 0 and ac >= amin) or ac >= 2.0:                # duzy kawalek bez pokoju - osobne pomieszczenie
                    przyp.setdefault(wl[c_], []).append(c_)
            if len(przyp) > 1:
                for w in przyp:
                    n_ += 1; nowy[np.isin(cz, przyp[w])] = n_
                uzyte += [[round(float(K[i_][0][0]), 3), round(float(K[i_][0][1]), 3), round(float(K[i_][1][0]), 3), round(float(K[i_][1][1]), 3)] for i_ in Km]
                info['podzielone'] += 1; continue
            info['bez_podzialu'] += 1
        n_ += 1; nowy[m] = n_
    kat = kierunek(PLk); wyn = []
    for e in range(1, n_ + 1):
        m = nowy == e
        if m.sum() * KOM ** 2 < 0.5:
            continue
        mask = (ndimage.binary_dilation(m, iterations=2 if Mk.get('lico') else 1) & ~Mk['prz'] & ~Mk['drzwi'] & ~Mk['uz']
                & ~((nowy > 0) & (nowy != e))) | m
        r = opis_pom(mask, Mk, Dk, PLk, kat)
        v = np.bincount(LW[m], minlength=nw + 1); v[0] = 0
        stary = pom_ws[int(np.argmax(v)) - 1] if v.max() > 0 else {}
        sr_ = 0.0 if r['szer_m'] <= 0 else r['dl_m'] / r['szer_m']
        r['typ'] = 'male' if r['pow_m2'] < 2.5 else 'korytarz' if (sr_ > 2.8 and r['szer_m'] < 2.2) else 'pomieszczenie'
        styk = ndimage.binary_dilation(m, iterations=2) & ~Mk['budynek'] & ~ndimage.binary_dilation(Mk['prz_d'], iterations=3)
        otw = bool(styk.sum() * KOM / 2 >= 0.6)
        r['zamkniecie'] = 0.7 if otw else 1.0; r['ocena'] = 'do sprawdzenia' if otw else 'pewne'
        r['nazwa'] = stary.get('nazwa', '') if v.max() * KOM ** 2 >= 0.5 * m.sum() * KOM ** 2 else ''
        r.setdefault('wys_m', stary.get('wys_m')); r.setdefault('kub_m3', round(r['pow_m2'] * (r.get('wys_m') or 2.7), 1))
        r['zrodlo'] = 'linie scian'
        wyn.append(r)
    wyn.sort(key=lambda p: (-round(p['srodek'][1] / 3), p['srodek'][0]))
    for i, p in enumerate(wyn, 1):
        p['nr'] = i
    log(f"pomieszczenia z linii scian: {len(wyn)} (dotad {len(pom_ws)}); podzielonych obszarow {info['podzielone']}, "
        f"bez podzialu {info['bez_podzialu']}, odrzuconych: za sciana {info['poza']}, szczelin {info['waskie']}; domkniec {len(uzyte)}")
    return wyn, uzyte

# ---------------------------------------------------------------- operacje
def nowe_id(E):
    return max([p['id'] for p in E['pom']] + [0]) + 1


def start(PL, ED):
    """Ziarna z automatycznych pomieszczen (srodek, nazwa)."""
    for k in PL['kondygnacje']:
        E = ED['k'].setdefault(str(k['nr']), {'sciany': [], 'pom': []})
        if E['pom']:
            continue
        # 7.12.2026: odcinki, ktorymi automat (pom_auto) rozdzielil pokoje w przerwach linii scian - jako dorysowane sciany,
        # zeby edytor zaczynal od tego samego podzialu (mozna je usunac jak kazda dorysowana sciane)
        for w_ in k.get('pom_domkniecia') or []:
            if w_ not in E['sciany']:
                E['sciany'].append(list(w_))
        for p in k.get('pomieszczenia', []):
            if p.get('srodek'):
                E['pom'].append({'id': nowe_id(E), 'seed': [round(p['srodek'][0], 3), round(p['srodek'][1], 3)], 'nazwa': p.get('nazwa') or ''})


def zapisz_wyniki(wy, PL, POP):
    zapisz_json(wy, 'pomieszczenia_poprawione.json', POP)
    with open(os.path.join(wy, 'pomieszczenia_poprawione.csv'), 'w', encoding='utf-8-sig') as f:
        f.write('kondygnacja;nr;nazwa;powierzchnia m2;dl. cm;szer. cm;wysokosc cm;kubatura m3;PN-ISO 9836 m2;ocena\n')
        for k in POP['kondygnacje']:
            for p in k['pomieszczenia']:
                if 'pow_m2' not in p:
                    continue
                f.write(f"{k['nr']};{p['nr']};{p.get('nazwa', '')};{p['pow_m2']:.2f};{p['dl_m'] * 100:.0f};{p['szer_m'] * 100:.0f};"
                        f"{p.get('wys_m', 0) * 100:.0f};{p.get('kub_m3', 0):.1f};{p.get('pow_pn_iso_9836', '')};{p['ocena']}\n".replace('.', ','))
    # rzut z poprawionymi pomieszczeniami: rzut (z przekrojami, jesli sa) bez automatycznych konturow i opisow + poprawione
    import ezdxf
    from ezdxf.enums import TextEntityAlignment as TA
    if not os.path.exists(os.path.join(wy, 'rzut_przekroje.dxf')):
        try:
            import rzut_dxf; rzut_dxf.zapewnij(wy)              # rzut.dxf powstaje na zadanie (4.12.2026)
        except Exception as e:
            print('rzut.dxf z danych nieudany:', e)
    src = os.path.join(wy, 'rzut_przekroje.dxf') if os.path.exists(os.path.join(wy, 'rzut_przekroje.dxf')) else os.path.join(wy, 'rzut.dxf')
    if not os.path.exists(src):
        return
    d = ezdxf.readfile(src); msp = d.modelspace()
    for war in ('Kontur wewnętrzny', 'ARCH_OPIS POMIESZCZEN', 'ARCH_OPIS WYS POM'):
        for e in list(msp.query(f'*[layer=="{war}"]')):
            msp.delete_entity(e)
    for n, c in (('POM_OBRYS', 3), ('POM_OPIS', 7), ('POM_SCIANY_DORYSOWANE', 1)):
        if n not in d.layers:
            d.layers.add(n, color=c)
    dxk = {k['nr']: k['dx'] for k in PL['kondygnacje']}
    for k in POP['kondygnacje']:
        dx = dxk.get(k['nr'], 0.0)
        for s in k.get('sciany', []):
            msp.add_line((s[0] + dx, s[1]), (s[2] + dx, s[3]), dxfattribs={'layer': 'POM_SCIANY_DORYSOWANE'})
        for p in k['pomieszczenia']:
            if 'obrys' not in p:
                continue
            msp.add_lwpolyline([(x + dx, y) for x, y in p['obrys']], close=True, dxfattribs={'layer': 'POM_OBRYS'})
            x, y = p['srodek'][0] + dx, p['srodek'][1]
            t1 = f"{p['nr']} | {p['nazwa']}" if p.get('nazwa') else str(p['nr'])
            msp.add_text(t1, height=0.15, dxfattribs={'layer': 'POM_OPIS'}).set_placement((x, y + 0.05), align=TA.BOTTOM_CENTER)
            msp.add_text(f"{p['pow_m2']:.2f} m²".replace('.', ','), height=0.15, dxfattribs={'layer': 'POM_OPIS'}).set_placement((x, y - 0.05), align=TA.TOP_CENTER)
            if p.get('wys_m'):
                msp.add_text(f"hśw={p['wys_m'] * 100:.0f} cm", height=0.10, dxfattribs={'layer': 'POM_OPIS'}).set_placement((x, y - 0.32), align=TA.TOP_CENTER)
    d.saveas(os.path.join(wy, 'rzut_poprawiony.dxf'))


def przelicz(wy, PL, ED, tylko=None):
    D = dane(wy, PL)
    POP = wczytaj(wy, 'pomieszczenia_poprawione.json', {'kondygnacje': []})
    stare = {k['nr']: k for k in POP['kondygnacje']}
    out = []
    for k in PL['kondygnacje']:
        E = ED['k'].setdefault(str(k['nr']), {'sciany': [], 'pom': []}); E['_r'] = ED.get('r_drzwi', R_DRZWI)
        if tylko is not None and k['nr'] != tylko and k['nr'] in stare:
            out.append(stare[k['nr']]); continue
        pom, _ = policz_kond(k, D[k['nr']], E)
        E.pop('_r', None)
        out.append({'nr': k['nr'], 'pomieszczenia': pom, 'sciany': E['sciany']})
    for E in ED['k'].values():
        E.pop('_r', None)
    POP = {'kondygnacje': out, 'r_drzwi': ED.get('r_drzwi', R_DRZWI), 'czas': time.strftime('%Y-%m-%d %H:%M')}
    zapisz_wyniki(wy, PL, POP)
    return POP


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wynik'); ap.add_argument('op', choices=('start', 'dodaj', 'obrys', 'sciana', 'podziel', 'polacz', 'usun', 'usun_sciane', 'nazwa', 'drzwi', 'reset', 'cofnij', 'przesun_sciane', 'rozetnij_sciane', 'z_edytora'))
    ap.add_argument('--pts', help='obrys: x,y;x,y;... (narozniki klikniete na planie)'); ap.add_argument('--luzno', action='store_true', help='obrys bez prostowania do katow prostych')
    ap.add_argument('--k', type=int); ap.add_argument('--x', type=float); ap.add_argument('--y', type=float)
    ap.add_argument('--x2', type=float); ap.add_argument('--y2', type=float)
    ap.add_argument('--id', type=int); ap.add_argument('--id2', type=int); ap.add_argument('--nazwa', default=''); ap.add_argument('--r', type=float)
    a = ap.parse_args(); wy = a.wynik
    PL = json.load(open(os.path.join(wy, 'plan.json'), encoding='utf-8'))
    # 4.12.2026 19:00: historia do cofania (do 50 krokow) - stan pliku edycji sprzed kazdej zmiany
    ph = os.path.join(wy, 'pomieszczenia_edycja_historia.json'); pe = os.path.join(wy, 'pomieszczenia_edycja.json')
    hist = wczytaj(wy, 'pomieszczenia_edycja_historia.json', [])
    if a.op == 'cofnij':
        if not hist:
            raise SystemExit('nie ma czego cofnąć')
        poprz = hist.pop(); zapisz_json(wy, 'pomieszczenia_edycja_historia.json', hist)
        if poprz is None:                                  # przed pierwsza poprawka: jak reset (pomieszczenia z automatu)
            for f in ('pomieszczenia_edycja.json', 'pomieszczenia_poprawione.json', 'pomieszczenia_poprawione.csv', 'rzut_poprawiony.dxf'):
                try:
                    os.remove(os.path.join(wy, f))
                except OSError:
                    pass
            print(json.dumps({'ok': True, 'cofniete': True, 'zostalo': len(hist)})); return
        zapisz_json(wy, 'pomieszczenia_edycja.json', poprz)
        POP = przelicz(wy, PL, poprz, None)
        print(json.dumps({'ok': True, 'cofniete': True, 'zostalo': len(hist),
                          'pomieszczen': sum(len(k['pomieszczenia']) for k in POP['kondygnacje'])})); return
    if a.op != 'start' or not os.path.exists(pe):
        hist.append(wczytaj(wy, 'pomieszczenia_edycja.json', None)); zapisz_json(wy, 'pomieszczenia_edycja_historia.json', hist[-50:])
    if a.op == 'reset':
        for f in ('pomieszczenia_edycja.json', 'pomieszczenia_poprawione.json', 'pomieszczenia_poprawione.csv', 'rzut_poprawiony.dxf'):
            try:
                os.remove(os.path.join(wy, f))
            except OSError:
                pass
        print(json.dumps({'ok': True})); return
    ED = wczytaj(wy, 'pomieszczenia_edycja.json', {'wersja': 1, 'r_drzwi': R_DRZWI, 'k': {}})
    tylko = a.k
    if a.op == 'start' or not ED['k']:
        start(PL, ED); tylko = None
        # punkty z automatu w tym samym obszarze (np. kilka w jednej hali) - zostaje jeden, bez kopii pomieszczenia
        D = dane(wy, PL)
        for k in PL['kondygnacje']:
            E_ = ED['k'][str(k['nr'])]; Mk = maski(D[k['nr']], E_['sciany'], ED.get('r_drzwi', R_DRZWI)); byly = set(); zost = []
            for p in E_['pom']:
                e = do_kom(Mk, *p['seed'])
                if e and e in byly:
                    continue
                byly.add(e); zost.append(p)
            E_['pom'] = zost
    E = ED['k'].setdefault(str(a.k), {'sciany': [], 'pom': []}) if a.k is not None else None
    if a.op == 'dodaj':
        E['pom'].append({'id': nowe_id(E), 'seed': [round(a.x, 3), round(a.y, 3)], 'nazwa': a.nazwa})
    elif a.op == 'obrys':
        # pomieszczenie obrysowane recznie (narozniki po licu scian), wyprostowane do kierunku scian kondygnacji
        try:
            pts = np.array([[float(v) for v in q.split(',')] for q in (a.pts or '').split(';')], float)
        except ValueError:
            raise SystemExit('zle punkty obrysu')
        if len(pts) < 3 or pts.shape[1] != 2:
            raise SystemExit('obrys: co najmniej 3 narozniki')
        PLk = next(k for k in PL['kondygnacje'] if k['nr'] == a.k)
        inf_ = {}
        if not a.luzno:
            try:
                Dk = dane(wy, PL)[a.k]
            except Exception:
                Dk = None
            pts = prostuj_obrys(pts, kierunek(PLk), D=Dk, info=inf_)
        pole = abs(np.dot(pts[:, 0], np.roll(pts[:, 1], 1)) - np.dot(pts[:, 1], np.roll(pts[:, 0], 1))) / 2
        if pole < MIN_POW:
            raise SystemExit('obrys za maly (ponizej 0,5 m2)')
        # punkt opisu: srodek ciezkosci, a gdy wypada poza obrysem (ksztalt L) - srodek najdluzszego boku wsuniety do srodka
        c = pts.mean(0)
        if not w_wielokacie(pts, np.array([c[0]]), np.array([c[1]]))[0]:
            for t in np.linspace(0.1, 0.9, 9):
                q = pts[0] * (1 - t) + pts[len(pts) // 2] * t
                if w_wielokacie(pts, np.array([q[0]]), np.array([q[1]]))[0]:
                    c = q; break
        # automatyczne / wskazane pomieszczenia, ktorych punkt lezy w nowym obrysie, ustepuja mu
        w_srodku = lambda p: w_wielokacie(pts, np.array([p['seed'][0]]), np.array([p['seed'][1]]))[0]
        E['pom'] = [p for p in E['pom'] if not w_srodku(p)]
        E['pom'].append({'id': nowe_id(E), 'seed': [round(float(c[0]), 3), round(float(c[1]), 3)], 'nazwa': a.nazwa,
                         'obrys': np.round(pts, 3).tolist()})
    elif a.op in ('sciana', 'podziel'):
        if np.hypot(a.x2 - a.x, a.y2 - a.y) < 0.1:
            raise SystemExit('za krotka kreska')
        if a.op == 'podziel':                              # ziarno po drugiej stronie kreski w kazdym przecietym pomieszczeniu
            D = dane(wy, PL)[a.k]; PLk = next(k for k in PL['kondygnacje'] if k['nr'] == a.k)
            E['_r'] = ED.get('r_drzwi', R_DRZWI)
            M0 = maski(D, E['sciany'], E['_r'])
            nowe = E['sciany'] + [[round(a.x, 3), round(a.y, 3), round(a.x2, 3), round(a.y2, 3)]]
            M1 = maski(D, nowe, E['_r']); E.pop('_r')
            for p in list(E['pom']):
                e0 = do_kom(M0, *p['seed'])
                if not e0:
                    continue
                e1 = do_kom(M1, *p['seed'])
                czesci = np.unique(M1['lab'][(M0['lab'] == e0) & (M1['lab'] > 0)])
                for c in czesci:
                    if c == e1 or any(do_kom(M1, *q['seed']) == c for q in E['pom']):
                        continue
                    m = M1['lab'] == c
                    if m.sum() * KOM * KOM < MIN_POW:
                        continue
                    dt = ndimage.distance_transform_edt(m); ci = np.unravel_index(np.argmax(dt), dt.shape)
                    s = (np.array(ci) + 0.5) * KOM + M1['o']
                    E['pom'].append({'id': nowe_id(E), 'seed': [round(float(s[0]), 3), round(float(s[1]), 3)], 'nazwa': ''})
        E['sciany'].append([round(a.x, 3), round(a.y, 3), round(a.x2, 3), round(a.y2, 3)])
    elif a.op == 'polacz':
        grp = lambda i: next((p.get('grupa') or p['id'] for p in E['pom'] if p['id'] == i), None)
        ga, gb = grp(a.id), grp(a.id2)
        if ga is None or gb is None:
            raise SystemExit('nie ma takiego pomieszczenia')
        for p in E['pom']:
            if (p.get('grupa') or p['id']) in (ga, gb):
                p['grupa'] = ga
    elif a.op == 'usun':
        gr = next((p.get('grupa') for p in E['pom'] if p['id'] == a.id), None)
        E['pom'] = [p for p in E['pom'] if p['id'] != a.id and not (gr and p.get('grupa') == gr)]
    elif a.op == 'przesun_sciane':                         # 4.12.2026 19:03: dorysowana sciana w nowe miejsce (cala albo jeden koniec)
        if not (0 <= a.id < len(E['sciany'])):
            raise SystemExit('nie ma takiej ściany')
        if np.hypot(a.x2 - a.x, a.y2 - a.y) < 0.1:
            raise SystemExit('za krótka kreska')
        E['sciany'][a.id] = [round(a.x, 3), round(a.y, 3), round(a.x2, 3), round(a.y2, 3)]
    elif a.op == 'z_edytora':                              # 4.12.2026 19:30: edytor rzutu (wezly i sciany) -> pomieszczenia obrysowane
        ep = wczytaj(wy, 'edytor_pom.json', {})
        nowe = []
        for q in ep.get('pom', []):
            xy = np.asarray(q.get('obrys') or [], float)
            if xy.ndim != 2 or len(xy) < 3 or xy.shape[1] != 2:
                continue
            try:
                from shapely.geometry import Polygon
                from shapely.ops import polylabel
                c_ = polylabel(Polygon(xy).buffer(0), tolerance=0.02); sd = [c_.x, c_.y]
            except Exception:
                sd = xy.mean(0).tolist()
            nowe.append({'id': len(nowe) + 1, 'seed': [round(float(sd[0]), 3), round(float(sd[1]), 3)], 'nazwa': str(q.get('nazwa') or '')[:60],
                         'obrys': np.round(xy, 3).tolist()})
        E['pom'] = nowe; E['sciany'] = []
    elif a.op == 'rozetnij_sciane':                        # 4.12.2026 19:14: dorysowana sciana -> dwie w punkcie klikniecia
        if not (0 <= a.id < len(E['sciany'])):
            raise SystemExit('nie ma takiej ściany')
        w = E['sciany'][a.id]; p0, p1 = np.array(w[:2], float), np.array(w[2:], float); v = p1 - p0
        t = float(np.clip(np.dot(np.array([a.x, a.y]) - p0, v) / max(np.dot(v, v), 1e-9), 0, 1)); c = p0 + t * v
        if min(t, 1 - t) * np.hypot(*v) < 0.1:
            raise SystemExit('za blisko końca ściany – kliknij dalej od końca')
        E['sciany'][a.id:a.id + 1] = [[w[0], w[1], round(float(c[0]), 3), round(float(c[1]), 3)], [round(float(c[0]), 3), round(float(c[1]), 3), w[2], w[3]]]
    elif a.op == 'usun_sciane':
        if 0 <= a.id < len(E['sciany']):
            E['sciany'].pop(a.id)
    elif a.op == 'nazwa':
        for p in E['pom']:
            if p['id'] == a.id:
                p['nazwa'] = a.nazwa[:60]
    elif a.op == 'drzwi':
        ED['r_drzwi'] = float(min(1.0, max(0.0, a.r))); tylko = None
    zapisz_json(wy, 'pomieszczenia_edycja.json', ED)
    POP = przelicz(wy, PL, ED, tylko)
    k_ = next((k for k in POP['kondygnacje'] if k['nr'] == a.k), None) if a.k is not None else None
    print(json.dumps({'ok': True, 'obrys': (inf_ if a.op == 'obrys' else None), 'pomieszczen': sum(len(k['pomieszczenia']) for k in POP['kondygnacje']),
                      'kond': k_['pomieszczenia'] if k_ else None}, ensure_ascii=False)[-3000:])


if __name__ == '__main__':
    main()
