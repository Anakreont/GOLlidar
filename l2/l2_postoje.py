"""Postoje operatora w gestej chmurze (3.12.2026, Piotr: "to tez moge stanac w miejscu").

Gdy czujnik stoi, nie ma rozmycia od krokow ani bledu trasy miedzy kolejnymi pozycjami - zostaje sam szum pomiaru
odleglosci. Dlatego:
 1. przedzialy(): chwile, w ktorych czujnik stoi (predkosc i obrot z pozycji SLAM, co najmniej MIN_S sekund);
 2. gesta chmura zbiera punkty z postojow (do ZASIEG m) osobno od punktow z marszu (l2_petle.gesta_chmura);
 3. polacz(): tam, gdzie postoj dobrze pokryl powierzchnie, punkty z marszu lezace tuz przy niej (<= ODSTEP) wypadaja,
    a punkty z postoju sa dosuwane do lokalnej plaszczyzny (srednia z wielu pomiarow -> lico sciany jako cienka warstwa).
    Druga strona cienkiej scianki (>= 7 cm dalej) zostaje, miejsca niewidziane z postoju zostaja z marszu.
Wylaczenie: L2_POSTOJE=0. Zalecenie w terenie: 5-10 s bez ruchu mniej wiecej na srodku kazdego pomieszczenia.
"""
import os
import numpy as np

V_MAX = float(os.environ.get('L2_POSTOJ_V', '0.06'))          # m/s - plecak na stojacym czlowieku lekko sie kolysze
W_MAX = np.radians(float(os.environ.get('L2_POSTOJ_W', '12')))  # rad/s
MIN_S = float(os.environ.get('L2_POSTOJ_MIN_S', '2.0'))
ZASIEG = float(os.environ.get('L2_POSTOJ_ZASIEG', '8.0'))     # dalsze pomiary z postoju traktowane jak z marszu (blad kata)
ODSTEP = 0.045                                                # punkt z marszu blizej powierzchni z postoju = jej rozmycie
BLOK = 0.06; MIN_TRAF = 12                                    # blok 6 cm "pokryty" przez postoj od tylu trafien


def wlaczone():
    return os.environ.get('L2_POSTOJE', '1') != '0'


def przedzialy(czasy, R, t, okno=0.5, margines=0.3):
    """Przedzialy czasu [(t0, t1)], w ktorych czujnik stoi. czasy N (rosnace), R N x 3 x 3, t N x 3."""
    czasy = np.asarray(czasy, float); t = np.asarray(t, float); R = np.asarray(R, float)
    if len(czasy) < 10 or czasy[-1] - czasy[0] < MIN_S:
        return []
    tg = np.arange(czasy[0], czasy[-1], 0.05)
    a = np.clip(np.searchsorted(czasy, tg - okno / 2), 0, len(czasy) - 1)
    b = np.clip(np.searchsorted(czasy, tg + okno / 2), 0, len(czasy) - 1)
    dt = np.maximum(czasy[b] - czasy[a], 1e-3)
    v = np.linalg.norm(t[b] - t[a], axis=1) / dt
    sl = np.einsum('nij,nij->n', R[a], R[b])                   # slad R_a^T R_b
    w = np.arccos(np.clip((sl - 1.0) / 2.0, -1.0, 1.0)) / dt
    stoi = (v < V_MAX) & (w < W_MAX) & (czasy[b] - czasy[a] > okno * 0.6)
    out = []
    kr = np.flatnonzero(np.diff(np.r_[0, stoi.astype(np.int8), 0]))
    for i0, i1 in zip(kr[::2], kr[1::2]):
        t0, t1 = tg[i0] + margines, tg[i1 - 1] - margines
        if t1 - t0 >= MIN_S:
            out.append((float(t0), float(t1)))
    return out


def w_postoju(tp, prz):
    """Numer postoju dla czasu kazdego punktu (-1 = marsz)."""
    tp = np.asarray(tp, float)
    if not prz:
        return np.full(len(tp), -1)
    P = np.asarray(prz, float)
    i = np.searchsorted(P[:, 0], tp, side='right') - 1
    return np.where((i >= 0) & (tp <= P[np.clip(i, 0, len(P) - 1), 1]), i, -1)


def _klucz(q):
    q = q.astype(np.int64) + (1 << 20)
    return (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]


def wygladz(P, n, r=0.20, k=16, min_k=6, max_sigma=0.035, max_ruch=0.08):
    """Punkty JEDNEGO postoju dosuniete do lokalnej plaszczyzny. Plaszczyzna z srodkow blokow 6 cm (kazdy to srednia
    z wielu pomiarow, wazona liczba trafien) - z jednego miejsca widac jedno lico sciany, wiec druga strona cienkiej
    scianki nie miesza sie do dopasowania. Punkt rusza sie tylko tam, gdzie otoczenie jest plaskie; naroza, krawedzie
    i drobne przedmioty zostaja bez zmian. Zwraca (punkty, maska przesunietych)."""
    from scipy.spatial import cKDTree
    P = np.asarray(P, float); n = np.asarray(n, float)
    ruszone = np.zeros(len(P), bool)
    if len(P) < 500:
        return P, ruszone
    kb = _klucz(np.floor(P / BLOK)); u, inv = np.unique(kb, return_inverse=True)
    wb = np.bincount(inv, n, len(u))
    C = np.stack([np.bincount(inv, P[:, i] * n, len(u)) for i in range(3)], 1) / wb[:, None]
    dobre = wb >= MIN_TRAF
    if dobre.sum() < min_k * 2:
        return P, ruszone
    C, wb = C[dobre], wb[dobre]
    dr = cKDTree(C); out = P.copy()
    for i0 in range(0, len(P), 200_000):
        Q = P[i0:i0 + 200_000]
        d, ix = dr.query(Q, k=k, distance_upper_bound=r, workers=-1)
        ok = np.isfinite(d); ix = np.where(ok, ix, 0)
        w = np.where(ok, wb[ix], 0.0); sw = np.maximum(w.sum(1), 1e-9)
        N_ = C[ix]
        c = (N_ * w[:, :, None]).sum(1) / sw[:, None]
        D = (N_ - c[:, None, :]) * np.sqrt(w)[:, :, None]
        K = np.einsum('mki,mkj->mij', D, D) / sw[:, None, None]
        wl, wek = np.linalg.eigh(K)
        nor = wek[:, :, 0]
        plaski = (ok.sum(1) >= min_k) & (wl[:, 0] < max_sigma ** 2) & (wl[:, 0] < 0.2 * wl[:, 1]) & (wl[:, 1] > 0.03 ** 2)
        s_ = np.einsum('mi,mi->m', Q - c, nor)
        ruch = plaski & (np.abs(s_) < max_ruch)
        out[i0:i0 + len(Q)][ruch] = (Q - s_[:, None] * nor)[ruch]
        ruszone[i0:i0 + len(Q)] = ruch
    return out, ruszone


def polacz(postoje, PM, nM, log=print, gladz=True):
    """postoje = [(PS, nS), ...] - chmura kazdego postoju osobno; PM, nM - chmura z marszu.
    Zwraca (P, n, slownik z liczbami)."""
    from scipy.spatial import cKDTree
    PM = np.asarray(PM, float); nM = np.asarray(nM, float)
    gladz = gladz and os.environ.get('L2_POSTOJE_GLADZ', '1') != '0'
    st = {'pkt_postoje': int(sum(len(p) for p, _ in postoje)), 'pkt_marsz': int(len(PM)), 'dosuniete_do_plaszczyzny': 0}
    czesci, wagi, lica = [], [], []
    for PS, nS in postoje:
        PS = np.asarray(PS, float); nS = np.asarray(nS, float)
        if not len(PS):
            continue
        if gladz:
            PS, rus = wygladz(PS, nS)
            st['dosuniete_do_plaszczyzny'] += int(rus.sum())
            if rus.any():
                lica.append(PS[rus])
        czesci.append(PS); wagi.append(nS)
    if not czesci:
        return PM, nM, st
    usun = np.zeros(len(PM), bool)
    if lica:                                                          # punkty z marszu tuz przy licach wyznaczonych z postojow
        L_ = np.vstack(lica)
        gr = 3 * BLOK
        # 4.12.2026: blok marszu jest kandydatem, gdy ktorys z 27 sasiadow jest blokiem lica - zamiast 27 przeszukan calej
        # chmury (np.isin na 12 mln punktow, ok. 15 s) jedno przeszukanie zbioru blokow lic poszerzonego o sasiadow (ten sam wynik)
        cS = np.unique(np.floor(L_ / gr).astype(np.int64), axis=0)
        kS = np.unique(np.concatenate([_klucz(cS - np.array([dx, dy, dz])) for dx in (-1, 0, 1) for dy in (-1, 0, 1) for dz in (-1, 0, 1)]))
        qM = np.floor(PM / gr).astype(np.int64)
        kand = np.isin(_klucz(qM), kS)
        if kand.any():
            d, _ = cKDTree(L_).query(PM[kand], k=1, distance_upper_bound=ODSTEP, workers=-1)
            usun[np.flatnonzero(kand)[np.isfinite(d)]] = True
    st['usuniete_z_marszu'] = int(usun.sum())
    P = np.vstack([PM[~usun]] + czesci); n = np.r_[nM[~usun], np.concatenate(wagi)]
    # chmura pelna (do podgladu 3D): wszystkie punkty z marszu + punkty z postojow - gestosc bez strat
    st['_pelna'] = (np.vstack([PM] + czesci), np.r_[nM, np.concatenate(wagi)]) if usun.any() else None
    log(f"postoje: {st['pkt_postoje']} pkt z postojow, dosunietych do plaszczyzny {st['dosuniete_do_plaszczyzny']}, "
        f"usunietych punktow z marszu przy tych licach {st['usuniete_z_marszu']}")
    return P, n, st
