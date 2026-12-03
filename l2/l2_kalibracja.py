#!/usr/bin/env python3
"""Autokalibracja katow L2 z nagrania (3.12.2026) - bez zapisu do urzadzenia.

    python l2_kalibracja.py <katalog_sesji> [--wynik kalibracja_l2.json] [--min-postoj 2.0]

Po co: fabryczne parametry kalibracji L2 (w kazdym pakiecie chmury: alpha_angle_bias, beta_angle, xi_angle,
b_axis_dist...) bywaja niedokladne (projekt markgol/L2diagnostic, ten sam sprzet 2.2.1.1 / firmware 2.8.11.1) -
skutkiem jest podwojny obraz i rozmycie powierzchni. Kazdy punkt otoczenia L2 widzi DWA razy na obrot glowicy:
przednia polowa linii lustra (kat pionowy < 90 st.) i tylna (> 90 st.) pol obrotu pozniej. Przy dobrej kalibracji
oba obrazy sie pokrywaja; przy zlej rozjezdzaja sie.

Metoda: fragmenty nagrania, w ktorych L2 STOI (zyroskop i przyspieszenie spokojne >= min-postoj s) - wtedy punkty
w ukladzie czujnika opisuja nieruchoma scene bez SLAM-u. Punkty grupowane w komorki 20 cm (wg kalibracji
fabrycznej); koszt = srednia grubosc (najmniejsza wartosc wlasna kowariancji) komorek plaskich; minimalizacja po
alpha_angle_bias, beta_angle, xi_angle, b_axis_dist. Przesuniecie i skala zasiegu NIE sa tu wyznaczane (grubosc
komorek ich nie widzi) - do tego sluzy porownanie wysokosci pomieszczenia z dalmierzem.

Wynik: kalibracja_l2.json (parametry fabryczne, dobrane, grubosc przed/po, liczba komorek) - do uzycia w dekoderze.
"""
import argparse, json, math, os, struct, sys

import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(TU, '..')); sys.path.insert(0, TU)
import l2_protokol as P

NAZWY = ('a_axis_dist', 'b_axis_dist', 'theta_angle_bias', 'alpha_angle_bias', 'beta_angle', 'xi_angle', 'range_bias', 'range_scale')
STROJONE = ('alpha_angle_bias', 'beta_angle', 'xi_angle', 'b_axis_dist')


def surowe(d):
    """Pakiet chmury -> (kalibracja[8], kat poziomy th bez biasu, kat pionowy al bez biasu, zasieg surowy, rmin, rmax)."""
    o = 16 + 36
    kal = struct.unpack_from('<8f', d, o); o += 32
    h0, hstep, okres, rmin, rmax, a0, astep, tstep = struct.unpack_from('<8f', d, o); o += 32
    n = min(struct.unpack_from('<I', d, o)[0], 300); o += 4
    r = np.frombuffer(d, '<u2', n, o).astype(float)
    j = np.arange(n)
    return kal, h0 + j * hstep, a0 + j * astep, r, rmin, rmax


def xyz(th, al, r, p):
    """Punkty XYZ z katow i zasiegu dla kalibracji p (kolejnosc NAZWY) - jak l2_protokol.chmura."""
    a_dist, b_dist, th_b, al_b, beta, xi, r_bias, r_scale = p
    rf = r_scale * (r + r_bias)
    sb, cb, sx, cx = math.sin(beta), math.cos(beta), math.sin(xi), math.cos(xi)
    a = al + al_b; t = th + th_b
    A = (-cb * sx + sb * cx * np.sin(a)) * rf + b_dist
    B = np.cos(a) * cx * rf
    C = (sb * sx + cb * cx * np.sin(a)) * rf
    return np.c_[np.cos(t) * A - np.sin(t) * B, np.sin(t) * A + np.cos(t) * B, C + a_dist]


def postoje(ti, gyr, acc, min_s=2.0, prog_g=0.04, prog_a=0.25):
    """Odcinki czasu, w ktorych L2 stoi: |zyroskop| < prog_g rad/s i odchylenie |przyspieszenia| < prog_a m/s2 (okno 0,5 s)."""
    g = np.linalg.norm(gyr, axis=1); a = np.linalg.norm(acc, axis=1)
    k = max(3, int(0.5 / max(np.median(np.diff(ti)), 1e-3)))
    ker = np.ones(k) / k
    gs = np.convolve(g, ker, 'same')
    asd = np.sqrt(np.maximum(np.convolve(a * a, ker, 'same') - np.convolve(a, ker, 'same') ** 2, 0))
    ok = (gs < prog_g) & (asd < prog_a)
    wyn, i = [], 0
    while i < len(ok):
        if ok[i]:
            j = i
            while j + 1 < len(ok) and ok[j + 1]:
                j += 1
            if ti[j] - ti[i] >= min_s:
                wyn.append((float(ti[i]) + 0.3, float(ti[j]) - 0.3))
            i = j + 1
        else:
            i += 1
    return wyn


class Koszt:
    """Grubosc plaskich komorek 20 cm; przynaleznosc punktow do komorek ustalona raz, z kalibracji poczatkowej."""
    def __init__(self, zestawy, p0, kom=0.20, min_pkt=40):
        self.Z = zestawy; self.p0 = np.array(p0, float); self.grupy = []
        for th, al, r in zestawy:
            X = xyz(th, al, r, self.p0)
            q = np.floor(X / kom).astype(np.int64); q -= q.min(0)
            klucz = (q[:, 0] * 4096 + q[:, 1]) * 4096 + q[:, 2]
            _, inv, cnt = np.unique(klucz, return_inverse=True, return_counts=True)
            przod = np.bincount(inv, (al < math.pi / 2).astype(float), len(cnt))     # komorka widziana obiema polowami linii
            lam = self._lam(X, inv, len(cnt))
            dobre = (cnt >= min_pkt) & (przod >= 8) & (cnt - przod >= 8) & (lam[:, 0] < 0.06 ** 2) & (lam[:, 0] < 0.15 * lam[:, 1])
            mapa = np.full(len(cnt), -1); mapa[dobre] = np.arange(dobre.sum())
            g = mapa[inv]; m = g >= 0
            self.grupy.append((m, g[m], int(dobre.sum())))
        self.n_kom = sum(g[2] for g in self.grupy)

    @staticmethod
    def _lam(X, inv, n):
        c = np.bincount(inv, minlength=n).astype(float); c[c == 0] = 1
        mu = np.stack([np.bincount(inv, X[:, k], n) / c for k in range(3)], 1)
        D = X - mu[inv]
        C = np.zeros((n, 3, 3))
        for a in range(3):
            for b in range(a, 3):
                C[:, a, b] = C[:, b, a] = np.bincount(inv, D[:, a] * D[:, b], n) / c
        return np.linalg.eigvalsh(C)

    def __call__(self, p):
        s = 0.0; w = 0
        for (th, al, r), (m, g, n) in zip(self.Z, self.grupy):
            if not n:
                continue
            X = xyz(th[m], al[m], r[m], p)
            lam = self._lam(X, g, n)
            s += float(np.sqrt(np.maximum(lam[:, 0], 0)).sum()); w += n
        return s / max(w, 1)


def kalibruj(zestawy, p0, log=print):
    """zestawy: lista (th, al, r) z postojow. Zwraca slownik wyniku albo None."""
    from scipy.optimize import minimize
    K = Koszt(zestawy, p0)
    if K.n_kom < 150:
        log(f'za malo plaskich komorek widzianych obiema polowami linii ({K.n_kom}) - bez kalibracji')
        return None
    ix = [NAZWY.index(n) for n in STROJONE]
    skala = np.array([0.01, 0.01, 0.01, 0.005])                       # rad, rad, rad, m - rzad wielkosci poprawek
    def f(v):
        p = np.array(p0, float); p[ix] += v * skala
        return K(p) * 1000.0
    f0 = f(np.zeros(len(ix)))
    najl = None
    for start in (np.zeros(len(ix)),):
        o = minimize(f, start, method='Powell', options={'xtol': 1e-3, 'ftol': 1e-5, 'maxfev': 4000})
        if najl is None or o.fun < najl.fun:
            najl = o
    p1 = np.array(p0, float); p1[ix] += najl.x * skala
    wyn = {'komorek': int(K.n_kom), 'grubosc_przed_mm': round(f0, 2), 'grubosc_po_mm': round(float(najl.fun), 2),
           'fabryczne': {n: float(v) for n, v in zip(NAZWY, p0)}, 'dobrane': {n: float(v) for n, v in zip(NAZWY, p1)},
           'poprawki': {n: float(p1[NAZWY.index(n)] - p0[NAZWY.index(n)]) for n in STROJONE}}
    log(f"kalibracja: {K.n_kom} komorek, srednia grubosc {f0:.2f} -> {najl.fun:.2f} mm; poprawki: "
        + ', '.join(f"{n} {np.degrees(wyn['poprawki'][n]):+.3f} st." if n != 'b_axis_dist' else f"{n} {wyn['poprawki'][n] * 1000:+.2f} mm" for n in STROJONE))
    return wyn


def z_sesji(kat, min_postoj=2.0, maks_s=12.0, log=print):
    import l2_bag as B
    R = B.wczytaj(kat)
    im = [(t,) + P.imu(d)[3:5] for t, typ, d in R if typ == P.IMU]
    if len(im) < 100:
        log('brak danych IMU w nagraniu'); return None, [], 0
    ti = np.array([x[0] for x in im]); gyr = np.array([x[1] for x in im]); acc = np.array([x[2] for x in im])
    ch = [(t, d) for t, typ, d in R if typ == P.CHMURA and len(d) >= 16 + 36 + 64 + 4 + 900]
    if not ch:
        log('brak pakietow chmury'); return None, [], 0
    tc0 = ch[0][0]
    odc = [(max(a, tc0 + 2.0), b) for a, b in postoje(ti, gyr, acc, min_postoj)]
    odc = [(a, min(b, a + maks_s)) for a, b in odc if b - a >= min_postoj]
    log(f'postoje (>= {min_postoj} s): {[(round(a - R[0][0], 1), round(b - a, 1)) for a, b in odc]} (start s, dlugosc s)')
    p0 = None; zest = []
    tch = np.array([t for t, _ in ch])
    for a, b in odc[:8]:
        th, al, r = [], [], []
        for i in np.flatnonzero((tch >= a) & (tch <= b)):
            kal, t_, a_, r_, rmin, rmax = surowe(ch[i][1])
            if p0 is None:
                p0 = kal
            rf = kal[7] * (r_ + kal[6]); m = (r_ >= 1) & (rf >= max(rmin, 0.4)) & (rf <= min(rmax, 12.0))
            th.append(t_[m]); al.append(a_[m]); r.append(r_[m])
        if th:
            th, al, r = np.concatenate(th), np.concatenate(al), np.concatenate(r)
            if len(r) > 400000:
                s_ = np.random.default_rng(0).choice(len(r), 400000, replace=False); th, al, r = th[s_], al[s_], r[s_]
            zest.append((th, al, r))
    return p0, zest, (1 if ch and struct.unpack_from('<f', ch[0][1], 16 + 36 + 32 + 20)[0] < -0.02 else 0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sesja'); ap.add_argument('--wynik'); ap.add_argument('--min-postoj', type=float, default=2.0)
    ap.add_argument('--wspolna', help='dopisz poprawki do wspolnego pliku (np. <katalog nagran>/_l2_kalibracja.json) pod kluczem trybu kata')
    a = ap.parse_args()
    p0, zest, tryb = z_sesji(a.sesja, a.min_postoj)
    print('tryb kata:', 'szeroki (192 st.)' if tryb else 'standardowy (180 st.)')
    if not zest:
        print('brak postojow w nagraniu - nagraj 30 s z L2 stojacym nieruchomo w pomieszczeniu (najlepiej 2-3 ustawienia)')
        return 2
    print('kalibracja fabryczna z pakietu:', {n: round(float(v), 6) for n, v in zip(NAZWY, p0)})
    print('punktow w postojach:', [len(z[2]) for z in zest])
    w = kalibruj(zest, p0)
    if w is None:
        return 3
    # stabilnosc: kazdy postoj osobno (czy poprawki sie powtarzaja)
    osobno = []
    if len(zest) > 1:
        for i, z in enumerate(zest):
            wi = kalibruj([z], p0, log=lambda *x: None)
            if wi:
                osobno.append(wi['poprawki']); print(f'  postoj {i}: ' + ', '.join(f"{n} {np.degrees(v):+.3f} st." if n != 'b_axis_dist' else f"{n} {v * 1000:+.2f} mm" for n, v in wi['poprawki'].items())
                                                       + f" (grubosc {wi['grubosc_przed_mm']} -> {wi['grubosc_po_mm']} mm, {wi['komorek']} kom.)")
    w['osobno'] = osobno; w['tryb'] = tryb
    if a.wspolna:
        try:
            W = json.load(open(a.wspolna))
        except (OSError, ValueError):
            W = {}
        W[str(tryb)] = dict(w['poprawki'], z_nagrania=os.path.basename(os.path.abspath(a.sesja)), grubosc_mm=[w['grubosc_przed_mm'], w['grubosc_po_mm']])
        json.dump(W, open(a.wspolna, 'w'), indent=1); print('poprawki dopisane do', a.wspolna)
    wy = a.wynik or os.path.join(a.sesja, '_wynik', 'l2', 'kalibracja_l2.json')
    os.makedirs(os.path.dirname(wy), exist_ok=True)
    json.dump(w, open(wy, 'w'), indent=1)
    print('zapisano', wy)
    return 0


if __name__ == '__main__':
    sys.exit(main())
