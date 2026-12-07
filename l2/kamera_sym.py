#!/usr/bin/env python3
"""Symulacja wyzwalania klatek kamery z IMU Livoxa (regula z skan_web.ruch_imu) na gotowym nagraniu.

    python3 l2/kamera_sym.py <sesja> [--kat 20 --droga 0.5 --chod 0.45 --predkosc 0.8]

Wypisuje, ile klatek by powstalo i jaka droga (z trasy SLAM: _wynik/l2/petle/trasa.csv) wypada miedzy kolejnymi -
do doboru progow bez chodzenia z plecakiem. Zmiany obrazu nie symulujemy (tylko IMU + najwyzej co --przerwa s)."""
import argparse, math, os, sys
import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
import livox_bag as LB


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sesja'); ap.add_argument('--kat', type=float, default=20.0); ap.add_argument('--droga', type=float, default=0.5)
    ap.add_argument('--chod', type=float, default=0.45); ap.add_argument('--predkosc', type=float, default=0.8)
    ap.add_argument('--max-obrot', type=float, default=60.0); ap.add_argument('--fps', type=float, default=2.0)
    ap.add_argument('--przerwa', type=float, default=5.0)
    a = ap.parse_args()
    _, _, im, _ = LB.wczytaj(a.sesja)
    tr = os.path.join(a.sesja, '_wynik', 'l2', 'petle', 'trasa.csv')
    A = np.loadtxt(tr, delimiter=';', skiprows=1)
    sd = np.r_[0, np.cumsum(np.hypot(*np.diff(A[:, 1:3], axis=0).T))]
    kat = droga = om_w = akt = 0.0; g = 9.81; tp = None; ost = -9e9; T = []; AKT = []; TA = []
    for t_pi, (t_dev, gyr, acc) in im:
        t = t_pi * 1e-9
        dt = (t_dev - tp) * 1e-9 if tp else 0.005; tp = t_dev
        if not 0 < dt < 0.1:
            dt = 0.005
        om = math.degrees(math.sqrt(gyr[0] ** 2 + gyr[1] ** 2 + gyr[2] ** 2))
        om_w += (om - om_w) * min(1.0, dt / 0.05)
        if om > 1.5:
            kat += om * dt
        n = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
        g += (n - g) * min(1.0, dt / 2.0); akt += (abs(n - g) - akt) * min(1.0, dt / 0.6)
        AKT.append(akt); TA.append(t)
        if akt > a.chod:
            droga += a.predkosc * dt
        if t < A[0, 0] or t > A[-1, 0] or t - ost < 1.0 / a.fps:
            continue
        if ((kat >= a.kat or droga >= a.droga) and (om_w <= a.max_obrot or t - ost >= 1.0)) or t - ost >= a.przerwa:
            T.append(t); ost = t; kat = droga = 0.0
    T = np.array(T); AKT = np.array(AKT); TA = np.array(TA)
    v = np.gradient(np.interp(TA[::100], A[:, 0], sd), TA[::100])          # predkosc z trasy co 0,5 s
    ak = AKT[::100]; w = (TA[::100] > A[0, 0] + 2) & (TA[::100] < A[-1, 0] - 2)
    print(f'== {os.path.basename(a.sesja.rstrip("/"))}: IMU {len(im)} probek, trasa {sd[-1]:.0f} m / {A[-1, 0] - A[0, 0]:.0f} s')
    for nazwa, m in (('postoj (< 0,1 m/s)', w & (v < 0.1)), ('wolno (0,1-0,4)', w & (v >= 0.1) & (v < 0.4)), ('chod (> 0,4 m/s)', w & (v >= 0.4))):
        if m.sum() > 3:
            print(f'   drgania akcelerometru, {nazwa}: p10 {np.percentile(ak[m], 10):.2f}, mediana {np.median(ak[m]):.2f}, p90 {np.percentile(ak[m], 90):.2f} m/s2 ({m.sum() / 2:.0f} s)')
    if len(T) > 2:
        d = np.diff(T); dk = np.diff(np.interp(T, A[:, 0], sd))
        print(f'   klatek {len(T)} ({len(T) / (A[-1, 0] - A[0, 0]):.2f}/s); droga miedzy klatkami: mediana {np.median(dk):.2f} m, p90 {np.percentile(dk, 90):.2f}, max {dk.max():.2f} m; > 1 m: {(dk > 1).sum()}, > 2 m: {(dk > 2).sum()}; odstep max {d.max():.1f} s')


if __name__ == '__main__':
    main()
