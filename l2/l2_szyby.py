"""Odbicia w szybach i widok przez okna przy nagraniu dom + teren - 19.12.2026 (Piotr: "znow cos dodatkowo nalozylo sie").

Nagranie 19.12 11:28 (obejscie dzialki + dwa poziomy domu w jednym): nad podjazdem wisialy dwie pionowe plaszczyzny z rogiem
90 st., gora na wysokosci sufitu parteru - sciany pokoju odbite w szybach, gdy czujnik byl w srodku. Przyciecie do budynku
(l2_ciecia) dla terenu jest wylaczone, wiec nic ich nie usuwalo.

Regula (na promieniach z promienie.npz): komorka POZA obrysem domu, do ktorej trafialy wylacznie pomiary z WNETRZA domu -
do wyciecia. To, co stoi na zewnatrz naprawde, widac tez z obejscia. Komorka bez zadnego promienia w probce zostaje.
Tylko gdy czesc trasy byla w domu, a czesc na zewnatrz."""
import os

import numpy as np

KOM = 0.25


def _w(W, P):
    from l2_wytnij import w_wielokacie
    return w_wielokacie(W, P[:, 0], P[:, 1])


def _rozszerz(W, d):
    from shapely.geometry import Polygon
    p = Polygon(W).buffer(0).buffer(d, join_style=2)
    if p.is_empty:
        return None
    if p.geom_type != 'Polygon':
        p = max(p.geoms, key=lambda q: q.area)
    return np.asarray(p.exterior.coords)[:-1]


def komorki(wy, obrysy, zapas=0.30, log=print):
    """obrysy domow w ukladzie chmury -> (lo, ksz, zle[bool 3D]) albo None"""
    p = os.path.join(wy, 'promienie.npz')
    if not os.path.isfile(p) or not obrysy:
        return None
    from scipy import ndimage as ND
    Z = np.load(p); K, zr, S = Z['konce'].astype(float), Z['zr'].astype(np.int64), Z['zrodla'].astype(float)
    zr = np.clip(zr, 0, len(S) - 1)
    ws = np.zeros(len(S), bool); kz = np.ones(len(K), bool)
    for W in obrysy:
        ws |= _w(_rozszerz(W, -0.15) if _rozszerz(W, -0.15) is not None else W, S)
        kz &= ~_w(_rozszerz(W, zapas), K)
    if ws.mean() < 0.03 or ws.mean() > 0.97:
        log(f'szyby: trasa w domu {100 * ws.mean():.0f} % - pominiete'); return None
    K, wn = K[kz], ws[zr[kz]]
    lo = K.min(0) - 2 * KOM; ksz = tuple(np.ceil((K.max(0) + 2 * KOM - lo) / KOM).astype(int) + 1)
    q = np.ravel_multi_index(np.floor((K - lo) / KOM).astype(int).T, ksz); N = int(np.prod(ksz))
    nw = np.bincount(q[wn], minlength=N).reshape(ksz); nz = np.bincount(q[~wn], minlength=N).reshape(ksz)
    # sasiedztwo 3x3x3: probka promieni jest rzadka (co ktorys pomiar), pojedyncza komorka bywa pusta
    kr = np.ones(3); s3 = lambda a: ND.convolve1d(ND.convolve1d(ND.convolve1d(a.astype(np.float32), kr, 0, mode='constant'), kr, 1, mode='constant'), kr, 2, mode='constant')
    w3, z3 = s3(nw), s3(nz)
    zle = (w3 >= 1) & (z3 <= 0.02 * w3) & (nz == 0)
    log(f'szyby: trasa w domu {100 * ws.mean():.0f} %, promieni z domu poza obrys {int(wn.sum())}, komorek do wyciecia {int(zle.sum())}')
    return lo, ksz, zle


def maska(P, kom, obrysy, zapas=0.30):
    """punkty chmury do wyciecia"""
    lo, ksz, zle = kom; P = np.asarray(P, float)[:, :3]
    q = np.floor((P - lo) / KOM).astype(np.int64); ok = ((q >= 0) & (q < ksz)).all(1)
    m = np.zeros(len(P), bool); m[ok] = zle.ravel()[np.ravel_multi_index(q[ok].T, ksz)]
    i = np.flatnonzero(m)
    for W in obrysy:
        if len(i):
            m[i[_w(_rozszerz(W, zapas), P[i])]] = False
        i = np.flatnonzero(m)
    return m


def obrysy_domow(PL):
    """domy z planu terenu w ukladzie chmury"""
    from l2_wytnij import do_surowej
    out = []
    for i, k in enumerate(PL.get('kondygnacje', [])):
        for d in ((k.get('teren') or {}).get('domy') or []):
            if len(d.get('obrys') or []) >= 4:
                out.append(do_surowej(PL, i, np.asarray(d['obrys'], float)[:-1]))
    return out
