#!/usr/bin/env python3
"""Lekki podglad chmury L2 do przegladarki (three.js): chmura.pcd -> podglad3d.bin.

    python l2_podglad3d.py <chmura.pcd> [podglad3d.bin] [--voxel 0.03] [--max 700000]

Format (little endian):
    4 B  'L2P1'
    u32  liczba punktow N
    3 x f32  poczatek ukladu (min x, y, z) [m]
    N x 3 x u16  x, y, z w cm od poczatku
Chmura jest przerzedzana siatka (voxel, srodek komorki = pierwszy punkt) i ewentualnie losowo do --max punktow,
zeby strona dzialala tez na telefonie (700 tys. pkt = ok. 4 MB).
"""
import argparse, os, struct, sys

import numpy as np


def czytaj_pcd(plik):
    """Minimalny czytnik PCD (ascii / binary) -> tablica N x 3 (x, y, z)."""
    with open(plik, 'rb') as f:
        nag = {}
        while True:
            l = f.readline()
            if not l:
                raise SystemExit('PCD bez linii DATA')
            l = l.decode('ascii', 'replace').strip()
            if not l or l.startswith('#'):
                continue
            k, *v = l.split(); nag[k.upper()] = v
            if k.upper() == 'DATA':
                break
        pola = nag['FIELDS']; roz = list(map(int, nag['SIZE'])); typ = nag['TYPE']
        ile = list(map(int, nag.get('COUNT', ['1'] * len(pola)))); n = int(nag['POINTS'][0])
        if nag['DATA'][0] == 'ascii':
            A = np.loadtxt(f, dtype=float, ndmin=2)
            ix = [sum(ile[:pola.index(c)]) for c in 'xyz']
            return A[:, ix]
        if nag['DATA'][0] != 'binary':
            raise SystemExit('PCD binary_compressed - nieobslugiwany')
        mapa = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4', ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}
        dt = np.dtype([(p if p != '_' else f'_{i}', mapa[(t, s)], (c,) if c > 1 else ()) for i, (p, t, s, c) in enumerate(zip(pola, typ, roz, ile))])
        A = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
        return np.stack([A['x'], A['y'], A['z']], 1).astype(np.float64)


def podglad(P, voxel=0.03, maks=700000, ziarno=1):
    P = P[np.isfinite(P).all(1)]
    if not len(P):
        return P, np.zeros(3)
    # odrzucenie pojedynczych dalekich odczytow (0,1 % z kazdej strony), zeby skala nie rozjechala sie przez jeden punkt
    lo = np.percentile(P, 0.05, axis=0) - 1.0; hi = np.percentile(P, 99.95, axis=0) + 1.0
    P = P[((P >= lo) & (P <= hi)).all(1)]
    if voxel > 0:
        K = np.floor((P - P.min(0)) / voxel).astype(np.int64)
        klucz = (K[:, 0] * 73856093) ^ (K[:, 1] * 19349663) ^ (K[:, 2] * 83492791)
        _, i = np.unique(klucz, return_index=True)
        P = P[np.sort(i)]
    if len(P) > maks:
        P = P[np.random.default_rng(ziarno).choice(len(P), maks, replace=False)]
    else:                                  # kolejnosc losowa: przegladarka pokazuje pierwsze N punktow (suwak gestosci)
        P = P[np.random.default_rng(ziarno).permutation(len(P))]
    o = P.min(0)
    return P, o


def zapisz(P, o, plik):
    Q = np.clip(np.round((P - o) * 100), 0, 65535).astype('<u2')
    tmp = plik + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(b'L2P1' + struct.pack('<I3f', len(Q), *o)); f.write(Q.tobytes())
    os.replace(tmp, plik)


def czytaj_podglad(plik):
    with open(plik, 'rb') as f:
        d = f.read()
    n = struct.unpack_from('<I', d, 4)[0]; o = np.array(struct.unpack_from('<3f', d, 8))
    Q = np.frombuffer(d, '<u2', n * 3, 20).reshape(-1, 3)
    return Q.astype(np.float64) / 100 + o


def kolory_podgladu(pod, npz, wy=None, maks_odl=0.06):
    """17.12.2026: kolory z kamery (chmura_kolor.npz z l2/kamera_kolor.py) dla punktow podgladu -> <pod>.rgb
    (N x 3 bajty w kolejnosci punktow podgladu; punkt bez koloru w poblizu = 0,0,0 - strona pokazuje go na szaro)."""
    from scipy.spatial import cKDTree
    P = czytaj_podglad(pod)
    Z = np.load(npz)
    d, i = cKDTree(Z['xyz']).query(P, k=1, distance_upper_bound=maks_odl, workers=-1)
    C = np.zeros((len(P), 3), np.uint8); ok = np.isfinite(d)
    C[ok] = Z['rgb'][i[ok]]
    wy = wy or pod + '.rgb'
    tmp = wy + '.tmp'; open(tmp, 'wb').write(C.tobytes()); os.replace(tmp, wy)
    print(f'kolory podgladu: {ok.mean() * 100:.0f} % punktow z kolorem -> {wy}')


# ---- 18.12.2026 (Piotr: "wczytywanie kolorow mogloby trwac szybciej"): wersja do przesylania (ok. 2,7x mniejsza)
# Porcje po kolei z pliku podgladu (kolejnosc losowa = kazda porcja to probka calej chmury, strona dalej pokazuje od poczatku),
# w porcji punkty ulozone wg krzywej Mortona, roznice miedzy sasiadami, zlib. Punkty bez straty, kolory 6 bitow na kanal.
#   b'L2Z1' | u32 N | 3 x f32 poczatek | u32 porcja | potem dla kazdej porcji: u32 dlugosc, zlib
#   punkty: zigzag(roznica) u16 - mlodsze bajty x, y, z, potem starsze; kolory: G, R-G, B-G (6 bitow) - roznice mod 256
def _kolejnosc(Q, B):
    n = len(Q); wy = np.empty(n, np.int64)
    for i in range(0, n, B):
        q = Q[i:i + B].astype(np.uint64); m = np.zeros(len(q), np.uint64)
        for k in range(3):
            v = q[:, k]
            for prz, mas in ((32, 0x1f00000000ffff), (16, 0x1f0000ff0000ff), (8, 0x100f00f00f00f00f), (4, 0x10c30c30c30c30c3), (2, 0x1249249249249249)):
                v = (v | (v << np.uint64(prz))) & np.uint64(mas)
            m |= v << np.uint64(k)
        wy[i:i + B] = i + np.argsort(m, kind='stable')
    return wy


def do_przesylania(pod, rgb=None, wy=None):
    """podglad3d*.bin (i .rgb) -> <plik>.z; kolory w tej samej kolejnosci co punkty z <pod>.z"""
    import zlib
    with open(pod, 'rb') as f:
        d = f.read()
    n = struct.unpack_from('<I', d, 4)[0]; Q = np.frombuffer(d, '<u2', n * 3, 20).reshape(-1, 3)
    B = int(min(150000, max(20000, n // 40 + 1))); K = _kolejnosc(Q, B)
    if rgb:
        C = np.frombuffer(open(rgb, 'rb').read(), np.uint8).reshape(-1, 3)
        if len(C) != n:
            raise ValueError(f'kolory {len(C)} != punkty {n}')
        jest = C.any(1); C = ((C.astype(np.uint16) * 63 + 127) // 255).astype(np.uint8); C[jest & ~C.any(1)] = 1            # 0,0,0 = punkt bez zdjecia
    czesci = [b'L2Z1' + d[4:20] + struct.pack('<I', B)]
    for i in range(0, n, B):
        k = K[i:i + B]
        if rgb:
            c = C[k].astype(np.int16); c = np.stack([c[:, 1], c[:, 0] - c[:, 1], c[:, 2] - c[:, 1]], 1)
            x = (np.diff(c, axis=0, prepend=np.zeros((1, 3), np.int16)) & 255).astype(np.uint8).T.tobytes()
        else:
            r = np.diff(Q[k].astype(np.int32), axis=0, prepend=np.zeros((1, 3), np.int32))
            r = ((r + 32768) & 65535) - 32768                            # roznica mod 2^16
            z = (((r << 1) ^ (r >> 31)) & 65535).astype(np.uint16)
            x = (z & 255).astype(np.uint8).T.tobytes() + (z >> 8).astype(np.uint8).T.tobytes()
        y = zlib.compress(x, 6); czesci.append(struct.pack('<I', len(y)) + y)
    wy = wy or (rgb or pod) + '.z'; tmp = wy + '.tmp'
    with open(tmp, 'wb') as f:
        f.write(b''.join(czesci))
    os.replace(tmp, wy)
    print(f'do przesylania: {os.path.getsize(rgb or pod) / 1e6:.1f} -> {os.path.getsize(wy) / 1e6:.1f} MB -> {wy}')


def main():
    if len(sys.argv) > 2 and sys.argv[1] == '--przesylanie':     # python l2_podglad3d.py --przesylanie podglad3d.bin [podglad3d.bin.rgb]
        return do_przesylania(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else None)
    if len(sys.argv) > 1 and sys.argv[1] == '--kolory':          # python l2_podglad3d.py --kolory podglad3d.bin chmura_kolor.npz
        return kolory_podgladu(sys.argv[2], sys.argv[3])
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd'); ap.add_argument('wyjscie', nargs='?')
    ap.add_argument('--voxel', type=float, default=0.03); ap.add_argument('--max', type=int, default=700000)
    a = ap.parse_args()
    wy = a.wyjscie or os.path.join(os.path.dirname(os.path.abspath(a.pcd)), 'podglad3d.bin')
    P = czytaj_pcd(a.pcd); n0 = len(P)
    try:                                                   # odosobnione punkty jak w rzucie (l2_rzut.odszumiaj)
        sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
        from l2_rzut import odszumiaj
        P = odszumiaj(P[np.isfinite(P).all(1)])
    except Exception as e:
        print(f'odszumianie pominiete: {e}')
    P, o = podglad(P, a.voxel, a.max)
    zapisz(P, o, wy)
    print(f'podglad 3D: {n0} -> {len(P)} pkt, {os.path.getsize(wy) / 1e6:.1f} MB -> {wy}')


if __name__ == '__main__':
    sys.exit(main())
