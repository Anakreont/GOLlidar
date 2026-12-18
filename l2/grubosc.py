"""Grubosc powierzchni w chmurze (im mniej, tym ostrzej): mediana / p75 w kulach 25 cm, osobno sciany i grunt/podloga.
    python grubosc.py <chmura.pcd> <trasa.csv> [opis]      (18.12.2026: porownanie wariantow wyrownania)"""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))


def licz(P, T, n=16000, r=0.25):
    from scipy.spatial import cKDTree
    P = P[:, :3].astype(np.float32); P = P[np.random.default_rng(0).permutation(len(P))[:9000000]]
    d, _ = cKDTree(T[:, 1:3]).query(P[:, :2], distance_upper_bound=12); P = P[np.isfinite(d)]
    kd = cKDTree(P); W, G = [], []
    for i in np.random.default_rng(1).choice(len(P), n, replace=False):
        I = kd.query_ball_point(P[i], r)
        if len(I) < 60: continue
        Q = P[I]; ev, V = np.linalg.eigh(np.cov(Q.T)); s = np.sqrt(np.maximum(ev, 0))
        if s[1] < 0.07: continue
        nz = abs(V[2, 0])
        if P[i, 2] < np.median(T[:, 3]) - 1.1 and nz > 0.8: G.append(s[0])
        elif nz < 0.3 and s[0] < 0.10: W.append(s[0])
    # rozstep wysokosci gruntu w kratkach 0,5 m (p95-p5 dolnej warstwy 1 m)
    k = np.floor(P[:, :2] / 0.5).astype(int); u, inv = np.unique(k, axis=0, return_inverse=True); inv = inv.ravel(); o = np.lexsort((P[:, 2], inv)); st = np.searchsorted(inv[o], np.arange(len(u) + 1)); R = []
    for a, b in zip(st[:-1], st[1:]):
        if b - a > 300:
            z = P[o[a:b], 2]; z = z[z < z[int(.02 * len(z))] + 1.0]; h, e = np.histogram(z, 50); R.append(np.percentile(z, 75) - np.percentile(z, 5))
    f = lambda x: [round(float(np.percentile(x, p) * 100), 2) for p in (25, 50, 75)] if len(x) > 30 else None
    return {'sciany_cm': f(W), 'grunt_cm': f(G), 'grunt_rozstep_cm': f(R), 'n': [len(W), len(G)]}


if __name__ == '__main__':
    from l2_rzut import czytaj_pcd, czytaj_trase
    print((sys.argv[3] if len(sys.argv) > 3 else ''), json.dumps(licz(czytaj_pcd(sys.argv[1]), czytaj_trase(sys.argv[2]))), flush=True)
