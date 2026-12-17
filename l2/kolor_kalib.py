#!/usr/bin/env python3
"""Polozenie kamery plecaka wzgledem Livoxa z krawedzi (17.12.2026, walidacja kolorowania).

Kamera nie ma osobnej kalibracji z Livoxem; przyblizenie "z ruchu" (kamera_kolor.zew_poczatkowe) myli sie o kilka stopni
i kilka centymetrow - z daleka (garaz) nie widac, z bliska (kuchnia, przedpokoj, 0,5-1 m) kolor ucieka z przedmiotow.

Metoda (orientowane dopasowanie krawedzi, jak w kalibracji LiDAR-kamera bez tarczy):
 * krawedzie 3D z chmury: punkty o duzej zmiennosci powierzchni (naroza scian, oscieznice, krawedzie mebli i blatow)
   z kierunkiem krawedzi (PCA otoczenia);
 * krawedzie obrazu: Canny na klatce, osobna mapa odleglosci dla 6 przedzialow kierunku gradientu;
 * koszt = srednia (obcieta) odleglosc rzutu krawedzi 3D od krawedzi obrazu o zgodnym kierunku, po kilkudziesieciu
   klatkach z malym obrotem; szukane: obrot (3), przesuniecie (3), przesuniecie czasu i czas odczytu migawki (rolling shutter).
Ten sam koszt na klatkach NIEUZYTYCH do dopasowania = miara walidacyjna (px).
"""
import numpy as np
import cv2
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation as Rot

NB = 6                 # przedzialy kierunku krawedzi obrazu
OBC = 12.0             # obciecie odleglosci [px w skali pelnej / skala]


# ----------------------------------------------------------------------------------------------- chmura
class Bloki:
    """Punkty posortowane w bloki 1 m - szybkie wybranie punktow w zasiegu kamery zamiast liczenia calej chmury."""

    def __init__(self, P, bok=1.0):
        self.bok = bok
        k = np.floor(P / bok).astype(np.int32)
        self.k0 = k.min(0)
        k -= self.k0
        self.dim = k.max(0) + 1
        lin = (k[:, 0].astype(np.int64) * self.dim[1] + k[:, 1]) * self.dim[2] + k[:, 2]
        o = np.argsort(lin, kind="stable")
        self.o = o
        self.P = np.ascontiguousarray(P[o], dtype=np.float32)
        ls = lin[o]
        self.ub, st = np.unique(ls, return_index=True)
        self.st = np.append(st, len(ls))
        kk = np.stack(np.unravel_index(self.ub, tuple(self.dim)), 1)
        self.c = ((kk + self.k0) + 0.5) * bok          # srodki blokow

    def w_zasiegu(self, pwc, Rwc, maks, cosfov=0.25):
        """Indeksy (w kolejnosci self.P) punktow z blokow w odleglosci <= maks i przed kamera (stozek z zapasem)."""
        d = self.c - pwc
        r = np.linalg.norm(d, axis=1)
        zz = d @ Rwc[:, 2]
        prom = self.bok * 0.87
        ok = (r < maks + prom) & ((zz > -prom) | (r < prom * 1.5)) & ((zz + prom) > cosfov * (r - prom))
        b = np.flatnonzero(ok)
        if not len(b):
            return np.zeros(0, np.int64)
        a, e = self.st[b], self.st[b + 1]
        n = e - a
        idx = np.repeat(a - np.cumsum(np.r_[0, n[:-1]]), n) + np.arange(n.sum())
        return idx


def normalne(P, vox=0.03, k=30, kawalek=150000):
    """PCA otoczenia na chmurze przerzedzonej do `vox`: (punkty, normalna, kierunek krawedzi, zmiennosc powierzchni)."""
    q = np.floor(P / vox).astype(np.int64)
    _, i0, inv = np.unique((q[:, 0] * 73856093) ^ (q[:, 1] * 19349663) ^ (q[:, 2] * 83492791), return_index=True, return_inverse=True)
    S = np.zeros((len(i0), 3)); np.add.at(S, inv, P); n = np.bincount(inv, minlength=len(i0))
    V = (S / n[:, None]).astype(np.float32)
    drz = cKDTree(V)
    N = np.zeros_like(V); E = np.zeros_like(V); sv = np.zeros(len(V), np.float32)
    for a in range(0, len(V), kawalek):
        _, nn = drz.query(V[a:a + kawalek], k=k, workers=-1)
        X = V[nn]; X = X - X.mean(1, keepdims=True)
        C = np.einsum("nki,nkj->nij", X, X) / k
        w, v = np.linalg.eigh(C)
        N[a:a + kawalek] = v[:, :, 0]; E[a:a + kawalek] = v[:, :, 2]
        sv[a:a + kawalek] = w[:, 0] / np.maximum(1e-12, w.sum(1))
    return V, N, E, sv, inv


def krawedzie3d(V, E, sv, inv=None, prog=(0.06, 0.20), gest=3, maks=200000, ziarno=0):
    """17.12: przy 2 cm szum Livoxa (1-2 cm) dawal "krawedzie" na plaskich scianach - skala 3 cm / 30 sasiadow, tylko
    voksele gestej powierzchni (>= gest punktow; rzadkie = daleko / na zewnatrz), zmiennosc w przedziale (rog, krawedz),
    powyzej ~0,2 to juz bezladny klab (rosliny, kable)."""
    m = (sv > prog[0]) & (sv < prog[1])
    if inv is not None:
        m &= np.bincount(inv, minlength=len(V)) >= gest
    i = np.flatnonzero(m)
    if len(i) > maks:
        i = np.random.default_rng(ziarno).choice(i, maks, replace=False)
    return V[i].astype(np.float64), E[i].astype(np.float64)


# ----------------------------------------------------------------------------------------------- obraz
def mapy_krawedzi(img_gray, skala):
    """Odleglosc od krawedzi Canny w NB przedzialach kierunku gradientu (float32, obciete do OBC)."""
    h, w = img_gray.shape
    g = cv2.resize(img_gray, (w // skala, h // skala), interpolation=cv2.INTER_AREA) if skala > 1 else img_gray
    g = cv2.GaussianBlur(g, (0, 0), 1.0)
    md = float(np.median(g))
    kr = cv2.Canny(g, max(10, int(0.5 * md)), max(25, int(1.2 * md)), L2gradient=True)
    gx = cv2.Sobel(g, cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(g, cv2.CV_32F, 0, 1, ksize=3)
    kat = np.mod(np.arctan2(gy, gx), np.pi)
    b = np.minimum(NB - 1, (kat / np.pi * NB).astype(np.int32))
    D = np.empty((NB,) + g.shape, np.float32)
    for k in range(NB):
        m = (kr > 0) & (b == k)
        D[k] = np.minimum(OBC, cv2.distanceTransform(np.where(m, 0, 255).astype(np.uint8), cv2.DIST_L2, 3))
    return D, float((kr > 0).mean())


def probkuj(D, x, y):
    """Dwuliniowo D[...,y,x] (D: NB x H x W) dla wektorow x, y (zakladane wewnatrz obrazu)."""
    x0 = np.floor(x).astype(np.int32); y0 = np.floor(y).astype(np.int32)
    fx = (x - x0).astype(np.float32); fy = (y - y0).astype(np.float32)
    return D, x0, y0, fx, fy


# ----------------------------------------------------------------------------------------------- geometria
def rzutuj(Xc, K, D):
    z = Xc[:, 2]
    x = Xc[:, 0] / z; y = Xc[:, 1] / z
    r2 = x * x + y * y
    k1, k2, p1, p2, k3 = (list(D) + [0] * 5)[:5]
    rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.stack([K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2]], 1), r2


class Ruch:
    """Poza IMU w chwili t i predkosci (katowa w ukl. mapy, liniowa) - do migawki szczelinowej."""

    def __init__(self, pozy):
        self.pz = pozy
        t = pozy.t
        R = pozy.R
        dR = (R[1:] * R[:-1].inv()).as_rotvec() / np.diff(t)[:, None]       # w ukladzie mapy
        self.om = np.vstack([dR, dR[-1:]]); self.om = 0.5 * (self.om + np.vstack([self.om[:1], self.om[:-1]]))
        v = np.diff(pozy.p, axis=0) / np.diff(t)[:, None]
        self.v = np.vstack([v, v[-1:]]); self.v = 0.5 * (self.v + np.vstack([self.v[:1], self.v[:-1]]))

    def w(self, t):
        po = self.pz.w(t)
        if po is None:
            return None
        i = int(np.clip(np.searchsorted(self.pz.t, t), 0, len(self.pz.t) - 1))
        return po[0], po[1], self.om[i], self.v[i]


def kamera_w_mapie(ruch, t, R_bc, t_bc):
    po = ruch.w(t)
    if po is None:
        return None
    Rw, pw, om, v = po
    Rwc = Rw @ R_bc; pwc = Rw @ t_bc + pw
    vc = v + np.cross(om, Rw @ t_bc)        # predkosc srodka kamery
    return Rwc, pwc, om, vc


def do_kamery(Xw, Rwc, pwc, om, vc, K, Dk, rs, h):
    """Mapa -> piksele z poprawka migawki szczelinowej: wiersz v naswietlany w t + rs*(v/h - 0,5).
    Jedna iteracja (rzut, czas wiersza, ponowny rzut z poza przesunieta liniowo)."""
    Xc = (Xw - pwc) @ Rwc
    if rs == 0.0:
        uv, r2 = rzutuj(Xc, K, Dk) if len(Xc) else (np.zeros((0, 2)), np.zeros(0))
        return Xc, uv, r2
    m = Xc[:, 2] > 0.05
    uv = np.full((len(Xc), 2), -1e6); r2 = np.full(len(Xc), 9.0)
    if not m.any():
        return Xc, uv, r2
    uv0, _ = rzutuj(Xc[m], K, Dk)
    d = rs * (np.clip(uv0[:, 1], 0, h) / h - 0.5)                    # s
    # poza kamery w chwili t+d: R(t+d) = exp(om d) R(t), p(t+d) = p + vc d
    Xr = Xw[m] - pwc - vc * d[:, None]
    th = om[None, :] * d[:, None]                                    # obrot w ukladzie mapy
    Xr = Xr - np.cross(th, Xr)                                       # exp(-[th]) x  (male katy)
    Xm = Xr @ Rwc
    Xc = Xc.copy(); Xc[m] = Xm
    uv[m], r2[m] = rzutuj(Xm, K, Dk)
    return Xc, uv, r2


def do_kamery_wyb(Xw, Rwc, pwc, om, vc, K, Dk, rs, w, h, zmin=0.25, zmax=6.0, tgx=1.45, tgy=0.95, r2max=1.2):
    """Jak do_kamery, ale najpierw tani odsiew w ukladzie kamery (glebokosc, stozek pola widzenia z zapasem na dystorsje
    i migawke) - rzut tylko dla punktow, ktore moga trafic w kadr. Float32. Zwraca (indeksy wybranych, Xc, uv, r2)."""
    Rf = Rwc.astype(np.float32); pf = pwc.astype(np.float32)
    Xc = (Xw - pf) @ Rf
    z = Xc[:, 2]
    sel = np.flatnonzero((z > zmin) & (z < zmax) & (np.abs(Xc[:, 0]) < tgx * z) & (np.abs(Xc[:, 1]) < tgy * z))
    Xc = Xc[sel]
    if rs != 0.0 and len(sel):
        uv0, _ = rzutuj(Xc, K, Dk)
        d = (rs * (np.clip(uv0[:, 1], 0, h) / h - 0.5)).astype(np.float32)
        Xr = Xw[sel] - pf - vc.astype(np.float32) * d[:, None]
        th = om.astype(np.float32)[None, :] * d[:, None]
        cx = np.empty_like(Xr)
        cx[:, 0] = th[:, 1] * Xr[:, 2] - th[:, 2] * Xr[:, 1]
        cx[:, 1] = th[:, 2] * Xr[:, 0] - th[:, 0] * Xr[:, 2]
        cx[:, 2] = th[:, 0] * Xr[:, 1] - th[:, 1] * Xr[:, 0]
        Xc = (Xr - cx) @ Rf
    uv, r2 = rzutuj(Xc, K, Dk) if len(sel) else (np.zeros((0, 2), np.float32), np.zeros(0, np.float32))
    ok = (Xc[:, 2] > zmin) & (uv[:, 0] >= 0) & (uv[:, 0] < w - 1.001) & (uv[:, 1] >= 0) & (uv[:, 1] < h - 1.001) & (r2 < r2max)
    return sel[ok], Xc[ok], uv[ok], r2[ok]


def zbufor(Xc, uv, w, h, skala=4, zapas=0.03, wzgl=0.03):
    """Widocznosc: bufor glebokosci w 1/skala; punkt widoczny, gdy nie dalej niz najblizszy w komorce (+zapas).
    Komorka = minimum z sasiedztwa 3x3 (dziury miedzy punktami dalekiej sciany nie przepuszczaja tla)."""
    W, H = w // skala, h // skala
    uv = np.nan_to_num(uv, nan=-1.0, posinf=-1.0, neginf=-1.0)
    iu = (uv[:, 0] / skala).astype(np.int32); iv = (uv[:, 1] / skala).astype(np.int32)
    ok = (iu >= 0) & (iu < W) & (iv >= 0) & (iv < H) & (Xc[:, 2] > 0.05)
    k = iv[ok] * W + iu[ok]; z = Xc[ok, 2].astype(np.float32)
    zb = np.full(W * H, np.inf, np.float32)
    o = np.argsort(-z, kind="stable"); zb[k[o]] = z[o]                 # ostatni zapis = najblizszy
    zb = cv2.erode(zb.reshape(H, W), np.ones((3, 3), np.uint8)).ravel()
    wyn = np.zeros(len(Xc), bool)
    wyn[np.flatnonzero(ok)] = z <= zb[k] * (1 + wzgl) + zapas
    return wyn


# ----------------------------------------------------------------------------------------------- koszt krawedzi
class Krawedzie:
    def __init__(self, Ek, Ed, klatki_obr, czasy, ruch, K, Dk, w, h, bloki_widocznosc, log=print):
        """Ek, Ed: punkty krawedzi 3D i kierunki; klatki_obr: lista obrazow szarych (pelna rozdzielczosc)."""
        self.Ek, self.Ed = Ek, Ed
        self.cz = czasy; self.ruch = ruch; self.K = K; self.Dk = Dk; self.w = w; self.h = h
        self.G = klatki_obr; self.Bl = bloki_widocznosc; self.log = log
        self.mapy = {}; self.wid = None
        self.drz = cKDTree(Ek)

    def przygotuj(self, skala):
        if skala not in self.mapy:
            self.mapy[skala] = [mapy_krawedzi(g, skala)[0] for g in self.G]

    def widocznosc(self, par, maks=6.0):
        """Dla kazdej klatki: indeksy krawedzi 3D widocznych (bufor z calej chmury) przy parametrach par."""
        R_bc, t_bc, dt, rs = rozpakuj(par)
        self.wid = []
        for t in self.cz:
            km = kamera_w_mapie(self.ruch, t + dt, R_bc, t_bc)
            if km is None:
                self.wid.append(np.zeros(0, np.int64)); continue
            Rwc, pwc, om, vc = km
            ie = np.array(self.drz.query_ball_point(pwc, maks), dtype=np.int64) if len(self.Ek) else np.zeros(0, np.int64)
            if not len(ie):
                self.wid.append(ie); continue
            ib = self.Bl.w_zasiegu(pwc, Rwc, maks)
            A = np.vstack([self.Ek[ie], self.Bl.P[ib].astype(np.float64)])
            Xc, uv, r2 = do_kamery(A, Rwc, pwc, om, vc, self.K, self.Dk, rs, self.h)
            v = zbufor(Xc, uv, self.w, self.h, skala=4, zapas=0.05, wzgl=0.04)[:len(ie)]
            ok = v & (Xc[:len(ie), 2] > 0.4) & (Xc[:len(ie), 2] < maks) & (r2[:len(ie)] < 1.1)
            self.wid.append(ie[ok])
        return sum(len(x) for x in self.wid)

    def koszt(self, par, skala, klatki=None, szczegoly=False):
        R_bc, t_bc, dt, rs = rozpakuj(par)
        tot = 0.0; n = 0; per = []
        for j in (klatki if klatki is not None else range(len(self.cz))):
            ie = self.wid[j]
            if len(ie) < 30:
                per.append(np.nan); continue
            km = kamera_w_mapie(self.ruch, self.cz[j] + dt, R_bc, t_bc)
            if km is None:
                per.append(np.nan); continue
            Rwc, pwc, om, vc = km
            X = self.Ek[ie]; d3 = self.Ed[ie]
            Xc, uv, r2 = do_kamery(X, Rwc, pwc, om, vc, self.K, self.Dk, rs, self.h)
            Xc2, uv2, _ = do_kamery(X + 0.04 * d3, Rwc, pwc, om, vc, self.K, self.Dk, rs, self.h)
            ok = (Xc[:, 2] > 0.3) & (Xc2[:, 2] > 0.3)
            uv = uv[ok] / skala; d2 = uv2[ok] / skala - uv
            Dm = self.mapy[skala][j]; H_, W_ = Dm.shape[1:]
            ok2 = (uv[:, 0] >= 0) & (uv[:, 0] < W_ - 1.001) & (uv[:, 1] >= 0) & (uv[:, 1] < H_ - 1.001) & (np.hypot(d2[:, 0], d2[:, 1]) > 0.3)
            uv, d2 = uv[ok2], d2[ok2]
            if len(uv) < 20:
                per.append(np.nan); continue
            # kierunek gradientu obrazu na krawedzi = prostopadly do kierunku krawedzi
            kat = np.mod(np.arctan2(d2[:, 1], d2[:, 0]) + np.pi / 2, np.pi)
            b = np.minimum(NB - 1, (kat / np.pi * NB).astype(np.int32))
            x0 = np.floor(uv[:, 0]).astype(np.int32); y0 = np.floor(uv[:, 1]).astype(np.int32)
            fx = uv[:, 0] - x0; fy = uv[:, 1] - y0
            best = None
            for db in (-1, 0, 1):
                bb = (b + db) % NB
                v = (Dm[bb, y0, x0] * (1 - fx) * (1 - fy) + Dm[bb, y0, x0 + 1] * fx * (1 - fy) +
                     Dm[bb, y0 + 1, x0] * (1 - fx) * fy + Dm[bb, y0 + 1, x0 + 1] * fx * fy)
                best = v if best is None else np.minimum(best, v + (0.0 if db == 0 else 0.5))
            # odpornosc: punkty krawedzi bez odpowiednika w obrazie (biala sciana) daja OBC - srednia obcieta
            c = float(np.mean(best))
            per.append(c)
            tot += c * len(best); n += len(best)
        c = tot / max(1, n)
        return (c, np.array(per)) if szczegoly else c


def rozpakuj(par):
    R0, t0, d = par["R0"], par["t0"], par["x"]
    R_bc = R0 @ Rot.from_rotvec(d[:3]).as_matrix()
    return R_bc, t0 + d[3:6], float(d[6]), float(d[7])


def dopasuj(kr, R0, t0, log=print, klatki_dop=None, rs0=0.0, zakres_obr=12.0):
    """Od zgrubnego do dokladnego: siatka obrotow (skala 4), potem przeszukiwanie po wspolrzednych (skale 4, 2, 1)."""
    par = {"R0": R0, "t0": t0, "x": np.zeros(8)}
    par["x"][7] = rs0
    kr.widocznosc(par)
    kr.przygotuj(4)
    c0 = kr.koszt(par, 4, klatki_dop)
    log(f"krawedzie: start koszt {c0:.3f} px(1/4)")
    # siatka obrotow
    siat = np.radians(np.arange(-zakres_obr, zakres_obr + 0.01, 3.0))
    wyn = []
    for rx in siat:
        for ry in siat:
            for rz in siat:
                p = {"R0": R0, "t0": t0, "x": par["x"].copy()}; p["x"][:3] = [rx, ry, rz]
                wyn.append((kr.koszt(p, 4, klatki_dop), p))
    wyn.sort(key=lambda x: x[0])
    log("krawedzie: siatka najlepsze " + "; ".join(f"{c:.3f} @ {np.round(np.degrees(p['x'][:3]), 0)}" for c, p in wyn[:4]))
    if wyn[0][0] < c0 - 0.05:
        par = wyn[0][1]
    kr.widocznosc(par)
    kroki0 = {4: (np.radians(1.5), 0.03, 0.03, 0.01), 2: (np.radians(0.5), 0.012, 0.012, 0.006), 1: (np.radians(0.2), 0.005, 0.005, 0.003)}
    for skala in (4, 2, 1):
        kr.przygotuj(skala)
        best = kr.koszt(par, skala, klatki_dop)
        k = kroki0[skala]; dk = np.array([k[0]] * 3 + [k[1]] * 3 + [k[2], k[3]])
        for runda in range(10):
            zm = False
            for i in range(8):
                for zn in (1, -1):
                    for mn in (1, 2, 4):
                        p = {"R0": R0, "t0": t0, "x": par["x"].copy()}; p["x"][i] += zn * mn * dk[i]
                        x = p["x"]
                        if np.abs(x[3:6]).max() > 0.25 or abs(x[6]) > 0.3 or not (0.0 <= x[7] <= 0.035) or np.degrees(np.abs(x[:3])).max() > zakres_obr + 8:
                            break
                        c = kr.koszt(p, skala, klatki_dop)
                        if c < best - 1e-4:
                            best, par, zm = c, p, True
                        else:
                            break
            if not zm:
                dk = dk / 2
                if dk[0] < kroki0[skala][0] / 4:
                    break
            if runda == 3:
                kr.widocznosc(par)
                best = kr.koszt(par, skala, klatki_dop)
        x = par["x"]
        log(f"krawedzie skala 1/{skala}: koszt {best:.3f}; obrot {np.round(np.degrees(x[:3]), 2)} st., przes. {np.round(x[3:6] * 100, 1)} cm, "
            f"czas {x[6] * 1000:.0f} ms, migawka {x[7] * 1000:.1f} ms")
    return par


# ----------------------------------------------------------------------------------------------- znana przestrzen
class Wolne:
    """17.12.2026 (kuchnia, przedpokoj): Livox na nosidle patrzy w dol DO TYLU, a filtr cienia operatora wycina punkty
    blizej 1,3 m w tych kierunkach - kamera (w puszce na plecach, obiektyw do tylu) widzi wlasnie te strefe. Blat tuz za
    plecami nie ma punktow w chmurze, wiec bufor zasloniec go nie zna i kolor blatu trafia na korytarz za nim.
    Siatka 10 cm: przestrzen "znana" = przelecial przez nia promien Livoxa (pusta) albo jest w niej punkt chmury.
    Punkt dostaje kolor z klatki tylko, gdy poczatek linii wzroku kamery (do `blisko` m) idzie przez znana przestrzen."""

    def __init__(self, O, E, P, vox=0.10, krok=0.07, log=print):
        lo = np.minimum(P.min(0), O.min(0)) - 0.5; hi = np.maximum(P.max(0), O.max(0)) + 0.5
        self.lo = lo.astype(np.float32); self.v = vox
        self.dim = np.ceil((hi - lo) / vox).astype(np.int64) + 1
        g = np.zeros(int(np.prod(self.dim)), bool)
        d = (E - O).astype(np.float32); L = np.linalg.norm(d, axis=1); d /= np.maximum(L, 1e-6)[:, None]
        n = np.maximum(0, ((L - 0.12) / krok).astype(np.int64))
        for a in range(0, len(O), 400000):
            nn = n[a:a + 400000]; tot = int(nn.sum())
            if not tot:
                continue
            r = np.repeat(np.arange(len(nn)), nn) + a
            s = (np.arange(tot) - np.repeat(np.cumsum(nn) - nn, nn)).astype(np.float32) * krok + 0.05
            g[self._lin(O[r] + d[r] * s[:, None])] = True
        g[self._lin(P)] = True
        G = g.reshape(tuple(self.dim))
        from scipy import ndimage
        G = ndimage.binary_dilation(G, iterations=1)                      # luki miedzy promieniami
        self.g = G.ravel()
        log(f"znana przestrzen: {self.g.mean() * 100:.1f} % siatki {vox * 100:.0f} cm, {len(O)} promieni")

    def _lin(self, X):
        k = np.floor((X - self.lo) / self.v).astype(np.int64)
        k = np.clip(k, 0, self.dim - 1)
        return (k[:, 0] * self.dim[1] + k[:, 1]) * self.dim[2] + k[:, 2]

    def przejrzyste(self, pwc, Xw, blisko=1.6, krok=0.08, od=0.25, zapas=0.2):
        """Czy odcinek od kamery do min(blisko, odl-zapas) przechodzi tylko przez znana przestrzen."""
        d = Xw - pwc.astype(np.float32); L = np.linalg.norm(d, axis=1); d /= np.maximum(L, 1e-6)[:, None]
        ok = np.ones(len(Xw), bool)
        kon = np.minimum(blisko, L - zapas)
        for s in np.arange(od, blisko + 1e-6, krok):
            m = ok & (s < kon)
            if not m.any():
                break
            i = np.flatnonzero(m)
            ok[i] = self.g[self._lin(pwc.astype(np.float32) + d[i] * s)]
        return ok
