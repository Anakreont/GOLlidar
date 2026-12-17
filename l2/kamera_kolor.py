#!/usr/bin/env python3
"""Kolorowanie chmury Livoxa klatkami kamery plecaka (17.12.2026).

    python3 l2/kamera_kolor.py <sesja> [--wynik _wynik/l2/petle] [--kal kamera_wewn.json] [--bez-dopasowania]

Wejscie: <sesja>/kamera_anon.bin (twarze zamazane), <wynik>/pozy.npz (pozy IMU Livoxa w ukladzie mapy, po petlach),
<wynik>/chmura_gesta.pcd (albo chmura.pcd), kalibracja wewnetrzna kamery (JSON z l2 kalibracji szachownica).
Wyjscie (w <wynik>): chmura_kolor.ply (x y z float + r g b), kamera_zew.json (polozenie kamery wzgledem Livoxa,
przesuniecie czasu, ocena), kolor_podglad_*.jpg (widoki kontrolne).

Polozenie kamery wzgledem Livoxa (bez osobnej kalibracji):
 1. przyblizenie z ruchu: kamera patrzy do tylu (przeciwnie do kierunku chodu w ukladzie IMU), dol obrazu = grawitacja,
    srodek ok. 0,55 m pod Livoxem i 0,15 m za nim (nosidlo: Livox nad glowa, kamera w wieczku puszki na plecach);
 2. dopasowanie fotometryczne: ten sam punkt chmury widziany na wielu klatkach ma miec te sama jasnosc
    (minimum wariancji jasnosci po 3 katach obrotu, 3 przesunieciach i przesunieciu czasu, od zgrubnego do dokladnego).
"""
import argparse, json, os, struct, sys, time

import numpy as np
import cv2
from scipy.spatial.transform import Rotation as Rot, Slerp

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
from l2_podglad3d import czytaj_pcd  # noqa: E402

NAGL = struct.Struct("<QIIH")
T0 = time.time()


def log(*a):
    print(f"[{time.time() - T0:6.0f} s]", *a, flush=True)


def klatki(plik):
    with open(plik, "rb") as f:
        while True:
            h = f.read(NAGL.size)
            if len(h) < NAGL.size:
                return
            t, n, e, o = NAGL.unpack(h)
            d = f.read(n)
            if len(d) < n:
                return
            yield t / 1e9, e, d


class Pozy:
    def __init__(self, plik):
        Z = np.load(plik)
        self.t = Z["czasy"].astype(float)
        P = Z["petle"]
        self.R = Rot.from_matrix(P[:, :3, :3]); self.p = P[:, :3, 3]
        self.sl = Slerp(self.t, self.R)

    def w(self, t):
        """Poza IMU w ukladzie mapy w chwili t (interpolacja) -> (R 3x3, p 3) albo None poza trasa."""
        if t < self.t[0] or t > self.t[-1]:
            return None
        i = np.searchsorted(self.t, t).clip(1, len(self.t) - 1)
        a = (t - self.t[i - 1]) / max(1e-9, self.t[i] - self.t[i - 1])
        return self.sl([t]).as_matrix()[0], self.p[i - 1] * (1 - a) + self.p[i] * a


def zew_poczatkowe(pozy):
    """Kamera wzgledem IMU z ruchu: os optyczna = przeciw chodowi, dol obrazu = grawitacja."""
    R, p, t = pozy.R.as_matrix(), pozy.p, pozy.t
    v = np.diff(p, axis=0) / np.diff(t)[:, None]; s = np.linalg.norm(v, axis=1); m = s > min(0.3, np.percentile(s, 60))
    vb = np.einsum("nji,nj->ni", R[:-1], v)[m]; vb /= np.linalg.norm(vb, axis=1)[:, None]
    chod = np.median(vb, 0); chod /= np.linalg.norm(chod)
    dol = np.median(np.einsum("nji,j->ni", R, np.array([0, 0, -1.0])), 0); dol /= np.linalg.norm(dol)
    z = -chod; z -= dol * (z @ dol); z /= np.linalg.norm(z)          # os optyczna pozioma, do tylu
    y = dol - z * (dol @ z); y /= np.linalg.norm(y)
    x = np.cross(y, z)
    Rbc = np.stack([x, y, z], 1)                                     # kolumny: osie kamery w ukladzie IMU
    tbc = dol * 0.55 - chod * 0.15
    return Rbc, tbc, chod, dol


def rzutuj(Xc, K, D):
    """Punkty w ukladzie kamery -> piksele (model radialny 5 OpenCV: k1 k2 p1 p2 k3)."""
    z = Xc[:, 2]
    x = Xc[:, 0] / z; y = Xc[:, 1] / z
    r2 = x * x + y * y
    k1, k2, p1, p2, k3 = (list(D) + [0] * 5)[:5]
    rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3))
    xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x)
    yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y
    return np.stack([K[0, 0] * xd + K[0, 2], K[1, 1] * yd + K[1, 2]], 1), r2


def widoczne(Xc, uv, w, h, skala=8, zapas=0.04):
    """Test zasloniecia: bufor glebokosci w niskiej rozdzielczosci; punkt widoczny, gdy blisko najblizszej glebokosci."""
    W, H = w // skala, h // skala
    iu = (uv[:, 0] / skala).astype(np.int32); iv = (uv[:, 1] / skala).astype(np.int32)
    ok = (iu >= 0) & (iu < W) & (iv >= 0) & (iv < H)
    k = iv[ok] * W + iu[ok]; z = Xc[ok, 2]
    zb = np.full(W * H, np.inf); np.minimum.at(zb, k, z)
    zb = cv2.erode(zb.reshape(H, W).astype(np.float32), np.ones((3, 3), np.uint8)).ravel()  # dziury w buforze
    wyn = np.zeros(len(Xc), bool)
    wyn[np.flatnonzero(ok)] = z <= zb[k] * (1 + zapas) + zapas
    return wyn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sesja")
    ap.add_argument("--wynik", default="_wynik/l2/petle")
    ap.add_argument("--kal", help="kalibracja wewnetrzna kamery (JSON); domyslnie wg trybu kamery z info.txt: pole=pelne -> "
                    "_kalibracja/kamera_wewn_20261217.json (102 st.), dawny wycinek -> kamera_wewn_20261208.json (76 st.)")
    ap.add_argument("--model", default="radialny5")
    ap.add_argument("--bez-dopasowania", action="store_true")
    ap.add_argument("--srednia", action="store_true", help="(nieuzywane od 17.12 14:40)")
    ap.add_argument("--kostka", type=float, default=0.15, help="kawalek powierzchni kolorowany z jednej klatki [m]")
    ap.add_argument("--par", help="poczatkowe: obrot rx,ry,rz [st.], przesuniecie tx,ty,tz [m], czas [s] wzgledem przyblizenia")
    ap.add_argument("--tylko-koszt", action="store_true")
    ap.add_argument("--zakres-obr", type=float, default=20.0, help="siatka obrotow +- [st.]")
    ap.add_argument("--krok-obr", type=float, default=5.0)
    ap.add_argument("--klatek-dop", type=int, default=70)
    ap.add_argument("--pkt-dop", type=int, default=120000)
    ap.add_argument("--max-odl", type=float, default=6.0, help="punkty dalej od kamery nie sa kolorowane [m]")
    a = ap.parse_args()
    S = a.sesja; W = a.wynik if os.path.isabs(a.wynik) else os.path.join(S, a.wynik)
    if not a.kal:
        info = open(os.path.join(S, "info.txt"), errors="replace").read() if os.path.isfile(os.path.join(S, "info.txt")) else ""
        kd = os.path.join(os.path.dirname(os.path.abspath(S)), "_kalibracja")
        a.kal = os.path.join(kd, "kamera_wewn_20261217.json" if "pole=pelne" in info else "kamera_wewn_20261208.json")
    log("kalibracja kamery:", a.kal)
    kal = json.load(open(a.kal)); K = np.array(kal[a.model]["K"]); D = np.array(kal[a.model]["D"])
    w, h = kal["rozmiar"]
    pozy = Pozy(os.path.join(W, "pozy.npz"))
    pcd = os.path.join(W, "chmura_gesta.pcd")
    if not os.path.isfile(pcd):
        pcd = os.path.join(W, "chmura.pcd")
    P = czytaj_pcd(pcd).astype(np.float32); P = P[np.isfinite(P).all(1)]
    log(f"chmura {os.path.basename(pcd)}: {len(P)} pkt")
    kb = os.path.join(S, "kamera_anon.bin")
    if not os.path.isfile(kb):
        sys.exit("brak kamera_anon.bin (python3 l2/twarze.py <sesja>)")
    F = []                                           # (t, ekspozycja, jpeg)
    for t, e, d in klatki(kb):
        if pozy.t[0] + 0.3 <= t <= pozy.t[-1] - 0.3:
            F.append((t, e, d))
    log(f"klatek na trasie: {len(F)}")
    Rbc, tbc, chod, dol = zew_poczatkowe(pozy)
    log("chod w ukl. IMU", np.round(chod, 3), "pion", np.round(dol, 3))

    # ---------- obrazy w skali szarosci do dopasowania ----------
    rng = np.random.default_rng(1)
    wyb = np.linspace(0, len(F) - 1, min(a.klatek_dop, len(F))).astype(int)
    def szare(d, skala, sig=1.0):
        """Logarytm jasnosci (w skali szarosci) minus mediana klatki: rozne naswietlenie klatek = przesuniecie,
        ktore mediana usuwa. Bez filtrow pasmowych - ich odpowiedz zalezy od odleglosci (skali), a punkt jest
        widziany z roznych odleglosci."""
        g = cv2.imdecode(np.frombuffer(d, np.uint8), cv2.IMREAD_GRAYSCALE)
        g = cv2.resize(g, (w // skala, h // skala), interpolation=cv2.INTER_AREA).astype(np.float32)
        g = cv2.GaussianBlur(np.log(g + 8.0), (0, 0), sig)
        md = np.median(g)
        return (g - md) / (1.4826 * np.median(np.abs(g - md)) + 0.02)   # odporna skala - realne klatki maja duzy kontrast
    Q = P[rng.choice(len(P), min(a.pkt_dop, len(P)), replace=False)].astype(np.float64)

    stale = {"zb": None}

    def koszt(par, skala, G, wid=None):
        """Srednia wariancja jasnosci punktu miedzy klatkami (mniej = lepiej). Liczona na STALYM zbiorze punktow
        (widocznych >= 3 razy na poczatku etapu); punkt, ktory przestal byc widoczny >= 2 razy, liczy sie jak
        wariancja przypadkowa (1,0) - inaczej najlepsze byloby odwrocenie kamery w gladka sciane."""
        dR = Rot.from_rotvec(par[:3]).as_matrix(); R_ = Rbc @ dR; t_ = tbc + par[3:6]; dt = par[6]
        s1 = np.zeros(len(Q)); s2 = np.zeros(len(Q)); n = np.zeros(len(Q)); widy = []
        for j, i in enumerate(wyb):
            po = pozy.w(F[i][0] + dt)
            if po is None:
                widy.append(None); continue
            Rw, pw = po
            Rwc = Rw @ R_; pwc = Rw @ t_ + pw
            Xc = (Q - pwc) @ Rwc
            m = (Xc[:, 2] > 0.3) & (Xc[:, 2] < a.max_odl)
            uv, r2 = rzutuj(Xc[m], K, D)
            uv /= skala
            g = G[j]; hh, ww = g.shape
            ok = (uv[:, 0] >= 1) & (uv[:, 0] < ww - 2) & (uv[:, 1] >= 1) & (uv[:, 1] < hh - 2) & (r2 < 1.2)
            idx = np.flatnonzero(m)[ok]
            if wid is not None and wid[j] is not None:
                keep = wid[j][idx]; idx = idx[keep]; uvv = uv[ok][keep]
            else:
                uvv = uv[ok]
            widy.append(idx)
            x0 = uvv[:, 0].astype(int); y0 = uvv[:, 1].astype(int); fx = uvv[:, 0] - x0; fy = uvv[:, 1] - y0
            v = (g[y0, x0] * (1 - fx) * (1 - fy) + g[y0, x0 + 1] * fx * (1 - fy) + g[y0 + 1, x0] * (1 - fx) * fy + g[y0 + 1, x0 + 1] * fx * fy)
            s1 += np.bincount(idx, v, len(Q)); s2 += np.bincount(idx, v * v, len(Q)); n += np.bincount(idx, None, len(Q))
        zb = stale["zb"]
        if zb is None:
            zb = n >= 3
            if zb.sum() < 300:
                return 9.0, int(zb.sum())
            v = s2[zb] / n[zb] - (s1[zb] / n[zb]) ** 2
            # mniej punktow wspolnych = gorzej: inaczej wygrywa kamera "uciekajaca" w gladki fragment
            nref = stale.get("nref") or zb.sum()
            return float(np.mean(np.minimum(2.0, v)) + 0.3 * max(0.0, 1.0 - zb.sum() / nref)), int(zb.sum())
        if zb.sum() < 300:
            return 9.0, int(zb.sum())
        nn = n[zb]; ok = nn >= 2
        var = np.ones(len(nn))
        var[ok] = np.minimum(1.0, s2[zb][ok] / nn[ok] - (s1[zb][ok] / nn[ok]) ** 2)
        return float(np.mean(var)), int(ok.sum())

    def maska_wid(par):
        """Widocznosc punktow Q na klatkach dopasowania (z pelnej chmury, przerzedzonej)."""
        dR = Rot.from_rotvec(par[:3]).as_matrix(); R_ = Rbc @ dR; t_ = tbc + par[3:6]; dt = par[6]
        Pz = P[rng.choice(len(P), min(1500000, len(P)), replace=False)].astype(np.float64)
        wid = []
        for i in wyb:
            po = pozy.w(F[i][0] + dt)
            if po is None:
                wid.append(None); continue
            Rw, pw = po; Rwc = Rw @ R_; pwc = Rw @ t_ + pw
            A = np.vstack([Q, Pz]); Xc = (A - pwc) @ Rwc
            m = Xc[:, 2] > 0.3
            uv = np.full((len(A), 2), -1.0); uv[m] = rzutuj(Xc[m], K, D)[0]
            # bufor z gestej chmury, test dla Q
            W8, H8 = w // 8, h // 8
            iu = (uv[:, 0] / 8).astype(np.int32); iv = (uv[:, 1] / 8).astype(np.int32)
            ok = m & (iu >= 0) & (iu < W8) & (iv >= 0) & (iv < H8)
            zb = np.full(W8 * H8, np.inf); np.minimum.at(zb, iv[ok] * W8 + iu[ok], Xc[ok, 2])
            zb = cv2.erode(zb.reshape(H8, W8).astype(np.float32), np.ones((3, 3), np.uint8)).ravel()
            q = np.zeros(len(Q), bool); okq = ok[:len(Q)]
            k = iv[:len(Q)][okq] * W8 + iu[:len(Q)][okq]
            q[np.flatnonzero(okq)] = Xc[:len(Q)][okq, 2] <= zb[k] * 1.04 + 0.04
            wid.append(q)
        return wid

    def zbior(par, skala, G, wid):
        """Punkty widoczne >= 3 razy przy obecnych parametrach - staly zbior dla etapu."""
        n = np.zeros(len(Q))
        dR = Rot.from_rotvec(par[:3]).as_matrix(); R_ = Rbc @ dR; t_ = tbc + par[3:6]
        for j, i in enumerate(wyb):
            po = pozy.w(F[i][0] + par[6])
            if po is None or wid[j] is None:
                continue
            Rw, pw = po; Rwc = Rw @ R_; pwc = Rw @ t_ + pw
            Xc = (Q - pwc) @ Rwc; m = (Xc[:, 2] > 0.3) & (Xc[:, 2] < a.max_odl)
            uv, r2 = rzutuj(Xc[m], K, D)
            ok = (uv[:, 0] >= 0) & (uv[:, 0] < w) & (uv[:, 1] >= 0) & (uv[:, 1] < h) & (r2 < 1.2)
            idx = np.flatnonzero(m)[ok]; idx = idx[wid[j][idx]]
            n += np.bincount(idx, None, len(Q))
        return n >= 3

    par = np.zeros(7)
    if a.par:
        v = [float(x) for x in a.par.split(",")]; par = np.array([np.radians(v[0]), np.radians(v[1]), np.radians(v[2])] + v[3:7])
    if a.tylko_koszt:
        for skala, sig in ((8, 2.0), (4, 1.2), (2, 0.8)):
            G = [szare(F[i][2], skala, sig) for i in wyb]
            wid = maska_wid(par); stale["zb"] = None; stale["zb"] = zbior(par, skala, G, wid)
            print(skala, koszt(par, skala, G, wid))
        return
    wynik_dop = {}
    if not a.bez_dopasowania:
        # etap 0: przeszukanie siatki obrotow (przyblizenie z ruchu moze sie mylic o kilkanascie stopni:
        # kamera w wieczku nie musi patrzec dokladnie poziomo ani dokladnie przeciw chodowi)
        skala, sig = 8, 2.0
        G = [szare(F[i][2], skala, sig) for i in wyb]
        stale["zb"] = None                      # zbior punktow wlasny dla kazdego kandydata (staly zbior faworyzuje start)
        siatka = np.radians(np.arange(-a.zakres_obr, a.zakres_obr + 0.1, a.krok_obr))
        wyn = []
        for rx in siatka:
            for ry in siatka:
                for rz in siatka:
                    p2 = par.copy(); p2[:3] = [rx, ry, rz]
                    stale["nref"] = 1e12
                    c, n_ = koszt(p2, skala, G, None)
                    wyn.append([c - 0.3, n_, p2])            # c - 0,3 = sama wariancja (kara przy nref=inf)
        nref = max(x[1] for x in wyn)
        wyn = [(c + 0.3 * max(0.0, 1.0 - n_ / nref), q) for c, n_, q in wyn]
        stale["nref"] = None
        wyn.sort(key=lambda x: x[0])
        log(f"siatka obrotow ({len(wyn)}): najlepsze " + "; ".join(f"{c:.3f} @ {np.round(np.degrees(q[:3]), 0)}" for c, q in wyn[:5]) +
            f"; przyblizenie {koszt(np.zeros(7), skala, G, None)[0]:.3f}")
        par = wyn[0][1].copy()
        for skala, kroki, sig in ((8, (np.radians(4), 0.05, 0.08), 2.0), (4, (np.radians(1.5), 0.02, 0.03), 1.2), (2, (np.radians(0.5), 0.008, 0.01), 0.8)):
            G = []
            for i in wyb:
                G.append(szare(F[i][2], skala, sig))
            wid = None                       # zasloniecia pomijane w dopasowaniu (maska z punktu startu faworyzuje start)
            stale["zb"] = None; stale["nref"] = None
            best, nb = koszt(par, skala, G, wid); stale["nref"] = nb
            log(f"skala 1/{skala}: start koszt {best:.4f} ({nb} pkt)")
            dk = [kroki[0]] * 3 + [kroki[1]] * 3 + [kroki[2]]
            zakres = 4 if skala == 8 else 3
            for runda in range(zakres):
                zm = False
                for k in range(7):
                    for zn in (-1, 1):
                        for mn in (1, 2, 3):
                            p2 = par.copy(); p2[k] += zn * mn * dk[k]
                            if np.abs(p2[3:6]).max() > 0.15 or abs(p2[6]) > 0.2 or np.degrees(np.abs(p2[:3])).max() > a.zakres_obr + 5:
                                break                                    # poza rozsadnym zakresem (nosidlo jest znane)
                            c, n_ = koszt(p2, skala, G, wid)
                            if c < best - 1e-5:
                                best, par, zm = c, p2, True
                            else:
                                break
                log(f"  runda {runda}: koszt {best:.4f} obrot {np.round(np.degrees(par[:3]), 2)} st., przes. {np.round(par[3:6] * 100, 1)} cm, czas {par[6] * 1000:.0f} ms")
                if not zm:
                    dk = [x / 2 for x in dk]
            wynik_dop[f"skala_{skala}"] = best
        stale["zb"] = None; stale["nref"] = None
        c0, n0 = koszt(np.zeros(7), 2, G, None); best, n1 = koszt(par, 2, G, None)
        log(f"wspolnych punktow: przyblizenie {n0}, dopasowanie {n1}")
        wynik_dop["koszt_poczatkowy"] = c0; wynik_dop["koszt_koncowy"] = best
        log(f"koszt: przyblizenie {c0:.4f} -> dopasowanie {best:.4f}")

    R_ = Rbc @ Rot.from_rotvec(par[:3]).as_matrix(); t_ = tbc + par[3:6]; dt = float(par[6])
    json.dump({"R_imu_kamera": R_.tolist(), "t_imu_kamera_m": t_.tolist(), "dt_s": dt, "kal": a.kal, "model": a.model,
               "dopasowanie": wynik_dop, "par": par.tolist()},
              open(os.path.join(W, "kamera_zew.json"), "w"), indent=1)

    # ---------- kolorowanie calej chmury ----------
    # 17.12.2026 14:40: kolor z jednej klatki na CALY kawalek powierzchni (kostka --kostka, domyslnie 15 cm): sasiednie punkty
    # tej samej sciany nie biora juz koloru z roznych zdjec (inna ekspozycja, lekkie przesuniecie = "sol z pieprzem").
    # Przebieg 1: ocena kazdej klatki dla kazdej kostki (suma wag widocznych punktow), przebieg 2: kolor z klatki zwycieskiej
    # kostki; punkt niewidoczny na tej klatce - kolor z jego wlasnej najlepszej klatki.
    N = len(P); Pd = P.astype(np.float64)
    kk = np.floor((Pd - Pd.min(0)) / a.kostka).astype(np.int64)
    _, kost = np.unique((kk[:, 0] * 73856093) ^ (kk[:, 1] * 19349663) ^ (kk[:, 2] * 83492791), return_inverse=True)
    NK = kost.max() + 1
    best_k = np.zeros(NK, np.float32); fr_k = np.full(NK, -1, np.int32)        # najlepsza klatka kostki
    best_p = np.zeros(N, np.float32); fr_p = np.full(N, -1, np.int32)          # najlepsza klatka punktu (zapas)

    def widok(j):
        t, e, d = F[j]
        po = pozy.w(t + dt)
        if po is None:
            return None
        Rw, pw = po; Rwc = Rw @ R_; pwc = Rw @ t_ + pw
        bl = np.flatnonzero(np.abs(Pd - pwc).max(1) < a.max_odl)
        Xb = (Pd[bl] - pwc) @ Rwc
        mb = (Xb[:, 2] > 0.25) & (Xb[:, 2] < a.max_odl)
        Xb, idx = Xb[mb], bl[mb]
        uv, r2 = rzutuj(Xb, K, D)
        ok = (uv[:, 0] >= 0) & (uv[:, 0] < w - 1) & (uv[:, 1] >= 0) & (uv[:, 1] < h - 1) & (r2 < 1.2)
        Xb, idx, uv, r2 = Xb[ok], idx[ok], uv[ok], r2[ok]
        wid = widoczne(Xb, uv, w, h)
        return Xb[wid], idx[wid], uv[wid], r2[wid]

    ostr = {}
    for j, (t, e, d) in enumerate(F):
        v = widok(j)
        if v is None:
            continue
        Xb, idx, uv, r2 = v
        g = cv2.imdecode(np.frombuffer(d, np.uint8), cv2.IMREAD_GRAYSCALE)
        ostr[j] = ost = float(cv2.Laplacian(cv2.resize(g, (w // 4, h // 4)), cv2.CV_32F).var())
        z = Xb[:, 2]
        wg = ((1.0 / (0.3 + z * z)) * (1.0 / (1.0 + 4.0 * r2)) * (min(1.0, ost / 150.0) + 0.1)).astype(np.float32)
        sk = np.bincount(kost[idx], wg, NK).astype(np.float32)
        lep = sk > best_k; best_k[lep] = sk[lep]; fr_k[lep] = j
        lp = wg > best_p[idx]; best_p[idx[lp]] = wg[lp]; fr_p[idx[lp]] = j
        if j % 100 == 0:
            log(f"kolorowanie (wybor klatek): {j}/{len(F)}")
    fr_pkt = fr_k[kost]                                                      # klatka kostki dla kazdego punktu
    acc = np.zeros((N, 3), np.float32); wsum = np.zeros(N, np.float32)
    for j in np.unique(np.concatenate([fr_k[fr_k >= 0], fr_p[fr_p >= 0]])):
        v = widok(int(j))
        if v is None:
            continue
        Xb, idx, uv, r2 = v
        img = cv2.imdecode(np.frombuffer(F[j][2], np.uint8), cv2.IMREAD_COLOR)
        kol = img[uv[:, 1].astype(int), uv[:, 0].astype(int)].astype(np.float32)
        tak = (fr_pkt[idx] == j)                                            # punkt widoczny na klatce swojej kostki
        acc[idx[tak]] = kol[tak]; wsum[idx[tak]] = 2.0
        zap = (fr_p[idx] == j) & (wsum[idx] < 2.0)                          # zapas: wlasna najlepsza klatka
        acc[idx[zap]] = kol[zap]; wsum[idx[zap]] = 1.0
    a.srednia = False
    log(f"kolor z klatki kostki: {np.mean(wsum == 2) * 100:.0f} %, z wlasnej klatki: {np.mean(wsum == 1) * 100:.0f} %")
    kol = np.zeros((N, 3), np.uint8); m = wsum > 0
    kol[m] = (np.clip(acc[m] / wsum[m, None], 0, 255) if a.srednia else np.clip(acc[m], 0, 255)).astype(np.uint8)[:, ::-1]   # BGR -> RGB
    kol[~m] = 128
    log(f"pokolorowane {m.mean() * 100:.1f} % punktow")
    dtp = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    A = np.empty(N, dtp); A["x"], A["y"], A["z"] = P[:, 0], P[:, 1], P[:, 2]; A["r"], A["g"], A["b"] = kol[:, 0], kol[:, 1], kol[:, 2]
    with open(os.path.join(W, "chmura_kolor.ply"), "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" % N).encode())
        f.write(A.tobytes())
    # do podgladu 3D w przegladarce (l2_podglad3d.py --kolory): tylko pokolorowane punkty
    np.savez(os.path.join(W, "chmura_kolor.npz"), xyz=P[m], rgb=kol[m])
    # ---------- widoki kontrolne ----------
    podglady(P[m], kol[m], pozy, W)
    log("gotowe")


def podglady(P, C, pozy, W):
    """Rzut z gory (najwyzszy punkt ponizej sufitu wylaczony - widok od pasa w dol) i kilka widokow z trasy."""
    lo = np.percentile(P, 1, 0); hi = np.percentile(P, 99, 0)
    zc = np.median(pozy.p[:, 2])
    m = P[:, 2] < zc - 0.2                                     # ponizej glowicy: bez sufitu
    Q, K_ = P[m], C[m]
    res = 0.02; nx = int((hi[0] - lo[0]) / res) + 1; ny = int((hi[1] - lo[1]) / res) + 1
    ix = ((Q[:, 0] - lo[0]) / res).astype(int); iy = ((hi[1] - Q[:, 1]) / res).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    order = np.argsort(Q[ok, 2])                               # najwyzszy wygrywa
    img = np.full((ny, nx, 3), 255, np.uint8)
    img[iy[ok][order], ix[ok][order]] = K_[ok][order][:, ::-1]
    cv2.imwrite(os.path.join(W, "kolor_podglad_gora.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85])
    # widoki perspektywiczne z 4 miejsc trasy, patrzac w strone chodu
    f = 500.0; ww, hh = 960, 540
    for k, i in enumerate(np.linspace(len(pozy.t) * 0.15, len(pozy.t) * 0.85, 4).astype(int)):
        p = pozy.p[i] + np.array([0, 0, -0.3])
        j2 = min(len(pozy.t) - 1, i + 10); d = pozy.p[j2] - pozy.p[i]; d[2] = 0
        if np.linalg.norm(d) < 0.05:
            d = np.array([1.0, 0, 0])
        zax = d / np.linalg.norm(d); xax = np.cross(zax, [0, 0, 1.0]); xax /= np.linalg.norm(xax); yax = np.cross(zax, xax)
        X = (P - p) @ np.stack([xax, yax, zax], 1)
        m = X[:, 2] > 0.3
        u = (f * X[m, 0] / X[m, 2] + ww / 2).astype(int); v = (f * X[m, 1] / X[m, 2] + hh / 2).astype(int); z = X[m, 2]
        ok = (u >= 0) & (u < ww) & (v >= 0) & (v < hh)
        u, v, z, c = u[ok], v[ok], z[ok], C[m][ok]
        o = np.argsort(-z)                                     # dalsze najpierw, blizsze nadpisuja
        im = np.full((hh, ww, 3), 40, np.uint8)
        im[v[o], u[o]] = c[o][:, ::-1]
        im = cv2.dilate(im, np.ones((2, 2), np.uint8))
        cv2.imwrite(os.path.join(W, f"kolor_podglad_{k + 1}.jpg"), im, [cv2.IMWRITE_JPEG_QUALITY, 80])


if __name__ == "__main__":
    main()
