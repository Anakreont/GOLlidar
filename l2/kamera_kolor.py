#!/usr/bin/env python3
"""Kolorowanie chmury Livoxa klatkami kamery plecaka (17.12.2026; przebudowa po walidacji 17.12 wieczorem).

    python3 l2/kamera_kolor.py <sesja> [--wynik _wynik/l2/petle] [--chmura pelna|gesta] [--walidacja] [--bez-dopasowania]

Wejscie: <sesja>/kamera_anon.bin, <wynik>/pozy.npz, <wynik>/chmura_pelna.pcd (wszystkie punkty, jak podglad 3D; zapas:
chmura_gesta / chmura), kalibracja wewnetrzna kamery (_kalibracja/kamera_wewn_*.json).
Wyjscie: chmura_kolor.ply, chmura_kolor.npz, kamera_zew.json (polozenie kamery + raport), kolor_podglad_*.jpg;
_kalibracja/kamera_livox.json = ostatnie dobre polozenie kamery wzgledem Livoxa (start dla kolejnych nagran).

Walidacja 17.12 (nagranie 15:16, 15 klatek odlozonych, chmura w kolorach rzutowana w ich widok vs zdjecie, lokalne NCC):
  dawny (polozenie z ruchu) 0,06 -> kalibracja z krawedzi 0,18 -> + bufor zasloniec 1/4, wyrownanie ekspozycji klatek,
  z0 = 1,0: 0,21. Bez efektu / gorzej (nie wlaczone): kat padania (+0,001), korekta obrotu kazdej klatki osobno (0,196),
  mapa znanej przestrzeni z promieni (+0,001, klasa kolor_kalib.Wolne), pelny kadr r2 < 2,2 (0,209), kostka 8 cm (bez zmian),
  srednia 2 klatek --mieszaj (spojniejsza jasnosc, ale mniej szczegolow).
Jedno przejscie po klatkach (bloki 1 m + odsiew w stozku kamery) - ok. 3x szybciej niz dawne dwa przejscia.
"""
import argparse, json, os, struct, sys, time

import numpy as np
import cv2
from scipy.spatial.transform import Rotation as Rot, Slerp

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
from l2_podglad3d import czytaj_pcd  # noqa: E402
import kolor_kalib as KB  # noqa: E402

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


def zapisz_kamery(S, W, pozy, ruch, K, w, h, R_bc, t_bc, dt):
    """17.12.2026 wieczorem: polozenie i kierunek kamery dla kazdej klatki (uklad mapy) -> <wynik>/kamery.json; przegladarka 3D
    pokazuje aparaty na trasie i nakleja oryginalne zdjecie (pelna jakosc) dokladnie na model. poz = przesuniecie rekordu
    w kamera_anon.bin (jak /klatka?poz= w przegladarce)."""
    wyn = []
    with open(os.path.join(S, "kamera_anon.bin"), "rb") as f:
        while True:
            poz = f.tell(); hd = f.read(NAGL.size)
            if len(hd) < NAGL.size:
                break
            t, n, e, o = NAGL.unpack(hd); f.seek(n, 1)
            km = KB.kamera_w_mapie(ruch, t / 1e9 + dt, R_bc, t_bc)
            if km is None:
                continue
            Rwc, pwc = km[0], km[1]
            wyn.append({"poz": poz, "t": round(t / 1e9 - pozy.t[0], 2), "p": np.round(pwc, 4).tolist(),
                        "x": np.round(Rwc[:, 0], 5).tolist(), "y": np.round(Rwc[:, 1], 5).tolist(), "z": np.round(Rwc[:, 2], 5).tolist(),
                        "om": round(float(np.degrees(np.linalg.norm(km[2]))), 1)})
    json.dump({"K": np.asarray(K).tolist(), "rozmiar": [w, h], "klatki": wyn}, open(os.path.join(W, "kamery.json"), "w"))
    log(f"kamery.json: {len(wyn)} klatek")


def wczytaj_obraz(d, kolor=True):
    return cv2.imdecode(np.frombuffer(d, np.uint8), cv2.IMREAD_COLOR if kolor else cv2.IMREAD_GRAYSCALE)


def predkosc_katowa(ruch, t):
    po = ruch.w(t)
    return np.inf if po is None else float(np.degrees(np.linalg.norm(po[2])))


def kalibracja_krawedzie(P, Bl, F, pozy, ruch, K, D, w, h, R0, t0, a, rs0=0.0):
    """Polozenie kamery wzgledem IMU Livoxa z krawedzi (kolor_kalib). Zwraca (R_bc, t_bc, dt, rs, raport)."""
    t_ = time.time()
    V, N, E, sv, inv = KB.normalne(P)
    Ek, Ed = KB.krawedzie3d(V, E, sv, inv)
    log(f"krawedzie 3D: {len(Ek)} z {len(V)} punktow przerzedzonych (2 cm), {time.time() - t_:.0f} s")
    om = np.array([predkosc_katowa(ruch, f[0]) for f in F])
    kand = np.flatnonzero(om < 25.0)
    if len(kand) < 40:
        kand = np.argsort(om)[:max(40, len(F) // 3)]; kand.sort()
    wyb = kand[np.linspace(0, len(kand) - 1, min(a.klatek_dop + a.klatek_wal, len(kand))).astype(int)]
    wal = wyb[1::max(2, len(wyb) // max(1, a.klatek_wal))][:a.klatek_wal]          # co n-ta - walidacja
    dop = np.setdiff1d(wyb, wal)
    G = [wczytaj_obraz(F[i][2], False) for i in wyb]
    kr = KB.Krawedzie(Ek, Ed, G, np.array([F[i][0] for i in wyb]), ruch, K, D, w, h, Bl, log)
    jd = np.flatnonzero(np.isin(wyb, dop)); jw = np.flatnonzero(np.isin(wyb, wal))
    par = KB.dopasuj(kr, R0, t0, log, klatki_dop=jd, rs0=rs0, zakres_obr=a.zakres_obr)
    p0 = {"R0": R0, "t0": t0, "x": np.r_[np.zeros(7), rs0]}
    rap = {}
    for nazwa, pp in (("przyblizenie", p0), ("dopasowanie", par)):
        kr.widocznosc(pp); kr.przygotuj(1)
        cd = kr.koszt(pp, 1, jd); cw, per = kr.koszt(pp, 1, jw, szczegoly=True)
        rap[nazwa] = {"krawedzie_dop_px": round(cd, 3), "krawedzie_wal_px": round(cw, 3)}
        log(f"walidacja krawedzi [{nazwa}]: dopasowanie {cd:.3f} px, klatki odlozone {cw:.3f} px (obciecie {KB.OBC:.0f})")
    R_bc, t_bc, dt, rs = KB.rozpakuj(par)
    rap["par"] = par["x"].tolist(); rap["klatki_dop"] = len(jd); rap["klatki_wal"] = len(jw)
    rap["czas_s"] = round(time.time() - t_)
    return R_bc, t_bc, dt, rs, rap, N, inv, wal


def korekty_klatek(Ek, Ed, F, ruch, K, D, w, h, R_bc, t_bc, dt, rs, Bl, pomin=(), zakres=2.0, skala=2, prog=0.03):
    """17.12.2026: drgania masztu (Livox wysoko na wygietym maszcie, kamera w puszce na plecach) - stale polozenie kamery
    wzgledem Livoxa nie jest prawda w kazdej chwili. Dla kazdej klatki maly obrot (+-zakres st.) z krawedzi tej jednej
    klatki; przyjmowany tylko, gdy koszt krawedzi spada o > prog (wzglednie). Zwraca {klatka: R_bc klatki}."""
    pomin = set(int(x) for x in pomin)
    wyn = {}; zysk = []
    for j, (t, e, d) in enumerate(F):
        if j in pomin:
            continue
        kr = KB.Krawedzie(Ek, Ed, [wczytaj_obraz(d, False)], np.array([t]), ruch, K, D, w, h, Bl)
        par = {"R0": R_bc, "t0": t_bc, "x": np.r_[np.zeros(6), dt, rs]}
        if kr.widocznosc(par) < 150:
            continue
        kr.przygotuj(skala)
        c0 = best = kr.koszt(par, skala)
        krok = np.radians(0.4)
        while krok > np.radians(0.05):
            zm = False
            for i in range(3):
                for zn in (1, -1):
                    p = {"R0": R_bc, "t0": t_bc, "x": par["x"].copy()}; p["x"][i] += zn * krok
                    if np.degrees(np.abs(p["x"][:3])).max() > zakres:
                        continue
                    c = kr.koszt(p, skala)
                    if c < best - 1e-4:
                        best, par, zm = c, p, True
                        break
            if not zm:
                krok /= 2
        if best < c0 * (1 - prog):
            wyn[j] = KB.rozpakuj(par)[0]; zysk.append((c0 - best) / c0)
        if j % 100 == 0:
            log(f"korekty klatek: {j}/{len(F)}")
    if zysk:
        log(f"korekty klatek: przyjete {len(wyn)} z {len(F)}, sredni spadek kosztu krawedzi {np.mean(zysk) * 100:.1f} %")
    return wyn


def koloruj(P, Bl, Nv, inv, F, ruch, K, D, w, h, R_bc, t_bc, dt, rs, a, pomin=(), korekty=None, wolne=None):
    """Jedno przejscie po klatkach. Dla kazdego punktu: kolor z klatki zwycieskiej kostki (--kostka), zapas z wlasnej najlepszej
    klatki punktu; wariant --mieszaj: srednia wazona 2 najlepszych klatek punktu. Na koniec wyrownanie ekspozycji / balansu bieli
    klatek (wzmocnienia z kostek 30 cm widzianych na wielu klatkach)."""
    N = len(Bl.P)
    Pd = Bl.P
    nrm = Nv[inv][Bl.o] if Nv is not None else None
    kk = np.floor((Pd - Pd.min(0)) / a.kostka).astype(np.int64)
    _, kost = np.unique((kk[:, 0] * 73856093) ^ (kk[:, 1] * 19349663) ^ (kk[:, 2] * 83492791), return_inverse=True)
    NK = int(kost.max()) + 1
    kg = np.floor((Pd - Pd.min(0)) / 0.3).astype(np.int64)
    _, kostg = np.unique((kg[:, 0] * 73856093) ^ (kg[:, 1] * 19349663) ^ (kg[:, 2] * 83492791), return_inverse=True)
    NG = int(kostg.max()) + 1
    best_k = np.zeros(NK, np.float32)
    # per punkt: 2 najlepsze (waga, klatka, kolor surowy)
    w1 = np.zeros(N, np.float32); f1 = np.full(N, -1, np.int32); c1 = np.zeros((N, 3), np.uint8)
    w2 = np.zeros(N, np.float32); f2 = np.full(N, -1, np.int32); c2 = np.zeros((N, 3), np.uint8)
    fk = np.full(N, -1, np.int32); ck = np.zeros((N, 3), np.uint8)            # z klatki kostki
    fr_kost = np.full(NK, -1, np.int32)
    G_k, G_f, G_l, G_n = [], [], [], []                                      # statystyki do wzmocnien
    pomin = set(int(x) for x in pomin)
    odrz_wolne = [0, 0]
    for j, (t, e, d) in enumerate(F):
        if j in pomin:
            continue
        km = KB.kamera_w_mapie(ruch, t + dt, korekty.get(j, R_bc) if korekty else R_bc, t_bc)
        if km is None:
            continue
        Rwc, pwc, om, vc = km
        ib = Bl.w_zasiegu(pwc, Rwc, a.max_odl)
        if not len(ib):
            continue
        sel, Xc, uv, r2 = KB.do_kamery_wyb(Pd[ib], Rwc, pwc, om, vc, K, D, rs, w, h, zmax=a.max_odl, r2max=getattr(a, 'r2max', 1.2))
        ib = ib[sel]
        v = KB.zbufor(Xc, uv, w, h, skala=a.zbufor, zapas=0.03, wzgl=0.02)
        ib, Xc, uv, r2 = ib[v], Xc[v], uv[v], r2[v]
        if wolne is not None and len(ib):
            v = wolne.przejrzyste(pwc, Pd[ib])
            odrz_wolne[0] += int((~v).sum()); odrz_wolne[1] += len(v)
            ib, Xc, uv, r2 = ib[v], Xc[v], uv[v], r2[v]
        if not len(ib):
            continue
        img = wczytaj_obraz(d)
        g = cv2.cvtColor(cv2.resize(img, (w // 4, h // 4), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
        ost = float(cv2.Laplacian(g, cv2.CV_32F).var())
        # kolor dwuliniowo
        x0 = uv[:, 0].astype(np.int32); y0 = uv[:, 1].astype(np.int32); fx = (uv[:, 0] - x0)[:, None]; fy = (uv[:, 1] - y0)[:, None]
        im = img.astype(np.float32)
        kol = (im[y0, x0] * (1 - fx) * (1 - fy) + im[y0, x0 + 1] * fx * (1 - fy) + im[y0 + 1, x0] * (1 - fx) * fy +
               im[y0 + 1, x0 + 1] * fx * fy)
        if getattr(a, "vin", None) is not None:                          # winietowanie obiektywu (kolor_plaszczyzny.py)
            kol = (kol + 4.0) * np.exp(-(a.vin[0] * r2 + a.vin[1] * r2 * r2))[:, None] - 4.0
        kol = np.clip(kol + 0.5, 0, 255).astype(np.uint8)
        z = Xc[:, 2]
        wg = (1.0 / (a.z0 ** 2 + z * z)) * (1.0 / (1.0 + 4.0 * r2)) * (min(1.0, ost / 150.0) + 0.1)
        if nrm is not None and a.kat:
            ray = Xc / np.linalg.norm(Xc, axis=1)[:, None]
            nc = nrm[ib] @ Rwc                                            # normalna w ukladzie kamery
            cs = np.abs(np.einsum("ij,ij->i", ray, nc))
            wg = wg * (0.15 + cs) ** 2
        wg = wg.astype(np.float32)
        # 2 najlepsze per punkt
        lep1 = wg > w1[ib]
        i1 = ib[lep1]
        w2[i1] = w1[i1]; f2[i1] = f1[i1]; c2[i1] = c1[i1]
        w1[i1] = wg[lep1]; f1[i1] = j; c1[i1] = kol[lep1]
        lep2 = (~lep1) & (wg > w2[ib])
        i2 = ib[lep2]; w2[i2] = wg[lep2]; f2[i2] = j; c2[i2] = kol[lep2]
        # kostka
        sk = np.bincount(kost[ib], wg, NK).astype(np.float32)
        lep = sk > best_k
        best_k[lep] = sk[lep]; fr_kost[lep] = j
        tk = lep[kost[ib]]
        fk[ib[tk]] = j; ck[ib[tk]] = kol[tk]
        # statystyki ekspozycji: srednia log koloru w kostkach 30 cm (>= 8 pkt)
        lg = np.log(kol.astype(np.float32) + 4.0)
        cg = kostg[ib]
        n_ = np.bincount(cg, None, NG); s = np.stack([np.bincount(cg, lg[:, c], NG) for c in range(3)], 1)
        mm = np.flatnonzero(n_ >= 8)
        G_k.append(mm); G_f.append(np.full(len(mm), j, np.int32)); G_l.append((s[mm] / n_[mm, None]).astype(np.float32)); G_n.append(n_[mm])
        if j % 100 == 0:
            log(f"kolorowanie: {j}/{len(F)}")
    if wolne is not None:
        log(f"linia wzroku przez nieznana przestrzen (brak geometrii tuz za plecami): odrzucone {odrz_wolne[0] / max(1, odrz_wolne[1]) * 100:.1f} % obserwacji")
    # wzmocnienia klatek (log, na kanal): l = m_kostki - g_klatki
    gain = np.zeros((len(F), 3), np.float32)
    if G_k and a.wyrownaj:
        Kk = np.concatenate(G_k); Ff = np.concatenate(G_f); L = np.concatenate(G_l); Wn = np.sqrt(np.concatenate(G_n)).astype(np.float32)
        ile = np.bincount(Kk, None, NG)
        m = ile[Kk] >= 2
        Kk, Ff, L, Wn = Kk[m], Ff[m], L[m], Wn[m]
        g = np.zeros((len(F), 3), np.float32)
        for it in range(25):
            r = L - g[Ff]
            M = np.stack([np.bincount(Kk, r[:, c] * Wn, NG) for c in range(3)], 1) / np.maximum(1e-6, np.bincount(Kk, Wn, NG))[:, None]
            res = L - M[Kk] - g[Ff]
            hub = np.minimum(1.0, 0.25 / np.maximum(1e-6, np.abs(res).max(1)))       # odpornosc (odblaski, okna)
            ww = Wn * hub
            g_new = np.stack([np.bincount(Ff, (L[:, c] - M[Kk, c]) * ww, len(F)) for c in range(3)], 1) / \
                np.maximum(1e-6, np.bincount(Ff, ww, len(F)))[:, None]
            g_new -= np.median(g_new[np.bincount(Ff, None, len(F)) > 0], 0)
            g = 0.5 * g + 0.5 * g_new.astype(np.float32) if it < 3 else g_new.astype(np.float32)
        gain = np.clip(g, -1.2, 1.2)
        uz = np.bincount(f1[f1 >= 0], minlength=len(F)).astype(float)    # poziom = klatki, ktore daly kolor (nie mediana)
        gain -= (uz[:, None] * gain).sum(0) / max(1.0, uz.sum())
        log(f"wyrownanie ekspozycji: rozrzut wzmocnien klatek (log) p10..p90 "
            f"{np.round(np.percentile(gain.mean(1), 10), 2)}..{np.round(np.percentile(gain.mean(1), 90), 2)}")
    mn = np.exp(-gain)                                                    # mnoznik koloru klatki

    def popraw(c, f):
        out = c.astype(np.float32)
        m = f >= 0
        out[m] = (out[m] + 4.0) * mn[f[m]][:, ::1] - 4.0
        return out

    # kolor koncowy
    kol = np.full((N, 3), 128.0, np.float32)
    if a.mieszaj:
        a1 = popraw(c1, f1); a2 = popraw(c2, f2)
        ww2 = np.where(f2 >= 0, w2, 0) * a.mieszaj
        kol = np.where((f1 >= 0)[:, None], (a1 * w1[:, None] + a2 * ww2[:, None]) / np.maximum(1e-9, w1 + ww2)[:, None], kol)
    else:
        a1 = popraw(c1, f1); ak = popraw(ck, fk)
        tak = (fk >= 0) & (fk == fr_kost[kost])
        kol = np.where(tak[:, None], ak, np.where((f1 >= 0)[:, None], a1, kol))
    zrodlo = np.where(f1 >= 0, 1, 0)
    log(f"pokolorowane {np.mean(f1 >= 0) * 100:.1f} % punktow")
    kol = np.clip(kol, 0, 255).astype(np.uint8)[:, ::-1]                 # BGR -> RGB
    # z powrotem w kolejnosci wejscia
    wy = np.empty_like(kol); wy[Bl.o] = kol
    m = np.empty(N, bool); m[Bl.o] = zrodlo > 0
    return wy, m, gain


def walidacja_widoku(P, C, m, F, idx, ruch, K, D, w, h, R_bc, t_bc, dt, rs, gain=None, skala=2, max_odl=6.0):
    """Klatki odlozone (nieuzyte do kolorowania): chmura w kolorach rzutowana w widok klatki vs prawdziwe zdjecie.
    Zwraca srednie: NCC jasnosci, NCC gradientow (szczegoly na swoim miejscu), pokrycie. Wyzsze = lepiej."""
    Bl = KB.Bloki(P[m])
    Cm = C[m]
    ww, hh = w // skala, h // skala
    wy = []
    for j in idx:
        t, e, d = F[j]
        km = KB.kamera_w_mapie(ruch, t + dt, R_bc, t_bc)
        if km is None:
            continue
        Rwc, pwc, om, vc = km
        ib = Bl.w_zasiegu(pwc, Rwc, max_odl)
        sel, Xc, uv, r2 = KB.do_kamery_wyb(Bl.P[ib], Rwc, pwc, om, vc, K, D, rs, w, h, zmin=0.3, zmax=max_odl)
        u = (uv[:, 0] / skala).astype(np.int32); v = (uv[:, 1] / skala).astype(np.int32); z = Xc[:, 2]
        c = Cm[Bl.o[ib[sel]]]
        o = np.argsort(-z)
        ren = np.zeros((hh, ww, 3), np.uint8); zb = np.zeros((hh, ww), np.float32)
        for du in (0, 1):
            for dv in (0, 1):
                uu = np.clip(u + du, 0, ww - 1); vv = np.clip(v + dv, 0, hh - 1)
                ren[vv[o], uu[o]] = c[o][:, ::-1]; zb[vv[o], uu[o]] = 1
        img = cv2.resize(wczytaj_obraz(d), (ww, hh), interpolation=cv2.INTER_AREA)
        a1 = cv2.cvtColor(ren, cv2.COLOR_BGR2GRAY).astype(np.float32); b1 = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
        mk = cv2.erode((zb > 0).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        if mk.mean() < 0.05:
            continue

        def ncc(x, y):
            x = x[mk]; y = y[mk]; x = x - x.mean(); y = y - y.mean()
            return float((x * y).sum() / np.sqrt((x * x).sum() * (y * y).sum() + 1e-9))
        ga = cv2.magnitude(cv2.Sobel(a1, cv2.CV_32F, 1, 0), cv2.Sobel(a1, cv2.CV_32F, 0, 1))
        gb = cv2.magnitude(cv2.Sobel(b1, cv2.CV_32F, 1, 0), cv2.Sobel(b1, cv2.CV_32F, 0, 1))
        # lokalne NCC w oknach 31 px (niezalezne od ekspozycji calej klatki)
        def lncc(x, y, r=15):
            k = (2 * r + 1, 2 * r + 1)
            mx = cv2.blur(x, k); my = cv2.blur(y, k)
            sxy = cv2.blur(x * y, k) - mx * my; sx = cv2.blur(x * x, k) - mx * mx; sy = cv2.blur(y * y, k) - my * my
            q = sxy / np.sqrt(np.maximum(sx, 1e-3) * np.maximum(sy, 1e-3))
            dob = mk & (sx > 4) & (sy > 4)
            return float(np.mean(q[dob])) if dob.sum() > 100 else np.nan
        wy.append((j, ncc(a1, b1), ncc(ga, gb), lncc(a1, b1), float(mk.mean())))
    A = np.array([x[1:] for x in wy]) if wy else np.zeros((0, 4))
    return {"klatek": len(wy), "ncc": float(np.nanmean(A[:, 0])) if len(A) else None,
            "ncc_grad": float(np.nanmean(A[:, 1])) if len(A) else None,
            "ncc_lok": float(np.nanmean(A[:, 2])) if len(A) else None,
            "pokrycie": float(np.nanmean(A[:, 3])) if len(A) else None}, wy


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sesja")
    ap.add_argument("--wynik", default="_wynik/l2/petle")
    ap.add_argument("--kal", help="kalibracja wewnetrzna kamery (JSON); domyslnie wg trybu kamery z info.txt: pole=pelne -> "
                    "_kalibracja/kamera_wewn_20261217.json (102 st.), dawny wycinek -> kamera_wewn_20261208.json (76 st.)")
    ap.add_argument("--model", default="radialny5")
    ap.add_argument("--chmura", default="pelna", help="pelna (wszystkie punkty, jak podglad 3D) | gesta | <plik.pcd>")
    ap.add_argument("--bez-dopasowania", action="store_true",
                    help="bez dopasowania krawedzi: polozenie kamery z _kalibracja/kamera_livox.json, a gdy go nie ma - z ruchu")
    ap.add_argument("--z-ruchu", action="store_true", help="dawne przyblizenie z ruchu (do porownan)")
    ap.add_argument("--kostka", type=float, default=0.15, help="kawalek powierzchni kolorowany z jednej klatki [m]")
    ap.add_argument("--mieszaj", type=float, default=0.0, help=">0: srednia wazona 2 najlepszych klatek punktu (zamiast kostek)")
    ap.add_argument("--bez-wyrownania", dest="wyrownaj", action="store_false", help="bez wyrownania ekspozycji klatek")
    ap.add_argument("--kat", action="store_true", help="preferencja widoku na wprost powierzchni (walidacja 17.12: +0,001 - wylaczone)")
    ap.add_argument("--z0", type=float, default=1.0, help="waga odleglosci 1/(z0^2+z^2) (walidacja 17.12: 1,0 lepsze niz dawne 0,55)")
    ap.add_argument("--zbufor", type=int, default=4, help="rozdzielczosc bufora zasloniec 1/n")
    ap.add_argument("--migawka", type=float, default=0.018, help="czas odczytu migawki szczelinowej [s], startowy (IMX708 2304x1296 ok. 18 ms; dopasowanie 0-35 ms)")
    ap.add_argument("--zakres-obr", type=float, default=12.0, help="siatka obrotow +- [st.] (dopasowanie krawedzi)")
    ap.add_argument("--klatek-dop", type=int, default=60)
    ap.add_argument("--klatek-wal", type=int, default=16, help="klatki odlozone do walidacji (nieuzyte do dopasowania)")
    ap.add_argument("--walidacja", action="store_true", help="kolorowanie bez klatek walidacyjnych + ocena widoku na nich")
    ap.add_argument("--max-odl", type=float, default=6.0, help="punkty dalej od kamery nie sa kolorowane [m]")
    ap.add_argument("--bez-podgladow", action="store_true")
    ap.add_argument("--bez-winietowania", action="store_true")
    ap.add_argument("--tylko-kamery", action="store_true", help="tylko kamery.json z istniejacego kamera_zew.json (bez kolorowania)")
    a = ap.parse_args()
    S = a.sesja; W = a.wynik if os.path.isabs(a.wynik) else os.path.join(S, a.wynik)
    kd = os.path.join(os.path.dirname(os.path.abspath(S)), "_kalibracja")
    if not a.kal:
        info = open(os.path.join(S, "info.txt"), errors="replace").read() if os.path.isfile(os.path.join(S, "info.txt")) else ""
        a.kal = os.path.join(kd, "kamera_wewn_20261217.json" if "pole=pelne" in info else "kamera_wewn_20261208.json")
    log("kalibracja kamery:", a.kal)
    kal = json.load(open(a.kal)); K = np.array(kal[a.model]["K"]); D = np.array(kal[a.model]["D"])
    w, h = kal["rozmiar"]
    pozy = Pozy(os.path.join(W, "pozy.npz"))
    ruch = KB.Ruch(pozy)
    if a.chmura in ("pelna", "gesta"):
        kol = [f"chmura_{a.chmura}.pcd", "chmura_gesta.pcd", "chmura.pcd"]
        pcd = next(os.path.join(W, x) for x in kol if os.path.isfile(os.path.join(W, x)))
    else:
        pcd = a.chmura
    P = czytaj_pcd(pcd).astype(np.float32); P = P[np.isfinite(P).all(1)]
    log(f"chmura {os.path.basename(pcd)}: {len(P)} pkt")
    kb = os.path.join(S, "kamera_anon.bin")
    if not os.path.isfile(kb):
        sys.exit("brak kamera_anon.bin (python3 l2/twarze.py <sesja>)")
    F = [(t, e, d) for t, e, d in klatki(kb) if pozy.t[0] + 0.3 <= t <= pozy.t[-1] - 0.3]
    log(f"klatek na trasie: {len(F)}")
    if a.tylko_kamery:
        z = json.load(open(os.path.join(W, "kamera_zew.json")))
        zapisz_kamery(S, W, pozy, ruch, K, w, h, np.array(z["R_imu_kamera"]), np.array(z["t_imu_kamera_m"]), float(z.get("dt_s", 0)))
        return
    Bl = KB.Bloki(P)
    Rbc, tbc, chod, dol = zew_poczatkowe(pozy)
    log("chod w ukl. IMU", np.round(chod, 3), "pion", np.round(dol, 3))
    plik_glob = os.path.join(kd, "kamera_livox.json")
    R0, t0, rs0, zrodlo = Rbc, tbc, a.migawka, "ruch"
    if not a.z_ruchu and os.path.isfile(plik_glob):
        g = json.load(open(plik_glob))
        R0, t0, rs0, zrodlo = np.array(g["R_imu_kamera"]), np.array(g["t_imu_kamera_m"]), float(np.clip(g.get("migawka_s", a.migawka), 0.0, 0.035)), "kamera_livox.json"
        log(f"start z {plik_glob} ({g.get('sesja', '?')})")
    rap = {"start": zrodlo}
    pv = os.path.join(kd, "kamera_winietowanie.json")
    a.vin = None
    if os.path.isfile(pv) and not a.bez_winietowania:
        v_ = json.load(open(pv)); a.vin = (float(v_["log_r2"]), float(v_["log_r4"])); log(f"winietowanie: {a.vin}")
    Nv = inv = None
    wal = []
    dt = 0.0; rs = rs0; R_, t_ = R0, t0
    if a.z_ruchu:
        R_, t_, rs = Rbc, tbc, 0.0
    elif not a.bez_dopasowania:
        if zrodlo != "ruch":
            a.zakres_obr = min(a.zakres_obr, 3.0)                       # znane polozenie: tylko doprecyzowanie
        # 17.12 wieczorem (Dell): krawedzie z chmura_pelna (niewygladzonej) sa zaszumione - siatka uciekla na +12 st.;
        # kalibracja zawsze na wygladzonej chmura_gesta, kolorowana moze byc pelna
        Pk, Blk = P, Bl
        pg = os.path.join(W, "chmura_gesta.pcd")
        if os.path.abspath(pcd) != os.path.abspath(pg) and os.path.isfile(pg):
            Pk = czytaj_pcd(pg).astype(np.float32); Pk = Pk[np.isfinite(Pk).all(1)]; Blk = KB.Bloki(Pk)
            log(f"kalibracja na chmura_gesta.pcd ({len(Pk)} pkt)")
        R_, t_, dt, rs, r_, Nv, inv, wal = kalibracja_krawedzie(Pk, Blk, F, pozy, ruch, K, D, w, h, R0, t0, a, rs0)
        if Pk is not P:
            Nv = inv = None
        rap.update(r_)
        if r_["dopasowanie"]["krawedzie_wal_px"] < r_["przyblizenie"]["krawedzie_wal_px"] - 0.02:
            os.makedirs(kd, exist_ok=True)
            json.dump({"R_imu_kamera": R_.tolist(), "t_imu_kamera_m": t_.tolist(), "dt_s": dt, "migawka_s": rs,
                       "sesja": os.path.basename(os.path.abspath(S)), "krawedzie_wal_px": r_["dopasowanie"]["krawedzie_wal_px"],
                       "data": time.strftime("%Y-%m-%d %H:%M")}, open(plik_glob, "w"), indent=1)
        else:
            R_, t_, dt, rs = R0, t0, 0.0, rs0                            # dopasowanie nic nie dalo - zostaje start
    if Nv is None and a.kat:
        V, Nv, E, sv, inv = KB.normalne(P)
    json.dump({"R_imu_kamera": R_.tolist(), "t_imu_kamera_m": t_.tolist(), "dt_s": dt, "migawka_s": rs, "kal": a.kal,
               "model": a.model, "metoda": "z_ruchu" if a.z_ruchu else ("krawedzie" if not a.bez_dopasowania else zrodlo),
               "raport": rap}, open(os.path.join(W, "kamera_zew.json"), "w"), indent=1)

    # ---------- kolorowanie ----------
    if a.walidacja:
        if not len(wal):                                                 # bez dopasowania: co 25. klatka
            wal = np.arange(12, len(F), 25)
        kol, m, gain = koloruj(P, Bl, Nv, inv, F, ruch, K, D, w, h, R_, t_, dt, rs, a, pomin=wal)
        ocena, szcz = walidacja_widoku(P, kol, m, F, wal, ruch, K, D, w, h, R_, t_, dt, rs)
        rap["walidacja_widoku"] = ocena
        log("walidacja widoku (klatki odlozone): " + ", ".join(f"{k} {v:.3f}" if isinstance(v, float) else f"{k} {v}" for k, v in ocena.items()))
        json.dump(rap, open(os.path.join(W, "kolor_walidacja.json"), "w"), indent=1)
        return
    zapisz_kamery(S, W, pozy, ruch, K, w, h, R_, t_, dt)
    kol, m, gain = koloruj(P, Bl, Nv, inv, F, ruch, K, D, w, h, R_, t_, dt, rs, a)
    kol[~m] = 128
    N = len(P)
    dtp = np.dtype([("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("r", "u1"), ("g", "u1"), ("b", "u1")])
    A = np.empty(N, dtp); A["x"], A["y"], A["z"] = P[:, 0], P[:, 1], P[:, 2]; A["r"], A["g"], A["b"] = kol[:, 0], kol[:, 1], kol[:, 2]
    with open(os.path.join(W, "chmura_kolor.ply"), "wb") as f:
        f.write(("ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\n"
                 "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n" % N).encode())
        f.write(A.tobytes())
    np.savez(os.path.join(W, "chmura_kolor.npz"), xyz=P[m], rgb=kol[m])
    if not a.bez_podgladow:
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
