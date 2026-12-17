#!/usr/bin/env python3
"""Sciany, podlogi, sufity z tekstura ze zdjec kamery plecaka (17.12.2026 wieczorem).

    python3 l2/kolor_plaszczyzny.py <sesja> [--wynik _wynik/l2/petle] [--res 0.005] [--pomin 12,57,...]

Piotr 17.12: chmura w kolorach ze zdjec "nie jest jakoscia zdjecia" - punkt podgladu co 2 cm, a piksel zdjecia z 2 m to ~3 mm.
Plaskie powierzchnie (sciany, podlogi, sufity, blaty, skosy) wykrywane z chmury (wzrost obszaru po normalnych, siatka 3 cm),
kazda dostaje teksture w rozdzielczosci --res (domyslnie 5 mm); tekstura ze zdjec: dla klatki i plaszczyzny jedna homografia
(zdjecie po usunieciu dystorsji) -> cv2.warpPerspective, zasloniecia z bufora glebokosci calej chmury, waga jak w kamera_kolor
(odleglosc, srodek kadru, kat padania, ostrosc), wybor najlepszej klatki w sposob spojny (wagi na siatce 4 cm), wyrownanie
ekspozycji klatek. Wynik w <wynik>: plaszczyzny.json (narozniki w ukladzie mapy, prostokaty w atlasie), plaszczyzny_*.jpg
(atlas kolorow), plaszczyzny_maska_*.png (gdzie jest powierzchnia). Przegladarka 3D: przelacznik "🧱 powierzchnie".
"""
import argparse, json, os, sys, time

import numpy as np
import cv2
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
import kamera_kolor as KK  # noqa: E402
import kolor_kalib as KB  # noqa: E402
from l2_podglad3d import czytaj_pcd  # noqa: E402

T0 = time.time()


def log(*a):
    print(f"[{time.time() - T0:6.0f} s]", *a, flush=True)


# ------------------------------------------------------------------------------------------------ plaszczyzny
def plaszczyzny(P, vox=0.03, min_pow=0.25, kat=8.0, odl=0.015, log=log):
    V, N, E, sv, inv = KB.normalne(P, vox=vox, k=30)
    gest = np.bincount(inv, minlength=len(V))
    pl = np.flatnonzero((sv < 0.02) & (gest >= 2))
    Vp, Np = V[pl].astype(np.float64), N[pl].astype(np.float64)
    drz = cKDTree(Vp)
    d, nn = drz.query(Vp, k=9, distance_upper_bound=vox * 2.2, workers=-1)
    a = np.repeat(np.arange(len(Vp)), 8); b = nn[:, 1:].ravel(); ok = b < len(Vp)
    a, b = a[ok], b[ok]
    cs = np.abs(np.einsum("ij,ij->i", Np[a], Np[b]))
    dd = np.abs(np.einsum("ij,ij->i", Np[a], Vp[b] - Vp[a]))
    ok = (cs > np.cos(np.radians(kat))) & (dd < odl)
    G = coo_matrix((np.ones(ok.sum()), (a[ok], b[ok])), shape=(len(Vp), len(Vp)))
    nk, lab = connected_components(G, directed=False)
    ile = np.bincount(lab)
    wyn = []
    for k in np.flatnonzero(ile * vox * vox >= min_pow):
        m = lab == k; X = Vp[m]
        c = X.mean(0); w, v = np.linalg.eigh(np.cov((X - c).T))
        n = v[:, 0]
        if w[0] > (0.012) ** 2:                    # nie dosc plaska (np. sofa, krzywa sciana)
            continue
        # osie w plaszczyznie: dla scian u poziomo, v pionowo; dla podlog/sufitow wzdluz glownego kierunku
        if abs(n[2]) < 0.7:
            u = np.cross([0, 0, 1.0], n); u /= np.linalg.norm(u); vv = np.cross(n, u)
            if vv[2] < 0:
                vv = -vv
        else:
            u = v[:, 2] - n * (v[:, 2] @ n); u /= np.linalg.norm(u); vv = np.cross(n, u)
        st = np.stack([(X - c) @ u, (X - c) @ vv], 1)
        wyn.append({"c": c, "n": n, "u": u, "v": vv, "st": st, "ile": int(m.sum())})
    log(f"plaszczyzny: {len(wyn)} (z {nk} skladowych, {len(pl)} plaskich vokseli 3 cm)")
    return wyn


def maska(st, res_m=0.02, vox=0.03):
    """Obrys powierzchni z vokseli: siatka 2 cm, domkniecie dziur do ~10 cm."""
    s0 = st.min(0) - 0.03; s1 = st.max(0) + 0.03
    W = int(np.ceil((s1[0] - s0[0]) / res_m)) + 1; H = int(np.ceil((s1[1] - s0[1]) / res_m)) + 1
    M = np.zeros((H, W), np.uint8)
    i = ((st[:, 0] - s0[0]) / res_m).astype(int); j = ((st[:, 1] - s0[1]) / res_m).astype(int)
    M[j, i] = 255
    r = int(round(vox / res_m))
    M = cv2.dilate(M, np.ones((2 * r + 1, 2 * r + 1), np.uint8))
    M = cv2.morphologyEx(M, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    M = cv2.erode(M, np.ones((r + 1, r + 1), np.uint8))
    return M, s0


# ------------------------------------------------------------------------------------------------ tekstury
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sesja")
    ap.add_argument("--wynik", default="_wynik/l2/petle")
    ap.add_argument("--res", type=float, default=0.005, help="rozdzielczosc tekstury [m/px]")
    ap.add_argument("--siatka", type=float, default=0.04, help="siatka wag (spojnosc wyboru klatki) [m]")
    ap.add_argument("--min-pow", type=float, default=0.25, help="najmniejsza powierzchnia [m2]")
    ap.add_argument("--max-odl", type=float, default=6.0)
    ap.add_argument("--z0", type=float, default=1.0)
    ap.add_argument("--pomin", default="", help="indeksy klatek pominietych (walidacja)")
    ap.add_argument("--atlas", type=int, default=4096)
    ap.add_argument("--miekko", type=float, default=6.0, help="mieszanie zdjec: srednia wazona waga^p (0 = jedno najlepsze zdjecie)")
    a = ap.parse_args()
    S = a.sesja; W = a.wynik if os.path.isabs(a.wynik) else os.path.join(S, a.wynik)
    zew = json.load(open(os.path.join(W, "kamera_zew.json")))
    kal = json.load(open(zew["kal"])) if os.path.isfile(zew.get("kal", "")) else None
    if kal is None:
        kd = os.path.join(os.path.dirname(os.path.abspath(S)), "_kalibracja")
        kal = json.load(open(os.path.join(kd, os.path.basename(zew.get("kal", "kamera_wewn_20261217.json")))))
    K = np.array(kal[zew.get("model", "radialny5")]["K"]); Dk = np.array(kal[zew.get("model", "radialny5")]["D"]); w, h = kal["rozmiar"]
    R_bc = np.array(zew["R_imu_kamera"]); t_bc = np.array(zew["t_imu_kamera_m"]); dt = float(zew.get("dt_s", 0)); rs = float(zew.get("migawka_s", 0))
    pozy = KK.Pozy(os.path.join(W, "pozy.npz")); ruch = KB.Ruch(pozy)
    pg = os.path.join(W, "chmura_gesta.pcd")
    P = czytaj_pcd(pg if os.path.isfile(pg) else os.path.join(W, "chmura.pcd")).astype(np.float32); P = P[np.isfinite(P).all(1)]
    log(f"chmura {len(P)} pkt")
    PL = plaszczyzny(P, min_pow=a.min_pow)
    # tekstury: maska 2 cm -> rozmiar w texelach
    tex = []
    for i, p in enumerate(PL):
        M, s0 = maska(p["st"])
        sc = 0.02 / a.res
        Wt = int(M.shape[1] * sc); Ht = int(M.shape[0] * sc)
        if Wt * Ht > 4000 * 4000:                    # bardzo duza plaszczyzna (np. teren) - grubsza tekstura
            f = np.sqrt(Wt * Ht / 16e6); Wt = int(Wt / f); Ht = int(Ht / f)
        res = (M.shape[1] * 0.02) / Wt
        Mt = cv2.resize(M, (Wt, Ht), interpolation=cv2.INTER_LINEAR) > 127
        O = p["c"] + p["u"] * s0[0] + p["v"] * s0[1]
        tex.append(dict(O=O, U=p["u"], V=p["v"], n=p["n"], res=res, W=Wt, H=Ht, M=Mt,
                        best=np.zeros((Ht, Wt), np.float32), kol=np.zeros((Ht, Wt, 3), np.uint8), fr=np.full((Ht, Wt), -1, np.int16),
                        acc=np.zeros((Ht, Wt, 3), np.float32), sw=np.zeros((Ht, Wt), np.float32)))
    ntex = sum(int(t["M"].sum()) for t in tex)
    log(f"tekstury: {len(tex)} powierzchni, {ntex / 1e6:.1f} mln texeli ({a.res * 1000:.0f} mm), {ntex * a.res ** 2:.0f} m2")
    srodki = np.array([t["O"] + t["U"] * t["W"] * t["res"] / 2 + t["V"] * t["H"] * t["res"] / 2 for t in tex])
    promien = np.array([0.5 * np.hypot(t["W"], t["H"]) * t["res"] for t in tex])
    Bl = KB.Bloki(P)
    # usuwanie dystorsji: mapa raz
    mx, my = cv2.initUndistortRectifyMap(K, Dk, None, K, (w, h), cv2.CV_32FC1)
    pomin = set(int(x) for x in a.pomin.split(",") if x.strip())
    F = [(t, e, d) for t, e, d in KK.klatki(os.path.join(S, "kamera_anon.bin")) if pozy.t[0] + 0.3 <= t <= pozy.t[-1] - 0.3]
    log(f"klatek {len(F)}, pominiete {len(pomin)}")
    stats = []                                              # (klatka, kafel globalny, srednia log rgb, n) do wzmocnien
    kaf_id0 = np.cumsum([0] + [int(np.ceil(t["W"] * t["res"] / 0.3)) * int(np.ceil(t["H"] * t["res"] / 0.3)) for t in tex])
    Kinv = np.linalg.inv(K)
    vin = np.zeros(2)                                       # log jasnosci = vin[0] r2 + vin[1] r2^2 (winietowanie obiektywu)
    obs = []                                                # (klatka, kafel, r2, log jasnosci) - przebieg wstepny
    strona = np.zeros(len(tex))                             # z ktorej strony plaszczyzny stala kamera (odsuniecie w strone pokoju)

    def przebieg(wstepny):
        for j, (t, e, d) in enumerate(F):
            if j in pomin or (wstepny and j % 4):
                continue
            klatka(j, t, e, d, wstepny)
            if j % 100 == 0:
                log(f"tekstury{' (winietowanie)' if wstepny else ''}: klatka {j}/{len(F)}")

    def klatka(j, t, e, d, wstepny):
            km = KB.kamera_w_mapie(ruch, t + dt, R_bc, t_bc)
            if km is None:
                return
            Rwc, pwc, om, vc = km
            # plaszczyzny w zasiegu i przed kamera
            dc = srodki - pwc; r_ = np.linalg.norm(dc, axis=1)
            kand = np.flatnonzero((r_ - promien < a.max_odl) & ((dc @ Rwc[:, 2]) > -promien))
            if not len(kand):
                return
            # bufor glebokosci chmury (1/2) w ukladzie zdjecia bez dystorsji
            ib = Bl.w_zasiegu(pwc, Rwc, a.max_odl + 1)
            Xc = (Bl.P[ib].astype(np.float64) - pwc) @ Rwc
            z = Xc[:, 2]; m = z > 0.15
            u = (K[0, 0] * Xc[m, 0] / z[m] + K[0, 2]) / 2; v = (K[1, 1] * Xc[m, 1] / z[m] + K[1, 2]) / 2
            ok = (u >= 0) & (u < w / 2) & (v >= 0) & (v < h / 2)
            Zb = np.full((h // 2) * (w // 2), np.inf, np.float32)
            kk = v[ok].astype(int) * (w // 2) + u[ok].astype(int); zz = z[m][ok].astype(np.float32)
            o = np.argsort(-zz); Zb[kk[o]] = zz[o]
            Zb = cv2.erode(Zb.reshape(h // 2, w // 2), np.ones((3, 3), np.uint8))
            Zb[~np.isfinite(Zb)] = 1e3
            img = None
            for pi in kand:
                T = tex[pi]
                A3 = np.stack([T["U"] * T["res"], T["V"] * T["res"], T["O"] + (T["U"] + T["V"]) * T["res"] / 2 - pwc], 1)   # texel -> mapa (wzgl. kamery)
                C3 = Rwc.T @ A3                                                    # texel -> uklad kamery
                Hm = K @ C3                                                        # texel -> piksel (jednorodne)
                # glebokosc i kat w naroznikach - szybkie odrzucenie
                nc = Rwc.T @ T["n"]
                Wt, Ht = T["W"], T["H"]
                g = a.siatka / T["res"]                                            # texeli na kafel wag
                gw, gh = max(2, int(np.ceil(Wt / g)) + 1), max(2, int(np.ceil(Ht / g)) + 1)
                ii, jj = np.meshgrid(np.linspace(0, Wt - 1, gw), np.linspace(0, Ht - 1, gh))
                Q = C3 @ np.stack([ii.ravel(), jj.ravel(), np.ones(ii.size)])
                zq = Q[2]
                if (zq > 0.25).sum() == 0:
                    continue
                with np.errstate(divide="ignore", invalid="ignore"):
                    xn = Q[0] / zq; yn = Q[1] / zq
                uq = K[0, 0] * xn + K[0, 2]; vq = K[1, 1] * yn + K[1, 2]
                vis = (zq > 0.25) & (zq < a.max_odl) & (uq > -50) & (uq < w + 50) & (vq > -50) & (vq < h + 50)
                if not vis.any():
                    continue
                r2 = xn * xn + yn * yn
                ray = np.stack([xn, yn, np.ones_like(xn)]); ray /= np.linalg.norm(ray, axis=0)
                cs = np.abs(nc @ ray)
                wq = np.where(vis & (r2 < 1.9), (1.0 / (a.z0 ** 2 + zq * zq)) * (1.0 / (1.0 + 3.0 * r2)) * (0.15 + cs) ** 2, 0).reshape(gh, gw)
                if wq.max() <= 0:
                    continue
                if img is None:
                    im0 = KK.wczytaj_obraz(d)
                    img = cv2.remap(im0, mx, my, cv2.INTER_LINEAR)
                    gs = cv2.cvtColor(cv2.resize(im0, (w // 4, h // 4), interpolation=cv2.INTER_AREA), cv2.COLOR_BGR2GRAY)
                    ost = min(1.0, float(cv2.Laplacian(gs, cv2.CV_32F).var()) / 150.0) + 0.1
                Wq = cv2.resize(wq.astype(np.float32), (Wt, Ht), interpolation=cv2.INTER_LINEAR) * ost
                r2t = cv2.resize(np.where(np.isfinite(r2), r2, 9).reshape(gh, gw).astype(np.float32), (Wt, Ht), interpolation=cv2.INTER_LINEAR)
                # zdjecie i bufor glebokosci na siatke texeli (H: texel -> piksel, wiec WARP_INVERSE_MAP)
                kol = cv2.warpPerspective(img, Hm, (Wt, Ht), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderMode=cv2.BORDER_CONSTANT)
                wazne = cv2.warpPerspective(np.full((h, w), 255, np.uint8), Hm, (Wt, Ht), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=0) > 0
                H2 = np.diag([0.5, 0.5, 1.0]) @ Hm
                zb = cv2.warpPerspective(Zb, H2, (Wt, Ht), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP, borderValue=1e3)
                zt = cv2.resize(zq.reshape(gh, gw).astype(np.float32), (Wt, Ht), interpolation=cv2.INTER_LINEAR)   # glebokosc texela (afiniczna)
                widz = wazne & T["M"] & (zt > 0.25) & (zt <= zb * 1.03 + 0.04)
                # 17.12: migotanie widocznosci (dziury bufora) dawalo pionowe kreski z innych zdjec - otwarcie 5x5 texeli
                widz = cv2.morphologyEx(widz.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)) > 0
                if wstepny:                                            # winietowanie: kafle 20 cm, jasnosc i r2
                    ks = max(1, int(round(0.2 / T["res"]))); yy, xx = np.nonzero(widz)
                    if len(yy) > 400:
                        nkx = int(np.ceil(Wt / ks)); kid = (yy // ks) * nkx + (xx // ks)
                        cnt = np.bincount(kid); jas = np.log(kol[yy, xx].astype(np.float32).mean(1) + 4.0)
                        sj = np.bincount(kid, jas); sr = np.bincount(kid, r2t[yy, xx])
                        for q_ in np.flatnonzero(cnt >= 100):
                            obs.append((j, pi * 100000 + q_, sr[q_] / cnt[q_], sj[q_] / cnt[q_]))
                    continue
                if vin.any():
                    kol = np.clip((kol.astype(np.float32) + 4.0) * np.exp(-(vin[0] * r2t + vin[1] * r2t * r2t))[..., None] - 4.0, 0, 255).astype(np.uint8)
                strona[pi] += float(np.sign(T["n"] @ (pwc - T["O"]))) * float(widz.mean())
                Wq = np.where(widz, Wq, 0)
                lep = Wq > T["best"]
                if not widz.any():
                    continue
                T["best"][lep] = Wq[lep]; T["kol"][lep] = kol[lep]; T["fr"][lep] = j
                if a.miekko:                                                   # srednia wazona waga^p (szwy miedzy zdjeciami)
                    wp = (Wq / max(1e-9, float(Wq.max()))) ** a.miekko * float(Wq.max()) ** a.miekko
                    wp = wp.astype(np.float32); m3 = widz
                    T["sw"][m3] += wp[m3]; T["acc"][m3] += kol[m3].astype(np.float32) * wp[m3][:, None]
                    T.setdefault("fw", []).append((j, float(wp[m3].sum())))
                # statystyki ekspozycji: kafle 30 cm
                ks = max(1, int(round(0.3 / T["res"])))
                lg = np.log(kol.astype(np.float32) + 4.0)
                nkx = int(np.ceil(Wt / ks)); nky = int(np.ceil(Ht / ks))
                yy, xx = np.nonzero(widz)
                if len(yy) > 50:
                    kid = (yy // ks) * nkx + (xx // ks)
                    cnt = np.bincount(kid, minlength=nkx * nky)
                    s3 = np.stack([np.bincount(kid, lg[yy, xx, c], nkx * nky) for c in range(3)], 1)
                    mm = np.flatnonzero(cnt >= 200)
                    if len(mm):
                        stats.append((np.full(len(mm), j), mm + kaf_id0[pi], (s3[mm] / cnt[mm, None]).astype(np.float32), np.sqrt(cnt[mm]).astype(np.float32)))
    przebieg(True)
    if len(obs) > 200:
        O_ = np.array(obs)
        # log jasnosci = kafel + klatka + a r2 + b r2^2 : naprzemiennie (kafle i klatki jako srednie), a, b najmniejszymi kwadratami
        kf = O_[:, 1].astype(int); fr_ = O_[:, 0].astype(int); r2_ = O_[:, 2]; L_ = O_[:, 3]
        _, kf = np.unique(kf, return_inverse=True); g_ = np.zeros(fr_.max() + 1); m_ = np.zeros(kf.max() + 1); ab = np.zeros(2)
        for it in range(30):
            v_ = ab[0] * r2_ + ab[1] * r2_ ** 2
            m_ = np.bincount(kf, L_ - g_[fr_] - v_, len(m_)) / np.maximum(1, np.bincount(kf, None, len(m_)))
            g_ = np.bincount(fr_, L_ - m_[kf] - v_, len(g_)) / np.maximum(1, np.bincount(fr_, None, len(g_)))
            y_ = L_ - m_[kf] - g_[fr_]; A_ = np.stack([r2_, r2_ ** 2], 1)
            ab = np.linalg.lstsq(A_, y_, rcond=None)[0]
        vin[:] = np.clip(ab, -1.5, 1.5)
        try:                                               # wlasnosc obiektywu - do kolorowania chmury (kamera_kolor.py)
            kd = os.path.join(os.path.dirname(os.path.abspath(S)), "_kalibracja"); os.makedirs(kd, exist_ok=True)
            json.dump({"log_r2": float(vin[0]), "log_r4": float(vin[1]), "obserwacji": len(obs), "sesja": os.path.basename(os.path.abspath(S)),
                       "data": time.strftime("%Y-%m-%d %H:%M")}, open(os.path.join(kd, "kamera_winietowanie.json"), "w"), indent=1)
        except OSError:
            pass
        log(f"winietowanie: log jasnosci = {vin[0]:.3f} r2 + {vin[1]:.3f} r2^2 (brzeg kadru r2=1,5: {np.exp(vin[0] * 1.5 + vin[1] * 2.25) * 100:.0f} % jasnosci srodka), {len(obs)} obserwacji")
    przebieg(False)
    # wzmocnienia klatek
    gain = np.zeros((len(F), 3), np.float32)
    if stats:
        Ff = np.concatenate([s[0] for s in stats]); Kk = np.concatenate([s[1] for s in stats]); L = np.concatenate([s[2] for s in stats]); Wn = np.concatenate([s[3] for s in stats])
        NG = int(Kk.max()) + 1; ile = np.bincount(Kk, minlength=NG); m = ile[Kk] >= 2
        Ff, Kk, L, Wn = Ff[m], Kk[m], L[m], Wn[m]
        g = np.zeros((len(F), 3), np.float32)
        for it in range(25):
            M_ = np.stack([np.bincount(Kk, (L[:, c] - g[Ff, c]) * Wn, NG) for c in range(3)], 1) / np.maximum(1e-6, np.bincount(Kk, Wn, NG))[:, None]
            res_ = L - M_[Kk] - g[Ff]; ww = Wn * np.minimum(1.0, 0.25 / np.maximum(1e-6, np.abs(res_).max(1)))
            gn = np.stack([np.bincount(Ff, (L[:, c] - M_[Kk, c]) * ww, len(F)) for c in range(3)], 1) / np.maximum(1e-6, np.bincount(Ff, ww, len(F)))[:, None]
            uz = np.bincount(Ff, None, len(F)) > 0
            gn -= np.median(gn[uz], 0); g = gn.astype(np.float32)
        gain = np.clip(g, -1.2, 1.2)
        # poziom odniesienia: klatki, ktore faktycznie daly kolor (wazone liczba texeli), nie mediana wszystkich klatek -
        # inaczej cala tekstura wychodzila ciemniejsza od zdjec (17.12: sciana salonu 131 zamiast 162)
        uz = np.zeros(len(F))
        for T in tex:
            f = T["fr"][T["fr"] >= 0]; uz += np.bincount(f, minlength=len(F))
        gain -= (uz[:, None] * gain).sum(0) / max(1.0, uz.sum())
        log(f"wyrownanie ekspozycji: p10..p90 {np.percentile(gain.mean(1), 10):.2f}..{np.percentile(gain.mean(1), 90):.2f}")
    mn = np.exp(-gain)
    # atlas (polki)
    A = a.atlas
    for T in tex:
        f = T["fr"] >= 0
        k = T["kol"].astype(np.float32)
        k[f] = (k[f] + 4.0) * mn[T["fr"][f]] - 4.0
        if a.miekko:
            # mieszanie: zamiast przeliczac kazda klatke osobno - wzmocnienie najlepszej klatki texela (bliskie dla sasiadow)
            sw = T["sw"]; m_ = sw > 0
            km = np.zeros_like(k); km[m_] = T["acc"][m_] / sw[m_, None]
            km[f] = (km[f] + 4.0) * mn[T["fr"][f]] - 4.0
            k = np.where(m_[..., None], km, k)
        T["kol"] = np.clip(k, 0, 255).astype(np.uint8)
        T["pokr"] = f & T["M"]
        T.pop("acc", None); T.pop("sw", None)
    kol_ = sorted(range(len(tex)), key=lambda i: -tex[i]["H"])
    atlasy = [np.zeros((A, A, 3), np.uint8)]; maski = [np.zeros((A, A), np.uint8)]
    x = y = hp = 0; wyn = []
    for i in kol_:
        T = tex[i]; Wt, Ht = T["W"], T["H"]
        if not T["pokr"].any():
            continue
        if Wt > A or Ht > A:                                             # za duza na atlas - pomniejszona
            f = max(Wt / A, Ht / A); Wt = int(Wt / f) - 2; Ht = int(Ht / f) - 2
            T["kol"] = cv2.resize(T["kol"], (Wt, Ht), interpolation=cv2.INTER_AREA)
            T["pokr"] = cv2.resize(T["pokr"].astype(np.uint8), (Wt, Ht), interpolation=cv2.INTER_NEAREST) > 0
        if x + Wt + 2 > A:
            x = 0; y += hp + 2; hp = 0
        if y + Ht + 2 > A:
            atlasy.append(np.zeros((A, A, 3), np.uint8)); maski.append(np.zeros((A, A), np.uint8)); x = y = hp = 0
        ai = len(atlasy) - 1
        # kolor rozlany 2 px poza obrys (brak ciemnych obwodek przy filtrowaniu)
        kk = T["kol"].copy(); pk = T["pokr"].astype(np.uint8)
        kk = cv2.inpaint(kk, (1 - pk) * 255, 2, cv2.INPAINT_TELEA) if pk.mean() < 0.999 and Wt * Ht < 6e6 else kk
        atlasy[ai][y:y + Ht, x:x + Wt] = kk; maski[ai][y:y + Ht, x:x + Wt] = pk * 255
        dl = np.array([T["W"] * T["res"], T["H"] * T["res"]])
        Oz = T["O"] + T["n"] * (0.025 * (1 if strona[i] >= 0 else -1))   # 2,5 cm w strone kamery: szum punktow sciany za plaszczyzna
        wyn.append({"O": np.round(Oz, 4).tolist(), "U": np.round(T["U"], 5).tolist(), "V": np.round(T["V"], 5).tolist(),
                    "dl": np.round(dl, 4).tolist(), "atlas": ai, "uv": [x / A, y / A, (x + Wt) / A, (y + Ht) / A],
                    "pokrycie": round(float(T["pokr"].sum() / max(1, T["M"].sum())), 3)})
        x += Wt + 2; hp = max(hp, Ht)
    for i, (at, ma) in enumerate(zip(atlasy, maski)):
        cv2.imwrite(os.path.join(W, f"plaszczyzny_{i}.jpg"), at, [cv2.IMWRITE_JPEG_QUALITY, 88])
        cv2.imwrite(os.path.join(W, f"plaszczyzny_maska_{i}.png"), ma)
    json.dump({"atlasy": len(atlasy), "rozmiar": A, "res_m": a.res, "plaszczyzny": wyn}, open(os.path.join(W, "plaszczyzny.json"), "w"))
    pk = sum(int(t["pokr"].sum()) for t in tex)
    log(f"plaszczyzny.json: {len(wyn)} powierzchni, {len(atlasy)} atlas(y), z kolorem {pk / max(1, ntex) * 100:.0f} % texeli")
    log("gotowe")


if __name__ == "__main__":
    main()
