#!/usr/bin/env python3
"""Model 3D z tekstura ze zdjec (siatka trojkatow jak ReCap / fotogrametria, ale ksztalt z LiDAR-u) - 17.12.2026 wieczorem.

    python3 l2/kolor_siatka.py <sesja> [--wynik _wynik/l2/petle] [--glebia 10] [--trojkaty 800000] [--res 0.008]

Piotr 17.12: "pamietam narzedzie Autodesku do modelu 3D ze zdjec, jakosc renderowania byla bardzo dobra". Tam wynikiem byla
siatka trojkatow z tekstura - tu tak samo, tylko ksztalt z chmury Livoxa (dokladniejszy niz ze zdjec), a zdjecia jako tekstura.
 1. Siatka: Poisson (Open3D) z chmura_gesta (przerzedzona 1,5 cm, normalne w strone trasy), przyciecie (gestosc, > 4 cm od
    punktow), uproszczenie do --trojkaty.
 2. UV bez xatlas (xatlas na milionie trojkatow > 25 min): trojkaty grupowane wg glownej osi normalnej, kostki 1 m i warstwy
    10 cm wzdluz tej osi, kazda grupa rzutowana prostopadle (tekstura bez znieksztalcen), polki w atlasach 4096x4096.
 3. Texele: rysowanie trojkatow w atlasie (cv2.fillConvexPoly z numerem trojkata) -> polozenie 3D kazdego texela.
 4. Kolor texeli: kamera_kolor.koloruj (te same pozy, kalibracja, zasloniecia, wyrownanie ekspozycji, winietowanie).
Wynik w <wynik>: siatka.bin (naglowek JSON + pozycje uint16 + uv uint16 + indeksy uint32, osobno dla kazdego atlasu),
siatka_<i>.jpg (atlasy), siatka.glb (do Blendera / przegladarek glTF). Przegladarka 3D: "🗿 model z tekstura".
"""
import argparse, json, os, struct, sys, time

import numpy as np
import cv2

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
import kamera_kolor as KK  # noqa: E402
import kolor_kalib as KB  # noqa: E402
from l2_podglad3d import czytaj_pcd  # noqa: E402

T0 = time.time()


def log(*a):
    print(f"[{time.time() - T0:6.0f} s]", *a, flush=True)


def gladkie(Q, V, r=0.18, k=48):
    """Czy chmura wokol punktu jest plaska (najmniejsze odchylenie male wobec sredniego)."""
    from scipy.spatial import cKDTree
    q = Q[np.unique(np.floor(Q / 0.03).astype(np.int64) @ np.array([1, 1 << 20, 1 << 40]), return_index=True)[1]]
    kd = cKDTree(q); ok = np.zeros(len(V), bool)
    for i in range(0, len(V), 200000):
        d, I = kd.query(V[i:i + 200000], k, distance_upper_bound=r, workers=-1); w = np.isfinite(d); I[~w] = 0
        M = q[I]; n = np.maximum(1, w.sum(1)); c = (M * w[..., None]).sum(1) / n[:, None]; D = (M - c[:, None]) * w[..., None]
        s = np.sqrt(np.maximum(np.linalg.eigvalsh(np.einsum("nki,nkj->nij", D, D) / n[:, None, None]), 0))
        ok[i:i + 200000] = (n >= 8) & ((s[:, 0] < 0.02) | (s[:, 0] < 0.28 * s[:, 1]))
    return ok


def siatka(P, pozy, glebia, trojkaty):
    import open3d as o3d
    from scipy.spatial import cKDTree
    pc = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(P.astype(np.float64))).voxel_down_sample(0.015)
    pc.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.06, max_nn=30))
    Q = np.asarray(pc.points); N = np.asarray(pc.normals)
    _, i = cKDTree(pozy.p).query(Q, workers=-1)
    N[((pozy.p[i] - Q) * N).sum(1) < 0] *= -1; pc.normals = o3d.utility.Vector3dVector(N)
    m, dens = o3d.geometry.TriangleMesh.create_from_point_cloud_poisson(pc, depth=glebia, linear_fit=True)
    dens = np.asarray(dens); m.remove_vertices_by_mask(dens < np.quantile(dens, 0.12))
    dd, _ = cKDTree(Q).query(np.asarray(m.vertices), workers=-1); m.remove_vertices_by_mask(dd > 0.04)
    m.remove_unreferenced_vertices()
    # 18.12.2026 (Piotr: model wyglada gorzej niz punkty): drzewa i krzaki nie sa powierzchnia - Poisson lepil z nich bryly.
    # Zostaja tylko miejsca, gdzie chmura jest lokalnie plaska; reszte przegladarka pokazuje punktami.
    m.remove_vertices_by_mask(~gladkie(Q, np.asarray(m.vertices))); m.remove_unreferenced_vertices()
    lb, nt, pl = m.cluster_connected_triangles(); m.remove_triangles_by_mask(np.asarray(pl)[np.asarray(lb)] < 0.25); m.remove_unreferenced_vertices()
    log(f"siatka Poisson (glebia {glebia}): {len(m.triangles)} trojkatow")
    if len(m.triangles) > trojkaty:
        m = m.simplify_quadric_decimation(trojkaty)
    m.remove_degenerate_triangles(); m.remove_unreferenced_vertices()
    log(f"po uproszczeniu: {len(m.triangles)} trojkatow, {len(m.vertices)} wierzcholkow")
    return np.asarray(m.vertices).astype(np.float64), np.asarray(m.triangles).astype(np.int64)


def uv_grupy(V, F, res, A, pad=3):
    """Grupy trojkatow -> mapy prostopadle -> polki w atlasach AxA. Zwraca (strona atlasu trojkata, uv wierzcholkow trojkatow F x 3 x 2 w px)."""
    a, b, c = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(b - a, c - a); n /= np.maximum(1e-12, np.linalg.norm(n, axis=1))[:, None]
    ax = np.abs(n).argmax(1); zn = np.sign(n[np.arange(len(F)), ax]).astype(int)
    cen = (a + b + c) / 3
    kost = np.floor(cen / 1.0).astype(np.int64)
    warst = np.floor(cen[np.arange(len(F)), ax] / 0.10).astype(np.int64)
    klucz = ((ax * 2 + (zn > 0)) * 1_000_003 + kost[:, 0] * 7919 + kost[:, 1] * 104729 + kost[:, 2] * 1_299_709 + warst * 15_485_863)
    _, grp = np.unique(klucz, return_inverse=True)
    osie = {0: (1, 2), 1: (0, 2), 2: (0, 1)}
    UV = np.zeros((len(F), 3, 2)); strona = np.zeros(len(F), np.int32)
    G = np.argsort(grp, kind="stable"); gr_s = grp[G]
    gran = np.flatnonzero(np.r_[True, gr_s[1:] != gr_s[:-1], True])
    grupy = []
    for s_, e_ in zip(gran[:-1], gran[1:]):
        fi = G[s_:e_]; x = ax[fi[0]]; i, j = osie[x]
        pts = np.stack([V[F[fi]][..., i], V[F[fi]][..., j]], -1)            # (k,3,2) m
        lo = pts.reshape(-1, 2).min(0); hi = pts.reshape(-1, 2).max(0)
        wpx = int(np.ceil((hi[0] - lo[0]) / res)) + 2 * pad; hpx = int(np.ceil((hi[1] - lo[1]) / res)) + 2 * pad
        grupy.append((hpx, wpx, fi, (pts - lo) / res + pad))
    grupy.sort(key=lambda g: -g[0])
    st = 0; x = y = hp = 0
    for hpx, wpx, fi, uvp in grupy:
        if wpx > A or hpx > A:                       # za duza grupa (bardzo dluga sciana) - mniejsza rozdzielczosc tej grupy
            f = max(wpx, hpx) / (A - 2); uvp = uvp / f; wpx = int(wpx / f) + 1; hpx = int(hpx / f) + 1
        if x + wpx > A:
            x = 0; y += hp; hp = 0
        if y + hpx > A:
            st += 1; x = y = hp = 0
        UV[fi] = uvp + [x, y]; strona[fi] = st
        x += wpx; hp = max(hp, hpx)
    log(f"UV: {len(grupy)} grup, {st + 1} atlas(y) {A}x{A}, texel {res * 1000:.0f} mm")
    return strona, UV, st + 1


def texele(V, F, strona, UV, nst, A):
    """Numer trojkata w kazdym texelu (cv2.fillConvexPoly) -> polozenie 3D texela (barycentrycznie)."""
    wyn = []
    for s in range(nst):
        idm = np.full((A, A), -1, np.int32)
        fi = np.flatnonzero(strona == s)
        U8 = np.round(UV[fi] * 16).astype(np.int32)                         # 4 bity podpikselowo
        for k, t in zip(fi, U8):
            cv2.fillConvexPoly(idm, t, int(k), lineType=cv2.LINE_8, shift=4)
        # rozszerzenie o 1 px (krawedzie trojkatow, filtrowanie tekstury)
        pusty = idm < 0
        d = cv2.dilate(idm.astype(np.float32), np.ones((3, 3), np.uint8)).astype(np.int32)
        idm[pusty & (d >= 0)] = d[pusty & (d >= 0)]
        yy, xx = np.nonzero(idm >= 0); t = idm[yy, xx]
        p = np.stack([xx + 0.5, yy + 0.5], 1)
        A_, B_, C_ = UV[t, 0], UV[t, 1], UV[t, 2]
        v0 = B_ - A_; v1 = C_ - A_; v2 = p - A_
        den = v0[:, 0] * v1[:, 1] - v1[:, 0] * v0[:, 1]; den[np.abs(den) < 1e-9] = 1e-9
        l1 = (v2[:, 0] * v1[:, 1] - v1[:, 0] * v2[:, 1]) / den; l2 = (v0[:, 0] * v2[:, 1] - v2[:, 0] * v0[:, 1]) / den
        l1 = np.clip(l1, 0, 1); l2 = np.clip(l2, 0, 1); s12 = l1 + l2; m = s12 > 1; l1[m] /= s12[m]; l2[m] /= s12[m]
        X = V[F[t, 0]] * (1 - l1 - l2)[:, None] + V[F[t, 1]] * l1[:, None] + V[F[t, 2]] * l2[:, None]
        wyn.append((yy, xx, X.astype(np.float32), t))
        log(f"atlas {s}: {len(t) / 1e6:.1f} mln texeli")
    return wyn


def pull_push(img, m, poziomy=9):
    f = img.astype(np.float32) * m[..., None]; wg = m.astype(np.float32)
    pir = [(f, wg)]
    for _ in range(poziomy):
        f = cv2.pyrDown(f); wg = cv2.pyrDown(wg); pir.append((f, wg))
    kol = pir[-1][0] / np.maximum(1e-6, pir[-1][1])[..., None]
    for f, wg in reversed(pir[:-1]):
        kol = cv2.resize(kol, (f.shape[1], f.shape[0]), interpolation=cv2.INTER_LINEAR)
        c = f / np.maximum(1e-6, wg)[..., None]; a_ = np.clip(wg * 4, 0, 1)[..., None]
        kol = c * a_ + kol * (1 - a_)
    out = img.copy(); out[~m] = np.clip(kol[~m], 0, 255).astype(np.uint8)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sesja")
    ap.add_argument("--wynik", default="_wynik/l2/petle")
    ap.add_argument("--glebia", type=int, default=10)
    ap.add_argument("--trojkaty", type=int, default=800000)
    ap.add_argument("--res", type=float, default=0.008)
    ap.add_argument("--atlas", type=int, default=4096)
    ap.add_argument("--pomin", default="")
    ap.add_argument("--wyjscie", default="", help="katalog na wynik (domyslnie --wynik) - do prob")
    ap.add_argument("--dopelnij", type=float, default=0.12, help="[m] kolor brakujacych texeli z sasiedztwa; dalej - trojkat odpada")
    a = ap.parse_args()
    S = a.sesja; W = a.wynik if os.path.isabs(a.wynik) else os.path.join(S, a.wynik)
    WY = a.wyjscie or W; os.makedirs(WY, exist_ok=True)
    kd = os.path.join(os.path.dirname(os.path.abspath(S)), "_kalibracja")
    zew = json.load(open(os.path.join(W, "kamera_zew.json")))
    kp = zew.get("kal", "")
    if not os.path.isfile(kp):
        kp = os.path.join(kd, os.path.basename(kp or "kamera_wewn_20261217.json"))
    kal = json.load(open(kp)); K = np.array(kal[zew.get("model", "radialny5")]["K"]); D = np.array(kal[zew.get("model", "radialny5")]["D"]); w, h = kal["rozmiar"]
    R_bc = np.array(zew["R_imu_kamera"]); t_bc = np.array(zew["t_imu_kamera_m"]); dt = float(zew.get("dt_s", 0)); rs = float(zew.get("migawka_s", 0))
    pozy = KK.Pozy(os.path.join(W, "pozy.npz")); ruch = KB.Ruch(pozy)
    pg = os.path.join(W, "chmura_gesta.pcd")
    P = czytaj_pcd(pg if os.path.isfile(pg) else os.path.join(W, "chmura.pcd")).astype(np.float32); P = P[np.isfinite(P).all(1)]
    gl = a.glebia + (1 if np.ptp(np.percentile(P, [1, 99], axis=0), axis=0).max() > 40 else 0)     # duza dzialka: oczko siatki 2x mniejsze
    V, F = siatka(P, pozy, gl, a.trojkaty)
    A = a.atlas
    strona, UV, nst = uv_grupy(V, F, a.res, A)
    TX = texele(V, F, strona, UV, nst, A)
    # kolor texeli jak punktow chmury
    Xall = None
    F_ = [(t, e, d) for t, e, d in KK.klatki(os.path.join(S, "kamera_anon.bin")) if pozy.t[0] + 0.3 <= t <= pozy.t[-1] - 0.3]
    import types
    ak = types.SimpleNamespace(kostka=0.15, mieszaj=0.0, wyrownaj=True, kat=False, z0=1.0, zbufor=4, max_odl=6.0, r2max=1.2, vin=None)
    pv = os.path.join(kd, "kamera_winietowanie.json")
    if os.path.isfile(pv):
        v_ = json.load(open(pv)); ak.vin = (float(v_["log_r2"]), float(v_["log_r4"]))
    pomin = [int(x) for x in a.pomin.split(",") if x.strip()]
    del Xall
    obrazy = []; pokr = []; KM = []
    for s, (yy, xx, X, _t) in enumerate(TX):
        # kazdy atlas osobno (18 mln texeli naraz nie miescilo sie w pamieci). 17.12 22:40 (Piotr: zrzuty - szare i ciemne
        # "odlamki" na scianach): zasloniecia liczyly sie tylko z texeli TEGO atlasu, wiec sciana za sofa brala kolor sofy -
        # do bufora zasloniec dochodzi co 5. texel pozostalych atlasow
        inne = [t[2][::5] for i, t in enumerate(TX) if i != s]
        # 18.12.2026: siatka nie ma roslin, regalow itp. - bez nich zdjecia z garazu trafialy na zewnetrzna sciane; zaslania pelna chmura
        inne.append(P[::2].astype(X.dtype))
        Xa = np.concatenate([X] + inne)
        Bl = KB.Bloki(Xa)
        k_, m_, _g = KK.koloruj(Xa, Bl, None, None, F_, ruch, K, D, w, h, R_bc, t_bc, dt, rs, ak, pomin=pomin)   # RGB
        del Bl, Xa; KM.append((k_[:len(X)].copy(), m_[:len(X)].copy())); pokr.append(KM[-1][1].mean())
    # texele bez koloru: kolor najblizszego pokolorowanego texela W PRZESTRZENI (do 0,6 m), nie w atlasie - w atlasie sasiaduja
    # kawalki z roznych miejsc budynku i wypelnienie stamtad dawalo obce, szare plamy
    from scipy.spatial import cKDTree
    Pk = np.concatenate([t[2][m_][::6] for t, (k_, m_) in zip(TX, KM)]); Ck = np.concatenate([k_[m_][::6] for k_, m_ in KM])
    drz = cKDTree(Pk)
    # 18.12.2026: kolor tylko z bliska (bylo do 0,6 m = pasy na szczycie domu, ktorego kamera nie widziala); trojkat bez zdjecia odpada
    wid = np.zeros(len(F)); wsz = np.zeros(len(F)); kryte = []
    for s, ((yy, xx, X, t_), (k_, m_)) in enumerate(zip(TX, KM)):
        br = np.flatnonzero(~m_)
        if len(br):
            d_, i_ = drz.query(X[br], k=4, distance_upper_bound=a.dopelnij, workers=-1)
            ok = np.isfinite(d_[:, 0])
            ii = np.where(np.isfinite(d_), i_, i_[:, :1]).clip(0, len(Ck) - 1)
            k_[br[ok]] = Ck[ii[ok]].astype(np.float32).mean(1).astype(np.uint8)   # srednia z 4 - bez ziarna
            m_ = m_.copy(); m_[br[ok]] = True
        wid += np.bincount(t_, m_, len(F)); wsz += np.bincount(t_, minlength=len(F)); kryte.append((X, t_))
        img = np.zeros((A, A, 3), np.uint8); img[yy, xx] = k_[:, ::-1]
        jest = np.zeros((A, A), bool); jest[yy[m_], xx[m_]] = True
        img = pull_push(img, jest)                                   # zostaja tylko odstepy miedzy kawalkami i dalekie dziury
        cv2.imwrite(os.path.join(WY, f"siatka_{s}.jpg"), img, [cv2.IMWRITE_JPEG_QUALITY, 85]); obrazy.append(img)
    del drz, Pk, Ck
    zost = wid >= 0.5 * np.maximum(1, wsz)
    log(f"trojkaty ze zdjeciem: {zost.sum()} z {len(F)}")
    # kostki 6 cm przykryte modelem - punkty w nich przegladarka chowa, pozostale pokazuje razem z modelem
    KO = 0.06; klo = V.min(0) - 0.5; kdim = np.ceil((V.max(0) + 0.5 - klo) / KO).astype(np.int64); kk = []
    for X, t_ in kryte:
        X = X[zost[t_]]
        q = np.floor((X - klo) / KO).astype(np.int64); kk.append(np.unique(q[:, 0] + kdim[0] * (q[:, 1] + kdim[1] * q[:, 2])))
    kk = np.unique(np.concatenate(kk)).astype(np.uint32)
    # zapis: dla kazdej strony atlasu osobna lista wierzcholkow (wierzcholek = trojkat x 3, scalane po polozeniu i uv)
    lo = V.min(0); sk = (V.max(0) - lo).max() / 65535.0
    czesci = []; dane = b""
    for s in range(nst):
        fi = np.flatnonzero((strona == s) & zost)
        if not len(fi):
            continue
        uvq = np.clip(np.round(UV[fi] / A * 65535), 0, 65535).astype(np.uint16).reshape(-1, 2)
        vid = F[fi].reshape(-1)
        klu = vid.astype(np.int64) * 4294967296 + uvq[:, 0].astype(np.int64) * 65536 + uvq[:, 1]
        u_, inv = np.unique(klu, return_inverse=True)
        pierw = np.zeros(len(u_), np.int64); pierw[inv] = np.arange(len(inv))
        pos = np.clip(np.round((V[vid[pierw]] - lo) / sk), 0, 65535).astype(np.uint16)
        uvv = uvq[pierw]; ind = inv.astype(np.uint32)
        czesci.append({"atlas": s, "wierzcholki": int(len(u_)), "trojkaty": int(len(fi)), "pozycje": len(dane)})
        dane += pos.tobytes(); dane += b"\0" * ((-len(dane)) % 4)              # kazdy blok od wielokrotnosci 4 (Uint32Array)
        czesci[-1]["uv"] = len(dane); dane += uvv.tobytes(); dane += b"\0" * ((-len(dane)) % 4)
        czesci[-1]["indeksy"] = len(dane); dane += ind.tobytes()
    nag = json.dumps({"lo": lo.tolist(), "skala": sk, "atlas": A, "czesci": czesci, "texel_m": a.res, "kostki": {"lo": klo.tolist(), "k": KO, "dim": kdim.tolist(), "pozycja": len(dane), "n": int(len(kk))}}).encode()
    with open(os.path.join(WY, "siatka.bin"), "wb") as f:
        f.write(b"GSI1" + struct.pack("<I", len(nag)) + nag + b"\0" * ((-len(nag)) % 4) + dane + kk.tobytes())
    log(f"siatka.bin: {sum(c['trojkaty'] for c in czesci)} trojkatow, {os.path.getsize(os.path.join(WY, 'siatka.bin')) / 1e6:.1f} MB, pokolorowane {np.mean(pokr) * 100:.0f} % texeli")
    try:                                               # GLB do Blendera / innych przegladarek
        import trimesh
        from PIL import Image
        sc = trimesh.Scene()
        for s in range(nst):
            fi = np.flatnonzero((strona == s) & zost)
            if not len(fi):
                continue
            vv = V[F[fi]].reshape(-1, 3); uu = UV[fi].reshape(-1, 2) / A; uu[:, 1] = 1 - uu[:, 1]
            im_ = Image.open(os.path.join(WY, f"siatka_{s}.jpg")); im_.load()                     # JPEG (PNG dawal GLB 110 MB)
            mat = trimesh.visual.material.PBRMaterial(baseColorTexture=im_, roughnessFactor=1.0, metallicFactor=0.0)
            sc.add_geometry(trimesh.Trimesh(vertices=vv, faces=np.arange(len(vv)).reshape(-1, 3), visual=trimesh.visual.TextureVisuals(uv=uu, material=mat), process=False))
        sc.export(os.path.join(WY, "siatka.glb"))
        log(f"siatka.glb: {os.path.getsize(os.path.join(WY, 'siatka.glb')) / 1e6:.1f} MB")
    except Exception as e:
        log("GLB pominiety:", e)
    log("gotowe")


if __name__ == "__main__":
    main()
