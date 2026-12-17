#!/usr/bin/env python3
"""Okna, grzejniki, oprawy oswietleniowe (i drzwi) ze zdjec kamery plecaka -> polozenie w 3D i na rzucie (17.12.2026 wieczorem).

    ~/venv-det/bin/python l2/obiekty.py <sesja> [--model ~/det/segformer-b4-finetuned-ade-512-512] [--wynik _wynik/l2/petle]

Piotr 17.12: "do rozpoznawania okien na rzucie 2D chyba juz kamera bylaby pomocna, czy rozpoznawania grzejnikow, opraw".
 1. Segmentacja wnetrz SegFormer-B4 (ADE20K: okno, firana, drzwi, grzejnik, oprawa/zyrandol/kinkiet, lampa) na kazdej klatce
    (YOLO-World z opisem tekstowym sprawdzony 17.12 - nie znajdowal okna balkonowego, szklana witryne bral za okno).
 2. Wykrycie -> 3D: punkty chmury widoczne w ramce (bufor glebokosci z chmury, polozenie kamery z kamery.json):
    grzejnik / oprawa - mediana punktow w srodku ramki; okno - szyby LiDAR nie widzi, wiec plaszczyzna z punktow pierscienia
    wokol ramki (oscieznica, sciana), narozniki ramki rzutowane na te plaszczyzne = prostokat okna (szerokosc, wysokosc, parapet).
 3. Laczenie obserwacji z wielu klatek (te same obiekty w 3D, odleglosc wg klasy), co najmniej --min-obs klatek.
 4. Pomieszczenia: plan.json (obrysy pomieszczen w ukladzie rzutu); przejscie mapa -> rzut dopasowane po trasie (czas).
Wynik: <wynik>/obiekty.json - lista obiektow (klasa, xyz mapy, xy rzutu, kondygnacja, pomieszczenie, wymiary, pewnosc,
klatka przykladowa z ramka) + liczby w pomieszczeniach.
"""
import argparse, json, os, sys, time

import numpy as np
import cv2

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
import kamera_kolor as KK  # noqa: E402
import kolor_kalib as KB  # noqa: E402
from l2_podglad3d import czytaj_pcd  # noqa: E402

T0 = time.time()
# ADE20K (SegFormer): 8 windowpane, 18 curtain, 14 door, 58 screen door, 146 radiator, 82 light, 85 chandelier, 134 sconce, 36 lamp
GRUPY = {"okno": [8], "firana": [18], "drzwi": [14, 58], "grzejnik": [146], "oprawa": [82, 85, 134], "lampa": [36]}
MIN_PX = {"okno": 300, "firana": 600, "drzwi": 600, "grzejnik": 150, "oprawa": 25, "lampa": 60}   # px w 1/2 rozdzielczosci
LACZ = {"okno": 0.9, "drzwi": 0.8, "grzejnik": 0.6, "oprawa": 0.5, "lampa": 0.5}               # laczenie obserwacji [m]


def log(*a):
    print(f"[{time.time() - T0:6.0f} s]", *a, flush=True)


class Seg:
    def __init__(self, katalog, watki):
        import torch
        from transformers import SegformerForSemanticSegmentation
        torch.set_num_threads(watki)
        self.t = torch; self.m = SegformerForSemanticSegmentation.from_pretrained(katalog).eval()

    def __call__(self, img, w2, h2):
        x = cv2.resize(img, (896, 512), interpolation=cv2.INTER_AREA)[:, :, ::-1].astype(np.float32) / 255
        x = (x - [0.485, 0.456, 0.406]) / [0.229, 0.224, 0.225]
        with self.t.no_grad():
            lo = self.m(pixel_values=self.t.from_numpy(x.transpose(2, 0, 1)[None].astype(np.float32))).logits
            lo = self.t.nn.functional.interpolate(lo, size=(h2, w2), mode="bilinear", align_corners=False)[0]
        return lo.argmax(0).numpy().astype(np.uint8)


def mapa_xyz(Bl, k, K, D, w, h):
    """Punkty chmury widoczne z klatki -> mapa (h/2 x w/2) wspolrzednych mapy najblizszego punktu (NaN = brak)."""
    pwc = np.array(k["p"]); Rwc = np.stack([k["x"], k["y"], k["z"]], 1)
    ib = Bl.w_zasiegu(pwc, Rwc, 10.0)
    sel, Xc, uv, r2 = KB.do_kamery_wyb(Bl.P[ib], Rwc, pwc, np.zeros(3), np.zeros(3), K, D, 0.0, w, h, zmin=0.2, zmax=10.0, r2max=3.0)
    w2, h2 = w // 2, h // 2
    u = (uv[:, 0] / 2).astype(int); v = (uv[:, 1] / 2).astype(int); z = Xc[:, 2]
    o = np.argsort(-z)
    M = np.full((h2 * w2, 3), np.nan, np.float32); Z = np.full(h2 * w2, np.inf, np.float32)
    kk = v[o] * w2 + u[o]; M[kk] = Bl.P[ib[sel]][o]; Z[kk] = z[o]
    return M.reshape(h2, w2, 3), Z.reshape(h2, w2), pwc, Rwc


def plaszczyzna(Q):
    c = np.median(Q, 0); X = Q - c
    for _ in range(3):
        _, _, vt = np.linalg.svd(X - X.mean(0)); n = vt[2]
        d = np.abs(X @ n); m = d < max(0.02, np.percentile(d, 70))
        if m.sum() < 15:
            break
        c = Q[m].mean(0); X = Q - c
    return c, n


def promienie(px, K, D, Rwc):
    """Piksele (pelna rozdzielczosc) -> kierunki w ukladzie mapy."""
    und = cv2.undistortPoints(np.asarray(px, np.float64).reshape(-1, 1, 2), K, D).reshape(-1, 2)
    return (Rwc @ np.c_[und, np.ones(len(und))].T).T


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sesja")
    ap.add_argument("--wynik", default="_wynik/l2/petle")
    ap.add_argument("--model", default=os.path.expanduser("~/det/segformer-b4-finetuned-ade-512-512"))
    ap.add_argument("--co", type=int, default=1, help="co ktora klatka")
    ap.add_argument("--watki", type=int, default=4)
    ap.add_argument("--min-obs", type=int, default=3)
    ap.add_argument("--z-obs", action="store_true", help="bez segmentacji: obserwacje z obiekty_obs.pkl (samo laczenie)")
    ap.add_argument("--podglad", type=int, default=0, help="zapisz N klatek z naniesionymi maskami (obiekty_podglad_*.jpg)")
    a = ap.parse_args()
    S = a.sesja; W = a.wynik if os.path.isabs(a.wynik) else os.path.join(S, a.wynik)
    kam = json.load(open(os.path.join(W, "kamery.json")))
    K = np.array(kam["K"]); w, h = kam["rozmiar"]; w2, h2 = w // 2, h // 2
    zew = json.load(open(os.path.join(W, "kamera_zew.json")))
    kp = zew.get("kal", "")
    if not os.path.isfile(kp):
        kp = os.path.join(os.path.dirname(os.path.abspath(S)), "_kalibracja", os.path.basename(kp or "kamera_wewn_20261217.json"))
    D = np.array(json.load(open(kp))[zew.get("model", "radialny5")]["D"])
    poz2k = {k["poz"]: k for k in kam["klatki"]}
    pg = os.path.join(W, "chmura_gesta.pcd")
    P = czytaj_pcd(pg if os.path.isfile(pg) else os.path.join(W, "chmura.pcd")).astype(np.float32); P = P[np.isfinite(P).all(1)]
    Bl = KB.Bloki(P)
    import pickle
    po_ = os.path.join(W, "obiekty_obs.pkl")
    obs = []; nkl = 0; pods = 0
    gotowe = a.z_obs and os.path.isfile(po_)
    if gotowe:
        obs, nkl = pickle.load(open(po_, "rb")); log(f"obserwacje z {po_}: {len(obs)}")
    else:
        seg = Seg(a.model, a.watki)
    with open(os.path.join(S, "kamera_anon.bin"), "rb") as f:
        while not gotowe:
            poz = f.tell(); hd = f.read(KK.NAGL.size)
            if len(hd) < KK.NAGL.size:
                break
            t, n, e, o = KK.NAGL.unpack(hd); d = f.read(n)
            k = poz2k.get(poz)
            if k is None or k.get("om", 0) > 40:                      # bez polozenia albo szybki obrot (rozmyte)
                continue
            nkl += 1
            if (nkl - 1) % a.co:
                continue
            img = KK.wczytaj_obraz(d)
            lab = seg(img, w2, h2)
            if not any((lab == c).any() for L in GRUPY.values() for c in L):
                continue
            M, Z, pwc, Rwc = mapa_xyz(Bl, k, K, D, w, h)
            if a.podglad and pods < a.podglad and np.isin(lab, [8, 18, 146, 82, 85, 134]).sum() > 500:
                ov = cv2.resize(img, (w2, h2)); kol = {8: (255, 120, 0), 18: (255, 255, 0), 14: (0, 200, 0), 146: (0, 0, 255), 82: (0, 255, 255), 85: (0, 255, 255), 134: (0, 255, 255), 36: (255, 0, 255)}
                ov2 = ov.copy()
                for c_, cc in kol.items():
                    ov2[lab == c_] = cc
                cv2.imwrite(os.path.join(W, f"obiekty_podglad_{pods}.jpg"), cv2.addWeighted(ov, 0.5, ov2, 0.5, 0)); pods += 1
            for g, L in GRUPY.items():
                mk = np.isin(lab, L).astype(np.uint8)
                if mk.sum() < MIN_PX[g]:
                    continue
                nc, cc, st, _ = cv2.connectedComponentsWithStats(mk, 8)
                for ci in range(1, nc):
                    if st[ci, 4] < MIN_PX[g]:
                        continue
                    m = cc == ci
                    x0, y0, bw, bh = st[ci, :4]
                    przyc = x0 <= 1 or y0 <= 1 or x0 + bw >= w2 - 1 or y0 + bh >= h2 - 1
                    ob = {"g": g, "poz": poz, "ramka": [int(x0 * 2), int(y0 * 2), int((x0 + bw) * 2), int((y0 + bh) * 2)], "przyc": przyc,
                          "px": int(st[ci, 4])}
                    if g in ("okno", "firana", "drzwi"):
                        r1 = cv2.dilate(m.astype(np.uint8), np.ones((15, 15), np.uint8)) > 0
                        r0 = cv2.dilate(m.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
                        Q = M[r1 & ~r0]; Q = Q[np.isfinite(Q).all(1)]
                        if len(Q) < 30:
                            continue
                        dz = np.linalg.norm(Q - pwc, axis=1); Q = Q[np.abs(dz - np.median(dz)) < 0.3 * np.median(dz) + 0.15]
                        if len(Q) < 25:
                            continue
                        c, nn = plaszczyzna(Q)
                        if nn @ (pwc - c) < 0:
                            nn = -nn                                        # normalna w strone kamery
                        if abs(nn[2]) > 0.6:                                # nie sciana / skos
                            continue
                        # przez otwor: punkty w masce za plaszczyzna (> 0,4 m) - szyba / otwarte drzwi; tuz za nia = szafka, obraz, TV
                        I = M[m]; I = I[np.isfinite(I).all(1)]
                        za = ((c - I) @ nn) if len(I) else np.zeros(0)
                        ob["za"] = float((za > 0.4).mean()) if len(I) else -1.0
                        ob["przy"] = float((np.abs(za) < 0.2).mean()) if len(I) else 0.0
                        ob["npkt"] = int(len(I))
                        ys, xs = np.nonzero(m)
                        sel_ = np.random.default_rng(0).choice(len(xs), min(400, len(xs)), replace=False)
                        ray = promienie(np.c_[xs[sel_] * 2 + 1, ys[sel_] * 2 + 1], K, D, Rwc)
                        tt = ((c - pwc) @ nn) / (ray @ nn)
                        ok = tt > 0.2
                        if ok.sum() < 20:
                            continue
                        X = pwc + ray[ok] * tt[ok, None]
                        u_ = np.cross([0, 0, 1.0], nn); u_ /= np.linalg.norm(u_)
                        su = (X - c) @ u_; sz_ = X[:, 2]
                        a0, a1 = np.percentile(su, [2, 98]); z0, z1 = np.percentile(sz_, [2, 98])
                        ob.update(xyz=c + u_ * (a0 + a1) / 2 + np.array([0, 0, (z0 + z1) / 2 - c[2]]), n=nn, szer=float(a1 - a0), wys=float(z1 - z0),
                                  dol=float(z0), gora=float(z1))
                        ob["xyz"][2] = (z0 + z1) / 2
                    else:
                        I = M[m]; I = I[np.isfinite(I).all(1)]
                        if len(I) < 5:
                            continue
                        dz = np.linalg.norm(I - pwc, axis=1); I = I[dz < np.percentile(dz, 60) + 0.15]
                        cen = np.median(I, 0); dist = np.linalg.norm(cen - pwc)
                        ob.update(xyz=cen, szer=float(bw * 2 / K[0, 0] * dist), wys=float(bh * 2 / K[1, 1] * dist))
                    obs.append(ob)
            if nkl % 50 == 0:
                log(f"klatka {nkl}: obserwacji {len(obs)}")
    if not gotowe:
        pickle.dump((obs, nkl), open(po_, "wb"))
    log(f"klatek {nkl}, obserwacji {len(obs)}")
    # okna: szyba (za >= 0,15 albo brak punktow w masce - szklo bez odbic) i nie pelna powierzchnia tuz za plaszczyzna;
    # firana = okno tylko, gdy za nia LiDAR widzi na zewnatrz
    O2 = []
    for o in obs:
        if o["g"] in ("okno", "firana"):
            szyba = o["za"] >= 0.15 or (o["npkt"] < 0.05 * o["px"] and o["g"] == "okno")
            pelne = o["przy"] > 0.6 and o["za"] < 0.1
            if not szyba or pelne or o["wys"] < 0.3 or o["szer"] < 0.25:
                continue
            o["g"] = "okno"
        if o["g"] == "drzwi" and (o["wys"] < 1.5 or o["szer"] < 0.5 or o["szer"] > 2.5):
            continue
        O2.append(o)
    obs = O2
    # ---------- laczenie ----------
    obiekty = []
    for g in LACZ:
        O = [o for o in obs if o["g"] == g]
        if not O:
            continue
        X = np.array([o["xyz"] for o in O]); lab = -np.ones(len(O), int); nl = 0
        for i in np.argsort([-o["px"] for o in O]):
            if lab[i] >= 0:
                continue
            dX = X - X[i]
            if g == "oprawa":                                            # oprawy sufitowe: ta sama w rzucie (wysokosc z odbic bywa zla)
                dX = dX[:, :2]
            m = (np.linalg.norm(dX, axis=1) < LACZ[g]) & (lab < 0)
            if g in ("okno", "drzwi"):                                   # ta sama sciana (normalna)
                m &= np.array([abs(o["n"] @ O[i]["n"]) > 0.8 for o in O])
            lab[m] = nl; nl += 1
        for l in range(nl):
            G = [O[i] for i in np.flatnonzero(lab == l)]
            if len(G) < a.min_obs:
                continue
            pe = [o for o in G if not o["przyc"]] or G
            wg = np.array([o["px"] for o in G], float)
            ob = {"klasa": g, "xyz": np.round(np.average([o["xyz"] for o in G], 0, wg), 3).tolist(), "obs": len(G),
                  "pelne_ujecia": len([o for o in G if not o["przyc"]]),
                  "szer_m": round(float(np.median([o["szer"] for o in pe])), 2), "wys_m": round(float(np.median([o["wys"] for o in pe])), 2)}
            if g in ("okno", "drzwi"):
                ob["dol_z"] = round(float(np.median([o["dol"] for o in pe])), 3); ob["gora_z"] = round(float(np.median([o["gora"] for o in pe])), 3)
                n = np.median([o["n"] * np.sign(o["n"] @ G[0]["n"]) for o in G], 0); ob["n"] = np.round(n / np.linalg.norm(n), 3).tolist()
            naj = max(pe, key=lambda o: o["px"])
            ob["klatka"] = {"poz": naj["poz"], "ramka": naj["ramka"]}
            obiekty.append(ob)
    # 17.12 23:00 (Piotr: "glownie chodzi mi o oprawy oswietleniowe sufitowe"):
    # a) skupiska tej samej klasy, ktorych srodki wyszly blisko siebie, scalane (chciwe laczenie od najwiekszej maski zostawialo
    #    duplikaty: dwa "ziarna" dalej niz prog, a srednie obok siebie); oprawy - odleglosc w rzucie, dluga oprawa (swietlowka) do 0,8 m
    zm = True
    while zm:
        zm = False
        for i in range(len(obiekty)):
            for j in range(i + 1, len(obiekty)):
                A_, B_ = obiekty[i], obiekty[j]
                if A_["klasa"] != B_["klasa"] or A_["klasa"] in ("okno", "drzwi"):
                    continue
                d = np.array(A_["xyz"]) - np.array(B_["xyz"])
                pr = max(LACZ[A_["klasa"]], 0.5 * max(A_["szer_m"], B_["szer_m"]) + 0.15) if A_["klasa"] == "oprawa" else LACZ[A_["klasa"]]
                if np.linalg.norm(d[:2] if A_["klasa"] == "oprawa" else d) < pr:
                    wa, wb = A_["obs"], B_["obs"]
                    if wb > wa:
                        A_, B_ = B_, A_; wa, wb = wb, wa
                    A_["xyz"] = np.round((np.array(A_["xyz"]) * wa + np.array(B_["xyz"]) * wb) / (wa + wb), 3).tolist()
                    A_["obs"] = wa + wb; A_["pelne_ujecia"] += B_["pelne_ujecia"]
                    obiekty[i] = A_; del obiekty[j]; zm = True; break
            if zm:
                break
    # b) sufitowa = przy suficie nad nia (95. percentyl wysokosci chmury w promieniu 0,6 m, do 1,5 m nad oprawa); pozostale
    #    (kinkiety, lampki, odbicia swiatla na scianie) -> klasa "lampa"; ksztalt: liniowa (swietlowka) / plafon
    Pxy = P[::3]
    for o in obiekty:
        if o["klasa"] != "oprawa":
            continue
        x = np.array(o["xyz"])
        m = (np.abs(Pxy[:, 0] - x[0]) < 0.6) & (np.abs(Pxy[:, 1] - x[1]) < 0.6) & (Pxy[:, 2] > x[2] - 0.3) & (Pxy[:, 2] < x[2] + 1.5)
        suf = float(np.percentile(Pxy[m, 2], 95)) if m.sum() > 50 else x[2]
        o["do_sufitu_m"] = round(suf - x[2], 2)
        if suf - x[2] > 0.35 or o["obs"] < max(a.min_obs, 4):
            o["klasa"] = "lampa"; continue
        dl, kr = max(o["szer_m"], o["wys_m"]), max(0.03, min(o["szer_m"], o["wys_m"]))
        o["ksztalt"] = "liniowa" if dl / kr > 3 and dl > 0.5 else "plafon"
    # ---------- rzut i pomieszczenia ----------
    pp = os.path.join(W, "plan.json")
    if os.path.isfile(pp):
        try:
            przypisz(obiekty, json.load(open(pp, encoding="utf-8")), KK.Pozy(os.path.join(W, "pozy.npz")))
        except Exception as e:
            log("rzut/pomieszczenia pominiete:", e)
    pom = {}
    for o in obiekty:
        if o.get("pom"):
            pom.setdefault(o["pom"], {}).setdefault(o["klasa"], 0); pom[o["pom"]][o["klasa"]] += 1
    json.dump({"obiekty": obiekty, "pomieszczenia": pom, "model": os.path.basename(a.model.rstrip("/")), "klatek": nkl},
              open(os.path.join(W, "obiekty.json"), "w"), indent=1, ensure_ascii=False)
    log("obiekty: " + ", ".join(f"{g} {sum(1 for o in obiekty if o['klasa'] == g)}" for g in LACZ))
    log("gotowe")


def w_wielokacie(x, y, P):
    P = np.asarray(P); n = len(P); c = False; j = n - 1
    for i in range(n):
        if (P[i, 1] > y) != (P[j, 1] > y) and x < (P[j, 0] - P[i, 0]) * (y - P[i, 1]) / (P[j, 1] - P[i, 1] + 1e-12) + P[i, 0]:
            c = not c
        j = i
    return c


def przypisz(obiekty, plan, pozy):
    """Mapa -> rzut: dopasowanie trasy planu (t, x, y, ..., k) do poz (czas) - obrot + przesuniecie 2D dla kazdej kondygnacji."""
    tr = np.array([q[:3] + [q[4] if len(q) > 4 else 0] for q in plan.get("trasa") or [] if len(q) >= 3], float)
    if len(tr) < 10:
        return
    t0 = pozy.t[0]
    tt = tr[:, 0] if tr[:, 0].max() > 1e6 else tr[:, 0] + t0                # czas bezwzgledny albo od startu
    ok = (tt >= pozy.t[0]) & (tt <= pozy.t[-1]); tr, tt = tr[ok], tt[ok]
    Pm = np.array([pozy.w(t)[1] for t in tt])
    przek = {}
    for k in np.unique(tr[:, 3]):
        m = tr[:, 3] == k
        A = Pm[m, :2]; B = tr[m, 1:3]
        ca, cb = A.mean(0), B.mean(0); U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
        R = (U @ Vt).T
        if np.linalg.det(R) < 0:
            Vt[-1] *= -1; R = (U @ Vt).T
        bl = np.linalg.norm((A - ca) @ R.T + cb - B, axis=1)
        przek[int(k)] = (R, ca, cb, float(np.median(bl)), float(np.median(Pm[m, 2])))
    for o in obiekty:
        x = np.array(o["xyz"])
        # kondygnacja: najblizsza wysokoscia trasa (czujnik ~0,3-0,6 m nad glowa) - obiekt ponizej niej i w jej zasiegu
        k = min(przek, key=lambda q: abs(przek[q][4] - 1.2 - x[2]))
        R, ca, cb, bl, _ = przek[k]
        xy = (x[:2] - ca) @ R.T + cb
        o["xy"] = np.round(xy, 3).tolist(); o["k"] = k
        if o["klasa"] == "okno" and "n" in o:
            o["kier"] = np.round(np.array(o["n"][:2]) @ R.T, 3).tolist()
        KD = plan.get("kondygnacje") or []
        for kd in ([KD[k]] if 0 <= k < len(KD) else KD):                  # k = indeks kondygnacji (jak w trasie planu)
            for p in kd.get("pomieszczenia") or []:
                if p.get("obrys") and len(p["obrys"]) > 2 and w_wielokacie(xy[0], xy[1], p["obrys"]):
                    o["pom"] = str(p.get("nr")) + ((" " + p["nazwa"]) if p.get("nazwa") else ""); break


if __name__ == "__main__":
    main()
