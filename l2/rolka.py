#!/usr/bin/env python3
"""Rolka promocyjna (Facebook Reels, 1080x1920, 30 kl./s) z chmur LiDAR - 17.12.2026.

    python3 l2/rolka.py --wew wew.npz --zew zew.npz --wyj rolka.mp4 [--klatki-test 0,150,400]

wew.npz / zew.npz: xyz (float32), opcjonalnie rgb (uint8, kolory ze zdjec kamery), pozy (M x 3, polozenia Livoxa), czasy (M).
Robione na Dellu przez zadanie SQ9GOL lidar_film3_eksport.sh (chmura_kolor.npz nagrania 15:16 przerzedzona 2 cm,
chmura_pelna.pcd nagrania 17:40 z zewnatrz przerzedzona 2,5 cm, do 3 mln pkt).
Renderer w C: l2/rolka_render.c (gcc -O3 -march=native -ffast-math -o rolka_render rolka_render.c -lm).

Uklad: 1) wnetrze w kolorach zdjec - model rosnie wzdluz trasy (swiecaca linia), 2) zewnatrz noca - kolor wg wysokosci,
dom i ogrod rosna z gory, 3) przelot wokol calosci + plansza GOLTECH. Teksty w bezpiecznej strefie Reels (12-78 % wysokosci).
"""
import argparse, os, subprocess, sys, struct
import numpy as np
from scipy.spatial import cKDTree

TU = os.path.dirname(os.path.abspath(__file__))
W_, H_, FPS = 1080, 1920, 30
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"
FONT2 = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def turbo(x):
    x = np.clip(x, 0, 1)
    r = 0.13572138 + x * (4.61539260 + x * (-42.66032258 + x * (132.13108234 + x * (-152.94239396 + x * 59.28637943))))
    g = 0.09140261 + x * (2.19418839 + x * (4.84296658 + x * (-14.18503333 + x * (4.27729857 + x * 2.82956604))))
    b = 0.10667330 + x * (12.64194608 + x * (-60.58204836 + x * (110.36276771 + x * (-89.90310912 + x * 27.34824973))))
    return (np.clip(np.stack([r, g, b], 1), 0, 1) * 255).astype(np.uint8)


def czasy_pojawienia(P, poz, tpoz, R):
    """Punkt pojawia sie, gdy operator pierwszy raz podejdzie na R metrow (czas pozy)."""
    t = np.full(len(P), np.inf, np.float32)
    drz = cKDTree(P)
    krok = max(1, len(poz) // 900)
    for k in range(0, len(poz), krok):
        idx = drz.query_ball_point(poz[k], R, return_sorted=False)
        if idx:
            idx = np.asarray(idx); m = t[idx] > tpoz[k]; t[idx[m]] = tpoz[k]
    t[~np.isfinite(t)] = tpoz[-1]
    return t


def zapisz(plik_p, plik_t, P, C, T, poz, tpoz):
    with open(plik_p, "wb") as f:
        f.write(struct.pack("<i", len(P))); f.write(P.astype("<f4").tobytes()); f.write(C.astype(np.uint8).tobytes())
        f.write(T.astype("<f4").tobytes())
    with open(plik_t, "wb") as f:
        f.write(struct.pack("<i", len(poz))); f.write(poz.astype("<f4").tobytes()); f.write(tpoz.astype("<f4").tobytes())


def gladz(X, n=15):
    k = np.ones(n) / n
    return np.stack([np.convolve(np.pad(X[:, i], (n // 2, n // 2), mode="edge"), k, mode="valid") for i in range(X.shape[1])], 1)


def ease(x):
    x = np.clip(x, 0, 1)
    return x * x * (3 - 2 * x)


def przygotuj_wew(Z):
    P = Z["xyz"].astype(np.float32); C = Z["rgb"]; poz = Z["pozy"].astype(np.float32); tp = (Z["czasy"] - Z["czasy"][0]).astype(np.float32)
    pod = np.percentile(P[:, 2], 2)
    zl = np.median(poz[:, 2])
    m = P[:, 2] < pod + 2.15                                       # bez sufitu - widok "domku dla lalek"
    P, C = P[m], C[m]
    T = czasy_pojawienia(P, poz, tp, 3.2)
    trasa = poz.copy(); trasa[:, 2] = pod + 1.0                   # linia trasy na wysokosci 1 m (nad meblami, pod scianami)
    return P, C, T, trasa, tp, pod


def przygotuj_zew(Z):
    P = Z["xyz"].astype(np.float32); poz = Z["pozy"].astype(np.float32); tp = (Z["czasy"] - Z["czasy"][0]).astype(np.float32)
    pod = np.percentile(P[:, 2], 3)
    srod = np.median(poz[:, :2], 0)
    m = (np.linalg.norm(P[:, :2] - srod, axis=1) < 45) & (P[:, 2] < pod + 14)
    P = P[m]
    h = (P[:, 2] - pod) / 9.0
    C = turbo(0.12 + 0.85 * h)
    T = czasy_pojawienia(P, poz, tp, 14.0)
    trasa = poz.copy(); trasa[:, 2] = pod + 0.4
    return P, C, T, trasa, tp, pod


def kamery_orbita(n, srod, R0, R1, h0, h1, kat0, kat1, look_z, T0, T1, sledz=None, waga=0.0):
    """n klatek: orbita wokol srod (promien, wysokosc, kat - plynnie), patrzy na srodek (+ czesciowo na operatora)."""
    wyn = []
    for i in range(n):
        q = i / max(1, n - 1); e = ease(q)
        kat = np.radians(kat0 + (kat1 - kat0) * q)
        R = R0 + (R1 - R0) * e; hz = h0 + (h1 - h0) * e
        c = np.array([srod[0] + R * np.cos(kat), srod[1] + R * np.sin(kat), hz])
        T = T0 + (T1 - T0) * q
        l = np.array([srod[0], srod[1], look_z])
        if sledz is not None and waga > 0:
            l[:2] = l[:2] * (1 - waga) + sledz(T)[:2] * waga
        wyn.append((T, c, l))
    return wyn


def tekst_png(plik, linie, y_proc, kolor=(255, 255, 255), cien=True):
    from PIL import Image, ImageDraw, ImageFont
    im = Image.new("RGBA", (W_, H_), (0, 0, 0, 0)); d = ImageDraw.Draw(im)
    y = int(H_ * y_proc)
    # panel pod tekstem (czytelnosc na kolorowej chmurze)
    hs = 0; ws = 0
    for txt, r, fnt in linie:
        bb = d.textbbox((0, 0), txt, font=ImageFont.truetype(fnt, int(r))); hs += int((bb[3] - bb[1]) * 1.35); ws = max(ws, bb[2] - bb[0])
    d.rounded_rectangle(((W_ - ws) // 2 - 40, y - 30, (W_ + ws) // 2 + 40, y + hs + 10), radius=28, fill=(5, 10, 20, 150))
    for txt, r, fnt in linie:
        f = ImageFont.truetype(fnt, int(r))
        bb = d.textbbox((0, 0), txt, font=f); w = bb[2] - bb[0]; h = bb[3] - bb[1]
        x = (W_ - w) // 2
        if cien:
            for o in range(8, 0, -2):
                d.text((x, y), txt, font=f, fill=(0, 0, 0, 40), stroke_width=o, stroke_fill=(0, 0, 0, 40))
        d.text((x, y), txt, font=f, fill=kolor + (255,))
        y += int(h * 1.35)
    im.save(plik)


def renderuj(wyj, plik_p, plik_t, kadry, rozm, blysk, jas_fun, render):
    """kadry: lista (T, c, l) -> klatki mp4 (posrednie, CRF 16)."""
    tx = os.path.splitext(wyj)[0] + ".txt"
    with open(tx, "w") as f:
        for i, (T, c, l) in enumerate(kadry):
            f.write(f"{T:.3f} {c[0]:.3f} {c[1]:.3f} {c[2]:.3f} {l[0]:.3f} {l[1]:.3f} {l[2]:.3f} 58 {rozm} {blysk} 1 {jas_fun(i):.3f}\n")
    r = subprocess.Popen([render, plik_p, plik_t, str(W_), str(H_)], stdin=open(tx), stdout=subprocess.PIPE)
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W_}x{H_}", "-r", str(FPS),
                    "-i", "-", "-c:v", "libx264", "-preset", "veryfast", "-crf", "16", "-pix_fmt", "yuv420p", wyj], stdin=r.stdout, check=True)
    r.wait()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--wew", required=True); ap.add_argument("--zew", required=True)
    ap.add_argument("--wyj", default="rolka.mp4"); ap.add_argument("--rob", default="rolka_tmp")
    ap.add_argument("--render", default=os.path.join(TU, "rolka_render"))
    ap.add_argument("--montaz", action="store_true", help="tylko teksty i skladanie (sceny a.mp4, b.mp4 juz sa)")
    ap.add_argument("--test", help="tylko klatki kontrolne: scena:nr,... np. a:100,b:200")
    a = ap.parse_args()
    os.makedirs(a.rob, exist_ok=True)
    if not os.path.isfile(a.render):
        subprocess.run(["gcc", "-O3", "-march=native", "-ffast-math", "-o", a.render, os.path.join(TU, "rolka_render.c"), "-lm"], check=True)

    # ---------------- scena A: wnetrze ----------------
    Pa, Ca, Ta, tra, tpa, poda = przygotuj_wew(np.load(a.wew))
    zapisz(f"{a.rob}/a.bin", f"{a.rob}/a_tr.bin", Pa, Ca, Ta, tra, tpa)
    sa = np.r_[np.percentile(Pa[:, :2], 50, 0)]
    roz_a = float(np.max(np.percentile(Pa[:, :2], 97, 0) - np.percentile(Pa[:, :2], 3, 0)))
    tg = gladz(tra, 61)
    sledz_a = lambda T: tg[min(len(tg) - 1, np.searchsorted(tpa, T))]
    nA = 11 * FPS
    kadA = []
    for i in range(nA):                      # start blisko operatora, potem odjazd do calosci
        q = i / (nA - 1); e = ease(min(1.0, q / 0.75))
        T = tpa[-1] * 1.02 * (q ** 1.15)
        op = sledz_a(T)
        l = np.r_[op[:2] * (1 - e) + sa * e, poda + 0.3]
        R = 4.5 + (roz_a * 0.8 - 4.5) * e; hz = poda + 5.5 + (roz_a * 0.95 - 5.5) * e
        kat = np.radians(-120 + 80 * q)
        kadA.append((T, np.r_[l[0] + R * np.cos(kat), l[1] + R * np.sin(kat), hz], l))
    kadA += kamery_orbita(2 * FPS, sa, roz_a * 0.8, roz_a * 0.72, poda + roz_a * 0.95, poda + roz_a * 0.85, -40, -25, poda + 0.3,
                          tpa[-1] * 1.02, tpa[-1] * 1.03)
    # ---------------- scena B: zewnatrz ----------------
    Pb, Cb, Tb, trb, tpb, podb = przygotuj_zew(np.load(a.zew))
    zapisz(f"{a.rob}/b.bin", f"{a.rob}/b_tr.bin", Pb, Cb, Tb, trb, tpb)
    sb = np.percentile(Pb[:, :2], 50, 0)
    roz_b = float(np.max(np.percentile(Pb[:, :2], 97, 0) - np.percentile(Pb[:, :2], 3, 0)))
    nB = 10 * FPS
    kadB = kamery_orbita(nB, sb, roz_b * 0.42, roz_b * 0.55, podb + roz_b * 0.75, podb + roz_b * 0.65, 200, 260, podb + 1.0,
                         0.0, tpb[-1] * 1.02)
    nC = 5 * FPS
    kadC = kamery_orbita(nC, sb, roz_b * 0.6, roz_b * 0.42, podb + roz_b * 0.7, podb + roz_b * 0.28, 260, 330, podb + 2.0,
                         tpb[-1] * 1.02, tpb[-1] * 1.03)
    sceny = {"a": (kadA, "a", 0.012, 0.6), "b": (kadB + kadC, "b", 0.03, 0.8)}

    def jas(n, wej=12, wyj=12):
        return lambda i: float(min(1.0, (i + 1) / wej, (n - i) / wyj))

    if a.test:
        for el in a.test.split(","):
            s, nr = el.split(":"); kad, nz, rz, bl = sceny[s]; nr = int(nr)
            renderuj(f"{a.rob}/test_{s}{nr}.mp4", f"{a.rob}/{nz}.bin", f"{a.rob}/{nz}_tr.bin", [kad[nr]], rz, bl, lambda i: 1.0, a.render)
            subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-i", f"{a.rob}/test_{s}{nr}.mp4", "-frames:v", "1", f"{a.rob}/test_{s}{nr}.jpg"])
        return
    for s, (kad, nz, rz, bl) in ({} if a.montaz else sceny).items():
        renderuj(f"{a.rob}/{s}.mp4", f"{a.rob}/{nz}.bin", f"{a.rob}/{nz}_tr.bin", kad, rz, bl, jas(len(kad)), a.render)
        print("scena", s, len(kad), "klatek", flush=True)
    # ---------------- teksty ----------------
    tA, tB = len(kadA) / FPS, len(kadB + kadC) / FPS
    tekst_png(f"{a.rob}/t1.png", [("Skan budynku", 96, FONT), ("LiDARem 3D", 96, FONT)], 0.14)
    tekst_png(f"{a.rob}/t2.png", [("Model rośnie", 80, FONT), ("z każdym krokiem", 80, FONT),
                                  ("kolory ze zdjęć kamery", 46, FONT2)], 0.14)
    tekst_png(f"{a.rob}/t3.png", [("Dom i ogród", 84, FONT), ("w kilka minut", 84, FONT)], 0.14)
    tekst_png(f"{a.rob}/t4.png", [("Rzut 2D · Model 3D", 66, FONT), ("Audyt energetyczny", 66, FONT)], 0.14)
    tekst_png(f"{a.rob}/t5.png", [("GOLTECH", 150, FONT), ("www.goltech.pl", 64, FONT2)], 0.36, kolor=(255, 255, 255))
    T = tA + tB
    pl = [("t1", 0.3, 3.6), ("t2", 4.2, tA - 0.6), ("t3", tA + 0.5, tA + 5.0), ("t4", tA + 5.6, T - 5.3), ("t5", T - 4.4, T)]
    wej = ["-i", f"{a.rob}/a.mp4", "-i", f"{a.rob}/b.mp4"]
    for n, _, _ in pl:
        wej += ["-loop", "1", "-t", f"{T:.2f}", "-i", f"{a.rob}/{n}.png"]
    fg = "[0:v][1:v]concat=n=2:v=1:a=0[v0];"
    for k, (n, t0, t1) in enumerate(pl):
        fg += (f"[{k + 2}:v]format=rgba,fade=t=in:st={t0}:d=0.5:alpha=1,fade=t=out:st={t1 - 0.5}:d=0.5:alpha=1[o{k}];"
               f"[v{k}][o{k}]overlay=0:0:enable='between(t,{t0},{t1})'[v{k + 1}];")
    fg = fg.rstrip(";")
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error"] + wej + ["-filter_complex", fg, "-map", f"[v{len(pl)}]", "-t", f"{T:.2f}",
                    "-c:v", "libx264", "-preset", "medium", "-crf", "23", "-maxrate", "14M", "-bufsize", "28M", "-pix_fmt", "yuv420p", "-r", str(FPS),
                    "-movflags", "+faststart", a.wyj], check=True)
    print("gotowe:", a.wyj, f"{T:.1f} s")


if __name__ == "__main__":
    main()
