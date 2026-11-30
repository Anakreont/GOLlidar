#!/usr/bin/env python3
"""Zamazywanie twarzy w klatkach kamery pod L2 - NA STALE (w pikselach, nie nakladka).

Czyta <sesja>/kamera.bin (rejestrator skan_web.py), wykrywa twarze i zapisuje <sesja>/kamera_anon.bin w tym samym
formacie, z twarzami rozpikselowanymi i rozmytymi (nie da sie tego odwrocic). Wszystko dalej (podglad, wyciaganie
klatek, kolorowanie chmury) uzywa tylko kamera_anon.bin - l2/kamera.py bierze go domyslnie.

kamera.bin (oryginal) zostaje NIETKNIETY, bo synchronizacja z maliny dopisuje koncowke pliku po rozmiarze -
zmiana oryginalu na serwerze popsulaby kopie. Gdy nagranie jest juz w calosci na serwerze i skasowane z maliny,
oryginal mozna usunac: --usun-oryginal (pyta, chyba ze --tak).

Wykrywanie: YuNet (OpenCV FaceDetectorYN, model w l2/modele, MIT) na pelnej klatce i na powiekszonych kawalkach
(male twarze przy obiektywie Wide); zapasowo kaskady Haara (przod + profil w obie strony). Prog celowo niski -
lepiej zamazac za duzo niz za malo. Klatki wczesniej przetworzone sa pomijane (dopisuje tylko nowe).

Zdjecia foto_*.jpg (z telefonu i z kamery plecaka) -> _anon/foto_*.jpg; przegladarka pokazuje tylko te.

Uzycie: python3 l2/twarze.py <sesja> [--prog 0.5] [--podglad katalog] [--usun-oryginal [--tak]]
Wymaga: python3-opencv (>= 4.5.4), numpy.
"""
import os, sys, json, struct, argparse, time
import numpy as np
import cv2

NAGL = struct.Struct("<QIIH")
MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), "modele", "face_detection_yunet_2023mar.onnx")


def klatki(plik, od=0):
    with open(plik, "rb") as f:
        f.seek(od)
        while True:
            poz = f.tell()
            h = f.read(NAGL.size)
            if len(h) < NAGL.size:
                return
            t, n, e, o = NAGL.unpack(h)
            d = f.read(n)
            if len(d) < n or d[:2] != b"\xff\xd8":
                return
            yield poz, t, e, o, d


def _kaskady():
    for kat in [getattr(getattr(cv2, "data", None), "haarcascades", ""), "/usr/share/opencv4/haarcascades/",
                "/usr/share/opencv/haarcascades/"]:
        if kat and os.path.isfile(os.path.join(kat, "haarcascade_frontalface_default.xml")):
            return [cv2.CascadeClassifier(os.path.join(kat, n)) for n in
                    ("haarcascade_frontalface_default.xml", "haarcascade_profileface.xml")]
    raise SystemExit("brak modelu YuNet i kaskad Haara - zainstaluj: pip install --user opencv-python-headless")


class Detektor:
    def __init__(self, prog=0.5):
        self.prog = prog
        self.yn = None
        if hasattr(cv2, "FaceDetectorYN") and os.path.isfile(MODEL):
            try:                                        # model 2023mar wymaga OpenCV >= 4.8 - starsze: Haar
                self.yn = cv2.FaceDetectorYN.create(MODEL, "", (320, 320), prog, 0.3, 5000)
                self.yn.setInputSize((64, 64)); self.yn.detect(np.zeros((64, 64, 3), np.uint8))
            except cv2.error:
                self.yn = None
        self.haar = None if self.yn else _kaskady()
        self.nazwa = "YuNet" if self.yn else "Haar"

    def _yunet(self, img):
        h, w = img.shape[:2]
        self.yn.setInputSize((w, h))
        _, f = self.yn.detect(img)
        return [] if f is None else [tuple(r[:4]) for r in f]

    def wykryj(self, img):
        h, w = img.shape[:2]
        boxy = []
        if self.yn:
            boxy += self._yunet(img)
            # male twarze (Wide, kilka metrow): 2x powiekszone cwiartki z zakladka
            for y0 in (0, h // 2 - h // 8):
                for x0 in (0, w // 3, 2 * w // 3 - w // 8):
                    ww, hh = min(w - x0, w // 3 + w // 8), min(h - y0, h // 2 + h // 8)
                    kaw = cv2.resize(img[y0:y0 + hh, x0:x0 + ww], None, fx=2, fy=2, interpolation=cv2.INTER_LINEAR)
                    boxy += [(x0 + x / 2, y0 + y / 2, bw / 2, bh / 2) for x, y, bw, bh in self._yunet(kaw)]
        else:
            sz = cv2.equalizeHist(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
            for c in self.haar:
                boxy += [tuple(b) for b in c.detectMultiScale(sz, 1.1, 4, minSize=(16, 16))]
            lustro = cv2.flip(sz, 1)                    # profil w druga strone
            boxy += [(w - x - bw, y, bw, bh) for x, y, bw, bh in self.haar[1].detectMultiScale(lustro, 1.1, 4, minSize=(16, 16))]
        return boxy


def zamaz(img, boxy, pow_=1.6):
    """Rozpikselowanie (bloki ~1/6 twarzy) + rozmycie, na elipsie powiekszonej o 60 % (wlosy, uszy, broda)."""
    h, w = img.shape[:2]
    for x, y, bw, bh in boxy:
        cx, cy = x + bw / 2, y + bh / 2
        rx, ry = bw * pow_ / 2, bh * pow_ * 1.15 / 2
        x0, x1 = int(max(0, cx - rx)), int(min(w, cx + rx + 1))
        y0, y1 = int(max(0, cy - ry)), int(min(h, cy + ry + 1))
        if x1 - x0 < 2 or y1 - y0 < 2:
            continue
        kaw = img[y0:y1, x0:x1]
        blok = max(2, int(min(bw, bh) / 6))
        mal = cv2.resize(kaw, (max(1, (x1 - x0) // blok), max(1, (y1 - y0) // blok)), interpolation=cv2.INTER_AREA)
        pik = cv2.resize(mal, (x1 - x0, y1 - y0), interpolation=cv2.INTER_NEAREST)
        k = max(3, (blok * 2) | 1)
        pik = cv2.GaussianBlur(pik, (k, k), 0)
        maska = np.zeros((y1 - y0, x1 - x0), np.uint8)
        cv2.ellipse(maska, (int(cx - x0), int(cy - y0)), (int(rx), int(ry)), 0, 0, 360, 255, -1)
        kaw[maska > 0] = pik[maska > 0]
    return img


_DET = None


def anon_jpg(dane, prog=0.5, jakosc=92):
    """JPEG -> (JPEG z zamazanymi twarzami, liczba twarzy). Bez twarzy zwraca oryginal bez przekodowania."""
    global _DET
    _DET = _DET or Detektor(prog)
    img = cv2.imdecode(np.frombuffer(dane, np.uint8), cv2.IMREAD_COLOR)
    if img is None:
        return dane, 0
    boxy = _DET.wykryj(img)
    if not boxy:
        return dane, 0
    zamaz(img, boxy)
    return cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, jakosc])[1].tobytes(), len(boxy)


def zdjecia(sesja, prog=0.5):
    """Zdjecia foto_*.jpg (telefon i kamera plecaka) -> _anon/foto_*.jpg. Oryginalow nie zmienia (synchronizacja)."""
    import re
    wy = os.path.join(sesja, "_anon"); n = tw = 0
    for p in sorted(os.listdir(sesja)):
        if not re.fullmatch(r"foto_[0-9_]+\.jpg", p):
            continue
        cel = os.path.join(wy, p)
        if os.path.isfile(cel) and os.path.getmtime(cel) >= os.path.getmtime(os.path.join(sesja, p)):
            continue
        os.makedirs(wy, exist_ok=True)
        d, k = anon_jpg(open(os.path.join(sesja, p), "rb").read(), prog)
        open(cel + ".tmp", "wb").write(d); os.replace(cel + ".tmp", cel); n += 1; tw += k
    return n, tw


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sesja")
    ap.add_argument("--prog", type=float, default=0.5, help="prog pewnosci YuNet (nizszy = zamazuje wiecej)")
    ap.add_argument("--podglad", help="zapisz tu klatki, w ktorych cos zamazano (do kontroli)")
    ap.add_argument("--usun-oryginal", action="store_true", help="usun kamera.bin po anonimizacji")
    ap.add_argument("--tak", action="store_true")
    a = ap.parse_args()
    we, wy = os.path.join(a.sesja, "kamera.bin"), os.path.join(a.sesja, "kamera_anon.bin")
    st_p = os.path.join(a.sesja, "kamera_anon.json")
    nz, tz = zdjecia(a.sesja, a.prog)
    if nz:
        print(f"twarze: zdjecia {nz} nowych, twarzy {tz} -> {os.path.join(a.sesja, '_anon')}")
    if not os.path.isfile(we):
        sys.exit(0)
    stan = {}
    try:
        stan = json.load(open(st_p))
    except (OSError, ValueError):
        pass
    od = stan.get("przetworzone_bajty", 0) if os.path.isfile(wy) else 0
    if od > os.path.getsize(we):                         # inny plik niz poprzednio - od nowa
        od = 0
    if od == 0:
        stan = {"klatki": 0, "z_twarzami": 0, "twarzy": 0}
    det = Detektor(a.prog)
    t0, n_nowe = time.time(), 0
    with open(wy, "ab" if od else "wb") as f:
        for poz, t, e, o, d in klatki(we, od):
            n = len(d)
            img = cv2.imdecode(np.frombuffer(d, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue
            boxy = det.wykryj(img)
            if boxy:
                zamaz(img, boxy)
                stan["z_twarzami"] += 1; stan["twarzy"] += len(boxy)
                ok, jpg = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])
                d = jpg.tobytes()
                if a.podglad:
                    os.makedirs(a.podglad, exist_ok=True); open(os.path.join(a.podglad, f"{t}.jpg"), "wb").write(d)
            f.write(NAGL.pack(t, len(d), e, o)); f.write(d)
            stan["klatki"] += 1; n_nowe += 1
            od = poz + NAGL.size + n                     # koniec przetworzonej klatki w oryginale
    stan.update(przetworzone_bajty=od, detektor=det.nazwa, prog=a.prog, czas=time.strftime("%Y-%m-%d %H:%M:%S"))
    json.dump(stan, open(st_p, "w"), indent=1)
    print(f"twarze: {n_nowe} nowych klatek w {time.time() - t0:.0f} s ({det.nazwa}); razem {stan['klatki']} klatek, "
          f"z twarzami {stan['z_twarzami']}, twarzy {stan['twarzy']} -> {wy}")
    if a.usun_oryginal:
        if a.tak or input("Usunac oryginal kamera.bin (bez twarzy zostanie tylko kamera_anon.bin)? [t/N] ").lower() == "t":
            os.remove(we); print("usuniety kamera.bin")


if __name__ == "__main__":
    main()
