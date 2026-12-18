#!/usr/bin/env python3
"""
skan_web.py - rejestrator LiDAR 2D (D500 / LD19 / STL-19P) + IMU BNO085 (UART-RVC) + barometr BMP280/BME280
              + GPS (NMEA na /dev/serial0, PPS /dev/pps0) + SHT40 (I2C-3, 0x44, czujnik w rurze uchwytu L2)
              + LiDAR 3D przez Ethernet: Unitree L2 (l2.bin) albo Livox Mid-360S (livox.bin, od 3.12.2026)
z podgladem i sterowaniem w przegladarce telefonu.

Uruchomienie na Raspberry Pi:
    python3 skan_web.py                       # LiDAR /dev/ttyUSB0, IMU /dev/ttyACM0, barometr 0x76
    python3 skan_web.py --imu /dev/ttyUSB1 --baro-adres 0x77
    python3 skan_web.py --bez-imu --bez-baro

Potem w telefonie (ta sama siec / hotspot):  http://<adres-IP-raspberry>:8080

Na stronie: podglad biezacego obrotu LiDAR-u, przechyl, wysokosc, stan zapisu, przyciski
Start / Stop / Znacznik. Dane zapisywane sa w tym samym formacie co skan_log.py:
~/skany/<data>_<nazwa>/{lidar.bin,imu.bin,baro.bin,gps.bin,klimat.bin,info.txt,znaczniki.txt}
  gps.bin: rekordy = surowe zdania NMEA (ASCII, bez CRLF) albo b"PPS <nr> <sek> <nsek>" (czas impulsu PPS z jadra)
  klimat.bin: rekordy ASCII b"SHT <temp C> <RH %>" (rura, powietrze w budynku) i b"BME <temp C> <RH %>" (wnetrze skrzyni)
"""
import argparse, collections, json, math, os, re, shutil, struct, subprocess, sys, threading, time
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

try:
    import serial
except ImportError:
    sys.exit("Brak pyserial. Zainstaluj: sudo apt install python3-serial")


# Zegar bez skokow: malina nie ma zegara RTC i w hotspocie synchronizuje czas z internetem w trakcie nagrania
# (skoki o kilka sekund wygladaly w danych jak dziury). Czas = monotoniczny + przesuniecie z chwili startu programu.
_ZEGAR0 = time.time_ns() - time.monotonic_ns()


def czas_ns():
    return time.monotonic_ns() + _ZEGAR0

# ----------------------------------------------------------------------------- stan wspolny
LOCK = threading.Lock()
STAN = {
    "nagrywa": False, "nazwa": "", "katalog": "", "t_start": 0.0,
    "bajty": {"imu": 0, "baro": 0, "livox": 0, "kamera": 0, "gps": 0, "klimat": 0},
    "ost": {"lidar": 0.0, "lidar2": 0.0, "imu": 0.0, "baro": 0.0, "l2": 0.0, "livox": 0.0, "gps": 0.0, "klimat": 0.0},
    "livox_info": {}, "livox_push_t": 0.0, "livox_ip": "",   # Livox Mid-360S: informacje push (SN, FW, stan, temp.)
    "gps": {},                 # fix, sats, hdop, lat, lon, alt, t (ostatnie GGA)
    "pps_t": 0.0, "pps_n": 0,  # ostatni impuls PPS
    "sht": None, "sht_t": 0.0,  # (temp, RH) z SHT40 w rurze
    "bme_h": None,              # RH wnetrza skrzyni (BME280; BMP280 nie ma wilgotnosci)
    "baro_chip": 0,
    "kam_n": 0, "kam_hz": 0.0, "kam_ost": 0.0, "kam_blad": "", "kam_tryb": "",  # kamera (Camera Module 3 Wide pod L2)
    "l2_pkt": 0, "l2_hz": 0.0, "l2_imu_hz": 0.0,  # Unitree L2: pakiety chmury i IMU na sekunde        # czas ostatnich danych
    "podglad": "lidar",        # ktory LiDAR jest poziomy (podglad na stronie, przekroje); drugi jest pionowy
    "foto": 0,                 # liczba zdjec w biezacej sesji
    "obrot": [], "hz": 0.0, "pkt_obrot": 0,
    "yaw": None, "pitch": None, "roll": None, "max_przechyl": 0.0,
    "wys": None, "p0": None, "temp": None,
    "znaczniki": 0, "komunikat": "",
    "pauza": False, "auto_pauza": False,
    "pom": [],                 # pomieszczenia zapisane w biezacej sesji
    "budynek": "", "kondygnacja": "",
    "grz": [],                 # grzejniki zapisane w biezacej sesji
    "okn": [],                 # okna i drzwi zewnetrzne zapisane w biezacej sesji
    "l2_budz_do": 0.0, "l2_spi": False, "l2_chm_t": 0.0,   # usypianie L2 poza nagrywaniem (halas)
    "l2_prz": None, "l2_prz_t": 0.0,   # odchylenie od pionu z akcelerometru L2 (gdy brak BNO085)
    "kam_jpg": b"", "kam_jpg_t": 0.0, "kam_podglad_t": 0.0,   # podglad kamery na stronie
    "kam_foto": None,          # zlecenie zdjecia kamera plecaka (przycisk ZDJECIE)
    "przechyl": None,          # kat odchylenia od pionu [st.]
    "prz_faza": 0,             # 0 brak, 1 trzymaj nieruchomo, 2 przekroj zapisany (postaw do pionu)
    "prz_zostalo": 0.0,        # sekundy do zapisania przekroju
    "prz_nr": 0,               # liczba przekrojow w sesji
    "prz_wynik": "",           # wymiary ostatniego przekroju (szacunek na zywo)
    "prz_skany": [],           # obroty zebrane podczas trzymania
    "pmr_faza": 0,             # pomiar pomieszczenia z postoju: 0 brak, 1 zbieranie (3 s), 2 wynik
    "pmr_skany": [],
    "pmr_l2": [],              # POMIAR z L2: (X, Y, Z) wypoziomowane, z kolejnych pakietow
    "pmr_wynik": "",
    "pmr_t": 0.0,
    "pion0": (0.0, 0.0),       # pitch, roll zmierzone przy tyczce w pionie (montaz BNO wzgledem LiDAR-u)
    "ip": "",
}
PLIK_PION0 = os.path.join(os.path.dirname(os.path.abspath(__file__)), "imu_zero.json")
IMU_HIST = collections.deque(maxlen=200)   # ostatnie 2 s (pitch, roll) do zerowania pionu


def wczytaj_pion0():
    try:
        with open(PLIK_PION0) as f:
            d = json.load(f)
        STAN["pion0"] = (float(d["pitch0"]), float(d["roll0"]))
    except (OSError, ValueError, KeyError):
        pass


def zeruj_pion():
    """Zapamietuje srednie pitch/roll z ostatnich 2 s jako pion; surowe dane w imu.bin zostaja bez zmian."""
    with LOCK:
        h = list(IMU_HIST)
    if len(h) < 100:
        return None, "Brak danych z IMU"
    p = [x[0] for x in h]; r = [x[1] for x in h]
    if max(p) - min(p) > 1.5 or max(r) - min(r) > 1.5:
        return None, "Za duży ruch – postaw tyczkę pionowo i nie ruszaj 2 s"
    p0, r0 = sum(p) / len(p), sum(r) / len(r)
    if math.hypot(p0, r0) > 20:
        return None, f"Odchylenie {math.hypot(p0, r0):.0f}° – za duże jak na pion, sprawdź montaż"
    with LOCK:
        STAN["pion0"] = (p0, r0)
    with open(PLIK_PION0, "w") as f:
        json.dump({"pitch0": round(p0, 2), "roll0": round(r0, 2), "kiedy": datetime.now().isoformat()}, f)
    znacznik(f"IMU_PION0 pitch0={p0:.2f} roll0={r0:.2f}", licz=False)
    return (p0, r0), None


def adres_ip():
    while not KONIEC.is_set():
        try:
            ip = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=3).stdout.split()
            ip = [a for a in ip if ":" not in a and not a.startswith("192.168.2.")]   # 192.168.2.x = kabel do L2
            STAN["ip"] = " ".join(ip)
        except (OSError, subprocess.SubprocessError):
            pass
        KONIEC.wait(10)
PROG_PRZECHYLU = 15.0          # stopnie; powyzej tego skany sa oznaczane jako do pominiecia
PRZ_WEJSCIE, PRZ_WYJSCIE = 60.0, 45.0   # przekroj pionowy: glowica polozona (60-125 st.), koniec ponizej 45 st.
PRZ_MAX = 125.0
PRZ_CZAS = 3.0                 # tyle sekund nieruchomo i przekroj jest zapisany
PRZ_DRGANIA = 6.0              # dopuszczalna zmiana przechylu w czasie trzymania [st.]
PLIKI = {}                      # nazwa strumienia -> otwarty plik (gdy nagrywa)
KONIEC = threading.Event()
ARGS = None

CRC_TAB = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = ((_c << 1) ^ 0x4D) & 0xFF if _c & 0x80 else (_c << 1) & 0xFF
    CRC_TAB.append(_c)


def zapisz(strumien, dane, t=None):
    """Dopisuje rekord [czas_ns][dlugosc][dane] jesli trwa nagrywanie."""
    with LOCK:
        f = PLIKI.get(strumien)
        if f is not None:
            f.write(struct.pack("<QH", t or czas_ns(), len(dane)))
            f.write(dane)
            STAN["bajty"][strumien] += len(dane)
        STAN["ost"][strumien] = time.time()


# ----------------------------------------------------------------------------- LiDAR
def l2_ma_pracowac():
    """L2 kreci sie tylko gdy jest potrzebny: nagrywanie, POMIAR albo podglad na zyczenie (przycisk). Poza tym
    uspiony (STANDBY) - glowica stoi, cisza. --l2-usypiaj nie = zawsze pracuje."""
    return (STAN["nagrywa"] or STAN["pmr_faza"] == 1
            or time.time() < STAN["l2_budz_do"])


def l2_tryb_zapisany():
    """Tryb pracy L2 do wyslania przy braku IMU: 0 (kat standardowy 180 st.) albo 1 (szeroki 192 st.) z pliku
    l2_tryb.txt obok programu (zapisuje go l2/l2_tryb_test.py szeroki|standard). Zawsze 3D + IMU + Ethernet."""
    try:
        with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "l2_tryb.txt")) as f:
            return int(f.read().strip()) & 1
    except (OSError, ValueError):
        return 0


def tryb_l2():
    """Jedynym czujnikiem jest Livox Mid-360S (3D przez Ethernet); nazwy pol STAN "l2_*" zostaly po Unitree L2."""
    return ARGS.livox != "nie"


def livox_aktywny():
    """Livox Mid-360S podlaczony (dane albo informacje push w ostatnich 5 s) - wtedy watek L2 nie rusza wspolnych pol."""
    return ARGS.livox != "nie" and time.time() - max(STAN["ost"]["livox"], STAN["livox_push_t"]) < 5


def nazwa_3d():
    return "Livox Mid-360S"


# ----------------------------------------------------------------------------- przekroj pionowy
def wymiary_przekroju(skany):
    """Szacuje dwa wymiary prostokata (np. wysokosc i szerokosc sali) z obrotow zebranych przy polozonej glowicy.
    Zwraca (a, b) w metrach, mniejszy pierwszy; None gdy nie widac pary przeciwleglych plaszczyzn."""
    pkt = []
    for ob in skany[-12:]:
        for kat, odl in ob:
            if 150 < odl < 12000:
                a = math.radians(kat)
                pkt.append((odl / 1000 * math.sin(a), odl / 1000 * math.cos(a)))
    if len(pkt) < 150:
        return None, None
    pkt = pkt[::max(1, len(pkt) // 700)]
    BIN = 0.04
    najl = (-1, 0, None, None)
    for st in range(0, 90):
        c, s_ = math.cos(math.radians(st)), math.sin(math.radians(st))
        hu, hv = {}, {}
        for x, y in pkt:
            u, v = int((x * c + y * s_) // BIN), int((-x * s_ + y * c) // BIN)
            hu[u] = hu.get(u, 0) + 1
            hv[v] = hv.get(v, 0) + 1
        ocena = sum(n * n for n in hu.values()) + sum(n * n for n in hv.values())
        if ocena > najl[0]:
            najl = (ocena, st, hu, hv)
    prog = max(6, len(pkt) * 0.03)

    def rozpietosc(h):
        uj = [(n + h.get(k - 1, 0) + h.get(k + 1, 0), k) for k, n in h.items() if k < -3]
        do = [(n + h.get(k - 1, 0) + h.get(k + 1, 0), k) for k, n in h.items() if k > 3]
        if not uj or not do:
            return None
        (n1, k1), (n2, k2) = max(uj), max(do)
        if n1 < prog or n2 < prog:
            return None
        return (k2 - k1) * BIN
    w = sorted(x for x in (rozpietosc(najl[2]), rozpietosc(najl[3])) if x)
    return (w + [None, None])[:2]


class Przekroj:
    """Automat: glowica polozona i nieruchoma przez PRZ_CZAS -> przekroj zapisany. Zwraca zdarzenia do znacznikow."""

    def __init__(self):
        self.faza, self.t0, self.okno = 0, 0.0, []

    def krok(self, t, kat):
        zd = []
        if self.faza == 0:
            if PRZ_WEJSCIE <= kat <= PRZ_MAX:
                self.faza, self.t0, self.okno = 1, t, [(t, kat)]
                zd.append("START")
        elif kat < PRZ_WYJSCIE:
            zd.append("KONIEC" if self.faza == 2 else "PRZERWANY")
            self.faza = 0
        elif self.faza == 1:
            self.okno = [(a, b) for a, b in self.okno if t - a <= 1.0] + [(t, kat)]
            k = [b for _, b in self.okno]
            if max(k) - min(k) > PRZ_DRGANIA or not (PRZ_WEJSCIE <= kat <= PRZ_MAX):
                self.t0, self.okno = t, [(t, kat)]
                zd.append("OD_NOWA")
            elif t - self.t0 >= PRZ_CZAS:
                self.faza = 2
                zd.append("OK")
        return zd

    def zostalo(self, t):
        return max(0.0, PRZ_CZAS - (t - self.t0)) if self.faza == 1 else 0.0


def pomiar_pomieszczenia(nazwa):
    """Przycisk „Pomiar”: 3 s postoju, potem wymiary i powierzchnia z pomiar_pokoju.licz; wynik na ekran
    i jako znacznik POMIAR (gdy trwa nagrywanie)."""
    import pomiar_pokoju
    with LOCK:
        if STAN["pmr_faza"] == 1:
            return "Pomiar już trwa"
        if STAN["pitch"] is not None and STAN["przechyl"] > 6:
            return f"Przechył {STAN['przechyl']:.0f}° – postaw tyczkę pionowo"
        STAN.update(pmr_faza=1, pmr_skany=[], pmr_l2=[], pmr_wynik="", pmr_t=time.time())

    def licz():
        if tryb_l2() and time.time() - STAN["l2_chm_t"] > 1:      # L2 uspiony: czekamy na rozruch (do 20 s)
            STAN["komunikat"] = "L2 się rozkręca – stój nieruchomo"
            t0 = time.time()
            while time.time() - STAN["l2_chm_t"] > 0.5 and time.time() - t0 < 20:
                time.sleep(0.2)
            time.sleep(1.0)
            with LOCK:
                STAN["pmr_l2"] = []
            STAN["komunikat"] = ""
        time.sleep(1.6 if tryb_l2() else 3.2)          # L2: 64 tys. pkt/s - 1,5 s wystarcza
        with LOCK:
            skany = STAN["pmr_skany"]; STAN["pmr_skany"] = []
            chm = STAN["pmr_l2"]; STAN["pmr_l2"] = []
            p0, r0 = STAN["pion0"]
            pt = (STAN["pitch"] or 0) - p0 if STAN["pitch"] is not None else 0.0
            rt = (STAN["roll"] or 0) - r0 if STAN["roll"] is not None else 0.0
        podl = suf = None
        try:
            if chm:                                                   # Unitree L2: sciany + wysokosc pomieszczenia
                import numpy as np
                X, Y, Z = (np.concatenate([c[i] for c in chm]) for i in range(3))
                skany, podl, suf = pomiar_pokoju.z_chmury(X, Y, Z, np)
                pt = rt = 0.0
            w = pomiar_pokoju.licz(skany, pt, rt)
            tekst = pomiar_pokoju.opis(w)
            if chm:
                w["sufit"] = round(suf, 3) if suf is not None else None
                w["podloga"] = round(podl, 3) if podl is not None else None
                f2 = lambda x: f"{x:.2f}".replace(".", ",")
                if suf is not None and podl is not None:              # podloga widoczna: wysokosc + zapamietana wys. L2
                    w["h"] = round(suf - podl, 2)
                    ustawienia({"l2_wys": round(-podl, 3)})
                    tekst += f" · wys. {f2(w['h'])} m"
                elif suf is not None:                                 # podlogi nie widac (L2 malo pochylony)
                    l2w = ustawienia().get("l2_wys") or ARGS.l2_wys
                    w["h"], w["h_przybl"] = round(suf + l2w, 2), 1
                    tekst += f" · wys. ≈{f2(w['h'])} m (L2 na {f2(l2w)} m)"
                else:
                    w["h"] = None
                    tekst += " · sufitu nie widać"
        except Exception as e:          # pomiar nie moze zatrzymac rejestratora
            w, tekst = {"blad": str(e)}, f"błąd pomiaru: {e}"
        with LOCK:
            STAN.update(pmr_faza=2, pmr_wynik=tekst, pmr_t=time.time())
        if not w.get("blad"):
            znacznik(f"POMIAR a={w['a'] or ''} b={w['b'] or ''} przod={w.get('przod') or ''} bok={w.get('bok') or ''} pole={w['pole'] or ''} obrys={w['pole_obrys'] or ''} "
                     f"{'h=' + str(w['h']) + ' ' if w.get('h') else ''}kat={w['kat']} u1={w['u1']} u2={w['u2']} v1={w['v1']} v2={w['v2']} pom={nazwa.replace(' ', '_')}", licz=True)

    threading.Thread(target=licz, daemon=True).start()
    return None


def policz_przekroj(nr, skany):
    a, b = wymiary_przekroju(skany)
    wynik = " × ".join(f"{x:.2f}".replace(".", ",") for x in (a, b) if x) + (" m" if a else "")
    with LOCK:
        if STAN["prz_nr"] == nr:
            STAN["prz_wynik"] = wynik or "brak wymiarów na żywo"
    znacznik(f"PRZEKROJ_WYNIK nr={nr} a={a or ''} b={b or ''}", licz=False)


# ----------------------------------------------------------------------------- IMU (BNO085 UART-RVC)
def imu_probka(yaw, pitch, roll, prz):
    """Jedna probka orientacji (stopnie) - wspolne dla trybu RVC i SHTP: stan strony, auto-pauza, przekroje."""
    with LOCK:
        STAN["yaw"], STAN["pitch"], STAN["roll"] = yaw, pitch, roll
        IMU_HIST.append((pitch, roll))
        p0, r0 = STAN["pion0"]
        m = math.degrees(math.acos(max(-1.0, min(1.0, math.cos(math.radians(pitch - p0)) *
                                                     math.cos(math.radians(roll - r0))))))
        STAN["przechyl"] = m
        if STAN["nagrywa"]:
            STAN["max_przechyl"] = max(STAN["max_przechyl"], m)
        zmiana = None
        if m > PROG_PRZECHYLU and not STAN["auto_pauza"]:
            STAN["auto_pauza"], zmiana = True, "AUTO_PRZECHYL_START"
        elif m < PROG_PRZECHYLU - 3 and STAN["auto_pauza"]:
            STAN["auto_pauza"], zmiana = False, "AUTO_PRZECHYL_KONIEC"
        teraz = time.time()
        zdarzenia = prz.krok(teraz, m) if STAN["nagrywa"] else []   # przekroj takze w pauzie (zdjety plecak)
        if not STAN["nagrywa"] and prz.faza:
            prz.faza = 0
        skany, nr = None, 0
        for z in zdarzenia:
            if z in ("START", "OD_NOWA"):
                STAN["prz_skany"] = []
                STAN["prz_wynik"] = ""
            elif z == "OK":
                STAN["prz_nr"] += 1
                nr, skany = STAN["prz_nr"], STAN["prz_skany"]
                STAN["prz_skany"] = []
        STAN["prz_faza"], STAN["prz_zostalo"] = prz.faza, prz.zostalo(teraz)
    if zmiana:
        znacznik(zmiana, licz=False)
    for z in zdarzenia:
        if z == "OK":
            znacznik(f"PRZEKROJ_OK nr={nr} przechyl={m:.0f}", licz=False)
            threading.Thread(target=policz_przekroj, args=(nr, skany), daemon=True).start()
        elif z != "OD_NOWA":
            znacznik(f"PRZEKROJ_{z} przechyl={m:.0f}", licz=False)


def watek_imu(port, baud):
    """BNO085: tryb wybierany zworka na plytce. --imu-tryb auto sprawdza najpierw UART-SHTP (3 Mbps, surowy
    zyroskop), a gdy czujnik nie odpowiada - UART-RVC (115200)."""
    prz = Przekroj()
    tryb = ARGS.imu_tryb
    while not KONIEC.is_set():
        if tryb in ("auto", "shtp"):
            ok = _imu_shtp(port, prz, probny=(tryb == "auto"))
            if ok:
                tryb = "shtp"
                continue
            if tryb == "shtp":
                time.sleep(1)
                continue
        if not _imu_rvc(port, baud, prz) and ARGS.imu_tryb == "auto":
            tryb = "auto"                       # brak ramek RVC przez 3 s - moze czujnik jednak w SHTP


def _imu_rvc(port, baud, prz):
    """Zwraca False po 3 s bez poprawnej ramki RVC."""
    buf = bytearray()
    try:
        with serial.Serial(port, baud, timeout=0.05) as s:
            ost = time.monotonic()
            while not KONIEC.is_set():
                d = s.read(1024)
                if time.monotonic() - ost > 3.0:
                    return False
                if not d:
                    continue
                zapisz("imu", d)
                buf += d
                while len(buf) >= 19:
                    if buf[0] != 0xAA or buf[1] != 0xAA:
                        del buf[0]
                        continue
                    if sum(buf[2:18]) & 0xFF != buf[18]:
                        del buf[0]
                        continue
                    yaw, pitch, roll = struct.unpack_from("<hhh", buf, 3)
                    del buf[:19]
                    ost = time.monotonic(); STAN["imu_tryb"] = "rvc"
                    imu_probka(yaw / 100, pitch / 100, roll / 100, prz)
    except (serial.SerialException, OSError):
        time.sleep(1)
    return True


def _imu_shtp(port, prz, probny=False):
    """Zwraca False, gdy czujnik nie odpowiada w trybie SHTP (wtedy probujemy RVC)."""
    import imu_shtp as H
    st = H.Strumien(); byly = False
    try:
        with serial.Serial(port, H.BAUD, timeout=0.05) as s:
            H.wyslij_konfiguracje(s)
            ost = time.monotonic(); seq = 3; n = 0
            while not KONIEC.is_set():
                d = s.read(4096)
                teraz = time.monotonic()
                if d and byly:
                    zapisz("imu", d)
                for _, kan, tr in st.feed(d or b""):
                    if kan != 3:
                        continue
                    for rid, _, _, w in H.raporty(tr):
                        if rid != H.GRV:
                            continue
                        if not byly:
                            byly = True
                            STAN["imu_tryb"] = "shtp"
                            zapisz("imu", d)
                        ost = teraz; n += 1
                        if n % 2 == 0:            # 200 Hz -> 100 Hz dla strony i historii pionu
                            imu_probka(*H.katy(w), prz)
                if teraz - ost > 2.0:
                    if probny and not byly:
                        return False
                    H.wyslij_konfiguracje(s, seq)    # czujnik po resecie (np. chwilowy zanik zasilania)
                    seq += 3; ost = teraz
        return byly
    except (serial.SerialException, OSError):
        time.sleep(1)
        return byly


# ----------------------------------------------------------------------------- barometr BMP280
def bmp280(kal, d):
    T1, T2, T3 = struct.unpack_from("<Hhh", kal, 0)
    P = struct.unpack_from("<Hhhhhhhhh", kal, 6)
    adc_p = (d[0] << 12) | (d[1] << 4) | (d[2] >> 4)
    adc_t = (d[3] << 12) | (d[4] << 4) | (d[5] >> 4)
    v1 = (adc_t / 16384.0 - T1 / 1024.0) * T2
    v2 = (adc_t / 131072.0 - T1 / 8192.0) ** 2 * T3
    tf = v1 + v2
    v1 = tf / 2.0 - 64000.0
    v2 = v1 * v1 * P[5] / 32768.0 + v1 * P[4] * 2.0
    v2 = v2 / 4.0 + P[3] * 65536.0
    v1 = (P[2] * v1 * v1 / 524288.0 + P[1] * v1) / 524288.0
    v1 = (1.0 + v1 / 32768.0) * P[0]
    if v1 == 0:
        return tf / 5120.0, 0.0
    p = 1048576.0 - adc_p
    p = (p - v2 / 4096.0) * 6250.0 / v1
    p = p + (P[8] * p * p / 2147483648.0 + p * P[7] / 32768.0 + P[6]) / 16.0
    return tf / 5120.0, p


def bme280_wilg(hk, temp, adc_h):
    """Wilgotnosc wzgledna BME280 (wzor zmiennoprzecinkowy z karty katalogowej Boscha). hk = 0xA1 + 0xE1..0xE7."""
    H1, H2, H3 = hk[0], struct.unpack_from("<h", hk, 1)[0], hk[3]
    e4, e5, e6 = struct.unpack_from("<bBb", hk, 4)
    H4, H5, H6 = (e4 << 4) | (e5 & 0x0F), (e6 << 4) | (e5 >> 4), struct.unpack_from("<b", hk, 7)[0]
    v = temp * 5120.0 - 76800.0
    v = (adc_h - (H4 * 64.0 + H5 / 16384.0 * v)) * (H2 / 65536.0 * (1.0 + H6 / 67108864.0 * v * (1.0 + H3 / 67108864.0 * v)))
    v = v * (1.0 - H1 * v / 524288.0)
    return min(100.0, max(0.0, v))


def watek_baro(adres, bus_nr=1):
    """BMP280 albo BME280 (rozpoznawany po ID 0x58/0x60); adres 0x76, a gdy nie odpowiada - 0x77 (i odwrotnie).
    baro.bin bez zmian formatu (CAL + 24 B kalibracji, rekordy 6 B cisnienie+temperatura); wilgotnosc BME280 do klimat.bin."""
    try:
        from smbus2 import SMBus
    except ImportError:
        try:
            from smbus import SMBus
        except ImportError:
            return
    filtr, ost_kl = None, 0.0
    adresy = [adres] + [a for a in (0x76, 0x77) if a != adres]
    while not KONIEC.is_set():
        try:
            with SMBus(bus_nr) as bus:
                chip = None
                for a in adresy:
                    try:
                        chip = bus.read_byte_data(a, 0xD0)
                        adres = a
                        break
                    except OSError:
                        continue
                if chip is None:
                    raise OSError("brak barometru")
                kal = bytes(bus.read_i2c_block_data(adres, 0x88, 24))
                hk = None
                if chip == 0x60:                                     # BME280: kalibracja wilgotnosci + oversampling x1
                    hk = bytes([bus.read_byte_data(adres, 0xA1)]) + bytes(bus.read_i2c_block_data(adres, 0xE1, 7))
                    bus.write_byte_data(adres, 0xF2, 0x01)
                bus.write_byte_data(adres, 0xF5, 0x10)
                bus.write_byte_data(adres, 0xF4, 0x57)
                STAN["_baro_kal"] = b"CAL" + bytes([chip]) + kal
                STAN["baro_chip"], STAN["baro_adres"] = chip, adres
                zapisz("baro", STAN["_baro_kal"])
                time.sleep(0.5)
                while not KONIEC.is_set():
                    d8 = bytes(bus.read_i2c_block_data(adres, 0xF7, 8 if hk else 6))
                    d = d8[:6]
                    zapisz("baro", d)
                    temp, p = bmp280(kal, d)
                    if hk and time.time() - ost_kl >= 1.0:
                        rh = bme280_wilg(hk, temp, (d8[6] << 8) | d8[7])
                        STAN["bme_h"] = rh
                        zapisz("klimat", f"BME {temp:.2f} {rh:.1f}".encode())
                        ost_kl = time.time()
                    if p > 0:
                        filtr = p if filtr is None else 0.9 * filtr + 0.1 * p
                        with LOCK:
                            if STAN["p0"] is None:
                                STAN["p0"] = filtr
                            STAN["wys"] = 44330.0 * (1 - (filtr / STAN["p0"]) ** 0.1903)
                            STAN["temp"] = temp
                    time.sleep(0.1)
        except OSError:
            time.sleep(2)


# ----------------------------------------------------------------------------- SHT40 (rura uchwytu L2, programowe I2C-3)
def _crc_sht(b):
    c = 0xFF
    for x in b:
        c ^= x
        for _ in range(8):
            c = ((c << 1) ^ 0x31) & 0xFF if c & 0x80 else (c << 1) & 0xFF
    return c


def watek_sht40(bus_nr, adres=0x44):
    import fcntl
    dev = f"/dev/i2c-{bus_nr}"
    while not KONIEC.is_set():
        if not os.path.exists(dev):
            time.sleep(5)
            continue
        try:
            fd = os.open(dev, os.O_RDWR)
            try:
                fcntl.ioctl(fd, 0x0703, adres)                      # I2C_SLAVE
                while not KONIEC.is_set():
                    os.write(fd, b"\xFD")                           # pomiar, wysoka dokladnosc
                    time.sleep(0.012)
                    d = os.read(fd, 6)
                    if len(d) == 6 and _crc_sht(d[0:2]) == d[2] and _crc_sht(d[3:5]) == d[5]:
                        t = -45.0 + 175.0 * ((d[0] << 8) | d[1]) / 65535.0
                        rh = min(100.0, max(0.0, -6.0 + 125.0 * ((d[3] << 8) | d[4]) / 65535.0))
                        STAN["sht"], STAN["sht_t"] = (round(t, 2), round(rh, 1)), time.time()
                        zapisz("klimat", f"SHT {t:.2f} {rh:.1f}".encode())
                    time.sleep(1.0)
            finally:
                os.close(fd)
        except OSError:
            time.sleep(3)


# ----------------------------------------------------------------------------- GPS (NMEA) + PPS
def _nmea_ok(z):
    if b"*" not in z:
        return False
    tresc, _, cs = z[1:].partition(b"*")
    x = 0
    for c in tresc:
        x ^= c
    try:
        return x == int(cs[:2], 16)
    except ValueError:
        return False


def _wsp(v, h):
    try:
        st = int(float(v) / 100)
        w = st + (float(v) - st * 100) / 60.0
        return -w if h in ("S", "W") else w
    except ValueError:
        return None


def watek_gps(port, baud):
    try:
        import serial
    except ImportError:
        return
    while not KONIEC.is_set():
        if not os.path.exists(port):
            time.sleep(5)
            continue
        try:
            with serial.Serial(port, baud, timeout=1) as s:
                while not KONIEC.is_set():
                    z = s.readline()
                    if not z:
                        continue
                    t = czas_ns()
                    z = z.strip()
                    if not z.startswith(b"$") or len(z) > 120:
                        continue
                    zapisz("gps", z, t)
                    if z[3:6] == b"GGA" and _nmea_ok(z):
                        f = z.split(b"*")[0].decode("ascii", "replace").split(",")
                        if len(f) >= 10:
                            g = {"fix": int(f[6] or 0), "sats": int(f[7] or 0), "t": time.time()}
                            try:
                                g["hdop"] = float(f[8])
                            except ValueError:
                                pass
                            if g["fix"]:
                                g["lat"], g["lon"] = _wsp(f[2], f[3]), _wsp(f[4], f[5])
                                try:
                                    g["alt"] = float(f[9])
                                except ValueError:
                                    pass
                            STAN["gps"] = g
        except (OSError, serial.SerialException):
            time.sleep(3)


def watek_pps(dev="/dev/pps0"):
    """Czas impulsow PPS z jadra (ioctl PPS_FETCH, czekanie do 2 s); rekord gps.bin: b"PPS <nr> <sek> <nsek>"."""
    import fcntl
    PPS_FETCH = 0xC00870A4 if struct.calcsize("P") == 8 else 0xC00470A4
    while not KONIEC.is_set():
        if not os.path.exists(dev):
            time.sleep(5)
            continue
        try:
            fd = os.open(dev, os.O_RDWR)
            try:
                while not KONIEC.is_set():
                    buf = bytearray(64)
                    struct.pack_into("<qiI", buf, 48, 2, 0, 0)       # timeout 2 s
                    try:
                        fcntl.ioctl(fd, PPS_FETCH, buf, True)
                    except OSError as e:
                        if e.errno in (110, 4):                      # ETIMEDOUT / EINTR - brak impulsu (GPS bez fixa)
                            continue
                        raise
                    nr, = struct.unpack_from("<I", buf, 0)
                    sek, nsek = struct.unpack_from("<qi", buf, 8)
                    if nr != STAN["pps_n"]:
                        STAN["pps_n"], STAN["pps_t"] = nr, time.time()
                        zapisz("gps", f"PPS {nr} {sek} {nsek}".encode())
            finally:
                os.close(fd)
        except OSError:
            time.sleep(10)


# ----------------------------------------------------------------------------- sterowanie nagrywaniem
def czysc(t, n=200):
    return str(t).replace(";", ",").replace("\n", " ").replace("\r", " ").replace("\t", " ").strip()[:n]


def ustawienia(nowe=None):
    """Zapamietuje ostatni budynek i kondygnacje miedzy uruchomieniami."""
    p = os.path.join(ARGS.katalog, ".ustawienia")
    try:
        with open(p, encoding="utf-8") as f:
            u = json.load(f)
    except (OSError, ValueError):
        u = {}
    if nowe:
        u.update(nowe)
        with open(p, "w", encoding="utf-8") as f:
            json.dump(u, f, ensure_ascii=False)
    return u


def start(budynek, kondygnacja):
    budynek, kondygnacja = czysc(budynek, 40), czysc(kondygnacja, 30)
    nazwa = "_".join(x for x in (budynek, kondygnacja) if x) or "sesja"
    nazwa = nazwa.translate(str.maketrans("ąćęłńóśźżĄĆĘŁŃÓŚŹŻ", "acelnoszzACELNOSZZ"))
    nazwa = "".join(ch if (ch.isascii() and ch.isalnum()) or ch in "-_+" else "_" for ch in nazwa)[:60]
    ustawienia({"budynek": budynek, "kondygnacja": kondygnacja})
    with LOCK:
        if STAN["nagrywa"]:
            return False
        kat = os.path.join(ARGS.katalog, datetime.now().strftime("%Y%m%d_%H%M%S_") + nazwa)
        os.makedirs(kat, exist_ok=True)
        with open(os.path.join(kat, "info.txt"), "w") as f:
            f.write(f"nazwa={nazwa}\nbudynek={budynek}\nkondygnacja={kondygnacja}\nstart={datetime.now().isoformat()}\n"
                    f"imu={ARGS.imu}@{ARGS.imu_baud}\n"
                    f"baro=0x{STAN.get('baro_adres', ARGS.baro_adres):02x}\nbaro_chip=0x{STAN['baro_chip']:02x}\n"
                    f"gps={'' if ARGS.bez_gps else ARGS.gps + '@' + str(ARGS.gps_baud)}\nsht40={'' if ARGS.bez_sht else 'i2c-' + str(ARGS.sht_bus) + '@0x44'}\n"
                    f"imu_pitch0={STAN['pion0'][0]:.2f}\nimu_roll0={STAN['pion0'][1]:.2f}\n"
                    f"imu_tryb={STAN.get('imu_tryb', '')}\n"
                    + (f"kamera={ARGS.kamera_rozm}@{ARGS.kamera_fps}fps,ostrosc={ARGS.kamera_ostrosc}dpt,{STAN.get('kam_tryb', '')}\n" if ARGS.kamera != "nie" and STAN["kam_ost"] > 0 else "")
                    + (livox_opis() if livox_aktywny() or ARGS.livox == "tak" else ""))
        lvx = livox_aktywny() or ARGS.livox == "tak"
        kam = ARGS.kamera != "nie" and time.time() - STAN["kam_ost"] < 5
        for s in ("imu", "baro", "gps", "klimat") + (("livox",) if lvx else ()) + (("kamera",) if kam else ()):
            PLIKI[s] = open(os.path.join(kat, s + ".bin"), "ab")
            STAN["bajty"][s] = 0
        STAN["bajty"]["kamera"] = 0; STAN["kam_n"] = 0
        kal = STAN.get("_baro_kal")
        if kal:
            PLIKI["baro"].write(struct.pack("<QH", czas_ns(), len(kal)) + kal)
        SESJE_ZEGAR.append({"kat": kat, "t0": time.monotonic(), "t1": None, "ofs": time.time() - time.monotonic()})
        STAN.update(nagrywa=True, nazwa=nazwa, katalog=kat, t_start=time.monotonic(), znaczniki=0, max_przechyl=0.0, pom=[], grz=[], okn=[], foto=0, prz_nr=0, prz_wynik="", prz_faza=0,
                    budynek=budynek, kondygnacja=kondygnacja)
    return True


# Data nagrania przy zlym zegarze (18.12.2026). Malina nie ma RTC: bez internetu wstaje z czasem ostatniego wylaczenia
# (nagranie z 18.12 15:29 dostalo date 17.12 18:54). Gdy zegar skoczy po polaczeniu z siecia, do info.txt sesji z tego
# uruchomienia dopisywany jest poprawny start= (wszyscy czytaja ostatni wpis). Tylko dopisywanie - wysylka na serwer dosyla
# koncowke pliku. Nazwa katalogu i czasy w plikach .bin zostaja (sa spojne wewnatrz sesji, a nazwa jest kluczem wysylki).
SESJE_ZEGAR = []               # {"kat", "t0": monotonic startu, "t1": monotonic konca albo None, "ofs": zegar - monotonic}
SKOK_ZEGARA_S = 30.0


def dopisz_czas(kat, start_s, koniec_s=None):
    iso = lambda t: datetime.fromtimestamp(t).isoformat(timespec="seconds")
    with open(os.path.join(kat, "info.txt"), "a") as f:
        f.write(f"start={iso(start_s)}\n" + (f"koniec={iso(koniec_s)}\n" if koniec_s else "") + "zegar_poprawiony=1\n")


def popraw_po_skoku():
    """Wolac z LOCK. Poprawia sesje zaczete przed ustawieniem zegara."""
    ofs = time.time() - time.monotonic()
    for s in SESJE_ZEGAR:
        if abs(ofs - s["ofs"]) > SKOK_ZEGARA_S:
            s["ofs"] = ofs
            if os.path.isdir(s["kat"]):
                dopisz_czas(s["kat"], s["t0"] + ofs, s["t1"] + ofs if s["t1"] else None)


def popraw_stare_sesje():
    """Przy starcie programu: sesje, w ktorych koniec - start jest dluzszy od zapisu czujnikow o ponad 10 min
    (zegar skoczyl w trakcie nagrania) dostaja start = koniec - czas zapisu."""
    for n in os.listdir(ARGS.katalog):
        kat = sesja_sciezka(n)
        inf = info_sesji(kat) if kat else {}
        if "zegar_poprawiony" in inf or "start" not in inf or "koniec" not in inf:
            continue
        try:
            t0, t1 = (datetime.fromisoformat(inf[k]).timestamp() for k in ("start", "koniec"))
            if t1 - t0 < 600:
                continue
            zapis = 0.0
            for p in ("baro.bin", "gps.bin", "klimat.bin"):
                try:
                    with open(os.path.join(kat, p), "rb") as f:
                        d = f.read()
                except OSError:
                    continue
                o, a, b = 0, None, None
                while o + 10 <= len(d):
                    t, dl = struct.unpack_from("<QH", d, o)
                    a, b, o = t if a is None else a, t, o + 10 + dl
                if a is not None:
                    zapis = max(zapis, (b - a) / 1e9)
            if zapis > 5 and t1 - t0 - zapis > 600:
                dopisz_czas(kat, t1 - zapis)
                print(f"zegar: poprawiona data sesji {n}")
        except (ValueError, OSError) as e:
            print(f"zegar: {n}: {e}")


def watek_zegar():
    popraw_stare_sesje()
    while not KONIEC.wait(2):
        with LOCK:
            try:
                popraw_po_skoku()
            except OSError as e:
                print(f"zegar: {e}")


def stop():
    with LOCK:
        if not STAN["nagrywa"]:
            return False
        for s in SESJE_ZEGAR:
            if s["kat"] == STAN["katalog"]:
                s["t1"] = time.monotonic()
        for s in list(PLIKI):
            PLIKI.pop(s).close()
        STAN["nagrywa"] = False
        STAN["pauza"] = False
        with open(os.path.join(STAN["katalog"], "info.txt"), "a") as f:
            f.write(f"koniec={datetime.now().isoformat()}\n" +
                    "".join(f"{k}_bajty={v}\n" for k, v in STAN["bajty"].items()) +
                    f"max_przechyl={STAN['max_przechyl']:.1f}\n" +
                    (f"l2_tryb={l2_tryb_zapisany()}\nl2_zgubione_pakiety={STAN.get('l2_zgubione')}\nl2_przerwy_s={STAN.get('l2_przerwy') or []}\n"
                     if False else "") +
                    (f"livox_zgubione_pakiety={STAN.get('l2_zgubione')}\nlivox_przerwy_s={STAN.get('l2_przerwy') or []}\n"
                     if livox_aktywny() else ""))
    return True


def znacznik(opis, licz=True):
    with LOCK:
        if not STAN["nagrywa"]:
            return False
        with open(os.path.join(STAN["katalog"], "znaczniki.txt"), "a") as f:
            f.write(f"{czas_ns()}\t{opis}\t{STAN['wys'] if STAN['wys'] is not None else ''}\n")
        if licz:
            STAN["znaczniki"] += 1
    return True


# ----------------------------------------------------------------------------- przyciski na puszce (4.12.2026)
def watek_przyciski(pin_start, pin_stop, stop_s):
    """Dwa przyciski zwierne do GND (wewnetrzny pull-up): START od razu, STOP po przytrzymaniu stop_s sekund
    (zeby przypadkowe tracenie nie przerwalo nagrania). Budynek/kondygnacja = ostatnio uzyte."""
    try:
        from gpiozero import Button
    except Exception as e:
        print(f"przyciski: brak gpiozero ({e}) - sudo apt install python3-gpiozero")
        return
    try:
        b1 = Button(pin_start, pull_up=True, bounce_time=0.05)
        b2 = Button(pin_stop, pull_up=True, bounce_time=0.05, hold_time=max(0.05, stop_s))
    except Exception as e:
        print(f"przyciski: GPIO{pin_start}/GPIO{pin_stop} niedostepne ({e})")
        return

    def wl():
        u = ustawienia()
        if start(u.get("budynek", ""), u.get("kondygnacja", "")):
            print("przyciski: START")

    def wyl():
        if stop():
            print("przyciski: STOP")

    b1.when_pressed = wl
    b2.when_held = wyl
    print(f"przyciski: START = GPIO{pin_start}, STOP = GPIO{pin_stop} (przytrzymaj {stop_s:g} s)")
    KONIEC.wait()


# ----------------------------------------------------------------------------- diody na puszce (11.12.2026)
def watek_diody(pin_z, pin_c):
    """Sygnalizacja dwiema diodami (16.12.2026, uklad uzgodniony z Piotrem):
    czerwona ciagle         = gotowy, nie nagrywa
    zielona wolno miga      = nagrywa, wszystko OK (1 s / 1 s)
    zielona szybko miga     = nagrywa, ale brak danych z Livoxa > 2 s
    obie ciagle             = start programu, czekanie na Livoxa (jeszcze nie nagrywac)
    na przemian             = BLAD: Livox nie odpowiada (> 40 s od startu albo zniknal), karta < 2 GB wolnego
    obie razem wolno migaja = OSTRZEZENIE (tylko poza nagrywaniem): nie odpowiada GPS / SHT40 / barometr / kamera
    czerwona 3 migniecia    = wlasnie zatrzymano.
    Po starcie programu obie mrugaja raz (test diod)."""
    try:
        from gpiozero import LED
        z, c = LED(pin_z), LED(pin_c)
    except Exception as e:
        print(f"diody: GPIO{pin_z}/GPIO{pin_c} niedostepne ({e})")
        return
    z.on(); c.on(); time.sleep(0.6); z.off(); c.off(); time.sleep(0.3)
    print(f"diody: zielona = GPIO{pin_z}, czerwona = GPIO{pin_c}")
    t0, bylo, livox_byl, wolne, t_dysk = time.time(), False, False, 1e12, 0.0

    def ostrzezenia(teraz):
        if teraz - t0 < 20:                                # czujniki maja chwile na rozruch
            return False
        o = STAN["ost"]
        if not ARGS.bez_gps and teraz - o["gps"] > 5:
            return True
        if not ARGS.bez_sht and teraz - STAN["sht_t"] > 10:
            return True
        if not ARGS.bez_baro and teraz - o["baro"] > 5:
            return True
        kam_wl = ARGS.kamera == "tak" or (ARGS.kamera == "auto" and (STAN["kam_ost"] > 0 or STAN["kam_blad"] not in ("", "brak python3-picamera2")))
        return kam_wl and teraz - STAN["kam_ost"] > 5

    while not KONIEC.is_set():
        teraz = time.time()
        if teraz - t_dysk > 10:
            try:
                wolne = shutil.disk_usage(ARGS.katalog).free
            except OSError:
                pass
            t_dysk = teraz
        nagr = STAN["nagrywa"]
        if bylo and not nagr:                              # przejscie nagrywanie -> stop: 3 migniecia czerwonej
            z.off()
            for _ in range(3):
                c.on(); time.sleep(0.12); c.off(); time.sleep(0.12)
        bylo = nagr
        livox_ok = ARGS.livox == "nie" or livox_aktywny()
        livox_byl = livox_byl or livox_ok
        wolno = int(teraz) % 2 == 0                        # 0,5 Hz
        blad = wolne < 2e9 or (not livox_ok and (livox_byl or teraz - t0 > 40))
        if blad:                                           # na przemian
            z.value, c.value = wolno, not wolno
        elif nagr:
            c.off()
            if teraz - STAN["l2_chm_t"] < 2.0:
                z.value = wolno
            else:
                z.toggle()
        elif not livox_ok:                                 # start: czekamy na Livoxa
            z.on(); c.on()
        elif ostrzezenia(teraz):
            z.value = c.value = wolno
        else:
            z.off(); c.on()
        time.sleep(0.15)
    z.off(); c.off()


KOL_POM = ("czas_ns;godzina;pomieszczenie;rodzaj_oprawy;punktow_w_oprawie;liczba_opraw;punktow_razem;uwagi;"
           "wysokosc_wzgl_m;budynek;kondygnacja;moc_punktu_W;moc_razem_W;wpis")
ZN_SYSTEMOWE = ("AUTO_", "PRZEKROJ_", "PAUZA_", "KONDYGNACJA ", "FOTO ", "LIDAR_POZIOMY ", "POM ", "GRZ ", "OKN ", "EDYCJA ", "USUNIETO ")
KOL_OKN = "czas_ns;godzina;pomieszczenie;typ;rodzaj;szer_cm;wys_cm;rama;szyby;sztuk;uwagi;wysokosc_wzgl_m;budynek;kondygnacja;wpis"
KOL_GRZ = "czas_ns;godzina;pomieszczenie;rodzaj;sztuk;zeberek;szerokosc_cm;dlugosc_cm;uwagi;wysokosc_wzgl_m;budynek;kondygnacja;wpis"


def _liczba(t):
    try:
        return float(str(t or 0).replace(",", "."))
    except ValueError:
        return 0.0


def wiersze_pom(kat):
    """Aktualny stan pomieszczen sesji. Plik jest tylko dopisywany: poprawka to nowy wiersz z tym samym czas_ns
    (wygrywa ostatni), usuniecie to wiersz z wpis=usuniety. Dzieki temu kopia na serwer zawsze sie zgadza."""
    try:
        with open(os.path.join(kat, "pomieszczenia.csv"), encoding="utf-8-sig") as f:
            linie = f.read().splitlines()[1:]
    except OSError:
        return []
    stan = {}
    for w in linie:
        k = (w.split(";") + [""] * 14)[:14]
        if not k[0].isdigit():
            continue
        if k[13] == "usuniety":
            stan.pop(k[0], None)
            continue
        poprz = stan.pop(k[0], None) if k[13] == "poprawka" and k[0] in stan else None
        rek = {"id": k[0], "godz": k[1], "nr": k[2], "typ": k[3], "punktow": int(_liczba(k[4])), "opraw": int(_liczba(k[5])),
               "uwagi": k[7], "wys": k[8], "bud": k[9], "kond": k[10], "moc": _liczba(k[11]), "moc_razem": _liczba(k[12])}
        if poprz is not None:                       # poprawka zostaje na miejscu pierwotnego wpisu
            stan = {**{a: b for a, b in stan.items() if int(a) < int(k[0])}, k[0]: rek,
                    **{a: b for a, b in stan.items() if int(a) > int(k[0])}}
        else:
            stan[k[0]] = rek
    return list(stan.values())


def wiersze_grz(kat):
    """Aktualny stan grzejnikow sesji (plik tylko dopisywany, zasady jak w wiersze_pom)."""
    try:
        with open(os.path.join(kat, "grzejniki.csv"), encoding="utf-8-sig") as f:
            linie = f.read().splitlines()[1:]
    except OSError:
        return []
    stan = {}
    for w in linie:
        k = (w.split(";") + [""] * 13)[:13]
        if not k[0].isdigit():
            continue
        if k[12] == "usuniety":
            stan.pop(k[0], None)
            continue
        stan[k[0]] = {"id": k[0], "godz": k[1], "nr": k[2], "rodzaj": k[3], "sztuk": int(_liczba(k[4])), "zeberek": int(_liczba(k[5])),
                      "szer": _liczba(k[6]), "dl": _liczba(k[7]), "uwagi": k[8], "wys": k[9], "bud": k[10], "kond": k[11]}
    return sorted(stan.values(), key=lambda x: int(x["id"]))


def grzejnik(nr, rodzaj, sztuk, zeberek, szer, dl, uwagi, n=None, idg=None, usun=False):
    """Dopisuje wiersz do grzejniki.csv. Z n i idg: poprawka albo usuniecie wpisu."""
    try:
        sztuk, zeberek = int(sztuk or 0), int(zeberek or 0)
        szer, dl = float(str(szer or 0).replace(",", ".")), float(str(dl or 0).replace(",", "."))
    except ValueError:
        return "Sztuki, żeberka i wymiary muszą być liczbami"
    if min(sztuk, zeberek, szer, dl) < 0:
        return "Liczby nie mogą być ujemne"
    if not usun and sztuk <= 0:
        return "Podaj liczbę sztuk"
    lw = lambda x: (f"{x:.1f}".rstrip("0").rstrip(".").replace(".", ",")) if x else ""
    with LOCK:
        if idg:
            kat = sesja_sciezka(n)
            stary = next((x for x in wiersze_grz(kat) if x["id"] == idg), None) if kat else None
            if not stary:
                return "Nie ma takiego wpisu"
            czas, godz, wys, bud, kond, wpis = idg, stary["godz"], stary["wys"], stary["bud"], stary["kond"], "usuniety" if usun else "poprawka"
            if usun:
                nr, rodzaj, uwagi = stary["nr"], stary["rodzaj"], stary["uwagi"]
        else:
            if not STAN["nagrywa"]:
                return "Zapis grzejników działa tylko podczas nagrywania"
            kat, czas, godz, wpis = STAN["katalog"], str(czas_ns()), datetime.now().strftime("%H:%M:%S"), ""
            if not czysc(nr):
                nr = f"bez nazwy {len(wiersze_grz(kat)) + 1}"
            wys = "" if STAN["wys"] is None else f"{STAN['wys']:.1f}".replace(".", ",")
            bud, kond = STAN["budynek"], STAN["kondygnacja"]
        sciezka = os.path.join(kat, "grzejniki.csv")
        nowy = not os.path.exists(sciezka)
        with open(sciezka, "a", encoding="utf-8-sig" if nowy else "utf-8") as f:
            if nowy:
                f.write(KOL_GRZ + "\n")
            f.write(f"{czas};{godz};{czysc(nr)};{czysc(rodzaj)};{sztuk or ''};{zeberek or ''};{lw(szer)};{lw(dl)};{czysc(uwagi)};{wys};"
                    f"{bud};{kond};{wpis}\n")
        if STAN["nagrywa"] and os.path.abspath(kat) == os.path.abspath(STAN["katalog"]):
            STAN["grz"] = wiersze_grz(kat)
    if not idg:
        znacznik(f"GRZ {czysc(nr)}", licz=True)
    return None


def wiersze_okn(kat):
    """Aktualny stan stolarki sesji (okna i drzwi zewnetrzne); plik tylko dopisywany."""
    try:
        with open(os.path.join(kat, "okna.csv"), encoding="utf-8-sig") as f:
            linie = f.read().splitlines()[1:]
    except OSError:
        return []
    stan = {}
    for w in linie:
        k = (w.split(";") + [""] * 15)[:15]
        if not k[0].isdigit():
            continue
        if k[14] == "usuniety":
            stan.pop(k[0], None)
            continue
        stan[k[0]] = {"id": k[0], "godz": k[1], "nr": k[2], "typ": k[3], "rodzaj": k[4], "szer": _liczba(k[5]), "wys_cm": _liczba(k[6]),
                      "rama": k[7], "szyby": k[8], "sztuk": int(_liczba(k[9])), "uwagi": k[10], "wys": k[11], "bud": k[12], "kond": k[13]}
    return sorted(stan.values(), key=lambda x: int(x["id"]))


def typy_okien(budynek):
    """Typy stolarki uzyte dotad w budynku (we wszystkich jego nagraniach): litera -> cechy i liczba sztuk."""
    typy = {}
    for n in sorted(os.listdir(ARGS.katalog)):
        p = sesja_sciezka(n)
        if not p or info_sesji(p).get("budynek", "") != budynek:
            continue
        for o in wiersze_okn(p):
            t = typy.setdefault(o["typ"], {"typ": o["typ"], "rodzaj": o["rodzaj"], "szer": o["szer"], "wys_cm": o["wys_cm"],
                                           "rama": o["rama"], "szyby": o["szyby"], "sztuk": 0})
            t["sztuk"] += o["sztuk"]
    return sorted(typy.values(), key=lambda t: (len(t["typ"]), t["typ"]))


def _litera(i):
    return (chr(65 + i // 26 - 1) if i >= 26 else "") + chr(65 + i % 26)


def okno(nr, rodzaj, szer, wys_cm, rama, szyby, sztuk, uwagi, n=None, ido=None, usun=False):
    """Dopisuje wiersz do okna.csv. Litera typu nadawana jest sama: te same cechy = ten sam typ w calym budynku."""
    try:
        sztuk = int(sztuk or 0)
        szer, wys_cm = float(str(szer or 0).replace(",", ".")), float(str(wys_cm or 0).replace(",", "."))
    except ValueError:
        return "Sztuki i wymiary muszą być liczbami"
    if min(sztuk, szer, wys_cm) < 0:
        return "Liczby nie mogą być ujemne"
    if not usun and sztuk <= 0:
        return "Podaj liczbę sztuk"
    if not usun and (szer <= 0 or wys_cm <= 0):
        return "Podaj szerokość i wysokość w cm"
    lw = lambda x: (f"{x:.1f}".rstrip("0").rstrip(".").replace(".", ",")) if x else ""
    rodzaj, rama, szyby = czysc(rodzaj, 30), czysc(rama, 30), czysc(szyby, 10)
    if ido:
        kat = sesja_sciezka(n)
        stary = next((x for x in wiersze_okn(kat) if x["id"] == ido), None) if kat else None
        if not stary:
            return "Nie ma takiego wpisu"
        bud = stary["bud"]
    else:
        if not STAN["nagrywa"]:
            return "Zapis stolarki działa tylko podczas nagrywania"
        kat, stary, bud = STAN["katalog"], None, STAN["budynek"]
    typy = typy_okien(bud)
    if usun:
        typ = stary["typ"]
    else:
        pas = next((t for t in typy if (t["rodzaj"], t["szer"], t["wys_cm"], t["rama"], t["szyby"]) == (rodzaj, szer, wys_cm, rama, szyby)), None)
        uzyte = {t["typ"] for t in typy}
        typ = pas["typ"] if pas else next(_litera(i) for i in range(700) if _litera(i) not in uzyte)
    with LOCK:
        if ido:
            czas, godz, wys, kond, wpis = ido, stary["godz"], stary["wys"], stary["kond"], "usuniety" if usun else "poprawka"
            if usun:
                nr, uwagi = stary["nr"], stary["uwagi"]
        else:
            czas, godz, wpis = str(czas_ns()), datetime.now().strftime("%H:%M:%S"), ""
            if not czysc(nr):
                nr = f"bez nazwy {len(wiersze_okn(kat)) + 1}"
            wys = "" if STAN["wys"] is None else f"{STAN['wys']:.1f}".replace(".", ",")
            kond = STAN["kondygnacja"]
        sciezka = os.path.join(kat, "okna.csv")
        nowy = not os.path.exists(sciezka)
        with open(sciezka, "a", encoding="utf-8-sig" if nowy else "utf-8") as f:
            if nowy:
                f.write(KOL_OKN + "\n")
            f.write(f"{czas};{godz};{czysc(nr)};{typ};{rodzaj};{lw(szer)};{lw(wys_cm)};{rama};{szyby};{sztuk or ''};{czysc(uwagi)};{wys};"
                    f"{bud};{kond};{wpis}\n")
        if STAN["nagrywa"] and os.path.abspath(kat) == os.path.abspath(STAN["katalog"]):
            STAN["okn"] = wiersze_okn(kat)
    if not ido:
        znacznik(f"OKN {czysc(nr)} typ {typ}", licz=True)
    return None


def znaczniki_stan(kat):
    """Aktualny stan znacznikow: uwzglednia dopisane wiersze 'EDYCJA <id> <tekst>' i 'USUNIETO <id>'."""
    try:
        with open(os.path.join(kat, "znaczniki.txt"), encoding="utf-8") as f:
            linie = f.read().splitlines()
    except OSError:
        return []
    stan = {}
    for w in linie:
        cz = w.split("\t")
        if len(cz) < 2 or not cz[0].isdigit():
            continue
        opis = cz[1]
        if opis.startswith("EDYCJA "):
            _, idz, *reszta = opis.split(" ", 2)
            if idz in stan:
                stan[idz]["opis"] = reszta[0] if reszta else ""
        elif opis.startswith("USUNIETO "):
            stan.pop(opis.split(" ", 1)[1].strip(), None)
        else:
            stan[cz[0]] = {"id": cz[0], "godz": datetime.fromtimestamp(int(cz[0]) / 1e9).strftime("%H:%M:%S"),
                           "opis": opis, "sys": opis.startswith(ZN_SYSTEMOWE)}
    return list(stan.values())


def _dopisz_znacznik(kat, opis):
    with open(os.path.join(kat, "znaczniki.txt"), "a", encoding="utf-8") as f:
        f.write(f"{czas_ns()}\t{opis}\t\n")


def znacznik_zmien(n, idz, opis=None):
    """opis=None usuwa znacznik, inaczej zmienia jego tresc. Dotyczy tylko znacznikow wpisanych recznie."""
    kat = sesja_sciezka(n)
    if not kat:
        return "Nie ma takiej sesji"
    with LOCK:
        z = next((x for x in znaczniki_stan(kat) if x["id"] == idz), None)
        if not z:
            return "Nie ma takiego znacznika"
        if z["sys"]:
            return "Znaczników systemowych nie można zmieniać"
        _dopisz_znacznik(kat, f"USUNIETO {idz}" if opis is None else f"EDYCJA {idz} {czysc(opis, 500)}")
    return None


def pomieszczenie(nr, typ, punktow, opraw, uwagi, moc="", n=None, idp=None, usun=False):
    """Dopisuje wiersz do pomieszczenia.csv (inwentaryzacja oswietlenia). Z n i idp: poprawka albo usuniecie wpisu."""
    try:
        opraw = int(opraw or 0)
        punktow = int(punktow or 0)
        moc = float(str(moc or 0).replace(",", "."))
    except ValueError:
        return "Liczba opraw, liczba punktów i moc muszą być liczbami"
    if moc < 0 or opraw < 0 or punktow < 0:
        return "Liczby nie mogą być ujemne"
    if opraw == 0:
        typ, punktow, moc = "", 0, 0.0            # pomieszczenie bez opraw: sama nazwa i uwagi
    moc_razem = moc * max(punktow, 1) * opraw
    lw = lambda x: (f"{x:.1f}".rstrip("0").rstrip(".").replace(".", ",")) if x else ""
    with LOCK:
        if idp:
            kat = sesja_sciezka(n)
            stary = next((x for x in wiersze_pom(kat) if x["id"] == idp), None) if kat else None
            if not stary:
                return "Nie ma takiego wpisu"
            czas, godz, wys, bud, kond = idp, stary["godz"], stary["wys"], stary["bud"], stary["kond"]
            wpis = "usuniety" if usun else "poprawka"
            if usun:
                nr, typ, uwagi, punktow, opraw, moc, moc_razem = stary["nr"], stary["typ"], stary["uwagi"], 0, 0, 0, 0
        else:
            if not STAN["nagrywa"]:
                return "Zapis pomieszczeń działa tylko podczas nagrywania"
            kat, czas, godz, wpis = STAN["katalog"], str(czas_ns()), datetime.now().strftime("%H:%M:%S"), ""
            if not czysc(nr):                     # bez nazwy: miejsce i tak wyznacza znacznik czasu w nagraniu
                nr = f"bez nazwy {len(wiersze_pom(kat)) + 1}"
            wys = "" if STAN["wys"] is None else f"{STAN['wys']:.1f}".replace(".", ",")
            bud, kond = STAN["budynek"], STAN["kondygnacja"]
        sciezka = os.path.join(kat, "pomieszczenia.csv")
        nowy = not os.path.exists(sciezka)
        with open(sciezka, "a", encoding="utf-8-sig" if nowy else "utf-8") as f:
            if nowy:
                f.write(KOL_POM + "\n")
            f.write(f"{czas};{godz};{czysc(nr)};{czysc(typ)};{punktow or ''};{opraw};{punktow * opraw or ''};{czysc(uwagi)};{wys};"
                    f"{bud};{kond};{lw(moc)};{lw(moc_razem)};{wpis}\n")
        if STAN["nagrywa"] and os.path.abspath(kat) == os.path.abspath(STAN["katalog"]):
            STAN["pom"] = wiersze_pom(kat)
    if not idp:
        znacznik(f"POM {czysc(nr)}", licz=True)
    return None


def zmien_kondygnacje(k):
    k = czysc(k, 30)
    with LOCK:
        if not STAN["nagrywa"]:
            STAN["kondygnacja"] = k
            return True
        STAN["kondygnacja"] = k
    ustawienia({"kondygnacja": k})
    return znacznik(f"KONDYGNACJA {k}", licz=False)


def sesja_sciezka(n):
    """Zwraca sciezke katalogu sesji albo None (ochrona przed wyjsciem poza katalog nagran)."""
    if not n or n.startswith(".") or "/" in n or "\\" in n:
        return None
    p = os.path.join(ARGS.katalog, n)
    return p if os.path.isdir(p) else None


def info_sesji(p):
    d = {}
    try:
        with open(os.path.join(p, "info.txt"), encoding="utf-8") as f:
            for w in f:
                if "=" in w:
                    k, v = w.rstrip("\n").split("=", 1)
                    d[k] = v
    except OSError:
        pass
    return d


# ----------------------------------------------------------------------------- kopia na serwer (sync_http.py)
TRYBY_WYSYLKI = {"auto": "automatycznie zawsze", "dom": "automatycznie tylko w sieci domowej", "reczny": "tylko ręcznie (przyciskiem)"}
_SIEC = {"t": 0.0, "ssid": ""}


def biezaca_siec():
    """SSID Wi-Fi maliny (pamietane 15 s - strona pyta o stan dwa razy na sekunde)."""
    if time.time() - _SIEC["t"] > 15:
        try:
            import sync_http
            _SIEC["ssid"] = sync_http.biezaca_siec()
        except Exception:
            _SIEC["ssid"] = ""
        _SIEC["t"] = time.time()
    return _SIEC["ssid"]


def sync_plik(nazwa, dom):
    try:
        with open(os.path.join(ARGS.katalog, nazwa), encoding="utf-8") as f:
            return json.load(f)
    except (OSError, ValueError):
        return dom


def stan_wysylki():
    u = ustawienia()
    tryb = u.get("wysylka_tryb") or "auto"
    log = ""
    try:
        with open(os.path.join(ARGS.katalog, ".sync_log"), encoding="utf-8", errors="replace") as f:
            log = f.read().strip().splitlines()[-1][:200]
    except (OSError, IndexError):
        pass
    return {"tryb": tryb, "opis": TRYBY_WYSYLKI.get(tryb, tryb), "dom": u.get("wysylka_dom", ""), "siec": biezaca_siec(),
            "kolejka": len(sync_plik(".sync_kolejka", [])), "skonf": os.path.exists(os.path.join(os.path.dirname(os.path.abspath(__file__)), "sync.conf")),
            "log": log}


def kopia_sesji(n, p, kolejka, stan):
    """Ile tej sesji jest na serwerze: ok / czesc / kolejka / brak (wg ostatniego przebiegu sync_http.py)."""
    lok = sum(os.path.getsize(os.path.join(p, x)) for x in os.listdir(p)
              if re.fullmatch(r"[a-z0-9_]{1,40}\.(csv|txt|bin|jpg)", x) and os.path.isfile(os.path.join(p, x)))
    st = stan.get(n) or {}
    zd = min(st.get("zdalnie", 0), lok)
    if st.get("pelna") and st.get("lokalnie") == lok:
        k = "ok"
    elif n in kolejka:
        k = "kolejka"
    elif zd > 0:
        k = "czesc"
    else:
        k = "brak"
    return {"k": k, "proc": min(99, int(100 * zd / lok)) if lok and k != "ok" else 100, "czas": st.get("czas", 0)}


def wyslij_w_tle(arg=None):
    sk = os.path.join(os.path.dirname(os.path.abspath(__file__)), "sync.sh")
    subprocess.Popen(["bash", sk] + (arg or []), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)


def do_kolejki(nazwy):
    """Dopisuje sesje do kolejki wysylki (plik czyta sync_http.py; wysylka trwa w tle do skutku)."""
    kol = sync_plik(".sync_kolejka", [])
    for n in nazwy:
        if sesja_sciezka(n) and n not in kol:
            kol.append(n)
    p = os.path.join(ARGS.katalog, ".sync_kolejka")
    with open(p + ".tmp", "w", encoding="utf-8") as f:
        json.dump(kol, f, ensure_ascii=False)
    os.replace(p + ".tmp", p)
    return len(kol)


def data_sesji(n, inf):
    """Data z ostatniego start= w info.txt (nazwa katalogu moze miec zla date, gdy zegar nie byl ustawiony)."""
    try:
        return datetime.fromisoformat(inf["start"]).strftime("%d.%m.%Y %H:%M")
    except (KeyError, ValueError):
        return n[6:8] + "." + n[4:6] + "." + n[:4] + " " + n[9:11] + ":" + n[11:13] if n[:8].isdigit() else ""


def lista_sesji():
    wyn = []
    kolejka, stan_k = sync_plik(".sync_kolejka", []), sync_plik(".sync_stan.json", {})
    for n in sorted(os.listdir(ARGS.katalog), reverse=True):
        p = sesja_sciezka(n)
        if not p:
            continue
        inf, pom, grz = info_sesji(p), wiersze_pom(p), wiersze_grz(p)
        wyn.append({"n": n, "mb": round(sum(os.path.getsize(os.path.join(p, x)) for x in os.listdir(p)) / 1e6, 1),
                    "bud": inf.get("budynek", ""), "kond": inf.get("kondygnacja", ""),
                    "data": data_sesji(n, inf),
                    "zn": sum(1 for z in znaczniki_stan(p) if not z["sys"]), "pom": len(pom),
                    "grz": sum(x["sztuk"] for x in grz), "okn": sum(x["sztuk"] for x in wiersze_okn(p)),
                    "opraw": sum(x["opraw"] for x in pom), "w": round(sum(x["moc_razem"] for x in pom)),
                    "kopia": kopia_sesji(n, p, kolejka, stan_k),
                    "czuj": ("Livox" if os.path.exists(os.path.join(p, "livox.bin")) and os.path.getsize(os.path.join(p, "livox.bin")) > 2000
                             else "L2" if os.path.exists(os.path.join(p, "l2.bin")) and os.path.getsize(os.path.join(p, "l2.bin")) > 2000
                             else "D500" if os.path.exists(os.path.join(p, "lidar.bin")) and os.path.getsize(os.path.join(p, "lidar.bin")) > 2000 else ""),
                    "aktywna": STAN["nagrywa"] and os.path.abspath(p) == os.path.abspath(STAN["katalog"])})
    return wyn


def usun_budynek(b):
    """Usuwa z karty wszystkie sesje danego budynku (poza wlasnie nagrywana)."""
    ile = 0
    for x in lista_sesji():
        if x["bud"] == b and not x["aktywna"]:
            if usun_sesje(x["n"]) is None:
                ile += 1
    return ile


def sesja_tresc(n):
    p = sesja_sciezka(n)
    if not p:
        return None
    try:
        with open(os.path.join(p, "info.txt"), encoding="utf-8") as f:
            info = f.read()[-4000:]
    except OSError:
        info = ""
    return {"n": n, "info": info, "znaczniki": znaczniki_stan(p), "pom": wiersze_pom(p), "grz": wiersze_grz(p), "okn": wiersze_okn(p),
            "foto": sorted(x for x in os.listdir(p) if re.fullmatch(r"foto_[0-9_]+\.jpg", x))}


def usun_sesje(n):
    p = sesja_sciezka(n)
    if not p:
        return "Nie ma takiej sesji"
    with LOCK:
        if STAN["nagrywa"] and os.path.abspath(p) == os.path.abspath(STAN["katalog"]):
            return "Nie można usunąć sesji, która właśnie się nagrywa"
    shutil.rmtree(p)
    return None


def zapisz_zdjecie(dane, opis, zrodlo="telefon"):
    """Zapisuje zdjecie JPEG (z telefonu albo z kamery plecaka) w katalogu sesji i dopisuje znacznik FOTO."""
    if dane[:2] != b"\xff\xd8":
        return "To nie jest zdjęcie JPEG"
    with LOCK:
        if not STAN["nagrywa"]:
            return "Zdjęcia zapisują się tylko podczas nagrywania"
        STAN["foto"] += 1
        nazwa = f"foto_{datetime.now().strftime('%H%M%S')}_{STAN['foto']:03d}.jpg"
        with open(os.path.join(STAN["katalog"], nazwa), "wb") as f:
            f.write(dane)
    znacznik(f"FOTO {nazwa} {czysc(opis, 120)}{' [kamera plecaka]' if zrodlo == 'kamera' else ''}".strip(), licz=False)
    return None


def pauza():
    """Przelacza pauze: zapis surowych danych trwa, ale odcinek jest oznaczony do pominiecia."""
    with LOCK:
        if not STAN["nagrywa"]:
            return None
        STAN["pauza"] = not STAN["pauza"]
        nowy = STAN["pauza"]
    znacznik("PAUZA_START" if nowy else "PAUZA_KONIEC", licz=False)
    return nowy


def zdjecie_kamera(opis):
    """Przycisk ZDJECIE: watek kamery zapisuje najblizsza pelna klatke (1536 x 864, cale pole widzenia Wide)."""
    if not STAN["nagrywa"]:
        return "Zdjęcia zapisują się tylko podczas nagrywania"
    if time.time() - STAN["kam_ost"] > 3:
        return "Kamera nie działa"
    zap = {"opis": opis, "ev": threading.Event(), "gotowe": False, "blad": None}
    STAN["kam_foto"] = zap
    ok = zap["ev"].wait(3.0)
    STAN["kam_foto"] = None
    return zap["blad"] if ok else "Kamera nie zdążyła zrobić zdjęcia"


def livox_opis():
    """Linia do info.txt: adres, SN, FW, format danych, predkosc silnika."""
    li = STAN["livox_info"]
    return (f"livox={STAN['livox_ip']} sn={li.get('sn', '')} fw={li.get('fw', '')} typ_danych={li.get('typ_danych', '')} "
            f"predkosc={li.get('predkosc', '')} temp_c={li.get('temp_c', '')}\n")


def watek_livox():
    """Livox Mid-360S przez Ethernet (UDP, protokol SDK 2 - livox_protokol.py). Kazdy datagram chmury i IMU oraz
    informacje push zapisywane surowo do livox.bin z czasem maliny (jak l2.bin); mape liczy Dell (l2/livox_bag.py).
    Sterowanie: czujnik znajdowany z informacji push (fabrycznie rozglaszane) albo wyszukiwaniem, potem ustawiany
    adres docelowy chmury i IMU (adres maliny na kablu), format danych i IMU; poza nagrywaniem tryb spoczynku (idle -
    cisza, najmniejszy pobor), przy START / POMIAR / podgladzie tryb pomiaru. Pola STAN "l2_*" wspolne z L2.
    Napisane przed dostawa (3.12.2026) - sprawdzone z symulatorem l2/livox_symulator.py."""
    import select, socket, ipaddress
    import livox_protokol as LX
    try:
        import numpy as np
    except ImportError:
        np = None
    typ_danych = LX.DANE_MM if ARGS.livox_dane == "mm" else LX.DANE_CM

    def gniazdo(port, bufor=0):
        g = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        g.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        g.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        if bufor:
            g.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, bufor)
        g.bind(("0.0.0.0", port))
        return g

    while not KONIEC.is_set():
        gn = []
        try:
            s_cmd = gniazdo(LX.HOST_POLECENIA); s_push = gniazdo(LX.HOST_PUSH)
            s_ch = gniazdo(LX.HOST_CHMURA, 8 * 1024 * 1024); s_imu = gniazdo(LX.HOST_IMU, 1024 * 1024)
            gn = [s_cmd, s_push, s_ch, s_imu]
            if s_ch.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF) < 2 * 1024 * 1024:
                STAN["livox_uwaga"] = ("bufor UDP za maly - sudo cp ~/skaner/l2/99-gollidar-udp.conf /etc/sysctl.d/ "
                                       "&& sudo sysctl --system")
            # odbior w osobnym, lekkim watku (jak L2): ok. 2100 pakietow chmury + 200 IMU na sekunde
            kolejka, stop_odb = collections.deque(), threading.Event()
            def odbior():
                while not stop_odb.is_set() and not KONIEC.is_set():
                    try:
                        gotowe, _, _ = select.select(gn, [], [], 0.5)
                    except (OSError, ValueError):
                        break
                    for g in gotowe:
                        try:
                            dd, adr = g.recvfrom(65535)
                        except OSError:
                            continue
                        kolejka.append((czas_ns(), g, dd, adr[0]))
            w_odb = threading.Thread(target=odbior, daemon=True); w_odb.start()
            ip = "" if ARGS.livox_ip == "auto" else ARGS.livox_ip
            skonf, ost_konf, ost_szuk, ost_tryb, tryb_wyslany = False, 0.0, 0.0, 0.0, None
            seq = 0
            t_ost_pak, przerwy, drop0 = None, [], udp_zgubione(LX.HOST_CHMURA)
            n_ch, n_imu, t_lic, n_pak = 0, 0, time.monotonic(), 0
            plaster, chmura3d, t_pl = [], [], time.monotonic()

            def wyslij(cmd, dane=b""):
                nonlocal seq
                seq = (seq + 1) & 0xFFFF
                try:
                    s_cmd.sendto(LX.ramka(cmd, dane, seq=seq), (ip, LX.PORT_POLECENIA))
                except OSError:
                    pass

            while not KONIEC.is_set():
                teraz = time.monotonic()
                if not w_odb.is_alive():
                    raise OSError("watek odbioru Livox zakonczony")
                # --- wyszukiwanie (gdy nie znamy adresu): rozgloszenie na kablu co 3 s
                if not ip and teraz - ost_szuk > 3:
                    for a in (ARGS.livox_rozgl, "255.255.255.255"):
                        try:
                            s_cmd.sendto(LX.ramka(LX.WYSZUKAJ, seq=seq), (a, LX.PORT_WYSZUKIWANIE))
                        except OSError:
                            pass
                    ost_szuk = teraz
                # --- konfiguracja odbioru (adres maliny na kablu) i tryb pracy
                if ip:
                    if not skonf and teraz - ost_konf > 3:
                        try:
                            t = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); t.connect((ip, LX.PORT_POLECENIA))
                            moj = t.getsockname()[0]; t.close()
                        except OSError:
                            moj = ""
                        if moj and ipaddress.ip_address(moj) in ipaddress.ip_network(ip + "/24", strict=False):
                            wyslij(LX.USTAW, LX.konfiguracja_hosta(moj, typ_danych))
                            if ARGS.livox_predkosc != "bez_zmian":
                                wyslij(LX.USTAW, LX.ustaw(LX.kv_bajt(LX.K_PREDKOSC, 1 if ARGS.livox_predkosc == "wolna" else 0)))
                            wyslij(LX.ODCZYTAJ, LX.odczytaj(LX.K_SN, LX.K_WERSJA, LX.K_TYP_DANYCH, LX.K_PREDKOSC, LX.K_STAN))
                            STAN["livox_uwaga"] = ""
                        else:
                            STAN["livox_uwaga"] = (f"czujnik ma adres {ip} spoza kabla - zmien raz: sudo systemctl stop skaner; "
                                                   "sudo python3 ~/skaner/l2/livox_ustaw.py --ip auto")
                        ost_konf = teraz
                    praca = l2_ma_pracowac()
                    if skonf and praca and time.time() - STAN["l2_chm_t"] > 6 and teraz - ost_konf > 6:
                        skonf = False                    # brak chmury mimo pomiaru (restart czujnika?) - ustaw od nowa
                    cel = LX.TRYB_POMIAR if praca else LX.TRYB_IDLE
                    if skonf and (cel != tryb_wyslany or teraz - ost_tryb > 3):
                        wyslij(LX.USTAW, LX.ustaw(LX.kv_tryb(cel)))
                        tryb_wyslany, ost_tryb = cel, teraz
                    if praca:
                        if STAN["l2_spi"] or (STAN["nagrywa"] and time.time() - STAN["l2_chm_t"] > 2):
                            STAN["komunikat"] = "Livox się uruchamia – stój chwilę w miejscu"
                        elif STAN["komunikat"].startswith("Livox się uruchamia"):
                            STAN["komunikat"] = ""
                        STAN["l2_spi"] = False
                    else:
                        STAN["l2_spi"] = time.time() - STAN["livox_push_t"] < 5 and time.time() - STAN["l2_chm_t"] > 1
                # --- odebrane datagramy
                if not kolejka:
                    time.sleep(0.005)
                while kolejka:
                    t_odb, g, d, nad = kolejka.popleft()
                    if g is s_ch or g is s_imu:
                        if ARGS.livox_ip == "auto" and nad != ip and nad not in ("127.0.0.1",):
                            ip, skonf = nad, False
                        zapisz("livox", d, t_odb)
                        h = d[10] if len(d) >= 36 and d[0] == 0 else None
                        if h is None:
                            continue
                        if h == LX.DANE_IMU:
                            n_imu += 1
                            try:                               # 7.12.2026: ruch z IMU Livoxa -> wyzwalanie klatek kamery
                                ruch_imu(*LX.imu(d))
                            except Exception:
                                pass
                            if n_imu % 25 == 0:
                                try:
                                    _, _, a = LX.imu(d)
                                    gg = math.sqrt(a[0] ** 2 + a[1] ** 2 + a[2] ** 2)
                                    if gg > 5:
                                        STAN["l2_acc"] = tuple(a)
                                        STAN["l2_prz"] = math.degrees(math.acos(min(1.0, abs(a[2]) / gg)))
                                        STAN["l2_prz_t"] = time.time()
                                except struct.error:
                                    pass
                            continue
                        n_ch += 1; n_pak += 1
                        STAN["l2_chm_t"] = time.time()
                        if STAN["nagrywa"] and t_ost_pak and t_odb - t_ost_pak > 200_000_000:
                            przerwy.append(round((t_odb - t_ost_pak) / 1e9, 2))
                        t_ost_pak = t_odb
                        if np is None or not tryb_l2():
                            continue
                        try:
                            if STAN["pmr_faza"] == 1 and len(STAN["pmr_l2"]) < 3000 and n_pak % 2 == 0:
                                c = LX.chmura(d, np)          # POMIAR: wypoziomowane wg grawitacji z akcelerometru
                                u = np.array(STAN.get("l2_acc") or (0.0, 0.0, 1.0), float); u /= np.linalg.norm(u)
                                e1 = np.array([1.0, 0.0, 0.0]) - u[0] * u; e1 /= np.linalg.norm(e1)
                                e2 = np.cross(u, e1)
                                pts = np.stack([c["x"], c["y"], c["z"]], 1)
                                STAN["pmr_l2"].append((pts @ e1, pts @ e2, pts @ u))
                            if n_pak % 12 == 0:              # podglad: ok. 170 pakietow/s z 2100
                                c = LX.chmura(d, np)
                                m = np.abs(c["z"]) < ARGS.l2_plaster
                                x, y = c["x"][m], c["y"][m]
                                kat = (np.degrees(np.arctan2(-y, x)) + 360) % 360
                                odl = np.hypot(x, y) * 1000
                                plaster += [(round(float(a), 1), int(o)) for a, o in zip(kat, odl) if o > 100]
                                xs, ys, zs = c["x"][::3], c["y"][::3], c["z"][::3]
                                chmura3d += [[int(a * 100), int(b * 100), int(z * 100)] for a, b, z in zip(xs, ys, zs)]
                        except (struct.error, ValueError, IndexError):
                            pass
                    elif g is s_push or g is s_cmd:
                        r = LX.czytaj_ramke(d)
                        if not r or r["nadawca"] != 1:
                            continue
                        if r["cmd_id"] == LX.PUSH:
                            zapisz("livox", d, t_odb)            # informacje o stanie (temp., stan) tez w nagraniu
                            STAN["livox_push_t"] = time.time()
                            STAN["livox_info"].update(LX.opis_kv(LX.push(r["dane"])))
                            if ARGS.livox_ip == "auto" and nad != ip:
                                ip, skonf = nad, False
                        elif r["cmd_id"] == LX.WYSZUKAJ:
                            w = LX.odp_wyszukaj(r["dane"])
                            if w and w["ret"] == 0 and ARGS.livox_ip == "auto" and not ip:
                                ip, skonf = w["ip"], False
                                STAN["livox_info"].update(nazwa=w["nazwa"], sn=w["sn"])
                        elif r["cmd_id"] == LX.USTAW:
                            ret, klucz = LX.odp_ustaw(r["dane"])
                            if ret == 0:
                                skonf = True
                            else:
                                STAN["livox_uwaga"] = f"czujnik odrzucil ustawienie (kod {ret}, klucz 0x{klucz or 0:04x})"
                        elif r["cmd_id"] == LX.ODCZYTAJ:
                            ret, kvs = LX.odp_odczytaj(r["dane"])
                            if ret == 0:
                                STAN["livox_info"].update(LX.opis_kv(kvs))
                    STAN["livox_ip"] = ip
                if (plaster or chmura3d) and teraz - t_pl >= 0.5:
                    with LOCK:
                        if tryb_l2():
                            STAN["obrot"], STAN["pkt_obrot"] = plaster[-4000:], len(plaster)
                            STAN["hz"] = 1.0 / (teraz - t_pl)
                            STAN["l2_3d"] = (STAN.get("l2_3d_nowe") or []) + chmura3d
                            STAN["l2_3d"] = STAN["l2_3d"][-3000:]
                            STAN["l2_3d_nowe"] = chmura3d
                    plaster, chmura3d, t_pl = [], [], teraz
                if teraz - t_lic >= 1.0:
                    if livox_aktywny():
                        with LOCK:
                            STAN["l2_hz"], STAN["l2_imu_hz"] = n_ch / (teraz - t_lic), n_imu / (teraz - t_lic)
                            STAN["l2_pkt"] += n_ch
                            drop = udp_zgubione(LX.HOST_CHMURA)
                            STAN["l2_zgubione"] = (drop - drop0) if (drop is not None and drop0 is not None) else None
                            STAN["l2_przerwy"] = przerwy[-20:]; STAN["l2_kolejka"] = len(kolejka)
                            if not STAN["nagrywa"]:
                                przerwy.clear(); drop0 = drop
                    n_ch, n_imu, t_lic = 0, 0, teraz
        except OSError as e:
            STAN["komunikat"] = f"Livox: {e}"
            time.sleep(2)
        finally:
            try:
                stop_odb.set()
            except NameError:
                pass
            for g in gn:
                try:
                    g.close()
                except OSError:
                    pass


def udp_zgubione(port):
    """Licznik pakietow UDP odrzuconych przez jadro (pelny bufor) dla gniazda na porcie - /proc/net/udp, kolumna drops."""
    try:
        with open("/proc/net/udp") as f:
            for w in f.readlines()[1:]:
                c = w.split()
                if int(c[1].split(":")[1], 16) == port:
                    return int(c[-1])
    except (OSError, ValueError, IndexError):
        pass
    return None


def miniatura(jpg, szer=480):
    """Maly JPEG do podgladu: dekodowanie w trybie draft (1/2-1/8 rozdzielczosci) jest na Pi 3B+ bardzo tanie."""
    import io
    from PIL import Image
    im = Image.open(io.BytesIO(jpg))
    im.draft("RGB", (szer, szer))
    im = im.convert("RGB")
    im.thumbnail((szer, szer))
    out = io.BytesIO()
    im.save(out, format="JPEG", quality=60)
    return out.getvalue()


def jpeg_yuv420(a, w, h, jakosc=60):
    """Strumien lores (YUV420 planarny, wiersze o szerokosci `stride`) -> maly JPEG RGB (numpy + PIL, kilka ms)."""
    import io
    import numpy as np
    from PIL import Image
    st = a.shape[1]
    Y = a[:h, :w].astype(np.float32)
    uv = a[h:h * 3 // 2].reshape(-1)
    U = uv[: (h // 2) * (st // 2)].reshape(h // 2, st // 2)[:, : w // 2].astype(np.float32) - 128
    V = uv[(h // 2) * (st // 2): (h // 2) * (st // 2) * 2].reshape(h // 2, st // 2)[:, : w // 2].astype(np.float32) - 128
    U = U.repeat(2, 0).repeat(2, 1)[:h, :w]; V = V.repeat(2, 0).repeat(2, 1)[:h, :w]
    rgb = np.stack([Y + 1.402 * V, Y - 0.344 * U - 0.714 * V, Y + 1.772 * U], -1).clip(0, 255).astype(np.uint8)
    out = io.BytesIO()
    Image.fromarray(rgb).save(out, format="JPEG", quality=jakosc)
    return out.getvalue()


# 7.12.2026: klatki kamery zalezne od ruchu. Sama zmiana obrazu nie wystarczala (kamera patrzy do tylu na jednolite
# sciany): w nagraniu "livox test 3" bywalo do 4,9 m drogi bez klatki. Obrot liczymy z zyroskopu Livoxa, droge - z chodu
# wykrytego akcelerometrem (drgania krokow) razy typowa predkosc; na Pi nie ma SLAM, wiec to tylko wyzwalacz - dokladna
# pozycje kazdej klatki daje pozniej trasa z Della.
RUCH = {"kat": 0.0, "droga": 0.0, "om": 0.0, "akt": 0.0, "g": 9.81, "t_ns": 0, "t": 0.0}


def ruch_imu(t_ns, gyr, acc):
    r = RUCH
    dt = (t_ns - r["t_ns"]) * 1e-9 if r["t_ns"] else 0.005
    r["t_ns"] = t_ns
    if not 0 < dt < 0.1:
        dt = 0.005
    om = math.degrees(math.sqrt(gyr[0] ** 2 + gyr[1] ** 2 + gyr[2] ** 2))
    r["om"] += (om - r["om"]) * min(1.0, dt / 0.05)             # wygladzone 50 ms
    if om > 1.5:                                                # ponizej: szum / dryf zyroskopu na postoju
        r["kat"] += om * dt
    a = math.sqrt(acc[0] ** 2 + acc[1] ** 2 + acc[2] ** 2)
    r["g"] += (a - r["g"]) * min(1.0, dt / 2.0)                 # srednia z 2 s = grawitacja
    r["akt"] += (abs(a - r["g"]) - r["akt"]) * min(1.0, dt / 0.6)   # drgania krokow (srednia z 0,6 s)
    if r["akt"] > ARGS.kamera_chod:
        r["droga"] += ARGS.kamera_predkosc * dt
    r["t"] = time.monotonic()


def kamera_strojenie(Picamera2):
    """17.12.2026 (Lidar Ready 1: klatki rozmyte, czas naswietlania 5-23 ms, zwykle 10 ms; przy kolysaniu plecaka 30-60 st./s
    to 4-12 px smugi): automatyka ekspozycji zostaje, ale z plikiem strojenia, w ktorym czas naswietlania konczy sie na
    --kamera-max-eksp (domyslnie 3 ms), a dalej rosnie tylko wzmocnienie (do 16x). Szum jest mniejszym zlem niz smuga."""
    cap = int(ARGS.kamera_max_eksp)
    if cap <= 0:
        return None
    for nazwa in ("imx708_wide.json", "imx708.json"):
        try:
            t = Picamera2.load_tuning_file(nazwa)
        except Exception:
            continue
        try:
            agc = Picamera2.find_tuning_algo(t, "rpi.agc")
        except Exception:
            agc = None
        if not agc:
            continue
        kanaly = agc.get("channels") or [agc]
        zm = 0
        for k in kanaly:
            for tryb in (k.get("exposure_modes") or {}).values():
                klucz = "exposure" if "exposure" in tryb else "shutter"
                tryb[klucz] = [100, max(200, cap // 3), max(300, 2 * cap // 3), cap, cap]
                tryb["gain"] = [1.0, 2.0, 4.0, 8.0, 16.0]
                zm += 1
        if zm:
            return t
    return None


def watek_kamera():
    """Camera Module 3 Wide (CSI) sztywno pod L2, obiektyw do tylu: klatki JPEG do <sesja>/kamera.bin (jeden plik,
    synchronizowany z Dellem jak inne .bin; rekordy opisane nizej) - tylko w trakcie nagrywania. Sluzy do kolorowania chmury L2,
    wiec: stala ostrosc (zmiana ostrosci zmienia ogniskowa = psuje kalibracje kamera-L2), krotka ekspozycja (ruch),
    czas = poczatek ekspozycji z czujnika (ten sam zegar monotoniczny co reszta, + _ZEGAR0).
    Wymaga: sudo apt install python3-picamera2 (Raspberry Pi OS Bookworm / Bullseye z libcamera)."""
    try:
        from picamera2 import Picamera2
        from libcamera import controls
    except ImportError:
        STAN["kam_blad"] = "brak python3-picamera2"
        return
    import io
    w, h = (int(x) for x in ARGS.kamera_rozm.lower().split("x"))
    okres = 1.0 / max(0.2, ARGS.kamera_fps)
    while not KONIEC.is_set():
        cam = None
        try:
            stroj = None
            try:
                stroj = kamera_strojenie(Picamera2)
            except Exception as e:
                print("kamera: strojenie ekspozycji nieudane:", e, flush=True)
            cam = Picamera2(tuning=stroj) if stroj else Picamera2()
            # main = klatki do nagrania (pelne pole widzenia); lores = maly podglad na stronie (YUV420, tani)
            lores = (ARGS.kamera_podglad_szer, ARGS.kamera_podglad_szer * h // w // 2 * 2)
            # 8.12.2026 (Piotr: obraz do gory nogami): obrot o 180 st. robi sam czujnik (odbicie w pionie i poziomie),
            # wiec obrocone sa i klatki nagrania, i podglad; --kamera-obrot 0 = bez obrotu
            dod = {}
            if ARGS.kamera_obrot == 180:
                try:
                    from libcamera import Transform
                    dod["transform"] = Transform(hflip=1, vflip=1)
                except Exception as e:
                    print("kamera: obrot niedostepny:", e, flush=True)
            # 8.12.2026: kalibracja pokazala pole 76 x 48 st. zamiast 102 x 67 - przy 1536x864 czujnik IMX708 pracowal w trybie
            # wycinka srodka. Wymuszamy tryb calej matrycy (2304x1296, laczenie 2x2) i dopiero z niego skalujemy do
            # --kamera-rozm: pelne pole widzenia przy tej samej wielkosci plikow. --kamera-pole srodek = jak dawniej.
            proby = ([{"sensor": {"output_size": (2304, 1296), "bit_depth": 10}}, {"raw": {"size": (2304, 1296)}}, {}]
                     if ARGS.kamera_pole == "pelne" else [{}])
            ma_lores = None
            for dodp in proby:
                try:
                    konf = cam.create_still_configuration(main={"size": (w, h)}, lores={"size": lores}, buffer_count=3, **dod, **dodp)
                    cam.configure(konf)
                    ma_lores = True
                    break
                except Exception as e:
                    if dodp:
                        print("kamera: proba trybu", dodp, "nieudana:", e, flush=True)
            if ma_lores is None:
                konf = cam.create_still_configuration(main={"size": (w, h)}, buffer_count=2, **dod)
                cam.configure(konf)
                ma_lores = False
            try:
                raw = tuple(cam.camera_configuration().get("raw", {}).get("size") or ())
                pole = "pelne" if raw and raw[0] >= 2304 else ("WYCINEK" if raw else "?")
                STAN["kam_tryb"] = f"czujnik={'x'.join(map(str, raw)) or '?'},pole={pole},eksp_max={'auto' if not stroj else str(int(ARGS.kamera_max_eksp)) + 'us'}"
                print("kamera:", STAN["kam_tryb"], "obraz", (w, h), flush=True)
            except Exception:
                pass
            # czujnik ok. 10-20 kl./s (plynny podglad); do nagrania co `okres` (--kamera-fps)
            ust = {"AfMode": controls.AfModeEnum.Manual, "LensPosition": ARGS.kamera_ostrosc,
                   "AeExposureMode": controls.AeExposureModeEnum.Normal if stroj else controls.AeExposureModeEnum.Short,
                   "FrameDurationLimits": (50000, 100000) if ma_lores else (int(okres * 1e6 / 4), int(okres * 1e6))}
            try:
                cam.set_controls(ust)
            except Exception:                                 # starsze libcamera bez ktoregos sterowania
                cam.set_controls({"AfMode": controls.AfModeEnum.Manual, "LensPosition": ARGS.kamera_ostrosc})
            cam.start()
            STAN["kam_blad"] = ""
            n, t_lic, ost, kam_ost_maly = 0, time.monotonic(), 0.0, None
            while not KONIEC.is_set():
                teraz = time.monotonic()
                if not ma_lores and teraz - ost < okres:
                    time.sleep(min(0.05, okres - (teraz - ost)))
                    continue
                with LOCK:
                    kat = STAN["katalog"] if STAN["nagrywa"] and not STAN.get("pauza") else ""
                req = cam.capture_request()                   # z lores: czeka na kolejna klatke czujnika
                try:
                    md = req.get_metadata()
                    dane = None
                    zap = STAN.get("kam_foto")                     # przycisk ZDJECIE: pelna klatka jako foto_*.jpg
                    if zap and not zap.get("gotowe"):
                        buf = io.BytesIO()
                        req.save("main", buf, format="jpeg")
                        zap["blad"] = zapisz_zdjecie(buf.getvalue(), zap["opis"], zrodlo="kamera")
                        zap["gotowe"] = True; zap["ev"].set()
                    # klatki do kolorowania chmury: nie co pol sekundy jak leci, tylko gdy obraz sie zmienil
                    # (idziesz / obracasz sie); na postoju najwyzej co --kamera-max-przerwa s; nie czesciej niz --kamera-fps
                    nowa = False
                    ruch_ok = teraz - RUCH["t"] < 0.5              # IMU Livoxa zyje
                    if kat and teraz - ost >= okres and ruch_ok and (RUCH["kat"] >= ARGS.kamera_kat or RUCH["droga"] >= ARGS.kamera_droga):
                        # szybki obrot rozmywa obraz (rolling shutter) - czekamy, az zwolni (17.12: prog 60 -> 25 st./s), najwyzej 1,5 s
                        nowa = RUCH["om"] <= ARGS.kamera_max_obrot or teraz - ost >= 1.5
                        if nowa and ma_lores:
                            kam_ost_maly = req.make_array("lores")[:lores[1]:8, :lores[0]:8].astype("int16")
                    elif kat and teraz - ost >= okres:
                        if ma_lores:
                            lo = req.make_array("lores")[:lores[1]:8, :lores[0]:8].astype("int16")
                            zm = 255.0 if kam_ost_maly is None or kam_ost_maly.shape != lo.shape else float(abs(lo - kam_ost_maly).mean())
                            nowa = zm >= ARGS.kamera_zmiana or teraz - ost >= ARGS.kamera_max_przerwa
                            if nowa:
                                kam_ost_maly = lo
                        else:
                            nowa = True
                    if nowa:
                        ost = teraz
                        RUCH["kat"] = 0.0; RUCH["droga"] = 0.0
                        t = int(md.get("SensorTimestamp", time.monotonic_ns())) + _ZEGAR0
                        buf = io.BytesIO()
                        req.save("main", buf, format="jpeg")
                        dane = buf.getvalue()
                        # rekord kamera.bin: [czas_ns u64][dlugosc u32][ekspozycja_us u32][ostrosc_dpt*1000 u16][JPEG]
                        nagl = struct.pack("<QIIH", t, len(dane), int(md.get("ExposureTime", 0) or 0),
                                           int(1000 * float(md.get("LensPosition", 0) or 0)))
                        with LOCK:
                            f = PLIKI.get("kamera")
                            if f is not None:
                                f.write(nagl); f.write(dane)
                                STAN["kam_n"] += 1
                                STAN["bajty"]["kamera"] = STAN["bajty"].get("kamera", 0) + len(dane)
                        n += 1
                    # podglad na stronie: tylko gdy strona go oglada; z lores do ~8 kl./s, bez lores 1 kl./s
                    if not kat and not ma_lores:
                        ost = teraz
                    if time.time() - STAN["kam_podglad_t"] < 4 and \
                            time.time() - STAN["kam_jpg_t"] >= (1.0 / ARGS.kamera_podglad_fps if ma_lores else 1.0):
                        if ma_lores:
                            STAN["kam_jpg"], STAN["kam_jpg_t"] = jpeg_yuv420(req.make_array("lores"), *lores), time.time()
                        elif dane is None:
                            buf = io.BytesIO()
                            req.save("main", buf, format="jpeg")
                            dane = buf.getvalue()
                        if not ma_lores:
                            STAN["kam_jpg"], STAN["kam_jpg_t"] = miniatura(dane), time.time()
                finally:
                    req.release()
                STAN["kam_ost"] = time.time()
                if teraz - t_lic >= 2.0:
                    STAN["kam_hz"] = n / (teraz - t_lic); n, t_lic = 0, teraz
        except Exception as e:                               # brak kamery, zajeta, odlaczona tasma
            STAN["kam_blad"] = f"{type(e).__name__}: {e}"[:120]
            time.sleep(5)
        finally:
            try:
                if cam is not None:
                    cam.stop(); cam.close()
            except Exception:
                pass


def watek_flush():
    while not KONIEC.is_set():
        time.sleep(5)
        with LOCK:
            for f in PLIKI.values():
                f.flush()
                os.fsync(f.fileno())


# ----------------------------------------------------------------------------- strona WWW
STRONA = r"""<!doctype html><html lang="pl"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="theme-color" content="#111"><title>Skaner</title><style>
*{box-sizing:border-box}
body{margin:0;font-family:system-ui,sans-serif;background:#111;color:#eee;font-size:16px;padding-bottom:76px}
section{display:none}section.on{display:block}
#tb{position:fixed;left:0;right:0;bottom:0;z-index:6;display:flex;gap:3px;padding:6px 6px calc(6px + env(safe-area-inset-bottom));background:#181818;border-top:1px solid #333}
#bfoto{position:fixed;right:10px;bottom:calc(74px + env(safe-area-inset-bottom));z-index:7;flex:none;width:62px;height:62px;min-height:0;border-radius:31px;background:#2b62c9;font-size:26px;box-shadow:0 2px 8px #000a;padding:0}
#bfoto small{position:absolute;right:-2px;top:-4px;background:#c33;border-radius:10px;font-size:12px;padding:1px 6px}#bfoto small:empty{display:none}
.siatka{flex-wrap:wrap}.siatka button{flex:1 0 30%}
#tb button{min-height:52px;font-size:13px;padding:0;background:#2a2a2a;border-radius:10px}#tb button.on{background:#2b62c9}
body:not(.nagr) .rec{display:none!important}body.nagr .nrec{display:none!important}
.lb{flex:0 0 96px;align-self:center;font-size:13px;color:#bbb;line-height:1.2}.zaw{flex-wrap:wrap;overflow:visible}
#pasek{position:sticky;top:0;z-index:5;background:#181818;display:flex;gap:4px;padding:6px;border-bottom:1px solid #333}
#pasek div{flex:1;text-align:center;border-radius:8px;background:#242424;padding:5px 2px;min-width:0}
#pasek small{display:block;color:#999;font-size:10px;line-height:1.1}
#pasek2{display:flex;gap:4px;padding:0 6px 6px;background:#181818;border-bottom:1px solid #333}
#pasek2 div{flex:1;text-align:center;border-radius:8px;background:#242424;padding:4px 2px;min-width:0}
#pasek2 small{display:block;color:#999;font-size:10px;line-height:1.1}
#pasek2 b{font-size:13px;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;display:block}
#pasek b{font-size:15px;white-space:nowrap}
.ok{color:#5d5}.zle{color:#f55}.uw{color:#fb3}
#mapa{position:relative}
#c{width:100vw;height:min(100vw,36vh);display:block;background:#000}
#widok{position:absolute;left:6px;top:6px;width:auto;font-size:15px;padding:6px 8px;border-radius:8px;border:0;background:#333c;color:#fff}
#zas{position:absolute;right:6px;top:6px;width:auto;font-size:15px;padding:6px 8px;border-radius:8px;border:0;background:#333c;color:#fff}
#prk{display:none;position:absolute;left:0;right:0;bottom:0;padding:12px 10px;text-align:center;font-size:20px;font-weight:700;color:#fff}
#prk small{display:block;font-weight:400;font-size:14px}
.lst{padding:2px 10px;font-size:14px;line-height:1.5}
.lst .r{display:flex;gap:8px;align-items:center;border-bottom:1px solid #333;padding:6px 0}
.lst .r span{flex:1;min-width:0;overflow-wrap:anywhere}
.lst .r button{flex:0 0 auto;min-height:40px;font-size:14px;font-weight:400;padding:0 12px;background:#444}
.lst pre{white-space:pre-wrap;word-break:break-word;background:#1a1a1a;padding:8px;border-radius:8px;font-size:12px;margin:6px 0}
#kom{padding:4px 10px;color:#fb3;font-size:13px}
#kom:empty{display:none}
.w{padding:4px 8px;display:flex;gap:8px}
button{flex:1;font-size:17px;font-weight:600;min-height:50px;border:0;border-radius:12px;color:#fff;touch-action:manipulation}
button:active{filter:brightness(1.35)}
input,select,textarea{width:100%;font-size:17px;padding:11px 12px;border-radius:12px;border:1px solid #444;background:#222;color:#fff;font-family:inherit}
textarea{min-height:80px;resize:vertical}
h2{font-size:13px;color:#9ab;margin:14px 10px 2px;text-transform:uppercase;letter-spacing:.05em}
#bs{background:#1f9d68;min-height:60px}#bp{background:#c33}#bpa{background:#b70}.nb{background:#2b62c9}.sz{background:#444;font-weight:400;font-size:16px}
.chip{flex:0 0 auto;min-height:40px;font-size:15px;font-weight:400;background:#333;padding:0 14px;border-radius:22px}
.chips{padding:5px 8px;display:flex;gap:8px;overflow-x:auto}
.seg button{min-height:46px;font-size:15px;font-weight:400;background:#2a2a2a;border:1px solid #444}
.seg button.on{background:#2b62c9;border-color:#2b62c9;font-weight:600}
.seg{gap:6px}
.et{font-size:13px;color:#aaa;padding:6px 12px 0}
.licz{display:flex;gap:8px;align-items:stretch;flex:1}
.licz button{flex:0 0 52px;background:#444;font-size:24px;min-height:46px}
.licz input{text-align:center}
#plista{padding:2px 10px 4px;font-size:14px;color:#bbb;line-height:1.5}
.k{flex:1;background:#1c1c1c;border-radius:10px;padding:8px 10px}
.k small{color:#999;font-size:11px;display:block}.k b{font-size:17px}
</style></head><body>
<div id="pasek">
 <div><small>Zapis</small><b id="nag">–</b></div>
 <div><small id="lidn">LiDAR</small><b id="lid">–</b></div>
 <div id="przk"><small>Przechył</small><b id="prz">–</b></div>
 <div><small>Wysokość</small><b id="wys">–</b></div>
</div>
<div id="pasek2">
 <div><small>Kamera</small><b id="c_kam">–</b></div>
 <div><small>GPS</small><b id="c_gps">–</b></div>
 <div><small>Temp. pomieszczenia</small><b id="c_sht">–</b></div>
 <div><small>Temp. LiDAR</small><b id="c_skr">–</b></div>
</div>
<div id="kom"></div>

<section id="t1">
<div id="mapa"><canvas id="c"></canvas><div id="prk"></div>
 <select id="zas"><option value="3">3 m</option><option value="6" selected>6 m</option><option value="12">12 m</option><option value="20">20 m</option></select>
 <select id="widok" style="display:none" onchange="try{localStorage.setItem('widok',this.value)}catch(e){};rys(ostS||{})"><option value="gora">z góry (kolor = wysokość)</option><option value="3d">3D – obracaj palcem</option><option value="plaster">plaster poziomy</option></select>
 <button id="kamb" onclick="kamPrz()" style="display:none;position:absolute;right:6px;bottom:6px;width:auto;font-size:15px;padding:6px 10px;border-radius:8px;border:0;background:#333c;color:#fff">📷</button>
 <div id="kamw" style="display:none;position:absolute;right:6px;bottom:46px;width:42%;max-width:420px;background:#000;border:1px solid #555;border-radius:8px;overflow:hidden" onclick="kamPrz()">
  <img id="kamp" style="display:block;width:100%" alt=""><small id="kamt" style="position:absolute;left:6px;top:4px;color:#ddd;font-size:11px;text-shadow:0 0 3px #000">kamera (do tyłu)</small></div></div>
<div id="pkt" style="display:none;background:#1c2430;padding:4px 0 6px">
<div class="et" id="pktet"></div>
<div class="chips zaw"><button class="chip" onclick="$('popis').value='pion';zapPkt()">pion</button><button class="chip" onclick="$('popis').value='grzejnik';zapPkt()">grzejnik</button><button class="chip" onclick="$('popis').value='okno';zapPkt()">okno</button><button class="chip" onclick="$('popis').value='szafa';zapPkt()">szafa</button><button class="chip" onclick="$('popis').value='drzwi';zapPkt()">drzwi</button><button class="chip" onclick="$('popis').value='rozdzielnica';zapPkt()">rozdzielnica</button></div>
<div class="w"><input id="psr" type="number" inputmode="numeric" placeholder="Ø mm" style="flex:0 0 92px;width:92px"><input id="popis" placeholder="inny opis" autocomplete="off">
 <button class="nb" style="flex:0 0 84px" onclick="zapPkt()">Zapisz</button><button class="sz" style="flex:0 0 46px" onclick="sel=null;$('pkt').style.display='none'">✕</button></div>
</div>
<div class="w nrec"><input id="bud" list="budl" placeholder="budynek (z listy albo nowy)" autocomplete="off"><datalist id="budl"></datalist></div>
<div class="w"><input id="kon" placeholder="kondygnacja" autocomplete="off">
 <button id="bk" class="sz rec" style="flex:0 0 96px" onclick="cmd('kondygnacja?k='+encodeURIComponent($('kon').value),wibr)">Zmień</button></div>
<div class="chips"><button class="chip" onclick="$('kon').value='piwnica'">piwnica</button><button class="chip" onclick="$('kon').value='parter'">parter</button><button class="chip" onclick="$('kon').value='1 piętro'">1 piętro</button><button class="chip" onclick="$('kon').value='2 piętro'">2 piętro</button><button class="chip" onclick="$('kon').value='3 piętro'">3 piętro</button><button class="chip" onclick="$('kon').value='poddasze'">poddasze</button></div>
<details class="nrec" style="margin:6px 0"><summary style="padding:6px 2px;font-size:15px">🧪 Nagrania wzorcowe domu (A–G)</summary>
<div class="chips" id="wzl"></div><div id="wzo" style="font-size:14px;line-height:1.35;padding:4px 2px"></div></details>
<div id="odl" style="display:none;margin:6px 0;padding:10px;border-radius:10px;background:#b45309;color:#fff;font-size:18px;text-align:center">Stój bez ruchu: <b id="odls">10</b> s</div>
<div class="w nrec"><button id="bs" onclick="cmd('start?budynek='+encodeURIComponent($('bud').value)+'&kondygnacja='+encodeURIComponent($('kon').value),()=>{if(WZW)odlicz();if($('snr').value.trim())setTimeout(zapSala,700)})">START</button></div>
<div class="w"><input id="snr" placeholder="pomieszczenie, w którym stoisz, np. sala 12" autocomplete="off" enterkeyhint="done" oninput="$('pnr').value=$('gnr').value=$('onr').value=this.value" onkeydown="if(event.key=='Enter'){zapSala();this.blur()}">
 <button class="nb rec" style="flex:0 0 110px" onclick="zapSala()">Jestem tu</button></div>
<div class="w"><small id="sost" style="color:#9ab;padding:0 6px"></small></div>
<div class="w"><button class="nb" onclick="cmd('pomiar?nazwa='+encodeURIComponent($('snr').value.trim()),wibr)">📐 POMIAR – stań na środku, <span id="pmrs">3</span> s bez ruchu</button></div>
<div class="w" id="bkfw" style="display:none"><button class="sz" id="bkf" onclick="fotoKam()">📸 ZDJĘCIE kamerą plecaka (widok do tyłu)</button></div>
<div class="w rec"><button id="bpa" onclick="cmd('pauza')">PAUZA</button>
 <button id="bp" style="flex:0 0 34%" onclick="if(confirm('Zakończyć nagranie?'))cmd('stop')">STOP</button></div>
</section>

<section id="t2">
<div class="w"><input id="pnr" placeholder="pomieszczenie, np. sala 12 (może być puste)" autocomplete="off" oninput="$('snr').value=$('gnr').value=$('onr').value=this.value"></div>
<div class="w seg" id="ptyp"><button class="on" onclick="typ(this)">świetlówki</button><button onclick="typ(this)">LED</button>
 <button onclick="typ(this)">żarówki</button><button onclick="typ(this)">inne</button></div>
<div class="w"><label class="lb">1. Opraw</label><div class="licz"><button onclick="krok('popr',-1)">−</button>
 <input id="popr" type="number" inputmode="numeric" placeholder="0"><button onclick="krok('popr',1)">+</button></div></div>
<div class="w"><label class="lb">2. Punktów w oprawie</label><div class="licz"><button onclick="krok('ppkt',-1)">−</button>
 <input id="ppkt" type="number" inputmode="numeric" placeholder="0"><button onclick="krok('ppkt',1)">+</button></div></div>
<div class="w"><label class="lb">3. Moc punktu W</label><div class="licz"><button onclick="krok('pmoc',-1)">−</button>
 <input id="pmoc" type="number" inputmode="decimal" placeholder="0"><button onclick="krok('pmoc',1)">+</button></div></div>
<div class="chips"><button class="chip" onclick="$('pmoc').value=9">9</button><button class="chip" onclick="$('pmoc').value=18">18</button><button class="chip" onclick="$('pmoc').value=36">36</button><button class="chip" onclick="$('pmoc').value=58">58</button><button class="chip" onclick="$('pmoc').value=60">60</button><button class="chip" onclick="$('pmoc').value=100">100</button></div>
<div class="w"><input id="puw" placeholder="uwagi, np. 2 nie świecą" autocomplete="off"></div>
<div id="edb" class="lst" style="display:none;color:#fb3"></div>
<div class="w"><button class="nb" id="bzp" onclick="zapPom()">ZAPISZ POMIESZCZENIE</button></div>
<div id="plista" class="lst"></div>
<div class="w" id="bed" style="display:none"><button class="sz" onclick="tab(4);sesja(encodeURIComponent(aktN))">Popraw / usuń wpisy</button></div>
</section>

<section id="t5">
<div class="w"><input id="gnr" placeholder="pomieszczenie, np. sala 12 (może być puste)" autocomplete="off" oninput="$('snr').value=$('pnr').value=$('onr').value=this.value"></div>
<div class="w seg siatka" id="grodz"><button class=on onclick="typG(this)">żeliwny</button><button onclick="typG(this)">płytowy</button><button onclick="typG(this)">aluminiowy</button><button onclick="typG(this)">łazienkowy</button><button onclick="typG(this)">rurowy</button><button onclick="typG(this)">favier</button></div>
<div class="w"><label class="lb">1. Sztuk</label><div class="licz"><button onclick="krok('gszt',-1)">−</button>
 <input id="gszt" type="number" inputmode="numeric" placeholder="0"><button onclick="krok('gszt',1)">+</button></div></div>
<div class="w"><label class="lb">2. Żeberek (w jednym)</label><div class="licz"><button onclick="krok('gzeb',-1)">−</button>
 <input id="gzeb" type="number" inputmode="numeric" placeholder="0"><button onclick="krok('gzeb',1)">+</button></div></div>
<div class="w"><label class="lb">lub szerokość cm</label><div class="licz"><button onclick="krok('gszer',-1)">−</button>
 <input id="gszer" type="number" inputmode="decimal" placeholder="0"><button onclick="krok('gszer',1)">+</button></div></div>
<div class="w"><label class="lb">i długość cm</label><div class="licz"><button onclick="krok('gdl',-1)">−</button>
 <input id="gdl" type="number" inputmode="decimal" placeholder="0"><button onclick="krok('gdl',1)">+</button></div></div>
<div class="w"><input id="guw" placeholder="uwagi, np. bez zaworu, zabudowany" autocomplete="off"></div>
<div id="edg" class="lst" style="display:none;color:#fb3"></div>
<div class="w"><button class="nb" id="bzg" onclick="zapGrz()">ZAPISZ GRZEJNIK</button></div>
<div id="glista" class="lst"></div>
</section>

<section id="t6">
<div class="w"><input id="onr" placeholder="pomieszczenie / elewacja (może być puste)" autocomplete="off" oninput="$('snr').value=$('pnr').value=$('gnr').value=this.value"></div>
<div class="et">Typy w tym budynku (dotknij, żeby wczytać wymiary)</div>
<div class="chips" id="otypy"><span style="color:#888;font-size:13px;padding:10px 4px">brak – pierwszy wpis utworzy typ A</span></div>
<div class="w seg" id="orodz"><button class=on onclick="segO(this)">okno</button><button onclick="segO(this)">drzwi zewn.</button><button onclick="segO(this)">drzwi balk.</button><button onclick="segO(this)">inne</button></div>
<div class="w"><label class="lb">Szer. × wys. cm</label><input id="oszer" type="number" inputmode="decimal" placeholder="szer."><input id="owys" type="number" inputmode="decimal" placeholder="wys."></div>
<div class="w seg" id="orama"><button class=on onclick="segO(this)">PCV</button><button onclick="segO(this)">drewno</button><button onclick="segO(this)">aluminium</button><button onclick="segO(this)">stal</button></div>
<div class="w seg" id="oszyb"><button class=on onclick="segO(this)">1 szyba</button><button onclick="segO(this)">2 szyby</button><button onclick="segO(this)">3 szyby</button><button onclick="segO(this)">pełne</button></div>
<div class="w"><label class="lb">Sztuk</label><div class="licz"><button onclick="krok('oszt',-1)">−</button>
 <input id="oszt" type="number" inputmode="numeric" placeholder="0"><button onclick="krok('oszt',1)">+</button></div></div>
<div class="w"><input id="ouw" placeholder="uwagi, np. nieszczelne, rok 1998, nawiewniki" autocomplete="off"></div>
<div id="edo" class="lst" style="display:none;color:#fb3"></div>
<div class="w"><button class="nb" id="bzo" onclick="zapOkn()">ZAPISZ OKNA / DRZWI</button></div>
<div id="olista" class="lst"></div>
</section>

<section id="t3">
<div class="w"><label class="lb">Wysokość w świetle cm</label><input id="zwys" type="number" inputmode="decimal" placeholder="np. 285">
 <button class="nb" style="flex:0 0 90px" onclick="if($('zwys').value)szybki('WYSOKOŚĆ W ŚWIETLE '+$('zwys').value+' cm'+nazwaP());$('zwys').value=''">Zapisz</button></div>
<div class="w"><label class="lb">Klimatyzacja</label><input id="zkli" placeholder="np. 2 szt. split 3,5 kW" autocomplete="off">
 <button class="nb" style="flex:0 0 90px" onclick="if($('zkli').value)szybki('KLIMATYZACJA '+$('zkli').value+nazwaP());$('zkli').value=''">Zapisz</button></div>
<div class="w"><textarea id="opis" placeholder="Notatka do tego miejsca, np. zabudowa na całej ścianie północnej"></textarea></div>
<div class="w"><button class="nb" onclick="zapZn()">ZAPISZ ZNACZNIK</button></div>
<div class="et">Szybkie znaczniki (jedno dotknięcie)</div>
<div class="chips zaw"><button class="chip" onclick="szybki('drzwi zamknięte')">drzwi zamknięte</button><button class="chip" onclick="szybki('szafa na ścianie')">szafa na ścianie</button><button class="chip" onclick="szybki('okna zasłonięte')">okna zasłonięte</button><button class="chip" onclick="szybki('pomiar kontrolny')">pomiar kontrolny</button><button class="chip" onclick="szybki('klatka schodowa')">klatka schodowa</button><button class="chip" onclick="szybki('ludzie w kadrze')">ludzie w kadrze</button></div>
</section>

<section id="t4">
<h2>Kopia na serwer (Dell)</h2>
<div class="w"><div class="k"><small>Kopia na serwer</small><b id="kop">–</b><small id="kop2"></small></div>
 <div class="k"><small>Kopia na pendrive</small><b id="pen">–</b><small id="pen2"></small></div></div>
<div class="w"><select id="wtryb" onchange="ustWys()"><option value="auto">Wysyłaj automatycznie (zawsze, także przez telefon)</option><option value="dom">Automatycznie tylko w sieci domowej</option><option value="reczny">Tylko ręcznie – sam wybieram nagrania</option></select></div>
<div class="w" id="wdomw"><input id="wdom" placeholder="Wi-Fi domowe (SSID), kilka po przecinku" autocomplete="off" onchange="ustWys()"><button class="sz" style="flex:0 0 104px" onclick="domTu()">to ta sieć</button></div>
<div class="et" id="wsiec"></div>
<div class="w"><button class="nb" id="bwz" onclick="wyslijZazn()">Wyślij zaznaczone</button><button class="sz" style="flex:0 0 40%" onclick="zaznNiew()">Zaznacz niewysłane</button></div>
<div class="w"><button class="sz" onclick="cmd('sprawdz_serwer',()=>{alert('Sprawdzam na serwerze (bez wysyłania). Stan nagrań odświeży się za chwilę.');setTimeout(sesje,8000)})">Sprawdź, co jest na serwerze</button></div>
<div class="et">Nagrania zostają na karcie, dopóki sam ich nie usuniesz. Wysyłka zaznaczonych trwa w tle (także po zamknięciu strony), aż całe nagranie będzie na Dellu.</div>
<h2>Nagrania na karcie</h2>
<div class="w"><button class="sz" onclick="sesje()">Odśwież listę budynków</button></div>
<div id="sl" class="lst"></div><div id="sd" class="lst"></div>
<h2>Stan</h2>
<div class="w"><div class="k"><small>Sesja</small><b id="roz">–</b><small id="zn"></small></div>
 <div class="k"><small>Karta – wolne</small><b id="dysk">–</b><small id="ses"></small></div></div>
<div class="w" style="display:none"><div class="k"><small>LiDAR</small><b id="lid2">–</b></div>
 <div class="k"><small>Max przechył w sesji</small><b id="prz2">–</b><small id="wys2"></small></div></div>
<div class="w"><div class="k" id="gpsk"><small>GPS</small><b id="gpss">–</b><small id="gps2"></small></div>
 <div class="k" id="shtk"><small>Temp. pomieszczenia / temp. Livox</small><b id="shts">–</b><small id="sht2"></small></div></div>
<div class="w" id="u2" style="display:none"><div class="k"><small id="u2n">LiDAR 3D</small><b id="u2s">–</b></div><div id="u2i" style="display:none;font-size:.8em;opacity:.8"></div><button class="nb" id="u2b" style="display:none" onclick="cmd(this.dataset.c,wibr)">🔊 Obudź Livox – podgląd na 3 min</button></div>
<div class="w" id="kam" style="display:none"><div class="k"><small>Kamera (kolor chmury)</small><b id="kams">–</b></div></div>
<div class="w"><div class="k"><small>Adres strony</small><b id="ip">–</b></div>
 <div class="k"><small>Pion IMU (pitch / roll)</small><b id="p0">–</b></div></div>
<div class="w"><button class="sz" onclick="if(confirm('Tyczka stoi pionowo i nieruchomo?'))cmd('zeruj_pion',()=>alert('Pion zapisany'))">Zeruj pion (tyczka pionowo, 2 s)</button></div>
<div class="w"><button class="sz" onclick="if(confirm('Zerować wysokość w tym miejscu?'))cmd('zeruj')">Zeruj wysokość</button>
 <button class="sz" onclick="if(confirm('Zatrzymać zapis i wyłączyć Raspberry Pi?'))cmd('wylacz')">Wyłącz RPi</button></div>
</section>

<input type="file" id="fplik" accept="image/*" capture="environment" style="display:none" onchange="wyslijFoto(this)">
<button id="bfoto" class="rec" onclick="$('fplik').click()">📷<small id="fn"></small></button>
<nav id="tb"><button onclick="tab(1)">Skan</button><button onclick="tab(2)">Oprawy</button><button onclick="tab(5)">Grzejniki</button><button onclick="tab(6)">Okna</button><button onclick="tab(3)">Notatka</button><button onclick="tab(4)">Dane</button></nav>
<script>
const $=id=>document.getElementById(id),c=$('c'),g=c.getContext('2d');let ost=null;
function cmd(u,ok){fetch('/'+u,{method:'POST'}).then(r=>r.json()).then(j=>{if(j.blad)alert(j.blad);else if(ok)ok()}).catch(()=>alert('Brak połączenia z Raspberry Pi'))}
function wibr(){if(navigator.vibrate)navigator.vibrate(40)}
// 6.12.2026: seria nagran wzorcowych domu (walidacja map) - wybor wpisuje budynek i nazwe nagrania, po START odliczanie postoju
const WZ=[['A wzorzec','Cały dom i obejście z zewnątrz w jednym nagraniu. Wolno, drzwi otwarte, postój 5–10 s w środku każdego pomieszczenia, schody w obie strony.'],
['B zwykle','Ta sama trasa co A, zwykłe tempo, bez postojów.'],['C powtorka','Powtórka B – ta sama trasa, to samo tempo.'],
['D drzwi','Jedna kondygnacja, drzwi zamknięte, otwierane dopiero przy przejściu.'],
['E parter','Sam parter (osobne nagranie).'],['E poddasze','Samo poddasze (osobne nagranie).'],['E zewnatrz','Samo obejście budynku z zewnątrz, 2–3 m od elewacji.'],
['F postoj','60 s nieruchomo w salonie, urządzenie odstawione albo stoisz bez ruchu.'],['G szybko','Trasa B w szybkim tempie, z szybkimi obrotami.']];
let WZW=0,odlT=null;
function wzRys(){const e=$('wzl');if(e)e.innerHTML=WZ.map((w,i)=>'<button class="chip" onclick="wzWyb('+i+')">'+w[0]+'</button>').join('')}
function wzWyb(i){$('bud').value='Dom wzorzec';$('kon').value=WZ[i][0];WZW=1;$('wzo').textContent=WZ[i][1]+' Zawsze: 10 s bez ruchu po START i przed STOP, koniec w miejscu startu, „Jestem tu” z nazwą w każdym pomieszczeniu, do pomieszczenia wejdź na co najmniej 1,5 m, przez drzwi środkiem i wolno.'}
function odlicz(){let n=10;clearInterval(odlT);$('odl').style.display='block';$('odls').textContent=n;odlT=setInterval(()=>{n--;$('odls').textContent=n;if(n<=0){clearInterval(odlT);$('odl').style.display='none';WZW=0;if(navigator.vibrate)navigator.vibrate([80,60,80])}},1000)}
wzRys();
let ac=null,pf=0;
function dzw(f,ms,kiedy){if(!ac)return;const o=ac.createOscillator(),w=ac.createGain();o.frequency.value=f;o.connect(w);w.connect(ac.destination);
 const t=ac.currentTime+(kiedy||0);w.gain.setValueAtTime(.5,t);o.start(t);o.stop(t+ms/1000)}
addEventListener('pointerdown',()=>{try{ac=ac||new (window.AudioContext||window.webkitAudioContext)();ac.resume()}catch(e){}});
let pmf=0;
function przekroj(s){const e=$('prk'),f=s.nagrywa?s.prz_faza:0;
 const g=s.pmr_faza==2&&s.pmr_od>15?0:s.pmr_faza;
 if(g!=pmf){if(g==1)dzw(660,90);else if(g==2){dzw(880,150);dzw(1320,250,.18);if(navigator.vibrate)navigator.vibrate(150)}pmf=g}
 if(g==1&&!f){e.style.display='block';e.style.background='#2b62c9e6';e.innerHTML='POMIAR – stój nieruchomo';return}
 if(g==2&&!f){e.style.display='block';e.style.background='#1f9d68e6';e.innerHTML=esc(s.pmr_wynik)+'<small>↕ przed siebie · ↔ w bok · '+(s.nagrywa?'zapisane w nagraniu':'bez nagrywania – nie zapisano')+' · dotknij, by ukryć</small>';e.onclick=()=>{e.style.display='none'};return}
 if(f==1){e.style.display='block';e.style.background='#b70d';e.innerHTML='PRZEKRÓJ – trzymaj nieruchomo '+Math.ceil(s.prz_zostalo)+' s'}
 else if(f==2){e.style.display='block';e.style.background='#1f9d68e6';e.innerHTML='PRZEKRÓJ nr '+s.prz_nr+' ZAPISANY<small>'+(s.prz_wynik||'liczę…')+' · postaw do pionu</small>'}
 else e.style.display='none';
 if(f!=pf){if(f==1){dzw(660,90)}else if(f==2){dzw(880,150);dzw(1320,250,.18);if(navigator.vibrate)navigator.vibrate([150,80,150])}else if(pf==1){dzw(220,250)}pf=f}}
function zapZn(){cmd('znacznik?opis='+encodeURIComponent($('opis').value),()=>{$('opis').value='';wibr()})}
function zapSala(){const v=$('snr').value.trim();if(!v){alert('Wpisz nazwę pomieszczenia');return}
 cmd('znacznik?opis='+encodeURIComponent('SALA '+v),()=>{$('sost').textContent='Zapisano: '+v+' – wpisy w Oprawy / Grzejniki / Okna pójdą do tego pomieszczenia';wibr()})}
function szybki(t){cmd('znacznik?opis='+encodeURIComponent(t),wibr)}
function krok(id,d){const e=$(id);e.value=Math.max(0,(parseInt(e.value)||0)+d)}
function typ(b){for(const x of $('ptyp').children)x.className='';b.className='on'}
let ed=null,aktN='',otw='';
const TB=[1,2,5,6,3,4];
function nazwaP(){return $('pnr').value?' ('+$('pnr').value+')':''}
function tab(n){for(let i=1;i<=6;i++){$('t'+i).className=i==n?'on':'';$('tb').children[TB.indexOf(i)].className=i==n?'on':''}
 try{localStorage.setItem('tab',n)}catch(e){} if(n==4)sesje();if(n==6)typyO();scrollTo(0,0)}
function zapPom(){const e=encodeURIComponent,t=$('ptyp').querySelector('.on').textContent;
 cmd('pomieszczenie?nr='+e($('pnr').value)+'&typ='+e(t)+'&punktow='+e($('ppkt').value)+'&opraw='+e($('popr').value)+'&moc='+e($('pmoc').value)+'&uwagi='+e($('puw').value)+
 (ed?'&n='+e(ed.n)+'&id='+ed.id:''),()=>{$('popr').value='';$('puw').value='';wibr();if(ed){const n=ed.n;koniecEd();tab(4);sesja(e(n))}})}
function koniecEd(){ed=null;$('edb').style.display='none';$('bzp').textContent='ZAPISZ POMIESZCZENIE';$('popr').value='';$('puw').value=''}
function wyslijFoto(inp){const f=inp.files[0];inp.value='';if(!f)return;$('bfoto').style.opacity=.4;
 const wyslij=b=>fetch('/zdjecie?opis='+encodeURIComponent($('pnr').value),{method:'POST',body:b}).then(r=>r.json()).then(j=>{$('bfoto').style.opacity=1;if(j.blad)alert(j.blad);else wibr()})
  .catch(()=>{$('bfoto').style.opacity=1;alert('Nie udało się wysłać zdjęcia')});
 const im=new Image();im.onload=()=>{const k=Math.min(1,1600/Math.max(im.width,im.height)),cv=document.createElement('canvas');cv.width=Math.round(im.width*k);cv.height=Math.round(im.height*k);
  cv.getContext('2d').drawImage(im,0,0,cv.width,cv.height);URL.revokeObjectURL(im.src);cv.toBlob(b=>wyslij(b||f),'image/jpeg',.82)};
 im.onerror=()=>wyslij(f);im.src=URL.createObjectURL(f)}
let edo=null,typyL=[];
function segO(b){for(const x of b.parentNode.children)x.className='';b.className='on'}
function ustSeg(id,t){let z=false;for(const b of $(id).children){b.className=b.textContent==t?'on':'';z=z||b.textContent==t}if(!z)$(id).children[0].className='on'}
function wybSeg(id){return $(id).querySelector('.on').textContent}
function opisOkn(o){return o.sztuk+' × typ '+esc(o.typ)+' ('+esc(o.rodzaj)+' '+o.szer+'×'+o.wys_cm+', '+esc(o.rama)+', '+esc(o.szyby)+')'}
function typyO(){fetch('/typy_okien?b='+encodeURIComponent($('bud').value)).then(r=>r.json()).then(l=>{typyL=l;
 if(l.length)$('otypy').innerHTML=l.map((t,i)=>'<button class="chip" onclick="wczytajTyp('+i+')"><b>'+esc(t.typ)+'</b>&nbsp;'+esc(t.rodzaj)+' '+t.szer+'×'+t.wys_cm+' · '+t.sztuk+' szt.</button>').join('')})}
function wczytajTyp(i){const t=typyL[i];ustSeg('orodz',t.rodzaj);ustSeg('orama',t.rama);ustSeg('oszyb',t.szyby);$('oszer').value=t.szer;$('owys').value=t.wys_cm;$('oszt').focus()}
function zapOkn(){const e=encodeURIComponent;
 cmd('okno?nr='+e($('onr').value)+'&rodzaj='+e(wybSeg('orodz'))+'&szer='+e($('oszer').value)+'&wys='+e($('owys').value)+'&rama='+e(wybSeg('orama'))+'&szyby='+e(wybSeg('oszyb'))+'&sztuk='+e($('oszt').value)+'&uwagi='+e($('ouw').value)+
 (edo?'&n='+e(edo.n)+'&id='+edo.id:''),()=>{$('oszt').value='';$('ouw').value='';wibr();typyO();if(edo){const n=edo.n;koniecEdO();tab(4);sesja(e(n))}})}
function koniecEdO(){edo=null;$('edo').style.display='none';$('bzo').textContent='ZAPISZ OKNA / DRZWI';$('oszt').value='';$('ouw').value=''}
function edOkn(i){const o=podgl.okn[i];edo={n:podgl.n,id:o.id};$('onr').value=o.nr;ustSeg('orodz',o.rodzaj);ustSeg('orama',o.rama);ustSeg('oszyb',o.szyby);$('oszer').value=o.szer;$('owys').value=o.wys_cm;$('oszt').value=o.sztuk;$('ouw').value=o.uwagi;
 $('edo').style.display='block';$('edo').innerHTML='Poprawiasz wpis: <b>'+esc(o.nr)+'</b> ('+o.godz+') &nbsp; <a href="#" style="color:#9cf" onclick="koniecEdO();return false">anuluj</a>';
 $('bzo').textContent='ZAPISZ POPRAWKĘ';tab(6)}
function usOkn(i){const o=podgl.okn[i];if(!confirm('Usunąć wpis stolarki w „'+o.nr+'”?'))return;
 cmd('okno?usun=1&n='+encodeURIComponent(podgl.n)+'&id='+o.id,()=>sesja(encodeURIComponent(podgl.n)))}
let edg=null;
function typG(b){for(const x of $('grodz').children)x.className='';b.className='on'}
function opisGrz(g){return g.sztuk+' × '+esc(g.rodzaj)+(g.zeberek?', '+g.zeberek+' żeb.':'')+(g.szer||g.dl?', '+(g.szer||'?')+' × '+(g.dl||'?')+' cm':'')}
function zapGrz(){const e=encodeURIComponent,r=$('grodz').querySelector('.on').textContent;
 cmd('grzejnik?nr='+e($('gnr').value)+'&rodzaj='+e(r)+'&sztuk='+e($('gszt').value)+'&zeberek='+e($('gzeb').value)+'&szer='+e($('gszer').value)+'&dl='+e($('gdl').value)+'&uwagi='+e($('guw').value)+
 (edg?'&n='+e(edg.n)+'&id='+edg.id:''),()=>{$('gszt').value='';$('guw').value='';wibr();if(edg){const n=edg.n;koniecEdG();tab(4);sesja(e(n))}})}
function koniecEdG(){edg=null;$('edg').style.display='none';$('bzg').textContent='ZAPISZ GRZEJNIK';$('gszt').value='';$('guw').value=''}
function edGrz(i){const g=podgl.grz[i];edg={n:podgl.n,id:g.id};$('gnr').value=g.nr;$('gszt').value=g.sztuk;$('gzeb').value=g.zeberek||'';$('gszer').value=g.szer||'';$('gdl').value=g.dl||'';$('guw').value=g.uwagi;
 for(const b of $('grodz').children)b.className=b.textContent==g.rodzaj?'on':'';if(!$('grodz').querySelector('.on'))$('grodz').children[0].className='on';
 $('edg').style.display='block';$('edg').innerHTML='Poprawiasz wpis: <b>'+esc(g.nr)+'</b> ('+g.godz+') &nbsp; <a href="#" style="color:#9cf" onclick="koniecEdG();return false">anuluj</a>';
 $('bzg').textContent='ZAPISZ POPRAWKĘ';tab(5)}
function usGrz(i){const g=podgl.grz[i];if(!confirm('Usunąć wpis grzejnika w „'+g.nr+'”?'))return;
 cmd('grzejnik?usun=1&n='+encodeURIComponent(podgl.n)+'&id='+g.id,()=>sesja(encodeURIComponent(podgl.n)))}
function edPom(i){const p=podgl.pom[i];ed={n:podgl.n,id:p.id};$('pnr').value=p.nr;$('ppkt').value=p.punktow||'';$('pmoc').value=p.moc||'';$('popr').value=p.opraw;$('puw').value=p.uwagi;
 for(const b of $('ptyp').children)b.className=(b.textContent==p.typ||(!p.typ&&b==$('ptyp').children[0]))?'on':'';
 $('edb').style.display='block';$('edb').innerHTML='Poprawiasz wpis: <b>'+esc(p.nr)+'</b> ('+p.godz+') &nbsp; <a href="#" style="color:#9cf" onclick="koniecEd();return false">anuluj</a>';
 $('bzp').textContent='ZAPISZ POPRAWKĘ';tab(2)}
function usPom(i){const p=podgl.pom[i];if(!confirm('Usunąć wpis pomieszczenia „'+p.nr+'”?'))return;
 cmd('pomieszczenie?usun=1&n='+encodeURIComponent(podgl.n)+'&id='+p.id,()=>sesja(encodeURIComponent(podgl.n)))}
function edZn(i){const z=podgl.znaczniki[i],t=prompt('Treść znacznika:',z.opis);if(t===null)return;
 cmd('znacznik_zmien?n='+encodeURIComponent(podgl.n)+'&id='+z.id+'&opis='+encodeURIComponent(t),()=>sesja(encodeURIComponent(podgl.n)))}
function usZn(i){const z=podgl.znaczniki[i];if(!confirm('Usunąć znacznik „'+z.opis+'”?'))return;
 cmd('znacznik_zmien?usun=1&n='+encodeURIComponent(podgl.n)+'&id='+z.id,()=>sesja(encodeURIComponent(podgl.n)))}
function opisPom(p){return (p.opraw?p.opraw+' × '+esc(p.typ)+(p.punktow?' ('+p.punktow+' pkt)':'')+(p.moc?' × '+p.moc+' W = '+Math.round(p.moc_razem)+' W':''):'bez opraw')}
let podgl=null;
let kopOK=false,ustW=false;
function esc(t){return String(t).replace(/[&<>]/g,m=>({'&':'&amp;','<':'&lt;','>':'&gt;'}[m]))}
let rozw={};
const ZW=new Set();let _ses={};
const KOP={ok:['✓ na serwerze','ok'],czesc:['','uw'],kolejka:['⏳ w kolejce','uw'],brak:['✗ tylko na karcie','zle']};
function kopTxt(k){if(!k)return'';const t=k.k=='czesc'?'wysłano '+k.proc+' %':KOP[k.k][0];return '<b class="'+KOP[k.k][1]+'">'+t+'</b>'}
function zazn(n,on){if(n)on?ZW.add(n):ZW.delete(n);$('bwz').textContent='Wyślij zaznaczone'+(ZW.size?' ('+ZW.size+')':'')}
function zaznNiew(){Object.values(_ses).forEach(x=>{if(x.kopia.k!='ok'&&!x.aktywna)ZW.add(x.n)});Object.keys(rozw).forEach(b=>rozw[b]=true);Object.values(_ses).forEach(x=>{if(ZW.has(x.n))rozw[x.bud||'(bez nazwy budynku)']=true});sesje()}
function wyslijZazn(){if(!ZW.size){alert('Zaznacz nagrania na liście poniżej (albo „Zaznacz niewysłane”).');return}
 const l=[...ZW],mb=l.reduce((a,n)=>a+((_ses[n]||{}).mb||0),0);
 if(!confirm('Wysłać na serwer '+l.length+' nagr. (ok. '+mb.toFixed(0)+' MB)? Wysyłka idzie w tle i wznawia się sama po zerwaniu połączenia.'))return;
 cmd('wyslij?sesje='+encodeURIComponent(l.join(',')),()=>{ZW.clear();zazn('',false);setTimeout(sesje,1500)})}
function ustWys(){cmd('wysylka_ustaw?tryb='+$('wtryb').value+'&dom='+encodeURIComponent($('wdom').value),()=>{wysW=false})}
function domTu(){const n=(ostS&&ostS.wysylka&&ostS.wysylka.siec)||'';if(!n){alert('Malina nie jest teraz podłączona do żadnego Wi-Fi jako klient.');return}
 const l=$('wdom').value.split(',').map(x=>x.trim()).filter(x=>x);if(!l.includes(n))l.push(n);$('wdom').value=l.join(', ');ustWys()}
let wysW=false;
function pokazWys(w){if(!w)return;if(!wysW&&document.activeElement!=$('wdom')&&document.activeElement!=$('wtryb')){$('wtryb').value=w.tryb;$('wdom').value=w.dom||'';wysW=true}
 $('wdomw').style.display=$('wtryb').value=='dom'?'':'none';
 const dom=(w.dom||'').split(',').map(x=>x.trim()).filter(x=>x);
 $('wsiec').innerHTML=(w.skonf?'':'<b class="zle">Brak sync.conf – wysyłka nieskonfigurowana.</b><br>')+'Wi-Fi maliny: <b>'+esc(w.siec||'brak (własna sieć / kabel)')+'</b>'+(w.tryb=='dom'?(dom.includes(w.siec)?' – <b class="ok">dom, wysyła</b>':' – poza domem, wysyła tylko kolejkę'):'')+
  (w.kolejka?' · w kolejce: <b>'+w.kolejka+'</b>':'')+(w.log?'<br><small>'+esc(w.log)+'</small>':'')}
function sesje(){fetch('/sesje').then(r=>r.json()).then(l=>{$('sd').innerHTML='';otw='';const g={};_ses={};
 for(const x of l){const b=x.bud||'(bez nazwy budynku)';(g[b]=g[b]||[]).push(x);_ses[x.n]=x}
 $('budl').innerHTML=Object.keys(g).filter(b=>b[0]!='(').map(b=>'<option value="'+esc(b).replace(/"/g,'&quot;')+'">').join('');
 const B=Object.keys(g);window._bud=B;
 $('sl').innerHTML=B.length?B.map((b,bi)=>{const w=g[b],sum=k=>w.reduce((a,x)=>a+x[k],0),o=rozw[b],okN=w.filter(x=>x.kopia.k=='ok').length;
  return '<div class="r" style="background:#1c2430;padding:8px;border-radius:8px;margin-top:6px"><span onclick="rozw[_bud['+bi+']]=!rozw[_bud['+bi+']];sesje()"><b>'+(o?'▾ ':'▸ ')+esc(b)+'</b> · <b class="'+(okN==w.length?'ok':okN?'uw':'zle')+'">na serwerze '+okN+'/'+w.length+'</b><br>'+
   'nagrań: '+w.length+' · '+sum('mb').toFixed(1)+' MB · pomieszczeń: '+sum('pom')+' · grzejników: '+sum('grz')+' · okien/drzwi: '+sum('okn')+' · opraw: '+sum('opraw')+(sum('w')?' · '+sum('w')+' W':'')+'</span>'+
   (b[0]=='('?'':'<button style="background:#933" onclick="usunBud('+bi+')">Usuń budynek</button>')+'</div>'+
   (o?w.slice().sort((a,c)=>c.n.localeCompare(a.n)).map(x=>
   '<div class="r" style="padding-left:6px">'+(x.aktywna?'<span style="flex:0 0 26px"></span>':'<input type="checkbox" style="flex:0 0 26px;width:26px;height:26px" '+(ZW.has(x.n)?'checked ':'')+'data-n="'+esc(x.n)+'" onchange="zazn(this.dataset.n,this.checked)">')+
   '<span><b>'+esc(x.kond||x.n)+'</b> · '+x.data+(x.aktywna?' · <b class="ok">NAGRYWA</b>':'')+' · '+kopTxt(x.kopia)+'<br>'+x.mb+' MB'+(x.czuj?' · '+x.czuj:'')+' · znaczniki: '+x.zn+' · pomieszczenia: '+x.pom+' · grzejniki: '+x.grz+' · okna: '+x.okn+(x.w?' · '+x.w+' W':'')+'</span>'+
   '<button data-n="'+encodeURIComponent(x.n)+'" onclick="sesja(this.dataset.n)">Podgląd</button>'+
   (x.aktywna?'':'<button data-n="'+encodeURIComponent(x.n)+'" style="background:#933" onclick="usun(this.dataset.n)">Usuń</button>')+'</div>').join(''):'')}).join(''):'brak zapisanych danych';
 zazn('',false)})}
function usunBud(bi){const b=_bud[bi],nie=Object.values(_ses).filter(x=>(x.bud||'(bez nazwy budynku)')==b&&!x.aktywna&&x.kopia.k!='ok').length;
 if(!confirm('Usunąć z karty WSZYSTKIE nagrania budynku\n'+b+' ?\n\n'+(nie?'UWAGA: '+nie+' nagr. NIE MA w całości na serwerze – przepadną bezpowrotnie!':'Wszystkie nagrania są na serwerze – kopia zostaje.')))return;
 if(!confirm('Na pewno usunąć cały budynek „'+b+'”? Tego nie da się cofnąć.'))return;cmd('usun_budynek?b='+encodeURIComponent(b),sesje)}
function sesja(n){fetch('/sesja?n='+n).then(r=>r.json()).then(t=>{if(t.blad){alert(t.blad);return}podgl=t;
 const prz='<button onclick="';
 $('sd').innerHTML='<b>'+esc(t.n)+'</b><pre>'+esc(t.info)+'</pre><b>Pomieszczenia ('+t.pom.length+')</b>'+
 (t.pom.map((p,i)=>'<div class="r"><span>'+p.godz+' '+(p.kond?'['+esc(p.kond)+'] ':'')+'<b>'+esc(p.nr)+'</b> – '+opisPom(p)+(p.uwagi?'<br>'+esc(p.uwagi):'')+'</span>'+
  prz+'edPom('+i+')">Edytuj</button>'+prz+'usPom('+i+')" style="background:#933">Usuń</button></div>').join('')||'<div>brak</div>')+
 '<br><b>Grzejniki ('+(t.grz||[]).length+')</b>'+
 ((t.grz||[]).map((g,i)=>'<div class="r"><span>'+g.godz+' '+(g.kond?'['+esc(g.kond)+'] ':'')+'<b>'+esc(g.nr)+'</b> – '+opisGrz(g)+(g.uwagi?'<br>'+esc(g.uwagi):'')+'</span>'+
  prz+'edGrz('+i+')">Edytuj</button>'+prz+'usGrz('+i+')" style="background:#933">Usuń</button></div>').join('')||'<div>brak</div>')+
 '<br><b>Zdjęcia ('+(t.foto||[]).length+')</b><div>'+((t.foto||[]).map(p=>'<a href="/foto?n='+encodeURIComponent(t.n)+'&p='+p+'" target="_blank" style="color:#9cf;display:inline-block;padding:6px 8px 6px 0">'+p.slice(5,7)+':'+p.slice(7,9)+':'+p.slice(9,11)+'</a>').join(' ')||'brak')+'</div>'+
 '<br><b>Okna i drzwi zewn. ('+(t.okn||[]).length+')</b>'+
 ((t.okn||[]).map((o,i)=>'<div class="r"><span>'+o.godz+' '+(o.kond?'['+esc(o.kond)+'] ':'')+'<b>'+esc(o.nr)+'</b> – '+opisOkn(o)+(o.uwagi?'<br>'+esc(o.uwagi):'')+'</span>'+
  prz+'edOkn('+i+')">Edytuj</button>'+prz+'usOkn('+i+')" style="background:#933">Usuń</button></div>').join('')||'<div>brak</div>')+
 '<br><b>Znaczniki</b>'+(t.znaczniki.map((z,i)=>'<div class="r"><span'+(z.sys?' style="color:#888"':'')+'>'+z.godz+' '+esc(z.opis)+'</span>'+
  (z.sys?'':prz+'edZn('+i+')">Edytuj</button>'+prz+'usZn('+i+')" style="background:#933">Usuń</button>')+'</div>').join('')||'<div>brak</div>');
 if(otw!=t.n){otw=t.n;$('sd').scrollIntoView({behavior:'smooth'})}})}
function usun(n){const nz=decodeURIComponent(n),x=_ses[nz],ok=x&&x.kopia.k=='ok';
 if(!confirm('Usunąć z karty sesję\n'+nz+' ?\n\n'+(ok?'Całe nagranie jest na serwerze – kopia zostaje.':'UWAGA: tego nagrania NIE MA w całości na serwerze ('+(x?kopTxt(x.kopia).replace(/<[^>]+>/g,''):'?')+') – przepadnie bezpowrotnie!\nNajpierw „Wyślij zaznaczone”.')))return;
 if(!confirm('Na pewno? Tego nie da się cofnąć.'))return;cmd('usun?n='+n,sesje)}
let sel=null,ostS=null;
c.addEventListener('click',ev=>{if(!ostS||!ostS.nagrywa||(ostS.tryb_l2&&$('widok').value!='plaster')){return}const r=c.getBoundingClientRect(),R=+$('zas').value,sk=Math.min(r.width,r.height)/2/R;
 let x=(ev.clientX-r.left-r.width/2)/sk,y=(r.height/2-(ev.clientY-r.top))/sk,najl=null,dm=0.35;
 for(const p of ostS.obrot||[]){const a=p[0]*Math.PI/180,d=p[1]/1000,dd=Math.hypot(d*Math.sin(a)-x,d*Math.cos(a)-y);if(dd<dm){dm=dd;najl=p}}
 sel=najl?{kat:najl[0],odl:najl[1],lid:true}:{kat:(Math.atan2(x,y)*180/Math.PI+360)%360,odl:Math.round(Math.hypot(x,y)*1000),lid:false};
 $('pkt').style.display='block';$('pktet').textContent='Punkt: '+(sel.odl/1000).toFixed(2)+' m od skanera, kierunek '+sel.kat.toFixed(0)+'°'+(sel.lid?' (przyciągnięty do pomiaru)':' (wolne miejsce)');wibr()});
function zapPkt(){if(!sel)return;const o=($('popis').value||'punkt')+($('psr').value?' Ø'+$('psr').value:'');
 cmd('znacznik?opis='+encodeURIComponent('PUNKT kat='+sel.kat.toFixed(1)+' odl='+sel.odl+' '+o),()=>{sel=null;$('pkt').style.display='none';$('psr').value='';$('popis').value='';wibr()})}
let obr={a:0,b:0.55},drag=null;   // a = obrot wokol pionu, b = patrzenie z gory (0 = z boku, 1,5 = z gory)
c.addEventListener('pointerdown',e=>{if($('widok').value=='3d'&&ostS&&ostS.tryb_l2){drag={x:e.clientX,y:e.clientY};c.setPointerCapture(e.pointerId)}});
c.addEventListener('pointermove',e=>{if(!drag)return;obr.a+=(e.clientX-drag.x)*0.01;obr.b=Math.max(0,Math.min(1.5,obr.b+(e.clientY-drag.y)*0.01));drag={x:e.clientX,y:e.clientY};rys(ostS)});
c.addEventListener('pointerup',()=>{drag=null});c.style.touchAction='pan-y';
function kolZ(z){const t=Math.max(0,Math.min(1,(z+220)/320));return 'hsl('+Math.round(240-240*t)+',90%,55%)'}
function rys3(s){const dp=devicePixelRatio||1,W=c.width=c.clientWidth*dp,H=c.height=c.clientHeight*dp;
 const R=+$('zas').value,sk=Math.min(W,H)/2/R/100,cx=W/2,cy=H/2,p=s.p3||[],k=2*dp,w=$('widok').value;
 g.fillStyle='#000';g.fillRect(0,0,W,H);g.strokeStyle='#263';g.fillStyle='#484';g.lineWidth=1;g.font=11*dp+'px sans-serif';
 if(w=='gora'){for(let r=1;r<=R;r+=(R>6?(R>12?5:2):1)){g.beginPath();g.arc(cx,cy,r*sk*100,0,7);g.stroke();g.fillText(r+' m',cx+3,cy-r*sk*100+12*dp)}
  const q=p.slice().sort((u,v)=>u[2]-v[2]);
  for(const t of q){g.fillStyle=kolZ(t[2]);g.fillRect(cx-t[1]*sk-k/2,cy-t[0]*sk-k/2,k,k)}}
 else{const ca=Math.cos(obr.a),sa=Math.sin(obr.a),cb=Math.cos(obr.b),sb=Math.sin(obr.b),f=R*100*2.5;
  const pr=(x,y,z)=>{const X=-y*ca-x*sa,Y=x*ca-y*sa,Zr=z*cb+Y*sb,D=Y*cb-z*sb+f;return[cx+X*sk*f/D,cy-Zr*sk*f/D-0.12*H,D]};
  g.strokeStyle='#263';g.beginPath();for(let r=-R;r<=R;r++){let a=pr(r*100,-R*100,-180),b=pr(r*100,R*100,-180);g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1]);a=pr(-R*100,r*100,-180);b=pr(R*100,r*100,-180);g.moveTo(a[0],a[1]);g.lineTo(b[0],b[1])}g.stroke();
  const q=p.map(t=>{const v=pr(t[0],t[1],t[2]);return[v[0],v[1],v[2],t[2]]}).sort((u,v)=>v[2]-u[2]);
  for(const t of q){if(t[2]<=0)continue;g.fillStyle=kolZ(t[3]);g.fillRect(t[0]-k/2,t[1]-k/2,k,k)}
  const o=pr(0,0,0),n=pr(60,0,0);g.strokeStyle='#f33';g.lineWidth=2*dp;g.beginPath();g.moveTo(o[0],o[1]);g.lineTo(n[0],n[1]);g.stroke()}
 g.fillStyle='#f33';if(w=='gora'){g.beginPath();g.moveTo(cx,cy-9*dp);g.lineTo(cx-5*dp,cy+5*dp);g.lineTo(cx+5*dp,cy+5*dp);g.fill()}
 g.fillStyle='#aaa';g.fillText(p.length+' pkt · niebieski = podłoga, czerwony = sufit'+(w=='3d'?' · przeciągnij, by obrócić':''),6*dp,H-8*dp)}
try{const w=localStorage.getItem('widok');if(w)$('widok').value=w}catch(e){}
let kamOn=false;try{kamOn=localStorage.getItem('kam')=='1'}catch(e){}
function kamPrz(){kamOn=!kamOn;try{localStorage.setItem('kam',kamOn?'1':'0')}catch(e){};$('kamw').style.display=kamOn?'':'none';if(kamOn)kamOdsw()}
function fotoKam(){const b=$('bkf');b.dataset.r=1;b.disabled=true;b.textContent='📸 robię zdjęcie…';
 fetch('/zdjecie_kamera?opis='+encodeURIComponent($('snr').value.trim()),{method:'POST'}).then(r=>r.json()).then(j=>{if(j.blad)alert(j.blad);else{wibr();if(typeof dzw=='function')dzw(1200,60)}})
 .catch(()=>alert('Nie udało się zrobić zdjęcia')).finally(()=>{delete b.dataset.r;b.disabled=false;b.textContent='📸 ZDJĘCIE kamerą plecaka (widok do tyłu)'})}
let kamTrwa=false;
function kamOdsw(){if(!kamOn||kamTrwa)return;kamTrwa=true;fetch('/kamera.jpg?'+Date.now()).then(r=>r.status==200?r.blob():null).then(b=>{const im=$('kamp');
 if(b){const u=URL.createObjectURL(b);im.onload=()=>URL.revokeObjectURL(u);im.src=u;$('kamt').textContent='kamera (do tyłu)'}else $('kamt').textContent='kamera – czekam na obraz…'}).catch(()=>{}).finally(()=>{kamTrwa=false})}
setInterval(kamOdsw,125);
function rys(s){ostS=s;if(s.tryb_l2&&$('widok').value!='plaster'){rys3(s);return}const dp=devicePixelRatio||1,W=c.width=c.clientWidth*dp,H=c.height=c.clientHeight*dp;
 const R=+$('zas').value,sk=Math.min(W,H)/2/R,cx=W/2,cy=H/2;g.fillStyle='#000';g.fillRect(0,0,W,H);
 g.strokeStyle='#263';g.fillStyle='#484';g.lineWidth=1;g.font=11*dp+'px sans-serif';
 for(let r=1;r<=R;r+=(R>6?(R>12?5:2):1)){g.beginPath();g.arc(cx,cy,r*sk,0,7);g.stroke();g.fillText(r+' m',cx+3,cy-r*sk+12*dp)}
 g.beginPath();g.moveTo(cx,0);g.lineTo(cx,H);g.moveTo(0,cy);g.lineTo(W,cy);g.stroke();
 g.fillStyle='#fff';const p=s.obrot||[],k=2*dp;
 for(let i=0;i<p.length;i++){const a=p[i][0]*Math.PI/180,d=p[i][1]/1000;g.fillRect(cx+d*Math.sin(a)*sk-k/2,cy-d*Math.cos(a)*sk-k/2,k,k)}
 if(sel){const a=sel.kat*Math.PI/180,d=sel.odl/1000;g.strokeStyle='#fd0';g.lineWidth=2*dp;g.beginPath();g.arc(cx+d*Math.sin(a)*sk,cy-d*Math.cos(a)*sk,9*dp,0,7);g.stroke()}
 g.fillStyle='#f33';g.beginPath();g.moveTo(cx,cy-9*dp);g.lineTo(cx-5*dp,cy+5*dp);g.lineTo(cx+5*dp,cy+5*dp);g.fill()}
function kl(e,t,k){e.textContent=t;e.className=k||''}
function fmt(t){const m=Math.floor(t/60),s=Math.floor(t%60);return m+':'+(s<10?'0':'')+s}
function odswiez(){fetch('/stan').then(r=>r.json()).then(s=>{rys(s);przekroj(s);
 kopOK=!!(s.kopia&&s.kopia.ok&&s.kopia.wiek<300);$('bud').disabled=s.nagrywa;
 if(!ustW&&s.ust){ustW=true;if(!$('bud').value)$('bud').value=s.ust.budynek||'';if(!$('kon').value)$('kon').value=s.ust.kondygnacja||''}
 if(s.nagrywa&&document.activeElement!=$('kon')&&!$('kon').dataset.e){$('bud').value=s.budynek;$('kon').value=s.kondygnacja;$('kon').dataset.e=1}
 if(!s.nagrywa)delete $('kon').dataset.e;
 kl($('nag'),!s.nagrywa?'stop':s.pauza?'PAUZA':s.prz_faza?'PRZEKRÓJ':s.auto_pauza?'PRZECHYŁ':'● '+fmt(s.czas),!s.nagrywa?'uw':s.pauza?'uw':s.auto_pauza?'zle':'ok');
 $('bpa').textContent=s.pauza?'WZNÓW (plecak założony, stoję w tym samym miejscu)':'PAUZA (zdejmuję plecak / schylam się)';document.body.classList.toggle('nagr',s.nagrywa);$('bpa').style.background=s.pauza?'#1f9d68':'#b70';
 
 $('lidn').textContent='Livox (3D)';$('bkfw').style.display=s.kam_ok?'':'none';if(!$('bkf').dataset.r){$('bkf').disabled=!s.nagrywa;$('bkf').textContent=s.nagrywa?'📸 ZDJĘCIE kamerą plecaka (widok do tyłu)':'📸 ZDJĘCIE kamerą plecaka – dostępne po START'}$('kamb').style.display=s.kam_ok?'':'none';$('kamw').style.display=kamOn&&s.kam_ok?'':'none';$('pmrs').textContent=s.tryb_l2?'1,5':'3';$('przk').style.display=s.tryb_l2?'none':'';$('widok').style.display=s.tryb_l2?'':'none';
 if(s.tryb_l2)kl($('lid'),s.u2_ok?s.u2_hz+' pak./s':'BRAK',s.u2_ok&&s.u2_hz>100?'ok':'zle');else kl($('lid'),s.lidar_ok?s.hz.toFixed(1)+' Hz':'BRAK',s.lidar_ok?'ok':'zle');
 kl($('c_kam'),s.kam_ok?(s.sesja_n?s.kam_hz+' kl./s':'gotowa'):s.kam_wl?'BRAK':'–',s.kam_ok?'ok':s.kam_wl?'zle':'');
 {const g=s.gps||{};kl($('c_gps'),!s.gps_wl?'wył.':!s.gps_ok?'BRAK':g.fix?g.sats+' sat.'+(s.pps_ok?' · PPS':''):'szuka '+(g.sats||0),!s.gps_wl?'':!s.gps_ok?'zle':g.fix?'ok':'uw')}
 kl($('c_sht'),!s.sht_wl?'wył.':s.sht?s.sht[0].toFixed(1)+'° · '+s.sht[1].toFixed(0)+'%':'BRAK',!s.sht_wl?'':s.sht?'ok':'zle');
 kl($('c_skr'),!s.baro_ok?'BRAK':s.temp.toFixed(0)+'°'+(s.bme_h!=null?' · '+s.bme_h.toFixed(0)+'%':''),!s.baro_ok?'zle':s.temp>55||(s.bme_h!=null&&s.bme_h>85)?'zle':s.temp>45?'uw':'ok');$('lid2').textContent=s.pkt_obrot+' pkt/obrót';$('fn').textContent=s.foto||'';
 $('kam').style.display=s.kam_wl?'':'none';if(s.kam_wl)kl($('kams'),s.kam_ok?(s.sesja_n?s.kam_hz+' kl./s · '+s.kam_n+' klatek':'gotowa')+(s.kam_tryb?' · '+s.kam_tryb:''):('BRAK'+(s.kam_blad?' – '+s.kam_blad:'')),s.kam_ok?'ok':'zle');
 $('gpsk').style.display=s.gps_wl?'':'none';if(s.gps_wl){const g=s.gps||{};kl($('gpss'),!s.gps_ok?'BRAK':g.fix?(g.sats+' sat.'+(g.hdop?' · HDOP '+g.hdop.toFixed(1):'')):'szuka ('+(g.sats||0)+' sat.)',!s.gps_ok?'zle':g.fix?'ok':'uw');$('gps2').textContent=(g.fix&&g.lat!=null?g.lat.toFixed(5)+', '+g.lon.toFixed(5)+' · ':'')+(s.pps_ok?'PPS ok':'PPS –')}
 $('shtk').style.display=s.sht_wl?'':'none';if(s.sht_wl){kl($('shts'),s.sht?s.sht[0].toFixed(1)+' °C · '+s.sht[1].toFixed(0)+' %':'BRAK',s.sht?'ok':'zle');$('sht2').textContent='LiDAR: '+(s.temp!=null&&s.wys!==null?s.temp.toFixed(0)+' °C':'–')+(s.bme_h!=null?' · '+s.bme_h.toFixed(0)+' %':'')}
 $('u2').style.display=s.u2_wl?'':'none';if(s.u2_wl){$('u2n').textContent=(s.u2_nazwa||'LiDAR')+' (3D)';var ui=[s.u2_info,s.u2_uwaga?'⚠ '+s.u2_uwaga:''].filter(Boolean).join(' · ');$('u2i').style.display=ui?'':'none';$('u2i').textContent=ui;if(s.u2_spi)kl($('u2s'),'uśpiony (cicho) – ruszy po START','ok');else kl($('u2s'),s.u2_ok&&s.u2_hz>0?s.u2_hz+' pak./s · IMU '+s.u2_imu+'/s'+(s.u2_budz&&!s.nagrywa?' · podgląd '+s.u2_budz+' s':'')+(s.nagrywa&&(s.u2_zgub||s.u2_przerwy.length)?' · ⚠ zgubione '+(s.u2_zgub||0)+', przerwy '+s.u2_przerwy.length:''):(s.u2_ok?'rozkręca się…':'BRAK DANYCH'),s.u2_ok&&s.u2_hz>100&&!(s.nagrywa&&s.u2_zgub)?'ok':'zle');var b=$('u2b');b.style.display=s.nagrywa?'none':'';b.dataset.c=s.u2_budz?'l2budz?spij=1':'l2budz';b.textContent=s.u2_budz?'🔇 Uśpij '+s.u2_kr+' teraz':'🔊 Obudź '+s.u2_kr+' – podgląd na 3 min'}
 if(s.pitch===null&&s.l2_prz!=null){const m=s.l2_prz;kl($('prz'),m.toFixed(1)+'° Livox',m>15?'zle':m>8?'uw':'ok')}else if(s.pitch===null){kl($('prz'),s.tryb_l2?'–':s.imu_wl?'BRAK':'wył.',s.imu_wl&&!s.tryb_l2?'zle':'')}else{const m=s.przechyl;kl($('prz'),m.toFixed(1)+'°'+(s.imu_tryb==='shtp'?' żyro':''),m>15?'zle':m>8?'uw':'ok')}
 $('prz2').textContent=s.max_przechyl.toFixed(1)+'°';
 $('ip').textContent=s.ip?s.ip.split(' ')[0]+':8080':'–';$('p0').textContent=s.pion0[0].toFixed(1)+'° / '+s.pion0[1].toFixed(1)+'°';
 if(s.wys===null){kl($('wys'),s.baro_wl?'BRAK':'wył.',s.baro_wl?'zle':'');$('wys2').textContent=''}else{kl($('wys'),(s.wys>=0?'+':'')+s.wys.toFixed(1)+' m');$('wys2').textContent='temp. '+s.temp.toFixed(0)+' °C'}
 $('roz').textContent=(s.rozmiar/1e6).toFixed(1)+' MB';$('zn').textContent='znaczniki: '+s.znaczniki+(s.prz_nr?' · przekroje: '+s.prz_nr:'');$('ses').textContent=(s.nazwa||'')+(s.nagrywa&&s.kondygnacja?' · kond. '+s.kondygnacja:'');
 kl($('dysk'),(s.wolne/1e9).toFixed(1)+' GB',s.wolne<1e9?'zle':'ok');
 if(!s.kopia){kl($('kop'),'wyłączona');$('kop2').textContent=''}else{const w=s.kopia.wiek,st=w>300;
  if(s.kopia.wynik=='POMIN'){kl($('kop'),s.wysylka&&s.wysylka.tryb=='dom'?'poza domem':'ręcznie','');$('kop2').textContent='nic w kolejce · dane są na karcie'}else{
  kl($('kop'),s.kopia.ok?(st?'brak od '+Math.round(w/60)+' min':'OK'):'BŁĄD',s.kopia.ok&&!st?'ok':s.kopia.ok?'uw':'zle');
  $('kop2').textContent=s.kopia.ok?'ostatnia '+(w<90?w+' s':Math.round(w/60)+' min')+' temu':'sprawdź zasięg i serwer – dane są na karcie'}}
 pokazWys(s.wysylka);
 if(!s.pendrive){kl($('pen'),'wyłączona');$('pen2').textContent=''}else{const p=s.pendrive,st=p.wiek>300;
  kl($('pen'),p.wynik=='BRAK'?'BRAK PENDRIVE':!p.ok?'BŁĄD':st?'brak od '+Math.round(p.wiek/60)+' min':'OK',p.ok&&!st?'ok':'zle');
  $('pen2').textContent=p.ok?'ostatnia '+(p.wiek<90?p.wiek+' s':Math.round(p.wiek/60)+' min')+' temu':'dane są na karcie'}
 $('plista').innerHTML=(s.pom_n?'<b>Pomieszczeń: '+s.pom_sal+', opraw: '+s.pom_opraw+', punktów świetlnych: '+s.pom_pkt+(s.pom_w?', moc: '+s.pom_w+' W':'')+'</b><br>':'')+
  (s.pom||[]).slice().reverse().map(x=>esc(x.nr)+' – '+opisPom(x)).join('<br>');aktN=s.sesja_n||'';$('bed').style.display=aktN?'':'none';
 $('olista').innerHTML=(s.okn_szt?'<b>Okien i drzwi w tej sesji: '+s.okn_szt+'</b><br>':'')+(s.okn||[]).slice().reverse().map(x=>esc(x.nr)+' – '+opisOkn(x)).join('<br>');
 $('glista').innerHTML=(s.grz_szt?'<b>Grzejników w tej sesji: '+s.grz_szt+'</b><br>':'')+(s.grz||[]).slice().reverse().map(x=>esc(x.nr)+' – '+opisGrz(x)).join('<br>');
 $('kom').textContent=s.komunikat||''}).catch(e=>{const m=String(e&&e.message||e);$('kom').textContent=/fetch|network|load failed|JSON/i.test(m)?'Brak połączenia z Raspberry Pi':'Błąd strony (zgłoś): '+m.slice(0,160)})}
let t0=1;try{t0=+localStorage.getItem('tab')||1}catch(e){}tab(t0);setInterval(odswiez,500);odswiez();sesje();
let radarZajety=false;setInterval(()=>{if(radarZajety||document.hidden||!ostS||$('t1').className!='on')return;radarZajety=true;
 fetch('/obrot').then(r=>r.json()).then(j=>{if(ostS){ostS.obrot=j.obrot;rys(ostS)}}).catch(()=>{}).finally(()=>{radarZajety=false})},120);
</script></body></html>"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, kod=200):
        b = json.dumps(obj).encode()
        self.send_response(kod)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(b)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(b)

    def do_GET(self):
        u = urlparse(self.path)
        if u.path == "/obrot":                 # lekki podglad radaru - tylko ostatni obrot (strona pyta ok. 8 razy/s)
            with LOCK:
                o = STAN["obrot"]
            return self._json({"obrot": o})
        if u.path == "/stan":
            teraz = time.time()
            with LOCK:
                s = {k: STAN[k] for k in ("nagrywa", "nazwa", "hz", "pkt_obrot", "yaw", "pitch", "roll",
                                          "max_przechyl", "wys", "temp", "znaczniki", "komunikat", "pauza", "auto_pauza",
                                          "przechyl", "prz_faza", "prz_zostalo", "prz_nr", "prz_wynik", "pmr_faza", "pmr_wynik",
                                          "budynek", "kondygnacja", "ip")}
                s["pion0"] = [round(v, 1) for v in STAN["pion0"]]
                s["imu_tryb"] = STAN.get("imu_tryb", "")
                s["pmr_od"] = round(teraz - STAN["pmr_t"], 1)
                s["obrot"] = STAN["obrot"]
                s["pom"] = STAN["pom"][-5:]
                s["grz"] = STAN["grz"][-5:]
                s["okn"] = STAN["okn"][-4:]
                s["okn_szt"] = sum(x["sztuk"] for x in STAN["okn"])
                s["grz_szt"] = sum(x["sztuk"] for x in STAN["grz"])
                s["sesja_n"] = os.path.basename(STAN["katalog"]) if STAN["nagrywa"] else ""
                s["pom_n"] = len(STAN["pom"])
                s["pom_w"] = round(sum(x.get("moc_razem", 0) for x in STAN["pom"]))
                s["pom_opraw"] = sum(x["opraw"] for x in STAN["pom"])
                s["pom_pkt"] = sum(x["opraw"] * x["punktow"] for x in STAN["pom"])
                s["pom_sal"] = len({x["nr"] for x in STAN["pom"]})
                s["czas"] = time.monotonic() - STAN["t_start"] if STAN["nagrywa"] else 0
                s["rozmiar"] = sum(STAN["bajty"].values())
                s["tryb_l2"] = tryb_l2()
                ost3d = max(STAN["ost"]["l2"], STAN["ost"]["livox"])
                s["p3"] = STAN.get("l2_3d", []) if s["tryb_l2"] and teraz - ost3d < 1.5 else []
                s["l2_prz"] = STAN["l2_prz"] if teraz - STAN["l2_prz_t"] < 3 else None
                s["u2_ok"] = teraz - ost3d < 1.5
                s["u2_wl"] = ARGS.livox != "nie"
                s["u2_nazwa"] = nazwa_3d(); s["u2_kr"] = "Livox"
                li = STAN["livox_info"] if livox_aktywny() else {}
                s["u2_info"] = " · ".join(x for x in (li.get("stan_opis", ""), f"{li['temp_c']:.0f} °C" if "temp_c" in li else "",
                                                      "SN " + li["sn"] if li.get("sn") else "") if x)
                s["u2_uwaga"] = STAN.get("livox_uwaga", "") if livox_aktywny() else ""
                s["u2_hz"], s["u2_imu"] = round(STAN["l2_hz"]), round(STAN["l2_imu_hz"])
                s["u2_zgub"], s["u2_przerwy"], s["u2_kol"] = STAN.get("l2_zgubione"), STAN.get("l2_przerwy") or [], STAN.get("l2_kolejka", 0)
                s["u2_spi"] = bool(STAN["l2_spi"]) and not l2_ma_pracowac()
                s["u2_budz"] = max(0, round(STAN["l2_budz_do"] - time.time()))
                s["kam_wl"] = ARGS.kamera == "tak" or (ARGS.kamera == "auto" and (STAN["kam_ost"] > 0 or STAN["kam_blad"] not in ("", "brak python3-picamera2")))
                s["kam_ok"] = time.time() - STAN["kam_ost"] < 3
                s["kam_hz"], s["kam_n"], s["kam_blad"], s["kam_tryb"] = round(STAN["kam_hz"], 1), STAN["kam_n"], STAN["kam_blad"], STAN.get("kam_tryb", "")
                s["foto"] = STAN["foto"]
                s["imu_ok"] = teraz - STAN["ost"]["imu"] < 1.5
                g = dict(STAN["gps"])
                s["gps_wl"] = not ARGS.bez_gps
                s["gps_ok"] = teraz - STAN["ost"]["gps"] < 3
                s["gps"] = g if g and teraz - g.get("t", 0) < 5 else {}
                s["pps_ok"] = teraz - STAN["pps_t"] < 3
                s["sht_wl"] = not ARGS.bez_sht
                s["sht"] = STAN["sht"] if teraz - STAN["sht_t"] < 5 else None
                s["baro_ok"] = teraz - STAN["ost"]["baro"] < 3
                s["bme_h"] = STAN["bme_h"] if STAN["baro_chip"] == 0x60 and teraz - STAN["ost"]["baro"] < 3 else None
            s["imu_wl"], s["baro_wl"] = not ARGS.bez_imu, not ARGS.bez_baro
            if not s["imu_ok"]:
                s["pitch"] = s["roll"] = None
            if teraz - STAN["ost"]["baro"] > 3:
                s["wys"] = None
            s["wolne"] = shutil.disk_usage(ARGS.katalog).free
            if not s["nagrywa"]:
                s["ust"] = ustawienia()
            s["wysylka"] = stan_wysylki()
            for klucz, plik in (("kopia", ".sync_status"), ("pendrive", ".sync_pendrive")):   # stan kopii (sync.sh)
                s[klucz] = None
                try:
                    with open(os.path.join(ARGS.katalog, plik)) as f:
                        t, wynik = f.read().split()[:2]
                    s[klucz] = {"wiek": int(teraz - int(t)), "ok": wynik in ("OK", "POMIN"), "wynik": wynik}
                except (OSError, ValueError):
                    pass
            self._json(s)
        elif u.path == "/kamera.jpg":          # podglad kamery (strona pyta 1/s, gdy okienko jest wlaczone)
            STAN["kam_podglad_t"] = time.time()
            d = STAN["kam_jpg"] if time.time() - STAN["kam_jpg_t"] < 5 else b""
            if not d:
                self.send_response(204); self.end_headers(); return
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg"); self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(d))); self.end_headers()
            self.wfile.write(d); return
        elif u.path == "/foto":
            qq = parse_qs(u.query)
            kat, plik = sesja_sciezka(qq.get("n", [""])[0]), qq.get("p", [""])[0]
            sc = os.path.join(kat, plik) if kat and re.fullmatch(r"foto_[0-9_]+\.jpg", plik) else ""
            if not sc or not os.path.isfile(sc):
                self._json({"blad": "Nie ma takiego zdjęcia"}, 404)
                return
            with open(sc, "rb") as f:
                b = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        elif u.path == "/typy_okien":
            self._json(typy_okien(parse_qs(u.query).get("b", [""])[0]))
        elif u.path == "/sesje":
            self._json(lista_sesji())
        elif u.path == "/sesja":
            t = sesja_tresc(parse_qs(u.query).get("n", [""])[0])
            self._json(t if t else {"blad": "Nie ma takiej sesji"}, 200 if t else 404)
        elif u.path == "/":
            b = STRONA.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)
        else:
            self._json({"blad": "nie ma takiej strony"}, 404)

    def do_POST(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path == "/start":
            ok = start(q.get("budynek", [""])[0], q.get("kondygnacja", [""])[0])
            self._json({"ok": ok} if ok else {"blad": "Nagrywanie już trwa"})
        elif u.path == "/stop":
            self._json({"ok": stop()})
        elif u.path == "/l2budz":
            STAN["l2_budz_do"] = 0.0 if q.get("spij", [""])[0] == "1" else time.time() + 180
            self._json({"ok": True})
        elif u.path == "/znacznik":
            ok = znacznik(q.get("opis", [""])[0])
            self._json({"ok": ok} if ok else {"blad": "Znacznik działa tylko podczas nagrywania"})
        elif u.path == "/pomieszczenie":
            g = lambda k: q.get(k, [""])[0]
            blad = pomieszczenie(g("nr"), g("typ"), g("punktow"), g("opraw"), g("uwagi"), g("moc"),
                                 n=g("n") or None, idp=g("id") or None, usun=g("usun") == "1")
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/grzejnik":
            g = lambda k: q.get(k, [""])[0]
            blad = grzejnik(g("nr"), g("rodzaj"), g("sztuk"), g("zeberek"), g("szer"), g("dl"), g("uwagi"),
                            n=g("n") or None, idg=g("id") or None, usun=g("usun") == "1")
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/okno":
            g = lambda k: q.get(k, [""])[0]
            blad = okno(g("nr"), g("rodzaj"), g("szer"), g("wys"), g("rama"), g("szyby"), g("sztuk"), g("uwagi"),
                        n=g("n") or None, ido=g("id") or None, usun=g("usun") == "1")
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/znacznik_zmien":
            g = lambda k: q.get(k, [None])[0]
            blad = znacznik_zmien(g("n") or "", g("id") or "", None if g("usun") == "1" else (g("opis") or ""))
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/kondygnacja":
            self._json({"ok": zmien_kondygnacje(q.get("k", [""])[0])})
        elif u.path == "/zdjecie_kamera":
            blad = zdjecie_kamera(q.get("opis", [""])[0])
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/zdjecie":
            try:
                ile = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                ile = 0
            if not 0 < ile <= 8 * 1024 * 1024:
                self._json({"blad": "Zdjęcie jest puste albo za duże (limit 8 MB)"})
                return
            blad = zapisz_zdjecie(self.rfile.read(ile), q.get("opis", [""])[0])
            self._json({"blad": blad} if blad else {"ok": True})
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/usun_budynek":
            self._json({"ok": True, "usunieto": usun_budynek(q.get("b", [""])[0])})
        elif u.path == "/usun":
            blad = usun_sesje(q.get("n", [""])[0])
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path in ("/wyslij_teraz", "/wyslij", "/sprawdz_serwer"):
            # /wyslij?sesje=A,B - wybrane sesje do kolejki; /wyslij_teraz - wszystkie niewyslane; /sprawdz_serwer - tylko stan
            if not stan_wysylki()["skonf"]:
                self._json({"blad": "Kopia na serwer nie jest skonfigurowana (brak sync.conf)"})
            elif u.path == "/sprawdz_serwer":
                wyslij_w_tle(["--stan"])
                self._json({"ok": True})
            else:
                if u.path == "/wyslij":
                    nazwy = [x for x in q.get("sesje", [""])[0].split(",") if x]
                else:
                    nazwy = [x["n"] for x in lista_sesji() if x["kopia"]["k"] != "ok"]
                ile = do_kolejki(nazwy)
                wyslij_w_tle()
                self._json({"ok": True, "kolejka": ile, "dodano": len(nazwy)})
        elif u.path == "/wysylka_ustaw":
            tryb = q.get("tryb", [""])[0]
            if tryb not in TRYBY_WYSYLKI:
                self._json({"blad": "nieznany tryb"})
            else:
                ustawienia({"wysylka_tryb": tryb, "wysylka_dom": czysc(q.get("dom", [""])[0], 200)})
                self._json({"ok": True})
        elif u.path == "/pauza":
            r = pauza()
            self._json({"ok": True, "pauza": r} if r is not None else {"blad": "Pauza działa tylko podczas nagrywania"})
        elif u.path == "/zeruj":
            with LOCK:
                STAN["p0"] = None
            self._json({"ok": True})
        elif u.path == "/pomiar":
            blad = pomiar_pomieszczenia(q.get("nazwa", [""])[0])
            self._json({"blad": blad} if blad else {"ok": True})
        elif u.path == "/zeruj_pion":
            w, blad = zeruj_pion()
            self._json({"blad": blad} if blad else {"ok": True, "pitch0": round(w[0], 1), "roll0": round(w[1], 1)})
        elif u.path == "/wylacz":
            stop()
            self._json({"ok": True})
            subprocess.Popen(["sudo", "poweroff"])
        else:
            self._json({"blad": "nieznane polecenie"}, 404)


def main():
    global ARGS
    ap = argparse.ArgumentParser(description="Rejestrator LiDAR z podgladem WWW")
    ap.add_argument("--imu", default="/dev/ttyACM0")
    ap.add_argument("--imu-baud", type=int, default=115200, help="tylko tryb RVC")
    ap.add_argument("--imu-tryb", default="auto", choices=("auto", "rvc", "shtp"),
                    help="BNO085: shtp = surowy zyroskop (mostek P1), rvc = mostek P0; auto rozpoznaje")
    ap.add_argument("--bez-imu", action="store_true")
    ap.add_argument("--baro-adres", type=lambda x: int(x, 0), default=0x76)
    ap.add_argument("--bez-baro", action="store_true")
    ap.add_argument("--gps", default="/dev/serial0", help="port GPS (ATGM336H na UART maliny)")
    ap.add_argument("--gps-baud", type=int, default=9600)
    ap.add_argument("--bez-gps", action="store_true")
    ap.add_argument("--sht-bus", type=int, default=3, help="szyna I2C czujnika SHT40 (dtoverlay i2c-gpio bus=3, SDA GPIO10, SCL GPIO22)")
    ap.add_argument("--bez-sht", action="store_true")
    ap.add_argument("--wys", dest="l2_wys", type=float, default=1.95, help="wysokosc czujnika nad podloga [m], gdy POMIAR nie widzi podlogi (nadpisywana pomiarem)")
    ap.add_argument("--plaster", dest="l2_plaster", type=float, default=0.25, help="podglad: punkty +- tyle metrow od wysokosci czujnika")
    ap.add_argument("--livox", default="auto", choices=("auto", "tak", "nie"),
                    help="Livox Mid-360S przez Ethernet: auto = nagrywa, gdy czujnik jest podlaczony w chwili START")
    ap.add_argument("--livox-ip", default="auto", help="adres czujnika; auto = z informacji push / wyszukiwania")
    ap.add_argument("--livox-rozgl", default="192.168.2.255", help="adres rozgloszeniowy kabla do wyszukiwania czujnika")
    ap.add_argument("--livox-dane", choices=("cm", "mm"), default="cm",
                    help="format chmury: cm = 16 bit (8 B/pkt, ok. 1,7 MB/s), mm = 32 bit (14 B/pkt, ok. 2,9 MB/s)")
    ap.add_argument("--livox-predkosc", choices=("bez_zmian", "normalna", "wolna"), default="bez_zmian",
                    help="predkosc silnika Mid-360S (klucz 0x0021): wolna = tryb cichszy? - do sprawdzenia")
    ap.add_argument("--kamera", default="auto", choices=("auto", "tak", "nie"),
                    help="Camera Module 3 przy Livoxie (klatki do kolorowania chmury); auto = gdy jest picamera2 i kamera")
    ap.add_argument("--kamera-pole", default="pelne", choices=("pelne", "srodek"), help="pelne = cala matryca (102 x 67 st.), srodek = wycinek (76 x 48 st.)")
    ap.add_argument("--kamera-obrot", type=int, default=180, choices=(0, 180), help="obrot obrazu kamery [st.]; 17.12.2026: docelowe nosidlo - obraz byl do gory nogami, domyslnie 180; 11.12.2026: puszka z kamera w literze O ma zlacze tasmy w dol - 0; 180 = stara puszka (zlacze do gory)")
    ap.add_argument("--kamera-podglad-fps", type=float, default=8.0, help="podglad kamery na stronie (tylko gdy ogladany)")
    ap.add_argument("--kamera-podglad-szer", type=int, default=384, help="szerokosc podgladu kamery [px]")
    ap.add_argument("--kamera-zmiana", type=float, default=6.0, help="klatka do kolorowania, gdy obraz zmienil sie o tyle (sr. roznica jasnosci 0-255)")
    ap.add_argument("--kamera-kat", type=float, default=20.0, help="klatka po obrocie o tyle stopni (zyroskop Livoxa)")
    ap.add_argument("--kamera-droga", type=float, default=0.5, help="klatka po przejsciu ok. tylu metrow (chod z akcelerometru Livoxa)")
    ap.add_argument("--kamera-chod", type=float, default=0.45, help="prog drgan akcelerometru [m/s2], powyzej ktorego uznajemy, ze idziesz")
    ap.add_argument("--kamera-predkosc", type=float, default=0.8, help="przyjmowana predkosc chodu [m/s] do liczenia drogi")
    ap.add_argument("--kamera-max-eksp", type=float, default=3000, help="najdluzszy czas naswietlania [us] (dalej wzmocnienie); 0 = jak w libcamera")
    ap.add_argument("--kamera-max-obrot", type=float, default=25.0, help="przy szybszym obrocie [st./s] klatka czeka (rozmycie), najwyzej 1,5 s")
    ap.add_argument("--kamera-max-przerwa", type=float, default=5.0, help="na postoju klatka do kolorowania najwyzej co tyle sekund")
    ap.add_argument("--kamera-fps", type=float, default=2.0, help="klatek na sekunde (Pi 3B+: do ok. 2)")
    ap.add_argument("--kamera-rozm", default="1536x864", help="rozdzielczosc klatek; 8.12.2026: zostaje 1536x864 (4 mm na piksel z 3 m - gesciej niz chmura); 2304x1296 daje 2x wieksze pliki")
    ap.add_argument("--kamera-ostrosc", type=float, default=0.5, help="stala ostrosc w dioptriach (0,5 = 2 m, glebia ok. 1 m - nieskonczonosc)")
    ap.add_argument("--przycisk-start", type=int, default=5, help="GPIO przycisku START (pin 29, drugi styk do GND pin 30); -1 = bez przyciskow")
    ap.add_argument("--przycisk-stop", type=int, default=6, help="GPIO przycisku STOP (pin 31, drugi styk do GND pin 30)")
    ap.add_argument("--przycisk-stop-s", type=float, default=1.0, help="STOP dziala po przytrzymaniu tylu sekund")
    ap.add_argument("--dioda-zielona", type=int, default=13, help="GPIO zielonej diody NAGRYWA (pin 33, GND pin 34; rezystor 330 R); -1 = bez diod")
    ap.add_argument("--dioda-czerwona", type=int, default=19, help="GPIO czerwonej diody STOP / gotowy (pin 35, GND pin 39; rezystor 330 R)")
    ap.add_argument("--katalog", default=os.path.expanduser("~/skany"))
    ap.add_argument("--port", type=int, default=8080)
    ARGS = ap.parse_args()
    os.makedirs(ARGS.katalog, exist_ok=True)
    wczytaj_pion0()
    watki = [(watek_flush, ()), (adres_ip, ()), (watek_zegar, ())]
    if not ARGS.bez_imu:
        watki.append((watek_imu, (ARGS.imu, ARGS.imu_baud)))
    if not ARGS.bez_baro:
        watki.append((watek_baro, (ARGS.baro_adres,)))
    if not ARGS.bez_gps:
        watki += [(watek_gps, (ARGS.gps, ARGS.gps_baud)), (watek_pps, ())]
    if not ARGS.bez_sht:
        watki.append((watek_sht40, (ARGS.sht_bus,)))
    if ARGS.livox != "nie":
        watki.append((watek_livox, ()))
    if ARGS.kamera != "nie":
        watki.append((watek_kamera, ()))
    if ARGS.przycisk_start >= 0:
        watki.append((watek_przyciski, (ARGS.przycisk_start, ARGS.przycisk_stop, ARGS.przycisk_stop_s)))
    if ARGS.dioda_zielona >= 0:
        watki.append((watek_diody, (ARGS.dioda_zielona, ARGS.dioda_czerwona)))
    for f, a in watki:
        threading.Thread(target=f, args=a, daemon=True).start()
    try:
        srv = ThreadingHTTPServer(("0.0.0.0", ARGS.port), Handler)
    except OSError as e:
        sys.exit(f"Nie moge otworzyc portu {ARGS.port}: {e}\n"
                 "Prawdopodobnie dziala juz inna kopia rejestratora. Zamknij ja: pkill -9 -f skan_web.py\n"
                 "(albo, przy wlaczonym autostarcie: sudo systemctl stop skaner)")
    print(f"Podglad: http://<adres-IP>:{ARGS.port}   (Ctrl+C konczy)")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    KONIEC.set()
    stop()


if __name__ == "__main__":
    main()
