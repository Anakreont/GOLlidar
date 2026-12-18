#!/usr/bin/env python3
"""Przegladarka pomiarow LiDAR na serwerze (Dell) - tylko siec lokalna.

Pokazuje nagrania z LIDAR_DIR pogrupowane budynek -> dzien (albo kondygnacja) -> sesja: mape z warstwami (sciany, chmura punktow,
trasa, zdjecia, przekroje, punkty, notatki), zdjecia, znaczniki, inwentaryzacje (oprawy, grzejniki, okna) i pliki (DXF).
Mapy licza sie same w tle po zakonczeniu sesji (mapa/przetworz.py), mozna tez wymusic przyciskiem.

Uruchomienie:  python3 przegladarka.py [--port 8150] [--katalog ~/skany-lidar]
Odpowiada tylko klientom z adresow prywatnych (siec domowa, localhost).
"""
import shlex, array, argparse, hashlib, hmac, secrets, ipaddress, json, os, queue, re, shutil, struct, subprocess, sys, threading, time, types
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

TU = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(TU)
sys.modules.setdefault('serial', types.SimpleNamespace(Serial=None, SerialException=Exception))
sys.path.insert(0, REPO)
import skan_web as SW          # tylko funkcje czytajace CSV inwentaryzacji

ARGS = None
SESJA_RE = re.compile(r'^[A-Za-z0-9_+\-]{1,100}$')
PLIK_RE = re.compile(r'^((_wynik|_porownanie|_wynik/l2|_wynik/l2/petle)/)?[A-Za-z0-9_\-]{1,60}\.(jpg|csv|txt|bin|dxf|png|json|obj|log|pcd|npz|stl|ply|xml|las|pdf)$')
KOLEJKA = queue.PriorityQueue()   # (0 = recznie z przycisku, 1 = automat, licznik, sesja)
NR_ZLEC = __import__('itertools').count()
W_TOKU = {}                    # sesja -> 'czeka' | 'liczy'
BLOK = threading.Lock()


def ram_wolny_gb():
    try:
        for l in open('/proc/meminfo'):
            if l.startswith('MemAvailable:'):
                return int(l.split()[1]) / 1024 / 1024
    except OSError:
        pass
    return 99.0


class Limit:
    """Ile ciezkich liczen naraz (mapy, porownania, CAD): do LIDAR_ROWNOLEGLE (domyslnie 1), a kolejne rusza
    tylko, gdy zostaje >= LIDAR_RAM_ZAPAS_GB wolnej pamieci (domyslnie 4 GB). Pierwsze rusza zawsze."""
    def __init__(self):
        self.ile = 0; self.c = threading.Condition()
        self.max = max(1, int(os.environ.get('LIDAR_ROWNOLEGLE', '1')))   # 3 naraz = OOM na Dellu (26.11)
        self.zapas = float(os.environ.get('LIDAR_RAM_ZAPAS_GB', '4'))

    def __enter__(self):
        with self.c:
            while not (self.ile == 0 or (self.ile < self.max and ram_wolny_gb() >= self.zapas)):
                self.c.wait(10)
            self.ile += 1

    def __exit__(self, *a):
        with self.c:
            self.ile -= 1; self.c.notify_all()


LICZ = Limit()                 # mapy: rownolegle, z kontrola pamieci
LICZ_RECZNE = Limit()          # porownanie SLAM i dopasowanie CAD (z przycisku) - osobne miejsce, nie czekaja na mapy
LICZ_RECZNE.max = 1
ENV_DZIECI = dict(os.environ, OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='2', MKL_NUM_THREADS='2')
KOLEJKA_POR = queue.Queue()
W_POR = {}                     # sesja -> 'czeka' | 'liczy' (porownanie z gotowymi SLAM)
METODY_POR = ('carto_imu', 'carto', 'slam_toolbox')


def skrypt_por():
    """Polecenie porownaj z porownanie/instaluj.sh (srodowisko ROS 2 w ~/ros2_slam)."""
    for p in (os.environ.get('LIDAR_POROWNAJ', ''), os.path.expanduser('~/bin/porownaj')):
        if p and os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


def katalog(n):
    if not SESJA_RE.match(n or '') or n.startswith('_'):
        return None
    k = os.path.join(ARGS.katalog, n)
    return k if os.path.isdir(k) else None


def info(k):
    d = {}
    try:
        with open(os.path.join(k, 'info.txt'), encoding='utf-8') as f:
            for l in f:
                if '=' in l:
                    a, b = l.rstrip('\n').split('=', 1); d[a] = b
    except OSError:
        pass
    return d


def rozmiar(p):
    try:
        return os.path.getsize(p)
    except OSError:
        return 0


MIN_DANE = 2000                # ponizej tylu bajtow czujnik uznajemy za niepodlaczony (D500 / L2)


def usun_wynik_2d(k):
    """Usuwa wyniki mapy 2D (D500); mapa L2 (_wynik/l2, liczona dlugo) zostaje."""
    wy = os.path.join(k, '_wynik')
    for p in os.listdir(wy) if os.path.isdir(wy) else []:
        if p == 'l2':
            continue
        q = os.path.join(wy, p)
        shutil.rmtree(q, ignore_errors=True) if os.path.isdir(q) else os.remove(q)


# ----------------------------------------------------------------------------- klatki kamery (kamera_anon.bin)
_KLATKI = {}                  # sciezka -> (rozmiar, mtime, lista (poz, t_ns, dlugosc))


def klatki_kamery(k):
    """Spis klatek z kamera_anon.bin (twarze zamazane przez l2/twarze.py przy liczeniu mapy). Oryginalu kamera.bin
    przegladarka nie pokazuje. Rekord: [czas_ns u64][dlugosc u32][ekspozycja_us u32][ostrosc u16][JPEG]."""
    p = os.path.join(k, 'kamera_anon.bin')
    if not os.path.isfile(p):
        return p, []
    st = os.stat(p)
    c = _KLATKI.get(p)
    if c and c[0] == st.st_size and c[1] == st.st_mtime:
        return p, c[2]
    lista = []
    with open(p, 'rb') as f:
        while True:
            poz = f.tell()
            h = f.read(18)
            if len(h) < 18:
                break
            t, n, _e, _o = struct.unpack('<QIIH', h)
            if poz + 18 + n > st.st_size:
                break
            lista.append((poz, t, n))
            f.seek(n, 1)
    _KLATKI[p] = (st.st_size, st.st_mtime, lista)
    return p, lista


def miniatura_jpg(dane, szer=360):
    try:
        import cv2, numpy as np_
        img = cv2.imdecode(np_.frombuffer(dane, np_.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return dane
        h, w = img.shape[:2]
        if w > szer:
            img = cv2.resize(img, (szer, round(h * szer / w)), interpolation=cv2.INTER_AREA)
        return cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()
    except Exception:
        return dane


def czujniki(k):
    """Ktore LiDAR-y nagraly dane w tej sesji: D500 (lidar.bin) i/lub Unitree L2 (l2.bin)."""
    return {'d500': rozmiar(os.path.join(k, 'lidar.bin')) >= MIN_DANE, 'l2': rozmiar_l2(k) >= MIN_DANE}


def rozmiar_l2(k):
    """Dane LiDAR-u 3D: surowe l2.bin (Unitree L2) / livox.bin (Livox Mid-360S) z rejestratora albo gotowy rosbag l2.bag."""
    return max(rozmiar(os.path.join(k, 'l2.bin')), rozmiar(os.path.join(k, 'livox.bin')), rozmiar(os.path.join(k, 'l2.bag')), rozmiar(os.path.join(k, '_wynik', 'l2', 'chmura.pcd')))


def zrodlo_l2(k):
    """bin = surowe l2.bin z rejestratora, bag = gotowy rosbag (Point-LIO), chmura = import gotowej chmury (bez Point-LIO)."""
    if max(rozmiar(os.path.join(k, 'l2.bin')), rozmiar(os.path.join(k, 'livox.bin'))) >= MIN_DANE:
        return 'bin'
    return 'bag' if rozmiar(os.path.join(k, 'l2.bag')) >= MIN_DANE else 'chmura'


def stan_wyniku(n, k):
    """Stan mapy 2D (D500). Sesja tylko z L2 nie jest pusta - ma stan 'tylko L2' (mapa w zakladce L2)."""
    with BLOK:
        if n in W_TOKU:
            return W_TOKU[n]
    lid = os.path.join(k, 'lidar.bin'); mj = os.path.join(k, '_wynik', 'mapa.json')
    cz = czujniki(k)
    if not cz['d500']:
        pliki = [p for p in (lid, os.path.join(k, 'l2.bin'), os.path.join(k, 'livox.bin')) if os.path.exists(p)]
        if pliki and 'koniec' not in info(k) and time.time() - max(os.path.getmtime(p) for p in pliki) < 600:
            return 'nagrywanie'
        return 'tylko L2' if cz['l2'] else 'brak danych'
    if 'koniec' not in info(k) and time.time() - os.path.getmtime(lid) < 600:
        return 'nagrywanie'
    if os.path.exists(os.path.join(k, '_wynik', 'blad.txt')) and not os.path.exists(mj):
        return 'błąd'
    if os.path.exists(mj):
        if os.path.getmtime(mj) >= os.path.getmtime(lid) and wersja_mapy(mj) >= WERSJA_MAPY:
            return 'gotowe'
        return 'nieaktualna'          # starsza wersja programu albo dane doszly po policzeniu - przelicza tylko recznie
    if os.path.exists(os.path.join(k, '_wynik', 'zatrzymane.txt')):
        return 'zatrzymane'
    return 'do policzenia'


def _wersja_kodu():
    try:
        m = re.search(r'^WERSJA = (\d+)', open(os.path.join(REPO, 'mapa', 'przetworz.py'), encoding='utf-8').read(), re.M)
        return int(m.group(1)) if m else 0
    except OSError:
        return 0


WERSJA_MAPY = _wersja_kodu()     # mapy policzone starsza wersja przetworz.py licza sie od nowa (automat)


def wersja_mapy(mj):
    """Wersja z poczatku mapa.json ({"wersja":N,...}) - bez wczytywania calego pliku."""
    try:
        with open(mj, 'rb') as f:
            m = re.match(rb'\{"wersja":(\d+)', f.read(40))
        return int(m.group(1)) if m else 0
    except OSError:
        return 0


def stan_wysylki(k):
    """Z wysylka.txt (dopisuje malina, sync_http.py): ile bajtow sesja ma na malinie vs. pliki tutaj.
    -> {'proc', 'pelna', 'nagrywa'} albo None (stara malina bez wysylka.txt)."""
    try:
        o = open(os.path.join(k, 'wysylka.txt'), encoding='utf-8').read().strip().splitlines()[-1].split(';')
        oczek, nagr = int(o[1]), o[3] == '1'
    except (OSError, IndexError, ValueError):
        return None
    try:
        us = json.load(open(os.path.join(k, 'usuniete_surowe.json'), encoding='utf-8'))
    except (OSError, ValueError):
        us = {}
    wzor = re.compile(r'^[a-z0-9_]{1,40}\.(csv|txt|bin|jpg)$')
    jest = {p: os.path.getsize(os.path.join(k, p)) for p in os.listdir(k)
            if wzor.match(p) and p != 'wysylka.txt' and os.path.isfile(os.path.join(k, p))}
    for p, r in (us.items() if isinstance(us, dict) else []):
        if p not in jest:
            try:
                jest[p] = int(r)
            except (TypeError, ValueError):
                pass
    tu = sum(jest.values())
    return {'proc': 100 if oczek <= 0 else min(100, int(100 * tu / oczek)), 'pelna': tu >= oczek and not nagr, 'nagrywa': nagr}


def sesje():
    out = []
    pp = postepy()
    for n in sorted(os.listdir(ARGS.katalog), reverse=True):
        k = katalog(n)
        if not k:
            continue
        i = info(k)
        pliki = os.listdir(k)
        rozm = sum(os.path.getsize(os.path.join(k, p)) for p in pliki if os.path.isfile(os.path.join(k, p)))
        czas = None
        try:
            from datetime import datetime
            if 'start' in i and 'koniec' in i:
                czas = (datetime.fromisoformat(i['koniec']) - datetime.fromisoformat(i['start'])).total_seconds()
        except ValueError:
            pass
        start = i.get('start', '')[:16].replace('T', ' ')
        if not start and n[:8].isdigit():
            start = f'{n[:4]}-{n[4:6]}-{n[6:8]} {n[9:11]}:{n[11:13]}'
        cz = czujniki(k)
        out.append({'n': n, 'budynek': i.get('budynek') or '(bez nazwy)', 'kondygnacja': i.get('kondygnacja') or '–',
                    'start': start, 'dzien': start[:10], 'godz': start[11:16], 'czas_s': czas, 'mb': round(rozm / 1e6, 1),
                    'foto': sum(p.startswith('foto_') for p in pliki), 'stan': stan_wyniku(n, k), 'postep': pp.get(n),
                    'd500': cz['d500'], 'l2': cz['l2'], 'l2_stan': stan_l2(n, k)['stan'] if cz['l2'] else None, 'l2_postep': postep_l2(n, k) if cz['l2'] else None,
                    'wysylka': stan_wysylki(k),
                    'odebrano': max((os.path.getmtime(os.path.join(k, p)) for p in pliki if p.endswith('.bin')), default=0)})
    return out


def znaczniki(k):
    out = []
    t0 = None
    try:
        with open(os.path.join(k, 'lidar.bin'), 'rb') as f:
            import struct
            t0 = struct.unpack('<Q', f.read(8))[0]
    except (OSError, Exception):
        pass
    p = os.path.join(k, 'znaczniki.txt')
    if os.path.exists(p):
        for l in open(p, encoding='utf-8'):
            z = l.rstrip('\n').split('\t')
            if len(z) >= 2 and z[0].isdigit():
                out.append({'t': round((int(z[0]) - t0) / 1e9, 1) if t0 else None,
                            'godz': time.strftime('%H:%M:%S', time.localtime(int(z[0]) / 1e9)),
                            'opis': z[1], 'wys': z[2] if len(z) > 2 else ''})
    return out


W_START = {}                   # sesja -> czas rozpoczecia liczenia mapy
PROC = {}                      # (rodzaj, sesja) -> Popen - do zatrzymywania z przegladarki
ZATRZ = set()                  # (rodzaj, sesja) zatrzymane recznie


def uruchom(klucz, cmd, **kw):
    """Jak subprocess.run, ale proces (z dziecmi - wlasna grupa) da sie zatrzymac przyciskiem."""
    if kw.pop('capture_output', False):
        kw['stdout'] = subprocess.PIPE; kw['stderr'] = subprocess.PIPE
    p = subprocess.Popen(cmd, start_new_session=True, **kw)
    with BLOK:
        PROC[klucz] = p
    try:
        out, err = p.communicate()
    finally:
        with BLOK:
            PROC.pop(klucz, None)
    return subprocess.CompletedProcess(cmd, p.returncode, out, err)


def zatrzymaj(n):
    """Zatrzymuje wszystko dla sesji: liczenie mapy, porownanie, dopasowanie CAD, kawalki; usuwa z kolejki."""
    import signal
    ile = 0
    with BLOK:
        for rodz in ('mapa', 'por', 'cad', 'kaw', 'l2', 'pom', 'uloz', 'zloz'):
            p = PROC.get((rodz, n))
            if p:
                ZATRZ.add((rodz, n))
                try:
                    os.killpg(p.pid, signal.SIGKILL); ile += 1
                except OSError:
                    pass
        if W_TOKU.get(n) == 'czeka':
            W_TOKU.pop(n); ile += 1
        if W_POR.get(n) == 'czeka':
            W_POR.pop(n); ile += 1
        if W_CAD.get(n) == 'czeka':
            W_CAD.pop(n); ile += 1
        if W_L2.get(n) == 'czeka':
            W_L2.pop(n); ile += 1
    return ile

def zatrzymaj_i_czekaj(n, limit=20.0):
    """Zatrzymuje liczenie sesji i czeka, az watki skoncza sprzatanie (zapis znacznika zatrzymania), zeby
    po przeniesieniu katalogu do kosza nic juz do niego nie pisalo. True gdy sesja jest wolna."""
    koniec = time.time() + limit
    while time.time() < koniec:
        zatrzymaj(n)
        with BLOK:
            zajeta = (n in W_TOKU or n in W_POR or n in W_CAD or n in W_KAW or n in W_L2 or n in W_POM
                      or any(kl[1] == n for kl in PROC))
        if not zajeta:
            return True
        time.sleep(0.3)
    return False


def do_kosza(n):
    """Przenosi sesje do kosza, najpierw zatrzymujac jej liczenie. Zwraca komunikat bledu albo None."""
    if wzorcowe(katalog(n)):
        return 'nagranie wzorcowe (chronione) - najpierw zdejmij oznaczenie w „Usuń surowe nagrania”'
    if not zatrzymaj_i_czekaj(n):
        return 'nie udalo sie zatrzymac liczenia tej sesji - sprobuj za chwile'
    k = os.path.join(ARGS.katalog, n)
    if not os.path.isdir(k):
        return None
    kosz = os.path.join(ARGS.katalog, '_kosz'); os.makedirs(kosz, exist_ok=True)
    cel = os.path.join(kosz, n)
    if os.path.exists(cel):
        cel += time.strftime('_%Y%m%d%H%M%S')
    shutil.move(k, cel)
    return None


TEMPO_DOM = 6.0                # s liczenia na 1 MB lidar.bin, zanim zmierzymy na Dellu


def mb_lidar(k):
    try:
        return os.path.getsize(os.path.join(k, 'lidar.bin')) / 1e6
    except OSError:
        return 0.0


def _plik_tempa():
    return os.path.join(ARGS.katalog, '_tempo.json')


def zapisz_tempo(dt, mb):
    if mb < 1 or dt < 5: return
    try:
        T = json.load(open(_plik_tempa()))
    except (OSError, ValueError):
        T = []
    T = (T + [round(dt / mb, 2)])[-20:]
    try:
        json.dump(T, open(_plik_tempa(), 'w'))
    except OSError:
        pass


def tempo():
    try:
        T = sorted(json.load(open(_plik_tempa())))
        return T[len(T) // 2] if T else TEMPO_DOM
    except (OSError, ValueError):
        return TEMPO_DOM


ETAPY = {'dekodowanie': 0.02, 'zszywanie': 0.72, 'przekroje': 0.85, 'eksport': 0.92}


def ulamek(k):
    """Postep liczenia mapy z ostatniej linii 'POSTEP ...' w _wynik/log.txt (0..1)."""
    try:
        with open(os.path.join(k, '_wynik', 'log.txt'), 'rb') as f:
            f.seek(0, 2); f.seek(max(0, f.tell() - 6000))
            ost = [l for l in f.read().decode('utf-8', 'replace').splitlines() if l.startswith('POSTEP ')]
    except OSError:
        return 0.0
    if not ost: return 0.0
    p = ost[-1].split()
    if p[1] == 'mapa' and '/' in p[2]:
        i, n = p[2].split('/'); return 0.05 + 0.65 * int(i) / max(1, int(n))
    return ETAPY.get(p[2], 0.0) if p[1] == 'etap' and len(p) > 2 else 0.0


def postepy():
    """{sesja: {'proc', 'eta_s', 'poz'}} - liczone mapy i kolejka (szacunek z tempa na Dellu)."""
    teraz = time.time(); tp = tempo(); out = {}
    with BLOK:
        bieg = dict(W_START); czek = {n for n, s_ in W_TOKU.items() if s_ == 'czeka'}
    wolne = 0.0
    for n, t0 in bieg.items():
        k = katalog(n)
        if not k: continue
        f = ulamek(k); el = teraz - t0; szac = mb_lidar(k) * tp
        calosc = el / f if f >= 0.1 else max(szac, el * 1.1)
        eta = max(0.0, calosc - el)
        out[n] = {'proc': round(100 * f), 'eta_s': round(eta)}
        wolne = max(wolne, eta)
    kol = []
    for pr, nr, n in sorted(list(KOLEJKA.queue)):
        if n in czek and n not in kol: kol.append(n)
    acc = wolne
    for i, n in enumerate(kol):
        k = katalog(n)
        d = mb_lidar(k) * tp if k else 0
        acc += d
        out[n] = {'poz': i + 1, 'eta_s': round(acc)}
    return out


def pracownik():
    while True:
        _, _, n = KOLEJKA.get()
        k = katalog(n)
        with BLOK:
            if W_TOKU.get(n) != 'czeka':     # duplikat (przesuniete recznie na poczatek) albo juz policzone
                continue
            if not k:
                W_TOKU.pop(n, None); continue
        os.makedirs(os.path.join(k, '_wynik'), exist_ok=True)
        log = os.path.join(k, '_wynik', 'log.txt')
        with LICZ:
            with BLOK:
                W_TOKU[n] = 'liczy'; W_START[n] = time.time()
            with open(log, 'w') as f:
                r = uruchom(('mapa', n), [sys.executable, os.path.join(REPO, 'mapa', 'przetworz.py'), k], stdout=f, stderr=subprocess.STDOUT, env=ENV_DZIECI)
        with BLOK:
            dt = time.time() - W_START.pop(n, time.time())
        if r.returncode == 0:
            zapisz_tempo(dt, mb_lidar(k))
        blad = os.path.join(k, '_wynik', 'blad.txt')
        with BLOK:
            stop = ('mapa', n) in ZATRZ; ZATRZ.discard(('mapa', n))
        if stop:                                  # zatrzymane recznie - automat tego nie ponawia
            open(os.path.join(k, '_wynik', 'zatrzymane.txt'), 'w').write(time.strftime('%Y-%m-%d %H:%M'))
        elif r.returncode != 0:
            with open(log, errors='replace') as f, open(blad, 'w') as g:
                if r.returncode in (-9, 137):
                    g.write('Proces zabity przez system - zabraklo pamieci (OOM). Przelicz, gdy nic innego sie nie liczy.\n\n')
                g.write(f.read()[-3000:])
        elif os.path.exists(blad):
            os.remove(blad)
        with BLOK:
            W_TOKU.pop(n, None)


def pracownik_por():
    while True:
        n, metody = KOLEJKA_POR.get()
        k = katalog(n)
        sk = skrypt_por()
        if not k or not sk:
            with BLOK:
                W_POR.pop(n, None)
            continue
        wy = os.path.join(k, '_porownanie'); os.makedirs(wy, exist_ok=True)
        blad = os.path.join(wy, 'blad.txt')
        if os.path.exists(blad):
            os.remove(blad)
        with LICZ_RECZNE:
            with BLOK:
                W_POR[n] = 'liczy'
            with open(os.path.join(wy, 'przebieg.log'), 'w') as f:
                r = uruchom(('por', n), [sk, k, '--metody', ','.join(metody)], stdout=f, stderr=subprocess.STDOUT)
        with BLOK:
            stop = ('por', n) in ZATRZ; ZATRZ.discard(('por', n))
        if r.returncode != 0 and not stop:
            with open(os.path.join(wy, 'przebieg.log'), errors='replace') as f, open(blad, 'w') as g:
                g.write(f.read()[-3000:])
        with BLOK:
            W_POR.pop(n, None)


KOLEJKA_CAD = queue.Queue()
W_CAD = {}                     # sesja -> 'czeka' | 'liczy' (dopasowanie do rzutu CAD)


def katalog_cad(b):
    return os.path.join(ARGS.katalog, '_cad', re.sub(r'[^A-Za-z0-9_+\-]', '_', b or '') or '_')


def ustawienia_cad(b):
    p = os.path.join(katalog_cad(b), 'cad.json')
    try:
        return json.load(open(p, encoding='utf-8'))
    except (OSError, ValueError):
        return None


def numer_pietra(nazwa):
    """'-2 segment' -> -2, 'Parter 1' -> 0, '1 pietro segment 2' -> 1, '2 piętro' -> 2; inaczej None."""
    t = (nazwa or '').strip().lower()
    if t.startswith('parter'):
        return 0
    m = re.match(r'^\s*([+-]?\d+)', t)
    return int(m.group(1)) if m else None


def pracownik_cad():
    while True:
        n, klaster, zrodlo = KOLEJKA_CAD.get()
        k = katalog(n)
        if k:
            wy = os.path.join(k, '_wynik'); os.makedirs(wy, exist_ok=True)
            blad = os.path.join(wy, 'cad_blad.txt')
            if os.path.exists(blad): os.remove(blad)
            b_ = info(k).get('budynek', '')
            cmd = [sys.executable, os.path.join(REPO, 'mapa', 'dopasuj_cad.py'), k, katalog_cad(b_), '--zrodlo', zrodlo]
            if klaster is not None: cmd += ['--klaster', str(klaster)]
            else:                                     # podpowiedz kondygnacji z nazw sesji budynku ("-2 segment", "Parter", "1 pietro")
                f = numer_pietra(info(k).get('kondygnacja', ''))
                wsz = sorted({x for x in (numer_pietra(s_['kondygnacja']) for s_ in sesje() if s_['budynek'] == b_) if x is not None}, reverse=True)
                if f is not None and wsz:
                    cmd += ['--pietro', str(f), '--pietra', ','.join(map(str, range(wsz[0], wsz[-1] - 1, -1)))]
            with LICZ_RECZNE:
                with BLOK:
                    W_CAD[n] = 'liczy'
                r = uruchom(('cad', n), cmd, capture_output=True, text=True)
            with open(os.path.join(wy, 'cad_log.txt'), 'w') as f:
                f.write((r.stdout or '') + (r.stderr or ''))
            with BLOK:
                stop = ('cad', n) in ZATRZ; ZATRZ.discard(('cad', n))
            if r.returncode != 0 and not stop:
                with open(blad, 'w') as f:
                    f.write((r.stdout + r.stderr)[-3000:])
        with BLOK:
            W_CAD.pop(n, None)


W_KAW = {}                     # sesja -> 'liczy' (ciecie mapy na kawalki do recznego sklejania w CAD)
W_POM = {}                     # sesja -> 'liczy' (podzial na pomieszczenia z gotowej mapy, bez liczenia mapy od nowa)


def licz_pomieszczenia(n, k):
    wy = os.path.join(k, '_wynik')
    try:
        with BLOK:
            W_POM[n] = 'liczy'
        r = uruchom(('pom', n), [sys.executable, os.path.join(REPO, 'mapa', 'przetworz.py'), k, '--tylko-dxf', '--pomieszczenia'],
                    capture_output=True, text=True, env=ENV_DZIECI)
        with open(os.path.join(wy, 'pomieszczenia_log.txt'), 'w') as f:
            f.write((r.stdout or '') + (r.stderr or ''))
        with BLOK:
            ZATRZ.discard(('pom', n))
    finally:
        with BLOK:
            W_POM.pop(n, None)


def licz_kawalki(n, k):
    wy = os.path.join(k, '_wynik')
    try:
        with LICZ_RECZNE:
            with BLOK:
                W_KAW[n] = 'liczy'
            r = uruchom(('kaw', n), [sys.executable, os.path.join(REPO, 'mapa', 'kawalki.py'), k], capture_output=True, text=True, env=ENV_DZIECI)
        with open(os.path.join(wy, 'kawalki_log.txt'), 'w') as f:
            f.write((r.stdout or '') + (r.stderr or ''))
        with BLOK:
            ZATRZ.discard(('kaw', n))
    finally:
        with BLOK:
            W_KAW.pop(n, None)


W_ULOZ = {}                    # sesja -> 'liczy' (ukladanie kawalkow na rysunku CAD, mapa/uloz_kawalki.py)


def licz_uloz(n, k):
    wy = os.path.join(k, '_wynik')
    try:
        with LICZ_RECZNE:
            with BLOK:
                W_ULOZ[n] = 'liczy'
            r = uruchom(('uloz', n), [sys.executable, os.path.join(REPO, 'mapa', 'uloz_kawalki.py'), k,
                                      katalog_cad(info(k).get('budynek', ''))], capture_output=True, text=True, env=ENV_DZIECI)
        with open(os.path.join(wy, 'kawalki_cad_log.txt'), 'w') as f:
            f.write((r.stdout or '') + (r.stderr or ''))
        with BLOK:
            ZATRZ.discard(('uloz', n))
    finally:
        with BLOK:
            W_ULOZ.pop(n, None)


W_ZLOZ = {}                    # sesja -> 'liczy' (skladanie kawalkow miedzy soba, bez CAD: mapa/zloz_kawalki.py)


def licz_zloz(n, k):
    wy = os.path.join(k, '_wynik')
    try:
        with LICZ_RECZNE:
            with BLOK:
                W_ZLOZ[n] = 'liczy'
            r = uruchom(('zloz', n), [sys.executable, os.path.join(REPO, 'mapa', 'zloz_kawalki.py'), k],
                        capture_output=True, text=True, env=ENV_DZIECI)
        with open(os.path.join(wy, 'kawalki_zlozone_log.txt'), 'w') as f:
            f.write((r.stdout or '') + (r.stderr or ''))
        with BLOK:
            ZATRZ.discard(('zloz', n))
    finally:
        with BLOK:
            W_ZLOZ.pop(n, None)


def stan_zloz(n, k):
    wy = os.path.join(k, '_wynik')
    st = W_ZLOZ.get(n) or ('gotowe' if os.path.exists(os.path.join(wy, 'kawalki_zlozone.dxf')) else 'brak')
    ile = None
    try:
        S = json.load(open(os.path.join(wy, 'kawalki_zlozone.json'), encoding='utf-8'))
        ile = {x: sum(s_['stan'] == x for s_ in S) for x in ('start', 'zlozony', 'grupa_osobno', 'niepewny', 'reczny')}
    except (OSError, ValueError):
        pass
    return {'stan': st, 'ile': ile}


def stan_uloz(n, k):
    wy = os.path.join(k, '_wynik')
    st = W_ULOZ.get(n)
    if not st:
        st = 'gotowe' if os.path.exists(os.path.join(wy, 'kawalki_cad.dxf')) else \
             ('brak cad' if not os.path.exists(os.path.join(katalog_cad(info(k).get('budynek', '')), 'cad.json')) else 'brak')
    met = None
    try:
        met = json.load(open(os.path.join(wy, 'kawalki_cad.json'), encoding='utf-8')).get('metryki')
    except (OSError, ValueError):
        pass
    return {'stan': st, 'metryki': met}


def stan_cad(n, k):
    b = info(k).get('budynek', '')
    wy = os.path.join(k, '_wynik')
    with BLOK:
        st = W_CAD.get(n)
    wyn = None
    if os.path.exists(os.path.join(wy, 'cad.json')):
        try:
            wyn = json.load(open(os.path.join(wy, 'cad.json'), encoding='utf-8'))
        except ValueError:
            pass
    if not st:
        st = 'błąd' if os.path.exists(os.path.join(wy, 'cad_blad.txt')) else ('gotowe' if wyn else 'brak')
    zrodla = ['nasz'] + [m for m in METODY_POR if os.path.exists(os.path.join(k, '_porownanie', f'k0_{m}.pgm'))]
    return {'stan': st, 'wynik': wyn, 'budynek': b, 'rzut': ustawienia_cad(b), 'zrodla': zrodla,
            'png': os.path.exists(os.path.join(wy, 'cad_porownanie.png')), 'dxf': os.path.exists(os.path.join(wy, 'rzut_cad.dxf')),
            'blad': os.path.exists(os.path.join(wy, 'cad_blad.txt'))}


def stan_por(n, k):
    wy = os.path.join(k, '_porownanie')
    with BLOK:
        st = W_POR.get(n)
    pliki = sorted('_porownanie/' + p for p in os.listdir(wy)
                   if re.match(r'^k\d+_[a-z_]+\.(png|dxf)$', p) or p in ('przebieg.log', 'blad.txt')) if os.path.isdir(wy) else []
    wyn = {}
    if os.path.exists(os.path.join(wy, 'wynik.json')):
        try:
            wyn = json.load(open(os.path.join(wy, 'wynik.json'), encoding='utf-8'))
        except ValueError:
            pass
    if not st:
        st = 'błąd' if os.path.exists(os.path.join(wy, 'blad.txt')) else ('gotowe' if wyn else 'brak')
    nak = {}
    try:
        nak = json.load(open(os.path.join(wy, 'nakladka.json'), encoding='utf-8'))
    except (OSError, ValueError):
        pass
    return {'stan': st, 'pliki': pliki, 'wynik': wyn, 'dostepne': bool(skrypt_por()), 'metody': list(METODY_POR),
            'nakladka': nak, 'mapa': os.path.exists(os.path.join(k, '_wynik', 'mapa.json')),
            'nak_stan': W_NAK.get(n, '')}


W_NAK = {}                     # sesja -> 'liczy' (nakladka map SLAM na nasza mape)


def licz_nakladke(n, k):
    wy = os.path.join(k, '_porownanie')
    try:
        with open(os.path.join(wy, 'nakladka.log'), 'w') as f:
            subprocess.run([sys.executable, os.path.join(REPO, 'porownanie', 'nakladka.py'), k],
                           stdout=f, stderr=subprocess.STDOUT, timeout=1800, env=ENV_DZIECI)
    except Exception:
        pass
    finally:
        with BLOK:
            W_NAK.pop(n, None)


# wyniki narzedzi L2 na zadanie (l2/l2_ciecia.py) i plan.json (l2_rzut.py)
L2_WYNIKI_NARZ = r'(mapa\.pdf|plan\.json|kontrola_audytu\.(txt|json)|rzut_przekroje\.dxf|ciecie_\d{3}(_przekroje)?\.dxf|przekroj_[A-Z0-9]{1,4}\.(dxf|png)|przekroje\.json|model3d\.(obj|stl|dxf)|chmura3d\.dxf|chmura\.(ply|las)|chmura_budynek\.las|rysunek\.(dxf|json)|rysunek_k-?\d{1,2}\.png|pomieszczenia_poprawione\.(csv|json)|rzut_poprawiony\.dxf)'
W_L2_BLAD = {}                 # (sesja, wersja) -> dlaczego ostatnie przeliczenie rzutu sie nie udalo (pokazywane na stronie)
W_L2N = {}                     # (sesja, wersja) -> opis trwajacego narzedzia L2 (przeliczenie rzutu, model 3D)
KOLEJKA_L2 = queue.Queue()
ZAKRES3D = {}
PODGLAD3D = threading.Lock()   # jedno przerzedzanie chmury naraz (pamiec)


def podglad_z(pod, rgb=None):
    """Scisnieta wersja podgladu 3D albo jego kolorow (l2_podglad3d.py --przesylanie); None, gdy sie nie uda - idzie zwykly plik."""
    zr = rgb or pod; z = zr + '.z'
    try:
        if not os.path.isfile(z) or os.path.getmtime(z) < max(os.path.getmtime(zr), os.path.getmtime(pod)):
            r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_podglad3d.py'), '--przesylanie', pod] + ([rgb] if rgb else []),
                               capture_output=True, text=True, env=ENV_DZIECI, timeout=300)
            if r.returncode != 0:
                print('podglad_z:', (r.stderr or r.stdout)[-300:]); return None
        return z
    except (OSError, subprocess.SubprocessError) as e:
        print('podglad_z:', e); return None
W_L2 = {}                      # sesja -> 'czeka' | 'liczy' (mapa 3D z Unitree L2: l2.bin -> rosbag -> Point-LIO -> rzut)
W_START_L2 = {}


def skrypt_l2():
    """Polecenie l2_mapa z l2/instaluj_l2.sh (ROS 1 + Point-LIO w ~/ros1_l2)."""
    for p in (os.environ.get('LIDAR_L2', ''), os.path.expanduser('~/bin/l2_mapa')):
        if p and os.path.isfile(p) and os.access(p, os.X_OK):
            return p
    return None


def auto_l2():
    """4.12.2026: mapa bez klikania. Co minute: (a) nagranie z LiDAR-u 3D wyslane w calosci z maliny (wysylka.txt: pelna,
    nie nagrywa, z ostatnich 24 h) i jeszcze nieliczone -> do kolejki; (b) liczenie przerwane restartem serwera
    (przebieg.log bez konca, bez blad.txt / zatrzymane.txt, z ostatnich 48 h) -> raz jeszcze do kolejki, za drugim
    razem blad.txt "przerwane". Wylaczenie: LIDAR_AUTO_L2=0."""
    if os.environ.get('LIDAR_AUTO_L2', '1') == '0':
        return
    time.sleep(20)
    while True:
        try:
            teraz = time.time()
            for n in sorted(os.listdir(ARGS.katalog)):
                k = katalog(n)
                if not k or not skrypt_l2():
                    continue
                with BLOK:
                    if n in W_L2:
                        continue
                wy = os.path.join(k, '_wynik', 'l2'); log = os.path.join(wy, 'przebieg.log')
                if os.path.isfile(log):
                    if teraz - os.path.getmtime(log) > 48 * 3600 or any(os.path.exists(os.path.join(wy, x)) for x in ('blad.txt', 'zatrzymane.txt')):
                        continue
                    with open(log, 'rb') as f_:
                        f_.seek(max(0, os.path.getsize(log) - 4000)); kon = f_.read().decode('utf-8', 'replace')
                    if '== wynik:' in kon:
                        continue
                    pz = os.path.join(wy, 'przerwane.txt')
                    if os.path.exists(pz):
                        open(os.path.join(wy, 'blad.txt'), 'w').write('liczenie przerwane dwa razy (restart serwera?) - ' + kon[-1500:])
                        continue
                    open(pz, 'w').write(time.strftime('%Y-%m-%d %H:%M') + ' przerwane - ponawiam')
                    print(f'auto: {n} - liczenie przerwane, ponawiam', flush=True)
                else:
                    try:
                        if not czujniki(k)['l2'] or zrodlo_l2(k) == 'chmura':
                            continue
                        pw = os.path.join(k, 'wysylka.txt')
                        if not os.path.isfile(pw) or teraz - os.path.getmtime(pw) > 24 * 3600:
                            continue
                        sw = stan_wysylki(k)
                        if not sw or not sw.get('pelna') or sw.get('nagrywa'):
                            continue
                    except Exception:
                        continue
                    print(f'auto: {n} - nagranie w calosci na serwerze, licze mape', flush=True)
                with BLOK:
                    if n in W_L2:
                        continue
                    W_L2[n] = 'czeka'
                KOLEJKA_L2.put(n)
        except Exception as e:
            print('auto_l2:', e, flush=True)
        time.sleep(60)


def pracownik_l2():
    """Point-LIO odtwarza nagranie w czasie rzeczywistym, wiec liczenie trwa mniej wiecej tyle, co nagranie.
    Jedno naraz (roscore na stalym porcie 11411), w tym samym limicie co mapy 2D (pamiec Della)."""
    while True:
        n = KOLEJKA_L2.get()
        k = katalog(n); sk = skrypt_l2()
        with BLOK:
            if W_L2.get(n) != 'czeka':
                continue
            if not k or not sk:
                W_L2.pop(n, None); continue
        wy = os.path.join(k, '_wynik', 'l2'); os.makedirs(wy, exist_ok=True)
        for p in ('blad.txt', 'zatrzymane.txt'):
            if os.path.exists(os.path.join(wy, p)):
                os.remove(os.path.join(wy, p))
        log = os.path.join(wy, 'przebieg.log')
        with LICZ:
            with BLOK:
                W_L2[n] = 'liczy'; W_START_L2[n] = time.time()
            with open(log, 'w') as f:
                r = uruchom(('l2', n), [sk, k], stdout=f, stderr=subprocess.STDOUT, env=ENV_DZIECI)
        with BLOK:
            W_START_L2.pop(n, None)
            stop = ('l2', n) in ZATRZ; ZATRZ.discard(('l2', n))
        if stop:
            open(os.path.join(wy, 'zatrzymane.txt'), 'w').write(time.strftime('%Y-%m-%d %H:%M'))
        elif r.returncode != 0:
            with open(log, errors='replace') as f, open(os.path.join(wy, 'blad.txt'), 'w') as g:
                g.write(f.read()[-3000:])
        else:
            try:
                os.remove(os.path.join(wy, 'przerwane.txt'))
            except OSError:
                pass
        with BLOK:
            W_L2.pop(n, None)


USTAW = 'budynek_ustawienia.json'      # polnoc (azymut osi +Y planu), temperatury pomieszczen - ustawiane na Planie


def ustawienia(wy):
    try:
        d = json.load(open(os.path.join(wy, USTAW), encoding='utf-8'))
        return d if isinstance(d, dict) else {}
    except (OSError, ValueError):
        return {}


def wybor_mapy(wy, wybor, petle):
    """Wersja mapy pokazywana na Planie: wybor uzytkownika (wybor.txt, domyslnie petle), ale tylko gdy da sie ja pokazac.
    Od 3.12 wersja bez petli zwykle nie ma rzutu, a rzut z petlami moze sie nie policzyc - wtedy druga wersja
    (4.12: test 5 - pusty Plan, choc 3D dzialalo)."""
    jp = lambda w: os.path.isfile(os.path.join(wy, 'petle', 'plan.json') if w == 'petle' else os.path.join(wy, 'plan.json'))
    if not petle:
        return 'bez'
    if jp(wybor):
        return wybor
    inna = 'bez' if wybor == 'petle' else 'petle'
    if jp(inna):
        return inna
    return 'petle' if os.path.isfile(os.path.join(wy, 'petle', 'chmura.pcd')) else 'bez'   # bez planu - przeliczy sie z chmury z petlami


def l2_wy(k, w=None):
    return os.path.join(k, '_wynik', 'l2', 'petle') if w == 'petle' else os.path.join(k, '_wynik', 'l2')


def obroc_zapisane(wy, delta):
    """Obrot calego rzutu zmieniony o delta st. (wokol 0,0): przekroje (a, b), reczne pomieszczenia (obrys, srodek,
    seed, sciany [x0,y0,x1,y1]) obracane razem z planem, zeby po zapisie obrotu dalej lezaly na swoich miejscach."""
    if not delta:
        return
    import math
    c, s = math.cos(math.radians(delta)), math.sin(math.radians(delta))
    R = lambda x, y: [round(c * x - s * y, 3), round(s * x + c * y, 3)]
    def pkt(v):
        return R(v[0], v[1]) if isinstance(v, list) and len(v) == 2 and all(isinstance(q, (int, float)) for q in v) else v
    def chodz(o, klucz=None):
        if isinstance(o, dict):
            if klucz == 'wezly_el' and isinstance(o.get('x'), (int, float)) and isinstance(o.get('y'), (int, float)):
                x_, y_ = R(o['x'], o['y']); return dict(o, x=x_, y=y_)
            return {k: chodz(v, k) for k, v in o.items()}
        if isinstance(o, list):
            if klucz in ('a', 'b', 'srodek', 'seed'):
                return pkt(o)
            if klucz == 'wezly':                                    # edytor rzutu: [{'id','x','y'}]
                return [chodz(v, 'wezly_el') for v in o]
            if klucz == 'obrys':
                return [pkt(v) for v in o]
            if klucz == 'sciany' and o and isinstance(o[0], list) and len(o[0]) == 4 and all(isinstance(q, (int, float)) for q in o[0]):
                return [R(v[0], v[1]) + R(v[2], v[3]) for v in o]
            return [chodz(v) for v in o]
        return o
    for n in ('przekroje.json', 'pomieszczenia_edycja.json', 'pomieszczenia_poprawione.json', 'rzut_edytor.json', 'edytor_pom.json', USTAW):
        p = os.path.join(wy, n)
        if os.path.isfile(p):
            try:
                d = json.load(open(p, encoding='utf-8'))
                d = chodz(d)
                if n == USTAW and isinstance(d, dict) and d.get('polnoc') is not None:
                    d['polnoc'] = round((float(d['polnoc']) + delta) % 360.0, 1)     # plan obrocony w lewo o delta: os +Y planu patrzy o delta dalej w prawo
                json.dump(d, open(p, 'w', encoding='utf-8'), ensure_ascii=False)
            except (OSError, ValueError):
                pass
    for n in ('chmura_xyz.npy', 'pom_dane.npz'):                      # pamiec podreczna w starym ukladzie
        try:
            os.remove(os.path.join(wy, n))
        except OSError:
            pass


def model_po_wycieciu(k, wy, w):
    """17.12.2026 (Piotr: "model dalej bez ciec"): model z tekstura i powierzchnie sa liczone z chmury - po wycieciu punktow
    stary model znika od razu, a nowy liczy sie w tle (ok. 10-15 min, ~/venv-det); przelacznik "model" wraca, gdy gotowy."""
    vd = os.path.expanduser('~/venv-det/bin/python')
    if w != 'petle' or not os.path.isfile(os.path.join(wy, 'siatka.bin')) or not os.path.isfile(vd):
        return
    try:
        os.remove(os.path.join(wy, 'siatka.bin'))
        subprocess.Popen('nice -n 5 %s %s %s > %s 2>&1' % (vd, os.path.join(REPO, 'l2', 'kolor_siatka.py'), shlex.quote(k), shlex.quote(os.path.join(wy, 'siatka.log'))),
                         shell=True, start_new_session=True, env=ENV_DZIECI)
    except OSError as e:
        print('model po wycieciu:', e, flush=True)


def l2_przelicz_rzut(n, k, w, wytnij=None):
    """l2_rzut.py na gotowej chmurze (np. starsze wyniki bez plan.json albo po zmianie algorytmu rzutu).
    wytnij = argumenty l2_wytnij.py (reczne usuwanie punktow) - najpierw wyciecie, po rzucie nowy podglad 3D."""
    wy = l2_wy(k, w); tr = os.path.join(k, '_wynik', 'l2', 'trasa.csv'); zn = os.path.join(k, 'znaczniki.txt')
    if w == 'petle' and os.path.isfile(os.path.join(wy, 'trasa.csv')):    # trasa po petlach i korekcie Z (l2_petle.py)
        tr = os.path.join(wy, 'trasa.csv')
    # 4.12.2026: jak l2_mapa.sh - rzut wersji z petlami z gestej chmury, gdy jest
    we = os.path.join(wy, 'chmura_gesta.pcd') if w == 'petle' and os.path.isfile(os.path.join(wy, 'chmura_gesta.pcd')) else os.path.join(wy, 'chmura.pcd')
    cmd = [sys.executable, os.path.join(REPO, 'l2', 'l2_rzut.py'), we, wy]
    if os.path.isfile(tr):
        cmd += ['--trasa', tr]
    if os.path.isfile(zn):
        cmd += ['--znaczniki', zn]
    blad = None
    try:
        log = os.path.join(wy, 'rzut.log')
        with LICZ_RECZNE:
            try:
                f = open(log, 'w')
            except OSError:                       # plik zalozony przez innego uzytkownika (liczenie z terminala) - podmiana
                os.remove(log); f = open(log, 'w')
            with f:
                if wytnij:
                    r = uruchom(('l2r', n), [sys.executable, os.path.join(REPO, 'l2', 'l2_wytnij.py'), wy] + wytnij,
                                stdout=f, stderr=subprocess.STDOUT, env=ENV_DZIECI)
                    if r.returncode != 0:
                        raise RuntimeError('wycinanie: ' + open(log, errors='replace').read()[-300:])
                r = uruchom(('l2r', n), cmd, stdout=f, stderr=subprocess.STDOUT, env=ENV_DZIECI)
                if wytnij and r.returncode == 0:
                    model_po_wycieciu(k, wy, w)
                    G3 = next((os.path.join(wy, x) for x in ('chmura_pelna.pcd', 'chmura_gesta.pcd', 'chmura.pcd') if os.path.isfile(os.path.join(wy, x))))
                    pg = os.path.join(REPO, 'l2', 'l2_podglad3d.py')
                    uruchom(('l2r', n), [sys.executable, pg, G3, os.path.join(wy, 'podglad3d.bin')], stdout=f, stderr=subprocess.STDOUT, env=ENV_DZIECI)
                    uruchom(('l2r', n), [sys.executable, pg, G3, os.path.join(wy, 'podglad3d_gesty.bin'), '--voxel', '0.02', '--max', str(PODGLAD_MAX)],
                            stdout=f, stderr=subprocess.STDOUT, env=ENV_DZIECI)
                    open(os.path.join(wy, 'podglad3d_gesty.max'), 'w').write(str(PODGLAD_MAX))
        if r.returncode != 0:
            try:
                blad = f'rzut zakonczony bledem ({r.returncode}): ' + open(log, errors='replace').read()[-400:].strip()
            except OSError:
                blad = f'rzut zakonczony bledem ({r.returncode})'
    except Exception as e:                        # 3.12: watek ginal po cichu i strona nie wiedziala, czemu rzut sie nie przeliczyl
        blad = f'{type(e).__name__}: {e}'
        import traceback; traceback.print_exc()
    finally:
        with BLOK:
            W_L2N.pop((n, w), None)
            if blad:
                W_L2_BLAD[(n, w)] = blad[-500:]
            else:
                W_L2_BLAD.pop((n, w), None)


def znaczniki_na_trasie(k, trasa):
    """Zdjecia (FOTO), \"Jestem tu\" (SALA) i inne znaczniki z rejestratora -> punkt trasy L2 w chwili znacznika
    (czas maliny w ns = czas trasy w s). Zwraca [{t, rodzaj, opis, plik, x, y, k}]."""
    out = []
    if len(trasa) < 2 or not os.path.isfile(os.path.join(k, 'znaczniki.txt')):
        return out
    import bisect
    T = [p[0] for p in trasa]
    for l in open(os.path.join(k, 'znaczniki.txt'), encoding='utf-8', errors='replace'):
        c = l.rstrip('\n').split('\t')
        if len(c) < 2 or not c[0].isdigit():
            continue
        t = int(c[0]) / 1e9
        if not (T[0] - 5 <= t <= T[-1] + 5):
            continue
        i = min(len(T) - 1, bisect.bisect_left(T, t)); p = trasa[i]
        op = c[1]; rodz, plik_ = 'notatka', None
        if op.startswith('FOTO '):
            rodz = 'foto'; cz = op.split(' ', 2); plik_ = cz[1] if len(cz) > 1 else None; op = cz[2] if len(cz) > 2 else ''
            if plik_ and not (re.fullmatch(r'foto_[0-9_]+\.jpg', plik_) and os.path.isfile(os.path.join(k, plik_))):
                plik_ = None
        elif op.startswith('SALA'):
            rodz = 'sala'; op = op[4:].strip()
        elif op.startswith(('PAUZA', 'WZNOW', 'START', 'STOP', 'PRZECHYL', 'AUTO')):
            continue
        out.append({'t': round(t, 1), 'rodzaj': rodz, 'opis': op, 'plik': plik_, 'x': p[1], 'y': p[2], 'k': p[4] if len(p) > 4 else 0})
    return out


def klimat_na_trasie(k, trasa, co_s=1.0):
    """17.12.2026: odczyty czujnika SHT40 z nosidla (klimat.bin, rekordy [czas_ns u64][dl u16][b"SHT t rh"]) -> punkt trasy.
    BME (wnetrze puszki) pomijany. Zwraca [{t (s od startu), T, RH, x, y, k}] co ok. co_s sekund."""
    p = os.path.join(k, 'klimat.bin')
    if len(trasa) < 2 or not os.path.isfile(p):
        return []
    import bisect
    d = open(p, 'rb').read(); i = 0; R = []
    while i + 10 <= len(d):
        t_ns, n = struct.unpack_from('<QH', d, i); i += 10
        r = d[i:i + n].split(); i += n
        if len(r) == 3 and r[0] == b'SHT':
            try:
                R.append((t_ns / 1e9, float(r[1]), float(r[2])))
            except ValueError:
                pass
    T = [q[0] for q in trasa]; out = []; ost = -1e9
    for t, te, rh in R:
        if not (T[0] - 2 <= t <= T[-1] + 2) or t - ost < co_s:
            continue
        ost = t; j = min(len(T) - 1, bisect.bisect_left(T, t)); q = trasa[j]
        out.append({'t': round(t - T[0], 1), 'T': round(te, 2), 'RH': round(rh, 1), 'x': q[1], 'y': q[2], 'k': q[4] if len(q) > 4 else 0})
    return out


def klatki_na_trasie(k, trasa):
    """Klatki kamery plecaka (kamera_anon.bin, twarze zamazane) -> punkt trasy w chwili klatki. Czas klatki to czas maliny
    w ns jak w znacznikach. Zwraca [{poz, t (s od pierwszej klatki), x, y, k}]."""
    _p, L = klatki_kamery(k)
    if len(trasa) < 2 or not L:
        return []
    import bisect
    T = [p[0] for p in trasa]; t0 = L[0][1]; out = []
    for poz, t_ns, _n in L:
        t = t_ns / 1e9
        if not (T[0] - 5 <= t <= T[-1] + 5):
            continue
        i = min(len(T) - 1, bisect.bisect_left(T, t)); p = trasa[i]
        out.append({'poz': poz, 't': round((t_ns - t0) / 1e9, 1), 'x': p[1], 'y': p[2], 'k': p[4] if len(p) > 4 else 0})
    return out


def postep_l2(n, k):
    """Postep liczenia mapy L2 z przebieg.log: {'proc', 'etap', 'eta_s'} albo {'poz', 'etap'} w kolejce.
    Etapy l2_mapa.sh: przygotowanie (twarze, l2.bag) 0-10 %, Point-LIO (odtwarza nagranie w czasie rzeczywistym,
    trwa tyle co nagranie) 10-80 %, rzut 80-88 %, petle i rzut z petlami 88-96 %, podglad 3D 96-100 %."""
    with BLOK:
        st = W_L2.get(n); t0 = W_START_L2.get(n)
    if st == 'czeka':
        kol = []
        for x in list(KOLEJKA_L2.queue):
            if W_L2.get(x) == 'czeka' and x not in kol:
                kol.append(x)
        return {'poz': (kol.index(n) + 1) if n in kol else None, 'etap': 'w kolejce', 'proc': 0}
    if st != 'liczy':
        return None
    wy = os.path.join(k, '_wynik', 'l2'); teraz = time.time()
    try:
        tekst = open(os.path.join(wy, 'przebieg.log'), errors='replace').read()[-20000:]
    except OSError:
        tekst = ''
    m = re.findall(r'czas nagrania (\d+) s', tekst)
    dl = float(m[-1]) if m else None
    if dl is None:
        try:
            from datetime import datetime
            i = info(k); dl = (datetime.fromisoformat(i['koniec']) - datetime.fromisoformat(i['start'])).total_seconds()
        except (KeyError, ValueError):
            dl = 120.0
    bag = os.path.join(wy, 'l2.bag')
    # 4.12.2026: SLAM odtwarza nagranie przyspieszone (Livox x8, L2 x2); po SLAM reszta ok. 0,65 czasu nagrania (Livox, 167 s -> 110 s)
    mt = re.findall(r'tempo x(\d+)', tekst)
    tempo = int(mt[-1]) if mt else (8 if os.path.exists(os.path.join(k, 'livox.bin')) else 2)
    slam_s = dl / tempo + 15; reszta = 0.65 * dl + 20
    if 'podglad 3D' in tekst or '== wynik:' in tekst:
        return {'proc': 97, 'etap': 'podgląd 3D', 'eta_s': 15}
    if '== zamykanie petli' in tekst:
        return {'proc': 90, 'etap': 'zamykanie pętli i rzut z pętlami', 'eta_s': round(0.5 * dl + 20)}
    if 'chmura:' in tekst and 'punktow' in tekst:
        return {'proc': 82, 'etap': 'rzut 2D, pomieszczenia, otwory', 'eta_s': 90}
    if '== odtwarzam' in tekst:
        tp = os.path.getmtime(bag) if os.path.exists(bag) else (t0 or teraz)
        el = max(0.0, teraz - tp); f = min(1.0, el / max(slam_s, 1))
        return {'proc': round(10 + 40 * f), 'etap': f'SLAM x{tempo}: {round(el)} z ok. {round(slam_s)} s',
                'eta_s': round(max(0.0, slam_s - el) + reszta)}
    if 'IMU' in tekst and 'pakietow' in tekst:
        return {'proc': 7, 'etap': 'zapis l2.bag', 'eta_s': round(slam_s + reszta)}
    return {'proc': 2, 'etap': 'przygotowanie (dekodowanie danych)', 'eta_s': round(slam_s + reszta + 5)}


PODGLAD_MAX = int(os.environ.get('L2_PODGLAD_MAX', '6000000'))   # gesty podglad 3D na komputer (punkty)
SUROWE_3D = ('livox.bin', 'l2.bin', 'l2.bag')       # surowe nagrania LiDAR-u 3D (duze); D500 lidar.bin zostaje
PLIK_USUNIETE = 'usuniete_surowe.json'          # spis usunietych surowych plikow (nazwa -> rozmiar); czyta go tez lidar_upload.py


PLIK_WZORCOWE = 'wzorcowe.txt'                  # 6.12.2026: nagranie wzorcowe (seria testowa) - surowych danych nie wolno usunac


def wzorcowe(k):
    return bool(k) and os.path.exists(os.path.join(k, PLIK_WZORCOWE))


def usuniete_surowe(k):
    try:
        return json.load(open(os.path.join(k, PLIK_USUNIETE), encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def surowe_pliki(k):
    """Surowe pliki do usuniecia: nagranie 3D i kamera.bin (gdy jest zamazana kopia kamera_anon.bin)."""
    pl = [p for p in SUROWE_3D if rozmiar(os.path.join(k, p)) > 0]
    if rozmiar(os.path.join(k, 'kamera.bin')) > 0 and rozmiar(os.path.join(k, 'kamera_anon.bin')) > 0:
        pl.append('kamera.bin')
    return pl


def surowe_lista():
    """Nagrania z surowymi danymi 3D: rozmiar, czy mapa i chmura gotowe (wtedy wolno usunac)."""
    out = []
    for s_ in sesje():
        k = katalog(s_['n'])
        pl = surowe_pliki(k) if k else []
        us = usuniete_surowe(k) if k else {}
        if not pl and not us:
            continue
        wy = os.path.join(k, '_wynik', 'l2')
        chmura = os.path.exists(os.path.join(wy, 'chmura.pcd')) or os.path.exists(os.path.join(wy, 'petle', 'chmura.pcd'))
        with BLOK:
            liczy = s_['n'] in W_L2 or s_['n'] in W_TOKU
        out.append({'n': s_['n'], 'budynek': s_['budynek'], 'kondygnacja': s_['kondygnacja'], 'start': s_['start'],
                    'pliki': {p: rozmiar(os.path.join(k, p)) for p in pl}, 'mb': round(sum(rozmiar(os.path.join(k, p)) for p in pl) / 1e6, 1),
                    'mapa': chmura and s_.get('l2_stan') == 'gotowe', 'liczy': liczy, 'wzorcowe': wzorcowe(k),
                    'usuniete_mb': round(sum(us.values()) / 1e6, 1) if us else 0})
    return out


def usun_surowe(n):
    """Usuwa surowe nagranie (zostaja mapy, chmury, podglady, zdjecia, inwentaryzacja). -> (zwolnione_bajty, blad)."""
    k = katalog(n)
    if not k:
        return 0, 'nie ma takiej sesji'
    if wzorcowe(k):
        return 0, 'nagranie wzorcowe (chronione) - najpierw zdejmij oznaczenie'
    with BLOK:
        if n in W_L2 or n in W_TOKU:
            return 0, 'ta sesja sie liczy - poczekaj'
    wy = os.path.join(k, '_wynik', 'l2')
    if not (os.path.exists(os.path.join(wy, 'chmura.pcd')) or os.path.exists(os.path.join(wy, 'petle', 'chmura.pcd'))):
        return 0, 'brak policzonej chmury - najpierw policz mape'
    us = usuniete_surowe(k); zw = 0
    for p in surowe_pliki(k):
        r = rozmiar(os.path.join(k, p))
        us[p] = max(r, us.get(p, 0)); zw += r
    # spis najpierw (lidar_upload.py nie przyjmie tych plikow ponownie z maliny), potem kasowanie
    with open(os.path.join(k, PLIK_USUNIETE), 'w', encoding='utf-8') as f:
        json.dump(us, f)
    for p in list(us):
        try:
            os.remove(os.path.join(k, p))
        except FileNotFoundError:
            pass
    return zw, None


def czujnik_bag(k):
    """Sesja z gotowym rosbagiem: czujnik zapisany w czujnik.txt (przyklad_livox.sh) - domyslnie Unitree L2."""
    try:
        return open(os.path.join(k, 'czujnik.txt')).read().strip().lower()
    except OSError:
        return ''


def stan_l2(n, k):
    wy = os.path.join(k, '_wynik', 'l2')
    with BLOK:
        st = W_L2.get(n); t0 = W_START_L2.get(n)
    jest = (lambda p: os.path.exists(os.path.join(wy, p)))
    pliki = sorted('_wynik/l2/' + p for p in os.listdir(wy)
                   if p in ('rzut.png', 'rzut.dxf', 'wysokosci.txt', 'chmura.pcd', 'chmura_gesta.pcd', 'przebieg.log', 'blad.txt', 'pointlio.log', 'otwory.csv',
                            'kontrola_l2.txt', 'skosy.json', 'trasa.csv', 'pomieszczenia.csv', 'pomieszczenia.png')
                   or re.fullmatch(L2_WYNIKI_NARZ, p)) if os.path.isdir(wy) else []
    if os.path.isfile(os.path.join(wy, 'rzut_dxf.pkl')) and '_wynik/l2/rzut.dxf' not in pliki:     # rzut.dxf na zadanie
        pliki = sorted(pliki + ['_wynik/l2/rzut.dxf'])
    if not st:
        st = 'błąd' if jest('blad.txt') else 'gotowe' if (jest('rzut.png') or jest('rzut.dxf') or jest('petle/rzut.dxf') or jest('petle/plan.json')) else 'zatrzymane' if jest('zatrzymane.txt') else 'brak'
    wys = {}
    if jest('wysokosci.txt'):
        for l in open(os.path.join(wy, 'wysokosci.txt'), encoding='utf-8', errors='replace'):
            if '=' in l:
                a, b = l.strip().split('=', 1); wys[a] = b
    czas = None
    i = info(k)
    try:
        from datetime import datetime
        czas = (datetime.fromisoformat(i['koniec']) - datetime.fromisoformat(i['start'])).total_seconds()
    except (KeyError, ValueError):
        pass
    otw = []
    if jest('otwory.json'):
        try:
            otw = json.load(open(os.path.join(wy, 'otwory.json'), encoding='utf-8'))
        except ValueError:
            pass
    # wersja z zamknieciem petli (l2_petle.py -> _wynik/l2/petle)
    wp = os.path.join(wy, 'petle'); petle = None
    if os.path.isdir(wp):
        jp = lambda p: os.path.exists(os.path.join(wp, p))
        petle = {'pliki': sorted('_wynik/l2/petle/' + p for p in os.listdir(wp)
                                 if p in ('rzut.png', 'rzut.dxf', 'trasa.png', 'otwory.csv', 'chmura.pcd', 'blad.txt') or re.fullmatch(L2_WYNIKI_NARZ, p)),
                 'raport': None, 'wysokosci': {}, 'otwory': []}
        if jp('rzut_dxf.pkl') and '_wynik/l2/petle/rzut.dxf' not in petle['pliki']:          # rzut.dxf na zadanie
            petle['pliki'] = sorted(petle['pliki'] + ['_wynik/l2/petle/rzut.dxf'])
        try:
            petle['raport'] = json.load(open(os.path.join(wp, 'petle.json'), encoding='utf-8')) if jp('petle.json') else None
            petle['otwory'] = json.load(open(os.path.join(wp, 'otwory.json'), encoding='utf-8')) if jp('otwory.json') else []
        except ValueError:
            pass
        if jp('wysokosci.txt'):
            for l in open(os.path.join(wp, 'wysokosci.txt'), encoding='utf-8', errors='replace'):
                if '=' in l:
                    a_, b_ = l.strip().split('=', 1); petle['wysokosci'][a_] = b_
    wybor = 'petle'      # domyslnie mapa z petlami i korekta wysokosci od sufitu (jak w 3D); wybor uzytkownika w wybor.txt ma pierwszenstwo
    try:
        wybor = open(os.path.join(wy, 'wybor.txt')).read().strip() or 'petle'
    except OSError:
        pass
    kontrola = None
    if jest('kontrola_l2.json'):
        try:
            kontrola = json.load(open(os.path.join(wy, 'kontrola_l2.json'), encoding='utf-8'))
        except ValueError:
            pass
    pom = []                                    # pomieszczenia z chmury L2 (l2_rzut.py -> pomieszczenia.json)
    if jest('pomieszczenia.json'):
        try:
            for kd in json.load(open(os.path.join(wy, 'pomieszczenia.json'), encoding='utf-8')).get('kondygnacje', []):
                for p in kd.get('pomieszczenia', []):
                    pom.append({x: p.get(x) for x in ('nr', 'nazwa', 'typ', 'pow_m2', 'wys_m', 'kub_m3', 'dl_m', 'szer_m', 'ocena', 'pow_pn_iso_9836')} | {'kond': kd.get('nr')})
        except (ValueError, AttributeError):
            pass
    return {'stan': st, 'pliki': pliki, 'wysokosci': wys, 'otwory': otw, 'pomieszczenia': pom, 'dostepne': bool(skrypt_l2()) and zrodlo_l2(k) != 'chmura', 'petle': petle, 'kontrola': kontrola,
            # 4.12.2026: bez rzutu z petlami zostaje wersja z petlami, gdy jest jej chmura (wersja bez petli od 3.12 nie ma planu -
            # Plan pokazywal wtedy "starsza wersja programu", a 3D dzialalo); Plan zaproponuje przeliczenie rzutu z tej chmury
            'wybor': wybor_mapy(wy, wybor, petle),
            'liczy_s': round(time.time() - t0) if t0 else None, 'nagranie_s': czas, 'mb': round(rozmiar_l2(k) / 1e6, 1),
            'postep': postep_l2(n, k),
            'zrodlo': zrodlo_l2(k), 'surowe_usuniete': sorted(usuniete_surowe(k)), 'wzorcowe': wzorcowe(k), 'ostrzezenia': ostrzezenia_l2(wy),
            'czujnik': 'Livox Mid-360S' if rozmiar(os.path.join(k, 'livox.bin')) > rozmiar(os.path.join(k, 'l2.bin')) else 'Livox Mid-360 (cudzy rosbag)' if czujnik_bag(k) == 'livox' else 'Unitree L2',
            'chmura3d': {'bez': jest('chmura.pcd'), 'petle': os.path.exists(os.path.join(wy, 'petle', 'chmura.pcd')),
                         'kolor': os.path.exists(os.path.join(wy, 'petle', 'chmura_kolor.npz')), 'kamery': os.path.exists(os.path.join(wy, 'petle', 'kamery.json')), 'plaszczyzny': os.path.exists(os.path.join(wy, 'petle', 'plaszczyzny.json')), 'siatka': os.path.exists(os.path.join(wy, 'petle', 'siatka.bin'))},     # 17.12.2026: kolory z kamery
            'plan': {'bez': jest('plan.json'), 'petle': os.path.exists(os.path.join(wy, 'petle', 'plan.json'))},
            'narzedzia': {w_: W_L2N.get((n, w_)) for w_ in ('bez', 'petle') if W_L2N.get((n, w_))}}


PLIK_KONTROLNE = 'wymiary_kontrolne.csv'


def kontrolne_l2(n, k):
    """6.12.2026: wymiary kontrolne z dalmierza (l2/l2_kontrolne.py). Plik tego nagrania, a gdy go nie ma - najnowszy z innego
    nagrania tego samego budynku (te same wymiary sluza kazdemu nagraniu budynku). -> slownik dla strony."""
    sys.path.insert(0, os.path.join(REPO, 'l2'))
    import l2_kontrolne as LK
    plik = os.path.join(k, PLIK_KONTROLNE); zrodlo = None
    if not os.path.isfile(plik):
        bud = (info(k).get('budynek') or '').strip()
        kand = []
        for s_ in sesje():
            k2 = katalog(s_['n'])
            if bud and k2 and k2 != k and (s_.get('budynek') or '').strip() == bud and os.path.isfile(os.path.join(k2, PLIK_KONTROLNE)):
                kand.append((os.path.getmtime(os.path.join(k2, PLIK_KONTROLNE)), s_['n'], os.path.join(k2, PLIK_KONTROLNE)))
        if kand:
            _, zrodlo, plik = max(kand)
    W = LK.wczytaj(plik)
    wy = os.path.join(k, '_wynik', 'l2')
    pj = next((p for p in (os.path.join(wy, 'petle', 'pomieszczenia.json'), os.path.join(wy, 'pomieszczenia.json')) if os.path.isfile(p)), None)
    R, P = LK.porownaj(W, LK.pomieszczenia(pj)) if pj else ([dict(w, mapa=None, dobor=None, roznica_cm={}) for w in W], None)
    return {'ok': True, 'wiersze': R, 'podsumowanie': P, 'z_nagrania': zrodlo, 'jest_mapa': bool(pj)}


def ostrzezenia_l2(wy):
    """6.12.2026: ostrzezenia z liczenia mapy (l2_mapa.sh: zgubione skany SLAM; l2_petle.py: graf, petle) -> lista napisow."""
    out = []
    for p in (os.path.join(wy, 'ostrzezenia.txt'), os.path.join(wy, 'petle', 'ostrzezenia.txt')):
        try:
            out += [x.strip() for x in open(p, encoding='utf-8') if x.strip()]
        except OSError:
            pass
    return out[:20]


def zlec(n, pilne=False):
    with BLOK:
        if n in W_TOKU:
            return
        W_TOKU[n] = 'czeka'
    KOLEJKA.put((0 if pilne else 1, next(NR_ZLEC), n))


def automat():
    """Co minute: zakonczone sesje BEZ mapy trafiaja do kolejki (bledne nie sa ponawiane w kolko).
    Mapy nieaktualne (stara wersja, dane doszly pozniej) przelicza sie tylko recznie - przyciskiem albo zaznaczajac."""
    while True:
        try:
            for s in sesje():
                k = katalog(s['n'])
                if s['stan'] == 'do policzenia' and not os.path.exists(os.path.join(k, '_wynik', 'blad.txt')) \
                        and not os.path.exists(os.path.join(k, '_wynik', 'zatrzymane.txt')):
                    zlec(s['n'])
        except OSError:
            pass
        time.sleep(60)


# ------------------------------------------------------------------ udostepnianie klientom (5.12.2026, Piotr: dostep do strony, nie pliki)
# Link https://lidar.bms.co.pl/k/<klucz> -> ciasteczko "klient" -> widok tylko do odczytu wybranych nagran: 3D (z przekrojem, pomiarem,
# filmem), Plan (pomiar), Zdjecia; pobieranie PDF / DXF / LAS wg zaznaczen. Bez edycji, przeliczania, innych budynkow, surowych danych.
UDOST_LOCK = threading.Lock()
KLIENT_GET = {'/', '/api/ja', '/api/sesje', '/api/sesja', '/api/l2_plan', '/api/l2_chmura', '/api/l2_ciecie', '/api/klatki', '/klatka', '/plik', '/api/l2_kamery', '/api/l2_kolory', '/api/l2_plaszczyzny', '/api/l2_siatka',
              '/static/three.module.js', '/static/OrbitControls.js'}


def udost_plik():
    return os.path.join(ARGS.katalog, '_udostepnienia.json')


def udost_wczytaj():
    try:
        return json.load(open(udost_plik(), encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def udost_zapisz(d):
    p = udost_plik()
    json.dump(d, open(p + '.tmp', 'w', encoding='utf-8'), ensure_ascii=False, indent=1); os.replace(p + '.tmp', p)


def udost_wazny(tok):
    r = udost_wczytaj().get(tok or '')
    if r and not r.get('odwolane') and r.get('wazne_do', 0) > time.time():
        return r
    return None


def klient_plik_ok(rec, f):
    """Ktore pliki nagrania widzi klient: wyniki do ogladania; pobieranie tylko zaznaczone; nigdy surowe dane ani notatki audytu."""
    fl = f.lower(); pob = rec.get('pobieranie') or {}
    if 'audyt' in fl or fl.endswith(('.bin', '.log', '.txt', '.npz', '.pkl', '.xml', '.thb')):
        return False
    if fl.endswith(('.dxf', '.csv')):
        return bool(pob.get('dxf'))
    if fl.endswith('.pdf'):
        return bool(pob.get('pdf'))
    if fl.endswith(('.las', '.ply', '.pcd', '.obj', '.stl')):
        return bool(pob.get('las'))
    return fl.startswith('_wynik/') or bool(re.fullmatch(r'foto_[0-9_]+\.jpg', f))


LOGOWANIE = """<!doctype html><html lang="pl"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Pomiary LiDAR - logowanie</title><style>body{margin:0;height:100vh;display:flex;align-items:center;justify-content:center;background:#111827;font:15px system-ui,sans-serif}
form{background:#fff;padding:28px;border-radius:14px;width:min(340px,90vw);box-shadow:0 20px 50px rgba(0,0,0,.4)}h1{font-size:18px;margin:0 0 16px}
input{width:100%;padding:10px;border:1px solid #d1d5db;border-radius:8px;font:inherit;box-sizing:border-box}button{margin-top:12px;width:100%;padding:10px;border:0;border-radius:8px;background:#2563eb;color:#fff;font:inherit;cursor:pointer}
.b{color:#dc2626;margin:8px 0 0}</style></head><body><form method="post" action="/zaloguj"><h1>📐 Pomiary LiDAR</h1>
<input type="password" name="haslo" placeholder="hasło" autofocus><!--blad--><button>Zaloguj</button></form></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _zewnetrzny(self):
        """Ruch z internetu: przez tunel Cloudflare (naglowki CF-*) albo z adresu publicznego."""
        if self.headers.get('CF-Connecting-IP') or self.headers.get('CF-Ray'):
            return True
        try:
            ip = ipaddress.ip_address(self.client_address[0])
            return not (ip.is_private or ip.is_loopback)
        except ValueError:
            return True

    def _zalogowany(self):
        sekret = os.environ.get('LIDAR_SEKRET', '')
        for c in (self.headers.get('Cookie') or '').split(';'):
            a, _, b = c.strip().partition('=')
            if a == 'lidar' and sekret and '.' in b:
                wazne, podpis = b.split('.', 1)
                ok = hmac.compare_digest(podpis, hmac.new(sekret.encode(), wazne.encode(), 'sha256').hexdigest())
                if ok and wazne.isdigit() and int(wazne) > time.time():
                    return True
        return False

    def _klient(self):
        for c in (self.headers.get('Cookie') or '').split(';'):
            a, _, b = c.strip().partition('=')
            if a == 'klient':
                r = udost_wazny(b)
                if r:
                    r = dict(r); r['_tok'] = b
                return r
        return None

    def _lan(self):
        """Siec domowa bez hasla; z zewnatrz (Cloudflare) tylko po zalogowaniu. Link klienta (ciasteczko "klient") ma
        pierwszenstwo - tylko odczyt wybranych nagran (KLIENT_GET + l2_pdf / l2_model3d wg zgody)."""
        self.kl = self._klient()
        if self.kl:
            u = urlparse(self.path); q = {a: b[0] for a, b in parse_qs(u.query).items()}
            ok = (u.path in KLIENT_GET) if self.command == 'GET' else \
                 (u.path == '/api/l2_pdf' and (self.kl.get('pobieranie') or {}).get('pdf')) or (u.path == '/api/l2_model3d' and (self.kl.get('pobieranie') or {}).get('las'))
            if ok and q.get('n') and q['n'] not in (self.kl.get('sesje') or []):
                ok = False
            if ok and u.path == '/plik' and not klient_plik_ok(self.kl, q.get('f', '')):
                ok = False
            if not ok:
                self._json({'blad': 'niedostępne w widoku udostępnionym'}, 403)
            return bool(ok)
        if not self._zewnetrzny() or self._zalogowany():
            return True
        u = urlparse(self.path)
        if not os.environ.get('LIDAR_HASLO_HASH'):
            self.send_error(403, 'Dostep z zewnatrz wylaczony (brak hasla na serwerze)')
        elif self.command == 'GET' and u.path == '/':
            self._wyslij(200, 'text/html; charset=utf-8', LOGOWANIE.encode())
        else:
            self._json({'blad': 'zaloguj sie'}, 401)
        return False

    def _logowanie(self):
        dl = int(self.headers.get('Content-Length') or 0)
        q = parse_qs(self.rfile.read(min(dl, 2000)).decode('utf-8', 'replace'))
        haslo = (q.get('haslo') or [''])[0]
        wzor = os.environ.get('LIDAR_HASLO_HASH', '')
        if wzor and hmac.compare_digest(hashlib.sha256(haslo.encode()).hexdigest(), wzor):
            wazne = str(int(time.time()) + 30 * 86400)
            podpis = hmac.new(os.environ.get('LIDAR_SEKRET', '').encode(), wazne.encode(), 'sha256').hexdigest()
            self.send_response(303)
            self.send_header('Location', '/')
            self.send_header('Set-Cookie', f'lidar={wazne}.{podpis}; Max-Age={30 * 86400}; Path=/; HttpOnly; Secure; SameSite=Lax')
            self.end_headers()
        else:
            time.sleep(1.5)
            self._wyslij(200, 'text/html; charset=utf-8', LOGOWANIE.replace('<!--blad-->', '<p class="b">Złe hasło</p>').encode())

    def _wyslij(self, kod, typ, dane, naglowki=()):
        self.send_response(kod)
        self.send_header('Content-Type', typ); self.send_header('Content-Length', str(len(dane)))
        self.send_header('Cache-Control', 'no-store')
        for a, b in naglowki:
            self.send_header(a, b)
        self.end_headers(); self.wfile.write(dane)

    def _plik_etag(self, p, typ='application/octet-stream'):
        """Plik z ETag: ponowne otwarcie = 304, bez przesylania."""
        st = os.stat(p); etag = '"%x-%x"' % (st.st_mtime_ns, st.st_size); t = (self.headers.get('If-None-Match') or '').removeprefix('W/') == etag
        self.send_response(304 if t else 200); self.send_header('ETag', etag); self.send_header('Cache-Control', 'no-cache')
        if not t:
            self.send_header('Content-Type', typ); self.send_header('Content-Length', str(st.st_size))
        self.end_headers()
        if not t:
            with open(p, 'rb') as fh:
                for b in iter(lambda: fh.read(1 << 18), b''):
                    self.wfile.write(b)

    def _json(self, obj, kod=200):
        self._wyslij(kod, 'application/json; charset=utf-8', json.dumps(obj, ensure_ascii=False).encode())

    def do_GET(self):
        up = urlparse(self.path).path
        if up.startswith('/k/'):                                  # link klienta
            tok = up[3:].strip('/')
            if tok == 'wyjdz':
                self.send_response(303); self.send_header('Location', '/'); self.send_header('Set-Cookie', 'klient=; Max-Age=0; Path=/'); self.end_headers(); return
            r = udost_wazny(tok)
            if not r:
                return self._wyslij(410, 'text/html; charset=utf-8', '<!doctype html><meta charset="utf-8"><body style="font:16px system-ui;padding:40px">Link wygasł albo został odwołany. Poproś o nowy.</body>'.encode())
            self.send_response(303); self.send_header('Location', '/')
            self.send_header('Set-Cookie', f'klient={tok}; Max-Age={int(r["wazne_do"] - time.time())}; Path=/; HttpOnly; SameSite=Lax' + ('; Secure' if self._zewnetrzny() else ''))
            self.end_headers()
            with UDOST_LOCK:
                d = udost_wczytaj()
                if tok in d:
                    d[tok]['otwarcia'] = d[tok].get('otwarcia', 0) + 1; d[tok]['ostatnio'] = time.strftime('%Y-%m-%d %H:%M'); udost_zapisz(d)
            return
        if not self._lan():
            return
        u = urlparse(self.path); q = {a: b[0] for a, b in parse_qs(u.query).items()}
        if u.path == '/api/ja':
            kl = self.kl
            return self._json({'klient': {'nazwa': kl.get('nazwa'), 'wazne_do': time.strftime('%Y-%m-%d', time.localtime(kl['wazne_do'])),
                                          'pobieranie': kl.get('pobieranie') or {}} if kl else None})
        if u.path == '/api/udostepnienia':
            d = udost_wczytaj(); teraz = time.time()
            return self._json([dict(v, klucz=t, link=os.environ.get('LIDAR_ADRES_ZEWN', 'https://lidar.bms.co.pl') + '/k/' + t,
                                    aktywne=(not v.get('odwolane') and v.get('wazne_do', 0) > teraz),
                                    wazne_do_txt=time.strftime('%Y-%m-%d', time.localtime(v.get('wazne_do', 0))))
                               for t, v in sorted(d.items(), key=lambda x: -x[1].get('utworzono', 0))])
        if u.path == '/':
            with open(os.path.join(TU, 'przegladarka.html'), 'rb') as f:   # no-cache: po aktualizacji zawsze nowa strona (tez przez Cloudflare)
                return self._wyslij(200, 'text/html; charset=utf-8', f.read(), [('Cache-Control', 'no-cache, no-store, must-revalidate')])
        if u.path in ('/static/three.module.js', '/static/OrbitControls.js'):
            with open(os.path.join(TU, 'static', os.path.basename(u.path)), 'rb') as f:
                return self._wyslij(200, 'text/javascript; charset=utf-8', f.read(), [('Cache-Control', 'max-age=86400')])
        if u.path == '/api/sesje':
            if self.kl:
                return self._json([x for x in sesje() if x['n'] in (self.kl.get('sesje') or [])])
            return self._json(sesje())
        if u.path == '/api/surowe':
            return self._json(surowe_lista())
        k = katalog(q.get('n'))
        if u.path.startswith('/api/') and not k:
            return self._json({'blad': 'nie ma takiej sesji'}, 404)
        if u.path == '/api/sesja':
            pliki = sorted(p for p in os.listdir(k) if os.path.isfile(os.path.join(k, p)))
            wyn = sorted('_wynik/' + p for p in os.listdir(os.path.join(k, '_wynik'))
                         if p in ('rzut.dxf', 'podglad.png', 'przekroje.dxf', 'model3d.dxf', 'model3d.obj', 'log.txt', 'blad.txt', 'pomieszczenia.csv', 'pomieszczenia.png',
                                   'kf.npz', 'kawalki_zlozone_log.txt', 'kawalki_cad_log.txt')
                         or (p.startswith('przekroj_') and p.endswith('.jpg'))
                         or (p.startswith('porownanie_') and p.endswith('.png'))) if os.path.isdir(os.path.join(k, '_wynik')) else []
            pj = os.path.join(k, '_wynik', 'przekroje.json')
            prz = json.load(open(pj, encoding='utf-8')) if os.path.exists(pj) else []
            return self._json({'info': info(k), 'stan': stan_wyniku(q['n'], k), 'postep': postepy().get(q['n']), 'pliki': pliki, 'wyniki': wyn, 'przekroje': prz,
                               'porownanie': stan_por(q['n'], k), 'cad': stan_cad(q['n'], k), 'czujniki': czujniki(k), 'l2': stan_l2(q['n'], k),
                               'kawalki': {'stan': W_KAW.get(q['n']) or ('gotowe' if os.path.exists(os.path.join(k, '_wynik', 'kawalki.dxf')) else
                                           ('brak danych' if not os.path.exists(os.path.join(k, '_wynik', 'kf.npz')) else 'brak')),
                                           'uloz': stan_uloz(q['n'], k), 'zloz': stan_zloz(q['n'], k)},
                               'pomieszczenia': {'stan': W_POM.get(q['n']) or ('gotowe' if os.path.exists(os.path.join(k, '_wynik', 'pomieszczenia.json')) else
                                                 ('brak danych' if not os.path.exists(os.path.join(k, '_wynik', 'mapa.json')) else 'brak'))},
                               'znaczniki': znaczniki(k), 'oprawy': SW.wiersze_pom(k), 'grzejniki': SW.wiersze_grz(k),
                               'okna': SW.wiersze_okn(k)})
        if u.path == '/api/mapa':
            p = os.path.join(k, '_wynik', 'mapa.json')
            if not os.path.exists(p):
                return self._json({'blad': 'mapa jeszcze nie policzona'}, 404)
            with open(p, 'rb') as f:
                dane = f.read()
            nz = json.dumps(__import__('json').load(open(os.path.join(k, '_wynik', 'nazwy.json'), encoding='utf-8'))
                            if os.path.exists(os.path.join(k, '_wynik', 'nazwy.json')) else {}, ensure_ascii=False)
            pk = os.path.join(k, 'kontrola.json')
            ko = open(pk, 'rb').read() if os.path.exists(pk) else b'[]'
            pp = os.path.join(k, '_wynik', 'pomieszczenia.json')
            po = open(pp, 'rb').read() if os.path.exists(pp) else b'null'
            return self._wyslij(200, 'application/json; charset=utf-8', b'{"mapa":' + dane + b',"nazwy":' + nz.encode() + b',"kontrola":' + ko +
                                b',"pomieszczenia":' + po + b'}')
        if u.path == '/api/l2_kontrolne':
            return self._json(kontrolne_l2(q.get('n'), k))
        if u.path == '/api/l2_ciecie':
            # plaster poziomy chmury L2 na wysokosci h nad podloga wybranej kondygnacji - warstwa "Ciecie" na planie
            wy = l2_wy(k, 'petle' if q.get('w') == 'petle' else 'bez')
            if not os.path.isfile(os.path.join(wy, 'chmura.pcd')) or not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak chmury albo planu - policz mape'}, 409)
            try:
                h = min(5.0, max(0.05, float(q.get('h', '1').replace(',', '.'))))
                grub = min(0.5, max(0.02, float(q.get('grub', '0.10').replace(',', '.'))))
                kn = int(q.get('k', '0'))
            except ValueError:
                return self._json({'blad': 'zla wysokosc'}, 400)
            import numpy as np
            sys.path.insert(0, os.path.join(REPO, 'l2'))
            import l2_ciecia
            P = l2_ciecia.chmura(wy); PL = l2_ciecia.plan(wy)
            if not 0 <= kn < len(PL['kondygnacje']):
                return self._json({'blad': 'nie ma takiej kondygnacji'}, 404)
            kd = PL['kondygnacje'][kn]; z = kd['podl'] + h
            Q = P[(P[:, 2] > z - grub / 2) & (P[:, 2] < z + grub / 2), :2].astype(float)
            mn, mx = np.array(kd['min']), np.array(kd['max'])
            Q = Q[((Q >= mn - 0.2) & (Q <= mx + 0.2)).all(1)]
            ij = np.unique(np.floor(Q / 0.04).astype(np.int64), axis=0) * 0.04 + 0.02 if len(Q) else np.zeros((0, 2))
            return self._json({'h': h, 'grub': grub, 'z': round(float(z), 3), 'pkt': np.round(ij, 2).tolist()})
        if u.path == '/api/l2_audyt':
            # 4.12.2026: zakladka Audyt - dane audytu (przegrody, nosniki, PV) + wskazniki referencyjne
            pa = os.path.join(l2_wy(k, 'bez'), 'audyt.json')
            try:
                a = json.load(open(pa, encoding='utf-8')) if os.path.isfile(pa) else {}
            except (OSError, ValueError):
                a = {}
            wsk = json.load(open(os.path.join(REPO, 'l2', 'audyt_wskazniki.json'), encoding='utf-8'))
            return self._json({'audyt': a, 'wsk': wsk})
        if u.path == '/api/l2_plan':
            # dane interaktywnego planu L2: geometria z plan.json + przekroje + zdjecia/znaczniki polozone na trasie
            wy = l2_wy(k, q.get('w'))
            pp = os.path.join(wy, 'plan.json')
            if not os.path.isfile(pp):
                log_ = ''
                for f_ in ('rzut2.log', 'rzut.log', 'blad.txt'):
                    try:
                        log_ = open(os.path.join(wy, f_), encoding='utf-8', errors='replace').read()[-500:].strip()
                        if log_:
                            log_ = f_ + ': ' + log_; break
                    except OSError:
                        pass
                return self._json({'blad': 'brak plan.json', 'przelicz': os.path.isfile(os.path.join(wy, 'chmura.pcd')), 'log': log_,
                                   'liczy': W_L2N.get((q['n'], q.get('w') or 'bez'))}, 404)
            pl = json.load(open(pp, encoding='utf-8'))
            pj = os.path.join(wy, 'przekroje.json')
            pl['przekroje'] = json.load(open(pj, encoding='utf-8')) if os.path.isfile(pj) else []
            pl['znaczniki'] = znaczniki_na_trasie(k, pl.get('trasa') or [])
            pl['klatki'] = klatki_na_trasie(k, pl.get('trasa') or [])
            try:                                               # 17.12.2026: okna, drzwi, grzejniki, oprawy ze zdjec (l2/obiekty.py)
                po_ = os.path.join(k, '_wynik', 'l2', 'petle', 'obiekty.json')
                pl['obiekty'] = json.load(open(po_, encoding='utf-8'))['obiekty'] if q.get('w') == 'petle' and os.path.isfile(po_) else []
            except (OSError, ValueError, KeyError):
                pl['obiekty'] = []
            try:
                pl['klimat'] = klimat_na_trasie(k, pl.get('trasa') or [])
            except Exception as e:                             # zly plik czujnika nie psuje planu
                pl['klimat'] = []; print('klimat:', e, flush=True)
            try:                                               # 18.12.2026: opisy roslin (gatunek, obwod, stan) na planie terenu
                sys.path.insert(0, os.path.join(REPO, 'l2')) if os.path.join(REPO, 'l2') not in sys.path else None
                import zielen_opis as ZO
                for k_ in pl.get('kondygnacje', []):
                    if k_.get('teren'):
                        k_['teren']['zielen'] = ZO.polacz(k_['teren']['zielen'], ZO.wczytaj(wy), float(pl.get('obrot') or 0))
            except Exception as e:
                print('zielen:', e, flush=True)
            pl['wyciete'] = []
            try:
                _pc = json.load(open(os.path.join(wy, 'przyciecie.json')))
                pl['przyciecie'] = bool(_pc.get('wl', True)); pl['przyciecie_zapas_cm'] = _pc.get('zapas_cm')
            except (OSError, ValueError):
                pl['przyciecie'] = os.environ.get('L2_PRZYTNIJ', '1') != '0'
            if os.path.isfile(os.path.join(wy, 'wyciete.json')):
                try:
                    r_ = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_wytnij.py'), wy, 'plan'], capture_output=True, text=True, timeout=30)
                    pl['wyciete'] = json.loads(r_.stdout or '[]')
                except Exception:
                    pass
            pl['liczy'] = W_L2N.get((q['n'], q.get('w') or 'bez'))
            pl['rzut_blad'] = W_L2_BLAD.get((q['n'], q.get('w') or 'bez'))
            pr = os.path.join(wy, 'pomieszczenia_poprawione.json')     # reczne poprawki pomieszczen (l2_pom_edycja.py)
            pl['pom_reczne'] = json.load(open(pr, encoding='utf-8')) if os.path.isfile(pr) else None
            pe_ = os.path.join(wy, 'rzut_edytor.json')                    # edytor rzutu: wezly i sciany (4.12.2026)
            pl['edytor'] = json.load(open(pe_, encoding='utf-8')) if os.path.isfile(pe_) else {}
            pk_ = os.path.join(wy, 'kondygnacje_reczne.json')
            pl['kond_reczne'] = json.load(open(pk_, encoding='utf-8')) if os.path.isfile(pk_) else {}
            pl['ustawienia'] = ustawienia(wy)
            return self._json(pl)
        if u.path == '/api/l2_siatka':
            # 17.12.2026 wieczorem: model z tekstura (l2/kolor_siatka.py): f=bin (siatka), jpg&i= (atlas), glb (do pobrania)
            wy = os.path.join(k, '_wynik', 'l2', 'petle'); f = q.get('f', 'bin')
            try:
                i = int(q.get('i', '0'))
            except ValueError:
                i = 0
            pk = {'bin': 'siatka.bin', 'jpg': f'siatka_{i}.jpg', 'glb': 'siatka.glb'}.get(f)
            if not pk or not os.path.isfile(os.path.join(wy, pk)):
                return self._json({'blad': 'brak modelu z tekstura (l2/kolor_siatka.py)'}, 404)
            typ = {'bin': 'application/octet-stream', 'jpg': 'image/jpeg', 'glb': 'model/gltf-binary'}[f]
            dod = [('Cache-Control', 'no-cache')] + ([('Content-Disposition', 'attachment; filename="model_' + os.path.basename(k) + '.glb"')] if f == 'glb' else [])
            with open(os.path.join(wy, pk), 'rb') as fh:
                return self._wyslij(200, typ, fh.read(), dod)
        if u.path == '/api/l2_plaszczyzny':
            # 17.12.2026 wieczorem: sciany/podlogi/sufity z tekstura ze zdjec (l2/kolor_plaszczyzny.py)
            wy = os.path.join(k, '_wynik', 'l2', 'petle'); f = q.get('f', 'json')
            try:
                i = int(q.get('i', '0'))
            except ValueError:
                i = 0
            pk = {'json': 'plaszczyzny.json', 'kol': f'plaszczyzny_{i}.jpg', 'maska': f'plaszczyzny_maska_{i}.png'}.get(f)
            if not pk or not os.path.isfile(os.path.join(wy, pk)):
                return self._json({'blad': 'brak powierzchni z tekstura (l2/kolor_plaszczyzny.py)'}, 404)
            typ = {'json': 'application/json', 'kol': 'image/jpeg', 'maska': 'image/png'}[f]
            with open(os.path.join(wy, pk), 'rb') as fh:
                return self._wyslij(200, typ, fh.read(), [('Cache-Control', 'no-cache')])
        if u.path == '/api/l2_kamery':
            # 17.12.2026 wieczorem: polozenia kamery plecaka dla klatek (l2/kamera_kolor.py -> kamery.json) - zdjecia w 3D
            pk = os.path.join(k, '_wynik', 'l2', 'petle', 'kamery.json')
            if not os.path.isfile(pk):
                return self._json({'blad': 'brak kamery.json (l2/kamera_kolor.py)'}, 404)
            with open(pk, 'rb') as fh:
                return self._wyslij(200, 'application/json', fh.read(), [('Cache-Control', 'no-cache')])
        if u.path == '/api/l2_kolory':
            # 17.12.2026: kolory z kamery plecaka dla punktow podgladu 3D (l2/kamera_kolor.py -> chmura_kolor.npz)
            wy = os.path.join(k, '_wynik', 'l2', 'petle' if q.get('w') == 'petle' else '')
            pod = os.path.join(wy, 'podglad3d_gesty.bin' if q.get('g') == '1' else 'podglad3d.bin')
            npz = os.path.join(wy, 'chmura_kolor.npz')
            if not os.path.isfile(npz):
                return self._json({'blad': 'chmura nie jest pokolorowana (l2/kamera_kolor.py)'}, 404)
            if not os.path.isfile(pod):
                return self._json({'blad': 'najpierw wczytaj chmure 3D'}, 404)
            rgb = pod + '.rgb'
            with PODGLAD3D:
                if not os.path.isfile(rgb) or os.path.getmtime(rgb) < max(os.path.getmtime(npz), os.path.getmtime(pod)):
                    r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_podglad3d.py'), '--kolory', pod, npz],
                                       capture_output=True, text=True, env=ENV_DZIECI, timeout=600)
                    if r.returncode != 0 or not os.path.isfile(rgb):
                        return self._json({'blad': 'kolory nieudane: ' + (r.stderr or r.stdout)[-400:]}, 500)
                if q.get('z') == '1':
                    rgb = podglad_z(pod, rgb)
                    if not rgb:
                        return self._json({'blad': 'kolory nieudane (ściskanie)'}, 500)
            return self._plik_etag(rgb)
        if u.path == '/api/l2_chmura':
            # lekka chmura do podgladu 3D w przegladarce (l2/l2_podglad3d.py), robiona przy pierwszym otwarciu i po przeliczeniu
            wy = os.path.join(k, '_wynik', 'l2', 'petle' if q.get('w') == 'petle' else '')
            gesty = q.get('g') == '1'                                  # komputer: 2 cm, do 2,5 mln pkt (suwak gestosci)
            pcd, pod = os.path.join(wy, 'chmura.pcd'), os.path.join(wy, 'podglad3d_gesty.bin' if gesty else 'podglad3d.bin')
            if os.path.isfile(os.path.join(wy, 'chmura_gesta.pcd')):     # wszystkie punkty L2 (l2_petle --surowe)
                pcd = os.path.join(wy, 'chmura_gesta.pcd')
            if os.path.isfile(os.path.join(wy, 'chmura_pelna.pcd')):     # przy postojach: podglad bez odchudzania (l2_postoje.py)
                pcd = os.path.join(wy, 'chmura_pelna.pcd')
            if not os.path.isfile(pcd):
                return self._json({'blad': 'brak chmury - policz mape'}, 404)
            with PODGLAD3D:
                # 4.12.2026: limit gestego podgladu 12 mln pkt (L2_PODGLAD_MAX); plik .max obok = z jakim limitem zrobiony
                pmax = os.path.join(wy, 'podglad3d_gesty.max')
                inny_max = gesty and (open(pmax).read().strip() if os.path.isfile(pmax) else '') != str(PODGLAD_MAX)
                if not os.path.isfile(pod) or os.path.getmtime(pod) < os.path.getmtime(pcd) or inny_max:
                    r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_podglad3d.py'), pcd, pod]
                                       + (['--voxel', '0.02', '--max', str(PODGLAD_MAX)] if gesty else []),
                                       capture_output=True, text=True, env=ENV_DZIECI, timeout=600)
                    if r.returncode != 0 or not os.path.isfile(pod):
                        return self._json({'blad': 'podglad 3D nieudany: ' + (r.stderr or r.stdout)[-400:]}, 500)
                    if gesty:
                        open(pmax, 'w').write(str(PODGLAD_MAX))
                scisniety = podglad_z(pod) if q.get('z') == '1' else None      # 18.12.2026: ok. 3x mniej do przeslania
            # przegladarka trzyma plik w pamieci podrecznej: ponowne otwarcie tego samego nagrania = 304 bez przesylania (ETag)
            st = os.stat(pod); etag = '"%x-%x"' % (st.st_mtime_ns, st.st_size)
            if (self.headers.get('If-None-Match') or '').removeprefix('W/') == etag:
                self.send_response(304); self.send_header('ETag', etag); self.send_header('Cache-Control', 'no-cache')
                self.end_headers(); return
            with open(pod, 'rb') as fh:
                dane = fh.read()
            # zakres x, y, z (cm) w naglowku - strona wczytuje chmure strumieniowo i od pierwszych punktow zna srodek i wysokosc
            if (pod, etag) not in ZAKRES3D:
                q = array.array('H'); q.frombytes(dane[20:20 + (len(dane) - 20) // 6 * 6])
                ZAKRES3D.clear(); ZAKRES3D[(pod, etag)] = ','.join(str(max(q[i::3], default=0)) for i in range(3))
            self.send_response(200)
            for a, b in (('Content-Type', 'application/octet-stream'), ('Content-Length', str(os.path.getsize(scisniety) if scisniety else len(dane))), ('Cache-Control', 'no-cache'),
                         ('ETag', etag), ('X-L2-Max', ZAKRES3D[(pod, etag)])):
                self.send_header(a, b)
            self.end_headers()
            if scisniety:
                with open(scisniety, 'rb') as fh:
                    dane = fh.read()
            for i in range(0, len(dane), 1 << 20):              # po 1 MB - strona pokazuje chmure zanim dojdzie calosc
                self.wfile.write(dane[i:i + (1 << 20)])
            return
        if u.path == '/api/klatki':
            p, L = klatki_kamery(k)
            t0 = L[0][1] if L else 0
            return self._json({'jest_oryginal': os.path.isfile(os.path.join(k, 'kamera.bin')), 'jest_anon': os.path.isfile(p),
                               'klatki': [{'poz': poz, 't': round((t - t0) / 1e9, 1)} for poz, t, _n in L]})
        if u.path == '/klatka':
            if not k:
                return self.send_error(404)
            p, L = klatki_kamery(k)
            try:
                poz = int(q.get('poz', '-1'))
            except ValueError:
                poz = -1
            r = next((x for x in L if x[0] == poz), None)
            if not r:
                return self.send_error(404)
            with open(p, 'rb') as f:
                f.seek(poz + 18)
                dane = f.read(r[2])
            if q.get('m') == '1':
                dane = miniatura_jpg(dane)
            return self._wyslij(200, 'image/jpeg', dane, [('Cache-Control', 'max-age=86400')])
        if u.path == '/plik':
            f = q.get('f', '')
            if not k or not PLIK_RE.match(f):
                return self.send_error(404)
            p = os.path.join(k, f)
            # twarze: zdjecia i klatki kamery tylko po zamazaniu (l2/twarze.py); oryginaly nie wychodza z serwera
            if re.fullmatch(r'foto_[0-9_]+\.jpg', f) and os.path.isfile(p):
                pa = os.path.join(k, '_anon', f)
                if not os.path.isfile(pa) or os.path.getmtime(pa) < os.path.getmtime(p):
                    try:
                        sys.path.insert(0, os.path.join(REPO, 'l2'))
                        import twarze
                        twarze.zdjecia(k)
                    except BaseException as e:
                        return self._wyslij(503, 'text/plain; charset=utf-8',
                                            f'Zdjęcie czeka na zamazanie twarzy ({e})'.encode())
                p = pa
            elif os.path.basename(f) == 'kamera.bin':
                p = os.path.join(k, 'kamera_anon.bin')
            elif os.path.basename(f) == 'rzut.dxf' and os.path.isfile(os.path.join(os.path.dirname(p), 'rzut_dxf.pkl')):
                try:                                            # rzut.dxf na zadanie (4.12.2026) - przy pierwszym pobraniu
                    sys.path.insert(0, os.path.join(REPO, 'l2')); sys.path.insert(0, os.path.join(REPO, 'mapa'))
                    import rzut_dxf
                    rzut_dxf.zapewnij(os.path.dirname(p))
                except Exception as e:
                    return self._wyslij(500, 'text/plain; charset=utf-8', f'Nie udalo sie zrobic rzut.dxf: {e}'.encode())
            if not os.path.isfile(p):
                return self.send_error(404)
            typ = {'jpg': 'image/jpeg', 'png': 'image/png', 'json': 'application/json', 'txt': 'text/plain; charset=utf-8',
                   'csv': 'text/csv; charset=utf-8', 'log': 'text/plain; charset=utf-8', 'pdf': 'application/pdf'}.get(f.rsplit('.', 1)[1], 'application/octet-stream')
            jedn = q.get('jedn', 'm')
            nazwa = os.path.basename(f)
            if f.endswith('.dxf') and jedn in ('cm', 'mm') and not nazwa.startswith('rzut_cad'):
                # rysunek zapisany w metrach -> przeliczenie na cm/mm (skala 1:1 w CAD), warstwy bez zmian
                sys.path.insert(0, os.path.join(REPO, 'mapa'))
                from dxf_wspolne import w_jednostkach
                dane = w_jednostkach(p, jedn)
                nazwa = nazwa[:-4] + '_' + jedn + '.dxf'
            else:
                with open(p, 'rb') as fh:
                    dane = fh.read()
            nag = [('Content-Disposition', f'attachment; filename="{q["n"]}_{nazwa}"')] \
                if f.endswith(('.dxf', '.bin', '.csv', '.pcd', '.xml', '.las', '.ply')) else []
            return self._wyslij(200, typ, dane, nag)
        self.send_error(404)

    def do_POST(self):
        if urlparse(self.path).path == '/zaloguj':
            return self._logowanie()
        if not self._lan():
            return
        u = urlparse(self.path); q = {a: b[0] for a, b in parse_qs(u.query).items()}
        if u.path == '/api/udostepnij':
            k = katalog(q.get('n'))
            if not k:
                return self._json({'blad': 'nie ma takiej sesji'}, 404)
            bud = info(k).get('budynek') or ''
            ses = [x['n'] for x in sesje() if x['budynek'] == bud] if q.get('zakres') == 'budynek' and bud else [q['n']]
            try:
                dni = max(1, min(365, int(q.get('dni', '30'))))
            except ValueError:
                dni = 30
            tok = secrets.token_urlsafe(18)
            rec = {'nazwa': (q.get('nazwa') or 'klient')[:80], 'budynek': bud, 'sesje': ses, 'utworzono': time.time(),
                   'wazne_do': time.time() + dni * 86400, 'pobieranie': {x: q.get(x) == '1' for x in ('pdf', 'dxf', 'las')}}
            with UDOST_LOCK:
                d = udost_wczytaj(); d[tok] = rec; udost_zapisz(d)
            return self._json({'ok': True, 'link': os.environ.get('LIDAR_ADRES_ZEWN', 'https://lidar.bms.co.pl') + '/k/' + tok, 'nagran': len(ses)})
        if u.path == '/api/udostepnij_odwolaj':
            with UDOST_LOCK:
                d = udost_wczytaj()
                if q.get('klucz') not in d:
                    return self._json({'blad': 'nie ma takiego linku'}, 404)
                d[q['klucz']]['odwolane'] = True; udost_zapisz(d)
            return self._json({'ok': True})
        if u.path == '/api/usun_wszystkie_mapy':
            ile = 0
            for n in os.listdir(ARGS.katalog):
                kk = katalog(n)
                if kk and os.path.isdir(os.path.join(kk, '_wynik')):
                    with BLOK:
                        if W_TOKU.get(n) == 'liczy':
                            continue
                    usun_wynik_2d(kk); ile += 1
            return self._json({'ok': True, 'ile': ile})
        if u.path in ('/api/usun_budynek', '/api/usun_puste'):
            # takze sesje w trakcie liczenia: liczenie jest najpierw zatrzymywane
            ile, nie = 0, 0
            for s_ in sesje():
                if u.path == '/api/usun_budynek' and s_['budynek'] != q.get('b'):
                    continue
                if u.path == '/api/usun_puste' and s_['stan'] != 'brak danych':
                    continue
                if do_kosza(s_['n']):
                    nie += 1
                else:
                    ile += 1
            return self._json({'ok': True, 'ile': ile, 'nie': nie})
        if u.path == '/api/przywroc_kosz':
            # przywrocenie wszystkich sesji z kosza (np. po pomylkowym skasowaniu); nie nadpisuje istniejacych
            kosz = os.path.join(ARGS.katalog, '_kosz'); ile, pom = 0, 0
            for n in sorted(os.listdir(kosz)) if os.path.isdir(kosz) else []:
                nazwa = re.sub(r'_\d{14}$', '', n)
                cel = os.path.join(ARGS.katalog, nazwa)
                if os.path.exists(cel):
                    pom += 1; continue
                shutil.move(os.path.join(kosz, n), cel); ile += 1
            return self._json({'ok': True, 'ile': ile, 'pominieto': pom})
        if u.path == '/api/cad_wgraj':
            b = q.get('b', '')
            if not b:
                return self._json({'blad': 'brak nazwy budynku'}, 400)
            dl = int(self.headers.get('Content-Length') or 0)
            if dl <= 0 or dl > 200 * 1024 * 1024:
                return self._json({'blad': 'plik pusty albo za duzy (max 200 MB)'}, 400)
            dane = self.rfile.read(dl)
            kc = katalog_cad(b); os.makedirs(kc, exist_ok=True)
            tmp = os.path.join(kc, 'nowy.dxf')
            with open(tmp, 'wb') as f:
                f.write(dane)
            try:
                sys.path.insert(0, os.path.join(REPO, 'mapa'))
                from dopasuj_cad import warstwy_dxf, domyslna_warstwa
                lista, jedn_plik = warstwy_dxf(tmp)
            except Exception as e:
                os.remove(tmp)
                return self._json({'blad': f'nie umiem odczytac DXF: {e}'}, 400)
            if not lista:
                os.remove(tmp)
                return self._json({'blad': 'w pliku nie ma linii ani polilinii'}, 400)
            os.replace(tmp, os.path.join(kc, 'rzut.dxf'))
            ust = {'nazwa_pliku': q.get('nazwa', 'rzut.dxf')[:120], 'warstwy': lista[:200], 'warstwa': domyslna_warstwa(lista),
                   'jedn': 'auto', 'jedn_plik': jedn_plik, 'wgrano': time.strftime('%Y-%m-%d %H:%M')}
            with open(os.path.join(kc, 'cad.json'), 'w', encoding='utf-8') as f:
                json.dump(ust, f, ensure_ascii=False)
            return self._json({'ok': True, 'rzut': ust})
        if u.path == '/api/cad_ustaw':
            b = q.get('b', ''); ust = ustawienia_cad(b)
            if not ust:
                return self._json({'blad': 'najpierw wgraj rzut DXF'}, 404)
            if q.get('warstwa') in [w for w, _ in ust['warstwy']]:
                ust['warstwa'] = q['warstwa']
            if q.get('jedn') in ('auto', 'm', 'cm', 'mm'):
                ust['jedn'] = q['jedn']
            with open(os.path.join(katalog_cad(b), 'cad.json'), 'w', encoding='utf-8') as f:
                json.dump(ust, f, ensure_ascii=False)
            return self._json({'ok': True, 'rzut': ust})
        if u.path == '/api/zatrzymaj_wszystko':
            with BLOK:
                nazwy = set(W_TOKU) | set(W_POR) | set(W_CAD) | set(W_KAW) | set(W_L2) | set(W_POM) | {n_ for _, n_ in PROC}
            ile = sum(zatrzymaj(n_) for n_ in nazwy)
            return self._json({'ok': True, 'ile': ile})
        if u.path == '/api/oproznij_kosz':
            shutil.rmtree(os.path.join(ARGS.katalog, '_kosz'), ignore_errors=True)
            return self._json({'ok': True})
        if u.path == '/api/usun_surowe':
            # n=sesja albo tresc JSON ["sesja", ...]
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                lista = json.loads(self.rfile.read(dl) or b'[]') if dl else [q.get('n')]
            except ValueError:
                return self._json({'blad': 'zla lista nagran'}, 400)
            zw, bledy = 0, []
            for n_ in lista:
                b_, e_ = usun_surowe(str(n_))
                zw += b_
                if e_:
                    bledy.append(f'{n_}: {e_}')
            return self._json({'ok': True, 'zwolniono_mb': round(zw / 1e6, 1), 'bledy': bledy})
        k = katalog(q.get('n'))
        if not k:
            return self._json({'blad': 'nie ma takiej sesji'}, 404)
        if u.path == '/api/l2_kontrolne':                # zapis wymiarow kontrolnych tego nagrania (tresc: lista wierszy JSON)
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                W = json.loads(self.rfile.read(dl) or b'[]')
                assert isinstance(W, list) and len(W) <= 300
            except (ValueError, AssertionError):
                return self._json({'blad': 'zla lista wymiarow'}, 400)
            sys.path.insert(0, os.path.join(REPO, 'l2'))
            import l2_kontrolne as LK
            LK.zapisz(os.path.join(k, PLIK_KONTROLNE), [w for w in W if isinstance(w, dict)])
            return self._json(kontrolne_l2(q.get('n'), k))
        if u.path == '/api/wzorcowe':                    # oznaczenie / zdjecie oznaczenia nagrania wzorcowego (w=1 / w=0)
            pw = os.path.join(k, PLIK_WZORCOWE)
            if q.get('w') == '1':
                open(pw, 'w', encoding='utf-8').write(time.strftime('%Y-%m-%d %H:%M') + ' nagranie wzorcowe - surowe dane chronione\n')
            elif os.path.exists(pw):
                os.remove(pw)
            return self._json({'ok': True, 'wzorcowe': wzorcowe(k)})
        if u.path == '/api/przelicz':
            if not czujniki(k)['d500']:
                return self._json({'blad': 'w tej sesji nie nagrywal D500 - mape liczy sie w zakladce „Unitree L2”'}, 409)
            for b in ('blad.txt', 'zatrzymane.txt'):
                b = os.path.join(k, '_wynik', b)
                if os.path.exists(b):
                    os.remove(b)
            with BLOK:                       # juz czeka w kolejce automatu -> przesun na poczatek
                if W_TOKU.get(q['n']) == 'czeka':
                    W_TOKU.pop(q['n'])
            zlec(q['n'], pilne=True)
            return self._json({'ok': True})
        if u.path == '/api/l2_licz':
            if not czujniki(k)['l2']:
                return self._json({'blad': 'w tej sesji nie ma danych z LiDAR-u 3D (l2.bin / livox.bin)'}, 409)
            if zrodlo_l2(k) == 'chmura':
                return self._json({'blad': 'to nagranie to zaimportowana gotowa chmura - Point-LIO nie jest potrzebny; uzyj "Przelicz rzut z gotowej chmury"'}, 409)
            if not skrypt_l2():
                return self._json({'blad': 'Brak programu l2_mapa - uruchom na Dellu: bash ~/GOLlidar/l2/instaluj_l2.sh'}, 409)
            with BLOK:
                if q['n'] in W_L2:
                    return self._json({'blad': 'mapa tej sesji juz jest w kolejce'}, 409)
                W_L2[q['n']] = 'czeka'
            KOLEJKA_L2.put(q['n'])
            return self._json({'ok': True})
        if u.path == '/api/l2_pom':
            # reczne poprawianie pomieszczen: wskazanie, sciana/domkniecie, podzial, laczenie, usuwanie, nazwa
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            op = q.get('op', '')
            if op not in ('start', 'dodaj', 'obrys', 'sciana', 'podziel', 'polacz', 'usun', 'usun_sciane', 'nazwa', 'drzwi', 'reset', 'cofnij', 'przesun_sciane', 'rozetnij_sciane'):
                return self._json({'blad': 'zla operacja'}, 400)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak plan.json - przelicz rzut z chmury'}, 409)
            arg = [sys.executable, os.path.join(REPO, 'l2', 'l2_pom_edycja.py'), wy, op]
            try:
                for x in ('k', 'id', 'id2'):
                    if q.get(x, '') != '':
                        arg += ['--' + x, str(int(q[x]))]
                for x in ('x', 'y', 'x2', 'y2', 'r'):
                    if q.get(x, '') != '':
                        arg += ['--' + x, str(float(q[x]))]
            except ValueError:
                return self._json({'blad': 'zle parametry'}, 400)
            if q.get('nazwa'):
                arg += ['--nazwa', q['nazwa'][:60]]
            if op == 'obrys':                           # narozniki klikniete na planie: x,y;x,y;...
                lz = r'-?\d+(\.\d+)?'
                if not re.fullmatch(f'{lz},{lz}(;{lz},{lz}){{2,80}}', q.get('pts', '')):
                    return self._json({'blad': 'obrys: co najmniej 3 narozniki'}, 400)
                arg += ['--pts', q['pts']]
            with BLOK:
                if (q['n'], w) in W_L2N:
                    return self._json({'blad': 'chwila - trwa: ' + W_L2N[(q['n'], w)]}, 409)
                W_L2N[(q['n'], w)] = 'pomieszczenia'
            try:
                r = subprocess.run(arg, capture_output=True, text=True, env=ENV_DZIECI, timeout=900)
            finally:
                with BLOK:
                    W_L2N.pop((q['n'], w), None)
            if r.returncode != 0:
                return self._json({'blad': (r.stderr or r.stdout).strip()[-500:]}, 500)
            return self._json({'ok': True})
        if u.path == '/api/l2_zielen':
            # 18.12.2026: karta rosliny z planu terenu -> zielen_opis.json (gatunek, obwody, stan, uwagi, 'to nie roslina')
            wy = l2_wy(k, 'petle' if q.get('w') == 'petle' else 'bez')
            try:
                sys.path.insert(0, os.path.join(REPO, 'l2')) if os.path.join(REPO, 'l2') not in sys.path else None
                import zielen_opis as ZO
                r = json.loads(self.rfile.read(min(int(self.headers.get('Content-Length') or 0), 20000)).decode('utf-8'))
                r = {a: (str(b)[:300] if isinstance(b, str) else b) for a, b in r.items()}
                with BLOK:
                    ZO.zapisz(wy, r, float(json.load(open(os.path.join(wy, 'plan.json'), encoding='utf-8')).get('obrot') or 0))
            except (ValueError, KeyError, TypeError, OSError) as e:
                return self._json({'blad': f'nie zapisano: {e}'}, 400)
            return self._json({'ok': True})
        if u.path == '/api/l2_kond_reczne':
            # korekta kondygnacji z dalmierza: wysokosc glowicy L2 nad podloga i wysokosc pomieszczenia -> ponowny rzut
            w = 'petle' if q.get('w') == 'petle' else 'bez'
            wys_ = []
            for w_ in (('bez', 'petle') if w == 'bez' else ('petle',)):
                wy_ = l2_wy(k, w_)
                if os.path.isfile(os.path.join(wy_, 'chmura.pcd')):
                    wys_.append(wy_)
            if not wys_:
                return self._json({'blad': 'brak chmury - policz mape'}, 409)
            co = q.get('co', 'kond')                # kond (dalmierz) | obrot (calego rzutu, st.) | nazwa (kondygnacji)
            try:
                kn = str(int(q.get('k', '0')))
                rec = {}
                if co == 'kond':
                    for x in ('l2_wys', 'h'):
                        v = (q.get(x) or '').replace(',', '.').strip()
                        if v:
                            rec[x] = float(v)
                            if not 0.3 <= rec[x] <= 8:
                                raise ValueError
                elif co == 'obrot':
                    ob = float((q.get('obrot') or '0').replace(',', '.')) % 360
                    ob = ob - 360 if ob > 180 else ob
            except ValueError:
                return self._json({'blad': 'zle wartosci (metry, np. 1,55 i 2,66; obrot w stopniach)'}, 400)
            for wy_ in wys_:
                pr = os.path.join(wy_, 'kondygnacje_reczne.json')
                d_ = json.load(open(pr, encoding='utf-8')) if os.path.exists(pr) else {}
                if co == 'obrot':
                    obroc_zapisane(wy_, ob - float(d_.get('obrot') or 0.0))
                    d_['obrot'] = round(ob, 3)
                elif co == 'tryb':                      # 18.12.2026: plan jako teren / wnetrze / automat
                    d_.pop('tryb', None)
                    if q.get('tryb') in ('teren', 'wnetrze'):
                        d_['tryb'] = q['tryb']
                elif co == 'nazwa':
                    e_ = d_.get(kn) or {}; e_['nazwa'] = (q.get('nazwa') or '').strip()[:40]
                    d_[kn] = e_
                else:
                    e_ = {x: v for x, v in (d_.get(kn) or {}).items() if x not in ('l2_wys', 'h')}
                    e_.update(rec)
                    if e_:
                        d_[kn] = e_
                    else:
                        d_.pop(kn, None)
                json.dump(d_, open(pr, 'w', encoding='utf-8'))
            with BLOK:
                if (q['n'], w) in W_L2N:
                    return self._json({'blad': 'juz liczy: ' + W_L2N[(q['n'], w)]}, 409)
                W_L2N[(q['n'], w)] = 'rzut'
            threading.Thread(target=l2_przelicz_rzut, args=(q['n'], k, w), daemon=True).start()
            return self._json({'ok': True})
        if u.path in ('/api/l2_przekroj', '/api/l2_przekroj_usun', '/api/l2_poziomy', '/api/l2_model3d', '/api/l2_rzut', '/api/l2_wytnij'):
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'chmura.pcd')):
                return self._json({'blad': 'brak chmury - policz mape'}, 409)
            narz = os.path.join(REPO, 'l2', 'l2_ciecia.py')
            if u.path == '/api/l2_wytnij':                # reczne wyciecie punktow (l2_wytnij.py) + rzut + podglad 3D, w tle
                if q.get('cofnij') == '1':
                    arg = ['cofnij']
                elif q.get('przytnij') in ('0', '1'):
                    arg = ['przytnij', '--wl', q['przytnij']]
                    if re.fullmatch(r'\d{1,3}', q.get('zapas', '')):
                        arg += ['--zapas', q['zapas']]
                elif re.fullmatch(r'-?\d{1,2}', q.get('k', '')) and re.fullmatch(r'(-?\d+(\.\d+)?,-?\d+(\.\d+)?;){2,200}-?\d+(\.\d+)?,-?\d+(\.\d+)?', q.get('pts', '')):
                    arg = ['dodaj', '--k', q['k'], '--pts', q['pts']]
                elif re.fullmatch(r'(-?\d{1,2}:(-?\d+(\.\d+)?,-?\d+(\.\d+)?;){2,200}-?\d+(\.\d+)?,-?\d+(\.\d+)?\|?){1,50}', q.get('obs', '')):
                    arg = ['dodaj', '--obs', q['obs'].rstrip('|')]
                else:
                    return self._json({'blad': 'podaj k i pts (x,y;x,y;x,y)'}, 400)
                with BLOK:
                    if (q['n'], w) in W_L2N:
                        return self._json({'blad': 'juz liczy: ' + W_L2N[(q['n'], w)]}, 409)
                    W_L2N[(q['n'], w)] = 'wycinanie punktów i rzut'
                threading.Thread(target=l2_przelicz_rzut, args=(q['n'], k, w, arg), daemon=True).start()
                return self._json({'ok': True})
            if u.path == '/api/l2_rzut':                  # ponowny rzut z gotowej chmury (bez Point-LIO), w tle
                with BLOK:
                    if (q['n'], w) in W_L2N:
                        return self._json({'blad': 'juz liczy: ' + W_L2N[(q['n'], w)]}, 409)
                    W_L2N[(q['n'], w)] = 'rzut'
                threading.Thread(target=l2_przelicz_rzut, args=(q['n'], k, w), daemon=True).start()
                return self._json({'ok': True})
            if u.path == '/api/l2_przekroj':
                try:
                    arg = ['pionowy', wy] + sum((['--' + x, str(float(q[x]))] for x in ('ax', 'ay', 'bx', 'by')), [])
                except (KeyError, ValueError):
                    return self._json({'blad': 'podaj ax, ay, bx, by'}, 400)
                if q.get('kond', '').lstrip('-').isdigit():
                    arg += ['--kond', q['kond']]
                if q.get('grub'):
                    arg += ['--grub', str(min(0.5, max(0.02, float(q['grub']))))]
                if re.fullmatch(r'[A-Z0-9]{1,4}', q.get('nazwa', '')):
                    arg += ['--nazwa', q['nazwa']]
            elif u.path == '/api/l2_przekroj_usun':
                if not re.fullmatch(r'[A-Z0-9]{1,4}', q.get('nazwa', '')):
                    return self._json({'blad': 'zla nazwa'}, 400)
                arg = ['usun', wy, '--nazwa', q['nazwa']]
            elif u.path == '/api/l2_poziomy':
                try:
                    h = min(5.0, max(0.1, float(q.get('h', '1.0').replace(',', '.'))))
                except ValueError:
                    return self._json({'blad': 'zla wysokosc'}, 400)
                arg = ['poziomy', wy, '--h', f'{h:.2f}']
                if re.fullmatch(r'\d{1,2}:\d+(\.\d+)?(,\d{1,2}:\d+(\.\d+)?)*', q.get('hk', '')):     # wlasna wysokosc ciecia kazdej kondygnacji
                    arg += ['--hk', q['hk']]
            else:
                arg = ['model3d', wy]
            with BLOK:
                if (q['n'], w) in W_L2N:
                    return self._json({'blad': 'chwila - trwa: ' + W_L2N[(q['n'], w)]}, 409)
                W_L2N[(q['n'], w)] = arg[0]
            try:
                import contextlib                          # przekroje i ciecia sa lekkie - nie czekaja w kolejce ciezkich liczen
                with (LICZ_RECZNE if arg[0] == 'model3d' else contextlib.nullcontext()):
                    r = subprocess.run([sys.executable, narz] + arg, capture_output=True, text=True, env=ENV_DZIECI, timeout=900)
            finally:
                with BLOK:
                    W_L2N.pop((q['n'], w), None)
            if r.returncode != 0:
                return self._json({'blad': (r.stderr or r.stdout)[-600:]}, 500)
            return self._json({'ok': True, 'wynik': r.stdout.strip()[-400:]})
        if u.path == '/api/l2_edytor':
            # 4.12.2026: edytor rzutu (wezly, sciany, linie podzialu) -> rzut_edytor.json + pomieszczenia jako obrysy (l2_pom_edycja z_edytora)
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak plan.json - przelicz rzut z chmury'}, 409)
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                d = json.loads(self.rfile.read(min(dl, 5000000)) or b'{}'); kn = int(d['k'])
                wez = [{'id': str(v['id'])[:20], 'x': round(float(v['x']), 4), 'y': round(float(v['y']), 4)} for v in d.get('wezly', [])[:20000]]
                sc_ = [{'id': str(v['id'])[:20], 'a': str(v['a'])[:20], 'b': str(v['b'])[:20], 'wirt': bool(v.get('wirt'))} for v in d.get('sciany', [])[:20000]]
                ot_ = [{'id': str(v['id'])[:20], 's': str(v['s'])[:20], 't': round(float(v['t']), 4), 'szer': round(float(v['szer']), 3), 'wys': round(float(v['wys']), 3),
                        'parapet': round(float(v.get('parapet') or 0), 3), 'typ': v['typ'] if v.get('typ') in ('okno', 'drzwi', 'otwor') else 'drzwi',
                        'kier': 'P' if v.get('kier') == 'P' else 'L', 'str': -1 if v.get('str') == -1 else 1} for v in d.get('otwory', [])[:5000]]
                pom = [{'obrys': [[round(float(x), 4), round(float(y), 4)] for x, y in p_['obrys']][:2000], 'nazwa': str(p_.get('nazwa') or '')[:60]}
                       for p_ in d.get('pom', [])[:2000]]
            except (ValueError, TypeError, KeyError, IndexError):
                return self._json({'blad': 'zle dane edytora'}, 400)
            pe_ = os.path.join(wy, 'rzut_edytor.json')
            ed = json.load(open(pe_, encoding='utf-8')) if os.path.isfile(pe_) else {}
            ed[str(kn)] = {'wezly': wez, 'sciany': sc_, 'otwory': ot_, 'czas': time.strftime('%Y-%m-%d %H:%M')}
            json.dump(ed, open(pe_, 'w', encoding='utf-8'), ensure_ascii=False)
            json.dump({'pom': pom}, open(os.path.join(wy, 'edytor_pom.json'), 'w', encoding='utf-8'), ensure_ascii=False)
            with BLOK:
                if (q['n'], w) in W_L2N:
                    return self._json({'blad': 'chwila - trwa: ' + W_L2N[(q['n'], w)]}, 409)
                W_L2N[(q['n'], w)] = 'pomieszczenia'
            try:
                r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_pom_edycja.py'), wy, 'z_edytora', '--k', str(kn)],
                                   capture_output=True, text=True, env=ENV_DZIECI, timeout=900)
            finally:
                with BLOK:
                    W_L2N.pop((q['n'], w), None)
            if r.returncode != 0:
                return self._json({'blad': (r.stderr or r.stdout).strip()[-500:]}, 500)
            return self._json({'ok': True})
        if u.path == '/api/l2_ustaw':
            # ustawienia budynku z Planu: polnoc (roza wiatrow), temperatura domyslna i temperatury pomieszczen
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isdir(wy):
                return self._json({'blad': 'brak mapy'}, 409)
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                d = json.loads(self.rfile.read(min(dl, 200000)) or b'{}')
                u_ = {}
                if d.get('polnoc') is not None:
                    u_['polnoc'] = round(float(d['polnoc']) % 360.0, 1)
                if d.get('temp_dom') is not None:
                    u_['temp_dom'] = min(35.0, max(0.0, float(d['temp_dom'])))
                u_['temp'] = [{'k': int(t['k']), 'srodek': [round(float(t['srodek'][0]), 3), round(float(t['srodek'][1]), 3)],
                               't': min(35.0, max(0.0, float(t['t'])))} for t in (d.get('temp') or [])[:1000]]
            except (ValueError, TypeError, KeyError, IndexError):
                return self._json({'blad': 'zle ustawienia (polnoc w stopniach, temperatury w st. C)'}, 400)
            json.dump(u_, open(os.path.join(wy, USTAW), 'w', encoding='utf-8'), ensure_ascii=False)
            return self._json({'ok': True, 'ustawienia': u_})
        if u.path == '/api/l2_termocad':
            # plik gbXML do importu w ArCADia-TERMOCAD z planu tej wersji mapy (l2/l2_gbxml.py; budowa jak SP162_TERMOCAD.xml)
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak planu - policz mape albo przelicz rzut z chmury'}, 409)
            try:
                us_ = ustawienia(wy)                        # polnoc i temperatury z Planu; parametry z adresu tylko gdy ich tam nie ma
                polnoc = float(us_['polnoc'] if us_.get('polnoc') is not None else q.get('polnoc', '0').replace(',', '.')) % 360.0
                gr = min(1.5, max(0.05, float(q.get('gr', '0.40').replace(',', '.'))))
                temp = min(35.0, max(0.0, float(us_['temp_dom'] if us_.get('temp_dom') is not None else q.get('temp', '20').replace(',', '.'))))
                grd = min(1.0, max(0.05, float(q.get('grd', '0.30').replace(',', '.'))))
                kol = float(q.get('kol', '0').replace(',', '.') or 0); sko = float(q.get('skos', '0').replace(',', '.') or 0)
            except ValueError:
                return self._json({'blad': 'zle liczby (polnoc, grubosci, temperatura, poddasze)'}, 400)
            nazwa_pl = 'termocad.xml'                     # przy pobieraniu dostaje nazwe sesji na poczatku
            inf = info(k)
            bud = str(inf.get('budynek') or q['n'])[:80]
            arg = [sys.executable, os.path.join(REPO, 'l2', 'l2_gbxml.py'), os.path.join(wy, 'plan.json'), os.path.join(wy, nazwa_pl),
                   '--polnoc', f'{polnoc:.1f}', '--gr-zewn', f'{gr:.2f}', '--temp', f'{temp:.1f}', '--nazwa', bud, '--adres', bud, '--gr-dach', f'{grd:.2f}']
            if os.path.isfile(os.path.join(wy, USTAW)):
                arg += ['--ustawienia', os.path.join(wy, USTAW)]
            if 0.2 <= kol <= 2.5: arg += ['--kolankowa', f'{kol:.2f}']   # poddasze: wymiary z tasmy zamiast ze skanu
            if 0.5 <= sko <= 8.0: arg += ['--skos', f'{sko:.2f}']
            try:
                r = subprocess.run(arg, capture_output=True, text=True, env=ENV_DZIECI, timeout=300)
            except subprocess.TimeoutExpired:
                return self._json({'blad': 'eksport trwa za dlugo'}, 500)
            if r.returncode != 0:
                bl = (r.stderr or r.stdout)[-600:]
                if 'shapely' in bl:
                    bl = 'Brak biblioteki shapely dla przegladarki - na Dellu: pip install shapely'
                return self._json({'blad': bl}, 500)
            return self._json({'ok': True, 'plik': nazwa_pl, 'wynik': r.stdout.strip()[-3000:]})
        if u.path == '/api/l2_rysunek':
            # rysunek rzutu: sciany jako figury o jednej grubosci, otwory, wymiary, opisy (l2/l2_rysunek.py) z planu tej wersji mapy
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak planu - policz mape albo przelicz rzut z chmury'}, 409)
            try:
                gr = min(1.5, max(0.05, float(q.get('gr', '0.40').replace(',', '.'))))
            except ValueError:
                return self._json({'blad': 'zla grubosc scian zewnetrznych'}, 400)
            try:
                r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_rysunek.py'), wy, '--gr-zewn', f'{gr:.2f}'],
                                   capture_output=True, text=True, env=ENV_DZIECI, timeout=300)
            except subprocess.TimeoutExpired:
                return self._json({'blad': 'rysunek liczy sie za dlugo'}, 500)
            if r.returncode != 0:
                bl = (r.stderr or r.stdout)[-600:]
                if 'shapely' in bl:
                    bl = 'Brak biblioteki shapely dla przegladarki - na Dellu: pip install shapely'
                return self._json({'blad': bl}, 500)
            return self._json({'ok': True, 'plik': 'rysunek.dxf', 'wynik': r.stdout.strip()[-3000:],
                               'podglady': sorted(f for f in os.listdir(wy) if re.fullmatch(r'rysunek_k-?\d{1,2}\.png', f))})
        if u.path == '/api/l2_audyt':
            # zapis danych audytu (zakladka Audyt) i od razu kontrola - wspolne dla obu wersji mapy
            if not os.path.isdir(l2_wy(k, 'bez')):
                return self._json({'blad': 'brak mapy tego nagrania'}, 409)
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                d = json.loads(self.rfile.read(min(dl, 1000000)) or b'{}')
                if not isinstance(d, dict):
                    raise ValueError
                a = {'funkcja': 'niemieszkalny' if d.get('funkcja') == 'niemieszkalny' else 'mieszkalny',
                     'przegrody': list(d.get('przegrody') or [])[:200], 'nosniki': list(d.get('nosniki') or [])[:100],
                     'pv': dict(d.get('pv') or {}), 'uwagi': str(d.get('uwagi') or '')[:20000], 'zapisano': time.strftime('%Y-%m-%d %H:%M')}
            except (ValueError, TypeError):
                return self._json({'blad': 'zle dane audytu'}, 400)
            pa = os.path.join(l2_wy(k, 'bez'), 'audyt.json')
            json.dump(a, open(pa + '.tmp', 'w', encoding='utf-8'), ensure_ascii=False, indent=1); os.replace(pa + '.tmp', pa)
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'ok': True, 'zapisano': a['zapisano'], 'blad_kontroli': 'brak planu - kontrola po policzeniu rzutu'})
            r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_kontrola_audytu.py'), wy], capture_output=True, text=True, env=ENV_DZIECI, timeout=300)
            if r.returncode != 0:
                return self._json({'ok': True, 'zapisano': a['zapisano'], 'blad_kontroli': (r.stderr or r.stdout)[-600:]})
            R = json.load(open(os.path.join(wy, 'kontrola_audytu.json'), encoding='utf-8')); R['ok'] = True; R['zapisano'] = a['zapisano']
            return self._json(R)
        if u.path == '/api/l2_pdf':
            # 4.12.2026: PDF A3 w skali - rzuty kondygnacji z liniami przekrojow + przekroje przez gesta chmure (l2/l2_pdf.py)
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak planu - policz mape albo przelicz rzut z chmury'}, 409)
            i_ = info(k)
            tyt = f"{i_.get('budynek') or ''} › {i_.get('kondygnacja') or ''} · {(i_.get('start') or '')[:10]}"
            with BLOK:
                if (q['n'], w) in W_L2N:
                    return self._json({'blad': 'chwila - trwa: ' + W_L2N[(q['n'], w)]}, 409)
                W_L2N[(q['n'], w)] = 'pdf'
            try:
                r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_pdf.py'), wy, '--tytul', tyt], capture_output=True, text=True, env=ENV_DZIECI, timeout=600)
            finally:
                with BLOK:
                    W_L2N.pop((q['n'], w), None)
            if r.returncode != 0:
                return self._json({'blad': (r.stderr or r.stdout)[-600:]}, 500)
            return self._json({'ok': True, 'plik': 'mapa.pdf', 'wynik': r.stdout.strip()[-300:]})
        if u.path == '/api/l2_kontrola_audytu':
            # 4.12.2026: kontrola audytu (geometria, otwory wg stron swiata, temperatury, wentylacja) - reguly z ocen BGK Piotra
            w = 'petle' if q.get('w') == 'petle' else 'bez'; wy = l2_wy(k, w)
            if not os.path.isfile(os.path.join(wy, 'plan.json')):
                return self._json({'blad': 'brak planu - policz mape albo przelicz rzut z chmury'}, 409)
            r = subprocess.run([sys.executable, os.path.join(REPO, 'l2', 'l2_kontrola_audytu.py'), wy], capture_output=True, text=True, env=ENV_DZIECI, timeout=300)
            if r.returncode != 0:
                return self._json({'blad': (r.stderr or r.stdout)[-600:]}, 500)
            return self._json(json.load(open(os.path.join(wy, 'kontrola_audytu.json'), encoding='utf-8')))
        if u.path == '/api/l2_wybor':
            w = q.get('w', 'bez')
            if w not in ('bez', 'petle'):
                return self._json({'blad': 'zla wartosc'}, 400)
            os.makedirs(os.path.join(k, '_wynik', 'l2'), exist_ok=True)
            open(os.path.join(k, '_wynik', 'l2', 'wybor.txt'), 'w').write(w)
            return self._json({'ok': True})
        if u.path == '/api/nakladka':
            if not os.path.exists(os.path.join(k, '_wynik', 'mapa.json')):
                return self._json({'blad': 'brak naszej mapy (mapa.json) - najpierw policz mape'}, 409)
            if not any(f.endswith('.yaml') for f in os.listdir(os.path.join(k, '_porownanie'))) if os.path.isdir(os.path.join(k, '_porownanie')) else True:
                return self._json({'blad': 'brak map z porownania SLAM'}, 409)
            with BLOK:
                if W_NAK.get(q['n']):
                    return self._json({'blad': 'juz liczy'}, 409)
                W_NAK[q['n']] = 'liczy'
            threading.Thread(target=licz_nakladke, args=(q['n'], k), daemon=True).start()
            return self._json({'ok': True})
        if u.path == '/api/porownaj':
            if not skrypt_por():
                return self._json({'blad': 'Brak programu porownaj - uruchom na Dellu: bash ~/GOLlidar/porownanie/instaluj.sh'}, 409)
            metody = [m for m in (q.get('metody') or 'carto_imu').split(',') if m in METODY_POR]
            if not metody:
                return self._json({'blad': 'nieznana metoda'}, 400)
            with BLOK:
                if q['n'] in W_POR:
                    return self._json({'blad': 'porownanie tej sesji juz jest w kolejce'}, 409)
                W_POR[q['n']] = 'czeka'
            KOLEJKA_POR.put((q['n'], metody))
            return self._json({'ok': True})
        if u.path == '/api/zatrzymaj':
            return self._json({'ok': True, 'ile': zatrzymaj(q['n'])})
        if u.path == '/api/kawalki':
            if not os.path.exists(os.path.join(k, '_wynik', 'kf.npz')):
                return self._json({'blad': 'najpierw przelicz mape ta wersja programu (brak kf.npz)'}, 409)
            with BLOK:
                if q['n'] in W_KAW:
                    return self._json({'blad': 'juz sie liczy'}, 409)
                W_KAW[q['n']] = 'czeka'
            threading.Thread(target=licz_kawalki, args=(q['n'], k), daemon=True).start()
            return self._json({'ok': True})
        if u.path == '/api/zloz_kawalki':
            if not os.path.exists(os.path.join(k, '_wynik', 'kf.npz')):
                return self._json({'blad': 'najpierw przelicz mape ta wersja programu (brak kf.npz)'}, 409)
            with BLOK:
                if q['n'] in W_ZLOZ:
                    return self._json({'blad': 'juz sie liczy'}, 409)
                W_ZLOZ[q['n']] = 'czeka'
            threading.Thread(target=licz_zloz, args=(q['n'], k), daemon=True).start()
            return self._json({'ok': True})
        if u.path == '/api/uloz_kawalki':
            if not os.path.exists(os.path.join(k, '_wynik', 'kf.npz')):
                return self._json({'blad': 'najpierw przelicz mape ta wersja programu (brak kf.npz)'}, 409)
            if not os.path.exists(os.path.join(katalog_cad(info(k).get('budynek', '')), 'cad.json')):
                return self._json({'blad': 'najpierw wgraj rysunek CAD budynku (zakladka Rzut CAD)'}, 409)
            with BLOK:
                if q['n'] in W_ULOZ:
                    return self._json({'blad': 'juz sie liczy'}, 409)
                W_ULOZ[q['n']] = 'czeka'
            threading.Thread(target=licz_uloz, args=(q['n'], k), daemon=True).start()
            return self._json({'ok': True})
        if u.path == '/api/pomieszczenia':
            if not os.path.exists(os.path.join(k, '_wynik', 'mapa.json')):
                return self._json({'blad': 'najpierw policz mape'}, 409)
            with BLOK:
                if q['n'] in W_POM or q['n'] in W_TOKU:
                    return self._json({'blad': 'juz sie liczy'}, 409)
                W_POM[q['n']] = 'czeka'
            threading.Thread(target=licz_pomieszczenia, args=(q['n'], k), daemon=True).start()
            return self._json({'ok': True})
        if u.path == '/api/dopasuj':
            if not ustawienia_cad(info(k).get('budynek', '')):
                return self._json({'blad': 'najpierw wgraj rzut DXF tego budynku'}, 409)
            zr = q.get('zrodlo', 'nasz')
            if zr != 'nasz' and zr not in METODY_POR:
                return self._json({'blad': 'nieznane zrodlo'}, 400)
            if zr == 'nasz' and not os.path.exists(os.path.join(k, '_wynik', 'mapa.json')):
                return self._json({'blad': 'mapa tej sesji nie jest jeszcze policzona'}, 409)
            kl = q.get('klaster')
            kl = int(kl) if kl not in (None, '') and kl.isdigit() else None
            with BLOK:
                if q['n'] in W_CAD:
                    return self._json({'blad': 'dopasowanie juz jest w kolejce'}, 409)
                W_CAD[q['n']] = 'czeka'
            KOLEJKA_CAD.put((q['n'], kl, zr))
            return self._json({'ok': True})
        if u.path == '/api/usun_mape':
            if not zatrzymaj_i_czekaj(q['n']):
                return self._json({'blad': 'nie udalo sie zatrzymac liczenia - sprobuj za chwile'}, 409)
            usun_wynik_2d(k)
            return self._json({'ok': True})
        if u.path == '/api/usun_sesje':
            b_ = do_kosza(q['n'])
            return self._json({'blad': b_}, 409) if b_ else self._json({'ok': True})
        if u.path in ('/api/kawalki_dociagnij', '/api/kawalki_reczne'):
            # reczna poprawka zlozonych odcinkow (edytor w zakladce Kawalki): stan [{nr,a,t,c,stan}] w tresci
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                St = json.loads(self.rfile.read(min(dl, 2000000)) or b'[]')
                St = [{'nr': int(x['nr']), 'a': float(x['a']), 't': [float(v) for v in x['t'][:2]],
                       'c': [float(v) for v in x['c'][:2]], 'stan': str(x.get('stan', ''))[:20],
                       'grupa': x.get('grupa')} for x in St]
            except (ValueError, KeyError, TypeError):
                return self._json({'blad': 'zle dane'}, 400)
            if not os.path.exists(os.path.join(k, '_wynik', 'kawalki_zlozone_punkty.json')):
                return self._json({'blad': 'najpierw zloz kawalki (nowa wersja programu)'}, 409)
            if u.path == '/api/kawalki_dociagnij':
                r = subprocess.run([sys.executable, os.path.join(REPO, 'mapa', 'zloz_kawalki.py'), '--dociagnij', k, str(int(q.get('i', 0)))],
                                   input=json.dumps(St), capture_output=True, text=True, env=ENV_DZIECI, timeout=120)
                try:
                    return self._json(json.loads(r.stdout.strip().splitlines()[-1]))
                except (ValueError, IndexError):
                    return self._json({'blad': 'dociaganie nie wyszlo: ' + (r.stderr or '')[-400:]}, 500)
            with BLOK:
                if q['n'] in W_ZLOZ:
                    return self._json({'blad': 'juz sie liczy'}, 409)
                W_ZLOZ[q['n']] = 'liczy'

            def zapisz_reczne(n=q['n'], k=k, St=St):
                try:
                    r = subprocess.run([sys.executable, os.path.join(REPO, 'mapa', 'zloz_kawalki.py'), '--zapisz-reczne', k],
                                       input=json.dumps(St), capture_output=True, text=True, env=ENV_DZIECI)
                    with open(os.path.join(k, '_wynik', 'kawalki_zlozone_log.txt'), 'a') as f:
                        f.write('\n--- poprawki reczne ---\n' + (r.stdout or '') + (r.stderr or ''))
                finally:
                    with BLOK:
                        W_ZLOZ.pop(n, None)
            threading.Thread(target=zapisz_reczne, daemon=True).start()
            return self._json({'ok': True})
        if u.path == '/api/kontrola':
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                L = json.loads(self.rfile.read(min(dl, 200000)) or b'[]')
                L = [{'seg': int(x['seg']), 'a': [float(v) for v in x['a'][:2]], 'b': [float(v) for v in x['b'][:2]],
                      'laser_m': float(x['laser_m']), 'opis': str(x.get('opis', ''))[:80], 'kiedy': str(x.get('kiedy', ''))[:30]} for x in L]
            except (ValueError, KeyError, TypeError):
                return self._json({'blad': 'zle dane'}, 400)
            with open(os.path.join(k, 'kontrola.json'), 'w', encoding='utf-8') as f:
                json.dump(L, f, ensure_ascii=False)
            return self._json({'ok': True})
        if u.path == '/api/nazwy':
            dl = int(self.headers.get('Content-Length') or 0)
            try:
                nz = json.loads(self.rfile.read(min(dl, 100000)) or b'{}')
                nz = {str(int(a)): {'nazwa': str(b.get('nazwa', ''))[:80], 'ukryj': bool(b.get('ukryj')),
                                    'obrot': round(float(b.get('obrot') or 0) % 360, 2)} for a, b in nz.items()}
            except (ValueError, AttributeError):
                return self._json({'blad': 'zle dane'}, 400)
            os.makedirs(os.path.join(k, '_wynik'), exist_ok=True)
            with open(os.path.join(k, '_wynik', 'nazwy.json'), 'w', encoding='utf-8') as f:
                json.dump(nz, f, ensure_ascii=False)
            if os.path.exists(os.path.join(k, '_wynik', 'mapa.json')):
                subprocess.run([sys.executable, os.path.join(REPO, 'mapa', 'przetworz.py'), k, '--tylko-dxf'],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return self._json({'ok': True})
        self.send_error(404)




def main():
    global ARGS
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', type=int, default=8150)
    ap.add_argument('--katalog', default=os.environ.get('LIDAR_DIR', os.path.expanduser('~/skany-lidar')))
    ARGS = ap.parse_args()
    for _ in range(LICZ.max):          # kilka map naraz (Limit pilnuje pamieci)
        threading.Thread(target=pracownik, daemon=True).start()
    threading.Thread(target=automat, daemon=True).start()
    threading.Thread(target=pracownik_por, daemon=True).start()
    threading.Thread(target=pracownik_cad, daemon=True).start()
    threading.Thread(target=pracownik_l2, daemon=True).start()
    threading.Thread(target=auto_l2, daemon=True).start()
    print(f'Przegladarka: http://<adres-serwera>:{ARGS.port}  katalog: {ARGS.katalog}')
    ThreadingHTTPServer(('0.0.0.0', ARGS.port), H).serve_forever()


if __name__ == '__main__':
    main()
