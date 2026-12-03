#!/usr/bin/env python3
"""Symulator Livox Mid-360S do testow bez czujnika (3.12.2026, przed dostawa).

Sztuczny dom (parter 10 x 8 m, 2,70 m, sciany dzialowe z drzwiami, szafa, okno), operator z plecakiem idzie po trasie
przez pokoje; czujnik na wysokosci ok. 1,9 m pochylony 35 st. do tylu (jak uchwyt z blachy), kolysanie krokow.
Chmura: 200 tys. pkt/s, 96 punktow w pakiecie, pole widzenia 360 x (-7...+52) st., szum 1 cm. IMU 200 Hz
(przyspieszenie w g, w punkcie IMU przesunietym o 11,0 / 23,29 / -44,12 mm jak w instrukcji). Zegar czujnika:
od wlaczenia, z odchylka 30 ppm; czas maliny = czas prawdziwy + opoznienie odbioru 0,2-3 ms.

    python3 livox_symulator.py offline <katalog_sesji> [--czas 90]     # livox.bin + info.txt jak z rejestratora
    python3 livox_symulator.py online --ip 127.0.0.2 [--pkt 300]       # udaje czujnik w sieci (testy rejestratora)
W trybie online symulator odpowiada na wyszukiwanie, odczyt i ustawienia (0x0000/0x0100/0x0101/0x0200), wysyla push
co 1 s na adres rozgloszeniowy albo ustawiony, a w trybie pomiaru chmure i IMU na adres ustawiony kluczami 0x0006/0x0007.
Wzorzec geometrii (do sprawdzenia map): sciany zewnetrzne x 0..10, y 0..8; dzialowa x = 5 (drzwi y 1,0-1,9) i y = 4
dla x 0..5 (drzwi x 2,0-2,9); podloga z = 0, sufit z = 2,70; okno w scianie y = 8: x 6,5-8,0, z 0,9-2,1.
"""
import argparse, math, os, socket, struct, sys, time
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import livox_protokol as L

H = 2.70
IMU_OFF = np.array([0.011, 0.02329, -0.04412])
SN = '47MDN9C0010042'


def prostokaty():
    """Prostokaty osiowe: (os normalnej, wspolrzedna, (min, max) pierwszej innej osi, (min, max) drugiej)."""
    R = []
    def sciana_x(x, y0, y1, otwory=()):            # sciana w plaszczyznie x = const; otwory (y0, y1, z0, z1)
        R.extend(dziel(0, x, (y0, y1), (0, H), otwory))
    def sciana_y(y, x0, x1, otwory=()):
        R.extend(dziel(1, y, (x0, x1), (0, H), otwory))
    sciana_x(0, 0, 8); sciana_x(10, 0, 8); sciana_y(0, 0, 10)
    sciana_y(8, 0, 10, [(6.5, 8.0, 0.9, 2.1)])                                   # okno
    sciana_x(5, 0, 8, [(1.0, 1.9, 0, 2.05), (5.5, 6.4, 0, 2.05)])                 # drzwi
    sciana_y(4, 0, 5, [(2.0, 2.9, 0, 2.05)])
    R.append((2, 0.0, (0, 10), (0, 8))); R.append((2, H, (0, 10), (0, 8)))      # podloga, sufit
    # szafa 1,2 x 0,6 x 2,2 przy scianie x = 10 (pokoj wschodni)
    R += [(0, 9.4, (2.0, 3.2), (0, 2.2)), (1, 2.0, (9.4, 10), (0, 2.2)), (1, 3.2, (9.4, 10), (0, 2.2)), (2, 2.2, (9.4, 10), (2.0, 3.2))]
    # stol 1,6 x 0,9 na 0,75 m w pokoju polnocno-zachodnim
    R += [(2, 0.75, (1.0, 2.6), (5.5, 6.4))]
    # dom obok za oknem (punkty "uciekaja" przez okno)
    R += [(1, 14.0, (2, 14), (0, 6))]
    return np.array([(a, c, u0, u1, v0, v1) for a, c, (u0, u1), (v0, v1) in R], float)


def dziel(os_, c, u, v, otwory):
    """Sciana z otworami -> prostokaty (pasy wokol otworow)."""
    if not otwory:
        return [(os_, c, u, v)]
    out = []
    xs = sorted({u[0], u[1]} | {o[0] for o in otwory} | {o[1] for o in otwory})
    for a, b in zip(xs[:-1], xs[1:]):
        o = [q for q in otwory if q[0] <= a and q[1] >= b]
        if not o:
            out.append((os_, c, (a, b), v)); continue
        q = o[0]
        if q[2] > v[0]:
            out.append((os_, c, (a, b), (v[0], q[2])))
        if q[3] < v[1]:
            out.append((os_, c, (a, b), (q[3], v[1])))
    return out


INNE = {0: (1, 2), 1: (0, 2), 2: (0, 1)}


def strzal(o, D, P):
    """Promienie z punktow o (N x 3) w kierunkach D (N x 3, jednostkowe) -> odleglosc (inf gdy brak trafienia)."""
    best = np.full(len(D), np.inf)
    for a, c, u0, u1, v0, v1 in P:
        a = int(a); iu, iv = INNE[a]
        d = D[:, a]
        with np.errstate(divide='ignore', invalid='ignore'):
            t = (c - o[:, a]) / d
        pu = o[:, iu] + t * D[:, iu]; pv = o[:, iv] + t * D[:, iv]
        m = (t > 0.1) & (pu >= u0) & (pu <= u1) & (pv >= v0) & (pv <= v1) & (t < best)
        best[m] = t[m]
    return best


# --------------------------------------------------------------------------- trasa operatora
PUNKTY = np.array([(2.5, 2.0), (3.5, 1.5), (5.0, 1.45), (7.5, 1.5), (8.5, 3.0), (8.0, 5.5), (5.0, 5.95), (2.5, 6.0),
                   (2.45, 4.0), (2.5, 2.0), (4.0, 2.5)])


def trasa(czas, v=0.6, stoj_pocz=4.0, stoj_kon=2.0):
    """Funkcja t -> (polozenie czujnika, macierz obrotu). Wygladzona lamana po PUNKTY ze stala predkoscia."""
    seg = np.diff(PUNKTY, axis=0); dl = np.linalg.norm(seg, axis=1); s_cum = np.r_[0, np.cumsum(dl)]
    T_ruch = s_cum[-1] / v
    czas_ruchu = max(3.0, czas - stoj_pocz - stoj_kon)
    if czas_ruchu - 1.2 < T_ruch:
        v = s_cum[-1] / (czas_ruchu - 1.2)

    def gladka(s):
        s = np.clip(s, 0, s_cum[-1])
        # wygladzanie: srednia polozen w oknie +-0,6 m drogi
        ks = np.linspace(-0.6, 0.6, 9)
        pts = []
        for k in ks:
            ss = np.clip(s + k, 0, s_cum[-1]); i = np.clip(np.searchsorted(s_cum, ss) - 1, 0, len(dl) - 1)
            f = (ss - s_cum[i]) / dl[i]
            pts.append(PUNKTY[i] + seg[i] * f[..., None])
        return np.mean(pts, axis=0)

    D = s_cum[-1]; Tm = D / v + 1.2

    def stan(t):
        t = np.asarray(t, float)
        tr = np.clip(t - stoj_pocz, 0, None)
        # przyspieszenie i hamowanie po 1,2 s (bez skokow predkosci - IMU)
        s = np.where(tr < 1.2, v * tr * tr / 2.4, np.where(tr < Tm - 1.2, v * (tr - 0.6),
                     np.where(tr < Tm, D - v * (Tm - tr) ** 2 / 2.4, D)))
        xy = gladka(s)
        sk = np.minimum(s, D - 0.06)
        xa, xb = gladka(sk), gladka(sk + 0.05)
        yaw = np.arctan2(xb[..., 1] - xa[..., 1], xb[..., 0] - xa[..., 0])
        ruch = np.clip(tr / 1.2, 0, 1) * np.clip((Tm - tr) / 1.2, 0, 1)
        krok = 2 * math.pi * 1.8 * t
        z = 1.90 + 0.02 * np.sin(2 * krok) * ruch
        roll = np.radians(2.0) * np.sin(krok) * ruch
        pitch = np.radians(-35.0 + 1.5 * np.sin(2 * krok + 0.4) * ruch)
        p = np.stack([xy[..., 0], xy[..., 1], z], -1)
        return p, yaw, pitch, roll
    stan.dl_trasy = s_cum[-1]
    return stan


def obrot(yaw, pitch, roll):
    """R = Rz(yaw) Ry(pitch) Rx(roll), wektorowo -> (..., 3, 3)."""
    cy, sy, cp, sp, cr, sr = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch), np.cos(roll), np.sin(roll)
    R = np.empty(np.shape(yaw) + (3, 3))
    R[..., 0, 0] = cy * cp; R[..., 0, 1] = cy * sp * sr - sy * cr; R[..., 0, 2] = cy * sp * cr + sy * sr
    R[..., 1, 0] = sy * cp; R[..., 1, 1] = sy * sp * sr + cy * cr; R[..., 1, 2] = sy * sp * cr - cy * sr
    R[..., 2, 0] = -sp; R[..., 2, 1] = cp * sr; R[..., 2, 2] = cp * cr
    return R


class Czujnik:
    def __init__(self, czas=90.0, typ=L.DANE_CM, ziarno=1):
        self.P = prostokaty(); self.st = trasa(czas); self.typ = typ
        self.rng = np.random.default_rng(ziarno)
        self.t0_dev = 1234.5            # s od wlaczenia czujnika w chwili t = 0
        self.skala = 1 + 30e-6

    def t_dev(self, t):
        return ((np.asarray(t) + self.t0_dev) * self.skala * 1e9).astype(np.int64)

    def poza(self, t):
        p, yaw, pitch, roll = self.st(t)
        return p, obrot(yaw, pitch, roll)

    def punkty(self, t):
        """t: czasy punktow (N) -> (x, y, z w ukladzie czujnika [m], odbicie, tag); brak odbicia = 0, 0, 0."""
        n = len(t)
        p, R = self.poza(t)
        az = self.rng.uniform(0, 2 * math.pi, n); el = np.radians(self.rng.uniform(-7, 52, n))
        d_s = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
        D = np.einsum('nij,nj->ni', R, d_s)
        r = strzal(p, D, self.P)
        ok = np.isfinite(r) & (r < 40)
        r = r + self.rng.normal(0, 0.01, n)
        x = d_s * np.where(ok, r, 0)[:, None]
        refl = np.where(ok, self.rng.integers(20, 120, n), 0).astype(np.uint8)
        tag = np.zeros(n, np.uint8)
        szum = ok & (self.rng.random(n) < 0.01)                  # 1 % punktow "ciagnietych" (niska pewnosc)
        tag[szum] = 2; x[szum] *= (1 + self.rng.uniform(-0.3, 0.3, szum.sum()))[:, None]
        return x, refl, tag

    def imu(self, t):
        """t (N) -> (zyroskop rad/s, przyspieszenie w g) w ukladzie czujnika."""
        h = 1e-3
        p0, R0 = self.poza(t - h); p1, R1 = self.poza(t); p2, R2 = self.poza(t + h)
        q = lambda p, R: p + np.einsum('nij,j->ni', R, IMU_OFF)
        acc_sw = (q(p2, R2) - 2 * q(p1, R1) + q(p0, R0)) / h ** 2
        f = np.einsum('nji,nj->ni', R1, acc_sw + np.array([0, 0, L.G]))
        dR = np.einsum('nji,njk->nik', R1, (R2 - R0) / (2 * h))
        w = np.stack([dR[:, 2, 1] - dR[:, 1, 2], dR[:, 0, 2] - dR[:, 2, 0], dR[:, 1, 0] - dR[:, 0, 1]], 1) / 2
        w += self.rng.normal(0, 0.002, w.shape) + 0.001
        f += self.rng.normal(0, 0.02, f.shape)
        return w, f / L.G

    def pakiety(self, t_od, t_do, ile_na_s=200000, na_pakiet=96):
        """Pakiety chmury z przedzialu czasu: [(t_prawdziwy_pierwszego, bytes)]."""
        n_pak = int((t_do - t_od) * ile_na_s / na_pakiet)
        if n_pak <= 0:
            return []
        dt_pak = na_pakiet / ile_na_s
        tp = t_od + np.arange(n_pak * na_pakiet) / ile_na_s
        x, refl, tag = self.punkty(tp)
        out = []
        sk = 1000 if self.typ == L.DANE_MM else 100
        dt_ = np.dtype([('x', '<i4'), ('y', '<i4'), ('z', '<i4'), ('r', 'u1'), ('tag', 'u1')]) if self.typ == L.DANE_MM else \
            np.dtype([('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('r', 'u1'), ('tag', 'u1')])
        A = np.zeros(len(tp), dt_)
        A['x'], A['y'], A['z'] = np.round(x[:, 0] * sk), np.round(x[:, 1] * sk), np.round(x[:, 2] * sk)
        A['r'], A['tag'] = refl, tag
        tdev = self.t_dev(tp[::na_pakiet])
        for k in range(n_pak):
            dane = A[k * na_pakiet:(k + 1) * na_pakiet].tobytes()
            h = L.NAGL_DANYCH.pack(0, 36 + len(dane), min(65535, int(dt_pak * 1e7)), na_pakiet, k & 0xFFFF, 0, self.typ, 0,
                                   b'\0' * 12, L.crc32(dane), int(tdev[k]))
            out.append((tp[k * na_pakiet], h + dane))
        return out


def push_ramka(stan):
    d = L.ustaw(L.kv(L.K_SN, SN.encode().ljust(16, b'\0')), L.kv(L.K_WERSJA, bytes([35, 1, 1, 13])),
                L.kv_ip_czujnika(stan['ip'], '255.255.255.0', stan.get('brama', '192.168.1.1')),
                L.kv_host(L.K_HOST_CHMURA, stan['host_ch'][0], stan['host_ch'][1], L.PORT_CHMURA),
                L.kv_host(L.K_HOST_IMU, stan['host_imu'][0], stan['host_imu'][1], L.PORT_IMU),
                L.kv_bajt(L.K_TYP_DANYCH, stan['typ']), L.kv_bajt(L.K_TRYB, stan['tryb']),
                L.kv_bajt(L.K_STAN, stan['tryb']), L.kv(L.K_TEMP, struct.pack('<i', 4150)),
                L.kv_bajt(L.K_PREDKOSC, stan['predkosc']))
    return L.ramka(L.PUSH, d, seq=int(time.time()) & 0xFFFF, cmd_type=0, nadawca=1)


def offline(a):
    kat = a.katalog; os.makedirs(kat, exist_ok=True)
    cz = Czujnik(a.czas, L.DANE_MM if a.mm else L.DANE_CM)
    rng = np.random.default_rng(7)
    epoka = 1764770000.0                   # czas maliny w chwili t = 0
    stan = {'ip': '192.168.2.150', 'host_ch': ('192.168.2.2', 56301), 'host_imu': ('192.168.2.2', 56401),
            'typ': cz.typ, 'tryb': 1, 'predkosc': 0}
    t_imu = np.arange(0, a.czas, 1 / 200)
    w, f = cz.imu(t_imu)
    rek = []
    for k, t in enumerate(t_imu):
        rek.append((t, L.NAGL_DANYCH.pack(0, 60, 0, 1, 0, 0, L.DANE_IMU, 0, b'\0' * 12, 0, int(cz.t_dev(t))) +
                    struct.pack('<6f', *w[k], *f[k])))
    for t in np.arange(0, a.czas, 1.0):
        rek.append((t, push_ramka(stan)))
    for t0 in np.arange(0, a.czas, 1.0):
        rek += cz.pakiety(t0, min(a.czas, t0 + 1.0))
        print(f'\rsymulacja {t0 + 1:.0f}/{a.czas:.0f} s', end='', flush=True)
    print()
    rek.sort(key=lambda x: x[0])
    with open(os.path.join(kat, 'livox.bin'), 'wb') as fo:
        for t, d in rek:
            t_pi = int((epoka + t + 0.0002 + rng.exponential(0.0008)) * 1e9)
            fo.write(struct.pack('<QH', t_pi, len(d)) + d)
    from datetime import datetime
    with open(os.path.join(kat, 'info.txt'), 'w') as fo:
        fo.write(f'nazwa=symulacja_livox\nbudynek=Symulacja\nkondygnacja=Parter\nstart={datetime.fromtimestamp(epoka).isoformat()}\n'
                 f'livox=192.168.2.150 sn={SN} fw=35.01.01.13 (SYMULACJA)\n'
                 f'koniec={datetime.fromtimestamp(epoka + a.czas).isoformat()}\n')
    print(f'zapisano {len(rek)} rekordow -> {kat}/livox.bin ({os.path.getsize(os.path.join(kat, "livox.bin")) / 1e6:.0f} MB), '
          f'dlugosc trasy {cz.st.dl_trasy:.1f} m')


def online(a):
    cz = Czujnik(1e6, L.DANE_CM)
    stan = {'ip': a.ip, 'host_ch': (a.host, 56301), 'host_imu': (a.host, 56401), 'host_push': ('255.255.255.255', 56201),
            'typ': L.DANE_CM, 'tryb': 1, 'predkosc': 0, 'brama': '192.168.1.1'}
    if a.host.startswith('127.'):
        stan['host_push'] = (a.host, 56201)      # na petli zwrotnej rozgloszenie nie dociera
    def gn(port, ip=a.ip):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1); s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.bind((ip, port)); s.setblocking(False); return s
    s_wy = gn(L.PORT_WYSZUKIWANIE, ''); s_pol = gn(L.PORT_POLECENIA); s_push = gn(L.PORT_PUSH)
    s_ch = gn(L.PORT_CHMURA); s_imu = gn(L.PORT_IMU)
    t_start = time.time(); ost_push = 0; t_dane = 0.0; t_imu = 0.0
    print(f'symulator Mid-360S {a.ip}, SN {SN}, {a.pkt} pak./s')
    while True:
        teraz = time.time() - t_start
        for s in (s_wy, s_pol):
            try:
                d, adr = s.recvfrom(4096)
            except BlockingIOError:
                continue
            r = L.czytaj_ramke(d)
            if not r or r['typ'] != 0:
                continue
            if r['cmd_id'] == L.WYSZUKAJ:
                odp = bytes([0, L.TYP_MID360S]) + SN.encode().ljust(16, b'\0') + L.ip_b(stan['ip']) + struct.pack('<H', 56100)
                s.sendto(L.ramka(L.WYSZUKAJ, odp, r['seq'], 1, 1), adr)
            elif r['cmd_id'] == L.USTAW:
                kvs = L.lista_kv(r['dane'], 4)
                for k, v in kvs.items():
                    if k == L.K_HOST_CHMURA: stan['host_ch'] = (L.ip_s(v), struct.unpack_from('<H', v, 4)[0])
                    elif k == L.K_HOST_IMU: stan['host_imu'] = (L.ip_s(v), struct.unpack_from('<H', v, 4)[0])
                    elif k == L.K_HOST_PUSH: stan['host_push'] = (L.ip_s(v), struct.unpack_from('<H', v, 4)[0])
                    elif k == L.K_TRYB: stan['tryb'] = v[0]
                    elif k == L.K_TYP_DANYCH: stan['typ'] = cz.typ = v[0]
                    elif k == L.K_PREDKOSC: stan['predkosc'] = v[0]
                    elif k == L.K_IP_CZUJNIKA: stan['nowe_ip'] = L.ip_s(v)
                print(f'{teraz:7.1f} s: ustawienia {[hex(k) for k in kvs]} -> tryb {stan["tryb"]}, chmura -> {stan["host_ch"]}')
                s.sendto(L.ramka(L.USTAW, b'\0\0\0', r['seq'], 1, 1), adr)
            elif r['cmd_id'] == L.ODCZYTAJ:
                pr = L.czytaj_ramke(push_ramka(stan))
                s.sendto(L.ramka(L.ODCZYTAJ, b'\0' + pr['dane'][:2] + pr['dane'][4:], r['seq'], 1, 1), adr)
            elif r['cmd_id'] == L.RESTART:
                s.sendto(L.ramka(L.RESTART, b'\0', r['seq'], 1, 1), adr)
                print('restart (symulowany) - nowy adres nie jest zmieniany w symulatorze')
        if teraz - ost_push > 1:
            try:
                s_push.sendto(push_ramka(stan), stan['host_push'])
            except OSError:
                pass
            ost_push = teraz
        if stan['tryb'] == L.TRYB_POMIAR:
            if t_dane == 0.0:
                t_dane = teraz; t_imu = teraz
            if teraz - t_dane >= 0.05:
                ile = max(1, int((teraz - t_dane) * a.pkt))
                for tt, p in cz.pakiety(t_dane, t_dane + ile / a.pkt, ile_na_s=a.pkt * 96):
                    s_ch.sendto(p, stan['host_ch'])
                t_dane += ile / a.pkt
                ti = np.arange(t_imu, teraz, 1 / 200)
                if len(ti):
                    w, f = cz.imu(ti)
                    for k, t in enumerate(ti):
                        s_imu.sendto(L.pakiet_imu(int(cz.t_dev(t)), w[k], f[k]), stan['host_imu'])
                    t_imu = ti[-1] + 1 / 200
        else:
            t_dane = 0.0
        time.sleep(0.005)


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='tryb', required=True)
    o = sp.add_parser('offline'); o.add_argument('katalog'); o.add_argument('--czas', type=float, default=90)
    o.add_argument('--mm', action='store_true', help='chmura 32-bit [mm] zamiast 16-bit [cm]')
    n = sp.add_parser('online'); n.add_argument('--ip', default='127.0.0.2'); n.add_argument('--host', default='127.0.0.1')
    n.add_argument('--pkt', type=int, default=300, help='pakietow chmury na sekunde (prawdziwy: ok. 2083)')
    a = ap.parse_args()
    offline(a) if a.tryb == 'offline' else online(a)


if __name__ == '__main__':
    main()
