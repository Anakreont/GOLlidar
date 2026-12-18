"""Sesja skanera z Livox Mid-360S (livox.bin z rejestratora) -> rosbag (ROS 1) dla Point-LIO / FAST-LIO2.

    python3 livox_bag.py <katalog_sesji> [wyjscie.bag]

Tematy (ten sam format chmury co l2_bag.py, wiec reszta liczenia - petle, gesta chmura, rzut - bez zmian):
    /livox/cloud  sensor_msgs/PointCloud2, pola x y z intensity (float32), ring (uint16), time (float32, s od poczatku
                  chmury), chmura = 0,1 s danych (10 Hz jak livox_ros_driver2), ramka livox_frame
    /livox/imu    sensor_msgs/Imu: zyroskop rad/s, przyspieszenie w m/s2 (czujnik podaje w g - mnozymy przez 9,80665)
Czas: znaczniki sprzetowe czujnika (wspolny zegar chmury i IMU, ns od wlaczenia) przeliczone na czas maliny odporna
regresja po dolnej obwiedni opoznien odbioru (jak w l2_bag.py); skoki zegara maliny usuwane (sprawdz.popraw_czas).
Odsiew punktow wg znacznikow pewnosci (tag): LIVOX_TAG=1 (domyslnie) odrzuca punkty o niskiej pewnosci w ktorejkolwiek
grupie (szum ciagniecia na krawedziach, czastki w powietrzu, inne); 0 = tylko punkty pewne; 2 = bez odsiewu.
Wymaga: numpy, rosbags.
"""
import os, sys, struct
import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(TU, '..'))
import livox_protokol as L
import sprawdz as S

OKNO_S = 0.1          # dlugosc jednej chmury (10 Hz)


def wczytaj(kat):
    """Pierwsze przejscie (bez dekodowania chmury, malo pamieci): -> czas maliny [ns] i czas czujnika [ns] pakietow
    chmury, IMU [(t_pi_ns, (t_dev, zyro, acc))], informacje push [dict]."""
    tp, td, im, inf = [], [], [], []
    for t, d in S.rekordy(os.path.join(kat, 'livox.bin')):
        typ = L.typ_pakietu(d)
        if typ == 'chmura':
            tp.append(t); td.append(struct.unpack_from('<Q', d, 28)[0])
        elif typ == 'imu':
            try:
                im.append((t, L.imu(d)))
            except struct.error:
                pass
        elif typ == 'ramka':
            r = L.czytaj_ramke(d)
            if r and r['cmd_id'] == L.PUSH:
                inf.append(L.opis_kv(L.push(r['dane'])))
    return np.array(tp, np.int64), np.array(td, np.int64), im, inf


def paczki_chmury(kat, n=20000):
    """Drugie przejscie: pakiety chmury paczkami po n."""
    b = []
    for t, d in S.rekordy(os.path.join(kat, 'livox.bin')):
        if L.typ_pakietu(d) == 'chmura':
            b.append((t, d))
            if len(b) >= n:
                yield b; b = []
    if b:
        yield b


def dekoduj_chmury(pakiety):
    """Wszystkie pakiety chmury naraz (grupy o tej samej dlugosci): -> t_pi [s] pakietu, t_dev [ns] punktu, x, y, z,
    odbicie, tag, nr pakietu. Punkty bez odbicia (0, 0, 0) usuniete."""
    if not pakiety:
        return None
    dl = np.array([len(d) for _, d in pakiety])
    wyn = []
    for n in np.unique(dl):
        idx = np.nonzero(dl == n)[0]
        A = np.frombuffer(b''.join(pakiety[i][1] for i in idx), np.uint8).reshape(len(idx), n)
        typ = A[:, 10]
        for td in (L.DANE_MM, L.DANE_CM):
            m = typ == td
            if not m.any():
                continue
            B = A[m]; nr = idx[m]
            rp = L.ROZMIAR_PUNKTU[td]
            ile = B[:, 5].astype(np.int64) | (B[:, 6].astype(np.int64) << 8)
            npk = (n - 36) // rp
            odstep = (B[:, 3].astype(np.int64) | (B[:, 4].astype(np.int64) << 8)) * 100      # ns
            t0 = B[:, 28:36].copy().view('<u8')[:, 0].astype(np.int64)
            P = B[:, 36:36 + npk * rp].copy()
            if td == L.DANE_MM:
                dt_ = np.dtype([('x', '<i4'), ('y', '<i4'), ('z', '<i4'), ('r', 'u1'), ('tag', 'u1')]); sk = 0.001
            else:
                dt_ = np.dtype([('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('r', 'u1'), ('tag', 'u1')]); sk = 0.01
            Q = P.view(dt_).reshape(len(B), npk)
            j = np.arange(npk)[None, :]
            tp = t0[:, None] + (j * odstep[:, None]) // np.maximum(1, ile[:, None])
            ok = (j < ile[:, None]) & ((Q['x'] != 0) | (Q['y'] != 0) | (Q['z'] != 0))
            wyn.append({'t_dev': tp[ok], 'x': (Q['x'][ok] * sk).astype(np.float32), 'y': (Q['y'][ok] * sk).astype(np.float32),
                        'z': (Q['z'][ok] * sk).astype(np.float32), 'r': Q['r'][ok], 'tag': Q['tag'][ok]})
    if not wyn:
        return None
    out = {k: np.concatenate([w[k] for w in wyn]) for k in wyn[0]}
    o = np.argsort(out['t_dev'], kind='stable')
    return {k: v[o] for k, v in out.items()}


def zegar(t_pi, t_dev):
    """Czas maliny = a * czas czujnika + b: regresja po dolnej obwiedni (opoznienia odbioru sa tylko dodatnie)."""
    x = np.asarray(t_dev, float) - t_dev[0]; y = np.asarray(t_pi, float)
    a, b = np.polyfit(x, y, 1)
    for _ in range(5):
        r = y - (a * x + b); m = r < np.percentile(r, 20)
        a, b = np.polyfit(x[m], y[m], 1)
    return (lambda t: a * (np.asarray(t, float) - t_dev[0]) + b), a


def poczatek_slam(IM, t0, log=print):
    """Ile sekund poczatku pominac. SLAM w pierwszych ok. 0,5 s zaklada, ze czujnik stoi (pion i zero zyroskopu). 18.12.2026:
    start w trakcie obrotu 70 st./s (plecak, START przyciskiem) przechylil mape o 21 st. i dom wyszedl podwojnie; to samo
    nagranie od 8,6 s bylo dobre (grubosc plaszczyzn 4,4 -> 2,5 cm). Gdy po 2 s czujnik jest spokojny - jak dotad 2 s; gdy nie -
    najspokojniejsze 0,6 s z pierwszych 30 s (pozniejszy start kosztuje 0,3 pkt/s). L2_POMIN_START=liczba wymusza czas."""
    wym = os.environ.get('L2_POMIN_START', '')
    if wym:
        return float(wym)
    if len(IM) < 400:
        return 2.0
    t = (np.array([v[0] for _, v in IM], np.int64) - t0) / 1e9
    w = np.degrees(np.linalg.norm(np.array([v[1] for _, v in IM], float), axis=1)); a = np.array([v[2] for _, v in IM], float)
    def niepokoj(s):                       # sredni obrot [st./s] + 5 x rozrzut przyspieszenia [m/s2]
        m = (t >= s) & (t < s + 0.6)
        return float(w[m].mean() + 5 * np.linalg.norm(a[m].std(0))) if m.sum() > 60 else 1e9
    n2 = niepokoj(2.0)
    if n2 < 12:
        return 2.0
    kand = [(niepokoj(s) + 0.3 * s, s) for s in np.arange(2.0, min(30.0, t[-1] / 3), 0.1)]
    s = float(min(kand)[1]) if kand else 2.0
    log(f'Livox: RUCH NA STARCIE (niepokoj {n2:.0f}, prog 12) - SLAM zaczyna od {s:.1f} s zamiast 2 s (niepokoj {niepokoj(s):.0f}). '
        'Po START lepiej postac 5 s nieruchomo.')
    return s


def main():
    kat = sys.argv[1].rstrip('/')
    wy = sys.argv[2] if len(sys.argv) > 2 else os.path.join(kat, '_wynik', 'l2.bag')
    os.makedirs(os.path.dirname(os.path.abspath(wy)), exist_ok=True)
    tp_ch, td_ch, IM, inf = wczytaj(kat)
    if inf:
        i = {k: v for d in inf for k, v in d.items()}
        print('Livox: ' + ', '.join(f'{k} {i[k]}' for k in ('nazwa', 'sn', 'fw', 'temp_c', 'stan_opis', 'predkosc', 'typ_danych') if k in i))
    print(f'Livox: {len(td_ch)} pakietow chmury, {len(IM)} IMU')
    if len(td_ch) < 500:
        raise SystemExit(f'za malo pakietow chmury w livox.bin ({len(td_ch)}) - czy czujnik wysylal dane?')
    # wspolny zegar czujnika (chmura + IMU) -> czas maliny [s], z poprawka skokow zegara maliny
    tp = np.concatenate([tp_ch, np.array([t for t, _ in IM], np.int64)])
    td = np.concatenate([td_ch, np.array([v[0] for _, v in IM], np.int64)])
    tp = S.popraw_czas(kat, tp) / 1e9
    o = np.argsort(td); tp, td = tp[o], td[o]
    na_pi, a = zegar(tp, td)
    print(f'Livox: skala zegara {(a * 1e9 - 1) * 1e6:+.0f} ppm, czas nagrania {(td[-1] - td[0]) * a:.0f} s '
          f'(wg zegara czujnika {(td[-1] - td[0]) / 1e9:.0f} s)')
    if abs(a * 1e9 - 1) > 0.01:
        print('UWAGA: zegar czujnika odbiega od zegara maliny o ponad 1 % - sprawdz typ czasu (PTP/GPS?)')
    prog = int(os.environ.get('LIVOX_TAG', '1'))
    # rozruch po obudzeniu (idle -> pomiar): pierwsze sekundy pomijamy, Point-LIO zaczyna od spokojnych danych
    t_od = int(td_ch.min() + poczatek_slam(IM, int(td_ch.min())) * 1e9)
    IM = [x for x in IM if x[1][0] >= t_od]

    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC)
    T = ts.types
    Time = T['builtin_interfaces/msg/Time']; Hdr = T['std_msgs/msg/Header']
    PF = T['sensor_msgs/msg/PointField']; PC2 = T['sensor_msgs/msg/PointCloud2']
    Imu = T['sensor_msgs/msg/Imu']; Q = T['geometry_msgs/msg/Quaternion']; V3 = T['geometry_msgs/msg/Vector3']
    pola = [PF(name='x', offset=0, datatype=7, count=1), PF(name='y', offset=4, datatype=7, count=1),
            PF(name='z', offset=8, datatype=7, count=1), PF(name='intensity', offset=12, datatype=7, count=1),
            PF(name='ring', offset=16, datatype=4, count=1), PF(name='time', offset=20, datatype=7, count=1)]
    typ_p = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('_', '<u2'), ('time', '<f4')])
    zero_cov = np.zeros(9)

    def czas(t):
        s = int(t); return Time(sec=s, nanosec=int(round((t - s) * 1e9)) % 1000000000)

    if os.path.exists(wy):
        os.remove(wy)
    okno_ns = int(OKNO_S * 1e9)
    stat = {'chmur': 0, 'pkt': 0, 'odrz': 0, 'wszystkie': 0}
    with Writer(wy) as w:
        c_ch = w.add_connection('/livox/cloud', PC2.__msgtype__, typestore=ts)
        c_im = w.add_connection('/livox/imu', Imu.__msgtype__, typestore=ts)
        imu_t = [float(na_pi(v[0])) for _, v in IM]
        stan = {'i': 0, 'ost': 0}

        def imu_do(t_graniczny):
            """Zapis IMU do podanego czasu (kolejnosc czasu w bagu)."""
            while stan['i'] < len(IM) and imu_t[stan['i']] <= t_graniczny:
                k = stan['i']; tdev, g, acc = IM[k][1]; tt = max(imu_t[k], stan['ost'])
                msg = Imu(header=Hdr(seq=k, stamp=czas(imu_t[k]), frame_id='livox_frame'),
                          orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0), orientation_covariance=zero_cov,
                          angular_velocity=V3(x=g[0], y=g[1], z=g[2]), angular_velocity_covariance=zero_cov,
                          linear_acceleration=V3(x=acc[0], y=acc[1], z=acc[2]), linear_acceleration_covariance=zero_cov)
                w.write(c_im, int(tt * 1e9), ts.serialize_ros1(msg, Imu.__msgtype__)); stan['ost'] = tt
                stan['i'] += 1

        def zapisz_chmure(C, s0, s1):
            n = s1 - s0
            if n < 100:
                return
            tdev0 = int(C['t_dev'][s0])
            a_ = np.zeros(n, typ_p)
            a_['x'], a_['y'], a_['z'] = C['x'][s0:s1], C['y'][s0:s1], C['z'][s0:s1]
            a_['intensity'] = C['r'][s0:s1]; a_['ring'] = 1
            a_['time'] = (C['t_dev'][s0:s1] - tdev0) * a          # s (a = s maliny na ns czujnika)
            tt = float(na_pi(tdev0))
            imu_do(tt)
            tt_zap = max(tt, stan['ost'])
            msg = PC2(header=Hdr(seq=stat['chmur'], stamp=czas(tt), frame_id='livox_frame'), height=1, width=n,
                      fields=pola, is_bigendian=False, point_step=typ_p.itemsize, row_step=typ_p.itemsize * n,
                      data=np.frombuffer(a_.tobytes(), np.uint8), is_dense=True)
            w.write(c_ch, int(tt_zap * 1e9), ts.serialize_ros1(msg, PC2.__msgtype__)); stan['ost'] = tt_zap
            stat['chmur'] += 1; stat['pkt'] += n

        reszta = None
        t_baza = None
        for paczka in paczki_chmury(kat):
            C = dekoduj_chmury(paczka)
            if C is None:
                continue
            stat['wszystkie'] += len(C['x'])
            m = C['t_dev'] >= t_od
            if prog < 2:
                ok = L.tag_dobry(C['tag'], prog); stat['odrz'] += int(np.count_nonzero(~ok & m)); m &= ok
            C = {k: v[m] for k, v in C.items()}
            if reszta is not None:
                C = {k: np.concatenate([reszta[k], C[k]]) for k in C}
                o = np.argsort(C['t_dev'], kind='stable'); C = {k: v[o] for k, v in C.items()}
            if not len(C['t_dev']):
                continue
            if t_baza is None:
                t_baza = int(C['t_dev'][0])
            okno = (C['t_dev'] - t_baza) // okno_ns
            granice = np.flatnonzero(np.diff(okno)) + 1
            pocz = np.r_[0, granice]; kon = np.r_[granice, len(okno)]
            for s0, s1 in zip(pocz[:-1], kon[:-1]):           # ostatnie (moze niepelne) okno -> do nastepnej paczki
                zapisz_chmure(C, s0, s1)
            reszta = {k: v[pocz[-1]:] for k, v in C.items()}
        if reszta is not None:
            zapisz_chmure(reszta, 0, len(reszta['t_dev']))
        imu_do(float('inf'))
    if prog < 2:
        print(f'Livox: odsiew wg znacznikow (prog {prog}): odrzucone {stat["odrz"]} z {stat["wszystkie"]} punktow '
              f'({100 * stat["odrz"] / max(1, stat["wszystkie"]):.1f} %)')
    print(f'Livox: zapisano {stat["chmur"]} chmur ({stat["pkt"]} punktow) i {len(IM)} IMU -> {wy}')


if __name__ == '__main__':
    main()
