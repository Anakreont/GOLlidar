#!/usr/bin/env python3
"""Sprawdzian wyrownania trasy i gestej chmury na symulatorze Livoxa - bez SLAM i bez ROS (6.12.2026).

    python3 l2_test_sym.py <katalog_roboczy> [--czas 90] [--dryf 0.35] [--dryf-st 2.0]

1. livox_symulator.py offline -> livox.bin, livox_bag.py -> rosbag (jak z rejestratora).
2. "SLAM" udawany: prawdziwe pozycje symulatora + dryf narastajacy z czasem (przesuniecie `--dryf` m i obrot `--dryf-st`
   stopni na cale nagranie), skany przerzedzone jak z Point-LIO (filtr 0,2 m, co drugi punkt).
3. l2_wyrownanie.wyrownaj + l2_petle.gesta_chmura w wariantach przelacznikow; miary wzgledem wzorca symulatora:
   blad trasy [cm] i odleglosc punktow gestej chmury od czterech scian zewnetrznych (mediana |d|, p90 |d|) [cm].
Przelaczniki porownywane: L2_PETLE_GESTE, L2_PETLE_WAGA, L2_GESTA_BLIND, L2_KAT_PADANIA.
"""
import argparse, math, os, subprocess, sys
import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU)
import l2_petle as PT
import l2_wyrownanie as WY
import livox_symulator as SYM

EPOKA = 1764770000.0
EXT = -SYM.IMU_OFF                       # lidar w ukladzie IMU


def prawda(cz, t):
    """Pozycje IMU (4x4) w chwilach t [s od poczatku symulacji]."""
    p, R = cz.poza(np.asarray(t, float))
    out = np.zeros((len(p), 4, 4)); out[:, :3, :3] = R; out[:, :3, 3] = p + np.einsum('nij,j->ni', R, SYM.IMU_OFF); out[:, 3, 3] = 1
    return out


def dryf(u, przes, obr_st):
    """Dryf po przejsciu ulamka u drogi: obrot wokol osi pionowej i przesuniecie (narasta z droga, nie z czasem)."""
    D = np.eye(4); D[:3, :3] = PT.rot_z(math.radians(obr_st) * u)
    D[:3, 3] = (przes * u * 0.8, przes * u * 0.6, 0.04 * u)
    return D


def udawany_slam(bag, cz, czas, przes, obr_st):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    tg = np.arange(0, czas + 0.5, 0.05); pg = prawda(cz, tg)[:, :3, 3]
    sg = np.r_[0, np.cumsum(np.linalg.norm(np.diff(pg, axis=0), axis=1))]; sg /= max(sg[-1], 1e-9)
    poz, skany, czasy, praw = [], [], [], []
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = [c for c in r.connections if c.msgtype.endswith('PointCloud2')]
        for c, t, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            pola = {f.name: f.offset for f in m.fields}
            A = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)[::2]
            P = np.stack([A[:, pola[q]:pola[q] + 4].copy().view(np.float32)[:, 0] for q in 'xyz'], 1).astype(float)
            dt = A[:, pola['time']:pola['time'] + 4].copy().view(np.float32)[:, 0].astype(float)
            d = np.linalg.norm(P, axis=1); ok = (d > 0.5) & (d < 40)
            P, dt = P[ok], dt[ok]
            tk = st + 0.1 - EPOKA
            Tp = prawda(cz, st - EPOKA + dt); Tk = prawda(cz, [tk])[0]
            W = np.einsum('nij,nj->ni', Tp[:, :3, :3], P + EXT) + Tp[:, :3, 3]          # swiat
            B = (W - Tk[:3, 3]) @ Tk[:3, :3]                                             # uklad IMU na koncu skanu
            poz.append(dryf(float(np.interp(tk, tg, sg)), przes, obr_st) @ Tk); praw.append(Tk)
            skany.append(PT.woksel(PT.woksel(B, 0.2), 0.03)); czasy.append(st + 0.1)
    return poz, skany, np.array(czasy), praw


def zapisz_bag_slam(plik, poz, skany, czasy):
    """Wynik udawanego SLAM jako rosbag (/Odometry + /cloud_registered_body) - wejscie dla l2_petle.py (proba calosci)."""
    from rosbags.rosbag1 import Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC); T = ts.types
    Time = T['builtin_interfaces/msg/Time']; Hdr = T['std_msgs/msg/Header']; PF = T['sensor_msgs/msg/PointField']; PC2 = T['sensor_msgs/msg/PointCloud2']
    Odo = T['nav_msgs/msg/Odometry']; PwC = T['geometry_msgs/msg/PoseWithCovariance']; TwC = T['geometry_msgs/msg/TwistWithCovariance']
    Pose = T['geometry_msgs/msg/Pose']; Pt = T['geometry_msgs/msg/Point']; Q = T['geometry_msgs/msg/Quaternion']; Tw = T['geometry_msgs/msg/Twist']; V3 = T['geometry_msgs/msg/Vector3']
    from scipy.spatial.transform import Rotation
    pola = [PF(name=n, offset=4 * i, datatype=7, count=1) for i, n in enumerate('xyz')]
    if os.path.exists(plik):
        os.remove(plik)
    with Writer(plik) as w:
        co = w.add_connection('/Odometry', Odo.__msgtype__, typestore=ts); cc = w.add_connection('/cloud_registered_body', PC2.__msgtype__, typestore=ts)
        for i, (Tm, P, t) in enumerate(zip(poz, skany, czasy)):
            st = Time(sec=int(t), nanosec=int(round((t - int(t)) * 1e9)) % 1000000000); h = Hdr(seq=i, stamp=st, frame_id='camera_init')
            q = Rotation.from_matrix(Tm[:3, :3]).as_quat()
            o = Odo(header=h, child_frame_id='body', pose=PwC(pose=Pose(position=Pt(x=Tm[0, 3], y=Tm[1, 3], z=Tm[2, 3]), orientation=Q(x=q[0], y=q[1], z=q[2], w=q[3])), covariance=np.zeros(36)),
                    twist=TwC(twist=Tw(linear=V3(x=0.0, y=0.0, z=0.0), angular=V3(x=0.0, y=0.0, z=0.0)), covariance=np.zeros(36)))
            w.write(co, int(t * 1e9), ts.serialize_ros1(o, Odo.__msgtype__))
            A = np.ascontiguousarray(P, np.float32)
            m = PC2(header=h, height=1, width=len(A), fields=pola, is_bigendian=False, point_step=12, row_step=12 * len(A), data=np.frombuffer(A.tobytes(), np.uint8), is_dense=True)
            w.write(cc, int(t * 1e9), ts.serialize_ros1(m, PC2.__msgtype__))


SCIANY = ((0, 0.0), (0, 10.0), (1, 0.0), (1, 8.0))


def ocena_chmury(P):
    """Odleglosc od scian zewnetrznych wzorca (punkty 0,4-2,3 m nad podloga, do 12 cm od plaszczyzny)."""
    Q = P[(P[:, 2] > 0.4) & (P[:, 2] < 2.3)]; d = []
    for os_, c in SCIANY:
        x = Q[:, os_] - c
        d.append(x[np.abs(x) < 0.12])
    d = np.abs(np.concatenate(d))
    return round(float(np.median(d)) * 100, 2), round(float(np.percentile(d, 90)) * 100, 2), len(d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('katalog'); ap.add_argument('--czas', type=float, default=90.0)
    ap.add_argument('--dryf', type=float, default=0.35); ap.add_argument('--dryf-st', type=float, default=2.0)
    ap.add_argument('--warianty', default='')
    ap.add_argument('--bag-slam', help='tylko zapisz wynik udawanego SLAM jako rosbag dla l2_petle.py i zakoncz')
    a = ap.parse_args()
    ses = os.path.join(a.katalog, 'sesja'); bag = os.path.join(a.katalog, 'l2.bag')
    if not os.path.isfile(os.path.join(ses, 'livox.bin')):
        subprocess.check_call([sys.executable, os.path.join(TU, 'livox_symulator.py'), 'offline', ses, '--czas', str(a.czas)])
    if not os.path.isfile(bag):
        subprocess.check_call([sys.executable, os.path.join(TU, 'livox_bag.py'), ses, bag])
    cz = SYM.Czujnik(a.czas)
    poz, skany, czasy, praw = udawany_slam(bag, cz, a.czas, a.dryf, a.dryf_st)
    if a.bag_slam:
        zapisz_bag_slam(a.bag_slam, poz, skany, czasy); print('zapisano', a.bag_slam); return
    imu = WY.czytaj_akcel(bag)
    pt = np.array([T[:3, 3] for T in praw])
    print(f'skanow {len(poz)}; blad trasy z samym dryfem: sredni {np.mean(np.linalg.norm(np.array([T[:3, 3] for T in poz]) - pt, axis=1)) * 100:.1f} cm, '
          f'koniec {np.linalg.norm(poz[-1][:3, 3] - pt[-1]) * 100:.1f} cm')
    W = [('jak dotad', {}),
         ('geste podmapy', {'L2_PETLE_GESTE': '1'}),
         ('waga kierunkowa', {'L2_PETLE_WAGA': '1'}),
         ('geste + waga', {'L2_PETLE_GESTE': '1', 'L2_PETLE_WAGA': '1'}),
         ('geste + waga + blind 0,3', {'L2_PETLE_GESTE': '1', 'L2_PETLE_WAGA': '1', 'L2_GESTA_BLIND': '0.3'}),
         ('geste + waga + kat 75', {'L2_PETLE_GESTE': '1', 'L2_PETLE_WAGA': '1', 'L2_KAT_PADANIA': '75'}),
         ('wszystko', {'L2_PETLE_GESTE': '1', 'L2_PETLE_WAGA': '1', 'L2_GESTA_BLIND': '0.3', 'L2_KAT_PADANIA': '75'})]
    if a.warianty:
        W = [w for w in W if w[0] in a.warianty.split(';')]
    klucze = ('L2_PETLE_GESTE', 'L2_PETLE_WAGA', 'L2_GESTA_BLIND', 'L2_KAT_PADANIA')
    wyn = []; pamiec = {}
    for nazwa, env in W:
        for k in klucze:
            os.environ.pop(k, None)
        os.environ.update(env)
        kw = (env.get('L2_PETLE_GESTE', '0'), env.get('L2_PETLE_WAGA', '0'))
        if kw not in pamiec:
            np.random.seed(0)
            pamiec[kw] = WY.wyrownaj(poz, skany, czasy, imu=imu, surowe=bag, ext=tuple(EXT), log=lambda *x: None)
        nowe, rap = pamiec[kw]
        e = np.linalg.norm(np.array([T[:3, 3] for T in nowe]) - pt, axis=1) * 100
        nm = PT.mapa_normalnych(np.vstack([PT.przeksztalc(T, P) for T, P in zip(nowe, skany)])) if PT._kat_padania() > 0 else None
        G = PT.gesta_chmura(bag, {'petle': nowe}, czasy, log=lambda *x: None, ext_T=tuple(EXT), promienie='petle', normalne_mapy=nm)
        med, p90, n = ocena_chmury(G['petle'][0])
        wyn.append((nazwa, rap['petli'], e.mean(), e.max(), med, p90, len(G['petle'][0]), G.get('_kat')))
        print(f'{nazwa:28s} petli {rap["petli"]:3d} | trasa: sredni {e.mean():5.1f} cm, max {e.max():5.1f} cm | sciany: mediana {med:.2f} cm, p90 {p90:.2f} cm '
              f'| {len(G["petle"][0])} pkt' + (f' | kat: {G["_kat"]}' if G.get('_kat') else ''), flush=True)
    return wyn


if __name__ == '__main__':
    main()
