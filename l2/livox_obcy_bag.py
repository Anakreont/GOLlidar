#!/usr/bin/env python3
"""Cudze nagranie z Livox Mid-360 (rosbag ROS 1 ze sterownika livox_ros_driver2) -> rosbag w ukladzie GOLlidar,
taki sam jak z livox_bag.py, zeby cala dalsza droga (Point-LIO / FAST-LIO2, petle, gesta chmura, rzut) szla bez zmian.

    python livox_obcy_bag.py <wejscie.bag> <wyjscie.bag> [--lidar /livox/lidar] [--imu /livox/imu]
                             [--od 0] [--do 0] [--do-windy]

Wejscie: chmura jako livox_ros_driver(2)/CustomMsg (czytana wprost z bajtow - bez tworzenia obiektu na kazdy punkt)
albo sensor_msgs/PointCloud2; IMU sensor_msgs/Imu. Sterownik Livox podaje przyspieszenie w g - wykrywane po dlugosci
wektora (mediana < 3) i przeliczane na m/s2.
Wyjscie: /livox/cloud (PointCloud2: x y z intensity f32, ring u16, time f32 [s od poczatku chmury]), /livox/imu.
--od / --do: wycinek w sekundach od poczatku nagrania; --do-windy: koniec 2 s przed pierwszym wejsciem do windy
(temat /LIO/set_elevator_flag w zbiorze Elevator LIO) - w windzie odometria z LiDAR-u i IMU sie gubi.
Odsiew punktow: LIVOX_TAG=2 wylacza (domyslnie odpadaja punkty o niskiej pewnosci w znaczniku tag).
"""
import argparse, os, struct, sys
import numpy as np

P_LIVOX = np.dtype([('ot', '<u4'), ('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('r', 'u1'), ('tag', 'u1'), ('line', 'u1')])
TYP_P = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4'), ('ring', '<u2'), ('_', '<u2'), ('time', '<f4')])


def custom_msg(raw):
    """Bajty livox CustomMsg (ROS 1) -> (czas naglowka [s], tablica punktow P_LIVOX)."""
    sec, nsec, fl = struct.unpack_from('<III', raw, 4)
    o = 16 + fl + 8 + 4 + 1 + 3                      # frame_id, timebase, point_num, lidar_id, rsvd
    n = struct.unpack_from('<I', raw, o)[0]
    return sec + nsec * 1e-9, np.frombuffer(raw, P_LIVOX, count=n, offset=o + 4)


def chmura_pc2(m):
    """PointCloud2 -> tablica TYP_P (czas punktu z pola time / timestamp / offset_time / t, gdy jest)."""
    pola = {f.name: f for f in m.fields}
    A = np.frombuffer(bytes(m.data), np.uint8).reshape(-1, m.point_step)
    typy = {1: 'i1', 2: 'u1', 3: '<i2', 4: '<u2', 5: '<i4', 6: '<u4', 7: '<f4', 8: '<f8'}

    def kol(n):
        f = pola[n]; d = np.dtype(typy[f.datatype])
        return A[:, f.offset:f.offset + d.itemsize].copy().view(d)[:, 0]
    a = np.zeros(len(A), TYP_P)
    a['x'], a['y'], a['z'] = kol('x'), kol('y'), kol('z')
    if 'intensity' in pola:
        a['intensity'] = kol('intensity')
    elif 'reflectivity' in pola:
        a['intensity'] = kol('reflectivity')
    a['ring'] = 1
    for n in ('time', 'timestamp', 'offset_time', 't'):
        if n in pola:
            t = kol(n).astype(np.float64)
            if t.max() > 1e6:                          # ns (bezwzgledne albo od poczatku chmury)
                t = (t - t.min()) * 1e-9
            elif t.max() > 1.0:                        # bezwzgledne sekundy albo ms
                t = t - t.min(); t = t * (1e-3 if t.max() > 1.0 else 1.0)
            a['time'] = t
            break
    return a


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wejscie'); ap.add_argument('wyjscie')
    ap.add_argument('--lidar'); ap.add_argument('--imu')
    ap.add_argument('--od', type=float, default=0.0); ap.add_argument('--do', type=float, default=0.0)
    ap.add_argument('--do-windy', action='store_true')
    a = ap.parse_args()
    from pathlib import Path
    from rosbags.rosbag1 import Reader, Writer
    from rosbags.typesys import Stores, get_typestore
    ts = get_typestore(Stores.ROS1_NOETIC); T = ts.types
    Time = T['builtin_interfaces/msg/Time']; Hdr = T['std_msgs/msg/Header']
    PF = T['sensor_msgs/msg/PointField']; PC2 = T['sensor_msgs/msg/PointCloud2']
    Imu = T['sensor_msgs/msg/Imu']
    pola = [PF(name='x', offset=0, datatype=7, count=1), PF(name='y', offset=4, datatype=7, count=1),
            PF(name='z', offset=8, datatype=7, count=1), PF(name='intensity', offset=12, datatype=7, count=1),
            PF(name='ring', offset=16, datatype=4, count=1), PF(name='time', offset=20, datatype=7, count=1)]
    prog = int(os.environ.get('LIVOX_TAG', '1'))

    def czas(t):
        s = int(t); return Time(sec=s, nanosec=int(round((t - s) * 1e9)) % 1000000000)

    with Reader(Path(a.wejscie)) as r:
        print('tematy: ' + ', '.join(f'{c.topic} [{c.msgtype.split("/")[-1]}] x{c.msgcount}' for c in r.connections))
        cl = [c for c in r.connections if (c.topic == a.lidar if a.lidar else c.msgtype.endswith(('CustomMsg', 'PointCloud2')) and 'livox' in (c.topic + c.msgtype).lower())]
        if not cl and not a.lidar:
            cl = [c for c in r.connections if c.msgtype.endswith(('CustomMsg', 'PointCloud2'))]
        ci = [c for c in r.connections if (c.topic == a.imu if a.imu else c.msgtype.endswith('/Imu') and 'livox' in c.topic.lower())]
        if not ci and not a.imu:
            ci = [c for c in r.connections if c.msgtype.endswith('/Imu')]
        if not cl or not ci:
            raise SystemExit('nie znalazlem tematu chmury albo IMU - podaj --lidar i --imu')
        cl, ci = cl[:1], ci[:1]
        print(f'chmura: {cl[0].topic} ({cl[0].msgtype}), IMU: {ci[0].topic}')
        t0 = r.start_time * 1e-9; t_do = r.end_time * 1e-9 + 1
        if a.do_windy:
            cw = [c for c in r.connections if 'elevator' in c.topic.lower()]
            for c, t, raw in (r.messages(connections=cw) if cw else ()):
                if raw[:1] == b'\x01':
                    t_do = t * 1e-9 - 2.0; print(f'pierwsza winda w {t * 1e-9 - t0:.0f} s nagrania - koncze 2 s wczesniej'); break
            else:
                print('brak znacznika windy w nagraniu - biore calosc' if not cw else 'znacznik windy nigdy nie wlaczony - biore calosc')
        if a.do > 0:
            t_do = min(t_do, t0 + a.do)
        t_od = t0 + a.od
        # IMU w calosci (potrzebna jednostka przyspieszenia), potem zapis przeplatany z chmurami w kolejnosci czasu
        IM = []
        for c, t, raw in r.messages(connections=ci):
            m = ts.deserialize_ros1(raw, c.msgtype)
            tt = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t_od <= tt <= t_do:
                IM.append((tt, m))
        if len(IM) < 100:
            raise SystemExit('za malo probek IMU w wycinku')
        norma = float(np.median([np.sqrt(m.linear_acceleration.x ** 2 + m.linear_acceleration.y ** 2 + m.linear_acceleration.z ** 2) for _, m in IM[::10]]))
        skala = 9.80665 if norma < 3.0 else 1.0
        print(f'IMU: {len(IM)} probek, {len(IM) / max(1e-6, IM[-1][0] - IM[0][0]):.0f} Hz, |a| mediana {norma:.2f} -> '
              + ('jednostka g, przeliczam na m/s2' if skala > 1 else 'm/s2'))
        if os.path.exists(a.wyjscie):
            os.remove(a.wyjscie)
        st = {'i': 0, 'ost': 0.0, 'chmur': 0, 'pkt': 0, 'odrz': 0}
        with Writer(Path(a.wyjscie)) as w:
            c_ch = w.add_connection('/livox/cloud', PC2.__msgtype__, typestore=ts)
            c_im = w.add_connection('/livox/imu', Imu.__msgtype__, typestore=ts)

            def imu_do(tg):
                while st['i'] < len(IM) and IM[st['i']][0] <= tg:
                    tt, m = IM[st['i']]; la = m.linear_acceleration
                    la.x *= skala; la.y *= skala; la.z *= skala
                    m.header.frame_id = 'livox_frame'
                    tz = max(tt, st['ost'])
                    w.write(c_im, int(tz * 1e9), ts.serialize_ros1(m, Imu.__msgtype__)); st['ost'] = tz; st['i'] += 1

            for c, t, raw in r.messages(connections=cl):
                if c.msgtype.endswith('CustomMsg'):
                    tt, P = custom_msg(bytes(raw))
                    ok = (P['x'] != 0) | (P['y'] != 0) | (P['z'] != 0)
                    if prog < 2:
                        ok &= (((P['tag'] >> 4) & 3) < 2) & (((P['tag'] >> 2) & 3) < 2)
                    st['odrz'] += int(len(P) - ok.sum()); P = P[ok]
                    b = np.zeros(len(P), TYP_P)
                    b['x'], b['y'], b['z'], b['intensity'], b['ring'] = P['x'], P['y'], P['z'], P['r'], 1
                    b['time'] = P['ot'] * 1e-9
                else:
                    m = ts.deserialize_ros1(raw, c.msgtype)
                    tt = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                    b = chmura_pc2(m); b = b[np.isfinite(b['x']) & ((b['x'] != 0) | (b['y'] != 0) | (b['z'] != 0))]
                if not (t_od <= tt <= t_do) or len(b) < 100:
                    continue
                imu_do(tt)
                tz = max(tt, st['ost'])
                msg = PC2(header=Hdr(seq=st['chmur'], stamp=czas(tt), frame_id='livox_frame'), height=1, width=len(b),
                          fields=pola, is_bigendian=False, point_step=TYP_P.itemsize, row_step=TYP_P.itemsize * len(b),
                          data=np.frombuffer(b.tobytes(), np.uint8), is_dense=True)
                w.write(c_ch, int(tz * 1e9), ts.serialize_ros1(msg, PC2.__msgtype__)); st['ost'] = tz
                st['chmur'] += 1; st['pkt'] += len(b)
            imu_do(t_do)
    if st['chmur'] < 20:
        raise SystemExit(f"za malo chmur w wycinku ({st['chmur']})")
    print(f"zapisano {a.wyjscie}: {st['chmur']} chmur, {st['pkt']} punktow (odrzuconych wg tag {st['odrz']}), "
          f"{IM[min(st['i'], len(IM)) - 1][0] - IM[0][0]:.0f} s")


if __name__ == '__main__':
    main()
