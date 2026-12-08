#!/usr/bin/env python3
"""Oslona (klatka) kopulki Livox Mid-360S na OKRAGLY PIERSCIEN - do druku 3D, wersja 2 (8.12.2026).

    python3 oslona_pierscien.py   -> oslona_pierscien.stl, oslona_pierscien_przymiarka.stl (sam zacisk), oslona_pierscien.png

Wymiary czujnika z modelu producenta (mid-360S.stp od Piotra; uklad: z = 0 spod czujnika, os z przez srodek kopulki,
zlacze po stronie +x): pierscien z zabkami O51,0 mm na wysokosci 33,0-39,5 mm (prosta scianka 34,0-38,5, fazy 1 mm),
kopulka = kula R22 o srodku na 39,3 mm, splaszczona u gory na 60 mm; srodek optyczny 47 mm.
Zacisk: rozciety pierscien ze sruba M3 po stronie zlacza (+x; ten kierunek i tak zaslania maszt), z rantem zachodzacym
na gorna faze pierscienia. Zebra: luk 3,5 mm nad kopulka do 45 st., dalej prosto do krazka na szczycie - bez podpor.
Krazek lezy powyzej 52 st. nad srodkiem optycznym (poza polem widzenia). livox_siatka.npz = siatka czujnika do rysunku.
"""
import os, math, struct, numpy as np, manifold3d as m3

R_PIER = 25.5; LUZ = 0.2           # promien pierscienia czujnika i luz zacisku
Z0, Z1 = 33.4, 38.6                # zacisk na tej wysokosci
SCIANKA = 3.6
RANT_R, RANT_Z = 24.5, 39.8        # rant nad pierscieniem (zachodzi na faze), do tej wysokosci
C_Z, R_KOP = 39.3, 22.0            # kopulka: srodek kuli i promien
ODSTEP = 3.5                       # odstep zeber od kopulki
ZEBRO_T, ZEBRO_R = 3.2, 6.5        # zebro: grubosc po obwodzie, glebokosc promieniowa
SZCZYT = 77.0                      # gora krazka (kopulka konczy sie na 60 mm)
KRAZEK_R, KRAZEK_H = 8.0, 5.0
N_ZEBER, KAT0 = 4, 45.0            # zebra co 90 st., pierwsze 45 st. od zlacza
SRUBA = 3.4
TU = os.path.dirname(os.path.abspath(__file__))


def box(x0, y0, z0, x1, y1, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(r, z0, z1, n=96):
    return m3.Manifold.cylinder(z1 - z0, r, r, n).translate([0, 0, z0])


def zacisk():
    ri = R_PIER + LUZ; ro = ri + SCIANKA
    k = cyl(ro, Z0, RANT_Z) - cyl(ri, Z0 - 1, Z1) - cyl(RANT_R, Z1 - 0.01, RANT_Z + 1)
    # uszy i szczelina po stronie +x; uszy wyzsze niz pierscien (sruba M3 potrzebuje miesa), ale ponizej pola widzenia
    uz0, uz1 = Z0, 41.6
    k += box(ro - 1.0, -6.5, uz0, ro + 8.5, 6.5, uz1) - cyl(ri, uz0 - 1, Z1) - cyl(RANT_R, Z1 - 0.01, uz1 + 1)
    k -= box(ri - 2.0, -1.0, uz0 - 1, ro + 10, 1.0, uz1 + 1)
    zs = (uz0 + uz1) / 2 + 0.3; xs = ro + 4.2
    k -= m3.Manifold.cylinder(20, SRUBA / 2, SRUBA / 2, 32).rotate([90, 0, 0]).translate([xs, 10, zs])
    k -= m3.Manifold.cylinder(3.0, 5.6 / math.sqrt(3) + 0.15, 5.6 / math.sqrt(3) + 0.15, 6).rotate([90, 0, 0]).translate([xs, -3.6, zs])
    return k


def zebra():
    Ri = R_KOP + ODSTEP
    # sciezka wewnetrznej krawedzi w plaszczyznie (r, z) i normalna na zewnatrz
    S = []
    for f in np.arange(0, 45.01, 5.0):
        a = math.radians(f); S.append((Ri * math.cos(a), C_Z + Ri * math.sin(a), math.cos(a), math.sin(a)))
    r45, z45 = S[-1][0], S[-1][1]
    for t in np.linspace(0.15, 1.0, 6):
        S.append((r45 * (1 - t), z45 + r45 * t, math.cos(math.radians(45)), math.sin(math.radians(45))))
    S.insert(0, (Ri, Z0 + 0.6, 1.0, 0.0))
    z = None
    for i in range(N_ZEBER):
        kat = math.radians(KAT0 + 360.0 / N_ZEBER * i); c, s = math.cos(kat), math.sin(kat)
        for (r0, z0, n0r, n0z), (r1, z1, n1r, n1z) in zip(S[:-1], S[1:]):
            P = []
            for (r, zz, nr, nz) in ((r0, z0, n0r, n0z), (r1, z1, n1r, n1z)):
                for d in (0.0, ZEBRO_R):
                    for dt in (-ZEBRO_T / 2, ZEBRO_T / 2):
                        rr = r + nr * d; P.append([rr * c - dt * s, rr * s + dt * c, zz + nz * d])
            cz = m3.Manifold.hull_points(np.array(P, float))
            z = cz if z is None else z + cz
    z += cyl(KRAZEK_R, SZCZYT - KRAZEK_H, SZCZYT, 64)
    z -= box(-60, -60, SZCZYT, 60, 60, SZCZYT + 40)                      # sciecie na wysokosci krazka
    z -= m3.Manifold.sphere(R_KOP + ODSTEP - 0.01, 96).translate([0, 0, C_Z])   # nic blizej kopulki niz ODSTEP
    z -= cyl(R_PIER + LUZ, 0, Z1) + cyl(RANT_R, Z1 - 0.01, RANT_Z)       # nie wchodzimy w pierscien czujnika
    z -= box(R_PIER - 2.0, -1.0, 0, 60, 1.0, 45)                         # szczelina zacisku zostaje wolna
    return z


def stl(man, plik):
    me = man.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; T = np.asarray(me.tri_verts)
    with open(os.path.join(TU, plik), 'wb') as f:
        f.write(b'GOLlidar oslona Livox na pierscien'.ljust(80, b' ')); f.write(struct.pack('<I', len(T)))
        for t in T:
            p = V[t]; n = np.cross(p[1] - p[0], p[2] - p[0]); n = n / (np.linalg.norm(n) or 1)
            f.write(struct.pack('<12fH', *n, *p[0], *p[1], *p[2], 0))
    return V, T


def main():
    k = zacisk(); cal = k + zebra()
    V, T = stl(cal, 'oslona_pierscien.stl'); stl(k, 'oslona_pierscien_przymiarka.stl')
    print('objetosc %.1f cm3 (PETG ok. %.0f g), gabaryt %s mm, czesci %d' % (cal.volume() / 1000, cal.volume() / 1000 * 1.27, np.ptp(V, 0).round(1), len(cal.decompose())))
    L = np.load(os.path.join(TU, 'livox_siatka.npz')); VL, TL = L['V'].astype(float), L['T']
    import trimesh
    me = trimesh.Trimesh(V, T, process=False); o = np.array([0, 0, 47.0]); wyn = []
    for el in (-7, 0, 15, 30, 45, 52):
        az = np.radians(np.arange(0, 360, 0.5)); e = math.radians(el)
        D = np.c_[np.cos(az) * math.cos(e), np.sin(az) * math.cos(e), np.full(len(az), math.sin(e))]
        wyn.append('%d st.: %.1f %%' % (el, 100 * me.ray.intersects_any(np.tile(o, (len(az), 1)), D).mean()))
    print('zasloniete kierunki wg elewacji: ' + ', '.join(wyn))
    # kolizja z czujnikiem: najmniejsza odleglosc wierzcholkow czujnika (kopulka, pierscien, korpus) od oslony
    d = trimesh.proximity.ProximityQuery(me).signed_distance(VL[::7])
    print('najglebsze wejscie czujnika w oslone: %.2f mm (dodatnie = kolizja); punktow w oslonie: %d' % (d.max(), int((d > 0.05).sum())))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(12, 6))
    for n, (az, el) in enumerate(((-60, 20), (25, 6))):
        ax = fig.add_subplot(1, 2, n + 1, projection='3d')
        ax.add_collection3d(Poly3DCollection(VL[TL[::2]], fc=(0.25, 0.3, 0.42, 1), ec='none'))
        ax.add_collection3d(Poly3DCollection(V[T], fc=(0.95, 0.55, 0.1, 1), ec=(0.4, 0.2, 0, 0.25), lw=0.2))
        ax.set_xlim(-42, 42); ax.set_ylim(-42, 42); ax.set_zlim(0, 84); ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.set_axis_off()
    fig.suptitle('Osłona Livox Mid-360S na pierścień – wersja 2 (pomarańczowa) na modelu producenta', fontsize=10)
    fig.savefig(os.path.join(TU, 'oslona_pierscien.png'), dpi=130, bbox_inches='tight')


if __name__ == '__main__':
    main()
