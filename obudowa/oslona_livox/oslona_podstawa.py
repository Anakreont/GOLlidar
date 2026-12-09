#!/usr/bin/env python3
"""Oslona (klatka) kopulki Livox Mid-360S przykrecana OD SPODU do polki aluminiowej - wersja 3 (8.12.2026).

    python3 oslona_podstawa.py  -> oslona_podstawa.stl, oslona_podstawa_przymiarka.stl (plytka + poczatki slupkow), .png

Uklad jak w oslona_pierscien.py: z = 0 spod czujnika = wierzch polki, os z przez srodek kopulki, zlacze po stronie +x
(w strone giecia pasa). Polka: Al 3 mm, szerokosc 65 mm (rowno z bokami czujnika), wolny koniec rowno z czujnikiem
(x = -32,5), otwory M3 36 (y) x 48 (x).
Plytka oslony lezy POD polka; te same 4 sruby M3 przechodza przez plytke i polke w gwint czujnika (M3 x 10: 3 + 3 mm
+ 4 mm w gwincie). Trzy slupki (lewy, prawy, przedni) ida po bokach korpusu do gory, od ok. 42 mm prosto pod katem 45 st.
do krazka nad kopulka - odstep od kopulki 3,5 mm, druk plytka na stole, bez podpor. Od strony zlacza (+x) nic nie ma.
Slupki koncza sie pod dolna granica pola widzenia (-7 st.), w polu widzenia sa tylko 3 ukosne zebra 3,2 mm.
"""
import os, math, struct, numpy as np, manifold3d as m3

POLKA_GR, POLKA_W = 3.0, 65.0
PLYTA_GR = 3.0
LUZ_BOK = 0.7                      # luz slupka od krawedzi polki / boku korpusu
C_Z, R_KOP = 39.3, 22.0
ODSTEP = 3.5
ZEBRO_T, ZEBRO_R = 2.4, 10.0       # zebro w polu widzenia: grubosc po obwodzie (9.12: 3,2 -> 2,4 na prosbe Piotra), glebokosc (6,5 -> 10)
SLUP_T = 14.0                      # szerokosc slupka ponizej pola widzenia
SZCZYT, KRAZEK_R, KRAZEK_H = 77.0, 8.0, 5.0
KATY = (90.0, 180.0, 270.0)        # lewy, przedni (wolny koniec polki), prawy
SRUBA = 3.4
TU = os.path.dirname(os.path.abspath(__file__))
RI = POLKA_W / 2 + LUZ_BOK         # wewnetrzna krawedz slupka
ZS = C_Z + (R_KOP + ODSTEP) * math.sqrt(2)     # ukosna linia r + z = ZS jest styczna do kuli R_KOP + ODSTEP
Z_UKOS = ZS - RI                   # tu slupek przechodzi w ukos
ZD = -(POLKA_GR + PLYTA_GR)


def box(x0, y0, z0, x1, y1, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def cyl(r, z0, z1, n=96):
    return m3.Manifold.cylinder(z1 - z0, r, r, n).translate([0, 0, z0])


def plytka():
    ro = RI + ZEBRO_R
    p = box(-30, -24, ZD, 29, 24, -POLKA_GR)
    p += box(-SLUP_T, -ro, ZD, SLUP_T, ro, -POLKA_GR) + box(-ro, -SLUP_T, ZD, -29, SLUP_T, -POLKA_GR)
    for sx in (-24, 24):
        for sy in (-18, 18):
            p -= m3.Manifold.cylinder(20, SRUBA / 2, SRUBA / 2, 32).translate([sx, sy, ZD - 5])
    p -= box(-12, -9, ZD - 1, 12, 9, 0)            # okno odciazajace miedzy srubami
    return p


def zebra(z_max=None):
    s2 = math.sqrt(0.5)
    # (r, z, normalna r, normalna z, szerokosc po obwodzie)
    S = [(RI, ZD, 1, 0, SLUP_T), (RI, 33.0, 1, 0, SLUP_T), (RI, 39.5, 1, 0, ZEBRO_T), (RI, Z_UKOS, 1, 0, ZEBRO_T),
         (RI, Z_UKOS, s2, s2, ZEBRO_T), (0.0, ZS, s2, s2, ZEBRO_T)]
    z = None
    for kat in KATY:
        a = math.radians(kat); c, s = math.cos(a), math.sin(a)
        for A, B in zip(S[:-1], S[1:]):
            P = []
            for (r, zz, nr, nz, t) in (A, B):
                for d in (0.0, ZEBRO_R):
                    for dt in (-t / 2, t / 2):
                        rr = r + nr * d; P.append([rr * c - dt * s, rr * s + dt * c, zz + nz * d])
            cz = m3.Manifold.hull_points(np.array(P, float))
            z = cz if z is None else z + cz
    z += cyl(KRAZEK_R, SZCZYT - KRAZEK_H, SZCZYT, 64)
    z -= box(-80, -80, SZCZYT, 80, 80, SZCZYT + 40)
    z -= m3.Manifold.sphere(R_KOP + ODSTEP - 0.01, 96).translate([0, 0, C_Z])
    z -= box(-RI, -RI, ZD - 1, 60, RI, 41.0)       # miejsce na polke i korpus z luzem
    if z_max is not None: z -= box(-80, -80, z_max, 80, 80, 200)
    return z


def stl(man, plik):
    me = man.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; T = np.asarray(me.tri_verts)
    with open(os.path.join(TU, plik), 'wb') as f:
        f.write(b'GOLlidar oslona Livox do polki'.ljust(80, b' ')); f.write(struct.pack('<I', len(T)))
        for t in T:
            p = V[t]; n = np.cross(p[1] - p[0], p[2] - p[0]); n = n / (np.linalg.norm(n) or 1)
            f.write(struct.pack('<12fH', *n, *p[0], *p[1], *p[2], 0))
    return V, T


def main():
    cal = plytka() + zebra(); prz = plytka() + zebra(12.0)
    V, T = stl(cal, 'oslona_podstawa.stl'); stl(prz, 'oslona_podstawa_przymiarka.stl')
    print('objetosc %.1f cm3 (PETG ok. %.0f g), gabaryt %s mm, czesci %d; przymiarka %.1f cm3' % (
        cal.volume() / 1000, cal.volume() / 1000 * 1.27, np.ptp(V, 0).round(1), len(cal.decompose()), prz.volume() / 1000))
    L = np.load(os.path.join(TU, 'livox_siatka.npz')); VL, TL = L['V'].astype(float), L['T']
    import trimesh
    me = trimesh.Trimesh(V, T, process=False); o = np.array([0, 0, 47.0]); wyn = []
    for el in (-7, 0, 15, 30, 45, 52):
        az = np.radians(np.arange(0, 360, 0.25)); e = math.radians(el)
        D = np.c_[np.cos(az) * math.cos(e), np.sin(az) * math.cos(e), np.full(len(az), math.sin(e))]
        h = me.ray.intersects_any(np.tile(o, (len(az), 1)), D)
        wyn.append('%d st.: %.1f %%' % (el, 100 * h.mean()))
    print('zasloniete kierunki wg elewacji: ' + ', '.join(wyn))
    pq = trimesh.proximity.ProximityQuery(me)
    d = pq.signed_distance(VL[::5])
    print('czujnik: najglebsze wejscie w oslone %.2f mm (ujemne = luz)' % d.max())
    g = np.mgrid[-32.5:32.6:2.5, -32.5:32.6:2.5, -3:0.01:1.5].reshape(3, -1).T
    print('polka: najglebsze wejscie %.2f mm' % pq.signed_distance(g).max())
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    pol = trimesh.creation.box((75.5 + 14, 65, 3)); pol.apply_translation((-32.5 + (75.5 + 14) / 2, 0, -1.5))
    fig = plt.figure(figsize=(13, 6.5))
    for n, (az, el) in enumerate(((-125, 18), (180, 4), (-90, 4))):
        ax = fig.add_subplot(1, 3, n + 1, projection='3d')
        ax.add_collection3d(Poly3DCollection(pol.vertices[pol.faces], fc=(0.75, 0.77, 0.8, 1), ec=(0.3, 0.3, 0.3, 0.4), lw=0.3))
        ax.add_collection3d(Poly3DCollection(VL[TL[::2]], fc=(0.25, 0.3, 0.42, 1), ec='none'))
        ax.add_collection3d(Poly3DCollection(V[T], fc=(0.95, 0.55, 0.1, 1), ec=(0.4, 0.2, 0, 0.25), lw=0.2))
        ax.set_xlim(-46, 46); ax.set_ylim(-46, 46); ax.set_zlim(-8, 84); ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.set_axis_off()
        ax.set_title(('widok ogólny (przód po lewej)', 'od przodu', 'z boku – złącze po prawej')[n], fontsize=9)
    fig.suptitle('Osłona Livox Mid-360S przykręcana od spodu do półki aluminiowej – wersja 3 (pomarańczowa)', fontsize=11)
    fig.savefig(os.path.join(TU, 'oslona_podstawa.png'), dpi=130, bbox_inches='tight')


if __name__ == '__main__':
    main()
