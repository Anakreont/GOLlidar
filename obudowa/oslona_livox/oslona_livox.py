#!/usr/bin/env python3
"""Oslona (klatka) kopulki Livox Mid-360S do druku 3D - wersja probna 1 (8.12.2026).

    python3 oslona_livox.py      -> oslona_livox.stl, oslona_livox_przymiarka.stl (sam kolnierz), oslona_livox.png

Kolnierz zaciskany sruba M3 na korpusie 65 x 65 mm (pod zaokragleniem gornej krawedzi, nad zlaczem), z naroznikow
cztery zebra w ksztalcie ostroslupa zbiegajace sie nad kopulka. Zebra sa waskie w kierunku obwodu (malo zaslaniaja)
i glebokie promieniowo (sztywnosc). Wierzcholek lezy powyzej 52 st. nad srodkiem optycznym, wiec czujnik go nie widzi.
Wymiary czujnika z instrukcji: korpus 65 x 65 (+-0,5), wysokosc 60, srodek optyczny 47 mm nad spodem, zlacze na
wysokosci 17,3 mm. NIE ZNAM z instrukcji: srednicy kopulki i pierscienia, promienia zaokraglenia korpusu, wysokosci
zlacza - dlatego najpierw wydrukuj przymiarke (sam kolnierz) i popraw parametry ponizej.
Uklad: z = 0 spod czujnika, os z przez srodek kopulki, zlacze po stronie +x.
"""
import os, math, numpy as np, manifold3d as m3

KORPUS = 65.0        # bok korpusu [mm]
LUZ = 0.35           # luz na strone miedzy kolnierzem a korpusem
SCIANKA = 3.2        # grubosc kolnierza
KOL_Z0, KOL_Z1 = 21.0, 33.0   # kolnierz na tej wysokosci korpusu (pod zaokragleniem, nad osia zlacza)
ZLACZE_SZER, ZLACZE_Z1 = 27.0, 28.5   # wyciecie na zlacze M12 po stronie +x: szerokosc i gorna krawedz
ZEBRO_T, ZEBRO_R = 4.0, 7.0   # zebro: grubosc po obwodzie, glebokosc promieniowa
SZCZYT_Z = 78.0      # wierzcholek klatki (kopulka konczy sie na 60 mm)
PIASTA_R = 7.0       # promien krazka na wierzcholku
SRUBA = 3.4          # otwor M3 zacisku
TU = os.path.dirname(os.path.abspath(__file__))


def box(x0, y0, z0, x1, y1, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def kolnierz():
    a = KORPUS / 2 + LUZ; b = a + SCIANKA
    k = box(-b, -b, KOL_Z0, b, b, KOL_Z1) - box(-a, -a, KOL_Z0 - 1, a, a, KOL_Z1 + 1)
    # wyciecie na zlacze (+x), zostaje mostek nad zlaczem
    k -= box(a - 1, -ZLACZE_SZER / 2, KOL_Z0 - 1, b + 1, ZLACZE_SZER / 2, ZLACZE_Z1)
    # rozciecie i uszy zacisku po stronie -x (tam, gdzie maszt i glowa - kierunek i tak zasloniety)
    u = box(-b - 9, -6.5, KOL_Z0, -b + 0.5, 6.5, KOL_Z1)
    k += u
    k -= box(-b - 10, -1.0, KOL_Z0 - 1, -a + 0.01, 1.0, KOL_Z1 + 1)                   # szczelina 2 mm
    zs = (KOL_Z0 + KOL_Z1) / 2
    sr = m3.Manifold.cylinder(20, SRUBA / 2, SRUBA / 2, 32).rotate([90, 0, 0]).translate([-b - 4.5, 10, zs])
    k -= sr
    # gniazdo nakretki M3 (szesciokat 5,6 mm) od strony -y
    nk = m3.Manifold.cylinder(3.0, 5.6 / math.sqrt(3) + 0.15, 5.6 / math.sqrt(3) + 0.15, 6).rotate([90, 0, 0]).translate([-b - 4.5, -3.6, zs])
    k -= nk
    return k


def zebra():
    a = KORPUS / 2 + LUZ; b = a + SCIANKA
    z = None
    for i in range(4):
        kat = math.radians(45 + 90 * i); c, s = math.cos(kat), math.sin(kat)
        r0 = b * math.sqrt(2) - 1.0                      # naroznik kolnierza
        def pret(r_a, z_a, r_b, z_b):
            P = []
            for (r, zz) in ((r_a, z_a), (r_b, z_b)):
                for dr in (-ZEBRO_R, 0.0):
                    for dt in (-ZEBRO_T / 2, ZEBRO_T / 2):
                        for dz in (0.0, 1.5):
                            x = (r + dr) * c - dt * s; y = (r + dr) * s + dt * c
                            P.append([x, y, zz + dz])
            return m3.Manifold.hull_points(np.array(P, float))
        cz = pret(r0, KOL_Z0, r0, KOL_Z1 + 2) + pret(r0, KOL_Z1 + 2, PIASTA_R + 1, SZCZYT_Z - 3)
        z = cz if z is None else z + cz
    z += m3.Manifold.cylinder(5.0, PIASTA_R + 2, PIASTA_R, 48).translate([0, 0, SZCZYT_Z - 5])
    # nie wchodzimy w korpus ani w strefe pierscienia (walec O62 do 43 mm) i kopulki (kula R30 ze szczytem na 62 mm) -
    # obwiednia z zapasem, bo srednic pierscienia i kopulki nie ma w instrukcji
    z -= box(-a, -a, 0, a, a, KOL_Z1 + 0.01)
    z -= m3.Manifold.cylinder(43 - KOL_Z1, 31.0, 31.0, 64).translate([0, 0, KOL_Z1])
    z -= m3.Manifold.sphere(30.0, 64).translate([0, 0, 32.0])
    return z


def stl(man, plik):
    me = man.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; T = np.asarray(me.tri_verts)
    import struct
    with open(os.path.join(TU, plik), 'wb') as f:
        f.write(b'GOLlidar oslona Livox'.ljust(80, b' ')); f.write(struct.pack('<I', len(T)))
        for t in T:
            p = V[t]; n = np.cross(p[1] - p[0], p[2] - p[0]); n = n / (np.linalg.norm(n) or 1)
            f.write(struct.pack('<12fH', *n, *p[0], *p[1], *p[2], 0))
    return V, T


def main():
    k = kolnierz(); cal = k + zebra()
    V, T = stl(cal, 'oslona_livox.stl'); stl(k, 'oslona_livox_przymiarka.stl')
    print('objetosc %.1f cm3 (PETG ok. %.0f g), gabaryt %s mm' % (cal.volume() / 1000, cal.volume() / 1000 * 1.27, np.ptp(V, 0).round(1)))
    # zasloniecie: dla elewacji -7..52 st. od srodka optycznego (z = 47) ile azymutu trafia w oslone
    try:
        import trimesh
        me = trimesh.Trimesh(V, T, process=False); o = np.array([0, 0, 47.0]); wyn = []
        for el in (-7, 0, 15, 30, 45, 52):
            az = np.radians(np.arange(0, 360, 0.5)); e = math.radians(el)
            D = np.c_[np.cos(az) * math.cos(e), np.sin(az) * math.cos(e), np.full(len(az), math.sin(e))]
            tr = me.ray.intersects_any(np.tile(o, (len(az), 1)), D)
            wyn.append('%d st.: %.1f %%' % (el, 100 * tr.mean()))
        print('zasloniete kierunki wg elewacji: ' + ', '.join(wyn))
    except Exception as e:
        print('bez liczenia zasloniecia:', e)
    try:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        from mpl_toolkits.mplot3d.art3d import Poly3DCollection
        fig = plt.figure(figsize=(11, 5.5))
        liv = (m3.Manifold.cube([65, 65, 36]).translate([-32.5, -32.5, 0]) + m3.Manifold.cylinder(5, 28, 28, 48).translate([0, 0, 36])
               + (m3.Manifold.sphere(26, 48).translate([0, 0, 34]) - m3.Manifold.cube([80, 80, 40]).translate([-40, -40, 0])) + m3.Manifold.cylinder(8, 8, 8, 24).rotate([0, 90, 0]).translate([32, 0, 17.3]))
        ml = liv.to_mesh(); VL = np.asarray(ml.vert_properties)[:, :3]; TL = np.asarray(ml.tri_verts)
        for n, (az, el) in enumerate(((-55, 22), (35, 8))):
            ax = fig.add_subplot(1, 2, n + 1, projection='3d')
            ax.add_collection3d(Poly3DCollection(VL[TL], fc=(0.25, 0.3, 0.4, 1), ec='none'))
            ax.add_collection3d(Poly3DCollection(V[T], fc=(0.95, 0.55, 0.1, 1), ec=(0.4, 0.2, 0, 0.25), lw=0.2))
            ax.set_xlim(-50, 50); ax.set_ylim(-50, 50); ax.set_zlim(0, 100); ax.set_box_aspect((1, 1, 1)); ax.view_init(el, az); ax.set_axis_off()
        fig.suptitle('Osłona Livox Mid-360S – wersja próbna 1 (pomarańczowa); czujnik poglądowo', fontsize=10)
        fig.savefig(os.path.join(TU, 'oslona_livox.png'), dpi=130, bbox_inches='tight')
    except Exception as e:
        print('bez rysunku:', e)


if __name__ == '__main__':
    main()
