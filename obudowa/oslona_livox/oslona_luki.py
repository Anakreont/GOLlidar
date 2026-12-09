#!/usr/bin/env python3
"""Oslona kopulki Livox Mid-360S - wersja 4 (9.12.2026): dwa cienkie luki drukowane NA PLASKO + podstawa pod polka.

    python3 oslona_luki.py -> oslona_luki_podstawa.stl, oslona_luki_luki.stl (oba luki na plasko), oslona_luki.png

Pomysl Piotra (uchwyt aluminiowy z AliExpress + "ciensze ramiona"): luki jak wyciete z blachy, na przekatnych czujnika,
skrzyzowane u gory na wciecie. Drukowane na plasko - warstwy biegna wzdluz luku, wiec cienkie ostrze nie peka miedzy
warstwami. Czujnik widzi tylko grubosc luku (2,4 mm) z daleka (48 mm od osi) -> male zasloniecie.
Podstawa: plytka 3 mm POD polka (te same 4 sruby M3 x 10 co czujnik) + 4 gniazda poza krawedziami polki; stopa luku
wchodzi w szczeline gniazda i jest przetykana sruba M3 x 14 z nakretka.
Uklad: z = 0 spod czujnika = wierzch polki (Al 3 mm, szer. 65), zlacze po stronie +x.
"""
import os, math, struct, numpy as np, manifold3d as m3
from shapely.geometry import Point, box as sbox, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

POLKA_GR, PLYTA_GR = 3.0, 3.0
ZD = -(POLKA_GR + PLYTA_GR)
RI, D, T = 48.0, 10.0, 2.4          # luk: promien wewnetrzny, glebokosc (promieniowo), grubosc
ZC = 22.0                           # srodek polokregu; ponizej proste nogi
STOPA_Z = ZD + 1.6                  # dol stopy (dno gniazda 1,6 mm)
GN_R0, GN_R1, GN_SC, GN_Z1 = 44.0, 62.0, 3.2, 9.0    # gniazdo: zasieg promieniowy, scianka, gora
LUZ = 0.25                          # luz szczelin (na strone 0,125)
SR_Z, SR_R = 2.5, 54.5              # sruba M3 przez gniazdo i stope
ZWORNIK = 13.0                      # wysokosc materialu na skrzyzowaniu
KATY = (45.0, 135.0)
SRUBA = 3.4
TU = os.path.dirname(os.path.abspath(__file__))


def box(x0, y0, z0, x1, y1, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def luk2d(ktory):
    """Luk w swojej plaszczyznie (s = poziomo przez os czujnika, z = pion). ktory 0: wciecie od dolu, 1: od gory."""
    zt = ZC + RI                                    # wewnetrzny szczyt
    p = Point(0, ZC).buffer(RI + D, quad_segs=64).difference(Point(0, ZC).buffer(RI, quad_segs=64)).intersection(sbox(-200, ZC, 200, 300))
    p = unary_union([p, sbox(-RI - D, STOPA_Z, -RI, ZC), sbox(RI, STOPA_Z, RI + D, ZC)])
    zw = sbox(-9, zt - 0.5, 9, zt + ZWORNIK).intersection(Point(0, ZC).buffer(RI + ZWORNIK, quad_segs=64))
    p = unary_union([p, zw]).buffer(0)
    pol = zt + ZWORNIK / 2
    w = sbox(-(T + LUZ) / 2, zt - 5, (T + LUZ) / 2, pol) if ktory == 0 else sbox(-(T + LUZ) / 2, pol, (T + LUZ) / 2, zt + ZWORNIK + 5)
    p = p.difference(w)
    for s in (-SR_R, SR_R): p = p.difference(Point(s, SR_Z).buffer(SRUBA / 2, quad_segs=12))
    return orient(p.buffer(0), 1.0)


def luk3d(ktory, kat):
    p = luk2d(ktory)
    cs = m3.CrossSection([np.array(p.exterior.coords[:-1])] + [np.array(i.coords[:-1]) for i in p.interiors])
    b = cs.extrude(T).translate([0, 0, -T / 2])                 # (s, z, n)
    return b.rotate([90, 0, 0]).rotate([0, 0, kat])            # s -> kierunek kat, z -> pion


def podstawa():
    p = box(-30, -24, ZD, 29, 24, -POLKA_GR)
    for sx in (-24, 24):
        for sy in (-18, 18):
            p -= m3.Manifold.cylinder(20, SRUBA / 2, SRUBA / 2, 32).translate([sx, sy, ZD - 5])
    p -= box(-12, -9, ZD - 1, 12, 9, 0)
    w = T + LUZ + 2 * GN_SC
    for kat in (45, 135, 225, 315):
        ramie = box(18, -6, ZD, GN_R1, 6, -POLKA_GR)
        gn = ramie + box(GN_R0, -w / 2, ZD, GN_R1, w / 2, GN_Z1)
        gn -= box(GN_R0 - 1, -(T + LUZ) / 2, STOPA_Z, GN_R1 + 1, (T + LUZ) / 2, GN_Z1 + 1)       # szczelina na stope luku
        gn -= m3.Manifold.cylinder(w + 4, SRUBA / 2, SRUBA / 2, 24).rotate([90, 0, 0]).translate([SR_R, w / 2 + 2, SR_Z])
        p += gn.rotate([0, 0, kat])
    p -= box(-33.2, -33.2, -POLKA_GR, 70, 33.2, GN_Z1 + 5)      # miejsce na polke (ciagnie sie w strone +x) i korpus, luz 0,7
    return p


def stl(man, plik):
    me = man.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; T_ = np.asarray(me.tri_verts)
    with open(os.path.join(TU, plik), 'wb') as f:
        f.write(b'GOLlidar oslona Livox luki'.ljust(80, b' ')); f.write(struct.pack('<I', len(T_)))
        for t in T_:
            q = V[t]; nn = np.cross(q[1] - q[0], q[2] - q[0]); nn = nn / (np.linalg.norm(nn) or 1)
            f.write(struct.pack('<12fH', *nn, *q[0], *q[1], *q[2], 0))
    return V, T_


def main():
    import trimesh
    pod = podstawa(); A = luk3d(0, KATY[0]); B = luk3d(1, KATY[1]); cal = pod + A + B
    stl(pod, 'oslona_luki_podstawa.stl')
    plasko = None                                   # oba luki obok siebie, na plasko, do druku
    for k in (0, 1):
        p = luk2d(k); cs = m3.CrossSection([np.array(p.exterior.coords[:-1])] + [np.array(i.coords[:-1]) for i in p.interiors])
        e = cs.extrude(T).translate([k * 122.0, -STOPA_Z, 0]); plasko = e if plasko is None else plasko + e
    Vp, _ = stl(plasko, 'oslona_luki_luki.stl')
    V, Tr = stl(cal, 'oslona_luki_zlozona_PODGLAD.stl')
    print('podstawa %.1f cm3, luki 2 x %.1f cm3, razem ok. %.0f g PETG; gabaryt zlozonej %s mm; luki na stole %s mm' % (
        pod.volume() / 1000, A.volume() / 1000, cal.volume() / 1000 * 1.27, np.ptp(V, 0).round(0), np.ptp(Vp, 0).round(0)))
    print('przenikanie: luk-luk %.2f mm3, luki-podstawa %.2f mm3' % ((A ^ B).volume(), ((A + B) ^ pod).volume()))
    me = trimesh.Trimesh(V, Tr, process=False); o = np.array([0, 0, 47.0]); wyn = []
    for el in (-7, 0, 15, 30, 45, 52):
        az = np.radians(np.arange(0, 360, 0.2)); e = math.radians(el)
        Dd = np.c_[np.cos(az) * math.cos(e), np.sin(az) * math.cos(e), np.full(len(az), math.sin(e))]
        wyn.append('%d st.: %.1f %%' % (el, 100 * me.ray.intersects_any(np.tile(o, (len(az), 1)), Dd).mean()))
    print('zasloniete kierunki wg elewacji: ' + ', '.join(wyn))
    L = np.load(os.path.join(TU, 'livox_siatka.npz')); VL, TL = L['V'].astype(float), L['T']
    pq = trimesh.proximity.ProximityQuery(me)
    print('czujnik: najglebsze wejscie %.2f mm (ujemne = luz)' % pq.signed_distance(VL[::5]).max())
    g = np.mgrid[-32.5:45.1:2.5, -32.5:32.6:2.5, -3:0.01:1.5].reshape(3, -1).T
    print('polka (do giecia): najglebsze wejscie %.2f mm' % pq.signed_distance(g).max())
    kop = np.array([0, 0, 39.3]); dv = np.linalg.norm(V[V[:, 2] > 40] - kop, axis=1).min() - 22.0
    print('najmniejszy odstep od kopulki %.1f mm' % dv)
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    from matplotlib.patches import Polygon as MP
    pol = trimesh.creation.box((89.5, 65, 3)); pol.apply_translation((-32.5 + 89.5 / 2, 0, -1.5))
    fig = plt.figure(figsize=(14, 6.5))
    for n, (az, el, t) in enumerate(((-118, 20, 'widok ogólny'), (180, 3, 'od przodu'))):
        ax = fig.add_subplot(1, 3, n + 1, projection='3d')
        ax.add_collection3d(Poly3DCollection(pol.vertices[pol.faces], fc=(0.75, 0.77, 0.8, 1), ec=(0.3, 0.3, 0.3, 0.4), lw=0.3))
        ax.add_collection3d(Poly3DCollection(VL[TL[::2]], fc=(0.25, 0.3, 0.42, 1), ec='none'))
        ax.add_collection3d(Poly3DCollection(V[Tr], fc=(0.95, 0.55, 0.1, 1), ec=(0.4, 0.2, 0, 0.25), lw=0.2))
        ax.set_xlim(-62, 62); ax.set_ylim(-62, 62); ax.set_zlim(-20, 104); ax.set_box_aspect((1, 1, 1), zoom=1.25); ax.view_init(el, az); ax.set_axis_off(); ax.set_title(t, fontsize=10)
    ax = fig.add_subplot(1, 3, 3)
    for k in (0, 1):
        p = luk2d(k); c = np.array(p.exterior.coords); ax.add_patch(MP(c + [k * 122.0, 0], fc=(0.95, 0.55, 0.1), ec='k', lw=0.7))
        for i in p.interiors: ax.add_patch(MP(np.array(i.coords) + [k * 122.0, 0], fc='w', ec='k', lw=0.7))
    ax.set_xlim(-66, 188); ax.set_ylim(-80, 160); ax.set_aspect('equal'); ax.axis('off'); ax.set_title('oba łuki na stole drukarki (na płasko, grubość %.1f mm)\nlewy: wcięcie od dołu, prawy: od góry' % T, fontsize=10)
    fig.suptitle('Osłona Livox Mid-360S – wersja 4: cienkie łuki drukowane na płasko + podstawa pod półką', fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(TU, 'oslona_luki.png'), dpi=120)


if __name__ == '__main__':
    main()
