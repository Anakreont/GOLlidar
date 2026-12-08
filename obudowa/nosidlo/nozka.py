#!/usr/bin/env python3
"""Nozki nosidla wsuwane na dolna krawedz plyty (druk 3D, bez wiercenia) - wersja 1 (8.12.2026).

    python3 nozka.py -> druk/nozka_lewa.stl, druk/nozka_prawa.stl, nozka_rysunek.png

Pomysl Piotra: nozki drukowane, wsuwane na blache, nosidlo stoi lekko pochylone na zewnatrz (w strone sprzetu),
zeby srodek ciezkosci wypadal nad nozkami. Szczelina jest wycieta rzeczywistym obrysem plyty (dolna krawedz to luk,
w miejscu nozki wznosi sie ok. 4 mm na 20 mm), wiec nozka lewa i prawa sa lustrzane.
Z przodu (strona sprzetu) warga niska - do 19 mm nad dolem plyty, pod uchwytem baterii i opaskami kabla; z tylu
(plecy) warga wysoka i cienka. Sruba dociskowa M4 w przedniej wardze (nakretka wsuwana z boku) trzyma nozke na blasze.
Druk na boku (profil na stole), bez podpor.
"""
import os, math, struct, numpy as np, manifold3d as m3
import nosidlo as n

KAT = 8.0            # pochylenie plyty od pionu w strone sprzetu
X0, SZER = 32.0, 20.0        # nozka lewa: x plyty 32...52 (miedzy szczelina pasa a bateria); prawa lustrzanie
PODESZWA = 10.0      # grubosc pod najnizszym punktem krawedzi
BELKA_H = 12.0
PRZOD, PIETA = 190.0, 30.0   # zasieg belki przed plyte i za plyte
TYL_GR, TYL_H = 4.0, 58.0    # warga od plecow: grubosc, do tej wysokosci plyty (y)
PRZ_GR, PRZ_Y = 10.0, 19.0   # warga od sprzetu: grubosc, do tej wysokosci plyty (y)
LUZ = 0.3            # szczelina = 3 mm + LUZ
SRUBA_Y = 13.0       # sruba dociskowa M4 na tej wysokosci plyty
TU = os.path.dirname(os.path.abspath(__file__))
a = math.radians(KAT); P = np.array([math.sin(a), math.cos(a)]); NF = np.array([math.cos(a), -math.sin(a)])


def krawedz(x):
    return -372.2 + math.sqrt(385.46 ** 2 - (x - n.W / 2) ** 2)


Y_MIN = krawedz(X0)


def uv(y, z):
    """Punkt plyty (wysokosc y, glebokosc z: 0 = tyl, 3 = przod) w przekroju nozki (u do przodu, v w gore)."""
    return np.array([0.0, PODESZWA]) + (y - Y_MIN) * P + z * NF


def profil():
    """Przekroj nozki (bez szczeliny - te wycina obrys plyty): belka + warga tylna + warga przednia + podparcia."""
    from shapely.geometry import Polygon, box as sbox
    from shapely.ops import unary_union
    from shapely.geometry.polygon import orient
    g = n.GR; r = BELKA_H / 2
    belka = sbox(-PIETA, 0, PRZOD - r, BELKA_H).union(sbox(-PIETA, 0, PRZOD - r, BELKA_H).centroid.buffer(0)).union(
        Polygon([(PRZOD - r + r * math.cos(math.radians(k)), r + r * math.sin(math.radians(k))) for k in range(-90, 91, 10)]))
    stopa = Polygon([tuple(uv(Y_MIN - 30, -TYL_GR)), tuple(uv(Y_MIN - 30, g + PRZ_GR)), tuple(uv(PRZ_Y, g + PRZ_GR)), tuple(uv(PRZ_Y, -TYL_GR))])
    tyl = Polygon([tuple(uv(Y_MIN - 30, -TYL_GR)), tuple(uv(Y_MIN - 30, 0.5)), tuple(uv(TYL_H, 0.5)), tuple(uv(TYL_H, -TYL_GR))])
    t = uv(PRZ_Y - 2, -TYL_GR); wsp_t = Polygon([tuple(t), (t[0] - 14, BELKA_H - 0.1), (t[0] + 2, BELKA_H - 0.1)])          # podparcie wargi tylnej
    p = uv(Y_MIN + 5, g + PRZ_GR); wsp_p = Polygon([tuple(p), (p[0] + 12, BELKA_H - 0.1), (p[0] - 2, BELKA_H - 0.1)])       # zejscie wargi przedniej (pod sruba)
    pr = unary_union([belka, stopa, tyl, wsp_t, wsp_p]).intersection(sbox(-500, 0, 500, 500)).buffer(0)
    pr = pr.buffer(-1.2, join_style=1).buffer(1.2, join_style=1, quad_segs=6)     # zaokraglenie ostrych koncow warg
    return orient(pr, 1.0)


def nozka():
    from shapely.geometry import box as sbox
    pr = profil()
    cs = m3.CrossSection([np.array(pr.exterior.coords[:-1])])
    b = cs.extrude(SZER)                                   # uklad: (u, v, w)
    # plyta w ukladzie nozki
    from shapely.geometry.polygon import orient
    ob = orient(n.obrys_plyty().buffer(0.15).intersection(sbox(X0 - 8, -5, X0 + SZER + 8, 90)), 1.0)
    pl = m3.CrossSection([np.array(ob.exterior.coords[:-1])]).extrude(n.GR + LUZ).translate([0, 0, -LUZ / 2])   # (X, Y, Z)
    o = uv(0, 0)                                           # y = 0 plyty
    M = np.array([[0, P[0], NF[0], o[0]], [0, P[1], NF[1], o[1]], [-1, 0, 0, X0 + SZER]], float)   # w = -X (uklad prawoskretny)
    b -= pl.transform(M)
    # sruba dociskowa M4 przez przednia warge + kieszen nakretki otwarta z boku (w = SZER)
    s = uv(SRUBA_Y, n.GR); ws = SZER / 2
    kat_z = math.degrees(math.atan2(NF[1], NF[0]))
    otw = m3.Manifold.cylinder(PRZ_GR + 4, 2.2, 2.2, 32).rotate([0, 90, 0]).translate([-1, 0, 0])
    kies = m3.Manifold.cube([3.5, 7.3, SZER]).translate([4.0, -3.65, 0])       # 4 mm od blachy, nakretka 7 x 3,2
    b -= otw.rotate([0, 0, kat_z]).translate([s[0], s[1], ws])
    b -= kies.rotate([0, 0, kat_z]).translate([s[0], s[1], ws - 4.0])
    return b, pr


def stl(man, plik):
    me = man.to_mesh(); V = np.asarray(me.vert_properties)[:, :3]; T = np.asarray(me.tri_verts)
    with open(os.path.join(TU, 'druk', plik), 'wb') as f:
        f.write(b'GOLlidar nozka nosidla'.ljust(80, b' ')); f.write(struct.pack('<I', len(T)))
        for t in T:
            p = V[t]; nn = np.cross(p[1] - p[0], p[2] - p[0]); nn = nn / (np.linalg.norm(nn) or 1)
            f.write(struct.pack('<12fH', *nn, *p[0], *p[1], *p[2], 0))
    return V, T


def main():
    b, pr = nozka()
    V, T = stl(b, 'nozka_lewa.stl'); stl(b.mirror([0, 0, 1]).translate([0, 0, SZER]), 'nozka_prawa.stl')
    print('nozka: %.1f cm3 (PETG ok. %.0f g), gabaryt %s mm, czesci %d' % (b.volume() / 1000, b.volume() / 1000 * 1.27, np.ptp(V, 0).round(1), len(b.decompose())))
    print('krawedz plyty na szerokosci nozki: %.1f...%.1f mm; warga przednia trzyma %.1f...%.1f mm' % (Y_MIN, krawedz(X0 + SZER), PRZ_Y - krawedz(X0 + SZER), PRZ_Y - Y_MIN))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon as MP
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    fig = plt.figure(figsize=(14, 7)); ax = fig.add_subplot(1, 2, 1)
    q = lambda y, z: tuple(uv(y, z))
    ax.add_patch(MP([q(Y_MIN, 0), q(n.H, 0), q(n.H, 3), q(Y_MIN, 3)], fc='0.6', ec='k', lw=0.6))                       # plyta
    ax.add_patch(MP([q(17.5, 3), q(92.5, 3), q(92.5, 88), q(17.5, 88)], fc=(0.2, 0.45, 0.25, 0.6), ec='k', lw=0.5))    # bateria z uchwytem
    ax.add_patch(MP([q(108, 3), q(276, 3), q(276, 78), q(108, 78)], fc=(0.5, 0.4, 0.7, 0.6), ec='k', lw=0.5))          # puszka
    my0 = 214 - 11; ax.add_patch(MP([q(my0, 3), q(my0 + 340, 3), q(my0 + 340, 8), q(my0, 8)], fc='0.45', ec='k', lw=0.5))   # maszt (na plycie, pod puszka)
    ax.add_patch(MP([q(my0 + 180, 8), q(my0 + 400, 8), q(my0 + 400, 11), q(my0 + 180, 11)], fc='0.7', ec='k', lw=0.5))   # pas Livoxa
    opt = uv(my0 + 440, -25); ax.add_patch(plt.Circle(opt, 32, fc=(0.25, 0.3, 0.42, 0.8), ec='k', lw=0.5)); ax.text(opt[0] - 45, opt[1], 'Livox', ha='right', fontsize=9)
    ax.add_patch(MP(np.array(pr.exterior.coords), fc=(0.95, 0.55, 0.1), ec='k', lw=0.8))
    ax.plot([-150, 320], [0, 0], color='k', lw=1.5)
    ax.plot([0, 0], [0, 720], color='gray', ls=':', lw=0.8); ax.text(4, 700, 'pion', color='gray', fontsize=8)
    ax.annotate('', (PRZOD, -18), (0, -18), arrowprops=dict(arrowstyle='<->', lw=0.8)); ax.text(PRZOD / 2, -40, f'{PRZOD:.0f} mm', ha='center', fontsize=8)
    ax.annotate('', (-PIETA, -18), (0, -18), arrowprops=dict(arrowstyle='<->', lw=0.8)); ax.text(-PIETA - 4, -40, f'{PIETA:.0f}', ha='right', fontsize=8)
    ax.text(-140, 330, 'strona pleców', fontsize=9); ax.text(150, 330, 'strona sprzętu', fontsize=9)
    ax.text(60, 560, f'pochylenie {KAT:.0f}°', fontsize=9)
    ax.set_xlim(-160, 330); ax.set_ylim(-60, 760); ax.set_aspect('equal'); ax.axis('off'); ax.set_title('Nosidło postawione na nóżkach – widok z boku', fontsize=10)
    ax = fig.add_subplot(2, 2, 2)
    ax.add_patch(MP(np.array(pr.exterior.coords), fc=(0.95, 0.55, 0.1), ec='k', lw=0.8))
    ax.add_patch(MP([q(Y_MIN, 0), q(95, 0), q(95, 3), q(Y_MIN, 3)], fc='0.6', ec='k', lw=0.6))
    s = uv(SRUBA_Y, n.GR + PRZ_GR); ax.annotate('śruba dociskowa M4 × 12\n+ nakrętka wsuwana z boku', s, (s[0] + 35, s[1] + 30), fontsize=8, arrowprops=dict(arrowstyle='->', lw=0.7))
    t = uv(TYL_H, -TYL_GR); ax.annotate('warga od pleców 4 mm', t, (t[0] - 75, t[1] + 10), fontsize=8, arrowprops=dict(arrowstyle='->', lw=0.7))
    ax.plot([-60, 215], [0, 0], color='k', lw=1.2); ax.set_xlim(-90, 215); ax.set_ylim(-8, 105); ax.set_aspect('equal'); ax.axis('off'); ax.set_title('Przekrój nóżki z blachą', fontsize=10)
    ax = fig.add_subplot(2, 2, 4, projection='3d')
    ax.add_collection3d(Poly3DCollection(V[T][:, :, [0, 2, 1]], fc=(0.95, 0.55, 0.1, 1), ec=(0.3, 0.15, 0, 0.3), lw=0.2))
    ax.set_xlim(-30, 190); ax.set_ylim(-100, 120); ax.set_zlim(-75, 145); ax.set_box_aspect((1, 1, 1), zoom=1.9); ax.view_init(24, -62); ax.set_axis_off(); ax.set_title('Nóżka lewa (prawa jest lustrzana)', fontsize=10)
    fig.suptitle('Nóżki nosidła wsuwane na dolną krawędź płyty – wersja 1 (do sprawdzenia na wydruku)', fontsize=11)
    fig.tight_layout(); fig.savefig(os.path.join(TU, 'nozka_rysunek.png'), dpi=120)


if __name__ == '__main__':
    main()
