"""Uchwyt Livox Mid-360S z giętej blachy aluminiowej na tylną ściankę skrzyni Yato YT-089090.
Rozwinięcie (przed gięciem) w skali 1:1, mm. Otwory w ściance jak w drukowanym uchwycie L2 (4 x M6, 48 x 76 mm)."""
import math, ezdxf
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

SZER, GR = 80.0, 4.0
KAT_PLYTKI = 35.0                      # plytka pod czujnik odchylona od poziomu (kopulka w gore i do tylu)
KAT_GIECIA = 90.0 - KAT_PLYTKI         # o tyle zgiac pas od pionu w strone plecow
R_WEW = 4.0
LUK = math.radians(KAT_GIECIA) * (R_WEW + 0.4 * GR)     # dlugosc luku w rozwinieciu
L_SCIANA, L_DO_GORY, L_NAD, L_PLYTKA = 100.0, 10.0, 60.0, 85.0
y_g0 = L_SCIANA + L_DO_GORY + L_NAD    # poczatek giecia
y_g1 = y_g0 + LUK
DL = y_g1 + L_PLYTKA
y_cz = y_g1 + 43.0                     # srodek czujnika na plytce
otw = [(-24, 12, 6.5), (24, 12, 6.5), (-24, 88, 6.5), (24, 88, 6.5)]                 # M6 do scianki skrzyni
otw += [(sx * 18, y_cz + sy * 24, 3.4) for sx in (-1, 1) for sy in (-1, 1)]            # M3 czujnika: 36 w poprzek, 48 wzdluz (zlacze w dol pasa)

d = ezdxf.new('R2010', setup=True); d.units = ezdxf.units.MM; m = d.modelspace()
for n, k in (('OBRYS', 7), ('OTWORY', 1), ('GIECIE', 3), ('OPIS', 5)): d.layers.add(n, color=k)
m.add_lwpolyline([(-SZER/2, 0), (SZER/2, 0), (SZER/2, DL), (-SZER/2, DL)], close=True, dxfattribs={'layer': 'OBRYS'})
for x, y, s in otw: m.add_circle((x, y), s / 2, dxfattribs={'layer': 'OTWORY'})
for y in (y_g0, y_g1, (y_g0 + y_g1) / 2): m.add_line((-SZER/2, y), (SZER/2, y), dxfattribs={'layer': 'GIECIE'})
m.add_line((-SZER/2, L_SCIANA + L_DO_GORY), (SZER/2, L_SCIANA + L_DO_GORY), dxfattribs={'layer': 'OPIS'})
m.add_text('gorna krawedz skrzyni', height=3, dxfattribs={'layer': 'OPIS'}).set_placement((SZER/2 + 3, L_SCIANA + L_DO_GORY))
m.add_text(f'giecie {KAT_GIECIA:.0f} st. w strone plecow, R wew. {R_WEW:.0f}', height=3, dxfattribs={'layer': 'OPIS'}).set_placement((SZER/2 + 3, (y_g0 + y_g1) / 2))
d.saveas('uchwyt_livox_blacha.dxf')

fig, (a, b) = plt.subplots(1, 2, figsize=(11, 8.5), gridspec_kw={'width_ratios': [1.25, 1]})
a.add_patch(Rectangle((-SZER/2, 0), SZER, DL, fill=False, lw=1.6))
for x, y, s in otw: a.add_patch(Circle((x, y), s / 2, fill=False, color='crimson', lw=1.2))
a.axhspan(y_g0, y_g1, color='green', alpha=.25); a.axhline((y_g0 + y_g1) / 2, color='green', ls='--', lw=1)
a.axhline(L_SCIANA + L_DO_GORY, color='steelblue', ls=':', lw=1.2)
a.add_patch(Rectangle((-32.5, y_cz - 32.5), 65, 65, fill=False, ls='--', color='gray'))
t = dict(fontsize=8, va='center')
a.text(SZER/2 + 4, 12, '2 × Ø6,5 (M6), rozstaw 48', **t); a.text(SZER/2 + 4, 88, '2 × Ø6,5 (M6), 76 wyżej', **t)
a.text(SZER/2 + 4, L_SCIANA + L_DO_GORY, 'górna krawędź skrzyni', color='steelblue', **t)
a.text(SZER/2 + 4, (y_g0 + y_g1) / 2, f'gięcie {KAT_GIECIA:.0f}° w stronę pleców\nR wewn. {R_WEW:.0f} mm', color='green', **t)
a.text(SZER/2 + 4, y_cz, '4 × Ø3,4 (M3)\n36 w poprzek × 48 wzdłuż\nzłącze czujnika w dół pasa', **t)
for y, o in ((0, '0'), (12, '12'), (88, '88'), (L_SCIANA + L_DO_GORY, f'{L_SCIANA + L_DO_GORY:.0f}'), (y_g0, f'{y_g0:.0f}'), (y_g1, f'{y_g1:.1f}'), (y_cz, f'{y_cz:.1f}'), (DL, f'{DL:.1f}')):
    a.plot([-SZER/2 - 3, -SZER/2 - 9], [y, y], color='k', lw=.6); a.text(-SZER/2 - 11, y, o, ha='right', **t)
a.text(0, -10, f'szerokość {SZER:.0f}, grubość {GR:.0f}', ha='center', fontsize=8)
a.set_xlim(-75, 125); a.set_ylim(-18, DL + 8); a.set_aspect('equal'); a.axis('off'); a.set_title('Rozwinięcie blachy (przed gięciem), mm', fontsize=10)
# widok z boku: scianka skrzyni pionowa w x = 0, plecy operatora po prawej
al = math.radians(KAT_GIECIA); zt = L_DO_GORY + L_NAD
bx = [0, 0]; bz = [-L_SCIANA, zt]
ex, ez = math.sin(al) * L_PLYTKA, zt + math.cos(al) * L_PLYTKA
b.plot(bx, bz, color='k', lw=3); b.plot([0, ex], [zt, ez], color='k', lw=3)
b.add_patch(Rectangle((0, -330), 230, 330 + L_DO_GORY - 10, fill=True, color='0.88')); b.text(115, -150, 'skrzynia Yato', ha='center', fontsize=9)
cx, cz = math.sin(al) * 43, zt + math.cos(al) * 43
nx, nz = -math.cos(al), math.sin(al)                 # normalna plytki: w gore i do tylu
import numpy as np
kw = np.array([[-32.5, 0], [32.5, 0], [32.5, 60], [-32.5, 60]])
P = np.array([[cx + u * math.sin(al) + v * nx, cz + u * math.cos(al) + v * nz] for u, v in kw])
b.fill(P[:, 0], P[:, 1], color='royalblue', alpha=.6); b.text(cx + 55 * nx, cz + 78 * nz, 'Mid-360S', color='royalblue', fontsize=9, ha='center')
ox, oz = cx + 47 * nx, cz + 47 * nz
for kat, kol in ((-7, 'orange'), (52, 'orange')):
    for zn in (1, -1):
        k = math.radians(kat); dx = zn * math.cos(k) * math.sin(al) + math.sin(k) * nx; dz = zn * math.cos(k) * math.cos(al) + math.sin(k) * nz
        b.plot([ox, ox + 260 * dx], [oz, oz + 260 * dz], color=kol, lw=1)
b.text(ox + 150, oz + 185, 'do przodu:\nod +28° do +87°', fontsize=8, color='darkorange'); b.text(ox - 215, oz - 120, 'do tyłu:\nod −42° do +17°', fontsize=8, color='darkorange')
b.annotate('plecy operatora →', (200, -40), fontsize=8); b.text(-8, -60, 'tylna\nścianka', ha='right', fontsize=8)
b.set_xlim(-260, 330); b.set_ylim(-340, 400); b.set_aspect('equal'); b.axis('off'); b.set_title('Widok z boku po zgięciu', fontsize=10)
fig.suptitle('Uchwyt Livox Mid-360S z blachy aluminiowej 80 × 4 mm (propozycja, 3.12.2026)', fontsize=11)
fig.tight_layout(); fig.savefig('uchwyt_livox_blacha.png', dpi=130)
print('dlugosc rozwiniecia', round(DL, 1), 'giecie od', y_g0, 'do', round(y_g1, 1), 'srodek czujnika', round(y_cz, 1), 'wysokosc srodka optycznego nad skrzynia', round(oz - L_DO_GORY + 10, 0))
