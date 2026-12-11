"""Wizualizacja: plyta CNC (DXF z zamowienia) + puszka, elementy w srodku, maszt, bateria i trasa kabla baterii (11.12.2026)."""
import math, ezdxf, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch
import nosidlo as n

f, ax = plt.subplots(figsize=(9, 12.5), dpi=140)
# plyta z DXF (wersja wycieta)
for e in ezdxf.readfile('CNC_plyta_Al3.dxf').modelspace():
    t = e.dxftype()
    if t == 'LINE':
        ax.plot([e.dxf.start.x, e.dxf.end.x], [e.dxf.start.y, e.dxf.end.y], color='#555', lw=1)
    elif t == 'ARC':
        a0, a1 = e.dxf.start_angle, e.dxf.end_angle
        if a1 < a0: a1 += 360
        ts = [math.radians(a0 + (a1 - a0) * i / 60) for i in range(61)]
        ax.plot([e.dxf.center.x + e.dxf.radius * math.cos(t_) for t_ in ts], [e.dxf.center.y + e.dxf.radius * math.sin(t_) for t_ in ts], color='#555', lw=1)
    elif t == 'CIRCLE':
        ax.add_patch(Circle((e.dxf.center.x, e.dxf.center.y), e.dxf.radius, fc='white', ec='#777', lw=0.7))
ax.add_patch(Rectangle((-20, -20), 290, 600, fc='#dde3ea', ec='none', zorder=-5))   # tlo = aluminium

# maszt + pas Livoxa (od strony sprzetu pod puszka -> przerywany)
ax.add_patch(Rectangle((100, n.RURA_Y0), 50, 340, fc='#b8c2cc', ec='k', lw=0.8, alpha=0.55, zorder=1))
ax.text(125, 400, 'maszt Al 50×5\n(do Livoxa ↑)', ha='center', fontsize=8)
# uchwyt baterii i bateria
hx0 = sum(n.UCHW_X) / 2 - 2.5 - 28.5
ax.add_patch(Rectangle((hx0 + 79 - n.BAT[0], 55 - n.BAT[1] / 2), n.BAT[0], n.BAT[1], fc='#ffd27f', ec='#b37400', lw=1, alpha=0.8, zorder=2))
ax.add_patch(Rectangle((hx0, 55 - 34.9), 79, 69.8, fc='none', ec='#b37400', lw=0.8, ls='--', zorder=3))
ax.text(hx0 + 79 - n.BAT[0] / 2, 55, 'bateria Parkside X20V\n(na uchwycie, ok. 115 × 75)', ha='center', va='center', fontsize=8, zorder=4)

# puszka
B0, B1, Y0, Y1 = n.BX0, n.BX1, n.BY0, n.BY1
ax.add_patch(Rectangle((B0, Y0), B1 - B0, Y1 - Y0, fc='#f3eefa', ec='purple', lw=2, alpha=0.93, zorder=5))
Z = 6
def pr(x0, y0, w, h, fc, ec='k', t=None, fs=6.5, ls='-', **kw):
    ax.add_patch(Rectangle((x0, y0), w, h, fc=fc, ec=ec, lw=0.8, ls=ls, zorder=Z))
    if t: ax.text(x0 + w / 2, y0 + h / 2, t, ha='center', va='center', fontsize=fs, zorder=Z + 1, **kw)
k0, k1 = n.KANAL[0], n.KANAL[1]
pr(k0 - n.KSC, n.BY1_STARA + 1, k1 - k0 + 2 * n.KSC, Y1 - n.SC - n.BY1_STARA - 1, '#ece8f5', '#777', 'kanał nad\nmasztem', ls='--', color='#555')
x0, y0 = n.RPI[:2]; pr(x0, y0, 85, 56, '#cfe8cf', 'darkgreen', 'Raspberry Pi 3B+\n(słupki 20 mm, M3)')
pr(x0, y0 + 46, 63, 18.7, '#cdd9f5', 'navy', 'nakładka GPIO', fs=5.5)
pr(x0 + 5.1, y0 - 26, 11, 26, '#555', 'k')
ax.text(x0 + 18, y0 - 13, 'wtyczka\nmicro-USB', fontsize=5.5, va='center', zorder=Z + 1)
P = n.PRZ; pr(P[0], P[1], P[2], P[3], '#333', 'k', 'przetwornica\n5 V', fs=5.5, color='w', rotation=90)
sx0, sy0, sx1, sy1, sh = n.WAGO_SCIANKA; pr(sx0, sy0, sx1 - sx0, sy1 - sy0, '#888', 'k')
for wy in (sy0 + 14, sy0 + 36): pr(sx0 - 8.4, wy, 8.4, 18.6, '#e8f4ff', '#36a')
ax.text(sx0 - 4, sy1 - 12, 'WAGO', fontsize=5.5, ha='center', color='#36a', zorder=Z + 1)
pr(n.XHM[0] - 28.5, n.XHM[1] - 21, 57, 42, '#ffc9a0', 'k', 'XH-M609\n(odcięcie 16 V)')
ox, oy = n.XHM_OKNO_SR; pr(ox - 12.5, oy - 8.5, 25, 17, 'none', 'k', ls=':')
kx0, kx1, kz0, kz1, kt = n.KIESZEN_GPS; pr(kx0 - 1.6, Y1 - n.SC - kt - 1.6, kx1 - kx0 + 3.2, kt + 1.6, '#cde', 'navy')
ax.text((kx0 + kx1) / 2, Y1 - n.SC - kt - 5, 'GPS + antena', fontsize=5.5, ha='center', va='top', color='navy', zorder=Z + 1)
kx, ky = n.KAM; pr(kx - 12.5, ky - 9.46, 25, 23.86, 'none', 'crimson', ls='--')
ax.add_patch(Circle(n.KAM, n.KAM_R, fc='none', ec='crimson', lw=1, zorder=Z))
ax.text(kx, ky - 13, 'kamera (w wieczku)', fontsize=5.5, ha='center', color='crimson', zorder=Z + 1)
pr(x0 + 87, y0 + 4, 40, 48, 'none', '#999', ls=':')
ax.text(x0 + 107, y0 + 28, 'miejsce na\nwtyczki\nUSB / Ethernet', fontsize=5, ha='center', color='#666', zorder=Z + 1)
for y, t in zip(n.PRZYC, ('START', 'STOP')):
    ax.add_patch(Circle((B0 + 1.5, y), 6.1, fc='#fdd', ec='#a00', zorder=Z + 2)); ax.text(B0 - 9, y, t, fontsize=6, ha='right', va='center', color='#a00')
for y, c in zip(n.DIODY, ('#2a2', '#d22')): ax.add_patch(Circle((B0 - 4, y - 9), 2.5, fc=c, ec='k', lw=0.5, zorder=Z + 2))
ax.add_patch(Circle((n.WYL[0], Y1 - 1.5), 6.1, fc='#ddd', ec='k', zorder=Z + 2)); ax.text(n.WYL[0], Y1 + 6, 'wyłącznik', fontsize=6, ha='center')
pr(186, Y0 + n.SC, 26, 26, '#eaf7f5', 'teal', 'SHT40', fs=5.5)
for mx, my, kier in n.MOSTKI:
    w, h = (10, 5) if kier == 'x' else (5, 10); pr(mx - w / 2, my - h / 2, w, h, '#333', 'k')
# kabel Livoxa
ax.plot([134.5, 134.5, 140, 140], [Y1, Y1 + 30, Y1 + 60, 380], color='k', lw=2, zorder=8)
ax.text(143, Y1 + 40, 'kabel Livoxa\n(Ethernet + 9–27 V)', fontsize=7, va='center')
# kabel baterii: od baterii przez azur na tyl plyty, w gore, przez azur pod puszka i otwor w dnie
cx, cy, _ = n.KABEL_DNO
for (x, y, r) in ((174.5, 77.2, 13), (cx, cy, 13)):
    ax.add_patch(Circle((x, y), r, fc='none', ec='red', lw=1.6, zorder=9))
ax.plot([170, 176, 182, 186, cx], [62, 77.2, 120, 180, cy], color='red', lw=1.8, ls='--', zorder=9)
ax.text(222, 40, 'kabel baterii\npo TYLNEJ stronie płyty\n(ażur Ø26 → ażur Ø26\n→ otwór Ø14 w dnie)', fontsize=7, color='red', zorder=10,
        bbox=dict(fc='white', ec='red', lw=0.6, alpha=0.9))
ax.text(125, -12, 'Płyta 250 × 315 (Al 3 mm, wycięta wg CNC_plyta_Al3.dxf) – widok od strony sprzętu; puszka 180 × 201 × 75', ha='center', fontsize=8)
ax.set_xlim(-25, 275); ax.set_ylim(-20, 420); ax.set_aspect('equal'); ax.axis('off')
plt.savefig('nosidlo_wizualizacja_plyta.png', bbox_inches='tight')
print('ok')
