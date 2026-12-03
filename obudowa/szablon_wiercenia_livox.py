import math, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Rectangle, Circle, FancyBboxPatch

A4W, A4H = 210.0, 297.0
def strona():
    fig = plt.figure(figsize=(A4W/25.4, A4H/25.4))
    ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, A4W); ax.set_ylim(0, A4H); ax.axis('off')
    return fig, ax
def otwor(ax, x, y, d, opis=None, kol='crimson', dx=6, ha='left'):
    ax.add_patch(Circle((x, y), d/2, fill=False, lw=0.6, color=kol))
    r = max(d/2 + 2.5, 4)
    ax.plot([x-r, x+r], [y, y], color='k', lw=0.25); ax.plot([x, x], [y-r, y+r], color='k', lw=0.25)
    ax.add_patch(Circle((x, y), 0.35, color='k'))
    if opis: ax.text(x + (dx if ha == 'left' else -dx), y, opis, fontsize=6.5, va='center', ha=ha)
def linijki(ax, x0=12, y0=10):
    # kontrola skali: 100 mm poziomo i 100 mm pionowo
    ax.plot([x0, x0+100], [y0, y0], color='k', lw=0.6)
    for i in range(0, 101, 5):
        h = 3 if i % 10 == 0 else 1.6
        ax.plot([x0+i, x0+i], [y0, y0+h], color='k', lw=0.4)
        if i % 50 == 0: ax.text(x0+i, y0+4, f'{i}', fontsize=6, ha='center')
    ax.text(x0+104, y0, '← zmierz: dokładnie 100 mm', fontsize=7, va='center')
    xv = A4W - 10
    ax.plot([xv, xv], [y0+20, y0+120], color='k', lw=0.6)
    for i in range(0, 101, 5):
        h = 3 if i % 10 == 0 else 1.6
        ax.plot([xv-h, xv], [y0+20+i, y0+20+i], color='k', lw=0.4)
    ax.text(xv-4, y0+125, '100 mm', fontsize=6, ha='center')
def stopka(ax, t):
    ax.text(A4W/2, A4H-8, t, fontsize=10, ha='center', weight='bold')
    ax.text(A4W/2, A4H-13, 'Drukuj w SKALI 100 % („Rzeczywisty rozmiar”, bez „Dopasuj do strony”). Przed wierceniem sprawdź linijki 100 mm.',
            fontsize=6.5, ha='center')

pdf = PdfPages('Szablon_wiercenia_Livox_Mid-360S_A4_1do1.pdf')

# ---------- strona 1: rozwinięcie pasa 80 x 4 (uchwyt_livox_blacha.py)
fig, ax = strona(); stopka(ax, 'GOLlidar · uchwyt Livox Mid-360S – pas Al 80 × 4 mm, rozwinięcie 1:1')
SZER, GR, R_WEW = 80.0, 4.0, 4.0
KAT_G = 55.0
LUK = math.radians(KAT_G) * (R_WEW + 0.4*GR)
y_g0 = 170.0; y_g1 = y_g0 + LUK; DL = y_g1 + 85.0; y_cz = y_g1 + 43.0
x0 = 55.0; y0 = 22.0            # lewy dolny róg pasa na kartce
cx = x0 + SZER/2
ax.add_patch(Rectangle((x0, y0), SZER, DL, fill=False, lw=0.9))
ax.add_patch(Rectangle((x0, y0+y_g0), SZER, LUK, color='green', alpha=.18, lw=0))
ax.plot([x0, x0+SZER], [y0+(y_g0+y_g1)/2]*2, color='green', ls='--', lw=0.6)
ax.plot([x0, x0+SZER], [y0+110]*2, color='steelblue', ls=':', lw=0.8)
for sx in (-1, 1):
    for yy in (12, 88):
        otwor(ax, cx + sx*24, y0+yy, 6.5)
    for sy in (-1, 1):
        otwor(ax, cx + sx*18, y0 + y_cz + sy*24, 3.4)
ax.add_patch(Rectangle((cx-32.5, y0+y_cz-32.5), 65, 65, fill=False, ls='--', lw=0.5, color='gray'))
ax.plot([cx, cx], [y0-4, y0+DL+4], color='gray', lw=0.3, ls='-.')
t = dict(fontsize=6.8, va='center')
X = x0 + SZER + 4
ax.text(X, y0+12, '2 × Ø6,5 (M6), rozstaw 48, 12 mm od dołu', **t)
ax.text(X, y0+88, '2 × Ø6,5 (M6), 88 mm od dołu (76 nad dolnymi)', **t)
ax.text(X, y0+110, 'górna krawędź skrzyni Yato (110)', color='steelblue', **t)
ax.text(X, y0+(y_g0+y_g1)/2, f'GIĘCIE {KAT_G:.0f}° w stronę pleców\nod {y_g0:.0f} do {y_g1:.1f} mm, R wewn. 4', color='darkgreen', **t)
ax.text(X, y0+y_cz-24, f'2 × Ø3,4 (M3), {y_cz-24:.1f} mm od dołu', **t)
ax.text(X, y0+y_cz, f'środek czujnika {y_cz:.1f} mm\nrozstaw M3: 36 w poprzek × 48 wzdłuż\nzłącze M12 czujnika w dół pasa', **t)
ax.text(X, y0+y_cz+24, f'2 × Ø3,4 (M3), {y_cz+24:.1f} mm od dołu', **t)
for yy, o in ((0, '0'), (12, '12'), (88, '88'), (110, '110'), (y_g0, f'{y_g0:.0f}'), (y_cz-24, f'{y_cz-24:.1f}'), (y_cz+24, f'{y_cz+24:.1f}'), (DL, f'{DL:.1f}')):
    ax.plot([x0-2, x0-7], [y0+yy]*2, color='k', lw=0.4); ax.text(x0-9, y0+yy, o, ha='right', **t)
ax.text(cx, y0-5, f'szerokość 80 · długość {DL:.1f} · oś pasa (kreska-kropka)', fontsize=6.5, ha='center')
ax.text(8, y0+DL-30, 'Kolejność:\n1. przykleić szablon,\n   punktak w krzyżyki\n2. wiercić Ø3 pilotem,\n   potem Ø3,4 / Ø6,5\n3. dopiero potem giąć\n   (linia przerywana\n   = środek łuku)', fontsize=6.3, va='top')
ax.text(8, y0+40, 'Blacha 3 mm zamiast 4:\notwory nad gięciem\nwychodzą ok. 0,4 mm\nbliżej – bez znaczenia.', fontsize=6.3, va='top')
linijki(ax, 12, 8)
pdf.savefig(fig); plt.close(fig)

# ---------- strona 2: sam wzór otworów czujnika (na dowolną płytkę)
fig, ax = strona(); stopka(ax, 'GOLlidar · Livox Mid-360S – wzór otworów spodu czujnika 1:1')
cx, cy = 105.0, 175.0
ax.add_patch(Rectangle((cx-32.5, cy-32.5), 65, 65, fill=False, lw=0.9))
ax.add_patch(Rectangle((cx-42.5, cy-42.5), 85, 85, fill=False, lw=0.5, ls=':', color='gray'))
ax.text(cx-42, cy+44, 'min. 10 mm wolnego miejsca wokół (kropki)', fontsize=6.2, color='gray')
ax.add_patch(Rectangle((cx+32.5, cy-6), 6, 12, fill=False, lw=0.6, color='royalblue'))
ax.text(cx+40, cy, 'złącze M12\n(do 71 mm\nod lewej krawędzi)', fontsize=6.5, va='center', color='royalblue')
for sx in (-1, 1):
    for sy in (-1, 1):
        otwor(ax, cx+sx*24, cy+sy*18, 3.4)
ax.plot([cx-45, cx+45], [cy, cy], color='gray', lw=0.3, ls='-.'); ax.plot([cx, cx], [cy-45, cy+45], color='gray', lw=0.3, ls='-.')
# otwory ustalające (opcjonalne) - na osi prostopadłej do złącza
otwor(ax, cx, cy-16, 3.0, kol='darkorange')
ax.add_patch(FancyBboxPatch((cx-1.5, cy+23-2.5), 3, 5, boxstyle='round,pad=0,rounding_size=1.5', fill=False, lw=0.6, color='darkorange'))
ax.plot([cx-4, cx+4], [cy+23]*2, color='k', lw=0.25); ax.plot([cx, cx], [cy+19, cy+27], color='k', lw=0.25)
t = dict(fontsize=7, va='top')
ax.text(18, 120, 'Czerwone: 4 × Ø3,4 przelotowe pod M3 (gwint w czujniku 5 mm głęb.)\n'
        '   rozstaw 48 mm (wzdłuż osi złącza) × 36 mm (w poprzek), symetrycznie wokół środka\n'
        '   śruby: blacha 4 mm → M3 × 8;  blacha 3 mm → M3 × 6 albo M3 × 8 (najwyżej 5 mm w czujniku)\n\n'
        'Pomarańczowe (OPCJONALNE): otwory ustalające z rysunku producenta – w czujniku Ø3,0 i fasolka 3,0,\n'
        '   głęb. 1,8 mm, na osi prostopadłej do złącza, 16 mm i 23 mm od środka (39 mm od siebie).\n'
        '   Rysunek producenta pokazuje SPÓD – strona może być w lustrzanym odbiciu: sprawdź na czujniku.\n'
        '   Nie są potrzebne, 4 śruby wystarczą. Kołek najwyżej 1,8 mm ponad płytkę.\n\n'
        'Korpus 65 × 65 mm (linia ciągła), wysokość 60 mm, środek optyczny 47 mm nad podstawą.\n'
        'Płytka: metal min. 3 mm, min. 100 cm² odsłonięte do powietrza (radiator), pole widzenia −7°…+52° wolne.\n'
        'Źródło: Livox Mid-360S User Manual v1.0 (2026.04), s. 15–16.', **t)
linijki(ax, 12, 10)
pdf.savefig(fig); plt.close(fig)
pdf.close()
