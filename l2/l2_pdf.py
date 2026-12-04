#!/usr/bin/env python3
"""PDF z mapy (4.12.2026, Piotr: "zrob oraz generowanie pdf"): rzut kazdej kondygnacji z liniami przekrojow + przekroje
pionowe przez GESTA chmure (jak przekroje ze skanera stacjonarnego - plaster punktow ogladany na wprost).

A3 poziomo, skala ze szeregu 1:20 ... 1:500 dobrana tak, zeby rysunek zmiescil sie na arkuszu; drukowac w skali 100 %.
Przekroje z przekroje.json (narzedzie Przekroj na Planie); gdy ich nie ma - podluzny i poprzeczny przez srodek budynku.

    python l2_pdf.py <wynik> [--tytul "Budynek > kondygnacja"] [--grub 0.10] [--wyjscie mapa.pdf]
"""
import argparse, math, os, sys, time

import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, TU); sys.path.insert(0, os.path.join(TU, '..', 'mapa'))

A3 = (420.0, 297.0)                     # mm, poziomo
MARG = 12.0; TAB = 28.0                 # margines, wysokosc tabelki u dolu
SKALE = (20, 25, 50, 100, 200, 250, 500, 1000)
MM = 1 / 25.4


PALETA = np.array([[.19, .07, .46], [.11, .47, .93], [.1, .8, .75], [.55, .9, .25], [.98, .75, .15], [.9, .2, .1]])   # jak w widoku 3D (l3Paleta)


def kolory_wys(z, z0=None, z1=None):
    """Kolor wg wysokosci - ta sama paleta co w widoku 3D; zakres 1-99 percentyl."""
    z = np.asarray(z, float)
    if not len(z):
        return np.zeros((0, 3)), 0.0, 1.0
    z0 = np.percentile(z, 1) if z0 is None else z0; z1 = np.percentile(z, 99) if z1 is None else z1
    t = np.clip((z - z0) / max(1e-6, z1 - z0), 0, 1) * (len(PALETA) - 1)
    i = np.minimum(len(PALETA) - 2, np.floor(t).astype(int)); f = (t - i)[:, None]
    return PALETA[i] * (1 - f) + PALETA[i + 1] * f, z0, z1


def legenda(fig, ax, z0, z1, x_mm=None):
    """Pasek kolorow wysokosci obok rysunku."""
    import matplotlib as mpl
    from matplotlib.colors import LinearSegmentedColormap
    cm = LinearSegmentedColormap.from_list('l3', PALETA)
    b = ax.get_position()
    cax = fig.add_axes([min(0.97, b.x1 + 0.01), b.y0, 0.008, b.height])
    cb = fig.colorbar(mpl.cm.ScalarMappable(norm=mpl.colors.Normalize(z0, z1), cmap=cm), cax=cax)
    cb.ax.tick_params(labelsize=6); cb.set_label('wysokość [m] (±0,00 = podłoga)', fontsize=6)


def skala_dla(szer_m, wys_m, pole=(A3[0] - 2 * MARG, A3[1] - 2 * MARG - TAB)):
    for s in SKALE:
        if szer_m * 1000 / s <= pole[0] and wys_m * 1000 / s <= pole[1]:
            return s
    return SKALE[-1]


def arkusz(plt, tytul, opis, skala, nr, ile):
    fig = plt.figure(figsize=(A3[0] * MM, A3[1] * MM))
    t = fig.add_axes([0, 0, 1, 1]); t.set_axis_off(); t.set_xlim(0, A3[0]); t.set_ylim(0, A3[1])
    t.add_patch(plt.Rectangle((MARG / 2, MARG / 2), A3[0] - MARG, A3[1] - MARG, fill=False, lw=0.8))
    y0 = MARG / 2; t.plot([MARG / 2, A3[0] - MARG / 2], [y0 + TAB - 4, y0 + TAB - 4], 'k-', lw=0.6)
    t.text(MARG, y0 + TAB - 11, tytul, fontsize=13, weight='bold')
    t.text(MARG, y0 + TAB - 18, opis, fontsize=8)
    t.text(A3[0] - MARG, y0 + TAB - 11, f'SKALA 1:{skala}', fontsize=13, weight='bold', ha='right')
    t.text(A3[0] - MARG, y0 + TAB - 18, f'arkusz {nr}/{ile} · A3 · drukowac w skali 100 % · wymiary w metrach', fontsize=8, ha='right')
    t.text(MARG, y0 + 3, 'GOLlidar · Livox Mid-360S · ' + time.strftime('%Y-%m-%d %H:%M'), fontsize=7, color='0.4')
    return fig


def osie(fig, x0, x1, y0, y1, skala):
    """Osie w mm arkusza dokladnie w skali: 1 m = 1000/skala mm."""
    w = (x1 - x0) * 1000 / skala; h = (y1 - y0) * 1000 / skala
    pw, ph = A3[0] - 2 * MARG, A3[1] - 2 * MARG - TAB
    lx = MARG + (pw - w) / 2; ly = MARG + TAB + (ph - h) / 2
    ax = fig.add_axes([lx / A3[0], ly / A3[1], w / A3[0], h / A3[1]])
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_axis_off()
    return ax


def podzialka(ax, x, y, skala):
    d = 1.0 if skala <= 50 else 2.0 if skala <= 100 else 5.0 if skala <= 250 else 10.0
    for i in range(5):
        ax.add_patch(__import__('matplotlib').patches.Rectangle((x + i * d, y), d, d * 0.12, color='k' if i % 2 == 0 else 'w', ec='k', lw=0.4))
    ax.text(x, y + d * 0.2, '0', fontsize=6); ax.text(x + 5 * d, y + d * 0.2, f'{5 * d:g} m', fontsize=6, ha='center')


def przekroje_domyslne(PL):
    KD = PL['kondygnacje']
    mn = np.min([k['min'] for k in KD], 0); mx = np.max([k['max'] for k in KD], 0); c = (mn + mx) / 2
    return [{'nazwa': 'X', 'a': [mn[0] - 0.5, c[1]], 'b': [mx[0] + 0.5, c[1]], 'kond': KD[0]['nr'], 'auto': True},
            {'nazwa': 'Y', 'a': [c[0], mx[1] + 0.5], 'b': [c[0], mn[1] - 0.5], 'kond': KD[0]['nr'], 'auto': True}]


def zrob(wy, tytul='', grub=0.10, plik=None):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.backends.backend_pdf import PdfPages
    import l2_ciecia as C
    PL = C.plan(wy)
    try:
        from l2_gbxml import z_poprawkami
        PL = z_poprawkami(PL, wy)
    except Exception as e:
        print('poprawki pomieszczen pominiete:', e)
    KD = PL['kondygnacje']
    PR = C.przekroje(wy) or przekroje_domyslne(PL)
    P = C.chmura_gesta(wy)
    plik = plik or os.path.join(wy, 'mapa.pdf')
    ile = len(KD) + len(PR); nr = 0
    with PdfPages(plik + '.tmp') as pdf:
        # ---- rzuty
        for k in KD:
            nr += 1
            sc = [np.asarray(pl, float) for pl in k.get('sciany', []) if len(pl) >= 2]
            pom = [p for p in k.get('pomieszczenia', []) if len(p.get('obrys') or []) >= 3]
            pts = np.vstack(sc + [np.asarray(p['obrys'], float) for p in pom]) if (sc or pom) else np.array([k['min'], k['max']], float)
            mn, mx = pts.min(0) - 1.5, pts.max(0) + 1.5
            s = skala_dla(*(mx - mn))
            naz = k.get('nazwa') or f"kondygnacja {k['nr']}"
            sum_ = sum(float(p.get('pow_m2') or 0) for p in pom)
            fig = arkusz(plt, f'RZUT – {naz}', tytul + f" · wysokość w świetle {k.get('wys', 0) * 100:.0f} cm · pomieszczeń {len(pom)}, razem {sum_:.2f} m²".replace('.', ','), s, nr, ile)
            ax = osie(fig, mn[0], mx[0], mn[1], mx[1], s)
            for p in pom:
                o = np.asarray(p['obrys'], float)
                ax.fill(o[:, 0], o[:, 1], color='#e8f3ec', lw=0)
                c_ = np.asarray(p.get('srodek') or o.mean(0), float)
                ax.text(c_[0], c_[1], f"{p.get('nr', '')} {p.get('nazwa') or ''}\n{float(p.get('pow_m2') or 0):.2f} m²".replace('.', ','),
                        fontsize=6 if s >= 100 else 7, ha='center', va='center')
            for pl in sc:
                ax.plot(pl[:, 0], pl[:, 1], 'k-', lw=0.9)
            for o in k.get('otwory', []):
                if 'x0' in o:
                    ax.plot([o['x0'], o['x1']], [o['y0'], o['y1']], '-', color='#0891b2' if o.get('typ') == 'okno' else '#16a34a', lw=2.2)
            for q in PR:                                           # linie przekrojow z oznaczeniem
                a, b = np.asarray(q['a'], float), np.asarray(q['b'], float)
                ax.plot([a[0], b[0]], [a[1], b[1]], '-.', color='#7c3aed', lw=0.8)
                t = (b - a) / max(1e-6, np.hypot(*(b - a))); n = np.array([-t[1], t[0]])
                for e in (a, b):
                    ax.annotate('', xy=e + n * 0.8, xytext=e, arrowprops=dict(arrowstyle='->', color='#7c3aed', lw=0.8))
                    ax.text(*(e + n * 1.1), q['nazwa'], color='#7c3aed', fontsize=9, weight='bold', ha='center', va='center')
            podzialka(ax, mn[0] + 0.3, mn[1] + 0.3, s)
            pdf.savefig(fig); plt.close(fig)
        # ---- przekroje przez gesta chmure
        for q in PR:
            nr += 1
            a, b = np.asarray(q['a'], float), np.asarray(q['b'], float); dl = float(np.hypot(*(b - a)))
            t = (b - a) / dl; n = np.array([-t[1], t[0]]); g = float(q.get('grub') or grub)
            r = P[:, :2] - a; u = r @ t; v = r @ n
            m = (np.abs(v) < g / 2) & (u > -0.05) & (u < dl + 0.05)
            k = next((kk for kk in KD if kk['nr'] == q.get('kond')), KD[0]); z0 = k['podl']
            S = np.stack([u[m], P[m, 2] - z0], 1)
            zmin = min([float(S[:, 1].min()) if len(S) else 0.0] + [kk['podl'] - z0 for kk in KD]) - 0.8
            zmax = max([float(S[:, 1].max()) if len(S) else 3.0] + [kk['suf'] - z0 for kk in KD]) + 0.8
            s = skala_dla(dl + 3.0, zmax - zmin)
            fig = arkusz(plt, f"PRZEKRÓJ {q['nazwa']}-{q['nazwa']}" + (' (automatyczny przez środek budynku)' if q.get('auto') else ''),
                         tytul + f" · długość {dl:.2f} m · plaster {g * 100:.0f} cm · {len(S)} pkt · ±0,00 = podłoga kondygnacji {k['nr']}".replace('.', ','), s, nr, ile)
            ax = osie(fig, -1.5, dl + 1.5, zmin, zmax, s)
            kol, kz0, kz1 = kolory_wys(S[:, 1])                       # 4.12 (Piotr): kolorowe jak w 3D
            ax.scatter(S[:, 0], S[:, 1], s=max(0.3, (0.025 * 1000 / s * 72 / 25.4) ** 2), c=kol, lw=0, rasterized=True)   # punkt ok. 2,5 cm w skali
            legenda(fig, ax, kz0, kz1)
            for kk in KD:
                for zz, op in ((kk['podl'] - z0, f"podłoga k{kk['nr']}"), (kk['suf'] - z0, f"sufit k{kk['nr']}")):
                    ax.plot([-0.6, dl + 0.6], [zz, zz], '--', color='#16a34a', lw=0.5)
                    ax.text(dl + 0.7, zz, f"{zz:+.2f} {op}".replace('.', ','), fontsize=6, color='#16a34a', va='center')
            ax.text(-0.6, zmax - 0.4, q['nazwa'], fontsize=12, weight='bold', color='#7c3aed')
            ax.text(dl + 0.2, zmax - 0.4, q['nazwa'], fontsize=12, weight='bold', color='#7c3aed')
            podzialka(ax, 0.0, zmin + 0.2, s)
            pdf.savefig(fig, dpi=300); plt.close(fig)
    os.replace(plik + '.tmp', plik)
    print(f'zapisano {plik}: {ile} arkuszy (rzuty {len(KD)}, przekroje {len(PR)})')
    print('PLIK', os.path.basename(plik))
    return plik


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('wynik'); ap.add_argument('--tytul', default=''); ap.add_argument('--grub', type=float, default=0.10)
    ap.add_argument('--wyjscie')
    a = ap.parse_args()
    zrob(a.wynik, a.tytul, a.grub, a.wyjscie)
