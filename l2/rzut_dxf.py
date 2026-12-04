#!/usr/bin/env python3
"""rzut.dxf na zadanie (4.12.2026, Piotr: "DXF mozna tworzyc dopiero przy pobieraniu").

Zapis DXF z ~100 tys. punktow (warstwy SCIANY_PUNKTY, CIECIE_1M) trwal 10-13 s przy KAZDYM rzucie, a rzut liczy sie
przy mapie nawet dwa razy. l2_rzut.py zapisuje wiec tylko dane rysunku (rzut_dxf.pkl), a rzut.dxf powstaje przy
pierwszej potrzebie: pobranie z przegladarki, przekroje (l2_ciecia), poprawione pomieszczenia (l2_pom_edycja) - i zostaje.
L2_DXF_OD_RAZU=1 - jak dawniej (DXF od razu w l2_rzut.py).

    python rzut_dxf.py <katalog wyniku>      # -> rzut.dxf z rzut_dxf.pkl
"""
import os, pickle, sys

import numpy as np

PKL, DXF = 'rzut_dxf.pkl', 'rzut.dxf'


def zapisz_dane(wy, dane):
    p = os.path.join(wy, PKL)
    with open(p + '.tmp', 'wb') as f:
        pickle.dump(dane, f, protocol=4)
    os.replace(p + '.tmp', p)
    try:                                       # stary DXF nie pasuje do nowego rzutu
        os.remove(os.path.join(wy, DXF))
    except OSError:
        pass


def jest(wy):
    """Czy rzut.dxf jest albo da sie go zrobic."""
    return os.path.exists(os.path.join(wy, DXF)) or os.path.exists(os.path.join(wy, PKL))


def zapewnij(wy):
    """Sciezka rzut.dxf (zrobiony z rzut_dxf.pkl, gdy go brak albo jest starszy) albo None."""
    d, p = os.path.join(wy, DXF), os.path.join(wy, PKL)
    if os.path.exists(p) and (not os.path.exists(d) or os.path.getmtime(d) < os.path.getmtime(p)):
        with open(p, 'rb') as f:
            dane = pickle.load(f)
        rysuj(dane, d + '.tmp.dxf')
        os.replace(d + '.tmp.dxf', d)
    return d if os.path.exists(d) else None


def rysuj(D, plik):
    """D = {'kond': [...], 'dxs': [...]} z l2_rzut.dane_dxf -> DXF (metry, warstwy jak dawniej)."""
    import ezdxf
    TU = os.path.dirname(os.path.abspath(__file__))
    for p_ in (TU, os.path.join(os.path.dirname(TU), 'mapa')):
        if p_ not in sys.path:
            sys.path.insert(0, p_)
    from dxf_wspolne import podzialka, warstwy
    wyniki, dxs = D['kond'], D['dxs']
    d = ezdxf.new('R2010', setup=True); d.units = ezdxf.units.M
    warstwy(d, (('SCIANY', 7), ('SCIANY_PUNKTY', 8), ('CIECIE_1M', 1), ('OKNA', 4), ('DRZWI', 3), ('PRZEJSCIA', 6), ('OTWORY_OPIS', 2), ('OPIS', 3), ('SKALA', 7),
                ('SKOS_1_40', 30), ('SKOS_2_20', 200)))
    msp = d.modelspace()
    if any(r.get('pom') for r in wyniki):
        import pomieszczenia as PM
        PM.warstwy_arch(d)
        for r, dx in zip(wyniki, dxs):
            if r.get('pom'):
                PM.rysuj_arch(msp, r['pom'], dx, None)
    nr_ot = 0
    for r, dx in zip(wyniki, dxs):
        for pl in r['sciany']:
            msp.add_lwpolyline([(float(x_ + dx), float(y)) for x_, y in pl], dxfattribs={'layer': 'SCIANY'})
        for x_, y in r['Wp2']:
            msp.add_point((float(x_ + dx), float(y)), dxfattribs={'layer': 'SCIANY_PUNKTY'})
        for x_, y in r['Bp2']:
            msp.add_point((float(x_ + dx), float(y)), dxfattribs={'layer': 'CIECIE_1M'})
        for o in r['otwory']:
            nr_ot += 1; i = nr_ot
            p0, p1 = np.array([o['x0'] + dx, o['y0']]), np.array([o['x1'] + dx, o['y1']]); nn = np.array([o['nx'], o['ny']])
            war = 'OKNA' if o['typ'] == 'okno' else 'DRZWI'
            for off in (-0.06, 0.06):                                      # dwie linie w grubosci sciany + zamkniecia
                msp.add_line(tuple(p0 + nn * off), tuple(p1 + nn * off), dxfattribs={'layer': war})
            msp.add_line(tuple(p0 - nn * 0.06), tuple(p0 + nn * 0.06), dxfattribs={'layer': war})
            msp.add_line(tuple(p1 - nn * 0.06), tuple(p1 + nn * 0.06), dxfattribs={'layer': war})
            if o['typ'] == 'drzwi':                                        # luk skrzydla (kierunek otwierania nieznany - do pokoju)
                rr = float(np.hypot(*(p1 - p0))); kat0 = np.degrees(np.arctan2(*(p1 - p0)[::-1])); kn = np.degrees(np.arctan2(nn[1], nn[0]))
                msp.add_line(tuple(p0), tuple(p0 + nn * rr), dxfattribs={'layer': war})
                a0, a1 = sorted((kat0, kn)); a1 = a1 if a1 - a0 <= 180 else a1 - 360
                msp.add_arc(tuple(p0), rr, min(a0, a1), max(a0, a1), dxfattribs={'layer': war})
            txt = (f"O{i} {o['szer'] * 100:.0f}x{o['wys'] * 100:.0f} p.{o['parapet'] * 100:.0f}" if o['typ'] == 'okno' else f"D{i} {o['szer'] * 100:.0f}x{o['wys'] * 100:.0f}")
            c_ = (p0 + p1) / 2 + nn * 0.35
            msp.add_text(txt, height=0.12, dxfattribs={'layer': 'OTWORY_OPIS'}).set_placement((float(c_[0]), float(c_[1])))
        for o in r.get('przejscia', []):                                 # otwarte przejscie (bez nadproza): linia przerywana
            msp.add_line((o['x0'] + dx, o['y0']), (o['x1'] + dx, o['y1']), dxfattribs={'layer': 'PRZEJSCIA', 'linetype': 'DASHED'})
        if r['sk']:
            for prog, war in ((1.4, 'SKOS_1_40'), (2.2, 'SKOS_2_20')):
                for c in r['sk']['kontury'][prog]:
                    msp.add_lwpolyline([(float(x_ + dx), float(y)) for x_, y in c[::2]], dxfattribs={'layer': war, 'linetype': 'DASHED'})
        m0 = r['m0']
        opis = (r.get('nazwa') or f"kondygnacja {r['nr']}") + f": wysokosc w swietle {r['wys'] * 100:.0f} cm"
        if r['sk']:
            s_ = r['sk']
            opis += (f"; pod skosami: >=220 cm {s_['pow_100']:.2f} m2, 140-220 cm {s_['pow_50']:.2f} m2 (50 %), <140 cm {s_['pow_pominieta']:.2f} m2; "
                     f"pow. wg PN-ISO 9836 {s_['pow_uzytkowa_pn_iso_9836']:.2f} m2, kubatura {s_['kubatura_m3']:.1f} m3")
        msp.add_text(opis.replace('.', ','), height=0.3, dxfattribs={'layer': 'OPIS'}).set_placement((float(m0[0] + dx), float(r['ymax'] + 0.8)))
        podzialka(msp, float(m0[0] + dx), float(m0[1]) - 1.5)
    d.saveas(plik)


if __name__ == '__main__':
    print(zapewnij(sys.argv[1]) or 'brak rzut_dxf.pkl')
