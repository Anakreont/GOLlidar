#!/usr/bin/env python3
"""Reczne wycinanie zbednych punktow chmury (odbicia za oknami, lustra, ludzie, smieci) - 4.12.2026, prosba Piotra.

Obszar = wielokat narysowany na Planie (uklad planu, jedna kondygnacja) -> zapisany w ukladzie SUROWEJ chmury
(Point-LIO, przed obrotem rzutu i wyrownaniem kondygnacji), z zakresem wysokosci tej kondygnacji. Dzieki temu obszar
zostaje we wlasciwym miejscu po ponownym rzucie / obrocie. Wycinane sa wszystkie punkty w tym slupie.

Oryginaly chmur zostaja obok (<nazwa>.oryg.pcd) - wyciecie zawsze liczone od oryginalu, "cofnij" przywraca je.

    python l2_wytnij.py <wynik> dodaj --k NR --pts "x,y;x,y;x,y"     # wielokat w ukladzie planu kondygnacji NR
    python l2_wytnij.py <wynik> dodaj --obs "NR:x,y;x,y;x,y|NR:x,y;..."  # kilka obszarow naraz (jedno przeliczenie)
    python l2_wytnij.py <wynik> cofnij                               # usun wszystkie obszary, przywroc chmury
    python l2_wytnij.py <wynik> zastosuj                             # przelicz chmury z oryginalow wg wyciete.json
    python l2_wytnij.py <wynik> plan                                  # obszary w ukladzie planu (JSON) - dla przegladarki
    python l2_wytnij.py <wynik> przytnij --wl 1|0                      # automatyczne przyciecie do obrysu budynku wl./wyl.

Automatyczne przyciecie (4.12.2026, domyslnie wlaczone; L2_PRZYTNIJ=0 albo przytnij --wl 0 wylacza): punkty poza
obrysem budynku (pomieszczenia + pas wokol trasy + sciany, l2_ciecia.obrys_budynku) i pod podloga / nad dachem -
odbicia i widok przez okna. Obejscie budynku z zewnatrz zostawia elewacje (trasa jest w obrysie).
Po zmianie przegladarka przelicza rzut (l2_rzut.py) i podglad 3D.
"""
import argparse, json, os, shutil, sys

import numpy as np

PLIKI = ('chmura.pcd', 'chmura_gesta.pcd', 'chmura_pelna.pcd')
POCHODNE = ('chmura_xyz.npy', 'pom_dane.npz', 'chmura.las', 'chmura_budynek.las', 'chmura.ply', 'chmura3d.dxf',
            'model3d.obj', 'model3d.stl', 'model3d.dxf')


def plan(wy):
    PL = json.load(open(os.path.join(wy, 'plan.json'), encoding='utf-8'))
    if 'obrot' not in PL:
        try:
            PL['obrot'] = float(json.load(open(os.path.join(wy, 'kondygnacje_reczne.json'))).get('obrot') or 0)
        except (OSError, ValueError):
            pass
    try:
        z = json.load(open(os.path.join(wy, 'przyciecie.json'))).get('zapas_cm')
        if z:
            PL['_zapas_cm'] = float(z)
    except (OSError, ValueError, TypeError):
        pass
    return PL


def _rot(d):
    c, s = np.cos(np.radians(d)), np.sin(np.radians(d))
    return np.array([[c, -s], [s, c]])


def do_surowej(PL, i, xy):
    """Punkty w ukladzie planu kondygnacji i -> uklad surowej chmury (odwrotnosc l2_ciecia.uklad_planu)."""
    P = np.asarray(xy, float).copy(); k = PL['kondygnacje'][i]
    if k.get('wyr'):
        d, c0 = k['wyr']; c0 = np.asarray(c0, float)
        P = (P - c0) @ _rot(d) + c0
    ob = float(PL.get('obrot') or 0.0)
    if ob:
        P = P @ _rot(ob)
    return P


def do_planu(PL, i, xy):
    P = np.asarray(xy, float).copy(); k = PL['kondygnacje'][i]
    ob = float(PL.get('obrot') or 0.0)
    if ob:
        P = P @ _rot(ob).T
    if k.get('wyr'):
        d, c0 = k['wyr']; c0 = np.asarray(c0, float)
        P = (P - c0) @ _rot(d).T + c0
    return P


def zakres_z(PL, i):
    KD = PL['kondygnacje']
    return KD[i]['podl'] - 0.15, (KD[i + 1]['podl'] - 0.05 if i + 1 < len(KD) else 1e9)


def w_wielokacie(W, x, y):
    c = np.zeros(len(x), bool); j = len(W) - 1
    for i in range(len(W)):
        xi, yi = W[i]; xj, yj = W[j]
        if yi != yj:
            m = ((yi > y) != (yj > y)) & (x < (xj - xi) * (y - yi) / (yj - yi) + xi)
            c ^= m
        j = i
    return c


def czytaj(plik):
    """PCD binarny -> (naglowek bez POINTS/WIDTH, tablica strukturalna)."""
    with open(plik, 'rb') as f:
        linie, nag = [], {}
        while True:
            l = f.readline()
            if not l:
                raise SystemExit(f'{plik}: brak DATA')
            linie.append(l)
            s = l.decode('ascii', 'replace').strip()
            if s and not s.startswith('#'):
                k, *v = s.split(); nag[k.upper()] = v
                if k.upper() == 'DATA':
                    break
        if nag['DATA'][0] != 'binary':
            raise SystemExit(f'{plik}: tylko PCD binary')
        pola = nag['FIELDS']; roz = list(map(int, nag['SIZE'])); typ = nag['TYPE']
        ile = list(map(int, nag.get('COUNT', ['1'] * len(pola)))); n = int(nag['POINTS'][0])
        mapa = {('F', 4): 'f4', ('F', 8): 'f8', ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4', ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4'}
        dt = np.dtype([(p if p != '_' else f'_{i}', mapa[(t, s)], (c,) if c > 1 else ()) for i, (p, t, s, c) in enumerate(zip(pola, typ, roz, ile))])
        A = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
    return linie, A


def zapisz(plik, linie, A):
    tmp = plik + '.tmp'
    with open(tmp, 'wb') as f:
        for l in linie:
            s = l.decode('ascii', 'replace').strip().split()
            if s and s[0].upper() == 'WIDTH':
                l = f'WIDTH {len(A)}\n'.encode()
            elif s and s[0].upper() == 'POINTS':
                l = f'POINTS {len(A)}\n'.encode()
            elif s and s[0].upper() == 'HEIGHT':
                l = b'HEIGHT 1\n'
            f.write(l)
        f.write(np.ascontiguousarray(A).tobytes())
    os.replace(tmp, plik)


def obszary(wy):
    try:
        return json.load(open(os.path.join(wy, 'wyciete.json'), encoding='utf-8'))
    except (OSError, ValueError):
        return []


def przyciecie_wl(wy):
    try:
        return bool(json.load(open(os.path.join(wy, 'przyciecie.json'))).get('wl', True))
    except (OSError, ValueError):
        return os.environ.get('L2_PRZYTNIJ', '1') != '0'


def zastosuj(wy):
    O = obszary(wy); wynik = {}
    PL = None
    if przyciecie_wl(wy) and os.path.exists(os.path.join(wy, 'plan.json')):
        PL = plan(wy)
        if any(k_.get('teren') for k_ in PL.get('kondygnacje', [])):       # 18.12.2026: teren - nie ma obrysu budynku do przyciecia
            # 19.12.2026: za to odbicia w szybach - punkty poza domem widziane wylacznie z wnetrza (l2_szyby.py); L2_SZYBY=0 wylacza
            wynik['teren'] = 'bez przyciecia do budynku'
            if os.environ.get('L2_SZYBY', '1') != '0':
                try:
                    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                    import l2_szyby as SZ
                    ob_ = SZ.obrysy_domow(PL); kom_ = SZ.komorki(wy, ob_, log=lambda *_: None)
                    if kom_ is not None:
                        O = O + [{'_szyby': (kom_, ob_)}]
                except Exception as e_:
                    wynik['szyby'] = f'blad: {e_}'
            PL = None
    if PL is not None:
        O = O + [{'_budynek': True}]
    for nazwa in PLIKI:
        p = os.path.join(wy, nazwa); po = p[:-4] + '.oryg.pcd'
        if not os.path.exists(po):
            if not os.path.exists(p):
                continue
            if not O:
                continue
            shutil.copy2(p, po)
        if not O:                                           # cofniecie: oryginal wraca
            os.replace(po, p); wynik[nazwa] = 'przywrocona'; continue
        linie, A = czytaj(po)
        x, y, z = (A[c].astype(float) for c in 'xyz')
        out = np.zeros(len(A), bool)
        for o in O:
            if o.get('_szyby'):
                m_ = SZ.maska(np.c_[x, y, z], *o['_szyby'])
                if m_.mean() < 0.05:                            # zabezpieczenie: odbic nie moze byc duzo
                    wynik[nazwa + ' szyby'] = int((m_ & ~out).sum()); out |= m_
                else:
                    wynik[nazwa + ' szyby'] = f'pominiete: {100 * m_.mean():.1f} %'
                continue
            if o.get('_budynek'):
                sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                from l2_ciecia import uklad_planu, maska_budynku
                w = maska_budynku(uklad_planu(np.c_[x, y, z], PL), PL, log=lambda *_: None)
                if w is not None and w.mean() > 0.5:            # zabezpieczenie: obrys nie moze zabrac wiekszosci chmury
                    wynik[nazwa + ' poza budynkiem'] = int((~w & ~out).sum()); out |= ~w
                if os.environ.get('L2_PRZYTNIJ_LUSTRA', '0') == '1':
                    try:
                        from l2_ciecia import za_sciana
                        m_ = za_sciana(uklad_planu(np.c_[x, y, z], PL), PL, wy, log=lambda *_: None)
                        if m_ is not None and m_.mean() < 0.02:     # zabezpieczenie: odbic nie moze byc duzo
                            wynik[nazwa + ' za sciana'] = int((m_ & ~out).sum()); out |= m_
                    except Exception as e_:
                        wynik[nazwa + ' za sciana'] = f'blad: {e_}'
                continue
            W = np.asarray(o['pts'], float); mn, mx = W.min(0), W.max(0)
            b = (x >= mn[0]) & (x <= mx[0]) & (y >= mn[1]) & (y <= mx[1]) & (z > o['z0']) & (z < o['z1'])
            if b.any():
                ib = np.flatnonzero(b); out[ib[w_wielokacie(W, x[ib], y[ib])]] = True
        zapisz(p, linie, A[~out]); wynik[nazwa] = int(out.sum()); wynik[nazwa + ' %'] = round(100.0 * out.sum() / max(1, len(A)), 2)
    for n in POCHODNE:
        try:
            os.remove(os.path.join(wy, n))
        except OSError:
            pass
    return wynik


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('wynik'); ap.add_argument('op', choices=('dodaj', 'cofnij', 'zastosuj', 'plan', 'przytnij'))
    ap.add_argument('--wl', type=int, default=1); ap.add_argument('--zapas', type=int, default=0, help='zapas poza obrysem pomieszczen [cm]')
    ap.add_argument('--k', type=int, help='numer kondygnacji (nr z plan.json)'); ap.add_argument('--pts')
    ap.add_argument('--obs', help='kilka obszarow: NR:x,y;x,y;x,y|NR:...')
    a = ap.parse_args(); wy = a.wynik
    if a.op == 'plan':
        PL = plan(wy); nr = {k['nr']: i for i, k in enumerate(PL['kondygnacje'])}; out = []
        for o in obszary(wy):
            i = nr.get(o.get('k'))
            if i is not None:
                out.append({'k': o['k'], 'pts': np.round(do_planu(PL, i, o['pts']), 3).tolist()})
        print(json.dumps(out)); return
    if a.op == 'dodaj':
        PL = plan(wy); nr = [k['nr'] for k in PL['kondygnacje']]
        lista = [(a.k, a.pts)] if a.pts else []
        for o in (a.obs or '').split('|'):
            if ':' in o:
                kk, pp = o.split(':', 1); lista.append((int(kk), pp))
        O = obszary(wy)
        for kk, pp in lista:
            if kk not in nr:
                sys.exit(f'nie ma kondygnacji {kk}')
            i = nr.index(kk)
            pts = [[float(v) for v in p.split(',')] for p in pp.split(';') if p]
            if len(pts) < 3:
                sys.exit('obszar: co najmniej 3 punkty')
            z0, z1 = zakres_z(PL, i)
            O.append({'k': kk, 'pts': np.round(do_surowej(PL, i, pts), 4).tolist(), 'z0': z0, 'z1': z1})
        json.dump(O, open(os.path.join(wy, 'wyciete.json'), 'w', encoding='utf-8'))
    elif a.op == 'przytnij':
        u = {}
        try:
            u = json.load(open(os.path.join(wy, 'przyciecie.json')))
        except (OSError, ValueError):
            pass
        u['wl'] = bool(a.wl)
        if a.zapas:
            u['zapas_cm'] = int(min(150, max(5, a.zapas)))
        json.dump(u, open(os.path.join(wy, 'przyciecie.json'), 'w'))
    elif a.op == 'cofnij':
        try:
            os.remove(os.path.join(wy, 'wyciete.json'))
        except OSError:
            pass
    print(json.dumps({'ok': True, 'obszarow': len(obszary(wy)), 'wyciete_punkty': zastosuj(wy)}))


if __name__ == '__main__':
    main()
