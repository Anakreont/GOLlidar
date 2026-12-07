#!/usr/bin/env python3
"""Ocena automatycznego podzialu na pomieszczenia wzgledem recznych poprawek (pomieszczenia_poprawione.json).

    python l2/l2_pom_ocena.py <sesja> [<sesja> ...] --warianty "baza:L2_POM_NADPROZE=0" "nadp:L2_POM_NADPROZE=1"
          [--cel ~/l2_test/pom]

Dla kazdej sesji i wariantu: l2_rzut.py na chmurze z <sesja>/_wynik/l2/petle do OSOBNEGO katalogu (oryginal nietkniety),
potem porownanie pomieszczen z plan.json z recznymi (dopasowanie 1:1 po IoU, IoU wazone powierzchnia, ile >= 0,8).
Wzorzec: <sesja>/_wynik/l2/petle/pomieszczenia_poprawione.json, kondygnacje z --pomin-wzorzec pomijane w IoU.
"""
import argparse, json, os, shutil, subprocess, sys, time

import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))


def raster(obrys, o, kom, sh):
    from matplotlib.path import Path
    ii, jj = np.mgrid[0:sh[0], 0:sh[1]]
    C = (np.c_[ii.ravel(), jj.ravel()] + 0.5) * kom + o
    return Path(np.asarray(obrys, float)).contains_points(C).reshape(sh)


def porownaj(auto, wzor, kom=0.05):
    from scipy.optimize import linear_sum_assignment
    A = [p for p in auto if p.get('obrys')]; W = [p for p in wzor if p.get('obrys')]
    if not A or not W:
        return None
    pts = np.vstack([np.asarray(p['obrys'], float) for p in A + W])
    o = pts.min(0) - 0.2; sh = tuple(((pts.max(0) + 0.2 - o) / kom).astype(int) + 1)
    MA = [raster(p['obrys'], o, kom, sh) for p in A]; MW = [raster(p['obrys'], o, kom, sh) for p in W]
    I = np.zeros((len(W), len(A)))
    for i, w in enumerate(MW):
        for j, a in enumerate(MA):
            u = (w | a).sum()
            I[i, j] = (w & a).sum() / u if u else 0
    r, c = linear_sum_assignment(-I)
    pw = np.array([m.sum() for m in MW], float)
    iou = np.zeros(len(W)); iou[r] = I[r, c]
    return {'iou_waz': round(float((iou * pw).sum() / pw.sum()), 3), 'ok08': int((iou >= 0.8).sum()), 'wzor': len(W), 'auto': len(A),
            'pary': [(round(float(pw[i] * kom * kom), 1), round(float(iou[i]), 2)) for i in np.argsort(-pw)]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('sesje', nargs='+'); ap.add_argument('--warianty', nargs='+', default=['baza:L2_POM_NADPROZE=0', 'nadp:L2_POM_NADPROZE=1'])
    ap.add_argument('--cel', default=os.path.expanduser('~/l2_test/pom'))
    ap.add_argument('--pomin-wzorzec', nargs='*', default=[], help='sesja_podciag:nr_kondygnacji (wzorzec niewiarygodny)')
    a = ap.parse_args()
    for s in a.sesje:
        s = s.rstrip('/'); naz = os.path.basename(s); wy = os.path.join(s, '_wynik', 'l2', 'petle')
        pcd = os.path.join(wy, 'chmura_gesta.pcd')
        if not os.path.isfile(pcd):
            pcd = os.path.join(wy, 'chmura.pcd')
        wz = os.path.join(wy, 'pomieszczenia_poprawione.json')
        WZ = {k['nr']: k['pomieszczenia'] for k in json.load(open(wz, encoding='utf-8'))['kondygnacje']} if os.path.isfile(wz) else {}
        print(f'=== {naz}  wzorzec: ' + (', '.join(f'k{k}: {len(v)}' for k, v in WZ.items()) or 'brak'), flush=True)
        for wr in a.warianty:
            nw, env_ = wr.split(':', 1)
            env = dict(os.environ)
            for kv in env_.split(','):
                if '=' in kv:
                    k_, v_ = kv.split('=', 1); env[k_] = v_
            cel = os.path.join(a.cel, naz, nw); shutil.rmtree(cel, ignore_errors=True); os.makedirs(cel)
            for f in ('kondygnacje_reczne.json',):
                if os.path.isfile(os.path.join(wy, f)):
                    shutil.copy(os.path.join(wy, f), cel)
            cmd = [sys.executable, os.path.join(TU, 'l2_rzut.py'), pcd, cel]
            if os.path.isfile(os.path.join(wy, 'trasa.csv')):
                cmd += ['--trasa', os.path.join(wy, 'trasa.csv')]
            if os.path.isfile(os.path.join(s, 'znaczniki.txt')):
                cmd += ['--znaczniki', os.path.join(s, 'znaczniki.txt')]
            t0 = time.time()
            with open(os.path.join(cel, 'rzut.log'), 'w') as f:
                r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT, env=env)
            log = open(os.path.join(cel, 'rzut.log'), encoding='utf-8', errors='replace').read().splitlines()
            print(f'--- {nw} ({env_}) kod {r.returncode}, {time.time() - t0:.0f} s')
            for l in log:
                if 'domkniecia:' in l or 'pomieszczenia z linii' in l or 'Traceback' in l or 'Error' in l:
                    print('   ', l)
            pj = os.path.join(cel, 'plan.json')
            if not os.path.isfile(pj):
                print('    brak plan.json'); print('\n'.join(log[-15:])); continue
            PL = json.load(open(pj, encoding='utf-8'))
            for k in PL['kondygnacje']:
                P = k.get('pomieszczenia', [])
                pw = sorted([round(p.get('pow_m2', 0), 1) for p in P], reverse=True)
                linia = f"    k{k['nr']}: {len(P)} pom., {sum(pw):.1f} m2  {pw}"
                if k['nr'] in WZ and f"{naz[:15]}:{k['nr']}" not in a.pomin_wzorzec and not any(x.split(':')[0] in naz and x.split(':')[1] == str(k['nr']) for x in a.pomin_wzorzec):
                    c = porownaj(P, WZ[k['nr']])
                    if c:
                        linia += f"\n        IoU waz. {c['iou_waz']}, >=0,8: {c['ok08']}/{c['wzor']}, pary (m2, IoU): {c['pary']}"
                print(linia, flush=True)


if __name__ == '__main__':
    main()
