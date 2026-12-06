"""Ocena chmury 3D (niezaleznie od programu SLAM): czy kondygnacje trzymaja poziom i czy leza rowno nad soba.

    python l2_ocena_mapy.py <chmura.pcd> <trasa.csv> [--opis nazwa]

Dla kazdej kondygnacji (skupiska wysokosci trasy):
 - sufit i podloga: wysokosc w pasach 2 m wzdluz dlugiej osi budynku -> ROZSTEP (max - min) i nachylenie plaszczyzny [st.];
   plaski strop ma rozstep rzedu szumu (kilka cm), mapa "wygieta" albo przekrzywiona - dziesiatki cm;
 - wysokosc w swietle (mediana sufit - podloga w pasach);
 - kierunek scian (st., modulo 90) -> OBROT kondygnacji wzgledem najnizszej;
 - grubosc scian (mediana / p90) z l2_kontrola - podwojne sciany po powrocie w to samo miejsce podbijaja p90.
Wynik: jedna linia na kondygnacje + JSON (ocena_mapy.json obok chmury, gdy podano --zapisz)."""
import argparse, json, os, sys
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from l2_rzut import czytaj_pcd, czytaj_trase, kierunek_punktow
from l2_kontrola import sciany as grubosc_scian


def poziomy_trasy(zt, odstep=1.8):
    h, e = np.histogram(zt, bins=np.arange(zt.min() - 0.5, zt.max() + 0.75, 0.25))
    hs = np.convolve(h, np.ones(5), 'same'); lv = []
    for i in np.argsort(-hs):
        if hs[i] < max(8, 0.10 * len(zt)):
            break
        c = float(np.median(zt[np.abs(zt - (e[i] + 0.125)) < 0.75]))
        if all(abs(c - q) >= odstep for q in lv):
            lv.append(c)
    return sorted(lv)


def profil(P, s, z0, z1, min_pkt=2000):
    w, poz = [], []
    for a in np.arange(np.percentile(s, 2), np.percentile(s, 98), 2.0):
        q = (P[:, 2] > z0) & (P[:, 2] < z1) & (s >= a) & (s < a + 2)
        if q.sum() > min_pkt:
            h, e = np.histogram(P[q, 2], bins=np.arange(z0, z1, 0.02)); w.append(e[int(np.argmax(h))] + 0.01); poz.append(a + 1)
    return np.array(poz), np.array(w)


def plaszczyzna(P, zc, pas=0.25):
    Q = P[np.abs(P[:, 2] - zc) < pas]
    if len(Q) < 2000:
        return None
    Q = Q[np.random.default_rng(0).choice(len(Q), min(len(Q), 80000), replace=False)]
    m = np.ones(len(Q), bool); c0 = Q[:, :2].mean(0)
    for _ in range(5):
        A = np.c_[Q[m, :2] - c0, np.ones(m.sum())]; w = np.linalg.lstsq(A, Q[m, 2], rcond=None)[0]
        r = Q[:, 2] - (np.c_[Q[:, :2] - c0, np.ones(len(Q))] @ w); m = np.abs(r) < max(0.03, 2.5 * np.std(r[m]))
    return float(np.degrees(np.arctan(np.hypot(w[0], w[1]))))


def ocen(P, T, log=print):
    from scipy.spatial import cKDTree
    c = T[:, 1:3].mean(0); u = np.linalg.svd(T[:, 1:3] - c, full_matrices=False)[2][0]
    lv = poziomy_trasy(T[:, 3]); wyn = []
    for k, l in enumerate(lv):
        tk = T[np.abs(T[:, 3] - l) < 0.9]
        d, _ = cKDTree(tk[::max(1, len(tk) // 500), 1:3]).query(P[:, :2], distance_upper_bound=5.0)
        Pk = P[np.isfinite(d) & (P[:, 2] > l - 2.8) & (P[:, 2] < l + 2.8)]
        s = (Pk[:, :2] - c) @ u
        _, ws = profil(Pk, s, l + 0.5, l + 2.7); _, wf = profil(Pk, s, l - 2.7, l - 0.9, 500)
        r = {'kondygnacja': k, 'trasa_z': round(l, 2)}
        if len(ws) >= 2:
            zs = float(np.median(ws)); r.update(sufit=round(zs, 2), sufit_rozstep_cm=round(float(np.ptp(ws)) * 100), sufit_nachylenie_st=plaszczyzna(Pk, zs))
        if len(wf) >= 2:
            zf = float(np.median(wf)); r.update(podloga=round(zf, 2), podloga_rozstep_cm=round(float(np.ptp(wf)) * 100), podloga_nachylenie_st=plaszczyzna(Pk, zf))
        if 'sufit' in r and 'podloga' in r:
            r['wysokosc_m'] = round(r['sufit'] - r['podloga'], 2)
            W = Pk[(Pk[:, 2] > r['podloga'] + 1.0) & (Pk[:, 2] < r['podloga'] + 1.9), :2]
            if len(W) > 5000:
                W = W[np.random.default_rng(0).choice(len(W), min(len(W), 150000), replace=False)]
                r['kierunek_scian_st'] = round(float(np.degrees(kierunek_punktow(W))), 2)
            g = grubosc_scian(Pk[::max(1, len(Pk) // 600000)], r['podloga'])
            if g:
                r.update(sciany_p50_cm=g['grubosc_p50_cm'], sciany_p90_cm=g['grubosc_p90_cm'])
        r['_Pk'] = Pk
        wyn.append(r)
    # 6.12.2026: PRZESUNIECIE POZIOME kondygnacji wzgledem najnizszej (dotad tylko obrot). Sciany najnizszej (0,3 m nad
    # podloga do 0,15 m pod sufitem) kontra dolny pas wyzszej (0,15-0,8 m nad jej podloga: scianki kolankowe, szczyty,
    # sciany nosne stoja na scianach parteru); obrys zewnetrzny obu, dopasowanie 2D -> ile trzeba by przesunac / obrocic.
    try:
        from l2_walidacja import sciany_pas, zewnetrzne, icp2d
        baza = next((r for r in wyn if 'podloga' in r and 'sufit' in r), None)
        if baza is not None:
            A = zewnetrzne(sciany_pas(baza['_Pk'], baza['podloga'] + 0.3, baza['sufit'] - 0.15))
            for r in wyn:
                if r is baza or 'podloga' not in r:
                    continue
                B = zewnetrzne(sciany_pas(r['_Pk'], r['podloga'] + 0.15, r['podloga'] + 0.8))
                if len(A) < 100 or len(B) < 100:
                    continue
                R_, t_, med, udz = icp2d(B, A)
                c_ = B.mean(0); prz = (c_ @ R_.T + t_) - c_
                r.update(przesuniecie_wzgl_najnizszej_cm=round(float(np.linalg.norm(prz)) * 100, 1),
                         przesuniecie_xy_cm=[round(float(prz[0]) * 100, 1), round(float(prz[1]) * 100, 1)],
                         przesuniecie_zgodnych_proc=round(udz * 100))
    except Exception as e:
        log(f'  przesuniecie kondygnacji pominiete ({e})')
    for r in wyn:
        r.pop('_Pk', None)
    k0 = next((r.get('kierunek_scian_st') for r in wyn if 'kierunek_scian_st' in r), None)
    for r in wyn:
        if k0 is not None and 'kierunek_scian_st' in r:
            r['obrot_wzgl_najnizszej_st'] = round(((r['kierunek_scian_st'] - k0 + 45) % 90) - 45, 2)
        f = lambda x: '-' if x is None else (f'{x:.2f}' if isinstance(x, float) else str(x))
        log(f"  k{r['kondygnacja']}: sufit rozstep {r.get('sufit_rozstep_cm', '-')} cm, nach. {f(r.get('sufit_nachylenie_st'))} st. | "
            f"podloga rozstep {r.get('podloga_rozstep_cm', '-')} cm, nach. {f(r.get('podloga_nachylenie_st'))} st. | H {r.get('wysokosc_m', '-')} m | "
            f"sciany {r.get('sciany_p50_cm', '-')} / {r.get('sciany_p90_cm', '-')} cm | obrot wzgl. k0 {r.get('obrot_wzgl_najnizszej_st', '-')} st."
            + (f" | przesuniecie wzgl. k0 {r['przesuniecie_wzgl_najnizszej_cm']} cm (zgodnych {r['przesuniecie_zgodnych_proc']} %)" if 'przesuniecie_wzgl_najnizszej_cm' in r else ''))
    return wyn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('pcd'); ap.add_argument('trasa'); ap.add_argument('--opis', default=''); ap.add_argument('--zapisz', action='store_true')
    a = ap.parse_args()
    P = czytaj_pcd(a.pcd); P = P[np.isfinite(P).all(1)]
    T = czytaj_trase(a.trasa)
    if T is None:
        raise SystemExit('brak trasy')
    print(f'OCENA MAPY {a.opis}: {len(P)} pkt, trasa {np.linalg.norm(np.diff(T[:, 1:4], axis=0), axis=1).sum():.0f} m')
    w = ocen(P, T)
    if a.zapisz:
        json.dump(w, open(os.path.join(os.path.dirname(os.path.abspath(a.pcd)), 'ocena_mapy.json'), 'w'), indent=1)


if __name__ == '__main__':
    main()
