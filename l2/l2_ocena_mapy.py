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


def plaskosc(P, T, l, kom=2.0):
    """6.12.2026: plaskosc podlogi i sufitu liczona POD TRASA: w kratkach `kom` x `kom`, przez ktore przechodzi trasa
    kondygnacji, najczestsza wysokosc podlogi 0,9-2,6 m ponizej lokalnej wysokosci trasy i sufitu 0,3-2,2 m powyzej.
    Dawna miara (pasy 2 m przez caly budynek, staly zakres wysokosci) mieszala sufit parteru z podloga poddasza
    (test 3: "rozstep 32 cm" przy rownej mapie). Zwraca {'podloga': {...}, 'sufit': {...}} - rozstep, p10-p90, odch. std [cm]."""
    m = np.abs(T[:, 3] - l) < 0.9
    if m.sum() < 20:
        return {}
    Tk = T[m]; ij = np.floor(Tk[:, 1:3] / kom).astype(np.int64)
    kl, inv = np.unique(ij, axis=0, return_inverse=True); inv = np.asarray(inv).ravel()
    x0, y0 = kl.min(0) * kom; x1, y1 = (kl.max(0) + 1) * kom
    Q = P[(P[:, 0] >= x0) & (P[:, 0] < x1) & (P[:, 1] >= y0) & (P[:, 1] < y1) & (P[:, 2] > l - 3.6) & (P[:, 2] < l + 3.2)]
    qi = np.floor(Q[:, :2] / kom).astype(np.int64)
    klucz = lambda a: a[:, 0] * 100003 + a[:, 1]
    o = np.argsort(klucz(qi), kind='stable'); Q = Q[o]; kq = klucz(qi)[o]
    wyn = {'podloga': [], 'sufit': []}
    # typowa wysokosc czujnika nad podloga na tej kondygnacji (z calosci) - potem w kazdej kratce podloga szukana tylko
    # w pasie +-25 cm wokol niej: pod podloga poddasza lezy sufit parteru (strop ok. 30 cm), ktory inaczej bywal brany za podloge
    zsr = float(np.median(Tk[:, 3]))
    hh, ee = np.histogram(zsr - Q[(Q[:, 2] < zsr - 0.9) & (Q[:, 2] > zsr - 2.6), 2], bins=np.arange(0.9, 2.6, 0.02))
    h0 = float(ee[int(np.argmax(np.convolve(hh, np.ones(3), 'same')))] + 0.01) if hh.sum() > 5000 else None
    for c in range(len(kl)):
        if (inv == c).sum() < 5:
            continue
        zs = float(np.median(Tk[inv == c, 3])); kk = kl[c, 0] * 100003 + kl[c, 1]
        a, b = np.searchsorted(kq, [kk, kk + 1]); z = Q[a:b, 2]
        zf = (zs - h0 - 0.25, zs - h0 + 0.25) if h0 else (zs - 2.6, zs - 0.9)
        for nazwa, z0, z1 in (('podloga', zf[0], zf[1]), ('sufit', zs + 0.3, zs + 2.2)):
            v = z[(z > z0) & (z < z1)]
            if len(v) > 3000:
                h, e = np.histogram(v, bins=np.arange(z0, z1, 0.02)); wyn[nazwa].append(e[int(np.argmax(h))] + 0.01)
    out = {}
    for nazwa, v in wyn.items():
        if len(v) >= 3:
            v = np.array(v)
            out[nazwa] = {'kratek': int(len(v)), 'rozstep_cm': round(float(np.ptp(v)) * 100), 'p10_p90_cm': round(float(np.percentile(v, 90) - np.percentile(v, 10)) * 100),
                          'std_cm': round(float(np.std(v)) * 100, 1), 'mediana_m': round(float(np.median(v)), 2)}
    return out


def lica(P, z0, z1, pion=True, ile=3000, r=0.30, seed=0):
    """6.12.2026: OSTROSC POJEDYNCZEGO LICA. Dawna "grubosc scian" (MAD w kuli 30 cm) liczy razem oba lica cienkiej scianki
    i rozjazd przejsc, wiec w srodku budynku wychodzila ok. 4 cm niezaleznie od jakosci. Tu w kazdej plaskiej probce
    (pionowej - sciany, albo poziomej - sufit / podloga) histogram odleglosci wzdluz normalnej (5 mm), glowny pik:
    sigma = szerokosc polowkowa / 2,355 [mm] oraz udzial punktow probki lezacych dalej niz 2,5 cm od piku (drugie lico,
    podwojna powierzchnia z rozjechanych przejsc). Zwraca mediany / p90 albo None."""
    from scipy.spatial import cKDTree
    Q = P[(P[:, 2] > z0) & (P[:, 2] < z1)]
    if len(Q) < 5000:
        return None
    tr = cKDTree(Q); rng = np.random.default_rng(seed); sig, poza = [], []
    for i in rng.choice(len(Q), min(ile, len(Q)), replace=False):
        nb = tr.query_ball_point(Q[i], r)
        if len(nb) < 150:
            continue
        X = Q[nb] - Q[nb].mean(0); w, V = np.linalg.eigh(X.T @ X / len(nb)); n = V[:, 0]
        if (abs(n[2]) > 0.15) == pion or (not pion and abs(n[2]) < 0.95) or w[1] < 4 * w[0]:
            continue
        d = X @ n
        h, e = np.histogram(d, bins=np.arange(-0.15, 0.1501, 0.005)); hs = np.convolve(h, [0.25, 0.5, 0.25], 'same')
        j = int(np.argmax(hs)); pol = hs[j] / 2
        a = j
        while a > 0 and hs[a - 1] > pol:
            a -= 1
        b = j
        while b < len(hs) - 1 and hs[b + 1] > pol:
            b += 1
        # granice polowkowe z interpolacja liniowa
        la = (hs[a] - pol) / max(hs[a] - hs[a - 1], 1e-9) if a > 0 else 0.5
        lb = (hs[b] - pol) / max(hs[b] - hs[b + 1], 1e-9) if b < len(hs) - 1 else 0.5
        fwhm = (b - a + min(la, 1.0) + min(lb, 1.0)) * 0.005
        c = e[j] + 0.0025
        sig.append(fwhm / 2.355 * 1000); poza.append(float(np.mean(np.abs(d - c) > 0.025)))
    if len(sig) < 40:
        return None
    return {'probek': len(sig), 'sigma_mm': round(float(np.median(sig)), 1), 'sigma_p90_mm': round(float(np.percentile(sig, 90)), 1),
            'poza_licem_proc': round(float(np.median(poza)) * 100, 1), 'poza_licem_p90_proc': round(float(np.percentile(poza, 90)) * 100, 1)}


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
        try:
            Pl = Pk[::max(1, len(Pk) // 2500000)]
            if 'podloga' in r:
                r['lica_scian'] = lica(Pl, r['podloga'] + 0.5, r['podloga'] + 2.0, pion=True)
            r['lica_poziome'] = lica(Pl, l - 2.6, l + 2.6, pion=False)
        except Exception as e:
            log(f'  ostrosc lic pominieta ({e})')
        try:
            r['plaskosc'] = plaskosc(P, T, l)
        except Exception as e:
            log(f'  plaskosc pominieta ({e})')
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
                if udz < 0.8:                             # za malo zgodnych punktow obrysu - wynik bez wartosci (test 3: 54-241 cm przy 7-13 %, 44 cm przy 58 % - a na przekrojach pietra leza na sobie)
                    r['przesuniecie_niewiarygodne_zgodnych_proc'] = round(udz * 100); continue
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
        for n_, k_ in (('sciany', 'lica_scian'), ('sufit / podloga', 'lica_poziome')):
            if r.get(k_):
                log(f"      ostrosc lica - {n_}: sigma {r[k_]['sigma_mm']} mm (p90 {r[k_]['sigma_p90_mm']}), punktow poza licem {r[k_]['poza_licem_proc']} % (p90 {r[k_]['poza_licem_p90_proc']} %)")
        pk = r.get('plaskosc') or {}
        if pk:
            log('      pod trasa (kratki 2 m): ' + '; '.join(f"{n_} p10-p90 {v_['p10_p90_cm']} cm, rozstep {v_['rozstep_cm']} cm, std {v_['std_cm']} cm ({v_['kratek']} kratek)" for n_, v_ in pk.items()))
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
