"""Walidacja map L2 jednego budynku z wielu nagran (2.12.2026, dom Piotra): czy kondygnacje leza na sobie, czy
wysokosci zgadzaja sie z dalmierzem, czy podloga/sufit sa plaskie, czy rozne nagrania tego samego domu daja ten sam
rzut i czy wymiary pomieszczen zgadzaja sie z pomiarami kontrolnymi.

    python l2_walidacja.py <katalog_skanow> <sesja_wzorzec> <sesja> [<sesja> ...] [--wynik walidacja.json]

Czyta tylko gotowe wyniki (plan.json, kontrola_l2.json, petle.json) obu wersji mapy (bez petli / z petlami).
Wzorce: wysokosci w swietle (WYS_REF), wymiary pomieszczen (POM_REF) - dalmierz i rzut CAD parteru.
"""
import argparse, json, math, os, sys
import numpy as np
from scipy.spatial import cKDTree, ConvexHull

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(TU, '..', 'mapa'))

WYS_REF = {0: 2.75, 1: 2.66}                      # parter, poddasze (plaska czesc) - dalmierz Piotra 2.12
POM_REF = {0: {'salon': (5.37, 7.97), 'wiatrolap': (2.42, 4.57), 'kotlownia': (2.55, 3.25), 'garaz': (5.72, 7.97)},
           1: {'pokoj na poddaszu': (4.28, 5.72)}}  # CAD parteru (lico wykonczone) i dalmierz


def wczytaj(wy):
    d = {}
    for n in ('plan.json', 'kontrola_l2.json', 'petle.json'):
        p = os.path.join(wy, n)
        if os.path.isfile(p):
            try:
                d[n] = json.load(open(p, encoding='utf-8'))
            except ValueError:
                pass
    return d


def rot(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def icp2d(A, B, R0=np.eye(2), t0=np.zeros(2), progi=(1.0, 0.5, 0.25, 0.12), it=15):
    """Punkt-punkt 2D A -> B z obcinaniem. Zwraca R, t, mediana reszt, udzial par."""
    tr = cKDTree(B); R, t = R0.copy(), t0.copy()
    for dmax in progi:
        for _ in range(it):
            Y = A @ R.T + t; d, j = tr.query(Y, distance_upper_bound=dmax); m = np.isfinite(d)
            if m.sum() < 20:
                return R, t, None, 0.0
            p, q = Y[m], B[j[m]]; mp, mq = p.mean(0), q.mean(0)
            U, _, Vt = np.linalg.svd((p - mp).T @ (q - mq)); Rd = (U @ Vt).T
            if np.linalg.det(Rd) < 0:
                Vt[-1] *= -1; Rd = (U @ Vt).T
            R = Rd @ R; t = Rd @ (t - mp) + mq
    Y = A @ R.T + t; d, _ = tr.query(Y)
    return R, t, float(np.median(d[d < 0.12])) if (d < 0.12).any() else None, float(np.mean(d < 0.12))


def zewnetrzne(W, pas=0.6):
    """Punkty scian lezace do `pas` od obrysu wypuklego kondygnacji (sciany zewnetrzne / szczytowe)."""
    if len(W) < 50:
        return W
    H = ConvexHull(W); E = W[H.vertices]; E2 = np.roll(E, -1, 0)
    d = np.full(len(W), np.inf)
    for a, b in zip(E, E2):
        ab = b - a; L2 = max(1e-9, ab @ ab); t = np.clip(((W - a) @ ab) / L2, 0, 1)
        d = np.minimum(d, np.linalg.norm(W - (a + t[:, None] * ab), axis=1))
    return W[d < pas]


def zgrubnie(A, B):
    """Obrot (co 2 st.) i przesuniecie (srodki) - start dla ICP miedzy nagraniami (rozne uklady startu)."""
    best = None
    tb = cKDTree(B)
    for st in range(0, 360, 2):
        R = rot(math.radians(st)); Y = A @ R.T; t = np.median(B, 0) - np.median(Y, 0)
        d, _ = tb.query((Y + t)[::max(1, len(Y) // 1500)], distance_upper_bound=0.5)
        sc = np.mean(np.minimum(d, 0.5))
        if best is None or sc < best[0]:
            best = (sc, R, t)
    return best[1], best[2]


def prostokat(obrys):
    """Wymiary prostokata otaczajacego obrys (kierunek z PCA krawedzi)."""
    P = np.asarray(obrys, float)
    if len(P) < 3:
        return None
    e = np.diff(np.vstack([P, P[:1]]), axis=0); a = np.arctan2(e[:, 1], e[:, 0]) % (np.pi / 2)
    w = np.linalg.norm(e, axis=1); kat = math.atan2(np.sum(w * np.sin(4 * a)), np.sum(w * np.cos(4 * a))) / 4
    Q = P @ rot(-kat).T
    s = np.sort(np.ptp(Q, 0))
    return float(s[0]), float(s[1])


def pomieszczenia_ref(k, nr_ref):
    wyn = {}
    pom = [p for p in k.get('pomieszczenia', []) if p.get('obrys')]
    for nazwa, (a, b) in POM_REF.get(nr_ref, {}).items():
        naj = None
        for p in pom:
            r = prostokat(p['obrys'])
            if not r:
                continue
            bl = max(abs(r[0] - a) / a, abs(r[1] - b) / b)
            if naj is None or bl < naj[0]:
                naj = (bl, r, p)
        if naj and naj[0] < 0.15:
            wyn[nazwa] = {'ref_m': [a, b], 'skan_m': [round(naj[1][0], 2), round(naj[1][1], 2)],
                          'roznica_cm': [round((naj[1][0] - a) * 100, 1), round((naj[1][1] - b) * 100, 1)], 'nr': naj[2].get('nr')}
        else:
            wyn[nazwa] = None
    return wyn


def sciany(k):
    return np.asarray(k.get('sciany_pkt') or [], float).reshape(-1, 2)


def sciany_pas(P, z0, z1, kom=0.04, min_war=3):
    """Komorki 4 cm z pionowa struktura w pasie wysokosci [z0, z1] (>= min_war zajetych warstw 10 cm) -> srodki."""
    Q = P[(P[:, 2] > z0) & (P[:, 2] < z1)]
    if len(Q) < 100:
        return np.zeros((0, 2))
    ij = np.floor(Q[:, :2] / kom).astype(np.int64); w = np.floor((Q[:, 2] - z0) / 0.10).astype(np.int64)
    u = np.unique(np.c_[ij, w], axis=0)
    c, n = np.unique(u[:, :2], axis=0, return_counts=True)
    return (c[n >= min(min_war, max(1, int((z1 - z0) / 0.1) - 1))] + 0.5) * kom


def stos_kondygnacji(wy, K):
    """Pietro na parterze z chmury 3D: sciany parteru 0,3 m nad podloga do 0,15 m pod sufitem i dolny pas pietra
    0,15-0,8 m (scianki kolankowe, szczyty, sciany nosne - stoja na scianach parteru). Obrys zewnetrzny obu ->
    ICP pietro -> parter. Wynik z wyrownaniem z rzutu (wyr) i bez niego."""
    sys.path.insert(0, TU)
    from l2_rzut import czytaj_pcd
    p = os.path.join(wy, 'chmura.pcd')
    if not os.path.isfile(p) or len(K) < 2:
        return None
    P = czytaj_pcd(p); P = P[np.isfinite(P).all(1)]
    try:
        ob = float((json.load(open(os.path.join(wy, 'kondygnacje_reczne.json'))) or {}).get('obrot') or 0)
    except (OSError, ValueError):
        ob = 0.0
    if ob:
        P[:, :2] = P[:, :2] @ rot(math.radians(ob)).T
    k0, k1 = K[0], K[1]
    A = sciany_pas(P, k0['podl'] + 0.3, k0['suf'] - 0.15)
    B = sciany_pas(P, k1['podl'] + 0.15, k1['podl'] + 0.8, min_war=3)
    wyn = {'punktow_parter': len(A), 'punktow_pietro': len(B)}
    if len(A) < 100 or len(B) < 100:
        return wyn
    E0 = zewnetrzne(A)
    for nazwa, wyr in (('bez_wyrownania', None), ('z_wyrownaniem', k1.get('wyr'))):
        Bw = B.copy()
        if wyr:
            d, c0 = wyr; c0 = np.asarray(c0)
            Bw = (Bw - c0) @ rot(math.radians(d)).T + c0
        E1 = zewnetrzne(Bw)
        d0, _ = cKDTree(E0).query(E1)
        R, t, med, udz = icp2d(E1, E0)
        c = E1.mean(0); przes = (c @ R.T + t) - c
        wyn[nazwa] = {'zgodnych_12cm_przed_proc': round(float(np.mean(d0 < 0.12)) * 100, 1),
                      'potrzebny_obrot_st': round(math.degrees(math.atan2(R[1, 0], R[0, 0])), 2),
                      'potrzebne_przesuniecie_cm': round(float(np.linalg.norm(przes)) * 100, 1),
                      'zgodnych_12cm_po_proc': round(udz * 100, 1), 'mediana_po_cm': None if med is None else round(med * 100, 2)}
    return wyn


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('katalog'); ap.add_argument('wzorzec'); ap.add_argument('sesje', nargs='+')
    ap.add_argument('--wynik', default='walidacja.json')
    a = ap.parse_args()
    ref = wczytaj(os.path.join(a.katalog, a.wzorzec, '_wynik', 'l2', 'petle')).get('plan.json')
    refK = {k['nr']: sciany(k) for k in (ref or {}).get('kondygnacje', [])}
    wynik = []
    for s in a.sesje:
        for wer, sub in (('bez', ''), ('petle', 'petle')):
            D = wczytaj(os.path.join(a.katalog, s, '_wynik', 'l2', sub))
            pl = D.get('plan.json')
            if not pl:
                continue
            r = {'sesja': s, 'wersja': wer, 'kondygnacje': []}
            ko = D.get('kontrola_l2.json') or {}
            r['zamkniecie'] = ko.get('zamkniecie') or ko.get('zamkniecie_trasy')
            pe = D.get('petle.json') or {}
            r['petli'] = pe.get('petli'); r['korekta_przechylu'] = (pe.get('korekta_przechylu') or {}).get('przechyl_sredni_st')
            K = pl['kondygnacje']
            for i, k in enumerate(K):
                W = sciany(k)
                # ktora kondygnacja domu: w nagraniach 2-kondygnacyjnych kolejnosc; pojedyncze - lepsze dopasowanie do wzorca
                nr_ref = i if len(K) > 1 else None
                kr = {'nr': k['nr'], 'podl': k['podl'], 'suf': k['suf'], 'wys': k['wys'], 'punktow_scian': len(W)}
                dop = {}
                for q, B in refK.items():
                    if len(W) < 100 or len(B) < 100 or (nr_ref is not None and q != nr_ref):
                        continue
                    R0, t0 = zgrubnie(W[::3], B)
                    R, t, med, udz = icp2d(W[::2], B, R0, t0)
                    dop[q] = {'mediana_cm': None if med is None else round(med * 100, 2), 'zgodnych_12cm_proc': round(udz * 100, 1),
                              'R': R, 't': t}
                if dop:
                    q = max(dop, key=lambda q: dop[q]['zgodnych_12cm_proc'])
                    nr_ref = q; kr['wzorzec_kond'] = q
                    kr['zgodnosc_z_wzorcem'] = {kk: v for kk, v in dop[q].items() if kk in ('mediana_cm', 'zgodnych_12cm_proc')}
                if nr_ref is not None:
                    kr['kond_domu'] = nr_ref
                    ref_h = WYS_REF.get(nr_ref)
                    if ref_h:
                        kr['wys_ref'] = ref_h; kr['blad_wys_cm'] = round((k['wys'] - ref_h) * 100, 1)
                    kr['pomieszczenia_ref'] = pomieszczenia_ref(k, nr_ref)
                fl = [x for x in (ko.get('kondygnacje') or []) if abs((x.get('podloga_m') or 1e9) - k['podl']) < 0.6]
                if fl:
                    f_, s_ = fl[0].get('podloga') or {}, fl[0].get('sciany') or {}
                    kr['podloga_fala_cm'] = f_.get('falowanie_cm'); kr['podloga_grubosc_cm'] = f_.get('grubosc_mad_cm')
                    kr['podloga_nachylenie_st'] = f_.get('nachylenie_st'); kr['sciany_p50_cm'] = s_.get('grubosc_p50_cm')
                r['kondygnacje'].append(kr)
            # kondygnacje na sobie (chmura 3D: sciany parteru vs dolny pas pietra)
            if len(K) >= 2:
                try:
                    r['pietro_vs_parter'] = stos_kondygnacji(os.path.join(a.katalog, s, '_wynik', 'l2', sub), K)
                except Exception as e:
                    r['pietro_vs_parter'] = {'blad': str(e)}
                r['strop_cm'] = round((K[1]['podl'] - K[0]['suf']) * 100, 1)
            wynik.append(r)
    json.dump(wynik, open(a.wynik, 'w', encoding='utf-8'), ensure_ascii=False, indent=1, default=lambda o: None)
    # tabela
    for r in wynik:
        z = r.get('zamkniecie') or {}
        print(f"\n=== {r['sesja']} [{r['wersja']}]  petli {r['petli']}  przechyl {r['korekta_przechylu']}  zamkniecie {z}")
        if 'pietro_vs_parter' in r:
            print(f"   pietro vs parter: {r['pietro_vs_parter']}  strop {r.get('strop_cm')} cm")
        for k in r['kondygnacje']:
            print(f"   k{k['nr']} (dom {k.get('kond_domu')}): podl {k['podl']:+.2f} suf {k['suf']:+.2f} wys {k['wys']:.2f} "
                  f"(blad {k.get('blad_wys_cm')} cm)  fala {k.get('podloga_fala_cm')} grub {k.get('podloga_grubosc_cm')} "
                  f"sciany {k.get('sciany_p50_cm')}  wzorzec {k.get('zgodnosc_z_wzorcem')}")
            for n, v in (k.get('pomieszczenia_ref') or {}).items():
                print(f"      {n}: {v}")


if __name__ == '__main__':
    main()
