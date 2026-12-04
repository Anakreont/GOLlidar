"""Wspolne wyrownanie calej trasy (3.12.2026) - jeden rachunek zamiast poprawek po kolei.

Dotad (l2_petle.main): petle w grafie 4 stopni swobody (x, y, z, kurs), potem osobno przechyl, potem osobno wysokosc.
Kazda poprawka nie wiedziala o pozostalych: przechyl zlapany na schodach zostawal, kondygnacje mogly sie wzgledem siebie
pochylic i obrocic ("przegub" na schodach), a wysokosc byla latana na koncu.

Tu wszystkie informacje wchodza do JEDNEGO grafu pozycji w 6 stopniach swobody (klatki kluczowe co ok. 1 m):
  1. odometria SLAM miedzy kolejnymi klatkami (wzgledny ruch - lokalnie dokladny),
  2. petle: dopasowanie ICP punkt-plaszczyzna KAWALKOW MAPY (podmapa z +-2 s wokol klatki), pelne 6 stopni swobody,
     kandydaci w 3D bez podzialu na kondygnacje (powrot na schody wiaze pietra), dwa przebiegi (drugi po pierwszym
     wyrownaniu - dryf 0,5-1 m przestaje przeszkadzac ICP),
  3. grawitacja z akcelerometru: srednie przyspieszenie z +-1,5 s (bez przyspieszenia ruchu) wskazuje pion niezaleznie
     od dryfu SLAM - trzyma przechyl kazdej klatki,
  4. plaszczyzny budynku: lokalny plaski sufit / podloga maja byc poziome (przechyl) i lezec na wspolnym poziomie
     kondygnacji (wysokosc) - poziomy kondygnacji sa niewiadomymi tego samego rachunku.
Wynik: nowe pozycje wszystkich skanow (poprawka klatek interpolowana w czasie w ukladzie czujnika).

    from l2_wyrownanie import wyrownaj
    nowe, raport = wyrownaj(poz, skany, czasy, imu=(t, acc))      # imu opcjonalne
"""
import math, os, time
import multiprocessing as mp
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix
from scipy.spatial import cKDTree

import l2_petle as PT

G = 9.81


# ---- liczenie na wielu rdzeniach (3.12.2026): podmapy, plaszczyzny i dopasowania ICP sa niezalezne od siebie.
# Dane trafiaja do procesow roboczych przez fork (bez kopiowania przez kolejke); L2_RDZENIE ustawia liczbe procesow.
_D = {}


def _rdzenie():
    try:
        return max(1, int(os.environ.get('L2_RDZENIE', '0')) or (os.cpu_count() or 2) - 2)
    except ValueError:
        return 1


def _rownolegle(f, zadania, porcja=4):
    zadania = list(zadania); n = min(_rdzenie(), len(zadania))
    if n <= 1 or len(zadania) < 8:
        return [f(z) for z in zadania]
    try:
        with mp.get_context('fork').Pool(n) as pula:
            return pula.map(f, zadania, chunksize=porcja)
    except Exception as e:                                     # np. brak fork - liczymy po kolei
        print(f'liczenie rownolegle niedostepne ({e}) - po kolei')
        return [f(z) for z in zadania]


def _z_podmapa(k):
    return PT.chmura_klatki(k, _D['poz'], _D['skany'], _D['czasy'])


def _z_icp(z):
    a, b, T0 = z                                              # a, b - numery skanow (klatki kluczowe)
    nrm = _D.setdefault('_norm', {})
    if a not in nrm:
        nrm[a] = PT.normalne(_D['chm'][a])
    return PT.icp(_D['chm'][b], _D['chm'][a], T0, prep=nrm[a])


def _z_plas(k):
    return _plas_klatki(k, _D['akt'], _D['skany'], _D['czasy'])


def _R(w):
    return PT.exp_so3(np.asarray(w, float))


def czytaj_akcel(bag):
    """Akcelerometr z surowego nagrania: (czasy [s], przyspieszenia N x 3 [m/s2], uklad IMU) albo None."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    t_, a_ = [], []
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = [c for c in r.connections if c.msgtype.endswith('/Imu')]
        if not con:
            return None
        for c, t, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype); g = m.linear_acceleration
            t_.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); a_.append((g.x, g.y, g.z))
    if len(t_) < 100:
        return None
    t_ = np.array(t_); a_ = np.array(a_); o = np.argsort(t_, kind='stable')
    return t_[o], a_[o]


def pion_z_akcelerometru(poz, czasy, K, imu, okno=1.5):
    """Dla kazdej klatki kluczowej kierunek 'w gore' w ukladzie czujnika (wektor jednostkowy) ze sredniej sily wlasciwej
    w oknie +-okno, po odjeciu sredniego przyspieszenia ruchu (z roznicy predkosci trasy). Zwraca {nr klatki: (u, waga)}."""
    if imu is None:
        return {}
    ti, ai = imu
    skala = G / max(1e-6, float(np.median(np.linalg.norm(ai, axis=1))))     # czujnik w g albo m/s2 - sprowadzamy do m/s2
    tpos = np.array([T[:3, 3] for T in poz]); wyn = {}
    for nr, k in enumerate(K):
        tc = czasy[k]
        m = np.flatnonzero((ti >= tc - okno) & (ti <= tc + okno))
        if len(m) < 50:
            continue
        j = np.clip(np.searchsorted(czasy, ti[m]), 0, len(czasy) - 1)        # obrot czujnika w chwili probki (najblizszy skan)
        Rk = poz[k][:3, :3]
        f = np.zeros(3)
        for jj in np.unique(j):
            f += (Rk.T @ poz[jj][:3, :3]) @ (ai[m][j == jj].sum(0) * skala)
        f /= len(m)
        # srednie przyspieszenie ruchu w oknie = roznica predkosci na koncach / czas (w ukladzie mapy -> czujnika)
        a0, a1 = np.searchsorted(czasy, [tc - okno, tc + okno]); a1 = min(a1, len(czasy) - 1)
        if a1 - a0 > 12:
            v0 = (tpos[a0 + 5] - tpos[a0]) / max(1e-3, czasy[a0 + 5] - czasy[a0])
            v1 = (tpos[a1] - tpos[a1 - 5]) / max(1e-3, czasy[a1] - czasy[a1 - 5])
            f -= Rk.T @ ((v1 - v0) / max(1e-3, czasy[a1] - czasy[a0]))
        n = np.linalg.norm(f)
        if abs(n - G) < 0.6:                                                # sila wlasciwa ~ g: wiarygodny pion
            wyn[nr] = (f / n, 1.0)
    return wyn


def _plas_klatki(k, poz, skany, czasy, okno=1.5, zasieg=3.5):
    idx = np.flatnonzero(np.abs(czasy - czasy[k]) <= okno)[::2]
    r = {}
    if len(idx) >= 3:
        p0 = poz[k][:3, 3]
        Q = PT.woksel(np.vstack([PT.przeksztalc(poz[i], skany[i]) for i in idx]), 0.06) - p0
        d = np.hypot(Q[:, 0], Q[:, 1])
        for nazwa, m in (('s', (Q[:, 2] > 0.4) & (Q[:, 2] < 3.0) & (d < zasieg)), ('f', (Q[:, 2] < -0.8) & (Q[:, 2] > -2.4) & (d > 1.0) & (d < 4.5))):
            pl = PT._plaszczyzna_pozioma(Q[m])
            if pl and math.degrees(math.atan(math.hypot(pl[0], pl[1]))) < 6.0:
                n = np.array([-pl[0], -pl[1], 1.0]); n /= np.linalg.norm(n)           # normalna w ukladzie mapy (wg obecnej pozycji)
                r[nazwa] = (poz[k][:3, :3].T @ n, float(pl[3]), float(pl[2]))         # -> uklad czujnika; odleglosc (ze znakiem); pole
    return r


def plaszczyzny_lokalne(poz, skany, czasy, K):
    """Lokalny plaski sufit i podloga przy kazdej klatce kluczowej, w UKLADZIE CZUJNIKA klatki: (normalna jednostkowa
    skierowana w gore, odleglosc czujnika od plaszczyzny wzdluz pionu mapy, pole). Lista slownikow {'s': ..., 'f': ...}."""
    _D.update(akt=poz, skany=skany, czasy=czasy)
    return _rownolegle(_z_plas, K)


def kondygnacje_klatek(zt, odstep=1.8):
    h, e = np.histogram(zt, bins=np.arange(zt.min() - 0.5, zt.max() + 0.75, 0.25))
    hs = np.convolve(h, np.ones(5), 'same'); lv = []
    for i in np.argsort(-hs):
        if hs[i] < max(4, 0.10 * len(zt)):
            break
        c = float(np.median(zt[np.abs(zt - (e[i] + 0.125)) < 0.75]))
        if all(abs(c - q) >= odstep for q in lv):
            lv.append(c)
    lv = np.array(sorted(lv)) if lv else np.array([float(np.median(zt))])
    kd = np.argmin(np.abs(zt[:, None] - lv[None, :]), 1)
    return np.where(np.abs(zt - lv[kd]) < 1.3, kd, -1), lv


def szukaj_petli(pozK, K, trasa, chm, log, juz=(), max_odl=4.0, min_trasa=12.0, co_m=2.0, kand=3):
    """Petle miedzy klatkami bliskimi w 3D (takze z roznych kondygnacji - schody) i dalekimi po trasie. ICP 6 stopni swobody
    na podmapach; wszystkie dopasowania licza sie rownolegle, wybor (najlepszy kandydat, odstep co_m po przyjetej petli)
    po kolei - wynik taki sam jak przy liczeniu jedno po drugim. Zwraca [(a, b, T_ab, info)]."""
    pK = np.array([T[:3, 3] for T in pozK]); tr = cKDTree(pK)
    mam = {(a, b) for a, b, *_ in juz}; zad = []; gdzie = {}
    for b in range(len(K)):
        bl = [a for a in tr.query_ball_point(pK[b], max_odl) if trasa[K[b]] - trasa[K[a]] > min_trasa and (a, b) not in mam]
        for a in sorted(bl, key=lambda a: np.linalg.norm(pK[a] - pK[b]))[:kand]:
            gdzie.setdefault(b, []).append(len(zad)); zad.append((K[a], K[b], PT.odwr(pozK[a]) @ pozK[b], a))
    _D['chm'] = chm; _D.pop('_norm', None)
    # 4.12.2026: dopasowania liczone porcjami "na zadanie" - tylko dla klatek, ktore przy wyborze po kolei nie zostana
    # pominiete przez odstep co_m od ostatniej przyjetej petli (wczesniej liczono wszystkie i wiekszosc wyrzucano).
    # Wynik identyczny jak przy liczeniu wszystkich: porcja liczy nadzbior tego, co wybor po kolei faktycznie ogladnie.
    wyn = {}; kol = sorted(gdzie); por = max(4, _rdzenie())
    def policz(od, ost_):
        bb = []
        for b in kol[od:]:
            if trasa[K[b]] - ost_ >= co_m and any(i not in wyn for i in gdzie[b]):
                bb.append(b)
            if len(bb) >= por:
                break
        ii = [i for b in bb for i in gdzie[b] if i not in wyn]
        if ii:
            wyn.update(zip(ii, _rownolegle(_z_icp, [zad[i][:3] for i in ii])))
    petle, st = [], {'kandydatow': 0, 'dopasowan': len(zad), 'dopasowanie': 0, 'degeneracja': 0, 'poprawka': 0}
    ost = -1e9
    for nb, b in enumerate(kol):
        if trasa[K[b]] - ost < co_m:
            continue
        if any(i not in wyn for i in gdzie[b]):
            policz(nb, ost)
        st['kandydatow'] += 1; najl = None
        for i in gdzie[b]:
            T, fit, rmse, ev = wyn[i]
            if najl is None or (fit, -rmse) > (najl[2], -najl[3]):
                najl = (zad[i][3], zad[i][2], fit, rmse, ev, T)
        a, T0, fit, rmse, ev, T = najl
        dT = PT.odwr(T0) @ T
        pt, pa = float(np.linalg.norm(dT[:3, 3])), math.degrees(float(np.linalg.norm(PT.log_so3(dT[:3, :3]))))
        if fit < 0.45 or rmse > 0.06:
            st['dopasowanie'] += 1; continue
        if ev < 0.02:
            st['degeneracja'] += 1; continue
        if pt > 2.0 or pa > 12:
            st['poprawka'] += 1; continue
        petle.append((a, b, T, dict(fit=round(fit, 2), rmse_mm=round(rmse * 1000, 1), poprawka_cm=round(pt * 100, 1), poprawka_st=round(pa, 2),
                                    dz_m=round(float(pK[b, 2] - pK[a, 2]), 2), trasa_m=round(float(trasa[K[b]] - trasa[K[a]]), 1))))
        ost = trasa[K[b]]
    st['policzonych'] = len(wyn)
    log(f"petle: kandydatow {st['kandydatow']} ({len(wyn)} z {len(zad)} dopasowan policzonych), przyjetych {len(petle)}, odrzuconych dopasowanie {st['dopasowanie']} / degeneracja {st['degeneracja']} / poprawka {st['poprawka']}")
    return petle, st


def graf6(pozK, odo, petle, pion, plas, kd, lv, H, log=print,
          s_odo_t=0.02, s_odo_r=math.radians(0.3), s_pet_t=0.04, s_pet_r=math.radians(0.4),
          s_pion=math.radians(1.2), s_plas_r=math.radians(0.35), s_wys=0.025):
    """Wyrownanie: niewiadome = poprawka kazdej klatki w jej ukladzie (przesuniecie 3 + obrot 3) oraz poziom podlogi kazdej
    kondygnacji. Zwraca (nowe pozycje klatek, poziomy podlog, raport)."""
    n = len(pozK); nk = len(lv)
    R0 = [T[:3, :3] for T in pozK]; t0 = [T[:3, 3] for T in pozK]

    def poza(x, i):
        Ri = R0[i] @ _R(x[6 * i + 3:6 * i + 6])
        return PT.T_z(Ri, t0[i] + R0[i] @ x[6 * i:6 * i + 3])

    kraw = [(i, j, T, s_odo_t * (1 + np.linalg.norm(T[:3, 3])), s_odo_r) for i, j, T in odo] + [(i, j, T, s_pet_t, s_pet_r) for i, j, T in petle]
    wys = []                                                # (klatka, kondygnacja, rodzaj, normalna_cz, odleglosc)
    for i, r in enumerate(plas):
        if kd[i] < 0:
            continue
        hk = H[kd[i]]
        s, f = r.get('s'), r.get('f')
        zwykly = s is not None and f is not None and hk is not None and abs(s[1] - f[1] - hk) < 0.06
        if f is not None and (zwykly or s is None or hk is None):
            wys.append((i, kd[i], 'f', f[0], f[1]))
        if s is not None and hk is not None and (zwykly or f is None):
            wys.append((i, kd[i], 's', s[0], s[1]))
    nrow = 6 + 6 * len(kraw) + 2 * len(pion) + 2 * sum(len(r) for r in plas) + len(wys)
    nx = 6 * n + nk
    lf0 = []
    for k in range(nk):
        v = [t0[i][2] + dist for i, k_, rodz, _, dist in wys if k_ == k and rodz == 'f']
        if not v:
            v = [t0[i][2] + dist - H[k] for i, k_, rodz, _, dist in wys if k_ == k and rodz == 's']
        lf0.append(float(np.median(v)) if v else float(np.median([t0[i][2] for i in range(n) if kd[i] == k]) - 1.6))
    lf0 = np.array(lf0)
    x0 = np.r_[np.zeros(6 * n), lf0]

    def res(x):
        r = [x[:6] * 1e3]                                    # pierwsza klatka nieruchoma
        P = [poza(x, i) for i in range(n)]
        for i, j, Tm, st, sr in kraw:
            E = PT.odwr(Tm) @ PT.odwr(P[i]) @ P[j]
            r.append(np.r_[E[:3, 3] / st, PT.log_so3(E[:3, :3]) / sr])
        for i, (u, w) in pion.items():                        # pion z akcelerometru: R u = (0, 0, 1)
            r.append((P[i][:3, :3] @ u)[:2] / s_pion)
        for i, pl in enumerate(plas):                         # plaski sufit / podloga: normalna pionowa
            for nazwa in pl:
                r.append((P[i][:3, :3] @ pl[nazwa][0])[:2] / s_plas_r)
        for i, k, rodz, nb, dist in wys:                      # wysokosc: czujnik nad wspolna podloga kondygnacji
            lf = x[6 * n + k]
            cel = lf - dist if rodz == 'f' else lf + H[k] - dist      # dist ze znakiem: podloga ujemna, sufit dodatni
            r.append(np.array([(P[i][2, 3] - cel) / s_wys]))
        return np.concatenate(r)

    S = lil_matrix((nrow, nx), dtype=int); S[:6, :6] = 1; w_ = 6
    for i, j, *_ in kraw:
        S[w_:w_ + 6, 6 * i:6 * i + 6] = 1; S[w_:w_ + 6, 6 * j:6 * j + 6] = 1; w_ += 6
    for i in pion:
        S[w_:w_ + 2, 6 * i:6 * i + 6] = 1; w_ += 2
    for i, pl in enumerate(plas):
        for _ in pl:
            S[w_:w_ + 2, 6 * i:6 * i + 6] = 1; w_ += 2
    for i, k, *_ in wys:
        S[w_, 6 * i:6 * i + 6] = 1; S[w_, 6 * n + k] = 1; w_ += 1
    assert w_ == nrow, (w_, nrow)
    wynik = least_squares(res, x0, jac_sparsity=S, loss='soft_l1', f_scale=3.0, x_scale='jac', max_nfev=60)
    x = wynik.x
    rr = res(x)[6:6 + 6 * len(kraw)].reshape(-1, 6)
    odrz = [bool(np.abs(rr[len(odo) + e]).max() > 6) for e in range(len(petle))]
    rap = {'klatek': n, 'petli': len(petle), 'petli_odrzuconych_w_grafie': int(sum(odrz)), 'pion_z_akcelerometru': len(pion),
           'plaszczyzn': int(sum(len(r) for r in plas)), 'wysokosci': len(wys), 'poziomy_podlog': [round(float(v), 3) for v in x[6 * n:]],
           'koszt': round(float(wynik.cost), 1), 'iteracji': int(wynik.nfev)}
    return [poza(x, i) for i in range(n)], x[6 * n:], rap, odrz


def wyrownaj(poz, skany, czasy, imu=None, log=print, przebiegi=2):
    """poz: pozycje skanow (4x4) z odometrii SLAM, skany: punkty w ukladzie czujnika, czasy [s]; imu = (t, acc) albo None.
    Zwraca (nowe pozycje skanow, raport)."""
    czasy = np.asarray(czasy, float)
    K = PT.klatki(poz)
    trasa = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.array([T[:3, 3] for T in poz]), axis=0), axis=1))]
    log(f'wyrownanie: skanow {len(poz)}, klatek kluczowych {len(K)}, trasa {trasa[-1]:.0f} m')
    pozK0 = [poz[k] for k in K]
    odo = [(a, a + 1, PT.odwr(pozK0[a]) @ pozK0[a + 1]) for a in range(len(K) - 1)]
    pion = pion_z_akcelerometru(poz, czasy, K, imu)
    t_ = time.time(); czas_etapow = {}
    # podmapy klatek - w ich ukladzie, z ORYGINALNYCH pozycji (lokalnie dokladne)
    _D.update(poz=poz, skany=skany, czasy=czasy)
    chm = dict(zip(K, _rownolegle(_z_podmapa, K)))
    czas_etapow['podmapy'] = time.time() - t_
    log(f'  procesow roboczych {_rdzenie()}; podmapy {czas_etapow["podmapy"]:.0f} s')
    pozK = pozK0; petle = []; rap = {}
    for nr in range(przebiegi):
        # plaszczyzny i kondygnacje z aktualnych pozycji (po pierwszym przebiegu przechyl i wysokosc sa juz poprawione)
        if nr == 0:
            akt = poz
        t_ = time.time(); plas = plaszczyzny_lokalne(akt, skany, czasy, K); tp_ = time.time() - t_
        zt = np.array([akt[k][2, 3] for k in K]); kd, lv = kondygnacje_klatek(zt)
        H = []
        for k in range(len(lv)):
            hh = [r['s'][1] - r['f'][1] for i, r in enumerate(plas) if kd[i] == k and 's' in r and 'f' in r]
            if len(hh) >= 5:
                h_, e_ = np.histogram(hh, bins=np.arange(1.8, 4.5, 0.04)); c_ = e_[int(np.argmax(np.convolve(h_, np.ones(3), 'same')))] + 0.02
                H.append(float(np.median([v for v in hh if abs(v - c_) < 0.08])))
            else:
                H.append(None)
        t_ = time.time(); nowe_p, st = szukaj_petli(pozK, K, trasa, chm, log, juz=petle); ti_ = time.time() - t_; t_ = time.time()
        petle = petle + nowe_p
        # plaszczyzny sa wyznaczone wzgledem pozycji `akt`; graf startuje z tych samych pozycji klatek
        pozK_start = [akt[k] for k in K]
        pozK, lf, rg, odrz = graf6(pozK_start, odo, [(a, b, T) for a, b, T, _ in petle], pion, plas, kd, lv, H, log)
        petle = [p for p, o in zip(petle, odrz) if not o]
        czas_etapow[f'przebieg_{nr + 1}'] = {'plaszczyzny_s': round(tp_), 'petle_s': round(ti_), 'graf_s': round(time.time() - t_)}
        log(f'  czasy przebiegu {nr + 1}: plaszczyzny {tp_:.0f} s, petle {ti_:.0f} s, graf {time.time() - t_:.0f} s')
        rap[f'przebieg_{nr + 1}'] = dict(rg, kondygnacje=[{'trasa_z': round(float(l), 2), 'H': None if h is None else round(h, 3)} for l, h in zip(lv, H)],
                                         petle_miedzy_kondygnacjami=int(sum(abs(p[3]['dz_m']) > 1.0 for p in petle)))
        log(f"  przebieg {nr + 1}: petli {len(petle)} (w tym przez schody {rap[f'przebieg_{nr + 1}']['petle_miedzy_kondygnacjami']}), pion {rg['pion_z_akcelerometru']}, "
            f"plaszczyzn {rg['plaszczyzn']}, wysokosci {rg['wysokosci']}, H {[None if h is None else round(h, 2) for h in H]}, podlogi {rg['poziomy_podlog']}")
        # poprawka kazdego skanu: w ukladzie czujnika klatki, interpolowana w czasie
        D = [PT.odwr(a) @ b for a, b in zip(pozK0, pozK)]
        tK = czasy[K]; dw = np.array([PT.log_so3(d[:3, :3]) for d in D]); dt = np.array([d[:3, 3] for d in D])
        akt = []
        for s in range(len(poz)):
            w = np.array([np.interp(czasy[s], tK, dw[:, i]) for i in range(3)]); t = np.array([np.interp(czasy[s], tK, dt[:, i]) for i in range(3)])
            akt.append(poz[s] @ PT.T_z(_R(w), t))
    zm = [np.linalg.norm(a[:3, 3] - p[:3, 3]) for a, p in zip(akt, poz)]
    rap.update(skanow=len(poz), klatek=len(K), trasa_m=round(float(trasa[-1]), 1), petli=len(petle), petle=[p[3] for p in petle],
               max_przesuniecie_trasy_cm=round(float(max(zm)) * 100, 1), srednie_przesuniecie_trasy_cm=round(float(np.mean(zm)) * 100, 1))
    rap['czasy_s'] = czas_etapow
    rap['_petle_ij'] = [(K[a], K[b]) for a, b, _, _ in petle]
    log(f"wyrownanie: trasa poprawiona srednio {rap['srednie_przesuniecie_trasy_cm']} cm, max {rap['max_przesuniecie_trasy_cm']} cm")
    return akt, rap
