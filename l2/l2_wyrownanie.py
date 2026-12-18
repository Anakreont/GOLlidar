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
    src = _D['chm'][b]
    # 4.12.2026 (Livox: gestsze podmapy): iteracje ICP na co najwyzej L2_ICP_PKT punktach zrodla (staly los), cel i normalne pelne
    mx = int(os.environ.get('L2_ICP_PKT', '6000'))
    it_src = src[np.random.default_rng(a * 100003 + b).choice(len(src), mx, replace=False)] if mx and len(src) > mx else None
    return PT.icp(src, _D['chm'][a], T0, prep=nrm[a], src_iter=it_src, pelne=True)


def _z_plas(k):
    return _plas_klatki(k, _D['akt'], _D['skany'], _D['czasy'])


def _R(w):
    return PT.exp_so3(np.asarray(w, float))


def podmapy_surowe(bag, poz, czasy, K, ext=None, okno=None, wok=None, zasieg=12.0, blind=0.5, co=None, log=print):
    """6.12.2026 (L2_PETLE_GESTE=1): podmapy klatek kluczowych z SUROWYCH chmur nagrania zamiast ze skanow oddanych przez SLAM
    (filtr 0,2 m, co drugi punkt, woksel 8 cm). Petle byly dopasowywane na rzadkich danych, a ich wynik przenoszony na
    chmure 2 cm. Tu: kazdy punkt surowej chmury ustawiony pozycja ze swojego czasu (obrot z zyroskopu, jak w gestej
    chmurze), przeniesiony do ukladu klatki, woksel `wok` ze srednia. Pozycje ORYGINALNE ze SLAM (lokalnie dokladne).
    Zwraca {nr skanu klatki: punkty N x 3 w ukladzie klatki}."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    okno = PT.OKNO_KLATKI if okno is None else okno
    wok = float(os.environ.get('L2_PETLE_GESTE_WOK', '0.05')) if wok is None else wok
    co = int(os.environ.get('L2_PETLE_GESTE_CO', '3')) if co is None else co
    ext = np.asarray(ext if ext is not None else (0.007698, 0.014655, -0.00667), float)
    czasy = np.asarray(czasy, float)
    zyro = PT.czytaj_zyro(bag)
    tt, RR, th = PT.pozy_geste(poz, czasy, zyro, log=lambda *a_: None)
    wk = np.array([np.zeros(3)] + [PT.log_so3(RR[j - 1].T @ RR[j]) for j in range(1, len(tt))])
    dtc = np.r_[1.0, np.diff(tt)]
    tK = czasy[K]; RK = np.array([poz[k][:3, :3] for k in K]); pK = np.array([poz[k][:3, 3] for k in K])
    zb = {}; wyn = {}; gotowe = 0; n_pkt = 0

    def zamknij(do):                                          # klatki, ktorych okno juz minelo - koniec zbierania (pamiec)
        nonlocal gotowe
        while gotowe < len(K) and (do is None or tK[gotowe] + okno < do):
            z = zb.pop(gotowe, None)
            wyn[K[gotowe]] = z.wynik()[0] if z is not None else np.zeros((0, 3))
            gotowe += 1

    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = [c for c in r.connections if c.msgtype.endswith('PointCloud2')]
        for c, t, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if st + 0.2 < tK[0] - okno or st > tK[-1] + okno:
                continue
            pola = {f.name: f.offset for f in m.fields}
            A = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)[::co]
            P = np.stack([A[:, pola[q]:pola[q] + 4].copy().view(np.float32)[:, 0] for q in 'xyz'], 1).astype(float)
            tp = st + (A[:, pola['time']:pola['time'] + 4].copy().view(np.float32)[:, 0].astype(np.float64) if 'time' in pola else np.zeros(len(P)))
            d = np.linalg.norm(P, axis=1)
            ok = np.isfinite(P).all(1) & (d > blind) & (d < zasieg) & (tp >= tt[0]) & (tp <= tt[-1])
            if not ok.any():
                continue
            P, tp = P[ok] + ext, tp[ok]
            j = np.clip(np.searchsorted(tt, tp), 1, len(tt) - 1)
            ok = dtc[j] <= 0.3
            if not ok.any():
                continue
            P, tp, j = P[ok], tp[ok], j[ok]
            a = np.clip((tp - tt[j - 1]) / np.maximum(1e-6, dtc[j]), 0.0, 1.0)
            Q = PT._obroc_wektorowo(wk[j] * a[:, None], P)
            Q = np.einsum('nij,nj->ni', RR[j - 1], Q) + th[j - 1] + a[:, None] * (th[j] - th[j - 1])
            tc = float(tp.mean())
            zamknij(tc - 0.2)
            lo, hi = np.searchsorted(tK, [tc - okno, tc + okno])
            for q in range(max(lo, gotowe), hi):
                if q not in zb:
                    zb[q] = PT.Woksele(wok, co=400_000)
                zb[q].dodaj((Q - pK[q]) @ RK[q], np.ones(len(Q)))
            n_pkt += len(Q)
    zamknij(None)
    il = np.array([len(v) for v in wyn.values()])
    log(f'  geste podmapy: {len(K)} klatek, woksel {wok * 100:.0f} cm, co {co}. punkt, mediana {int(np.median(il))} pkt (max {int(il.max())}), {n_pkt} punktow surowych')
    return wyn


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
        # 6.12.2026 (L2_WYR_NIEBO=1): na zewnatrz (nic nad glowa w promieniu 1 m) grunt nie jest podloga kondygnacji - pochyly
        # podjazd byl "poziomowany" i sciagany na poziom podlogi parteru, co przechylalo ten odcinek trasy razem ze wszystkim,
        # co z niego widac (test 3: garaz widziany z podjazdu pochylony ok. 5 st., podwojny sufit). Wtedy bez plaszczyzny 'f'.
        niebo = os.environ.get('L2_WYR_NIEBO', '0') == '1' and int(((Q[:, 2] > 0.4) & (d < 1.0)).sum()) < 30
        for nazwa, m in (('s', (Q[:, 2] > 0.4) & (Q[:, 2] < 3.0) & (d < zasieg)), ('f', (Q[:, 2] < -0.8) & (Q[:, 2] > -2.4) & (d > 1.0) & (d < 4.5))):
            if niebo and nazwa == 'f':
                continue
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
    wyn = _rownolegle(_z_icp, [z[:3] for z in zad])
    petle, st = [], {'kandydatow': 0, 'dopasowan': len(zad), 'dopasowanie': 0, 'degeneracja': 0, 'poprawka': 0}
    ost = -1e9
    for b in sorted(gdzie):
        if trasa[K[b]] - ost < co_m:
            continue
        st['kandydatow'] += 1; najl = None
        for i in gdzie[b]:
            T, fit, rmse, ev, Hn = wyn[i]
            if najl is None or (fit, -rmse) > (najl[2], -najl[3]):
                najl = (zad[i][3], zad[i][2], fit, rmse, ev, T, Hn)
        a, T0, fit, rmse, ev, T, Hn = najl
        dT = PT.odwr(T0) @ T
        pt, pa = float(np.linalg.norm(dT[:3, 3])), math.degrees(float(np.linalg.norm(PT.log_so3(dT[:3, :3]))))
        if fit < 0.45 or rmse > 0.06:
            st['dopasowanie'] += 1; continue
        if ev < 0.02:
            st['degeneracja'] += 1; continue
        if pt > 2.0 or pa > 12:
            st['poprawka'] += 1; continue
        petle.append((a, b, T, dict(fit=round(fit, 2), rmse_mm=round(rmse * 1000, 1), poprawka_cm=round(pt * 100, 1), poprawka_st=round(pa, 2),
                                    dz_m=round(float(pK[b, 2] - pK[a, 2]), 2), trasa_m=round(float(trasa[K[b]] - trasa[K[a]]), 1), _inf=Hn)))
        ost = trasa[K[b]]
    log(f"petle: kandydatow {st['kandydatow']} ({len(zad)} dopasowan), przyjetych {len(petle)}, odrzuconych dopasowanie {st['dopasowanie']} / degeneracja {st['degeneracja']} / poprawka {st['poprawka']}")
    return petle, st


def graf6(pozK, odo, petle, pion, plas, kd, lv, H, log=print,
          s_odo_t=0.02, s_odo_r=math.radians(0.3), s_pet_t=0.04, s_pet_r=math.radians(0.4),
          s_pion=math.radians(1.2), s_plas_r=math.radians(0.35), s_wys=0.025, norm=True, wys_wl=True):
    """Wyrownanie: niewiadome = poprawka kazdej klatki w jej ukladzie (przesuniecie 3 + obrot 3) oraz poziom podlogi kazdej
    kondygnacji. Zwraca (nowe pozycje klatek, poziomy podlog, raport)."""
    n = len(pozK); nk = len(lv)
    R0 = [T[:3, :3] for T in pozK]; t0 = [T[:3, 3] for T in pozK]

    def poza(x, i):
        Ri = R0[i] @ _R(x[6 * i + 3:6 * i + 6])
        return PT.T_z(Ri, t0[i] + R0[i] @ x[6 * i:6 * i + 3])

    inf_p = [p[3] if len(p) > 3 else None for p in petle]
    petle = [p[:3] for p in petle]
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
    # 6.12.2026: wiezy plaszczyzn rozdzielone - norm=False: bez 'normalna pionowa' (poziomowanie sufitu / podlogi),
    # wys_wl=False: bez wspolnego poziomu kondygnacji (L2_WYR_NORM=0 / L2_WYR_WYS=0)
    if not wys_wl:
        wys = []
    plasN = plas if norm else [{} for _ in plas]
    nrow = 6 + 6 * len(kraw) + 2 * len(pion) + 2 * sum(len(r) for r in plasN) + len(wys)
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
        for i, pl in enumerate(plasN):                        # plaski sufit / podloga: normalna pionowa
            for nazwa in pl:
                r.append((P[i][:3, :3] @ pl[nazwa][0])[:2] / s_plas_r)
        for i, k, rodz, nb, dist in wys:                      # wysokosc: czujnik nad wspolna podloga kondygnacji
            lf = x[6 * n + k]
            cel = lf - dist if rodz == 'f' else lf + H[k] - dist      # dist ze znakiem: podloga ujemna, sufit dodatni
            r.append(np.array([(P[i][2, 3] - cel) / s_wys]))
        return np.concatenate(r)

    # 4.12.2026: te same reszty liczone naraz dla wszystkich krawedzi (numpy) zamiast petli Pythona - least_squares wola
    # res() kilkadziesiat razy na iteracje (jakobian roznicowy), wiec graf trwal 16-18 s na przebieg. Kolejnosc i wzory
    # jak w res(); L2_GRAF_WEKTOR=0 = dawna wersja.
    R0a = np.array(R0); t0a = np.array(t0)
    eI = np.array([e[0] for e in kraw], int); eJ = np.array([e[1] for e in kraw], int)
    Mi = np.array([PT.odwr(e[2]) for e in kraw]).reshape(-1, 4, 4); eST = np.array([e[3] for e in kraw], float); eSR = np.array([e[4] for e in kraw], float)
    pI = np.array(list(pion.keys()), int); pU = np.array([v[0] for v in pion.values()], float).reshape(-1, 3)
    lI = np.array([i for i, pl in enumerate(plasN) for _ in pl], int); lN = np.array([pl[nz][0] for pl in plasN for nz in pl], float).reshape(-1, 3)
    wI = np.array([w[0] for w in wys], int); wK = np.array([w[1] for w in wys], int); wF = np.array([w[2] == 'f' for w in wys], bool)
    wD = np.array([w[4] for w in wys], float); Hk = np.array([0.0 if h is None else h for h in H], float)

    def _exp(W):
        th = np.linalg.norm(W, axis=1); ok = th >= 1e-12; k = np.zeros_like(W); k[ok] = W[ok] / th[ok, None]
        K = np.zeros((len(W), 3, 3)); K[:, 0, 1], K[:, 0, 2], K[:, 1, 0], K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -k[:, 2], k[:, 1], k[:, 2], -k[:, 0], -k[:, 1], k[:, 0]
        Rr = np.eye(3) + np.sin(th)[:, None, None] * K + (1 - np.cos(th))[:, None, None] * (K @ K)
        Rr[~ok] = np.eye(3)
        return Rr

    def _log(Rm):
        c = np.clip((np.trace(Rm, axis1=1, axis2=2) - 1) / 2, -1.0, 1.0); th = np.arccos(c)
        v = np.stack([Rm[:, 2, 1] - Rm[:, 1, 2], Rm[:, 0, 2] - Rm[:, 2, 0], Rm[:, 1, 0] - Rm[:, 0, 1]], 1)
        f = np.where(th < 1e-9, 0.0, th / (2 * np.sin(np.where(th < 1e-9, 1.0, th))))
        return v * f[:, None]

    # 6.12.2026 (L2_PETLE_WAGA=1): waga petli z samego dopasowania ICP. Dotad kazda petla miala 4 cm / 0,4 st. we wszystkich
    # kierunkach - takze wzdluz korytarza, gdzie ICP nic nie trzyma. Teraz: kierunki wlasne blokow J'WJ (przesuniecie, obrot)
    # dostaja sigme s * sqrt(lambda_max / lambda), najwyzej WAGA_MAX razy wieksza; najlepiej okreslony kierunek ma wage
    # jak dotad, slabsze - mniejsza. Blad liczony w ukladzie klatki a (ten sam, w ktorym ICP liczyl macierz).
    WAGA_MAX = 8.0
    aE, aWt, aWr = [], [], []
    if os.environ.get('L2_PETLE_WAGA', '0') == '1' and os.environ.get('L2_GRAF_WEKTOR', '1') != '0':
        for e, Hn in enumerate(inf_p):
            if Hn is None or not np.isfinite(Hn).all():
                continue
            W_ = []
            for blok, s0 in ((Hn[3:, 3:], s_pet_t), (Hn[:3, :3], s_pet_r)):
                lam, V = np.linalg.eigh((blok + blok.T) / 2)
                lam = np.maximum(lam, 1e-12)
                sig = s0 * np.minimum(WAGA_MAX, np.sqrt(lam.max() / lam))
                W_.append((V / sig).T)                     # wiersze: kierunek wlasny / sigma
            aE.append(len(odo) + e); aWt.append(W_[0]); aWr.append(W_[1])
    aE = np.array(aE, int); aWt = np.array(aWt).reshape(-1, 3, 3); aWr = np.array(aWr).reshape(-1, 3, 3)
    Tm_a = np.array([kraw[e][2] for e in aE]).reshape(-1, 4, 4)
    Mi_a = np.array([PT.odwr(T) for T in Tm_a]).reshape(-1, 4, 4)

    def res_w(x):
        X = x[:6 * n].reshape(n, 6)
        Ra = R0a @ _exp(X[:, 3:6]); ta = t0a + np.einsum('nij,nj->ni', R0a, X[:, :3])
        r = [x[:6] * 1e3]
        if len(eI):
            A = np.einsum('nji,njk->nik', Ra[eI], Ra[eJ]); a_ = np.einsum('nji,nj->ni', Ra[eI], ta[eJ] - ta[eI])
            ER = Mi[:, :3, :3] @ A; Et = np.einsum('nij,nj->ni', Mi[:, :3, :3], a_) + Mi[:, :3, 3]
            rk = np.concatenate([Et / eST[:, None], _log(ER) / eSR[:, None]], 1)
            if len(aE):                                    # petle z waga kierunkowa: E' = (Pi^-1 Pj) Tm^-1 = exp(blad w ukladzie a)
                A2 = A[aE] @ Mi_a[:, :3, :3]; t2 = np.einsum('nij,nj->ni', A[aE], Mi_a[:, :3, 3]) + a_[aE]
                rk[aE, :3] = np.einsum('nij,nj->ni', aWt, t2); rk[aE, 3:] = np.einsum('nij,nj->ni', aWr, _log(A2))
            r.append(rk.ravel())
        if len(pI):
            r.append((np.einsum('nij,nj->ni', Ra[pI], pU)[:, :2] / s_pion).ravel())
        if len(lI):
            r.append((np.einsum('nij,nj->ni', Ra[lI], lN)[:, :2] / s_plas_r).ravel())
        if len(wI):
            lf = x[6 * n + wK]; cel = np.where(wF, lf - wD, lf + Hk[wK] - wD)
            r.append((ta[wI, 2] - cel) / s_wys)
        return np.concatenate(r)

    if os.environ.get('L2_GRAF_WEKTOR', '1') != '0':
        res_stary, res = res, res_w

    S = lil_matrix((nrow, nx), dtype=int); S[:6, :6] = 1; w_ = 6
    for i, j, *_ in kraw:
        S[w_:w_ + 6, 6 * i:6 * i + 6] = 1; S[w_:w_ + 6, 6 * j:6 * j + 6] = 1; w_ += 6
    for i in pion:
        S[w_:w_ + 2, 6 * i:6 * i + 6] = 1; w_ += 2
    for i, pl in enumerate(plasN):
        for _ in pl:
            S[w_:w_ + 2, 6 * i:6 * i + 6] = 1; w_ += 2
    for i, k, *_ in wys:
        S[w_, 6 * i:6 * i + 6] = 1; S[w_, 6 * n + k] = 1; w_ += 1
    assert w_ == nrow, (w_, nrow)
    # 6.12.2026: limit iteracji z L2_GRAF_ITER (domyslnie 60 jak dotad) - test 3 dom konczyl pierwszy przebieg na limicie
    try:
        max_it = max(10, int(os.environ.get('L2_GRAF_ITER', '60')))
    except ValueError:
        max_it = 60
    wynik = least_squares(res, x0, jac_sparsity=S, loss='soft_l1', f_scale=3.0, x_scale='jac', max_nfev=max_it)
    x = wynik.x
    # diagnostyka: o ile koncowe pozycje klatek sa niezgodne z pionem z akcelerometru i z poziomem lokalnych plaszczyzn
    pv0 = np.array([math.degrees(math.atan2(math.hypot(*(R0[i] @ u)[:2]), (R0[i] @ u)[2])) for i, (u, w) in pion.items()] or [0.0])
    log(f'  graf: niezgodnosc z pionem PRZED wyrownaniem (pozycje wejsciowe): mediana {np.median(pv0):.2f} st., p90 {np.percentile(pv0, 90):.2f}, max {pv0.max():.2f} st.')
    Pk_ = [poza(x, i) for i in range(n)]
    dg = {}
    for i, (u, w) in pion.items():
        v = Pk_[i][:3, :3] @ u; dg.setdefault(i, {})['pion_st'] = round(math.degrees(math.atan2(math.hypot(v[0], v[1]), v[2])), 2)
    for i, pl in enumerate(plas):
        for nazwa in pl:
            v = Pk_[i][:3, :3] @ pl[nazwa][0]; dg.setdefault(i, {})['plas_' + nazwa + '_st'] = round(math.degrees(math.atan2(math.hypot(v[0], v[1]), abs(v[2]))), 2)
    pv = np.array([d.get('pion_st', 0.0) for d in dg.values()] or [0.0])
    zle = sorted(((d.get('pion_st', 0.0), i) for i, d in dg.items()), reverse=True)[:12]
    log(f"  graf: iteracji {wynik.nfev} (limit {max_it}), status {wynik.status}; niezgodnosc z pionem akcelerometru: mediana {np.median(pv):.2f} st., p90 {np.percentile(pv, 90):.2f}, max {pv.max():.2f} st.")
    log('  klatki najbardziej niezgodne z pionem (nr klatki: xyz, pion st., plaszczyzny st.): ' + '; '.join(
        f"{i}: ({Pk_[i][0, 3]:.1f}, {Pk_[i][1, 3]:.1f}, {Pk_[i][2, 3]:.1f}) {v:.1f} {dg[i].get('plas_s_st', '-')}/{dg[i].get('plas_f_st', '-')}" for v, i in zle))
    rr = res(x)[6:6 + 6 * len(kraw)].reshape(-1, 6)
    odrz = [bool(np.abs(rr[len(odo) + e]).max() > 6) for e in range(len(petle))]
    rap = {'klatek': n, 'petli': len(petle), 'petli_odrzuconych_w_grafie': int(sum(odrz)), 'pion_z_akcelerometru': len(pion),
           'plaszczyzn': int(sum(len(r) for r in plasN)), 'wysokosci': len(wys), 'poziomy_podlog': [round(float(v), 3) for v in x[6 * n:]],
           'koszt': round(float(wynik.cost), 1), 'iteracji': int(wynik.nfev), 'limit_iteracji': max_it, 'zbiezny': bool(wynik.status > 0),
           'pion_przed_st': {'mediana': round(float(np.median(pv0)), 2), 'p90': round(float(np.percentile(pv0, 90)), 2), 'max': round(float(pv0.max()), 2)},
           'pion_niezgodnosc_st': {'mediana': round(float(np.median(pv)), 2), 'p90': round(float(np.percentile(pv, 90)), 2), 'max': round(float(pv.max()), 2)},
           'petli_z_waga_kierunkowa': int(len(aE))}
    return [poza(x, i) for i in range(n)], x[6 * n:], rap, odrz


def do_pionu(poz, czasy, imu):
    """Obrot calej mapy tak, zeby srednia sila wlasciwa byla pionowa. -> (pozycje, kat [st.])"""
    ti, ai = imu; j = np.clip(np.searchsorted(czasy, ti), 0, len(czasy) - 1); ok = (ti >= czasy[0]) & (ti <= czasy[-1])
    R = np.array([T[:3, :3] for T in poz]); u = np.einsum('nij,nj->ni', R[j[ok]], ai[ok]).mean(0); u /= np.linalg.norm(u)
    v = np.cross(u, [0, 0, 1.0]); s = np.linalg.norm(v); kat = math.atan2(s, u[2])
    if s < 1e-6:
        return poz, 0.0
    B = PT.T_z(_R(v / s * kat), np.zeros(3)); c = poz[0][:3, 3]
    return [PT.T_z((B @ T)[:3, :3], B[:3, :3] @ (T[:3, 3] - c) + c) for T in poz], math.degrees(kat)


def pod_golym_niebem(poz, skany, K):
    """Udzial klatek kluczowych bez sufitu nad glowa (0,4-4,5 m, promien 1,2 m)."""
    n = 0
    for k in K:
        Q = PT.przeksztalc(poz[k], np.vstack([skany[i] if i == k else PT.przeksztalc(PT.odwr(poz[k]) @ poz[i], skany[i]) for i in range(max(0, k - 2), min(len(poz), k + 3))])) - poz[k][:3, 3]
        m = (np.hypot(Q[:, 0], Q[:, 1]) < 1.2) & (Q[:, 2] > 0.4) & (Q[:, 2] < 4.5)
        n += len(np.unique(np.floor(Q[m, :2] / 0.4).astype(int), axis=0)) < 9
    return n / max(1, len(K))


def grubosc_powrotow(poz, skany, czasy, r=0.25, n=5000):
    """Mediana grubosci plaszczyzn [cm] w kulach widzianych w odstepie > 25 s (powroty w to samo miejsce)."""
    P, N = [], []
    for i in range(0, len(poz), 2):
        d = np.linalg.norm(skany[i], axis=1); Q = skany[i][(d > 1.0) & (d < 12)]
        P.append(PT.przeksztalc(poz[i], Q).astype(np.float32)); N.append(np.full(len(Q), czasy[i] - czasy[0], np.float32))
    P, N = np.concatenate(P), np.concatenate(N); kd = cKDTree(P); g = []
    for i in np.random.default_rng(0).choice(len(P), min(len(P), 4 * n), replace=False):
        I = kd.query_ball_point(P[i], r)
        if len(I) < 40 or np.ptp(N[I]) < 25:
            continue
        s = np.sqrt(np.maximum(np.linalg.eigvalsh(np.cov(P[I].T)), 0))
        if s[1] > 0.07 and s[0] < 0.5 * s[1]:
            g.append(s[0])
        if len(g) >= n:
            break
    return round(float(np.median(g) * 100), 2) if len(g) > 200 else None


def wyrownaj(poz, skany, czasy, imu=None, log=print, przebiegi=2, surowe=None, ext=None):
    """poz: pozycje skanow (4x4) z odometrii SLAM, skany: punkty w ukladzie czujnika, czasy [s]; imu = (t, acc) albo None.
    Zwraca (nowe pozycje skanow, raport)."""
    czasy = np.asarray(czasy, float)
    # 18.12.2026: cala mapa najpierw sztywno do pionu. SLAM oddaje mape przechylona o staly kat (5-21 st.), a pierwsza klatka jest
    # w grafie nieruchoma - poprawka rozkladala sie na pierwsze klatki i wyginala poczatek trasy. L2_PION_SZTYWNO=0 = jak dawniej.
    if imu is not None and os.environ.get('L2_PION_SZTYWNO', '1') != '0':
        poz, kat_ = do_pionu(poz, czasy, imu)
        log(f'wyrownanie: mapa obrocona sztywno do pionu o {kat_:.2f} st.')
    poz_slam = poz
    K = PT.klatki(poz)
    trasa = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.array([T[:3, 3] for T in poz]), axis=0), axis=1))]
    log(f'wyrownanie: skanow {len(poz)}, klatek kluczowych {len(K)}, trasa {trasa[-1]:.0f} m')
    pozK0 = [poz[k] for k in K]
    odo = [(a, a + 1, PT.odwr(pozK0[a]) @ pozK0[a + 1]) for a in range(len(K) - 1)]
    # 6.12.2026 (diagnostyka garazu w tescie 3): przelaczniki do prob - domyslnie bez zmian
    #   L2_PION_OKNO [s] okno usredniania akcelerometru (1.5), L2_PION_SIGMA [st.] waga pionu (1.2),
    #   L2_WYR_PLAS=0 bez wiezow plaskiego sufitu / podlogi i wspolnego poziomu kondygnacji
    def _env(n_, d_):
        try:
            return float(os.environ.get(n_, '') or d_)
        except ValueError:
            return d_
    pion = pion_z_akcelerometru(poz, czasy, K, imu, okno=_env('L2_PION_OKNO', 1.5))
    kw_graf = {'s_pion': math.radians(_env('L2_PION_SIGMA', 1.2)), 'norm': os.environ.get('L2_WYR_NORM', '1') != '0', 'wys_wl': os.environ.get('L2_WYR_WYS', '1') != '0',
               's_wys': _env('L2_WYS_SIGMA', 0.025)}
    # 18.12.2026: teren - grunt nie jest jedna pozioma podloga, wiec bez wspolnego poziomu (spadek ogrodu 0,5-0,8 m byl splaszczany
    # i przejscia rozjezdzaly sie w dwie warstwy), a pion z akcelerometru (szum od krokow) tylko lekko
    od = pod_golym_niebem(poz, skany, K); teren = os.environ.get('L2_TEREN', '') == '1' or (od > 0.5 and os.environ.get('L2_TEREN', '') != '0')
    log(f'wyrownanie: {od * 100:.0f} % klatek bez sufitu -> ' + ('TEREN' if teren else 'wnetrze'))
    if teren:
        kw_graf.update(wys_wl=False, norm=False, s_pion=math.radians(_env('L2_TEREN_PION', 2.0)))
    bez_plas = os.environ.get('L2_WYR_PLAS', '1') == '0'
    t_ = time.time(); czas_etapow = {}
    # podmapy klatek - w ich ukladzie, z ORYGINALNYCH pozycji (lokalnie dokladne)
    _D.update(poz=poz, skany=skany, czasy=czasy)
    chm = None; geste = False
    if surowe and os.environ.get('L2_PETLE_GESTE', '0') == '1':
        try:
            chm = podmapy_surowe(surowe, poz, czasy, K, ext, log=log); geste = True
        except Exception as e:
            import traceback; traceback.print_exc()
            log(f'geste podmapy nieudane ({e}) - podmapy ze skanow SLAM')
    if chm is None:
        chm = dict(zip(K, _rownolegle(_z_podmapa, K)))
    czas_etapow['podmapy'] = time.time() - t_
    log(f'  procesow roboczych {_rdzenie()}; podmapy {czas_etapow["podmapy"]:.0f} s' + (' (geste, z surowych chmur)' if geste else ''))
    pozK = pozK0; petle = []; rap = {}
    for nr in range(przebiegi):
        # plaszczyzny i kondygnacje z aktualnych pozycji (po pierwszym przebiegu przechyl i wysokosc sa juz poprawione)
        if nr == 0:
            akt = poz
        t_ = time.time(); plas = plaszczyzny_lokalne(akt, skany, czasy, K); tp_ = time.time() - t_
        plas_graf = [{} for _ in plas] if bez_plas else plas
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
        pozK, lf, rg, odrz = graf6(pozK_start, odo, [(a, b, T, i_.get('_inf')) for a, b, T, i_ in petle], pion, plas_graf, kd, lv, H, log, **kw_graf)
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
    rap.update(skanow=len(poz), klatek=len(K), trasa_m=round(float(trasa[-1]), 1), petli=len(petle),
               petle=[{k_: v_ for k_, v_ in p[3].items() if not k_.startswith('_')} for p in petle], podmapy_geste=geste,
               max_przesuniecie_trasy_cm=round(float(max(zm)) * 100, 1), srednie_przesuniecie_trasy_cm=round(float(np.mean(zm)) * 100, 1))
    rap['czasy_s'] = czas_etapow
    rap['_petle_ij'] = [(K[a], K[b]) for a, b, _, _ in petle]
    # 18.12.2026: bezpiecznik - wyrownanie nie moze pogorszyc mapy (grubosc powierzchni tam, gdzie trasa wraca)
    if os.environ.get('L2_WYR_BEZPIECZNIK', '1') != '0':
        g0, g1 = grubosc_powrotow(poz_slam, skany, czasy), grubosc_powrotow(akt, skany, czasy)
        rap['grubosc_powrotow_cm'] = {'slam': g0, 'po_wyrownaniu': g1}; rap['teren'] = bool(teren)
        log(f'wyrownanie: grubosc powierzchni w miejscach powrotow [cm]: SLAM {g0}, po wyrownaniu {g1}')
        if g0 and g1 and g1 > 1.08 * g0 and (teren or g1 > 1.25 * g0):
            log('wyrownanie: POGORSZYLO mape - zostaje trasa SLAM (wypoziomowana)'); rap['odrzucone'] = True; akt = list(poz_slam)
    log(f"wyrownanie: trasa poprawiona srednio {rap['srednie_przesuniecie_trasy_cm']} cm, max {rap['max_przesuniecie_trasy_cm']} cm")
    return akt, rap


# ---------------------------------------------------------------------------------------------- dociaganie przejsc do siebie
# 6.12.2026 (L2_DOCIAG=1, proba): po grafie kazda klatka kluczowa jest dopasowywana (ICP punkt-plaszczyzna, 6 st. swobody) do
# mapy zlozonej z INNYCH przejsc - z punktow zebranych w innym czasie (przedzialy `kubel` s, wlasny i sasiedni blizej niz
# `odstep` s pominiete). Graf wiaze tylko pary klatek, w ktorych przyjeto petle; tu kazde miejsce widziane wiecej niz raz
# ciagnie przejscia do wspolnej powierzchni (sciany z kilku przejsc rozjechane o 2-4 cm). Poprawki male (do `max_t`, `max_r`),
# wygladzane wzdluz trasy; miejsca widziane raz zostaja bez zmian. Kilka rund.
_DC = {}


def _dc_icp(nr):
    k = _DC['K'][nr]; src = _DC['pod'][k]
    if len(src) < 500:
        return None
    tk = _DC['tK'][nr]
    inne = [b for b, (t0, t1) in enumerate(_DC['zakres']) if (tk < t0 - _DC['odstep'] or tk > t1 + _DC['odstep']) and _DC['mapy'][b] is not None]
    if not inne:
        return None
    rng = np.random.default_rng(nr); P0 = src[rng.choice(len(src), min(len(src), _DC['n_src']), replace=False)]
    T = _DC['poz'][nr].copy(); T0 = T.copy()
    for dmax in _DC['progi']:
        for _ in range(_DC['iter']):
            P = PT.przeksztalc(T, P0)
            d = np.full(len(P), np.inf); q = np.zeros((len(P), 3)); n = np.zeros((len(P), 3))
            for b in inne:
                tr, M, N, ok = _DC['mapy'][b]
                db, ib = tr.query(P, distance_upper_bound=dmax)
                m = np.isfinite(db) & (db < d)
                m[m] &= ok[ib[m]]
                d[m] = db[m]; q[m] = M[ib[m]]; n[m] = N[ib[m]]
            m = np.isfinite(d)
            if m.sum() < 300:
                return None
            p, qq, nn = P[m], q[m], n[m]
            r = ((p - qq) * nn).sum(1)
            J = np.hstack([np.cross(p, nn), nn]); w = 1.0 / np.maximum(1.0, np.abs(r) / 0.02)
            Hm = J.T @ (J * w[:, None]); g = J.T @ (w * r)
            ev = np.linalg.eigvalsh(Hm[3:, 3:] / m.sum())[0]
            if ev < 0.03:                                   # slabo okreslony kierunek (korytarz, jedna sciana) - nie ruszamy
                return None
            dx = -np.linalg.solve(Hm + 1e-6 * np.eye(6), g)
            T = PT.T_z(PT.exp_so3(dx[:3]), dx[3:]) @ T
            if np.linalg.norm(dx) < 2e-5:
                break
    D = PT.odwr(T0) @ T                                     # poprawka w ukladzie czujnika
    return PT.log_so3(D[:3, :3]), D[:3, 3], float(m.mean()), float(np.sqrt(np.mean(r ** 2)))


def dociagnij(poz, czasy, surowe, ext=None, log=print, rundy=None, kubel=45.0, odstep=15.0, max_t=0.08, max_r=math.radians(0.8)):
    """poz: pozycje skanow po wyrownaniu. Zwraca (nowe pozycje skanow, raport)."""
    czasy = np.asarray(czasy, float); t_ = time.time()
    rundy = int(os.environ.get('L2_DOCIAG_RUNDY', '3')) if rundy is None else rundy
    kubel = float(os.environ.get('L2_DOCIAG_KUBEL', '') or kubel); odstep = float(os.environ.get('L2_DOCIAG_ODSTEP', '') or odstep)
    K = PT.klatki(poz, co_m=float(os.environ.get('L2_DOCIAG_CO_M', '0.7')))
    pod = podmapy_surowe(surowe, poz, czasy, K, ext, okno=0.6, wok=0.04, zasieg=9.0, co=2, log=lambda *a: None)
    tK = czasy[K]; pozK = [poz[k].copy() for k in K]; pozK0 = [T.copy() for T in pozK]
    nb = max(1, int(math.ceil((tK[-1] - tK[0]) / kubel))); gr = np.linspace(tK[0], tK[-1] + 1e-3, nb + 1)
    zakres = list(zip(gr[:-1], gr[1:])); kb = np.clip(np.searchsorted(gr, tK, side='right') - 1, 0, nb - 1)
    log(f'dociaganie: klatek {len(K)}, przedzialow czasu {nb} po {kubel:.0f} s, podmapy {time.time() - t_:.0f} s')
    rap = {'klatek': len(K), 'rundy': []}
    for runda in range(rundy):
        mapy = []
        for b in range(nb):
            cz = [PT.przeksztalc(pozK[i], pod[K[i]]) for i in np.flatnonzero(kb == b) if len(pod[K[i]])]
            if not cz:
                mapy.append(None); continue
            M = PT.Woksele(0.05); Pb = np.vstack(cz); M.dodaj(Pb, np.ones(len(Pb))); M = M.wynik()[0]
            if len(M) < 2000:
                mapy.append(None); continue
            tr, N, plas = PT.normalne(M)
            mapy.append((tr, M, N, plas < 0.06))
        _DC.clear(); _DC.update(K=K, pod=pod, tK=tK, poz=pozK, zakres=zakres, mapy=mapy, odstep=odstep, n_src=3000,
                                progi=(0.12, 0.07, 0.04), iter=5)
        wyn = _rownolegle(_dc_icp, range(len(K)), porcja=8)
        dw = np.zeros((len(K), 3)); dt = np.zeros((len(K), 3)); ok = np.zeros(len(K), bool)
        for i, w in enumerate(wyn):
            if w is None:
                continue
            a, b, udz, rm = w
            if np.linalg.norm(b) <= max_t and np.linalg.norm(a) <= max_r and udz > 0.35:
                dw[i], dt[i], ok[i] = a, b, True
        if ok.sum() < 5:
            log(f'  runda {runda + 1}: za malo dopasowan ({int(ok.sum())}) - koniec'); break
        # wygladzenie wzdluz trasy: mediana z 5 sasiednich przyjetych klatek; klatki bez dopasowania - polowa poprawki z sasiadow
        io = np.flatnonzero(ok)
        def wygl(v):
            g = np.array([np.median(v[io[max(0, j - 2):j + 3]], axis=0) for j in range(len(io))])
            return np.stack([np.interp(tK, tK[io], g[:, c]) for c in range(3)], 1)
        sw, st = wygl(dw), wygl(dt)
        waga = np.where(ok, 1.0, 0.5)[:, None]
        # daleko (> 20 s) od najblizszej dopasowanej klatki poprawka wygasa
        odl = np.abs(tK[:, None] - tK[io][None, :]).min(1); waga = waga * np.clip(1.0 - (odl - 5.0) / 15.0, 0.0, 1.0)[:, None]
        sw *= waga; st *= waga
        pozK = [T @ PT.T_z(_R(w_), t_v) for T, w_, t_v in zip(pozK, sw, st)]
        r_ = {'dopasowanych': int(ok.sum()), 'poprawka_mediana_mm': round(float(np.median(np.linalg.norm(dt[ok], axis=1))) * 1000, 1),
              'poprawka_p90_mm': round(float(np.percentile(np.linalg.norm(dt[ok], axis=1), 90)) * 1000, 1),
              'obrot_mediana_st': round(math.degrees(float(np.median(np.linalg.norm(dw[ok], axis=1)))), 3)}
        rap['rundy'].append(r_)
        log(f"  runda {runda + 1}: dopasowanych {r_['dopasowanych']}/{len(K)}, poprawka mediana {r_['poprawka_mediana_mm']} mm, p90 {r_['poprawka_p90_mm']} mm, obrot mediana {r_['obrot_mediana_st']} st.")
    _DC.clear()
    # laczna poprawka klatek -> wszystkie skany (uklad czujnika, interpolacja w czasie)
    D = [PT.odwr(a) @ b for a, b in zip(pozK0, pozK)]
    cw = np.array([PT.log_so3(d[:3, :3]) for d in D]); ct = np.array([d[:3, 3] for d in D])
    out = []
    for s_ in range(len(poz)):
        w = np.array([np.interp(czasy[s_], tK, cw[:, i]) for i in range(3)]); t = np.array([np.interp(czasy[s_], tK, ct[:, i]) for i in range(3)])
        out.append(poz[s_] @ PT.T_z(_R(w), t))
    zm = np.linalg.norm(ct, axis=1)
    rap.update(lacznie_mediana_mm=round(float(np.median(zm)) * 1000, 1), lacznie_max_mm=round(float(zm.max()) * 1000, 1), czas_s=round(time.time() - t_))
    log(f"dociaganie: laczna poprawka klatek mediana {rap['lacznie_mediana_mm']} mm, max {rap['lacznie_max_mm']} mm, czas {rap['czas_s']} s")
    return out, rap
