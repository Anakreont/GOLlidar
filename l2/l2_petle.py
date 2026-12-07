"""Zamykanie petli dla mapy z Unitree L2 (po Point-LIO, offline na Dellu).

    python l2_petle.py <wynik_pointlio.bag> <katalog_wyniku> [--bez-zapisu-chmury]

Wejscie: rosbag nagrany w czasie liczenia Point-LIO (l2_mapa.sh): /pointlio/odom (nav_msgs/Odometry, pozycja
w ukladzie mapy) i /pointlio/cloud_registered (sensor_msgs/PointCloud2, skan po filtrze w ukladzie mapy, znacznik =
koniec skanu) - nazwy z point_lio_unilidar (laserMapping.cpp); starsze nazwy FAST-LIO tez sa obslugiwane.

Kroki:
 1. kazdy skan wraca do ukladu czujnika (odwrotnosc pozycji z Point-LIO),
 2. klatki kluczowe co ~1 m / 15 st.: chmura z +-1 s trasy w ukladzie klatki (gestsza niz pojedynczy skan),
 3. kandydaci na petle: klatki blisko siebie w przestrzeni (< 5 m, |dz| < 1,5 m), a daleko po trasie (> 15 m),
 4. weryfikacja ICP punkt-plaszczyzna (3D), odrzucenie: slabe dopasowanie, za duza poprawka, degeneracja
    (dlugi gladki korytarz - ICP nie wie, gdzie jest wzdluz),
 5. graf pozycji 4 stopnie swobody (x, y, z, kurs): przechyly zostaja z Point-LIO (IMU zna kierunek grawitacji),
    odporna funkcja straty - pojedyncza falszywa petla nie wykrzywia calej mapy,
 6. poprawka rozlozona na wszystkie skany (interpolacja miedzy klatkami) -> nowa chmura,
 7. korekta dryfu w pionie z trasy (korekta_z, L2_KOREKTA_Z=0 wylacza) - podloga kondygnacji plaska.
Wynik: chmura.pcd (mapa z petlami), trasa.csv (po poprawkach), petle.json (liczby, poprawki), trasa.png (przed / po + petle).
Mapa bez petli (scans.pcd z Point-LIO) zostaje osobno - w przegladarce wybiera sie lepsza (porownanie z CAD).
"""
import argparse, json, math, os, sys
import numpy as np
from scipy.spatial import cKDTree
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

# ---------------------------------------------------------------------------------------------- geometria
def rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def kurs(R):
    return math.atan2(R[1, 0], R[0, 0])


def T_z(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; return T


def odwr(T):
    R, t = T[:3, :3], T[:3, 3]
    return T_z(R.T, -R.T @ t)


def kwat_R(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def przeksztalc(T, P):
    return P @ T[:3, :3].T + T[:3, 3]


def woksel(P, k):
    if len(P) == 0:
        return P
    q = np.floor(P / k).astype(np.int64)
    _, i = np.unique(q, axis=0, return_index=True)
    return P[np.sort(i)]


def exp_so3(w):
    th = np.linalg.norm(w)
    if th < 1e-12:
        return np.eye(3)
    k = w / th; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(th) * K + (1 - math.cos(th)) * K @ K


# ---------------------------------------------------------------------------------------------- ICP 3D
def normalne(P, k=12):
    tr = cKDTree(P)
    _, idx = tr.query(P, k=min(k, len(P)))
    Q = P[idx] - P[idx].mean(1, keepdims=True)
    C = np.einsum('nki,nkj->nij', Q, Q)
    w, v = np.linalg.eigh(C)
    n = v[:, :, 0]
    plas = w[:, 0] / np.maximum(w.sum(1), 1e-12)                      # 0 = idealna plaszczyzna
    return tr, n, plas


WSPOLNA = os.environ.get('L2_PETLE_STARE', '0') != '1'          # 0 = nowe progi i dopasowanie (2.12), 1 = jak dawniej
OKNO_KLATKI = 2.0 if WSPOLNA else 1.0
KANDYDATOW = 3 if WSPOLNA else 1


def icp(src, dst, T0, iters=40, progi=(0.6, 0.3, 0.15, 0.08), prep=None, src_iter=None, pelne=False):
    """ICP punkt-plaszczyzna src -> dst od T0. Zwraca (T, fitness, rmse, min_wart_wlasna_translacji);
    pelne=True: dodatkowo macierz 6x6 J'WJ / N z ostatniej iteracji (kolejnosc: obrot 3, przesuniecie 3; uklad dst,
    poprawka z lewej: T <- exp(dx) T) - z niej waga petli w grafie (6.12.2026).
    prep = normalne(dst) policzone wczesniej (ta sama podmapa jest celem wielu dopasowan)."""
    tr, N, plas = prep if prep is not None else normalne(dst)
    dobre = plas < 0.08
    T = T0.copy(); H = np.eye(6)
    for etap, dmax in enumerate(progi):
        for _ in range(iters // len(progi)):
            P = przeksztalc(T, src if src_iter is None else src_iter)    # src_iter: podzbior do iteracji (ocena na calym src)
            d, i = tr.query(P, distance_upper_bound=dmax)
            m = np.isfinite(d)
            m[m] &= dobre[i[m]]
            if m.sum() < 30:
                return (T, 0.0, 1.0, 0.0, None) if pelne else (T, 0.0, 1.0, 0.0)
            p, q, n = P[m], dst[i[m]], N[i[m]]
            r = ((p - q) * n).sum(1)
            J = np.hstack([np.cross(p, n), n])
            w = 1.0 / np.maximum(1.0, np.abs(r) / 0.03)                  # Huber
            H = J.T @ (J * w[:, None]); g = J.T @ (w * r)
            dx = -np.linalg.solve(H + 1e-6 * np.eye(6), g)
            dT = T_z(exp_so3(dx[:3]), dx[3:])
            T = dT @ T
            if np.linalg.norm(dx) < 1e-5:
                break
    P = przeksztalc(T, src)
    d, i = tr.query(P, distance_upper_bound=0.5)
    m = d < 0.1
    if WSPOLNA:
        # 2.12: dopasowanie na czesci wspolnej (punkty src majace dst w promieniu 0,5 m) - klatki z dwoch przejsc
        # widza rozne fragmenty (L2 360 st., kilka metrow obok), wiec udzial wszystkich punktow zanizal wynik
        # (16:28: 181 z 198 kandydatow odrzuconych za 'dopasowanie')
        wsp = np.isfinite(d)
        fit = float(m.sum() / max(1, wsp.sum())) if wsp.sum() > max(200, 0.15 * len(src)) else 0.0
    else:
        fit = float(m.mean())
    rmse = float(np.sqrt(np.mean(d[m] ** 2))) if m.any() else 1.0
    Ht = H[3:, 3:] / max(1, len(src) if src_iter is None else len(src_iter))
    ev = float(np.linalg.eigvalsh(Ht)[0])
    if pelne:
        return T, fit, rmse, ev, H / max(1, len(src) if src_iter is None else len(src_iter))
    return T, fit, rmse, ev


# ---------------------------------------------------------------------------------------------- klatki kluczowe
def klatki(poz, co_m=1.0, co_st=15.0):
    out = [0]
    for i in range(1, len(poz)):
        a = poz[out[-1]]; b = poz[i]
        if np.linalg.norm(b[:3, 3] - a[:3, 3]) >= co_m or abs(math.degrees(kurs(odwr(a) @ b))) >= co_st:
            out.append(i)
    return out


def chmura_klatki(k, poz, skany, czasy, okno=None, wok=0.08):
    okno = OKNO_KLATKI if okno is None else okno
    Tk = odwr(poz[k]); t0 = czasy[k]; czesci = []
    for s in range(len(skany)):
        if abs(czasy[s] - t0) <= okno:
            czesci.append(przeksztalc(Tk @ poz[s], skany[s]))
    return woksel(np.vstack(czesci), wok) if czesci else np.zeros((0, 3))


# ---------------------------------------------------------------------------------------------- graf 4-DoF
def graf(pozK, odo, petle, s_odo_t=0.02, s_odo_a=math.radians(0.3), s_pet_t=0.05, s_pet_a=math.radians(0.5)):
    """pozK: pozycje klatek (4x4, Point-LIO). odo/petle: [(i, j, T_ij)]. Zwraca nowe pozycje 4x4."""
    n = len(pozK)
    Rrp = [rot_z(-kurs(T[:3, :3])) @ T[:3, :3] for T in pozK]           # przechyly bez kursu (stale)
    x0 = np.array([[T[0, 3], T[1, 3], T[2, 3], kurs(T[:3, :3])] for T in pozK]).ravel()
    kr = [(i, j, T, s_odo_t * (1 + np.linalg.norm(T[:3, 3])), s_odo_a, False) for i, j, T in odo] + \
         [(i, j, T, s_pet_t, s_pet_a, True) for i, j, T in petle]

    def poza(x, i):
        return T_z(rot_z(x[4 * i + 3]) @ Rrp[i], x[4 * i:4 * i + 3])

    def res(x):
        r = [(x[:4] - x0[:4]) * 1e3]                                      # pierwsza klatka nieruchoma
        for i, j, Tm, st, sa, _ in kr:
            E = odwr(Tm) @ odwr(poza(x, i)) @ poza(x, j)
            r.append(np.r_[E[:3, 3] / st, kurs(E[:3, :3]) / sa])
        return np.concatenate(r)

    S = lil_matrix((4 + 4 * len(kr), 4 * n), dtype=int)
    S[:4, :4] = 1
    for e, (i, j, *_r) in enumerate(kr):
        S[4 + 4 * e:8 + 4 * e, 4 * i:4 * i + 4] = 1; S[4 + 4 * e:8 + 4 * e, 4 * j:4 * j + 4] = 1
    wyn = least_squares(res, x0, jac_sparsity=S, loss='soft_l1', f_scale=3.0, x_scale='jac', max_nfev=200)
    x = wyn.x
    # ktore petle zostaly "odrzucone" przez odporna strate (duzy blad po optymalizacji)
    r = res(x)[4:].reshape(-1, 4)
    odrz = [bool(np.abs(r[e]).max() > 6) for e in range(len(kr)) if kr[e][5]]
    return [poza(x, i) for i in range(n)], odrz


# ---------------------------------------------------------------------------------------------- calosc
def zamknij_petle(poz, skany, czasy, log=print, min_trasa=15.0, max_odl=5.0):
    """poz: pozycje skanow (4x4, uklad mapy), skany: punkty w ukladzie czujnika, czasy [s].
    Zwraca (nowe pozycje skanow, raport)."""
    K = klatki(poz)
    trasa = np.r_[0, np.cumsum(np.linalg.norm(np.diff(np.array([T[:3, 3] for T in poz]), axis=0), axis=1))]
    log(f'skanow {len(poz)}, klatek kluczowych {len(K)}, trasa {trasa[-1]:.0f} m')
    chm = {}
    def ch(k):
        if k not in chm:
            chm[k] = chmura_klatki(k, poz, skany, czasy)
        return chm[k]
    pK = np.array([poz[k][:3, 3] for k in K])
    odo = [(a, a + 1, odwr(poz[K[a]]) @ poz[K[a + 1]]) for a in range(len(K) - 1)]
    petle, kand, odrzucone = [], 0, {'dopasowanie': 0, 'degeneracja': 0, 'poprawka': 0}
    ostatnia = -10**9
    tr = cKDTree(pK[:, :2])
    for b in range(len(K)):
        if trasa[K[b]] - ostatnia < 3.0:                                  # nie czesciej niz co 3 m trasy
            continue
        bl = [a for a in tr.query_ball_point(pK[b, :2], max_odl)
              if trasa[K[b]] - trasa[K[a]] > min_trasa and abs(pK[a, 2] - pK[b, 2]) < 1.5]
        if not bl:
            continue
        kand += 1
        najl = None                                                       # kilka najblizszych klatek, najlepsze ICP
        for a in sorted(bl, key=lambda a: np.linalg.norm(pK[a] - pK[b]))[:KANDYDATOW]:
            T0 = odwr(poz[K[a]]) @ poz[K[b]]
            T, fit, rmse, ev = icp(ch(K[b]), ch(K[a]), T0)
            if najl is None or (fit, -rmse) > (najl[2], -najl[3]):
                najl = (a, T0, fit, rmse, ev, T)
        a, T0, fit, rmse, ev, T = najl
        dT = odwr(T0) @ T
        popr_t, popr_a = np.linalg.norm(dT[:3, 3]), abs(math.degrees(kurs(dT[:3, :3])))
        if fit < 0.45 or rmse > 0.06:
            odrzucone['dopasowanie'] += 1; continue
        if ev < 0.02:
            odrzucone['degeneracja'] += 1; continue
        if popr_t > 3.0 or popr_a > 15:
            odrzucone['poprawka'] += 1; continue
        petle.append((a, b, T, dict(fit=round(fit, 2), rmse_mm=round(rmse * 1000, 1), poprawka_cm=round(popr_t * 100, 1),
                                    poprawka_st=round(popr_a, 2), trasa_m=round(trasa[K[b]] - trasa[K[a]], 1))))
        ostatnia = trasa[K[b]]
    log(f'kandydatow {kand}, petli przyjetych {len(petle)}, odrzuconych {odrzucone}')
    raport = dict(skanow=len(poz), klatek=len(K), trasa_m=round(float(trasa[-1]), 1), kandydatow=kand,
                  petli=len(petle), odrzucone=odrzucone, petle=[p[3] for p in petle])
    if not petle:
        raport['uwaga'] = 'brak petli - mapa bez zmian'
        return poz, raport
    nowe, odrz = graf([poz[k] for k in K], odo, [(a, b, T) for a, b, T, _ in petle])
    for p, o in zip(raport['petle'], odrz):
        p['odrzucona_w_grafie'] = o
    # poprawka kazdego skanu: interpolacja (czas) poprawek sasiednich klatek
    C = [n @ odwr(poz[k]) for n, k in zip(nowe, K)]
    tK = np.array([czasy[k] for k in K])
    dA = np.unwrap([kurs(c[:3, :3]) for c in C]); dT = np.array([c[:3, 3] for c in C])
    wyn = []
    for s in range(len(poz)):
        a_ = np.interp(czasy[s], tK, dA); t_ = np.array([np.interp(czasy[s], tK, dT[:, i]) for i in range(3)])
        wyn.append(T_z(rot_z(a_), t_) @ poz[s])
    zm = [np.linalg.norm(w[:3, 3] - p[:3, 3]) for w, p in zip(wyn, poz)]
    raport['max_przesuniecie_trasy_cm'] = round(float(max(zm)) * 100, 1)
    raport['srednie_przesuniecie_trasy_cm'] = round(float(np.mean(zm)) * 100, 1)
    log(f"trasa poprawiona: srednio {raport['srednie_przesuniecie_trasy_cm']} cm, max {raport['max_przesuniecie_trasy_cm']} cm")
    raport['_klatki'] = K; raport['_petle_ij'] = [(K[a], K[b]) for a, b, _, _ in petle]
    return wyn, raport


# ---------------------------------------------------------------------------------------------- przechyl z sufitu/podlogi
def _plaszczyzna_pozioma(Q, pas=0.08, min_pkt=300, min_pole=2.0):
    """Najwieksza prawie pozioma plaszczyzna w Q (uklad mapy, wzgledem czujnika): pik histogramu z, pas +-8 cm,
    dopasowanie z = a x + b y + c z odrzucaniem odstajacych. Zwraca (a, b, pole_m2) albo None."""
    if len(Q) < min_pkt:
        return None
    h, e = np.histogram(Q[:, 2], bins=np.arange(Q[:, 2].min(), Q[:, 2].max() + 0.02, 0.02))
    if len(h) < 3:
        return None
    h = np.convolve(h, [1, 2, 1], 'same')
    zc = e[int(np.argmax(h))] + 0.01
    M = Q[np.abs(Q[:, 2] - zc) < pas]
    if len(M) < min_pkt:
        return None
    A = np.c_[M[:, 0], M[:, 1], np.ones(len(M))]
    for _ in range(4):
        w, *_ = np.linalg.lstsq(A, M[:, 2], rcond=None)
        r = M[:, 2] - A @ w
        ok = np.abs(r) < max(0.02, 2.5 * 1.4826 * np.median(np.abs(r)))
        if ok.sum() < min_pkt:
            return None
        A, M = A[ok], M[ok]
    pole = len(np.unique(np.floor(M[:, :2] / 0.1).astype(np.int64), axis=0)) * 0.01
    if pole < min_pole:
        return None
    return float(w[0]), float(w[1]), pole, float(w[2])


def korekta_przechylu(poz, skany, czasy, log=print, co_s=1.0, okno=1.5, zasieg=4.5, max_st=3.0, wygl=5):
    """Dryf przechylu (roll/pitch) Point-LIO: sufit (L2 widzi go najlepiej) i podloga w otoczeniu operatora powinny byc
    poziome. Co 1 s: skany z +-1,5 s w ukladzie mapy, plaszczyzna sufitu (0,4-3 m nad glowica) i podlogi (0,8-2,4 m
    pod nia, 1-4,5 m od niej), ich spadek = blad przechylu w tej chwili. Sufit i podloga musza sie zgadzac (< 0,5 st.),
    inaczej brany sufit (podloga czesto zaslonieta meblami). Skosy dachu (> 3 st.) i schody pomijane. Szereg
    wygladzany (mediana z 5), interpolowany na kazdy skan; skan obracany wokol wlasnego srodka (pozycja bez zmian).
    Wylaczenie: L2_PRZECHYL=0."""
    tpos = np.array([T[:3, 3] for T in poz])
    t0, t1 = czasy[0], czasy[-1]
    probki = []
    for tc in np.arange(t0 + okno, t1 - okno + 1e-6, co_s):
        idx = np.flatnonzero(np.abs(czasy - tc) <= okno)[::2]
        if len(idx) < 3:
            continue
        p0 = tpos[idx[len(idx) // 2]]
        Q = woksel(np.vstack([przeksztalc(poz[i], skany[i]) for i in idx]), 0.06) - p0
        d = np.hypot(Q[:, 0], Q[:, 1])
        wyn = []
        for m, waga in (((Q[:, 2] > 0.4) & (Q[:, 2] < 3.0) & (d < zasieg), 1.0),
                        ((Q[:, 2] < -0.8) & (Q[:, 2] > -2.4) & (d > 1.0) & (d < zasieg), 0.7)):
            pl = _plaszczyzna_pozioma(Q[m])
            if pl and math.degrees(math.atan(math.hypot(pl[0], pl[1]))) < max_st:
                wyn.append((pl[0], pl[1], pl[2] * waga))
            else:
                wyn.append(None)
        suf, podl = wyn
        if suf and podl:
            if math.degrees(math.hypot(suf[0] - podl[0], suf[1] - podl[1])) < 0.5:
                W = suf[2] + podl[2]
                probki.append((tc, (suf[0] * suf[2] + podl[0] * podl[2]) / W, (suf[1] * suf[2] + podl[1] * podl[2]) / W, 2))
            else:
                probki.append((tc, suf[0], suf[1], 1))
        elif suf:
            probki.append((tc, suf[0], suf[1], 1))
        elif podl:
            probki.append((tc, podl[0], podl[1], 0))
    if len(probki) < 10:
        return poz, {'uwaga': f'za malo plaskich sufitow/podlog ({len(probki)}) - bez korekty przechylu'}
    A = np.array(probki)
    from scipy.ndimage import median_filter
    ax = median_filter(A[:, 1], wygl, mode='nearest'); ay = median_filter(A[:, 2], wygl, mode='nearest')
    gx, gy = np.interp(czasy, A[:, 0], ax), np.interp(czasy, A[:, 0], ay)
    wyn = []
    for T, a, b in zip(poz, gx, gy):
        n = np.array([-a, -b, 1.0]); n /= np.linalg.norm(n)            # normalna plaszczyzny -> pion
        k = np.cross(n, [0, 0, 1.0]); s = np.linalg.norm(k)
        Rc = exp_so3(k / s * math.asin(min(1.0, s))) if s > 1e-9 else np.eye(3)
        T2 = T.copy(); T2[:3, :3] = Rc @ T[:3, :3]; wyn.append(T2)
    kat = np.degrees(np.arctan(np.hypot(gx, gy)))
    raport = {'probek': len(probki), 'z_sufitu_i_podlogi': int((A[:, 3] == 2).sum()), 'z_sufitu': int((A[:, 3] == 1).sum()),
              'z_podlogi': int((A[:, 3] == 0).sum()), 'przechyl_sredni_st': round(float(kat.mean()), 2),
              'przechyl_max_st': round(float(kat.max()), 2)}
    log(f"korekta przechylu: {len(probki)} probek (sufit+podloga {raport['z_sufitu_i_podlogi']}, sufit {raport['z_sufitu']}, "
        f"podloga {raport['z_podlogi']}), poprawka srednio {raport['przechyl_sredni_st']} st., max {raport['przechyl_max_st']} st.")
    return wyn, raport


def korekta_sufitu(poz, skany, czasy, log=print, co_s=1.0, okno=1.5, zasieg=3.5, pas=0.35, wygl=5, min_pokrycie=0.5):
    """Wysokosc trasy wzgledem SUFITU (2.12.2026, zalecenie 2 po walidacji domu). Sufit kondygnacji jest jedna pozioma
    plaszczyzna i L2 widzi go caly czas; w mapie mial jednak fale 5-18 cm (podloga korytarza wyzej niz w pokojach), bo
    korekta_z zakladala stala wysokosc glowicy nad podloga (L2 w rece - nieprawda) i tylko wygladzala w oknie czasu.
    Co 1 s: skany z +-1,5 s w ukladzie mapy, plaszczyzna sufitu nad glowica (do 3,5 m w poziomie) -> wysokosc sufitu
    w mapie zc(t). Poziomy odniesienia = skupiska zc (kondygnacje, >= 1 m od siebie); dz = zc - poziom, o tyle obnizany
    skan. Podloga (gdy widoczna) rozstrzyga: sufit przesuniety, a podloga nie -> to inny sufit (podwieszany, podciag),
    bez poprawki z sufitu. Probki dalej niz 35 cm od poziomu (skosy, schody, inne pomieszczenie) - poprawka interpolowana.
    Zwraca (pozy, raport); raport['pokrycie'] < 0.5 -> wywolujacy uzywa korekta_z. Wylaczenie: L2_SUFIT_Z=0."""
    from scipy.ndimage import median_filter
    tpos = np.array([T[:3, 3] for T in poz])
    t0, t1 = czasy[0], czasy[-1]
    pr = []
    tt = np.arange(t0 + okno, t1 - okno + 1e-6, co_s)
    for tc in tt:
        idx = np.flatnonzero(np.abs(czasy - tc) <= okno)[::2]
        if len(idx) < 3:
            continue
        p0 = tpos[idx[len(idx) // 2]]
        Q = woksel(np.vstack([przeksztalc(poz[i], skany[i]) for i in idx]), 0.06) - p0
        d = np.hypot(Q[:, 0], Q[:, 1])
        s_ = _plaszczyzna_pozioma(Q[(Q[:, 2] > 0.4) & (Q[:, 2] < 3.0) & (d < zasieg)])
        f_ = _plaszczyzna_pozioma(Q[(Q[:, 2] < -0.8) & (Q[:, 2] > -2.4) & (d > 1.0) & (d < 4.5)])
        ok = lambda pl: pl and math.degrees(math.atan(math.hypot(pl[0], pl[1]))) < 3.0
        pr.append((tc, p0[2] + s_[3] if ok(s_) else np.nan, p0[2] + f_[3] if ok(f_) else np.nan))
    if len(pr) < 20:
        return poz, {'uwaga': 'za malo probek sufitu - bez korekty', 'pokrycie': 0.0}
    A = np.array(pr); zc, zf = A[:, 1].copy(), A[:, 2]
    # prawdziwa zmiana sufitu (podwieszany, podciag, inne pomieszczenie) to SKOK wysokosci sufitu w 1-2 s, dryf Point-LIO
    # jest powolny - skoki 7-70 cm miedzy kolejnymi probkami odejmowane (sufit sprowadzony do jednego poziomu)
    skoki = 0; off = 0.0; ost = None
    for i in range(len(zc)):
        if not np.isfinite(zc[i]):
            continue
        if ost is not None and A[i, 0] - A[ost, 0] <= 3.0:
            d_ = A[i, 1] - A[ost, 1]
            if 0.07 < abs(d_) < 2 * pas:
                off += d_; skoki += 1
        ost = i; zc[i] -= off
    def poziomy(v):                                                    # skupiska wysokosci co najmniej 1 m od siebie
        v = v[np.isfinite(v)]
        if len(v) < 10:
            return []
        h, e = np.histogram(v, bins=np.arange(v.min() - 0.1, v.max() + 0.15, 0.05))
        hs = np.convolve(h, np.ones(5), 'same'); wyn = []
        for i in np.argsort(-hs):
            if hs[i] < max(8, 0.08 * len(v)):
                break
            c = e[i] + 0.025
            if all(abs(c - q) >= 1.0 for q in wyn):
                wyn.append(c)
        return [float(np.median(v[np.abs(v - c) < pas])) for c in wyn]
    Lf = poziomy(zf)
    df = np.full(len(A), np.nan)
    if Lf:
        for i in np.flatnonzero(np.isfinite(zf)):
            d_ = min((zf[i] - q for q in Lf), key=abs)
            if abs(d_) < pas:
                df[i] = d_
    fm = np.isfinite(df)
    # poziomy sufitu: tam, gdzie widac tez podloge - po odjeciu jej przesuniecia (wspolny uklad odniesienia z podloga;
    # inaczej sufit podwieszany w czesci pomieszczen przesuwal mediane sufitu wzgledem mediany podlogi)
    bz = fm & np.isfinite(zc)
    Ls = poziomy((zc - df)[bz]) if bz.sum() >= 15 else poziomy(zc)
    if not Ls:
        return poz, {'uwaga': 'brak plaskiego sufitu - bez korekty', 'pokrycie': 0.0}
    ds = np.full(len(A), np.nan)
    for i in np.flatnonzero(np.isfinite(zc)):
        d_ = min((zc[i] - q for q in Ls), key=abs)
        if abs(d_) < pas:
            ds[i] = d_
    dz = np.full(len(A), np.nan); zrodlo = np.zeros(len(A), int); inny = 0
    for i in np.flatnonzero(fm):
        if np.isfinite(ds[i]) and abs(ds[i] - df[i]) < 0.05:
            dz[i] = (ds[i] + df[i]) / 2; zrodlo[i] = 2
        else:
            dz[i] = df[i]; zrodlo[i] = 3; inny += int(np.isfinite(ds[i]))   # sufit lokalnie inny (podwieszany) - wierzymy podlodze
    tf = A[fm, 0]; vf = dz[fm]
    for i in np.flatnonzero(~fm & np.isfinite(ds)):                     # sam sufit: zgodny z podloga z poblizskich chwil albo brak podlogi
        if len(tf) and np.abs(tf - A[i, 0]).min() < 10.0:
            if abs(ds[i] - np.interp(A[i, 0], tf, vf)) > 0.06:
                inny += 1; continue
        dz[i] = ds[i]; zrodlo[i] = 1
    m = np.isfinite(dz)
    pokrycie = float(m.mean())
    if m.sum() < 10:
        return poz, {'uwaga': 'za malo zgodnych probek sufitu', 'pokrycie': pokrycie}
    dzm = dz.copy(); dzm[m] = median_filter(dz[m], wygl, mode='nearest')
    dzs = np.interp(czasy, A[m, 0], dzm[m])
    wyn = []
    for T, d in zip(poz, dzs):
        T2 = T.copy(); T2[2, 3] -= d; wyn.append(T2)
    raport = {'probek': int(len(A)), 'pokrycie': round(pokrycie, 2), 'poziomy_sufitu': [round(q, 2) for q in sorted(Ls)],
              'poziomy_podlogi': [round(q, 2) for q in sorted(Lf)], 'z_sufitu': int((zrodlo == 1).sum()),
              'z_sufitu_i_podlogi': int((zrodlo == 2).sum()), 'inny_sufit': int(inny), 'skoki_sufitu': int(skoki),
              'rozrzut_sufitu_przed_cm': round(float(np.percentile(dz[m], 95) - np.percentile(dz[m], 5)) * 100, 1),
              'poprawka_z_srednia_cm': round(float(np.abs(dzs).mean()) * 100, 1), 'poprawka_z_max_cm': round(float(np.abs(dzs).max()) * 100, 1)}
    log(f"korekta wysokosci z sufitu: {raport['probek']} probek, pokrycie {raport['pokrycie']}, sufit {raport['poziomy_sufitu']}, "
        f"rozrzut przed {raport['rozrzut_sufitu_przed_cm']} cm (5-95 %), poprawka srednio {raport['poprawka_z_srednia_cm']} cm, "
        f"max {raport['poprawka_z_max_cm']} cm; sufit+podloga {raport['z_sufitu_i_podlogi']}, sam sufit {raport['z_sufitu']}, inny sufit {inny}")
    return wyn, raport


def korekta_poziomu(poz, skany, czasy, log=print, co_s=1.0, okno=1.5, zasieg=3.5, min_pokrycie=0.5):
    """Wysokosc trasy z LOKALNYCH odleglosci czujnika od podlogi i sufitu (3.12.2026, po uwadze Piotra "poziom trzyma
    slabo": nagranie 07:41 - sufit i podloga parteru wznosily sie o 48 cm na 8 m przy schodach).
    korekta_sufitu porownywala wysokosc sufitu W MAPIE z poziomem kondygnacji i poprawiala tylko odchylki do 35 cm; skoki
    7-70 cm brala za inny sufit. Przy dryfie SLAM 0,5-1,2 m (schody) duza czesc probek zostawala bez poprawki.
    Tu dryf mapy nie ma znaczenia: co 1 s z punktow +-1,5 s mierzona jest odleglosc czujnika od plaskiej podlogi (hf) i od
    plaskiego sufitu (hc) - obie sa pomiarem lokalnym. Kondygnacja = skupisko wysokosci trasy; jej wysokosc w swietle
    H = najczestsza suma hc + hf. Prawdziwa wysokosc czujnika nad podloga kondygnacji: hf (gdy podloga widoczna i sufit
    potwierdza: hc + hf = H), H - hc (sam sufit) albo hf (sama podloga); probka przyjmowana, gdy zgadza sie z poprzednia
    (czlowiek nie zmienia wysokosci glowicy o wiecej niz ok. 25 cm/s; sufit podwieszany, stol czy lozko daja skok).
    Poprawka = wysokosc trasy - (poziom podlogi kondygnacji + wysokosc czujnika nad podloga); miedzy probkami i na schodach
    interpolowana. Zwraca (pozy, raport) jak korekta_sufitu. Wylaczenie: L2_POZIOM_LOK=0."""
    from scipy.ndimage import median_filter
    tpos = np.array([T[:3, 3] for T in poz])
    t0, t1 = czasy[0], czasy[-1]
    pr = []
    for tc in np.arange(t0 + okno, t1 - okno + 1e-6, co_s):
        idx = np.flatnonzero(np.abs(czasy - tc) <= okno)[::2]
        if len(idx) < 3:
            continue
        p0 = tpos[idx[len(idx) // 2]]
        Q = woksel(np.vstack([przeksztalc(poz[i], skany[i]) for i in idx]), 0.06) - p0
        d = np.hypot(Q[:, 0], Q[:, 1])
        s_ = _plaszczyzna_pozioma(Q[(Q[:, 2] > 0.4) & (Q[:, 2] < 3.0) & (d < zasieg)])
        f_ = _plaszczyzna_pozioma(Q[(Q[:, 2] < -0.8) & (Q[:, 2] > -2.4) & (d > 1.0) & (d < 4.5)])
        ok = lambda pl: pl and math.degrees(math.atan(math.hypot(pl[0], pl[1]))) < 4.0
        pr.append((czasy[idx[len(idx) // 2]], p0[2], s_[3] if ok(s_) else np.nan, -f_[3] if ok(f_) else np.nan))
    if len(pr) < 20:
        return poz, {'uwaga': 'za malo probek - bez korekty poziomu', 'pokrycie': 0.0}
    A = np.array(pr); tt, zt, hc, hf = A.T
    # kondygnacje: skupiska wysokosci trasy (>= 1,8 m od siebie), przypisanie do najblizszego
    h, e = np.histogram(zt, bins=np.arange(zt.min() - 0.5, zt.max() + 0.75, 0.25))
    hs = np.convolve(h, np.ones(5), 'same'); lv = []
    for i in np.argsort(-hs):
        if hs[i] < max(8, 0.10 * len(zt)):
            break
        c = float(np.median(zt[np.abs(zt - (e[i] + 0.125)) < 0.75]))
        if all(abs(c - q) >= 1.8 for q in lv):
            lv.append(c)
    if not lv:
        return poz, {'uwaga': 'brak poziomow trasy', 'pokrycie': 0.0}
    lv = np.array(sorted(lv)); kd = np.argmin(np.abs(zt[:, None] - lv[None, :]), 1)
    kd = np.where(np.abs(zt - lv[kd]) < 1.3, kd, -1)                    # schody: daleko od kazdego poziomu
    dz = np.full(len(A), np.nan); zrodlo = np.zeros(len(A), int); opis = []
    for k in range(len(lv)):
        m = kd == k
        oba = m & np.isfinite(hc) & np.isfinite(hf)
        if oba.sum() >= 5:
            Hh, He = np.histogram((hc + hf)[oba], bins=np.arange(1.8, 4.5, 0.04))
            Hs = np.convolve(Hh, np.ones(3), 'same'); Hk = He[int(np.argmax(Hs))] + 0.02
            Hk = float(np.median((hc + hf)[oba & (np.abs(hc + hf - Hk) < 0.08)]))
        else:
            Hk = None
        # wysokosc czujnika nad podloga: kandydaci kazdej probki
        hz = np.full(len(A), np.nan); pew = np.zeros(len(A), int)
        for i in np.flatnonzero(m):
            if np.isfinite(hc[i]) and np.isfinite(hf[i]) and Hk is not None and abs(hc[i] + hf[i] - Hk) < 0.06:
                hz[i] = (hf[i] + Hk - hc[i]) / 2; pew[i] = 2                # podloga i zwykly sufit - pewne
            elif np.isfinite(hf[i]):
                hz[i] = hf[i]; pew[i] = 1
            elif np.isfinite(hc[i]) and Hk is not None:
                hz[i] = Hk - hc[i]; pew[i] = 1
        if Hk is None:                                                   # podlogi prawie nie widac (L2 w rece): sam sufit -
            hz[:] = np.nan; pew[:] = 0                                   # wysokosc liczona od sufitu (znak bez znaczenia)
            ms = m & np.isfinite(hc); hz[ms] = -hc[ms]; pew[ms] = 1
        # probki pewne przyjmowane zawsze; niepewne tylko gdy zgodne z sasiednia przyjeta (ciaglosc wysokosci glowicy)
        przyj = pew == 2
        if przyj.sum() < 3:                                              # brak pewnych: mediana jako punkt zaczepienia
            if np.isfinite(hz[m]).sum() < 5:
                continue
            med = float(np.nanmedian(hz[m])); przyj = m & np.isfinite(hz) & (np.abs(hz - med) < 0.15)
        for kier in (1, -1):
            ost = None
            for i in (np.flatnonzero(m) if kier == 1 else np.flatnonzero(m)[::-1]):
                if przyj[i]:
                    ost = i; continue
                if ost is not None and pew[i] == 1 and abs(hz[i] - hz[ost]) < 0.08 + 0.05 * abs(tt[i] - tt[ost]) and abs(tt[i] - tt[ost]) < 8.0:
                    przyj[i] = True; ost = i
        if przyj.sum() < 3:
            continue
        # poziom podlogi kondygnacji w mapie: mediana (wysokosc trasy - wysokosc nad podloga) - sam wybor poziomu
        # odniesienia nie zmienia ksztaltu mapy, tylko jej polozenie w pionie
        Lf = float(np.median((zt - hz)[przyj]))
        dz[przyj] = (zt - hz - Lf)[przyj]; zrodlo[przyj] = pew[przyj]
        opis.append({'trasa_z': round(float(lv[k]), 2), 'podloga': round(Lf, 2), 'H': None if Hk is None else round(Hk, 3),
                     'probek': int(m.sum()), 'przyjetych': int(przyj.sum()), 'pewnych': int((pew[m] == 2).sum())})
    m = np.isfinite(dz)
    pokrycie = float(m.sum() / max(1, (kd >= 0).sum()))
    if m.sum() < 10:
        return poz, {'uwaga': 'za malo zgodnych probek', 'pokrycie': pokrycie}
    dzm = dz.copy(); dzm[m] = median_filter(dz[m], 3, mode='nearest')
    dzs = np.interp(czasy, tt[m], dzm[m])
    wyn = []
    for T, d_ in zip(poz, dzs):
        T2 = T.copy(); T2[2, 3] -= d_; wyn.append(T2)
    raport = {'probek': int(len(A)), 'pokrycie': round(pokrycie, 2), 'kondygnacje': opis,
              'rozrzut_przed_cm': round(float(np.percentile(dz[m], 95) - np.percentile(dz[m], 5)) * 100, 1),
              'poprawka_z_srednia_cm': round(float(np.abs(dzs).mean()) * 100, 1), 'poprawka_z_max_cm': round(float(np.abs(dzs).max()) * 100, 1)}
    log(f"korekta poziomu (lokalna): {raport['probek']} probek, pokrycie {raport['pokrycie']}, kondygnacje {opis}, "
        f"rozrzut przed {raport['rozrzut_przed_cm']} cm, poprawka srednio {raport['poprawka_z_srednia_cm']} cm, max {raport['poprawka_z_max_cm']} cm")
    return wyn, raport


# ---------------------------------------------------------------------------------------------- korekta Z z trasy
def korekta_z(poz, czasy, log=print, okno_wygl=float(os.environ.get("L2_KOREKTA_Z_OKNO", "90")), v_schody=0.08, min_schody=0.5, min_odc=10.0, max_dz=1.0):
    """Dryf w pionie z trasy: na jednej kondygnacji glowica L2 jest na stalej wysokosci nad podloga (plecak; L2 w reku
    - w przyblizeniu), wiec powolne zmiany wysokosci trasy w obrebie kondygnacji to dryf Point-LIO, nie teren.
    Odcinki plaskie (poza schodami) laczone w poziomy (< 1 m roznicy), poziom odniesienia = mediana wysokosci;
    dz(t) = wygladzona (20 s) roznica, na schodach interpolowana w czasie. Kazdy skan przesuwany o -dz.
    Wylaczenie: L2_KOREKTA_Z=0. Uwaga: splaszcza tez prawdziwe stopnie w podlodze i teren na zewnatrz.
    2.12 (20:19, L2 w rece): okno 20 s lapalo ruchy reki (pokoj/korytarz) jako dryf -> podloga w korytarzu wyzej,
    w pokojach nizej. Okno 90 s (L2_KOREKTA_Z_OKNO) zostawia tylko powolny dryf Point-LIO."""
    from scipy.ndimage import median_filter, uniform_filter1d, label
    t0 = czasy[0]; z = np.array([T[2, 3] for T in poz])
    if czasy[-1] - t0 < 60:
        return poz, {'uwaga': 'nagranie krotsze niz 60 s - bez korekty Z'}
    tg = np.arange(t0, czasy[-1], 0.1); zg = np.interp(tg, czasy, z)
    zs = median_filter(zg, 31, mode='nearest')                                   # 3 s - bez kolysania glowy
    k = 25; v = np.zeros_like(zs); v[k:-k] = (zs[2 * k:] - zs[:-2 * k]) / 5.0     # predkosc pionowa z +-2,5 s
    ruch = np.abs(v) > v_schody
    schody = np.zeros_like(ruch)
    lab, n = label(ruch)
    for i in range(1, n + 1):
        idx = np.flatnonzero(lab == i)
        if np.ptp(zs[idx]) >= min_schody:
            a, b = max(0, idx[0] - 20), min(len(zs), idx[-1] + 21)                 # +-2 s zapasu
            schody[a:b] = True
    plas, n = label(~schody)
    poziomy, przyp = [], np.full(len(zs), -1)
    for i in range(1, n + 1):
        idx = np.flatnonzero(plas == i)
        if len(idx) * 0.1 < min_odc:
            continue
        m = float(np.median(zs[idx]))
        j = next((j for j, p in enumerate(poziomy) if abs(p['z'] - m) < 1.0), None)
        if j is None:
            poziomy.append({'z': m, 'idx': []}); j = len(poziomy) - 1
        poziomy[j]['idx'].append(idx); przyp[idx] = j
    if not poziomy:
        return poz, {'uwaga': 'brak plaskich odcinkow trasy - bez korekty Z'}
    for p in poziomy:
        p['ref'] = float(np.median(zs[np.concatenate(p['idx'])]))
    dz = np.full(len(zs), np.nan); ok = przyp >= 0
    dz[ok] = zs[ok] - np.array([poziomy[j]['ref'] for j in przyp[ok]])
    w = int(okno_wygl / 0.1) | 1
    for i in range(1, n + 1):                                                    # wygladzanie w obrebie odcinka
        idx = np.flatnonzero((plas == i) & ok)
        if len(idx) > 3:
            d = median_filter(dz[idx], min(w, len(idx) | 1), mode='nearest')
            dz[idx] = uniform_filter1d(d, min(w, len(idx)), mode='nearest')
    dz = np.interp(tg, tg[ok], dz[ok])                                           # schody i krotkie odcinki
    dz = np.clip(dz, -max_dz, max_dz)
    dzs = np.interp(czasy, tg, dz)
    wyn = []
    for T, d in zip(poz, dzs):
        T2 = T.copy(); T2[2, 3] -= d; wyn.append(T2)
    zakres = [round(float((zs[np.concatenate(p['idx'])].max() - zs[np.concatenate(p['idx'])].min()) * 100)) for p in poziomy]
    raport = {'poziomow': len(poziomy), 'poziomy_z': [round(p['ref'], 2) for p in poziomy],
              'rozrzut_wysokosci_przed_cm': zakres, 'poprawka_z_max_cm': round(float(np.abs(dzs).max()) * 100, 1),
              'poprawka_z_srednia_cm': round(float(np.abs(dzs).mean()) * 100, 1),
              'schody_s': round(float(schody.sum()) * 0.1)}
    log(f"korekta Z: {len(poziomy)} poziom(y) {raport['poziomy_z']}, rozrzut przed {zakres} cm, "
        f"poprawka srednio {raport['poprawka_z_srednia_cm']} cm, max {raport['poprawka_z_max_cm']} cm, schody {raport['schody_s']} s")
    return wyn, raport


# ---------------------------------------------------------------------------------------------- gesta chmura z surowych skanow
def log_so3(R):
    c = max(-1.0, min(1.0, (np.trace(R) - 1) / 2)); th = math.acos(c)
    if th < 1e-9:
        return np.zeros(3)
    return th / (2 * math.sin(th)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def _obroc_wektorowo(W, P):
    """Obrot punktow P (N x 3) o wektory obrotu W (N x 3), wzor Rodriguesa - bez petli."""
    th = np.linalg.norm(W, axis=1)
    k = W / np.maximum(th, 1e-12)[:, None]
    c, s = np.cos(th)[:, None], np.sin(th)[:, None]
    return P * c + np.cross(k, P) * s + k * (np.einsum('ij,ij->i', k, P) * (1 - c[:, 0]))[:, None]


class Woksele:
    """Zbieranie punktow w wokselach: SREDNIA wazona polozen i liczba trafien (dawniej: pierwszy punkt komorki, czyli
    pelny szum pojedynczego pomiaru). Waga maleje z odlegloscia pomiaru - blad kata pozycji rosnie z zasiegiem."""
    def __init__(self, wok, co=3_000_000):
        self.wok = wok; self.co = co; self.buf = []; self.nbuf = 0; self.cz = []

    @staticmethod
    def _zlacz(K, S, W, N):
        u, inv = np.unique(K, return_inverse=True)
        S2 = np.stack([np.bincount(inv, S[:, i], len(u)) for i in range(3)], 1)
        return u, S2, np.bincount(inv, W, len(u)), np.bincount(inv, N, len(u))

    def dodaj(self, P, w):
        q = np.floor(P / self.wok).astype(np.int64) + (1 << 20)
        K = (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]
        self.buf.append((K, P * w[:, None], w, np.ones(len(P)))); self.nbuf += len(P)
        if self.nbuf >= self.co:
            self._zrzut()

    def _zrzut(self):
        if self.buf:
            self.cz.append(self._zlacz(*[np.concatenate([b[i] for b in self.buf]) for i in range(4)]))
            self.buf = []; self.nbuf = 0
        if len(self.cz) > 8:
            self.cz = [self._zlacz(*[np.concatenate([b[i] for b in self.cz]) for i in range(4)])]

    def wynik(self):
        self._zrzut()
        if not self.cz:
            return np.zeros((0, 3)), np.zeros(0)
        K, S, W, N = self._zlacz(*[np.concatenate([b[i] for b in self.cz]) for i in range(4)])
        return S / W[:, None], N


def czytaj_zyro(bag_l2):
    """Zyroskop z surowego nagrania: (czasy [s], predkosci katowe N x 3 [rad/s], uklad IMU) albo None."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    t_, w_ = [], []
    with AnyReader([Path(bag_l2)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = [c for c in r.connections if c.msgtype.endswith('/Imu')]
        if not con:
            return None
        for c, t, raw in r.messages(connections=con):
            m = r.deserialize(raw, c.msgtype); g = m.angular_velocity
            t_.append(m.header.stamp.sec + m.header.stamp.nanosec * 1e-9); w_.append((g.x, g.y, g.z))
    if len(t_) < 100:
        return None
    t_ = np.array(t_); w_ = np.array(w_); o = np.argsort(t_, kind='stable')
    return t_[o], w_[o]


def pozy_geste(poz, czasy, zyro, log=print, max_przerwa=0.3):
    """Pozycje miedzy skanami z czestoscia IMU. SLAM podaje pozycje co 0,1 s, a glowica na plecaku kolysze sie z krokami
    (kilka Hz) - interpolacja liniowa miedzy pozycjami 10 Hz rozmywala sciany (symulator: p90 odleglosci od wzorca 3,9 cm
    przy idealnych pozycjach 10 Hz, 2,1 cm przy 100 Hz). Tu: obrot miedzy skanami z calkowania zyroskopu, a roznica na koncu
    odcinka (dryf zyroskopu, poprawka SLAM) rozlozona rowno w czasie; polozenie - krzywa sklejana 3. stopnia przez pozycje
    skanow. Zwraca (czasy, R [N x 3 x 3], t [N x 3]) z dodanymi chwilami IMU; bez zyroskopu - pozycje skanow bez zmian."""
    czasy = np.asarray(czasy, float)
    R0 = np.array([T[:3, :3] for T in poz]); t0 = np.array([T[:3, 3] for T in poz])
    if zyro is None:
        return czasy, R0, t0
    tz, wz = zyro
    from scipy.interpolate import CubicSpline
    tt, RR = [czasy[:1]], [R0[:1]]
    i0 = int(np.searchsorted(tz, czasy[0]))
    for j in range(1, len(czasy)):
        ta, tb = czasy[j - 1], czasy[j]
        i1 = int(np.searchsorted(tz, tb))
        ti = tz[i0:i1]; ti = ti[ti > ta + 1e-4]
        if tb - ta > max_przerwa or len(ti) == 0:
            tt.append(czasy[j:j + 1]); RR.append(R0[j:j + 1]); i0 = i1; continue
        kr = np.r_[ta, ti, tb]                                          # calkowanie: predkosc z probki najblizszej srodkowi kroku
        ws = wz[np.clip(np.searchsorted(tz, (kr[:-1] + kr[1:]) / 2), 0, len(tz) - 1)]
        Rc = [R0[j - 1]]
        for w_, d_ in zip(ws, np.diff(kr)):
            Rc.append(Rc[-1] @ exp_so3(w_ * d_))
        E = log_so3(Rc[-1].T @ R0[j])                                    # reszta na koncu odcinka
        if np.linalg.norm(E) > math.radians(3.0):                        # zyroskop niezgodny ze SLAM - interpolacja jak dawniej
            tt.append(czasy[j:j + 1]); RR.append(R0[j:j + 1]); i0 = i1; continue
        al = (ti - ta) / (tb - ta)
        tt.append(np.r_[ti, tb]); RR.append(np.array([Rc[k + 1] @ exp_so3(al[k] * E) for k in range(len(ti))] + [R0[j]]))
        i0 = i1
    tt = np.concatenate(tt); RR = np.concatenate(RR)
    # polozenie: krzywa sklejana w odcinkach bez dziur
    th = np.empty((len(tt), 3)); gr = np.r_[0, np.flatnonzero(np.diff(czasy) > max_przerwa) + 1, len(czasy)]
    for a_, b_ in zip(gr[:-1], gr[1:]):
        m = (tt >= czasy[a_]) & (tt <= czasy[b_ - 1])
        if b_ - a_ >= 4:
            th[m] = CubicSpline(czasy[a_:b_], t0[a_:b_])(tt[m])
        else:
            th[m] = np.stack([np.interp(tt[m], czasy[a_:b_], t0[a_:b_, i]) for i in range(3)], 1)
    log(f'pozycje zageszczone zyroskopem: {len(czasy)} -> {len(tt)}')
    return tt, RR, th


def kierunki_operatora(r, con, blind, zasieg_op=1.3, co=10, prog=0.5, krok_st=10.0, log=print):
    """4.12.2026: operator (glowa, rece, tulow) zaslania czujnik zawsze z tej samej strony w ukladzie czujnika -
    w chmurze zostaje jego "cien" wzdluz trasy. Kierunki (az x el co krok_st), w ktorych w co najmniej `prog` skanow sa
    punkty blizej niz zasieg_op, uznajemy za operatora (sciana blisko trafia w rozne kierunki, operator zawsze w te same).
    Zwraca maske [n_az, n_el] albo None. Czyta co `co`-ta chmure."""
    n_az, n_el = int(360 / krok_st), int(180 / krok_st)
    licz = np.zeros((n_az, n_el)); n = 0
    for i, (c, t, raw) in enumerate(r.messages(connections=con)):
        if i % co:
            continue
        m = r.deserialize(raw, c.msgtype)
        pola = {f.name: f.offset for f in m.fields}
        A = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
        P = np.stack([A[:, pola[q]:pola[q] + 4].copy().view(np.float32)[:, 0] for q in 'xyz'], 1).astype(float)
        d = np.linalg.norm(P, axis=1)
        b = np.isfinite(d) & (d > 0.05) & (d < zasieg_op)
        n += 1
        if b.sum() < 5:
            continue
        ia, ie = _kier_bin(P[b], d[b], krok_st)
        h = np.zeros((n_az, n_el)); np.add.at(h, (ia, ie), 1)
        licz += h >= 3
    if n < 20:
        return None
    M = licz / n >= prog
    if M.sum() > 0.25 * M.size:                                      # cos jest nie tak (np. caly czas w ciasnym schowku) - nie ruszamy
        log(f'operator: {M.sum()} kierunkow to za duzo - filtr wylaczony'); return None
    log(f'operator: {int(M.sum())} kierunkow (po {krok_st:.0f} st.) blizej niz {zasieg_op} m wycinane - cien osoby niosacej czujnik')
    return M if M.any() else None


def _kier_bin(P, d, krok_st):
    az = (np.degrees(np.arctan2(P[:, 1], P[:, 0])) + 360.0) % 360.0
    el = np.degrees(np.arcsin(np.clip(P[:, 2] / np.maximum(d, 1e-9), -1, 1))) + 90.0
    return (np.minimum(az / krok_st, 360 / krok_st - 1)).astype(int), (np.minimum(el / krok_st, 180 / krok_st - 1)).astype(int)


_GK = {}        # dane dla procesow gestej chmury (fork - bez kopiowania)

KOM_NM = 0.10   # komorka zgrubnej mapy normalnych (m)


def _kat_padania():
    """L2_KAT_PADANIA [st.]: pomiary padajace na powierzchnie pod katem (od normalnej) wiekszym niz ten sa odkladane
    osobno i wracaja do chmury tylko tam, gdzie nie ma innych pomiarow. 0 = wylaczone (domyslnie)."""
    try:
        k = float(os.environ.get('L2_KAT_PADANIA', '0') or 0)
    except ValueError:
        return 0.0
    return k if 30.0 <= k < 90.0 else 0.0


def _klucz_kom(P, kom):
    q = np.floor(P / kom).astype(np.int64) + (1 << 20)
    return (q[:, 0] << 42) | (q[:, 1] << 21) | q[:, 2]


def mapa_normalnych(P, kom=KOM_NM, min_pkt=4):
    """Zgrubna mapa normalnych z rzadkiej mapy SLAM (punkty po wyrownaniu): komorki `kom` ze srednia punktow, normalna
    z 12 sasiednich komorek, tylko miejsca plaskie. Zwraca (klucze posortowane int64, normalne N x 3) albo None."""
    if len(P) < 5000:
        return None
    K = _klucz_kom(P, kom)
    u, inv, n = np.unique(K, return_inverse=True, return_counts=True)
    S = np.stack([np.bincount(inv, P[:, i], len(u)) for i in range(3)], 1) / n[:, None]
    ok = n >= min_pkt
    u, S = u[ok], S[ok]
    if len(u) < 500:
        return None
    _, N, plas = normalne(S)
    ok = plas < 0.05
    # klucz liczony z komorki, w ktorej lezy SREDNIA (ta sama komorka, bo srednia punktow komorki w niej zostaje)
    return u[ok], N[ok]


def _slizgajace(Q, zr, NM, kat_cos):
    """Maska punktow Q (uklad mapy), ktorych promien (od zr) pada na znana powierzchnie bardziej plasko niz prog."""
    klucze, N = NM
    k = _klucz_kom(Q, KOM_NM)
    i = np.clip(np.searchsorted(klucze, k), 0, len(klucze) - 1)
    jest = klucze[i] == k
    v = Q - zr
    c = np.abs(np.einsum('ij,ij->i', v, N[i])) / np.maximum(np.linalg.norm(v, axis=1), 1e-9)
    return jest & (c < kat_cos)


def _stan(z):
    z._zrzut()
    return z._zlacz(*[np.concatenate([b[i] for b in z.cz]) for i in range(4)]) if z.cz else None


def _gesta_kawalek(zakres):
    """Jeden odcinek czasu nagrania (ns czasu bagu [od, do)) -> sumy wokseli, promienie, liczniki."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    import l2_postoje as PO
    G = _GK; czasy, dtc, Rk, tk, wk = G['czasy'], G['dtc'], G['Rk'], G['tk'], G['wk']
    zb = {k: Woksele(G['wok']) for k in G['zest']}
    zbS = {k: [Woksele(G['wok']) for _ in G['PZ'][k]] for k in G['zbS']}
    zbG = Woksele(G['wok']) if G.get('NM') is not None else None      # pomiary slizgajace sie po powierzchni (L2_KAT_PADANIA)
    n_ch = n_pkt = 0; pr_k, pr_i = [], []
    op, OP_R, blind, zasieg, ext = G['op'], G['OP_R'], G['blind'], G['zasieg'], G['ext']
    with AnyReader([Path(G['bag'])], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = [c for c in r.connections if c.topic in G['con'] and c.msgtype.endswith('PointCloud2')]
        for c, t, raw in r.messages(connections=con, start=zakres[0], stop=zakres[1]):
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            pola = {f.name: f.offset for f in m.fields}
            A = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
            P = np.stack([A[:, pola[q]:pola[q] + 4].copy().view(np.float32)[:, 0] for q in 'xyz'], 1).astype(float)
            # float64! float32 + czas epoki (1,8e9 s) w numpy 1.x zostaje float32 -> rozdzielczosc 128 s (2.12: "kula" punktow)
            tp = st + (A[:, pola['time']:pola['time'] + 4].copy().view(np.float32)[:, 0].astype(np.float64) if 'time' in pola else np.zeros(len(P)))
            d = np.linalg.norm(P, axis=1)
            # tylko w zakresie trasy, bez pierwszej sekundy (inicjalizacja SLAM; 2.12: "wybuch" promieni wokol startu)
            ok = np.isfinite(P).all(1) & (d > blind) & (d < zasieg) & (tp >= czasy[0] + 1.0) & (tp <= czasy[-1])
            if op is not None:
                bl = ok & (d < OP_R)
                if bl.any():
                    ia, ie = _kier_bin(P[bl], d[bl], 10.0)
                    ok[np.flatnonzero(bl)[op[ia, ie]]] = False
            if not ok.any():
                continue
            P, tp, d = P[ok] + ext, tp[ok], d[ok]
            j = np.clip(np.searchsorted(czasy, tp), 1, len(czasy) - 1)
            ok = dtc[j] <= 0.3                                             # bez dziur w trasie > 0,3 s
            if not ok.any():
                continue
            P, tp, d, j = P[ok], tp[ok], d[ok], j[ok]
            a = np.clip((tp - czasy[j - 1]) / np.maximum(1e-6, dtc[j]), 0.0, 1.0)
            n_ch += 1; n_pkt += len(P)
            w = 1.0 / (1.0 + (d / 6.0) ** 2)
            for k in G['zest']:
                Q = _obroc_wektorowo(wk[k][j] * a[:, None], P)
                zr_ = tk[k][j - 1] + a[:, None] * (tk[k][j] - tk[k][j - 1])
                Q = np.einsum('nij,nj->ni', Rk[k][j - 1], Q) + zr_
                if k == G['promienie'] and G['promienie_co'] > 0:        # promienie ze wszystkich pomiarow (takze slizgajacych sie)
                    pc = G['promienie_co']
                    pr_k.append(Q[::pc].astype(np.float32))
                    pr_i.append(np.round((tp[::pc] - czasy[0]) / G['KROK_ZR']).astype(np.uint32))
                w_ = w; tp_ = tp; d_ = d
                if zbG is not None and k == G['kat_zest']:
                    sl = _slizgajace(Q, zr_, G['NM'], G['kat_cos'])
                    if sl.any():
                        zbG.dodaj(Q[sl], w[sl]); Q, w_, tp_, d_ = Q[~sl], w[~sl], tp[~sl], d[~sl]
                if k in zbS:
                    ip = np.where(d_ <= PO.ZASIEG, PO.w_postoju(tp_, G['PZ'][k]), -1)
                    for i_ in np.unique(ip[ip >= 0]):
                        zbS[k][i_].dodaj(Q[ip == i_], w_[ip == i_])
                    if (ip < 0).any():
                        zb[k].dodaj(Q[ip < 0], w_[ip < 0])
                elif len(Q):
                    zb[k].dodaj(Q, w_)
    return {'zb': {k: _stan(z) for k, z in zb.items()}, 'zbS': {k: [_stan(z) for z in L] for k, L in zbS.items()},
            'zbG': _stan(zbG) if zbG is not None else None,
            'pr_k': pr_k, 'pr_i': pr_i, 'n_ch': n_ch, 'n_pkt': n_pkt}


def gesta_chmura(bag_l2, zestawy, czasy, log=print, wok=0.02, blind=0.5, zasieg=25.0, ext_T=(0.007698, 0.014655, -0.00667),
                 promienie=None, promienie_co=None, promienie_max=6_000_000, normalne_mapy=None):
    """WSZYSTKIE punkty z surowych chmur (l2.bag) ustawione pozycjami z Point-LIO / FAST-LIO2 po petlach i korektach.
    3.12.2026 (R1 analizy mapowania):
    - pozycja liczona dla KAZDEGO punktu osobno z jego czasu (dawniej raz na cwiartke chmury = 25 ms; przy obrocie
      operatora rozmywalo to dalekie sciany), obrot interpolowany przez log/exp SO3;
    - woksel 2 cm trzyma srednia wazona i liczbe trafien (zwracane: {nazwa: (punkty N x 3, trafienia N)});
    - promienie (skad - dokad lecial pomiar) co ktorys punkt zestawu `promienie` -> slownik
      {'konce': N x 3 f32, 'zr': N u32, 'zrodla': M x 3 f32 (polozenie czujnika co 20 ms)} w wyniku pod kluczem
      '_promienie' - do wykrywania otworow i wolnej przestrzeni (l2_promienie.py).
    zestawy: {nazwa: lista pozycji 4x4 skanow (czasy = koniec skanu)} - jedna lektura bagu na kilka map."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    import time as _tm
    _tc = [_tm.time()]
    def _cz(op):                                   # 4.12.2026: czasy krokow gestej chmury (przyspieszanie)
        log(f'[czas]     gesta: {op}: {_tm.time() - _tc[0]:.1f} s'); _tc[0] = _tm.time()
    ext = np.asarray(ext_T)
    czasy0 = np.asarray(czasy, float)
    # 6.12.2026: strefa martwa gestej chmury osobno od SLAM (L2_GESTA_BLIND, m). Czujnik na maszcie nad glowa mija nadproza,
    # oscieza i skosy blizej niz 0,5 m - przy 0,5 te pomiary wypadaly. Domyslnie bez zmian (0,5).
    try:
        blind = float(os.environ.get('L2_GESTA_BLIND', '') or blind)
    except ValueError:
        pass
    if abs(blind - 0.5) > 1e-6:
        log(f'gesta chmura: strefa martwa {blind:.2f} m (L2_GESTA_BLIND)')
    zb = {k: Woksele(wok) for k in zestawy}
    zyro = None
    if os.environ.get('L2_GESTA_ZYRO', '1') != '0':
        try:
            zyro = czytaj_zyro(bag_l2)
        except Exception as e:
            log(f'zyroskop pominiety: {e}')
    _cz('zyroskop')
    Rk, tk = {}, {}
    for k, v in zestawy.items():
        czasy, Rk[k], tk[k] = pozy_geste(v, czasy0, zyro, log)
    _cz('pozycje zageszczone')
    # postoje (3.12.2026): punkty zebrane, gdy czujnik stoi, ida do osobnego zbioru - bez rozmycia od ruchu (l2_postoje.py)
    import l2_postoje as PO
    PZ = {k: PO.przedzialy(czasy, Rk[k], tk[k]) for k in zestawy} if PO.wlaczone() else {}
    zbS = {k: [Woksele(wok) for _ in PZ[k]] for k in zestawy if PZ.get(k)}     # kazdy postoj osobno: z jednego miejsca widac jedno lico sciany
    for k in zbS:
        log(f"postoje ({k}): {len(PZ[k])}, razem {sum(b - a for a, b in PZ[k]):.0f} s: " + ', '.join(f'{a - czasy[0]:.0f}-{b - czasy[0]:.0f} s' for a, b in PZ[k][:30]))
    # wektor obrotu miedzy kolejnymi pozycjami (uklad wczesniejszej): R(t) = R[j-1] exp(a w[j])
    wk = {k: np.array([np.zeros(3)] + [log_so3(Rk[k][j - 1].T @ Rk[k][j]) for j in range(1, len(czasy))]) for k in zestawy}
    _cz('postoje, obroty')
    dtc = np.r_[1.0, np.diff(czasy)]
    KROK_ZR = 0.02
    if promienie_co is None:
        promienie_co = int(os.environ.get('L2_PROMIENIE_CO', '10'))
    with AnyReader([Path(bag_l2)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        con = [c for c in r.connections if c.msgtype.endswith('PointCloud2')]
        OP_R = float(os.environ.get('L2_OPERATOR_M', '1.3'))
        op = None
        if OP_R > 0:
            try:
                op = kierunki_operatora(r, con, blind, OP_R, log=log)
            except Exception as e:
                log(f'operator: pominiety ({e})')
        t_od, t_do = r.start_time, r.end_time
    _cz('kierunki operatora')
    # 4.12.2026: nagranie dzielone na odcinki czasu liczone rownolegle (fork, L2_RDZENIE jak w l2_wyrownanie; dawniej
    # jeden rdzen - 40-51 s na nagranie). Woksele trzymaja sumy, wiec polaczenie odcinkow daje te same srednie i trafienia.
    kat_max = _kat_padania() if normalne_mapy is not None else 0.0
    _GK.clear(); _GK.update(bag=bag_l2, con=[c.topic for c in con], op=op, OP_R=OP_R, blind=blind, zasieg=zasieg, ext=ext,
                            NM=normalne_mapy if kat_max > 0 else None, kat_cos=math.cos(math.radians(kat_max)) if kat_max > 0 else 0.0,
                            kat_zest=promienie if promienie in zestawy else next(iter(zestawy)),
                            czasy=czasy, dtc=dtc, Rk=Rk, tk=tk, wk=wk, zest=list(zestawy), PZ=PZ, zbS=list(zbS), wok=wok,
                            promienie=promienie, promienie_co=promienie_co, KROK_ZR=KROK_ZR)
    try:
        nr = max(1, int(os.environ.get('L2_RDZENIE', '0')) or (os.cpu_count() or 2) - 2)
    except ValueError:
        nr = 1
    nk = max(1, min(nr * 2, int((t_do - t_od) / 5e9)))                   # odcinki >= 5 s, 2 na rdzen (rowne obciazenie)
    gr = [t_od + (t_do - t_od) * q // nk for q in range(nk + 1)]; gr[-1] = t_do + 1
    zak = list(zip(gr[:-1], gr[1:]))
    if nr > 1 and len(zak) > 1:
        import multiprocessing as mp
        with mp.get_context('fork').Pool(min(nr, len(zak))) as pula:
            czesci = pula.map(_gesta_kawalek, zak)
    else:
        czesci = [_gesta_kawalek(z_) for z_ in zak]
    _GK_kat_zest = _GK.get('kat_zest')
    _GK.clear()
    _cz(f'surowe chmury ({len(zak)} odcinkow, {min(nr, len(zak))} procesow)')
    n_ch = sum(c['n_ch'] for c in czesci); n_pkt = sum(c['n_pkt'] for c in czesci)
    for k in zestawy:
        zb[k].cz = [c['zb'][k] for c in czesci if c['zb'][k] is not None]
        for i_, z in enumerate(zbS.get(k, [])):
            z.cz = [c['zbS'][k][i_] for c in czesci if c['zbS'][k][i_] is not None]
    pr_k = [a_ for c in czesci for a_ in c['pr_k']]; pr_i = [a_ for c in czesci for a_ in c['pr_i']]
    out = {}; stp = {}
    zG = None
    if kat_max > 0:
        zG = Woksele(wok); zG.cz = [c['zbG'] for c in czesci if c.get('zbG') is not None]
    for k in zestawy:
        out[k] = zb[k].wynik()
        if k in zbS:
            cz_ = [z.wynik() for z in zbS[k]]
            _cz('laczenie wokseli')
            try:
                P_, n_, stp[k] = PO.polacz(cz_, out[k][0], out[k][1], log)
                stp[k].update(postojow=len(PZ[k]), postoje_s=round(sum(b - a for a, b in PZ[k]), 1))
                pelna_ = stp[k].pop('_pelna', None)
                if pelna_ is not None:
                    out.setdefault('_pelna', {})[k] = pelna_
                out[k] = (P_, n_)
            except Exception as e:                                         # postoje sa dodatkiem - blad nie moze zabrac mapy
                log(f'postoje pominiete ({e})')
                out[k] = (np.vstack([out[k][0]] + [c[0] for c in cz_]), np.r_[out[k][1], np.concatenate([c[1] for c in cz_])])
    _cz('postoje (polaczenie z marszem)' if zbS else 'laczenie wokseli')
    # 6.12.2026 (L2_GLADZ=1, proba): wygladzanie calej chmury - punkt lezacy na plaskiej powierzchni dosuwany do lokalnej
    # plaszczyzny (ta sama funkcja co dla postojow). Czujnik nieruchomy daje lico 5-9 mm, mapa 15-30 mm; trasa tego nie
    # poprawi, usrednienie wielu pomiarow tak. Naroza, krawedzie, cienkie scianki (dwa lica blisko siebie) zostaja bez zmian.
    if os.environ.get('L2_GLADZ', '0') == '1':
        for k in zestawy:
            try:
                P_, n_ = out[k]
                P2, rus = PO.wygladz(P_, n_, r=float(os.environ.get('L2_GLADZ_R', '0.20')), max_ruch=float(os.environ.get('L2_GLADZ_RUCH', '0.06')))
                out[k] = (P2, n_); out.setdefault('_gladz', {})[k] = {'punktow': int(len(P_)), 'dosunietych': int(rus.sum()),
                                                                     'przesuniecie_mediana_mm': round(float(np.median(np.linalg.norm(P2[rus] - P_[rus], axis=1))) * 1000, 1) if rus.any() else 0.0}
                log(f"wygladzanie ({k}): dosunietych {int(rus.sum())} z {len(P_)} punktow ({100 * rus.mean():.0f} %), mediana przesuniecia {out['_gladz'][k]['przesuniecie_mediana_mm']} mm")
            except Exception as e:
                log(f'wygladzanie pominiete ({e})')
        _cz('wygladzanie')
    if zG is not None:
        # pomiary slizgajace sie wracaja tylko do komorek 10 cm, w ktorych nie ma zadnego innego pomiaru (miejsca
        # widziane wylacznie pod ostrym katem nie moga zniknac z mapy)
        kz = _GK_kat_zest
        PG, nG = zG.wynik()
        if len(PG):
            mam = np.unique(_klucz_kom(out[kz][0], KOM_NM))
            zost = ~np.isin(_klucz_kom(PG, KOM_NM), mam)
            out['_kat'] = {'prog_st': kat_max, 'slizgajacych_wokseli': int(len(PG)), 'przywroconych': int(zost.sum())}
            log(f"kat padania > {kat_max:.0f} st.: {len(PG)} wokseli odlozonych, {int(zost.sum())} przywroconych (brak innych pomiarow)")
            if zost.any():
                out[kz] = (np.vstack([out[kz][0], PG[zost]]), np.r_[out[kz][1], nG[zost]])
                if kz in out.get('_pelna', {}):
                    pp = out['_pelna'][kz]; out['_pelna'][kz] = (np.vstack([pp[0], PG[zost]]), np.r_[pp[1], nG[zost]])
        _cz('kat padania')
    if stp:
        out['_postoje'] = stp
    if promienie in zestawy and pr_k:
        konce = np.concatenate(pr_k); zr = np.concatenate(pr_i)
        if len(konce) > promienie_max:
            s_ = np.sort(np.random.default_rng(0).choice(len(konce), promienie_max, replace=False)); konce, zr = konce[s_], zr[s_]
        tg = czasy[0] + np.arange(int((czasy[-1] - czasy[0]) / KROK_ZR) + 2) * KROK_ZR
        jg = np.clip(np.searchsorted(czasy, tg), 1, len(czasy) - 1)
        ag = np.clip((tg - czasy[jg - 1]) / np.maximum(1e-6, dtc[jg]), 0, 1)[:, None]
        k = promienie                                                      # polozenie CZUJNIKA (nie IMU): t + R ext
        zrodla = tk[k][jg - 1] + ag * (tk[k][jg] - tk[k][jg - 1]) + np.einsum('nij,j->ni', Rk[k][jg - 1], ext)
        out['_promienie'] = {'konce': konce, 'zr': zr, 'zrodla': zrodla.astype(np.float32)}
    log(f"gesta chmura: {n_ch} surowych chmur, {n_pkt} punktow -> " + ', '.join(f'{k} {len(out[k][0])} pkt' for k in zestawy)
        + (f", promieni {len(out['_promienie']['konce'])}" if '_promienie' in out else ''))
    return out


# ---------------------------------------------------------------------------------------------- wejscie / wyjscie
def czytaj_bag(sciezka):
    """Pozycje i skany z rosbaga Point-LIO. Skany w ukladzie mapy przeliczane do ukladu czujnika."""
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    from pathlib import Path
    odo, chm = [], {}
    with AnyReader([Path(sciezka)], default_typestore=get_typestore(Stores.ROS1_NOETIC)) as r:
        tematy = {c.topic for c in r.connections}
        t_odo = next((t for t in ('/pointlio/odom', '/aft_mapped_to_init', '/Odometry') if t in tematy), None)
        t_body = next((t for t in ('/pointlio/cloud_registered_body', '/cloud_registered_body') if t in tematy), None)
        t_swiat = next((t for t in ('/pointlio/cloud_registered', '/cloud_registered') if t in tematy), None)
        if not t_odo or not (t_body or t_swiat):
            raise SystemExit(f'w nagraniu brak tematow pozycji / chmury: {sorted(tematy)}')
        temat_ch = t_body or t_swiat
        conns = [c for c in r.connections if c.topic in (t_odo, temat_ch)]
        for c, t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if c.topic == t_odo:
                p, q = m.pose.pose.position, m.pose.pose.orientation
                odo.append((st, T_z(kwat_R((q.x, q.y, q.z, q.w)), np.array([p.x, p.y, p.z]))))
            else:
                pola = {f.name: f.offset for f in m.fields}
                A = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(-1, m.point_step)
                P = np.stack([A[:, pola[k]:pola[k] + 4].copy().view(np.float32)[:, 0] for k in 'xyz'], 1).astype(float)
                chm[round(st, 4)] = P[np.isfinite(P).all(1)]
    odo.sort(key=lambda x: x[0])
    tod = np.array([t for t, _ in odo])
    poz, skany, czasy = [], [], []
    t_swiat = None if temat_ch.endswith('_body') else temat_ch
    for st, P in sorted(chm.items()):
        i = int(np.argmin(np.abs(tod - st)))
        if abs(tod[i] - st) > 0.02 or len(P) < 50:
            continue
        T = odo[i][1]
        if temat_ch == t_swiat:
            P = przeksztalc(odwr(T), P)                                    # uklad mapy -> czujnik
        poz.append(T); skany.append(woksel(P, 0.03)); czasy.append(st)
    return poz, skany, np.array(czasy), temat_ch


def zapisz_pcd(sciezka, P, n=None):
    """PCD binarny x y z; z `n` (liczba trafien w wokselu) dodatkowe pole n (f32) - czytniki biora pola po nazwie."""
    P = np.asarray(P, np.float32)
    if n is not None:
        P = np.c_[P, np.asarray(n, np.float32)]
    pola = 'x y z n' if n is not None else 'x y z'; k = P.shape[1]
    with open(sciezka, 'wb') as f:
        f.write((f'# .PCD v0.7\nVERSION 0.7\nFIELDS {pola}\nSIZE {" ".join(["4"] * k)}\nTYPE {" ".join(["F"] * k)}\n'
                 f'COUNT {" ".join(["1"] * k)}\nWIDTH {len(P)}\nHEIGHT 1\n'
                 f'VIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(P)}\nDATA binary\n').encode())
        f.write(np.ascontiguousarray(P).tobytes())


def rysuj_trase(sciezka, poz, nowe, raport):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    a = np.array([T[:3, 3] for T in poz]); b = np.array([T[:3, 3] for T in nowe])
    fig, ax = plt.subplots(figsize=(9, 8))
    ax.plot(a[:, 0], a[:, 1], '-', color='#9ca3af', lw=1, label='trasa Point-LIO (bez petli)')
    ax.plot(b[:, 0], b[:, 1], '-', color='#2563eb', lw=1.2, label='po zamknieciu petli')
    for i, j in raport.get('_petle_ij', []):
        ax.plot([b[i, 0], b[j, 0]], [b[i, 1], b[j, 1]], '-', color='#dc2626', lw=0.8)
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(loc='best')
    ax.set_title(f"petle: {raport['petli']} (czerwone), poprawka trasy max {raport.get('max_przesuniecie_trasy_cm', 0)} cm")
    fig.tight_layout(); fig.savefig(sciezka, dpi=100); plt.close(fig)


def zapisz_geste(surowe, zest, czasy, wyjscie, gesta_bez=None, normalne_mapy=None):
    """Gesta chmura (+ liczba trafien) i promienie na dysk. Zwraca wpisy do raportu."""
    ext = os.environ.get('L2_EXT_T')        # polozenie lidaru w ukladzie IMU (Livox: z l2_mapa.sh)
    import time as _tm
    G = gesta_chmura(surowe, zest, czasy, promienie='petle', normalne_mapy=normalne_mapy,
                     **({'ext_T': tuple(float(x) for x in ext.split(','))} if ext else {}))
    rap = {}; _t0 = _tm.time()
    # 7.12.2026 (L2_FANTOMY=1): punkty-fantomy z odbic w lustrze / szybie (pochylona "sciana" w lazience, testy 1, 3, 6) -
    # slabo oparte i zaprzeczone innymi pomiarami (l2_fantomy.py). Wypadaja z chmury gestej, pelnej i z promieni.
    if os.environ.get('L2_FANTOMY', '0') == '1' and '_promienie' in G:
        try:
            import l2_fantomy as LF
            pr = G['_promienie']; zr_ = np.clip(pr['zr'].astype(np.int64), 0, len(pr['zrodla']) - 1)
            F = LF.fantomy(pr['konce'], pr['zrodla'][zr_])
            if F is not None:
                st = dict(F.stat); P_, n_ = G['petle']; m_ = F.maska(P_); G['petle'] = (P_[~m_], n_[~m_]); st['z_chmury_gestej'] = int(m_.sum())
                if G.get('_pelna', {}).get('petle') is not None:
                    P_, n_ = G['_pelna']['petle']; m_ = F.maska(P_); G['_pelna']['petle'] = (P_[~m_], n_[~m_]); st['z_chmury_pelnej'] = int(m_.sum())
                G['_promienie'] = {'konce': pr['konce'][~F.promienie], 'zr': pr['zr'][~F.promienie], 'zrodla': pr['zrodla']}
                rap['fantomy'] = st
        except Exception as e:
            print(f'fantomy pominiete ({e})', flush=True)
        print(f'[czas]     gesta: fantomy: {_tm.time() - _t0:.1f} s', flush=True); _t0 = _tm.time()
    P, n = G['petle']
    if len(P) > 1000:
        zapisz_pcd(os.path.join(wyjscie, 'chmura_gesta.pcd'), P, n); rap['gesta_chmura_pkt'] = len(P)
    if gesta_bez and 'bez' in G and len(G['bez'][0]) > 1000:
        zapisz_pcd(gesta_bez, *G['bez'])
    if G.get('_postoje', {}).get('petle'):
        rap['postoje'] = G['_postoje']['petle']
    if G.get('_kat'):
        rap['kat_padania'] = G['_kat']
    if G.get('_gladz', {}).get('petle'):
        rap['wygladzanie'] = G['_gladz']['petle']
    # chmura_gesta.pcd = do rzutu, przekrojow i LAS (lica z postojow jako cienka warstwa, bez rozmycia z marszu obok nich);
    # chmura_pelna.pcd = wszystkie punkty, tylko do podgladu 3D (Piotr 3.12: po postojach "niektore miejsca bardzo malo punktow")
    pp_ = os.path.join(wyjscie, 'chmura_pelna.pcd')
    if G.get('_pelna', {}).get('petle') is not None:
        zapisz_pcd(pp_, *G['_pelna']['petle']); rap['pelna_chmura_pkt'] = len(G['_pelna']['petle'][0])
    elif os.path.exists(pp_):
        os.remove(pp_)
    print(f'[czas]     gesta: zapis PCD: {_tm.time() - _t0:.1f} s', flush=True); _t0 = _tm.time()
    if '_promienie' in G:
        np.savez_compressed(os.path.join(wyjscie, 'promienie.npz'), **G['_promienie']); rap['promieni'] = len(G['_promienie']['konce'])
    print(f'[czas]     gesta: zapis promieni: {_tm.time() - _t0:.1f} s', flush=True)
    return rap


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag'); ap.add_argument('wyjscie')
    ap.add_argument('--surowe', help='l2.bag (surowe chmury L2) -> gesta chmura zamiast przerzedzonych skanow Point-LIO')
    ap.add_argument('--gesta-bez', help='zapisz tez gesta chmure z pozycjami Point-LIO bez poprawek (mapa bez petli)')
    ap.add_argument('--tylko-gesta', action='store_true', help='bag = pozy.npz z wczesniejszego liczenia: tylko gesta chmura '
                    'i promienie z --surowe (bez petli i korekt, bez SLAM)')
    a = ap.parse_args()
    os.makedirs(a.wyjscie, exist_ok=True)
    if a.tylko_gesta:
        Z = np.load(a.bag)
        zest = {'petle': list(Z['petle'])}
        if a.gesta_bez:
            zest['bez'] = list(Z['bez'])
        nm_ = None
        if _kat_padania() > 0:                             # mapa normalnych z rzadkiej chmury poprzedniego liczenia (obok pozy.npz)
            kat_ = os.path.dirname(os.path.abspath(a.bag))
            pc_ = next((q for q in (os.path.join(kat_, n) for n in ('chmura_rzadka.pcd', 'chmura.oryg.pcd', 'chmura.pcd')) if os.path.isfile(q)),
                       os.path.join(kat_, 'chmura_rzadka.pcd'))
            if os.path.isfile(pc_):
                sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
                from l2_rzut import czytaj_pcd
                nm_ = mapa_normalnych(czytaj_pcd(pc_)[:, :3].astype(float))
            else:
                print(f'L2_KAT_PADANIA: brak {pc_} (powstaje przy pelnym liczeniu) - odsiew pominiety')
        print(zapisz_geste(a.surowe, zest, Z['czasy'], a.wyjscie, a.gesta_bez, normalne_mapy=nm_)); return
    import time as _t
    _t0 = [_t.time()]
    def czas(op):                                  # 4.12.2026: czasy etapow do przyspieszania
        print(f'[czas]   {op}: {_t.time() - _t0[0]:.0f} s', flush=True); _t0[0] = _t.time()
    poz, skany, czasy, temat = czytaj_bag(a.bag)
    print(f'z {os.path.basename(a.bag)}: {len(poz)} skanow ({temat})')
    czas('czytanie wyniku SLAM')
    if len(poz) < 20:
        raise SystemExit('za malo skanow w nagraniu wyniku Point-LIO')
    # 3.12.2026: WSPOLNE WYROWNANIE (l2_wyrownanie.py) - petle 6 stopni swobody takze przez schody, pion z akcelerometru,
    # plaskie sufity/podlogi i poziomy kondygnacji w jednym rachunku. Dawna droga (petle 4 st. swobody -> przechyl ->
    # wysokosc, kazde osobno) zostaje jako zapas przy bledzie i pod L2_WYROWNANIE=0.
    wyrownane = False
    if os.environ.get('L2_WYROWNANIE', '1') != '0':
        try:
            import l2_wyrownanie as WY
            imu = WY.czytaj_akcel(a.surowe) if (a.surowe and os.path.isfile(a.surowe)) else None
            czas('czytanie IMU z surowego nagrania')
            ext_ = os.environ.get('L2_EXT_T')
            nowe, raport = WY.wyrownaj(poz, skany, czasy, imu=imu, surowe=a.surowe if (a.surowe and os.path.isfile(a.surowe)) else None,
                                       ext=tuple(float(x) for x in ext_.split(',')) if ext_ else None)
            czas('wspolne wyrownanie')
            raport['metoda'] = 'wspolne wyrownanie 6 st. swobody'
            wyrownane = True
        except Exception as e:
            import traceback; traceback.print_exc()
            print(f'wspolne wyrownanie nieudane ({e}) - dawna droga')
    if not wyrownane:
        nowe, raport = zamknij_petle(poz, skany, czasy)
        if os.environ.get('L2_PRZECHYL', '1') != '0':
            nowe, raport['korekta_przechylu'] = korekta_przechylu(nowe, skany, czasy)
        sufit_ok = False
        if os.environ.get('L2_POZIOM_LOK', '1') != '0':                            # wysokosc z lokalnych odleglosci od podlogi / sufitu
            try:
                n2, rs = korekta_poziomu(nowe, skany, czasy)
                raport['korekta_poziomu'] = rs
                if rs.get('pokrycie', 0) >= 0.5:
                    nowe = n2; sufit_ok = True
                else:
                    print(f"korekta poziomu: pokrycie {rs.get('pokrycie')} < 0.5 - dawna korekta z sufitu")
            except Exception as e:
                print('korekta poziomu pominieta:', e)
        if not sufit_ok and os.environ.get('L2_SUFIT_Z', '1') != '0':                               # wysokosc wzgledem sufitu; gdy sie nie da - korekta_z
            try:
                n2, rs = korekta_sufitu(nowe, skany, czasy)
                raport['korekta_sufitu'] = rs
                if rs.get('pokrycie', 0) >= 0.5:
                    nowe = n2; sufit_ok = True
                else:
                    print(f"korekta z sufitu: pokrycie {rs.get('pokrycie')} < 0.5 - zostaje korekta Z z trasy")
            except Exception as e:
                print('korekta z sufitu pominieta:', e)
        if not sufit_ok and os.environ.get('L2_KOREKTA_Z', '1') != '0':
            nowe, raport['korekta_z'] = korekta_z(nowe, czasy)
    if wyrownane and os.environ.get('L2_DOCIAG', '0') == '1' and a.surowe and os.path.isfile(a.surowe):
        try:                                               # 6.12.2026 (proba): dociaganie przejsc do siebie po grafie
            ext_ = os.environ.get('L2_EXT_T')
            nowe, raport['dociaganie'] = WY.dociagnij(nowe, czasy, a.surowe, ext=tuple(float(x) for x in ext_.split(',')) if ext_ else None)
            czas('dociaganie przejsc')
        except Exception as e:
            import traceback; traceback.print_exc()
            print(f'dociaganie nieudane ({e}) - zostaje trasa z grafu')
    with open(os.path.join(a.wyjscie, 'trasa.csv'), 'w') as f:                 # trasa po petlach i korekcie Z -> l2_rzut
        f.write('t;x;y;z\n')
        for t, T in zip(czasy, nowe):
            f.write(f'{t:.3f};{T[0, 3]:.3f};{T[1, 3]:.3f};{T[2, 3]:.3f}\n')
    rysuj_trase(os.path.join(a.wyjscie, 'trasa.png'), poz, nowe, raport)
    # pozycje skanow po poprawkach - gesta chmure i promienie mozna odtworzyc bez ponownego SLAM (--tylko-gesta)
    np.savez_compressed(os.path.join(a.wyjscie, 'pozy.npz'), czasy=czasy, petle=np.array(nowe), bez=np.array(poz))
    czas('trasa, rysunek trasy')
    mapa = None
    if a.surowe and os.path.isfile(a.surowe) and os.environ.get('L2_GESTA', '1') != '0':
        try:
            zest = {'petle': nowe}
            if a.gesta_bez:
                zest['bez'] = poz
            nm_ = None
            if _kat_padania() > 0:                         # zgrubna mapa normalnych z rzadkich skanow SLAM po wyrownaniu
                try:
                    nm_ = mapa_normalnych(np.vstack([przeksztalc(T, P) for T, P in zip(nowe, skany)]))
                except Exception as e:
                    print(f'mapa normalnych pominieta ({e})')
            raport.update(zapisz_geste(a.surowe, zest, czasy, a.wyjscie, a.gesta_bez, normalne_mapy=nm_))
        except Exception as e:
            print(f'gesta chmura nieudana ({e}) - zostaja skany Point-LIO')
        czas('gesta chmura')
    if mapa is None:
        mapa = woksel(np.vstack([przeksztalc(T, P) for T, P in zip(nowe, skany)]), 0.02)
    try:                                               # rzadka mapa SLAM po wyrownaniu - do mapy normalnych przy --tylko-gesta
        zapisz_pcd(os.path.join(a.wyjscie, 'chmura_rzadka.pcd'), woksel(mapa, 0.05))
    except Exception as e:
        print(f'chmura_rzadka.pcd pominieta ({e})')
    zapisz_pcd(os.path.join(a.wyjscie, 'chmura.pcd'), mapa)
    czas('chmura.pcd')
    # 6.12.2026: ostrzezenia dla przegladarki (ostrzezenia.txt) - rzeczy, ktore dotad ginely w dzienniku
    ostrz = []
    if wyrownane:
        for nr_ in (1, 2):
            pr_ = raport.get(f'przebieg_{nr_}') or {}
            if pr_ and (pr_.get('zbiezny') is False or pr_.get('iteracji', 0) >= pr_.get('limit_iteracji', 60)):
                ostrz.append(f"wyrownanie trasy: przebieg {nr_} skonczyl na limicie iteracji ({pr_.get('iteracji')}) - wynik moze byc niedokladny")
        if raport.get('petli', 0) == 0 and raport.get('trasa_m', 0) > 30:
            ostrz.append(f"brak zamknietych petli na trasie {raport.get('trasa_m')} m - mapa trzyma sie tylko na odometrii; wracaj przez te same miejsca")
        pk_ = (raport.get('przebieg_2') or raport.get('przebieg_1') or {}).get('kondygnacje') or []
        if len(pk_) > 1 and (raport.get('przebieg_2') or {}).get('petle_miedzy_kondygnacjami', 0) == 0:
            ostrz.append('kondygnacje nie sa zwiazane petla przez schody - przejdz schody w obie strony')
    else:
        ostrz.append('wspolne wyrownanie trasy nie zadzialalo - mapa policzona dawna droga (szczegoly w dzienniku)')
    raport['ostrzezenia'] = ostrz
    with open(os.path.join(a.wyjscie, 'ostrzezenia.txt'), 'w', encoding='utf-8') as f:
        f.write(''.join(o + '\n' for o in ostrz))
    with open(os.path.join(a.wyjscie, 'petle.json'), 'w', encoding='utf-8') as f:
        json.dump({k: v for k, v in raport.items() if not k.startswith('_')}, f, ensure_ascii=False, indent=1)
    print(f"zapisano chmura.pcd ({len(mapa)} pkt), petle.json, trasa.png")


if __name__ == '__main__':
    main()
