#!/usr/bin/env python3
"""Wyniki L2 na zadanie (przycisk w przegladarce): ciecie poziome, przekroje pionowe, model 3D.

    python l2_ciecia.py poziomy <wynik_l2> [--h 1.00] [--grub 0.05]
        -> ciecie_100.dxf (h=1,00 m nad podloga kazdej kondygnacji, uklad jak rzut.dxf: kondygnacje obok siebie)
    python l2_ciecia.py pionowy <wynik_l2> --ax X --ay Y --bx X --by Y [--kond N] [--nazwa A] [--grub 0.10]
        -> przekroj_A.dxf, przekroj_A.png; wpis w przekroje.json; rzut_przekroje.dxf (rzut.dxf + linie przekrojow)
    python l2_ciecia.py usun <wynik_l2> --nazwa A
    python l2_ciecia.py model3d <wynik_l2>
        -> model3d.obj, model3d.stl, model3d.dxf (sciany wyciagniete od podlogi do sufitu, 3DFACE),
           chmura3d.dxf (przerzedzona chmura jako POINT 3D), chmura.ply,
           chmura.las (najgestsza chmura, LAS 1.2 - do programow scan-to-BIM),
           chmura_budynek.las (to samo przyciete do obrysu budynku - bez punktow, ktore uciekly przez okna i pod podloge)

<wynik_l2> = katalog z chmura.pcd i plan.json (l2_rzut.py). Wspolrzedne w metrach, skala 1:1.
"""
import argparse, json, os, string, struct, sys

import numpy as np

TU = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(TU, '..', 'mapa')); sys.path.insert(0, TU)


def chmura(wy):
    """chmura.pcd W UKLADZIE PLANU (plan.json): obrot calego rzutu, wyrownanie i poziomowanie kondygnacji - tak jak
    w rzucie, wiec przekroje, ciecia i pomieszczenia licza sie po obrocie (2.12, Piotr: liczyly sie w starym ukladzie).
    Pamiec podreczna chmura_xyz.npy (float32), wazna dopoki nowsza od chmury i plan.json."""
    pcd, npy = os.path.join(wy, 'chmura.pcd'), os.path.join(wy, 'chmura_xyz.npy')
    pj = os.path.join(wy, 'plan.json')
    zr = [x for x in (pcd, pj) if os.path.exists(x)]
    if os.path.exists(npy) and all(os.path.getmtime(npy) >= os.path.getmtime(x) for x in zr):
        return np.load(npy)
    from l2_podglad3d import czytaj_pcd
    P = czytaj_pcd(pcd); P = P[np.isfinite(P).all(1)]
    if os.path.exists(pj):
        PL = json.load(open(pj, encoding='utf-8'))
        if 'obrot' not in PL:                     # plan.json sprzed 2.12 - obrot z korekt recznych
            try:
                PL['obrot'] = float(json.load(open(os.path.join(wy, 'kondygnacje_reczne.json'))).get('obrot') or 0)
            except (OSError, ValueError):
                pass
        P = uklad_planu(P, PL)
    P = P.astype(np.float32)
    np.save(npy, P)
    return P


def uklad_planu(P, PL):
    """Chmura (uklad Point-LIO) -> uklad plan.json: obrot calego rzutu wokol (0,0), potem kondygnacje: obrot 'wyr'
    wokol wejscia ze schodow i poziomowanie 'poz' (jak l2_rzut.main)."""
    P = np.array(P, float)
    ob = float(PL.get('obrot') or 0.0)
    if ob:
        c, s = np.cos(np.radians(ob)), np.sin(np.radians(ob))
        P[:, :2] = P[:, :2] @ np.array([[c, -s], [s, c]]).T
    KD = PL.get('kondygnacje', [])
    for i, k in enumerate(KD):
        z0 = k['podl'] - 0.15; z1 = KD[i + 1]['podl'] - 0.05 if i + 1 < len(KD) else np.inf
        m = (P[:, 2] > z0) & (P[:, 2] < z1)
        if k.get('wyr'):
            d, c0 = k['wyr']; c0 = np.asarray(c0, float); c, s = np.cos(np.radians(d)), np.sin(np.radians(d))
            P[m, :2] = (P[m, :2] - c0) @ np.array([[c, -s], [s, c]]).T + c0
        if k.get('poz'):
            a_, b_, x0, y0 = k['poz']
            P[m, 2] -= a_ * (P[m, 0] - x0) + b_ * (P[m, 1] - y0)
    return P


def chmura_gesta(wy):
    """Najgestsza chmura mapy w ukladzie planu: chmura_gesta.pcd (wszystkie punkty skanera), a gdy jej nie ma - chmura.pcd."""
    g = os.path.join(wy, 'chmura_gesta.pcd')
    if not os.path.exists(g):
        return chmura(wy)
    from l2_podglad3d import czytaj_pcd
    P = czytaj_pcd(g); P = P[np.isfinite(P).all(1)]
    pj = os.path.join(wy, 'plan.json')
    if os.path.exists(pj):
        PL = json.load(open(pj, encoding='utf-8'))
        if 'obrot' not in PL:
            try:
                PL['obrot'] = float(json.load(open(os.path.join(wy, 'kondygnacje_reczne.json'))).get('obrot') or 0)
            except (OSError, ValueError):
                pass
        P = uklad_planu(P, PL)
    return P


def zapisz_las(plik, P):
    """Chmura jako LAS 1.2 (format punktu 0, metry, rozdzielczosc 1 mm) - dla programow scan-to-BIM (Cloud2BIM, Revit/ReCap,
    CloudCompare). Bez bibliotek: naglowek 227 bajtow + rekordy po 20 bajtow."""
    import datetime
    P = np.asarray(P, float)[:, :3]
    if not len(P):
        raise SystemExit('pusta chmura - nie ma czego zapisac do LAS')
    mn, mx = P.min(0), P.max(0); sk = 0.001; off = np.floor(mn)
    d = datetime.date.today()
    h = b'LASF' + struct.pack('<HH', 0, 0) + bytes(16) + struct.pack('<BB', 1, 2)
    h += b'GOLlidar'.ljust(32, b'\0') + b'GOLlidar l2_ciecia'.ljust(32, b'\0')
    h += struct.pack('<HHHIIBHI', d.timetuple().tm_yday, d.year, 227, 227, 0, 0, 20, len(P))
    h += struct.pack('<5I', len(P), 0, 0, 0, 0)
    h += struct.pack('<3d', sk, sk, sk) + struct.pack('<3d', *off)
    h += struct.pack('<6d', mx[0], mn[0], mx[1], mn[1], mx[2], mn[2])
    assert len(h) == 227
    rek = np.zeros(len(P), dtype=[('x', '<i4'), ('y', '<i4'), ('z', '<i4'), ('i', '<u2'), ('fl', 'u1'), ('kl', 'u1'),
                                  ('kat', 'i1'), ('uz', 'u1'), ('zr', '<u2')])
    Q = np.round((P - off) / sk).astype(np.int32)
    rek['x'], rek['y'], rek['z'] = Q[:, 0], Q[:, 1], Q[:, 2]
    rek['fl'] = 0b00001001                        # odbicie 1 z 1
    with open(plik + '.tmp', 'wb') as f:
        f.write(h); f.write(rek.tobytes())
    os.replace(plik + '.tmp', plik)


def zapas_przyciecia(PL):
    """Zapas poza obrysem pomieszczen [m]: z przyciecie.json nagrania ('zapas_cm', wstawiane do PL['_zapas_cm'] przez plan()),
    inaczej L2_PRZYTNIJ_ZAPAS [cm], inaczej 70 cm (sciana zewnetrzna ok. 40 cm + 30 cm luzu). 7.12.2026: Piotr - ciasniej za szyba."""
    try:
        return min(1.5, max(0.05, float(PL.get('_zapas_cm') or os.environ.get('L2_PRZYTNIJ_ZAPAS') or 70) / 100.0))
    except (TypeError, ValueError):
        return 0.7


def _zapas_z_pliku(wy, PL):
    try:
        z = json.load(open(os.path.join(wy, 'przyciecie.json'))).get('zapas_cm')
        if z:
            PL['_zapas_cm'] = float(z)
    except (OSError, ValueError, TypeError):
        pass
    return PL


def obrys_budynku(PL, kom=0.10, zapas=0.7):
    """Obrys budynku jako raster (maska, poczatek, komorka): pomieszczenia wszystkich kondygnacji + pas 1,2 m wokol trasy
    operatora + punkty scian lezace do 4 m od nich (pokoje ogladane tylko z progu), szczeliny do 1 m zasklepione, dziury
    wypelnione, calosc powiekszona o 'zapas' (sciana zewnetrzna ok. 40 cm + 30 cm luzu). None, gdy nie ma z czego."""
    from scipy import ndimage
    from matplotlib.path import Path
    KD = PL.get('kondygnacje', [])
    wiel = [np.asarray(p['obrys'], float) for k in KD for p in k.get('pomieszczenia', []) if len(p.get('obrys') or []) >= 3]
    T = np.asarray(PL.get('trasa') or np.zeros((0, 5)), float)
    T = T[:, 1:3] if len(T) else np.zeros((0, 2))
    W = [np.asarray(k['sciany_pkt'], float) for k in KD if len(k.get('sciany_pkt') or [])]
    W = np.vstack(W) if W else np.zeros((0, 2))
    pewne = np.vstack(wiel + [T]) if wiel or len(T) else np.zeros((0, 2))
    if len(pewne) < 3:
        return None
    luz = 4.0 + zapas + 1.5
    o = pewne.min(0) - luz; n = np.ceil((pewne.max(0) + luz - o) / kom).astype(int) + 1
    M = np.zeros(n, bool)

    def kolo(r):
        k = int(round(r / kom)); y, x = np.ogrid[-k:k + 1, -k:k + 1]
        return x * x + y * y <= k * k

    def wstaw(Q):
        q = np.floor((Q - o) / kom).astype(int); q = q[((q >= 0) & (q < n)).all(1)]
        m = np.zeros(n, bool); m[q[:, 0], q[:, 1]] = True
        return m
    if wiel:
        ii, jj = np.meshgrid(np.arange(n[0]), np.arange(n[1]), indexing='ij')
        C = np.stack([ii.ravel(), jj.ravel()], 1) * kom + o + kom / 2
        for w in wiel:
            a = np.floor((w.min(0) - o) / kom).astype(int); b = np.floor((w.max(0) - o) / kom).astype(int) + 1
            sub = (ii >= a[0]) & (ii <= b[0]) & (jj >= a[1]) & (jj <= b[1]); idx = np.flatnonzero(sub.ravel())
            M.ravel()[idx[Path(w).contains_points(C[idx])]] = True
    if len(T):
        M |= ndimage.binary_dilation(wstaw(T), kolo(1.2))
    M = ndimage.binary_fill_holes(ndimage.binary_closing(M, kolo(0.5)))
    if len(W):
        # 7.12.2026 (Piotr: "nie da sie bardziej sciac punktow poza szyba?"): punkty scian do 4 m doklejaly do obrysu takze
        # male plamy tuz za oknami (to, co widac przez szybe). Dokladany obszar zostaje tylko, gdy ma >= 2 m2 - pokoj albo
        # klatka schodowa ogladana z progu; plama za oknem jest mniejsza i wypada.
        pelny = ndimage.binary_fill_holes(ndimage.binary_closing(M | (wstaw(W) & ndimage.binary_dilation(M, kolo(4.0))), kolo(0.5)))
        if os.environ.get('L2_PRZYTNIJ_PLAMY', '1') != '0':
            et, ile = ndimage.label(pelny & ~ndimage.binary_dilation(M, kolo(0.3)))
            if ile:
                pola = ndimage.sum(np.ones_like(et), et, index=np.arange(1, ile + 1)) * kom * kom
                duze = np.isin(et, 1 + np.flatnonzero(pola >= 2.0))
                M |= ndimage.binary_dilation(duze, kolo(0.3)) & pelny
        else:
            M = pelny
    M = ndimage.binary_dilation(M, kolo(zapas))
    return M, o, kom


def nad_sufitem(P, PL, w=None, kom=0.10, bz=0.05, luz=0.20):
    """7.12.2026 (Piotr: "nie da sie bardziej sciac punktow poza szyba?"): obrys w rzucie nie lapie punktow, ktore uciekly
    przez okno / odbily sie i leza NAD skosem albo nad sufitem najwyzszej kondygnacji - w rzucie sa w srodku pomieszczenia.
    W kazdej komorce 10 cm pomieszczen najwyzszej kondygnacji szukany jest lokalny sufit: najwyzsza GESTA warstwa slupa
    (>= 30 % najgestszej; sufit, polac, szczyt sciany), wygladzona mediana 50 cm. Punkty wyzej niz sufit + 20 cm = maska True.
    Rzadkie smieci nad polacia nie tworza gestej warstwy; strych widziany przez otwor schodow jest gesty, wiec zostaje.
    Tylko nad pomieszczeniami najwyzszej kondygnacji - elewacja, teren i nizsze czesci budynku nietkniete."""
    from scipy import ndimage
    from matplotlib.path import Path
    KD = [k for k in PL.get('kondygnacje', []) if k.get('pomieszczenia')]
    if not KD:
        return None
    kg = max(KD, key=lambda k: k['suf'])
    wiel = [np.asarray(p['obrys'], float) for p in kg['pomieszczenia'] if len(p.get('obrys') or []) >= 3]
    if not wiel:
        return None
    A = np.vstack(wiel); o = A.min(0) - kom; n = np.ceil((A.max(0) + kom - o) / kom).astype(int) + 1
    ii, jj = np.meshgrid(np.arange(n[0]), np.arange(n[1]), indexing='ij'); C = np.stack([ii.ravel(), jj.ravel()], 1) * kom + o + kom / 2
    M = np.zeros(n, bool)
    for q in wiel:
        M.ravel()[Path(q).contains_points(C)] = True
    q = np.floor((P[:, :2] - o) / kom).astype(np.int64)
    k = ((q >= 0) & (q < n)).all(1) & (P[:, 2] > kg['podl'] + 1.0)
    if w is not None:
        k &= w
    k[k] = M[q[k, 0], q[k, 1]]
    ik = np.flatnonzero(k)
    if len(ik) < 1000:
        return None
    zb = kg['podl'] + 1.0; nb = int(np.ceil((P[ik, 2].max() - zb) / bz)) + 1
    b = np.minimum(nb - 1, np.floor((P[ik, 2] - zb) / bz).astype(np.int64))
    H = np.bincount((q[ik, 0] * n[1] + q[ik, 1]) * nb + b, minlength=int(n[0] * n[1] * nb)).reshape(n[0], n[1], nb)
    cm = H.max(2); gest = H >= np.maximum(4, 0.3 * cm)[:, :, None]
    top = np.where(gest.any(2), nb - 1 - np.argmax(gest[:, :, ::-1], axis=2), -1).astype(float)
    znane = (top >= 0) & (cm >= 6)
    if znane.sum() < 20:
        return None
    idx = ndimage.distance_transform_edt(~znane, return_distances=False, return_indices=True)       # luki: najblizsza znana komorka
    top = ndimage.median_filter(top[idx[0], idx[1]], size=5, mode='nearest')
    top = np.maximum(top, ndimage.maximum_filter(top, size=3, mode='nearest') - 2)                   # stroma polac: nie tnij jej krawedzi
    lim = zb + (top + 1) * bz + luz
    nad = np.zeros(len(P), bool); nad[ik] = P[ik, 2] > lim[q[ik, 0], q[ik, 1]]
    return nad


def przytnij_do_budynku(P, PL, log=print):
    """Punkty chmury (uklad planu) lezace w obrysie budynku i miedzy podloga najnizszej a dachem najwyzszej kondygnacji.
    Odrzuca punkty, ktore uciekly przez okna, lustra i pod podloge - programy scan-to-BIM licza (i wyceniaja) pudelko
    wokol calej chmury. Zwraca P bez zmian, gdy obrysu nie da sie wyznaczyc."""
    w = maska_budynku(P, PL, log)
    return P if w is None else P[w]


def za_sciana(P, PL, wy, kom=0.05, log=print):
    """7.12.2026 (druga opinia: lustro na scianie daje "pokoj za lustrem", ktorego reguly l2_fantomy nie lapia - za lustrem
    nie ma innych promieni): punkty, do ktorych promien z czujnika PRZECIAL linie sciany rzutu poza otworem (drzwi, okno,
    przejscie). Przez sciane lidar nie widzi, wiec taki punkt to odbicie. Liczone na promieniach (promienie.npz, probka
    pomiarow) w komorkach 5 cm; wycinane tylko komorki, w ktorych takie promienie przewazaja (prawdziwa powierzchnia
    widziana tez wprost zostaje). P: chmura w ukladzie planu. Zwraca maske punktow do wyciecia albo None."""
    if wy in _ZA_SCIANA:
        lo, ksz, zle = _ZA_SCIANA[wy]
    else:
        lo, ksz, zle = _ZA_SCIANA.setdefault(wy, _komorki_za_sciana(PL, wy, kom, log))
    if zle is None:
        return None
    qp = np.floor((np.asarray(P, float)[:, :3] - lo) / kom).astype(np.int64); okp = ((qp >= 0) & (qp < ksz)).all(1)
    m = np.zeros(len(P), bool); m[okp] = zle.ravel()[np.ravel_multi_index(qp[okp].T, ksz)]
    log(f'za sciana (odbicia w lustrach / szybach): komorek {int(zle.sum())}, punktow {int(m.sum())}')
    return m


_ZA_SCIANA = {}


def _komorki_za_sciana(PL, wy, kom, log):
    import l2_fantomy as LF
    pz = os.path.join(wy, 'promienie.npz')
    KD = [k for k in PL.get('kondygnacje', []) if k.get('sciany')]
    if not os.path.exists(pz) or not KD:
        return None, None, None
    Z = np.load(pz); zr = np.clip(Z['zr'].astype(np.int64), 0, len(Z['zrodla']) - 1)
    E = uklad_planu(Z['konce'].astype(float), PL); O = uklad_planu(Z['zrodla'].astype(float), PL)[zr]
    A = np.vstack([np.asarray(pl, float)[:, :2] for k in KD for pl in k['sciany']])
    lo = np.r_[A.min(0) - 1.0, min(k['podl'] for k in KD) - 0.5]; hi = np.r_[A.max(0) + 1.0, max(k['suf'] for k in KD) + 0.5]
    ksz = tuple(int(x) for x in np.ceil((hi - lo) / kom)); W = np.zeros(ksz, bool)
    def rysuj2(G, pl):
        pl = np.asarray(pl, float)[:, :2]
        for a_, b_ in zip(pl[:-1], pl[1:]):
            n = int(np.ceil(np.hypot(*(b_ - a_)) / (kom / 2))) + 1; q = np.floor((np.linspace(a_, b_, n) - lo[:2]) / kom).astype(int)
            q = q[((q >= 0) & (q < ksz[:2])).all(1)]; G[q[:, 0], q[:, 1]] = True
    from scipy import ndimage
    for k in KD:
        S2 = np.zeros(ksz[:2], bool); D2 = np.zeros(ksz[:2], bool)
        for pl in k['sciany']:
            rysuj2(S2, pl)
        for o in list(k.get('otwory', [])) + list(k.get('przejscia', [])):
            if 'x0' in o:
                rysuj2(D2, [[o['x0'], o['y0']], [o['x1'], o['y1']]])
        S2 = ndimage.binary_dilation(S2) & ~ndimage.binary_dilation(D2, iterations=4)     # otwor + 20 cm zapasu
        z0 = int((k['podl'] + 0.30 - lo[2]) / kom); z1 = int((k['suf'] - 0.20 - lo[2]) / kom)
        if z1 > z0:
            W[:, :, max(0, z0):min(ksz[2], z1)] |= S2[:, :, None]
    Wf = W.ravel(); traf = np.zeros(len(E), bool)
    def _f(a, fl):
        traf[a[Wf[fl]]] = True
    LF._przeloty(O, E, lo, ksz, _f, marg_k=0.15)
    log(f'za sciana: promieni przez linie scian {int(traf.sum())} z {len(E)}')
    if not traf.any():
        return lo, ksz, None
    q = np.floor((E - lo) / kom).astype(np.int64); ok = ((q >= 0) & (q < ksz)).all(1)
    fe = np.ravel_multi_index(q[ok].T, ksz); n_all = np.bincount(fe, minlength=W.size); n_t = np.bincount(fe[traf[ok]], minlength=W.size)
    zle = ((n_t >= 2) & (n_t >= 0.6 * n_all)).reshape(ksz)
    return lo, ksz, zle


def maska_budynku(P, PL, log=print):
    """Jak przytnij_do_budynku, ale zwraca maske punktow w budynku (albo None). 4.12.2026: uzywane tez przy liczeniu
    mapy (l2_wytnij.py) - obrys obejmuje pas wokol trasy, wiec obejscie budynku z zewnatrz zostawia elewacje."""
    ob = obrys_budynku(PL, zapas=zapas_przyciecia(PL))
    KD = PL.get('kondygnacje', [])
    if ob is None or not KD:
        log('przyciecie do budynku: brak pomieszczen i trasy w plan.json - chmura bez przyciecia'); return None
    M, o, kom = ob
    q = np.floor((P[:, :2] - o) / kom).astype(np.int64)
    w = ((q >= 0) & (q < np.array(M.shape))).all(1)
    w[w] = M[q[w, 0], q[w, 1]]
    z = P[w, 2]
    if not len(z):
        return None
    podl = min(k['podl'] for k in KD); suf = max(k['suf'] for k in KD)
    # pion: geste warstwy (podloga, polacie dachu) zostaja, rzadkie punkty ponizej/powyzej odpadaja; zakres trzymany
    # w rozsadnych granicach wzgledem podlogi i sufitu z plan.json (garaz nizej o stopien, kalenica nad plaskim sufitem)
    H, kr = np.histogram(z, bins=np.arange(np.floor(z.min() * 20) / 20, z.max() + 0.1, 0.05))
    g = np.flatnonzero(H >= max(20, 0.001 * H.max()))
    z0 = min(podl - 0.15, max(podl - 1.0, kr[g[0]] - 0.15)) if len(g) else podl - 0.3
    z1 = max(suf + 0.15, min(suf + 6.0, kr[g[-1] + 1] + 0.15)) if len(g) else suf + 0.3
    w &= (P[:, 2] >= z0) & (P[:, 2] <= z1)
    if os.environ.get('L2_PRZYTNIJ_SUFIT', '1') != '0':
        try:
            nad = nad_sufitem(P, PL, w)
            if nad is not None and nad.sum() < 0.2 * max(1, w.sum()):
                log(f'przyciecie do budynku: {int(nad.sum())} pkt nad lokalnym sufitem / skosem (za szyba, nad polacia)'); w &= ~nad
        except Exception as e:
            log(f'przyciecie nad sufitem pominiete ({e})')
    Q = P[w]
    if len(Q):
        d0, d1 = P.max(0) - P.min(0), Q.max(0) - Q.min(0)
        log(f'przyciecie do budynku: {len(Q)} z {len(P)} pkt; pudelko {d1[0]:.1f} x {d1[1]:.1f} x {d1[2]:.1f} m = {np.prod(d1):.0f} m3 '
            f'(cala chmura {d0[0]:.1f} x {d0[1]:.1f} x {d0[2]:.1f} m = {np.prod(d0):.0f} m3)')
    return w


def plan(wy):
    p = os.path.join(wy, 'plan.json')
    if not os.path.exists(p):
        raise SystemExit('brak plan.json - przelicz rzut L2 (przycisk "Przelicz rzut" albo l2_rzut.py)')
    return _zapas_z_pliku(wy, json.load(open(p, encoding='utf-8')))


def nowy_dxf(warstwy_):
    import ezdxf
    from dxf_wspolne import warstwy
    d = ezdxf.new('R2010', setup=True); d.units = ezdxf.units.M
    warstwy(d, warstwy_)
    return d


def linie(Q, kom=0.02):
    """Punkty 2D -> polilinie po srodku smugi (szkielet jak dla scian rzutu)."""
    if len(Q) < 30:
        return []
    from eksport_dxf import szkielet
    try:
        return [np.asarray(pl) for pl in szkielet(np.asarray(Q, float), kom=kom)]
    except Exception as e:
        print('szkielet pominiety:', e); return []


# ---------------------------------------------------------------- ciecie poziome
def poziomy(wy, h=1.0, grub=0.05, hk=None):
    """DXF ciecia poziomego. 3.12.2026 (uwagi Piotra): (1) w pliku sa TE SAME linie scian co na planie w przegladarce
    (warstwa SCIANY z plan.json, okna i drzwi) - dawniej tylko linie 'po srodku smugi' punktow ciecia, inne niz na
    ekranie; te linie pomocnicze zostaja na wylaczonej warstwie CIECIE_LINIE_POMOCNICZE; (2) kazda kondygnacja ma
    wlasna wysokosc ciecia: hk = {nr kondygnacji: wysokosc}, pozostale biora h."""
    P = chmura(wy); PL = plan(wy)
    from dxf_wspolne import podzialka
    hk = hk or {}
    d = nowy_dxf((('SCIANY', 5), ('OKNA', 4), ('DRZWI', 3), ('CIECIE_PUNKTY', 8), ('CIECIE_LINIE_POMOCNICZE', 1), ('OPIS', 3), ('SKALA', 7)))
    try:
        d.layers.get('CIECIE_LINIE_POMOCNICZE').off()
    except Exception:
        pass
    msp = d.modelspace(); ile = 0
    for k in PL['kondygnacje']:
        hh = float(hk.get(k['nr'], h)); z = k['podl'] + hh
        Q = P[(P[:, 2] > z - grub / 2) & (P[:, 2] < z + grub / 2), :2].astype(float)
        mn, mx = np.array(k['min']), np.array(k['max'])
        Q = Q[((Q >= mn - 0.2) & (Q <= mx + 0.2)).all(1)]
        dx = k['dx']
        for pl in k.get('sciany', []):                         # te same linie co warstwa "Sciany (auto)" na planie
            if len(pl) >= 2:
                msp.add_lwpolyline([(float(x + dx), float(y)) for x, y in pl], dxfattribs={'layer': 'SCIANY'}); ile += 1
        for o in k.get('otwory', []):
            msp.add_line((o['x0'] + dx, o['y0']), (o['x1'] + dx, o['y1']), dxfattribs={'layer': 'OKNA' if o.get('typ') == 'okno' else 'DRZWI'})
        for pl in linie(Q):
            msp.add_lwpolyline([(float(x + dx), float(y)) for x, y in pl], dxfattribs={'layer': 'CIECIE_LINIE_POMOCNICZE'})
        if len(Q):
            ij = np.unique(np.round(Q / 0.02).astype(np.int64), axis=0) * 0.02
            for x, y in ij:
                msp.add_point((float(x + dx), float(y)), dxfattribs={'layer': 'CIECIE_PUNKTY'})
        msp.add_text(f"kondygnacja {k['nr']}: ciecie {hh:.2f} m nad podloga (z = {z:.2f})".replace('.', ','), height=0.3,
                     dxfattribs={'layer': 'OPIS'}).set_placement((mn[0] + dx, mx[1] + 0.8))
        podzialka(msp, float(mn[0] + dx), float(mn[1]) - 1.5)
    plik = os.path.join(wy, f'ciecie_{int(round(h * 100)):03d}.dxf'); d.saveas(plik)
    print(f'zapisano {plik}: {ile} linii scian')
    L = przekroje(wy)
    if L:                                     # te same oznaczenia przekrojow co na rzucie
        rzut_z_przekrojami(wy, PL, L)
        plik = plik[:-4] + '_przekroje.dxf'
    print('PLIK', os.path.basename(plik))
    return plik


# ---------------------------------------------------------------- przekroje pionowe
def przekroje(wy):
    p = os.path.join(wy, 'przekroje.json')
    return json.load(open(p, encoding='utf-8')) if os.path.exists(p) else []


def zapisz_przekroje(wy, L):
    with open(os.path.join(wy, 'przekroje.json'), 'w', encoding='utf-8') as f:
        json.dump(L, f, ensure_ascii=False, indent=1)


def nastepna_nazwa(L):
    uz = {p['nazwa'] for p in L}
    for n in list(string.ascii_uppercase) + [a + b for a in string.ascii_uppercase for b in string.ascii_uppercase]:
        if n not in uz:
            return n


def pionowy(wy, a, b, kond=None, nazwa=None, grub=0.10):
    P = chmura(wy); PL = plan(wy); L = [p for p in przekroje(wy) if p['nazwa'] != nazwa]
    nazwa = nazwa or nastepna_nazwa(L)
    a, b = np.asarray(a, float), np.asarray(b, float)
    if np.hypot(*(b - a)) < 0.3:
        raise SystemExit('za krotka linia przekroju (< 0,3 m)')
    KD = PL['kondygnacje']
    if kond is None:                          # kondygnacja, w ktorej obrysie lezy srodek linii (gdy kilka - najnizsza)
        c = (a + b) / 2
        kond = next((k['nr'] for k in KD if all(k['min'][i] - 0.5 <= c[i] <= k['max'][i] + 0.5 for i in (0, 1))), KD[0]['nr'])
    k = next(k for k in KD if k['nr'] == kond)
    t = (b - a) / np.hypot(*(b - a)); n = np.array([-t[1], t[0]]); dl = float(np.hypot(*(b - a)))
    # przekroj przez caly budynek w pionie (wszystkie kondygnacje) - widac stropy, schody, poddasze
    Q = P.astype(float); r = Q[:, :2] - a
    u = r @ t; v = r @ n
    m = (np.abs(v) < grub / 2) & (u > -0.05) & (u < dl + 0.05)
    S = np.stack([u[m], Q[m, 2]], 1)
    z0 = k['podl']                            # +/-0,00 = podloga kondygnacji, na ktorej wskazano przekroj
    S[:, 1] -= z0
    from dxf_wspolne import podzialka
    d = nowy_dxf((('PRZEKROJ', 7), ('PRZEKROJ_PUNKTY', 8), ('POZIOMY', 3), ('OPIS', 2), ('SKALA', 7)))
    msp = d.modelspace(); pl_ = linie(S, 0.02)
    for pl in pl_:
        msp.add_lwpolyline([(float(x), float(y)) for x, y in pl], dxfattribs={'layer': 'PRZEKROJ'})
    for x, y in np.unique(np.round(S / 0.02).astype(np.int64), axis=0) * 0.02:
        msp.add_point((float(x), float(y)), dxfattribs={'layer': 'PRZEKROJ_PUNKTY'})
    for kk in KD:                             # poziomy podlog i sufitow wszystkich kondygnacji
        for zz, op in ((kk['podl'] - z0, f"podloga k{kk['nr']}"), (kk['suf'] - z0, f"sufit k{kk['nr']}")):
            msp.add_line((-0.6, zz), (dl + 0.6, zz), dxfattribs={'layer': 'POZIOMY', 'linetype': 'DASHED'})
            msp.add_text(f"{'+' if zz >= 0 else ''}{zz:.2f} {op}".replace('.', ','), height=0.12, dxfattribs={'layer': 'POZIOMY'}).set_placement((dl + 0.7, zz))
    zmax = float(S[:, 1].max()) if len(S) else 3.0; zmin = float(S[:, 1].min()) if len(S) else 0.0
    msp.add_text(f'PRZEKROJ {nazwa}-{nazwa}', height=0.35, dxfattribs={'layer': 'OPIS'}).set_placement((0, zmax + 0.6))
    msp.add_text(f'{nazwa}', height=0.3, dxfattribs={'layer': 'OPIS'}).set_placement((-0.5, zmax + 0.1))
    msp.add_text(f'{nazwa}', height=0.3, dxfattribs={'layer': 'OPIS'}).set_placement((dl + 0.2, zmax + 0.1))
    msp.add_text(f"od ({a[0]:.2f}; {a[1]:.2f}) do ({b[0]:.2f}; {b[1]:.2f}), dlugosc {dl:.2f} m, grubosc plastra {grub * 100:.0f} cm, "
                 f"+/-0,00 = podloga kondygnacji {kond}".replace('.', ','), height=0.12, dxfattribs={'layer': 'OPIS'}).set_placement((0, zmax + 0.35))
    podzialka(msp, 0.0, zmin - 1.0)
    plik = os.path.join(wy, f'przekroj_{nazwa}.dxf'); d.saveas(plik)
    # podglad PNG
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(min(24, 3 + dl / 1.5), min(14, 2 + (zmax - zmin) / 1.5)))
    try:                                       # 4.12 (Piotr): kolorowe jak w 3D
        from l2_pdf import kolory_wys
        kol_ = kolory_wys(S[::2, 1])[0]
    except Exception:
        kol_ = '0.55'
    ax.scatter(S[::2, 0], S[::2, 1], s=0.6, c=kol_, lw=0)
    for pl in pl_:
        ax.plot(pl[:, 0], pl[:, 1], '-', color='k', lw=0.9)
    for kk in KD:
        for zz in (kk['podl'] - z0, kk['suf'] - z0):
            ax.axhline(zz, color='tab:green', ls='--', lw=0.6)
            ax.text(dl + 0.1, zz, f'{zz:+.2f}'.replace('.', ','), color='tab:green', fontsize=8, va='bottom')
    ax.set_aspect('equal'); ax.grid(alpha=.25); ax.set_title(f'Przekroj {nazwa}-{nazwa}  (dlugosc {dl:.2f} m)'.replace('.', ','))
    fig.tight_layout(); fig.savefig(os.path.join(wy, f'przekroj_{nazwa}.png'), dpi=110); plt.close(fig)
    wys = round(k['suf'] - k['podl'], 3)
    L.append({'nazwa': nazwa, 'a': [round(float(x), 3) for x in a], 'b': [round(float(x), 3) for x in b], 'kond': kond,
              'dl': round(dl, 3), 'grub': grub, 'punktow': int(len(S)), 'wys_srodek': wys})
    L.sort(key=lambda p: (len(p['nazwa']), p['nazwa'])); zapisz_przekroje(wy, L)
    rzut_z_przekrojami(wy, PL, L)
    print(f'zapisano {plik}: {len(S)} pkt, {len(pl_)} polilinii, dl. {dl:.2f} m')
    print('NAZWA', nazwa); print('PLIK', os.path.basename(plik))
    return nazwa


def rzut_z_przekrojami(wy, PL, L):
    """rzut.dxf + linie przekrojow z oznaczeniami (A-A, strzalki kierunku patrzenia) -> rzut_przekroje.dxf;
    to samo dla ciecie_*.dxf, jesli sa."""
    import ezdxf, glob
    try:
        import rzut_dxf; rzut_dxf.zapewnij(wy)                  # rzut.dxf powstaje na zadanie (4.12.2026)
    except Exception as e:
        print('rzut.dxf z danych nieudany:', e)
    for src in [os.path.join(wy, 'rzut.dxf')] + sorted(glob.glob(os.path.join(wy, 'ciecie_[0-9][0-9][0-9].dxf'))):
        if not os.path.exists(src):
            continue
        d = ezdxf.readfile(src)
        if 'PRZEKROJE' not in d.layers:
            d.layers.add('PRZEKROJE', color=6)
        msp = d.modelspace()
        for e in list(msp.query('*[layer=="PRZEKROJE"]')):
            msp.delete_entity(e)
        for p in L:
            k = next((k for k in PL['kondygnacje'] if k['nr'] == p['kond']), PL['kondygnacje'][0]); dx = k['dx']
            a = np.array(p['a']) + [dx, 0]; b = np.array(p['b']) + [dx, 0]
            t = (b - a) / max(1e-9, np.hypot(*(b - a))); n = np.array([-t[1], t[0]])
            msp.add_line(tuple(a - t * 0.5), tuple(b + t * 0.5), dxfattribs={'layer': 'PRZEKROJE', 'linetype': 'DASHDOT'})
            for q, s_ in ((a - t * 0.5, -1), (b + t * 0.5, 1)):
                msp.add_lwpolyline([tuple(q), tuple(q + n * 0.6), tuple(q + n * 0.45 + t * 0.08), tuple(q + n * 0.6), tuple(q + n * 0.45 - t * 0.08)],
                                   dxfattribs={'layer': 'PRZEKROJE'})
                msp.add_text(p['nazwa'], height=0.3, dxfattribs={'layer': 'PRZEKROJE'}).set_placement(tuple(q + n * 0.75 + t * s_ * 0.1))
        d.saveas(src[:-4] + '_przekroje.dxf')
    # rzut z recznie poprawionymi pomieszczeniami bierze rzut_przekroje.dxf - odswiezyc po zmianie przekrojow
    if os.path.exists(os.path.join(wy, 'pomieszczenia_poprawione.json')):
        try:
            from l2_pom_edycja import zapisz_wyniki
            zapisz_wyniki(wy, PL, json.load(open(os.path.join(wy, 'pomieszczenia_poprawione.json'), encoding='utf-8')))
        except Exception as e:
            print('rzut_poprawiony pominiety:', e)


def usun(wy, nazwa):
    L = [p for p in przekroje(wy) if p['nazwa'] != nazwa]; zapisz_przekroje(wy, L)
    for e in ('dxf', 'png'):
        try:
            os.remove(os.path.join(wy, f'przekroj_{nazwa}.{e}'))
        except OSError:
            pass
    if os.path.exists(os.path.join(wy, 'plan.json')):
        rzut_z_przekrojami(wy, plan(wy), L)
    print('usunieto', nazwa)


# ---------------------------------------------------------------- model 3D
def model3d(wy, grub_sc=0.10, voxel=0.06, maks=150000):
    PL = plan(wy)
    V, F = [], []                                          # wierzcholki i trojkaty

    def prost(p0, p1, z0, z1):
        """Sciana jako prostopadloscian grubosci grub_sc wzdluz odcinka p0-p1."""
        p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
        L_ = np.hypot(*(p1 - p0))
        if L_ < 0.03:
            return
        t = (p1 - p0) / L_; n = np.array([-t[1], t[0]]) * grub_sc / 2
        rog = [p0 - n, p1 - n, p1 + n, p0 + n]
        i0 = len(V)
        for z in (z0, z1):
            for c in rog:
                V.append((c[0], c[1], z))
        q = [(0, 1, 2, 3), (4, 7, 6, 5), (0, 4, 5, 1), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)]
        for a, b, c, d in q:
            F.append((i0 + a, i0 + b, i0 + c)); F.append((i0 + a, i0 + c, i0 + d))

    for k in PL['kondygnacje']:
        for pl in k['sciany']:
            for p0, p1 in zip(pl[:-1], pl[1:]):
                prost(p0, p1, k['podl'], k['suf'])
        # posadzka: prostokat obrysu kondygnacji (cienka plyta 5 cm) - punkt odniesienia w CAD
        mn, mx = np.array(k['min']), np.array(k['max']); z = k['podl']; i0 = len(V)
        for zz in (z - 0.05, z):
            for c in ((mn[0], mn[1]), (mx[0], mn[1]), (mx[0], mx[1]), (mn[0], mx[1])):
                V.append((c[0], c[1], zz))
        for a, b, c, d in [(0, 1, 2, 3), (4, 7, 6, 5), (0, 4, 5, 1), (1, 5, 6, 2), (2, 6, 7, 3), (3, 7, 4, 0)]:
            F.append((i0 + a, i0 + b, i0 + c)); F.append((i0 + a, i0 + c, i0 + d))
    V = np.asarray(V, float); F = np.asarray(F, int)
    # OBJ
    with open(os.path.join(wy, 'model3d.obj'), 'w') as f:
        f.write('# GOLlidar L2: sciany wyciagniete od podlogi do sufitu, metry\n')
        f.writelines(f'v {x:.3f} {y:.3f} {z:.3f}\n' for x, y, z in V)
        f.writelines(f'f {a + 1} {b + 1} {c + 1}\n' for a, b, c in F)
    # STL (binarny)
    with open(os.path.join(wy, 'model3d.stl'), 'wb') as f:
        f.write(b'GOLlidar L2 model 3D'.ljust(80, b' ')); f.write(struct.pack('<I', len(F)))
        T = V[F]; N = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0]); N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
        rek = np.zeros(len(F), dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('a', '<u2')]); rek['n'] = N; rek['v'] = T
        f.write(rek.tobytes())
    # DXF 3D (3DFACE)
    d = nowy_dxf((('SCIANY_3D', 7), ('POSADZKA_3D', 8)))
    msp = d.modelspace()
    for a, b, c in F:
        msp.add_3dface([tuple(V[a]), tuple(V[b]), tuple(V[c]), tuple(V[c])], dxfattribs={'layer': 'SCIANY_3D'})
    d.saveas(os.path.join(wy, 'model3d.dxf'))
    # chmura: DXF z punktami 3D (przerzedzona) i PLY (pelna)
    P = chmura(wy)
    from l2_podglad3d import podglad
    Q, _ = podglad(P.astype(float), voxel, maks)
    d = nowy_dxf((('CHMURA', 8),)); msp = d.modelspace()
    for x, y, z in Q:
        msp.add_point((float(x), float(y), float(z)), dxfattribs={'layer': 'CHMURA'})
    d.saveas(os.path.join(wy, 'chmura3d.dxf'))
    with open(os.path.join(wy, 'chmura.ply'), 'wb') as f:
        f.write(f'ply\nformat binary_little_endian 1.0\ncomment GOLlidar L2\nelement vertex {len(P)}\nproperty float x\nproperty float y\nproperty float z\nend_header\n'.encode())
        f.write(P.astype('<f4').tobytes())
    G = chmura_gesta(wy)
    zapisz_las(os.path.join(wy, 'chmura.las'), G)
    zapisz_las(os.path.join(wy, 'chmura_budynek.las'), przytnij_do_budynku(G, PL))
    print(f'model 3D: {len(F)} trojkatow; chmura3d.dxf {len(Q)} pkt; chmura.ply {len(P)} pkt; chmura.las {len(G)} pkt')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('co', choices=('poziomy', 'pionowy', 'usun', 'model3d')); ap.add_argument('wynik')
    ap.add_argument('--h', type=float, default=1.0); ap.add_argument('--grub', type=float)
    for x in ('ax', 'ay', 'bx', 'by'):
        ap.add_argument('--' + x, type=float)
    ap.add_argument('--kond', type=int); ap.add_argument('--nazwa')
    ap.add_argument('--hk', help='wysokosci ciecia kondygnacji: 0:2.6,1:0.5')
    a = ap.parse_args()
    if a.nazwa and not (a.nazwa.isalnum() and len(a.nazwa) <= 4):
        raise SystemExit('nazwa przekroju: litery/cyfry, do 4 znakow')
    if a.co == 'poziomy':
        poziomy(a.wynik, a.h, a.grub or 0.05, {int(x.split(':')[0]): float(x.split(':')[1]) for x in a.hk.split(',')} if a.hk else None)
    elif a.co == 'pionowy':
        pionowy(a.wynik, (a.ax, a.ay), (a.bx, a.by), a.kond, a.nazwa, a.grub or 0.10)
    elif a.co == 'usun':
        usun(a.wynik, a.nazwa)
    else:
        model3d(a.wynik)


if __name__ == '__main__':
    main()
