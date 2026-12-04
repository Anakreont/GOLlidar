"""Promienie pomiarow (skad - dokad lecial kazdy pomiar) -> otwory w scianach i wolna przestrzen (R3, 3.12.2026).

Dotad otwor = "brak punktow w siatce sciany": dol scian czujnik widzi slabo, meble zaslaniaja, wiec puste komorki zlewaly
sie w nieregularne plamy i okna/drzwi wychodzily przypadkowo. Promien, ktory PRZESZEDL przez plaszczyzne sciany i trafil
dalej, jest dowodem otworu; promien zakonczony na scianie - dowodem sciany. Dane: promienie.npz z l2_petle.gesta_chmura
(konce N x 3, zr = numer polozenia czujnika, zrodla M x 3).

    from l2_promienie import wczytaj, otwory_z_promieni, wolna_przestrzen
"""
import os
import numpy as np
from scipy import ndimage


def wczytaj(plik):
    """promienie.npz -> (zrodla N x 3 f32, konce N x 3 f32) albo None."""
    if not plik or not os.path.exists(plik):
        return None
    Z = np.load(plik)
    zr = np.clip(Z['zr'].astype(np.int64), 0, len(Z['zrodla']) - 1)
    return Z['zrodla'][zr].astype(np.float32), Z['konce'].astype(np.float32)


def przeksztalc(pr, R2=None, srodek=None, poziom=None):
    """Te same przeksztalcenia co chmura w l2_rzut: obrot w rzucie (R2 2x2 wokol srodka) i poziomowanie
    (poziom = [a, b, x0, y0]: z -= a(x-x0) + b(y-y0))."""
    if pr is None:
        return None
    O, E = pr[0].copy(), pr[1].copy()
    for A in (O, E):
        if R2 is not None:
            c = np.zeros(2) if srodek is None else np.asarray(srodek, float)
            A[:, :2] = (A[:, :2] - c) @ np.asarray(R2, float).T + c
        if poziom is not None:
            a, b, x0, y0 = poziom
            A[:, 2] -= a * (A[:, 0] - x0) + b * (A[:, 1] - y0)
    return O, E


def kondygnacja(pr, z0, z1):
    """Promienie wyslane z wysokosci z0..z1 (czujnik na tej kondygnacji)."""
    if pr is None:
        return None
    m = (pr[0][:, 2] > z0) & (pr[0][:, 2] < z1)
    return pr[0][m], pr[1][m]


def _prostokaty(M, min_wyp=0.55):
    """Spojne obszary maski -> (i0, i1, j0, j1, wypelnienie); obszar poszarpany dzielony nie jest - odpada na wypelnieniu."""
    lab, n = ndimage.label(M)
    out = []
    for k, sl in enumerate(ndimage.find_objects(lab), 1):
        m = lab[sl] == k
        # rdzen prostokata: wiersze i kolumny zapelnione w >= 50 % (pojedyncze "wasy" nie rozciagaja otworu)
        wi = np.flatnonzero(m.mean(1) >= 0.5); wj = np.flatnonzero(m.mean(0) >= 0.5)
        if not len(wi) or not len(wj):
            continue
        i0, i1, j0, j1 = wi[0], wi[-1] + 1, wj[0], wj[-1] + 1
        wyp = float(m[i0:i1, j0:j1].mean())
        if wyp >= min_wyp:
            out.append((sl[0].start + i0, sl[0].start + i1, sl[1].start + j0, sl[1].start + j1, wyp))
    return out


def otwory_z_promieni(pr, sciany, podl, suf, kom=0.05, tol=0.08, za=0.20, min_przejsc=3, log=print):
    """Okna, drzwi i przejscia w scianach z promieni. sciany: lista polilinii / odcinkow (N x 2). Dla kazdego odcinka
    siatka kom x kom w plaszczyznie sciany (wzdluz x wysokosc):
      przejscia = promienie przecinajace plaszczyzne i konczace sie >= `za` za nia,
      trafienia = promienie zakonczone w plaszczyznie (+-tol).
    Komorka otwarta: przejsc >= min_przejsc i wiecej niz trafien. Prostokaty: drzwi (od podlogi, wys. >= 1,75 m,
    szer. 0,55-2,6 m), okno (parapet >= 0,3 m), przejscie (otwor do samego sufitu - brak sciany, nie drzwi).
    Otwory widziane z obu lic tej samej sciany (rownolegle odcinki do 60 cm od siebie) laczone w jeden.
    Zwraca liste slownikow w formacie l2_rzut.otwory (+ 'przejsc': liczba promieni, 'zrodlo': 'promienie')."""
    if pr is None or len(pr[0]) < 1000:
        return []
    O0, E0 = pr[0].astype(np.float64), pr[1].astype(np.float64)
    kol_ = np.argsort(np.minimum(O0[:, 0], E0[:, 0]), kind='stable'); O0, E0 = O0[kol_], E0[kol_]   # po min x - wycinek przez searchsorted
    H = suf - podl; nz = max(1, int(np.ceil(H / kom)))
    # 4.12.2026: wstepny wybor promieni po prostokacie otaczajacym (dawniej kazdy odcinek sciany liczyl na wszystkich
    # promieniach - 24 s na 3 kondygnacje). Promien, ktorego prostokat nie dotyka odcinka poszerzonego o 0,85 m, nie spelnia
    # zadnego warunku nizej (trafienie +-tol, przejscie przez odcinek, punkt przed sciana do 0,8 m) - wynik bez zmian.
    bx0, bx1 = np.minimum(O0[:, 0], E0[:, 0]), np.maximum(O0[:, 0], E0[:, 0])
    by0, by1 = np.minimum(O0[:, 1], E0[:, 1]), np.maximum(O0[:, 1], E0[:, 1])
    PAS = max(tol, 0.8) + 0.05
    wyn = []
    for pl in sciany:
        pl = np.asarray(pl, float)
        for a, b in zip(pl[:-1], pl[1:]):
            L = float(np.hypot(*(b - a)))
            if L < 0.5:
                continue
            hi = int(np.searchsorted(bx0, max(a[0], b[0]) + PAS, 'right'))
            w_ = np.flatnonzero((bx1[:hi] >= min(a[0], b[0]) - PAS) &
                                (by1[:hi] >= min(a[1], b[1]) - PAS) & (by0[:hi] <= max(a[1], b[1]) + PAS))
            if len(w_) < 20:
                continue
            O, E = O0[w_], E0[w_]
            t = (b - a) / L; n = np.array([-t[1], t[0]])
            do = (O[:, :2] - a) @ n; de = (E[:, :2] - a) @ n
            # trafienia w sciane
            mt = np.abs(de) < tol
            st_ = (E[mt, :2] - a) @ t; zt_ = E[mt, 2] - podl
            okt = (st_ > 0) & (st_ < L) & (zt_ > 0) & (zt_ < H)
            ns = max(1, int(np.ceil(L / kom)))
            T = np.zeros((ns, nz), np.int32)
            np.add.at(T, (np.clip((st_[okt] / kom).astype(int), 0, ns - 1), np.clip((zt_[okt] / kom).astype(int), 0, nz - 1)), 1)
            # przejscia przez plaszczyzne
            mp = (do * de < 0) & (np.abs(de) > za) & (np.abs(do) > 0.05)
            if mp.sum() < 20:
                continue
            f = (do[mp] / (do[mp] - de[mp]))[:, None]
            X = O[mp] + (E[mp] - O[mp]) * f
            sx = (X[:, :2] - a) @ t; zx = X[:, 2] - podl
            okx = (sx > 0) & (sx < L) & (zx > 0) & (zx < H)
            if okx.sum() < 20:
                continue
            Pz = np.zeros((ns, nz), np.int32)
            np.add.at(Pz, (np.clip((sx[okx] / kom).astype(int), 0, ns - 1), np.clip((zx[okx] / kom).astype(int), 0, nz - 1)), 1)
            strona = np.sign(np.median(do[mp][okx]))               # z ktorej strony patrzyl czujnik (pomieszczenie)
            # wygladzenie 3x3 (promieni jest co dziesiaty pomiar) i decyzja
            Ps = np.round(ndimage.uniform_filter(Pz.astype(float), 3, mode='constant') * 9)
            Ts = np.round(ndimage.uniform_filter(T.astype(float), 3, mode='constant') * 9)   # zaokraglenie: filtr zostawia 1e-17
            otw = (Ps >= min_przejsc) & (Ps > 1.5 * Ts)
            otw = ndimage.binary_opening(ndimage.binary_closing(otw, np.ones((3, 3))), np.ones((3, 3)))
            # Dolna czesc okna: promienie z glowicy nad parapetem leca w dol i czesto nie trafiaja w nic na zewnatrz (brak
            # powrotu = brak promienia). Otwor rozrasta sie wiec z komorek z przejsciami na sasiednie komorki BEZ trafien
            # w sciane - ale tylko w wierszach, w ktorych sciana obok jest widziana (pokrycie trafieniami >= 25 %; dolu scian
            # czujnik czesto nie widzi wcale) i gdzie nic nie zaslania sciany od strony pomieszczenia (przed).
            if otw.any():
                dp = de * strona
                mprz = (dp > tol) & (dp < 0.8)
                sp_ = (E[mprz, :2] - a) @ t; zp_ = E[mprz, 2] - podl
                okp = (sp_ > 0) & (sp_ < L) & (zp_ > 0) & (zp_ < H)
                Fr = np.zeros((ns, nz), np.int32)
                np.add.at(Fr, (np.clip((sp_[okp] / kom).astype(int), 0, ns - 1), np.clip((zp_[okp] / kom).astype(int), 0, nz - 1)), 1)
                kol = ndimage.binary_dilation(otw.any(1), iterations=3)
                poza = ~kol
                pokr = (Ts[poza] > 0).mean(0) if poza.sum() >= 6 else np.zeros(nz)
                wolne = (Ts == 0) & (ndimage.maximum_filter(Fr, 3, mode='constant') == 0) & (pokr >= 0.25)[None, :]
                otw = ndimage.binary_propagation(otw, mask=otw | wolne)
                otw = ndimage.binary_opening(otw, np.ones((3, 3)))
            for i0, i1, j0, j1, wyp in _prostokaty(otw):
                s0, s1, z0, z1 = i0 * kom, i1 * kom, j0 * kom, j1 * kom
                # dokladne krawedzie: skrajne trafienia w sciane obok otworu (osciez, parapet, nadproze)
                st2, zt2 = st_[okt], zt_[okt]; sm, zm = (s0 + s1) / 2, (z0 + z1) / 2
                pz = (zt2 > z0 + 0.15) & (zt2 < z1 - 0.15)
                l_ = st2[pz & (st2 < sm) & (st2 > s0 - 0.25)]; r_ = st2[pz & (st2 > sm) & (st2 < s1 + 0.25)]
                if len(l_) >= 5: s0 = float(np.percentile(l_, 97))
                if len(r_) >= 5: s1 = float(np.percentile(r_, 3))
                ps = (st2 > s0 + 0.1) & (st2 < s1 - 0.1)
                g_ = zt2[ps & (zt2 > zm) & (zt2 < z1 + 0.25)]; d_ = zt2[ps & (zt2 < zm) & (zt2 > z0 - 0.25)]
                if len(g_) >= 5: z1 = float(np.percentile(g_, 3))
                if len(d_) >= 5: z0 = float(np.percentile(d_, 97))
                elif z0 < 0.25: z0 = 0.0
                szer, wys = s1 - s0, z1 - z0
                if szer < 0.4 or wys < 0.4:
                    continue
                if z1 > H - 0.12:
                    typ = 'przejscie'                               # bez nadproza - brak sciany / otwarte przejscie
                    if szer < 0.6:
                        continue
                elif z0 < 0.25 and wys >= 1.75 and 0.55 <= szer <= 2.6:
                    typ = 'drzwi'
                elif z0 >= 0.3 and szer <= 6.0:
                    typ = 'okno'
                else:
                    continue
                p0, p1 = a + t * s0, a + t * s1
                wyn.append({'typ': typ, 'szer': round(szer, 2), 'wys': round(wys, 2), 'parapet': round(z0, 2) if typ == 'okno' else 0.0,
                            'nadproze': round(z1, 2), 'za_sciana': int(Pz[i0:i1, j0:j1].sum()), 'przejsc': int(Pz[i0:i1, j0:j1].sum()),
                            'zrodlo': 'promienie',
                            'x0': round(float(p0[0]), 3), 'y0': round(float(p0[1]), 3), 'x1': round(float(p1[0]), 3), 'y1': round(float(p1[1]), 3),
                            'nx': round(float(n[0] * strona), 3), 'ny': round(float(n[1] * strona), 3)})
    wyn = _zlacz_lica(wyn)
    log(f"otwory z promieni: {sum(o['typ'] == 'okno' for o in wyn)} okien, {sum(o['typ'] == 'drzwi' for o in wyn)} drzwi, "
        f"{sum(o['typ'] == 'przejscie' for o in wyn)} przejsc")
    return wyn


def _zlacz_lica(ot, max_odl=0.6):
    """Ten sam otwor widziany z obu stron sciany (dwa rownolegle lica) albo z dwoch odcinkow tej samej sciany -> jeden
    (zostaje ten z wieksza liczba promieni)."""
    ot = sorted(ot, key=lambda o: -o['przejsc']); zost = []
    for o in ot:
        a = np.array([o['x0'], o['y0']]); b = np.array([o['x1'], o['y1']]); L = np.hypot(*(b - a))
        if L < 1e-6:
            continue
        t = (b - a) / L; n = np.array([-t[1], t[0]]); dubel = False
        for q in zost:
            if q['typ'] != o['typ']:
                continue
            c = np.array([q['x0'], q['y0']]); d = np.array([q['x1'], q['y1']])
            tq = (d - c) / max(1e-9, np.hypot(*(d - c)))
            if abs(float(t @ tq)) < 0.97:
                continue
            if abs(float(((c + d) / 2 - a) @ n)) > max_odl:
                continue
            s = sorted([float((c - a) @ t), float((d - a) @ t)])
            wsp = min(L, s[1]) - max(0.0, s[0])
            if wsp > 0.5 * min(L, s[1] - s[0]):
                dubel = True; break
        if not dubel:
            zost.append(o)
    return zost


def wolna_przestrzen(pr, z0, z1, kom=0.05, o=None, sh=None):
    """Mapa 2D wolnej przestrzeni w pasie wysokosci z0..z1: ile probek promieni (co pol komorki) wypadlo w komorce,
    bez ostatnich 10 cm przed trafieniem.
    Zwraca (liczniki [nx, ny], poczatek o, kom). Probkowanie promienia co kom/2 na odcinku lezacym w pasie."""
    if pr is None:
        return None
    O, E = pr[0].astype(np.float64), pr[1].astype(np.float64)
    D = E - O; dz = D[:, 2]
    with np.errstate(divide='ignore', invalid='ignore'):
        ta = np.where(np.abs(dz) > 1e-9, (z0 - O[:, 2]) / dz, np.where((O[:, 2] > z0) & (O[:, 2] < z1), -np.inf, np.inf))
        tb = np.where(np.abs(dz) > 1e-9, (z1 - O[:, 2]) / dz, np.where((O[:, 2] > z0) & (O[:, 2] < z1), np.inf, -np.inf))
    t0 = np.clip(np.minimum(ta, tb), 0, 1); t1 = np.clip(np.maximum(ta, tb), 0, 1)
    dl = np.hypot(D[:, 0], D[:, 1])
    t1 = np.minimum(t1, 1 - np.minimum(0.5, 0.10 / np.maximum(dl, 1e-6)))     # bez ostatnich 10 cm przed trafieniem
    m = t1 > t0
    O, D, t0, t1, dl = O[m], D[m], t0[m], t1[m], dl[m]
    if o is None:
        lo = np.minimum(O[:, :2].min(0), (O[:, :2] + D[:, :2]).min(0)) - 0.5
        hi = np.maximum(O[:, :2].max(0), (O[:, :2] + D[:, :2]).max(0)) + 0.5
        o = lo; sh = tuple(((hi - lo) / kom).astype(int) + 1)
    G = np.zeros(sh, np.int32)
    kr = np.ceil((t1 - t0) * dl / (kom * 0.5)).astype(int)
    for a in range(0, len(O), 200000):
        sl = slice(a, a + 200000); k = kr[sl]; nmax = int(k.max()) if len(k) else 0
        if nmax <= 0:
            continue
        u = (np.arange(nmax)[None, :] + 0.5) / np.maximum(k, 1)[:, None]
        ok = np.arange(nmax)[None, :] < k[:, None]
        tt = t0[sl, None] + (t1[sl] - t0[sl])[:, None] * u
        x = O[sl, 0, None] + D[sl, 0, None] * tt; y = O[sl, 1, None] + D[sl, 1, None] * tt
        i = ((x[ok] - o[0]) / kom).astype(int); j = ((y[ok] - o[1]) / kom).astype(int)
        w = (i >= 0) & (i < sh[0]) & (j >= 0) & (j < sh[1])
        np.add.at(G.reshape(-1), i[w] * sh[1] + j[w], 1)
    return G, np.asarray(o, float), kom
