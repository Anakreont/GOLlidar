"""Punkty-fantomy z odbic (lustro, szyba, kabina prysznicowa) - 7.12.2026.

Piotr: w przekroju lazienki (testy 1, 3, 6) pochylona "sciana" i "podloga" schodzace ponizej podlogi. Diagnoza: kilkanascie
punktow na plaster z jednej chwili nagrania, czujnik 4-5 m dalej, wiazka przez drzwi w lustro / szybe kabiny. Lidar podaje
wtedy punkt na przedluzeniu promienia - w powietrzu albo za sciana / pod podloga. To nie blad skladania mapy.

Fantom poznajemy po dwoch rzeczach naraz:
  1. SLABE OPARCIE - w kostce 15 cm wokol punktu jest malo pomiarow (prawdziwa powierzchnia ogladana z marszu ma ich setki),
  2. PRZECZY MU INNY POMIAR - (a) przez to miejsce przelatuje wiele promieni, ktore trafily dalej (wolna przestrzen), albo
     (b) promien do tego punktu przebil po drodze pewna powierzchnie (podloge, sciane): duzo trafien, prawie zadnych przelotow.
Punkt slabo oparty, ale niczym nie zaprzeczony (daleki plot, drzewo, cos widziane raz przez okno) ZOSTAJE.

    from l2_fantomy import fantomy
    zle = fantomy(konce, zrodla_promieni)          # -> obiekt z .maska(P) (True = fantom) i .promienie (True = promien do fantomu)
    python3 l2_fantomy.py <katalog z chmura_gesta.pcd i promienie.npz> [--zapisz] [--png plik]
"""
import os
import sys
import numpy as np
from scipy import ndimage

KOM = float(os.environ.get('L2_FANTOMY_KOM', '0.05'))          # komorka siatki [m]
SLABE = float(os.environ.get('L2_FANTOMY_SLABE', '12'))         # oparcie: najwyzej tyle pomiarow w kostce 3x3x3 komorki
PRZELOT = float(os.environ.get('L2_FANTOMY_PRZELOT', '3'))      # (a) przelotow >= PRZELOT * oparcie + 5
PEWNA = float(os.environ.get('L2_FANTOMY_PEWNA', '20'))         # (b) pewna powierzchnia: >= tyle trafien w kostce 3x3x3 (i >= pol typowego)...
PEWNA_PRZEL = 0.1                                                # ...i przelotow przez komorke najwyzej 0.1 * tego
MARG = 0.30                                                      # bez pierwszych / ostatnich 30 cm promienia (szum trasy, ukosne trafienia)
MARG_B = float(os.environ.get('L2_FANTOMY_MARG_B', '0.12'))      # (b) koniec promienia: 12 cm - fantom tuz za podloga / sciana (7.12: lazienka)


class Fantomy:
    def __init__(self, o, ksz, zle, prom, stat):
        self.o, self.ksz, self.zle, self.promienie, self.stat = o, ksz, zle, prom, stat

    def maska(self, P):
        """True = punkt chmury lezy w komorce uznanej za fantom."""
        ijk = np.floor((np.asarray(P, np.float64)[:, :3] - self.o) / KOM).astype(np.int64)
        ok = np.all((ijk >= 0) & (ijk < self.ksz), axis=1)
        m = np.zeros(len(P), bool)
        m[ok] = self.zle[ijk[ok, 0], ijk[ok, 1], ijk[ok, 2]]
        return m


def _przeloty(O, E, o, ksz, fun, porcja=24_000_000, marg_k=None):
    """Idzie wzdluz promieni krokiem KOM (bez marginesow MARG); fun(numery promieni, plaskie numery komorek) dla kazdej porcji."""
    d = E - O; L = np.linalg.norm(d, axis=1); d /= np.maximum(L, 1e-9)[:, None]
    mk = MARG if marg_k is None else marg_k                          # margines przy koncu promienia
    nk = np.floor((L - MARG - mk) / KOM).astype(np.int64)
    kol = np.argsort(-nk); nk_s = nk[kol]
    bi, bf, ile = [], [], 0
    for s in range(int(max(0, nk_s[0])) if len(nk_s) else 0):
        n_akt = int(np.searchsorted(-nk_s, -s, side='left'))    # promienie o nk > s (posortowane malejaco)
        if n_akt == 0:
            break
        a = kol[:n_akt]
        p = O[a] + d[a] * (MARG + (s + 0.5) * KOM)
        ijk = np.floor((p - o) / KOM).astype(np.int64)
        ok = np.all((ijk >= 0) & (ijk < ksz), axis=1)
        bi.append(a[ok]); bf.append(np.ravel_multi_index(ijk[ok].T, ksz)); ile += int(ok.sum())
        if ile > porcja:
            fun(np.concatenate(bi), np.concatenate(bf)); bi, bf, ile = [], [], 0
    if ile:
        fun(np.concatenate(bi), np.concatenate(bf))


def fantomy(konce, zrodla, P=None, log=print):
    """konce, zrodla: N x 3 (koniec i poczatek kazdego promienia). P: chmura do wyznaczenia zasiegu siatki (domyslnie konce).
    Zwraca Fantomy albo None (za malo danych / siatka za duza)."""
    global KOM
    E = np.asarray(konce, np.float64); O = np.asarray(zrodla, np.float64)
    if len(E) < 10000:
        return None
    B = E if P is None else np.asarray(P, np.float64)[:, :3]
    lo = np.percentile(B, 0.05, axis=0) - 0.5; hi = np.percentile(B, 99.95, axis=0) + 0.5
    while np.prod(np.ceil((hi - lo) / KOM)) > 1.5e8:               # ogromny obiekt: grubsza siatka zamiast gigabajtow pamieci
        KOM *= 1.5
    ksz = tuple(int(x) for x in np.ceil((hi - lo) / KOM)); n_kom = int(np.prod(ksz))
    ijk = np.floor((E - lo) / KOM).astype(np.int64); wE = np.all((ijk >= 0) & (ijk < ksz), axis=1)
    fE = np.full(len(E), -1, np.int64); fE[wE] = np.ravel_multi_index(ijk[wE].T, ksz)
    H = np.bincount(fE[wE], minlength=n_kom).astype(np.float32)                       # trafienia w komorce
    T = np.zeros(n_kom, np.float32)                                                   # przeloty przez komorke

    def _licz(_, f):
        T[:] += np.bincount(f, minlength=n_kom)
    _przeloty(O, E, lo, ksz, _licz)
    S = ndimage.uniform_filter(H.reshape(ksz), 3, mode='constant').ravel() * 27.0     # oparcie: trafienia w kostce 3x3x3
    medS = float(np.median(S[H > 0])) if (H > 0).any() else 0.0                       # typowe oparcie prawdziwej powierzchni
    slabe = S <= min(SLABE, 0.15 * medS)
    zle_a = slabe & (T >= PRZELOT * S + 5)
    # (b) promienie, ktorych koniec ma slabe oparcie: czy po drodze przebily pewna powierzchnie
    pewna = (S >= max(PEWNA, 0.5 * medS)) & (T <= PEWNA_PRZEL * S)
    kand = np.where(wE & slabe[np.clip(fE, 0, None)])[0]
    przebil = np.zeros(len(E), bool)
    if len(kand):
        def _prz(a, f):
            przebil[kand[a[pewna[f]]]] = True
        _przeloty(O[kand], E[kand], lo, ksz, _prz, marg_k=MARG_B)
    Hp = np.bincount(fE[przebil], minlength=n_kom).astype(np.float32)
    zle_b = slabe & (Hp >= 1) & (Hp >= 0.5 * H)
    zle = zle_a | zle_b
    prom = np.zeros(len(E), bool); prom[wE] = zle[fE[wE]]
    stat = {'promieni': int(len(E)), 'komorka_cm': round(KOM * 100, 1), 'fantomow_promieni': int(prom.sum()), 'typowe_oparcie': round(medS, 1),
            'wolna_przestrzen': int(zle_a[fE[wE]].sum()), 'przez_powierzchnie': int((zle_b & ~zle_a)[fE[wE]].sum())}
    log(f"fantomy: {stat['fantomow_promieni']} z {len(E)} pomiarow ({100 * prom.mean():.2f} %) - w wolnej przestrzeni "
        f"{stat['wolna_przestrzen']}, za przebita powierzchnia {stat['przez_powierzchnie']}")
    return Fantomy(lo, ksz, zle.reshape(ksz), prom, stat)


def _czytaj_pcd(plik):
    with open(plik, 'rb') as f:
        pola, n = [], 0
        while True:
            w = f.readline().decode('ascii', 'replace').strip()
            if w.startswith('FIELDS'):
                pola = w.split()[1:]
            elif w.startswith('POINTS'):
                n = int(w.split()[1])
            elif w.startswith('DATA'):
                break
        A = np.frombuffer(f.read(), np.float32)[:n * len(pola)].reshape(n, len(pola))
    return A[:, :3].copy(), (A[:, pola.index('n')].copy() if 'n' in pola else None)


def main():
    kat = sys.argv[1]; zapisz = '--zapisz' in sys.argv
    png = sys.argv[sys.argv.index('--png') + 1] if '--png' in sys.argv else None
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    Z = np.load(os.path.join(kat, 'promienie.npz'))
    zr = np.clip(Z['zr'].astype(np.int64), 0, len(Z['zrodla']) - 1); O = Z['zrodla'][zr].astype(np.float64); E = Z['konce'].astype(np.float64)
    F = fantomy(E, O)
    if F is None:
        print('za malo promieni'); return
    wyn = {}
    for nz in ('chmura_gesta.pcd', 'chmura_pelna.pcd'):
        p = os.path.join(kat, nz)
        if not os.path.isfile(p):
            continue
        P, n = _czytaj_pcd(p); m = F.maska(P); wyn[nz] = (P, m)
        print(f'{nz}: {int(m.sum())} fantomow z {len(P)} punktow ({100 * m.mean():.2f} %)')
        if zapisz and m.any():
            from l2_petle import zapisz_pcd
            if not os.path.exists(p + '.przed_fantomami'):
                os.replace(p, p + '.przed_fantomami')
            zapisz_pcd(p, P[~m], None if n is None else n[~m])
    if zapisz and F.promienie.any():
        p = os.path.join(kat, 'promienie.npz')
        if not os.path.exists(p + '.przed_fantomami'):
            os.replace(p, p + '.przed_fantomami')
        np.savez_compressed(p, konce=Z['konce'][~F.promienie], zr=Z['zr'][~F.promienie], zrodla=Z['zrodla'])
        for nz in ('podglad3d.bin', 'podglad3d_gesty.bin'):
            if os.path.exists(os.path.join(kat, nz)):
                os.remove(os.path.join(kat, nz))
    if png and wyn:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        P, m = wyn.get('chmura_pelna.pcd') or wyn['chmura_gesta.pcd']
        h, e = np.histogram(P[:, 2], bins=np.arange(P[:, 2].min(), P[:, 2].max(), 0.02)); zs = np.median(Z['zrodla'][:, 2])
        d = e[:-1] < zs - 0.5; zf = e[:-1][d][np.argmax(h[d])] if d.any() else P[:, 2].min()
        fig, ax = plt.subplots(1, 3, figsize=(21, 7), dpi=70)
        w = (P[:, 2] > zf + 1.0) & (P[:, 2] < zf + 1.8); i = np.where(w & ~m)[0][::5]
        ax[0].plot(P[i, 0], P[i, 1], ',', color='0.6'); ax[0].plot(P[m, 0], P[m, 1], 'r.', ms=1.5); ax[0].set_aspect('equal')
        ax[0].set_title('z gory: pas 100-180 cm (szare), WSZYSTKIE fantomy (czerwone)')
        i = np.where(w)[0]; ax[1].plot(P[i[::3], 0], P[i[::3], 1], ',', color='0.6'); j = i[m[i]]; ax[1].plot(P[j, 0], P[j, 1], 'r.', ms=2); ax[1].set_aspect('equal')
        ax[1].set_title(f'tylko pas 100-180 cm: usuwane {len(j)} z {len(i)} ({100 * len(j) / max(1, len(i)):.2f} %)')
        i = np.where(~m)[0][::6]; ax[2].plot(P[i, 1], P[i, 2], ',', color='0.6'); ax[2].plot(P[m, 1], P[m, 2], 'r.', ms=1.5); ax[2].set_aspect('equal')
        ax[2].set_title('z boku (os Y - wysokosc)')
        plt.tight_layout(); fig.savefig(png, pil_kwargs={'quality': 50} if png.endswith('.jpg') else {})
    return F


if __name__ == '__main__':
    main()
