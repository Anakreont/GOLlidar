"""Porzadek w otworach rzutu (3.12.2026, Piotr: "okna wewnatrz budynku w sciankach wewnetrznych to nieporozumienie,
raczej drzwi program powinien szukac i wpasowywac").

popraw(otwory, sciany, Wp, trasa):
 1. obrys budynku z punktow scian; otwor glebiej niz 0,7 m od obrysu lezy w scianie WEWNETRZNEJ;
 2. okno w scianie wewnetrznej: gdy ma wymiary drzwi (szerokosc 0,55-1,30 m, nadproze 1,85-2,30 m) staje sie drzwiami
    (dol zaslonil mebel albo skrzydlo), inaczej znika (przeswit nad szafka, polka, lustro);
 3. drzwi z trasy: operator przeszedl przez linie sciany -> tam sa drzwi. Szerokosc z przerwy w punktach sciany wokol
    miejsca przejscia (0,55-1,40 m), a gdy przerwy nie widac - 0,85 m. Nie dublujemy drzwi juz znalezionych.
Wylaczenie: L2_OTWORY_POPRAW=0.
"""
import os
import numpy as np
from scipy import ndimage

GLEB_ZEWN = 0.7


def glebokosc_fn(Wp, kom=0.10, domk=1.5):
    """Funkcja: punkt (x, y) -> odleglosc [m] od obrysu budynku do wnetrza (0 = na obrysie albo na zewnatrz)."""
    Wp = np.asarray(Wp, float)
    if len(Wp) < 50:
        return lambda x, y: 0.0
    o = Wp.min(0) - 2 * domk; n = np.ceil((Wp.max(0) + 2 * domk - o) / kom).astype(int) + 1
    M = np.zeros(n, bool); q = np.floor((Wp - o) / kom).astype(int); M[q[:, 0], q[:, 1]] = True
    r = int(round(domk / kom)); yy, xx = np.ogrid[-r:r + 1, -r:r + 1]
    M = ndimage.binary_fill_holes(ndimage.binary_closing(M, xx * xx + yy * yy <= r * r))
    Dm = ndimage.distance_transform_edt(M) * kom

    def f(x, y):
        i, j = int((x - o[0]) / kom), int((y - o[1]) / kom)
        return float(Dm[i, j]) if 0 <= i < n[0] and 0 <= j < n[1] else 0.0
    return f


def _odcinki(sciany):
    for pl in sciany:
        pl = np.asarray(pl, float)
        for a, b in zip(pl[:-1], pl[1:]):
            if np.hypot(*(b - a)) >= 0.3:
                yield a, b


def przerwy(sciany, min_sz=0.5, max_sz=1.5):
    """Przerwy miedzy koncami odcinkow lezacych na jednej linii (sciana narysowana z otworem) -> lista (a, b)."""
    S = list(_odcinki(sciany)); out = []
    for i in range(len(S)):
        a0, b0 = S[i]; t0 = (b0 - a0) / np.hypot(*(b0 - a0)); n0 = np.array([-t0[1], t0[0]])
        for j in range(i + 1, len(S)):
            a1, b1 = S[j]; t1 = (b1 - a1) / np.hypot(*(b1 - a1))
            if abs(t0 @ t1) < 0.996 or max(abs((a1 - a0) @ n0), abs((b1 - a0) @ n0)) > 0.15:
                continue
            pary = [(p, q) for p in (a0, b0) for q in (a1, b1)]
            p, q = min(pary, key=lambda pq: np.hypot(*(pq[0] - pq[1])))
            d = np.hypot(*(p - q))
            lo0, hi0 = sorted(((a0 - a0) @ t0, (b0 - a0) @ t0)); lo1, hi1 = sorted(((a1 - a0) @ t0, (b1 - a0) @ t0))
            if min_sz <= d <= max_sz and (lo1 >= hi0 - 0.05 or lo0 >= hi1 - 0.05):      # obok siebie, nie na zakladke
                out.append((p, q))
    return out


def drzwi_z_trasy(sciany, Wp, trasa, istniejace, log=print):
    T = np.asarray(trasa, float) if trasa is not None else np.zeros((0, 2))
    if len(T) < 2:
        return []
    Wp = np.asarray(Wp, float)
    p, r = T[:-1], T[1:] - T[:-1]
    dl = np.hypot(r[:, 0], r[:, 1]); ok = (dl > 1e-4) & (dl < 1.0)               # bez skokow trasy
    p, r = p[ok], r[ok]
    przec = []                                                                    # (punkt, a, b, czy przerwa w rysunku sciany)
    for a, b, prz_ in [(a, b, True) for a, b in przerwy(sciany)] + [(a, b, False) for a, b in _odcinki(sciany)]:
        s = b - a; L = np.hypot(*s); rs = r[:, 0] * s[1] - r[:, 1] * s[0]
        with np.errstate(divide='ignore', invalid='ignore'):
            qp = a - p
            t = (qp[:, 0] * s[1] - qp[:, 1] * s[0]) / rs
            u = (qp[:, 0] * r[:, 1] - qp[:, 1] * r[:, 0]) / rs
        kat = np.abs(rs) / (np.hypot(r[:, 0], r[:, 1]) * L + 1e-12)               # sin kata miedzy trasa a sciana
        m = np.isfinite(t) & (t >= 0) & (t <= 1) & (u >= 0) & (u <= 1) & (kat > 0.5)
        for i in np.flatnonzero(m):
            przec.append((p[i] + t[i] * r[i], a, b, prz_))
    wyn = []
    for c, a, b, prz_ in przec:
        if any(np.hypot(*(c - d['_c'])) < 0.7 for d in wyn):
            continue
        if any(np.hypot(c[0] - (o['x0'] + o['x1']) / 2, c[1] - (o['y0'] + o['y1']) / 2) < 0.8 for o in istniejace if o['typ'] == 'drzwi'):
            continue
        s = b - a; L = np.hypot(*s); t_ = s / L; n_ = np.array([-t_[1], t_[0]])
        sc = float((c - a) @ t_)
        # przerwa w punktach sciany wokol miejsca przejscia (pas 8 cm od linii sciany)
        szer = 0.85; s0, s1 = sc - 0.425, sc + 0.425; pewna = False
        if prz_:                                                                  # drzwi = cala przerwa w rysunku sciany
            s0, s1, szer, pewna = 0.0, L, L, True
        elif len(Wp):
            d = Wp - a; wz = d @ t_; pop = np.abs(d @ n_)
            w = wz[(pop < 0.08) & (wz > sc - 1.6) & (wz < sc + 1.6)]
            lewo = w[w < sc]; prawo = w[w > sc]
            if len(lewo) >= 3 and len(prawo) >= 3:
                l_, p_ = float(lewo.max()), float(prawo.min())
                if 0.55 <= p_ - l_ <= 1.40:
                    s0, s1, szer, pewna = l_, p_, p_ - l_, True
        p0, p1 = a + t_ * s0, a + t_ * s1
        wyn.append({'typ': 'drzwi', 'szer': round(szer, 2), 'wys': 2.0, 'parapet': 0.0, 'nadproze': 2.0, 'zrodlo': 'trasa',
                    'szer_pewna': pewna, 'x0': round(float(p0[0]), 3), 'y0': round(float(p0[1]), 3),
                    'x1': round(float(p1[0]), 3), 'y1': round(float(p1[1]), 3), 'nx': round(float(n_[0]), 3), 'ny': round(float(n_[1]), 3),
                    '_c': c})
    for d in wyn:
        d.pop('_c')
    return wyn


def popraw(otwory, sciany, Wp, trasa=None, log=print):
    if os.environ.get('L2_OTWORY_POPRAW', '1') == '0':
        return otwory
    gl = glebokosc_fn(Wp)
    out = []; zam = usu = 0
    for o in otwory:
        o = dict(o)
        if o.get('typ') == 'okno' and gl((o['x0'] + o['x1']) / 2, (o['y0'] + o['y1']) / 2) >= GLEB_ZEWN:
            if 0.55 <= o.get('szer', 0) <= 1.30 and 1.85 <= o.get('nadproze', 0) <= 2.30:
                o.update(typ='drzwi', wys=o['nadproze'], parapet=0.0, zrodlo=str(o.get('zrodlo', '')) + ' okno->drzwi'); zam += 1
            else:
                usu += 1; continue
        out.append(o)
    nowe = drzwi_z_trasy(sciany, Wp, trasa, out, log)
    log(f'otwory po porzadkach: okna w scianach wewnetrznych usuniete {usu}, zamienione na drzwi {zam}, drzwi z trasy {len(nowe)} '
        f"(w tym z pewna szerokoscia {sum(d['szer_pewna'] for d in nowe)})")
    return out + nowe
