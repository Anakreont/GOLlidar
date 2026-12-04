#!/usr/bin/env python3
"""Kontrola audytu – czesc geometryczna (4.12.2026).

Reguly z uogolnionych wnioskow Piotra z ok. 25 weryfikacji audytow (oceny BGK). Tu sprawdzane jest to, co GOLlidar wie
z pomiaru: pomieszczenia, otwory, orientacja, temperatury, minimalna wentylacja. Wynik to jedna "karta danych"
(Af, kubatura, otwory wg stron swiata) - jedno zrodlo liczb do audytu - i lista ostrzezen.

    python l2_kontrola_audytu.py <wynik_l2>          # -> kontrola_audytu.json + kontrola_audytu.txt

Reguly bilansu (wi, wskazniki emisji, sprawnosci, PV, warianty, koszty) - w module audytowym; wartosci
referencyjne w l2/audyt_wskazniki.json.
"""
import json, math, os, re, sys

import numpy as np

TU = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, TU)
STRONY = ['N', 'NE', 'E', 'SE', 'S', 'SW', 'W', 'NW']
# PN-83/B-03430 (budynki mieszkalne): minimalny strumien powietrza wywiewanego [m3/h]
WENT = [(r'kuchn.*gaz|gaz.*kuchn', 70, 'kuchnia z kuchenką gazową'), (r'kuchn|aneks', 50, 'kuchnia elektryczna (gazowa: 70)'),
        (r'łazien|lazien|natrysk|prysznic', 50, 'łazienka'), (r'\bwc\b|toalet|ubikac|sanit', 30, 'WC')]
# temperatury obliczeniowe (PN-EN 12831, zalacznik krajowy) - tylko oczywiste przypadki
TEMP = [(r'łazien|lazien|natrysk|prysznic', 24.0, 'łazienka / natryski'), (r'klatk', 8.0, 'klatka schodowa (zwykle 8–16 °C)')]


def wczytaj(wy, n, dom=None):
    p = os.path.join(wy, n)
    try:
        return json.load(open(p, encoding='utf-8')) if os.path.exists(p) else dom
    except Exception:
        return dom


def w_poly(o, x, y):
    w = False
    for i in range(len(o)):
        a, b = o[i], o[i - 1]
        if (a[1] > y) != (b[1] > y) and x < (b[0] - a[0]) * (y - a[1]) / (b[1] - a[1]) + a[0]:
            w = not w
    return w


def azymut(polnoc, v):
    """Azymut (st. od N w prawo) wektora v w ukladzie planu; polnoc = azymut osi +Y planu."""
    return (polnoc + math.degrees(math.atan2(v[0], v[1]))) % 360.0


def strona(az):
    return STRONY[int(((az + 22.5) % 360) // 45)]


def kontrola(wy):
    from l2_gbxml import z_poprawkami
    PL = z_poprawkami(json.load(open(os.path.join(wy, 'plan.json'), encoding='utf-8')), wy)
    U = wczytaj(wy, 'budynek_ustawienia.json', {}) or {}
    ED = wczytaj(wy, 'rzut_edytor.json', {}) or {}
    polnoc = U.get('polnoc'); t_dom = float(U.get('temp_dom') or 20.0)
    uw = []                                                     # (poziom, kategoria, tekst)
    def U_(poz, kat, txt): uw.append({'poziom': poz, 'kat': kat, 'tekst': txt})
    karta = {'kondygnacje': [], 'Af_m2': 0.0, 'kubatura_m3': 0.0, 'otwory_wg_stron': {}, 'wentylacja_min_m3h': 0.0}
    if polnoc is None:
        U_('błąd', 'orientacja', 'Brak kierunku północy (róża wiatrów na Planie) – otworów nie da się przypisać do stron świata.')
    for k in PL.get('kondygnacje', []):
        nr = k['nr']; pom = [p for p in k.get('pomieszczenia', []) if len(p.get('obrys') or []) >= 3]
        kk = {'nr': nr, 'nazwa': k.get('nazwa') or f'kondygnacja {nr}', 'pomieszczen': len(pom), 'Af_m2': 0.0, 'kubatura_m3': 0.0, 'pomieszczenia': []}
        temps = [t for t in (U.get('temp') or []) if int(t.get('k', -99)) == int(nr)]
        for p in pom:
            o = p['obrys']; nz = (p.get('nazwa') or '').strip(); naz = nz.lower()
            pw = float(p.get('pow_m2') or 0); kub = float(p.get('kub_m3') or 0); wys = p.get('wys_m')
            pw_iso = p.get('pow_pn_iso_9836')
            t = next((float(q['t']) for q in temps if w_poly(o, *q['srodek'])), None)
            rec = {'nr': p.get('nr'), 'nazwa': nz, 'pow_m2': round(pw, 2), 'pow_pn_iso_9836': pw_iso, 'wys_m': wys, 'kub_m3': round(kub, 1),
                   'temp_C': t if t is not None else t_dom, 'temp_z_planu': t is not None}
            kk['Af_m2'] += float(pw_iso if pw_iso is not None else pw); kk['kubatura_m3'] += kub
            if not nz:
                U_('uwaga', 'inwentaryzacja', f'k{nr} pom. {p.get("nr")}: brak nazwy – bez niej nie da się sprawdzić temperatury ani wentylacji.')
            if not wys:
                U_('uwaga', 'inwentaryzacja', f'k{nr} pom. {p.get("nr")} {nz}: brak wysokości z mapy sufitu – kubatura niepewna.')
            elif wys < 2.2 and pw_iso is None:
                U_('uwaga', 'inwentaryzacja', f'k{nr} pom. {p.get("nr")} {nz}: wysokość {wys * 100:.0f} cm, a brak powierzchni wg PN-ISO 9836.')
            for rx, tw, opis in TEMP:
                if re.search(rx, naz) and abs(rec['temp_C'] - tw) > 0.5 and tw > 20:
                    U_('uwaga', 'temperatury', f'k{nr} pom. {p.get("nr")} „{nz}”: {rec["temp_C"]:g} °C, dla „{opis}” zwykle {tw:g} °C (PN-EN 12831).')
            for rx, v, opis in WENT:
                if re.search(rx, naz):
                    rec['went_min_m3h'] = v; rec['went_opis'] = opis; karta['wentylacja_min_m3h'] += v; break
            kk['pomieszczenia'].append(rec)
        # otwory: przypisanie do sciany i strony swiata
        otw = k.get('otwory') or []
        z = ED.get(str(nr)) or {}
        W = {w['id']: (w['x'], w['y']) for w in z.get('wezly', [])}; S = {s['id']: s for s in z.get('sciany', [])}
        poly = [p['obrys'] for p in pom]
        kk['otwory'] = []
        for i, o in enumerate(otw, 1):
            if 'x0' not in o:
                continue
            a = np.array([o['x0'], o['y0']], float); b = np.array([o['x1'], o['y1']], float); c = (a + b) / 2; d = b - a; L = float(np.hypot(*d))
            if L < 1e-6:
                continue
            n = np.array([-d[1], d[0]]) / L
            wew = [any(w_poly(q, *(c + n * s_ * 0.35)) for q in poly) for s_ in (1, -1)]   # ktora strona jest wewnatrz budynku
            zewn = wew[0] != wew[1]
            nz_ = n if not wew[0] else -n
            rec = {'typ': o.get('typ'), 'szer_m': round(float(o.get('szer') or L), 2), 'wys_m': round(float(o.get('wys') or 0), 2),
                   'parapet_m': round(float(o.get('parapet') or 0), 2), 'zewnetrzny': bool(zewn), 'zrodlo': o.get('zrodlo', 'automat')}
            rec['pole_m2'] = round(rec['szer_m'] * rec['wys_m'], 2)
            if zewn and polnoc is not None:
                az = azymut(float(polnoc), nz_); rec['azymut'] = round(az, 1); rec['strona'] = strona(az)
                kw = karta['otwory_wg_stron'].setdefault(rec['strona'], {'okna_szt': 0, 'okna_m2': 0.0, 'drzwi_szt': 0, 'drzwi_m2': 0.0})
                t_ = 'okna' if o.get('typ') == 'okno' else 'drzwi'; kw[t_ + '_szt'] += 1; kw[t_ + '_m2'] = round(kw[t_ + '_m2'] + rec['pole_m2'], 2)
            if o.get('typ') == 'okno' and not zewn:
                U_('uwaga', 'stolarka', f'k{nr} okno {i} ({rec["szer_m"] * 100:.0f}×{rec["wys_m"] * 100:.0f}): nie leży na ścianie zewnętrznej – sprawdź, czy to okno, i przypisanie do ściany.')
            if rec['wys_m'] <= 0:
                U_('błąd', 'stolarka', f'k{nr} otwór {i}: brak wysokości.')
            if o.get('typ') == 'okno' and rec['parapet_m'] + rec['wys_m'] > (k.get('wys') or 9) + 0.05:
                U_('błąd', 'stolarka', f'k{nr} okno {i}: parapet + wysokość ({(rec["parapet_m"] + rec["wys_m"]) * 100:.0f} cm) większe niż wysokość kondygnacji – otwór nie mieści się w ścianie.')
            kk['otwory'].append(rec)
        # sciany edytora: suma otworow < sciana brutto (powierzchnia netto > 0)
        if S and z.get('otwory'):
            hk = float(k.get('wys') or 2.5)
            for sid, s in S.items():
                if s.get('wirt') or s['a'] not in W or s['b'] not in W:
                    continue
                Ls = float(np.hypot(W[s['b']][0] - W[s['a']][0], W[s['b']][1] - W[s['a']][1]))
                ot = [q for q in z['otwory'] if q['s'] == sid and q.get('typ') != 'otwor']
                if not ot:
                    continue
                sz = sum(float(q['szer']) for q in ot); po = sum(float(q['szer']) * float(q['wys']) for q in ot)
                if sz > Ls + 0.005:
                    U_('błąd', 'stolarka', f'k{nr}: otwory na ścianie {Ls * 100:.0f} cm mają razem {sz * 100:.0f} cm szerokości – nie mieszczą się.')
                if po >= Ls * hk:
                    U_('błąd', 'stolarka', f'k{nr}: powierzchnia otworów {po:.2f} m² ≥ powierzchni ściany brutto {Ls * hk:.2f} m² – ściana netto ≤ 0.')
                tt = sorted((float(q['t']) - float(q['szer']) / 2, float(q['t']) + float(q['szer']) / 2) for q in ot)
                if any(tt[j][1] > tt[j + 1][0] + 0.005 for j in range(len(tt) - 1)):
                    U_('błąd', 'stolarka', f'k{nr}: otwory na jednej ścianie ({Ls * 100:.0f} cm) nachodzą na siebie.')
        kk['Af_m2'] = round(kk['Af_m2'], 2); kk['kubatura_m3'] = round(kk['kubatura_m3'], 1)
        karta['Af_m2'] += kk['Af_m2']; karta['kubatura_m3'] += kk['kubatura_m3']
        if not pom:
            U_('błąd', 'inwentaryzacja', f'k{nr}: brak pomieszczeń z obrysem.')
        karta['kondygnacje'].append(kk)
    karta['Af_m2'] = round(karta['Af_m2'], 2); karta['kubatura_m3'] = round(karta['kubatura_m3'], 1)
    U_('info', 'spójność', f'Jedno źródło liczb: Af = {karta["Af_m2"]:.2f} m², kubatura = {karta["kubatura_m3"]:.1f} m³ – te same wartości w karcie, tekście, załącznikach i wniosku.')
    if karta['wentylacja_min_m3h']:
        U_('info', 'wentylacja', f'Minimalny strumień wg PN-83/B-03430 z nazw pomieszczeń: {karta["wentylacja_min_m3h"]:.0f} m³/h (kuchnie przyjęte jako elektryczne, gazowe 70 m³/h). Niższy strumień tylko z udokumentowanym zużyciem.')
    return {'karta': karta, 'uwagi': uw, 'czas': __import__('time').strftime('%Y-%m-%d %H:%M')}


def tekst(R):
    k = R['karta']; L = [f"KONTROLA AUDYTU (geometria) – {R['czas']}", f"Af = {k['Af_m2']:.2f} m²   kubatura = {k['kubatura_m3']:.1f} m³", '']
    if k['otwory_wg_stron']:
        L.append('Otwory zewnętrzne wg stron świata:')
        for s_ in STRONY:
            if s_ in k['otwory_wg_stron']:
                q = k['otwory_wg_stron'][s_]; L.append(f"  {s_:>2}: okna {q['okna_szt']} szt. {q['okna_m2']:.2f} m²   drzwi {q['drzwi_szt']} szt. {q['drzwi_m2']:.2f} m²")
        L.append('')
    for u in R['uwagi']:
        L.append(f"[{u['poziom']}] {u['kat']}: {u['tekst']}")
    return '\n'.join(L) + '\n'


def main():
    wy = sys.argv[1]
    R = kontrola(wy)
    json.dump(R, open(os.path.join(wy, 'kontrola_audytu.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    open(os.path.join(wy, 'kontrola_audytu.txt'), 'w', encoding='utf-8').write(tekst(R))
    print(json.dumps({'ok': True, 'uwag': len(R['uwagi'])}))


if __name__ == '__main__':
    main()
