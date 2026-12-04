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
    pa = plik_audytu(wy)
    if os.path.isfile(pa):
        try:
            A = json.load(open(pa, encoding='utf-8'))
            karta['audyt'] = bilans(A, wskazniki(), karta, U_)
        except (ValueError, TypeError, KeyError) as e:
            U_('błąd', 'audyt', f'Nie da się odczytać danych audytu: {e}')
    U_('info', 'spójność', f'Jedno źródło liczb: Af = {karta["Af_m2"]:.2f} m², kubatura = {karta["kubatura_m3"]:.1f} m³ – te same wartości w karcie, tekście, załącznikach i wniosku.')
    if karta['wentylacja_min_m3h']:
        U_('info', 'wentylacja', f'Minimalny strumień wg PN-83/B-03430 z nazw pomieszczeń: {karta["wentylacja_min_m3h"]:.0f} m³/h (kuchnie przyjęte jako elektryczne, gazowe 70 m³/h). Niższy strumień tylko z udokumentowanym zużyciem.')
    return {'karta': karta, 'uwagi': uw, 'czas': __import__('time').strftime('%Y-%m-%d %H:%M')}


# ------------------------------------------------------------------ modul Audyt (zakladka "Audyt", 4.12.2026 wieczor)
# audyt.json (jeden na nagranie, w _wynik/l2): przegrody z warstwami, nosniki energii (EU, eta, EK, wi, emisja), PV, funkcja budynku.
def wskazniki():
    return json.load(open(os.path.join(TU, 'audyt_wskazniki.json'), encoding='utf-8'))


def plik_audytu(wy):
    """audyt.json lezy zawsze w _wynik/l2 (wspolny dla wersji mapy bez petli i z petlami)."""
    b = os.path.dirname(wy) if os.path.basename(os.path.normpath(wy)) == 'petle' else wy
    return os.path.join(b, 'audyt.json')


def u_przegrody(p, W):
    """(U, R) przegrody: stolarka - U z pola U; warstwy - 1/(Rsi + sum d/lambda + Rse)."""
    t = W['przegrody_typy'].get(p.get('typ'), {})
    if t.get('stolarka') or not p.get('warstwy'):
        u = p.get('U')
        return (float(u) if u not in (None, '') else None), None
    R = float(t.get('Rsi', 0.13)) + float(t.get('Rse', 0.04))
    for w in p['warstwy']:
        d = float(w.get('d_cm') or 0) / 100.0; la = w.get('lambda')
        if d <= 0:
            continue
        if la in (None, '') or float(la) <= 0:
            return None, None
        R += d / float(la)
    return 1.0 / R, R


def bilans(A, W, karta, U_):
    """Kontrole przegrod i bilansu (lista BGK Piotra) + podsumowanie EK/EP/CO2. Zwraca slownik do karty."""
    T = W['przegrody_typy']; N = W['nosniki']; ref = W['emisja'].get('_bledne_spotykane', {})
    out = {'przegrody': [], 'nosniki': [], 'EU': 0.0, 'EK': 0.0, 'EP': 0.0, 'CO2_t': 0.0}
    # --- przegrody
    typy = set()
    for p in A.get('przegrody') or []:
        u, R = u_przegrody(p, W); t = T.get(p.get('typ'), {}); typy.add(p.get('typ'))
        nz = p.get('nazwa') or t.get('nazwa') or '?'
        out['przegrody'].append({'nazwa': nz, 'typ': p.get('typ'), 'U': round(u, 3) if u else None, 'Umax': t.get('Umax')})
        if u is None:
            U_('błąd', 'przegrody', f'„{nz}”: nie da się policzyć U – brak λ w warstwie albo brak U stolarki.')
        elif t.get('Umax') and u > t['Umax'] + 1e-9:
            U_('info', 'przegrody', f'„{nz}”: U = {u:.3f} W/m²K > Umax {t["Umax"]:.2f} (WT 2021) – kandydat do termomodernizacji; w wariantach min. 3 grubości izolacji.')
    if A.get('przegrody'):
        if not typy & {'DACH', 'STP'}:
            U_('uwaga', 'przegrody', 'Brak przegrody górnej (dach / stropodach / strop pod poddaszem) – pominięcie wymaga uzasadnienia.')
        if not typy & {'PG', 'STPW'}:
            U_('uwaga', 'przegrody', 'Brak przegrody dolnej (podłoga na gruncie / strop nad piwnicą) – pominięcie wymaga uzasadnienia.')
        ile_dz = sum(q['drzwi_szt'] for q in karta['otwory_wg_stron'].values())
        if ile_dz and 'DZ' not in typy:
            U_('uwaga', 'przegrody', f'Na skanie {ile_dz} drzwi zewnętrznych, a brak przegrody „drzwi zewnętrzne”.')
        ile_ok = sum(q['okna_szt'] for q in karta['otwory_wg_stron'].values())
        if ile_ok and 'OK' not in typy:
            U_('uwaga', 'przegrody', f'Na skanie {ile_ok} okien zewnętrznych, a brak przegrody „okno”.')
    else:
        U_('uwaga', 'przegrody', 'Nie wpisano przegród – w zakładce Audyt dodaj ściany, stropy, okna i drzwi.')
    # --- nosniki
    cele = {}
    for i, n in enumerate(A.get('nosniki') or [], 1):
        r = n.get('rodzaj'); d = N.get(r, {}); nz = d.get('nazwa', r or '?'); cel = n.get('cel') or 'co'
        f = lambda k: (float(n[k]) if n.get(k) not in (None, '') else None)
        EU, eta, EK, wi, em = f('EU'), f('eta'), f('EK'), f('wi'), f('emisja')
        if EU is not None and eta:
            EK = EU / eta
        if EK is None:
            U_('błąd', 'bilans', f'Nośnik {i} ({nz}, {cel}): brak EK (albo EU i sprawności ηtot).'); continue
        if wi is None:
            wi = d.get('wi')
        if em is None:
            em = d.get('emisja')
        if wi is None:
            U_('błąd', 'bilans', f'Nośnik {i} ({nz}): brak wi – dla ciepła sieciowego z certyfikatu dostawcy.'); wi = 0.0
        elif d.get('wi') is not None and abs(wi - d['wi']) > 1e-6:
            U_('błąd', 'bilans', f'Nośnik {i} ({nz}): wi = {wi:g}, a dla tego nośnika {d["wi"]:g} – błędne EP (ocena negatywna).')
        kl = r if r in ('wegiel', 'gaz_ziemny', 'LPG') else ('energia_elektryczna' if r == 'energia_elektryczna' else None)
        jk = 'energia_elektryczna_t_MWh' if kl == 'energia_elektryczna' else (f'{kl}_kg_GJ' if kl else None)
        if em is None:
            U_('błąd', 'bilans', f'Nośnik {i} ({nz}): brak wskaźnika emisji CO₂.'); em = 0.0
        elif jk and any(abs(em - b) < 1e-6 for b in ref.get(jk, [])):
            U_('błąd', 'bilans', f'Nośnik {i} ({nz}): wskaźnik emisji {em:g} to spotykana błędna wartość – aktualny {d.get("emisja"):g}.')
        elif d.get('emisja') is not None and abs(em - d['emisja']) > 1e-6:
            U_('uwaga', 'bilans', f'Nośnik {i} ({nz}): wskaźnik emisji {em:g} ≠ referencyjny {d["emisja"]:g} – sprawdź źródło (KOBiZE).')
        co2 = EK / 1000.0 * em if d.get('jedn') == 't_MWh' else EK * 0.0036 * em / 1000.0     # t/rok; kWh x 0,0036 GJ/kWh
        rec = {'nr': i, 'rodzaj': r, 'nazwa': nz, 'cel': cel, 'EU': EU, 'eta': eta, 'EK': round(EK, 1), 'wi': wi, 'EP': round(EK * wi, 1),
               'emisja': em, 'CO2_t': round(co2, 3)}
        out['nosniki'].append(rec); cele.setdefault(cel, []).append(rec)
        out['EK'] += EK; out['EP'] += EK * wi; out['CO2_t'] += co2; out['EU'] += EU or 0.0
        if r == 'LPG' and (n.get('jedn_zuzycia') or '').lower().startswith('m'):
            U_('błąd', 'bilans', f'Nośnik {i} (LPG): zużycie w m³ – LPG rozlicza się w litrach.')
    for cel, L in cele.items():
        e = [x['eta'] for x in L if x['eta']]
        if len(L) > 1 and len(e) > 1 and len(set(e)) == 1 and len({x['rodzaj'] for x in L}) > 1:
            U_('uwaga', 'bilans', f'{W["cele"].get(cel, cel)}: ta sama sprawność {e[0]:g} dla różnych nośników – czy to nie jedna uśredniona? ηH,tot osobno dla każdego.')
    if A.get('nosniki'):
        if 'pomocnicza' not in cele:
            U_('błąd', 'bilans', 'Brak energii pomocniczej (pompy, sterowanie, wentylatory) w EK/EP/CO₂.')
        if (A.get('funkcja') or 'mieszkalny') != 'mieszkalny' and 'oswietlenie' not in cele:
            U_('błąd', 'bilans', 'Budynek niemieszkalny bez oświetlenia w EK/EP/CO₂.')
    # --- PV
    pv = A.get('pv') or {}; prod = float(pv.get('produkcja') or 0)
    pv_przyp = sum(x['EK'] for x in out['nosniki'] if x['rodzaj'] == 'pv')
    if pv_przyp and not prod:
        U_('błąd', 'OZE', 'Przypisano energię z PV, a nie podano rocznej produkcji instalacji.')
    elif prod and pv_przyp > prod + 0.5:
        U_('błąd', 'OZE', f'Energia z PV przypisana ({pv_przyp:.0f} kWh) większa niż roczna produkcja ({prod:.0f} kWh).')
    elif prod and pv_przyp > 0.6 * prod:
        U_('uwaga', 'OZE', f'Z PV przypisano {pv_przyp / prod * 100:.0f} % produkcji – realna autokonsumpcja to zwykle 50–60 %; bez bilansu miesięcznego zawyżone.')
    Af = karta.get('Af_m2') or 0
    for k in ('EU', 'EK', 'EP', 'CO2_t'):
        out[k] = round(out[k], 3 if k == 'CO2_t' else 1)
    if Af > 0 and out['nosniki']:
        out['EU_m2'] = round(out['EU'] / Af, 1) if out['EU'] else None
        out['EK_m2'] = round(out['EK'] / Af, 1); out['EP_m2'] = round(out['EP'] / Af, 1)
        U_('info', 'bilans', f'EK = {out["EK_m2"]:.1f}, EP = {out["EP_m2"]:.1f} kWh/(m²·rok), CO₂ = {out["CO2_t"]:.2f} t/rok (Af = {Af:.2f} m² ze skanu).')
    return out


def tekst(R):
    k = R['karta']; L = [f"KONTROLA AUDYTU (geometria) – {R['czas']}", f"Af = {k['Af_m2']:.2f} m²   kubatura = {k['kubatura_m3']:.1f} m³", '']
    if k['otwory_wg_stron']:
        L.append('Otwory zewnętrzne wg stron świata:')
        for s_ in STRONY:
            if s_ in k['otwory_wg_stron']:
                q = k['otwory_wg_stron'][s_]; L.append(f"  {s_:>2}: okna {q['okna_szt']} szt. {q['okna_m2']:.2f} m²   drzwi {q['drzwi_szt']} szt. {q['drzwi_m2']:.2f} m²")
        L.append('')
    a = k.get('audyt') or {}
    if a.get('przegrody'):
        L.append('Przegrody:')
        for p in a['przegrody']:
            L.append(f"  {p['nazwa']}: U = {p['U'] if p['U'] is not None else '?'}  (Umax {p['Umax']})")
        L.append('')
    if a.get('nosniki'):
        L.append('Nośniki (EK kWh/rok, wi, EP kWh/rok, CO2 t/rok):')
        for n in a['nosniki']:
            L.append(f"  {n['nr']}. {n['nazwa']} – {n['cel']}: EK {n['EK']:.0f}  wi {n['wi']:g}  EP {n['EP']:.0f}  CO2 {n['CO2_t']:.3f}")
        L.append(f"  RAZEM: EK {a['EK']:.0f}  EP {a['EP']:.0f}  CO2 {a['CO2_t']:.3f}" + (f"   EK {a['EK_m2']} / EP {a['EP_m2']} kWh/(m2 rok)" if a.get('EP_m2') is not None else ''))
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
