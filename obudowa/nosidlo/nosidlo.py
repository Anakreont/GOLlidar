#!/usr/bin/env python3
"""Nosidlo plecowe GOLlidar (wersja 1, 3.12.2026): plyta aluminiowa na pasy szelek zamiast skrzynki Yato.

Wynik (w katalogu skryptu):
  plyta_plecy.dxf        - plyta 250 x 300 mm (Al 3 mm) pod CNC: obrys, szczeliny pasow, otwory montazowe, azur
  pas_livox.dxf          - rozwiniecie pasa 80 x 4 mm pod Livoxa (otwory + linia giecia)
  nosidlo_plyty.dxf      - obie blachy na jednym arkuszu
  puszka.stl, puszka_pokrywa.stl - puszka drukowana na maline, przetwornice, kamere, GPS i czujnik temperatury
  nosidlo_rysunek.png    - rysunek z wymiarami, nosidlo_3d.png - widok zlozenia

Uklad plyty: X w prawo (patrzac OD TYLU na plecy operatora, czyli na strone ze sprzetem), Y do gory, mm, (0,0) = lewy dolny rog.
Szczeliny pasow - wg rysunku Piotra (lidar.dxf, 3.12.2026): 5 x 40 mm, 20 mm od bokow, osie na 25 i 275 mm.
Zaleznosci: numpy, shapely, ezdxf, manifold3d, matplotlib.
"""
import math, os, struct, sys
import numpy as np
import ezdxf
from shapely.geometry import Polygon, Point, LineString, box as sbox
from shapely.ops import unary_union
import manifold3d as m3

TU = os.path.dirname(os.path.abspath(__file__))

# ------------------------------------------------------------------ wymiary
W, H = 250.0, 315.0            # 315: szczeliny 50 mm z osiami pasow szelek co 255 mm (pomiar Piotra)            # plyta
GR = 3.0                       # grubosc plyty (Al 5754 / PA11)
R_NAR = 26.0                   # promien naroznikow
TALIA = 30.0                   # glebokosc wciecia bokow
TALIA_Y = (62.0, H - 62.0)
SZCZ = [(19.5, 5.0), (224.5, 5.0), (19.5, 260.0), (224.5, 260.0)]   # lewy dolny rog szczeliny 6 x 50 (pas szelek 40 mm)
SZCZ_W, SZCZ_H, SZCZ_R = 6.0, 50.0, 1.5

# pas Livoxa (kupiony plaskownik 80 x 4): rozwiniecie jak w szablon_wiercenia_livox.py
PAS_KIER = -1                  # -1: giecie DO PRZODU o 55 st (polka nad maszt, wznosi sie 35 st do przodu); +1: do tylu o 125 st
PAS_W, PAS_GR, PAS_RW, PAS_KAT = 65.0, 3.0, 8.0, (55.0 if PAS_KIER < 0 else 125.0)   # giecie DO TYLU (od plecow) o 125 st: polka opada 35 st do tylu,
                                                           # Livox na niej pochylony 35 st do tylu i daleko od glowy (55 st do przodu wchodziloby w kark)
PAS_PROSTY = 215.0             # odcinek prosty do poczatku giecia (waska czesc 150 z otworami regulacji + poszerzenie 55 + 10)
PAS_LUK = math.radians(PAS_KAT) * (PAS_RW + 0.4 * PAS_GR)
PAS_ZA = 75.5                  # polka konczy sie rowno z czujnikiem (srodek 43 od giecia + 32,5)
PAS_DL = PAS_PROSTY + PAS_LUK + PAS_ZA
PAS_CZ = PAS_PROSTY + PAS_LUK + 43.0     # srodek czujnika na rozwinieciu
PAS_M = tuple(8.0 + 10.0 * k for k in range(14))   # rzad otworow regulacji wysokosci (co 10 mm) w osi pasa
PAS_K = 4                      # ustawienie nominalne: otwory nr 4 i 8 na nitonakretkach rury
PAS_X0 = (W - PAS_W) / 2

# maszt: rura kwadratowa Al 25 x 25 x 2 w osi plyty, pas Livoxa przykrecony do jej tylnej scianki
WYS_PLYTY = 1500.0             # gorna krawedz plyty od ziemi (pomiar Piotra 3.12.2026)
GLOWA = 1780.0                 # czubek glowy (wzrost Piotra)
CEL_OPT = GLOWA + 80.0         # srodek optyczny Livoxa ok. 8 cm nad glowa
def pas_geom(y0, zs):
    """Przekroj pasa w plaszczyznie (y, z): punkty powierzchni od strony masztu (pi) i od tylu (po), kierunek polki t,
    normalna strony czujnika n, srodek podstawy czujnika."""
    a_k = math.radians(PAS_KAT); yb = y0 + PAS_PROSTY
    if PAS_KIER > 0:   # srodek luku za pasem (+z); czujnik na stronie, ktora nizej przylega do masztu
        c = (yb, zs + PAS_GR + PAS_RW); ri, ro = PAS_RW + PAS_GR, PAS_RW; rad = lambda a: (math.sin(a), -math.cos(a))
        t = (math.cos(a_k), math.sin(a_k)); n = (math.sin(a_k), -math.cos(a_k))
    else:              # srodek luku przed pasem (nad masztem); czujnik na tylnej stronie pasa
        c = (yb, zs - PAS_RW); ri, ro = PAS_RW, PAS_RW + PAS_GR; rad = lambda a: (math.sin(a), math.cos(a))
        t = (math.cos(a_k), -math.sin(a_k)); n = (math.sin(a_k), math.cos(a_k))
    pi = [(y0, zs), (yb, zs)]; po = [(y0, zs + PAS_GR), (yb, zs + PAS_GR)]
    for k in range(1, 15):
        r_ = rad(a_k * k / 14)
        pi.append((c[0] + r_[0] * ri, c[1] + r_[1] * ri)); po.append((c[0] + r_[0] * ro, c[1] + r_[1] * ro))
    S = po[-1] if PAS_KIER < 0 else pi[-1]               # poczatek polki po stronie czujnika
    sr = (S[0] + t[0] * 43.0, S[1] + t[1] * 43.0)
    return pi, po, t, n, sr


_g = pas_geom(0.0, 0.0)
OPT_NAD_PAS = _g[4][0] + 47.0 * _g[3][0]   # srodek optyczny nad dolem pasa
PAS_Y0 = H + (CEL_OPT - WYS_PLYTY) - OPT_NAD_PAS      # dol pasa (wspolrzedne plyty)
# maszt: plaskownik Al wyciety na CNC (bez profilu i nitonakretek) - otwory gwintowane M5 w plaskowniku
MASZT_W, MASZT_GR = 50.0, 5.0  # 50 x 5 (wybor Piotra 23:12): ugiecie ok. 2 mm, drgania ok. 10 Hz; 6 mm: 1,3 mm / 14 Hz (8 mm: 0,5 mm / 21 Hz) - IMU jest w Livoxie, male drgania nie szkodza mapie
RURA = MASZT_GR                # grubosc masztu (pas Livoxa lezy na tylnej stronie masztu)
RURA_Y0 = 203.0                # dol masztu (od 4.12 pod puszka, w kanale dna)
RURA_Y1 = PAS_Y0 - 50.0 + PAS_PROSTY - 10.0   # gora masztu: 10 mm pod gieciem przy najnizszym polozeniu pasa
RURA_NIT_PAS = (PAS_Y0 + PAS_M[PAS_K], PAS_Y0 + PAS_M[PAS_K + 4])   # 2 otwory gwintowane M5 pod pas (rozstaw 40)
ZIP = [(W / 2 + dx, y) for y in (232.0, 268.0, 300.0) for dx in (4.0, 17.0)]   # pary O5,5 na trytytki (kabel Livoxa miedzy otworami), dolna czesc masztu ponizej napisu
# pary O4,5 na trytytki w plycie: kabel z baterii od prawej scianki puszki w dol wzdluz prawej krawedzi plyty i w lewo do uchwytu baterii
ZIP_PLYTA = [(214.0, 80.0), (228.0, 80.0), (196.0, 25.0), (196.0, 39.0), (212.0, 25.0), (212.0, 39.0)]
PAS_WASKI, PAS_POSZ0, PAS_POSZ_L = 30.0, 150.0, 55.0
RURA_OTW = (214.0, 250.0, 286.0)      # 3 x M5 x 10 stozkowe od plecow przez plyte w gwint masztu

# uchwyt baterii Parkside X20V (parkside_holder.stl: 79 x 69,8 x 20, 2 otwory O5,3 co 35 mm wzdluz wsuwania)
UCHW_Y = 55.0
UCHW_X = (107.5, 142.5)
BAT = (115.0, 75.0, 65.0)      # bateria: dlugosc (wsuwanie) x szerokosc x wysokosc nad uchwytem

# puszka (druk): obrys zewnetrzny na plycie
BX0, BX1, BY0, BY1 = 35.0, 215.0, 108.0, 309.0   # 11.12.2026: gora 276 -> 291 (miejsce na przewody miedzy nakladka GPIO a XL4016)
# 4.12.2026 (Piotr): puszka powiekszona w gore (te same 4 otwory montazowe) - w gornej czesci po obu stronach masztu
# modul odciecia XH-M609 (lewo) i step-down 12 V XL4016 dla Livoxa (prawo); maszt przechodzi pod puszka kanalem w dnie
BY1_STARA = 200.0
KANAL = (99.5, 150.5, 13.0)   # 4.12 17:21: maszt 50 + 2 x 0,5 mm luzu, scianki kanalu KSC    # kanal na maszt w dnie: x0, x1, wysokosc nad plyta (maszt 5 + nakretka M5 + koniec sruby)
# 4.12 (Piotr): XH-M609 po prawej, blisko wejscia kabla baterii (obrocony 90 st., wyswietlacz czyta sie z boku),
# XL4016 po lewej; wymiary: srodek x, y, wymiar x, wymiar y, rozstaw otworow x, y, wysokosc
# 11.12.2026 17:13 (Piotr): XH-M609 obrocony poziomo - dluzszy bok wzdluz x, cyfry czytane normalnie, zaciski u gory (do wylacznika)
XHM = (182.0, 252.0, 57.0, 42.0, 50.6, 35.6, 19.0)   # 17:59: 1 cm nizej (plytka y 231-273)
KSC = 1.6                                             # grubosc scianek i dna kanalu (bylo 2)
# 11.12.2026: wyswietlacz NIE jest na srodku modulu - ze zdjec Piotra (rozstaw otworow 35,6 x 50,6 jako skala) srodek
# wyswietlacza 4,6 mm w lewo i 10,7 mm w dol od srodka otworow (uklad plyty); ramka wyswietlacza ok. 16,3 x 23,9
XHM_OKNO = (25.0, 17.0)                               # okno wyswietlacza w pokrywie (z zapasem +-0,4 / +-0,5)
XHM_OKNO_SR = (XHM[0] + 10.7, XHM[1] - 4.6)        # po obrocie o 90 st. (bylo -4,6 / -10,7 w pionie)
XL = (70.5, 271.0, 52.0, 66.0, 26.5, 58.0, 24.0)      # 11.12.2026: XL4016 15 mm wyzej (y 235,5 -> 250,5)      # XL4016 obrocony: dl. wzdluz y; pomiar Piotra 4.12 18:25: plytka 65,7 x 36,8, z radiatorami ok. 52, otwory 58 x 26,5
SLUPEK_MOD = 6.0                                      # slupki modulow: wkret M3 x 8 do plastiku wchodzi ok. 7 mm
SC, DNO, WEW, POKR = 3.0, 2.5, 70.0, 2.5      # 4.12 17:21 (Piotr): wnetrze 70 mm
XHM_SL = WEW - (XHM[6] - 1.8) - 1.5             # XH-M609: 19 mm z lutami pod plytka (ok. 1,8) -> przekaznik ok. 1,5 mm pod pokrywa
XL_SL = 15.0                                  # XL4016 na slupkach 15 mm, pod nim 2 x WAGO 221-415 (30 x 18,6 x 8,4)
WAGO = (30.0, 18.6, 8.4)
WAGO_POZ = [(70.5, 256.7), (70.5, 288.7)]     # srodki kieszeni pod XL4016 (30 wzdluz y), wejscia przewodow w strone kanalu (+x)
DIODY = [255.0, 290.0]   # 18:09: razem z przyciskami w gore lewej scianki                         # 11.12 17:52: oprawki diod 5 mm (gwint O7,5) pod przyciskami: zielona (START), czerwona (STOP)
DIODY_Z = DNO + 40.0                           # os diod nad plyta (14 mm pod osia przyciskow)
PRZYC = [255.0, 290.0]   # 11.12 18:09 (Piotr): w gore lewej scianki, nad przetwornica 5 V (wiecej miejsca, blisko nakladki GPIO)                        # 2 przyciski O12 (START, STOP) w lewej sciance przy malinie: y
PRZYC_Z = DNO + 54.0   # 11.12 15:38: wyzej, nad podniesiona malina z nakladka GPIO                          # os przyciskow nad plyta (nad malina i wtyczkami GPIO)
# mocowanie puszki niewidoczne: 4 slupki w srodku (te same co pod sruby pokrywy), w dole slupka otwor O4,5 i kieszen
# na nakretke M4 wsuwana z boku (od srodka puszki); sruba M4 x 16 stozkowa od plecow przez plyte; z zewnatrz nic nie widac
LAPY = [(41.5, 114.5), (181.5, 114.5), (208.5, 161.5), (118.0, 192.5)]

# otwory montazowe plyty: (x, y, srednica, opis)
OTW = [(W / 2, y, 5.5, 'maszt M5') for y in RURA_OTW]
# uchwyt baterii: model STL ma 35 mm miedzy otworami, Piotr zmierzyl 23-24 mm -> fasolki M5 pokrywajace rozstaw 23...35
UCHW_ROZ = (23.0, 35.0)
def fasolki_uchwytu():
    c = sum(UCHW_X) / 2
    return [Polygon(LineString([(c + s * UCHW_ROZ[0] / 2, UCHW_Y), (c + s * UCHW_ROZ[1] / 2, UCHW_Y)]).buffer(2.75, quad_segs=24).exterior.coords)
            for s in (-1, 1)]
OTW += [(x, y, 4.5, 'puszka M4 (nakretka w slupku)') for x, y in LAPY]


# ------------------------------------------------------------------ geometria plyty
def obrys_plyty():
    p = sbox(0, 0, W, H).buffer(-R_NAR, join_style=2).buffer(R_NAR, quad_segs=48)
    c = (TALIA_Y[1] - TALIA_Y[0]) / 2
    r = (c * c + TALIA * TALIA) / (2 * TALIA)
    ym = sum(TALIA_Y) / 2
    for xs in (TALIA - r, W - TALIA + r):
        p = p.difference(Point(xs, ym).buffer(r, quad_segs=256))
    p = p.difference(Point(W / 2, -372.2).buffer(385.46, quad_segs=720))        # dolne podciecie jak u Piotra (13 mm)
    p = p.buffer(-12, quad_segs=48).buffer(12, quad_segs=48)                    # zaokraglenie wypuklych zalaman
    return p


def szczelina(x, y):
    return sbox(x, y, x + SZCZ_W, y + SZCZ_H).buffer(-SZCZ_R, join_style=2).buffer(SZCZ_R, quad_segs=16)


def azur(ob):
    """Otwory odciazajace: siatka trojkatna, kola O26 i O14 w wolnych miejscach."""
    zakaz = [szczelina(x, y).buffer(14) for x, y in SZCZ]
    zakaz += [Point(x, y).buffer(d / 2 + 8) for x, y, d, _ in OTW]
    zakaz.append(sbox(W / 2 - MASZT_W / 2 - 4, RURA_Y0 - 4, W / 2 + MASZT_W / 2 + 4, H))   # pod masztem pelna blacha
    zakaz.append(sbox(UCHW_X[0] - 12, UCHW_Y - 14, UCHW_X[1] + 12, UCHW_Y + 14))  # pod srubami uchwytu
    zakaz += [f.buffer(8) for f in fasolki_uchwytu()]
    zakaz += [Point(x, y).buffer(2.25 + 8) for x, y in ZIP_PLYTA]
    wolne = ob.buffer(-9).difference(unary_union(zakaz))
    kola = []
    for d, skok in ((26.0, 33.0), (14.0, 19.0)):
        r = d / 2
        zajete = unary_union([Point(x, y).buffer(rr + 5) for x, y, rr in kola]) if kola else None
        dop = wolne.buffer(-r)
        if zajete is not None: dop = dop.difference(zajete.buffer(r))
        ny = int(H / (skok * math.sqrt(3) / 2)) + 2
        for j in range(ny):
            y = 20 + j * skok * math.sqrt(3) / 2
            for i in range(-1, int(W / skok) + 2):
                x = W / 2 + (i - int(W / skok) / 2) * skok + (skok / 2 if j % 2 else 0)
                for xx in ((x, W - x) if abs(x - W / 2) > 1e-6 else (x,)):       # symetria wzgledem osi
                    if dop.contains(Point(xx, y)) and all(math.hypot(xx - a, y - b) >= r + rr + 5 for a, b, rr in kola):
                        kola.append((xx, y, r))
    return kola


# ------------------------------------------------------------------ DXF
def luki(pts, tol=0.004):
    """Lamana (zamknieta) -> lista (x, y, bulge): dopasowanie lukow, zeby CNC dostalo luki, nie setki odcinkow."""
    P = np.asarray(pts, float)
    if np.allclose(P[0], P[-1]): P = P[:-1]
    n = len(P)

    def okrag(a, b, c):
        d = 2 * (a[0] * (b[1] - c[1]) + b[0] * (c[1] - a[1]) + c[0] * (a[1] - b[1]))
        if abs(d) < 1e-9: return None
        ux = ((a @ a) * (b[1] - c[1]) + (b @ b) * (c[1] - a[1]) + (c @ c) * (a[1] - b[1])) / d
        uy = ((a @ a) * (c[0] - b[0]) + (b @ b) * (a[0] - c[0]) + (c @ c) * (b[0] - a[0])) / d
        return np.array([ux, uy]), math.hypot(a[0] - ux, a[1] - uy)

    # start w wierzcholku ostrym / na poczatku odcinka prostego, zeby luk nie byl rozciety
    dl = [np.linalg.norm(P[(i + 1) % n] - P[i]) for i in range(n)]
    s = int(np.argmax(dl)); P = np.roll(P, -s, axis=0)
    wy, i = [], 0
    while i < n:
        j = i + 2; best = None
        while j <= n and j - i <= n - 1:
            idx = [k % n for k in range(i, j + 1)]
            o = okrag(P[idx[0]], P[idx[len(idx) // 2]], P[idx[-1]])
            if o is None or o[1] > 5000: break
            c, r = o
            Q = P[idx]
            if np.max(np.abs(np.hypot(Q[:, 0] - c[0], Q[:, 1] - c[1]) - r)) > tol: break
            # srodki odcinkow tez musza lezec przy luku (odroznia luk od wielokata o dlugich bokach)
            M = (Q[1:] + Q[:-1]) / 2
            if np.max(np.abs(np.hypot(M[:, 0] - c[0], M[:, 1] - c[1]) - r)) > max(tol * 6, 0.02): break
            a = np.unwrap(np.arctan2(Q[:, 1] - c[1], Q[:, 0] - c[0]))
            if not (np.all(np.diff(a) > 0) or np.all(np.diff(a) < 0)): break
            best = (j, a[-1] - a[0]); j += 1
        if best and best[0] - i >= 3 and abs(best[1]) < math.pi * 1.2:
            wy.append((P[i][0], P[i][1], math.tan(best[1] / 4))); i = best[0]
        else:
            wy.append((P[i][0], P[i][1], 0.0)); i += 1
    return wy


def dxf_warstwy(doc):
    for n, k in (('KONTUR', 7), ('SZCZELINY', 1), ('OTWORY', 3), ('AZUR', 5), ('GIECIE', 6), ('OPIS', 8)):
        doc.layers.add(n, color=k)


def dxf_plyta(msp, ob, kola, dx=0.0, dy=0.0, opis=True):
    msp.add_lwpolyline([(x + dx, y + dy, b) for x, y, b in luki(ob.exterior.coords)], format='xyb', close=True,
                       dxfattribs={'layer': 'KONTUR'})
    for x, y in SZCZ:
        msp.add_lwpolyline([(a + dx, b + dy, c) for a, b, c in luki(szczelina(x, y).exterior.coords)], format='xyb',
                           close=True, dxfattribs={'layer': 'SZCZELINY'})
    for f in fasolki_uchwytu():
        msp.add_lwpolyline([(a + dx, b + dy, c) for a, b, c in luki(f.exterior.coords)], format='xyb', close=True, dxfattribs={'layer': 'OTWORY'})
    for x, y, d, t in OTW:
        msp.add_circle((x + dx, y + dy), d / 2, dxfattribs={'layer': 'OTWORY'})
        if opis: msp.add_text(f'%%c{d:g}', dxfattribs={'layer': 'OPIS', 'height': 2.2}).set_placement((x + dx + d / 2 + 1, y + dy - 1))
    for x, y, r in kola:
        msp.add_circle((x + dx, y + dy), r, dxfattribs={'layer': 'AZUR'})
    if opis:
        msp.add_text(f'PLYTA PLECY  Al {GR:g} mm  {W:g} x {H:g}  (widok od strony sprzetu)',
                     dxfattribs={'layer': 'OPIS', 'height': 4}).set_placement((dx, dy - 9))
        msp.add_text('otwory OTWORY: fazowac 90st od strony plecow pod sruby z lbem stozkowym (M5: do %%c10,4; M4: do %%c8,4)',
                     dxfattribs={'layer': 'OPIS', 'height': 2.5}).set_placement((dx, dy - 14))


def pas_obrys():
    """Rozwiniecie pasa w ukladzie (x od osi, y od dolu): waski 25 jak rura, przejscie po dwoch lukach stycznych do 80,
    polka z naroznikami R14."""
    h0, h1, L, y1 = PAS_WASKI / 2, PAS_W / 2, PAS_POSZ_L, PAS_POSZ0
    d = h1 - h0; Rr = (L * L + d * d) / (4 * d)
    bok = [(h0, 0.0), (h0, y1)]
    for k in range(1, 41):
        y = y1 + L / 2 * k / 40; bok.append((h0 + Rr - math.sqrt(Rr * Rr - (y - y1) ** 2), y))
    for k in range(1, 41):
        y = y1 + L / 2 + L / 2 * k / 40; bok.append((h1 - Rr + math.sqrt(max(Rr * Rr - (y - y1 - L) ** 2, 0)), y))
    bok.append((h1, PAS_DL - 50))
    p = Polygon(bok + [(-x, y) for x, y in bok[::-1]])
    p = p.union(sbox(-h1, PAS_DL - 100, h1, PAS_DL))
    p = p.intersection(sbox(-h1, -400, h1, PAS_DL).buffer(-5, join_style=2).buffer(5, quad_segs=16))   # polka 65 mm rowno z Livoxem, gorne narozniki R5
    return p.buffer(-3, join_style=2).buffer(3, quad_segs=16)


def dxf_pas(msp, dx=0.0, dy=0.0, opis=True):
    msp.add_lwpolyline([(x + dx + PAS_W / 2, y + dy, b) for x, y, b in luki(pas_obrys().exterior.coords)], format='xyb',
                       close=True, dxfattribs={'layer': 'KONTUR'})
    cx = dx + PAS_W / 2
    for y in PAS_M:
        msp.add_circle((cx, dy + y), 2.75, dxfattribs={'layer': 'OTWORY'})
    for sy in (-1, 1):
        for s in (-1, 1): msp.add_circle((cx + s * 18, dy + PAS_CZ + sy * 24), 1.7, dxfattribs={'layer': 'OTWORY'})
    yg = dy + PAS_PROSTY + PAS_LUK / 2
    msp.add_line((dx, yg), (dx + PAS_W, yg), dxfattribs={'layer': 'GIECIE'})
    if opis:
        msp.add_text(f'PAS LIVOX  Al {PAS_GR:g} mm  {PAS_WASKI:g}/{PAS_W:g} x {PAS_DL:.1f}', dxfattribs={'layer': 'OPIS', 'height': 4}).set_placement((dx, dy - 9))
        msp.add_text(f'giecie {PAS_KAT:g}st DO ' + ('PRZODU (nad maszt)' if PAS_KIER < 0 else 'TYLU (od plecow)') + f', R wewn. {PAS_RW:g}, os giecia {PAS_PROSTY + PAS_LUK / 2:.1f} od dolu',
                     dxfattribs={'layer': 'OPIS', 'height': 2.5}).set_placement((dx, dy - 14))
        msp.add_text('2x %%c5,5 (M5) w osi', dxfattribs={'layer': 'OPIS', 'height': 2.2}).set_placement((dx + PAS_W + 2, dy + 12))
        msp.add_text('4x %%c3,4 (M3) Livox 36 x 48', dxfattribs={'layer': 'OPIS', 'height': 2.2}).set_placement((dx + PAS_W + 2, dy + PAS_CZ))


GRAWER = 'GOLlidar'


def grawer_poly(txt=GRAWER, wys=11.0):
    """Napis jako kontury (bez czcionek w DXF): uklad lokalny masztu, napis wzdluz masztu, lewa polowa, ponizej pasa."""
    from matplotlib.textpath import TextPath
    from matplotlib.font_manager import FontProperties
    tp = TextPath((0, 0), txt, size=wys, prop=FontProperties(family='DejaVu Sans', weight='bold'))
    polys = [Polygon(p).buffer(0) for p in tp.to_polygons(closed_only=True) if len(p) > 2]
    # litery z dziurami: parzysto-nieparzysta suma
    wynik = Polygon()
    for p in sorted(polys, key=lambda q: -q.area):
        wynik = wynik.symmetric_difference(p)
    wynik = wynik.simplify(0.06)
    from shapely import affinity
    x0, y0, x1, y1 = wynik.bounds
    wynik = affinity.translate(wynik, -(x0 + x1) / 2, -(y0 + y1) / 2)
    wynik = affinity.rotate(wynik, 90, origin=(0, 0))               # czytany od dolu do gory
    # polozenie i wielkosc jak w pliku poprawionym przez Piotra (3.12.2026 23:07): napis w osi masztu, 106 mm dlugi, y 106...212
    x0, y0, x1, y1 = wynik.bounds
    k = 106.2 / (y1 - y0)
    wynik = affinity.scale(wynik, k, k, origin=(0, 0))
    x0, y0, x1, y1 = wynik.bounds
    return affinity.translate(wynik, MASZT_W / 2 - (x0 + x1) / 2, 159.0 - (y0 + y1) / 2)


# 11.12.2026 17:10 (Piotr): napis wysrodkowany na wieczku (os x = 125) i drugi wiersz z adresem; oba miedzy oknem kamery
# (do y 135) a okienkiem XH-M609 (od y 206,8), wiec pelna szerokosc bez kolizji
NAPISY_POKRYWY = [(GRAWER, 134.0, (125.0, 214.0)), ('www.goltech.pl', 96.0, (125.0, 193.0))]   # 17:53: O = okno kamery


def napis_pokrywy(txt=GRAWER, dl=110.0, srodek=(130.0, 160.0)):
    """Napis na wieczku puszki (wspolrzedne plyty, czytany normalnie patrzac na puszke od strony sprzetu)."""
    from matplotlib.textpath import TextPath
    from matplotlib.font_manager import FontProperties
    from shapely import affinity
    tp = TextPath((0, 0), txt, size=10, prop=FontProperties(family='DejaVu Sans', weight='bold'))
    wynik = Polygon()
    for p in sorted([Polygon(p).buffer(0) for p in tp.to_polygons(closed_only=True) if len(p) > 2], key=lambda q: -q.area):
        wynik = wynik.symmetric_difference(p)
    x0, y0, x1, y1 = wynik.bounds
    k = dl / (x1 - x0)
    wynik = affinity.scale(affinity.translate(wynik, -(x0 + x1) / 2, -(y0 + y1) / 2), k, k, origin=(0, 0))
    return affinity.translate(wynik.simplify(0.03), *srodek)


def zapisz_cnc(ob, kola):
    """Pliki do wyceny/ciecia (np. sklep.nesta.pl): jedna czesc w pliku, tylko kontury ciecia jako LINE/ARC/CIRCLE,
    warstwa 0, mm, bez tekstow i bez linii giecia (giecie opisane w README)."""
    def nowy():
        doc = ezdxf.new('R2010'); doc.units = ezdxf.units.MM; doc.header['$MEASUREMENT'] = 1; doc.header['$INSUNITS'] = 4
        return doc, doc.modelspace()
    def kontur(msp, pts):
        e = msp.add_lwpolyline(pts, format='xyb', close=True)
        e.explode()
    doc, msp = nowy()
    kontur(msp, luki(ob.exterior.coords))
    for x, y in SZCZ: kontur(msp, luki(szczelina(x, y).exterior.coords))
    for x, y, d, _ in OTW: msp.add_circle((x, y), d / 2)
    for f in fasolki_uchwytu(): kontur(msp, luki(f.exterior.coords))
    for x, y in ZIP_PLYTA: msp.add_circle((x, y), 2.25)
    for x, y, r in kola: msp.add_circle((x, y), r)
    doc.saveas(os.path.join(TU, 'CNC_plyta_Al3.dxf'))
    doc, msp = nowy()
    kontur(msp, [(x + PAS_W / 2, y, b) for x, y, b in luki(pas_obrys().exterior.coords)])
    for y in PAS_M: msp.add_circle((PAS_W / 2, y), 2.75)
    for sy in (-1, 1):
        for sx in (-1, 1): msp.add_circle((PAS_W / 2 + sx * 18, PAS_CZ + sy * 24), 1.7)
    doc.saveas(os.path.join(TU, f'CNC_pas_livox_Al{PAS_GR:g}.dxf'))
    # maszt: uklad lokalny (0,0) = lewy dolny rog, x wzdluz szerokosci, y wzdluz dlugosci
    doc, msp = nowy()
    L = RURA_Y1 - RURA_Y0
    o = sbox(0, 0, MASZT_W, L).buffer(-6, join_style=2).buffer(6, quad_segs=24)
    kontur(msp, luki(o.exterior.coords))
    # laser nie wytnie otworu mniejszego niz grubosc blachy -> wszystkie otwory O5,5 (przelotowe, sruba M5 + nakretka samokontrujaca)
    for y in RURA_OTW: msp.add_circle((MASZT_W / 2, y - RURA_Y0), 2.75)
    for y in RURA_NIT_PAS: msp.add_circle((MASZT_W / 2, y - RURA_Y0), 2.75)
    for x, y in ZIP: msp.add_circle((x - W / 2 + MASZT_W / 2, y - RURA_Y0), 2.75)
    doc.saveas(os.path.join(TU, f'CNC_maszt_Al{MASZT_GR:g}.dxf'))
    # ta sama czesc + grawer na osobnej warstwie GRAWER (kontury liter, bez czcionki) - tylko jesli zaklad ma grawerowanie
    doc.layers.add('GRAWER', color=1)
    g = grawer_poly()
    for p in (g.geoms if hasattr(g, 'geoms') else [g]):
        for ring in [p.exterior] + list(p.interiors):
            pts = []
            for q in list(ring.coords)[:-1]:
                if not pts or math.dist(q, pts[-1]) >= 0.3: pts.append(q)
            if len(pts) > 2 and math.dist(pts[0], pts[-1]) < 0.3: pts.pop()
            msp.add_lwpolyline(pts, close=True, dxfattribs={'layer': 'GRAWER'})
    doc.saveas(os.path.join(TU, f'CNC_maszt_Al{MASZT_GR:g}_z_grawerem.dxf'))
    rys_maszt(o, g)


def rys_maszt(o, g):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon as MPoly
    L = RURA_Y1 - RURA_Y0
    fig, ax = plt.subplots(figsize=(4.2, 9), dpi=140); ax.set_aspect('equal'); ax.axis('off')
    ax.add_patch(MPoly(np.asarray(o.exterior.coords), closed=True, fc='#d9dde2', ec='k', lw=1.2))
    for p in (g.geoms if hasattr(g, 'geoms') else [g]):
        ax.add_patch(MPoly(np.asarray(p.exterior.coords), closed=True, fc='#555', ec='none'))
        for r in p.interiors: ax.add_patch(MPoly(np.asarray(r.coords), closed=True, fc='#d9dde2', ec='none'))
    for y in RURA_OTW: ax.add_patch(Circle((MASZT_W / 2, y - RURA_Y0), 2.75, fc='w', ec='darkgreen')); ax.text(MASZT_W + 3, y - RURA_Y0, f'Ø5,5 · {y - RURA_Y0:.0f} (do płyty)', fontsize=6.5, va='center')
    for y in RURA_NIT_PAS: ax.add_patch(Circle((MASZT_W / 2, y - RURA_Y0), 2.75, fc='w', ec='darkgreen')); ax.text(MASZT_W + 3, y - RURA_Y0, f'Ø5,5 · {y - RURA_Y0:.0f} (pas Livoxa)', fontsize=6.5, va='center')
    for x, y in ZIP: ax.add_patch(Circle((x - W / 2 + MASZT_W / 2, y - RURA_Y0), 2.75, fc='w', ec='steelblue'))
    ax.text(MASZT_W + 3, ZIP[2][1] - RURA_Y0, f'{len(ZIP) // 2} pary Ø5,5 – trytytki\n(kabel między otworami)', fontsize=6.5, va='center', color='steelblue')
    ax.annotate('', (0, -8), (MASZT_W, -8), arrowprops=dict(arrowstyle='<->', lw=.6)); ax.text(MASZT_W / 2, -13, f'{MASZT_W:g}', ha='center', fontsize=7)
    ax.annotate('', (-8, 0), (-8, L), arrowprops=dict(arrowstyle='<->', lw=.6)); ax.text(-14, L / 2, f'{L:.0f}', rotation=90, va='center', fontsize=7)
    ax.text(0, L + 12, f'MASZT  Al {MASZT_GR:g} mm (płaskownik z CNC)\notwory Ø5,5 przelotowe (M5 + nakrętka), grawer od tyłu', fontsize=8, weight='bold')
    ax.set_xlim(-22, MASZT_W + 75); ax.set_ylim(-20, L + 30)
    fig.savefig(os.path.join(TU, 'maszt_rysunek.png'), bbox_inches='tight', facecolor='w'); plt.close(fig)


def zapisz_dxf(ob, kola):
    for nazwa, co in (('plyta_plecy.dxf', 'p'), ('pas_livox.dxf', 's'), ('nosidlo_plyty.dxf', 'ps')):
        doc = ezdxf.new('R2000'); doc.units = ezdxf.units.MM; doc.header['$MEASUREMENT'] = 1
        dxf_warstwy(doc); msp = doc.modelspace()
        if 'p' in co: dxf_plyta(msp, ob, kola)
        if 's' in co: dxf_pas(msp, dx=(W + 30 if 'p' in co else 0))
        doc.saveas(os.path.join(TU, nazwa))


# ------------------------------------------------------------------ bryly
def kost(x0, y0, z0, x1, y1, z1):
    return m3.Manifold.cube([x1 - x0, y1 - y0, z1 - z0]).translate([x0, y0, z0])


def walec(x, y, z0, z1, r, n=48):
    return m3.Manifold.cylinder(z1 - z0, r, r, n).translate([x, y, z0])


def walec_os(os_, a, b, c, d0, d1, r, n=40):
    """Walec wzdluz osi 'x' albo 'y': (a, b) = pozostale wspolrzedne."""
    w = m3.Manifold.cylinder(d1 - d0, r, r, n)
    if os_ == 'x': return w.rotate([0, 90, 0]).translate([d0, a, b])
    return w.rotate([-90, 0, 0]).translate([a, d0, b])


def przekroj(poly, h, z0=0.0):
    pol = [np.asarray(poly.exterior.coords)[:-1]] + [np.asarray(i.coords)[:-1] for i in poly.interiors]
    cs = m3.CrossSection(pol, m3.FillRule.EvenOdd)
    return m3.Manifold.extrude(cs, h).translate([0, 0, z0])


# elementy w puszce (wspolrzedne plyty)
RPI = (43.0, 151.0, 85.0, 56.0)                    # 11.12.2026: 2 mm w prawo (wtyczka micro-USB mija slupek w rogu)                    # x0, y0, dl, szer; GPIO u gory, USB/Ethernet w prawo, karta SD w lewo
RPI_OTW = [(RPI[0] + a, RPI[1] + b) for a in (3.5, 61.5) for b in (3.5, 52.5)]
RPI_H = 20.0                                       # 11.12 15:38: slupki 20 mm - malina nad dachem kanalu masztu (18,5 nad plyta)
PRZ = (40.0, 245.0, 32.0, 46.0)   # 11.12 17:23: lewy gorny rog (miejsce po XL4016), dlugoscia wzdluz y; lapki 12 x 63 wzdluz y. Bylo:    # 11.12 17:14: pod malina, lewy dol (wczesniej zaslaniala gniazda USB/Ethernet maliny) -                 # przetwornica 5 V YJ-240505X: korpus; lapki 63 x 12, M3 co 54 (kompromis: pomiar 53, opis sklepu 55; otwor w uszach O3,5-4 daje luz +-0,5)
PRZ_OTW = [(PRZ[0] + PRZ[2] / 2, PRZ[1] + PRZ[3] / 2 + s * 26.5) for s in (-1, 1)]
# 11.12 18:29 kieszenie na gornej sciance (od srodka), wsuwane od wieczka: (srodek x, dol z nad plyta, szer., wys., grubosc)
# antena ceramiczna ok. 22 x 7 x 6,5 (ceramika do scianki, nad wylacznikiem), GPS ATGM336H 13,4 x 15,7 x ok. 5 (zlacze IPEX w dol)
KIESZEN_GPS = (121.0, 162.0, DNO + 46.0, DNO + 67.5, 7.2)   # 18:32: jedna kieszen x0, x1, z0, z1 (nad plyta), glebokosc
KIESZEN_ANT_W = 22.8                               # przegroda: antena 22 (lewa czesc), GPS 13,4 (prawa, ok. 17 mm)
WAGO_POLE = (76.0, 228.0, 97.0, 302.0)
WAGO_SCIANKA = (96.0, 228.0, 99.5, 302.0, 42.0)    # 19:31: pionowa scianka pod WAGO (x0, y0, x1, y1, wysokosc nad dnem), zlana ze scianka kanalu masztu
# 11.12 17:29 (Piotr): kabel baterii od tylu plyty, przez otwor azuru O26 (191; 220,1) w juz wycietej plycie
# i otwor w dnie puszki - bez wiercenia, kabel niewidoczny z wierzchu. Wyjscie przy baterii: azur O26 (174,5; 77,2) albo O14 (201; 102,3)
KABEL_DNO = (191.0, 220.1, 7.0)
# 11.12 18:05 (Piotr zaznaczyl na rysunku): mostki na trytytki do przywiazania kabli do dna / dachu kanalu masztu.
# (x, y, kierunek kabla 'x'/'y'); trytytka przechodzi pod mostkiem w poprzek kabla. Przelot 6 x 2,5 mm (trytytki do ok. 5 mm).
MOSTKI = [(125.7, 297.6, 'x'), (104.7, 282.5, 'y'), (146.0, 282.5, 'y'), (103.9, 244.0, 'y'), (146.4, 241.2, 'y'),
          (121.6, 211.2, 'x'), (170.7, 206.8, 'x'), (152.1, 189.6, 'y'), (198.9, 187.1, 'y'), (173.8, 147.9, 'x'),
          (121.6, 131.0, 'y'), (83.1, 125.9, 'y')]
MOSTEK = (6.0, 2.5, 2.0, 5.0, 1.6)                 # przelot wzdluz kabla, wysokosc przelotu, nozki, szerokosc w poprzek, grubosc gory              # plaskie dno na przyklejenie WAGO 221-415 (30 x 18,6)
# 11.12.2026 (Piotr, zdjecia po druku): obiektyw nie trafial w okno. Camera Module 3 (Wide) ma obiektyw INACZEJ niz v2:
# wg rysunku RP-008155 srodek obiektywu 14,4 mm od krawedzi plytki po stronie otworow (otwory 2 i 14,5 od tej krawedzi),
# czyli prawie w linii drugiego rzedu otworow - 6,15 mm od srodka otworow w strone zlacza tasmy (bylo zalozone 1,25 jak w v2).
# 11.12 17:53 (Piotr): kamera "wtopiona" w litere O napisu GOLlidar - os obiektywu w srodku O (napis 134 mm, srodek (125; 214)),
# okno O14 wycina srodek litery, z litery zostaje wglebiony pierscien ok. 3,4 mm wokol obiektywu; bez fazy (zjadalaby pierscien)
# 18:12: kamera obrocona zlaczem tasmy w strone -y (do gniazda CSI maliny pod nia): krotka prosta tasma, obraz prosty
# (zlacze na dole obrazu) - bez obracania w programie. Otwory plytki 6,15 mm od obiektywu w strone +y.
KAM = (91.21, 213.75)                              # os obiektywu kamery (pokrywa), zlacze tasmy w strone -y
KAM_OTW = [(KAM[0] + s * 10.5, KAM[1] + 6.15 + t * 6.25) for s in (-1, 1) for t in (-1, 1)]   # otwory M2 plytki 21 x 12,5
KAM_R = 7.0                                        # okno O14
KOM = (188.0, 111.0, 212.0, 133.0)                 # komora czujnika temp./wilg. (SHT40), oddzielona scianka
SHT_PLYTKA = (12.5, 1.6)                           # 11.12 20:48: plytka czujnika Piotra - szerokosc, grubosc (pomiar suwmiarka)
# 11.12 15:38: slupek (118; 192,5) jest pod malina - zostaje tylko jego dol (nakretka M4 do plyty), bez wkretu pokrywy;
# lewy gorny wkret pokrywy przeniesiony nad kanal masztu (w rogu stoi XL4016)
SRUBY_POKR = [p for p in LAPY if p != (118.0, 192.5)] + [(112.0, BY1 - 6.5), (208.5, BY1 - 6.5)]
KAB_LIV = (134.5, 28.0, 16.0, 20.0)                # otwor kabla Livoxa w gornej sciance: x, z srodka nad plyta, szer., wys.
WYL = (182.5, DNO + 38.0, 6.1)                     # 11.12 15:38 (Piotr): wylacznik po prawej, nad XH-M609                     # wylacznik dzwigienkowy M12 x 0,75: otwor O12,2 z wpustem 1,9 x 0,9 (u gory), gorna scianka nad kanalem: x, z, r
Z0 = GR                                            # puszka stoi na plycie


def napis_sciany_lewej(txt, y_c, z_c, wys=5.5, gl=0.6):
    """Wklesly napis na ZEWNETRZNEJ stronie lewej scianki puszki (x = BX0), czytany patrzac na scianke z zewnatrz
    (5.12.2026, Piotr: podpisy START / STOP przy otworach przyciskow). Glebokosc gl, litery bez podpor w druku."""
    from matplotlib.textpath import TextPath
    from matplotlib.font_manager import FontProperties
    from shapely import affinity
    tp = TextPath((0, 0), txt, size=10, prop=FontProperties(family='DejaVu Sans', weight='bold'))
    w = Polygon()
    for p in sorted([Polygon(p).buffer(0) for p in tp.to_polygons(closed_only=True) if len(p) > 2], key=lambda q: -q.area):
        w = w.symmetric_difference(p)
    x0, y0, x1, y1 = w.bounds; k = wys / (y1 - y0)
    w = affinity.scale(affinity.translate(w, -(x0 + x1) / 2, -(y0 + y1) / 2), k, k, origin=(0, 0)).simplify(0.03)
    bryla = None
    for g in (w.geoms if hasattr(w, 'geoms') else [w]):
        b = przekroj(g, gl + 0.3)
        bryla = b if bryla is None else bryla + b
    # (u, v, w) -> (x, y, z): u (w prawo dla patrzacego z zewnatrz) = -y, v = z, w (do patrzacego) = -x
    return bryla.transform([[0, 0, -1, BX0 + gl], [-1, 0, 0, y_c], [0, 1, 0, z_c]])


def puszka():
    zg = Z0 + DNO + WEW                             # gorna krawedz scianek
    b = kost(BX0, BY0, Z0, BX1, BY1, zg) - kost(BX0 + SC, BY0 + SC, Z0 + DNO, BX1 - SC, BY1 - SC, zg + 1)
    zd = Z0 + DNO
    # slupki maliny
    for x, y in RPI_OTW:
        b += walec(x, y, zd, zd + RPI_H, 3.4) + m3.Manifold.cylinder(8.0, 6.0, 3.4, 48).translate([x, y, zd])   # wysoki slupek ze stozkiem
        b -= walec(x, y, zd + RPI_H - 10, zd + RPI_H + 1, 1.25)                                             # 11.12 18:05: Piotr rozwiercil otwory maliny pod M3 -> O2,5 gl. 10: wkret M3 x 10 (do plastiku)
    # slupki przetwornicy
    for x, y in PRZ_OTW:
        b += walec(x, y, zd, zd + 6, 3.5) - walec(x, y, zd - 2.0, zd + 7, 1.25)              # 4.12: 6 mm, O2,5 gl. 8: wkret M3 x 8
    # komora czujnika: scianki dzialowe + prowadnice plytki 16 x 3
    kx0, ky0, kx1, ky1 = KOM
    b += kost(kx0 - 2, ky0, zd, kx0, ky1 + 2, zg) + kost(kx0 - 2, ky1, zd, kx1, ky1 + 2, zg)
    b -= kost(kx0 - 3, 121.0, zg - 6, kx0 + 1, 125.0, zg + 1)                       # przepust przewodu czujnika
    # 11.12 20:48: prowadnice pod plytke Piotra zmierzona suwmiarka: szer. ok. 12,5 (bylo zalozone 16), grubosc 1,6
    sc_, sw_ = (kx0 + kx1) / 2, SHT_PLYTKA[0]
    for sx in (-1, 1):
        xi, xg = sc_ + sx * (sw_ / 2 - 1.2), sc_ + sx * (sw_ / 2 + 0.3)           # lico prowadnicy, dno rowka
        xo = xg + sx * 2.0
        b += kost(min(xi, xo), 117.5, zd, max(xi, xo), 124.5, zd + 18) - kost(min(xi - sx * 0.1, xg), 121 - SHT_PLYTKA[1] / 2 - 0.2, zd + 2, max(xi - sx * 0.1, xg), 121 + SHT_PLYTKA[1] / 2 + 0.2, zd + 19)
    for y in (114.5, 120.0, 125.5):                                                 # zaluzje w prawej sciance
        b -= kost(BX1 - SC - 1, y, zd + 4, BX1 + 1, y + 2.6, zd + 22)
    for x in (192.0, 198.0, 204.0):                                                 # zaluzje w dolnej sciance (nad lapa)
        b -= kost(x, BY0 - 1, zd + 6, x + 2.6, BY0 + SC + 1, zd + 22)
    # 11.12 18:32 (Piotr): jedna zamknieta kieszen na GPS i antene na gornej sciance (na plecach u gory - antena widzi niebo
    # przez PETG), pelne scianki, otwarta tylko od gory (wsuw od wieczka). W srodku: antena z lewej, GPS z prawej na
    # dwoch polkach 3 mm (pod plytka miejsce na zlacze IPEX i przewod anteny), niski progowy zebrowany podzial.
    yw = BY1 - SC
    kx0, kx1, kz0, kz1, kt = KIESZEN_GPS
    b += kost(kx0 - 1.6, yw - kt - 1.6, Z0 + kz0 - 1.6, kx1 + 1.6, yw, Z0 + kz1) - kost(kx0, yw - kt, Z0 + kz0, kx1, yw + 0.5, Z0 + kz1 + 1)
    xd = kx0 + KIESZEN_ANT_W
    # 18:34 (Piotr): wciecie U w przedniej sciance kieszeni nad GPS na przewody (8 szer., 8 gl., dno zaokraglone)
    xu = (xd + 1.2 + kx1) / 2
    b -= kost(xu - 4.0, yw - kt - 2.0, Z0 + kz1 - 4.0, xu + 4.0, yw - kt + 0.1, Z0 + kz1 + 1) + walec_os('y', xu, Z0 + kz1 - 4.0, 0, yw - kt - 2.0, yw - kt + 0.1, 4.0)
    b += kost(xd, yw - kt, Z0 + kz0, xd + 1.2, yw, Z0 + kz0 + 8.0)                       # prog miedzy antena a GPS
    for xs in (xd + 1.2, kx1 - 1.5):
        b += kost(xs, yw - kt, Z0 + kz0, xs + 1.5 if xs < kx1 - 2 else kx1, yw, Z0 + kz0 + 3.0)   # polki pod GPS
    # slupki srub pokrywy (M3 wkret / mufka wtapiana)
    for x, y in SRUBY_POKR:
        b += walec(x, y, zd, zg, 4.8) - walec(x, y, zg - 12, zg + 1, 1.3)
    # dol slupkow: pogrubienie, otwor O4,5 na srube M4 i kieszen na nakretke M4 (SW 7 -> 7,3; wys. 3,2 -> 3,6) wsuwana od srodka puszki
    sw, hn, zn = 7.3, 3.6, Z0 + DNO + 5.5                                          # dol kieszeni nad plyta: 8 mm
    for x, y in LAPY:
        d = np.array([125.0 - x, 154.0 - y]); d /= np.linalg.norm(d)
        cx, cy = x - 1.5 * d[0], y - 1.5 * d[1]                                       # pogrubienie przesuniete do scianki
        b += walec(cx, cy, zd, zn + hn + 2.5, 6.3) ^ kost(BX0, BY0, zd, BX1, BY1, zg)   # nie wystaje poza scianki
        b -= walec(x, y, Z0 - 1, zn + hn + 3.5, 2.25)
        kat = np.degrees(np.arctan2(d[1], d[0]))
        b -= m3.Manifold.cylinder(hn, sw / np.sqrt(3), sw / np.sqrt(3), 6).rotate([0, 0, kat + 60]).translate([x, y, zn])
        b -= m3.Manifold.cube([12.0, sw, hn]).translate([0, -sw / 2, 0]).rotate([0, 0, kat]).translate([x, y, zn])
    # kanal na maszt pod dnem gornej czesci + podniesione dno nad nim (scianki kanalu az do gornej scianki)
    k0, k1, kh = KANAL
    b -= kost(k0, BY1_STARA + 1.0, Z0 - 1, k1, BY1 + 1, Z0 + kh)
    b += kost(k0 - KSC, BY1_STARA + 1.0, Z0 + kh, k1 + KSC, BY1 - SC, Z0 + kh + DNO)
    for xa, xb in ((k0 - KSC, k0), (k1, k1 + KSC)):
        b += kost(xa, BY1_STARA + 1.0, Z0, xb, BY1 - SC, Z0 + kh + DNO)
    # XH-M609 na 4 slupkach 3 mm (wkret M3 x 6 do plastiku), XL4016 na 4 slupkach 2 mm
    b += kost(k0 - KSC, BY1_STARA + 1.0, Z0, k1 + KSC, BY1_STARA + 3.0, Z0 + kh + DNO)   # czolo kanalu zamkniete (bez dziury pod dno)
    # 4.12 17:21: XL4016 na slupkach 15 mm (pod nim WAGO), XH-M609 na wysokich slupkach (wyswietlacz tuz pod okienkiem);
    # otwor O2,5 gl. 9 - wkret M3 x 8 (do plastiku / blachowkret 2,9) przez plytke 1,6 wchodzi 6,4 mm
    for (cx, cy, _a, _b, rx, ry, _h), hs, rs in ((XHM, XHM_SL, 4.0),):   # 11.12 17:23: XL4016 usuniety (Livox 9-27 V prosto z baterii)
        for sx in (-1, 1):
            for sy in (-1, 1):
                x, y = cx + sx * rx / 2, cy + sy * ry / 2
                b += walec(x, y, zd, zd + hs, rs)
                if hs > 30:
                    b += m3.Manifold.cylinder(10.0, rs + 3.0, rs, 48).translate([x, y, zd])   # stozek u podstawy wysokich slupkow
                if hs > 30 and sx > 0:                                                       # zebro do prawej scianki
                    b += kost(x, y - 1.0, zd, BX1 - SC + 0.5, y + 1.0, zd + hs - 4)
                b -= walec(x, y, zd + hs - 9, zd + hs + 1, 1.25)
    b -= kost(k0, BY1_STARA + 3.0, Z0 - 1, k1, BY1 + 1, Z0 + kh)   # stozki slupkow nie moga wchodzic w kanal masztu
    # kieszenie na 2 x WAGO 221-415 pod XL4016 (otwarte od strony wejsc przewodow, +x)
    # 11.12 19:31 (Piotr): zamiast stolika pionowa scianka przy kanale masztu - WAGO przyklejane pionowo na jej lewej stronie;
    # miedzy przetwornica a WAGO zostaje miejsce na przewody (przetwornica konczy sie na x 72, WAGO 8,4 mm od scianki)
    sx0, sy0, sx1, sy1, sh = WAGO_SCIANKA
    b += kost(sx0, sy0, zd - 0.5, sx1, sy1, zd + sh)
    b -= walec(KABEL_DNO[0], KABEL_DNO[1], Z0 - 1, zd + 1, KABEL_DNO[2])          # kabel baterii przez dno (nad azurem plyty)
    # mostki na trytytki: na dnie, a nad kanalem masztu na jego dachu
    pw, ph, pn, ps, pg = MOSTEK
    for mx, my, kier in MOSTKI:
        na_dachu = k0 - KSC < mx < k1 + KSC and my > BY1_STARA + 1
        z0 = Z0 + kh + DNO if na_dachu else zd
        dl = pw + 2 * pn
        if kier == 'x':
            m = kost(mx - dl / 2, my - ps / 2, z0 - 0.5, mx + dl / 2, my + ps / 2, z0 + ph + pg) \
                - kost(mx - pw / 2, my - ps / 2 - 1, z0, mx + pw / 2, my + ps / 2 + 1, z0 + ph)
        else:
            m = kost(mx - ps / 2, my - dl / 2, z0 - 0.5, mx + ps / 2, my + dl / 2, z0 + ph + pg) \
                - kost(mx - ps / 2 - 1, my - pw / 2, z0, mx + ps / 2 + 1, my + pw / 2, z0 + ph)
        b += m
    # szczelina karty SD (lewa scianka)
    b -= kost(BX0 - 1, RPI[1] + 28 - 8.5, zd + RPI_H - 3.5, BX0 + SC + 1, RPI[1] + 28 + 8.5, zd + RPI_H + 2.5)
    # wyciecia kabli w prawej sciance (otwarte od gory): Ethernet Livoxa i zasilanie z baterii
    # wejscie kabla Livoxa z profilu: wyciecie w gornej sciance pod prawa polowa profilu, otwarte od pokrywy (kabel sie wklada)
    # 4.12 18:21 (Piotr): zamiast wyciec otwartych od gory - otwory
    # kabel Livoxa: otwor fasolka 16 x 20 (przechodzi wtyk RJ45 z oslona), srodek 30 mm nad plyta
    lx, lz, lsz, lwy = KAB_LIV
    b -= kost(lx - lsz / 2, BY1 - SC - 1, Z0 + lz - lwy / 2 + lsz / 2, lx + lsz / 2, BY1 + 1, Z0 + lz + lwy / 2 - lsz / 2)
    for dz in (-1, 1):
        b -= walec_os('y', lx, Z0 + lz + dz * (lwy / 2 - lsz / 2), 0, BY1 - SC - 1, BY1 + 1, lsz / 2)
    # kabel baterii: otwor O8 w prawej sciance
    # 11.12 17:57: otwor kabla baterii w prawej sciance (y 172,5) usuniety - kabel wchodzi przez dno (KABEL_DNO)
    # wylacznik O12 w gornej sciance
    b -= walec_os('y', WYL[0], Z0 + WYL[1], 0, BY1 - SC - 1, BY1 + 1, WYL[2])
    b -= kost(WYL[0] - 0.95, BY1 - SC - 1, Z0 + WYL[1] + WYL[2] - 0.5, WYL[0] + 0.95, BY1 + 1, Z0 + WYL[1] + WYL[2] + 0.9)   # wpust 1,9 x 0,9
    # 2 przyciski zwierne O12 (START, STOP) w lewej sciance przy malinie
    for y in PRZYC:
        b -= walec_os('x', y, Z0 + PRZYC_Z, 0, BX0 - 1, BX0 + SC + 1, 6.1)
    for y in DIODY:                                                               # oprawki diod: otwor O7,7
        b -= walec_os('x', y, Z0 + DIODY_Z, 0, BX0 - 1, BX0 + SC + 1, 3.85)
    for y, t in zip(PRZYC, ('START', 'STOP')):                                   # podpisy nad otworami (5.12.2026)
        b -= napis_sciany_lewej(t, y, Z0 + PRZYC_Z + 11.5)
    # przewiew: gorna scianka nad malina, dolna pod malina
    for x in np.arange(48.0, 96.0, 8.0):                                          # nad przetwornica 5 V (od 11.12)
        b -= kost(x, BY1 - SC - 1, zd + 8, x + 3, BY1 + 1, zd + 32)
    # 6.12.2026 (Piotr: "czy ta wentylacja nie powinna byc wieksza"): wlot w dolnej sciance (w noszeniu od ziemi) powiekszony
    # z 3 szczelin 3 x 15 (135 mm2) do 10 szczelin 3 x 24 (720 mm2) - wiecej niz wylot u gory (6 x 3 x 24 = 432 mm2), ciag kominowy
    for x in np.arange(52.0, 128.0, 8.0):
        b -= kost(x, BY0 - 1, zd + 6, x + 3, BY0 + SC + 1, zd + 30)
    return b


def pokrywa():
    zg = Z0 + DNO + WEW
    p = kost(BX0, BY0, zg, BX1, BY1, zg + POKR)
    lz = 0.35                                                                       # luz wpustu
    wp = kost(BX0 + SC + lz, BY0 + SC + lz, zg - 2.5, BX1 - SC - lz, BY1 - SC - lz, zg) \
        - kost(BX0 + SC + lz + 1.6, BY0 + SC + lz + 1.6, zg - 3, BX1 - SC - lz - 1.6, BY1 - SC - lz - 1.6, zg + 1)
    # wpust nie moze kolidowac ze slupkami, scianka komory i przepustami kabli
    for x, y in SRUBY_POKR: wp -= walec(x, y, zg - 3, zg + 1, 5.6)
    wp -= kost(KOM[0] - 3, BY0, zg - 3, KOM[0] + 1, KOM[3] + 3, zg + 1)
    wp -= kost(KOM[0] - 3, KOM[3] - 1, zg - 3, BX1, KOM[3] + 3, zg + 1)
    wp -= kost(BX1 - SC - 3, 140, zg - 3, BX1, 180, zg + 1)
    wp -= kost(WYL[0] - 9, BY1 - SC - 4, zg - 3, WYL[0] + 9, BY1, zg + 1)
    p += wp
    for x, y in SRUBY_POKR:
        p -= walec(x, y, zg - 1, zg + POKR + 1, 1.7)
    # kamera: okno obiektywu O13 + 4 slupki M2 (plytka obrocona zlaczem tasmy do gory)
    for x, y in KAM_OTW:
        p += walec(x, y, zg - 9, zg, 2.3) - walec(x, y, zg - 10, zg - 1, 0.8, 24)
    p -= walec(KAM[0], KAM[1], zg - 1, zg + POKR + 1, KAM_R)
    # okno wyswietlacza XH-M609 (napiecie baterii widac bez otwierania)
    ox, oy = XHM_OKNO_SR
    p -= kost(ox - XHM_OKNO[0] / 2, oy - XHM_OKNO[1] / 2, zg - 1, ox + XHM_OKNO[0] / 2, oy + XHM_OKNO[1] / 2, zg + POKR + 1)
    # napis GOLlidar wglebiony 0,8 mm w wierzch wieczka (przy druku od strony stolu, bez podpor)
    for txt, dl, sr in NAPISY_POKRYWY:
        n = napis_pokrywy(txt, dl, sr)
        for q in getattr(n, 'geoms', [n]):
            p -= przekroj(q, 2.0, zg + POKR - 0.8)
    return p


def pas_bryla():
    """Pas wygiety na tylnej sciance masztu; PAS_KIER wybiera kierunek giecia."""
    y0, zs = PAS_Y0, GR + RURA
    pi, po, (ty, tz), (nY, nZ), sr = pas_geom(y0, zs)
    prof = np.array(pi[1:] + po[1:][::-1])
    if PAS_KIER < 0: prof = prof[::-1]
    cs = m3.CrossSection([prof], m3.FillRule.Positive)
    if cs.area() <= 0: cs = m3.CrossSection([prof[::-1]], m3.FillRule.Positive)
    b = m3.Manifold.extrude(cs, PAS_W).transform([[0, 0, 1, PAS_X0], [1, 0, 0, 0], [0, 1, 0, 0]])
    O = pas_obrys()
    dol = O.intersection(sbox(-50, -1, 50, PAS_PROSTY))
    b += przekroj(dol, PAS_GR).translate([W / 2, y0, zs])
    from shapely import affinity
    gora = affinity.translate(O.intersection(sbox(-50, PAS_PROSTY + PAS_LUK, 50, PAS_DL + 1)), 0, -(PAS_PROSTY + PAS_LUK))
    S = po[-1] if PAS_KIER < 0 else pi[-1]
    # polka: (x, u wzdluz t, w grubosc w strone przeciwna do normalnej strony czujnika)
    M = [[1, 0, 0, W / 2], [0, ty, -nY, S[0]], [0, tz, -nZ, S[1]]]
    det = ty * (-nZ) - (-nY) * tz
    if det < 0:
        gora = affinity.scale(gora, -1, 1, origin=(0, 0)); M = [[-1, 0, 0, W / 2], [0, ty, -nY, S[0]], [0, tz, -nZ, S[1]]]
    b += przekroj(gora, PAS_GR).transform(M)
    return b, (W / 2, sr[0], sr[1]), (ty, tz), (nY, nZ)


def livox_bryla(sr, t, nrm):
    """Livox 65 x 65 x 60 na polce pasa."""
    ty, tz = t
    ny, nz = nrm
    k = m3.Manifold.cube([65, 65, 36]).translate([-32.5, -32.5, 0]) + m3.Manifold.cylinder(24, 31, 30, 64).translate([0, 0, 36])
    M = [[1, 0, 0, sr[0]], [0, ty, ny, sr[1]], [0, tz, nz, sr[2]]]
    return k.transform(M)


def stl(man, plik, przesun=None):
    me = man.to_mesh(); V = np.asarray(me.vert_properties)[:, :3].astype(np.float32); T = np.asarray(me.tri_verts)
    if przesun is not None: V = V + np.asarray(przesun, np.float32)
    with open(plik, 'wb') as f:
        f.write(b'GOLlidar nosidlo'.ljust(80, b' ')); f.write(struct.pack('<I', len(T)))
        a, b_, c = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
        n = np.cross(b_ - a, c - a); n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
        rec = np.zeros(len(T), dtype=[('n', '<f4', 3), ('a', '<f4', 3), ('b', '<f4', 3), ('c', '<f4', 3), ('u', '<u2')])
        rec['n'], rec['a'], rec['b'], rec['c'] = n, a, b_, c
        f.write(rec.tobytes())
    return V, T


def siatka(man):
    me = man.to_mesh(); return np.asarray(me.vert_properties)[:, :3].astype(float), np.asarray(me.tri_verts)


def czytaj_stl(plik):
    d = open(plik, 'rb').read(); n = struct.unpack('<I', d[80:84])[0]
    a = np.frombuffer(d, dtype=[('n', '<f4', 3), ('v', '<f4', (3, 3)), ('u', '<u2')], count=n, offset=84)
    V = a['v'].reshape(-1, 3).astype(float); return V, np.arange(len(V)).reshape(-1, 3)


# ------------------------------------------------------------------ rysunki
def render(obiekty, plik, az=-58, el=18, px=1500, tlo=(1, 1, 1)):
    """Prosty rzut rownolegly z buforem glebokosci. obiekty: [(V, T, kolor)]"""
    a, e = math.radians(az), math.radians(el)
    # uklad sceny: x w prawo, y do gory, z do widza (tyl plecaka)
    Ry = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    Rx = np.array([[1, 0, 0], [0, math.cos(e), -math.sin(e)], [0, math.sin(e), math.cos(e)]])
    R = Rx @ Ry
    wsz = np.vstack([V for V, _, _ in obiekty]) @ R.T
    mn, mx = wsz.min(0), wsz.max(0)
    s = (px - 80) / max(mx[0] - mn[0], mx[1] - mn[1])
    Wp, Hp = int((mx[0] - mn[0]) * s) + 80, int((mx[1] - mn[1]) * s) + 80
    img = np.ones((Hp, Wp, 3)) * np.array(tlo); zb = np.full((Hp, Wp), -1e9)
    L = np.array([0.35, 0.55, 0.76]); L /= np.linalg.norm(L)
    for V, T, kol in obiekty:
        Q = V @ R.T
        X = (Q[:, 0] - mn[0]) * s + 40; Y = Hp - ((Q[:, 1] - mn[1]) * s + 40); Z = Q[:, 2]
        A, B, C = Q[T[:, 0]], Q[T[:, 1]], Q[T[:, 2]]
        N = np.cross(B - A, C - A); nl = np.linalg.norm(N, axis=1); ok = nl > 1e-9
        N[ok] /= nl[ok, None]
        jas = 0.42 + 0.58 * np.abs(N @ L)
        for t in np.nonzero(ok)[0]:
            i0, i1, i2 = T[t]
            x0, x1, x2 = X[i0], X[i1], X[i2]; y0, y1, y2 = Y[i0], Y[i1], Y[i2]
            xa, xb = int(max(min(x0, x1, x2), 0)), int(min(max(x0, x1, x2) + 1, Wp - 1))
            ya, yb = int(max(min(y0, y1, y2), 0)), int(min(max(y0, y1, y2) + 1, Hp - 1))
            if xb < xa or yb < ya: continue
            den = (y1 - y2) * (x0 - x2) + (x2 - x1) * (y0 - y2)
            if abs(den) < 1e-12: continue
            gx, gy = np.meshgrid(np.arange(xa, xb + 1) + 0.5, np.arange(ya, yb + 1) + 0.5)
            w0 = ((y1 - y2) * (gx - x2) + (x2 - x1) * (gy - y2)) / den
            w1 = ((y2 - y0) * (gx - x2) + (x0 - x2) * (gy - y2)) / den
            w2 = 1 - w0 - w1
            m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not m.any(): continue
            z = w0 * Z[i0] + w1 * Z[i1] + w2 * Z[i2]
            sub = zb[ya:yb + 1, xa:xb + 1]; m &= z > sub
            sub[m] = z[m]
            img[ya:yb + 1, xa:xb + 1][m] = np.array(kol) * jas[t]
    # obwodki z nieciaglosci glebokosci
    gz = np.abs(np.diff(zb, axis=0, prepend=zb[:1])) + np.abs(np.diff(zb, axis=1, prepend=zb[:, :1]))
    img[(gz > 6) & (zb > -1e8)] *= 0.45
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    plt.imsave(plik, np.clip(img, 0, 1))
    return R, mn, s, Hp


def rysunek(ob, kola, plik):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle, Polygon as MPoly
    fig, ax = plt.subplots(figsize=(13, 9.6), dpi=140); ax.set_aspect('equal'); ax.axis('off')
    ax.add_patch(MPoly(np.asarray(ob.exterior.coords), closed=True, fc='#dfe5ea', ec='k', lw=1.3))
    for x, y in SZCZ:
        ax.add_patch(MPoly(np.asarray(szczelina(x, y).exterior.coords), closed=True, fc='w', ec='crimson', lw=1.1))
    for x, y, r in kola: ax.add_patch(Circle((x, y), r, fc='w', ec='steelblue', lw=0.7))
    for x, y in ZIP_PLYTA: ax.add_patch(Circle((x, y), 2.25, fc='w', ec='steelblue', lw=1))
    ax.text(236, 60, 'trytytki\n(kabel baterii)', fontsize=6, color='steelblue', ha='center')
    for f in fasolki_uchwytu():
        ax.add_patch(MPoly(np.asarray(f.exterior.coords), closed=True, fc='w', ec='darkgreen', lw=1.1))
    for x, y, d, t in OTW:
        ax.add_patch(Circle((x, y), d / 2, fc='w', ec='darkgreen', lw=1.1)); ax.plot([x - 4, x + 4], [y, y], 'k', lw=0.3); ax.plot([x, x], [y - 4, y + 4], 'k', lw=0.3)
    # obrysy elementow (linie przerywane)
    st = dict(fill=False, ls='--', lw=0.9)
    ax.add_patch(Rectangle((W / 2 - MASZT_W / 2, RURA_Y0), MASZT_W, H + 8 - RURA_Y0, ec='darkorange', **st))
    ax.text(W / 2 + MASZT_W / 2 + 3, 262, f'maszt: płaskownik\n{MASZT_W:g}×{MASZT_GR:g}, L = {RURA_Y1 - RURA_Y0:.0f}\n3 × M5×12 stożk.\n+ nakrętki', ha='left', va='center', fontsize=6.5, color='darkorange')
    ax.add_patch(Rectangle((BX0, BY0), BX1 - BX0, BY1 - BY0, ec='purple', **st))
    ax.text(W / 2, (BY0 + BY1) / 2 - 8, 'puszka 180 × 92 × 33 (druk)\nmalina · przetwornica · kamera · GPS · czujnik temp.', ha='center', va='center', fontsize=7, color='purple')
    hx0 = sum(UCHW_X) / 2 - 2.5 - 28.5
    ax.add_patch(Rectangle((hx0, UCHW_Y - 34.9), 79, 69.8, ec='saddlebrown', **st))
    ax.add_patch(Rectangle((hx0 + 79 - BAT[0], UCHW_Y - BAT[1] / 2), BAT[0], BAT[1], ec='gray', fill=False, ls=':', lw=0.9))
    ax.text(sum(UCHW_X) / 2, UCHW_Y - 22, 'uchwyt + bateria Parkside\n2 fasolki M5, rozstaw 23…35', ha='center', va='center', fontsize=7, color='saddlebrown')
    # wymiary
    def wym(x0, y0, x1, y1, t, off=(0, 0), **kw):
        ax.annotate('', (x0, y0), (x1, y1), arrowprops=dict(arrowstyle='<->', lw=0.6, color='k'))
        ax.text((x0 + x1) / 2 + off[0], (y0 + y1) / 2 + off[1], t, fontsize=7, ha='center', va='center', **kw)
    wym(0, -22, W, -22, f'{W:g}', (0, 4)); wym(-22, 0, -22, H, f'{H:g}', (-5, 0), rotation=90)
    wym(0, -10, 19.5, -10, '19,5', (0, 4)); wym(19.5, -10, 25.5, -10, '6', (0, 4)); wym(224.5, -10, 230.5, -10, '6', (0, 4)); wym(230.5, -10, 250, -10, '19,5', (0, 4))
    wym(-10, 5, -10, 55, '50', (-4, 0), rotation=90); wym(-10, 260, -10, 310, '50', (-4, 0), rotation=90); wym(-10, 55, -10, 260, '205 (osie 255)', (-4, 0), rotation=90)
    wym(260, 214, 260, 250, '36', (5, 0), rotation=90); wym(260, 250, 260, 286, '36', (5, 0), rotation=90); wym(268, 0, 268, 214, '214', (5, 0), rotation=90)
    wym(113.5, UCHW_Y + 8, 136.5, UCHW_Y + 8, '23', (0, 3.5)); wym(107.5, UCHW_Y - 8, 142.5, UCHW_Y - 8, '35', (0, -3.5)); wym(260, 0, 260, UCHW_Y, f'{UCHW_Y:g}', (5, 0), rotation=90)
    wym(TALIA, 150, 0, 150, f'{TALIA:g}', (0, 4))
    ax.text(0, H + 14, f'PŁYTA PLECOWA  Al {GR:g} mm, widok od strony sprzętu (plecy operatora pod spodem)', fontsize=10, weight='bold')
    # pas
    X0 = W + 75
    ax.add_patch(MPoly(np.asarray(pas_obrys().exterior.coords) + [X0 + PAS_W / 2, 0], closed=True, fc='#f1e3c8', ec='k', lw=1.3))
    ax.add_patch(Rectangle((X0, PAS_PROSTY), PAS_W, PAS_LUK, fc='green', alpha=.25, lw=0))
    ax.plot([X0, X0 + PAS_W], [PAS_PROSTY + PAS_LUK / 2] * 2, 'g--', lw=0.9)
    for y in PAS_M:
        ax.add_patch(Circle((X0 + PAS_W / 2, y), 2.75, fc='w', ec='darkgreen', lw=1.1))
    for sy in (-1, 1):
        for s in (-1, 1): ax.add_patch(Circle((X0 + PAS_W / 2 + s * 18, PAS_CZ + sy * 24), 1.7, fc='w', ec='darkgreen', lw=1.1))
    ax.add_patch(Rectangle((X0 + PAS_W / 2 - 32.5, PAS_CZ - 32.5), 65, 65, ec='gray', fill=False, ls='--', lw=0.7))
    t = dict(fontsize=7, va='center')
    xr = X0 + PAS_W + 4
    ax.text(xr, 8, 'Ø5,5 · 8 od dołu', **t); ax.text(xr, 72, f'{len(PAS_M)} × Ø5,5 co 10\n(regulacja wysokości\n{-10 * (len(PAS_M) - 5 - PAS_K):+.0f}…+{10 * PAS_K:.0f} mm)', **t); ax.text(xr, PAS_M[-1], f'Ø5,5 · {PAS_M[-1]:g}', **t)
    ax.text(xr, PAS_PROSTY + PAS_LUK / 2, f'gięcie {PAS_KAT:g}° · oś {PAS_PROSTY + PAS_LUK / 2:.1f}', color='g', **t)
    ax.text(xr, PAS_CZ - 24, f'2 × Ø3,4 · {PAS_CZ - 24:.1f}', **t); ax.text(xr, PAS_CZ + 24, f'2 × Ø3,4 · {PAS_CZ + 24:.1f}', **t)
    ax.text(xr, PAS_CZ, 'Livox 65 × 65\n(M3: 36 × 48)', color='gray', **t)
    wym(X0, PAS_DL + 8, X0 + PAS_W, PAS_DL + 8, f'{PAS_W:g}', (0, 4)); wym(X0 + 25, -10, X0 + 55, -10, f'{PAS_WASKI:g}', (0, 4))
    ax.text(X0 + PAS_W + 4, PAS_POSZ0 + PAS_POSZ_L / 2, f'poszerzenie {PAS_POSZ0:g}…{PAS_POSZ0 + PAS_POSZ_L:g}\n(2 łuki R{((PAS_POSZ_L**2 + ((PAS_W - PAS_WASKI) / 2)**2) / (2 * (PAS_W - PAS_WASKI))):.1f})', fontsize=7, va='center'); wym(X0 - 10, 0, X0 - 10, PAS_DL, f'{PAS_DL:.1f}', (-5, 0), rotation=90)
    ax.text(X0 - 14, PAS_DL + 26, f'PAS LIVOXA  Al {PAS_GR:g} mm (rozwinięcie)', fontsize=10, weight='bold')
    ax.set_xlim(-40, X0 + PAS_W + 70); ax.set_ylim(-34, max(H, PAS_DL) + 36)
    fig.savefig(plik, bbox_inches='tight', facecolor='w'); plt.close(fig)


def rysunek_puszki(plik):
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle
    fig, ax = plt.subplots(figsize=(12, 6.6), dpi=140); ax.set_aspect('equal'); ax.axis('off')
    ax.add_patch(Rectangle((BX0, BY0), BX1 - BX0, BY1 - BY0, fc='#e9e3f2', ec='k', lw=1.4))
    ax.add_patch(Rectangle((BX0 + SC, BY0 + SC), BX1 - BX0 - 2 * SC, BY1 - BY0 - 2 * SC, fc='w', ec='k', lw=0.8))
    ax.add_patch(Rectangle(RPI[:2], RPI[2], RPI[3], fc='#cfe8cf', ec='darkgreen', lw=1))
    ax.text(RPI[0] + 36, RPI[1] + 30, 'Raspberry Pi 3B+\nGPIO u góry, karta SD w lewo', ha='center', va='center', fontsize=7.5)
    ax.add_patch(Rectangle((RPI[0] + 85 - 19, RPI[1] + 2.25), 21, 16, fc='#bbb', ec='k', lw=0.6)); ax.text(RPI[0] + 77, RPI[1] + 10, 'Eth', fontsize=6, ha='center', va='center')
    for yy in (29, 47): ax.add_patch(Rectangle((RPI[0] + 85 - 15, RPI[1] + yy - 6.5), 17, 13, fc='#ddd', ec='k', lw=0.6))
    for x, y in RPI_OTW: ax.add_patch(Circle((x, y), 3.2, fc='none', ec='darkgreen', lw=0.8))
    ax.add_patch(Rectangle(PRZ[:2], PRZ[2], PRZ[3], fc='#f6d9b0', ec='darkorange', lw=1))
    ax.add_patch(Rectangle((PRZ[0] + 10, PRZ[1] - 8.5), 12, 63, fc='none', ec='darkorange', lw=0.7))
    ax.text(PRZ[0] + 16, PRZ[1] + 23, 'przetwornica 5 V\nYJ-240505X', ha='center', va='center', fontsize=6.5, rotation=90)
    ax.add_patch(Circle(KABEL_DNO[:2], 13.0, fc='none', ec='#999', ls=':', lw=0.8))
    ax.add_patch(Circle(KABEL_DNO[:2], KABEL_DNO[2], fc='#ffd0d0', ec='#a00', lw=1))
    ax.text(KABEL_DNO[0], KABEL_DNO[1] - 17, 'kabel baterii\nprzez dno (Ø14)\nnad ażurem Ø26', fontsize=5.5, ha='center', va='center', color='#a00')
    for mx, my, kier in MOSTKI:
        w, h = (10.0, 5.0) if kier == 'x' else (5.0, 10.0)
        ax.add_patch(Rectangle((mx - w / 2, my - h / 2), w, h, fc='#333', ec='k', lw=0.5, zorder=5))
    sx0, sy0, sx1, sy1, sh = WAGO_SCIANKA
    ax.add_patch(Rectangle((sx0, sy0), sx1 - sx0, sy1 - sy0, fc='#888', ec='k', lw=0.6, zorder=5))
    for wy in (sy0 + 14, sy0 + 36):
        ax.add_patch(Rectangle((sx0 - 8.4, wy), 8.4, 18.6, fc='#e8f4ff', ec='#36a', lw=0.9, ls='--', zorder=5))
    ax.text(sx0 - 4, sy1 - 14, 'WAGO\npionowo\nna ściance', ha='center', va='center', fontsize=5, color='#36a', zorder=6)
    ax.add_patch(Rectangle((KAM[0] - 12.5, KAM[1] - 9.46), 25, 23.86, fc='none', ec='crimson', ls='--', lw=1)); ax.add_patch(Circle(KAM, KAM_R, fc='none', ec='crimson', lw=1))
    ax.text(KAM[0], KAM[1] - 13.5 + 30, '', fontsize=6)
    ax.text(KAM[0] - 14, KAM[1] + 4, 'kamera w pokrywie\n(obiektyw w „O”)', fontsize=6, color='crimson', va='center', ha='right')
    kx0, ky0, kx1, ky1 = KOM
    ax.add_patch(Rectangle((kx0 - 2, ky0), 2, ky1 + 2 - ky0, fc='#888', ec='none')); ax.add_patch(Rectangle((kx0 - 2, ky1), kx1 - kx0 + 2, 2, fc='#888', ec='none'))
    ax.add_patch(Rectangle((191.8, 119.4), 16.4, 3.2, fc='#9cc', ec='teal', lw=0.8))
    ax.text((kx0 + kx1) / 2, ky0 + 16, 'SHT40', fontsize=6.5, ha='center', color='teal')
    kx0, kx1, kz0, kz1, kt = KIESZEN_GPS
    ax.add_patch(Rectangle((kx0 - 1.6, BY1 - SC - kt - 1.6), kx1 - kx0 + 3.2, kt + 1.6, fc='#cde', ec='navy', lw=0.8, zorder=6))
    ax.text((kx0 + kx1) / 2, BY1 - SC - kt - 4, 'kieszeń: antena | GPS', fontsize=5.5, ha='center', va='top', color='navy', zorder=6)
    for x, y in SRUBY_POKR: ax.add_patch(Circle((x, y), 4.8, fc='#ddd', ec='k', lw=0.7)); ax.add_patch(Circle((x, y), 1.3, fc='w', ec='k', lw=0.5))
    ax.text(BX0, BY0 - 9, 'szare słupki: od góry wkręt M3 pokrywy, w dole nakrętka M4 wsuwana z boku – śruba M4×16 stożkowa od pleców przez płytę (mocowanie niewidoczne)', fontsize=7)
    for x, y in RPI_OTW: ax.text(x, y - 5, 'M3', fontsize=5, ha='center')
    for x, y in PRZ_OTW: ax.add_patch(Circle((x, y), 3.5, fc='none', ec='darkorange', lw=0.8)); ax.text(x, y - 6, 'M3', fontsize=5, ha='center')
    ax.annotate('kabel Livoxa z masztu', (132.5, BY1), (140, BY1 + 12), fontsize=7, va='center', arrowprops=dict(arrowstyle='->', lw=0.7))
    ax.annotate('wyłącznik Ø12,2 + wpust', (WYL[0], BY1), (WYL[0] - 30, BY1 + 18), fontsize=7, va='center', arrowprops=dict(arrowstyle='->', lw=0.7))
    ax.annotate('żaluzje (powietrze\nz zewnątrz)', (BX1, 121), (BX1 + 12, 118), fontsize=7, va='center', arrowprops=dict(arrowstyle='->', lw=0.7))
    ax.annotate('karta SD', (BX0, RPI[1] + 28), (BX0 - 30, RPI[1] + 44), fontsize=7, va='center', arrowprops=dict(arrowstyle='->', lw=0.7))
    ax.annotate('przewiew', (70, BY1), (44, BY1 + 12), fontsize=7, va='center', arrowprops=dict(arrowstyle='->', lw=0.7))
    # 4.12.2026: gorna czesc - kanal masztu, XH-M609, XL4016, bezpiecznik
    k0, k1, kh = KANAL
    ax.add_patch(Rectangle((k0 - 2, BY1_STARA + 1), k1 - k0 + 4, BY1 - SC - BY1_STARA - 1, fc='#eef', ec='#557', lw=0.8, ls='--'))
    ax.text((k0 + k1) / 2, (BY1_STARA + BY1) / 2, f'pod dnem kanał\nna maszt 50×5\n(dno {kh:g} mm\nnad płytą)\n\nkable: Livox\n→ malina / zasilanie', ha='center', va='center', fontsize=6.5, color='#335')
    for (cx, cy, a_, b_, rx, ry, h_), kol, t in ((XHM, '#ffc9a0', f'XH-M609\nodcięcie 16 V\nsłupki {XHM_SL:g} mm\nVOUT → Livox, 5 V'),):
        ax.add_patch(Rectangle((cx - a_ / 2, cy - b_ / 2), a_, b_, fc=kol, ec='#a60', lw=1, alpha=0.8)); ax.text(cx - 12, cy + 6, t, ha='center', va='center', fontsize=5.5)
        for sx in (-1, 1):
            for sy in (-1, 1):
                ax.add_patch(Circle((cx + sx * rx / 2, cy + sy * ry / 2), 3.2, fc='none', ec='#a60', lw=0.7))
    for y, kol in zip(DIODY, ('#2a2', '#d22')):
        ax.add_patch(Circle((BX0 - 9, y), 3.85, fc=kol, ec='k', lw=0.6))
    ax.text(BX0 - 9, DIODY[0] - 8, 'diody Ø7,7\nziel. / czerw.\n(pod przyciskami)', fontsize=5, ha='center', va='top')
    for y, t in zip(PRZYC, ('START', 'STOP')):
        ax.add_patch(Circle((BX0 + SC / 2, y), 6.1, fc='#fdd', ec='#a00', lw=0.9))
        ax.annotate(f'{t} Ø12', (BX0, y), (BX0 - 30, y + 4), fontsize=7, va='center', color='#a00', arrowprops=dict(arrowstyle='->', lw=0.7, color='#a00'))
    ax.add_patch(Rectangle((XHM_OKNO_SR[0] - XHM_OKNO[0] / 2, XHM_OKNO_SR[1] - XHM_OKNO[1] / 2), *XHM_OKNO, fc='none', ec='k', ls=':', lw=0.8))
    ax.text(KABEL_DNO[0], KABEL_DNO[1] - 46, 'bezpiecznik 3 A luzem\nna kablu baterii', fontsize=5.5, color='#a00', ha='center')
    ax.text(BX0, BY1 + 22, f'PUSZKA (druk PETG/ASA) – widok bez pokrywy · {BX1 - BX0:g} × {BY1 - BY0:g} × {DNO + WEW + POKR:g} mm, wnętrze {BX1 - BX0 - 2 * SC:g} × {BY1 - BY0 - 2 * SC:g} × {WEW:g}', fontsize=9.5, weight='bold')
    ax.add_patch(Rectangle((RPI[0] + 10.6 - 5.5, RPI[1] - 25), 11, 25, fc='#333', ec='none', alpha=0.6))
    ax.text(RPI[0] + 18, RPI[1] - 14, 'wtyczka\nmicro-USB', fontsize=6, va='center')
    ax.set_xlim(BX0 - 34, BX1 + 52); ax.set_ylim(BY0 - 16, BY1 + 28)
    fig.savefig(plik, bbox_inches='tight', facecolor='w'); plt.close(fig)


# ------------------------------------------------------------------ main
def zatyczka(plik):
    """Zatyczka gory profilu 30 x 30 x 2 (pelna)."""
    w = RURA - 2 * RURA_SC - 0.4
    z = kost(-15, -15, 0, 15, 15, 3) + kost(-w / 2, -w / 2, -10, w / 2, w / 2, 0) - kost(-w / 2 + 1.6, -w / 2 + 1.6, -11, w / 2 - 1.6, w / 2 - 1.6, 0)
    stl(z.transform([[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, -1, 3]]), plik)


def main():
    ob = obrys_plyty(); kola = azur(ob)
    zapisz_dxf(ob, kola)
    zapisz_cnc(ob, kola)
    pelna = ob
    for x, y in SZCZ: pelna = pelna.difference(szczelina(x, y))
    for x, y, d, _ in OTW: pelna = pelna.difference(Point(x, y).buffer(d / 2, quad_segs=12))
    for f in fasolki_uchwytu(): pelna = pelna.difference(f)
    for x, y in ZIP_PLYTA: pelna = pelna.difference(Point(x, y).buffer(2.25, quad_segs=12))
    lekka = pelna
    for x, y, r in kola: lekka = lekka.difference(Point(x, y).buffer(r, quad_segs=12))
    g = 2.70e-3
    pas_g = (PAS_W * PAS_DL) * PAS_GR * g
    print(f'plyta: pelna {pelna.area * GR * g:.0f} g, azur {lekka.area * GR * g:.0f} g ({len(kola)} otworow, -{100 * (1 - lekka.area / pelna.area):.0f} %), pas {pas_g:.0f} g')
    pu, po = puszka(), pokrywa()
    for n, b in (('puszka', pu), ('pokrywa', po)):
        print(n, 'status', b.status(), 'objetosc %.1f cm3' % (b.volume() / 1000), 'czesci', len(b.decompose()))
    stl(pu, os.path.join(TU, 'puszka.stl'), (-BX0, -BY0, -Z0))
    # pokrywa do druku: zewnetrzna strona na stole
    zg = Z0 + DNO + WEW
    stl(po.transform([[1, 0, 0, -BX0], [0, -1, 0, BY1], [0, 0, -1, zg + POKR]]), os.path.join(TU, 'puszka_pokrywa.stl'))
    rysunek(ob, kola, os.path.join(TU, 'nosidlo_rysunek.png'))
    rysunek_puszki(os.path.join(TU, 'puszka_uklad.png'))
    # zlozenie
    plyta = przekroj(lekka, GR)
    pas, sr, t, nrm = pas_bryla()
    liv = livox_bryla(sr, t, nrm)
    rura = kost(W / 2 - MASZT_W / 2, RURA_Y0, GR, W / 2 + MASZT_W / 2, RURA_Y1, GR + MASZT_GR)
    for x, y in ZIP: rura -= walec(x, y, GR - 1, GR + MASZT_GR + 1, 2.75)
    # kabel Livoxa: zlacze w strone giecia, kabel w dol po tylnej stronie masztu obok pasa, na opaskach, do wyciecia w puszce
    ty_, tz_ = t; ny_, nz_ = nrm
    tv, nv = np.array([0, ty_, tz_]), np.array([0, ny_, nz_])
    kz = PAS_KIER
    c0 = np.array(sr) + kz * 32.5 * tv + 17.3 * nv
    c1 = c0 + kz * 45 * tv
    zk = GR + MASZT_GR + 3.6
    xg = W / 2 + 15 + 4                        # obok pasa (pas 30 mm w osi)
    xd = W / 2 + 10.5                          # dolna czesc: miedzy parami otworow na trytytki, nad wycieciem puszki
    bz = lambda p0, k1, k2, p3, n=40: [(1 - u) ** 3 * p0 + 3 * (1 - u) ** 2 * u * k1 + 3 * (1 - u) * u * u * k2 + u ** 3 * p3
                                       for u in np.linspace(0, 1, n)]
    D = np.array([xg, 470.0, zk + 45]); dd = np.array([0, -1.0, -0.6]); dd /= np.linalg.norm(dd)
    E2 = np.array([xg, 350.0, zk]); F = np.array([xd, BY1 + 4.0, Z0 + KAB_LIV[1]]); G = np.array([xd, BY1 - 12.0, Z0 + KAB_LIV[1]])   # od 4.12 wejscie w gorna scianke powiekszonej puszki   # kabel przy prawej krawedzi masztu, na dole do wyciecia puszki
    P = [c0] + bz(c1, c1 + 60 * kz * tv, D - 30 * dd, D)[:-1] + bz(D, D + 30 * dd, E2 + [0, 90, 0], E2)[:-1] \
        + bz(E2, E2 - [0, 20, 0], F + [0, 20, 0], F, 30)[:-1] + bz(F, F - [0, 30, 0], G + [0, 30, 0], G, 20)
    wt = m3.Manifold.hull(m3.Manifold.sphere(9, 24).translate(list(c0 + kz * 6 * tv)) + m3.Manifold.sphere(9, 24).translate(list(c1 - kz * 4 * tv)))
    kabel = wt
    for a_, b_ in zip(P[1:-1], P[2:]):
        kabel += m3.Manifold.hull(m3.Manifold.sphere(3.5, 16).translate(list(a_)) + m3.Manifold.sphere(3.5, 16).translate(list(b_)))
    zat = kost(0, 0, 0, 0.01, 0.01, 0.01)
    kb = [np.array(p, float) for p in ((BX1 - 2, 172.5, Z0 + 18), (BX1 + 5, 172.5, Z0 + 14), (221.0, 150.0, GR + 3), (221.0, 80.0, GR + 3),
                                        (221.0, 45.0, GR + 3), (205.0, 32.0, GR + 3), (178.0, 32.0, GR + 3))]
    for a_, b_ in zip(kb[:-1], kb[1:]):
        zat += m3.Manifold.hull(m3.Manifold.sphere(2.5, 12).translate(list(a_)) + m3.Manifold.sphere(2.5, 12).translate(list(b_)))
    for q in P[1:]:
        v = q - np.array(sr); h = v @ nv; r = np.linalg.norm(v - h * nv)
        if r > 33 and h + 3.5 > 47 - r * math.tan(math.radians(7)):
            print('UWAGA kabel w polu widzenia', round(r), round(h))
    Q = np.array(P[1:]); pr = []
    for i in range(1, len(Q) - 1):
        a_, b_, c_ = Q[i - 1], Q[i], Q[i + 1]
        A = np.linalg.norm(b_ - a_); B = np.linalg.norm(c_ - b_); C = np.linalg.norm(c_ - a_)
        pole = np.linalg.norm(np.cross(b_ - a_, c_ - a_)) / 2
        if pole > 1e-6: pr.append(A * B * C / (4 * pole))
    imin = int(np.argmin(pr)); print('najciasniej przy', np.round(Q[imin + 1], 1))
    print(f'kabel: najmniejszy promien giecia ok. {min(pr):.0f} mm, odstaje za masztem {max(q[2] for q in P) - GR - MASZT_GR:.0f} mm')
    # operator (orientacyjnie): plecy 20 mm przed plyta (panel szelek), czubek glowy na GLOWA
    gy = H + (GLOWA - WYS_PLYTY) - 120
    glowa = m3.Manifold.sphere(1.0, 64).scale([80, 120, 100]).translate([W / 2, gy, -20 - 100])
    tulow = kost(W / 2 - 200, -200, -270, W / 2 + 200, H - 15, -20)
    szyja = m3.Manifold.cylinder(110, 55, 55, 48).rotate([-90, 0, 0]).translate([W / 2, H - 25, -20 - 90])
    ob3 = [(*siatka(plyta), (0.78, 0.80, 0.83)), (*siatka(pas), (0.86, 0.72, 0.45)), (*siatka(liv), (0.22, 0.22, 0.25)), (*siatka(rura), (0.7, 0.72, 0.76)), (*siatka(kabel), (0.12, 0.12, 0.12)), (*siatka(zat), (0.15, 0.15, 0.15)),
           (*siatka(pu), (0.55, 0.45, 0.75)), (*siatka(po), (0.66, 0.57, 0.85))]
    hst = os.path.join(TU, 'parkside_holder.stl')
    hx0 = sum(UCHW_X) / 2 - 2.5
    if os.path.exists(hst):
        V, T = czytaj_stl(hst)        # uchwyt: X wsuwanie, Y grubosc (0..20), Z szerokosc -> plyta: x, z, y
        V2 = np.c_[hx0 + V[:, 0], UCHW_Y + V[:, 2], GR + V[:, 1]]
        ob3.append((V2, T, (0.75, 0.5, 0.3)))
    bat = kost(hx0 + 50.5 - BAT[0], UCHW_Y - BAT[1] / 2, GR + 20, hx0 + 50.5, UCHW_Y + BAT[1] / 2, GR + 20 + BAT[2])
    ob3.append((*siatka(bat), (0.2, 0.45, 0.25)))
    czl = [(*siatka(glowa), (0.91, 0.80, 0.69)), (*siatka(szyja), (0.91, 0.80, 0.69)), (*siatka(tulow), (0.55, 0.62, 0.72))]
    for az, n in ((-52, 'nosidlo_3d.png'), (-90, 'nosidlo_bok.png')):
        render(ob3 + (czl if az == -90 else []), os.path.join(TU, n), az=az, el=(16 if az != -90 else 0), px=1400)
    top = max(v[:, 1].max() for v, _, _ in (ob3[2],))
    opt = (sr[1] + nrm[0] * 47, sr[2] + nrm[1] * 47)
    print(f'od ziemi: srodek optyczny {WYS_PLYTY + opt[0] - H:.0f}, gora czujnika {WYS_PLYTY + top - H:.0f} mm; maszt {MASZT_W:g} x {MASZT_GR:g} x {RURA_Y1 - RURA_Y0:.0f} mm, masa {MASZT_W * MASZT_GR * (RURA_Y1 - RURA_Y0) * 2.7e-3:.0f} g')
    print(f'Livox: srodek podstawy {sr[1] - H:.0f} mm nad gorna krawedzia plyty i {sr[2]:.0f} mm za plyta; srodek optyczny {opt[0] - H:.0f} mm nad plyta, {opt[1]:.0f} mm za plyta; najwyzszy punkt {top - H:.0f} mm; rozwiniecie pasa {PAS_DL:.1f}')


if __name__ == '__main__':
    main()
