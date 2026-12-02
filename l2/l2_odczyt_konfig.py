#!/usr/bin/env python3
"""ODCZYT (bez zmian) wersji i konfiguracji L2: polecenia uzytkownika 3 (wersja) i 6 (odczyt konfiguracji) z
unitree_lidar_protocol.h. Niczego nie zapisuje w L2. Uruchamiac na malinie przy zatrzymanym rejestratorze:

    sudo systemctl stop skaner
    python3 l2/l2_odczyt_konfig.py [ip_L2]
    sudo systemctl start skaner

Wypisuje wszystkie odpowiedzi inne niz chmura/IMU (typ, dlugosc, zawartosc szesnastkowo) - szukamy, czy
konfiguracja zawiera cokolwiek o predkosci silnikow."""
import os, socket, struct, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import l2_protokol as P

ip = sys.argv[1] if len(sys.argv) > 1 else '192.168.2.62'
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(('0.0.0.0', P.PORT_HOST))
except OSError as e:
    raise SystemExit(f'port {P.PORT_HOST} zajety ({e}) - najpierw: sudo systemctl stop skaner')
s.settimeout(0.2)
adr = (ip, P.PORT_L2); st = P.Strumien(); licz = {}; widziane = set()
for cmd, opis in ((3, 'wersja'), (6, 'odczyt konfiguracji')):
    print(f'--- polecenie {cmd} ({opis})')
    s.sendto(P.ramka(P.POLECENIE, struct.pack('<II', cmd, 0)), adr)
    t0 = time.time()
    while time.time() - t0 < 3:
        try:
            d, _ = s.recvfrom(65535)
        except socket.timeout:
            continue
        for typ, dane in st.feed(d):
            licz[typ] = licz.get(typ, 0) + 1
            if typ in (P.CHMURA, P.IMU, P.SKAN2D):
                if typ == P.CHMURA and 'stan' not in widziane and len(dane) >= 52:
                    widziane.add('stan'); v = struct.unpack_from('<2I7f', dane, 16)
                    print(f'   stan z pakietu chmury: lustro okres {v[0]} (-> {1e6 / max(v[0], 1):.1f} Hz), glowica okres {v[1]} '
                          f'(-> {1e6 / max(v[1], 1):.2f} obr/s), T APD {v[5]:.1f}, T IMU {v[8]:.1f}')
                continue
            klucz = (typ, bytes(dane))
            if klucz in widziane:
                continue
            widziane.add(klucz)
            print(f'   typ {typ}, {len(dane)} B: {bytes(dane).hex(" ")}')
            if typ == P.ACK and len(dane) >= 16:
                print('      ACK: typ pakietu %d, polecenie %d, wartosc %d, status %d (1 = OK)' % struct.unpack_from('<4I', dane))
            if typ == P.WERSJA and len(dane) >= 40:
                hw, sw = dane[0:4], dane[4:8]
                print(f'      sprzet {".".join(map(str, hw))}, firmware {".".join(map(str, sw))}, nazwa {bytes(dane[8:32]).rstrip(bytes(1)).decode("ascii", "replace")}, '
                      f'data {bytes(dane[32:40]).rstrip(bytes(1)).decode("ascii", "replace")}')
            if typ == P.TRYB and len(dane) >= 4:
                print('      tryb pracy: %d' % struct.unpack_from('<I', dane))
# Blok parametrow wewnetrznych (172 B, LidarParamData): biblioteka SDK ma ukryte sendRequestOfLidarParam() - wysyla
# pakiet typu 2000 z poleceniem 3 (CMD_PARAM_GET), L2 odpowiada pakietem typu 2001. TYLKO ODCZYT, nic nie zapisujemy.
print('--- parametry wewnetrzne (typ 2000, polecenie 3 = odczyt)')
s.sendto(P.ramka(2000, struct.pack('<II', 3, 0)), adr)
t0 = time.time(); blok = None
while time.time() - t0 < 4:
    try:
        d, _ = s.recvfrom(65535)
    except socket.timeout:
        continue
    for typ, dane in st.feed(d):
        licz[typ] = licz.get(typ, 0) + 1
        if typ in (P.CHMURA, P.IMU, P.SKAN2D):
            continue
        klucz = (typ, bytes(dane))
        if klucz in widziane:
            continue
        widziane.add(klucz)
        print(f'   typ {typ}, {len(dane)} B: {bytes(dane).hex(" ")}')
        if typ == P.ACK and len(dane) >= 16:
            print('      ACK: typ pakietu %d, polecenie %d, wartosc %d, status %d (1 = OK)' % struct.unpack_from('<4I', dane))
        if typ == 2001:
            blok = bytes(dane)
if blok:
    n = len(blok) // 4
    u = struct.unpack_from(f'<{n}I', blok); f = struct.unpack_from(f'<{n}f', blok)
    print(f'   blok parametrow {len(blok)} B - pola po 4 bajty (nr: liczba calkowita | zmiennoprzecinkowa):')
    for i in range(n):
        print(f'      {i:2d} (+{4 * i:3d}): {u[i]:>12d} | {f[i]:.6g}')
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'l2_parametry_%s.bin' % time.strftime('%Y%m%d_%H%M%S')), 'wb') as fh:
        fh.write(blok)
    print('   kopia bloku zapisana obok skan_web.py (l2_parametry_*.bin) - zachowaj ja')
else:
    print('   brak odpowiedzi typu 2001')
print('pakiety wg typu:', licz)
