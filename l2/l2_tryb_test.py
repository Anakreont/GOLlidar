#!/usr/bin/env python3
"""Test trybu pracy L2 (np. 2D) - czy halas szybkiego silnika znika. Uruchamiac na malinie przy ZATRZYMANYM
rejestratorze (sudo systemctl stop skaner), bo rejestrator poza nagrywaniem usypia L2 co 3 s.

    python3 l2/l2_tryb_test.py 2d        # tryb 2D (bit 1), start obrotu, 60 s pracy - posluchaj
    python3 l2/l2_tryb_test.py 3d        # powrot: 3D + IMU + Ethernet (tryb 0), start obrotu, 30 s
    python3 l2/l2_tryb_test.py spij      # uspienie
    python3 l2/l2_tryb_test.py szeroki   # kat pionowy 192 st. (tryb 1: 3D + IMU + Ethernet, pierscien LED 3 segmenty)
    python3 l2/l2_tryb_test.py standard  # kat pionowy 180 st. (tryb 0, pierscien LED 6 segmentow)
'szeroki' i 'standard' zapisuja tez wybor w l2_tryb.txt obok skan_web.py (rejestrator go nie nadpisze) i na koniec
restartuja L2 poleceniem (ustawienie zostaje w L2 po wylaczeniu zasilania).

Jesli po '2d' nic sie nie zmienia, wylacz i wlacz zasilanie L2 (tryb moze wchodzic dopiero po restarcie),
uruchom '2d' jeszcze raz i posluchaj. NA KONIEC ZAWSZE '3d' (i ewentualnie restart zasilania L2), potem
sudo systemctl start skaner.
"""
import os, socket, struct, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import l2_protokol as P

co = (sys.argv[1] if len(sys.argv) > 1 else '').lower()
ip = sys.argv[2] if len(sys.argv) > 2 else '192.168.2.62'
if co not in ('2d', '3d', 'spij', 'szeroki', 'standard'):
    raise SystemExit(__doc__)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    s.bind(('0.0.0.0', P.PORT_HOST))                       # zeby policzyc, co L2 wysyla
except OSError as e:
    raise SystemExit(f'port {P.PORT_HOST} zajety ({e}) - najpierw: sudo systemctl stop skaner')
s.settimeout(0.2)
adr = (ip, P.PORT_L2)
if co == 'spij':
    for _ in range(3):
        s.sendto(P.uspij(), adr); time.sleep(0.3)
    print('L2 uspiony'); sys.exit()
tryb = {'2d': 2, 'szeroki': 1}.get(co, 0)
ile = 90 if co == '2d' else 45
if co in ('szeroki', 'standard'):
    with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'l2_tryb.txt'), 'w') as f:
        f.write(f'{tryb}\n')
    for _ in range(3):                                     # ustaw tryb, potem restart L2 - tryb wchodzi po restarcie
        s.sendto(P.tryb_pracy(tryb), adr); time.sleep(0.3)
    s.sendto(P.ramka(P.POLECENIE, struct.pack('<II', 1, 0)), adr)
    print(f'tryb {tryb} zapisany, L2 restartuje sie - czekam 8 s'); time.sleep(8)
print(f'wysylam tryb pracy {tryb} ({ {2: "2D", 1: "3D szeroki kat + IMU"}.get(tryb, "3D + IMU") }) i start obrotu do {ip}; {ile} s pracy - SLUCHAJ')
st = P.Strumien(); licz = {}; t0 = time.time(); nast = 10; kat = None
# polecenia TYLKO na poczatku (3 razy w pierwszej sekundzie - UDP moze zgubic pakiet). Pierwsza wersja powtarzala je
# co 5 s i L2 prawdopodobnie za kazdym razem zaczynal rozruch od nowa (3.12.2026: 20 pakietow 2D i koniec).
for _ in range(3):
    s.sendto(P.tryb_pracy(tryb), adr); time.sleep(0.1); s.sendto(P.start_obrotu(), adr); time.sleep(0.2)
ile = 90 if co == '2d' else 45
while time.time() - t0 < ile:
    try:
        d, _ = s.recvfrom(65535)
        for typ, dane in st.feed(d):
            licz[typ] = licz.get(typ, 0) + 1
            if typ == P.CHMURA and len(dane) >= 120:            # kat pionowy: angle_min, angle_increment, point_num
                a0, da = struct.unpack_from('<2f', dane, 84 + 20); n_ = struct.unpack_from('<I', dane, 84 + 32)[0]
                import math
                kat = (math.degrees(a0), math.degrees(a0 + da * max(n_ - 1, 0)), n_)
    except socket.timeout:
        pass
    if time.time() - t0 >= nast:
        print(f'  {nast:2d} s: pakiety wg typu {licz}'); nast += 10
if kat:
    print('zakres kata pionowego jednej linii: %.1f st. (od %.1f do %.1f), punktow w pakiecie %d' % (kat[1] - kat[0], kat[0], kat[1], kat[2]))
print(f'koniec: pakiety wg typu {licz} (chmura 3D = {P.CHMURA}, 103 = chmura 2D, IMU = {P.IMU}, 101 = potwierdzenia)')
if co == '2d':
    print('Teraz przywroc tryb 3D:  python3 l2/l2_tryb_test.py 3d   a potem  sudo systemctl start skaner')
