#!/usr/bin/env python3
"""Test trybu pracy L2 (np. 2D) - czy halas szybkiego silnika znika. Uruchamiac na malinie przy ZATRZYMANYM
rejestratorze (sudo systemctl stop skaner), bo rejestrator poza nagrywaniem usypia L2 co 3 s.

    python3 l2/l2_tryb_test.py 2d        # tryb 2D (bit 1), start obrotu, 60 s pracy - posluchaj
    python3 l2/l2_tryb_test.py 3d        # powrot: 3D + IMU + Ethernet (tryb 0), start obrotu, 30 s
    python3 l2/l2_tryb_test.py spij      # uspienie

Jesli po '2d' nic sie nie zmienia, wylacz i wlacz zasilanie L2 (tryb moze wchodzic dopiero po restarcie),
uruchom '2d' jeszcze raz i posluchaj. NA KONIEC ZAWSZE '3d' (i ewentualnie restart zasilania L2), potem
sudo systemctl start skaner.
"""
import os, socket, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import l2_protokol as P

co = (sys.argv[1] if len(sys.argv) > 1 else '').lower()
ip = sys.argv[2] if len(sys.argv) > 2 else '192.168.2.62'
if co not in ('2d', '3d', 'spij'):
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
tryb = 2 if co == '2d' else 0
ile = 60 if co == '2d' else 30
print(f'wysylam tryb pracy {tryb} ({"2D" if tryb else "3D + IMU"}) i start obrotu do {ip}; {ile} s pracy - SLUCHAJ')
st = P.Strumien(); licz = {}; t0 = time.time(); ost = 0
while time.time() - t0 < ile:
    if time.time() - ost > 5:                              # powtarzane - UDP moze zgubic pakiet
        s.sendto(P.tryb_pracy(tryb), adr); time.sleep(0.05); s.sendto(P.start_obrotu(), adr); ost = time.time()
    try:
        d, _ = s.recvfrom(65535)
    except socket.timeout:
        continue
    for typ, _ in st.feed(d):
        licz[typ] = licz.get(typ, 0) + 1
    if int(time.time() - t0) % 10 == 0 and time.time() - t0 - int(time.time() - t0) < 0.02:
        print(f'  {int(time.time() - t0):2d} s: pakiety wg typu {licz}')
print(f'koniec: pakiety wg typu {licz} (chmura 3D = {P.CHMURA}, IMU = {P.IMU})')
if co == '2d':
    print('Teraz przywroc tryb 3D:  python3 l2/l2_tryb_test.py 3d   a potem  sudo systemctl start skaner')
