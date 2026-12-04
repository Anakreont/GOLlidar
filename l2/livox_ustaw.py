#!/usr/bin/env python3
"""Livox Mid-360S na malinie: wyszukanie, informacje, zmiana adresu IP i ustawienia - bez Livox Viewer 2.

Fabrycznie czujnik ma 192.168.1.1XX (XX = dwie ostatnie cyfry numeru seryjnego), co koliduje z siecia domowa.
Docelowo, jak przy L2: czujnik 192.168.2.1XX -> malina 192.168.2.2 na kablu (eth0, profil nmcli "l2").

Malina z czujnikiem na kablu (rejestrator zatrzymany: sudo systemctl stop skaner):
    sudo python3 ~/skaner/l2/livox_ustaw.py                   # wyszukanie + informacje (SN, FW, IP, stan, temperatura)
    sudo python3 ~/skaner/l2/livox_ustaw.py --ip auto         # zmiana adresu na 192.168.2.1XX i restart czujnika
    sudo python3 ~/skaner/l2/livox_ustaw.py --ip 192.168.2.150
    sudo python3 ~/skaner/l2/livox_ustaw.py --predkosc wolna  # wolniejszy silnik (klucz 0x0021, tylko 360S) - test halasu
    sudo python3 ~/skaner/l2/livox_ustaw.py --tryb idle       # spoczynek (cisza, najmniejszy pobor) / pomiar / gotowy
Root jest potrzebny do wysylki przez kabel (SO_BINDTODEVICE) i do chwilowego adresu 192.168.1.50/32 na eth0,
gdy czujnik jest jeszcze pod adresem fabrycznym (malina na kablu ma 192.168.2.2). Wszystko sprzatane na koniec.
Jesli cos nie zadziala: Livox Viewer 2 na laptopie (komputer 192.168.1.50), ustawic IP czujnika 192.168.2.1XX,
maska 255.255.255.0, brama 192.168.2.2. Rejestrator sam ustawia, dokad czujnik ma wysylac chmure i IMU.

Napisane 3.12.2026 przed dostawa: sprawdzone na symulatorze (livox_symulator.py), nie na prawdziwym czujniku.
"""
import argparse, ipaddress, os, socket, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import livox_protokol as L

ETH = 'eth0'


def gniazdo(port, kabel=True):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
    if kabel and ETH:
        try:
            s.setsockopt(socket.SOL_SOCKET, getattr(socket, 'SO_BINDTODEVICE', 25), ETH.encode())
        except OSError:
            pass                                       # bez roota: wysylka wg tablicy tras
    s.bind(('0.0.0.0', port))
    s.settimeout(0.2)
    return s


def szukaj(czas=3.0, rozgl='255.255.255.255'):
    """Wyszukiwanie (0x0000 na 56000) + nasluch informacji push (56201). -> {ip: dict}"""
    znal = {}
    sw = gniazdo(L.PORT_WYSZUKIWANIE)
    sp = gniazdo(L.HOST_PUSH)
    try:
        t0, ost = time.time(), 0
        while time.time() - t0 < czas:
            if time.time() - ost > 1:
                for a in {rozgl, '255.255.255.255'}:
                    try:
                        sw.sendto(L.ramka(L.WYSZUKAJ, seq=int(time.time()) & 0xFFFF), (a, L.PORT_WYSZUKIWANIE))
                    except OSError:
                        pass
                ost = time.time()
            for s in (sw, sp):
                try:
                    d, (ip, port) = s.recvfrom(4096)
                except socket.timeout:
                    continue
                r = L.czytaj_ramke(d)
                if not r or r['nadawca'] != 1:
                    continue
                if r['cmd_id'] == L.WYSZUKAJ:
                    w = L.odp_wyszukaj(r['dane'])
                    if w and w['ret'] == 0:
                        znal.setdefault(w['ip'], {}).update(w, zrodlo=ip)
                elif r['cmd_id'] == L.PUSH:
                    znal.setdefault(ip, {'ip': ip}).update(L.opis_kv(L.push(r['dane'])))
    finally:
        sw.close(); sp.close()
    return znal


def polecenie(ip, cmd_id, dane=b'', czekaj=2.0, proby=3):
    """Polecenie na port 56100 czujnika, odpowiedz (ACK) na 56101. -> dane ACK albo None."""
    s = gniazdo(L.HOST_POLECENIA)
    try:
        for p in range(proby):
            seq = (int(time.time() * 1000) + p) & 0xFFFF
            s.sendto(L.ramka(cmd_id, dane, seq=seq), (ip, L.PORT_POLECENIA))
            t0 = time.time()
            while time.time() - t0 < czekaj:
                try:
                    d, (ip_n, _) = s.recvfrom(4096)
                except socket.timeout:
                    continue
                r = L.czytaj_ramke(d)
                if r and r['cmd_id'] == cmd_id and r['typ'] == 1 and ip_n == ip:
                    return r['dane']
        return None
    finally:
        s.close()


def informacje(ip):
    ack = polecenie(ip, L.ODCZYTAJ, L.odczytaj(L.K_SN, L.K_PRODUKT, L.K_WERSJA, L.K_SPRZET, L.K_MAC, L.K_IP_CZUJNIKA,
                                              L.K_HOST_PUSH, L.K_HOST_CHMURA, L.K_HOST_IMU, L.K_TYP_DANYCH, L.K_TRYB,
                                              L.K_STAN, L.K_TEMP, L.K_IMU_WL, L.K_PREDKOSC, L.K_DETEKCJA))
    if ack is None:
        return None
    ret, d = L.odp_odczytaj(ack)
    o = L.opis_kv(d); o['ret'] = ret
    return o


def ustaw(ip, *pary):
    ack = polecenie(ip, L.USTAW, L.ustaw(*pary))
    if ack is None:
        return 'brak odpowiedzi'
    ret, klucz = L.odp_ustaw(ack)
    return 'OK' if ret == 0 else f'odrzucone (kod {ret}, klucz 0x{klucz:04x})'


def sh(*a):
    try:
        return subprocess.run(a, capture_output=True, text=True)
    except FileNotFoundError:
        return subprocess.CompletedProcess(a, 127, '', 'brak programu ' + a[0])


def adres_kabla():
    r = sh('ip', '-4', '-o', 'addr', 'show', 'dev', ETH)
    for l in r.stdout.split('\n'):
        p = l.split()
        if 'inet' in p:
            return p[p.index('inet') + 1]          # np. 192.168.2.2/24
    return None


class Dojscie:
    """Gdy czujnik jest poza podsiecia kabla (fabryczne 192.168.1.1XX): chwilowo 192.168.1.50/32 na eth0 i trasa /32
    do czujnika - nawet gdy Wi-Fi maliny jest w domowej 192.168.1.x. Po wszystkim sprzatane."""
    def __init__(self, ip):
        self.ip, self.dodane = ip, []

    def __enter__(self):
        kab = adres_kabla()
        if kab and ipaddress.ip_address(self.ip) in ipaddress.ip_interface(kab).network:
            return self
        if os.geteuid() != 0:
            sys.exit('Czujnik jest poza podsiecia kabla - uruchom przez sudo.')
        siec = ipaddress.ip_interface(self.ip + '/24').network
        tymcz = str(siec.network_address + 50)
        if tymcz == self.ip:
            tymcz = str(siec.network_address + 51)
        if sh('ip', 'addr', 'add', tymcz + '/32', 'dev', ETH).returncode == 0:
            self.dodane.append(('addr', tymcz + '/32'))
        if sh('ip', 'route', 'add', self.ip + '/32', 'dev', ETH, 'src', tymcz).returncode == 0:
            self.dodane.append(('route', self.ip + '/32'))
        if self.dodane:
            print(f'(chwilowo {tymcz} na {ETH} i trasa do {self.ip})')
        return self

    def __exit__(self, *a):
        for typ, x in reversed(self.dodane):
            sh('ip', typ, 'del', x, 'dev', ETH)


def pokaz(o):
    for k in ('nazwa', 'produkt', 'sn', 'fw', 'hw', 'mac', 'ip', 'maska', 'brama', 'host_push', 'host_chmura', 'host_imu',
              'typ_danych', 'imu', 'predkosc', 'detekcja', 'tryb_docelowy', 'stan_opis', 'temp_c'):
        if k in o:
            print(f'   {k:14s} {o[k]}')


def main():
    global ETH
    ap = argparse.ArgumentParser(description='Livox Mid-360S: wyszukanie, IP, ustawienia')
    ap.add_argument('--eth', default='eth0')
    ap.add_argument('--czujnik', help='adres czujnika (domyslnie: pierwszy znaleziony)')
    ap.add_argument('--ip', help='nowy adres czujnika: auto = 192.168.2.1XX (XX jak w obecnym adresie) albo konkretny')
    ap.add_argument('--host', default='192.168.2.2', help='adres maliny na kablu (brama czujnika i cel danych)')
    ap.add_argument('--predkosc', choices=('normalna', 'wolna'), help='silnik: wolna = tryb niskiej predkosci 360S')
    ap.add_argument('--tryb', choices=('pomiar', 'idle', 'gotowy'))
    ap.add_argument('--dane', choices=('cm', 'mm'), help='format chmury: cm (16 bit, 8 B/pkt) albo mm (32 bit, 14 B/pkt)')
    ap.add_argument('--cel', action='store_true',
                    help='cel danych: chmura i IMU na adres maliny (--host), informacje push rozgloszeniowo (jak fabrycznie)')
    ap.add_argument('--detekcja', choices=('normalna', 'czula'), help='czula: lepiej ciemne powierzchnie, wiecej szumu')
    a = ap.parse_args()
    ETH = a.eth

    print('Szukam czujnika Livox (3 s)...')
    znal = szukaj()
    if not znal and not a.czujnik:
        sys.exit('Nie znaleziono. Sprawdz zasilanie (12 V, czerwony +), kabel do eth0, poczekaj 20 s po wlaczeniu.\n'
                 'Rejestrator nie moze jednoczesnie nasluchiwac: sudo systemctl stop skaner')
    for ip, w in znal.items():
        print(f'- {w.get("nazwa", "Livox")} {ip} SN {w.get("sn", "?")}')
    ip = a.czujnik or next(iter(znal))
    with Dojscie(ip):
        o = informacje(ip)
        if o is None:
            print(f'{ip}: brak odpowiedzi na odczyt parametrow (0x0101)'); o = {}
        else:
            o.update({k: v for k, v in znal.get(ip, {}).items() if k in ('nazwa',)})
            print(f'Czujnik {ip}:'); pokaz(o)
        zmiany = []
        if a.predkosc:
            zmiany.append(L.kv_bajt(L.K_PREDKOSC, 1 if a.predkosc == 'wolna' else 0))
        if a.tryb:
            zmiany.append(L.kv_tryb({'pomiar': L.TRYB_POMIAR, 'idle': L.TRYB_IDLE, 'gotowy': L.TRYB_GOTOWY}[a.tryb]))
        if a.dane:
            zmiany.append(L.kv_bajt(L.K_TYP_DANYCH, L.DANE_CM if a.dane == 'cm' else L.DANE_MM))
        if a.detekcja:
            zmiany.append(L.kv_bajt(L.K_DETEKCJA, 1 if a.detekcja == 'czula' else 0))
        if a.cel:
            zmiany += [L.kv_host(L.K_HOST_PUSH, '255.255.255.255', L.HOST_PUSH, L.PORT_PUSH),
                       L.kv_host(L.K_HOST_CHMURA, a.host, L.HOST_CHMURA, L.PORT_CHMURA),
                       L.kv_host(L.K_HOST_IMU, a.host, L.HOST_IMU, L.PORT_IMU)]
        for z in zmiany:
            print(f'Ustawiam klucz 0x{int.from_bytes(z[:2], "little"):04x}: {ustaw(ip, z)}')
        if not a.ip:
            return
        if a.ip == 'auto':
            nowy = '192.168.2.' + ip.split('.')[-1]
        else:
            nowy = a.ip
        ipaddress.ip_address(nowy)
        if nowy == ip:
            print(f'Czujnik juz ma adres {nowy}.'); return
        print(f'Zmieniam adres {ip} -> {nowy} (maska 255.255.255.0, brama {a.host})')
        w = ustaw(ip, L.kv_ip_czujnika(nowy, '255.255.255.0', a.host),
                  L.kv_host(L.K_HOST_CHMURA, a.host, L.HOST_CHMURA, L.PORT_CHMURA),
                  L.kv_host(L.K_HOST_IMU, a.host, L.HOST_IMU, L.PORT_IMU))
        print('  ', w)
        if w != 'OK':
            sys.exit('Adres nie zmieniony - uzyj Livox Viewer 2 (opis w naglowku pliku).')
        print('Restart czujnika (0x0200)...', 'OK' if polecenie(ip, L.RESTART, L.restart(100)) is not None else 'brak potwierdzenia')
    print('Czekam do 40 s na czujnik pod nowym adresem...')
    t0 = time.time()
    while time.time() - t0 < 40:
        z = szukaj(3.0)
        if nowy in z:
            print(f'Jest: {nowy}')
            with Dojscie(nowy):
                o = informacje(nowy)
                if o:
                    pokaz(o)
            print('Gotowe. Uruchom rejestrator: sudo systemctl start skaner')
            return
    print(f'Nie widze czujnika pod {nowy}. Wylacz i wlacz zasilanie czujnika i sprawdz: sudo python3 {sys.argv[0]}')


if __name__ == '__main__':
    main()
