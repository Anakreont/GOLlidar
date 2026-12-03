#!/usr/bin/env python3
"""Przywrocenie L2 do stanu fabrycznego przed odeslaniem do sklepu: reset konfiguracji poleceniem producenta
(polecenie uzytkownika 5) i fabryczne adresy sieciowe (L2 192.168.1.62 -> komputer 192.168.1.2).
Bloku parametrow wewnetrznych (kalibracja) nie rusza - nigdy go nie zapisywalismy.

Na malinie, L2 podpiety kablem i zasilony:
    sudo systemctl stop skaner
    sudo python3 ~/skaner/l2/l2_fabryczne.py
Potem odlacz zasilanie L2 i NIE uruchamiaj juz nagrywania (rejestrator przy nagrywaniu sam wlacza IMU w L2).
    sudo systemctl start skaner        # dopiero po odlaczeniu L2

Samo sprawdzenie bez zmian:  sudo python3 ~/skaner/l2/l2_fabryczne.py --sprawdz
"""
import argparse, os, socket, struct, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
import l2_protokol as P

OPIS_BITOW = ((1, 'kat szeroki 192 st.', 'kat standardowy 180 st.'), (2, '2D', '3D'), (4, 'IMU wylaczone', 'IMU wlaczone'),
              (8, 'UART', 'Ethernet'), (16, 'czeka na start', 'start po wlaczeniu zasilania'))


def opis_trybu(t):
    return ', '.join(tak if t & bit else nie for bit, tak, nie in OPIS_BITOW)


class L2:
    def __init__(self, port_host, port_l2, karta):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if karta:
            try:                                           # wysylka tylko kablem, takze na 192.168.1.62 (siec domowa ma te sama podsiec)
                self.s.setsockopt(socket.SOL_SOCKET, getattr(socket, 'SO_BINDTODEVICE', 25), karta.encode())
            except OSError as e:
                print(f'   (nie udalo sie przypiac gniazda do {karta}: {e} - uruchom przez sudo)')
        try:
            self.s.bind(('0.0.0.0', port_host))
        except OSError as e:
            raise SystemExit(f'port {port_host} zajety ({e}) - najpierw: sudo systemctl stop skaner')
        self.s.settimeout(0.2); self.port = port_l2; self.st = {}

    def pytaj(self, ip, cmd, wart=0, czas=2.5, typ_odp=None):
        """Wysyla polecenie uzytkownika i zbiera odpowiedzi z adresu ip: {typ: dane} (bez chmury i IMU)."""
        ramka = P.ramka(P.POLECENIE, struct.pack('<II', cmd, wart)); odp = {}; t0 = time.time(); nast = 0
        while time.time() - t0 < czas:
            if time.time() - t0 >= nast:                   # UDP moze zgubic pakiet - powtarzamy co 0,8 s
                try:
                    self.s.sendto(ramka, (ip, self.port))
                except OSError:
                    pass
                nast += 0.8
            try:
                d, skad = self.s.recvfrom(65535)
            except socket.timeout:
                continue
            if skad[0] != ip:
                continue
            for typ, dane in self.st.setdefault(ip, P.Strumien()).feed(d):
                if typ not in (P.CHMURA, P.IMU, P.SKAN2D, P.CZAS):
                    odp[typ] = bytes(dane)
            if typ_odp in odp or (typ_odp is None and P.ACK in odp):
                break
        return odp

    def wyslij(self, ip, ramka, razy=3):
        for _ in range(razy):
            try:
                self.s.sendto(ramka, (ip, self.port))
            except OSError:
                pass
            time.sleep(0.3)

    def tryb(self, ip):
        d = self.pytaj(ip, 6, typ_odp=P.TRYB).get(P.TRYB)
        return struct.unpack_from('<I', d)[0] if d and len(d) >= 4 else None

    def wersja(self, ip):
        d = self.pytaj(ip, 3, typ_odp=P.WERSJA).get(P.WERSJA)
        if not d or len(d) < 40:
            return None
        return 'sprzet %s, firmware %s' % ('.'.join(map(str, d[0:4])), '.'.join(map(str, d[4:8])))


def siec(karta, host, l2, dodaj):
    """Chwilowy adres fabryczny komputera na kablu (/32) i trasa do fabrycznego adresu L2 tylko kablem."""
    for cmd in ((['ip', 'addr', 'add', host + '/32', 'dev', karta], ['ip', 'route', 'add', l2 + '/32', 'dev', karta]) if dodaj else
                (['ip', 'route', 'del', l2 + '/32', 'dev', karta], ['ip', 'addr', 'del', host + '/32', 'dev', karta])):
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def main():
    ap = argparse.ArgumentParser(description='Przywrocenie ustawien fabrycznych Unitree L2')
    ap.add_argument('--teraz-l2', default='192.168.2.62', help='obecny adres L2')
    ap.add_argument('--fabr-l2', default='192.168.1.62'); ap.add_argument('--fabr-host', default='192.168.1.2')
    ap.add_argument('--fabr-brama', default='192.168.1.1')
    ap.add_argument('--karta', default='eth0', help='karta sieciowa z kablem do L2 ("" = nie ruszaj sieci, do testow)')
    ap.add_argument('--port-l2', type=int, default=P.PORT_L2); ap.add_argument('--port-host', type=int, default=P.PORT_HOST)
    ap.add_argument('--tryb-fabr', type=int, default=4, help='tryb pracy wpisywany tylko wtedy, gdy L2 nie potwierdzi resetu '
                    '(4 = 3D, kat standardowy, IMU wylaczone - taki stan odczytalismy z nowego L2 2.12.2026)')
    ap.add_argument('--sprawdz', action='store_true', help='tylko odczyt: pod ktorym adresem L2 odpowiada i jaki ma tryb')
    ap.add_argument('--czekaj', type=float, default=10, help='ile sekund czekac po restarcie L2')
    a = ap.parse_args()
    if a.karta and os.geteuid() != 0:
        raise SystemExit('Uruchom przez sudo (potrzebne do chwilowego adresu 192.168.1.2 na kablu).')
    l2 = L2(a.port_host, a.port_l2, a.karta)
    if a.karta:
        siec(a.karta, a.fabr_host, a.fabr_l2, True)
    try:
        return praca(a, l2)
    finally:
        if a.karta:
            siec(a.karta, a.fabr_host, a.fabr_l2, False)


def gdzie(a, l2):
    """Pod ktorym adresem L2 odpowiada: (adres, tryb) albo (None, None)."""
    for ip in dict.fromkeys((a.teraz_l2, a.fabr_l2)):
        t = l2.tryb(ip)
        if t is not None:
            return ip, t
    return None, None


def praca(a, l2):
    ip, tryb = gdzie(a, l2)
    if ip is None:
        print(f'L2 nie odpowiada ani pod {a.teraz_l2}, ani pod {a.fabr_l2}. Sprawdz kabel i zasilanie 12 V; '
              'po wlaczeniu zasilania odczekaj 30 s i uruchom ponownie.')
        return 1
    print(f'L2 odpowiada pod {ip}: {l2.wersja(ip) or "wersja - brak odpowiedzi"}')
    print(f'   tryb pracy {tryb}: {opis_trybu(tryb)}')
    if a.sprawdz:
        print('   adres ' + ('FABRYCZNY' if ip == a.fabr_l2 else 'NIE fabryczny (nasz)'))
        return 0

    print('1. Reset konfiguracji (polecenie producenta nr 5)')
    ack = l2.pytaj(ip, 5).get(P.ACK)
    ok = bool(ack and len(ack) >= 16 and struct.unpack_from('<4I', ack)[3] == 1)
    print('   L2 potwierdzil reset' if ok else '   BRAK potwierdzenia resetu')
    if not ok:
        print(f'   wpisuje tryb pracy {a.tryb_fabr} ({opis_trybu(a.tryb_fabr)})')
        l2.wyslij(ip, P.tryb_pracy(a.tryb_fabr))
    l2.wyslij(ip, P.ramka(P.POLECENIE, struct.pack('<II', 1, 0)), razy=1)      # restart L2 - ustawienia wchodza po restarcie
    print(f'   restart L2, czekam {a.czekaj:.0f} s'); time.sleep(a.czekaj)

    ip2, tryb2 = gdzie(a, l2)
    if ip2 is None:
        time.sleep(a.czekaj); ip2, tryb2 = gdzie(a, l2)
    if ip2 is None:
        print('   po restarcie L2 nie odpowiada - odlacz i podlacz zasilanie L2, odczekaj 30 s i uruchom:  --sprawdz')
        return 1
    print(f'   po resecie: adres {ip2}, tryb pracy {tryb2}: {opis_trybu(tryb2)}')

    if ip2 != a.fabr_l2:
        print(f'2. Adres fabryczny: L2 {a.fabr_l2}, dane do {a.fabr_host}')
        l2.wyslij(ip2, P.ustaw_ip(a.fabr_l2, a.fabr_host, brama=a.fabr_brama, port_l2=a.port_l2, port_host=a.port_host))
        l2.wyslij(ip2, P.ramka(P.POLECENIE, struct.pack('<II', 1, 0)), razy=1)
        print(f'   restart L2, czekam {a.czekaj:.0f} s'); time.sleep(a.czekaj)
        ip2, tryb2 = gdzie(a, l2)
        if ip2 is None:
            time.sleep(a.czekaj); ip2, tryb2 = gdzie(a, l2)
    else:
        print('2. Adres jest juz fabryczny - bez zmian')

    print('--- WYNIK')
    if ip2 == a.fabr_l2:
        print(f'L2 odpowiada pod adresem fabrycznym {ip2}, tryb pracy {tryb2}: {opis_trybu(tryb2)}')
        print('Gotowe. Odlacz zasilanie L2 i nie uruchamiaj juz nagrywania z tym egzemplarzem.')
        return 0
    if ip2 is None:
        print('Po zmianie adresu L2 nie odpowiada. Odlacz i podlacz zasilanie L2, odczekaj 30 s i uruchom z --sprawdz.')
    else:
        print(f'L2 nadal pod {ip2} - adres sie nie zmienil. Odlacz i podlacz zasilanie L2 i uruchom skrypt jeszcze raz.')
    return 1


if __name__ == '__main__':
    sys.exit(main())
