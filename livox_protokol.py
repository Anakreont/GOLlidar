"""Protokol Livox SDK 2 dla Mid-360S (i Mid-360) - wspolny dla rejestratora na malinie i dekodera na Dellu.

Zrodla: Livox-SDK2 (github.com/Livox-SDK/Livox-SDK2: include/livox_lidar_def.h, sdk_core/comm/define.h,
sdk_protocol.cpp, command_impl.cpp, build_request.cpp) i opis protokolu Mid-360 z Livox Wiki
(livox_eth_protocol_mid360). Typ urzadzenia Mid-360S = 35 (Mid-360 = 9).
Napisane 3.12.2026 przed dostawa czujnika - sprawdzone na symulatorze (livox_symulator.py), nie na prawdziwym Mid-360S.

Porty UDP (czujnik -> komputer):  wyszukiwanie 56000 (rozgloszenie), polecenia 56100 -> 56101,
informacje (push, domyslnie na adres rozgloszeniowy) 56200 -> 56201, chmura 56300 -> 56301, IMU 56400 -> 56401.

Ramka sterujaca (little-endian, 24 B naglowka):
    sof 0xAA | version 0 | length uint16 (cala ramka) | seq uint32 | cmd_id uint16 | cmd_type (0 polecenie, 1 ACK) |
    sender_type (0 komputer, 1 czujnik) | 6 B rezerwy | crc16 (CCITT-FALSE z 18 pierwszych bajtow) |
    crc32 (z danych; 0 gdy brak danych) | dane
Pakiet danych (chmura / IMU, 36 B naglowka):
    version | length uint16 | time_interval uint16 [0,1 us] | dot_num uint16 | udp_cnt uint16 | frame_cnt | data_type |
    time_type | 12 B rezerwy | crc32 | timestamp uint64 [ns] | dane
    data_type: 0 IMU (gyro xyz rad/s, acc xyz w g - float32), 1 kartezjanskie 32-bit [mm] (14 B/pkt),
               2 kartezjanskie 16-bit [cm] (8 B/pkt), 3 sferyczne. Punkt: x, y, z, odbicie uint8, znacznik (tag) uint8.
"""
import struct, zlib

# --------------------------------------------------------------------------- stale
PORT_WYSZUKIWANIE = 56000
PORT_POLECENIA, PORT_PUSH, PORT_CHMURA, PORT_IMU = 56100, 56200, 56300, 56400       # po stronie czujnika
HOST_POLECENIA, HOST_PUSH, HOST_CHMURA, HOST_IMU = 56101, 56201, 56301, 56401      # po stronie maliny

TYP_MID360, TYP_MID360S = 9, 35
NAZWY_TYPOW = {9: 'Mid-360', 35: 'Mid-360S', 41: 'Mid-360L', 7: 'Avia', 40: 'Avia2'}

# polecenia (cmd_id)
WYSZUKAJ, USTAW, ODCZYTAJ, PUSH, RESTART, RESET_FABRYCZNY = 0x0000, 0x0100, 0x0101, 0x0102, 0x0200, 0x0201

# klucze parametrow (ParamKeyName)
K_TYP_DANYCH, K_WZOR, K_IP_CZUJNIKA = 0x0000, 0x0001, 0x0004
K_HOST_PUSH, K_HOST_CHMURA, K_HOST_IMU = 0x0005, 0x0006, 0x0007
K_DETEKCJA, K_TRYB, K_IMU_WL, K_PREDKOSC = 0x0018, 0x001A, 0x001C, 0x0021
K_SN, K_PRODUKT, K_WERSJA, K_LOADER, K_SPRZET, K_MAC = 0x8000, 0x8001, 0x8002, 0x8003, 0x8004, 0x8005
K_STAN, K_TEMP, K_KOD_STANU = 0x8006, 0x8007, 0x800D

# tryby pracy (work_tgt_mode / cur_work_state wg Livox Wiki Mid-360)
TRYB_POMIAR, TRYB_IDLE, TRYB_GOTOWY = 0x01, 0x02, 0x09
NAZWY_STANOW = {1: 'pomiar (sampling)', 2: 'spoczynek (idle)', 4: 'BLAD', 5: 'autotest', 6: 'rozruch silnika',
                8: 'aktualizacja', 9: 'gotowy (ready)'}

DANE_IMU, DANE_MM, DANE_CM, DANE_SFER = 0, 1, 2, 3
ROZMIAR_PUNKTU = {DANE_MM: 14, DANE_CM: 8, DANE_SFER: 10}
G = 9.80665


# --------------------------------------------------------------------------- CRC
def _tablica16():
    t = []
    for i in range(256):
        c = i << 8
        for _ in range(8):
            c = ((c << 1) ^ 0x1021) if c & 0x8000 else (c << 1)
        t.append(c & 0xFFFF)
    return t


_T16 = _tablica16()


def crc16(dane):
    """CRC-16/CCITT-FALSE (poly 0x1021, start 0xFFFF, bez odbicia) - jak FastCRC16::ccitt w Livox-SDK2."""
    c = 0xFFFF
    for b in dane:
        c = ((c << 8) & 0xFFFF) ^ _T16[((c >> 8) ^ b) & 0xFF]
    return c


def crc32(dane):
    return zlib.crc32(dane) & 0xFFFFFFFF


# --------------------------------------------------------------------------- ramki sterujace
_NAGL = struct.Struct('<BBHIHBB6s')      # 18 B bez CRC


def ramka(cmd_id, dane=b'', seq=0, cmd_type=0, nadawca=0):
    """Ramka polecenia (komputer -> czujnik: cmd_type 0, nadawca 0)."""
    n = 24 + len(dane)
    h = _NAGL.pack(0xAA, 0, n, seq & 0xFFFFFFFF, cmd_id, cmd_type, nadawca, b'\0' * 6)
    return h + struct.pack('<HI', crc16(h), crc32(dane) if dane else 0) + dane


def czytaj_ramke(buf):
    """Ramka sterujaca -> dict(cmd_id, typ, nadawca, seq, dane) albo None, gdy to nie ramka albo zle CRC."""
    if len(buf) < 24 or buf[0] != 0xAA or buf[1] != 0:
        return None
    sof, ver, n, seq, cmd, typ, nad, _ = _NAGL.unpack_from(buf, 0)
    if n < 24 or n > len(buf):
        return None
    c16, c32 = struct.unpack_from('<HI', buf, 18)
    dane = bytes(buf[24:n])
    if c16 != crc16(buf[:18]) or c32 != (crc32(dane) if dane else 0):
        return None
    return {'cmd_id': cmd, 'typ': typ, 'nadawca': nad, 'seq': seq, 'dane': dane}


def ip_b(s):
    return bytes(int(x) for x in s.split('.'))


def ip_s(b):
    return '.'.join(str(x) for x in b[:4])


def kv(klucz, wartosc):
    return struct.pack('<HH', klucz, len(wartosc)) + wartosc


def ustaw(*pary):
    """Dane polecenia 0x0100: lista kv(...)."""
    return struct.pack('<HH', len(pary), 0) + b''.join(pary)


def odczytaj(*klucze):
    """Dane polecenia 0x0101: lista kluczy."""
    return struct.pack('<HH', len(klucze), 0) + b''.join(struct.pack('<H', k) for k in klucze)


def kv_host(klucz, ip_hosta, port_hosta, port_czujnika):
    """Adres docelowy danych (0x0005 push, 0x0006 chmura, 0x0007 IMU): IP, port komputera, port czujnika."""
    return kv(klucz, ip_b(ip_hosta) + struct.pack('<HH', port_hosta, port_czujnika))


def kv_ip_czujnika(ip, maska='255.255.255.0', brama='0.0.0.0'):
    return kv(K_IP_CZUJNIKA, ip_b(ip) + ip_b(maska) + ip_b(brama))


def kv_tryb(tryb):
    return kv(K_TRYB, bytes([tryb]))


def kv_bajt(klucz, v):
    return kv(klucz, bytes([v]))


def konfiguracja_hosta(ip_hosta, typ_danych=DANE_CM, push=False):
    """Pelna konfiguracja odbioru jak w Livox-SDK2 (BuildUpdateMid360LidarCfgRequest) + typ danych i IMU wlaczone.
    push=False: informacje push zostaja na adresie rozgloszeniowym (ustawienie fabryczne) - wtedy po restarcie
    maliny czujnik od razu jest widoczny bez wyszukiwania."""
    p = [kv_host(K_HOST_CHMURA, ip_hosta, HOST_CHMURA, PORT_CHMURA),
         kv_host(K_HOST_IMU, ip_hosta, HOST_IMU, PORT_IMU),
         kv_bajt(K_TYP_DANYCH, typ_danych), kv_bajt(K_IMU_WL, 1)]
    if push:
        p.insert(0, kv_host(K_HOST_PUSH, ip_hosta, HOST_PUSH, PORT_PUSH))
    return ustaw(*p)


def restart(opoznienie_ms=100):
    return struct.pack('<H', opoznienie_ms)


def odp_ustaw(dane):
    """ACK 0x0100: (ret_code, klucz_bledu). ret_code 0 = OK."""
    if len(dane) < 3:
        return None, None
    return dane[0], struct.unpack_from('<H', dane, 1)[0]


def odp_wyszukaj(dane):
    """ACK 0x0000: dict(ret, typ, nazwa, sn, ip, port)."""
    if len(dane) < 24:
        return None
    ret, typ = dane[0], dane[1]
    return {'ret': ret, 'typ': typ, 'nazwa': NAZWY_TYPOW.get(typ, f'typ {typ}'),
            'sn': dane[2:18].split(b'\0')[0].decode('ascii', 'replace'), 'ip': ip_s(dane[18:22]),
            'port': struct.unpack_from('<H', dane, 22)[0]}


def lista_kv(dane, od):
    """Lista klucz-wartosc od pozycji 'od' (po key_num): {klucz: bytes}."""
    out = {}
    o = od
    while o + 4 <= len(dane):
        k, dl = struct.unpack_from('<HH', dane, o); o += 4
        out[k] = dane[o:o + dl]; o += dl
    return out


def odp_odczytaj(dane):
    """ACK 0x0101: (ret_code, {klucz: bytes}). Uklad: ret_code u8, key_num u16, lista od bajtu 3."""
    if len(dane) < 3:
        return None, {}
    return dane[0], lista_kv(dane, 3)


def push(dane):
    """Informacje push 0x0102: key_num u16, rezerwa u16, lista od bajtu 4 -> {klucz: bytes}."""
    return lista_kv(dane, 4)


def opis_kv(d):
    """Czytelny slownik z wartosci kluczy (push / odczyt)."""
    o = {}
    if K_SN in d:
        o['sn'] = d[K_SN].split(b'\0')[0].decode('ascii', 'replace')
    if K_PRODUKT in d:
        o['produkt'] = d[K_PRODUKT].split(b'\0')[0].decode('ascii', 'replace')
    for k, n in ((K_WERSJA, 'fw'), (K_LOADER, 'loader'), (K_SPRZET, 'hw')):
        if k in d and len(d[k]) >= 4:
            o[n] = '.'.join(f'{x:02d}' for x in d[k][:4])
    if K_MAC in d and len(d[K_MAC]) >= 6:
        o['mac'] = ':'.join(f'{x:02x}' for x in d[K_MAC][:6])
    if K_IP_CZUJNIKA in d and len(d[K_IP_CZUJNIKA]) >= 12:
        v = d[K_IP_CZUJNIKA]; o['ip'], o['maska'], o['brama'] = ip_s(v[0:4]), ip_s(v[4:8]), ip_s(v[8:12])
    for k, n in ((K_HOST_PUSH, 'host_push'), (K_HOST_CHMURA, 'host_chmura'), (K_HOST_IMU, 'host_imu')):
        if k in d and len(d[k]) >= 8:
            v = d[k]; o[n] = f'{ip_s(v[0:4])}:{struct.unpack_from("<H", v, 4)[0]}'
    for k, n in ((K_TYP_DANYCH, 'typ_danych'), (K_TRYB, 'tryb_docelowy'), (K_STAN, 'stan'), (K_IMU_WL, 'imu'),
                 (K_PREDKOSC, 'predkosc'), (K_DETEKCJA, 'detekcja'), (K_WZOR, 'wzor')):
        if k in d and d[k]:
            o[n] = d[k][0]
    if 'stan' in o:
        o['stan_opis'] = NAZWY_STANOW.get(o['stan'], str(o['stan']))
    if K_TEMP in d and len(d[K_TEMP]) >= 4:
        t = struct.unpack_from('<i', d[K_TEMP])[0]
        o['temp_c'] = t / 100 if abs(t) > 300 else t        # jednostka nieopisana: setne stopnia albo stopnie
    return o


# --------------------------------------------------------------------------- pakiety danych
NAGL_DANYCH = struct.Struct('<BHHHHBBB12sIQ')     # 36 B


def naglowek(d):
    """dict naglowka pakietu chmury/IMU albo None."""
    if len(d) < 36 or d[0] != 0:
        return None
    ver, n, dt, ile, udp, fr, typ, tt, _, c, ts = NAGL_DANYCH.unpack_from(d, 0)
    return {'dl': n, 'odstep_ns': dt * 100, 'ile': ile, 'udp': udp, 'ramka': fr, 'typ': typ, 'typ_czasu': tt,
            'crc': c, 't_ns': ts}


def typ_pakietu(d):
    """'imu', 'chmura', 'ramka' (sterujaca, np. push) albo None."""
    if not d:
        return None
    if d[0] == 0xAA:
        return 'ramka'
    if d[0] == 0 and len(d) >= 36:
        return 'imu' if d[10] == DANE_IMU else 'chmura'
    return None


def imu(d):
    """Pakiet IMU -> (czas_ns czujnika, zyroskop rad/s (x, y, z), przyspieszenie m/s2 (x, y, z))."""
    h = naglowek(d)
    gx, gy, gz, ax, ay, az = struct.unpack_from('<6f', d, 36)
    return h['t_ns'], (gx, gy, gz), (ax * G, ay * G, az * G)


_DT_MM = None
_DT_CM = None


def chmura(d, np):
    """Pakiet chmury -> dict: t_ns (czas pierwszego punktu), x, y, z [m], i (odbicie), tag, dt [s od pierwszego
    punktu pakietu]. Punkty bez odbicia (0, 0, 0) usuniete."""
    global _DT_MM, _DT_CM
    h = naglowek(d)
    typ, n = h['typ'], h['ile']
    if typ == DANE_MM:
        if _DT_MM is None:
            _DT_MM = np.dtype([('x', '<i4'), ('y', '<i4'), ('z', '<i4'), ('r', 'u1'), ('tag', 'u1')])
        a = np.frombuffer(d, _DT_MM, count=min(n, (len(d) - 36) // 14), offset=36); skala = 0.001
    elif typ == DANE_CM:
        if _DT_CM is None:
            _DT_CM = np.dtype([('x', '<i2'), ('y', '<i2'), ('z', '<i2'), ('r', 'u1'), ('tag', 'u1')])
        a = np.frombuffer(d, _DT_CM, count=min(n, (len(d) - 36) // 8), offset=36); skala = 0.01
    else:
        raise ValueError(f'nieobslugiwany typ danych chmury {typ} (ustaw 1 albo 2)')
    m = len(a)
    # jak livox_ros_driver2: odstep miedzy punktami = time_interval / dot_num
    dt = np.arange(m) * (h['odstep_ns'] / max(1, n)) * 1e-9
    ok = (a['x'] != 0) | (a['y'] != 0) | (a['z'] != 0)
    return {'t_ns': h['t_ns'], 'x': a['x'][ok] * skala, 'y': a['y'][ok] * skala, 'z': a['z'][ok] * skala,
            'i': a['r'][ok].astype(float), 'tag': a['tag'][ok], 'dt': dt[ok], 'ramka': h['ramka']}


def pakiet_chmury(t_ns, pkt, typ=DANE_CM, odstep_ns=None, udp=0, ramka_nr=0):
    """Do symulatora/testow: pakiet chmury z listy (x, y, z [m], odbicie, tag)."""
    n = len(pkt)
    if typ == DANE_MM:
        dane = b''.join(struct.pack('<iiiBB', int(round(x * 1000)), int(round(y * 1000)), int(round(z * 1000)), r, t)
                        for x, y, z, r, t in pkt)
    else:
        dane = b''.join(struct.pack('<hhhBB', int(round(x * 100)), int(round(y * 100)), int(round(z * 100)), r, t)
                        for x, y, z, r, t in pkt)
    if odstep_ns is None:
        odstep_ns = n * 5000                     # 200 tys. pkt/s
    h = NAGL_DANYCH.pack(0, 36 + len(dane), min(65535, odstep_ns // 100), n, udp & 0xFFFF, ramka_nr & 0xFF, typ, 0,
                         b'\0' * 12, crc32(dane), t_ns)
    return h + dane


def pakiet_imu(t_ns, zyro, acc_g):
    dane = struct.pack('<6f', *zyro, *acc_g)
    return NAGL_DANYCH.pack(0, 36 + 24, 0, 1, 0, 0, DANE_IMU, 0, b'\0' * 12, crc32(dane), t_ns) + dane


def tag_dobry(tag, prog=1):
    """Znacznik pewnosci (bity 0-1 szum ciagniecia miedzy obiektami, 2-3 czastki w powietrzu, 4-5 inne):
    punkt dobry, gdy kazda grupa ma poziom < prog+1 (prog 0 = tylko pewne punkty, 1 = pewne + srednie)."""
    return ((tag & 3) <= prog) & (((tag >> 2) & 3) <= prog) & (((tag >> 4) & 3) <= prog)
