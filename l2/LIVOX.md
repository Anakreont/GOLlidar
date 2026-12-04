# Livox Mid-360S w GOLlidar (przygotowane 3.12.2026, przed dostawą)

Livox zastępuje Unitree L2. Rejestrator na malinie, liczenie map na Dellu i przeglądarka obsługują oba czujniki.
Sesja z Livoxa ma plik `livox.bin` zamiast `l2.bin`; dalej wszystko idzie tą samą drogą (SLAM → pętle → rzut → DXF / 3D / TERMOCAD).

**Stan:** kod sprawdzony na symulatorze (`l2/livox_symulator.py`), nie na prawdziwym czujniku. Protokół wg Livox-SDK2
(github.com/Livox-SDK/Livox-SDK2, typ urządzenia Mid-360S = 35) i opisu protokołu Mid-360 z Livox Wiki.

## Pliki

| Plik | Gdzie | Co robi |
|---|---|---|
| `livox_protokol.py` | malina + Dell | ramki sterujące (CRC16/CRC32), klucze parametrów, pakiety chmury i IMU |
| `skan_web.py` (wątek `watek_livox`) | malina | odbiór UDP → `livox.bin`, podgląd, POMIAR, spoczynek (idle) poza nagrywaniem |
| `l2/livox_ustaw.py` | malina | wyszukanie, informacje (SN, FW, temp.), zmiana IP, prędkość silnika, tryb |
| `l2/livox_bag.py` | Dell | `livox.bin` → rosbag (`/livox/cloud` 10 Hz, `/livox/imu` w m/s²), odsiew wg znaczników |
| `l2/fast_lio_livox.launch`, `l2/point_lio_livox.launch` | Dell | ustawienia SLAM dla Mid-360S |
| `l2/l2_mapa.sh` | Dell | sam wybiera Livox, gdy w sesji jest `livox.bin` |
| `l2/livox_symulator.py` | test | udaje czujnik (sieć) albo robi nagranie testowe (sztuczny dom 10 × 8 m) |

## Pierwsze uruchomienie (dzień dostawy — 14 dni na zwrot)

1. **Hałas:** sam czujnik na 12 V (czerwony +, czarny −; 9–27 V, rozruch 18 W przez ok. 8 s, nie PoE), kilka minut przy uchu.
   Potem test trybu wolnego silnika (krok 3, `--predkosc wolna`) i spoczynku (`--tryb idle`).
2. **Sieć na malinie** (raz): czujnik do gniazda eth0. Malina ma tam 192.168.2.2 (profil `l2` z nmcli jak dla L2).
   ```
   sudo systemctl stop skaner
   sudo python3 ~/skaner/l2/livox_ustaw.py              # znajduje czujnik, pokazuje SN, FW, IP, stan, temperaturę
   sudo python3 ~/skaner/l2/livox_ustaw.py --ip auto    # 192.168.1.1XX -> 192.168.2.1XX, restart czujnika
   ```
   Program sam dodaje chwilowo 192.168.1.50/32 na eth0, żeby dogadać się z adresem fabrycznym, i sprząta po sobie.
   Gdyby nie zadziałało: Livox Viewer 2 na laptopie (laptop 192.168.1.50), IP czujnika 192.168.2.1XX, maska
   255.255.255.0, brama 192.168.2.2.
3. **Ustawienia do prób** (każde osobno, po nich znów `sudo python3 ~/skaner/l2/livox_ustaw.py` pokazuje stan):
   ```
   sudo python3 ~/skaner/l2/livox_ustaw.py --predkosc wolna    # klucz 0x0021 = 1 "low-speed (360S)" - czy ciszej?
   sudo python3 ~/skaner/l2/livox_ustaw.py --tryb idle         # spoczynek: wszystko poza łącznością wyłączone
   sudo python3 ~/skaner/l2/livox_ustaw.py --detekcja czula    # ciemne powierzchnie, więcej szumu
   ```
   Wpływ trybu wolnego na wzór skanowania i dokładność nieznany — porównać nagrania.
4. **Firmware:** po SSH: skopiować `LIVOX_MID360S_FW_35.01.0113.bin` do `~/` i `bash ~/skaner/l2/livox_fw.sh` (Livox-SDK2 multi_lidars_upgrade, w tle, log `~/livox_fw.log`). Albo odczytana wersja (`fw`) starsza niż 35.01.01.13 → aktualizacja przez Livox Viewer 2 (plik jest w projekcie),
   przy stabilnym zasilaniu. Inaczej nie ruszać.
5. **Bufor UDP** (jeśli nie było przy L2): `sudo cp ~/skaner/l2/99-gollidar-udp.conf /etc/sysctl.d/ && sudo sysctl --system`.
6. `sudo systemctl start skaner` → strona w telefonie: kafelek „Livox Mid-360S (3D)” z liczbą pakietów (ok. 2080/s) i IMU (200/s),
   pod spodem stan, temperatura, SN. Poza nagrywaniem: „uśpiony (cicho)” = tryb idle.

## Rejestrator (`skan_web.py`)

- Opcje: `--livox auto|tak|nie` (domyślnie auto — nagrywa, gdy czujnik jest podłączony w chwili START), `--livox-ip auto`,
  `--livox-dane cm|mm`, `--livox-predkosc bez_zmian|normalna|wolna`. Wątek L2 dalej działa obok (nie przeszkadzają sobie).
- Czujnik znajdowany z informacji push (fabrycznie rozgłaszane co ok. 1 s) albo wyszukiwaniem na 192.168.2.255.
  Po znalezieniu malina ustawia: chmura → 192.168.2.2:56301, IMU → :56401, format danych, IMU włączone.
- **Format danych:** domyślnie `cm` (16 bit, 8 B na punkt, ok. 1,5 MB/s = ok. 5,5 GB na godzinę nagrania).
  `mm` (32 bit) to ok. 2,9 MB/s = ok. 10 GB/h. Szum kwantyzacji 1 cm to ok. 0,3 cm — mniej niż szum czujnika (2 cm),
  więc na początek `cm`. **Uwaga:** L2 dawał ok. 0,9 GB/h — karta SD i wysyłka na Della muszą to udźwignąć.
- Spoczynek: poza nagrywaniem / POMIAREM / podglądem tryb idle (0x02), przy START tryb pomiaru (0x01). Komunikat
  „Livox się uruchamia – stój chwilę w miejscu”, dopóki nie przyjdzie chmura.
- Test na symulatorze (2083 pak./s + IMU): bez zgubionych pakietów, ok. 7 % rdzenia na szybkim komputerze — na Pi 3B+
  szacunkowo kilkadziesiąt % jednego rdzenia. Do sprawdzenia w dniu dostawy (`u2_zgub` na stronie = zgubione pakiety).

## Dell

- `~/bin/l2_mapa <sesja>` i przycisk „Policz mapę” w przeglądarce — bez zmian. `l2_mapa.sh` wybiera Livoxa, gdy
  `livox.bin` jest większy niż `l2.bin`; w logu: `== czujnik: livox, program: pointlio (point_lio_livox.launch)`.
- `L2_SLAM=fastlio` — FAST-LIO2 zamiast Point-LIO (oba z gotowymi ustawieniami dla Mid-360S).
- `LIVOX_TAG=0|1|2` — odsiew punktów wg znaczników pewności: 1 (domyślnie) odrzuca punkty o niskiej pewności,
  0 zostawia tylko pewne, 2 bez odsiewu.
- Położenie IMU w układzie chmury (instrukcja): 11,0 / 23,29 / −44,12 mm → `extrinsic_T = [-0.011, -0.02329, 0.04412]`
  (jak `config/mid360.yaml` w FAST-LIO). To samo idzie do gęstej chmury (`L2_EXT_T`).
- Nagranie testowe bez czujnika:
  ```
  python3 ~/GOLlidar/l2/livox_symulator.py offline ~/skany-lidar/Symulacja_Livox/20261203_120000_Symulacja_Livox --czas 90
  ~/bin/l2_mapa ~/skany-lidar/Symulacja_Livox/20261203_120000_Symulacja_Livox
  ```
  Wzorzec: ściany x 0/5/10 m, y 0/4/8 m, sufit 2,70 m, drzwi 0,90 m, okno 1,50 × 1,20 m (parapet 0,90) w ścianie y = 8.

## Test na symulatorze (3.12.2026, ten sam ROS 1 + Point-LIO + FAST-LIO2 co na Dellu, w chmurze Claude)

Nagranie `livox_symulator.py offline --czas 70` (trasa 21 m przez 3 pokoje, 13,5 mln punktów) → `l2_mapa`:

| | Point-LIO | FAST-LIO2 |
|---|---|---|
| odległość chmury (z pętlami) od geometrii wzorcowej: mediana / p90 | 0,43 / 1,48 cm | 0,42 / 1,48 cm |
| punkty bliżej niż 3 cm od wzorca | 98,1 % | 98,5 % |
| wysokość w świetle (wzorzec 2,70 m) | 2,700 m | 2,70 m |
| grubość ścian, mediana (kontrola) | 0,69 cm | 0,82 cm |

Rzut: 3 pomieszczenia, 1 okno, 3 drzwi. Symulator nie ma błędów prawdziwego czujnika (kalibracja, odbicia, szyby),
więc to sprawdza drogę danych i ustawienia, a nie dokładność Mid-360S. Rejestrator z symulatorem: 2083 pak./s + IMU 200/s
bez zgubionych pakietów; spoczynek/pomiar przełączany przy START/STOP.

## Do zrobienia na prawdziwym czujniku

- Czy Mid-360S przyjmuje ustawienia (ACK 0x0100 = 0) i czy nazwy stanów się zgadzają (1 pomiar, 2 idle, 9 gotowy).
- Czas punktów w pakiecie (`time_interval / dot_num`) — sprawdzić rozmycie ścian przy szybkim obrocie.
- Odsiew znaczników: ile punktów odpada na ościeżach i ramach okien (LIVOX_TAG 0/1/2).
- Uchwyt z blachy (`obudowa/uchwyt_livox_blacha.py`) i pochylenie 35° — pole widzenia −7°…+52°.
