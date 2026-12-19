# Test nadproża (odrzucony) i klatki kamery zależne od ruchu (7.12.2026, 23:19–23:55)

Notatka w repo, bo projekt Claude „LIDAR” był pełny (DXF domu 6 MB) i nie przyjął zapisu.
Zgoda na repo GOLlidar i SQ9GOL: potrzebne „tak” Piotra w rozmowie (instrukcja projektu nie wystarcza).

## Nadproże w pomieszczeniach – nie poprawia, WYŁĄCZONE
`mapowanie` b2a3325 + dbb6172: `L2_POM_NADPROZE=1` (klasy domknięć: sciana / drzwi / otwarte / ?), `L2_POM_NADPROZE_DZIEL=1`.
Ocena skryptem `l2/l2_pom_ocena.py` (rzut do osobnego katalogu + IoU do ręcznych poprawek):
- test 1: IoU 0,736 → 0,54 (salon + kuchnia zlane w 51,4 m²),
- test 3 parter: 0,941 → 0,932; poddasze 10 → 11 pomieszczeń,
- test 7: bez zmian (0,688).
Piotr liczy otwarte przejścia jako osobne pokoje, więc „bez nadproża = łącz” szkodzi.
Poddasze testu 3 automat liczy już dobrze: 23,3 / 20,6 / 19,8 / 19,7 / 14,9 / 12,8 / 9,0 / 6,9 / 6,0 / 4,5 m² = projekt domu
(przedpokój 19,52 = 12,8 + 6,9, tak jak Piotr dzieli na 7 i 8; rysunek Piotra z 7.12 23:14: 10 pomieszczeń, 1 i 2 osobno).
Ręczna poprawka poddasza testu 3 (8 pomieszczeń, 1 + 2 + korytarz razem) NIE jest wzorcem.
Wzorce testu 1 (2 duplikaty) i testu 7 (77 m² w jednym) są słabe.
Audyt: Af liczone po podłodze, powierzchnia użytkowa wg normy z wysokościami (projekt domu: pasy < 1,40 m i 1,40–2,20 m).
Nie zrobione: raster wolnej przestrzeni z promieni, graph-cut z postojami, Af / użytkowa z mapy wysokości, ściana z dwóch lic.

## Kamera plecaka – klatki wg ruchu (uwaga Piotra 23:21)
Pomiar na nagraniach: test 3 – 111 klatek, do 4,9 m drogi bez klatki (38 dziur > 2 m); test 5 do 6,2 m.
Przyczyna: wyzwalała tylko zmiana obrazu, a kamera patrzy do tyłu na jednolite ściany.
Zmiana `skan_web.py` (e8bcca7): `ruch_imu()` z IMU Livoxa – klatka co 20° obrotu lub 0,5 m drogi
(chód z drgań akcelerometru > 0,45 m/s² × 0,8 m/s), max 2/s, przy obrocie > 60°/s czeka do 1 s; zmiana obrazu i limit 5 s zostają.
Symulacja `l2/kamera_sym.py`: test 3 → 435 klatek, mediana 0,40 m, max 1,01 m; test 1 max 1,10; test 5 max 1,28; test 7 max 0,72 m.
Ok. 100 KB/klatkę → 8–9 MB/min. Nie sprawdzone na malinie. Na maszcie progi sprawdzić symulacją.

## Kolorowanie chmury – z odpowiedzi Gemini / Grok / GPT
Brać: koide3/direct_visual_lidar_calibration (bez tablicy, CPU), wcześniej ChArUco (radialny kontra fisheye; pole poziome 102°),
rzut na nieprostowany obraz, z-buffer, wybór klatki wg odległości / kąta / ostrości, stały balans bieli (dziś automatyczny),
przesunięcie czasu po krawędziach, siatka z płaszczyzn + tekstury; Gaussian Splatting bez GPU odpada.
Nie: droga z całkowania akcelerometru. Start po montażu kamery na płytach nosidła.

## Stan
Dell `~/GOLlidar` bez zmian; próby: Dell `~/l2_test/kod_pom`, `~/l2_test/pom` (do usunięcia przy okazji).

## 17.12.2026 – pierwsze nagranie na docelowym nosidle („Dom › Lidar Ready 1”, 20261217_103748)

Analiza klatek kamery (524 klatki w 376 s, ok. 1,4 kl./s, odstęp zwykle 0,5–0,6 s, max 2,3 s – pokrycie trasy dobre):
- **Rozmycie:** czas naświetlania z EXIF 5–23 ms, zwykle **10 ms** (ISO 120–600). Tryb AE „Short” z libcamera i tak schodzi do 10–20 ms.
  Przy kołysaniu plecaka 30–60 °/s to smuga 4–12 px. Ostrość klatek (wariancja Laplasjanu 768 px): min 20, mediana 129, max 536 –
  ok. 1/4 klatek wyraźnie rozmyta.
- **Kąt:** obraz bez widocznej dystorsji beczkowej, wygląda jak dawny wycinek 76 × 48° zamiast 102 × 67° – tryb pełnej matrycy
  (2304×1296) prawdopodobnie nie wszedł (albo Pi miało starszy kod). Brzegi kadru nie są zasłonięte przez okienko w wieczku (jasność
  rogów ≈ środek).

Zmiany w `skan_web.py` (gałąź mapowanie):
1. Własne strojenie AE (`kamera_strojenie`): czas naświetlania ograniczony do `--kamera-max-eksp` = **3000 µs**, dalej rośnie
   tylko wzmocnienie (do 16×). Szum zamiast smugi. `--kamera-max-eksp 0` = jak dawniej.
2. Pełne pole: najpierw `sensor={"output_size": (2304,1296)}`, potem `raw`, na końcu bez wymuszenia. **Faktyczny tryb czujnika
   zapisywany** w info.txt (linia `kamera=…,czujnik=2304x1296,pole=pelne,eksp_max=3000us`) i pokazywany na stronie skanera
   (wiersz Kamera) – `pole=WYCINEK` = tryb nie wszedł.
3. Klatka przy ruchu czeka na obrót < **25 °/s** (było 60), najwyżej 1,5 s.

Do zrobienia po aktualizacji Pi (`~/skaner/start.sh`): sprawdzić na stronie „pole=pelne”; jeżeli pole się zmieni – **nowa kalibracja
szachownicą** (stara z 8.12 jest dla wycinka 76°).

Uzupełnienie 17.12 (wynik zadania na Dellu + aktualizacja Pi):
- Pi stało na lokalnym `main` (9874d3c z 8.12) – nie miało ani pełnego pola, ani zmian z 11.12/16.12. Przełączone na `mapowanie`
  (`git checkout -B mapowanie origin/mapowanie`); log po restarcie: `kamera: czujnik=2304x1296,pole=pelne,eksp_max=3000us`.
- Stary kod Pi miał domyślny obrót 180°, więc klatki były prosto; po przejściu na 11.12 (domyślnie 0) obraz był do góry nogami →
  domyślny obrót przywrócony na 180° (35ea27b).
- Pełne dane z kamera.bin: naświetlanie mediana 10 ms, p90 20 ms, **max 67 ms**; odstęp klatek mediana 0,55 s, max 5 s.
  Najniższa „ostrość” to klatki gładkich ścian (brak tekstury, nie rozmycie) – miara Laplasjanu nadaje się tylko do porównania
  tych samych miejsc, nie bezwzględnie.

Kalibracja wewnętrzna 17.12 (pełne pole, szachownica A4 10×7 pól po 25 mm, nagrania 20261217_115146 + 20261217_121121):
- 180 klatek, 87 z szachownicą, naświetlanie 3 ms we wszystkich. Model radialny5: fx 636,1 fy 636,3 cx 773,8 cy 439,6,
  RMS 0,92 px; wymierny8: fx 617,8, RMS 0,82 px, przy brzegu 0,95 px. Pole widzenia **101–102° × 68–70°** (zgodne z kartą Wide).
- Samo pierwsze nagranie (góra kadru) dawało rozjechane fx 692/803 – pokrycie dołu kadru i pochylenia były konieczne.
- Słabo pokryty nadal prawy brzeg kadru poniżej górnej 1/4 (0 narożników) – przy następnej okazji dograć.
- Wynik: Dell `~/skany-lidar/_kalibracja/kamera_wewn_20261217.json` (zastępuje 20261208 – tamta dla wycinka 76°).
  Na razie nic w kodzie go nie czyta; użyje go kolorowanie chmury (kamera–Livox).

## 17.12.2026 – pierwsze kolorowanie chmury (Lidar Ready 1)
- Nowy `l2/kamera_kolor.py <sesja>`: pozy z `petle/pozy.npz` (interpolacja 10 Hz), klatki `kamera_anon.bin`, kalibracja
  wewnętrzna z `~/skany-lidar/_kalibracja/` (rano jeszcze wycinek → `kamera_wewn_20261208.json`). Zasłonięcia: bufor głębokości
  1/8. Kolor = średnia ważona (bliżej, środek kadru, ostrzejsza klatka). Wynik w `petle/`: `chmura_kolor.ply`, `chmura_kolor.npz`,
  `kamera_zew.json`, `kolor_podglad_*.jpg`, log `kolor.log`. Na Dellu ok. 7,5 min (514 klatek, 8,6 mln pkt), 58 % punktów z kolorem
  (kamera patrzy do tyłu, przód i sufit nad głową są poza kadrem).
- Położenie kamery względem Livoxa **z ruchu**: oś optyczna przeciw kierunkowi chodu, dół obrazu = grawitacja, 0,55 m pod i 0,15 m za
  Livoxem. Nakładka rzutu chmury na klatki: zgadza się z grubsza (drzwi, okna).
- **Dopasowanie fotometryczne zawiodło** na realnych klatkach (białe ściany, okna, automatyka ekspozycji): uciekało na brzeg siatki
  (ry 20–25°) i pogarszało nakładkę – na syntetycznym pokoju działało (8,0/−5,0/4,25° przy prawdzie 8,2/−5,7/4,4°, czas 40 ms).
  Na razie `--bez-dopasowania`. Następny krok: dopasowanie po krawędziach (skoki głębokości z chmury ↔ krawędzie obrazu)
  albo jednorazowa kalibracja kamera–Livox szachownicą (z nagrań szachownicy 17.12 – pełne pole).
- Przeglądarka 3D: lista kolorów → „kolor: zdjęcia z kamery” (`api/l2_kolory`, kolory dla punktów podglądu z `chmura_kolor.npz`
  przez najbliższego sąsiada ≤ 6 cm → `podglad3d*.bin.rgb`). Lidar Ready 1: 4,5 z 6 mln punktów podglądu z kolorem.
- 17.12 po południu: średnia z wielu klatek dawała szarą papkę → kolor z **jednej klatki na kostkę 15 cm** (`--kostka`), zapas z
  własnej najlepszej klatki punktu. Kolory liczone **automatycznie po mapie** (`l2_mapa.sh`, `L2_KOLOR=0` wyłącza), kalibracja
  wewnętrzna wybierana z info.txt (`pole=pelne` → 20261217). W 3D tryb zdjęć włącza się sam dla pokolorowanych nagrań, przycisk
  „🎨 zdjęcia”, punkt domyślnie 4 (Piotr: przy małym punkcie „nic nie widać”, przy większym widać pokój). Szachownica 2 (13:44,
  pełne pole, 3 ms) wygląda dużo lepiej niż poranne nagranie (wąski wycinek, 10–67 ms).
- 17.12 16:00: nagranie 15:16 (Szachownica 2, cały dom piętra) nie pokolorowało się po mapie – w `l2_mapa.sh` systemowy python
  dostał PYTHONPATH środowiska ROS (numpy 3.11) → błąd importu; poprawione (`env -u PYTHONPATH …`), nagranie pokolorowane ręcznie
  (68 % punktów, 9,5 min – dwa przebiegi po 467 klatkach, do przyspieszenia).
- Plan: tabela pomieszczeń ma kolumnę „czujnik” – temperatura i wilgotność z SHT40 na nosidle (`klimat.bin`), mediana odczytów po
  30 s w pomieszczeniu; kliknięcie wpisuje wartość jako temperaturę pomieszczenia (TERMOCAD). Czujnik w puszce – dochodzi do
  temperatury pokoju z opóźnieniem, a malina go podgrzewa; traktować jako orientacyjne.

### 17.12.2026 – podsumowanie dnia (prośba Piotra: „zapisz wszystko do notatek”)
**Stan sprzętu i Pi**
- Pi (rpimax, 192.168.1.36) stało na lokalnym `main` z 8.12 – przełączone na `mapowanie` (`git checkout -B mapowanie origin/mapowanie`),
  `~/skaner/start.sh` pobiera teraz `mapowanie`. Kamera: pełne pole 2304×1296 → 1536×864, naświetlanie ≤ 3 ms, obrót 180° (domyślny).
- Czujniki: **BME280 pod maliną** (wnętrze puszki) – nie do temperatury pomieszczeń; **SHT40 w osobnej komorze puszki, mierzy
  powietrze z zewnątrz** – to on daje temperaturę i wilgotność pomieszczeń (wcześniejsza uwaga o podgrzewaniu przez malinę dotyczy
  BME, nie SHT).

**Kalibracja kamery 17.12**: szachownica A4 10×7 × 25 mm (plik PDF z rozmowy), nagrania 11:51 i 12:11, wynik
`~/skany-lidar/_kalibracja/kamera_wewn_20261217.json` – fx ≈ 618–636 px, pole 101–102° × 68–70°, RMS 0,8–0,9 px.

**Kolorowanie chmury** – `l2/kamera_kolor.py` (szczegóły wyżej). Liczy się samo na końcu `l2_mapa.sh`; w 3D kolor ze zdjęć
włącza się sam, przycisk „🎨 zdjęcia”, punkt 4. Ocena na nagraniu 15:16 (pełne pole, 3 ms): **garaż bardzo dobrze** (krzesło,
rowery, auto na swoich miejscach), **kuchnia i przedpokój źle** – z bliska (0,5–1 m od ściany/blatu) błąd przybliżonego położenia
kamery (0,55 m pod / 0,15 m za Livoxem, z ruchu) jest duży. **Do zrobienia:** dokładne położenie kamery względem Livoxa
(dopasowanie po krawędziach drzwi/okien albo szachownica widziana jednocześnie przez Livoxa i kamerę), przyspieszenie kolorowania
(teraz ok. 9,5 min na 467 klatek – dwa przebiegi).

**Temperatura i wilgotność pomieszczeń** (SHT40, `klimat.bin`, odczyt co 1 s): `api/l2_plan` zwraca `klimat` (punkty trasy);
na **rzucie 2D** w każdym pomieszczeniu „🌡 °C · 💧 %” (mediana), w tabelach pomieszczeń kolumna „czujnik” – kliknięcie wpisuje
temperaturę do TERMOCAD. Pomijane tylko pierwsze 3 s każdego wejścia (Piotr: w pomieszczeniu bywa najkrócej ok. 10 s).

**Dell**: zadania z SQ9GOL działają (wcześniej źle pobierałem gałąź `wyniki` – trzeba `git fetch origin +wyniki:...`).
Przeglądarka serwuje stronę z `Cache-Control: no-cache`.

## 17.12.2026, 17:24–17:40 – odtworzenie mapy z zewnątrz (livox test 5)
- Piotr usunął w przeglądarce nagranie z mapą na zewnątrz. Stan na Dellu 17:26: w `~/skany-lidar` tylko 3 sesje „Szachownica_2_1_pietro” z 17.12, **kosza `_kosz` brak** (opróżniony) – zniknęły też pozostałe nagrania Dom (testy 1–7, „Lidar Ready 1”). Brak `/mnt/backup/lidar`; malina `rpilidar` nie rozwiązuje się po nazwie z Della.
- Jedyna kopia testu 5: `~/repos/lidar-film/test5` (z filmu 5.12; też gałąź `lidar-film` SQ9GOL) – gęsta chmura 12,44 mln pkt, plan.json, trasa.csv (wersja „petle”).
- Odtworzone (zadanie SQ9GOL `lidar_odtworz_test5_1712.sh`) jako `20261204_154955_livox_test_5_zewnatrz`, budynek Dom, kondygnacja „zewnatrz”, stan L2 „gotowe”. `chmura.pcd` = twardy link do gęstej (zwykłej rzadszej nie było w kopii). Bez surowych danych – „Policz mapę od nowa” nie zadziała; podgląd 3D zrobi się przy pierwszym otwarciu; DXF rzutu ewentualnie przez „Przelicz rzut”.
- Pozostałe usunięte nagrania (testy 1–4, 6, 7, Lidar Ready 1): kopii na Dellu brak poza `~/repos/lidar-pom` (testy 1 i 3 – do sprawdzenia, co zawiera); surowe dane mogą być jeszcze na karcie maliny (`~/skany`) albo na pendrivie z sync.sh.

## 17.12.2026 wieczorem – walidacja i przebudowa kolorowania (prośba Piotra: najlepsze szczegóły i jakość, wdrożyć to, co pomaga)
**Metoda walidacji:** nagranie 15:16 (Szachownica 2, pełne pole, 3 ms). 15 klatek odłożonych (nieużytych do kolorowania);
chmura w kolorach rzutowana w widok każdej z nich i porównana z prawdziwym zdjęciem: NCC jasności, NCC gradientów
(szczegóły na swoim miejscu), lokalne NCC w oknach 31 px (główna miara). Dodatkowo błąd krawędzi (px) na klatkach odłożonych.

| wariant | NCC | NCC grad. | lok. NCC | czas koloru |
|---|---|---|---|---|
| dawny (położenie kamery z ruchu, 2 przebiegi) | 0,31 | 0,02 | 0,06 | 566 s (Dell) |
| + kalibracja z krawędzi | 0,45 | 0,11 | 0,18 | |
| + bufor zasłonięć 1/4, wyrównanie ekspozycji, z0 = 1,0 (**wdrożone**) | 0,48 | 0,12 | 0,21 | ~3 min (laptop 2 rdz.) |

**Wdrożone (`l2/kolor_kalib.py`, `l2/kamera_kolor.py`, gałąź mapowanie):**
1. Położenie kamery względem Livoxa z **krawędzi** (krawędzie 3D z chmury: naroża, ościeżnice, meble ↔ Canny na klatce,
   6 przedziałów kierunku), siatka obrotów ±12° + przeszukiwanie (obrót, przesunięcie, czas, migawka 0–35 ms), 60 klatek do
   dopasowania + 16 do walidacji. Wynik dla 15:16: przybliżenie z ruchu myliło się o **−10,5° w pochyleniu** kamery
   (kamera patrzy bardziej w dół) i ok. 4 cm – to był główny powód złych kolorów z bliska. Błąd krawędzi na klatkach
   odłożonych 9,35 → 8,23 px. Zapis do `_kalibracja/kamera_livox.json`; kolejne nagrania startują od niego (siatka ±3°) i
   przyjmują nowe położenie tylko, gdy błąd krawędzi na klatkach odłożonych spada (inaczej zostaje stare). Przestawienie
   Livoxa (17.12: obniżony o 7 cm) łapie samo.
2. Wyrównanie ekspozycji / balansu bieli klatek (wzmocnienia z kostek 30 cm widzianych na wielu klatkach) – ekspozycja
   klatek różniła się ~2× (p10–p90).
3. Bufor zasłonięć 1/4 zamiast 1/8, próbkowanie dwuliniowe, słabsza preferencja bliskich klatek (z0 = 1,0).
4. Jedno przejście po klatkach z blokami 1 m i odsiewem w stożku kamery – ok. 3× szybciej.
5. Domyślnie koloruje `chmura_pelna.pcd` (wszystkie punkty, z niej jest podgląd 3D) – kolory podglądu prawie 1:1.
6. `l2_mapa.sh` bez `--bez-dopasowania`. `--walidacja` = ocena na klatkach odłożonych (`kolor_walidacja.json`).

**Sprawdzone i NIE wdrożone:** kąt padania (+0,001), korekta obrotu każdej klatki osobno pod drgania masztu (gorzej: 0,196 –
dopasowanie z jednej klatki łapie szum), mapa „znanej pustej przestrzeni” z `promienie.npz` (+0,001; klasa `Wolne` zostaje),
pełny kadr r² < 2,2 (0,209), kostka 8 cm (bez zmian), średnia 2 klatek `--mieszaj` (spójniejsza jasność 0,497, ale mniej
szczegółów 0,106 – do wyboru ręcznie). Synchronizacja czasu sprawdzona renderem: maksimum zgodności przy przesunięciu 0.

**Co zostaje złe i dlaczego (zalecenia):**
- Kuchnia/przedpokój z bliska: na zdjęciu blat 0,5 m za plecami, w chmurze go nie ma (najbliższe punkty w kadrze > 1,2 m).
  Livox pochylony ~45° patrzy w dół do tyłu, a filtr cienia operatora (`kierunki_operatora`, 1,3 m) + `blind` 0,5 m wycinają
  właśnie strefę, w którą patrzy kamera. **Zalecenie (do testu na mapie):** zmniejszyć zasięg filtra operatora do ~0,8 m
  albo ograniczyć go do kierunków w górę/do przodu; ewentualnie przy blatach chwila postoju przodem.
- Drgania wysokiego masztu – obniżenie Livoxa (zrobione 17.12) pomaga; per-klatkowa korekta z obrazu nie działa.
- Szczegół jest ograniczony gęstością chmury (~1 cm), nie zdjęciem – do „fotograficznej” jakości potrzebna siatka
  teksturowana (mesh), a nie punkty – kierunek na później.

Wdrożenie na Dellu 17.12 18:20–18:40: kod 922c523; start z kalibracji sprawdzonej lokalnie (`_kalibracja/kamera_livox.json`);
15:16 – doprecyzowanie przyjęte (krawędzie na klatkach odłożonych 8,27 → 8,18 px), 13:44 przeliczone (46 % punktów z kolorem).
Pierwsza próba na `chmura_pelna` dała złą siatkę (+12°) – niewygładzone punkty = fałszywe krawędzie → kalibracja zawsze na
`chmura_gesta`, zapis kalibracji tylko przy poprawie.

### Kolejne zadania od Piotra (17.12 wieczorem)
1. **Rolka promocyjna na Facebooka** (pion 9:16, 1080×1920): nagranie z zewnątrz 17:40 (20261217_174053) + nagrania z wnętrza;
   model 3D rosnący wzdłuż trasy, coś przyciągającego wzrok. Livox obniżony o ~7 cm (od nagrania 17:40).
2. **Tryb zewnętrzny mapy 2D/3D**: roślinność/drzewa jako symbole (obrys korony) zamiast plątaniny linii na rzucie.
3. Zewnątrz (17:40): **dziury w dachu** – Livox pochylony ~45° w dół do tyłu widzi dach z bliska pod ostrym kątem; zalecenie:
   przejść dalej od budynku (drugi koniec ogrodu, ulica) i postać chwilę przodem do dachu. **Krótkie łuki na ścieżce co kilka
   metrów** – prawdopodobnie stopy/nogi operatora przy postojach (ok. 1,8–2 m od czujnika, poza filtrem operatora 1,3 m);
   osłona kopułki odpada (jest w strefie `blind` 0,5 m). Do sprawdzenia: filtr operatora w dół do ~2,3 m.

### 17.12.2026 ~19:00 – jakość widoku 3D (Piotr: „jest lepiej, ale nie jest to jakość zdjęcia”; „rób i wdrażaj, co daje efekt”)
Przyczyna: jeden punkt = jeden kolor; podgląd 2 cm, a piksel zdjęcia z 2 m to ~3 mm (na 10×10 cm ściany ~1000 pikseli vs ~25
punktów); kwadratowe punkty z prześwitami tła. Test: lokalna przeglądarka (Chrome bez GPU, Playwright) z widokiem ustawionym
DOKŁADNIE w pozycji kamery z klatki 232 (salon) i 412 (garaż), render porównany ze zdjęciem (lokalne NCC):

| render | punkt 4 | punkt 6 | punkt 7 | punkt 8 |
|---|---|---|---|---|
| kwadraty (dotąd) | 0,14 / 0,21 | | 0,28 / 0,23 | |
| gładkie (wdrożone) | 0,19 / 0,23 | 0,31 / 0,25 | 0,32 / 0,25 | 0,37 / 0,25 |

**Wdrożone (fbfadde):**
1. „gładkie” (domyślnie wł., przełącznik w pasku, pamiętany w przeglądarce): okrągłe płatki z ważonym mieszaniem kolorów
   (jak Potree HQ splats: głębia odsunięta o pół płatka → suma kolor·waga → normalizacja + domknięcie dziur 2,5 px), reszta
   sceny rysowana z głębią płatków. W trybie zdjęć punkt domyślnie 7 (było 4).
2. **Zdjęcia w 3D**: `kamera_kolor.py` zapisuje `petle/kamery.json` (pozycja i osie kamery każdej klatki z kalibracji
   krawędziowej; `--tylko-kamery` dla starszych nagrań), `api/l2_kamery` (też dla klientów, razem z `api/l2_kolory`).
   W 3D przełącznik „📷 aparaty” – ikony na trasie; klik → przelot kamery w miejsce zdjęcia, oryginalne zdjęcie (twarze
   zamazane, `/klatka?poz=`) naklejone w przestrzeni 2 m przed kamerą wg kalibracji wewnętrznej – pokrywa się z chmurą;
   ◀ ▶ (strzałki klawiatury) kolejne zdjęcia, suwak przenikania zdjęcie↔chmura, Esc zamyka.
**Dalej (zalecane):** siatka z teksturą – ściany/podłogi/sufity jako płaszczyzny z planu, zdjęcia rzutowane na nie w pełnej
rozdzielczości (~3 mm/px), meble chmurą; to docelowy model dla klientów.

### 17.12.2026 18:55 – rolka promocyjna na Facebooka
- Plik: `rolka_goltech_lidar.mp4` (1080×1920, 30 kl./s, 28 s, H.264 CRF 23, ~50 MB, bez dźwięku) – wysłany Piotrowi w rozmowie.
- Scena 1 (13 s): wnętrze 15:16 (`chmura_kolor.npz`, nowe kolorowanie), bez sufitu (do podłoga+2,15 m), punkty pojawiają się,
  gdy operator podejdzie na 3,2 m, świecąca trasa; kamera od bliska (garaż) odjeżdża do całości. Scena 2 (15 s): zewnątrz
  17:40 (`chmura_pelna.pcd`, noc – kolor wg wysokości), punkty w promieniu 14 m od trasy, orbita i nalot nisko; plansza końcowa.
- Teksty: „Skan budynku LiDARem 3D”, „Model rośnie z każdym krokiem / kolory ze zdjęć kamery”, „Dom i ogród w kilka minut”,
  „Rzut 2D · Model 3D / Audyt energetyczny”, „GOLTECH / www.goltech.pl” (strefa 12–78 % wysokości).
- Odtworzenie: dane z zadania SQ9GOL `zadania/lidar_film3_eksport.sh` (gałąź `lidar-film3`: wew.npz, zew.npz – chmury
  przerzedzone 2/2,5 cm do 3 mln pkt + pozy), potem `python3 l2/rolka.py --wew wew.npz --zew zew.npz --wyj rolka.mp4`
  (renderer C `l2/rolka_render.c` kompilowany sam; `--test a:100,b:200` = klatki kontrolne, `--montaz` = same teksty).
  Render ok. 6 min na 2 rdzeniach.

### 17.12.2026 ~20:00 – powierzchnie z teksturą, winietowanie, gamma (Piotr: „ok, działaj”)
- **`l2/kolor_plaszczyzny.py`** (w `l2_mapa.sh` po kolorach; `L2_POW=0` wyłącza): płaskie powierzchnie z chmury (wzrost obszaru po
  normalnych, siatka 3 cm, ≥ 0,25 m²; na 15:16: 83 powierzchnie, 259 m²), tekstura 5 mm/px: dla klatki i płaszczyzny jedna
  homografia (zdjęcie po usunięciu dystorsji) → `cv2.warpPerspective`, zasłonięcia z bufora głębokości chmury (otwarcie 5×5
  przeciw migotaniu), wagi jak w kolorowaniu na siatce 4 cm, miękkie mieszanie (waga⁶), wyrównanie ekspozycji, korekta
  winietowania; płaszczyzna odsunięta 2,5 cm w stronę kamery (szum punktów ściany chowa się za nią). Wynik: `plaszczyzny.json`,
  atlasy `plaszczyzny_*.jpg` + `plaszczyzny_maska_*.png` (2×4096²), ok. 3,5–7 min. Przeglądarka 3D: „🧱 powierzchnie”
  (**domyślnie wyłączone**), `api/l2_plaszczyzny`.
  Ocena (klatki odłożone 232/412): obrazy na ścianach w jakości zdjęcia, ściana czysta; miara szczegółów w miejscach z teksturą
  ≈ jak chmura (0,135 vs 0,147), lokalne NCC niższe (0,29 vs 0,34 – delikatne łuki jasności na gładkiej ścianie). Do oceny Piotra.
- **Winietowanie obiektywu** zmierzone z danych (te same kafle ścian w środku i na brzegu kadru): log jasności = −0,526 r² +
  0,186 r⁴ → na brzegu kadru 69 % jasności środka. Zapis `_kalibracja/kamera_winietowanie.json`, używa go też `kamera_kolor.py`
  (chmura: NCC gradientów 0,116 → 0,126, lok. 0,213 → 0,212).
- **Gamma**: przeglądarka traktowała kolory zdjęć punktów jak liniowe (podwójna gamma – sprane, za jasne: ściana 183 zamiast 162);
  teraz sRGB→liniowe przy wczytaniu, a w „gładkich” ostatni przebieg z konwersją do sRGB.
- **Wyrównanie ekspozycji**: poziom odniesienia = klatki, które dały kolor (było: mediana wszystkich klatek – całość ciemniejsza).
- Pytanie Piotra 17.12 19:12 – czy zdjęcia pomogą w samym mapowaniu: przy 2 kl./s, kamerze do tyłu, migawce szczelinowej i Pi 3B+
  nie (LiDAR-kamera SLAM typu FAST-LIVO2 chce 10–30 kl./s, migawki globalnej, synchronizacji). Sensowny kierunek: rozpoznawanie
  ze zdjęć elementów audytu (okna, drzwi, grzejniki, oprawy) i wizualna kontrola rzutu.

### 17.12.2026 ~21:30 – obiekty ze zdjęć, model z teksturą, cień krawędzi
**Obiekty ze zdjęć (`l2/obiekty.py`, Piotr: „do rozpoznawania okien na rzucie, grzejników, opraw – wdrożyć”):**
- YOLO-World (detektor z opisem tekstowym) sprawdzony i odrzucony: nie znalazł okna balkonowego w jadalni, witrynę brał za okno.
- **SegFormer-B4 ADE20K** (segmentacja wnętrz: windowpane, curtain, door, radiator, light/chandelier/sconce, lamp) – drzwi i oprawy
  bardzo dobrze, okno za firaną jako „curtain”. B2 gorszy (mylił kominek, witrynę). Na Dellu ~3 s/klatkę (440 klatek ~23 min).
- Maska → 3D z chmury (mapa xyz najbliższych punktów w kadrze). Okno/drzwi: płaszczyzna z pierścienia wokół maski (ościeżnica,
  ściana), kontur maski na tę płaszczyznę → szerokość, wysokość, parapet. **Okno uznane tylko, gdy przez maskę LiDAR widzi daleko za
  ścianą (≥ 15 % punktów > 0,4 m za płaszczyzną)** – szklana witryna/obraz/TV odpadają; firana = okno na tej samej zasadzie.
- Łączenie obserwacji (okna 0,9 m + ta sama normalna, drzwi 0,8 m, oprawy 0,5 m **w rzucie** – wysokość z odbić bywała zła),
  min. 3 klatki. Przejście mapa → rzut dopasowane po trasie plan.json (czas), indeks kondygnacji jak w trasie, pomieszczenia z obrysów.
- 15:16: okna 5 (kuchnia 134×111, kuchnia 89×81, jadalnia 305×216, garaż 143×120 …), drzwi 12, oprawy 18 (część duplikatów –
  poprawione łączenie w rzucie), lampy 4. Grzejników 0 (ten dom – do sprawdzenia na budynku z grzejnikami).
- Przeglądarka: warstwa planu „Ze zdjęć: okna, oprawy…” (okno/drzwi odcinek na ścianie z wymiarem, oprawa ✦, lampa L, grzejnik G),
  liczniki w etykietach pomieszczeń, klik → zdjęcie z obiektem. Środowisko Della: `~/venv-det` (torch CPU, transformers, ultralytics,
  open3d, scipy), model `~/det/segformer-b4-finetuned-ade-512-512`.
**Model z teksturą (`l2/kolor_siatka.py`, Piotr: „jak Autodesk ze zdjęć – bardzo dobra jakość”):** Poisson (Open3D, głębia 10) z
chmura_gesta → przycięcie → 800 tys. trójkątów; UV własne (xatlas na 1 mln trójkątów > 25 min – odrzucony): grupy wg osi normalnej,
kostki 1 m, warstwy 10 cm, rzut prostopadły, półki w atlasach 4096² (15:16: 15 tys. grup, 5 atlasów, texel 8 mm, 18 mln texeli);
texele przez `cv2.fillConvexPoly`, kolor `koloruj` atlas po atlasie (pamięć), dziury pull-push. Wynik `siatka.bin` (18 MB) +
`siatka_*.jpg` + `siatka.glb` (Blender). Ok. 10 min. Przeglądarka 3D: „🗿 model” (chowa punkty), link „pobierz GLB”.
Ocena (klatki odłożone): garaż lepiej niż punkty (0,26 vs 0,25 – bryły zamiast kropek), salon niżej (0,25 vs 0,34 – szare
niepokolorowane plamy, poprawione pull-push po teście). W `l2_mapa.sh` na końcu (gdy jest `~/venv-det`): model, potem obiekty.
**Cień krawędzi (EDL)** w „gładkich”: w trybie zdjęć prawie bez zysku, na podłodze ziarno – opcja „cień krawędzi”, domyślnie wył.

### 17.12.2026 ~23:10 – poprawki po zrzutach Piotra (model, kolory po wycięciu)
- **Model – szare/ciemne „odłamki”**: (1) zasłonięcia liczone tylko z texeli jednego atlasu (ściana za sofą brała kolor sofy) → do
  bufora dochodzi co 5. texel pozostałych atlasów; (2) wypełnianie dziur w przestrzeni atlasu (sąsiadują kawałki z innych miejsc)
  → kolor najbliższych pokolorowanych texeli w 3D (średnia z 4, do 0,6 m). Klatki odłożone: salon 0,246 → 0,336, garaż 0,260 →
  0,277 (lok. NCC); bezpośrednio pokolorowane 65 % texeli (było 89 % z błędnymi), reszta z sąsiedztwa. Czas ~16 min (laptop).
- **Model bez cięć**: model liczony z `chmura_gesta.pcd`, więc po „Wytnij” był stary → `model_po_wycieciu` w przeglądarce: po
  wycięciu kasuje `siatka.bin` i liczy model w tle (`~/venv-det`); przełącznik „model” wraca, gdy gotowy. Powierzchnie i obiekty
  po wycięciu nie są przeliczane (do zrobienia, gdyby przeszkadzało).
- **3D ciemne/pstrokate po wycięciu**: przeglądarka trzymała stare kolory zdjęć (inna liczba i kolejność punktów podglądu) →
  `l3Czysc` zeruje `L3.rgb`. Tymczasowo pomaga odświeżenie strony.
- Model był tylko dla 15:16 (stąd brak przełącznika przy 13:44) – 13:44 w kolejce (model + obiekty).
- Obiekty 15:16 po poprawce łączenia: oprawy 17 (było 18) – duplikaty nadal są, do poprawy (łączenie po wspólnych klatkach).
- Uwaga Piotra: przy najmniejszym punkcie obraz słaby – tak, małe punkty = prześwity; do rozważenia rozmiar punktu zależny od
  odległości kamery / gęstości.

### 17.12.2026 ~23:50 – oprawy sufitowe (Piotr: „głównie chodzi mi o oprawy oświetleniowe sufitowe”)
`l2/obiekty.py`: (a) skupiska tej samej klasy o bliskich środkach scalane (oprawy w rzucie, próg zależny od długości oprawy) –
koniec duplikatów; (b) „oprawa” = tylko **sufitowa**: do sufitu nad nią (95. percentyl chmury w promieniu 0,6 m) ≤ 0,35 m i ≥ 4
obserwacje; reszta (kinkiety, lampy stojące, odbicia) → „lampa”; `ksztalt`: liniowa (świetlówka) / plafon; obserwacje zapisywane
w `obiekty_obs.pkl`, `--z-obs` = samo łączenie bez segmentacji. Test 15:16 (co 2. klatka): 6 kandydatów sufitowych – wszystkie
prawdziwe (garaż: świetlówki/panele, salon: plafon), 0 fałszywych. **Ograniczenie:** kamera patrzy do tyłu i ~10° w dół, sufit widzi
dopiero z ok. 2 m – w małych pomieszczeniach (kuchnia, korytarz, łazienki) opraw nie złapała. Zalecenie: kamera pochylona lekko w
górę (albo druga, w górę) – wtedy też lepsze kolory sufitu; alternatywnie wykrywanie opraw z intensywności/geometrii chmury.

**18.12.2026 rano – decyzja Piotra:** kamery na razie nie przestawia, temat rozpoznawania opraw odpuszczony (bez dalszych prac; istniejący kod i warstwa „Ze zdjęć” zostają).

### 18.12.2026 ~15:45 – „zniknęło” nagranie z zewnątrz = zła data (zegar maliny)
- Piotr: nagranie na zewnątrz ok. 15:30–15:40 (przyciski), na listach brak, a wysyła się „17.12 18:54”. To było to nagranie:
  `20261217_185442_Szachownica_2_1_pietro`, start wg maliny 17.12 18:54:42, koniec 18.12 15:34:54 (stąd „20 h 40 min”), zapis
  czujników 309 s → prawdziwy start **18.12 15:29:45**. Livox bez zgubionych pakietów i przerw.
- Przyczyna: malina bez RTC wstaje z czasem ostatniego wyłączenia; zegar ustawił się z sieci dopiero w trakcie nagrania.
- Poprawka (`skan_web.py`): po skoku zegara > 30 s do info.txt dopisywane są poprawne `start=`/`koniec=` (ostatni wpis wygrywa);
  przy starcie programu poprawiane są też stare sesje z tym objawem; lista na telefonie bierze datę z info.txt; licznik czasu
  nagrania z zegara monotonicznego. Nazwa katalogu zostaje (klucz wysyłki). Nie zadziała, gdy malinę wyłączono przed
  połączeniem z siecią – wtedy pozostaje zła data (pewne rozwiązanie: moduł RTC DS3231 na I2C).
- Budynek/kondygnacja przy starcie przyciskiem = ostatnio użyte (tu „Szachownica 2 / 1 piętro”, choć skan był na zewnątrz).
- Dell: data poprawiona (dopisany `start=`; kopia info.txt w `~/info_185442_kopia.txt`). Malina: czeka na `~/skaner/start.sh` (11ce11c).
- GPS: fix przez całe nagranie 17.12 12:11 i 13:44 (10–14 satelitów), od 15:16 do 18.12 ani razu (antena OK, 11–13 widocznych,
  0 użytych) – także dwa nagrania na zewnątrz. Przyczyna nieustalona.
- BNO085: brak danych we wszystkich nagraniach od 17.12 (mapa Livoxa korzysta z IMU w Livoksie, więc bez wpływu).

### 18.12.2026 ~17:05 – podwójna mapa z 15:29 (ruch skanera na starcie)
- Objaw (Piotr): dwie mapy nałożone z przesunięciem, z pętlami i bez, brak szczegółów. Dane z Livoxa dobre (bez zgubionych pakietów).
- Przyczyna: Point-LIO ustala pion i zero żyroskopu w pierwszych ok. 0,5 s i zakłada postój. Start SLAM był w 2. s nagrania, gdy
  czujnik obracał się ok. 70°/s → mapa przechylona o 21°, dryf ok. 8 m, dom narysowany dwa razy; wyrównanie pętli dołożyło zygzak
  trasy (507 m zamiast 274 m).
- Próby na Dellu (`l2/slam_proby.py`, `~/l2_test/start1812`), grubość płaszczyzn mediana: start 2 s 4,36 cm; 8,6 s **2,47**; 10 s 2,50;
  40 s 2,92; FAST-LIO2 od 8,6 s 2,23, od 2 s rozbieżny. Wczoraj 17:40: 2,04 (start 2 s, spokojny) / 2,17 (8,2 s).
- Poprawka `l2/livox_bag.py` → `poczatek_slam`: przy ruchu na starcie SLAM zaczyna od najspokojniejszych 0,6 s z pierwszych 30 s;
  przy spokojnym starcie bez zmian (2 s). Zalecenie: po START stać 5 s nieruchomo.
- BNO085 był tylko przy Unitree/D500 – brak jego danych to stan normalny (Piotr), nie zgłaszać.
- Mapa 15:29 przeliczona (17:05–17:20, start SLAM 8,6 s): dom pojedynczy, pętli 64 (było 12), ściany 4,21 → 2,82 cm, różnica wysokości
  koniec–start 116 → 14,5 cm, trasa bez zygzaków. Zostało: rzut 2D z nagrania na zewnątrz dalej traktuje roślinność jak ściany
  i tworzy „pomieszczenia” (tryb zewnętrzny – zadanie Piotra z 17.12, do zrobienia).
- `l2_mapa.sh`: model z teksturą i obiekty nie liczyły się automatycznie (PYTHONPATH z ROS → błąd importu numpy) – poprawione (czyste środowisko).

### 18.12.2026 18:20–20:00 – nagrania na zewnątrz: dwie warstwy po pętlach + plan TERENU
**Dwie warstwy (Piotr: „mapa bez pętli znacznie lepsza, jakby poziom trzymała”).** Wyrównanie trasy psuło mapę na zewnątrz:
wspólny poziom podłogi (σ 2,5 cm) spłaszczał spadek ogrodu, stały przechył mapy ze SLAM wyginał początek trasy (pierwsza klatka
nieruchoma), pion z akcelerometru szumi od kroków. `l2_wyrownanie.py`:
- cała mapa najpierw obracana sztywno do pionu (`L2_PION_SZTYWNO`), tryb TEREN, gdy > 50 % klatek bez sufitu (bez wspólnego poziomu,
  pion σ 2°; `L2_TEREN=0/1` wymusza);
- bezpiecznik: gdy wyrównanie pogrubia powierzchnie w miejscach powrotów, zostaje trasa SLAM (wypoziomowana) (`L2_WYR_BEZPIECZNIK`).
- Miara `l2/grubosc.py` (mediana, grunt): 15:29 5,43 → **1,96 cm**, 17:40 → 2,01 cm. Wnętrze 15:16 bez istotnej zmiany (ściany 4,69 → 4,65, podłoga
  1,86 → 2,18 cm). FAST-LIO2 na obu zewnętrznych ostrzejszy (1,63 / 1,48), ale rozbiega się przy ruchu na starcie – do rozważenia.
**Plan terenu** (`l2/l2_teren.py`, wołany z `l2_rzut.py`; automat: ponad połowa drogi bez sufitu; przełącznik „rodzaj planu” w panelu):
grunt i wysokości nad nim, dom (pasy ścian na pełnej wysokości 0,8–3,2 m, obrys na prostych, pergola/daszek odcinane), okap, ogrodzenie
(długość, wysokość), drzewa/krzewy (obrys, wysokość), rzędne co 5 m. DXF: DOM_OBRYS, DOM_OKAP, DOM_WYMIARY, OGRODZENIE, DRZEWA, KRZEWY,
OBIEKTY, TEREN_*. Bez pomieszczeń i bez przycinania do budynku. Rzut 20–30 s zamiast ok. 10 min.
- Dom: 15:29 → 910 × 1948 cm, 17:40 → 900 × 1939 cm; projekt (DXF) 890 × 1950.
- Do zrobienia: okna/drzwi na elewacjach, połączenie z nagraniem wnętrza (grubość ścian zewnętrznych), żywopłoty jako pasy.
- Dach i korony: lepszy oblot drona (pomysł Piotra z LiDAR-em; taniej fotogrametria + połączenie chmur).
- Wdrożone na Dellu 18.12 ok. 20:20: 15:29 → dom 175,5 m², obwód 56,9 m; 17:40 → 176,7 m², 57,1 m. 15:29: kolory i model na pełnej chmurze
  liczone osobno (`lidar-kol1529`, log `/tmp/kol1529.log`), koniec ok. 20:40 – nieobejrzane. Obiekty ze zdjęć pomijane dla terenu.
- Zegar maliny: poprawka działa (nagranie testowe 18:31 → samo poprawione na 19:25).

## 18.12.2026 wieczór (20:53–22:00): minimapa, model, inwentaryzacja zieleni, NW-L3
- **Minimapa przekroju 3D** była pusta dla terenu (plan terenu nie ma `sciany`) → rysuje dom i ogrodzenie. Wdrożone.
- **Model z teksturą** (`kolor_siatka.py`): bez siatki na roślinach, trójkąt bez zdjęcia odpada, duża działka (> 40 m) = oczko 2× mniejsze,
  zasłanianie liczone z pełnej chmury (wcześniej zdjęcia regałów z garażu trafiały na elewację), reszta pokazywana punktami (`kostki` 6 cm).
  15:29: 649 tys. trójkątów, GLB 53 MB. Zostają drobne czarne dziury w trawie i kostce; góra elewacji i dach bez zdjęć (kamera ich nie widziała).
  Kopia starego modelu na Dellu: `~/l2_test/model1529_stary`.
- **Inwentaryzacja zieleni**: `l2_teren.py` + `zielen_opis.py` (`zielen_opis.json`), klik w roślinę = karta (gatunek pl/łac., wysokość, korona,
  obwód 5/130 cm, stan, zalecenie), legenda, CSV, DXF (ZIELEN_NR, ZIELEN_TABELA). 15:29: 21 drzew, 48 krzewów, 8 gatunków jako propozycje
  „do potwierdzenia” (6 dębów kolumnowych, katalpa, miskant). Zdjęć w karcie i widoku klienta nie sprawdzono.
- Wymagania (ZZW Warszawa, GEOPOZ Poznań): nr, nazwa pl/łac., obwód na 5 i 130 cm, średnica korony, wysokość, powierzchnia krzewów, stan, zalecenia.
  Progi bez zezwolenia art. 83f (obwód na 5 cm): 80 cm topola, wierzba, klon jesionolistny/srebrzysty; 65 cm kasztanowiec, robinia, platan; 50 cm reszta; krzewy do 25 m².
- Pl@ntNet API: do 500 rozpoznań/dzień za darmo – do podłączenia, najlepiej zdjęcia telefonem latem (liść, kwiat, owoc).
- **NW-L3** (NorthWorks, VLP-16 obracany silnikiem, skan z miejsca, łączenie stanowisk) – Piotr pytał, czy lepszy. Wniosek: czujnik nie lepszy,
  efekt daje postój + kolor wg siły odbicia. Pomysły: kolor „odbicie” w 3D (pole intensity gubi się w gęstej chmurze), postoje 30–60 s.
- **18.12 22:07 – model z 15:29 widoczny w każdym nagraniu** (zgłosił Piotr): `l3Siatka` wołana 2× równolegle (koniec wczytywania + `l3Kondygnacje`)
  dokładała do sceny dwie kopie, a pamiętana była jedna. Naprawa: numer wywołania w `l3Siatka`/`l3Pow`/`l3Aparaty`, `l3Czysc` usuwa wszystko
  poza grupami stałymi. Dane nagrań były w porządku (19:29 = wnętrze, 2 kondygnacje, 4,1 mln pkt).
- **18.12 ok. 23:10 – szybsze wczytywanie 3D i kolorów** (pytanie Piotra): kolory szły w całości (18 MB, bez pamięci podręcznej) i malowały się na końcu.
  Format `L2Z1` (`l2_podglad3d.py --przesylanie`, pliki `.z`; `&z=1`): punkty 24,9 → 8,7 MB bez straty, kolory 12,4 → 5,5 MB (6 bitów/kanał),
  malowanie porcjami, ETag dla kolorów, do karty graficznej tylko zmieniony fragment. Pomiar 4,1 mln pkt, 20 Mb/s, bez rysowania:
  pierwsze kolory 11,7 → 0,8 s, całość 16,5 → 7,0 s. `l2_mapa.sh` robi pliki od razu po policzeniu kolorów.

## 19.12.2026 – odbicia w szybach na mapie dom + teren (nagranie 11:28)
- Piotr: „znów coś dodatkowo nałożyło się” (smugi nad podjazdem i przy szczytach). To nie był błąd przeglądarki: ściany pokoi odbite w szybach,
  gdy czujnik był w środku (pionowe płaszczyzny, góra = sufit parteru). Dla terenu przycięcie do budynku jest wyłączone, więc nic ich nie usuwało.
- Nowy `l2/l2_szyby.py`, wpięty w `l2_wytnij.py zastosuj` (automat w `l2_mapa.sh`): komórki 25 cm poza obrysem domu, do których trafiały tylko
  promienie z wnętrza (promienie.npz), są wycinane; oryginał zostaje w `*.oryg.pcd`. `L2_SZYBY=0` wyłącza, bezpiecznik 5 % chmury.
  11:28: 0,42 % punktów podglądu, ogrodzenie, drzewa i grunt bez zmian.
- Nieobjęte: odbicia ogrodu w szybach widziane z zewnątrz (wypadają wewnątrz domu).
