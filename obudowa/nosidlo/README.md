# Nosidło plecowe: płyta zamiast skrzynki Yato (wersja 1, 3.12.2026)

Generator: `python3 nosidlo.py` (numpy, shapely, ezdxf, manifold3d, matplotlib). Wszystkie wymiary są na górze skryptu.

| Plik | Co to jest |
|---|---|
| `CNC_plyta_Al3.dxf`, `CNC_pas_livox_Al3.dxf`, `CNC_maszt_Al6.dxf` (+ `_z_grawerem`), `maszt_rysunek.png` | **do zamówienia cięcia** (np. sklep.nesta.pl): jedna część w pliku, same kontury (LINE/ARC/CIRCLE), bez tekstów i linii gięcia |
| `plyta_plecy.dxf` | płyta 250 × 300, Al 3 mm – do CNC. Warstwy: KONTUR, SZCZELINY (pasy szelek), OTWORY (montażowe), AZUR (odciążenie), OPIS |
| `pas_livox.dxf` | rozwinięcie pasa 80 × 4 pod Livoxa, warstwa GIECIE = oś gięcia |
| `nosidlo_plyty.dxf` | obie blachy na jednym arkuszu |
| `puszka.stl`, `puszka_pokrywa.stl` | puszka **180 × 168 × 75, wnętrze 70 mm** (od 4.12.2026 powiększona w górę i pogłębiona) na malinę, przetwornicę 5 V, kamerę, GPS, czujnik temperatury oraz **moduł odcięcia XH-M609 i step-down 12 V XL4016 dla Livoxa** (druk PETG/ASA, bez podpór) |
| `nosidlo_rysunek.png`, `puszka_uklad.png`, `nosidlo_3d.png`, `nosidlo_bok.png` | rysunki |

## Płyta (widok od strony sprzętu, (0,0) = lewy dolny róg)
- Płyta **250 × 315** (było 300 – wydłużona, żeby szczeliny 50 mm miały osie co 255 mm jak pasy szelek). Szczeliny pasów **6 × 50 mm** (pas szelek 40 mm), 19,5 mm od boków, y 5…55 i 260…310 (osie co 255 mm).
- Maszt: 3 × Ø5,5 w osi płyty (x = 125) na y = 214, 250, 286 – śruby stożkowe M5 × 12 + nakrętki samokontrujące.
- Uchwyt baterii Parkside: 2 fasolki M5 (szer. 5,5) na y = 55, rozstaw osi od 23 do 35 mm (model STL ma 35, Piotr zmierzył na swoim uchwycie 23–24) – pasuje w obu przypadkach.
- Puszka: 4 × Ø4,5 na (50; 102), (200; 102), (50; 206), (200; 206).
- Wszystkie otwory montażowe fazować od strony pleców pod łby stożkowe (M5 i M4), żeby tył był gładki. Nakrętki M5 uchwytu baterii wchodzą w jego pogłębienia Ø10.
- Ażur: 36 otworów Ø26 i Ø14, mostki min. 5 mm, 9 mm od krawędzi, 15 mm od szczelin; pod pasem Livoxa pełna blacha. Masa 416 g (pełna 522 g).

## Maszt, pas Livoxa i kabel (stan 3.12.2026, 23:05) – wszystko z CNC, tylko do skręcenia
- Pomiar Piotra: górna krawędź płyty nosidła 150 cm od ziemi, wzrost 178 cm. Środek optyczny Livoxa ok. 186 cm (8 cm nad głową), góra czujnika ok. 189 cm.
- **Maszt: płaskownik Al 50 × 5 × 340 mm z CNC** (`CNC_maszt_Al5.dxf`; wersja z napisem GOLlidar na warstwie GRAWER: `CNC_maszt_Al5_z_grawerem.dxf`). Masa ok. 230 g. Wybór Piotra (23:12). Materiał najlepiej 6082 (twardszy – gwint M5 w 5 mm trzyma lepiej niż w miękkim 5754).
  - Sztywność (wspornik ok. 38 cm, czujnik + pas ok. 0,45 kg, kierunek przód–tył): ugięcie ok. 2 mm, drgania własne ok. 10 Hz (6 mm: 1,3 mm / 14 Hz; 8 mm: 0,5 mm / 21 Hz). IMU jest w Livoxie, więc małe drgania nie psują mapy; szkodziłoby dopiero kołysanie rzędu centymetrów. Dla porównania pas 30 × 3: ok. 9 mm i 5 Hz (kiwałby się w rytm kroków).
  - **Wszystkie otwory Ø5,5 przelotowe** (laser nie wytnie otworu mniejszego niż grubość blachy – Nesta zamieniała Ø4/Ø4,2 na samo oznaczenie). Bez gwintowania: 3 do płyty (11, 47, 83 mm od dołu, w osi) – śruby M5 × 12 stożkowe od pleców + nakrętki samokontrujące na tyle masztu; 2 pod pas Livoxa (233 i 273 mm od dołu) – M5 × 12 + nakrętki samokontrujące.
  - 4 × Ø5,5 na trytytki: x 38 mm od lewej krawędzi, 59/97/135/173 mm od dołu (poniżej pasa, obok napisu). Opaska przez otwór i dookoła prawej krawędzi masztu, kabel leży między otworem a krawędzią. Wyżej (gdzie pas zakrywa maszt) – opaska dookoła masztu i pasa bez otworu.
  - Grawer: napis „GOLlidar” w osi masztu, wysokość liter ok. 17 mm, długość 106 mm, y 106…212 od dołu masztu – jak w pliku poprawionym przez Piotra. Pas na ustawieniu środkowym zasłania górne ok. 27 mm napisu. Strona z grawerem = strona tylna (od pasa).
  - Góra masztu 10 mm pod gięciem pasa przy jego najniższym położeniu.
- **Pas Livoxa (CNC, Al 3 mm AW-5754), rozwinięcie 30/65 × 299,3 (półka 65 mm – równo z bokami Livoxa, koniec półki równo z czujnikiem, narożniki R5), gięcie o 55° DO PRZODU (półka nad maszt, wznosi się 35° do przodu, Livox pochylony 35° do tyłu), oś gięcia 219,4 mm od wąskiego końca, R wewn. ok. 8.** Wąska część 30 mm z 14 otworami Ø5,5 co 10 mm (8…138) – regulacja −50…+40 mm (pas przykręcony przez 2 otwory oddalone o 40 mm). Livox 4 × Ø3,4 na 242,8 i 290,8.
- Odstęp od głowy w modelu (głowa jako elipsoida): pas ok. 4 cm, czujnik ok. 8 cm.
- **Kabel**: złącze Livoxa w stronę gięcia; kabel łukiem (promień min. 60 mm) w dół po tylnej stronie masztu obok pasa, na dole na opaskach, do wycięcia w górnej ściance puszki. Odstaje za masztem maks. ok. 6–7 cm, poza polem widzenia.

## Puszka
Wnętrze 174 × 86 × 28. Malina 3B+ na 4 słupkach 5 mm (wkręty M2,5 wkręcane w słupki albo mufki M2,5), karta SD dostępna przez szczelinę w lewej ściance; przetwornica YJ-240505X (2 × M3); kamera Camera Module 3 Wide w pokrywie (okno Ø13, 4 × wkręt M2, płytka złączem taśmy do góry – obraz obrócić o 180° w programie); tacki GPS ATGM336H i anteny; komora czujnika SHT40 w prawym dolnym rogu, oddzielona ścianką, z żaluzjami na zewnątrz; wyłącznik Ø12 w górnej ściance; kabel Livoxa z masztu przez wycięcie w górnej ściance, zasilanie przez wycięcie w prawej ściance; pokrywa 4 × M3, na wierzchu wgłębiony napis „GOLlidar” (110 mm, głęb. 0,8). Do płyty niewidocznie: te same 4 słupki mają w dole otwór Ø4,5 i kieszeń na zwykłą nakrętkę M4 wsuwaną z boku od środka puszki (8 mm nad płytą), śruby M4 × 16 stożkowe od pleców przez płytę – bez mufek – otwory płyty (41,5; 114,5), (181,5; 114,5), (208,5; 161,5), (118; 192,5); bez zewnętrznych łap. Malina na y 131–187.
Livox zasilany prosto z baterii (9–27 V), przetwornica tylko dla maliny.

**Trytytki (pary otworów):** maszt – 3 pary Ø5,5 (y 232/268/300 mm na płycie, rozstaw 13 mm), kabel Livoxa idzie między otworami; wyżej, gdzie pas zachodzi na maszt, trytytka dookoła masztu i pasa bez otworów. Płyta – 3 pary Ø4,5 (rozstaw 14 mm) pod kabel baterii: z prawej ścianki puszki w dół wzdłuż prawej krawędzi płyty (x 221, y 80) i w lewo do uchwytu baterii (y 32, x 196 i 212).

## Puszka powiększona w górę (4.12.2026, prośby Piotra 16:53 i 17:07)
- Te same 4 otwory montażowe w płycie (M4 × 16 stożkowe + nakrętki w słupkach) – **płyta z CNC bez zmian**. Puszka 180 × 168 × 39 (wnętrze 34 mm), y 108–276 na płycie.
- Maszt 50 × 5 przechodzi **pod** górną częścią puszki kanałem w dnie (x 99–151, 1 mm luzu z boku, 13 mm nad płytą – maszt + nakrętka M5); czoło kanału od strony maliny zamknięte.
- **Prawo u góry: XH-M609** (blisko wejścia kabla baterii), obrócony o 90° (wyświetlacz czyta się z boku), słupki 6 mm pod wkręty M3 × 8 do plastiku, rozstaw 35,6 × 50,6; okienko 14 × 22,6 w pokrywie nad środkiem modułu – sprawdzić położenie wyświetlacza. Odcięcie 16,0 V.
- **Lewo u góry: XL4016** 12 V dla Livoxa (48 × 65), słupki 6 mm, rozstaw 26,5 × 57,5 – przyłożyć moduł i sprawdzić; przewiew w górnej ściance nad nim.
- **Wyłącznik Ø12** w górnej ściance nad kanałem masztu (x 112), obok wejścia kabla Livoxa (x 127–142). Pokrywa: 6 wkrętów M3 (2 nowe w górnych rogach).
- Tor zasilania: bateria → bezpiecznik 3 A → wyłącznik → XH-M609 → 12 V (XL4016) do Livoxa i 5 V (YJ-240505X) do maliny.
- Druk ok. 163 + 76 cm³.

## Puszka – wersja z 4.12.2026, 17:21 (prośba Piotra)
- **Wnętrze 70 mm** (puszka 180 × 168 × 72,5 + pokrywa), ok. 264 + 76 cm³ druku.
- Kanał masztu: 0,5 mm luzu z każdej strony (x 99,5–150,5), ścianki 1,6 mm – zewnętrznie 54,2 mm. Węższy się nie da: maszt ma 50 mm.
- **Wyłącznik dźwigienkowy M12 × 0,75** (korpus 28 × 16 × 19, gwint 12,5): otwór **Ø12,2 z wpustem 1,9 × 0,9** u góry, górna ścianka nad kanałem (x 112, oś 40,5 mm nad płytą).
- **2 przyciski zwierne Ø12** (gwint M12, 11 mm) w lewej ściance przy malinie: y 140 = **START**, y 175 = **STOP**, oś 47,5 mm nad płytą (nad maliną i wtyczkami GPIO). Podłączenie: START → GPIO5 (pin 29), STOP → GPIO6 (pin 31), drugie styki → GND (pin 30). Rejestrator: START od razu, STOP po przytrzymaniu 1 s (opcje `--przycisk-start/-stop/-stop-s`; `-1` wyłącza).
- **2 × WAGO 221-415** (30 × 18,6 × 8,4) w kieszeniach na dnie **pod XL4016**: „−” (y 206–236) i „+” (y 238–268), wejścia przewodów w stronę kanału. XL4016 na słupkach **15 mm** (6,6 mm nad WAGO). Do wpinania przewodów zdjąć XL (4 wkręty).
- **XH-M609 na słupkach 49,5 mm** (Ø8, stożek u podstawy, prawe połączone żebrem ze ścianką) – wyświetlacz 1,5 mm pod okienkiem pokrywy.
- Wkręty (otwory Ø2,5 do M3 i Ø2,1 do M2,5 – wkręcane prosto w plastik, bez gwintowania):
  - malina: **M2,5 × 8** (otwór gł. 7, wchodzi ok. 6,4 mm),
  - YJ-240505X: **M3 × 8** (słupki podniesione do 6 mm, otwór gł. 8),
  - XL4016 i XH-M609: **M3 × 8** (otwór gł. 9, przez płytkę 1,6 wchodzi 6,4 mm),
  - pokrywa: **M3 × 10** (6 szt., otwór gł. 12),
  - puszka do płyty: **M4 × 16 stożkowe** + nakrętki M4 w kieszeniach (bez zmian).
  - Zamiast zwykłych wkrętów M3 mogą być blachowkręty 2,9 × 9,5 (pewniej trzymają w PETG).
- (18:21) Wycięcia otwarte od góry zamienione na otwory: kabel Livoxa – owalny otwór 16 × 20 w górnej ściance (x 134,5, środek 26 mm nad płytą, przechodzi wtyk RJ45 z osłonką), kabel baterii – Ø8 w prawej ściance (y 172,5, 14,5 mm nad dnem). Kabel trzeba przełożyć przed złożeniem (wtyk przez otwór).
- (18:24) YJ-240505X: rozstaw słupków 54 mm (pomiar 53, opis sklepu 55; uszy mają otwory Ø3,5–4, więc M3 wejdzie w obu przypadkach).
- (18:25) XL4016 zmierzony przez Piotra: płytka 65,7 × 36,8 (z radiatorami ok. 52), otwory 58 × 26,5 – słupki poprawione.
- (18:31) XH-M609: 19 mm to wysokość z lutami pod spodem (ok. 1,8 mm), które wiszą obok słupków – słupki 51,3 mm, przekaźnik ok. 1,5 mm pod pokrywą.

## Poprawka wieczka po pierwszym druku (11.12.2026)
Piotr wydrukował puszkę i wieczko na swojej Bambu A1. Uwagi i decyzje:
- **Okno kamery nie trafiało w obiektyw.** Camera Module 3 Wide ma obiektyw w innym miejscu niż v2 (rysunek RP-008155: środek obiektywu 14,4 mm od krawędzi płytki po stronie otworów, czyli prawie w linii drugiego rzędu otworów). Słupki M2 zostają (płytka do nich pasuje); okno przesunięte z y 122 na **y 126,9** (6,15 mm od środka otworów w stronę złącza taśmy), powiększone do **Ø14** z fazą 1 mm od zewnątrz. Złącze taśmy w stronę +y (do maliny), jak dotąd.
- **Okienko napięcia XH-M609 nie było nad wyświetlaczem.** Wyświetlacz nie leży na środku modułu: ze zdjęć Piotra (skala z rozstawu otworów 35,6 × 50,6) jego środek jest 4,6 mm w lewo i 10,7 mm w dół od środka otworów. Okienko **17 × 25** na (177,9; 219,3).
- **Zasilanie maliny bez wtyczki micro-USB** (decyzja Piotra 15:18): między krawędzią maliny a ścianką jest ok. 20 mm, wtyczka z odgiętym kablem potrzebuje ok. 40. Zamiast powiększać puszkę: przewody z YJ-240505X do zacisków **5V i GND na nakładce GPIO** (piny 2/4 i 6). Puszka bez zmian, drukuje się tylko nowe wieczko.
- Ciasno między nakładką GPIO a XL4016 (ok. 7 mm) – przewody w górnym rzędzie zacisków wkładać przed przykręceniem XL4016.
- Przed całym wieczkiem można wydrukować `druk/pokrywa_probka_kamera_okienko.stl` (dwa fragmenty wieczka: kamera i okienko, kilkanaście minut) i przymierzyć.

## Puszka powiększona (11.12.2026, 15:25 – prośba Piotra, druk na jego Bambu A1)
Zastępuje obejście z zasilaniem przez zaciski GPIO – wtyczka micro-USB się mieści.
- **Góra puszki 276 → 291** (puszka 180 × 205 × 72,5 z nosem, wieczko 180 × 183 × 11,5 – A1 ma 256 × 256 × 256). Pas Livoxa zaczyna się najniżej na y 338, więc nic nie koliduje.
- **XL4016 (z kieszeniami WAGO) 15 mm wyżej** (y 250,5): między nakładką GPIO a XL4016 jest ok. 22 mm zamiast 7.
- **Malina 2 mm w prawo** (x 43), żeby wtyczka minęła słupek w lewym dolnym rogu.
- **Nos w dolnej ściance pod gniazdem micro-USB:** x 45–63, wystaje 22 mm w dół (do y 86), wysoki tylko do 22,5 mm nad płytą – mieści się pod baterią Parkside (leży od 23 mm na uchwycie) i obok uchwytu. Od krawędzi maliny do końca nosa ok. 43 mm (wtyczka z osłonką ok. 25 mm + łuk kabla).
- Te same 4 otwory w płycie, płyta z CNC bez zmian. Okno kamery i okienko XH-M609 jak w poprawce wyżej.
- Druk ok. 283 + 83 cm³ PETG.

## Puszka – wersja z 11.12.2026, 15:38 (zastępuje wersję z „nosem”)
Prośby Piotra: wtyczka micro-USB maliny ma się mieścić w środku puszki; wyłącznik po prawej, nad modułem XH-M609.
- **Puszka 180 × 201 × 72,5, wieczko 180 × 201 × 11,5** (góra puszki y 309, płyta sięga tam ok. 313). Bez wystających elementów. Druk ok. 294 + 91 cm³.
- **Malina na słupkach 20 mm** (ze stożkiem u podstawy), przesunięta o 20 mm w górę (x 43–128, y 151–207). Płytka jest teraz nad dachem kanału masztu (18,5 mm nad płytą), więc może nad niego zachodzić. **Od gniazda micro-USB do dolnej ścianki 40 mm** – wtyczka z osłonką i łukiem kabla mieści się w środku.
- Słupek (118; 192,5) jest pod maliną: zostaje tylko jego dół z nakrętką M4 (mocowanie do płyty), bez wkrętu pokrywy. **Nakrętkę M4 włożyć przed montażem maliny.** Lewy górny wkręt pokrywy przeniesiony nad kanał masztu (x 112), bo w rogu stoi XL4016. Pokrywa ma 6 wkrętów.
- **XL4016 + WAGO wyżej (środek y 271)** – od nakładki GPIO do XL4016 ok. 22 mm.
- **Wyłącznik w górnej ściance po prawej, x 182,5 – nad XH-M609** (oś 40,5 mm nad płytą, korpus nie dotyka modułu).
- Przyciski START/STOP wyżej (oś 57 mm nad płytą), nad nakładką GPIO. Szczelina karty SD przeniesiona na wysokość podniesionej maliny.
- Kanał masztu, otwór kabla Livoxa (x 134,5) i kabla baterii (y 172,5) bez zmian. Trytytki na maszcie na y 232/268/300 są teraz pod puszką – kabel Livoxa przypiąć wyżej, dookoła masztu i pasa.
- Okno kamery i okienko XH-M609 jak w poprawce wieczka (kamera i XH nie zmieniły miejsca).

## Napis na wieczku (11.12.2026, 17:10)
Na prośbę Piotra napis jest wyśrodkowany na wieczku (oś x 125) i ma drugi wiersz: „GOLlidar” (104 mm szer., y 173–189) i pod nim „www.goltech.pl” (84 mm, y 157–167). Oba wgłębione 0,8 mm, między oknem kamery a okienkiem XH-M609. Parametr `NAPISY_POKRYWY`.

## Układ wnętrza (11.12.2026, 17:13–17:15)
- **XH-M609 obrócony poziomo** (57 × 42, otwory 50,6 × 35,6), cyfry czytane normalnie, zaciski u góry – blisko wyłącznika. Środek (182; 262), płytka y 241–283, tuż pod korpusem wyłącznika (od y 284). Okienko 25 × 17 na (192,7; 257,4).
- **Przetwornica 5 V YJ-240505X przeniesiona pod malinę, w lewy dolny róg** (korpus x 70–116, y 114–146, słupki M3 na (66; 130) i (120; 130)). Wcześniej zasłaniała gniazda USB i Ethernet maliny; teraz po prawej stronie maliny jest ok. 45 mm wolnego na wtyczki (Ethernet Livoxa). Krótki przewód do gniazda micro-USB maliny (x 53,6).
- Stożki wysokich słupków XH nie wchodzą w kanał masztu (kanał docinany po dodaniu słupków).
- Kolizje sprawdzone w modelu (bryły modułów: malina + nakładka, wtyczka micro-USB z łukiem 38 mm, strefa 45 mm na wtyczki USB/Ethernet, XL4016, XH-M609, YJ, wyłącznik, kamera) – brak.

## Bez XL4016 (11.12.2026, 17:23 – decyzja Piotra)
- **XL4016 (12 V) usunięty.** Livox Mid-360S przyjmuje 9–27 V (karta produktu), bateria Parkside daje 16–21 V (odcięcie XH-M609 na 16 V). Zasilanie: bateria → bezpiecznik → wyłącznik → XH-M609 → Livox + YJ-240505X 5 V → malina.
- **Przetwornica 5 V YJ-240505X w lewym górnym rogu** (miejsce po XL4016), długością wzdłuż y: korpus x 40–72, y 245–291, słupki M3 6 mm na (56; 241) i (56; 295). Od nakładki GPIO do ucha przetwornicy ok. 21 mm. Pod maliną nic nie ma.
- **WAGO 221-415 przyklejane** na płaskie dno obok przetwornicy (pole x 76–97, y 228–302, przy kanale masztu). Kieszenie pod WAGO usunięte.
- Malina bez zmian: słupki 20 mm (w pierwszym wydruku było 5 mm). Przewiew w górnej ściance nad przetwornicą 5 V.

## Przetwornica 5 V YJ-240505X – dane z aukcji (Allegro, 11.12.2026 17:27)
Opis „Moduł PRZETWORNICY STEP-DOWN z gniazdem USB oraz wtykiem MicroUSB 5V 5A 8V-35V DC oraz USB C” (Piotr przysłał zrzuty):
- **wejście 8–35 V DC** (naklejka: IN 24/12 V; czerwony +, czarny −) → z wyjścia XH-M609 (bateria Parkside 16–21 V) pracuje z zapasem; **XL4016 12 V niepotrzebny** (Livox 9–27 V też prosto z XH-M609);
- wyjście 5 V, max 5 A, sprawność 92 %; trzy końcówki 5 V na przewodach 33 cm: wtyk USB-C, **wtyk micro-USB (do maliny)**, gniazdo USB-A;
- przewody zasilające 13 cm;
- **puszka 46 × 32 × 18 mm (63 mm z uszami), rozstaw otworów ok. 53 mm** – w modelu słupki zmienione z 54 na **53 mm** (pomiar Piotra i opis aukcji się zgadzają); wysokość 18 mm (było założone ≤ 26).
- Przewód 33 cm z wtykiem micro-USB biegnie z lewego górnego rogu do gniazda maliny (x 53,6, y 151) – nadmiar zwinąć i przypiąć trytytką; nieużywane końcówki (USB-C, gniazdo USB) można odciąć i zaizolować albo zwinąć.
- Na wejściu Livoxa osobny bezpiecznik ok. 1 A (Livox ok. 6,5 W ≈ 0,35 A przy 18 V).

## Kabel baterii od tyłu płyty (11.12.2026, 17:29)
Piotr chce, żeby kabel baterii nie był widoczny z wierzchu. Bez wiercenia – przez otwory ażuru już wyciętej płyty (`CNC_plyta_Al3.dxf`, wersja zamówiona 3.12, commit 852fd42):
- wyjście przy baterii na tył płyty: ażur **Ø26 (174,5; 77,2)** – na prawo od uchwytu baterii, częściowo pod jego krawędzią – albo **Ø14 (201; 102,3)** tuż pod puszką;
- po tylnej stronie płyty w górę;
- wejście do puszki: ażur **Ø26 (191; 220,1)** pod puszką + **otwór Ø14 w dnie puszki** w tym samym miejscu (`KABEL_DNO`) – w środku obok XH-M609, nad nim nic nie stoi.
- Na tyle płyty kabel leży między płytą a panelem szelek – lepiej dwa cienkie przewody silikonowe niż gruby okrągły; przypiąć trytytkami przez ażur. Otwór w prawej ściance (y 172,5) usunięty 11.12 17:57 – niepotrzebny.

## Diody NAGRYWA / STOP (11.12.2026, 17:30–17:52)
- Oprawki Piotra: dioda 5 mm, gwint oprawki Ø7,5 → **2 otwory Ø7,7 w lewej ściance pod przyciskami** (y 140 i 175, oś 42,5 mm nad płytą, 14 mm pod osią przycisków): zielona pod START, czerwona pod STOP.
- Podłączenie: GPIO → rezystor 330 Ω → anoda (dłuższa nóżka), katoda → GND. **Zielona GPIO13 (pin 33), czerwona GPIO19 (pin 35), GND pin 34 / 39.** Diody czerwona / żółta / zwykła zielona (ok. 2 V) – 220–330 Ω; niebieska / biała – 47–100 Ω. Diody „12 V” z wbudowanym rezystorem z 3,3 V nie zaświecą.
- `skan_web.py` (`watek_diody`, opcje `--dioda-zielona 13 --dioda-czerwona 19`, -1 wyłącza): zielona ciągle = nagrywa i LiDAR daje dane, miga szybko = nagrywa, ale brak danych z LiDAR-u > 2 s; czerwona ciągle = nie nagrywa (gotowy), 3 mignięcia = właśnie zatrzymano; po starcie programu obie mrugają raz (test).

## Kamera w literze „O” (11.12.2026, 17:53)
- Napis „GOLlidar” 134 mm (środek (125; 214)), „www.goltech.pl” 96 mm pod nim (środek (125; 193)). **Oś obiektywu w środku „O” (91,2; 213,75)**, okno Ø14 bez fazy – z litery zostaje wgłębiony pierścień ok. 3,4 mm wokół obiektywu.
- Słupki M2 kamery liczone od `KAM` (płytka 25 × 23,86, złącze taśmy w stronę +y, do maliny). Kamera wisi pod wieczkiem nad nakładką GPIO (ok. 15 mm odstępu), z nikim nie koliduje (sprawdzone w modelu).
- Próbka `druk/pokrywa_probka_kamera_okienko.stl` obejmuje nowe miejsce kamery i okienko XH-M609.

## XH-M609 1 cm niżej (11.12.2026, 17:59)
Środek (182; 252), płytka y 231–273; okienko w wieczku (192,7; 247,4). Do wyłącznika ok. 11 mm, do napisu ok. 20 mm.

## Mostki na trytytki i malina na M3 (11.12.2026, 18:05)
- **12 mostków na trytytki** w miejscach zaznaczonych przez Piotra (`MOSTKI`): wokół dachu kanału masztu (6, na dachu), przy gnieździe USB/Ethernet maliny, przy otworze kabla baterii, obok XH-M609, przy GPS i pod kamerą. Mostek 10 × 5 mm, przelot 6 × 2,5 mm (trytytki do ok. 5 mm szer.); kabel leży wzdłuż mostka, trytytka przechodzi pod nim w poprzek. Przeloty sprawdzone w modelu – drożne.
- **Malina przykręcana M3** (Piotr rozwiercił otwory): w słupkach otwory Ø2,5 gł. 10 pod wkręt M3 × 10 do plastiku (było Ø2,1 pod M2,5).

## Przyciski i diody wyżej na lewej ściance (11.12.2026, 18:09)
START y 255, STOP y 290 (osie 57 mm nad płytą), diody pod nimi (42,5 mm). Na rysunku z góry nakładają się na przetwornicę 5 V, ale są ok. 22 mm nad nią (przetwornica do 29,5 mm nad płytą, dół przycisku ok. 51,5) – w modelu bez kolizji. Szczelina karty SD bez zmian (przy malinie).

## Kamera złączem taśmy w dół (11.12.2026, 18:12)
Kamera obrócona o 180°: złącze taśmy w stronę −y (do gniazda CSI maliny, które jest pod kamerą) – krótka prosta taśma, obraz od razu prosty. Obiektyw dalej w środku „O” (91,2; 213,75), słupki M2 przesunięte: (80,7/101,7; 213,7/226,2). W `skan_web.py` domyślnie `--kamera-obrot 0` (było 180 dla starej puszki). Po przeniesieniu kamery trzeba powtórzyć kalibrację kamera–Livox (szachownica).
**Montaż: złącze taśmy kamery w stronę dolnej ścianki (do maliny).** Obrócona odwrotnie kamera trafi obiektywem 12 mm obok okna.

## Kamera – sprawdzenie z rysunkiem i pomiarem Piotra (11.12.2026, 18:17)
Piotr przysłał rysunek wymiarowy CM3 Wide i zdjęcia suwmiarki: płytka ok. 25 × 23,9, obudowa obiektywu 10,8 × 10,8, 4 mm od krawędzi ze złączem taśmy; środek obiektywu 9,46 mm od tej krawędzi, w osi pary otworów bliższej złączu i w połowie między otworami lewo–prawo (21 mm). Model (`KAM`, `KAM_OTW`, złącze w stronę −y) zgadza się z tym – bez zmian.

## Podest pod WAGO (11.12.2026, 18:23)
Pole WAGO (x 76–97, y 228–302) podniesione: podest 26 mm nad dnem (przetwornica 5 V kończy się na 24 mm). WAGO przyklejane na wierzch podestu; nad nim do wieczka 44 mm. Podest pełny – wypełnienie ustawia slicer.

## Stolik pod WAGO (11.12.2026, 18:25)
Przewody YJ-240505X wychodzą z długiego boku (zdjęcie Piotra). Podest zamieniony na stolik: blat 3 mm na 26 mm, nóżki 4 × 4 w rogach + jedna środkowa od strony kanału; pod blatem 23 mm pusto na przewody. **Przetwornicę montować przewodami w prawo (w stronę stolika)** – od lewej ścianki jest tylko 2 mm.

## Kieszenie na GPS i antenę (11.12.2026, 18:29)
Wymiary z pomiarów Piotra: GPS ATGM336H ok. 13,4 × 15,7 (grubość z IPEX ok. 5), antena ceramiczna ok. 22 × 7 × 6,5. Tacki na dnie usunięte (antena patrzyłaby poziomo do tyłu). Dwie kieszenie od środka na **górnej ściance** (na plecach u góry – antena widzi niebo przez PETG), wsuwane od strony wieczka: tył = ścianka, boki, wąskie wargi z przodu, półka na dole z wycięciem 6 mm na przewód / IPEX.
- antena: środek x 183,5 (nad wyłącznikiem), 63,5–71 mm nad płytą – **ceramiką (białą stroną) do ścianki**;
- GPS: środek x 158 (między kanałem masztu a wyłącznikiem), 47,5–63,5 mm nad płytą – **złączem IPEX w dół**, piny (VCC…PPS) do góry.
Sprawdzone w modelu: wnętrza kieszeni i droga wsuwania wolne, bez kolizji z wyłącznikiem i XH-M609.

## Jedna zamknięta kieszeń na GPS + antenę (11.12.2026, 18:32 – zastępuje dwie otwarte)
Na górnej ściance od środka, x 121–162 (między słupkiem wkrętu pokrywy x 112 a wyłącznikiem), 48,5–70 mm nad płytą, głębokość 7,2; pełne ścianki, otwarta tylko od góry (wsuw od wieczka, warga pokrywy ją przykrywa). W środku: **antena z lewej (22,8 mm), ceramiką do ścianki**; próg 8 mm; **GPS z prawej (17 mm), złączem IPEX w dół** – stoi na dwóch półkach 3 mm, pod nim miejsce na IPEX i przewód anteny. Nad otworem kabla Livoxa, bez kolizji (sprawdzone w modelu).

Wcięcie U na przewody (11.12, 18:34): w przedniej ściance kieszeni nad GPS, 8 mm szer., 8 mm głębokie, dno zaokrąglone.

## Pionowa ścianka pod WAGO (11.12.2026, 19:31 – zamiast stolika)
Ścianka x 96–99,5 (zlana ze ścianką kanału masztu), y 228–302, 42 mm nad dnem. WAGO 221-415 przyklejane **pionowo na jej lewej stronie** (od strony przetwornicy). Między przetwornicą a WAGO ok. 15 mm na przewody. Bez kolizji z kamerą i przyciskami (sprawdzone w modelu).

## Prowadnice czujnika SHT40 (11.12.2026, 20:48)
Piotr zmierzył płytkę suwmiarką: szerokość ok. 12,5 mm (było założone 16 – rowki za szeroko). Prowadnice przerobione (`SHT_PLYTKA = (12.5, 1.6)`): rowki 1,5 mm głębokie, luz 0,3 mm na stronę i 0,2 mm na grubość; płytka wsuwana od góry, otworami montażowymi w dół. Płytka 12,5 × 1,6 wchodzi, 13,5 już nie.

## Wykaz śrub i wkrętów (15.12.2026)
Stan konstrukcji z 11.12 (bez XL4016, malina na M3, osłona Livoxa od spodu, nóżki).
| Gdzie | Śruba / wkręt | Szt. | Nakrętka |
|---|---|---|---|
| maszt → płyta | M5 × 12 stożkowa (od pleców, otwory sfazowane) | 3 | M5 zwykła + klej do gwintów (samokontrująca weszłaby tylko ok. 4 mm; M5 × 16 dotknęłaby dachu kanału puszki 13 mm) |
| pas Livoxa → maszt | M5 × 16 (łeb walcowy/imbus) – M5 × 12 za krótka na 5 + 3 mm + samokontrującą | 2 | M5 samokontrująca |
| uchwyt baterii → płyta | M5 stożkowa, długość wg grubości dna uchwytu (płyta 3 + dno do pogłębienia Ø10 + nakrętka) | 2 | M5 w pogłębieniach uchwytu |
| puszka → płyta | M4 × 16 stożkowa | 4 | M4 zwykła w kieszeniach słupków |
| nóżki | M4 × 12 (docisk) | 2 | M4 zwykła, wsuwana z boku |
| Livox → półka pasa (przez osłonę) | M3 × 10 (bez osłony M3 × 6) | 4 | gwint w Livoxie |
| malina | wkręt M3 × 10 do plastiku | 4 | – |
| wieczko | wkręt M3 × 10 do plastiku | 6 | – |
| XH-M609 | wkręt M3 × 8 do plastiku | 4 | – |
| YJ-240505X | wkręt M3 × 8 do plastiku | 2 | – |
| kamera | wkręt M2 × 6 do plastiku | 4 | – |
Razem: M5 – 3 stożk. × 12, 2 stożk. (uchwyt), 2 × 16, nakrętki 7; M4 – 4 stożk. × 16, 2 × 12, nakrętki 6; M3 – 4 × 10 do Livoxa; do plastiku M3 × 10 – 10, M3 × 8 – 6, M2 × 6 – 4. Wkręty M3 do plastiku można zastąpić blachowkrętami 2,9 × 9,5.
