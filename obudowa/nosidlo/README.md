# Nosidło plecowe: płyta zamiast skrzynki Yato (wersja 1, 3.12.2026)

Generator: `python3 nosidlo.py` (numpy, shapely, ezdxf, manifold3d, matplotlib). Wszystkie wymiary są na górze skryptu.

| Plik | Co to jest |
|---|---|
| `CNC_plyta_Al3.dxf`, `CNC_pas_livox_Al3.dxf` | **do zamówienia cięcia** (np. sklep.nesta.pl): jedna część w pliku, same kontury (LINE/ARC/CIRCLE), bez tekstów i linii gięcia |
| `plyta_plecy.dxf` | płyta 250 × 300, Al 3 mm – do CNC. Warstwy: KONTUR, SZCZELINY (pasy szelek), OTWORY (montażowe), AZUR (odciążenie), OPIS |
| `pas_livox.dxf` | rozwinięcie pasa 80 × 4 pod Livoxa, warstwa GIECIE = oś gięcia |
| `nosidlo_plyty.dxf` | obie blachy na jednym arkuszu |
| `zatyczka_profilu.stl` | zatyczka górnego końca profilu 30 × 30 |
| `puszka.stl`, `puszka_pokrywa.stl` | puszka 180 × 92 × 33 na malinę, przetwornicę, kamerę, GPS i czujnik temperatury (druk PETG/ASA, bez podpór) |
| `nosidlo_rysunek.png`, `puszka_uklad.png`, `nosidlo_3d.png`, `nosidlo_bok.png` | rysunki |

## Płyta (widok od strony sprzętu, (0,0) = lewy dolny róg)
- Płyta **250 × 315** (było 300 – wydłużona, żeby szczeliny 50 mm miały osie co 255 mm jak pasy szelek). Szczeliny pasów **6 × 50 mm** (pas szelek 40 mm), 19,5 mm od boków, y 5…55 i 260…310 (osie co 255 mm).
- Maszt: 3 × Ø5,5 w osi płyty (x = 125) na y = 214, 250, 286 – śruby stożkowe M5 × 10 w nitonakrętki profilu 30 × 30.
- Uchwyt baterii Parkside: 2 fasolki M5 (szer. 5,5) na y = 55, rozstaw osi od 23 do 35 mm (model STL ma 35, Piotr zmierzył na swoim uchwycie 23–24) – pasuje w obu przypadkach.
- Puszka: 4 × Ø4,5 na (50; 102), (200; 102), (50; 206), (200; 206).
- Wszystkie otwory montażowe fazować od strony pleców pod łby stożkowe (M5 i M4), żeby tył był gładki. Nakrętki M5 uchwytu baterii wchodzą w jego pogłębienia Ø10.
- Ażur: 36 otworów Ø26 i Ø14, mostki min. 5 mm, 9 mm od krawędzi, 15 mm od szczelin; pod pasem Livoxa pełna blacha. Masa 416 g (pełna 522 g).

## Maszt, pas Livoxa i kabel (stan 3.12.2026, 22:55)
- Pomiar Piotra: górna krawędź płyty nosidła 150 cm od ziemi, wzrost 178 cm. Środek optyczny Livoxa ok. 186 cm (8 cm nad głową), góra czujnika ok. 189 cm.
- **Maszt: profil zamknięty Al 30 × 30 × 2, długość 283 mm** (wnętrze 26 × 26 – przejdzie wtyk M12), w osi płyty od 203 mm (tuż nad puszką).
  - Do płyty: 3 × nitonakrętka M5 (otwór Ø7) w przedniej ściance, 11, 47 i 83 mm od dołu profilu; śruby M5 × 10 stożkowe od pleców.
  - Pod pas: 2 × nitonakrętka M5 w tylnej ściance, 10 i 50 mm od góry profilu.
  - Otwór Ø20 na kabel (przelotka) w tylnej ściance, **120 mm od dołu profilu**.
  - Góra: zatyczka `zatyczka_profilu.stl`.
- **Pas Livoxa (CNC, Al 3 mm AW-5754), rozwinięcie 30/80 × 308,8, gięcie o 55° DO PRZODU (półka nad maszt, wznosi się 35° do przodu, Livox pochylony 35° do tyłu), oś gięcia 219,4 mm od wąskiego końca, R wewn. ok. 8.** Wąska część 30 mm z rzędem 14 otworów Ø5,5 co 10 mm (8…138 mm) – regulacja wysokości −50…+40 mm (pas przykręcony przez 2 otwory oddalone o 40 mm do nitonakrętek). Poszerzenie 150…205 mm do 80, Livox 4 × Ø3,4 na 242,8 i 290,8.
- Odległość pasa/czujnika od głowy (model, głowa jako elipsoida): ok. 6 cm pas, ok. 9 cm czujnik – przy mocnym odchyleniu głowy do tyłu może dotknąć.
- **Kabel**: złącze Livoxa w stronę gięcia (w dół-do tyłu), kabel łukiem R ≥ 60 (odstaje ok. 6,5 cm za masztem, poza polem widzenia) do otworu Ø20, w profilu w dół, z dołu profilu przez wycięcie w górnej ściance puszki. Wtyk M12 przeciągnąć przed zakuciem nitonakrętek.

## Puszka
Wnętrze 174 × 86 × 28. Malina 3B+ na 4 słupkach 5 mm (wkręty M2,5 wkręcane w słupki albo mufki M2,5), karta SD dostępna przez szczelinę w lewej ściance; przetwornica YJ-240505X (2 × M3); kamera Camera Module 3 Wide w pokrywie (okno Ø13, 4 × wkręt M2, płytka złączem taśmy do góry – obraz obrócić o 180° w programie); tacki GPS ATGM336H i anteny; komora czujnika SHT40 w prawym dolnym rogu, oddzielona ścianką, z żaluzjami na zewnątrz; wyłącznik Ø12 w górnej ściance; kabel Livoxa z masztu przez wycięcie w górnej ściance, zasilanie przez wycięcie w prawej ściance; pokrywa 4 × M3. Do płyty niewidocznie: te same 4 słupki mają od spodu mufki wtopione M4 (Ø5,6 × 8), śruby M4 × 10 stożkowe od pleców przez płytę – otwory płyty (41,5; 114,5), (181,5; 114,5), (208,5; 161,5), (118; 192,5); bez zewnętrznych łap. Malina na y 131–187.
Livox zasilany prosto z baterii (9–27 V), przetwornica tylko dla maliny.
