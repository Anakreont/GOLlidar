# Nosidło plecowe: płyta zamiast skrzynki Yato (wersja 1, 3.12.2026)

Generator: `python3 nosidlo.py` (numpy, shapely, ezdxf, manifold3d, matplotlib). Wszystkie wymiary są na górze skryptu.

| Plik | Co to jest |
|---|---|
| `plyta_plecy.dxf` | płyta 250 × 300, Al 3 mm – do CNC. Warstwy: KONTUR, SZCZELINY (pasy szelek), OTWORY (montażowe), AZUR (odciążenie), OPIS |
| `pas_livox.dxf` | rozwinięcie pasa 80 × 4 pod Livoxa, warstwa GIECIE = oś gięcia |
| `nosidlo_plyty.dxf` | obie blachy na jednym arkuszu |
| `puszka.stl`, `puszka_pokrywa.stl` | puszka 180 × 92 × 33 na malinę, przetwornicę, kamerę, GPS i czujnik temperatury (druk PETG/ASA, bez podpór) |
| `nosidlo_rysunek.png`, `puszka_uklad.png`, `nosidlo_3d.png`, `nosidlo_bok.png` | rysunki |

## Płyta (widok od strony sprzętu, (0,0) = lewy dolny róg)
- Szczeliny pasów jak na rysunku Piotra: 5 × 40 mm, 20 mm od boków, osie na 25 i 275 mm (pasy szelek co 250 mm), naroża R1,5 (frez ≤ Ø3).
- Pas Livoxa: 4 × Ø5,5 na (101; 212), (149; 212), (101; 288), (149; 288) – zgodne z szablonem pasa (12 i 88 mm od dołu, rozstaw 48).
- Uchwyt baterii Parkside: 2 × Ø5,5 na (107,5; 55) i (142,5; 55) – bateria wsuwana poziomo, z boku.
- Puszka: 4 × Ø4,5 na (50; 102), (200; 102), (50; 206), (200; 206).
- Wszystkie otwory montażowe fazować od strony pleców pod łby stożkowe (M5 i M4), żeby tył był gładki. Nakrętki M5 uchwytu baterii wchodzą w jego pogłębienia Ø10.
- Ażur: 36 otworów Ø26 i Ø14, mostki min. 5 mm, 9 mm od krawędzi, 15 mm od szczelin; pod pasem Livoxa pełna blacha. Masa 416 g (pełna 522 g).

## Pas Livoxa
- Rozwinięcie 80 × 275,9; gięcie **125° do tyłu (od pleców)**, promień wewnętrzny 8 mm, oś gięcia 180,5 mm od dołu. Półka opada 35° do tyłu, Livox stoi na jej górnej stronie pochylony 35° do tyłu.
- Dlaczego nie 55° do przodu jak w starym szablonie: tam pas był na głębokiej skrzynce; przy cienkiej płycie półka weszłaby ok. 7 cm nad kark.
- Stary szablon `../szablon_wiercenia_livox_A4.pdf` (gięcie 55°, długość 260,4) dotyczy skrzynki – otwory M6/M3 od dołu pasa do gięcia są te same, zmienia się tylko gięcie i położenie otworów M3 (209,9 i 257,9 mm od dołu).
- Środek optyczny Livoxa wypada ok. 94 mm nad górną krawędzią płyty i 84 mm za nią. Wyżej = dłuższy odcinek prosty (`PAS_PROSTY`).

## Puszka
Wnętrze 174 × 86 × 28. Malina 3B+ na słupkach 5 mm (wkręty M2,5), karta SD dostępna przez szczelinę w lewej ściance; przetwornica YJ-240505X (2 × M3); kamera Camera Module 3 Wide w pokrywie (okno Ø13, 4 × wkręt M2, płytka złączem taśmy do góry – obraz obrócić o 180° w programie); tacki GPS ATGM336H i anteny; komora czujnika SHT40 w prawym dolnym rogu, oddzielona ścianką, z żaluzjami na zewnątrz; wyłącznik Ø12 w górnej ściance; wycięcia na kabel Ethernet Livoxa i zasilanie w prawej ściance; pokrywa 4 × M3. Do płyty 4 × M4 przez łapy.
Livox zasilany prosto z baterii (9–27 V), przetwornica tylko dla maliny.
