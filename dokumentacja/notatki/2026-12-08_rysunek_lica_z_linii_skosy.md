# Rysunek DXF „jak od kreślarza” – lica z linii ścian, proste izolinie skosów (noc 7/8.12.2026)

Piotr (23:44–23:45): zgoda na samodzielną analizę 6 punktów usprawnień rysunku ścian, wdrażać to, co daje efekt;
potem typować kolejne usprawnienia, testować, pozytywne wdrażać. Zgoda na repo potwierdzona w rozmowie.
Notatka w repo, bo projekt Claude „LIDAR” jest pełny (3,9 MB przy limicie 2,0 MB – przez DXF domu).

## Sprostowanie
Rysunek ze ścianami jako figurami (dwa lica, jedna grubość, narożniki, drzwi ze skrzydłem, wymiary, opisy) JUŻ ISTNIAŁ:
`l2/l2_rysunek.py` (przycisk rysunku w przeglądarce → rysunek.dxf). Punkty 1, 3, 4, 6 z listy z 23:43 nie były więc do
napisania od zera, tylko do poprawienia.

## Miara
Wzorzec = obrysy pomieszczeń z projektu domu (DXF, warstwa Z_POWIERZCHNIE). Liczone lokalnie w sesji na plan.json testów
1 i 3 pobranych z Della (skrypt w repo: `l2/l2_rys_ocena_wzorzec.py`; wzorzec.json nie jest w repo – rzut domu nie idzie na Dell).
Do miary tylko pokoje zgodne z projektem: poddasze – Pokój 1, 2, 3, Gabinet, Pralnia, Łazienka; parter – WC, Kotłownia,
Wiatrołap. Parter jest wykonany inaczej niż w projekcie (11 pomieszczeń zamiast 7), sypialnia/garderoba/przedpokój też.
Projekt ≠ pomiar: ścianki działowe w skanie mają ok. 10 cm (projekt 15), ścianka kolankowa ok. 12–15 cm bliżej wnętrza.

## Co znalazłem i zmieniłem (GOLlidar `mapowanie` 1c8175d + ab591d2, WDROŻONE na Dellu 7.12 23:59)
1. **Lica pomieszczeń z linii ścian rzutu zamiast z histogramu punktów** (`lico_linie`, `linie_w_ukladzie`).
   Dotąd lico = „pierwszy gęsty pas punktów od wnętrza” – łapał meble, listwy i szum, pokoje wychodziły za małe.
   - błąd położenia krawędzi (śr.): parter 10,4 → 4,7 cm, poddasze 9,6 → 5,5 cm (mediana 7 → 4 cm);
   - powierzchnia pokoi wobec projektu: −10,9 → −3,5 % (parter), −7,3 → −2,6 % (poddasze);
   - suma: test 3 parter 122,1 → 130,5 m², poddasze 128,7 → 135,1 m² (projekt 138,9); test 1 127,4 → 134,5; test 7 126,0 → 131,5.
   - poddasze testu 3: Gabinet 23,84 (projekt 23,79), Pokój 1 19,75 (20,13), Pokoje 2/3 20,81 i 20,60 (21,00).
2. **Grubość ściany:** lico dobrze pomierzone zostaje na miejscu, drugie z odsunięcia (`L2_RYS_GRUB=pewne`); cienka
   ścianka z jedną linią na oba lica – grubość z rozkładu punktów w poprzek (`grubosc_pkt`, `L2_RYS_GRUB_PKT`).
3. **Skosy:** izolinie 1,40 / 2,20 m jako proste (mediana konturu w pokoju), opis „Af … / Pu …”, w rysunek.json
   `pow_uzytkowa_m2` (PN-ISO 9836:1997: 100 / 50 / 0 %). Pu 4 dużych pokoi wobec projektu: błąd śr. 4,0 → 2,2 %.
Stare zachowanie: `L2_RYS_LINIE=0 L2_RYS_GRUB=os L2_RYS_GRUB_PKT=0 L2_RYS_SKOSY=0`.

## Sprawdzone i odrzucone / bez efektu
- Lico z linii + dociągnięcie do punktów (`L2_RYS_LINIE_PKT=1`): wraca błąd do środka (8–9 cm) – wyłączone.
- Węższy zasięg szukania linii na zewnątrz (+8 cm zamiast +20): gubi lica (Gabinet, Pokój 3 po −20 cm) – zostaje +20.
- Szersze scalanie lic w jedną linię (`L2_RYS_TOL` 8–12 cm, `L2_RYS_ODST` 3–4 m): liczbowo bez zmian – zostaje 5 cm / 1,5 m.
- Bez wspólnej grubości (`L2_RYS_GRUB=nie`): bez poprawy.

## Niesprawdzone / słabe miejsca
- Wynik oceniony na JEDNYM domu, na rysunkach kontrolnych i liczbach; nie oglądany w przeglądarce ani w CAD.
- Ścianki 6–8 cm tam, gdzie skan pokazuje ok. 10 cm; jedna ściana parteru (ok. 22 cm w liniach) wyszła 6 cm.
- Obrys zewnętrzny ma drobne uskoki (lica zewnętrzne pokoi różnią się o kilka cm); grubość ścian zewnętrznych jest
  podawana ręcznie (40 cm) – skaner z wnętrza jej nie widzi.
- Pokój 5 poddasza bez prostej izolinii (kontur zbyt poszarpany); w pokojach bez linii 1,40 m Pu liczone tylko z 2,20 m.
- Rysunek bierze ręczne poprawki pomieszczeń, jeśli są (test 3 poddasze: stara poprawka łączy 3 pokoje – do „reset”).

## Kolejne usprawnienia – wytypowane, jeszcze nie testowane
1. Grubość ścian zewnętrznych z głębokości ościeży okien (z chmury) i z nagrań z zewnątrz (testy 4–7); wzorzec: projekt domu.
2. Prosty obrys zewnętrzny: jedno lico na elewację.
3. Cienkie ścianki: dwa szczyty rozkładu punktów zamiast szerokości pasa.
4. Wyprostowany obrys pokoju prosto z linii ścian (dziś z rastra + prostowanie) – mniej uskoków.
5. Wymiary kontrolne z dalmierza jako ostateczna miara (projekt domu nie jest pomiarem).

## Dopisek 8.12, 00:13–00:45 – testy czterech kolejnych usprawnień (Piotr: „rób, testuj 1–4”)
| nr | próba | wynik | decyzja |
|---|---|---|---|
| 1 | grubość ścian zewnętrznych z danych | w plan.json nie ma lica zewnętrznego: chmura jest przycinana do obrysu budynku, także w nagraniach „zewnątrz” 6 i 7; za licem wewnętrznym widać tylko linie 17–22 cm dalej, długości okna (rama okna we wnęce) | **niewykonalne z obecnych danych** |
| 2 | elewacja = jedno lico (`L2_RYS_ELEW`, krawędzie zewnętrzne o rozrzucie do 10 cm na wspólną współrzędną) | narożników obrysu: test 3 poddasze 12 → 4, test 1 6 → 4, test 7 bez zmian; błąd krawędzi parter 4,7 → 4,4 cm, poddasze 5,5 → 5,8 cm | **wdrożone, domyślnie 0,10 m** (0 = wyłączone) |
| 3 | cienkie ścianki z dwóch szczytów rozkładu punktów (`L2_RYS_2SZCZYTY=1`) | ścianka Pokój 2/3: 8 → 10 cm (zgodnie ze skanem), ale błąd krawędzi poddasza 5,5 → 6,8 cm i jedna ściana 19 → 26 cm | **odrzucone, wyłączone** |
| 4 | prostszy obrys pokoju (`L2_RYS_MINB`: najkrótszy zostawiany uskok 25 / 40 / 55 / 70 cm) | 40 i 55 cm identycznie; 25 i 70 cm wyraźnie gorzej (poddasze 9,0 i 17,3 cm) | **bez zmian (40 cm)** |
Do pkt 1 – co by pozwoliło mierzyć grubość ścian zewnętrznych: (a) wymiar zewnętrzny budynku podany ręcznie (taśma / dalmierz)
→ grubość = (zewnętrzny − wewnętrzny) / 2; dla domu: obrys pokoi ze skanu 18,48 × 8,37 m, projekt 19,5 × 8,9 m → ok. 51 i 27–46 cm;
(b) jedno nagranie: wnętrze + wyjście drzwiami + obejście + powrót, z rzutem liczonym z chmury nieprzyciętej do obrysu.
Uwaga do pkt 2: prawdziwe uskoki elewacji mniejsze niż 10 cm zostaną wyrównane.

## Dopisek 8.12, 07:55–08:05 – „Połącz” nie łączyło (test 6)
Piotr połączył pomieszczenia id 1 i 4 (test 6); wynik: jedno pomieszczenie 3,55 m² i biała plama, ściana między nimi została.
Przyczyna: `policz_kond` dla połączonych części wycinał komórki ścian, zostawały dwie rozłączne plamy, a `opis_pom` brał
tylko największy kontur. Poprawka (1526f97, wdrożona 08:01): kawałki domknięcia (ściany, drzwi) stykające się z co najmniej
dwiema częściami wchodzą do pomieszczenia; pole `polaczone`; ocena „części nie stykają się…”, gdy są dalej niż ok. 1,2 m.
Przeglądarka: linie ścian z automatu wewnątrz połączonego pomieszczenia są ukryte (jak w obrysowanych ręcznie).
Sprawdzone na danych testu 6: połączone 7,52 m², suma 136,0 m². Nie oglądane w przeglądarce.
