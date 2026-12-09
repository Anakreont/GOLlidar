# Livox Mid-360S – upadek i pęknięta kopułka (8.12.2026, ok. 13:56)

Piotr: czujnik spadł, pękła plastikowa kopułka (okno optyczne); czujnik działa. Rozważa klejenie; znalazł na AliExpress
„DJI Matrice 400 / Mid-360S / T100 – osłona na laserowy radar, oryginalna, nowa” za 120,99 zł (dostawa 16–29.12).
Kontakt Livox: cs@livoxtech.com, formularz livoxtech.com/contact. Gwarancja upadku nie obejmuje.
Rady: nie kleić cyjanoakrylem (nalot; kopułka prawdopodobnie z PMMA), ewentualnie klej UV punktowo w szczelinę; najpierw pomiar.

## Pierwsze porównanie surowych danych (livox.bin, rozkład w układzie czujnika, siatka azymut 20° × elewacja 10°)
| nagranie | punktów z odbiciem | uwagi |
|---|---|---|
| 13:08 test 7 (przed) | 84,9 % | udział punktów równy we wszystkich azymutach (6–15 ‰ na pole); niska pewność ≤ 8 % |
| 13:52 szachownica (przed) | 78,4 % | równo; bliskie odbicia (< 0,5 m) po stronie az −180…−60 (operator); niska pewność ≤ 5 % |
| 13:57 (po upadku, 38 MB) | **53,1 %** | **az +100…+140: prawie brak punktów na wszystkich elewacjach (0–3 ‰ zamiast 8–10), reszta to odbicia < 0,5 m**; az −180…−120 i +140…+180, elewacja > 10°: 20–58 % punktów z niską pewnością (przed: 1–3 %) |
IMU: |acc| 9,79 / 9,77 / 9,81 – bez widocznej zmiany.
Zastrzeżenie: nagrania nie były robione w tych samych warunkach (trzymany w ręku, różne otoczenie) – wycinek bez punktów
może też oznaczać przedmiot tuż przy czujniku. Do rozstrzygnięcia: 60 s nieruchomo na środku pokoju, nic bliżej niż 1 m,
oraz gdzie jest pęknięcie względem złącza. Skrypt analizy był jednorazowy (zadanie lidar_kopulka w SQ9GOL, usunięte).

## Dopisek 8.12, wieczór: osłona wersja 3 – przykręcana od spodu do półki (prośba Piotra)
- Piotr kupił drukarkę Bambu Lab A1 (pole 256 mm), drukuje sam.
- `obudowa/oslona_livox/oslona_podstawa.py`: płytka 3 mm POD półką aluminiową, te same 4 śruby M3 (36 × 48) przez płytkę i półkę w gwint czujnika (M3 × 10 → 4 mm w gwincie). Trzy słupki: lewy, prawy, przedni (wolny koniec półki); od strony złącza nic. Od ok. 42 mm ukośnie 45° do krążka nad kopułką, odstęp od kopułki 3,5 mm, druk płytką na stole bez podpór.
- Wynik: 25 cm³ (ok. 32 g PETG), gabaryt 69 × 79 × 83 mm; zasłonięte kierunki 4,8 % (−7°) … 5,2 % (0°) … 12,3 % (52°) – mniej niż wersja 2 na pierścień (8,3 … 16,1 %); luz od korpusu 0,7 mm, brak kolizji z modelem producenta i półką.
- Nie sprawdzone na sprzęcie: luz 0,7 mm przy rzeczywistej półce po gięciu, wytrzymałość. Najpierw druk przymiarki (płytka + 18 mm słupków).

## Dopisek 8.12, 18:30: nóżki nosidła wsuwane na blachę (pomysł Piotra)
- `obudowa/nosidlo/nozka.py` → `druk/nozka_lewa.stl`, `druk/nozka_prawa.stl`, `nozka_rysunek.png`. Bez wiercenia: szczelina 3,3 mm wycięta rzeczywistym obrysem płyty (dolna krawędź to łuk), nóżki lustrzane, na x 32–52 i 198–218 (między szczeliną pasa a baterią).
- Płyta stoi pochylona 8° w stronę sprzętu (tak odczytałem „pochylenie na zewnątrz” z rysunku Piotra – do potwierdzenia). Belka 190 mm przed płytę, pięta 30 mm za; warga od pleców 4 mm do 58 mm, od sprzętu 10 mm tylko do 19 mm (pod uchwytem baterii i opaskami kabla); śruba dociskowa M4 × 12 z nakrętką wsuwaną z boku.
- 77 g PETG na nóżkę, 220 × 66 × 20 mm, druk na boku bez podpór. Nie sprawdzone na sprzęcie: pasowanie do krawędzi, czy warga od pleców nie koliduje z pasem szelek i nie uwiera, stateczność boczna (rozstaw ok. 17 cm).

## Dopisek 9.12: osłona wersja 4 – cienkie łuki drukowane na płasko (pomysł Piotra wg aluminiowego uchwytu z AliExpress)
- `obudowa/oslona_livox/oslona_luki.py`: dwa łuki 2,4 × 10 mm (promień wewn. 48 mm) na przekątnych czujnika, skrzyżowane u góry na wcięcie, drukowane na płasko (warstwy wzdłuż łuku). Podstawa: płytka 3 mm pod półką (4 × M3 × 10 czujnika) + 4 gniazda poza półką, stopy przetykane M3 × 14 z nakrętką.
- Wynik z modelu: ok. 34 g PETG, 96 × 96 × 89 mm, zasłonięcie 3,3 % (−7°) … 3,8 % (0°) … 9,6 % (52°) (wersja 3: 4,8 … 12,3 %), odstęp od kopułki 8,3 mm (wersja 3: 3,5), bez kolizji z modelem czujnika i półką. Gniazda wystają ok. 11 mm przed czujnik w stronę głowy.
- Nie sprawdzone na sprzęcie. Piotr ma drukarkę Bambu Lab A1 od 8.12.
- 9.12, 07:45: Piotr nie chciał osobnych łuków z gniazdami (wersja 4 to było za dużo – nie o to prosił). Prosił o cieńsze ramiona w dotychczasowym wydruku: `oslona_podstawa.py` żebra 2,4 × 10 mm (było 3,2 × 6,5) → zasłonięcie 3,5 % (−7°) … 4,0 % (0°) … 9,4 % (52°), 41 g, jeden element, mocowanie bez zmian (płytka pod półką, 4 × M3 × 10). Do potwierdzenia przez Piotra, czy półka pod Livoxem jest taka jak w `CNC_pas_livox_Al3.dxf` (65 mm, otwory 36 × 48).

## Dopisek 9.12, 08:37: odpowiedź Livox Support
- Kopułki nie sprzedają osobno (szczelność, IP67) – tylko naprawa w serwisie, 3–5 dni roboczych + transport. Normalnie przez sprzedawcę (pomiar24.pl), ale wyjątkowo założą zgłoszenie bezpośrednio po wypełnieniu ich formularza (opis usterki i przyczyny uszkodzenia); potem numer zlecenia i adres wysyłki.
- Koszt orientacyjny (Chiny kontynentalne): 89 RMB kopułka + 60 RMB robocizna = 149 RMB, ostatecznie po oględzinach. Mogą wymienić cały moduł (płaci się za uszkodzone części), wymienione części nie wracają, brak gwarancji globalnej.
- Ostrzeżenie Livox: nie używać lidaru z uszkodzoną/zdjętą kopułką (ryzyko dla oczu). Czujnik leży wyłączony w pudełku.
- Plan A: kopułka z AliExpress (część DJI T100/Matrice 400), montaż samemu – uwaga na uszczelkę, kurz/odciski w środku, równe dokręcenie; potem nagranie znanego pokoju i porównanie z wcześniejszym (wymiary, płaskość, szum, udział punktów jak w tabeli wyżej). Plan B: serwis Livox (kurier do Chin i z powrotem, możliwe cło/VAT, kilka tygodni).
- Zaproponowane pytania do Livox: gdzie serwis (UE?), kto płaci wysyłkę zwrotną i czy będzie cło/VAT, czy wymiana kopułki wymaga kalibracji fabrycznej, czy kopułka DJI Matrice 400/T100 to ta sama część.
