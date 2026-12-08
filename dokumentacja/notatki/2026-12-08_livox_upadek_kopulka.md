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
