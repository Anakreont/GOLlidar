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
