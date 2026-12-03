# Obudowa głowicy skanera

Dwie części do druku 3D, bez podpór:

| Plik | Co to | Jak drukować |
|---|---|---|
| `podstawa.stl` | Pudełko 68 × 60 × 32 mm z gniazdem na nakrętkę 1/4" w dnie, słupkami pod BNO085 i wyjściami kabli USB | Dnem do stołu |
| `pokrywa.stl` | Płyta 68 × 60 × 3,6 mm, na której stoi LiDAR | Płasko |

Zalecane: PETG lub PLA, warstwa 0,2 mm, 3 obrysy, wypełnienie 30%.

## Elementy złączne

- nakrętka 1/4"-20 UNC (klucz 7/16", 11,1 mm) — 1 szt., wciskana w gniazdo w dnie od środka
- śruby M2 × 8–10 z nakrętkami — 3 szt. (LiDAR do pokrywy)
- wkręty M3 × 10 — 4 szt. (pokrywa do podstawy, wkręcane w otwory 2,7 mm)
- wkręty M2,5 × 6 — 2–4 szt. (BNO085 do słupków, otwory 2,1 mm)
- opaski zaciskowe 2,5 mm — do przypięcia adaptera USB LiDAR-u i konwertera UART (szczeliny w dnie)

## Montaż

1. Wciśnij nakrętkę 1/4" w sześciokątne gniazdo w dnie (kropla kleju, żeby nie wypadała).
2. Przykręć BNO085 do słupków, płasko, elementami do góry.
3. Adapter USB LiDAR-u i konwerter UART przypnij opaskami po prawej stronie; kable USB wyprowadź przez dwa wycięcia w ścianie.
4. LiDAR przykręć trzema śrubami M2 do pokrywy, złączem w stronę prostokątnego przepustu; przewód 4-pin przełóż przez przepust.
5. Przykręć pokrywę czterema wkrętami M3 i nakręć całość na gwint 1/4" monopodu.

## Zmiana wymiarów

Wszystkie wymiary są parametrami na początku `generuj.py` (`pip install trimesh manifold3d`, potem `python3 generuj.py`).
Rozstaw otworów BNO085 (12,7 × 20,32 mm) i wymiary płytek USB nie były sprawdzone na fizycznych elementach — zmierz przed drukiem.

# Tyczka w twardym plecaku (`tyczka.py`, rurka Ø40)

Rurka aluminiowa Ø40 × 2 mm (6060/6063), ok. 80 cm; kable idą w środku rurki (otwory Ø14–16 z przelotkami: ok. 5 cm pod korkiem i nad gniazdem w skrzyni) (kup 100 cm i przytnij po przymiarce: głowica LiDAR-u ok. 1,85 m nad podłogą).

| Plik | Co to | Ile | Elementy złączne |
|---|---|---|---|
| `korek.stl` | korek w górny koniec rurki, trzpień 1/4" do góry | 1 | śruba 1/4"-20 × 20–25 mm (łeb w gniazdo od dołu), śruba M4 × 50 + nakrętka jako kołek przez rurkę |
| `obejma.stl` | zacisk rurki na tylnej ścianie skrzyni | 2 | 4 × M5 × 20 przez ścianę + duże podkładki od zewnątrz, 2 × M4 × 20 + nakrętki do zacisku |
| `gniazdo.stl` | kubek na dnie skrzyni, rurka się w nim opiera | 1 | 4 × M5 × 16 przez dno + duże podkładki |

Wyjście rurki przez otwór Ø42 w górnej ściance (za rączką) z gumową przelotką. Kable przez dławnicę PG9/PG11 obok.
Przed drukiem zmierz rurkę suwmiarką i popraw `RURA_D`, `RURA_DW` w `tyczka.py`. Druk: PETG, 4 obrysy, wypełnienie 40 %.

## Kolano zamiast korka

`kolano_0.stl` (płyta pozioma – obecny LiDAR 2D) i `kolano_35.stl` (pochylone 35° – kopuła L2 do przodu). Inny kąt: `kolano(kat)` w `tyczka.py`.
Nasuwane na rurkę na 36 mm, kołek M4 × 60 przez kolano i rurkę. W górnej płycie śruba 1/4"-20 × 16 mm łbem od środka (wkładana przez okno z tyłu), na nią głowica.
Kable z rurki wychodzą oknem z tyłu (Ø18). Druk tuleją w dół; sufit kanału to most ok. 32 mm – bez podpór zwykle wychodzi, ewentualnie podpory tylko w kanale.

## Wersja z rurką na zewnątrz skrzyni (bez dziury w górnej ściance)

- `kolano90.stl` – dolne kolano 90°: rurka stoi między skrzynią a szelkami, kable skręcają w kolanie i wchodzą do skrzyni otworem ~Ø30 w tylnej ścianie (nic nie widać). Kołnierz 4 × M5, kołek M4 × 60 przez tuleję i rurkę. Zamiast `gniazdo.stl`.
- `obejma.stl` (1 szt., od zewnątrz u góry skrzyni) trzyma rurkę pionowo.
- `kolano_l2_35.stl` – górne kolano z płytą prosto pod Unitree L2 (4 × M3 × 8 od spodu), kopuła 35° do przodu. Otwory wg instrukcji L2: 4 × M3 na okręgu Ø51, co 90°, obrócone o 22,5° względem wyjścia kabla (`L2_OTWORY` w `tyczka.py`).

## Głowica na tyczkę w jednym wydruku

`podstawa_tyczka.stl` – podstawa głowicy (LiDAR D500 + BNO085 + adaptery USB) zrośnięta z tuleją na rurkę Ø40. Kable idą otworem Ø26 w dnie prosto do rurki (bez bocznych wyjść). Pokrywa ta sama (`pokrywa.stl`). Kołek M4 × 60 przez tuleję i rurkę.
Druk tuleją w dół, skos 42°, bez podpór. Zestaw: `podstawa_tyczka` + `pokrywa` + `obejma` + `kolano90`.

## L2 bez tyczki – na górnej ściance plecaka (jak Hovermap)

`uchwyt_l2_wieko_0/20/35.stl` – płyta 110 × 70 × 6 mm przykręcana 4 × M5 do górnej ścianki skrzyni Yato YT-089090 (od środka duże podkładki), kolumna Ø50 × 120 mm, na górze płytka Ø64 pod L2 (4 × M3 × 8 od spodu) pochylona o 0, 20 albo 35° **do tyłu** (−Y = strona pleców): kopuła patrzy w górę i do tyłu, głowa operatora zasłania mniej. Kabel L2 kolumną w dół i otworem Ø26 w płycie do skrzyni – w ściance wywiercić Ø30. Druk płytą na stole, bez podpór, PETG, 4 obrysy, wypełnienie 40 %. Na start drukuj wersję 20°.

## L2 na płaskiej pionowej ściance plecaka (polecane)

`uchwyt_l2_sciana_0/20/35.stl` (wersja 3, 27.11.2026) – **jeden wydruk, elektronika schowana w rurze.** Płyta 70 × 100 mm przykręcana 4 × M5 do zewnętrznej, płaskiej ścianki skrzyni (od strony za operatorem) tuż pod górną krawędzią, od środka duże podkładki. Kolumna Ø48 (kanał Ø32) przechodzi płynnie w płytkę Ø64 pod L2 (4 × M3 × 8) pochyloną 0/20/35° do tyłu; środek płytki nad osią kolumny. **Przez płytkę pionowy otwór – zanim przykręcisz L2, wsuwasz od góry do ograniczników:** kamerę Raspberry Pi Camera Module 3 Wide (rowki na krawędzie płytki, obiektyw do tyłu, otwór obiektywu Ø10 z fazką pod 120° – jedyne, co widać), antenę GPS (wnęka w płaszczu, 1,6 mm pod powierzchnią, max 13,5 × 22 × 8 mm – zmierzyć), płytkę GPS ATGM336H (szczelina od strony −X, goldpinami w dół) i czujnik temp./wilg. (szczelina od strony ścianki, płytka do 16 mm szerokości, przewiew szczelinami z obu stron rury). Przewody i taśma kamery w dół kanałem; kabel L2 rowkiem w płytce pod L2 (od strony ścianki, niewidoczny) do środka i tym samym kanałem do **otworu Ø33** w ściance skrzyni (30 mm nad dolną krawędzią płyty). Śruby M3 × 8 pod L2 wkłada się bokiem przez 4 krótkie wycięcia pod rantem płytki (klucz imbusowy z kulką). Wypukły napis **GOLlidar** na boku −X. Serwis elektroniki = odkręcenie L2. Druk tak jak w modelu (stoi na dolnej krawędzi), bez podpór, PETG, 4 obrysy, 40 %.

## Livox Mid-360S na giętej blasze aluminiowej (3.12.2026)

`uchwyt_livox_blacha.dxf` (rozwinięcie 1:1, mm) i `uchwyt_livox_blacha.png` (rysunek z widokiem z boku), generowane przez `uchwyt_livox_blacha.py`.
Pas 80 × 4 mm, długość 260 mm, miękkie aluminium (5754 / 1050). Do tylnej ścianki skrzyni Yato 4 × M6 w tym samym układzie co drukowany
uchwyt L2 (48 × 76 mm, górna krawędź skrzyni 10 mm nad górnymi otworami + 12). Gięcie 55° w stronę pleców 60 mm nad skrzynią: płytka pod
czujnik pochylona 35° (kopułka w górę i do tyłu). Czujnik 4 × M3 × 8 od spodu, rozstaw 48 (wzdłuż osi złącza) × 36 mm - z modelu STEP
producenta; złącze M12 w dół pasa. Blacha jest radiatorem wymaganym przez instrukcję (min. 3 mm, 100 cm² odsłonięte).
