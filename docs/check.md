# SLAM kontrola – kontrola na GCP

Kontrola SLAM mračna na vlícovacích bodoch (GCP) zameraných v teréne. Nájde stred terča v mračne, porovná ho so
súradnicou z terénu a vypíše rozdiely, štatistiku a protokol.

Menu *SLAM → Kontrola presnosti → Kontrola na GCP*, panel *SLAM* (záložka vedľa DB Tree) alebo *Plugins → SLAM check (GCP control)*. Vyber jedno alebo viac mračien (napr. `LMRK1_points_1..3`),
ktoré majú intenzitu (pole `Intensity`) a GPS čas (`Gps Time`).

Okno je v pravom hornom rohu 3D pohľadu a píše, čo treba urobiť teraz. Typ nových bodov a tolerancie sú priamo v okne,
okolie hľadania a rozmery terčov v **Nastavenia…**. Body a výsledky ostanú aj po zatvorení okna, kým beží CloudCompare.

## Postup

1. **Načítať body…** – TXT / CSV z terénu: číslo, Y, X, Z. Oddeľovač (`;` `,` tabulátor, medzery) sa rozpozná sám,
   v náhľade sa priradia stĺpce. Poradie osí a znamienka (kladné S-JTSK zo zápisníka → záporné súradnice mračna,
   EPSG:5514) sa predvolia tak, aby body padli do rozsahu mračien – v dialógu je vidieť, koľko bodov sedí.
   Bez súboru: **Pridať klikom** – klikneš približne na terč a nájde sa jeho stred (napr. na vyskúšanie, export stredov).
2. Typ cieľa a čo sa kontroluje sa nastaví pre nové body v riadku **Nové body** (pred načítaním), pri vybraných bodoch pod
   tabuľkou:
   - *Šachovnica* (bielomodrá, biela, 2×2) – automaticky; veľkosť poľa a natočenie sa zistia samé (alebo zadaj pole),
   - *Svetlá značka / fólia* – biely kruh, reflexná fólia (napr. 6 × 6 cm) – automaticky, zadaj veľkosť,
   - *Ručne* – prirodzený bod (šachta, roh, hrana): **Kliknúť stred** a klik do 3D okna,
   - *Len výška (povrch)* – výška roviny v okolí bodu (r = 10 cm) oproti Z,
   - **1D** = len výška, **2D** = len poloha, **3D** = oboje.
3. **Vyhľadať všetky** / **Vyhľadať vybrané**. Klik na riadok ukáže bod, dvojklik ho priblíži v 3D okne; pod tabuľkou je obraz intenzity
   na rovine terča (červený krížik = súradnica z terénu, zelený = nájdený stred).
4. Výsledok: rozdiel **mračno − terén** v osiach súboru (dY, dX, dZ), dPoloha, d3D, presnosť stredu (σ), skóre
   detekcie. Body nad toleranciou (predvolene 3 cm poloha, 3 cm výška) sú červené a prvý z nich sa hneď ukáže.
   Bežne je vidieť dY, dX, dZ a dPoloha, ostatné stĺpce ukáže *Celá tabuľka*. Súhrn: systematický posun
   (priemer), RMS a maximum zvlášť pre polohu a výšku.
5. Export: **CSV**, **DXF** (body terén / mračno, vektory odchýlok, popisy) a **protokol PDF**. V DB sa vytvorí
   skupina *GCP kontrola* (body z terénu červené, nájdené zelené / oranžové nad toleranciou, žlté vektory).

## Body mimo mračna

Pri GCP celého úseku (napr. 10 km) a skene kratšieho kúsku (500 m) má väčšina bodov zo súboru v okolí
žiadne body mračna. Takéto body majú stav **mimo mračna** a pri zapnutom **Len body v rozsahu mračna**
(*Nastavenia…*, predvolené) sa nezobrazujú v tabuľke, nehľadajú sa a nie sú v súhrne ani v exportoch (CSV, DXF, PDF).
Súhrn hlási *Z N bodov zo súboru je M v rozsahu mračna*. Po vypnutí sa ukážu všetky (sivé).

## Ako sa hľadá stred

- Rovina terča: RANSAC v okolí bodu (funguje aj na stene).
- **Intenzita sa normalizuje po prechodoch skenera.** Na terč sa skenuje z mnohých prechodov z rôznej vzdialenosti a
  každý má inú úroveň intenzity – v surovej intenzite sa šachovnica stráca. Body sa rozdelia podľa medzier GPS času
  (300× medián kroku) a v každom prechode sa intenzita prepočíta na (I − medián) / MAD.
- Šachovnica: rotovaná šablóna (polia 7,5 – 30 cm, natočenie po 5°) na rastri 12 mm, potom fit modelu šachovnice
  (poloha, natočenie, veľkosť poľa, úrovne, rozmazanie hrán) priamo na body – σ stredu býva pod 2 mm.
- Svetlá značka: najjasnejší útvar očakávanej veľkosti, fit kruhu na body.
- Výška stredu: rovina terča. RGB sa nepoužíva (býva voči intenzite posunuté o 2–3 cm).

Overené na dvoch šachovniciach z LMRK1 (pole 150 mm): stredy sa našli automaticky, σ 0,6 a 1,4 mm.

Profil zákazky nastaví polomer hľadania (interiér 0,3 m, ostatné 0,5 m).
