# SLAM normály – plugin pre CloudCompare

Normály pre SLAM mračná: ostré na hranách a v rohoch, orientované k polohe skenera v čase merania
(trajektória + GPS čas), so zjednotením znamienka medzi susedmi na tej istej rovine.

Nástroje na vektorizáciu (hrany, útvary, línie, rezy, potrubia, DXF) sú v plugine
[SLAM vektorizácia](vector.md), klasifikácia terénu v plugine [SLAM terén](ground.md).

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

V menu *Plugins → SLAM normály* je jediný príkaz **SLAM normály**.

## SLAM normály

1. Otvor mračno (LAS/LAZ) a ak ju máš, aj trajektóriu (napr. `*_traj.las`).
2. Vyber mračno (alebo viac dlaždíc – spracujú sa po jednej) a spusti nástroj. V rohu 3D okna sa otvorí okno nástroja.
   Mračno sa dá ďalej otáčať, trajektóriu môžeš otvoriť aj dodatočne.
3. Vyber trajektóriu (ak má v názve „traj“, nájde sa sama), alebo **„— bez trajektórie —“**.
4. Zvoľ kvalitu a klikni na **Spustiť**. Rámček v okne povie, čo chýba, a po výpočte výsledok:

| Kvalita | Najmenší voxel | Na čo |
|---|---|---|
| **Jemné** | 1 cm | zárubne, okenné rámy, koľajnice a iné profily široké niekoľko centimetrov; trvá asi dvakrát dlhšie |
| **Bežné** (predvolené) | 2 cm | cesty, steny, fasády, terén, stĺpy |
| **Rýchle** | 4 cm | rýchly náhľad; do 4 cm od hrán menej presné |

V okne sú ešte:

- **Hrúbka povrchu (šum)**: čo je tenšie, považuje sa za jeden povrch. 10 mm pre SLAM skener.
- **Na okraji použiť aj body susedných dlaždíc**: z ostatných zapnutých mračien v strome sa požičia pás 25 cm, aby mali
  body na okraji úplné okolie. Mračno, ktoré sa s počítaným prekrýva (iný sken toho istého miesta, kópia), sa nepoužije.
  Konzola vypíše, z ktorých mračien sa bralo.

Ostatné je v **Nastavenia…**:

- **Vynechať šum (triedy 7 a 18)**: body, ktoré Ghosty označili ako odrazy, neovplyvnia normály ostatných. Samy
  normálu dostanú.
- **Vstup a výstup**: polia GPS času (nájdu sa samy) a polia, ktoré sa zapíšu.
- **Výpočet**: metóda (nová / pôvodná), najmenší a najväčší voxel, rozpoznanie stĺpov a rúr,
  zjednotenie znamienka.

Zmena voxelu prepne kvalitu na „Vlastné“. Voxel pod 1 cm má zmysel len pri presnom statickom
skeneri, spolu s hrúbkou povrchu 2 až 3 mm. Pri SLAM skeneri (šum okolo 5 mm) by zachytával šum.

S trajektóriou sa pred výpočtom overí časová báza (časy bodov v rozsahu trajektórie, reálne vzdialenosti
bod–skener). Bez trajektórie sa normály orientujú takto:
- **mračno má GPS čas**: z bodov sa poskladá náhradná trajektória (ťažisko bodov každých 0,5 s). Jednotka
  času (sekundy, milisekundy, mikrosekundy) sa zistí z hustoty bodov v čase. Na výrezoch ulice a trate súhlasilo na
  rovných plochách 91 až 98 % znamienok so skutočnou trajektóriou, v zeleni menej;
- **bez času**: podľa voľného priestoru (na ktorej strane plochy je prázdno), pri nerozhodnosti podľa ťažiska
  okolia, inak hore. Toto je menej spoľahlivé – znamienko môže byť miestami opačné.

Výstup:
- normály v mračne (existujúce sa prepíšu). Zobrazenie ostane, aké bolo (farby alebo skalárne pole); tieňovanie podľa
  normál sa samo zapne len mračnu bez farieb, inak je vo vlastnostiach mračna (*Normals*),
- `Nx`, `Ny`, `Nz` – zložky normály ako skalárne polia (dajú sa vypnúť v Nastavenia… → Vstup a výstup),
- `SN Reliability` – spoľahlivosť normály 0 až 1. Blízko 1: čistá plocha, stĺp alebo rúra. Okolo 0,4: tesne pri hrane
  a v úzkych profiloch. Blízko 0: zeleň, šum, osamelé body. Terén a Vektorizácia ho zatiaľ nepoužívajú,
- `SN Curvature` – krivosť okolia (λ0/Σλ); vysoké hodnoty = hrany a rohy,
- `SN View Cos` (voliteľne, len s trajektóriou) – |cos| uhla medzi normálou a lúčom skenera.

Po výpočte sa do metadát mračna zapíše `SlamNormals.Revision`. SLAM vektorizácia podľa neho pozná,
že normály sú nové, a pracovné mračno si pripraví znova.

## Ako to počíta (nová metóda)

1. **Voxely 2, 4 a 8 cm** – každý drží počet, súčet a rozptyl svojich bodov, väčšie sa sčítajú z menších. Najbližší
   susedia sa nehľadajú.
2. **Rovina** každého voxelu z okolia 3 × 3 × 3 vo všetkých veľkostiach.
3. **Veľkosť podľa miesta** – najväčšia, v ktorej povrch ešte nehrubne: na stene a ceste veľká (šum sa spriemeruje),
   pri hrane malá. Kde je bodov málo (ďaleko od skenera, preriedené mračno), použijú sa voxely až do 64 cm.
4. **Stĺpy a rúry** – kde sa normály otáčajú okolo jednej osi, preloží sa valec (polomer 1 až 28 cm). Musí byť naozaj
   okrúhly a pokračovať po osi, inak sa nepoužije (drážky, zeleň).
5. **Hrany** – bod, ktorým rovina jeho voxelu neprechádza, prevezme rovinu alebo valec z okolia, ktorá ním prechádza.
6. **Rohy budov** – kde je povrch čistý (šum 2 až 3 mm) a stretávajú sa dve steny, majú prednosť ich čisté roviny pred
   šikmou rovinou zaoblenej hrany. Normály stien tak pokračujú až po roh.
7. **Znamienko** – všetky body roviny hlasujú, na ktorej strane bol skener, potom sa zjednotia susedné voxely.

### Porovnanie s pôvodnou metódou

Presnosť proti robustnej rovine z okolia 15 cm na rovných plochách, 4 jadrá:

| Mračno | Metóda | Čas | Medián | Nad 10° |
|---|---|---|---|---|
| Záhorská, 26 mil. bodov | pôvodná | 54 s | 1,47° | 7,3 % |
| | **nová, Bežné** | **9 s** | **0,31°** | **1,3 %** |

Čas na trati, 47,5 mil. bodov, ten istý počítač so 4 jadrami: pôvodná metóda (voxel 1 cm) 140 s, nová Bežné 30 s, Jemné
48 s. Pred zrýchlením (23. 12. večer) trvalo Jemné 340 s, výsledok je rovnaký.

Umelé dáta so šumom 4 až 5 mm, body mimo o viac ako 15°:

| Tvar | Pôvodná | Bežné | Jemné |
|---|---|---|---|
| stĺp, polomer 3 / 6 / 10 / 15 cm | 73 / 57 / 42 / 23 % | 2 / 0 / 0 / 0 % | 2 / 0 / 1 / 0 % |
| do 1 cm od hrany / 1 až 2 cm / 2 až 4 cm | 43 / 21 / 1 % | 41 / 19 / 2 % | 41 / 18 / 2 % |
| drážky 6 × 5 cm: čelné plochy (medián uhla) | 2 % (3,5°) | 16 % (8,8°) | 9 % (4,4°) |

Skutočné rohy a kmeň na Záhorskej, body mimo o viac ako 15° (rohy: 2351 bodov do 4 cm od hrany dvoch stien; kmeň:
priemer 22 cm, voči valcu z rezov po 10 cm):

| Miesto | Pôvodná | Bežné | Jemné |
|---|---|---|---|
| roh do 1 cm / 1 až 2 cm / 2 až 4 cm | 2 / 10 / 8 % | 3 / 15 / 11 % | 7 / 16 / 12 % |
| kmeň stromu | 50 % | 8 % | 8 % |

V drážkach a iných úzkych profiloch je pôvodná metóda stále presnejšia; na ne je kvalita Jemné, prípadne pôvodná metóda
v rozšírených nastaveniach. Test: `tests/normals/run_pyramid.cpp`.

## Ako počíta pôvodná metóda

1. **Pracovné mračno** – jeden bod na voxel (predvolene 1 cm). Normály sa na všetky body prenesú z toho
   pracovného bodu, ktorého rovina na bod najlepšie sedí – hrana zostane ostrá aj pri natívnej hustote.
2. **PCA** na k najbližších bodoch (50) → normála, krivosť, šum.
3. **Posunuté okolie** pre hranové body: bod prevezme normálu suseda, ktorého okolie je najplochšie a ktorého
   rovina prechádza bodom.
4. **Orientácia** k polohe skenera (trajektória v GPS čase, náhradná trajektória z času, alebo voľný priestor).
5. **Konsenzus znamienka** so susedmi na tej istej rovine.

## Overenie

Na výreze presovx_1 (7 × 8 m, 12 M bodov, 17 rovín s referenčnými normálami z lokálnych vyrovnaní):

| Variant | medián | 99. perc. | do 1 cm od hrany (medián / >10°) | zlé znamienko |
|---|---|---|---|---|
| pcpipe (PCA + bilateral + majority) | 0,16° | 33,8° | 40,6° / 99 % | 0,03 % |
| pcpipe „full“ (robust IRLS) | 0,68° | 23,7° | 31,8° / 98 % | 0,16 % |
| **pôvodná metóda** | 0,49° | **3,8°** | **2,5° / 10 %** | **0,09 %** |

Testy jadier (čisté C++ bez CloudCompare) sú v `test/` – spúšťajú sa v CI: hrany, útvary (aj L s uskočením,
pôdorys), miestnosti, otvory, terén s terasami, priamky a oblúky, sledovanie línie (obrubník s nájazdom: päta 3,9 mm, vrch
5,0 mm; značenie podľa intenzity), potrubia, DXF.

## Spojené skeny (9. 12.)

Mračno spojené z viacerých skenov a k nemu trajektória spojená z ich trajektórií (v CloudCompare za sebou): časy skenov
sa môžu prekrývať (sekundy GPS týždňa z rôznych dní) – k bodu sa predtým vzala poloha skenera z iného skenu a výpočet
skončil „Vzdialenosti bod–skener sú nereálne“. Trajektória sa teraz rozdelí na časti (čas ide späť, skok > 10 s alebo
> 10 m) a k bodu sa vezme časť, ktorá jeho čas obsahuje a je k nemu najbližšie. Test `tests/normals/run_merged.cpp`.

Doplnené (9. 12. popoludní): časti spojenej trajektórie sa skladajú podľa nadväznosti (každá vzorka v poradí času
pokračuje časťou, ktorej posledná vzorka je najviac 2 s pred ňou a najbližšie v priestore) – funguje, aj keď je
spojená trajektória zoradená podľa času (vzorky skenov premiešané) a hodiny každého skenu začínajú od nuly. Ak sú
body mračna po skenoch (čas sa v poradí bodov vráti len pri prechode na ďalší sken), každý úsek bodov sa priradí
k svojej časti trajektórie – bod tak dostane skener svojho skenu, aj keď sa skeny prekrývajú v priestore aj čase.
Inak bod berie najbližší skener spomedzi skenov, ktoré v jeho čase bežali. Konzola vypíše počet častí a úsekov.
