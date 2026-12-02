# SLAM terén – plugin pre CloudCompare

Klasifikácia terénu SLAM mračien – spoločný terén všetkých SLAM pluginov. Do 30. 11. 2026 bola
súčasťou pluginu SLAM normály (polia `SN Ground` / `SN HAG`).

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

## Výstup (kontrakt pre ostatné pluginy)

- **`Classification`** (štandard ASPRS, uloží sa do LAS/LAZ):
  - nový terén → **2**,
  - bod, ktorý mal 2 a už nie je terén → **1**,
  - všetky ostatné triedy ostanú (vegetácia 3–5 z TreeSeg, budovy 6, šum 7 / 18 z Ghostov…),
  - ak pole chýba, vytvorí sa (ostatné body 1).
- **`HeightAboveGround`** – výška nad modelom terénu (m), rovnaký názov ako v TreeSeg.
- Voliteľne aj staré polia `SN Ground` / `SN HAG` (pre staršie buildy SLAM normál).
- Metadáta mračna `Ground.Source = qSlamGround`, `Ground.Build`, `Ground.Date`, `Ground.Params`
  (uložia sa do BIN). Podľa `Ground.Source` TreeSeg spozná, že terén je z tohto pluginu.

Kto terén používa:
- **TreeSeg**: pri mračne s terénom z tohto pluginu sa v dialógu predvolí terén „z klasifikovaného mračna“
  (to isté mračno, bez dorovnania výšky). Body triedy 2 ostanú terénom, TreeSeg nové body triedy 2 nevytvára.
- **SLAM vektorizácia**: hrana stena + terén, útvar s terénom, výškové kóty (pole `Classification` = 2 má
  prednosť pred `SN Ground`).
- **Ghosty**: odrazy zapísané ako šum (7 / 18) sa pri klasifikácii terénu vynechajú, poradie spúšťania nehrá rolu.

## Postup

V menu *Plugins → SLAM terén → Klasifikácia terénu*. **Predvoľba** nastaví parametre:
*Zástavba / exteriér* a *Interiér* ako doteraz v SLAM normálach, *Les* ako terén v TreeSeg (bunka 0,5 m,
okno 3,5 m, schod 0,5 m, +0,15 m, bez malých úrovní). **Metóda**: *SLAM* (úrovne, trajektória, normály) alebo *Les – terén ako TreeSeg* – presne ten istý algoritmus
a výsledok ako terén segmentácie TreeSeg (zdieľaný kód; test v `tests/treeseg/run_ground.cpp`). **Profil zákazky**
predvoľbu nastaví sám. **Vynechať šum** (predvolene zapnuté): body tried 7 a 18
netvoria model terénu a nikdy nie sú terén.

**Druhá šanca** (predvolene zapnuté; nápad: Patchwork++, temporal ground revert): bunky, ktoré filter okna
vyradil, ale na prijatý terén nadväzujú plynulo (schod medzi susednými bunkami do 35 % bunky, min. 4 cm),
sa vrátia do terénu – rampa do garáže, strmý vjazd, okraj svahu. Autá, sokle a lavice nie (majú na okraji
schod). Vyhladenie modelu nemieša bunky s rozdielom výšky nad *max. schod* (bočná hrana rampy ostane ostrá).
Test (rampa 20 %, hĺbka 2,4 m): terén vedľa rampy 60 % → 95 %, rampa 96 %, auto a sokel 0 bodov.

*Plugins → SLAM normály → Klasifikácia terénu* pridá polia **SN Ground** (1 = terén) a **SN HAG** (výška nad
terénom):

1. Model terénu (bunka 0,25 m) z druhého najnižšieho bodu bunky; bunky s menej ako 3 bodmi a strmé body
   (steny, čelá obrubníkov) sa nepočítajú.
2. **Viac úrovní terénu** (oporné múry, terasy, kaskády): model sa rozdelí na súvislé plochy (schod medzi
   susednými bunkami do *max. schodu*). Plocha je terén, ak je najväčšia, má aspoň *Min. plochu úrovne*
   (25 m²) alebo leží **pod trajektóriou** (voliteľná – po čom sa chodilo, je terén vždy). Menšie vyvýšené
   plochy (strechy áut, stánky) terén nie sú.
3. V okne filtra (6 m) sa v rámci tej istej plochy preloží kvadratická plocha; bunka, ktorá z nej vyčnieva
   o viac ako *max. schod*, nie je terén (autá, lavičky, sokle).
4. Terén sú body do 8 cm nad modelom a do 20 cm pod ním, nie strmšie ako 40°.

Terén sa dá vziať aj z iného mračna (napr. letecký lidar, trieda 2) s dorovnaním výšky.

V nástroji **Roviny a útvary** (režim Exteriér) je klik na terén **terén**, nie rovina:
- **hrana stena + terén** = päta steny, lomená čiara v rovine steny, ktorá kopíruje terén,
- **útvar steny + terén** = obrys budovy položený na teréne (rohy vo výške terénu).

Pole terénu sa vyberá v paneli: **SN Ground = 1** alebo **Classification = 2** (napr. z TreeSeg).

