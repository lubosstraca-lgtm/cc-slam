# SLAM terén – plugin pre CloudCompare

Klasifikácia terénu SLAM mračien (spoločný terén všetkých SLAM pluginov) a model terénu na export.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

## Klasifikácia terénu

Menu *SLAM → Terén a stromy → Klasifikácia terénu*. Dá sa vybrať aj viac mračien naraz, spracujú sa po jednom.

V rohu 3D okna sa otvorí okno nástroja. Vyber **Územie**, **Metódu**, prípadne **Trajektóriu**, a klikni na **Spustiť**. Rámček
v okne povie, čo chýba, a po výpočte výsledok. Mesh, export modelu terénu a uloženie mračna sú v zbalenej časti **Model terénu
a uloženie**; pri inom mračne sa export a uloženie samy vypnú, aby sa neprepísali predošlé súbory. **Max. schod**
(čo je vyššie nad okolím, nie je terén), **Tolerancia** (body najviac takto nad modelom sú terén) a **Použiť terén z iného mračna** sú
priamo v okne. Ostatné parametre, šum, polia a podrobnosti exportu sú v **Nastavenia…**.

### Metóda

| metóda | kedy |
|---|---|
| **Najnižší povrch (doterajšia)** | predvolená; bežné ulice, dvory, cesty |
| **Vrstvy (nová, na vyskúšanie)** | vyvýšené záhrady za múrom, terasy, podjazd s mostom, strmé zárezy, strechy a stropy; zatiaľ porovnaj s doterajšou |
| **Les – terén ako TreeSeg** | presne ten istý algoritmus a výsledok ako terén segmentácie TreeSeg |

Všetky tri zapisujú rovnaké polia a dávajú model terénu na export. Parametre, ktoré zvolená metóda nepoužíva, sú v nastaveniach sivé. Metóda *Les* si sama
zvolí územie *Les (ako TreeSeg)*.

### Územie

| | bunka | okno | max. schod | tolerancia nad / pod | max. sklon |
|---|---|---|---|---|---|
| Zástavba – exteriér | 0,25 m | 6 m | 0,30 m | 0,08 / 0,20 m | 60° |
| Interiér budovy | 0,25 m | 6 m | 0,25 m | 0,06 / 0,15 m | 40° |
| Les / vegetácia | 0,25 m | 4 m | 0,50 m | 0,15 / 0,30 m | 60° |
| Les (ako TreeSeg) | 0,50 m | 3,5 m | 0,50 m | 0,15 m / – | – |

*Profil zákazky* (Nastavenia… → Parametre) nastaví územie sám (Interiér → Interiér budovy, Exteriér a Záhrada → Zástavba, Les → Les ako TreeSeg).
Zmena ktoréhokoľvek parametra prepne územie na *Vlastné*. Limit sklonu bol do 23. 12. 2026 40° (strmé zárezy vypadávali).

### Vstupy

- **Normály** (ak ich mračno má, napr. zo [SLAM normál](normals.md)): strmé plochy (steny, čelá obrubníkov a schodov) nie sú
  terén. Bez normál sa päta steny do výšky tolerancie nedá odlíšiť. Nová metóda ich nutne nepotrebuje, pomáhajú jej pri pätách múrov.
- **Trajektória**: po čom sa chodilo, je terén vždy (aj malé terasy a schody). Nová metóda z trajektórie a GPS času navyše zistí,
  či bol povrch videný zhora alebo zdola – strop a spodok balkóna tak vypadnú. Mračno aj trajektória musia mať ten istý čas.
  Pri spojených skenoch s prekrytými hodinami sa to pozná (skoky polohy) a strana pohľadu sa nepoužije.
- **Šum**: body tried 7 a 18 (odrazy z Ghostov) netvoria model terénu, nikdy nie sú terén a ich trieda sa nemení. Triedy sa dajú zmeniť.
- **Terén z iného mračna** (zaškrtni v okne a vyber mračno, pole a trieda sú v Nastavenia…; napr. letecký lidar, pole `Classification` = 2): predvolene len **doplní** miesta, kde SLAM terén
  nevidí, voliteľne terén zo SLAM **nahradí**. Výškový posun sa odhadne z miest, kde terén vidia obe mračná.

## Výstup (kontrakt pre ostatné pluginy)

- **`Classification`** (štandard ASPRS, uloží sa do LAS/LAZ):
  - terén → **2**, bod, ktorý mal 2 a už nie je terén → **1**,
  - triedy **6 a vyššie** (budovy, šum, voda…) a vynechané body sa **nikdy nemenia**,
  - triedy 3–5 (vegetácia z TreeSeg) ostanú, ak bod nie je terén,
  - ak pole chýba, vytvorí sa (ostatné body 1).
- **`HeightAboveGround`** – výška nad modelom terénu (m), rovnaký názov ako v TreeSeg.
- Voliteľne aj staré polia `SN Ground` / `SN HAG` (pre staršie buildy SLAM normál).
- Metadáta mračna `Ground.Source = qSlamGround`, `Ground.Build`, `Ground.Date`, `Ground.Method`, `Ground.Preset`, `Ground.Params`
  (uložia sa do BIN). Podľa `Ground.Source` TreeSeg spozná, že terén je z tohto pluginu.

Klasifikované mračno sa dá rovno uložiť (LAS / LAZ / BIN).

Kto terén používa:
- **TreeSeg**: pri mračne s terénom z tohto pluginu sa v dialógu predvolí terén „z klasifikovaného mračna“
  (to isté mračno, bez dorovnania výšky). Body triedy 2 ostanú terénom, TreeSeg nové body triedy 2 nevytvára.
- **SLAM vektorizácia**: hrana stena + terén (päta steny), útvar s terénom, výškové kóty (`Classification` = 2 má
  prednosť pred `SN Ground`).
- **Ghosty**: odrazy zapísané ako šum (7 / 18) sa pri klasifikácii terénu vynechajú, poradie spúšťania nehrá rolu.

## Model terénu (DTM)

Pri klasifikácii (časť *Model terénu a uloženie*) alebo samostatne príkazom **Model terénu z klasifikácie** (body s danou hodnotou poľa, predvolene
`Classification` = 2 – napríklad po ručných úpravách alebo z leteckého lidaru).

- **Mesh v CloudCompare** – trojuholníková sieť s poľom `Height` ako podobjekt mračna.
- **Súbory** – formáty nižšie; ich výber, krok mriežky a vrstevnice sa ukážu pod voľbou, kóty a TIN sú v *Nastavenia… → Export modelu*.
- **DXF** – vrstevnice `VRSTEVNICE` / `VRSTEVNICE_HLAVNE`, body s kótou `TEREN_BODY` / `TEREN_KOTY`, voliteľne TIN ako `3DFACE`
  vo vrstve `TEREN_TIN`.
- **LandXML 1.2** – TIN povrch, import ako terénny model napr. do OpenSite Designer.
- **ASCII grid** (`.asc`, bez dát = −9999).

Sieť je na okrúhlych súradniciach v globálnom systéme mračna. Miesta ďalej ako *Max. od nameraného* od nameraného terénu
(pod autami, budovami, krovím) sa neexportujú, model je tam len dopočítaný. Kde je terén nad terénom (most nad podjazdom),
je v modeli spodný.

## Príkazový riadok

```
CloudCompare -SILENT -O mracno.las -SLAM_GROUND -PRESET EXTERIOR -METHOD LAYERS -TRAJECTORY traj.las -DTM C:\vystup\dtm -DTM_FORMATS dxf,xml -C_EXPORT_FMT LAS -SAVE_CLOUDS
```

| prepínač | význam |
|---|---|
| `-PRESET EXTERIOR\|INTERIOR\|FOREST\|TREESEG` | územie |
| `-METHOD SURFACE\|LAYERS\|TREESEG` | metóda (predvolená SURFACE = doterajšia) |
| `-TRAJECTORY súbor` | trajektória skenera (mračno polôh, najlepšie s GPS časom) |
| `-CELL`, `-WINDOW`, `-MAX_STEP`, `-MAX_DROP`, `-TOLERANCE`, `-BELOW`, `-MAX_SLOPE`, `-MIN_LEVEL_AREA`, `-COARSE_WINDOW` | parametre (m, °, m²) |
| `-NO_NORMALS`, `-NO_REFINE`, `-NO_SECOND_CHANCE` | bez normál, bez spresnenia modelu, bez druhej šance |
| `-KEEP_NOISE`, `-NOISE_CLASSES 7,18` | šum |
| `-NO_HAG`, `-SN_GROUND` | polia |
| `-DTM base`, `-DTM_FORMATS dxf,xml,asc`, `-DTM_STEP`, `-DTM_MAX_DIST`, `-CONTOURS`, `-SPOT_SPACING` | model terénu |

## Ako to funguje

### Najnižší povrch (`core/GroundCore`)

1. V každej bunke sa berie druhý najnižší bod; bunky s menej ako 3 bodmi, strmé body a vynechané triedy sa nepočítajú.
2. **Úrovne**: súvislá plocha (schod medzi bunkami do *max. schodu*) je terén, ak je najväčšia, má aspoň *min. plochu úrovne*
   alebo sa po nej chodilo. Strechy áut, stánky a sokle vypadnú.
3. **Filter oknom**: cez okno sa preloží kvadratická plocha; bunka vyššia o viac ako *max. schod* je objekt, nižšia o viac ako
   *max. pokles* je šum. Prázdne bunky sa nepočítajú. Bunky pod trajektóriou sa neodstránia. Voliteľne vopred *hrubý filter*.
4. **Druhá šanca** (nápad: Patchwork++): vyradené bunky, ktoré na terén nadväzujú plynulo (schod do 35 % bunky, min. 4 cm), sa
   vrátia – rampa do garáže, strmý vjazd, okraj svahu. Autá, sokle a lavice majú na okraji schod, preto nie.
5. Medzery sa vyplnia hladko v rámci úrovne a model sa **spresní** na stredný povrch terénu.
6. Terén sú body v pásme *tolerancia pod … nad* okolo modelu, ktoré nie sú strmé.

### Vrstvy (`core/TerrainLayers`)

Doterajšia metóda pozná v bunke jedinú výšku. Keď je pod záhradou pár odrazov, vezme odraz a záhradu stratí. Nová metóda:

1. V každom stĺpci 0,20 m si pamätá **všetky vodorovné povrchy nad sebou** (ulica, trávnik, mostovka, strecha, strop).
2. Povrchy susedných stĺpcov spojí do plynulých plôch (schod, obrubník a svah do *max. sklonu* ich nepreruší).
3. O každej ploche rozhodne ako o celku: chodilo sa po nej, ako vysoko je nad okolím, aká je veľká, bola videná zhora či zdola.
4. Riedky povrch pod pevným je pravdepodobne odraz – sám o teréne nerozhodne, môže ho len potvrdiť.
5. Mäkké povrchy (tráva, kríky) sledujú spodnú obálku; hladké hrbole okolo koreňov stromov ostanú terénom.
6. Malá vyvýšená plocha (do 1,3 m², 12 až 70 cm nad okolím) so schodom na okraji, ktorá nie je hladká ako dlažba, je vrch
   hustého kríka alebo kvetináč, pod ktorým zem nevidno. Terénom nie je. Schody, obrubníky a okraje terás ostanú.

Porovnanie na kontrolných plochách (podiel nájdeného terénu):

| | doterajšia pred 23. 12. 2026 | doterajšia po zjednotení | Vrstvy |
|---|---|---|---|
| záhrada za múrom, Záhorská | 68 % | 80 % | **98 %** |
| terasy, Záhorská | 87 % | 88 % | **96 %** |
| umelý zárez 1:1 | 65 % | 100 % | 100 % |

Terasy mali pred vynechaním nízkych kríkov 97 %; v kontrolnej ploche boli aj vrchy kríkov a kvetináča.

Slabé miesta novej metódy: body do tolerancie nad zemou na spodku kríka, hladké oblé kríky do 20 cm, päta múru niekoľko centimetrov, les s
hustým podrastom. Letecké mračná neboli skúšané.

## Testy

`tests/ground/` – umelé scény so známym terénom: `run_scenes` (doterajšia metóda), `run_layers` (Vrstvy: aj záhrada za múrom,
zárezy, schody, podjazd, hrbole pod stromami, nízke husté kríky, strop videný zdola), `run_export` (DXF, LandXML, ASCII grid), `run_ramp`, `run_ground`.
Zhodu metódy Les s TreeSeg kontroluje `tests/treeseg/run_ground.cpp`.
