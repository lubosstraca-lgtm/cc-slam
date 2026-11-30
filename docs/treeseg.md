# cc-treeseg – segmentácia stromov pre CloudCompare

Plugin do CloudCompare na segmentáciu jednotlivých stromov v hustých lesných mračnách bodov (SLAM / TLS). Výsledkom je `TreeID` pre každý bod, trieda bodu a tabuľka stromov s pozíciou, výškou, DBH a plochou koruny.

## Inštalácia

1. Stiahni `QTREESEG_PLUGIN.dll` pre svoju verziu CloudCompare:

   | CloudCompare | Qt | Release |
   |---|---|---|
   | 2.14.alpha z 11. 5. 2025 | 5.15 | [plugin-latest](../../releases/tag/plugin-latest) |
   | 2.14.beta z 21. 11. 2026 | 6.8 | [plugin-beta](../../releases/tag/plugin-beta) |

2. Skopíruj ho do priečinka `plugins` v adresári CloudCompare (vedľa ostatných `Q*_PLUGIN.dll`).
3. Spusti CloudCompare a v menu **Plugins** nájdeš **TreeSeg**.

> Plugin sa dá použiť len v tej verzii CloudCompare, pre ktorú je skompilovaný. S inou verziou sa nenačíta, lebo sa líši Qt aj knižnice CloudCompare. Verzia CloudCompare je v `.github/workflows/build-windows.yml` (`CC_COMMIT` pre alfu, `CC_BETA_COMMIT` pre betu).

## Použitie

V menu **Plugins → TreeSeg** sú štyri príkazy:

### 1. Segmentácia stromov
Označ mračno, nastav parametre na záložke **Segmentácia** a voliteľne aj výkres na záložke **DXF export**.

**Predvoľby:** hore v dialógu sa dá vybrať uložená sada nastavení (segmentácia aj DXF). Vstavané sú *Hustý les (predvolené)* a *Solitéry / park*. Vlastné nastavenia sa uložia pod menom tlačidlom **Uložiť ako…** a zmažú tlačidlom **Zmazať**.

**Dlaždice:** mračná väčšie ako nastavený počet bodov (predvolene 20 mil.) sa spracujú po dlaždiciach, čo šetrí pamäť. Dlaždice nie sú pravidelné štvorce. Z mapy výšok porastu (CHM, 0,5 m) sa nájdu koruny (watershed od vrcholov) a hranice medzi nimi vedú cez najnižšie miesta. Koruny sa potom zoskupia do dlaždíc nepravidelného tvaru podľa počtu bodov, takže hranica dlaždice vedie vždy medzerou alebo údolím medzi korunami a nerozdelí strom. Každá dlaždica sa spracuje aj s okolím (*Presah dlaždíc*, predvolene 12 m) a strom patrí dlaždici, v ktorej má pätu kmeňa. Hranice dlaždíc sa pridajú do CloudCompare ako červené polylínie na teréne („hranice dlaždíc“), aby sa dali skontrolovať.

**Viac mračien jedného územia:** keď je mračno rozdelené na viac súborov (dlaždice z SLAM softvéru), načítaj všetky, označ ich a v dialógu nechaj zapnuté **Spracovať vybrané mračná spolu**. Mračná sa pred segmentáciou spoja, takže strom na hranici medzi súbormi sa nerozdelí a čísla stromov sú jedinečné vo všetkých súboroch. Výsledné polia sa zapíšu späť do každého mračna a CSV, DXF a PDF sú spoločné. Pri samostatnom spracovaní sa stromy na hranici súborov rozdelia na dva kusy alebo prídu o časť koruny. Rovnaká voľba je v exporte z TreeID a v dávkovom spracovaní (*Súbory sú dlaždice jedného územia*).

**Veľmi husté mračná:** pri SLAM s desiatkami tisíc bodov na m² by sa presah dlaždíc zjedol celý limit bodov. Plugin preto presah automaticky zmenší a vypíše to do konzoly. Ak je pamäte dosť, oplatí sa zvýšiť *Dlaždice nad* (napr. na 50–80 mil. bodov): dlaždíc bude menej, spracovanie rýchlejšie a presah väčší.

Plugin pridá tieto scalar fieldy:

| Pole | Význam |
|---|---|
| `TreeID` | číslo stromu (0 = nepatrí žiadnemu stromu); číslovanie od zadaného čísla |
| `TreeClass` | 1 terén, 2 podrast, 3 kmeň, 4 koruna/konáre, 0 nezaradené |
| `HeightAboveGround` | výška nad DTM (voliteľné) |

**Terén** sa dá vytvoriť dvoma spôsobmi:
- **zo SLAM mračna** (robustný filter najnižších bodov),
- **z klasifikovaného mračna**, napríklad z leteckého lidaru, kde je terén už vyfiltrovaný. Mračno treba načítať do CloudCompare (môže mať iný global shift), vybrať ho v dialógu a zadať scalar field s klasifikáciou (predvolene `Classification`) a triedu terénu (predvolene 2). Z bodov terénu v okolí SLAM mračna sa vytvorí DTM a body SLAM mračna blízko neho dostanú triedu terén. Systematický výškový rozdiel medzi oboma mračnami sa odhadne z miest, kde obe vidia terén. Hodnota sa vypíše do konzoly a voliteľne sa odstráni; posun nad 0,3 m vypíše varovanie.

**LAS klasifikácia:** voliteľne (predvolene zapnuté) sa výsledok zapíše aj do štandardného poľa `Classification`, ktoré CloudCompare pri uložení do LAS/LAZ zapíše ako triedu bodu:

| Trieda | Význam |
|---|---|
| 1 | nezaradené |
| 2 | terén |
| 3 | nízka vegetácia: podrast nižší ako 0,5 m |
| 4 | stredná vegetácia: podrast (kroviny, zmladenie) |
| 5 | vysoká vegetácia: stromy (kmene, koruny, konáre) |

Triedy 6 a vyššie, ktoré mračno už má (napr. budovy), ostanú zachované. Klasifikované mračno sa dá rovno uložiť voľbou **Uložiť klasifikované mračno** (LAZ, LAS alebo BIN). Polia `TreeID`, `TreeClass` a `HeightAboveGround` sa do LAS uložia ako extra atribúty.

Po segmentácii vždy prebehne **kontrola kvality** a pridá sa scalar field `TreeQC` s kódmi problémov stromu (pozri nižšie).

Voliteľne vie exportovať každý strom ako samostatné mračno, terén a podrast ako samostatné mračná, CSV tabuľku stromov, DXF výkres a PDF report.

**Letecký sken (dron, ALS):** pri skenoch zhora zvoľ *Typ dát → Letecký sken zhora* (alebo predvoľbu *Dron / letecký sken zhora*). Kmene sú zhora vidieť len riedko, preto stromy rastú od **vrcholov korún** z mapy výšok porastu. Kmene, ktoré vidieť (najmä bez lístia), sa nájdu ako zvislé čiary bodov a pripoja sa ku korune nad nimi. Pomáha **intenzita** (pole `Intensity`): kmene a hrubé konáre odrážajú výrazne viac ako konáriky a kríky, takže kmene sa hľadajú len z jasných bodov a falošné „kmene“ v krovinách odpadnú. Prah sa určí automaticky. Ďalej platí:
- časti koruny bez kmeňa, ktoré sa dotýkajú stromu s kmeňom, sa k nemu pripoja (široké listnaté koruny majú viac vrcholov);
- objekty bez výškového rozsahu (drôty vedení, šum) sa vyradia;
- ak má mračno z dronu klasifikovaný terén (trieda 2), zvoľ v *Teréne* to isté mračno, pole `Classification` a triedu 2.

Pri zmene typu dát sa nastaví voxel 0,15 m, medzera grafu 0,6 m a vzdialenosť podrastu 3 m. V príkazovom riadku je to prepínač `-AERIAL`.

### 2. Export DXF / CSV z TreeID
Vytvorí výkres, tabuľku a PDF report z už segmentovaného mračna bez nového výpočtu, napríklad po ručných úpravách. Použije `TreeID` a ak existuje, aj `TreeClass`. Terén pre výkres môže byť z bodov terénu samotného mračna alebo z klasifikovaného mračna (letecký lidar). Voliteľne aktualizuje LAS klasifikáciu podľa upravených `TreeID` / `TreeClass`.

### 3. Dávkové spracovanie
Spracuje viac súborov za sebou (LAS, LAZ, PLY, BIN, E57, TXT…) bez ručného otvárania v CloudCompare. Vyber súbory, výstupný priečinok a výstupy: segmentované mračno (BIN alebo LAZ s poliami `TreeID`, `TreeClass`, `TreeQC`), CSV, DXF a PDF. Výstupy majú názov podľa vstupného súboru. Použijú sa posledné nastavenia segmentácie a DXF; tlačidlom **Nastavenia segmentácie…** sa dajú zmeniť (aj výberom predvoľby). Chyba v jednom súbore spracovanie nezastaví, súhrn sa vypíše do konzoly.

### 4. Editor stromov
Interaktívny nástroj priamo v 3D okne (panel vpravo hore). Úpravy sa zapisujú priamo do `TreeID` a `TreeClass`.

- **Čísla stromov** pri vrchole každého zobrazeného stromu. Aktívny strom má žlté číslo, stromy na kontrolu červené, skontrolované zelené.
- **Os kmeňa a DBH**: os kmeňa (červená) a kruh DBH (modrý) aktívneho stromu tak, ako pôjdu do DXF. V hlavičke panela je výška, DBH a počet bodov aktívneho stromu.
- **Ďalší podozrivý** (Q): prechádza neskontrolované stromy označené kontrolou kvality, od najzávažnejších. Pri aktívnom strome je červeno vypísaný dôvod. Počítadlo ukazuje neskontrolované / všetky podozrivé.
- **✓ Skontrolovaný** (K): označí aktívny strom ako skontrolovaný, *Ďalší podozrivý* ho preskočí. Zoznam sa ukladá do metadát mračna, takže vydrží aj po uložení do BIN a opätovnom otvorení.
- **Prepočítať**: po úpravách u zmenených stromov znova nájde kmeň (rozdelí body na kmeň a korunu), prepočíta výšku, DBH, os kmeňa a kontrolu kvality. Body stromov sa nemenia. Body pridané k stromu polygónom alebo pripojením sa tak správne zaradia do kmeňa alebo koruny. Ak sa kmeň nenájde, triedy ostanú pôvodné.
- **Kmeň a koruna znova** (R): aktívny strom (napríklad už očistený polygónom) znova rozdelí na kmeň a korunu a zapíše to do `TreeClass`. Pred spustením sa otvorí dialóg s parametrami segmentácie, takže pri problematickom strome sa dá skúsiť napríklad citlivejšie hľadanie kmeňov. Tieto nastavenia sa ukladajú zvlášť a nemenia nastavenia bežnej segmentácie. Body stromu ani `TreeID` sa nemenia, terén okolo sa použije len na výšku nad terénom. Potom sa prepočíta výška, DBH a os kmeňa. Ctrl+Z vráti celý krok.
- **Výber stromu**: režim *Vybrať* a klik na bod stromu. Aktívny strom je žltý, ostatné majú náhodné farby, terén je hnedý a podrast tmavozelený. Tlačidlá ◀ ▶ (alebo PageUp / PageDown) prechádzajú stromy, *Priblížiť* zaostrí kameru na aktívny strom.
- **Zobraziť**: všetko / len stromy / len aktívny strom / aktívny strom a jeho susedia / **aktívny strom a okolie**. Okolie ukáže všetky body do zadanej vzdialenosti od aktívneho stromu (predvolene 5 m) vrátane nepriradených bodov a podrastu; terén len do 1,5 m od kmeňa (spodok kmeňa býva zaradený ako terén). Keď sa našla len časť koruny, zvyšok sa doplní polygónom a tlačidlom **→ Aktívny**.
- **Polygón** (ako Trim v CloudCompare): ľavý klik pridá bod, pravý klik polygón uzavrie, Esc ho zruší. **Medzerník** prepína polygón a otáčanie kamery; po vykonaní akcie sa polygón vypne a kamera sa dá znova otáčať.
  - **Vnútri**: zobrazené body vo vnútri polygónu (cez celú hĺbku pohľadu).
  - **Vonku** (Tab prepína): body **aktívneho stromu** mimo polygónu; susedné stromy sa nemenia. Obkreslíš korunu a kmeň a zvyšok (stena, živý plot, cudzia vetva) odstrániš alebo oddelíš ako nový strom.
  - Akcie: **→ Aktívny** (1), **→ Nový strom** (2), **→ Nezaradené** (3, `TreeID` 0, `TreeClass` 0). Voliteľne len body v rozsahu **výšky nad terénom**, napríklad 2–100 m.
  - Body terénu v polygóne dostane strom (→ Aktívny, → Nový strom) len do 1,5 m od svojho kmeňa. Takto sa doplní spodok kmeňa, ktorý bol zaradený ako terén, a terén za stromom v smere pohľadu sa nezoberie. → Nezaradené terén nikdy nemení.
- **Pripojiť**: klik na iný strom ho pripojí k aktívnemu.
- **Rozdeliť**: automaticky rozdelí aktívny strom (počet častí alebo „auto“).
- **Zrušiť strom**: aktívny strom prestane byť stromom a jeho body budú nezaradené (`TreeID` 0, `TreeClass` 0), nie podrast. Hodí sa napríklad pre stĺp alebo budovu. V LAS klasifikácii budú mať triedu 1.
- **Prečíslovať…**: prečísluje stromy od zadaného čísla podľa polohy (zo severu na juh, zo západu na východ).
- **Späť** (Ctrl+Z) vráti ľubovoľný počet krokov. **Hotovo** editor ukončí a obnoví pôvodné farby mračna.

Klávesy: medzerník polygón / otáčanie, Tab vnútri / vonku, 1 / 2 / 3 akcia polygónu, Delete s polygónom → nezaradené, bez polygónu zrušiť aktívny strom, PageUp / PageDown predchádzajúci / ďalší strom, F priblížiť, Q ďalší podozrivý, K skontrolovaný, R kmeň a koruna znova, Ctrl+Z späť, Esc zrušiť polygón. Klávesy nefungujú, kým sa píše hodnota do políčka. Kým je editor otvorený, upravované mračno a jeho priečinok v DB Tree sú zamknuté: CloudCompare ich nezmaže klávesom Delete, z panela nástrojov ani z menu Edit. Po *Hotovo* sa zámok zruší.

### Kontrola kvality (QC)

| Kód | Kód v PDF | Význam |
|---|---|---|
| `VIAC_VRCHOLOV` | VV | viac oddelených vrcholov koruny (možné zliatie stromov) |
| `SIROKA_KORUNA` | SK | priemer koruny väčší ako výška + 2 m (možné zliatie) |
| `FRAGMENT` | FR | veľmi malý strom alebo zvyšok |
| `DBH_VYSKA` | DV | štíhlosť h/d mimo rozsahu 20–160 |
| `BEZ_KMENA` | BK | kmeň nebol nájdený |
| `NAKLON` | NK | náklon kmeňa nad ~30° |
| `OKRAJ` | OK | strom zasahuje k okraju mračna; len informatívne, do kontroly sa nepočíta |

`TreeQC` je bitová maska (1 BK, 2 SK, 4 VV, 8 DV, 16 OK, 32 FR, 64 NK). Kódy sú aj v CSV (stĺpec `QC`), v DXF (vrstva `QC_KONTROLA`) a v PDF.

### Steny a ploty
Rovná zvislá plocha širšia ako kmeň (stena budovy, betónový plot, bok auta) nemôže byť kmeň: aj kmeň s priemerom 1 m je na šírke 1,2 m zjavne zakrivený. Takéto plochy sa pri segmentácii nájdu ešte pred hľadaním kmeňov. Ich body nebudú kmeňom ani súčasťou stromu a ostanú nezaradené (LAS trieda 1). Nastavenie v skupine *Steny a ploty*: min. šírka (1,2 m), min. výška (1 m) a tolerancia roviny (RMS 4 cm, pri zdvojených stenách po drifte SLAM väčšia). V príkazovom riadku sa filter vypína prepínačom `-NO_WALLS`. Pletivo ani živý plot sa takto nenájdu, lebo nie sú súvislá rovina. Tie sa čistia v editore polygónom (*Vonku → Nezaradené*).

### Kroviny a husto zarastené plochy
Podrast je vegetácia nižšia ako *Výška podrastu*, ktorá nepatrí žiadnemu stromu (kroviny, zmladenie, husté zárasty). Z bodov podrastu vyšších ako *Min. výška* (predvolene 0,3 m, tráva sa ignoruje) sa vytvorí mapa plôch v mriežke 0,5 m. Plochy bližšie ako *Spojiť do* (predvolene 1 m) sa spoja a menšie ako *Min. plocha* sa vynechajú. Každá plocha sa zakreslí ako **konvexný obal** a jeho lomy sú každý meter položené na terén. Ak je zvolený terén z leteckého lidaru, priemet ide na tento terén. Obaly, ktoré sa prekrývajú, sa spoja do jednej plochy. V PDF reporte je súhrn plôch krovín.

### Ďalšie atribúty stromu
- **Poloha a výška bloku (Z)**: terén priamo pri kmeni. Rovina sa preloží bodmi terénu do 0,75 m od päty kmeňa, keď ich je málo, do 1,5 m a 3 m. Odľahlé body (nízka vegetácia, kamene) sa vylúčia. Ak terén pri kmeni chýba, použije sa DTM. **Výška stromu** je rozdiel medzi najvyšším bodom stromu a touto výškou terénu.
- **Typ**: odhad ihličnatý (IHL) / listnatý (LIST) z tvaru koruny. Ihličnany majú najširšie miesto nízko a kužeľovitý profil, listnáče širokú korunu vo vyššej časti. Je to len odhad z geometrie.
- **Nasadenie koruny**: výška nad terénom, kde začínajú súvislé konáre. Hodnota nikdy nie je nižšia ako *Understory height*, lebo nižšie body sú podrast.
- **Objem kmeňa**: hrubý odhad `π/4 · DBH² · h · f` (f = 0,45 ihličnany, 0,50 listnáče), len pre stromy s DBH.
- **Ochranné pásmo**: polomer koruny + 1,5 m podľa STN 83 7010 (vrstva `OCHRANNE_PASMO`, vzdialenosť sa dá nastaviť).

Všetko je v CSV (`Type`, `CrownBase_m`, `Volume_m3`), v PDF aj v atribútoch bloku v DXF.

### PDF report
Obsahuje súhrn (počet stromov, plochu, počet stromov na hektár, pokryvnosť korún, výčetnú základňu, štatistiky výšok a DBH, počty ihličnanov a listnáčov, objem), výsledky kontroly kvality, histogramy hrúbok a výšok, situáciu s korunami a číslami stromov, zoznam stromov a legendu.

### DXF (R12, 3D)

Každú položku je možné vypnúť.

| Vrstva | Obsah |
|---|---|
| `KORUNY` | priemet koruny: konvexný obal alebo kružnica (priemer z plochy); vo výške najširšieho miesta koruny alebo na teréne |
| `KMENE` | bod päty kmeňa na teréne |
| `KMENE_DBH` | kruh DBH vo výške 1,3 m |
| `KMENE_OS` | 3D os kmeňa: lomená čiara cez stredy rezov, zjednodušená lomená čiara (tolerancia 0,1 m) alebo priamka od päty po vrchol |
| `KMENE_REZY` | kružnice priečnych rezov kmeňa v nastaviteľnom intervale |
| `KORUNY_REZY` | vodorovné obrysy koruny v nastaviteľnom intervale |
| `KOSTRA` | konáre a vedľajšie kmene (3D lomené čiary, voliteľne vyhladené; min. dĺžka a úroveň vetvenia sa dajú nastaviť) |
| `POPIS` | číslo stromu, výška, DBH |
| `STROMY` | blok `STROM` s atribútmi `CISLO, VYSKA, DBH_CM, KORUNA_PRIEMER, KORUNA_PLOCHA, KMEN_NAJDENY, TYP, NASADENIE_KORUNY, OBJEM_M3` (CloudCompare bloky nenačíta) |
| `VRSTEVNICE`, `VRSTEVNICE_HLAVNE` | vrstevnice z DTM |
| `TEREN_BODY`, `TEREN_KOTY` | body terénu s kótami v pravidelnej sieti (len tam, kde bol terén nasnímaný) |
| `PODRAST` | kroviny a husto zarastené plochy: konvexný obal každej plochy (alebo detailný obrys) s priemetom na terén |
| `PODRAST_POPIS` | max. výška a plocha každej plochy krovín |
| `QC_KONTROLA` | červený kruh a kód problému pri stromoch na kontrolu |
| `OCHRANNE_PASMO` | ochranné pásmo stromu (koruna + 1,5 m) |

> **CloudCompare a DXF:** CloudCompare z DXF nenačíta kružnice (CIRCLE) ani bloky (INSERT). Pri zapnutej voľbe *Kružnice ako polylínie* (predvolene) sa kružnice zapíšu ako uzavreté 3D polylínie, ktoré otvorí CloudCompare aj CAD. Pre čistý CAD výkres so skutočnými kružnicami ju vypni.

### Príkazový riadok

```
CloudCompare -SILENT -O mracno.laz [-O mracno2.laz] -TREESEG [-VOXEL 0.05] [-MIN_TREE_HEIGHT 3] [-UNDERSTORY_HEIGHT 2.5] [-TILE_POINTS 20] [-TILE_OVERLAP 12] [-FIRST_ID 1] [-NO_WALLS] [-JOINT] [-AERIAL] [-CSV stromy.csv] [-DXF stromy.dxf] [-PDF report.pdf] -SAVE_CLOUDS
```
`-JOINT` spracuje všetky načítané mračná spolu (dlaždice jedného územia). `-AERIAL` je režim pre letecké skeny (dron, ALS); treba ho zadať pred `-VOXEL` a ďalšie parametre.

## Algoritmus

1. **Voxelizácia** na pracovné rozlíšenie (predvolene 5 cm).
2. **DTM** z najnižších bodov v mriežke 0,5 m. Robustný filter odstráni bunky bez terénu (napr. koruny na okraji výrezu) a diery sa doplnia.
3. **Detekcia kmeňov** v pásme 0,3–5 m nad terénom. Hľadajú sa body s horizontálnou normálou (zvislý povrch). V tenkých výškových rezoch (30 cm) sa z nich tvoria oblúky obvodu kmeňa, ktoré sa skladajú nad seba do kmeňov, takže zákryty v SLAM dátach nevadia. Vďaka práci po rezoch sa nájdu aj hrubé kmene, ktoré sú v 3D zrastené s konármi alebo krovím. Dva kmene, ktorých kruhy vo výške 1,3 m sa prekrývajú, sa zlúčia do jedného.
4. **Rast korún** pomocou najkratších ciest z báz všetkých kmeňov naraz po kNN grafe voxelov. Cena hrany je `dĺžka^p` (predvolene p = 2), takže preskakovanie medzier medzi korunami je drahé.
5. **Bariéra podrastu**: vegetácia nižšie ako *Understory height* a ďalej od kmeňa ako *Min. distance from stem* je podrast. Rast cez ňu nepokračuje, takže krovie už nespojí kmeň s kmeňom susedného stromu. To bola hlavná príčina zlievania stromov.
6. **Obnova skrytých kmeňov**: ak sa k nízkej vegetácii ďaleko od kmeňa dá dostať len zostupom z koruny (aspoň o *Hidden stem descent*), ide o kmeň stromu, ktorý detekcia nenašla. Pridá sa ako nový kmeň a rast sa zopakuje.
7. **Stromy bez nájdeného kmeňa**: vysoké samostatné zhluky nad vrstvou podrastu sa pridajú ako ďalšie stromy. Príliš nízke „stromy“ sa preradia do podrastu.
8. **DBH** sa počíta z kruhu fitovaného metódou RANSAC a geometrickou optimalizáciou na body povrchu kmeňa okolo 1,3 m. Hodnota sa zapíše len pri dostatočnom pokrytí obvodu. Ďalej sa počíta výška a plocha koruny (konvexný obal).

## Hlavné parametre

| Parameter | Predvolené | Kedy meniť |
|---|---|---|
| Voxel size | 0,05 m | 0,08–0,10 m pre veľmi veľké mračná (rýchlosť, pamäť) |
| Min. verticality | 0,85 | zníž (0,80), ak chýbajú kmene; zvýš, ak pribúdajú falošné |
| Min. stem length | 1,3 m | zníž v hustom podraste, kde sú kmene zakryté |
| Gap tolerance | 0,15 m | najväčšia medzera, ktorú môže strom preklenúť |
| Gap penalty | 2,0 | zvýš (2,5–3), ak sa susedné koruny zlievajú |
| Understory height | 2,5 m | výška vrstvy podrastu; pri solitéroch s nízkymi konármi zníž na ~0,5 m |
| Hidden stem descent | 2 m | 0 = vypnúť obnovu skrytých kmeňov |
| Min. tree height | 3 m | nižšie objekty sa preradia do podrastu |

## Vývoj

- `qTreeSeg/core/` – algoritmus (čisté C++17 bez závislostí okrem `nanoflann.hpp`)
- `qTreeSeg/src`, `qTreeSeg/include` – plugin pre CloudCompare a dialóg parametrov
- `cli/treeseg_cli.cpp` – testovacia konzolová aplikácia (`g++ -O2 -std=c++17 -pthread qTreeSeg/core/TreeSegCore.cpp cli/treeseg_cli.cpp`)
- `.github/workflows/build-windows.yml` – po každom pushi zostaví DLL pre 2.14.alpha (release `plugin-latest`) aj pre 2.14.beta (release `plugin-beta`)
