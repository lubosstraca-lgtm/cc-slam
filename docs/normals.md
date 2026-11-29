# SLAM normály – plugin pre CloudCompare

Normály pre SLAM mračná: ostré na hranách a v rohoch, orientované k polohe skenera v čase merania
(trajektória + GPS čas), so zjednotením znamienka medzi susedmi na tej istej rovine. K tomu nástroje na
vektorizáciu (hrany, útvary, miestnosti, otvory, pôdorys, línie, rezy, kóty, potrubia) s exportom do DXF.

Pluginy sú pre Windows 64-bit:
- **CloudCompare 2.14.beta** (build z 21. 11. 2026, Qt 6) → release [plugin-beta](../../releases/tag/plugin-beta)
- **CloudCompare 2.14.alpha** (build z 11. 5. 2025, Qt 5) → release [plugin-latest](../../releases/tag/plugin-latest)

Obe verzie majú rovnaké nástroje, líšia sa len verziou CloudCompare, pre ktorú sú zostavené.

## Inštalácia

1. Stiahni `QSLAMNORMALS_PLUGIN.dll` (a voliteľne `QXRAY_PLUGIN.dll`) z release pre svoju verziu CloudCompare.
2. Skopíruj ich do priečinka `plugins` v adresári CloudCompare, alebo bez admin práv do
   `%APPDATA%\CCCorp\CloudCompare\plugins` (CC odtiaľ načítava pluginy tiež; drž len jednu kópiu).
3. Spusti CloudCompare.

Nič iné sa neinštaluje.

V menu *Plugins → SLAM normály* sú:

| Položka | Čo robí |
|---|---|
| **SLAM normály** | výpočet normál (s trajektóriou alebo bez nej) |
| **Klasifikácia terénu** | polia *SN Ground* a *SN HAG*, aj s viacerými úrovňami terénu |
| **Roviny a útvary** | hrana z 2 rovín, útvar, miestnosť jedným klikom, otvory, pôdorys podlažia |
| **Sledovanie línie, rezy, kóty** | automatické / ručné línie, rez s profilom, výškové kóty |
| **Potrubia a valce** | os valca s priemerom |
| **Odchýlky od roviny** | farebná mapa odchýlok + protokol |
| **Orez výšky (stály)…** | skryje strechu / strop vo všetkých mračnách, kým ho nevypneš |
| **Export do DXF…** | všetky výsledky do DXF s vrstvami |

## SLAM normály

1. Otvor mračno (LAS/LAZ) a ak ju máš, aj trajektóriu (napr. `*_traj.las`).
2. Vyber mračno (alebo viac dlaždíc – spracujú sa po jednej) a spusti nástroj.
3. V dialógu vyber trajektóriu a polia GPS času (vyberú sa automaticky), alebo **„— bez trajektórie —“**.

S trajektóriou sa pred výpočtom overí časová báza (časy bodov v rozsahu trajektórie, reálne vzdialenosti
bod–skener). Bez trajektórie sa normály orientujú takto:
- **mračno má GPS čas**: z bodov sa poskladá náhradná trajektória (ťažisko bodov každých 0,5 s). Na teste
  dalo rovnaké znamienko ako skutočná trajektória pri 97,4 % bodov;
- **bez času**: podľa voľného priestoru (na ktorej strane plochy je prázdno), pri nerozhodnosti podľa ťažiska
  okolia, inak hore. Toto je menej spoľahlivé – znamienko môže byť miestami opačné.

Výstup:
- normály v mračne (existujúce sa prepíšu),
- `SN Curvature` – krivosť okolia (λ0/Σλ); vysoké hodnoty = hrany a rohy,
- `SN View Cos` (voliteľne, len s trajektóriou) – |cos| uhla medzi normálou a lúčom skenera.

## Spoločné ovládanie nástrojov

Každý nástroj je panel v rohu 3D okna. Hore je výber nástroja a **⚙** (nastavenia: roviny, zobrazenie,
parametre sledovania línie). Pod ním:
- **Vybrané** – roviny / steny, ktoré si klikol (Delete = odobrať označenú),
- **Výsledky** – všetko, čo nástroj v tejto relácii vytvoril; ktorýkoľvek výsledok sa dá označiť a
  **Odstrániť** (zmaže sa aj z DB). *Späť* (Backspace) odstráni posledný.

*3D kurzor* sa prichytáva na mračno: šípka ukazuje normálu (zelená = k tebe, červená = od teba, ⊙ / ⊗ pri
pohľade v osi normály), pod panelom sú súradnice bodu a typ plochy. Plocha pod kurzorom sa zvýrazní ešte
pred kliknutím.

**Rýchle klikanie:** nástroje nepoužívajú výber bodu CloudCompare (pri veľkých mračnách prechádza všetky
body a trvá aj sekundy) – bod sa vezme z hĺbky práve zobrazeného obrazu (okamžite, aj cez orez) a pri
línii sa spresní na najbližší bod plného mračna. Dvojklik ostáva CloudCompare (presun stredu otáčania).
Body plného mračna pre sledovanie línie a okno rezu sa čítajú po dlaždiciach 6 m cez index úsekov
(SLAM mračno je zoradené v čase, takže dlaždica je niekoľko tisíc súvislých úsekov namiesto čítania celého
mračna); index sa vytvorí pri prvom kliknutí jedným paralelným prechodom.

Pri spustení sa mračno raz rozdelí na rovinné plochy (pri ~1,8 M bodoch ~2 s), potom je každý klik
okamžitý. Prvé spustenie na mračne pripraví pracovné mračno (voxel 2 cm).

**Koplanárne časti:** stena rozdelená dverami, stĺpom alebo zárubňou je pre segmentáciu viac plôch.
**Shift + klik** (alebo zaškrtnutie „Ďalší klik pridať k označenej rovine“) pridá kliknutú plochu k označenej
rovine – prepočíta sa z bodov všetkých častí, v zozname má „(N častí)“. V ⚙ sa dá zapnúť aj automatické
pripájanie všetkých koplanárnych častí (uhol do 2°, posun do 2 cm, do 2 m od roviny).

**Orez výšky (stály):** v každom paneli (aj v menu) – body nad *vrchom* a pod *spodkom* sa skryjú vo všetkých
mračnách a sieťach (napr. strecha, strop) a **ostanú skryté**, kým orez nevypneš – aj pri prepínaní nástrojov
a po ich zatvorení. *Vrch klikom* / *Spodok klikom* nastaví výšku ďalším klikom, *Podlažie klikom* (klik na
podlahu) nastaví spodok 0,2 m pod podlahu a vrch o výšku podlažia vyššie. S orezom sa klikanie v nástrojoch
berie z viditeľných bodov (z hĺbky obrazu), takže pod odrezaným stropom sa dajú klikať steny a podlaha
a vyklikať vnútorné hrany miestností. Orez platí aj pre X-ray a pre okno rezu. Natívne nástroje CloudCompare
(napr. body a štítky) ho pri vyberaní bodov ignorujú. Clipping box CloudCompare po skončení orez zruší.

## Roviny a útvary

Režim **Interiér / Exteriér** v hlavičke vyberá nástroje: v interiéri hrana, útvar, miestnosť, otvory,
pôdorys; v exteriéri hrana a útvar s terénom.

### Hrana z 2 rovín

1. Klikni na bod prvej roviny (napr. podlaha), potom na druhú (napr. stena). Ich priesečník sa pridá ako
   polyline (vrstva HRANY), orezaný na úseky, kde majú body obe roviny (dvere hranu rozdelia).
2. *Ponechať prvú rovinu* (⚙): podlahu stačí kliknúť raz a potom postupne steny.

Typ hrany:
- **Priamka** – každá plocha = jedna rovina, hrana = ich priesečník (úsečky).
- **Lomená** – plochy sa rozrastú aj po prehnutej časti, hrana sa zmeria v krokoch (*Krok merania*, 25 cm)
  a zjednoduší sa: vrchol pribudne tam, kde sa skutočná hrana odchýli viac ako o *Toleranciu zlomu* (2 cm).

### Útvar z viacerých rovín

Klikni podlahu (prípadne aj strop) a bočné roviny objektu, potom **Enter**. Bočné roviny sa zoskupia do
objektov automaticky (ktoré sa dotýkajú) alebo ručne (*Ďalší objekt*). Strany sa zoradia podľa toho, ktoré
susedia – funguje aj **tvar L, U, T** a uskočené steny (dve rovnobežné susedné steny dostanú medzi sebou
krátky spoj). Ak automatické poradie zlyhá, zapni *Poradie strán podľa klikania*. Vznikne uzavretý obrys,
so stropom hranol (OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY). V konzole sú dĺžky strán, uhly, obvod, plocha a výška.

### Miestnosť jedným klikom

Klik na **podlahu** vnútri miestnosti. Plugin vezme zvislé plochy otočené ku kliknutiu, siahajúce od podlahy
pod strop, dlhšie ako *Min. dĺžka steny*, zlúči časti tej istej steny a z kliknutého bodu do všetkých smerov
hľadá najbližšiu stenu. Z nich poskladá obrys (so stropom hranol).

Steny miestnosti sú v zozname **Vybrané** a dajú sa upraviť – obrys sa hneď prepočíta a nahradí predošlý:
- **klik na stenu** v 3D = pridať stenu (kus už zaradenej steny sa k nej pripojí),
- **Delete** = odobrať označenú stenu,
- **Enter** = hotovo, **klik na podlahu** = ďalšia miestnosť.

Ak sa obrys nepodarí (málo stien, chýbajúca stena), panel ukáže, koľko stien sa našlo a koľko smerov
z miesta kliknutia nemá stenu – chýbajúce steny sa dajú doklikať.

### Otvory v stene

Klik na stenu → dvere a okná ako obdĺžniky v rovine steny (vrstva OTVORY), s rozmermi a výškou parapetu.
Otvor je diera v bodoch steny, cez ktorú skener videl za stenu; tiene nábytku pred stenou sa vynechajú.
Koplanárne časti steny (napr. kusy vedľa dverí) sa pridajú automaticky – bez nich by otvor ležal mimo
kliknutej plochy. Panel ukáže, koľko dier sa v stene našlo a prečo boli zamietnuté (malé, pri okraji, tvar,
tieň). Ak chýba kus steny, pridaj ho Shift + klikom.

### Pôdorys podlažia jedným klikom

Klik na podlahu → všetky steny podlažia preťaté vodorovným rezom (predvolene 1 m nad podlahou) ako úseky,
prerušené pri dverách a prechodoch (medzera nad 0,3 m), spojené v rohoch do polylínií (vrstva PODORYS).

## Sledovanie línie, rezy, kóty

### Sledovanie línie

Prepínač **Automaticky / Ručne**:
- **Ručne:** každý klik = vrchol polylínie, Backspace odoberie posledný, Enter uloží.
- **Automaticky:** línia sa sleduje sama. Výber línie:
  - **v mračne** – 2 kliky priamo na línii (napr. na päte obrubníka),
  - **v reze** – 2 hrubé kliky pozdĺž línie, otvorí sa okno s priečnym rezom. V ňom sa presne kliknú
    sledované body (prichytávajú sa na roh profilu do 3 cm). **Viac bodov = viac línií naraz** (napr. päta
    aj vrch obrubníka).

**Smer:** predvolene sa línia sleduje **len v smere kliknutia** (od 1. bodu cez 2. bod ďalej); voliteľne
oboma smermi. Za 1. klik sa dá pokračovať aj neskôr klikom za ten koniec.

**Sledovať podľa:** predvolene **automaticky** – po 2 klikoch sa vyskúša tvar, intenzita aj farba a vyberie sa
kanál, ktorého priečny profil je medzi kliknutými bodmi rovnaký a má jednoznačnú polohu (rovná zem bez hrany
nie je dobrá na tvar, rovnomerný asfalt na intenzitu); ak sú dobré viaceré, použijú sa spolu. Výber a vhodnosť
kanálov v % sa ukážu v paneli. Ručne sa dá zvoliť tvar (obrubník, päta steny, schod), **intenzita** alebo
**farba** (vodorovné značenie, hrana asfaltu a dlažby, okraj trávnika), alebo kombinácia. Body sa berú z plného mračna (dlaždice 1 cm
podľa potreby), nie z pracovného 2 cm mračna.

Ako sa sleduje: každých 10 cm sa mračno prereže kolmo na líniu a hľadá sa posun, pri ktorom rez najlepšie
sedí s naučeným profilom (normalizovaná krížová korelácia, presnosť pod 1 cm). Najviac váži okolie
kliknutých bodov, takže iný povrch ďalej od línie nevadí. Profil sa prispôsobuje postupným zmenám (napr.
znížený obrubník pri vjazde), oblúky sú povolené. Roh = prudká zmena smeru spolu s poklesom zhody.

**Prečo línia skončila** – panel ukazuje pri každom konci dôvod (profil sa zmenil / prudká zmena smeru /
chýbajú body / max. dĺžka) so zhodou v %. Body línie sú zafarbené podľa istoty (zelená = istá, žltá =
slabšia, červená = premostená). Červený bod = koniec, kde sa sledovanie zastavilo. Tlačidlo
**Pokračovať napriek tomu** potlačí líniu ďalej o nastavenú dĺžku (2 m) aj pri slabej zhode.

Ďalej:
- **Klik za koniec:** bod sa prichytí na líniu, úsek ku koncu sa dosleduje odzadu, pri ostrej zmene smeru
  sa vloží roh, potom sa pokračuje.
- **Klik na čiaru:** odsekne líniu v tom mieste – odpadne časť na strane odvrátenej od kliknutých bodov
  (medzi nimi bližší koniec). Ďalší klik na čiaru odsekne aj druhý koniec, klik mimo čiary určí, kam pokračovať.
- **Enter** uloží (vrstva LINIE), **Backspace** vráti krok, **Esc** zahodí.

**Výstup:** *lomená čiara* (zjednodušená v tolerancii), alebo **priamky a oblúky** – línia sa nahradí rovnými
úsekmi a kruhovými oblúkmi, ktoré sa od nameraných bodov neodchýlia viac ako o toleranciu zjednodušenia
(oblúk len tam, kde ušetrí vrcholy; oblúky prechádzajú presne koncovými bodmi, výška sa mení lineárne).
V CloudCompare sa oblúky kreslia zahustené; v DXF *2D pôdorys* sú to skutočné oblúky (vrcholy s „bulge“),
v 3D DXF zahustená 3D polylínia (oblúky v nej DXF nepodporuje).

**Napájanie na existujúce línie** (predvolene do 0,15 m): koniec novej línie pri konci existujúcej línie
(vrstva LINIE) sa s ňou spojí do jednej polylínie (aj s oblúkmi); koniec pri inej časti línie sa na ňu
prichytí (T-spoj); ak sa oba konce stretnú, línia sa uzavrie. Pôvodné línie sa skryjú – odstránenie výsledku
ich vráti. Platí pre automatické aj ručné línie.

### Rez (profil)

2 kliky = os rezu. Otvorí sa okno profilu (body do ±5 cm od roviny rezu, hrúbka sa dá meniť):
- **Merať:** 2 kliky → vodorovná vzdialenosť, prevýšenie, šikmá dĺžka, sklon v %.
- **Kresliť polylíniu:** kliky = vrcholy (prichytávajú sa na body), pravý klik odoberie posledný,
  *Nová polylínia* začne ďalšiu.
- **Uložiť** → polylínie do 3D (vrstva REZY), voliteľne aj os rezu.

### Výškové kóty

- **Klik** = kóta: bod s popisom výšky v 3D. Výška = medián terénu v okruhu 0,3 m (ak je mračno
  klasifikované), inak kliknutý bod.
- **Mriežka kót** na celom teréne po zvolenom rozostupe (uzly na násobkoch rozostupu).
- Export do DXF: vrstva KOTY, bod + text s výškou.

## Potrubia a valce

Klik na rúru, stĺp alebo zábradlie: z normál okolia sa nájde os, priečny rez sa preloží kružnicou a valec
sa sleduje pozdĺž osi aj cez kolená. Končí sa pri konci rúry, pri zmene priemeru o viac ako 20 % alebo pri
zakrytom úseku dlhšom ako *premostiť do*. Výsledok: os (vrstva POTRUBIA) s priemerom v názve a valce na
kontrolu. Rúry tenšie ako ~5 cm sú na hranici možností (pracovné mračno 2 cm).

## Odchýlky od roviny

Klik na stenu, podlahu alebo strop → mračno bodov plochy so scalar fieldom *Odchylka [mm]* a protokol
v konzole (*Uložiť protokol…*): referenčná rovina (vyrovnaná = rovinnosť, alebo vodorovná / zvislá),
priemer, RMS, min / max s polohou, P5 / medián / P95, podiely do 2 / 5 / 10 / 20 mm a sklon (mm/m).
Shift + klik pridá ďalší kus tej istej plochy a mapa sa prepočíta.

## Klasifikácia terénu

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

## Spojenie rohov a export DXF

- **Spojiť rohy**: konce susedných hrán sa predĺžia / skrátia do spoločného rohu (do 0,5 m) a spoja sa do
  súvislých polylínií. Pôvodné hrany sa skryjú (odstránenie výsledku ich vráti).
- **Export DXF…**: DXF R12 v globálnych súradniciach, vrstvy HRANY, OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY,
  OTVORY, LINIE, POTRUBIA, PODORYS, REZY, KOTY; 3D alebo 2D pôdorys. **Čistá topológia**: konce čiar bližšie
  ako tolerancia (3 cm) sa zlúčia do jedného bodu a konce pri inej čiare sa na ňu presunú (T-spoj) – výkres
  bez medzier a presahov. Skryté objekty sa neexportujú.

## X-ray (samostatný plugin `QXRAY_PLUGIN.dll`)

X-ray je **shader ako EDL a SSAO**: zapína sa v *Display → Shaders → X-ray* a platí naraz pre všetky mračná
v okne, kým sa nevypne. Pri zapnutí sa otvorí malé okno nastavení (dá sa zavrieť, nastavenia sa pamätajú).

Ako to počíta (rovnaký princíp ako EDL):
1. Každý bod pripočíta svoju váhu do 32-bitového desatinného obrazu – nič nič nezakrýva a nič sa „neprepáli“.
2. Jas sa zmeria podľa najhustejších miest na obrazovke (automatická expozícia).
3. Hustota sa zobrazí logaritmicky a zatieni ako EDL v troch mierkach (plné, ½ a ¼ rozlíšenie, zmiešané
   s váhami A0 / A1 / A2 ako `edl_mix`): pixel stmavne, keď sú susedia hustejší – steny, hrany a schody dostanú
   ostrý obrys.
4. Polylínie (hrany, línie, obrysy) sa kreslia navrch.

Farba: biela, RGB, podľa výšky, **zobrazené skalárne pole** (každé mračno farbami poľa, ktoré má práve
zobrazené v CC – škála aj orez rozsahu z vlastností poľa) alebo **skalárne pole sivou** (ľubovoľné pole, napr.
intenzita, od tmavej po svetlú v rozsahu 2–98 %). Tlačidlo ↻ načíta polia znova (aj po zmene škály v CC).
Orez výšky (stály) platí aj v X-ray.

Ďalšie nastavenia: váha bodu (hustota / *plochy videné zboku* podľa normál – v pôdoryse ostanú steny), pozadie (čierne, biele ako výkres, scéna), jas a automatický jas, kompresia jasu, sila a
polomer tieňovania, váhy mierok, veľkosť bodu, max. počet bodov v grafike.

## Ako to počíta (normály)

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
| **tento plugin** | 0,49° | **3,8°** | **2,5° / 10 %** | **0,09 %** |

Testy jadier (čisté C++ bez CloudCompare) sú v `test/` – spúšťajú sa v CI: hrany, útvary (aj L s uskočením,
pôdorys), miestnosti, otvory, terén s terasami, priamky a oblúky, sledovanie línie (obrubník s nájazdom: päta 3,9 mm, vrch
5,0 mm; značenie podľa intenzity), potrubia, DXF.

## Build

GitHub Actions (`.github/workflows/build-windows.yml`) zostaví obe DLL oproti CloudCompare `99d4ad28`
(2.14.beta, Qt 6.8.3, MSVC 2022) → release `plugin-beta`, a oproti `cc2fc1a6` (2.14.alpha, Qt 5.15.2) →
release `plugin-latest`.
