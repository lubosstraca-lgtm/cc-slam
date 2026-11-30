# SLAM vektorizácia – plugin pre CloudCompare

Vektorizácia SLAM mračien: hrany, útvary, miestnosti, otvory, pôdorys, línie, rezy, kóty, potrubia,
odchýlky od roviny a export do DXF. Do 30. 11. 2026 bola súčasťou pluginu SLAM normály.

Mračno musí mať normály (plugin [SLAM normály](normals.md)). Terén pre hranu stena–terén a kóty
berie z `Classification` = 2 (plugin [SLAM terén](ground.md), TreeSeg) alebo zo staršieho poľa
`SN Ground`.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

V menu *Plugins → SLAM vektorizácia* sú:

| Položka | Čo robí |
|---|---|
| **Roviny a útvary** | hrana z 2 rovín, útvar, miestnosť jedným klikom, otvory, pôdorys podlažia |
| **Sledovanie línie, rezy, kóty** | automatické / ručné línie, rez s profilom, výškové kóty |
| **Potrubia a valce** | os valca s priemerom |
| **Odchýlky od roviny** | farebná mapa odchýlok + protokol |
| **Orez výšky (stály)…** | skryje strechu / strop vo všetkých mračnách, kým ho nevypneš |
| **Export do DXF…** | všetky výsledky do DXF s vrstvami |

## Spoločné ovládanie nástrojov

Každý nástroj je panel v rohu 3D okna. Hore je výber nástroja a **⚙ Zobrazenie** (vybrané roviny, 3D kurzor,
zvýraznenie plochy). Nastavenia nástroja sú priamo v paneli v rozbaľovacích častiach so zvýrazneným nadpisom
(*Nastavenia rovín*, *Parametre sledovania*), ktoré si pamätajú, či sú otvorené. Pod nimi:
- **Vybrané** – roviny / steny, ktoré si klikol (Delete = odobrať označenú),
- **Výsledky** – všetko, čo nástroj v tejto relácii vytvoril; ktorýkoľvek výsledok sa dá označiť a
  **Odstrániť** (zmaže sa aj z DB). *Späť* (Backspace) odstráni posledný.

Kým je panel otvorený, kláves **Delete** maže len označenú položku v paneli (rovinu, stenu) – skratka
CloudCompare *Delete* (zmazanie vybraného mračna v DB) je dovtedy vypnutá a po zatvorení panela sa vráti.
Vysoký panel sa neskracuje, ale dá sa posúvať.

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
rovine – prepočíta sa z bodov všetkých častí, v zozname má „(N častí)“. V *Nastaveniach rovín* sa dá zapnúť aj automatické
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
2. *Ponechať prvú rovinu* (Nastavenia rovín): podlahu stačí kliknúť raz a potom postupne steny. Bez nej
   sa po vytvorení hrany zvýraznenie oboch rovín zruší.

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

Prepínač **Automaticky / Ručne** sa dá prepnúť **kedykoľvek počas kreslenia** – línia pokračuje: časť sa
nasleduje automaticky, ďalšia časť sa doklikne ručne a potom sa znova prepne na Auto.
- **Ručne:** každý klik = vrchol polylínie pri bližšom konci rozpracovanej línie (alebo začiatok novej),
  Backspace vráti posledný krok, Enter uloží. Ručné vrcholy sú modré a vo výsledku ostanú presne na mieste
  (zjednodušenie a oblúky sa robia len na automatických úsekoch medzi nimi).
- Po prepnutí na **Auto** klik za koniec dosleduje líniu tým smerom; ak bola línia doteraz len ručná, profil
  sa naučí z jej posledného úseku (max. 0,6 m).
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

## Spojenie rohov a export DXF

- **Spojiť rohy**: konce susedných hrán sa predĺžia / skrátia do spoločného rohu (do 0,5 m) a spoja sa do
  súvislých polylínií. Pôvodné hrany sa skryjú (odstránenie výsledku ich vráti).
- **Export DXF…**: DXF R12 v globálnych súradniciach, vrstvy HRANY, OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY,
  OTVORY, LINIE, POTRUBIA, PODORYS, REZY, KOTY; 3D alebo 2D pôdorys. **Čistá topológia**: konce čiar bližšie
  ako tolerancia (3 cm) sa zlúčia do jedného bodu a konce pri inej čiare sa na ňu presunú (T-spoj) – výkres
  bez medzier a presahov. Skryté objekty sa neexportujú.

## X-ray

Shader X-ray (*Display → Shaders → X-ray*) je samostatný plugin `QXRAY_PLUGIN.dll` v repozitári
[cc-xray](https://github.com/lubosstraca-lgtm/cc-xray). Polylínie z nástrojov tohto pluginu sa v ňom kreslia
navrch a *orez výšky (stály)* platí aj v X-ray.
