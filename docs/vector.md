# SLAM vektorizácia – plugin pre CloudCompare

Vektorizácia SLAM mračien: hrany, útvary, miestnosti, otvory, pôdorys, línie, rezy, kóty, potrubia,
odchýlky od roviny a export do DXF. Do 30. 11. 2026 bola súčasťou pluginu SLAM normály.

Mračno musí mať normály (plugin [SLAM normály](normals.md)). Terén pre hranu stena–terén a kóty
berie z `Classification` = 2 (plugin [SLAM terén](ground.md), TreeSeg) alebo zo staršieho poľa
`SN Ground`.

**Medzerník = pauza.** Kým je pauza zapnutá (v 3D okne svieti „PAUZA“), kliky do mračna nič nesledujú
ani neuložia – dá sa voľne otáčať, posúvať a dvojklikom meniť stred otáčania. Rozpracovaná línia ostáva;
druhý medzerník pokračuje tam, kde si skončil. V textovom poli (napr. číslo) medzerník píše normálne.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

V menu *Plugins → SLAM vektorizácia* sú:

| Položka | Čo robí |
|---|---|
| **Roviny a útvary** | hrana z 2 rovín, kostra budovy, útvar, miestnosť jedným klikom, otvory, pôdorys podlažia |
| **Sledovanie línie, rezy, kóty** | automatické / ručné línie, rez s profilom, výškové kóty |
| **Potrubia a valce** | os valca s priemerom |
| **Odchýlky od roviny** | farebná mapa odchýlok + protokol |
| **Lišta Orez výšky** | zobrazí / skryje lištu orezu (skryje strechu / strop vo všetkých mračnách, kým ho nevypneš) |
| **Orez útvarom, zoznam orezov** | dočasný orez mračna polygónom, kruhom alebo vybranou čiarou, zoznam orezov so zapínaním |
| **Export do DXF…** | všetky výsledky do DXF s vrstvami |

## Spoločné ovládanie nástrojov

Každý nástroj má okno v pravom hornom rohu 3D okna, rovnaké ako ostatné nástroje SLAM. Zhora nadol:
- **Ukončiť** (červené, vpravo hore) zavrie nástroj; hotové výsledky ostanú,
- **Nastavenia…** – čo sa nastaví raz (dosah roviny, krok a zhoda sledovania, profil zákazky, terén a intenzita na karte *Mračno*,
  3D kurzor na karte *Zobrazenie*). Ukážu sa len karty práve zvoleného nástroja. *Zrušiť* vráti pôvodné hodnoty.
- **výber nástroja** tlačidlami (opis nástroja je v bubline) a jeho voľby, ktoré sa pri práci často menia,
- **rámček**, čo práve urobiť a čo vyšlo,
- pri kostre, útvare a miestnosti zoznam **vybraných** stien / rovín (Delete = odobrať označenú),
- **zelené tlačidlo** = hlavný krok (Enter), *Späť* (Backspace) vráti posledný krok a keď nie je nič rozpracované,
  odstráni posledný výsledok, *Zahodiť* (Esc), *Pauza* (medzerník),
- **Výsledky** (rozbaľovacie) – všetko, čo nástroj v tejto relácii vytvoril; ktorýkoľvek výsledok sa dá označiť a
  **Odstrániť** (zmaže sa aj z DB), *Spojiť rohy do*, *Export DXF…*

Kým je okno otvorené, kláves **Delete** maže len označenú položku v paneli (rovinu, stenu) – skratka
CloudCompare *Delete* (zmazanie vybraného mračna v DB) je dovtedy vypnutá a po zatvorení okna sa vráti.
Klávesy **Enter, Esc, Backspace, Delete a medzerník** fungujú aj po kliknutí do panela alebo do DB stromu. V textovom
poli a v inom okne (nastavenia, rez) si ich nechá to pole alebo okno.
Okno vyššie ako 3D okno sa dá posúvať.

*3D kurzor* sa prichytáva na mračno: šípka ukazuje normálu (zelená = k tebe, červená = od teba, ⊙ / ⊗ pri
pohľade v osi normály), pod panelom sú súradnice bodu a typ plochy. Plocha pod kurzorom sa zvýrazní ešte
pred kliknutím.

**Rýchle klikanie:** nástroje nepoužívajú výber bodu CloudCompare (pri veľkých mračnách prechádza všetky
body a trvá aj sekundy) – bod sa vezme z hĺbky práve zobrazeného obrazu (okamžite, aj cez orez) a pri
línii sa spresní na najbližší bod plného mračna. Dvojklik ostáva CloudCompare (presun stredu otáčania).
Body plného mračna pre sledovanie línie a okno rezu sa čítajú po dlaždiciach 6 m cez index úsekov
(SLAM mračno je zoradené v čase, takže dlaždica je niekoľko tisíc súvislých úsekov namiesto čítania celého
mračna); index sa vytvorí pri prvom kliknutí jedným paralelným prechodom.

Prvé spustenie na mračne pripraví pracovné mračno (voxel 2 cm) a rozdelí ho na rovinné plochy, potom je každý
klik okamžitý. Oba časy vypíše konzola. Rovné miesta sa pri delení berú po celých kúskoch 8 × 8 cm, členité (hrany,
rámy, rohy) bod po bode; výpočet roviny používa vždy všetky body. Zmerané (4 jadrá, 4,4 a 4,9 M pracovných bodov):
hľadanie plôch 4,9 → 2,0 s a 5,3 → 2,4 s. Skutočne premenlivý voxel (4 cm na rovných miestach) sa skúšal tiež:
bodov ubudlo len 10 – 15 % a spolu s jeho prípravou to rýchlejšie nebolo.

**Koplanárne časti:** stena rozdelená dverami, stĺpom alebo zárubňou je pre segmentáciu viac plôch.
**Shift + klik** (alebo tlačidlo *Pridať kus*, platí na jeden klik) pridá kliknutú plochu k označenej
rovine – prepočíta sa z bodov všetkých častí, v zozname má „(N častí)“. Voľba *Pridať kusy automaticky* zapne
pripájanie všetkých koplanárnych častí (uhol do 2°, posun do 2 cm, do 2 m od roviny).

**Orez výšky (stály):** lišta **Orez výšky** (*SLAM → Zobrazenie*, dá sa ukotviť hore, ako každá lišta
CloudCompare) platí pre všetky nástroje, v ich oknách už nie je – body pod *spodkom* a nad *vrchom* sa skryjú vo všetkých
mračnách a sieťach (napr. strecha, strop) a **ostanú skryté**, kým orez nevypneš – aj pri prepínaní nástrojov
a po ich zatvorení. Poradie je **Spodok, Vrch**. ⌖ pri hodnote nastaví výšku ďalším klikom do 3D okna (ak beží
nástroj SLAM, klik si vezme on), **▲ / ▼** posunie orez o výšku podlažia, *Podlažie klikom* (klik na
podlahu) nastaví spodok 0,2 m pod podlahu a vrch o výšku podlažia vyššie. S orezom sa klikanie v nástrojoch
berie z viditeľných bodov (z hĺbky obrazu), takže pod odrezaným stropom sa dajú klikať steny a podlaha
a vyklikať vnútorné hrany miestností. Orez platí aj pre X-ray a pre okno rezu. Natívne nástroje CloudCompare
(napr. body a štítky) ho pri vyberaní bodov ignorujú. Clipping box CloudCompare po skončení orez zruší.

**Orez útvarom (dočasný):** tlačidlo **Orez útvarom** v lište *Orez výšky* alebo *SLAM → Zobrazenie → Orez útvarom, zoznam
orezov*. Okno sa otvorí v ľavom hornom rohu 3D pohľadu, takže môže ostať otvorené pri ktoromkoľvek nástroji.

- **Boundary** nechá len to, čo je v obryse (jeden stĺp, jeden dom). Zapnutých môže byť viac naraz, vidno potom všetky.
  **Mask** to, čo je v obryse, skryje (strom pred domom).
- Obrys: **Polygón** (ľavý klik = roh, pravý klik, dvojklik alebo Enter = uzavrieť, Backspace = posledný bod späť),
  **Obdĺžnik** (dva protiľahlé rohy), **Kruh** (stred a okraj). Orezáva sa v smere pohľadu do celej hĺbky, dom alebo stĺp je
  preto najlepšie obkresliť pri pohľade zhora. Pred prvým bodom sa pohľad normálne otáča. Medzi bodmi sa dá posúvať pravým
  tlačidlom a približovať kolieskom, ak je pohľad rovnobežný (nie perspektíva).
- **Z vybranej čiary:** obrys sa vezme z čiary, útvaru alebo skupiny vybranej v DB strome. Pôdorys oreže zvislo, obrys na stene
  vodorovne cez stenu. *Presah* pridá pás okolo čiary, aby na nej body steny neostali rozrezané.
- Ďalší nakreslený obrys v režime boundary oreže to, čo je práve vidno (napr. z domu jednu stenu). Predošlý orez sa tým v
  zozname vypne, zapnúť sa dá kedykoľvek.
- Obrys v režime mask pri zapnutom boundary platí **len vnútri neho** (napr. boundary = strom, mask = burina pod ním). Boundary
  ostane zapnutý a mask si jeho hranicu pamätá aj po jeho vypnutí, takže burina vedľa stromu ostane viditeľná.
- **Body orezu do triedy šum (7):** body vybraného orezu dostanú v poli `Classification` triedu 7. Pri mask sú to body, ktoré
  skryl, pri boundary tie, ktoré z neho vidno. Body skryté inými orezmi, orezom výšky alebo nástrojom a body vypnutých mračien
  sa nezmenia. Ak pole neexistuje, vytvorí sa (ostatné body 1). **Vrátiť** vráti pôvodné triedy, aj viac krokov za sebou,
  kým nezavrieš CloudCompare. Triedu 7 vynechá terén a TreeSeg ju neberie ako strom.
- **Zoznam orezov:** zaškrtnutie orez zapne a vypne, dvojklik na názov ho premenuje, dvojklik na *boundary* / *mask* režim
  prepne. *Celé mračno* na chvíľu ukáže všetko a druhým klikom orezy vráti. Ten istý zoznam je pod šípkou tlačidla v lište.

Orezy platia spolu s orezom výšky vo všetkých nástrojoch, v okne rezu aj v X-ray, kým ich nevypneš alebo nezavrieš CloudCompare
(do súboru sa neukladajú). Platia aj pre normály zobrazené ako línie. Mračno sa nemení, body sa len skryjú: výpočty nad celým mračnom (normály, terén, export) berú aj
skryté body, uložené mračno je celé. Nožnice CloudCompare strihajú len viditeľné body. Ich príkaz „potvrdiť a zmazať skryté body“
zmaže aj body skryté orezom, preto pred ním orezy vypni.

## Roviny a útvary

Režim **Interiér / Exteriér** v hlavičke okna vyberá nástroje: v interiéri hrana, kostra budovy, útvar, miestnosť,
otvory, pôdorys; v exteriéri hrana, kostra budovy a útvar s terénom.

### Hrana z 2 rovín

1. Klikni na bod prvej roviny (napr. podlaha), potom na druhú (napr. stena). Ich priesečník sa pridá ako
   polyline (vrstva HRANY), orezaný na úseky, kde majú body obe roviny (dvere hranu rozdelia).
2. *Ponechať prvú rovinu pre ďalšiu hranu* (v paneli): podlahu stačí kliknúť raz a potom postupne steny. Bez nej
   sa po vytvorení hrany zvýraznenie oboch rovín zruší.

Typ hrany:
- **Priamka** – každá plocha = jedna rovina, hrana = ich priesečník (úsečky).
- **Lomená** – plochy sa rozrastú aj po prehnutej časti, hrana sa zmeria v krokoch (*Krok merania* priamo v okne, 25 cm)
  a zjednoduší sa: vrchol pribudne tam, kde sa skutočná hrana odchýli viac ako o *Vrchol pri odklone nad* (2 cm).

**Roh stien aj cez zvod alebo krík** (len pri *Priamke*, predvolene vypnuté): zvislý roh dvoch stien sa vypočíta
rovnako ako v Kostre budovy. Doterajší výpočet kreslí roh len tam, kde sú do 10 cm od neho body oboch stien, takže
za odkvapovou rúrou chýba alebo je krátky. S voľbou stačí jedna stena, ktorá pri rohu naozaj končí. Časti bez bodov
sú prerušované vo vrstve HRANY_ODHAD. Pri iných hranách (podlaha a stena, strecha) sa nič nemení.

### Kostra budovy

Zvislé rohy, horné hrany a päta celej budovy z označených stien, naraz. Rohy sa hľadajú len medzi stenami v zozname
**Vybrané**, nič iné z mračna sa nekreslí. Päta na teréne terén vždy kopíruje (zlom do 3 cm).

1. **Označím steny sám**: klikni na steny. Kusy tej istej steny (medzi oknami, za balkónom) sa pridajú samy, zvyšok
   pridá Shift + klik. Alebo (voliteľne) **Navrhnúť celý dom**: klikni na jednu stenu a ostatné sa okolo
   domu nájdu samy.
2. Steny v zozname **Vybrané steny** sú vo farbách aj v 3D okne. Skontroluj ich, chýbajúcu doklikni, zlú odober (Delete).
   *Nájsť susedné steny* skúsi pokračovať od označenej steny.
3. **Enter** nakreslí kostru. **Backspace** ju zmaže a steny vráti do zoznamu, takže sa dajú upraviť.

Čo sa kreslí:

- **Rohy** (ZVISLE_HRANY): aj tam, kde vidno len jednu stenu, ak pri rohu naozaj končí (zvod, krík, výklenok).
- **Horné hrany** (OBRYS_HORE): z jednej steny, strecha netreba. Šikmá hrana štítu je tiež horná hrana.
- **Spodok stien** (OBRYS_DOLE): *Automaticky* kreslí v exteriéri pätu steny na teréne (treba klasifikovaný terén),
  inak hranu, kde body steny končia. Dá sa vybrať aj len koniec bodov alebo nič.
- **Odhadnuté časti** (HRANY_ODHAD): prerušovane to, čo nie je podložené bodmi, napríklad roh za živým plotom až
  po terén. Dajú sa vypnúť. V paneli je vždy dĺžka podložená bodmi a dĺžka odhadu.

Na čo si dať pozor: v zariadených miestnostiach vie vzniknúť falošný roh na skrini, na stavenisku s lešením sa
okolo domu nájde len časť stien a v päte ostane medzera tam,
kde ju zakrýva súvislý krík. Presnosť polohy je rovnaká ako pri
Hrane z 2 rovín (asi 3 mm na skúšobných mračnách), rozdiel je v tom, koľko rohov sa nájde a aké sú úplné.

### Útvar z viacerých rovín

Klikni aspoň 3 bočné roviny (steny) objektu, potom **Enter**. Podlaha, terén aj strop sú nepovinné:

- **bez podlahy v exteriéri** s klasifikovaným terénom stojí obrys na teréne pri stenách,
- **bez podlahy inak** je spodok vodorovný, tam, kde končia body stien. Rozhoduje najnižšia výška, na ktorej sa
  zhodnú aspoň dve steny, takže stena zakrytá skriňou ani stena klesajúca do suterénu výšku nepokazí,
- **bez stropu** idú zvislé rohy až tam, kde pri nich končia body stien, a vrch ich spojí. Pod sedlovou strechou je
  to výška odkvapu (štít sa nekreslí), pod pultovou má každý roh vlastnú výšku. Rohy, ktoré sa líšia o menej ako
  15 cm, dostanú spoločnú výšku. Ak je jedna zo stien pri rohu hore zakrytá, platí výška bližšia ostatným rohom,
- **so stropom** je vrch v rovine stropu.

*Priamka / Lomená* pri obryse na teréne: *Lomená* kopíruje terén pozdĺž stien, *Priamka* spojí len rohy vo výške
terénu. Steny, ktoré sa pri rohu nedotýkajú (zvod, krík), sa spoja do jedného objektu, ak sa inak žiadny neuzavrie.

Bočné roviny sa zoskupia do objektov automaticky (ktoré sa dotýkajú) alebo ručne (*Ďalší objekt*). Strany sa zoradia podľa toho, ktoré
susedia – funguje aj **tvar L, U, T** a uskočené steny (dve rovnobežné susedné steny dostanú medzi sebou
krátky spoj). Ak automatické poradie zlyhá, zapni *Poradie strán podľa klikania*. Vznikne uzavretý
obrys dole, obrys hore a zvislé hrany (OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY). V konzole sú dĺžky strán, uhly, obvod, plocha a výška.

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
tieň). Ak chýba kus steny, pridaj ho Shift + klikom. Strany sa dorovnajú na okraj steny v plnom mračne.

Režimy:
- **Auto** – klik na stenu otvory rovno nakreslí.
- **Poloauto** – klik na stenu otvorí okno len s touto stenou (pohľad spredu, všetky body mračna). Nájdené otvory sú
  už nakreslené, chýbajúce sa pridajú klikom do otvoru.
- **Manuál** – to isté okno, ale prázdne.

V okne: **klik do otvoru** ho nakreslí (obdĺžnik sa roztiahne po okraje steny, cez ojedinelé body aj cez priečku
okna do 12 cm), klik na nakreslený ho označí, **ťahanie rohu alebo strany** ho upraví. Pustená strana preskočí na okraj
steny, ak je do 5 cm (*Prichytiť na okraj steny*, dá sa vypnúť). *Nakresliť obdĺžnik* je pre otvor, ktorý klik nenájde
(zakrytý, bez okraja). *Dvere / okno* zmení druh, Delete maže, Backspace alebo Ctrl + Z vracia, Enter = hotovo, Esc =
zavrieť bez zmeny. Body do 60 cm za stenou sú modré, pred stenou oranžové.

Neskoršia úprava: *Upraviť otvory v okne…* (posledná stena, aj po režime Auto), alebo v režime Poloauto / Manuál klik na
tú istú stenu. Upravené otvory nahradia pôvodné.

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
- **Automaticky:** línia sa sleduje sama. **Sledovať** určuje, čo presne sa sleduje:
  - *Automaticky* – v kliknutých bodoch sa hľadá roh plôch, pruh farby alebo prechod intenzity,
  - *Hranu povrchov* – len roh dvoch plôch podľa tvaru (päta / vrch obrubníka, päta steny, schod),
  - *Vodorovné značenie* – len pruh farby / intenzity (jeho stred; výsledok os a / alebo obrys),
  - *Rozhranie* – len prechod na rovnej ploche (asfalt / dlažba, okraj trávnika),
  - *Uložený profil* – predloha uložená z hotovej línie (zvodidlo, koľajnica),
  - *Nakreslený profil* – profil z **editora profilov** (nižšie), aj s premenlivými rozmermi.

  Pri konkrétnej voľbe sa iný druh nehľadá – čiara na ceste vedľa obrubníka sa nezamení s obrubníkom.
  Body línie sa klikajú:
  - **Klikať v mračne** – 2 kliky priamo na línii (napr. na päte obrubníka),
  - **Klikať v reze** – 2 hrubé kliky pozdĺž línie, otvorí sa okno s priečnym rezom. V ňom sa presne kliknú
    sledované body (prichytávajú sa na roh profilu do 3 cm). **Viac bodov = viac línií naraz** (napr. päta
    aj vrch obrubníka).

**Smer:** predvolene sa línia sleduje **len v smere kliknutia** (od 1. bodu cez 2. bod ďalej); voliteľne
oboma smermi. Za 1. klik sa dá pokračovať aj neskôr klikom za ten koniec.

**Rez:** *šírka ±* v paneli (polovica šírky priečneho rezu) a *výška* v Nastaveniach, karta *Sledovanie*: **ako šírka** (štvorec), **vlastná** – len body
do zadanej výšky nad líniou a hĺbky pod ňou (obrubník bez áut, plotov a stromov nad ním), alebo **celá výška**
(±1,5 m – stena s pätou, zvodidlo so stĺpikmi; hrubší raster). Výška rezu sa ukladá aj do uložených profilov.

**Porovnávať podľa** (Nastavenia, karta *Sledovanie*, len pri *Sledovať: Automaticky*): predvolene **automaticky** – po 2 klikoch sa vyskúša tvar, intenzita aj farba a vyberie sa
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

**Uložiť ako:** *lomená čiara* (zjednodušená v tolerancii), alebo **priamky a oblúky** – línia sa nahradí rovnými
úsekmi a kruhovými oblúkmi, ktoré sa od nameraných bodov neodchýlia viac ako o toleranciu zjednodušenia
(oblúk len tam, kde ušetrí vrcholy; oblúky prechádzajú presne koncovými bodmi, výška sa mení lineárne).
V CloudCompare sa oblúky kreslia zahustené; v DXF *2D pôdorys* sú to skutočné oblúky (vrcholy s „bulge“),
v 3D DXF zahustená 3D polylínia (oblúky v nej DXF nepodporuje).

**Napájanie na existujúce línie** (predvolene do 0,15 m): koniec novej línie pri konci existujúcej línie
(vrstva LINIE) sa s ňou spojí do jednej polylínie (aj s oblúkmi); koniec pri inej časti línie sa na ňu
prichytí (T-spoj); ak sa oba konce stretnú, línia sa uzavrie. Pôvodné línie sa skryjú – odstránenie výsledku
ich vráti. Platí pre automatické aj ručné línie.

**Spojiť zlomky…** (v časti *Výsledky*): všetky línie vrstvy LINIE – kusy, ktorých konce na seba nadväzujú cez
medzeru (zadáš najväčšiu, predvolene 2 m), majú rovnaký smer (do 20°) a malé bočné posunutie (obrubník
prerušený autom), sa spoja do jednej polylínie. Pôvodné kusy sa skryjú, Backspace spojenie vráti.

**Robustnosť sledovania** (nápady z open-source detekcie obrubníkov a terénu – urban_road_filter,
lidar_curb_detection, Patchwork++, 3DLineDetection):
- stanica, ktorá odskočí od predpovedanej dráhy viac ako 4-násobok bežnej odchýlky (min. 1,5 cm), sa
  nevezme (susedná hrana, auto, tieň); tri rovnaké odskoky za sebou sú skutočný posun línie;
- *Min. zhoda* sa prispôsobuje línii: z mediánu a rozptylu zhody posledných 30 staníc (v šume nižšie, na
  čistom mračne vyššie – max. o 0,15);
- hľadanie a prichytenie sa zväčšujú, keď je mračno riedke (ďaleko od trajektórie), až 3-násobne;
- okraje pruhu farby: prah Otsu z miestneho histogramu (opotrebovaná farba).

**Hrana povrchov + ostrosť hrany:** ak má mračno pole **SN Curvature** (plugin Normály, λ0 / (λ0+λ1+λ2)
okolia bodu), pri *Sledovať: Hranu povrchov* sa porovnáva aj ostrosť hrany (Nastavenia, karta *Sledovanie*,
predvolene zapnuté). Sledovanie tak prejde aj cez znížený obrubník pri vjazde a v šume drží hranu pevnejšie
(test: šum 6 mm – bez ostrosti zastaví pri vjazde po 7 m, s ňou prejde 16,5 m, najväčšia odchýlka 1,6 cm).

**Výška obrubníka / schodu:** pri línii na hrane povrchov sa v každej stanici zmeria výška schodu (medián
povrchu na vyššej strane mínus nižšej, 5–35 cm od hrany). V názve a metadátach línie: *výška 3–15 cm (typ.
14), znížené: 8,6–11,6 m* – úseky nižšie ako polovica bežnej výšky (min. 6 cm) dlhšie ako 1 m = vjazdy.

**Typ značenia:** po sledovaní pruhu farby sa podľa rozmerov určí *plná* alebo *prerušovaná d / m* (medián
dĺžky čiar a medzier) a šírka – v názve a v metadátach (`SN_marking`).

### Editor profilov (nakreslený profil)

*Sledovať: Nakreslený profil → Editor…* Profil prvku so stálym tvarom (obrubník, betónové jersey, zvodidlo)
ako polylínia v reze: **x naprieč, y hore, [0, 0] = sledovaný bod** (červený krížik).
- **Kresliť** – klik pridá bod na koniec (5 mm krok, Shift = na bod rezu), body sa dajú ťahať, Delete zmaže;
  alebo body do **tabuľky**, alebo **Import DXF** (prvá polylínia; mm sa rozpoznajú).
- Úpravy celého profilu: **posun, otočenie okolo počiatku, mierka, zrkadlenie, počiatok do vybraného bodu**.
- **Sledovať** pri bode = z neho vznikne 3D línia (päta, hrana, vrch…); bez označenia sa sleduje bod pri počiatku.
- **Premenlivé rozmery (skupiny):** body jednej skupiny sa smú spolu posunúť o dx / dy v zadaných medziach.
  Obrubník: vrchné body v skupine 1 s *dy od −0,13 do +0,05* → výška sa pri vjazdoch mení, šírka nie.
  Jersey s nábehom: body nábehu v skupine s rozsahom.
- **Zachytiť rez z mračna** (pri 2. kliku posledného sledovania) na pozadie a **Napasovať na rez** – skúška:
  zelený profil, pokrytie v %, RMS a hodnoty premenlivých rozmerov.
- **Knižnica** – profily sa ukladajú pod menom (Uložiť / Uložiť ako / ✕).

Sledovanie: 2 hrubé kliky pozdĺž prvku (do 30 cm). Profil sa pri 2. kliku napasuje (aj otočený), potom sa
v každom kroku (10 cm) hľadá posun a premenlivé rozmery v povolenom rozsahu. Výsledok: línia pre každý
sledovaný bod (vrstva PROFILY); v paneli dĺžka, konce a rozsah premenlivých rozmerov (napr. *dy −11 … 0 cm*).

### Rez (profil)

2 kliky = os rezu. **Rozsah:** *Box* – rez len medzi kliknutými bodmi (+30 cm), alebo *Rovina* – zvislá rovina
cez oba body pokračuje cez celé mračno. Otvorí sa okno profilu (body do ±5 cm od roviny rezu, hrúbka sa dá meniť):
- **Merať:** 2 kliky → vodorovná vzdialenosť, prevýšenie, šikmá dĺžka, sklon v %.
- **Kresliť polylíniu:** kliky = vrcholy (prichytávajú sa na body), pravý klik odoberie posledný,
  *Nová polylínia* začne ďalšiu.
- **Uložiť** → polylínie do 3D (vrstva REZY), voliteľne aj os rezu.

### Výškové kóty

- **Klik** = kóta: bod s popisom výšky v 3D. Výška = medián terénu v okruhu 0,3 m (ak je mračno
  klasifikované), inak kliknutý bod.
- **Mriežka kót** na celom teréne po zvolenom rozostupe (uzly na násobkoch rozostupu).
- Export do DXF: vrstva KOTY, bod + text s výškou.

## Potrubia, valce a stĺpy

**Tvar: Okrúhle** – klik na rúru, stĺp alebo zábradlie: z normál okolia sa nájde os, priečny rez sa preloží
kružnicou a valec sa sleduje pozdĺž osi aj cez kolená. Polomer sa porovnáva s posledným úsekom, takže
**kužeľový stĺp** (postupne užší hore) sa sleduje celý; náhla zmena priemeru o viac ako 20 % (redukcia, päta)
sledovanie ukončí. Výsledok: os (vrstva POTRUBIA) s priemerom v názve a valce na kontrolu; ak sa priemer
pozdĺž osi mení, výsledok je **kužeľ** s priemerom na začiatku a na konci (v názve aj v metadátach).

**Tvar: Hranaté** – klik na zvislú stenu štvorcového / obdĺžnikového stĺpa: natočenie podľa normál stien,
prierez z rozsahu viditeľných stien (stačia 2 steny), stĺp sa sleduje hore aj dole. Výsledok: obrys päty
a hlavy (vrstva STLPY) a kváder na kontrolu; v paneli rozmery, výška a natočenie.

**Výložníky** (*Zvislý stĺp: aj výložníky*, predvolene zapnuté): pri zvislom stĺpe (okrúhlom aj hranatom) sa
okolo vrchu (3 m pod ním až 1 m nad ním) hľadajú ramená – výložník lampy, konzola / výložník trakčného
vedenia. Rameno je smer v pôdoryse obsadený bodmi súvisle od stĺpa von; vodiče, ktoré ho na konci križujú,
ho nezastavia. Výsledok: os ramena (vrstva VYLOZNIKY), dĺžka, smer (azimut od severu), výška konca nad pätou
a najnižší bod pri konci (bod uchytenia troleje). **… a vodiče na konci výložníka:** od najnižšieho bodu
(trolejový drôt) a od najvyššieho pri konci (nosné lano) sa sledujú vodiče ako nástrojom *Vodiče*; vezmú sa
len vodiče dlhšie ako 10 m, ktoré idú naprieč ramenom. Test: lampa 2 m pod 30° – 2,2 m (s hlavou svietidla),
30°; trakčný stĺp 3,1 m pod 90°, trolej 5,60 m nájdená na 50 m. Rúry tenšie ako ~5 cm sú na hranici možností (pracovné mračno 2 cm).

## Odchýlky od roviny

Klik na stenu, podlahu alebo strop → mračno bodov plochy so scalar fieldom *Odchylka [mm]* a protokol
v konzole (*Uložiť protokol…*): referenčná rovina (vyrovnaná = rovinnosť, alebo vodorovná / zvislá),
priemer, RMS, min / max s polohou, P5 / medián / P95, podiely do 2 / 5 / 10 / 20 mm a sklon (mm/m).
Shift + klik pridá ďalší kus tej istej plochy a mapa sa prepočíta.

## Vrstvy výsledkov

Výsledky sú v DB strome v skupine **SLAM – <mračno>**, rozdelené do podvrstiev podľa vrstiev DXF
(HRANY, HRANY_ODHAD, LINIE, ZNACENIE, PROFILY, POTRUBIA, STLPY, KOTY…). V paneli **SLAM** je sekcia **Vrstvy výsledkov** –
počet objektov a vypínač každej vrstvy naraz vo všetkých skupinách. Vypnutá vrstva sa neexportuje do DXF.

## Spojenie rohov a export DXF

- **Spojiť rohy**: konce susedných hrán sa predĺžia / skrátia do spoločného rohu (do 0,5 m) a spoja sa do
  súvislých polylínií. Pôvodné hrany sa skryjú (odstránenie výsledku ich vráti).
- **Export DXF…**: DXF R12 v globálnych súradniciach, vrstvy HRANY, HRANY_ODHAD (prerušovaná čiara),
  OBRYS_DOLE, OBRYS_HORE, ZVISLE_HRANY, OTVORY, LINIE, POTRUBIA, PODORYS, REZY, KOTY; 3D alebo 2D pôdorys. **Čistá topológia**: konce čiar bližšie
  ako tolerancia (3 cm) sa zlúčia do jedného bodu a konce pri inej čiare sa na ňu presunú (T-spoj) – výkres
  bez medzier a presahov. Skryté objekty sa neexportujú.

## X-ray

Shader X-ray (*Display → Shaders → X-ray*) je samostatný plugin `QXRAY_PLUGIN.dll` v repozitári
[cc-xray](https://github.com/lubosstraca-lgtm/cc-xray). Polylínie z nástrojov tohto pluginu sa v ňom kreslia
navrch a *orez výšky (stály)* platí aj v X-ray.

## Potrubia a valce bez normál (9. 12.)

Ak mračno nemá normály, nástroj „Potrubia a valce“ ich odhadne v pracovnom mračne (rovina cez 16 najbližších, bez
orientácie) – rúry, okrúhle aj hranaté stĺpy potrebujú len smer normály. Ostatné nástroje normály naďalej vyžadujú.
Test `run_trace` aj s `ESTN=1` (rovnaké výsledky).

Doplnené (9. 12. popoludní): normály sa neodhadujú pre celé pracovné mračno, ale len pre body, ktoré nástroj pri
kliku a pri sledovaní rúry / stĺpa naozaj načíta (`Index::enableLazyNormals`, každý bod raz). Test `LAZYN=1`.

## Stĺpy a potrubia oddelene, telesá do exportu (9. 12.)

- Rodina „Potrubia a valce“ má dva nástroje: **Stĺp (okrúhly, mrežový, hranatý)** a **Potrubie / rúra**.
- Stĺp (`tracePole`): vrstvy po 10 cm hore aj dole od kliku, v každej kružnica (okrúhly) alebo obdĺžnik s pevným
  natočením (mrežový / hranatý; rohy mreže v tenkej vrstve sa spoja); koniec, kde nič nesedí dlhšie ako „Premostiť do“
  (zem, vrch s ramenami). Os = priamka cez stredy (zlé vynechané, sklon do 10°), päta = najnižší bod pod stĺpom.
  Veľkosť po výške (medián z 5) sa rozdelí na časti dynamickým programovaním (najmenej 0,5 m): v každej priamka –
  konštantná = valec / hranol, so sklonom = kužeľ / zrezaný ihlan. Stupňovitý stĺp 0–3 m ⌀ 0,30 / 3–8 m ⌀ 0,20 →
  2 valce; mrežový 1,0 → 0,2 m → 1 zrezaný ihlan; 1,0 → 0,6 m a potom rovný → 2 časti. Normály netreba.
  „Plný hranatý stĺp (podľa jeho stien)“ = doterajší hranol (keď je vidno len stenu).
- Telesá (valce, kužele, ihlany stĺpov; valce potrubí; hranol) majú vrstvu a export DXF ich zapíše ako 3DFACE
  (v 2D pôdoryse sa vynechajú); DGN z nich spraví uzavreté plochy. Konzola vypíše počet plôch.

Doplnené (9. 12. popoludní): dva stĺpy blízko seba sa už nespájajú – okrúhly stĺp sa berie len ako súvislý povrch
(väzba 5 cm), mrežový ako konštrukcia spojená s klikom v 1 m hrubej vrstve (výstuhy spájajú rohy, susedný stožiar
nie) a ďalej len vnútri svojho obdĺžnika (+10 cm). Kus kružnice, ktorý je časťou niečoho väčšieho (roh mreže), nie je
okrúhly stĺp. Tvar: Automaticky / Len okrúhly / Len hranatý / mrežový / Plný hranatý (podľa stien). Testy: dva
okrúhle 16 cm od seba, dva mrežové 30 cm od seba.

Doplnené (9. 12. večer): veci pripevnené na mrežovom stĺpe (konzola, tabuľa, výložník, izolátory) už stĺp
nerozsekajú na hrubé kusy. Okno pri sledovaní nahor/nadol ide podľa mediánu posledných rezov (nerastie s tým, čo
trčí), každá zo 4 strán stĺpa je priamka po kusoch a rez, ktorý zo strany trčí o viac ako 3 cm, sa pre tú stranu
nepočíta. Nový kus len tam, kde sa mení zúženie (najmenej 1,5 m), kusy na seba nadväzujú bez schodu. Test: mrežový
1,0 → 0,2 m s konzolou, tabuľou, 2 výložníkmi a izolátormi → 1 zrezaný ihlan. D1d4, mrežový stožiar: predtým 3 kusy so
skokom 0,51 → 0,66 m, teraz 1 kus 0,99 × 0,78 → 0,40 × 0,40 m.

## Hranol / nosník (9. 12. 2026)

Nástroj v rodine *Potrubia a valce*: **jeden klik** na trám, krokvu, väznicu, oceľový profil alebo mrežový
nosník (prepojenie brány trakčného vedenia) → kváder po celej dĺžke (vrstva HRANOLY), os, prierez, dĺžka a sklon.

- Smer: najdlhší smer konštrukcie spojenej s klikom (guľa 0,8 m, pri širokom nosníku 1,6 / 2,4 m). Pri spoji
  alebo doske sa smer nedá určiť → zapni **2 kliky** (začiatok a koniec).
- Pozdĺž osi oboma smermi rezy každých 10 cm, v každom obdĺžnik prierezu (aj pootočený). Strana = medián bodov
  pri jej stene (šum ju nerozšíri). Okno ide podľa mediánu posledných rezov, takže to, čo hranol kríži alebo je
  naň pripevnené (väznica pod krokvou, záves pod nosníkom), ho nerozšíri; os sa 2× dorovná priamkou cez stredy.
- Štyri strany ako priamky (čo trčí o viac ako 3 cm, sa nepočíta), nový kus len kde sa mení zúženie (≥ 1,5 m).
- Koniec = kde končia body krajného rezu. Mrežový = žiadna stena nie je pokrytá (len pásy a diagonály).
- **Rozmer zadaný** (š × v v cm): keď je hranol vidno len z jednej strany (krokva zdola) – stena, ktorej body
  sú vidno, ostane na mieste, rozmer sa pridá smerom od nej.
- Testy (`tests/vector/run_beam.cpp`): trám 14 × 20 cm šikmo v pôdoryse → 138 × 198 mm, 6,01 m; krokva 35°
  zdola s väznicou, výška zadaná → 5,01 m, 35,0°; mrežový nosník 0,6 × 0,8 × 10 m na nohách so závesom →
  598 × 798 mm, 10,01 m. D1d4, prepojenie brány: jeden klik kdekoľvek → nosník od nohy po nohu 23,7 m,
  250 × 270 mm (rovnaký výsledok z 3 miest kliku).

