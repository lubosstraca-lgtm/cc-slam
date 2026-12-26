# Sledovanie línií V2 – plugin pre CloudCompare

Prerobené sledovanie línií (obrubníky, päty stien, vodorovné značenie, rozhrania) a nakreslených profilov
(obrubník, zvodidlo, betónová zábrana… ako celý objekt). Je to **samostatný DLL** `QSLAMTRACEV2_PLUGIN.dll`;
pôvodné *Sledovanie línie* v [SLAM vektorizácii](vector.md) ostáva bez zmeny, takže sa dajú porovnať vedľa seba.
Výsledky idú do tej istej skupiny „SLAM – mračno“ a vrstiev (LINIE, ZNACENIE, PROFILY), takže ich vidí panel
vrstiev aj *Export do DXF*.

Mračno nemusí mať normály – sklon povrchu sa počíta z bodov rezu. Intenzita a farby sa použijú, ak ich mračno má.

**Pri krokovaní obraz sleduje koniec línie** (Parametre, zapnuté): po každom kroku (↑) sa pohľad posunie, aby bol
aktívny koniec v strede 3D okna; natočenie a priblíženie ostanú, koniec je aj stredom otáčania.

**Medzerník = pauza.** Kým je pauza zapnutá (v 3D okne svieti „PAUZA“), kliky do mračna nič nesledujú
ani neuložia – dá sa voľne otáčať, posúvať a dvojklikom meniť stred otáčania. Rozpracovaná línia ostáva;
druhý medzerník pokračuje tam, kde si skončil. V textovom poli (napr. číslo) medzerník píše normálne.

## Čo je inak oproti pôvodnému sledovaniu

| Problém v pôvodnom | V2 |
|---|---|
| Pri kroku 1 m sa čiara usekla pred koncom | **Adaptívny krok**: na rovnej čistej línii sa predlžuje až po *Krok (max)*, pri strate sa polovičkuje až po *Presnosť konca* (2 cm) – koniec čiary sa nájde na ~1–2 cm aj pri kroku 1 m |
| Kanál (tvar / intenzita / farba) sa zvolil raz na začiatku | **V každom bode sa vážia všetky vlastnosti**: tvar rezu, sklon povrchu (ako normály), intenzita, farba. Váha = výška zhody × jej jednoznačnosť (výrazné maximum) × spoľahlivosť (či sa vlastnosť doteraz zhodovala s výsledkom) × kontrast pri učení. Vlastnosť, ktorá prestane sedieť (šev intenzity medzi prejazdmi), stratí váhu |
| Po zastavení a kliknutí línia odbočila inam | **Pokračovanie len tam, kde klik sedí**: klik musí byť pred koncom (nie bokom) a v mieste kliku musí byť tá istá línia, inak sa nič nepridá a zobrazí sa prečo. Úsek pred klikom sa dosleduje odzadu (ďalšia čiarka sa vezme od jej začiatku) |
| Občas zastavenie uprostred | Prekážky a medzery do *Preklenúť medzery do* sa preskočia (auto pri obrubníku, medzera prerušovanej čiary); za medzerou sa pokračuje len pri prísnejšej zhode a začiatok ďalšieho kusu sa dohľadá polovičkovaním |
| Profil sledoval len označené body | **Profil sa sleduje celý** – v každom bode sa napasuje celá lomená čiara (s premenlivými rozmermi), výstup na výber: len označené body / všetky vrcholy / všetky vrcholy + plocha (mesh) |
| Krok v centimetroch | Všetky parametre v **metroch** |

Ďalšie poistky: rovina (napr. asfalt) sa nepovažuje za tvar, lebo vyzerá rovnako pri posune do strany – takýto
„tvar“ sa nepoužije; krátky krok nesmie líniu posunúť ďaleko do strany (polovičný rez na konci); slabá zhoda na
konci posunie bod len čiastočne. Pri profile sa porovnáva napasovaný profil s tým istým profilom posunutým do
strany, takže znížený obrubník pri vjazde sa sleduje ďalej, ale rovina za koncom obrubníka už nie.

## Hotové prvky: koľajnice, zvodidlá, jersey, obrubníky (25. 12.)

**Sledovať = Celý prvok (koľajnica, zvodidlo, obrubník…)** ponúka zoznam hotových profilov s obrázkami; vlastné
profily z Editora sú v ňom navrchu. Netreba nič kresliť: vyber prvok, klikni naň dvakrát (druhý raz ďalej po ňom)
a sleduje sa celý oboma smermi. Kliknúť sa dá kamkoľvek na prvok, nemusí to byť hrana, a na ktorúkoľvek stranu.
Uložia sa pomenované línie (*Päta*, *Horná hrana*, *Temeno 1. koľajnice*, *Os koľaje*…), v „Uložiť“ sa dá zvoliť aj
celý profil alebo plocha.

| Skupina | Prvky | Čo sa prispôsobí |
|---|---|---|
| Koľajnice | koľaj 1435 mm (49E1, 60E1): obe koľajnice + os; samostatná koľajnica 49E1 (S49), 60E1 (UIC60), R65 | prevýšenie koľaje do 7° |
| Oceľové zvodidlá | zvodnica 310 × 80 mm (profil A, B), NH4 350 × 94 mm | náklon do 8° |
| Betónové zvodidlá | jersey 0,80 / 1,00 / 1,20 m obojstranné, 1,00 / 1,20 m jednostranné | šírka −5 až +7 cm, náklon do 5°, znížený nábeh až po 18 cm nad cestou |
| Obrubníky | cestný 15 cm (nad cestou 2 až 18 cm), nízky (2 až 7 cm), s prídlažbou 25 cm | výška |
| Ostatné | múrik / podmurovka, betónová žľabovka 60 cm | výška 20 až 120 cm a šírka 15 až 50 cm; hĺbka |

- **Koľajnica** sa sleduje podľa hlavy (temeno a boky). Ak hlava v skene chýba (úzke lesklé veci sken často
  vyfiltruje) a vidno len stojinu a pätu, poloha hlavy sa odhadne z celého prierezu a ďalej sa sleduje to, čo v bodoch
  naozaj je. Nástroj to napíše; polohu vtedy skontroluj v reze (kláves **G**). Pri celej koľaji daj oba kliky na **tú istú**
  koľajnicu.
- **Znížený nábeh jersey** netreba vyberať zvlášť: horná hrana klesá s ním až po koniec, päta ostáva na ceste.
- **Čo zo skenu nevidno** (druhá strana jersey, zadná hrana), sa dopočíta z tvaru. Nástroj to napíše a línia má v názve
  „(dopočítané z tvaru)“. Šírka jersey sa dá zmerať, len ak vidno aj vzdialenú hornú hranu.
- **Iný rozmer**: *Editor…* otvorí vybraný prvok ako základ, uprav ho a ulož pod vlastným názvom.
- Vlny zvodnice (medzi hranami) a hĺbka žľabovky sú približné, katalógy uvádzajú len vonkajšie rozmery.
- **Vyber správny typ**: zvodnica sa dá „napasovať“ aj na vrch betónového zvodidla. Žliabková (električková)
  koľajnica v ceste v ponuke nie je, zo zarovnanej koľajnice nie je v reze vidno tvar.

### Napasovať profil ručne v reze (26. 12.)

Keď prvok v skene vidno zle alebo výsledok nesedí, profil sa dá položiť rukou:

- zaškrtni **Po druhom kliku napasovať ručne v reze**, alebo
- pri hotovom sledovaní stlač **G** (tlačidlo *Napasovať v reze*); keď sa prvok nenašiel, G otvorí to isté okno.

V okne je rez bodmi a nad ním profil, pri koľajnici slabou čiarou aj stojina a päta. Myšou sa profil ťahá, modrý krúžok
ho natočí, zelené štvorčeky menia rozmer, šípky posúvajú o 1 mm (so Shift o 1 cm), Q / E natáčajú o 0,1°. *Pritiahnuť
k bodom* ho dorovná na najbližšie body. Posuvníkom hore (PageUp / PageDown) sa ide po prvku; profil možno položiť aj vo
viacerých rezoch, napr. v oblúku. **Sledovať odtiaľto** potom ide od položených miest ďalej: ak nakreslený tvar v bodoch
dobre sedí, sleduje sa tvar, inak to, ako prvok pri položenom profile v skene vyzerá.

Rozmery: ArcelorMittal Transport Rails (49E1, 60E1, R65), TPV 167 (NH4), TPV MEISER (A, B), TPV PREFA a CS-BETON
(šírka v päte a výšky zvodidiel), sklony New Jersey 7,5 cm / 55° / 84° z americkej predlohy, katalógové listy
obrubníkov a žľaboviek (Hornbach, Presbeton, CS-BETON).

Jadro: `qSlamVector/core/ProfilePresets` (zoznam), `VecProfile` má navyše medzeru medzi časťami (dve koľajnice),
náklon, „môže byť vidno len časť“ a miesta, kde nesmú byť body (vedľa hlavy a nad ňou). `fitVecProfile` meria oboma
smermi: body na profil aj profil na body.

Syntetické skeny (`tests/v2/run_presets_v2.cpp`: oblúk R 120 m, sklon 2 %, šum 6 mm, rozostup 12 mm,
tiene, štrk, stĺpiky, náhodné kliky): 76 zo 76 trás nájdených celých, línie do 1 až 5 mm, vzdialená horná hrana jersey do
1,5 cm; holá zem vedľa prvku sa odmietne. Pri šume 10 mm a rozostupe 20 mm koľajnice do 6 mm. V CloudCompare 2.14.0
preklikaná ulica s koľajou, jersey, zvodnicou a obrubníkom.

Skutočné skeny (26. 12., `tests/v2/run_hand_v2.cpp` drží to isté na umelých): štyri koľajnice elektrifikovanej trate, na
ktorých hlava takmer chýba, z jedného ručne položeného rezu 55 až 100 m; vzdialenosť dvoch koľajníc kolíše v strede o
3 až 4 mm, v 90 % miest do 11 mm. Diaľnica: jersey 1,20 m a zvodnica z dvoch klikov celých 120 m. Znížené nábehy jersey
sú overené **len na umelej scéne** (do 5 mm v bodoch línie, do 2 cm medzi nimi).

## Nové okno a menej vrcholov vodiča (23. 12.)

**Okno** (všetky tri nástroje V2 rovnako): hore je len to, čo treba pri práci – pri vedení *Nájsť všetky vodiče*,
režim **Auto / Poloauto / Manuál / Úpravy** (Poloauto = doterajšie *Krokovanie* šípkami, klávesy A / K / M / U ostali)
a *Pri krížení*. Priamo v paneli je aj to, čo sa často mení: *Najkratší vodič*, *Preklenúť medzery do*, *oboma smermi*, čo sa k vodiču
uloží (nosné lano, vešiaky, stĺpy) a ako sa čiara uloží s jej toleranciou. Pod textom s aktuálnym stavom sú tlačidlá len na to, čo sa práve dá urobiť, každé aj so svojím
klávesom: krok ďalej / späť, druhý koniec, vetvy pri krížení (s farbou ako v náhľade), úpravy vrcholu, úpravy vodiča pri
hľadaní všetkých. Všetko ostatné je v okne **Nastavenia…** (Sledovanie, Hľadanie všetkých, Čo sa uloží, Vlastnosti
mračna; *Predvolené hodnoty*). Tabuľka a CSV vodičov sú v časti *Merania*, ktorá sa rozbalí kliknutím.

**Uložený vodič** (`wireDrawn`): zo staníc sa najprv odstráni šum – medzi podperami (a zlomami) priamka v pôdoryse
a parabola vo výške; kde nestačia, hladká krivka (vážené vyhladenie s trestom za ohyb), ktorá sa ohne len toľko, koľko si
stanice žiadajú: medián 3 m úseku do ½ tolerancie + šum, žiadne tri stanice za sebou zreteľne bokom. Jedna-dve stanice
mimo (svorka, iné lano) sa neberú. Potom sa krivka zjednoduší: vrchol ostane, len kde by čiara ušla o viac ako
*Tolerancia čiary* (1 cm). Podpery sa hľadajú z mediánu smerov, takže ich nespraví jedna zlá stanica, a zlom sa posunie na stanicu, kde sa obe strany naozaj stretnú.

| vrcholy uložených vodičov, tolerancia 1 cm | predtým | teraz |
|---|---|---|
| elektrické vedenie (LMRK, 1 398 m, 2 424 staníc) | 992 (0,71 na m) | 272 (0,19 na m) |
| trakcia (D1d4, 3 628 m, 7 235 staníc) | 684 | 650 |

Najväčšia odchýlka stanice od čiary klesla na LMRK zo 156 na 60 mm (podpery už nesedia na zlých staniciach), na D1d4
stúpla zo 41 na 102 mm (jednotlivé stanice na svorkách a skoky na vedľajšie lano; 95 % staníc do 12,5 mm). Pri
tolerancii 2 cm: 212 a 436 vrcholov. Skrytý
objekt so všetkými stanicami sa už neukladá, dá sa zapnúť v Nastaveniach.

## Vedenie V2 – všetky vodiče naraz a sledovanie s dlhšou pamäťou (23. 12.)

**Nájsť všetky vodiče** (tlačidlo v paneli): v celom mračne sa nájdu všetky vodiče a rozlíšia sa farbou: trolej
(oranžová), nosné lano (modrá), pomocné lano pri podpere (fialová), ostatné vodiče (žltá). Potom sa prezrú:

| Ovládanie | Čo urobí |
|---|---|
| klik na vodič | vyberie ho (biely) |
| **X** / Delete | vynechá ho (sivý), ešte raz = vráti |
| **T** | iný druh (trolej – nosné lano – pomocné lano – vodič) |
| **S** | rozdelí ho v mieste kliku |
| **J** a klik na iný vodič | spojí ich najbližšie konce |
| klik na nenájdený vodič | pridá ho (sleduje sa od kliku) |
| **Backspace** | vráti poslednú zmenu; po uložení odstráni všetky naraz uložené |
| **Enter** | uloží všetky (TROLEJ, NOSNE_LANO, POMOCNE_LANO, VEDENIE + vešiaky, stĺpy, merania troleja a vodičov) |
| **Esc** | zruší výber, potom dvakrát = zahodí všetky |

*Najkratší vodič* (10 m, v paneli) vynechá krátke kusy, *Od výšky nad terénom* (3,5 m, v Nastaveniach) je výška, od ktorej sa hľadá.

**Pri krížení** (výber v paneli):
- **Prejsť samo, opýtať sa pri neistote (nové)** – smer sa určuje z posledných 8 m vodiča (priamka v pôdoryse, parabola vo výške), preto ho
  vodič, ktorý ho križuje alebo ide vedľa, neodtiahne. V zlome pri podpere sa pamäť začne odznova. Opýta sa len tam, kde
  sú dve pokračovania zlomu približne rovnako dobré.
- **Vždy zastaviť a dať na výber (doterajšie)**, **Nikdy nezastavovať (doterajšie)** – sledovanie z 8. 12. bez zmeny. *Krok (max)* a
  *Min. zhoda* platia len preň.

Keď sa doterajšie sledovanie zastaví „pri inom vodiči“, ale žiadna vetva odtiaľ nepokračuje, je to koniec vodiča (okraj
mračna, ukotvenie) a panel to tak aj napíše. Ak sa zastavili oba konce, ponúknu sa postupne oba. Text s pokynmi je pri
vodičoch hneď pod režimom. Backspace po uložení vráti aj merania a stĺpy uloženého vodiča.

Jadro `core/WireNet`:
- `findWires`: terén po 2 m (najnižšia výška s aspoň 0,5 % bodov bunky, nad neskenovaným terénom z najbližšieho okolia),
  body nad ním zriedené na 2 cm, krátke rovné kúsky každých 15 cm (PCA, okolo nich prázdno), sledovanie od
  najzreteľnejšieho; body patria vodiču, ktorý ich prvý prešiel. Koniec, ktorý príde na iný vodič, tam skončí (pomocné
  lano), alebo sa kusy toho istého vodiča spoja. Hrany nosníkov a plechov vypadnú podľa bodov vedľa čiary (6–34 cm).
- `classifyWires`: nosné lano je 0,3–2,5 m nad trolejom a spájajú ich aspoň 2 vešiaky; kus do 25 m visiaci oboma koncami
  na iných vodičoch je pomocné lano.
- `followWire` (klik, krokovanie, oprava, za rohom, pokračovanie vetvou): to isté sledovanie nad bodmi čítanými podľa
  potreby; `WireTpl::memory` ho zapína v `traceWire` / `advanceWire` / `correctWireAt`.

Namerané (D1d4, 330 m trakcie, 94 M bodov, 4 jadrá):

| | doterajšie so zastavením | doterajšie bez zastavenia | nové |
|---|---|---|---|
| konce, kde sa pýta alebo zastaví pri inom vodiči | 122 zo 160 | 0 | 4 zo 160 |
| stredná časť vodiča na 1 klik | 26 % | 98 % | 99 % |
| odchýlka bodov od línie (medián) | 10,6 mm | 10,6 mm | 10,6 mm |

Všetky vodiče naraz: 24 vodičov (trolej, nosné aj pomocné laná) za ~12 s + ~22 s vešiaky, žiadny falošný; 95 % z 240
náhodne vybraných miest vodičov leží na nájdenom, chýbajú len priečne laná brán. Elektrické vedenie nad diaľnicou (LMRK):
30 vodičov, 99 % zo 150 miest, stredná dĺžka rovnaká ako pri kliku doterajším sledovaním.

Známe slabiny: v mieste, kde je pomocné lano priviazané, môže stanica či dve ležať na ňom (do 7 cm); priečne laná brán sa
nehľadajú; dve laná toho istého poľa, ktoré sa na stožiari zbiehajú, môžu ostať ako vodič a jeho pokračovanie (**J**).
Hľadanie stĺpov pri ukladaní je najpomalšia časť (~12 s na 325 m vodiča a jadro).

Testy: `tests/v2/run_wirenet.cpp` (2 koľaje s reťazovkou, pomocné lano, kríženie 4 cm nad trolejom, nosník brány, strom,
elektrické vedenie za okraj terénu; klik cez kríženie, krokovanie, oprava). GUI na Linuxe: kroky `net`, `cross:0|1|2`.

## Vedenie V2 – stožiare, tabuľka, menej vrcholov (9. 12.)

- **Stožiare** (`polesNear` / `mastsAlong`): rez 1,5–3,5 m pod vodičom, skupiny bodov a ich prierez (`classifySection`):
  **okrúhly betónový** (kružnica, stred z kružnice aj keď je vidieť len pol stĺpa, ⌀), **mrežový** (dutý obdĺžnik
  0,25–1,6 m; rohy riedkeho mreža sa spoja), **dvojitý okrúhly** (dve kružnice vedľa seba do 1,2 m), inak „iný“
  (oceľový profil…). Brány (`portalAt`) majú druh každej nohy (okrúhly / mrežový…) – brána z dvoch okrúhlych, z
  okrúhleho a mrežového, z dvoch mrežových. Sklon zo stredov prierezov rovnakého druhu.
- **Podpery podľa stožiarov** (`wireShapeMasts`): stožiar, ktorý vodič drží (výložník od stožiara k vodiču, alebo brána
  nad ním) = podpera pri najbližšej stanici; zlomy vodiča bez stožiara do 4 m ostanú. Stožiar susednej koľaje bez
  výložníka k tomuto vodiču sa neráta. Pri uložení (dosah z „Podpery do …“).
- Čítanie stĺpca bodov naraz (`PointSource::queryColumn`), rez pozdĺž celého vodiča naraz, brána z malých gúľ:
  D1d4 106 m: 21 s → 6 s.
- **Tabuľka**: riadky po poradí pozdĺž vodiča (podpera – pole – podpera…, kríženia medzi nimi), stĺpce Miesto |
  Staničenie | Výška nad terénom | Dĺžka poľa | Previs | Stĺp / brána | Pozn., polia kurzívou, súhrn nad ňou; konce
  vodiča bez stožiara = „začiatok / koniec vodiča“. CSV v rovnakom poradí, nový stĺpec staničenie, druh stĺpa v poznámke.
- **Nosné lano** sa oreže na úsek troleja (`clipAlong`, ±1 m) – predtým sa sledovalo celé.
- **Menej vrcholov pri kríženiach**: body vetiev už nie sú pevné; kde parabola nesedí, stanice sa pred zjednodušením
  vyrovnajú (poloha priemer ±2, výška medián ±2). D1d4 s vetvami: 50 → 28 a 37 → 16 vrcholov, p95 1,2 cm.
- Export DXF: vrstvy TROLEJ, NOSNE_LANO, VESIAKY, KRIZENIE (chýbali – troleje sa neexportovali) a každá ďalšia vrstva,
  ktorú export nepozná.

## Vedenie V2 – úpravy (8. 12.): menej vrcholov, lano bokom, šikmé vešiaky, kríženia, portály

- **Uloženie línie** (*Uložiť ako*): Všetky stanice / **Zjednodušiť** (nové: 3D Douglas–Peucker `simplify3`, vrchol
  ostane, kde by línia ušla o viac ako *tolerancia v polohe* (2 cm) alebo *vo výške* (1 cm); ručné vrcholy a konce kusov
  ostanú vždy) / Priamky / Priamky a oblúky. Pri inom ako „Všetky stanice“ sa stanice uložia aj ako skrytý objekt
  (vrstva STANICE, vypnutý – DXF ho neexportuje). Po uložení: „stanice N → vrcholov M“.
- **Uloženie vodiča** (*Uložiť*): skutočný tvar s toleranciou 1 cm / bod každých N m / všetky stanice (`wireDrawn`):
  v každom poli parabola vo výške a priamka v pôdoryse tam, kde na stanice sedia do 1 cm, inak stanice samé; podpery
  a najnižší bod poľa ostanú vždy. D1d4: 112 staníc → 17 vrcholov (1 cm) / 25 (každých 5 m). Stanice skryto vedľa.
- **Nosné lano bokom** (`wiresAbove`): vodiče nad vodičom 0,3–2,5 m a do 1,5 m bokom (každých 5 m, zhluky, ktoré sa
  opakujú), sledujú sa najviac 3 a vyberie sa ten s najviac vešiakmi. **L** + klik = nosné lano ručne.
- **Vešiaky** ako skutočné úsečky (`Dropper`): priamka cez body vešiaka (PCA) od výšky troleja po výšku lana; dĺžka
  a sklon od zvislice do názvu, metadát a CSV. D1d4: sklon 2–13°.
- **Kríženie / rozdvojenie**: v každej stanici aj širší rez (±0,6 m); ak je iný vodič do 0,6 m 2 stanice po sebe,
  sledovanie zastane („fork“; po kliku a po voľbe vetvy sa to nekontroluje, kým vodič nie je 4 stanice sám). Ponuka
  (`wireFork`): vetvy 1–12 m pred koncom (±1,5 m bokom, −1 až +1,5 m vo výške – vodič k ukotveniu stúpa), smer a sklon
  každej, uhol v priestore, kríženie (iný vodič bol aj za koncom) / rozdvojenie. **1 / 2 / 3** = vetvou (zelená / modrá /
  fialová), **4** = obe (vetva 2 ako *Odbočka*), **5** = stredom, kým sú do 0,6 m, potom vetvou 1 (`takeWireBranch`). Miesto: vrstva KRIZENIE (malé X)
  a riadok v CSV s uhlom. D1d4: prekrytie pri x ≈ 4 (vodič stúpa 1,5 m k ukotveniu), kríženie pri miesto b ~4 m pred ním.
  Vypína sa zaškrtávatkom *Zastaviť pri krížení / rozdvojení*.
- **Krokovanie oboma smermi**: v Krokovaní klik do 1 m od konca = ten koniec je aktívny (aj Tab); v texte je, od ktorého.
- **Portál** (`portalAt`): naprieč nad podperou (od 1,2 m nad vodičom, výložníky nižšie sa nerátajú) najvyšší
  z najdlhších súvislých pásov ≥ 5 m, na jeho koncoch nohy po terén → U polyčiara noha–priečnik–noha (STLPY), rozpätie,
  výška. D1d4: portál cez 4 koľaje 23,75 m, priečnik 9,7 m nad terénom.
- **Sklon stĺpa**: priamka cez stredy rezov stĺpa každých 0,5 m (len ak sedia do 2 cm a je ich ≥ 6) – odchýlka vrchu
  od päty v metroch (CSV, názov pri ≥ 2 cm). Priehradové stožiare sú orientačné.
- **Podpera ručne**: Úpravy, vyber vrchol, **P** = podpera tu / zrušiť (`wireShapeWith`).
- **Tabuľka** v paneli: podpery, polia, kríženia posledného uloženého vodiča; klik = priblíži pohľad.
- CSV má navyše stĺpce: stĺp sklon; dĺžka vešiaka; sklon vešiaka °; poznámka (portál, uhol kríženia).
- Testy `run_wire_v2`: lano 0,9 m bokom + šikmé vešiaky (sklon do 3°), rozdvojenie 6° a kríženie 5° (zastaví, 2 vetvy,
  rozlíšené, uhol), vetvou, stredom, portál 10 m, sklon stĺpa 0,2 m, nakreslený vodič do 1 cm s 4× menej vrcholmi.

## Vedenie V2 (5. 12.): trakčné a vzdušné vedenie

Samostatný nástroj **Vedenie V2** (SLAM → Vektorizácia a meranie), sledovanie línií vodiče nehľadá. Jeden klik na vodič:
- **učenie pri kliku** (`learnWire`): body do 0,9 m, PCA priamky cez okolie kliku (5 iterácií, tolerancia 6 → 3,5 cm);
  vodič = tenká čiara (λ1 / (λ2 + λ3) ≥ 25, dĺžka ≥ 0,6 m, sklon < 37°), inak „nie je vodič“ (stĺp, výložník, strom).
  Hrúbka = 2,5 × RMS + 1 cm (2–8 cm), hrúbka rezu pozdĺž vodiča tak, aby v ňom bolo ~14 bodov.
- **sledovanie** (`traceWire`): tá istá slučka ako línia (krok do 1 m, medzery do 20 m, hľadanie dopredu), stanica =
  rez kolmo na vodič, v ňom kompaktné zhluky (mean shift s polomerom hrúbky z predikcie aj z hustých buniek), zhoda =
  zaplnenie × izolácia (body v medzikruží r..4r znižujú – strom, výložník); výška sa môže meniť o 25 cm viac než bok
  (`Params::vSlack` – zlom vo výške v podpere), bližší vodič má prednosť. Krokovanie, oprava, neisté úseky, N / V,
  R (rohový stĺp), Úpravy – rovnaké ako pri línii (`advanceWire`, `correctWireAt`, `wireCornerOptions`, `takeWireCorner`).
- **podpery a polia** (`wireShape`): podpera = zlom smeru v pôdoryse (cik-cak troleja) a / alebo zlom sklonu (vrchol
  medzi prevismi), ±5 m, aspoň 15 m od seba; pole = parabola z(s) cez merané stanice → previs, najnižší bod.
- **nosné lano** (`findWireAbove`): nad vodičom 0,3–2,5 m každých 6 m, zhoda výšky (medián) → sleduje sa ako vodič;
  **vešiaky** (`findDroppers`): body pozdĺž úsečky trolej → lano (aj šikmej), ≥ 50 % zaplnené, aspoň 2 m od seba.
- **stĺpy** (`polesNear`): rez 1,5–3,5 m pod vodičom do dosahu (12 m), zhluky ≤ 2 m, stĺpec od terénu (≥ 4 m, ≥ 60 %
  zaplnený, vrch takmer po vodič); k podpere stĺp, ktorý stojí naprieč (do 3 m pozdĺž vodiča); ten istý len raz.
- **výška nad terénom** (`heightAboveGround`): najnižší bod v stĺpci ±25 cm pod vodičom (cez výložníky až po terén).
- Výstup: TROLEJ (ak sa našlo nosné lano) / VEDENIE, NOSNE_LANO, VESIAKY, STLPY (zvislá čiara päta → vrch); merania
  podpier a polí do CSV (bodkočiarka, desatinná čiarka, BOM).
- Overené na D1d4 (železničná reťazovka, 47 M bodov): trolej 180–190 m cez 7 podpier, výška 5,5–5,9 m, nosné lano,
  vešiaky ~7 m. Test `tests/v2/run_wire_v2.cpp`: reťazovka s cik-cakom ±0,25 m, strom 8 m, druhá koľaj 4,5 m – trolej do
  7 mm celých 150 m, podpery každých 30 m, lano do 5 mm, 23 vešiakov, stĺp, výška 5,61 (5,60); elektrické vedenie 80 m
  polia s previsom 2,2 m a rohovým stĺpom 12° (R) – previs 2,20–2,21 m.

## Etapa D (5. 12.): viac bodov v reze, profil do knižnice, profil s novým ovládaním

- **Viac bodov v reze** (Seed v dvoch rezoch): vľavo sa dá kliknúť ľubovoľný počet bodov (pravý klik = odobrať).
  Pri 2 a viac bodoch sa z rezu urobí profil: obrys rezu cez body (najkratšia cesta po obsadených bunkách 1 cm,
  hustejšie lacnejšie; poradie bodov podľa obrysu) + 15 cm za krajnými bodmi, zjednodušený na 1 cm; body sú sledované
  vrcholy. Rovný rez (odchýlka < 2 cm) sa odmietne – značenie po jednom bode. Vpravo sa profil nájde sám (±30 cm),
  klik ho posunie (najbližší bod na klik). Sleduje sa ako objekt (`traceProfile`, umiestnenie ±3 cm, bez otočenia),
  výsledok = línia za každý bod, vrstva LINIE.
- **Uložiť profil do knižnice…** (tlačidlo pri profile): do spoločnej knižnice s Editorom profilov (aj V1); nabudúce
  Sledovať = **Celý prvok** (predtým *Profil z knižnice*) a 2 hrubé kliky. V Editore sa dá doplniť premenlivá skupina (vjazd).
  (Predlohy „Uložený profil“ z V1 majú iný formát – vo V2 nie sú.)
- **Profil s novým ovládaním**: Krokovanie (↑ ↓ Tab), Manuál (klik = stanica profilu v mieste kliku, bez sledovania),
  oprava klikom (klik na hociktorý vrchol objektu), neisté úseky (N / V), za rohom (R, 1–3), Úpravy (výber kliknutím na
  hociktorý vrchol rezu, presun posunie celý prierez, Delete / S / X). Jadro: spoločný `Side` (spôsob merania stanice)
  pre líniu aj profil – `advanceProfile`, `correctProfileAt`, `profileCornerOptions`, `takeProfileCorner`,
  `addProfileStation`, `rebuildProfile`.
- Test `tests/v2/run_profsec_v2.cpp` (päta + vrch obrubníka s výpadkom a rohom): päta aj vrch do 7 mm, výpadok neistý,
  roh 89,8°, za rohom do 6 mm, krokovanie 3 + 3, stanica ručne, oprava zle posunutého úseku do 7 mm, rovné body odmietnuté.
  GUI: body z rezu → 11,08 m, roh, N / V; profil z knižnice s krokovaním; presun vrcholu o 5 cm + rozdelenie.

## Etapa C (5. 12.): neisté úseky, úpravy línie, za rohom

- **Neisté úseky** – v náhľade červené: stanice so slabou zhodou (< min. zhoda + 0,08), nejednoznačnou (výrazné maximum
  < 0,25), s orezaným posunom do strany, stanice, ktoré vyhladenie nevedelo zaradiť (> 2,5 cm od susedov), a premostené
  medzery. Osamelá stanica sa počíta len ak je naozaj slabá (zhoda < min + 0,04 alebo max. < 0,2); prvá a posledná nie.
  **N** = ďalší neistý úsek (vyberie jeho prvý vrchol a priblíži pohľad), **V** = úsek je v poriadku (zmizne).
  Počet neoverených sa uloží do metadát výsledku `SN_uncertain`. (Na reálnom riedkom výreze Záhorskej ~1 úsek na líniu.)
- **Úpravy (U)**: klik na vrchol = výber (fialový), ďalší klik = presun tam (susedia toho istého kusu do 30 cm sa
  posunú plynulo, ručné vrcholy nie; presunuté vrcholy sú ručné – žlté, vyhladenie ich nehýbe). **← →** = susedný
  vrchol, **Delete** = zmaž vrchol, **S** = rozdeľ líniu vo vrchole (dva kusy → dve polyčiary), **X** = zmaž celý kus,
  **Esc** = zruš výber. ← → / Delete / S / X fungujú v každom režime, ak je vybraný vrchol.
- **Za rohom (R)**: na aktívnom konci sa šablóna hľadá v smeroch ±20–150° (po 5°, z bodov až 45 cm za koncom, dve
  stanice 35 a 75 cm, prísnejšia podpora 50 %, nie na starej línii); ponúknu sa max. 3 smery (šípky zelená / modrá /
  fialová), **1–3** = pokračuj. Vloží sa roh (priesečník starej a novej línie) ako ručný vrchol a sleduje sa ďalej
  (v Krokovaní len N staníc). Test: obrubník 90° – roh do 4 mm, za rohom do 3 mm.

## Etapa B (5. 12.): seed v rezoch, režimy, krokovanie, oprava klikom

- **Seed v dvoch rezoch** (zaškrtávatko v Parametroch): po 2. kliku sa otvoria priečne rezy pri oboch klikoch
  vedľa seba (farba podľa výšky / intenzity / RGB, prichytenie na roh – päta, hrana); v každom klikneš presne
  sledovaný bod a línia sa naučí z týchto dvoch bodov (bez hľadania ukotvenia).
- **Režim** (tlačidlá v paneli alebo klávesy **A** / **K** / **M**):
  - *Auto* – ako doteraz; **↑** sleduje ďalej od aktívneho konca;
  - *Krokovanie* – po seede len kliknutý úsek, **↑** = ďalších N staníc (*Krokovanie po*, predvolene 3),
    **↓** = vráť posledný vrchol, **Tab** = druhý koniec;
  - *Manuál* – klik len vloží vrchol (nič sa nesleduje), vloží sa k bližšiemu koncu; prepnutím na Auto /
    Krokovanie a **↑** sa pokračuje (šablóna sa naučí z posledných ručných vrcholov). Ručné vrcholy sa
    nevyhladzujú (v náhľade žlté).
  - Aktívny koniec je v náhľade biely.
- **Oprava klikom** (Auto aj Krokovanie): klik do 60 cm od línie (nie pri konci) = línia sa v mieste kliku nájde
  znova a sleduje sa smerom od seedu, kým sa nenapojí na pôvodnú (3 stanice do 2 cm); zvyšok ostane.
  Klik mimo línie sa odmietne. Backspace vráti opravu.

## Etapa A (5. 12.): značenie zvlášť, výška obrubníka, vyrovnanie

- **Dva nástroje** v jednom DLL: *Sledovanie línií V2* (hrany, rozhrania, nakreslené profily) a *Vodorovné značenie V2*.
  *Automaticky* v nástroji línií volí len **hranu** (schod ≥ 3 cm alebo stena) alebo **rozhranie** (asfalt / tráva) –
  značenie už nemôže „vyhrať“ nad okrajom trávnika (test: tráva pri asfalte so značením 45 cm vedľa → rozhranie, do 1,3 cm).
- **Vodorovné značenie V2**: len intenzita a farba, čiarky ako samostatné kusy (predvolene), medzery do 15 m, krok 1 m;
  výsledok vo vrstve ZNACENIE (os / obrys / oboje) a typ čiary: *plná* alebo *prerušovaná d / m* + šírka
  (metadáta `SN_markingType`, `SN_markingDash`, `SN_markingGap`, `SN_markingWidth`).
- **Výška obrubníka** pri hrane (ako vo V1): rozsah a typická výška, znížené úseky ≥ 1 m (vjazdy) so staničením;
  v názve výsledku aj v metadátach (`SN_stepHeight`, `SN_stepHeightMin/Max`, `SN_lowered`).
- **Vyrovnanie** uloženej línie: *Žiadne* / *Priamky* (vrcholy len na zlomoch) / *Priamky a oblúky* (predvolené;
  oblúky idú do DXF ako bulge, CloudCompare ich ukáže zhustené), *Tolerancia vyrovnania* 2 cm.

## Riedke mračno a kliky vedľa línie (4. 12.)

Na reálnych dátach (Záhorská, OmniSLAM) je hustota do 4 m od trajektórie 0,5–0,7 cm, ďalej ale len 2–3,5 cm –
tam pôvodná verzia V2 často hlásila „línia sa nenašla“ (na 50 kliknutiach pri hranách 21×). Opravy:
- jemnosť rezu sa nastaví podľa hustoty pri kliknutiach (bin 1–3 cm), rez riedkeho mračna sa pozdĺž línie zhrubne
  (až ±15 cm), prázdne biny sa doplnia od susedov, tvar sa jemne vyhladí; rez, ktorý by takto „visel“ cez koniec
  (body len na jednej strane), sa nepočíta – konce ostávajú presné;
- poloha línie nájdená pri učení (päta, stred čiary) sa použije aj pri kontrole medzi klikmi – klik na vrch obrubníka,
  na cestu pred ním alebo vedľa čiary (do 12 cm) funguje;
- **Vyhladiť** (predvolene zapnuté): stanice sa vyrovnajú parabolou cez susedov (do ±1 m) – rozptyl ďaleko od trajektórie;
- vlastnosť sa počíta len pri podobnom kontraste ako pri učení (1 cm žľab v ceste nie je 1 m múr) a stanica musí mať
  podporu vlastností, ktoré líniu pri kliknutiach určovali (aspoň 30 %, pri skoku cez medzeru 50 %) – línia už neodíde
  za rohom po samotnej farbe;
- *Automaticky* rozpozná hranu aj podľa zvislej steny (múr, ktorého vrch je nad oknom rezu).

Overené: syntetika s rozostupom 1,2 / 2,5 / 4 cm a kliky na pätu, na vrch 4 a 10 cm, na cestu 5 cm, vedľa čiary 5 cm
(`tests/v2/run_seed_v2.cpp`) – všetky sa nájdu, presnosť 0,4 / 3 / 5 cm; reálny oporný múr (~1 m) v Záhorskej –
kliky na hranu, pätu aj vrch idú po múre a zastavia na rohu, nič neodbieha do cesty.

## Postup

1. Vyber mračno, *SLAM → Vektorizácia a meranie → Sledovanie línií V2*.
2. **Sledovať**: *Automaticky* (schod povrchu = hrana, inak kontrast = značenie), *Hrana povrchov*,
   *Vodorovné značenie*, *Rozhranie*, alebo *Celý prvok* (vyber hotový prvok – koľajnica, zvodidlo, jersey,
   obrubník – alebo vlastný profil; *Editor…* – spoločná knižnica s pôvodnou vektorizáciou).
3. Klikni **2 body na línii** (smer sledovania = od 1. k 2., 20 cm až pár metrov). Línia sa sleduje oboma smermi.
   Náhľad: oranžová línia, body staníc zafarbené podľa vlastnosti, ktorá tam viedla
   (oranžová tvar, zelená sklon, fialová intenzita, modrá farba, sivá preskočená medzera).
4. Klik **za koncom** = pokračovať (len ak tam línia sedí). **Backspace** vráti posledné pokračovanie,
   **Enter** uloží, **Esc** zahodí. Backspace bez rozpracovanej línie odstráni poslednú uloženú.

V paneli sa po sledovaní ukáže dĺžka, počet kusov, podiel vlastností a prečo sa ktorý koniec zastavil
(*koniec línie*, *koniec mračna*, *max. dĺžka*).

## Parametre (v metroch)

| Parameter | Predvolené | Význam |
|---|---|---|
| Krok (max) | 0,50 m | najdlhší krok na čistej rovnej línii |
| Presnosť konca | 0,02 m | najkratší krok – presnosť nájdenia konca |
| Šírka okolia ± | 0,30 m | polovičná šírka porovnávaného rezu naprieč líniou |
| Posun do strany | 0,06 m | o koľko sa línia môže posunúť do strany na krok (po dlhom kroku / medzere viac) |
| Preklenúť medzery do | 3,0 m | prekážky / medzery, ktoré sa preskočia |
| Min. zhoda | 0,55 | vyššia = opatrnejšie, skôr zastaví |
| Max. zalomenie | 30° | ostrejší uhol = roh / iný prvok, línia končí |
| Tolerancia profilu | 0,015 m | body bližšie k profilu naň sedia |
| Vyrovnanie | priamky a oblúky | žiadne / priamky / priamky a oblúky |
| Tolerancia vyrovnania | 0,02 m | max. odchýlka stanice od vyrovnanej priamky / oblúka |
| Oba smery | áno | sledovať aj pred prvý klik |
| Vyhladiť | áno | vyrovnanie staníc cez susedov (šum riedkeho mračna) |
| Medzery = samostatné kusy | nie | prerušovaná čiara: každá čiarka zvlášť (inak sa medzera premostí) |
| Vlastnosti mračna | všetky | ktoré vlastnosti sa môžu použiť; pole intenzity |

## Výstup

- **Línia**: skupina „Línia V2 n (dĺžka)“ s polyčiarou na každý kus vo vrstve **LINIE**.
- **Značenie**: os (LINIE), obrys (ZNACENIE, šírka zmeraná pri učení) alebo oboje – podľa voľby *Značenie*.
- **Profil**: skupina „Profil V2 n“ vo vrstve **PROFILY**: polyčiara pre každý vrchol (alebo len označené) a voliteľne
  plocha (mesh) natiahnutá po profile.

## Overenie

Jadro je testované na umelých scénach (`tests/v2/run_v2.cpp`, `tests/v2/run_profile_v2.cpp`, súčasť
`tests/run_all.sh`), s porovnaním s pôvodným sledovaním pri rovnakom kroku:

| Scéna | Pôvodné | V2 |
|---|---|---|
| Plná čiara 2,00 – 17,37 m, krok 1 m | 2,00 – 17,00 (koniec o 37 cm skôr) | 1,99 – 17,38 |
| Prerušovaná 3/6 m, ošúchaná, šev intenzity v 30 m | len prvá čiarka | 7 z 7 čiarok, konce ±2 cm |
| Značenie len vo farbe (intenzita rovnaká), zakrivené | – | celé, do 1,3 cm, farba 100 % |
| Obrubník, vjazd 12–17 m (3 cm), auto 22–25,5 m | stop pri vjazde (12,3 m) | celý −1 – 36 m, päta do 1,3 cm |
| Obrubník v oblúku R 6 m | – | do 0,7 cm |
| Obrubník, intenzita sa v 10 m otočí | – | celý, váha prejde na tvar a sklon |
| Profil obrubníka, krok 1 m, koniec 17,30 m, zakryté 5–6,5 m | 0 – 4,6 m | −0,5 – 17,32 m, všetky vrcholy |
| Klik bokom od línie / na ďalšiu čiarku | – | odmietnutý / ďalšia čiarka 17,99 – 21,02 (18 – 21) |

Každá scéna beží s 16 rôznymi šumami. V reálnom CloudCompare (Linux) overené: plná čiara, obrubník s vjazdom a autom
(automaticky rozpoznaná hrana), prerušovaná čiara s pokračovaním klikom aj odmietnutým klikom, profil s plochou.
