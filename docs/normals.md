# SLAM normály – plugin pre CloudCompare

Normály pre SLAM mračná: ostré na hranách a v rohoch, orientované k polohe skenera v čase merania
(trajektória + GPS čas), so zjednotením znamienka medzi susedmi na tej istej rovine.

Plugin je pre Windows 64-bit, v dvoch verziách:
- **CloudCompare 2.14.beta** (build z 21. 11. 2026, Qt 6) → release [plugin-beta](../../releases/tag/plugin-beta)
- **CloudCompare 2.14.alpha** (build z 11. 5. 2025, Qt 5) → release [plugin-latest](../../releases/tag/plugin-latest)

## Inštalácia

1. Stiahni `QSLAMNORMALS_PLUGIN.dll` z release pre svoju verziu CloudCompare.
2. Skopíruj ho do priečinka `plugins` v adresári CloudCompare, alebo bez admin práv do
   `%APPDATA%\CCCorp\CloudCompare\plugins` (CC odtiaľ načítava pluginy tiež; drž len jednu kópiu).
3. Spusti CloudCompare – v menu *Plugins* pribudne **SLAM normály (trajektória)**.

Nič iné sa neinštaluje.

## Použitie

1. Otvor mračno (LAS/LAZ so scalar fieldom GPS času, v CC sa volá `Gps Time`) aj trajektóriu (napr. `*_traj.las`).
2. Vyber mračno (alebo viac dlaždíc – spracujú sa po jednej) a spusti nástroj.
3. V dialógu skontroluj trajektóriu a polia GPS času (vyberú sa automaticky).

Pred výpočtom sa overí časová báza: časy bodov musia ležať v rozsahu trajektórie a vzdialenosti bod–skener
musia byť reálne. Ak nie (iné jednotky času, iný globálny posun trajektórie), plugin to povie a nič nezmení.

Výstup:
- normály v mračne (existujúce sa prepíšu),
- `SN Curvature` – krivosť okolia (λ0/Σλ); vysoké hodnoty = hrany a rohy,
- `SN View Cos` (voliteľne) – |cos| uhla medzi normálou a lúčom skenera.

## Hrana z dvoch rovín

*Plugins → Hrana z dvoch rovín* (mračno musí mať normály, napr. zo SLAM normál):

1. Klikni na bod prvej roviny (napr. podlaha) – rovina sa od bodu rozrastie po bodoch s rovnakou normálou
   (modrá).
2. Klikni na bod druhej roviny (napr. stena) – zelená. Ich priesečník sa pridá ako polyline do skupiny
   *Hrany – názov mračna*, orezaný na úseky, kde majú body obe roviny (dvere hranu rozdelia).
3. *Ponechať prvú rovinu*: podlahu stačí kliknúť raz a potom postupne steny.

Typ hrany:
- **Priamka – priesečník celých rovín**: každá plocha = jedna rovina, hrana = ich priesečník (úsečky).
- **Lomená – sleduje skutočný tvar hrany**: plochy sa rozrastú aj po prehnutej časti, hrana sa zmeria v krokoch
  (*Krok merania*, 25 cm) z lokálnych rovín pri hrane a zjednoduší sa (Douglas–Peucker): vrchol pribudne tam,
  kde sa skutočná hrana odchýli viac ako o *Toleranciu zlomu* (2 cm; 0 = vrchol v každom kroku).

Pri spustení nástroja sa mračno raz rozdelí na rovinné plochy (pri ~1,8 M bodoch ~2 s), potom je každý klik
okamžitý a plocha pod kurzorom sa zvýrazní ešte pred kliknutím. Po zmene uhla / vzdialenosti sa plochy
prepočítajú pri ďalšom kliknutí.

*3D kurzor* sa prichytáva na mračno: šípka ukazuje normálu (zelená = k tebe, červená = od teba, ⊙ / ⊗ pri
pohľade v osi normály), pod ním sú súradnice bodu a typ plochy.

Nastavenia: uhol normál (10°), vzdialenosť od roviny (2 cm), max. dosah rastu od kliknutého bodu, premostenie
medzier (0,3 m), *Späť* odstráni poslednú hranu, Esc začne novú. Prvé spustenie na mračne pripraví pracovné
mračno (voxel 2 cm), ďalšie spustenia ho použijú znova.

Na výreze presovx_1: 22 z 24 susedných dvojíc rovín dalo hranu so smerom do 0,06° a odchýlkou do 3 mm od
referenčného priesečníka, s rozsahom zhodným s referenciou; jeden klik trvá 0,1–1 s.

## Útvar z viacerých rovín

Nástroj *Útvar z viacerých rovín* (výber nástroja hore v paneli): klikni podlahu (prípadne aj strop) a bočné roviny okolo
objektu (napr. 4 steny stĺpa), potom **Enter**. Naraz sa dá spracovať aj viac objektov: bočné roviny sa zoskupia
automaticky podľa toho, ktoré sa dotýkajú, alebo ručne tlačidlom *Ďalší objekt*; podlaha a strop sa k objektu
priradia podľa orientácie normály a výšky. Vybrané roviny sú v zozname (Delete = odobrať označenú). Rohy sú priesečníky susedných bočných rovín s podlahou / stropom:
vznikne uzavretý obrys, so stropom hranol (obrys dole, obrys hore, zvislé hrany). Bočné roviny sa zoradia
automaticky dookola (stĺpy, konvexné miestnosti); pri tvare L zapni *Poradie strán podľa klikania*.
Backspace odoberie poslednú rovinu. S voľbou *Ponechať … podlahu a strop* stačí pri ďalšom stĺpe klikať len
jeho steny. V konzole sú dĺžky strán, uhly v rohoch, obvod, plocha a výška.

Na stĺpe z presovx_1: 0,708 × 0,698 × 0,708 × 0,701 m, uhly 89,6–90,5°.

## Miestnosť jedným klikom

Nástroj *Miestnosť jedným klikom*: klik na podlahu vnútri miestnosti. Plugin vezme zvislé plochy otočené ku
kliknutiu, siahajúce od podlahy až pod strop (skrine a priečky, ktoré nesiahajú po strop, sa vynechajú),
dlhšie ako *Min. dĺžka steny* (stĺpy sa vynechajú), zlúči časti tej istej steny (prechod, dvere s nadpražím)
a z kliknutého bodu do všetkých smerov hľadá najbližšiu stenu. Z nájdených stien poskladá obrys na úrovni
podlahy, so stropom hranol (výška miestnosti).

## Otvory v stene

Nástroj *Otvory v stene*: klik na stenu → dvere a okná ako obdĺžniky v rovine steny (vrstva OTVORY), s
rozmermi a výškou parapetu. Otvor je diera v bodoch steny, cez ktorú skener videl za stenu; tiene nábytku pred
stenou sa vynechajú. Ak za otvorom nič nevidno, otvor sa označí otáznikom.

## Odchýlky od roviny

Prepínač *Odchýlky od roviny*: klik na stenu, podlahu alebo strop → nové mračno bodov plochy so scalar fieldom
*Odchylka [mm]* (modro-bielo-červená, symetrická) a protokol v konzole (*Uložiť protokol…* do TXT):
referenčná rovina (vyrovnaná = rovinnosť, alebo vodorovná / zvislá), priemer, RMS, min / max aj s polohou,
rozpätie, P5 / medián / P95, podiely bodov s odchýlkou do 2 / 5 / 10 / 20 mm a sklon vyrovnanej roviny
(mm/m od vodorovnej, pri stene odklon od zvislice). Plocha sa berie celá aj s prehnutím (sleduje tvar).

## Klasifikácia terénu a terén v nástroji hrán

*Plugins → SLAM normály → Klasifikácia terénu* pridá mračnu dve skalárne polia: **SN Ground** (1 = terén) a **SN HAG** (výška nad terénom). Postup je rovnaký ako v TreeSeg, ale nastavený na budovy a doplnený o normály:

1. Model terénu (bunka 0,25 m) vzniká z druhého najnižšieho bodu bunky. Osamelý šum pod terénom ho nestiahne dole a bunky s menej ako 3 bodmi sa ignorujú. Strmé body (steny, čelá obrubníkov, päty fasád) sa nepočítajú.
2. V okne filtra (6 m) sa preloží kvadratická plocha, takže svah ani zvlnenie terénu nevadia. Bunka, ktorá z nej vyčnieva o viac ako *max. schod* (0,30 m), nie je terén. Tak sa odstránia autá, lavičky aj sokle.
3. Terén sú body do 8 cm nad modelom a do 20 cm pod ním, a len tie, ktoré nie sú strmšie ako 40°.

Terén sa dá vziať aj z iného mračna, napríklad z leteckého lidaru (body triedy 2). Výška sa dorovná na SLAM terén.

V nástroji **Hrany a útvary** (režim **Exteriér**) sa potom kliknutie na bod terénu nevyberie ako rovina, ale ako **terén** (prepínač „Klik na terén = terén“):

- **Hrana: stena + terén** = päta steny. Pozdĺž steny sa v pásiku terénu pred ňou (0,8 m) preloží profil, ktorý sa vytiahne až k stene. Výsledok je lomená čiara v rovine steny, ktorá kopíruje terén. Kde stena k terénu nesiaha (dvere, prejazd), sa čiara preruší.
- **Útvar: steny + terén** (+ voliteľne strecha alebo strop) = obrys budovy položený na teréne. Rohy sú vo výške terénu a obrys dole medzi nimi sleduje terén. Či je terén zvonka alebo zvnútra obrysu, sa určí podľa kliknutia.
- S „Ponechať prvú rovinu“ stačí kliknúť na terén raz a potom postupne na steny.

Ak chceš z podlahy alebo terénu vybrať obyčajnú rovinu, prepínač vypni.

Terén sa dá vziať z ľubovoľného poľa mračna: **SN Ground = 1** (Klasifikácia terénu) alebo **Classification = 2** (LAS klasifikácia, napríklad uložená z TreeSeg alebo z iného softvéru). Pole a hodnotu vyberieš v paneli nástroja.

## Režim Interiér / Exteriér

V hlavičke nástroja sa prepína režim a podľa neho sa ponúknu nástroje:

- **Interiér:** hrana z 2 rovín, útvar, miestnosť jedným klikom, otvory v stene, odchýlky, sledovanie línie, potrubie.
- **Exteriér:** hrana z 2 rovín a útvar (oba aj s terénom), sledovanie línie, potrubie / stĺp, odchýlky. Terén je len tu.

## Sledovanie línie

Klikni 2 body na línii, napríklad na pätu alebo hranu obrubníka, pätu steny alebo hranu schodu. Z okolia týchto bodov sa zoberie priečny profil mračna (obraz rezu cez líniu s bunkou 1 cm, ±25 cm). Línia sa potom sleduje oboma smermi:

- Každých 10 cm sa mračno prereže kolmo na líniu a nájde sa posun, pri ktorom rez najlepšie sedí s naučeným profilom (normalizovaná krížová korelácia, presnosť pod 1 cm). Profil sa pomaly prispôsobuje, takže zvládne postupné zmeny.
- Ostrejšia zmena smeru ako 12° na krok sa nezaobľuje, línia tam skončí.
- Keď zhoda klesne pod *min. zhodu* na dlhšie ako *premostiť do*, línia skončí.

Ďalšie kroky:

- **Klik za koniec:** bod sa prichytí na líniu a zistí sa smer línie v ňom. Úsek medzi koncom a klikom sa dosleduje odzadu. Ak sa smer ostro zmenil, vloží sa roh (priesečník oboch úsekov). Potom sa línia sleduje ďalej.
- **Klik na čiaru:** „odtiaľto znova“. Zvyšok línie sa oreže (časť ďalej od dvoch pôvodných bodov) a ďalší klik určí, kam pokračovať.
- **Enter** uloží polylíniu (vrstva LINIE, zjednodušená s toleranciou 1 cm), **Backspace** vráti posledný krok, **Esc** líniu zahodí.

## Potrubie / valec

Klik na rúru, stĺp alebo zábradlie: z normál okolia sa nájde os, priečny rez sa preloží kružnicou a valec sa sleduje pozdĺž osi. Pri každom kroku sa znovu prepočíta, takže prejde aj kolenami. Končí sa pri konci rúry, pri zmene priemeru o viac ako 20 % (redukcia, odbočka) alebo keď je rúra zakrytá na dlhšom úseku ako *premostiť do*.

Výsledok obsahuje os ako polylíniu (vrstva POTRUBIA) a priemer v názve. Na vizuálnu kontrolu sa pridajú aj valce. Pracovné mračno má 2 cm voxel, takže rúry tenšie ako asi 5 cm sú na hranici možností.

## Spojenie rohov a export DXF

- **Spojiť rohy** (v paneli nástroja): konce susedných hrán sa predĺžia / skrátia do spoločného rohu
  (priesečník ich koncových úsekov, do zadanej vzdialenosti, predvolene 0,5 m) a spoja sa do súvislých
  polylínií – uzavretý obrys miestnosti, alebo lomená čiara prerušená dverami. Výsledok je nový objekt
  *Spojené hrany*, pôvodné hrany sa skryjú (Späť ich vráti).
- **Export DXF…** (v paneli alebo *Plugins → Export hrán do DXF…*): DXF R12 s vrstvami HRANY (červená),
  OBRYS_DOLE (fialová), OBRYS_HORE (modrá), ZVISLE_HRANY (zelená), OTVORY (tyrkysová), v globálnych súradniciach; 3D alebo 2D
  pôdorys (Z = 0, zvislé hrany sa vynechajú). Skryté objekty sa neexportujú.

## Ako to počíta

1. **Pracovné mračno** – jeden bod na voxel (predvolene 1 cm). Normály sa počítajú na ňom a na všetky body
   sa prenesú z toho pracovného bodu, ktorého rovina na bod najlepšie sedí (nie z najbližšieho) – hrana tak
   zostane ostrá aj pri natívnej hustote.
2. **PCA** na k najbližších bodoch (predvolene 50) → normála, krivosť, šum.
3. **Posunuté okolie** pre hranové body (krivosť > 0,005, rozšírené o 10 susedov): bod prevezme normálu
   suseda (zo 100 kandidátov), ktorého okolie je najplochšie a ktorého rovina prechádza bodom.
4. **Orientácia** k polohe skenera interpolovanej z trajektórie v GPS čase bodu.
5. **Konsenzus znamienka** – každý bod porovná znamienko so susedmi na tej istej rovine (vážené istotou
   pohľadu); opraví ojedinelé zle orientované body (zmiešané odrazy na hranách, šikmé pohľady).

## Overenie

Na výreze presovx_1 (7 × 8 m, 12 M bodov, 17 rovín s referenčnými normálami z lokálnych vyrovnaní):

| Variant | medián | 99. perc. | do 1 cm od hrany (medián / >10°) | zlé znamienko |
|---|---|---|---|---|
| pcpipe (PCA + bilateral + majority) | 0,16° | 33,8° | 40,6° / 99 % | 0,03 % |
| pcpipe „full“ (robust IRLS) | 0,68° | 23,7° | 31,8° / 98 % | 0,16 % |
| **tento plugin** | 0,49° | **3,8°** | **2,5° / 10 %** | **0,09 %** |

Referenčná implementácia v Pythone a skripty na meranie sú v `test/reference`, testovací driver jadra
v `test/run_core.cpp` (jadro je čisté C++ bez CloudCompare, výsledky sa zhodujú s referenciou).

## Build

GitHub Actions (`.github/workflows/build-windows.yml`) zostaví DLL oproti CloudCompare `99d4ad28`
(2.14.beta, Qt 6.8.3, MSVC 2022) a zverejní ho ako release `plugin-beta`.

## X-ray pohľad (samostatný plugin `QXRAY_PLUGIN.dll`)

Je to samostatná DLL, nezávislá od pluginu normál. Stačí ju skopírovať do priečinka `plugins` vedľa `QSLAMNORMALS_PLUGIN.dll`.

*Plugins → X-ray view → X-ray pohľad* na vybraných mračnách. Funguje na rovnakom princípe ako EDL, teda najprv kreslí do pomocného obrazu a potom urobí jeden prechod cez obrazovku:

1. Každý bod pripočíta svoju váhu do 32-bitového desatinného obrazu. Nič nič nezakrýva a nič sa „neprepáli“.
2. Jas sa zmeria podľa najhustejších miest na obrazovke (automatická expozícia), takže pri zoome ani otáčaní netreba nič doťahovať.
3. Hustota sa zobrazí logaritmicky a zatieni sa ako pri EDL: pixel stmavne, keď sú susedia hustejší. Steny, hrany a schody tak dostanú ostrý obrys.

Nastavenia:

- **Váha bodu**: všetky body rovnako (hustota), alebo *plochy videné zboku* (potrebuje normály). V pôdoryse tak ostanú steny a podlahy so stropmi zmiznú.
- **Farba**: biela, RGB mračna, alebo *podľa výšky* (priemerná výška bodov v pixeli, takže v pôdoryse sa dajú rozlíšiť podlažia).
- **Pozadie**: čierne, biele (vyzerá ako výkres), alebo cez scénu CloudCompare.
- **Jas**, **automatický jas** (vypnutím sa jas zamkne), **kompresia jasu** (od lineárnej po logaritmickú).
- **Tieňovanie (EDL)** a jeho **polomer**, **veľkosť bodu**, **max. počet bodov** v grafike.

S pohľadom sa dá normálne otáčať, posúvať aj zoomovať. Pôvodné mračná sa počas X-ray skryjú; *Vypnúť* alebo zatvorenie okna ich zase zobrazí.
