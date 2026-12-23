# Ghosty – plugin pre CloudCompare

Odstraňuje odrazy (ghosting) zo SLAM mračien: zrkadlá, vodnú hladinu, lesklé plochy.
Zrkadlový odraz vzniká tak, že lúč sa na zrkadle odrazí, ale skener ho zapíše, akoby išiel rovno –
bod sa objaví **za** zrkadlom. Plugin pre každý bod zistí polohu skenera v čase merania (trajektória +
GPS čas) a ak úsečka skener → bod prešla obrysom zrkadla, bod je ghost.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

## Použitie

1. Otvor mračno (LAS/LAZ s poľom GPS času, v CC `Gps Time`) a trajektóriu z toho istého spracovania
   (napr. `*_traj.las`).
2. Vyber mračno a spusti nástroj. V okne vpravo hore vyber, od čoho odraz je (**Zrkadlo**, **Voda, podlaha**,
   **Pod terénom**), skontroluj trajektóriu a pri zrkadle spôsob, ako označíš jeho rovinu:
   - **Čiarou v pôdoryse** (predvolené): klikni *Pohľad zhora* a dvoma klikmi nakresli čiaru pozdĺž steny
     so zrkadlom (stačí približne, aj cez celú stenu). Body sa nepickujú, takže je to okamžité aj pri
     mračne s 10 GB. S voľbou **Prichytiť na stenu** (*Nastavenia…*, predvolene zapnutá) sa rovina z bodov v páse ±30 cm okolo čiary
     natočí (±8°) a posunie na líce steny najbližšie k čiare.
   - **2 body na stene**: zvislá rovina cez dva kliknuté body (prichytenie funguje tiež).
   - **3 body**: šikmé sklo, strešné okno.
   - **Neviem kde je, kliknem ghosty** – keď nevieš, kde zrkadlo je: klikni 1–5 bodov, o ktorých vieš, že sú odraz
     (najlepšie zjavné, napr. za stenou). Pri každom sa ukáže **lúč** od polohy skenera k bodu (žltý,
     skener tyrkysovo). **Nájsť rovinu zrkadla** odhadne rovinu (vyznačí ju tyrkysovým obdĺžnikom) a otvorí
     jej mapu prechodov; v mape krížiky ukazujú, kde lúče kliknutých bodov rovinu pretínajú.
     Odhad hľadá prvý reálny povrch, ktorým lúče k ghostom prechádzajú (stenu, čelo skrine, hladinu),
     zvislý alebo vodorovný. Pri neistom odhade sa plugin opýta, či pokračovať – vtedy pridaj ďalšie ghosty.
   Pri **Voda, podlaha** stačí jeden klik na bod na úrovni hladiny.
3. Otvorí sa **mapa prechodov lúčov** – pohľad na rovinu, v ktorom svieti každé miesto, kadiaľ lúče
   skenera prešli rovinou k bodom za ňou:
   - oranžová = lúče z jednej strany, modrá = z druhej, sivá = body v rovine (stena, rám),
   - **zrkadlo svieti len jednou farbou** (z druhej strany je stena).
4. Označ **jeden alebo viac obrysov** (každý = jedno zrkadlo s vlastným číslom):
   - **Navrhnúť všetky zrkadlá** – nájde svetlé oblasti a odlíši zrkadlá od skutočných otvorov
     (dvere, okná – ukážu sa sivo čiarkovane ako „otvor“); návrhy sa pridajú do zoznamu,
   - **1 · Automaticky** – klik do svetlej oblasti začne obrys, **ďalšie kliky ho rozširujú**;
     **Nový obrys (N)** začne ďalší. Klik do existujúceho obrysu ho vyberie. Bunky, kam svietia lúče
     z oboch strán (dvere, okno vedľa zrkadla), sa do obrysu nepridajú.
   - **2 · Obdĺžnik** – ťahaj myšou,
   - **3 · Polygón** – klikaj vrcholy, dvojklik / Enter uzavrie, pravé tlačidlo / Backspace zmaže posledný.

   Vybraný obrys (v zozname alebo klikom) má **biele úchyty**: pri obdĺžniku sa ťahajú rohy a hrany, pri
   polygóne vrcholy. Dá sa aj odstrániť (Backspace) alebo mu nastaviť stranu lúčov.
   Koliesko = zoom, pravé (stredné) tlačidlo = posun.
5. **Náhľad v 3D** zafarbí ghosty v 3D okne načerveno – okno sa dá počas toho otáčať; nič sa nezapíše.
6. **Odfiltrovať** (Enter): body dostanú v poli `Ghost` číslo zrkadla (1, 2, …), čisté body majú 0.
   Obrysy sa uložia ako polyline do skupiny *Ghosty – názov mračna* (s rovinou a parametrami v metadátach).
7. Pokračuj ďalším rezom. V paneli:
   - **Skryť ghosty (H)** – ghosty sa v 3D okne skryjú, nielen zafarbia (ako pri nástroji Segment).
     Mračno sa tým nemení: pri uložení obsahuje všetky body – na export použi *Rozdeliť* alebo klasifikáciu.
     Pri veľmi veľkom mračne môže byť zobrazenie so skrytými bodmi pomalšie.
   - **Zapísať do klasifikácie** (*Nastavenia…*) – ghosty dostanú triedu (predvolene 7 = low noise, prípadne 18 = high noise)
     v poli `Classification`, ktoré CloudCompare zapíše do LAS. Ak pole neexistuje, vytvorí sa
     (ostatné body = 1, unclassified). Pôvodná trieda sa uloží do poľa `Ghost prev class`, takže sa dá
     vrátiť aj po uložení a znovuotvorení mračna (formát .bin).
   - **Zrkadlá tohto mračna** – zoznam všetkých zrkadiel (aj z predchádzajúcich relácií) s počtom bodov
     a rozmerom. **Zmazať vybrané** (viac naraz cez Ctrl / Shift): body prestanú byť ghostami, vráti sa
     im pôvodná trieda a obrysy sa zmažú. **Ukázať** / dvojklik priblíži zrkadlo v 3D okne.
   - **Pod terénom** (tlačidlo hore v okne) – body hlbšie pod terénom (predvolene 0,15 m) sú odrazy v mokrej vozovke,
     kaluži alebo skle pri zemi; voliteľne len tmavé (intenzita pod 60 % mediánu terénu). Nepotrebuje
     trajektóriu, ale potrebuje pole *HeightAboveGround* z Klasifikácie terénu. V zozname je to jedna
     položka „Odrazy pod terénom“ – dá sa zmazať ako zrkadlo (nápad: Patchwork++, reflected noise removal).
   - **Vrátiť zrkadlo (Ctrl+Z)** zmaže posledné zrkadlo z tejto relácie.
   - **Rozdeliť** vytvorí mračná *čisté* a *ghosty* a pôvodné skryje.
   - **Použiť uložené obrysy…** – obrysy zrkadiel z iného mračna (napr. zriedeného, na ktorom sa pracuje
     rýchlejšie) aplikuje na toto mračno. Použijú sa obrysy vybrané v strome, inak všetky obrysy iných mračien.

### Klávesy

| | 3D okno (nástroj beží) | Mapa prechodov |
|---|---|---|
| Esc | začať rez znova | zrušiť rozkreslený obrys |
| Backspace | späť o jeden klik | posledný vrchol / vybraný obrys |
| H | skryť / ukázať ghosty | – |
| Ctrl+Z | späť posledné zrkadlo | – |
| Enter | – | odfiltrovať |
| 1 / 2 / 3 | – | nástroj (automaticky / obdĺžnik / polygón) |
| N | – | nový obrys |

**Delete sa nepoužíva.** Kým nástroj beží, Delete aj Backspace sú pre CloudCompare zablokované
(v CloudCompare obe mažú vybraný objekt v strome), takže sa mračno omylom nezmaže.

### Parametre

- **Rezerva obrysu** (5 cm) – obrys sa zväčší; trajektória je referenčný bod zariadenia, nie optický stred
  lasera, a v mape sa to sčasti kompenzuje (obrys je tam, kde lúče podľa trajektórie naozaj prešli).
- **Odstup od roviny** (3 cm) – body bližšie k rovine sa nikdy nefiltrujú (rám, stena, sklo).
- **Dočistiť okraje** (5 cm) – pridá ghosty, ktorých lúč prešiel tesne mimo obrysu (do 10 cm) a ležia
  do 5 cm od už nájdených ghostov; pri riedkom mračne polomer zväčši.
- **Lúče vybraného** – z ktorej strany roviny sa filtrujú; automaticky = strana, z ktorej skener videl do zrkadla.
- **Okraj mapy** (1 m, *Nastavenia…*) – ako ďaleko za koncové body rezu mapa siaha.

Body, ktorých čas leží mimo trajektórie (napr. mračno spojené z dvoch skenov), sa nefiltrujú.

## Klikanie

Všetky režimy berú bod z hĺbky práve zobrazeného obrazu (spoločná knižnica `slamkit`, rovnako ako SLAM
vektorizácia) – klik je okamžitý aj pri 10 GB mračne a platí aj cez *orez výšky*. Keď klikáš ghosty,
sa ku kliknutiu nájde najbližší bod mračna cez index úsekov (pri prvom kliku jeden paralelný prechod
mračnom, potom milisekundy) – potrebuje jeho GPS čas na lúč ku skeneru. Dvojklik ostáva CloudCompare
(presun stredu otáčania).

## Ako to funguje

Pre každý bod: poloha skenera interpolovaná z trajektórie v čase bodu → ak skener a bod ležia na
opačných stranách roviny (ďalej ako *odstup*), spočíta sa priesečník úsečky s rovinou → bod je ghost,
ak priesečník leží v obryse (+ rezerva) a lúč prišiel z vybranej strany. Mapa prechodov je histogram
týchto priesečníkov. Výpočet je viacvláknový a nedrží v pamäti nič na bod (polohy skenera sa počítajú
priebežne).

**Rovina z ghost bodov.** Lúč k ghostu prechádza zrkadlom, ktoré visí na prvom reálnom povrchu na
ceste od skenera. Pre zvislé roviny (po 2°, spresnené na 0,2°) a vodorovnú sa skúšajú posuny medzi skenermi
a ghostmi; skóre je, koľko prstenca 30 cm okolo miesta, kde lúče rovinu pretínajú, pokrývajú reálne body
v rovine. Bod sa počíta len vtedy, keď jeho vlastný lúč rovinu nepretína – ghosty za zrkadlom vypĺňajú
priestor za ním (aj vnútro steny) a tak sa vylúčia. Z výrazných kandidátov sa berie ten najbližší ku skeneru
(lúče prechádzajú aj zadným lícom steny). Na test5 7 z 8 výberov ghostov trafilo zrkadlo s presnosťou ±1 cm
a 0–4° – ukázalo sa pritom, že zrkadlo je 24 cm pred lícom steny; reálne body za dverami dali skóre 0,06.

**Zrkadlo alebo otvor?** Body videné cez otvor (dvere, okno) sú reálne – potvrdzujú ich iné merania na
mieste, kde ležia. Body „videné“ cez zrkadlo sú virtuálny obraz geometrie na strane skenera – potvrdí ich
až preklopenie cez rovinu. Pre vzorku bodov za každou svetlou oblasťou sa testujú obe hypotézy; body
potvrdené oboma spôsobmi (napr. podlaha symetrická k rovine) sa nerátajú. Skóre blízko 0 = zrkadlo,
blízko 1 = otvor.

Na výreze test5 (316 tis. bodov, zrkadlo vedľa dverí): čiara nakreslená o 5° a 20 cm vedľa steny sa
prichytila na stenu; *Navrhnúť všetky* našlo zrkadlo 0,80 × 1,28 m (skóre 0,26) a dvere zamietlo
(0,86); 7 702 ghost bodov vrátane 185 dočistených, body za dverami nedotknuté; všetko pod 0,1 s.

## Obmedzenia

- **Sklo / okná**: filter odstráni všetko, čo prešlo obrysom – pri okne by to bol aj reálny exteriér.
  *Navrhnúť všetky* okno spravidla vyhodnotí ako otvor, ak je exteriér naskenovaný (body za oknom potvrdzuje
  vonkajší sken); ak nie je, návrh skontroluj. Ručne nakreslený obrys okna by zmazal aj výhľad.
- Trajektória bez orientácie: páka (lever arm) sa nekoriguje, rieši to rezerva obrysu.

## Vývoj

Jadro (`qGhostFilter/core`) nezávisí od CloudCompare, testuje sa v `tests/run_all.sh`.
`tests/ghosts/run_file.cpp` spustí celý postup na binárnom výpise mračna a trajektórie (dáta nie sú v repozitári).
