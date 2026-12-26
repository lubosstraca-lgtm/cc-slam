# Kreslenie podľa vzoru

Klikneš **jeden** objekt a nástroj nájde všetky podobné v celom mračne. Prejdeš zoznam, potvrdíš a objekty sa naraz
zakreslia do vrstvy. Nič sa vopred neučí a netreba žiadny model: vzorom je to, na čo si práve klikol.

Menu *SLAM → Vektorizácia a meranie → Kreslenie podľa vzoru*. Vyber jedno mračno. Okno je v pravom hornom rohu 3D pohľadu
a píše, čo treba urobiť teraz.

## Postup

1. **Klikni na objekt.** Vyznačí sa sám (tyrkysovo), žlto je to, čo by sa zakreslilo, aj s rozmermi.
   - *Stojí voľne*: stĺpik, lampa, značka, tabuľa na stĺpikoch, ker. Porovnáva sa tvar a prázdne miesto okolo.
   - *Na zemi*: poklop, vpust, čiara, šípka, dlaždica. Porovnáva sa kresba v intenzite (bez nej vo farbách) a jemný tvar
     povrchu. Podvaly a iné nízke veci na zemi patria sem.
   - *Na stene*: tabuľa, číslo domu, okno, dvere, nika, vetracia mriežka. Stena sa vyrovná do roviny a porovnáva sa kresba a
     tvar na nej. Hľadá sa na všetkých zvislých plochách mračna. Klikaj zo strany, z ktorej sa na stenu pozeráš.

   Druh sa zvolí sám, tlačidlami hore ho zmeníš.
2. **Uprav vyznačenie**, ak nesedí na objekt (má v ňom byť celý objekt a čo najmenej okolia):
   - ťahaj **úchyty** myšou: biely posúva, žlté štvorčeky menia okraje, spodok a vrch, okrúhly žltý otáča. Mimo úchytov sa pohľad
     otáča ako vždy,
   - *Valec / Kváder* (na ploche *Kruh / Obdĺžnik*) mení tvar vyznačenia, pri obdĺžniku sa dá každá strana ťahať zvlášť,
   - presné rozmery, natočenie a výšky nad terénom sa dajú aj napísať, klávesy `+` a `−` menia veľkosť o desatinu,
   - **Ubrať / Pridať** (len pri *Stojí voľne*): štetcom prejdi po bodoch, ktoré k objektu nepatria (zvodidlo, konár, plot) alebo
     ešte patria. `Shift` + koliesko mení štetec, s `Ctrl` sa pohľad otáča. Ubraté miesta sa pri hľadaní neporovnávajú,
   - **Späť** vráti poslednú úpravu, `Esc` vypne štetec.
3. **Nájsť všetky** (`Enter`). Skryté body (orez výšky, orez útvarom) sa nehľadajú, takže orezom sa dá hľadanie obmedziť
   na kus územia.
4. **Prejdi zoznam.** Je zoradený od najpodobnejších, prvý je vzor. Hranica *Brať od podobnosti* sa nastaví sama tam, kde sa
   podobnosť zlomí; **Áno až po vybraný** ju posunie na vybraný riadok.
   - šípky hore a dole = predošlý a ďalší (pohľad sa priblíži, ak je zapnuté *Približovať*),
   - `Enter` = áno, `Delete` = nie, klik na objekt v mračne ho vyberie v zozname,
   - zelené = zakreslí sa, červené = nie, žlté = vybraný, modré = už zakreslené.
5. **Zakresliť.** Zvoľ vrstvu (POKLOPY, STLPIKY, LAMPY… alebo vlastný názov) a čo sa má kresliť:
   - *Bod* v päte (pri vzore na zemi a na stene v strede) s výškou,
   - *Obrys*: pri stĺpe jeho prierez, inak celý objekt; kruh alebo obdĺžnik,
   - *Os* od päty po vrch,
   - *Tabuľa*: zvislý obrys tabule na stĺpiku v jej skutočnej polohe (obdĺžnik, kruh, trojuholník). Tlačidlo je vidieť, len keď
     vzor tabuľu má.

   Pri vzore na stene je obrys zvislý, priamo v rovine steny.

   Výsledky sú v strome v skupine *SLAM – názov mračna* a idú do **DXF…** ako z ostatných nástrojov. **CSV…** zapíše súradnice,
   výšku objektu, natočenie a podobnosť. **Vrátiť zakreslenie** odstráni posledné.

Pri ďalšom vzore tej istej veci (napr. nižšia lampa) sa už zakreslené kusy neponúkajú znova.

## Čo je presné a čo nie

- Rozmery obrysu sú zo vzoru, poloha sa meria na každom kuse zvlášť (kruh stĺpa z jeho bodov, stred poklopu alebo čiary z jeho
  okraja). V umelom teste je chyba polohy do 1,5 cm.
- Percento podobnosti nie je pravdepodobnosť. Keď hranica nie je zreteľná, nástroj navrhne len to nad 85 % a zvyšok treba prejsť.
- Dve rôzne veci rovnakého tvaru (stĺpik zvodidla a zvodidlo bez stĺpika) sa môžu pomiešať, preto je kontrola pred zakreslením. Pri veci zrastenej s niečím dlhým (stĺpik v zvodidle) uber zvodidlo štetcom.
- Na stene sa nájde len to, čo sa od steny líši intenzitou alebo aspoň asi centimetrom hĺbky. Okná toho istého typu s inak zatiahnutou
  žalúziou či s odrazmi v skle majú nižšiu podobnosť, preto pozri aj riadky pod hranicou.
- Pri klike dovnútra otvoru (sklo, tmavá miestnosť) sa stena nemusí trafiť. Klikni radšej na rám alebo na okraj.

## Na čom je to overené

| Vzor | Mračno | Výsledok |
|---|---|---|
| lampa | trať, 47 mil. bodov | všetkých 11 na vrchu zoznamu, 4 s |
| stĺpik zvodidla | diaľnica, 15 mil. bodov | všetkých 63 nad 85 %, k tomu 6 falošných, 6 až 9 s |
| prerušovaná čiara 6 m | diaľnica | všetkých 7, žiadna falošná, 9 s |
| dopravný gombík | diaľnica | všetkých 6, žiadny falošný, 1 až 3 s |
| podval | trať | prvých 60 prezretých, všetko podvaly |
| poklop | Záhorská | v mračne je len jeden, hľadanie ďalších poklopov je overené len umelým testom |
| štrbina v stene 0,24 × 0,08 m | dom, Záhorská, 95 mil. bodov | 15 a viac kusov nad 90 % na všetkých stenách, 7 s |
| nika 0,34 × 0,23 m | dom, Záhorská | nájdená aj druhá za rohom (91 %) |
| okno 0,89 × 2,97 m | dom, Záhorská | ďalšie dva otvory len okolo 63 %, treba ich potvrdiť ručne |
| značka s dvomi tabuľami, vzor zrastený so zvodidlom | umelý test | všetkých 6, holé stĺpiky zostali pod hranicou, rohy tabúľ do 4 mm |

Skutočná dopravná značka v mračnách, na ktorých sa skúšalo, nie je. Úpravy vyznačenia a hľadanie na stenách sú skúšané
v CloudCompare 2.14.0 na Linuxe.
