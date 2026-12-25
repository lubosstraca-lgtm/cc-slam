# Kreslenie podľa vzoru

Klikneš **jeden** objekt a nástroj nájde všetky podobné v celom mračne. Prejdeš zoznam, potvrdíš a objekty sa naraz
zakreslia do vrstvy. Nič sa vopred neučí a netreba žiadny model: vzorom je to, na čo si práve klikol.

Menu *SLAM → Vektorizácia a meranie → Kreslenie podľa vzoru*. Vyber jedno mračno. Okno je v pravom hornom rohu 3D pohľadu
a píše, čo treba urobiť teraz.

## Postup

1. **Klikni na objekt.** Vyznačí sa sám (tyrkysovo), žlto je to, čo by sa zakreslilo, aj s rozmermi.
   - *Stojí v priestore*: stĺpik, lampa, značka, ker. Porovnáva sa tvar a prázdne miesto okolo.
   - *Vzor na ploche*: poklop, vpust, čiara, šípka, dlaždica. Porovnáva sa kresba v intenzite (bez nej vo farbách) a jemný tvar
     povrchu. Podvaly a iné nízke veci na zemi patria sem.
   - Ak vyznačenie nesedí, klikni znova, zmeň **Polomer** (klávesy `+` a `−`) alebo výšky. Vo vyznačení má byť celý objekt a čo
     najmenej okolia.
2. **Nájsť všetky** (`Enter`). Skryté body (orez výšky, orez útvarom) sa nehľadajú, takže orezom sa dá hľadanie obmedziť
   na kus územia.
3. **Prejdi zoznam.** Je zoradený od najpodobnejších, prvý je vzor. Hranica *Brať od podobnosti* sa nastaví sama tam, kde sa
   podobnosť zlomí; **Áno až po vybraný** ju posunie na vybraný riadok.
   - šípky hore a dole = predošlý a ďalší (pohľad sa priblíži, ak je zapnuté *Približovať*),
   - `Enter` = áno, `Delete` = nie, klik na objekt v mračne ho vyberie v zozname,
   - zelené = zakreslí sa, červené = nie, žlté = vybraný, modré = už zakreslené.
4. **Zakresliť.** Zvoľ vrstvu (POKLOPY, STLPIKY, LAMPY… alebo vlastný názov) a čo sa má kresliť:
   - *Bod* v päte (pri vzore na ploche v strede) s výškou,
   - *Obrys*: pri stĺpe jeho prierez, inak celý objekt; kruh alebo obdĺžnik,
   - *Os* od päty po vrch.

   Výsledky sú v strome v skupine *SLAM – názov mračna* a idú do **DXF…** ako z ostatných nástrojov. **CSV…** zapíše súradnice,
   výšku objektu, natočenie a podobnosť. **Vrátiť zakreslenie** odstráni posledné.

Pri ďalšom vzore tej istej veci (napr. nižšia lampa) sa už zakreslené kusy neponúkajú znova.

## Čo je presné a čo nie

- Rozmery obrysu sú zo vzoru, poloha sa meria na každom kuse zvlášť (kruh stĺpa z jeho bodov, stred poklopu alebo čiary z jeho
  okraja). V umelom teste je chyba polohy do 1,5 cm.
- Percento podobnosti nie je pravdepodobnosť. Keď hranica nie je zreteľná, nástroj navrhne len to nad 85 % a zvyšok treba prejsť.
- Dve rôzne veci rovnakého tvaru (stĺpik zvodidla a zvodidlo bez stĺpika) sa môžu pomiešať, preto je kontrola pred zakreslením. Pri veci zrastenej s niečím dlhým (stĺpik v zvodidle) vyznač čo najmenej okolia.

## Na čom je to overené

| Vzor | Mračno | Výsledok |
|---|---|---|
| lampa | trať, 47 mil. bodov | všetkých 11 na vrchu zoznamu, 4 s |
| stĺpik zvodidla | diaľnica, 15 mil. bodov | všetkých 63 nad 85 %, k tomu 6 falošných, 6 až 9 s |
| prerušovaná čiara 6 m | diaľnica | všetkých 7, žiadna falošná, 9 s |
| dopravný gombík | diaľnica | všetkých 6, žiadny falošný, 1 až 3 s |
| podval | trať | prvých 60 prezretých, všetko podvaly |
| poklop | Záhorská | v mračne je len jeden, hľadanie ďalších poklopov je overené len umelým testom |

Skúšané v CloudCompare 2.14.0 na Linuxe, na Windows zatiaľ nie.
