# Zvýrazňovač – plugin pre CloudCompare

Hrubo prejdeš štetcom po mračne, ako fixkou po papieri. Plugin sám spozná, či je pod ním obrubník, roh, hrana,
vodič, rúra alebo čiara na ceste, a nakreslí ju presne z bodov mračna. Je to samostatný DLL
`QSLAMBRUSH_PLUGIN.dll`, spúšťa sa v *SLAM → Vektorizácia a meranie → Zvýrazňovač* na označenom mračne.

Mračno nemusí mať normály. Čiary na ceste potrebujú intenzitu (alebo farby).

## Ako sa kreslí

1. Označ mračno a spusti **Zvýrazňovač**.
2. Prejdi **ľavým tlačidlom** po čiare. Stačí zhruba, čiara len musí byť pod štetcom.
3. Nájdená čiara sa ukáže aj s popisom, napr. *Obrubník, v. 4,3 cm, 4,32 m*. Rovno ďalší ťah (alebo Enter) ju uloží.

| Čo | Ako |
|---|---|
| Uložiť | ďalší ťah, **Enter** alebo *Ukončiť* |
| Nesedí, má to byť iná čiara | **Tab** alebo **1 – 5** (zoznam v okne) |
| Uložiť viac nájdených naraz | **+** pri čiare v zozname (alebo Ctrl + klik); myš nad riadkom ukáže čiaru bielou v pohľade |
| Zahodiť | **Esc** (keď nie je čo zahodiť, ukončí nástroj) |
| Späť | **Backspace**: zahodí nájdenú čiaru, inak odstráni naposledy uloženú (čiary uložené spolu naraz) |
| Šírka štetca | **+** a **−** |
| Otáčať | **Ctrl + ľavé tlačidlo**; posun pravým a priblíženie kolieskom ako vždy |
| Voľne otáčať dlhšie | **medzerník** = pauza |

**Dlhá čiara** sa kreslí po kusoch: ťah, posunúť pohľad, ťah od konca. Nadväzujúci ťah tej istej čiary predĺži
predošlú čiaru, aj za rohom, takže zostane jedna.

**Keď nič nespozná, nenakreslí nič** a povie to. Pomôže priblížiť pohľad, užší štetec, alebo vybrať druh čiary
v *Hľadať*.

## Čo spozná

| Druh | Čo sa uloží | Vrstva |
|---|---|---|
| Obrubník (od 2 cm, aj zaoblený) | spodná a horná hrana, alebo len jedna z nich (*Obrubník* v okne) | LINIE |
| Vnútorná hrana, horná hrana | roh dvoch plôch, päta steny, okraj dosky | HRANY |
| Rozhranie povrchov | napr. asfalt a dlažba (tvar alebo intenzita) | LINIE |
| Čiara na ceste | os čiary, prerušovaná po čiarkach | ZNACENIE |
| Vodič | os vodiča aj s previsom | VEDENIE |
| Rúra, stĺp | os a priemer | POTRUBIA |

Všetko ide do skupiny „SLAM – mračno“, takže čiary vidí panel vrstiev aj *Export do DXF*.

## Nastavenia…

- **Odchýlka čiary do** (1 cm): o koľko sa smie čiara líšiť od nameranej. Väčšia hodnota = menej vrcholov.
- **Preklenúť zakryté do** (3 m): napr. auto pri obrubníku. Dlhšie zakryté miesto čiaru rozdelí.
- **Najnižší obrubník** (2 cm): nižší schodík sa za obrubník nepovažuje.
- **Prerušovaná čiara: každá čiarka zvlášť**; vypnuté = jedna čiara aj cez medzery.
- **Nadväzujúci ťah predĺži predošlú čiaru**.

## Orezy

Ťah chytá len to, čo je v pohľade vidno, takže *Orez výšky* a *Orez útvarom* pomáhajú dostať sa k čiare zakrytej
niečím iným. Pri rozpoznaní sa najprv použijú aj skryté body, aby sa okraj orezu nebral ako hrana; ak sa tak nič
nenájde, skúsi sa to ešte raz len z viditeľných bodov (napr. orezaný krík pred obrubníkom).
Za vodičom nemusí byť voľno, musí byť len pod štetcom. Keď je tam vodičov viac (napr. trolej pod nosným lanom),
ponúkne ich všetky.

## Ako presné to je

V skúške na umelej ulici so známymi rozmermi, 4000 bodov/m² a so šumom: obrubník do 1 mm, rohy a rúry
do 0,5 mm, čiary na ceste asi 4 mm, vodič asi 11 mm. Pri riedkom mračne (900 bodov/m²) môže byť spodná alebo horná
hrana obrubníka vedľa až o 3 cm.

Vodiče: náhodné ťahy (rôzna vzdialenosť, smer pohľadu, aj s pozadím) po vodičoch v D1d4 a LMRK, 330 ťahov: správny
vodič je hneď prvý v 96 % a v ďalších 3 % ho treba vybrať zo zoznamu.

Na skutočných mračnách zatiaľ **nespozná**: obrubník, hneď za ktorým rastú kríky alebo tráva; vrch múru s oplechovaním;
koľajnice; strmé kotviace lano; stupňovitý stĺp; veľmi vyblednutú krajnicu.

## Pre vývojára

- `qSlamBrush/core/BrushCore` – rozpoznanie bez Qt a CloudCompare: kandidáti z rezov kolmo na ťah, spojenie po
  ťahu, presné premeranie nástrojmi z `qSlamTraceV2/core` a `qSlamVector/core`.
- `tests/brush/run_brush.cpp` – umelá ulica (beží v `tests/run_all.sh`); `brush_file` – ťahy na skutočnom mračne vyexportovanom do binárnych polí.
