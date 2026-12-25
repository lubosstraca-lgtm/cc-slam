# X-ray – shader pre CloudCompare

Röntgenový pohľad na mračná bodov: **shader ako EDL a SSAO**. Zapína sa v *Display → Shaders → X-ray* a platí
naraz pre všetky mračná v okne, kým sa nevypne. Pri zapnutí sa otvorí malé okno nastavení (dá sa zavrieť,
nastavenia sa pamätajú).

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

## Ako to počíta (rovnaký princíp ako EDL)

1. Každý bod pripočíta svoju váhu do 32-bitového desatinného obrazu – nič nič nezakrýva a nič sa „neprepáli“.
2. Jas sa zmeria podľa najhustejších miest na obrazovke (automatická expozícia, 95. percentil).
3. Hustota sa zobrazí logaritmicky a zatieni ako EDL v troch mierkach (plné, ½ a ¼ rozlíšenie, zmiešané
   s váhami A0 / A1 / A2 ako `edl_mix`): pixel stmavne, keď sú susedia hustejší – steny, hrany a schody dostanú
   ostrý obrys.
4. Polylínie (hrany, línie, obrysy) sa kreslia navrch.

Body sa do grafickej karty pošlú raz (rovnomerne zriedené na *max. počet bodov*, ~20 B na bod) a znova len pri
zmene mračna, budgetu alebo farieb. Orezové roviny mračien (clipping) platia aj v X-ray, rovnako body skryté orezom útvarom.

## Nastavenia

- **Farba:** biela, RGB, podľa výšky, **zobrazené skalárne pole** (každé mračno farbami poľa, ktoré má práve
  zobrazené v CC – škála aj orez rozsahu z vlastností poľa) alebo **skalárne pole sivou** (ľubovoľné pole, napr.
  intenzita, od tmavej po svetlú v rozsahu 2–98 %). Tlačidlo ↻ načíta polia znova (aj po zmene škály v CC).
- **Rozsah výšky** (pri farbe podľa výšky): *auto* = 1.–99. percentil výšok zobrazených mračien (ojedinelé body
  hore / dole škálu nestláčajú); bez *auto* sa zadá **od – do** v skutočných výškach (ako ich ukazuje CC, s posunom
  súradníc) – farby sa roztiahnu len na tento rozsah, nižšie a vyššie body majú krajnú farbu. Tlačidlá *1–99 %*,
  *Celé mračno*, *Užší* (polovica okolo stredu); pod riadkom je rozsah mračna. **Škála výšky:** dúha, sivá, terén
  (modrá – zelená – žltá – hnedá – biela).
- **Váha bodu:** hustota, alebo *plochy videné zboku* podľa normál (v pôdoryse ostanú steny), s ostrosťou výberu.
- **Pozadie:** čierne, biele (ako výkres), scéna CloudCompare.
- **Jas** a automatický jas, **kompresia jasu**, **sila a polomer tieňovania**, váhy mierok A0 / A1 / A2,
  veľkosť bodu, max. počet bodov v grafike, **polylínie a objekty navrch** (aj valce, kužele a kvádre z vektorizácie –
  priesvitné plochy s obrysom; siete nad 200 tis. trojuholníkov sa vynechajú).

## Export obrazu s world súborom

Tlačidlo **Export obrazu s world súborom…** v okne nastavení X-ray uloží pohľad zhora v zvolenom rozlíšení
(napr. 0,01 m/px) s world súborom v globálnych súradniciach mračna (napr. S-JTSK) – podklad na kreslenie
polohopisu v MicroStation, OpenSite alebo v GIS.

- **Oblasť:** aktuálny pohľad, obálka vybraných objektov (napr. obdĺžnik / polylínia nakreslená v CloudCompare),
  alebo všetky zobrazené mračná.
- **Formát:**
  - **GeoTIFF** (.tif + .tfw) – ľubovoľná veľkosť: dlaždicový TIFF (512 px), nad ~4 GB automaticky BigTIFF,
    voliteľne bezstratová kompresia Deflate. Georeferencia je aj priamo v súbore (GeoTIFF pixel scale / tiepoint).
  - **PNG / JPEG** – jeden obraz do 100 Mpx.
  - **PNG dlaždice** – bloky ~4096 px, každý s vlastným .pgw.
- Kreslí sa po blokoch (~4096 px s presahom 64 px kvôli tieňovaniu na okrajoch). **Jas je zamknutý** pre
  všetky bloky (medián automatickej expozície z niekoľkých skúšobných blokov), takže dlaždice na seba nadväzujú.
- Pohľad sa počas exportu prepne zhora a potom sa vráti. Perspektíva musí byť vypnutá.
- Pri jemnom rozlíšení vo veľkej oblasti zvýš „Bodov na GPU“ (inak budú pixely riedke).
- Dialóg ukáže veľkosť výsledku vopred; export sa dá prerušiť.
