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
zmene mračna, budgetu alebo farieb. Orezové roviny mračien (clipping) platia aj v X-ray.

## Nastavenia

- **Farba:** biela, RGB, podľa výšky, **zobrazené skalárne pole** (každé mračno farbami poľa, ktoré má práve
  zobrazené v CC – škála aj orez rozsahu z vlastností poľa) alebo **skalárne pole sivou** (ľubovoľné pole, napr.
  intenzita, od tmavej po svetlú v rozsahu 2–98 %). Tlačidlo ↻ načíta polia znova (aj po zmene škály v CC).
- **Váha bodu:** hustota, alebo *plochy videné zboku* podľa normál (v pôdoryse ostanú steny), s ostrosťou výberu.
- **Pozadie:** čierne, biele (ako výkres), scéna CloudCompare.
- **Jas** a automatický jas, **kompresia jasu**, **sila a polomer tieňovania**, váhy mierok A0 / A1 / A2,
  veľkosť bodu, max. počet bodov v grafike, polylínie navrch.

## Export obrazu s world súborom

Tlačidlo **Export obrazu s world súborom…** v okne nastavení X-ray uloží práve zobrazený výrez ako
PNG / JPEG / TIFF v zvolenom rozlíšení (napr. 0,01 m/px) a k nemu world súbor (.pgw / .jgw / .tfw)
v globálnych súradniciach mračna (napr. S-JTSK). Raster sa v MicroStation, OpenSite alebo v GIS vloží
na správne miesto – podklad na kreslenie polohopisu.

- Pohľad musí byť **zhora a ortografický** (vypnutá perspektíva). Pootočenie okolo zvislej osi
  world súbor zapíše (členy rotácie).
- Obraz je najviac 16 000 px na stranu; dialóg ukáže výslednú veľkosť a pri väčšom výreze
  rozlíšenie zníži.
- Exportuje sa to, čo je v okne: s X-ray hustota s tieňovaním, polylínie navrch podľa nastavenia,
  orez výšky platí.
