# X-ray – shader pre CloudCompare

Röntgenový pohľad na mračná bodov: **shader ako EDL a SSAO**. Zapína sa v *Display → Shaders → X-ray* a platí
naraz pre všetky mračná v okne, kým sa nevypne. Pri zapnutí sa otvorí malé okno nastavení (dá sa zavrieť,
nastavenia sa pamätajú).

Plugin je pre Windows 64-bit:
- **CloudCompare 2.14.beta** (build z 21. 11. 2026, Qt 6) → release [plugin-beta](../../releases/tag/plugin-beta)
- **CloudCompare 2.14.alpha** (build z 11. 5. 2025, Qt 5) → release [plugin-latest](../../releases/tag/plugin-latest)

## Inštalácia

1. Stiahni `QXRAY_PLUGIN.dll` z release pre svoju verziu CloudCompare.
2. Skopíruj ho do priečinka `plugins` v adresári CloudCompare, alebo bez admin práv do
   `%APPDATA%\CCCorp\CloudCompare\plugins` (drž len jednu kópiu).
3. Spusti CloudCompare a zapni *Display → Shaders → X-ray*.

Nič iné sa neinštaluje. Plugin je nezávislý od pluginu SLAM normály
([cc-normals](https://github.com/lubosstraca-lgtm/cc-normals)), ale spolupracuje s ním: polylínie z jeho
nástrojov sa kreslia navrch a jeho *orez výšky (stály)* platí aj v X-ray.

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

## Build

GitHub Actions (`.github/workflows/build-windows.yml`) zostaví DLL oproti CloudCompare `99d4ad28`
(2.14.beta, Qt 6.8.3, MSVC 2022) → release `plugin-beta`, a oproti `cc2fc1a6` (2.14.alpha, Qt 5.15.2) →
release `plugin-latest`. Rozdiely medzi verziami CloudCompare (podpis `ccGlFilter::init`, skalárne polia
v zdieľaných / obyčajných ukazovateľoch) rieši `qXRay/CMakeLists.txt` a kód automaticky.

História súborov siaha do repozitára cc-normals, kde X-ray vznikol (presunuté 29. 11. 2026).
