# SLAM intenzita – plugin pre CloudCompare

Normalizácia intenzity SLAM mračien (OmniSLAM R8 = Hesai XT32 na otočnej hlave) medzi prechodmi skenera.
Intenzita v exporte je surová odrazivosť lidaru: to isté miesto z rôznych prechodov sa líši o 30–40 %, hoci šum
senzora je len ~15 %. Rozdiel je systematický a plugin ho odhadne z prekrytov priamo v mračne.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md). DLL `QSLAMINTENSITY_PLUGIN`.

## Postup

1. Načítaj mračno (alebo všetky diely jedného projektu, napr. `Cechy2_points_1..3.laz`) a trajektóriu
   (`process/output/trajectory.las` – mračno s GPS časom).
2. Vyber mračná a spusti *SLAM → Príprava mračna → Normalizácia intenzity*.
3. V okne vpravo hore (neblokuje CloudCompare, trajektóriu možno načítať aj teraz, okno ju nájde samo):
   - **Trajektória**;
   - **Intenzita z poľa** (predvolene `Intensity`);
   - **Surové dáta** – priečinok projektu (s podpriečinkom `data`, v ňom `lidar1.ls` alebo
     `lidar_parts/lidar1_partNN.ls`). Nepovinné, ale citeľne zlepší výsledok (okraje krytu). Priečinok sa
     zapamätá v mračne (`IntensityNorm.RawFolder`);
   - **Použiť azimut hlavy XT32** – ukáže sa, keď sú surové dáta;
   - **Nastavenia…** (bežne netreba meniť): rovnaké miesto do 2 cm, iný prechod po 30 s, bunka rovín 0,15 m, 1,5 mil. párov,
     max. korekcia bodu 3×, okraj krytu azimut pod 65° / nad 300°.
4. **Spustiť**. Výsledok: nové pole **`Intensity_norm`** (pôvodná intenzita ostane), voliteľne `xt32_azimuth` a
   `housing_edge` (1 = bod na okraji krytu – korekcia je tam najväčšia a najmenej istá). Na porovnanie nastav
   pre `Intensity` aj `Intensity_norm` rovnaký rozsah zobrazenia (napr. 0–60).

Hlásenie v konzole a v okne: šum senzora, rozptyl medzi prechodmi pred a po korekcii (na 25 % párov, ktoré sa
do vyrovnania nepoužili) a podiel odstránenej systematickej časti. Krivky sú v metadátach `IntensityNorm.Curves`.

## Ako to funguje

1. **Roviny**: normála a rovinnosť v bunkách 15 cm (uhol dopadu; do vyrovnania idú len body na rovinách).
2. **Páry**: bod a najbližší bod do 2 cm z iného prechodu (rozdiel GPS času > 30 s) – to isté miesto, ten istý
   materiál. Pre porovnanie aj páry z toho istého prechodu (0,02–0,2 s) = šum senzora.
3. **Vyrovnanie** rozdielov log I v pároch:
   `log I_a − log I_b = f(R_a) − f(R_b) + k(cos_a) − k(cos_b) + e(el_a) − e(el_b) + g(az_a) − g(az_b)`
   – vzdialenosť od trajektórie, uhol dopadu, elevácia lúča a azimut hlavy XT32 (zo surových dát); hladké krivky
   (lineárne po úsekoch + 2. diferencie), robustne (Huber, 4 iterácie).
4. **Korekcia** každého bodu: `I / exp(korekcia)`, obmedzená na ×3 / ÷3; nakoniec jedna mierka, aby medián
   intenzity ostal ako pred korekciou. Body mimo trajektórie ostanú bez zmeny.

Krivky vzdialenosti a uhla dopadu závisia od scény (interiér, terén, vegetácia), preto sa počítajú pre každý projekt.
Tabuľka azimutu (zatienenie krytom) je vlastnosť prístroja.

### Surové dáta a GPS čas

`data/lidar1.ls` je pcap so surovými UDP paketmi Hesai XT32. GPS čas bodu v exporte OmniSLAM (µs) je presne čas
výstrelu z hodín paketu:

`t = (h·3600 + m·60 + s)·10⁶ + µs + 3,28 − 50·(8 − blok) + 0,28 + 52,44 + 1,512·kanál`

(overené na projektoch so SW 3.4.9 aj 3.4.25: 100 % bodov, zhoda intenzity bajt po bajte). CloudCompare drží GPS
čas ako float32 voči prvej hodnote (±32 µs pri ~1000 s záznamu), preto sa v CloudCompare dá určiť blok (50 µs)
a jeho azimut (chyba < 0,2°), ale nie kanál (1,5 µs) – vplyv kanála je len ±5 %. Poškodené pakety (nezmyselný
čas) sa vynechajú.

## Výsledky na dátach (dec. 2026)

| Projekt | šum | pred | po (bez surových dát) | po (so surovými dátami) |
|---|---|---|---|---|
| Cechy2 (dvor, 37 mil. b.) | 0,141 | 0,358 | 0,253 | **0,239** (66 %) |
| Rohoznica (terén, stromy, 46 mil. b.) | 0,205 | 0,467 | 0,415 | **0,378** (43 %) |

Čas: ~25 s na 40 mil. bodov už na 2 jadrách (testovací stroj), pamäť navyše ~1–1,5 GB.

## Obmedzenia

- Len jednoduchý návrat XT32 (OmniSLAM R8); dvojitý návrat sa odmietne.
- Zvyšok rozptylu: zmiešané body na hranách, vegetácia, nepresné normály, lokálne nezarovnanie prechodov.
- Zatiaľ len nové pole; prepísanie `Intensity` po overení.

## Testy

`tests/intensity/run_intensity.cpp` (v `tests/run_all.sh`): syntetický pcap (diely rozdelené uprostred záznamu,
cudzie záznamy, poškodený paket, polnoc) a syntetická scéna so známymi krivkami (kryt pri 55°: 0,50 vs. 0,50).
`tests/intensity/intensity_file.cpp` – konzolový beh na reálnom mračne.
