# SLAM pluginy pre CloudCompare

Jeden repozitár pre všetky pluginy na spracovanie SLAM mračien v CloudCompare (Windows 64-bit). Pluginy
zdieľajú kód (knižnica `slamkit`) a jeden spôsob zápisu výsledkov do mračna, takže spolu fungujú v
ľubovoľnom poradí.

| Plugin (DLL) | Menu | Čo robí | Návod |
|---|---|---|---|
| **SLAM normály** (`QSLAMNORMALS_PLUGIN`) | SLAM → Príprava mračna | normály ostré na hranách, orientované k skeneru | [docs/normals.md](docs/normals.md) |
| **SLAM intenzita** (`QSLAMINTENSITY_PLUGIN`) | SLAM → Príprava mračna | vyrovnanie intenzity medzi prechodmi (vzdialenosť, uhol dopadu, zo surových dát OmniSLAM aj zatienenie krytom), nové pole `Intensity_norm` | [docs/intensity.md](docs/intensity.md) |
| **SLAM terén** (`QSLAMGROUND_PLUGIN`) | SLAM → Terén a stromy | klasifikácia terénu (trieda 2, výška nad terénom), model terénu (mesh, DXF vrstevnice, LandXML) | [docs/ground.md](docs/ground.md) |
| **SLAM vektorizácia** (`QSLAMVECTOR_PLUGIN`) | SLAM → Vektorizácia a meranie | hrany, kostra budovy, útvary, miestnosti, otvory, pôdorys, línie, rezy, kóty, potrubia, odchýlky, orez výšky a orez útvarom, DXF | [docs/vector.md](docs/vector.md) |
| **Sledovanie línií V2** (`QSLAMTRACEV2_PLUGIN`) | SLAM → Vektorizácia a meranie | prerobené sledovanie línií a celých profilov: adaptívny krok, presné konce, všetky vlastnosti mračna v každom bode (pôvodné sledovanie ostáva) | [docs/tracev2.md](docs/tracev2.md) |
| **Zvýrazňovač** (`QSLAMBRUSH_PLUGIN`) | SLAM → Vektorizácia a meranie | hrubý ťah štetcom po mračne: plugin sám spozná obrubník, roh, vodič, rúru alebo čiaru na ceste a nakreslí ju presne | [docs/brush.md](docs/brush.md) |
| **Ghosty** (`QGHOSTFILTER_PLUGIN`) | SLAM → Príprava mračna | odrazy zo zrkadiel, vody a skla | [docs/ghosts.md](docs/ghosts.md) |
| **X-ray** (`QXRAY_PLUGIN`) | SLAM → Zobrazenie, export v SLAM → Export výsledkov | röntgenový pohľad, export obrazu s world súborom | [docs/xray.md](docs/xray.md) |
| **TreeSeg** (`QTREESEG_PLUGIN`) | SLAM → Terén a stromy | segmentácia stromov, DXF, PDF | [docs/treeseg.md](docs/treeseg.md) |
| **TreeSeg V2 – náhľad** (`QTREESEGV2_PLUGIN`) | SLAM → Terén a stromy | V2 vo vývoji: kmene zdola, vrcholy zhora, párovanie, poloha pri päte kmeňa, DBH ± presnosť, skóre spoľahlivosti; zapisuje TreeID / TreeClass pre editor TreeSeg | [docs/treeseg2.md](docs/treeseg2.md) |
| **Kreslenie podľa vzoru** (`QSLAMFIND_PLUGIN`) | SLAM → Vektorizácia a meranie | klikne sa jeden objekt (poklop, stĺpik, lampa, značka, čiara, tabuľa alebo okno na stene), vyznačenie sa dá upraviť myšou, nájdu sa všetky podobné v mračne a po kontrole sa zakreslia do vrstvy | [docs/find.md](docs/find.md) |
| **SLAM kontrola** (`QSLAMCHECK_PLUGIN`) | SLAM → Kontrola presnosti | kontrola na GCP: stred šachovnice / značky z intenzity, 1D/2D/3D, protokol | [docs/check.md](docs/check.md) |
| **SLAM panorámy** (`QSLAMPANO_PLUGIN`) | SLAM → Zobrazenie | prehliadač panorám z OmniSLAM prepojený s 3D: fotka / mračno, DXF so zákrytom a odchýlkami, meranie, kresba, pasport, štetec klasifikácie, GCP, rozmazanie ŠPZ, fotodokumentácia | [docs/pano.md](docs/pano.md) |

## Kde sú nástroje v CloudCompare

Všetky SLAM pluginy sú pohromade na troch miestach (vytvorí ich ktorýkoľvek nainštalovaný plugin). Skupiny idú
v poradí, v akom sa zákazka robí, a sú všade rovnaké:

| Skupina | Nástroje |
|---|---|
| Zobrazenie | X-ray pohľad, panorámy, lišta Orez výšky, orez útvarom so zoznamom orezov |
| Príprava mračna | normály, intenzita, ghosty |
| Terén a stromy | klasifikácia a model terénu, segmentácia a editor stromov, dávka |
| Vektorizácia a meranie | zvýrazňovač, roviny a útvary, línie / značenie / vedenie, potrubia a valce, rezy, kóty |
| Kontrola presnosti | GCP, mapa odchýlok od roviny |
| Export výsledkov | DXF, stromy DXF / CSV, obraz X-ray, [DGN V8](docs/dgn.md) |

- **Menu „SLAM“** v hornej lište (pred *Help*): podmenu podľa skupín a prepínače *Panel SLAM* / *Lišta SLAM*.
- **Lišta „SLAM“** – jedno tlačidlo na skupinu (skrátený názov). Šípka ukáže nástroje, klik na tlačidlo znova spustí naposledy
  použitý nástroj skupiny. Všetky ikony v jednom rade vráti *SLAM → Lišta SLAM: všetky ikony v rade*.
  Samostatné lišty pluginov sa skryjú (vrátiť: v paneli zaškrtnúť „Ikony aj v pôvodných lištách pluginov“ a reštartovať).
- **Panel „SLAM“** – záložka vedľa *DB Tree*: profil zákazky a stav vybraného mračna, nástroje po skupinách
  (skupina sa otvorí a zavrie klikom na názov) a vrstvy výsledkov.

Okná nástrojov sa otvárajú v pravom hornom rohu 3D pohľadu a majú rovnaký vzor (`slamkit/cc/ToolWindow.h`): názov,
*Nastavenia…* a červené **Ukončiť** (vždy na rovnakom mieste, neodroluje sa), spôsob práce, voľby, ktoré sa často menia, čo treba
urobiť teraz, tlačidlá, zatvorené sekcie. V *Nastavenia…* je len to, čo sa nastaví raz. Orez výšky je len v lište *Orez výšky*,
platí pre všetky nástroje.

Panel a lištu možno presunúť ako ktorýkoľvek panel CloudCompare, pozícia sa zapamätá. Pôvodné menu *Plugins* ostáva.

## Inštalácia

1. Stiahni zip pre svoju verziu CloudCompare (*Help → About*):

   | CloudCompare | Qt | Release |
   |---|---|---|
   | 2.14.alpha z 11. 5. 2025 | 5.15 | [plugin-latest](../../releases/tag/plugin-latest) |
   | 2.14.beta z 21. 11. 2026 | 6.8 | [plugin-beta](../../releases/tag/plugin-beta) |
   | 2.14.0 (stabilná) z 13. 12. 2026 | 6.8 | [plugin-2.14.0](../../releases/tag/plugin-2.14.0) |

2. Rozbaľ DLL do priečinka `plugins` v adresári CloudCompare, alebo bez admin práv do
   `%APPDATA%\CCCorp\CloudCompare\plugins`. Každý DLL drž len v jednej kópii.
3. Spusti CloudCompare. Nič iné sa neinštaluje. Stačí aj len niektoré DLL.

**Prechod zo starých repozitárov** (cc-normals, cc-ghosts, cc-xray, cc-treeseg): DLL majú rovnaké mená, staré sa
prepíšu. Nástroje vektorizácie a klasifikácia terénu sa presunuli z `QSLAMNORMALS_PLUGIN.dll` do nových
`QSLAMVECTOR_PLUGIN.dll` a `QSLAMGROUND_PLUGIN.dll`, preto ich treba skopírovať tiež.

Verzia buildu (commit, dátum, verzia CloudCompare) je v tooltipe príkazov.

## Ako spolu pluginy spolupracujú

Pole a metadáta mračna, ktoré pluginy zapisujú a čítajú:

| Čo | Kto zapisuje | Kto číta |
|---|---|---|
| normály mračna + metadáta `SlamNormals.Revision` | SLAM normály | SLAM vektorizácia (pri nových normálach si pripraví pracovné mračno znova), X-ray (váha podľa normál) |
| `Intensity_norm` (+ `xt32_azimuth`, `housing_edge`) + metadáta `IntensityNorm.*` | SLAM intenzita | – (zatiaľ len na prezeranie; neskôr sledovanie línií, SLAM kontrola) |
| `Classification` = 2 (terén), `HeightAboveGround` + metadáta `Ground.Source` | SLAM terén | TreeSeg (terén z mračna, trieda 2 ostane), SLAM vektorizácia (päta steny, kóty) |
| `Classification` 3–5 (vegetácia), `TreeID`, `TreeClass` | TreeSeg | – |
| `Classification` 7 / 18 (šum), `Ghost` | Ghosty, *Orez útvarom* (body orezu do triedy 7) | SLAM terén (vynechá šum), TreeSeg (šum nie je strom) |
| *Orez výšky* (lišta, Spodok / Vrch / podlažie ▲▼) | lišta, spoločná pre všetky pluginy | všetky pluginy (klikanie cez hĺbku obrazu), X-ray |
| *Orez útvarom* (boundary / mask, zoznam orezov): bit 0x40 v tabuľke viditeľnosti mračna, `slamkit/cc/SlamClip.h` | okno *Orez útvarom*, spoločné pre všetky pluginy | všetky pluginy, X-ray, okno rezu |
| polyline v DB (DXF z *File → Open*, hrany, línie, stromy) | SLAM vektorizácia, TreeSeg, CloudCompare, SLAM panorámy (kresba, skupina s `SN_results` a `SN_layer`) | SLAM panorámy (v panoráme so zákrytom a odchýlkou), DXF export vektorizácie (kresba z panorám) |
| `Classification` (štetec v panoráme) | SLAM panorámy | Terén, Ghosty, TreeSeg |
| skupina *GCP kontrola* | SLAM kontrola | SLAM panorámy (body v panoráme) |
| profil zákazky – metadáta `Slam.Profile` | ktorýkoľvek plugin (výber hore v dialógu) | SLAM terén, vektorizácia, TreeSeg, Ghosty, SLAM kontrola |

**Profil zákazky** (Interiér / Exteriér / Les / Záhrada) je hore v dialógoch pluginov, uloží sa do mračna a
nastaví predvoľby: SLAM terén (Interiér → Interiér, Exteriér a Záhrada → Zástavba, Les → Les ako TreeSeg),
vektorizácia (režim Interiér / Exteriér), TreeSeg (Les → Hustý les, Záhrada → Solitéry / park), Ghosty
(Interiér → zvislá rovina, ostatné → vodorovná), SLAM kontrola (polomer hľadania). Parametre sa dajú ďalej meniť.

Spoločné správanie: klik do 3D okna sa berie z hĺbky obrazu (okamžite aj pri 10 GB), kláves Delete počas
nástrojov nemaže mračno, trajektória a GPS čas sa hľadajú rovnako (pole `Gps Time`, mračno s „traj“ v názve).

## Štruktúra repozitára

```
slamkit/          spoločný kód (core = čisté C++, cc = CloudCompare / Qt), slamkit.cmake
qSlamNormals/  qSlamGround/  qSlamVector/  qSlamTraceV2/  qSlamBrush/  qGhostFilter/  qXRay/  qTreeSeg/  qSlamCheck/  qSlamFind/  qSlamPano/    pluginy
tests/            testy jadier bez CloudCompare: tests/run_all.sh
docs/             návody k pluginom
```

Každý plugin má `core/` (algoritmy bez CloudCompare, testovateľné samostatne) a `src` / `include` (UI v
CloudCompare). Plugin zapojí `slamkit` v CMakeLists:

```cmake
include( ${CMAKE_CURRENT_SOURCE_DIR}/../slamkit/slamkit.cmake )
slamkit_setup( ${PROJECT_NAME} CC CORE Trajectory RunIndex )
```

## Build

GitHub Actions (`.github/workflows/build.yml`) zostaví CloudCompare raz pre každú verziu a proti nemu všetky
pluginy: `cc2fc1a6` (2.14.alpha, Qt 5.15.2) → release `plugin-latest`, `99d4ad28` (2.14.beta, Qt 6.8.3) →
release `plugin-beta`, `4b9cb563` (2.14.0, Qt 6.8.3) → release `plugin-2.14.0`. Pri 2.14.0 sa pluginy pred
zverejnením aj spustia v CloudCompare na Windows (`tests/windows/run_in_cc.py`). Release obsahuje všetky DLL a zip.
Ak sa niektorý plugin nezostaví, v release ostane jeho predošlý DLL (uvedené v poznámke) a build sa označí ako
chybný. Vetvy iné ako `main` vydávajú predbežné releasy `preview-alpha` / `preview-beta` / `preview-2.14.0`.
Pri ručnom spustení sa dá v poli `versions` vybrať, ktoré verzie sa zostavia, ostatné releasy sa nezmenia.

Testy jadier lokálne: `tests/run_all.sh` (g++ alebo clang, C++17).

História všetkých štyroch pôvodných repozitárov je zachovaná (súbory sú presunuté do podpriečinkov).
