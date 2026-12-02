# SLAM pluginy pre CloudCompare

Jeden repozitár pre všetky pluginy na spracovanie SLAM mračien v CloudCompare (Windows 64-bit). Pluginy
zdieľajú kód (knižnica `slamkit`) a jeden spôsob zápisu výsledkov do mračna, takže spolu fungujú v
ľubovoľnom poradí.

| Plugin (DLL) | Menu | Čo robí | Návod |
|---|---|---|---|
| **SLAM normály** (`QSLAMNORMALS_PLUGIN`) | Plugins → SLAM normály | normály ostré na hranách, orientované k skeneru | [docs/normals.md](docs/normals.md) |
| **SLAM terén** (`QSLAMGROUND_PLUGIN`) | Plugins → SLAM terén | klasifikácia terénu (trieda 2, výška nad terénom) | [docs/ground.md](docs/ground.md) |
| **SLAM vektorizácia** (`QSLAMVECTOR_PLUGIN`) | Plugins → SLAM vektorizácia | hrany, útvary, miestnosti, otvory, pôdorys, línie, rezy, kóty, potrubia, odchýlky, orez výšky, DXF | [docs/vector.md](docs/vector.md) |
| **Ghosty** (`QGHOSTFILTER_PLUGIN`) | Plugins → Ghosty | odrazy zo zrkadiel, vody a skla | [docs/ghosts.md](docs/ghosts.md) |
| **X-ray** (`QXRAY_PLUGIN`) | Display → Shaders → X-ray | röntgenový pohľad, export obrazu s world súborom | [docs/xray.md](docs/xray.md) |
| **TreeSeg** (`QTREESEG_PLUGIN`) | Plugins → TreeSeg | segmentácia stromov, DXF, PDF | [docs/treeseg.md](docs/treeseg.md) |
| **SLAM panorámy** (`QSLAMPANO_PLUGIN`) | Plugins → SLAM panorámy | prehliadač panorám z OmniSLAM prepojený s 3D, DXF a čiary v panoráme, meranie | [docs/pano.md](docs/pano.md) |

## Inštalácia

1. Stiahni zip pre svoju verziu CloudCompare (*Help → About*):

   | CloudCompare | Qt | Release |
   |---|---|---|
   | 2.14.alpha z 11. 5. 2025 | 5.15 | [plugin-latest](../../releases/tag/plugin-latest) |
   | 2.14.beta z 21. 11. 2026 | 6.8 | [plugin-beta](../../releases/tag/plugin-beta) |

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
| `Classification` = 2 (terén), `HeightAboveGround` + metadáta `Ground.Source` | SLAM terén | TreeSeg (terén z mračna, trieda 2 ostane), SLAM vektorizácia (päta steny, kóty) |
| `Classification` 3–5 (vegetácia), `TreeID`, `TreeClass` | TreeSeg | – |
| `Classification` 7 / 18 (šum), `Ghost` | Ghosty | SLAM terén (vynechá šum), TreeSeg (šum nie je strom) |
| *Orez výšky (stály)* | SLAM vektorizácia | všetky pluginy (klikanie cez hĺbku obrazu), X-ray |
| polyline v DB (DXF, hrany, línie, TreeSeg, …) | SLAM vektorizácia, TreeSeg, File → Open (DXF) | SLAM panorámy (kreslí ich do panorámy so zákrytom podľa mračna) |

Spoločné správanie: klik do 3D okna sa berie z hĺbky obrazu (okamžite aj pri 10 GB), kláves Delete počas
nástrojov nemaže mračno, trajektória a GPS čas sa hľadajú rovnako (pole `Gps Time`, mračno s „traj“ v názve).

## Štruktúra repozitára

```
slamkit/          spoločný kód (core = čisté C++, cc = CloudCompare / Qt), slamkit.cmake
qSlamNormals/  qSlamGround/  qSlamVector/  qGhostFilter/  qXRay/  qTreeSeg/  qSlamPano/    pluginy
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
release `plugin-beta`. Release obsahuje všetky DLL a zip. Ak sa niektorý plugin nezostaví, v release ostane
jeho predošlý DLL (uvedené v poznámke) a build sa označí ako chybný. Vetvy iné ako `main` vydávajú
predbežné releasy `preview-alpha` / `preview-beta`.

Testy jadier lokálne: `tests/run_all.sh` (g++ alebo clang, C++17).

História všetkých štyroch pôvodných repozitárov je zachovaná (súbory sú presunuté do podpriečinkov).
