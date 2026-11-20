# cc-treeseg – segmentácia stromov pre CloudCompare

Plugin do CloudCompare na segmentáciu jednotlivých stromov v hustých lesných mračnách bodov (SLAM / TLS). Výsledkom je `TreeID` pre každý bod, trieda bodu a tabuľka stromov s pozíciou, výškou, DBH a plochou koruny.

## Inštalácia

1. Stiahni `QTREESEG_PLUGIN.dll` z [Releases → plugin-latest](../../releases/tag/plugin-latest).
2. Skopíruj ho do priečinka `plugins` v adresári CloudCompare (vedľa ostatných `Q*_PLUGIN.dll`).
3. Spusti CloudCompare a v menu **Plugins** nájdeš **TreeSeg → Tree segmentation**.

> DLL je skompilovaný presne pre **CloudCompare 2.14.alpha z 11. 5. 2025 (Windows 64-bit)**. S inou verziou sa nenačíta. Pre inú verziu treba zmeniť `CC_COMMIT` v `.github/workflows/build-windows.yml`.

## Použitie

Označ mračno, spusti *Tree segmentation*, nastav parametre a daj OK.

Plugin pridá tieto scalar fieldy:

| Pole | Význam |
|---|---|
| `TreeID` | číslo stromu (0 = nepatrí žiadnemu stromu) |
| `TreeClass` | 1 terén, 2 podrast, 3 kmeň, 4 koruna/konáre, 0 nezaradené |
| `HeightAboveGround` | výška nad DTM (voliteľné) |

Voliteľne vie:
- exportovať každý strom ako samostatné mračno (názov obsahuje výšku a DBH),
- exportovať terén a podrast ako samostatné mračná,
- uložiť CSV tabuľku stromov: `TreeID; X; Y; Z; Height_m; DBH_cm; DBH_RMSE_cm; CrownArea_m2; Points; StemDetected`.

Z príkazového riadku (dávkové spracovanie):

```
CloudCompare -SILENT -O mracno.laz -TREESEG [-VOXEL 0.05] [-MIN_TREE_HEIGHT 3] [-UNDERSTORY_HEIGHT 2.5] [-CSV stromy.csv] -SAVE_CLOUDS
```

## Algoritmus

1. **Voxelizácia** na pracovné rozlíšenie (predvolene 5 cm).
2. **DTM** z najnižších bodov v mriežke 0,5 m. Robustný filter odstráni bunky bez terénu (napr. koruny na okraji výrezu) a diery sa doplnia.
3. **Detekcia kmeňov** v pásme 0,3–5 m nad terénom. Hľadajú sa body s horizontálnou normálou (zvislý povrch), ktoré sa zhlukujú do fragmentov. Fragmenty nad sebou sa spájajú do kmeňov, takže zákryty v SLAM dátach nevadia. Krovie a mladina netvoria súvislý zvislý valec, preto ich filter vyradí.
4. **Rast korún** pomocou najkratších ciest z báz všetkých kmeňov naraz po kNN grafe voxelov. Cena hrany je `dĺžka^p` (predvolene p = 2), takže preskakovanie medzier medzi korunami je drahé a dotýkajúce sa koruny sa oddelia lepšie než pri čisto lokálnom zhlukovaní.
5. **Podrast**: vegetácia, ku ktorej vedie cesta len cez nízke body (pod *Understory height*) a ktorá je ďalej od kmeňa než *Min. distance from stem*, dostane triedu podrast namiesto toho, aby sa prilepila k stromu.
6. **Stromy bez nájdeného kmeňa** (vysoké samostatné zhluky) sa pridajú ako ďalšie stromy. Príliš nízke „stromy“ sa preradia do podrastu.
7. **DBH** sa počíta z kruhu fitovaného metódou RANSAC a geometrickou optimalizáciou na body povrchu kmeňa okolo 1,3 m. Hodnota sa zapíše len pri dostatočnom pokrytí obvodu. Ďalej sa počíta výška a plocha koruny (konvexný obal).

## Hlavné parametre

| Parameter | Predvolené | Kedy meniť |
|---|---|---|
| Voxel size | 0,05 m | 0,08–0,10 m pre veľmi veľké mračná (rýchlosť, pamäť) |
| Min. verticality | 0,85 | zníž (0,80), ak chýbajú kmene; zvýš, ak pribúdajú falošné |
| Min. stem length | 1,3 m | zníž v hustom podraste, kde sú kmene zakryté |
| Gap tolerance | 0,15 m | najväčšia medzera, ktorú môže strom preklenúť |
| Gap penalty | 2,0 | zvýš (2,5–3), ak sa susedné koruny zlievajú |
| Understory height | 2,5 m | výška vrstvy podrastu |
| Min. tree height | 3 m | nižšie objekty sa preradia do podrastu |

## Vývoj

- `qTreeSeg/core/` – algoritmus (čisté C++17 bez závislostí okrem `nanoflann.hpp`)
- `qTreeSeg/src`, `qTreeSeg/include` – plugin pre CloudCompare a dialóg parametrov
- `cli/treeseg_cli.cpp` – testovacia konzolová aplikácia (`g++ -O2 -std=c++17 -pthread qTreeSeg/core/TreeSegCore.cpp cli/treeseg_cli.cpp`)
- `.github/workflows/build-windows.yml` – po každom pushi zostaví DLL a zverejní ho v release `plugin-latest`
