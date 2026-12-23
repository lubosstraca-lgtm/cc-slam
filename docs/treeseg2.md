# TreeSeg V2 – náhľad

Samostatná DLL (`QTREESEGV2_PLUGIN`) vedľa TreeSeg (V1); V1 ostáva bez zmeny. Návrh V2 je v projekte
(*treeseg-v2-navrh.md*). Jadro je od decembra 2026 nové (**TreeGrow**): strom rastie od kmeňa po konároch.

**SLAM → Stromy V2 (náhľad) → Stromy V2 – náhľad** (vybrané jedno mračno).

## Postup
1. **Terén** – výpočet, na ktorom sú stromy odladené (pôvodný motor pluginu SLAM terén); ak mračno má terén z neho (`Classification` = 2), použije sa priamo.
2. **Rovné plochy** (steny, strechy, plné ploty) sa vyradia skôr, než sa začnú hľadať stromy.
3. **Cesty k zemi** – z každého bodu vegetácie sa hľadá najkratšia cesta po konároch k zemi (prudké zmeny smeru stoja viac).
   Kde sa cesty z vysokého objektu zbiehajú do jedného miesta pri zemi, tam je **kmeň**.
4. **Rast od kmeňa** – strom je všetko, čo k zemi vedie cez jeho kmeň.
5. **Stromy bez naskenovaného kmeňa** (husté ihličnany) – zvyšná vegetácia sa delí podľa vrcholov.
6. **Dotýkajúce sa koruny** – vetvy sa medzi susedmi rozdelia ešte raz podľa cesty po dreve a vzdialenosti od vlastnej osi.
7. **Druhá kontrola** – zhluk s dvoma vzdialenými vrcholmi alebo korunami stojacimi bokom sa rozdelí na dva stromy;
   pás plota pripojený ku kmeňu sa odreže.
8. **Kontrola každého objektu** – vyradia sa stĺpy, rámy (hojdačka), veci v budove, kusy živého plota, riedky podrast
   a zvyšky korún odrezaných okrajom mračna (ak nemajú kmeň). Neisté ostanú so značkou *skontrolovať*.

**Tip:** mračno najprv orež na záujmové územie. Stromy na susedných pozemkoch sú naskenované riedko a z jednej strany,
práve pri nich vzniká väčšina chýb.
9. **Kmeň a DBH** – kruhy od päty nahor, **poloha = päta kmeňa**, **DBH v 1,3 m** ± presnosť, viackmeňový strom má
   náhradné DBH = √(Σ dᵢ²). DBH chýba, keď kmeň v mračne nevidno.

## Dialóg
| Položka | Význam |
|---|---|
| Profil zákazky | spoločný pre SLAM pluginy |
| Strom od DBH | prah (predvolene 10 cm); tenšie stromy ostanú so značkou *malý / mladý strom* |
| Strom s kmeňom od výšky | najnižší strom s viditeľným kmeňom (predvolene 1,4 m) |
| Strom bez naskenovaného kmeňa od | najnižší strom, ktorého kmeň nevidno (predvolene 3 m) |
| Terén zo SLAM terénu | ak ho mračno má |
| Prepísať TreeID / TreeClass | zapnuté: výsledok ide do `TreeID` / `TreeClass` (editor TreeSeg ho vie upraviť a uložiť ako referenciu); vypnuté: do `TreeID_V2` / `TreeClass_V2` na porovnanie s V1 |
| Kruhy DBH a polohy | skupina *TreeSeg V2 – mračno*: mračno pät kmeňov (polia TreeID, DBH_cm, DBH_pm_cm, Height_m, Stems, Score, Check) a kruh DBH v 1,3 m pre každý kmeň (oranžový = na kontrolu) |
| CSV | tabuľka stromov (UTF-8, bodkočiarka) |

## Tabuľka (CSV)
`ID; X; Y; Z` (päta kmeňa) `; poloha_pm_cm; kmene; DBH_cm; DBH_pm_cm; obvod130_cm; vyska_m; koruna_m2; naklon_deg; skore; znacky`

Značky: *kmeň zmeraný*, *vlastný vrchol*, *pod korunou suseda*, *kmeň nenájdený (poloha odhadnutá)*, *viackmeňový*,
*stĺp?*, *rovné plochy (stavba?)*, *pri okraji dát*, *nepravidelný prierez*, *kmeň zmeraný len vyššie*, *skontrolovať*.

## Známe obmedzenia
- koruny, ktoré sa silno prelínajú, sa delia len približne; neplatí, že každá vetva má správny strom,
- hustá skupina vysokých borovíc môže ostať čiastočne spojená,
- strihaný živý plot tesne pri kmeni môže ostať pri strome.

## Test
`tests/run_all.sh` → `treeseg2_synth` (syntetická scéna: samostatné stromy, naklonený kmeň, viackmeňový strom, strom pod korunou suseda, stena).
`treeseg2_cli in.f32 out [minDbh=… hiddenMinHeight=… sliceTo=…]` zapíše tabuľku, kmene, obrázok zhora a polia bodov.
