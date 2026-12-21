# TreeSeg V2 – náhľad

Samostatná DLL (`QTREESEGV2_PLUGIN`) vedľa TreeSeg (V1); V1 ostáva bez zmeny. Návrh V2 je v projekte
(*treeseg-v2-navrh.md*), toto je **krok 2**: prvotný nástrel stromov celého mračna. Koruny susedných
stromov sa zatiaľ delia len približne (krok 4), kmeň sa ešte nesleduje nahor (krok 3).

**SLAM → Stromy V2 (náhľad) → Stromy V2 – náhľad** (vybrané jedno mračno).

## Postup
1. **Terén** – motor pluginu SLAM terén; ak mračno má terén z neho (`Classification` = 2), použije sa priamo.
2. **Kmene zdola** – vodorovné rezy každých 30 cm vo výške 0,6–4,5 m nad terénom (aj nad krovinami). V každom
   reze sa hľadajú kružnice aj medzi krami: RANSAC v prekrývajúcich sa oknách 1,6 m, kružnica musí mať **prázdny
   stred** (krík ho nemá), **súvislý oblúk** aspoň 90° (niekoľko kmeňov na jednej veľkej „kružnici“ ho nemá)
   a spolu aspoň 120°. Kružnice nad sebou sa spoja do osi kmeňa (náklon, zbiehavosť); kmeň prerušený zákrytom sa spojí.
   Z osi: **poloha = päta kmeňa pri teréne**, **DBH v 1,3 m** ± presnosť, náklon.
3. **Vrcholy zhora** – model výšok korún (CHM, bunka 0,25 m), vrcholy s oknom rastúcim s výškou, koruny
   rozdelené od vrcholov (watershed). Rovné plochy v korune (steny, ploty, strechy) sa označia.
4. **Párovanie**
   - kmeň + vlastný vrchol → istý strom,
   - kmeň bez vrcholu → strom pod korunou suseda,
   - vrchol bez kmeňa → strom s nenájdeným kmeňom (poloha odhadnutá) – len od výšky *Vrchol bez kmeňa od*
     (les 7 m, záhrada 6 m, zástavba 8 m), nižšie sú to kroviny / húštiny,
   - viac kmeňov s pätami pri sebe → **viackmeňový strom**, náhradné DBH = √(Σ dᵢ²); o prahu DBH rozhoduje náhradné DBH,
   - „kmeň“, ktorý začína až nad iným kmeňom (vidlica nad 1,3 m), je časť kmeňa, nie strom.
5. **Kontrola a skóre** – každý strom má skóre 0–1 a značky. Vyradí sa hrubý „kmeň“ pod nízkou korunou (stĺp,
   kvetináč, valcový stĺp budovy: výška < polovica z 2 m + 8·DBH) a hladký valec medzi rovnými plochami bez vlastnej koruny (stĺp lampy).

## Dialóg
| Položka | Význam |
|---|---|
| Profil zákazky | spoločný pre SLAM pluginy; nastaví *Vrchol bez kmeňa od* |
| Strom od DBH | prah stromu (predvolene 10 cm); tenšie kmene = kroviny / podrast |
| Vrchol bez kmeňa od | výška vrcholu, od ktorej je koruna bez nájdeného kmeňa strom |
| Bunka CHM | 0,25 m |
| Terén zo SLAM terénu | ak ho mračno má |
| Prepísať TreeID / TreeClass | zapnuté: výsledok ide do `TreeID` / `TreeClass` (editor TreeSeg ho vie upraviť a uložiť ako referenciu); vypnuté: do `TreeID_V2` / `TreeClass_V2` na porovnanie s V1 |
| Kruhy DBH a polohy | skupina *TreeSeg V2 – mračno*: mračno pät kmeňov (polia TreeID, DBH_cm, DBH_pm_cm, Height_m, Stems, Score, Check) a kruh DBH v 1,3 m pre každý kmeň (oranžový = na kontrolu) |
| CSV | tabuľka stromov (UTF-8, bodkočiarka) |

## Tabuľka (CSV)
`ID; X; Y; Z` (päta kmeňa) `; poloha_pm_cm; kmene; DBH_cm; DBH_pm_cm; obvod130_cm; vyska_m; koruna_m2; naklon_deg; skore; znacky`

Značky: *kmeň zmeraný*, *vlastný vrchol*, *pod korunou suseda*, *kmeň nenájdený (poloha odhadnutá)*, *viackmeňový*,
*stĺp?*, *rovné plochy (stavba?)*, *pri okraji dát*, *nepravidelný prierez*, *kmeň zmeraný len vyššie*, *skontrolovať*.

## Prvé výsledky (porovnanie s V1)
- záhrada (`sample.laz`): stromy, ktorým obe verzie zmerali DBH, sa zhodujú do 0,2 m a väčšinou do 3 cm DBH; dva kmene 21 + 19 cm
  0,27 m od seba = jeden viackmeňový strom 29,5 cm,
- les (`Apz2`): DBH zmerané pri 20 stromoch (V1 14); v hustom podraste ostáva veľa vrcholov bez nájdeného kmeňa,
- ulica (Zahorska p1a / p1b): stromy s kmeňom sa nájdu s DBH, stĺpy a valcové prvky budov sa vyradia.

## Test
`tests/run_all.sh` → `treeseg2_synth` (syntetická scéna: samostatné stromy, naklonený kmeň, viackmeňový strom, strom pod korunou suseda, stena).
`treeseg2_cli in.f32 out [minDbh=… hiddenMinHeight=… sliceTo=…]` zapíše tabuľku, kmene, obrázok zhora a polia bodov.
