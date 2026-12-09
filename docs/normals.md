# SLAM normály – plugin pre CloudCompare

Normály pre SLAM mračná: ostré na hranách a v rohoch, orientované k polohe skenera v čase merania
(trajektória + GPS čas), so zjednotením znamienka medzi susedmi na tej istej rovine.

Nástroje na vektorizáciu (hrany, útvary, línie, rezy, potrubia, DXF) sú v plugine
[SLAM vektorizácia](vector.md), klasifikácia terénu v plugine [SLAM terén](ground.md).

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md).

V menu *Plugins → SLAM normály* je jediný príkaz **SLAM normály**.

## SLAM normály

1. Otvor mračno (LAS/LAZ) a ak ju máš, aj trajektóriu (napr. `*_traj.las`).
2. Vyber mračno (alebo viac dlaždíc – spracujú sa po jednej) a spusti nástroj.
3. V dialógu vyber trajektóriu a polia GPS času (vyberú sa automaticky), alebo **„— bez trajektórie —“**.

S trajektóriou sa pred výpočtom overí časová báza (časy bodov v rozsahu trajektórie, reálne vzdialenosti
bod–skener). Bez trajektórie sa normály orientujú takto:
- **mračno má GPS čas**: z bodov sa poskladá náhradná trajektória (ťažisko bodov každých 0,5 s). Na teste
  dalo rovnaké znamienko ako skutočná trajektória pri 97,4 % bodov;
- **bez času**: podľa voľného priestoru (na ktorej strane plochy je prázdno), pri nerozhodnosti podľa ťažiska
  okolia, inak hore. Toto je menej spoľahlivé – znamienko môže byť miestami opačné.

Výstup:
- normály v mračne (existujúce sa prepíšu),
- `SN Curvature` – krivosť okolia (λ0/Σλ); vysoké hodnoty = hrany a rohy,
- `SN View Cos` (voliteľne, len s trajektóriou) – |cos| uhla medzi normálou a lúčom skenera.

Po výpočte sa do metadát mračna zapíše `SlamNormals.Revision`. SLAM vektorizácia podľa neho pozná,
že normály sú nové, a pracovné mračno si pripraví znova.

## Ako to počíta (normály)

1. **Pracovné mračno** – jeden bod na voxel (predvolene 1 cm). Normály sa na všetky body prenesú z toho
   pracovného bodu, ktorého rovina na bod najlepšie sedí – hrana zostane ostrá aj pri natívnej hustote.
2. **PCA** na k najbližších bodoch (50) → normála, krivosť, šum.
3. **Posunuté okolie** pre hranové body: bod prevezme normálu suseda, ktorého okolie je najplochšie a ktorého
   rovina prechádza bodom.
4. **Orientácia** k polohe skenera (trajektória v GPS čase, náhradná trajektória z času, alebo voľný priestor).
5. **Konsenzus znamienka** so susedmi na tej istej rovine.

## Overenie

Na výreze presovx_1 (7 × 8 m, 12 M bodov, 17 rovín s referenčnými normálami z lokálnych vyrovnaní):

| Variant | medián | 99. perc. | do 1 cm od hrany (medián / >10°) | zlé znamienko |
|---|---|---|---|---|
| pcpipe (PCA + bilateral + majority) | 0,16° | 33,8° | 40,6° / 99 % | 0,03 % |
| pcpipe „full“ (robust IRLS) | 0,68° | 23,7° | 31,8° / 98 % | 0,16 % |
| **tento plugin** | 0,49° | **3,8°** | **2,5° / 10 %** | **0,09 %** |

Testy jadier (čisté C++ bez CloudCompare) sú v `test/` – spúšťajú sa v CI: hrany, útvary (aj L s uskočením,
pôdorys), miestnosti, otvory, terén s terasami, priamky a oblúky, sledovanie línie (obrubník s nájazdom: päta 3,9 mm, vrch
5,0 mm; značenie podľa intenzity), potrubia, DXF.

## Spojené skeny (9. 12.)

Mračno spojené z viacerých skenov a k nemu trajektória spojená z ich trajektórií (v CloudCompare za sebou): časy skenov
sa môžu prekrývať (sekundy GPS týždňa z rôznych dní) – k bodu sa predtým vzala poloha skenera z iného skenu a výpočet
skončil „Vzdialenosti bod–skener sú nereálne“. Trajektória sa teraz rozdelí na časti (čas ide späť, skok > 10 s alebo
> 10 m) a k bodu sa vezme časť, ktorá jeho čas obsahuje a je k nemu najbližšie. Test `tests/normals/run_merged.cpp`.

Doplnené (9. 12. popoludní): časti spojenej trajektórie sa skladajú podľa nadväznosti (každá vzorka v poradí času
pokračuje časťou, ktorej posledná vzorka je najviac 2 s pred ňou a najbližšie v priestore) – funguje, aj keď je
spojená trajektória zoradená podľa času (vzorky skenov premiešané) a hodiny každého skenu začínajú od nuly. Ak sú
body mračna po skenoch (čas sa v poradí bodov vráti len pri prechode na ďalší sken), každý úsek bodov sa priradí
k svojej časti trajektórie – bod tak dostane skener svojho skenu, aj keď sa skeny prekrývajú v priestore aj čase.
Inak bod berie najbližší skener spomedzi skenov, ktoré v jeho čase bežali. Konzola vypíše počet častí a úsekov.
