# Ghosty – plugin pre CloudCompare

Odstraňuje odrazy (ghosting) zo SLAM mračien: zrkadlá, vodnú hladinu, lesklé plochy.
Zrkadlový odraz vzniká tak, že lúč sa na zrkadle odrazí, ale skener ho zapíše, akoby išiel rovno –
bod sa objaví **za** zrkadlom. Plugin pre každý bod zistí polohu skenera v čase merania (trajektória +
GPS čas) a ak úsečka skener → bod prešla obrysom zrkadla, bod je ghost.

Plugin je pre Windows 64-bit, v dvoch verziách – DLL musí sedieť s verziou CloudCompare:

| CloudCompare | Release |
|---|---|
| **2.14.beta** (build z 21. 11. 2026, Qt 6) | [plugin-beta](../../releases/tag/plugin-beta) |
| **2.14.alpha** (build z 11. 5. 2025, Qt 5) | [plugin-latest](../../releases/tag/plugin-latest) |

Verziu zistíš v CloudCompare cez *Help → About*.

## Inštalácia

1. Stiahni `QGHOSTFILTER_PLUGIN.dll` z release pre tvoju verziu CloudCompare.
2. Skopíruj ho do priečinka `plugins` v adresári CloudCompare, alebo bez admin práv do
   `%APPDATA%\CCCorp\CloudCompare\plugins` (drž len jednu kópiu).
3. Spusti CloudCompare – v menu *Plugins* pribudne **Ghosty – zrkadlá a odrazy**.

## Použitie

1. Otvor mračno (LAS/LAZ s poľom GPS času, v CC `Gps Time`) a trajektóriu z toho istého spracovania
   (napr. `*_traj.las`).
2. Vyber mračno a spusti nástroj. V paneli vpravo hore skontroluj trajektóriu a typ roviny:
   - **Zvislá – 2 body na stene**: zrkadlo, okno, sklenená stena. Klikni bod na stenu vľavo a vpravo
     od zrkadla (alebo na rám).
   - **Vodorovná – 1 bod na hladine**: vodná plocha, lesklá podlaha. Klikni bod na úrovni hladiny.
   - **Všeobecná – 3 body**: šikmé sklo, strešné okno.
3. Otvorí sa **mapa prechodov lúčov** – pohľad na rovinu, v ktorom svieti každé miesto, kadiaľ lúče
   skenera prešli rovinou k bodom za ňou:
   - oranžová = lúče z jednej strany, modrá = z druhej, sivá = body v rovine (stena, rám),
   - **zrkadlo svieti len jednou farbou** (z druhej strany je stena), dvere a okná majú prechody z oboch strán.
4. Označ obrys zrkadla:
   - **Automaticky** – klikni do svetlej oblasti zrkadla, obrys sa nájde sám (obdĺžnik alebo obrys),
   - **Obdĺžnik** – ťahaj myšou,
   - **Polygón** – klikaj vrcholy, dvojklik / Enter uzavrie, pravé tlačidlo / Backspace zmaže posledný.

   Koliesko = zoom, pravé (stredné) tlačidlo = posun.
5. **Odfiltrovať**: body dostanú v poli `Ghost` číslo zrkadla (1, 2, …), čisté body majú 0.
   Obrys sa uloží ako polyline do skupiny *Ghosty – názov mračna*.
6. Pokračuj ďalším zrkadlom (ďalšie kliky v 3D okne). **Späť** zruší posledné zrkadlo,
   **Rozdeliť** vytvorí mračná *čisté* a *ghosty* a pôvodné skryje.

Esc = začať klikanie roviny znova, Backspace = zmazať posledný klik.

### Parametre

- **Rezerva obrysu** (5 cm) – obrys sa zväčší; trajektória je referenčný bod zariadenia, nie optický stred
  lasera, a v mape sa to sčasti kompenzuje (obrys je tam, kde lúče podľa trajektórie naozaj prešli).
- **Odstup od roviny** (3 cm) – body bližšie k rovine sa nikdy nefiltrujú (rám, stena, sklo).
- **Lúče** – z ktorej strany roviny sa filtrujú; automaticky = strana, z ktorej skener videl do zrkadla.
- **Okno mapy** (4 m) – ako ďaleko od kliknutých bodov mapa siaha.

Body, ktorých čas leží mimo trajektórie (napr. mračno spojené z dvoch skenov), sa nefiltrujú.

## Ako to funguje

Pre každý bod: poloha skenera interpolovaná z trajektórie v čase bodu → ak skener a bod ležia na
opačných stranách roviny (ďalej ako *odstup*), spočíta sa priesečník úsečky s rovinou → bod je ghost,
ak priesečník leží v obryse (+ rezerva) a lúč prišiel z vybranej strany. Mapa prechodov je histogram
týchto priesečníkov. Výpočet je viacvláknový a nedrží v pamäti nič na bod (polohy skenera sa počítajú
priebežne).

Na výreze test5 (316 tis. bodov, zrkadlo 0,72 × 1,26 m vedľa dverí): automatický obrys 0,74 × 1,24 m,
7 379 ghost bodov (2,3 %), body za dverami nedotknuté; výpočet mapy aj filtra pod 0,1 s.

## Obmedzenia (v1)

- **Sklo / okná**: v1 odstráni všetko, čo prešlo obrysom – pri okne by to bol aj reálny exteriér.
  Rozlíšenie odrazu od výhľadu cez sklo (spätné zrkadlenie, podpora inými meraniami) je plánované.
- Trajektória bez orientácie: páka (lever arm) sa nekoriguje, rieši to rezerva obrysu.

## Vývoj

Jadro (`qGhostFilter/core`) nezávisí od CloudCompare a testuje sa samostatne:

```
g++ -O2 -std=c++17 -pthread -IqGhostFilter/core test/run_core.cpp qGhostFilter/core/GhostCore.cpp -o run_core && ./run_core
```

`test/run_file.cpp` spustí celý postup na binárnom výpise mračna a trajektórie (dáta nie sú v repozitári).
