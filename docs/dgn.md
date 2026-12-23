# Export DGN V8

Všetky SLAM pluginy vedia uložiť výsledky aj ako **MicroStation DGN V8** (OpenBuildings, OpenSite, MicroStation).
Nič sa neinštaluje: zápis je priamo v DLL pluginov.

## Ako to funguje

DGN sa zapisuje do **seedu** – prázdneho 3D výkresu DGN V8 z tvojej šablóny. Zo seedu sa prevezmú jednotky,
globálny počiatok, hladiny (aj ich farby, hrúbky, štýly), fonty a ostatné tabuľky. Plugin do neho pridá prvky
a prípadne nové hladiny. Prvky, ktoré už v seede sú (rám, rozpiska), ostanú.

Každá DXF vrstva z CC dostane **hladinu v DGN**: buď existujúcu zo seedu, alebo názov, ktorý napíšeš – taká hladina
sa v DGN vytvorí (s farbou vrstvy z DXF). Priradenie sa ukladá pre každý seed zvlášť.

## Nastavenie

*SLAM → Export výsledkov → DGN V8: seed a priradenie hladín…*

- **Seed** – súbor .dgn (3D, V8). Pod ním sa ukáže počet hladín a jednotky.
- **Pri každom exporte DXF uložiť aj DGN V8** – po každom DXF exporte (vektorizácia, TreeSeg, SLAM kontrola,
  panorámy) vznikne vedľa neho .dgn s rovnakým menom.
- **Farby prvkov z DXF** – inak má prvok farbu, hrúbku a štýl podľa hladiny (ByLevel).
- **Tabuľka** – vrstva v CC → hladina v DGN. Rozbaľovací zoznam obsahuje hladiny seedu, do poľa sa dá napísať aj
  vlastný názov. Stĺpec vpravo ukazuje, či hladina je zo seedu, alebo bude nová. *Predvoľby* = rovnaký názov ako
  vrstva, alebo zodpovedajúca hladina seedu, ak existuje (napr. VRSTEVNICE → vrstevnice).

Keď export narazí na vrstvu, ktorá ešte nemá hladinu (napr. nový typ v pasporte), otvorí sa tabuľka s touto vrstvou
tučne.

V dialógu *Export DXF* vektorizácie je to isté ako zaškrtávatko „Uložiť aj DGN V8“ a tlačidlo „Seed a hladiny…“.

## Prevod existujúceho DXF

*SLAM → Export výsledkov → DGN V8: previesť z DXF…* – vyberieš jeden alebo viac DXF, .dgn vznikne vedľa každého.

## Čo sa prevádza

| DXF | DGN |
|---|---|
| LINE | čiara |
| POINT | bod (čiara nulovej dĺžky) |
| POLYLINE / LWPOLYLINE otvorená | line string (dlhšia ako 5000 vrcholov sa rozdelí) |
| POLYLINE uzavretá | shape |
| oblúky v polylínii (bulge), ARC | lomená čiara po 5° |
| CIRCLE | kružnica (elipsa) |
| TEXT, viditeľný ATTRIB | text (windows-1250, zarovnanie a natočenie ako v DXF) |
| INSERT bloku | rozložený na prvky bloku (prvky na vrstve 0 dostanú vrstvu bloku) |
| 3DFACE, SOLID | shape |

Šírka textu sa len odhaduje (bez metrík fontu), takže pri centrovanom a pravom zarovnaní môže byť text mierne
posunutý. Text so znakom mimo windows-1250 (napr. Ø) sa uloží v Unicode.

## Obmedzenia

- Seed musí byť **3D** a súbor **V8** (nie V7).
- Všetky prvky idú do jednej stránky modelu: MicroStation ďalšie stránky nenačíta (overené).
- Formát V8 nie je verejne zdokumentovaný; zápis vychádza z verejných poznámok projektu cadkit a je overený v
  OpenBuildings (čiary, line stringy, shapy, body, texty, nové hladiny).
