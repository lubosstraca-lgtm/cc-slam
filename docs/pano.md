# SLAM panorámy – plugin pre CloudCompare

Prehliadač panorám z OmniSLAM pozdĺž trajektórie, prepojený s 3D oknom. V panoráme zobrazí fotku aj mračno
zo stanoviska (alebo len mračno), čiary z CloudCompare (DXF výkresy, výsledky vektorizácie a TreeSegu) so
zákrytom a s kontrolou odchýlky od mračna. Dá sa v nej merať, kresliť vektory, robiť pasport objektov, meniť
klasifikáciu štetcom, kontrolovať GCP, rozmazať ŠPZ a tváre a exportovať pohľady a fotodokumentáciu.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md)
(`QSLAMPANO_PLUGIN.dll`).

## Čo treba

Výstup OmniSLAM Mapper (napr. `R832PF…_LMRK1/output`):

| Súbor | Obsah |
|---|---|
| `output/camera.csv` | stanoviská panorám: index, timestamp, súbor, x, y, z, rot_x, rot_y, rot_z |
| `output/camera/*_pano.jpg` | ekvirektangulárne panorámy (2:1, napr. 5760 × 2880) |
| mračno (LAS / LAZ) | v tom istom súradnicovom systéme – zobrazenie, zákryt, meranie, kresba, štetec, ŠPZ |

`output/original/camera_0.csv` (fisheye snímky jednej šošovky) sa **nepoužíva** – plugin na to upozorní.
Súradnice v `camera.csv` sú v tom istom systéme ako LAZ (napr. S-JTSK so zápornými súradnicami), takže DXF
v rovnakom systéme sedí bez transformácie.

## Spustenie a okno

*SLAM → Zobrazenie → Prehliadač panorám* (aj v lište a paneli SLAM, alebo *Plugins → SLAM panorámy*), vyber
`output/camera.csv`. V DB pribudne skupina **Panorámy – …** so stanoviskami (žlté body), trajektóriou a oranžovým
**výsekom smeru pohľadu**, ktorý sa v 3D otáča spolu s panorámou. Mračno v DB sa hneď pripraví (zaindexuje).

Okno má hornú lištu (stanovisko, klik v 3D, export, okno, celá obrazovka, panel), pohľad s **mapkou** vľavo dole
(klik = presun na miesto, koliesko nad mapkou = mierka), **panel vrstiev** vpravo (skryť: *Panel* alebo `M`)
a nástroje dole.

- **Okno** – prepne medzi samostatným oknom a zadokovaním v CloudCompare.
- **Celá obrazovka** (`F11`, späť `F11` / `Esc`) – na monitore, kde okno práve je (aj druhý monitor).

### Ovládanie pohľadu

| Akcia | Čo robí |
|---|---|
| ťahanie myšou | rozhliadnutie (smer sa drží pri prechode na ďalšie stanovisko) |
| koliesko, `+` / `−` | zoom (zorné pole 5°–125°) |
| `←` / `→`, `PgUp` / `PgDn`, ◀ ▶ | predošlá / ďalšia panoráma v poradí záznamu |
| `↑` / `↓` | najbližšia panoráma vpred / vzad v smere pohľadu (do 40 m) |
| `A` `D` `W` `S`, `Home` | otočenie po 5°, vodorovný pohľad a zorné pole 80° |
| dvojklik (nástroj Merať) | prejsť na panorámu najbližšiu ku kliknutému bodu (natočenú naň) |
| pravé tlačidlo | kopírovať súradnice, pridať bod do CloudCompare, objekt pasportu upraviť / zmazať, zmazať rozmazanie, … |

**Klik v 3D → panoráma** (horná lišta): klik na bod v 3D okne otvorí najbližšiu panorámu natočenú na ten bod.

## Vrstvy (panel vpravo)

### Fotka
- **zobraziť** + priehľadnosť. Vypnutá fotka = len mračno.
- **maska nosiča pod −X°**: spodok panorámy (auto, operátor) sa skryje (sivá, alebo mračno, ak je zapnuté).
  Uhol je v súradniciach kamery, platí pre všetky panorámy.

### Mračno
- **Index**: plná hustota alebo limit (4 B / bod, odhad pamäte je pod voľbou). Plná hustota = meranie na
  skutočný najbližší bod a štetec na všetky body. Zmena sa prejaví po **Pripraviť**.
- **Okolo stan.**: koľko bodov okolo stanoviska (do *Dosahu*) sa načíta pre obraz a nástroje (16 B / bod).
- **Rozlíšenie**: 0,2° / 0,1° / 0,06° (ako fotka) / 0,05° – obraz mračna, zákryt čiar a meranie.
- **zobraziť** + priehľadnosť: mračno zo stanoviska ako súvislý obraz (bližšie body väčšie, so zákrytom).
- **Farba**: RGB, intenzita, klasifikácia (farby ASPRS), výška, ľubovoľné skalárne pole, jedna farba.
  **farbu prepnúť aj v 3D** – rovnaké zobrazenie aj v hlavnom 3D okne.
- **Veľkosť bodu** (1 = 2 cm v priestore).

### Čiary a výkresy
- Všetky *viditeľné* polyline v DB (DXF z *File → Open*, vektorizácia, TreeSeg, kresba z panorám), vo farbe
  a hrúbke ako v 3D. Zmeny v DB sa prejavia do 1–2 s.
- **Zákryt** (s pripraveným mračnom): časti za stenou / objektom čiarkovane, skryté alebo plnou. Bod čiary
  je zakrytý, keď je lúč k nemu prerušený mračnom aj 30 cm nad ním (čiary na teréne pri šikmom pohľade neblikajú).
- **farba podľa odchýlky od mračna** – kontrola výkresu: každých 50 cm čiary sa zmeria vzdialenosť
  k najbližšiemu bodu mračna: zelená ≤ tolerancia 1 (3 cm), oranžová ≤ tolerancia 2 (10 cm), červená viac,
  fialová = do 50 cm nie je žiadny bod. Legenda vpravo hore.

## Nástroje (dole)

| Nástroj | Použitie |
|---|---|
| **Merať** | klik = bod mračna (X Y Z do schránky a konzoly), `Shift`+klik = vzdialenosť od predošlého (šikmá, vodorovná, prevýšenie) |
| **Kresliť** | klik = vrchol, `Backspace` = späť, `Enter` / dvojklik = koniec, `C` = uzavrieť, `Esc` = zrušiť |
| **Upraviť** | ťahaj vrchol ľubovoľnej čiary (aj DXF) na nové miesto v mračne; `Shift` = výška ostane; `Ctrl+Z` |
| **Objekt** | klik = objekt pasportu (typ, číslo, poznámka) |
| **Štetec** | ťahaj = trieda viditeľných bodov pod štetcom (pole `Classification`); `Ctrl+Z` |
| **Rozmazať** | klik = kruh (tvár) v tejto panoráme, ťahanie = obdĺžnik, `Shift`+klik = štvorec 60 cm v priestore (vo všetkých panorámach); pravé tlačidlo = zmazať |

### Kresba
- Vrchol sa berie z mračna; **prichytí sa** na vrchol (10 px) alebo čiaru (6 px) existujúcich čiar.
- **Obmedzenia**: vodorovne (Z prvého bodu – dá sa kresliť aj mimo mračna, napr. hranu pod autom), zvislo
  (nad / pod posledným vrcholom), pravouhlo (rovnobežne alebo kolmo na predošlý úsek).
- Čiary idú do skupiny **Kresba z panorám** s vrstvou (`SN_layer`) a farbou. Vrstvy zo zoznamu (LINIE, HRANY,
  …) exportuje aj *DXF export SLAM vektorizácie*; **Export kresby do DXF…** exportuje všetky vrstvy.

### Pasport objektov
- Typy sú v zozname (nový typ napíš, zapamätá sa). Číslo sa navrhne ako ďalšie v poradí.
- Objekty sú v skupine **Pasport objektov (panorámy)** – mračno pre každý typ (farba podľa typu), číslo,
  poznámka a panoráma sú v metadátach (uložia sa s projektom `.bin`).
- **Export CSV / DXF…** – CSV (`cislo;typ;X;Y;Z;poznamka;panorama`, UTF-8 pre Excel) a DXF (vrstva
  `PASPORT_<TYP>`: bod, kružnica 0,25 m, text).
- **Fotodokumentácia PDF…** – pre každý objekt strana A4: výrez z panorámy, kde je objekt nad maskou nosiča
  a ~8 m od kamery (s rozmazaním), a údaje objektu.

### Štetec klasifikácie
- Mení pole `Classification` (ak chýba, vytvorí sa). Mení len **viditeľné** body (najbližší povrch v smere
  štetca), nie body za stenou. Potrebuje mračno v **plnej hustote** (Index = plná hustota, Okolo stan. = všetky).
- Triedy ASPRS zo zoznamu alebo vlastné číslo. Zmena sa hneď prejaví v 3D aj v Terén / Ghosty / TreeSeg.

### GCP / vlícovacie body
- **Načítať súbor…** – textový súbor `číslo X Y Z` (oddeľovač `;` `,` tab medzera). Poradie osí a znamienka
  (kladné S-JTSK → záporné) sa určia podľa polohy stanovísk. Body sú žlté trojuholníky s číslom, aj v mapke.
- **Prejsť na** – panoráma najbližšia k bodu, natočená a priblížená naň.
- Výsledky **SLAM kontroly** (skupina *GCP kontrola*: terén červený, nájdené zelené / oranžové) sa zobrazia vždy.

### Rozmazanie (GDPR)
- **Nájsť ŠPZ v mračne** – tabuľky ŠPZ sú retroreflexné, v intenzite LiDARu svietia. Z 0,3 % najjasnejších bodov
  sa hľadajú zhluky, ktoré sú zvislé, ploché, 0,3–0,75 × 0,08–0,3 m, 0,15–1,6 m nad terénom. Nájdené
  tabuľky (magenta obdĺžniky v skupine *Rozmazanie*) sa rozmažú **vo všetkých panorámach**. Na LMRK1 našlo
  zadnú tabuľu zaparkovaného auta; dopravné značky (vyššie, väčšie), odrazky zvodidiel a vodorovné značenie
  vypadnú. Výsledok skontroluj – zbytočné obdĺžniky zmaž v DB, chýbajúce doplň nástrojom Rozmazať.
- **Tváre**: automaticky sa nehľadajú (bez detekčného modelu to spoľahlivo nejde). Nástroj Rozmazať: klik =
  kruh v tejto panoráme (*Kruh* = polomer), ťahanie = obdĺžnik. Oblasti sa ukladajú do skupiny *Rozmazanie*
  (metadáta, s projektom `.bin`). Pre ľudí stojacich na mieste `Shift`+klik = štvorec v priestore, platí vo
  všetkých panorámach.
- V exporte sa rozmazáva vždy (voľba v dialógu), v okne podľa **rozmazávať aj v okne**.

## Export

**Export…** (horná lišta): JPG / PNG / PDF, veľkosť (ako okno, 2×, Full HD, 4K), čiary a objekty, rozmazanie,
maska nosiča, popis (panoráma, súradnice, azimut, dátum). PDF je A4 na šírku s popisom pod obrázkom.

## Presnosť a konvencia

Natočenie kamery z `camera.csv`: R = Rz(rot_z) · Ry(rot_y) · Rx(rot_x) (kamera → svet), stred panorámy
smeruje do −x kamery. Overené na zázname LMRK1 (R8, Insta360): korelácia farieb mračna a panorámy je
najvyššia pri nulovom dodatočnom pootočení (krok 0,25°), čiary zo stĺpov a terénu sedia na fotke a obraz mračna
zo stanoviska plynule nadväzuje na fotku.

1 px panorámy 5760 × 2880 ≈ 0,06° ≈ 1 cm na 10 m. Zhodu obmedzuje kalibrácia kamera ↔ LiDAR a zošitie
panorámy (dve šošovky) – na blízkych objektoch (do 2–3 m) býva na švíku posun pár cm.

## Výkon

- Panoráma sa načíta na pozadí (≈ 0,2 s), susedné a panoráma vpred vopred; v pamäti je posledných 5.
- Pri prechode na stanovisko sa na pozadí načíta mračno okolo stanoviska (do *Dosahu*), hĺbka, obraz mračna
  a zákryt čiar; rýchle preklikávanie počíta len posledné stanovisko.
- Index: 4 B / bod (plná hustota pri 300 mil. bodoch ≈ 1,2 GB). Okolo stanoviska 16 B / bod.

## Automatický test

Na Linuxe (Xvfb) sa dá celý plugin overiť v CloudCompare bez klikania – premenné prostredia:
`SLAMKIT_PANO_TEST="camera.csv;index;smer;sklon;zorné_pole;výstupný_priečinok"` (uhly v stupňoch, smer od osi +X
proti smeru hodín), voliteľne `SLAMKIT_PANO_TEST_CLOUD` + `SLAMKIT_PANO_TEST_SHIFT` (+ `SLAMKIT_PANO_TEST_INT=1`
s intenzitou) a `SLAMKIT_PANO_TEST_DXF`. Prejde meranie, len mračno, klasifikáciu, odchýlky, kresbu, pasport,
štetec so späť, ŠPZ, rozmazanie, masku, všetky exporty a celú obrazovku a uloží snímky. Overené na LMRK1
(panorámy 99–102), CloudCompare 2.14.beta.
