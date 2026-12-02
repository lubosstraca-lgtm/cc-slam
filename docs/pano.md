# SLAM panorámy – plugin pre CloudCompare

Prehliadač panorám z OmniSLAM pozdĺž trajektórie, prepojený s 3D oknom. Do panorámy kreslí čiary
z CloudCompare: DXF výkresy (2D aj 3D), hrany a línie zo SLAM vektorizácie, výstupy TreeSegu. Časti čiar
za stenou alebo objektom zobrazí čiarkovane podľa mračna. Klikom do panorámy sa meria bod mračna.

## Inštalácia

Plugin je súčasťou balíka SLAM pluginov – návod na inštaláciu je v [README](../README.md)
(`QSLAMPANO_PLUGIN.dll`).

## Čo treba

Výstup OmniSLAM Mapper (napr. `R832PF…_LMRK1/output`):

| Súbor | Obsah |
|---|---|
| `output/camera.csv` | stanoviská panorám: index, timestamp, súbor, x, y, z, rot_x, rot_y, rot_z |
| `output/camera/*_pano.jpg` | ekvirektangulárne panorámy (2:1, napr. 5760 × 2880) |
| `output/*.laz` (voliteľne) | mračno v tom istom súradnicovom systéme – na zákryt čiar a meranie |

`output/original/camera_0.csv` (fisheye snímky jednej šošovky) sa **nepoužíva** – plugin na to upozorní.
Súradnice v `camera.csv` sú v tom istom systéme ako LAZ (napr. S-JTSK so zápornými súradnicami), takže DXF
v rovnakom systéme sedí bez transformácie.

## Použitie

1. Otvor mračno (nepovinné) a výkresy: *File → Open* → DXF (CloudCompare ho načíta ako polyline), alebo
   použi výsledky SLAM vektorizácie / TreeSegu, ktoré už v DB sú.
2. *SLAM → Panorámy → Prehliadač panorám* (aj v lište a paneli SLAM, alebo *Plugins → SLAM panorámy*) a vyber
   `output/camera.csv`.
   - V DB pribudne skupina **Panorámy – …** so stanoviskami (žlté body), trajektóriou panorám a oranžovým
     **výsekom smeru pohľadu**, ktorý sa v 3D otáča spolu s panorámou.
   - Mračno v DB sa automaticky **pripraví** (zaindexuje; pri 10 GB pár sekúnd). Iné mračno: vyber ho v
     zozname *Mračno* a stlač *Pripraviť*.
3. Okno je plávajúce, dá sa zadokovať ku ktorémukoľvek okraju CloudCompare.

### Ovládanie v panoráme

| Akcia | Čo robí |
|---|---|
| ťahanie myšou | rozhliadnutie (smer sa drží pri prechode na ďalšie stanovisko) |
| koliesko, `+` / `−` | zoom (zorné pole 8°–125°) |
| `←` / `→`, `PgUp` / `PgDn`, ◀ ▶ | predošlá / ďalšia panoráma v poradí záznamu |
| `↑` / `↓` | najbližšia panoráma vpred / vzad v smere pohľadu (do 40 m) |
| `A` `D` `W` `S`, `Home` | otočenie po 5°, vodorovný pohľad a zorné pole 80° |
| klik | **bod mračna** pod kurzorom: X Y Z do schránky a do konzoly, značka v panoráme |
| `Shift` + klik | **vzdialenosť** od predošlého bodu: šikmá, vodorovná, prevýšenie |
| dvojklik | prejsť na panorámu najbližšiu ku kliknutému bodu (natočenú naň) |
| pravé tlačidlo | kopírovať súradnice, pridať bod do CloudCompare (*Body z panorám*), zmazať značky, otvoriť JPG, obnoviť čiary |

**Klik v 3D → panoráma** (tlačidlo hore): klik na bod v 3D okne otvorí najbližšiu panorámu natočenú na ten
bod (pri výbere sa výška váži 3×, takže sa neotvorí stanovisko z iného podlažia).

### Čiary a body v panoráme

- **Čiary**: všetky *viditeľné* polyline v DB (zaškrtnuté v strome), vo farbe a hrúbke ako v 3D. Zmeny v DB
  (nový DXF, nové hrany, vypnutá vrstva) sa prejavia do 1–2 s. Kreslia sa do vzdialenosti **Dosah**.
- **Zákryt** (s pripraveným mračnom): časti čiar za stenou / objektom sú *čiarkovane* (alebo skryté, alebo
  plnou – voľba vedľa). Bod čiary je zakrytý, keď je lúč k nemu prerušený mračnom aj 30 cm nad ním – čiary na
  teréne a podlahe preto pri šikmom pohľade neblikajú; čiara zapustená pod terénom viac ako ~30 cm sa
  ukáže ako zakrytá.
- **Body mračna**: body premietnuté do panorámy vo farbách ako v 3D – RGB, alebo aktívne skalárne pole
  (napr. `Classification`, `HeightAboveGround`, `Ghost`). Rýchla kontrola klasifikácie a zarovnania.
- Meranie a body berú **najbližší bod mračna** v smere kliknutia (hĺbková mapa so 0,2° na bunku v dosahu).
  Na presné meranie zazoomuj.

## Presnosť a konvencia

Natočenie kamery z `camera.csv`: R = Rz(rot_z) · Ry(rot_y) · Rx(rot_x) (kamera → svet), stred panorámy
smeruje do −x kamery. Overené na zázname LMRK1 (R8, Insta360): korelácia farieb mračna a panorámy je
najvyššia pri nulovom dodatočnom pootočení (krok 0,25°), čiary zo stĺpov a terénu sedia na fotke.

1 px panorámy 5760 × 2880 ≈ 0,06° ≈ 1 cm na 10 m. Výsledná zhoda je limitovaná kalibráciou kamera ↔ LiDAR
a zošitím panorámy (dve šošovky) – na blízkych objektoch (do 2–3 m) býva na švíku posun pár cm.

Spodná tretina panorámy je nosič (auto, skener) – body a čiary terénu sa tam kreslia cez auto.

## Výkon

- Panoráma sa načíta na pozadí (≈ 0,2 s), susedné a panoráma vpred sa načítajú vopred; v pamäti je
  posledných 5 (≈ 90 MB každá).
- Index mračna: max. 60 mil. bodov (4 B / bod; pri väčšom mračne každý k-ty bod – na zákryt a meranie stačí).
- Hĺbková mapa pre stanovisko (body do *Dosahu*) sa počíta na pozadí pri každom prechode.

## Automatický test

Na Linuxe (Xvfb) sa dá celý plugin overiť v CloudCompare bez klikania – premenné prostredia:
`SLAMKIT_PANO_TEST="camera.csv;index;smer;sklon;zorné_pole;out.png"` (uhly v stupňoch, smer od osi +X proti
smeru hodín), voliteľne
`SLAMKIT_PANO_TEST_CLOUD` + `SLAMKIT_PANO_TEST_SHIFT` (testovacie mračno), `SLAMKIT_PANO_TEST_DXF`
(výkres) a `SLAMKIT_PANO_TEST_DOTS=1`. Uloží okno panorámy a 3D okno, do konzoly vypíše meranie bodu a
vzdialenosti. Overené na LMRK1 (panorámy 100, 101), CloudCompare 2.14.beta.
