# Icons of the SLAM plugins in several styles.
#   python3 tools/make_icons.py <repo> [style]   -> writes the icons of one style into the plugins
#   python3 tools/make_icons.py <out_dir> --preview -> preview sheet of all styles (light + dark toolbar)
# styles: tile (coloured tile, white drawing), line (transparent, coloured drawing),
#         cloud (transparent, drawing made of points + solid vector accent), dark (dark tile, coloured drawing)
import math, os, random, sys
from PIL import Image, ImageDraw, ImageFont

S = 4; N = 64; W = N * S
GROUPS = {'proc': (41, 98, 184), 'vec': (214, 110, 22), 'tree': (46, 140, 62), 'view': (120, 72, 170), 'check': (196, 48, 48)}
AMBER = (240, 180, 0)
FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf'
P = lambda pts: [(x * S, y * S) for x, y in pts]
LW = lambda w: max(1, int(w * S))
NONE = (0, 0, 0, 0)


def lighten(c, f):
    return tuple(int(v + (255 - v) * f) for v in c)


def darken(c, f):
    return tuple(int(v * (1 - f)) for v in c)


class Pal:
    pass


def palette(style, g):
    c = GROUPS[g]; p = Pal()
    if style == 'tile':
        p.F = (255, 255, 255, 255); p.S = (255, 255, 255, 115); p.A = AMBER + (255,); p.P = (255, 255, 255, 255); p.T = c + (255,)
    elif style == 'dark':
        f = lighten(c, 0.35)
        p.F = f + (255,); p.S = f + (95,); p.A = AMBER + (255,); p.P = f + (60,); p.T = f + (255,)
    else:  # line / cloud: transparent
        f = lighten(c, 0.08)  # still dark enough on a light toolbar, readable on a dark one
        acc = (30, 120, 220) if g == 'vec' else (235, 150, 0)
        p.F = f + (255,); p.S = f + (80,); p.A = acc + (255,); p.P = f + (45,); p.T = f + (255,)
    return p


# ------------------------------------------------------------------ drawing helpers
def arrow(d, x0, y0, x1, y1, col, w=3, h=6):
    d.line(P([(x0, y0), (x1, y1)]), fill=col, width=LW(w))
    a = math.atan2(y1 - y0, x1 - x0)
    d.polygon(P([(x1 + h * math.cos(a), y1 + h * math.sin(a)), (x1 + h * math.cos(a + 2.3), y1 + h * math.sin(a + 2.3)),
                 (x1 + h * math.cos(a - 2.3), y1 + h * math.sin(a - 2.3))]), fill=col)


def dots(d, pts, col, r=2.2):
    for x, y in pts:
        d.ellipse(P([(x - r, y - r), (x + r, y + r)]), fill=col)


def tree(d, cx, cy, col, s=1.0):
    d.rectangle(P([(cx - 2 * s, cy + 6 * s), (cx + 2 * s, cy + 18 * s)]), fill=col)
    d.ellipse(P([(cx - 13 * s, cy - 16 * s), (cx + 13 * s, cy + 9 * s)]), fill=col)


def text(d, x, y, t, size, col):
    d.text((x * S, y * S), t, font=ImageFont.truetype(FONT, size * S), fill=col, anchor='mm')


# ------------------------------------------------------------------ glyphs (64 x 64 units)
def g_normals(d, c):
    pts = [(x, 46 - 12 * math.sin((x - 8) / 48 * math.pi)) for x in range(8, 57, 2)]
    d.line(P(pts), fill=c.F, width=LW(3.5))
    for x in (12, 22, 32, 42, 52):
        y = 46 - 12 * math.sin((x - 8) / 48 * math.pi)
        dy = -12 * math.cos((x - 8) / 48 * math.pi) * math.pi / 48
        l = math.hypot(dy, -1)
        arrow(d, x, y, x + 15 * dy / l, y - 15 / l, c.A, 2.5, 5)


def g_ground(d, c):
    d.polygon(P([(6, 46), (20, 38), (32, 43), (44, 34), (58, 39), (58, 58), (6, 58)]), fill=c.S)
    d.line(P([(6, 46), (20, 38), (32, 43), (44, 34), (58, 39)]), fill=c.A, width=LW(4))
    dots(d, [(14, 28), (24, 20), (31, 30), (41, 15), (49, 24), (19, 10), (54, 12), (36, 22), (10, 18)], c.F, 2.2)


def g_ghosts(d, c):
    d.rectangle(P([(29, 6), (35, 58)]), fill=c.A)

    def ghost(x, col):
        d.pieslice(P([(x - 10, 12), (x + 10, 32)]), 180, 360, fill=col)
        d.rectangle(P([(x - 10, 22), (x + 10, 42)]), fill=col)
        for k in range(3):
            d.polygon(P([(x - 10 + 7 * k, 42), (x - 6.5 + 7 * k, 48), (x - 3 + 7 * k, 42)]), fill=col)
    ghost(16, c.F)
    ghost(48, c.S)


def g_edge(d, c):
    d.polygon(P([(32, 8), (56, 20), (32, 32), (8, 20)]), fill=c.S)
    d.polygon(P([(8, 20), (32, 32), (32, 58), (8, 45)]), fill=c.S)
    d.polygon(P([(56, 20), (32, 32), (32, 58), (56, 45)]), fill=c.S)
    d.line(P([(8, 20), (32, 8), (56, 20), (56, 45), (32, 58), (8, 45), (8, 20)]), fill=c.F, width=LW(2.5))
    d.line(P([(8, 20), (32, 32), (56, 20)]), fill=c.A, width=LW(4))
    d.line(P([(32, 32), (32, 58)]), fill=c.A, width=LW(4))


def g_line(d, c):
    # kerb in perspective: two edges, traced line along the foot
    d.polygon(P([(4, 50), (40, 14), (50, 18), (16, 56)]), fill=c.S)
    d.line(P([(4, 50), (40, 14)]), fill=c.F, width=LW(2.5))
    d.line(P([(16, 56), (50, 18)]), fill=c.A, width=LW(4))
    arrow(d, 44, 25, 57, 11, c.A, 3.5, 7)
    d.line(P([(8, 8), (8, 20), (15, 20), (15, 13), (27, 13)]), fill=c.F, width=LW(3))


def g_line_v2(d, c):
    # the traced kerb with the step points along it and a "V2" mark
    d.polygon(P([(4, 50), (40, 14), (50, 18), (16, 56)]), fill=c.S)
    d.line(P([(4, 50), (40, 14)]), fill=c.F, width=LW(2.5))
    d.line(P([(16, 56), (50, 18)]), fill=c.A, width=LW(4))
    dots(d, [(16, 56), (27, 44), (35, 35), (40, 29.5), (43, 26)], c.F, 3.0)
    arrow(d, 44, 25, 57, 11, c.A, 3.5, 7)
    text(d, 14, 11, 'V2', 20, c.F)


def g_mark_v2(d, c):
    # a dashed road marking with the traced axis and a "V2" mark
    d.polygon(P([(2, 60), (62, 60), (62, 34), (2, 34)]), fill=c.S)
    for x0 in (4, 26, 48):
        d.rectangle(P([(x0, 44), (x0 + 13, 50)]), fill=c.F)
    d.line(P([(4, 47), (60, 47)]), fill=c.A, width=LW(2.5))
    dots(d, [(4, 47), (17, 47), (26, 47), (39, 47), (48, 47), (61, 47)], c.A, 2.6)
    text(d, 32, 16, 'V2', 22, c.F)


def g_brush(d, c):
    # a wide highlighter stroke with the exact thin line in it, and the pen that drew it
    pts = [(6, 52), (18, 45), (30, 43), (44, 36)]
    d.line(P(pts), fill=c.S, width=LW(15), joint='curve')
    dots(d, [pts[0], pts[-1]], c.S, 7.5) if len(c.S) == 4 and c.S[3] == 255 else None
    d.line(P(pts), fill=c.A, width=LW(3.5), joint='curve')
    d.polygon(P([(40, 31), (49, 38), (45, 41), (37, 37)]), fill=c.A)
    d.polygon(P([(41, 27), (53, 35), (62, 13), (52, 6)]), fill=c.F)


def g_wire_v2(d, c):
    # two poles with a sagging contact wire and its messenger, a "V2" mark
    d.line(P([(8, 60), (8, 18)]), fill=c.F, width=LW(3.5))
    d.line(P([(56, 60), (56, 18)]), fill=c.F, width=LW(3.5))
    d.line(P([(8, 22), (20, 22)]), fill=c.F, width=LW(2.5))
    d.line(P([(56, 22), (44, 22)]), fill=c.F, width=LW(2.5))
    pts = [(8 + 48 * t / 20.0, 24 + 9 * math.sin(math.pi * t / 20.0)) for t in range(21)]
    d.line(P(pts), fill=c.S, width=LW(2.5))
    d.line(P([(8, 38), (56, 38)]), fill=c.A, width=LW(3))
    for x in (20, 32, 44):
        d.line(P([(x, 24 + 9 * math.sin(math.pi * (x - 8) / 48.0)), (x, 38)]), fill=c.S, width=LW(1.5))
    dots(d, [(8, 38), (20, 38), (32, 38), (44, 38), (56, 38)], c.A, 2.6)
    text(d, 32, 10, 'V2', 18, c.F)


def g_pipe(d, c):
    d.polygon(P([(18, 14), (46, 14), (42, 52), (22, 52)]), fill=c.S)
    d.line(P([(18, 14), (22, 52)]), fill=c.F, width=LW(3))
    d.line(P([(46, 14), (42, 52)]), fill=c.F, width=LW(3))
    d.ellipse(P([(18, 8), (46, 20)]), outline=c.F, width=LW(3))
    d.arc(P([(22, 47), (42, 57)]), 0, 180, fill=c.F, width=LW(3))
    d.line(P([(32, 4), (32, 60)]), fill=c.A, width=LW(2.5))


def g_dev(d, c):
    cols = [(60, 90, 230), (90, 170, 250), (120, 220, 120), (250, 220, 70), (240, 120, 50), (220, 40, 40)]
    for i in range(4):
        for j in range(4):
            v = (i * 1.3 + j * 0.9 + (i * j) % 3) / 9.0
            x0 = 8 + 12 * i; y0 = 8 + 12 * j
            fill = cols[min(5, int(v * 6))] + (255,) if getattr(c, 'heat', True) else c.F
            d.rounded_rectangle(P([(x0, y0), (x0 + 11, y0 + 11)]), radius=S * 2, fill=fill)
    d.rounded_rectangle(P([(6, 6), (58, 58)]), radius=S * 4, outline=c.F, width=LW(2.5))


def g_clip(d, c):
    d.rectangle(P([(8, 23), (56, 41)]), fill=c.S)
    dots(d, [(14, 32), (22, 28), (29, 36), (37, 30), (45, 35), (51, 27)], c.F, 2.4)
    dots(d, [(17, 12), (33, 9), (47, 53), (22, 54), (50, 14)], c.S, 1.8)
    d.line(P([(4, 23), (60, 23)]), fill=c.A, width=LW(3.5))
    d.line(P([(4, 41), (60, 41)]), fill=c.A, width=LW(3.5))


def g_shapeclip(d, c):
    dots(d, [(9, 14), (14, 50), (56, 30), (53, 55), (34, 7), (8, 32)], c.S, 1.8)
    ring = [(17, 22), (38, 13), (51, 32), (39, 51), (20, 44)]
    d.polygon(P(ring), fill=c.S)
    dots(d, [(25, 27), (35, 22), (42, 31), (31, 35), (38, 42), (25, 39)], c.F, 2.6)
    d.line(P(ring + ring[:2]), fill=c.A, width=LW(3.5), joint='curve')
    dots(d, ring, c.A, 3.4)


def page(d, c, x0=14, y0=6, x1=50, y1=58):
    d.polygon(P([(x0, y0), (x1 - 10, y0), (x1, y0 + 10), (x1, y1), (x0, y1)]), fill=c.P, outline=c.F, width=LW(2.5))
    d.line(P([(x1 - 10, y0), (x1 - 10, y0 + 10), (x1, y0 + 10)]), fill=c.F, width=LW(2))


def g_dxf(d, c):
    page(d, c)
    d.line(P([(19, 26), (30, 18), (44, 27)]), fill=c.A, width=LW(3))
    text(d, 32, 44, 'DXF', 11, c.T)


def g_treeseg(d, c):
    tree(d, 21, 27, c.F, 0.85)
    tree(d, 44, 25, c.S, 0.85)
    d.rectangle(P([(7, 8), (35, 56)]), outline=c.A, width=LW(2.5))


def g_tree_export(d, c):
    tree(d, 20, 26, c.F, 0.85)
    page(d, c, 36, 16, 58, 50)
    text(d, 47, 37, 'CSV', 6, c.T)
    arrow(d, 26, 54, 40, 56, c.A, 2.5, 5)


def g_tree_edit(d, c):
    tree(d, 24, 26, c.F, 0.85)
    d.polygon(P([(40, 54), (35, 58), (36, 51), (51, 31), (56, 35)]), fill=c.A)


def g_batch(d, c):
    for k, col in ((0, c.S), (1, c.S), (2, c.F)):
        x = 10 + k * 8; y = 8 + k * 8
        d.rounded_rectangle(P([(x, y), (x + 30, y + 30)]), radius=4 * S, outline=col, width=LW(2.5), fill=c.P if k == 2 else None)
    tree(d, 41, 38, c.A, 0.55)


def g_xray(d, c):
    d.polygon(P([(10, 54), (10, 24), (32, 8), (54, 24), (54, 54)]), fill=c.S, outline=c.F, width=LW(3))
    for seg in ([(10, 24), (54, 24)], [(20, 38), (44, 38)], [(32, 24), (32, 54)]):
        d.line(P(seg), fill=c.F, width=LW(1.5))
    text(d, 32, 44, 'X', 15, c.A)


def g_xray_export(d, c):
    d.rectangle(P([(6, 8), (46, 44)]), fill=c.S, outline=c.F, width=LW(2.5))
    for k in range(1, 3):
        d.line(P([(6, 8 + 12 * k), (46, 8 + 12 * k)]), fill=c.F, width=LW(1))
        d.line(P([(6 + 13.3 * k, 8), (6 + 13.3 * k, 44)]), fill=c.F, width=LW(1))
    arrow(d, 34, 38, 52, 55, c.A, 3.5, 7)


def g_gcp(d, c):
    cx, cy, r = 32, 32, 20
    d.rectangle(P([(cx - r, cy - r), (cx, cy)]), fill=c.F)
    d.rectangle(P([(cx, cy), (cx + r, cy + r)]), fill=c.F)
    d.rectangle(P([(cx, cy - r), (cx + r, cy)]), fill=c.S)
    d.rectangle(P([(cx - r, cy), (cx, cy + r)]), fill=c.S)
    d.rectangle(P([(cx - r, cy - r), (cx + r, cy + r)]), outline=c.F, width=LW(2))
    d.line(P([(cx, 4), (cx, 60)]), fill=c.A, width=LW(2))
    d.line(P([(4, cy), (60, cy)]), fill=c.A, width=LW(2))
    d.ellipse(P([(cx - 4, cy - 4), (cx + 4, cy + 4)]), outline=c.A, width=LW(2))


# ------------------------------------------------------------------ redesigned glyphs (2. 12.)
def g_ground_house(d, c):
    # terrain with a house standing on it, points of the cloud above
    d.polygon(P([(3, 49), (16, 44), (27, 46), (58, 44), (61, 45), (61, 61), (3, 61)]), fill=c.S)
    d.polygon(P([(27, 46), (27, 24), (43, 9), (59, 24), (59, 44)]), fill=c.P, outline=c.F, width=LW(3))
    d.rectangle(P([(39, 32), (47, 45)]), fill=c.F)
    d.line(P([(3, 49), (16, 44), (27, 46), (59, 44), (61, 45)]), fill=c.A, width=LW(4.5))
    dots(d, [(7, 32), (14, 24), (20, 35), (9, 15), (21, 12), (18, 26)], c.F, 2.4)


def plan(d, c, x0, y0, x1, y1, col, w=3):
    # floor plan: outer walls + inner walls with door gaps
    d.rectangle(P([(x0, y0), (x1, y1)]), outline=col, width=LW(w))
    mx = x0 + (x1 - x0) * 0.45; my = y0 + (y1 - y0) * 0.55
    d.line(P([(mx, y0), (mx, my - 5)]), fill=col, width=LW(w * 0.8))
    d.line(P([(mx, my + 3), (mx, y1)]), fill=col, width=LW(w * 0.8))
    d.line(P([(x0, my), (mx - 6, my)]), fill=col, width=LW(w * 0.8))
    d.line(P([(mx, my), (x1 - 7, my)]), fill=col, width=LW(w * 0.8))


def g_xray_film(d, c):
    # X-ray 1: the building seen through from above, walls glowing on a film
    d.rounded_rectangle(P([(5, 5), (59, 59)]), radius=6 * S, fill=c.S, outline=c.F, width=LW(2.5))
    plan(d, c, 13, 14, 51, 50, c.A, 3.2)
    dots(d, [(20, 22), (24, 40), (40, 24), (46, 42), (30, 30)], c.F, 1.4)


def g_xray_layers(d, c):
    # X-ray 2: floors stacked, the walls seen through all of them
    for k, col in ((2, c.S), (1, c.S), (0, c.P)):
        y = 14 + k * 12
        d.polygon(P([(6, y + 10), (32, y), (58, y + 10), (32, y + 20)]), fill=col, outline=c.F, width=LW(2))
    d.line(P([(19, 19), (19, 43)]), fill=c.A, width=LW(3))
    d.line(P([(45, 19), (45, 43)]), fill=c.A, width=LW(3))
    d.line(P([(19, 19), (32, 24), (45, 19)]), fill=c.A, width=LW(3))


def g_xray_export_pin(d, c):
    # export 1: plan image + map pin = georeferenced raster
    d.rectangle(P([(5, 10), (47, 52)]), fill=c.S, outline=c.F, width=LW(2.5))
    plan(d, c, 11, 16, 41, 46, c.F, 2.3)
    d.pieslice(P([(40, 26), (60, 46)]), 180, 360, fill=c.A)
    d.polygon(P([(40, 36), (60, 36), (50, 58)]), fill=c.A)
    d.ellipse(P([(46, 32), (54, 40)]), fill=c.P if c.P[3] > 200 else (255, 255, 255, 255))


def g_xray_export_tiles(d, c):
    # export 2: the plan cut into raster tiles + arrow out
    for i in range(2):
        for j in range(2):
            x0 = 5 + i * 21; y0 = 5 + j * 21
            d.rectangle(P([(x0, y0), (x0 + 19, y0 + 19)]), fill=c.S, outline=c.F, width=LW(2))
    plan(d, c, 10, 10, 38, 38, c.F, 2)
    arrow(d, 38, 38, 55, 55, c.A, 4, 8)


def g_pipe_elbow(d, c):
    # pipe with an elbow + a square column
    d.rectangle(P([(6, 8), (20, 44)]), fill=c.S, outline=c.F, width=LW(2.5))
    d.pieslice(P([(6, 30), (34, 58)]), 90, 180, fill=c.S, outline=c.F, width=LW(2.5))
    d.rectangle(P([(20, 44), (40, 58)]), fill=c.S, outline=c.F, width=LW(2.5))
    d.line(P([(13, 6), (13, 44)]), fill=c.A, width=LW(2))
    d.arc(P([(13, 37), (27, 51)]), 90, 180, fill=c.A, width=LW(2))
    d.line(P([(20, 51), (42, 51)]), fill=c.A, width=LW(2))
    # square column (isometric)
    d.polygon(P([(44, 12), (52, 8), (60, 12), (52, 16)]), fill=c.P, outline=c.F, width=LW(2))
    d.polygon(P([(44, 12), (52, 16), (52, 50), (44, 46)]), fill=c.S, outline=c.F, width=LW(2))
    d.polygon(P([(60, 12), (52, 16), (52, 50), (60, 46)]), fill=c.S, outline=c.F, width=LW(2))


def g_columns(d, c):
    # round (tapering) column + square column, axes as the result
    d.polygon(P([(8, 12), (28, 12), (25, 52), (11, 52)]), fill=c.S)
    d.line(P([(8, 12), (11, 52)]), fill=c.F, width=LW(2.5))
    d.line(P([(28, 12), (25, 52)]), fill=c.F, width=LW(2.5))
    d.ellipse(P([(8, 7), (28, 17)]), fill=c.P, outline=c.F, width=LW(2.5))
    d.arc(P([(11, 48), (25, 56)]), 0, 180, fill=c.F, width=LW(2.5))
    d.line(P([(18, 4), (18, 60)]), fill=c.A, width=LW(2.5))
    d.polygon(P([(36, 14), (46, 9), (56, 14), (46, 19)]), fill=c.P, outline=c.F, width=LW(2))
    d.polygon(P([(36, 14), (46, 19), (46, 56), (36, 51)]), fill=c.S, outline=c.F, width=LW(2))
    d.polygon(P([(56, 14), (46, 19), (46, 56), (56, 51)]), fill=c.S, outline=c.F, width=LW(2))
    d.line(P([(46, 4), (46, 60)]), fill=c.A, width=LW(2.5))


ALT = [
    ('Klasifikácia terénu – s domom', 'proc', g_ground_house),
    ('X-ray 1 – pôdorys „presvietený“', 'view', g_xray_film),
    ('X-ray 2 – podlažia nad sebou', 'view', g_xray_layers),
    ('Export X-ray 1 – obraz + špendlík', 'view', g_xray_export_pin),
    ('Export X-ray 2 – rastrové dlaždice', 'view', g_xray_export_tiles),
    ('Potrubia 1 – koleno + hranatý stĺp', 'vec', g_pipe_elbow),
    ('Potrubia 2 – okrúhly + hranatý stĺp', 'vec', g_columns),
]


def g_pano(d, c):
    # panoráma 2:1 (obzor, stĺp) s čiarou výkresu a výsekom pohľadu
    d.rectangle(P([(4, 14), (60, 42)]), fill=c.S, outline=c.F, width=LW(2.5))
    d.line(P([(4, 33), (16, 27), (26, 31), (38, 22), (50, 29), (60, 26)]), fill=c.F, width=LW(2))
    d.line(P([(44, 17), (44, 40)]), fill=c.F, width=LW(2))
    d.line(P([(8, 39), (30, 35), (56, 39)]), fill=c.A, width=LW(3))
    d.polygon(P([(32, 62), (20, 46), (44, 46)]), fill=c.F)


def g_intensity(d, c):
    # intenzita: nerovnaké stĺpce (prechody) -> šípka -> vyrovnané stĺpce
    for x, h in ((6, 30), (13, 14), (20, 38), (27, 20)):
        d.rectangle(P([(x, 52 - h), (x + 5, 52)]), fill=c.S, outline=c.F, width=LW(1.5))
    arrow(d, 33, 30, 41, 30, c.A, w=3, h=5)
    for x in (44, 51, 58):
        d.rectangle(P([(x - 1, 28), (x + 4, 52)]), fill=c.F)
    d.line(P([(4, 56), (61, 56)]), fill=c.F, width=LW(2))


def g_find(d, c):
    # one marked post and the same ones found in a row, one of them being drawn
    d.polygon(P([(4, 58), (60, 58), (60, 50), (4, 50)]), fill=c.S)
    for x, h, col in ((14, 34, c.A), (33, 30, c.F), (50, 26, c.F)):
        d.line(P([(x, 54), (x, 54 - h)]), fill=col, width=LW(4))
        d.ellipse(P([(x - 5, 49 - h), (x + 5, 59 - h)]), fill=col)
    d.ellipse(P([(3, 10), (25, 32)]), outline=c.A, width=LW(3))
    d.line(P([(28, 12), (52, 12)]), fill=c.A, width=LW(3))
    arrow(d, 44, 12, 58, 12, c.A, 3.5, 7)


ICONS = [  # path, group, glyph, label
    ('qSlamNormals/images/icon.png', 'proc', g_normals, 'SLAM normály'),
    ('qSlamGround/images/icon.png', 'proc', g_ground_house, 'Klasifikácia terénu'),
    ('qSlamIntensity/images/icon.png', 'proc', g_intensity, 'Normalizácia intenzity'),
    ('qGhostFilter/images/icon.png', 'check', g_ghosts, 'Ghosty'),
    ('qSlamVector/images/edge.png', 'vec', g_edge, 'Roviny a útvary'),
    ('qSlamVector/images/line.png', 'vec', g_line, 'Sledovanie línie'),
    ('qSlamVector/images/pipe.png', 'vec', g_pipe_elbow, 'Potrubia / stĺpy'),
    ('qSlamVector/images/dev.png', 'check', g_dev, 'Odchýlky od roviny'),
    ('qSlamVector/images/clip.png', 'view', g_clip, 'Orez výšky'),
    ('qSlamVector/images/shapeclip.png', 'view', g_shapeclip, 'Orez útvarom'),
    ('qSlamVector/images/dxf.png', 'vec', g_dxf, 'Export DXF'),
    ('qSlamTraceV2/images/icon.png', 'vec', g_line_v2, 'Sledovanie línií V2'),
    ('qSlamTraceV2/images/marking.png', 'vec', g_mark_v2, 'Vodorovné značenie V2'),
    ('qSlamBrush/images/icon.png', 'vec', g_brush, 'Zvýrazňovač'),
    ('qSlamTraceV2/images/wire.png', 'vec', g_wire_v2, 'Vedenie V2'),
    ('qSlamFind/images/icon.png', 'vec', g_find, 'Kreslenie podľa vzoru'),
    ('qTreeSeg/images/icon.png', 'tree', g_treeseg, 'Segmentácia stromov'),
    ('qTreeSeg/images/export.png', 'tree', g_tree_export, 'Export stromov'),
    ('qTreeSeg/images/edit.png', 'tree', g_tree_edit, 'Editor stromov'),
    ('qTreeSeg/images/batch.png', 'tree', g_batch, 'Dávkové spracovanie'),
    ('qXRay/images/icon.png', 'view', g_xray_film, 'X-ray'),
    ('qXRay/images/export.png', 'view', g_xray_export_pin, 'Export obrazu X-ray'),
    ('qSlamCheck/images/icon.png', 'check', g_gcp, 'Kontrola na GCP'),
    ('qSlamPano/images/icon.png', 'view', g_pano, 'Panorámy'),
]
STYLES = [('tile', 'A – farebná dlaždica'), ('line', 'B – priehľadné, farebná kresba'),
          ('cloud', 'C – priehľadné, kresba z bodov'), ('dark', 'D – tmavá dlaždica, farebná kresba')]


def render(style, group, glyph):
    if style in ('tile', 'dark'):
        bg = GROUPS[group] if style == 'tile' else (40, 44, 52)
        im = Image.new('RGB', (W, W), bg)
        d = ImageDraw.Draw(im, 'RGBA')
        if style == 'tile':
            top = lighten(bg, 0.12)
            d.rectangle([0, 0, W, W // 2], fill=top)
        glyph(d, palette(style, group))
        mask = Image.new('L', (W, W), 0)
        ImageDraw.Draw(mask).rounded_rectangle([2 * S, 2 * S, W - 2 * S, W - 2 * S], radius=12 * S, fill=255)
        out = im.convert('RGBA'); out.putalpha(mask)
        return out
    if style == 'line':
        im = Image.new('RGBA', (W, W), NONE)
        glyph(ImageDraw.Draw(im, 'RGBA'), palette(style, group))
        return im
    # cloud: main and soft parts become points, the accent stays solid
    p = palette('line', group)
    layers = {}
    for key in ('F', 'S', 'A'):
        q = Pal()
        for k in ('F', 'S', 'A', 'P', 'T'):
            setattr(q, k, NONE)
        setattr(q, key, (0, 0, 0, 255))
        q.heat = False
        if key == 'F':
            q.T = (0, 0, 0, 255); q.P = NONE
        lay = Image.new('RGBA', (W, W), NONE)
        glyph(ImageDraw.Draw(lay, 'RGBA'), q)
        layers[key] = lay.split()[3]
    im = Image.new('RGBA', (W, W), NONE)
    d = ImageDraw.Draw(im, 'RGBA')
    rnd = random.Random(7)
    col = lighten(GROUPS[group], 0.08)
    for key, step, rad, alpha in (('S', 3.4, 1.15, 120), ('F', 2.6, 1.3, 255)):
        m = layers[key]
        y = 1.0
        while y < N - 1:
            x = 1.0 + (0.5 * step if int(y / step) % 2 else 0)
            while x < N - 1:
                jx, jy = x + rnd.uniform(-0.5, 0.5), y + rnd.uniform(-0.5, 0.5)
                if m.getpixel((int(jx * S), int(jy * S))) > 128:
                    d.ellipse([(jx - rad) * S, (jy - rad) * S, (jx + rad) * S, (jy + rad) * S], fill=col + (alpha,))
                x += step
            y += step * 0.87
    acc = Image.new('RGBA', (W, W), p.A)
    acc.putalpha(layers['A'])
    return Image.alpha_composite(im, acc)


def small(im, n):
    return im.resize((n, n), Image.LANCZOS)


def preview(out_dir, items=None, name='icons_preview_variants.png'):
    items = items or [(lab, g, gl) for _, g, gl, lab in ICONS]
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 13)
    bold = ImageFont.truetype(FONT, 14)
    lab_w, col_w, row_h, head = 250, 260, 44, 56
    sheet = Image.new('RGB', (lab_w + col_w * len(STYLES), head + row_h * len(items) + 10), (255, 255, 255))
    sd = ImageDraw.Draw(sheet)
    for si, (st, sname) in enumerate(STYLES):
        x = lab_w + si * col_w
        sd.text((x + 8, 8), sname, font=bold, fill=(20, 20, 20))
        sd.text((x + 8, 30), 'svetlá lišta        tmavá lišta', font=font, fill=(110, 110, 110))
        sd.rectangle([x + 4, head - 4, x + 124, sheet.height - 6], fill=(240, 240, 240))
        sd.rectangle([x + 130, head - 4, x + 250, sheet.height - 6], fill=(45, 45, 48))
    for ri, (label, group, glyph) in enumerate(items):
        y = head + ri * row_h
        sd.text((10, y + 12), label, font=font, fill=(30, 30, 30))
        for si, (st, _) in enumerate(STYLES):
            x = lab_w + si * col_w
            im = render(st, group, glyph)
            for bx in (x + 10, x + 136):
                b32 = small(im, 32); b24 = small(im, 24)
                sheet.paste(b32, (bx, y + 4), b32)
                sheet.paste(b24, (bx + 44, y + 8), b24)
                b16 = small(im, 16)
                sheet.paste(b16, (bx + 78, y + 12), b16)
    p = os.path.join(out_dir, name)
    sheet.save(p)
    return p


if __name__ == '__main__':
    target = sys.argv[1]
    if len(sys.argv) > 2 and sys.argv[2] == '--preview':
        print(preview(target))
    elif len(sys.argv) > 2 and sys.argv[2] == '--big':
        # alternatives at 64 px in every style (light + dark), for a closer look
        cols = len(STYLES) * 2
        sheet = Image.new('RGB', (cols * 80 + 10, len(ALT) * 80 + 10), (255, 255, 255))
        for ri, (_, g, gl) in enumerate(ALT):
            for si, (st, _) in enumerate(STYLES):
                im = small(render(st, g, gl), 64)
                for k, bg in enumerate(((240, 240, 240), (45, 45, 48))):
                    x = 10 + (si * 2 + k) * 80; y = 10 + ri * 80
                    ImageDraw.Draw(sheet).rectangle([x - 6, y - 6, x + 70, y + 70], fill=bg)
                    sheet.paste(im, (x, y), im)
        sheet.save(os.path.join(target, 'icons_alt_big.png'))
    elif len(sys.argv) > 2 and sys.argv[2] == '--alt':
        print(preview(target, ALT, 'icons_preview_alt.png'))
    else:
        style = sys.argv[2] if len(sys.argv) > 2 else 'line'  # chosen 2. 12. 2026: B
        for path, group, glyph, _ in ICONS:
            p = os.path.join(target, path)
            os.makedirs(os.path.dirname(p), exist_ok=True)
            small(render(style, group, glyph), N).save(p)
        # the plugin icon of qSlamVector = its main tool
        small(render(style, 'vec', g_edge), N).save(os.path.join(target, 'qSlamVector/images/icon.png'))
        print(len(ICONS), 'icons,', style)
