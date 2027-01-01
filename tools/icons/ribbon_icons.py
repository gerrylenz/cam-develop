#!/usr/bin/env python3
"""Ribbon and browser icons of cam-develop in the SolidCraft icon style.

Generates assets/icons/ribbon/*.svg (dark-theme colours) and the Rust table
src/ui/ribbon_icon_files.rs:

    python3 -B tools/icons/ribbon_icons.py

Uses the SolidCraft icon authoring helpers and palette vendored in
third_party/icon_tools (MIT OR Apache-2.0, © SolidCraft
contributors). Every drawing here is cam-develop's own; shapes follow
SolidCraft's style rules: 64×64 view box, isometric grey part geometry
(passive roles), blue for the machining result / action (active roles), round
caps and joins, no text. Colours are the palette roles resolved to their
dark-theme values.
"""
import math
import os
import re
import sys
import tomllib

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
DESIGN = os.path.join(ROOT, 'third_party/icon_tools')
sys.path.insert(0, os.path.join(DESIGN, 'tools/author'))
from lib import Icon, Iso, INK, P1, P2, P3, A1, A2, A3, OW, AW, NW, GUIDE, poly, f, ell, rrect  # noqa: E402
from bases import arrow  # noqa: E402

OUT = os.path.join(ROOT, 'assets/icons/ribbon')
PAL = tomllib.load(open(os.path.join(DESIGN, 'palette.toml'), 'rb'))['roles']
LINE_DARK = PAL['line']['dark']
X_RED, Y_GREEN = '#d0574b', '#4fa35c'   # axis colours (as the viewport triad)

icons = {}


def body(svg):
    """Inner elements of an SVG document (no <svg>, no <title>)."""
    s = re.sub(r'^.*?<svg[^>]*>', '', svg, flags=re.S)
    s = re.sub(r'</svg>\s*$', '', s, flags=re.S)
    return re.sub(r'<title>.*?</title>', '', s, flags=re.S).strip()


def doc(title, inner):
    return ('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 64 64"><title>%s</title>%s</svg>'
            % (title, inner))


def svg_of(ic):
    return doc(ic.title, ''.join(ic.els))


_uid = [0]


def place(svg, x, y, s):
    """An icon's content scaled by s and moved to (x, y); ids made unique."""
    _uid[0] += 1
    inner = body(svg)
    for i in set(re.findall(r'id="([^"]+)"', inner)):
        n = '%s_%d' % (i, _uid[0])
        inner = inner.replace('id="%s"' % i, 'id="%s"' % n).replace('url(#%s)' % i, 'url(#%s)' % n)
    return '<g transform="translate(%s %s) scale(%s)">%s</g>' % (f(x), f(y), f(s), inner)


def badge(base, mark, title):
    """Base icon (slightly smaller, top-left) with a mark at the lower right."""
    return doc(title, place(base, 0, 0, 0.86) + place(mark, 30, 30, 0.53))


def add(name, svg):
    icons[name] = svg


def box(sx=30, sy=30, sz=12, size=54):
    return Iso().fit([(x, y, z) for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (0, sz)],
                     size, size)


ACTIVE = (A1, A2, A3)

# ---------------------------------------------------------------- marks ----


def mark_arrow(direction):
    ic = Icon('arrow')
    a, b = ((14, 32), (52, 32)) if direction > 0 else ((50, 32), (12, 32))
    arrow(ic, a, b, A3, length=16, width=24)
    return svg_of(ic)


def mark_plus():
    ic = Icon('plus')
    ic.ring(32, 32, 26, A3, OW, fill=A2)
    ic.stroke(poly([(18, 32), (46, 32)], False), LINE_DARK, NW * 1.2)
    ic.stroke(poly([(32, 18), (32, 46)], False), LINE_DARK, NW * 1.2)
    return svg_of(ic)


def mark_minus():
    ic = Icon('minus')
    ic.ring(32, 32, 26, A3, OW, fill=A2)
    ic.stroke(poly([(18, 32), (46, 32)], False), LINE_DARK, NW * 1.2)
    return svg_of(ic)


def axes(ic, o, k=1.0, w=AW):
    """Small coordinate triad at screen point o (X red, Y green, Z blue)."""
    pr = Iso(k, o[0], o[1])
    for (d, c) in (((14, 0, 0), X_RED), ((0, 14, 0), Y_GREEN), ((0, 0, 14), A3)):
        ic.stroke(poly([pr.p(0, 0, 0), pr.p(*d)], False), c, w)
    ic.dot(o[0], o[1], 3.2 * k, LINE_DARK)


def mark_origin():
    ic = Icon('origin')
    axes(ic, (26, 40), 1.5, NW)
    return svg_of(ic)


def mark_spark():
    ic = Icon('spark')
    star = []
    for k in range(8):
        r = 26 if k % 2 == 0 else 9
        a = math.radians(k * 45 - 90)
        star.append((32 + r * math.cos(a), 32 + r * math.sin(a)))
    ic.fill(poly(star), A2)
    ic.stroke(poly(star), A3, OW)
    return svg_of(ic)


def mark_box():
    ic = Icon('box')
    pr = box(24, 24, 18, 50)
    pr.box(ic, -12, -12, 0, 12, 12, 18, ACTIVE, ink=A3)
    return svg_of(ic)


def mark_path():
    ic = Icon('path')
    ic.stroke(poly([(8, 14), (56, 14), (56, 32), (8, 32), (8, 50), (44, 50)], False), A3, NW)
    arrow(ic, (40, 50), (58, 50), A3, length=12, width=16)
    return svg_of(ic)



# ------------------------------------------- own base drawings (no copies) ----
# Everything below is drawn for cam-develop; nothing is taken from SolidCraft's
# finished icons — only its authoring helpers, palette and style rules.


def flat(name, title, fn):
    ic = Icon(name, title); fn(ic); return svg_of(ic)


def _trash(ic):
    ic.stroke('M18 22L46 22L43 54L21 54Z', INK, OW, fill=P2)
    ic.stroke('M12 16L52 16L52 22L12 22Z', INK, OW, fill=P3)
    ic.stroke('M26 16L26 10L38 10L38 16', INK, OW)
    for x in (27, 32, 37):
        ic.stroke(poly([(x, 28), (x, 48)], False), P1, OW)


TRASH = flat('trash', 'Löschen', _trash)


def _magnifier(ic):
    ic.ring(27, 27, 16, LINE_DARK, NW)
    ic.stroke(poly([(39, 39), (54, 54)], False), LINE_DARK, NW * 1.2)


ZOOM = flat('zoom', 'Zoom', _magnifier)


def _tray(ic, up):
    ic.stroke('M10 38L10 52L54 52L54 38', LINE_DARK, NW)
    if up:
        ic.stroke(poly([(32, 42), (32, 16)], False), A3, NW)
        ic.stroke(poly([(22, 24), (32, 12), (42, 24)], False), A3, NW)
    else:
        ic.stroke(poly([(32, 10), (32, 38)], False), A3, NW)
        ic.stroke(poly([(22, 30), (32, 42), (42, 30)], False), A3, NW)


EXPORT = flat('export', 'Export', lambda ic: _tray(ic, True))
IMPORT = flat('import', 'Import', lambda ic: _tray(ic, False))


def _stop(ic):
    pts = [(32 + 22 * math.cos(math.radians(22.5 + 45 * k)), 32 + 22 * math.sin(math.radians(22.5 + 45 * k)))
           for k in range(8)]
    ic.stroke(poly(pts), INK, OW, fill=A2)
    ic.stroke(poly([(22, 32), (42, 32)], False), LINE_DARK, NW)


STOP = flat('stop', 'Halt', _stop)


def _eye(ic):
    ic.stroke('M6 32Q32 6 58 32Q32 58 6 32Z', LINE_DARK, NW * 0.8)
    ic.ring(32, 32, 8, A3, OW, fill=A2)


EYE = flat('eye', 'Anzeigen', _eye)


def _interference(ic):
    pr = box(40, 40, 20, 56)
    pr.box(ic, -18, -6, 0, 2, 14, 16)
    pr.box(ic, -2, -16, 4, 18, 4, 20)
    pr.box(ic, -2, -6, 4, 2, 4, 16, ACTIVE, ink=A3)


INTERF = flat('interference', 'Kollision', _interference)


def _report(ic):
    ic.stroke(rrect(14, 6, 50, 58, 5), INK, OW, fill=P1)
    for y in (18, 26, 34):
        ic.stroke(poly([(21, y), (43, y)], False), P3, OW * 1.4)
    ic.stroke(poly([(21, 44), (30, 52), (44, 40)], False), A3, AW)


DOC_CHECK = flat('report', 'Bericht', _report)

# ------------------------------------------------------- base drawings ----


def tool_icon():
    """End mill: grey shank, blue fluted cutter."""
    ic = Icon('tool', 'Werkzeug')
    from lib import cylinder
    cylinder(ic, 32, 8, 11, 22, (P1, P2, P3))
    cylinder(ic, 32, 30, 11, 22, ACTIVE, top=False)
    for y in (36, 46):
        ic.stroke('M21 %sL43 %s' % (f(y + 5), f(y - 4)), INK, OW)
    return svg_of(ic)


def part_block(ic, pr, z1=12):
    pr.box(ic, -15, -15, 0, 15, 15, z1)


# --------------------------------------------------------- strategies ----

ic = Icon('strat_face', 'Planfräsen'); pr = box(30, 30, 10)
pr.box(ic, -15, -15, 0, 15, 15, 7)
pr.box(ic, -15, -15, 7, 15, 15, 10, ACTIVE, ink=A3)
zz = []
for i, y in enumerate((-10, 0, 10)):
    a, b = (-10, y, 10), (10, y, 10)
    zz += [a, b] if i % 2 == 0 else [b, a]
ic.stroke(poly([pr.p(*q) for q in zz], False), LINE_DARK, AW * 0.75)
add('strat_face', svg_of(ic))

ic = Icon('strat_stock', 'Stock-Räumen'); pr = box(30, 30, 22)
pr.box(ic, -15, -15, 0, 15, 15, 10)
pr.box(ic, -15, -15, 13, 15, 15, 22, ACTIVE, ink=A3)
add('strat_stock', svg_of(ic))

# 3D roughing: levels over one feature of the block / around the whole part.
ic = Icon('strat_rough_feature', '3D-Schruppen Feature'); pr = box(30, 30, 22)
pr.box(ic, -15, -15, 0, 15, 15, 9)
pr.box(ic, -8, -8, 9, 8, 8, 14, ACTIVE, ink=A3)
pr.box(ic, -4, -4, 14, 4, 4, 19, ACTIVE, ink=A3)
add('strat_rough_feature', svg_of(ic))

ic = Icon('strat_rough_part', '3D-Schruppen Teil'); pr = box(30, 30, 22)
pr.box(ic, -15, -15, 0, 15, 15, 7, ACTIVE, ink=A3)
pr.box(ic, -10.5, -10.5, 7, 10.5, 10.5, 14, ACTIVE, ink=A3)
pr.box(ic, -6, -6, 14, 6, 6, 21)
add('strat_rough_part', svg_of(ic))

# Stufenfräsen: a slanted face cut in stairs (horizontal levels).
ic = Icon('strat_steps', 'Stufenfräsen'); pr = box(30, 30, 22)
pr.box(ic, -15, -15, 0, 15, 15, 6)
pr.box(ic, -15, -15, 6, 7, 15, 11, ACTIVE, ink=A3)
pr.box(ic, -15, -15, 11, -1, 15, 16, ACTIVE, ink=A3)
pr.box(ic, -15, -15, 16, -9, 15, 21, ACTIVE, ink=A3)
add('strat_steps', svg_of(ic))

# V-Carving: a V groove whose depth follows its width (block cut along x).
ic = Icon('strat_vcarve', 'V-Carving'); pr = box(30, 30, 12)
pr.box(ic, -15, -15, 0, 15, -7, 12)
pr.box(ic, -15, -7, 0, 15, 7, 3, detail=False)
for q in [((-15, -7, 12), (15, -7, 12), (15, 0, 3), (-15, 0, 3))]:
    d = pr.poly(*q)
    ic.fill(d, A1); ic.stroke(d, INK, OW)
for q in [((15, -7, 3), (15, 0, 3), (15, -7, 12)), ((15, 0, 3), (15, 7, 3), (15, 7, 12))]:
    d = pr.poly(*q)
    ic.fill(d, P3); ic.stroke(d, INK, OW)
pr.box(ic, -15, 7, 0, 15, 15, 12)
ic.stroke(poly([pr.p(-12, 0, 3), pr.p(12, 0, 3)], False), A3, AW)
add('strat_vcarve', svg_of(ic))
# Gravurvorlage laden: the V groove with a plus (a drawing laid on).
add('engrave_template', badge(svg_of(ic), mark_plus(), 'Gravurvorlage laden'))

ic = Icon('strat_pocket', 'Tasche'); pr = box(30, 30, 12)
pr.extrude(ic, [[(-15, -15), (15, -15), (15, 15), (-15, 15)], [(-8, -8), (8, -8), (8, 8), (-8, 8)]], 0, 12)
ic.fill(pr.poly((-8, -8, 4), (8, -8, 4), (8, 8, 4), (-8, 8, 4)), A1)
ic.fill(pr.poly((-8, -8, 12), (-8, 8, 12), (-8, 8, 4), (-8, -8, 4)), A2)
ic.fill(pr.poly((-8, -8, 12), (8, -8, 12), (8, -8, 4), (-8, -8, 4)), A3)
ic.stroke(poly([pr.p(-8, 8, 4), pr.p(-8, -8, 4), pr.p(8, -8, 4)], False), INK, OW)
ic.stroke(poly([pr.p(-8, -8, 4), pr.p(-8, -8, 12)], False), INK, OW)
ic.stroke(pr.poly((-8, -8, 12), (8, -8, 12), (8, 8, 12), (-8, 8, 12)), INK, OW)
add('strat_pocket', svg_of(ic))

# Ecken nacharbeiten: a pocket, the way of the small cutter in its corners.
ic = Icon('strat_corners', 'Ecken nacharbeiten'); pr = box(30, 30, 12)
pr.extrude(ic, [[(-15, -15), (15, -15), (15, 15), (-15, 15)], [(-10, -10), (10, -10), (10, 10), (-10, 10)]], 0, 12)
ic.fill(pr.poly((-10, -10, 7), (10, -10, 7), (10, 10, 7), (-10, 10, 7)), P1)
ic.fill(pr.poly((-10, -10, 12), (-10, 10, 12), (-10, 10, 7), (-10, -10, 7)), P2)
ic.fill(pr.poly((-10, -10, 12), (10, -10, 12), (10, -10, 7), (-10, -10, 7)), P3)
ic.stroke(pr.poly((-10, -10, 12), (10, -10, 12), (10, 10, 12), (-10, 10, 12)), INK, OW)
for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1)):
    ic.stroke(poly([pr.p(10 * sx, 3 * sy, 12), pr.p(10 * sx, 10 * sy, 12), pr.p(3 * sx, 10 * sy, 12)], False), A3, AW * 1.3)
add('strat_corners', svg_of(ic))

ic = Icon('strat_adaptive', 'Adaptives Räumen'); pr = box(30, 30, 10)
pr.box(ic, -15, -15, 0, 15, 15, 10)
pts = []
for k in range(0, 721, 8):
    t = math.radians(k)
    x = -9 + 18 * k / 720 + 4.2 * math.cos(t)
    y = 4.2 * math.sin(t)
    pts.append(pr.p(x, y, 10))
ic.stroke(poly(pts, False), A3, AW * 0.8)
add('strat_adaptive', svg_of(ic))

ic = Icon('strat_contour', 'Konturfräsen'); pr = box(34, 34, 12)
pr.box(ic, -11, -11, 0, 11, 11, 12)
o = 16
ic.stroke(poly([pr.p(*q) for q in [(o, -o, 4), (o, o, 4), (-o, o, 4), (-o, -2, 4)]], False), A3, AW)
arrow(ic, pr.p(-o, 4, 4), pr.p(-o, -6, 4), A3, length=8, width=10)
add('strat_contour', svg_of(ic))

ic = Icon('laser', 'Laserschneiden'); pr = box(38, 38, 34)
pr.box(ic, -19, -19, 0, 19, 19, 5)
ic.stroke(poly([pr.p(-13, 0, 5), pr.p(0, 0, 5)], False), A3, AW)
hx, hy = pr.p(0, 0, 5)
ic.stroke(poly([(hx, hy), (hx, hy - 12)], False), A3, AW)
q = poly([(hx - 3, hy - 12), (hx + 3, hy - 12), (hx + 8, hy - 20), (hx + 8, hy - 32), (hx - 8, hy - 32), (hx - 8, hy - 20)])
ic.fill(q, P2); ic.stroke(q, INK, OW)
ic.dot(hx, hy, 3.6, A3)
add('laser', svg_of(ic))


def chamfered_box(ic, pr, S, H, c, cham_cols):
    """Box -S..S × -S..S × 0..H with its two visible top edges (+x, +y)
    chamfered by c; the chamfer faces in `cham_cols` (top-lit, side-lit)."""
    walls = [((-S, S, H - c), (S, S, H - c), (S, S, 0), (-S, S, 0), P2),
             ((S, -S, H - c), (S, S, H - c), (S, S, 0), (S, -S, 0), P3)]
    for *q, col in walls:
        d = pr.poly(*q)
        ic.fill(d, col); ic.stroke(d, INK, OW)
    chams = [((-S, S - c, H), (S - c, S - c, H), (S, S, H - c), (-S, S, H - c), cham_cols[0]),
             ((S - c, -S, H), (S - c, S - c, H), (S, S, H - c), (S, -S, H - c), cham_cols[1])]
    for *q, col in chams:
        d = pr.poly(*q)
        ic.fill(d, col); ic.stroke(d, INK, OW)
    top = pr.poly((-S, -S, H), (S - c, -S, H), (S - c, S - c, H), (-S, S - c, H))
    ic.fill(top, P1); ic.stroke(top, INK, OW)


ic = Icon('strat_chamfer', 'Fasen'); pr = box(34, 34, 14)
chamfered_box(ic, pr, 12, 14, 5, (A2, A1))
o = 16
ic.stroke(poly([pr.p(*q) for q in [(o, -o, 11), (o, o, 11), (-2, o, 11)]], False), A3, AW)
arrow(ic, pr.p(4, o, 11), pr.p(-6, o, 11), A3, length=8, width=10)
add('strat_chamfer', svg_of(ic))

ic = Icon('strat_slot', 'Nutfräsen'); pr = box(30, 30, 12)
pr.box(ic, -15, 5, 0, 15, 15, 12)
pr.box(ic, -15, -5, 0, 15, 5, 5)
ic.fill(pr.poly((-15, -5, 5), (15, -5, 5), (15, 5, 5), (-15, 5, 5)), A1)
ic.fill(pr.poly((15, -5, 12), (15, 5, 12), (15, 5, 5), (15, -5, 5)), A3)
ic.stroke(pr.poly((-15, -5, 5), (15, -5, 5), (15, 5, 5), (-15, 5, 5)), INK, OW)
pr.box(ic, -15, -15, 0, 15, -5, 12)
add('strat_slot', svg_of(ic))

ic = Icon('strat_drill', 'Bohren'); pr = box(30, 30, 12)
pr.box(ic, -15, -15, 0, 15, 15, 12)
cx, cy = pr.p(0, 0, 12); rx, ry = pr.ellipse_r(6)
ic.fill(ell(cx, cy, rx, ry), A2); ic.stroke(ell(cx, cy, rx, ry), INK, OW)
arrow(ic, (cx, cy - 26), (cx, cy - 4), A3, length=9, width=11)
add('strat_drill', svg_of(ic))

# Abwickeln (4-axis wrapping): a shaft with a groove running round its mantle
# (blue band on the front) and the turn of the rotary axis above it.
ic = Icon('strat_wrap', 'Abwickeln')
from lib import cylinder, arcto, arcpts, R3  # noqa: E402
WX, WY, WR, WH = 32, 18, 13, 32
wry = WR / R3
cylinder(ic, WX, WY, WR, WH, (P1, P2, P3))
g0, g1 = WY + 13, WY + 20
band = 'M%s %s%sL%s %s%sZ' % (f(WX - WR), f(g0), arcto(WR, wry, WX + WR, g0, 0, 0),
                               f(WX + WR), f(g1), arcto(WR, wry, WX - WR, g1, 0, 1))
ic.fill(band, A2)
ic.stroke(band, INK, OW)
# Turn arrow round the top: an arc behind the top face with its head on the right.
tr, trr = WR + 7, (WR + 7) / R3
ic.stroke(arcpts(WX, WY, tr, trr, 200, 335), A3, AW)
a = math.radians(335)
hx, hy = WX + tr * math.cos(a), WY + trr * math.sin(a)
tx, ty = -math.sin(a) * tr, math.cos(a) * trr          # tangent (direction of travel)
tl = math.hypot(tx, ty); tx, ty = tx / tl, ty / tl
tip = (hx + tx * 6, hy + ty * 6)
ic.fill(poly([tip, (hx - ty * 5, hy + tx * 5), (hx + ty * 5, hy - tx * 5)]), A3)
add('strat_wrap', svg_of(ic))

ic = Icon('strat_3d', '3D-Schlichten'); pr = box(30, 30, 14)


def zf(x):
    return 8 + 4 * math.cos(x / 15 * math.pi)


xs = [-15 + i for i in range(31)]
top = [pr.p(x, -15, zf(x)) for x in xs] + [pr.p(x, 15, zf(x)) for x in reversed(xs)]
front = [pr.p(x, 15, zf(x)) for x in xs] + [pr.p(15, 15, 0), pr.p(-15, 15, 0)]
side = poly([pr.p(15, -15, zf(15)), pr.p(15, 15, zf(15)), pr.p(15, 15, 0), pr.p(15, -15, 0)])
ic.fill(poly(top), P1); ic.fill(poly(front), P2); ic.fill(side, P3)
ic.stroke(poly(top), INK, OW); ic.stroke(poly(front), INK, OW); ic.stroke(side, INK, OW)
for y in (-8, 0, 8):
    ic.stroke(poly([pr.p(x, y, zf(x)) for x in xs], False), A3, AW * 0.7)
add('strat_3d', svg_of(ic))

# Kehlen nachfahren: one pass along the inner edge at the foot of two walls.
ic = Icon('strat_pencil', 'Kehlen nachfahren'); pr = box(30, 30, 20)
pr.box(ic, -15, -15, 0, 15, 15, 5)
pr.box(ic, -15, -15, 5, 15, -7, 20)
pr.box(ic, -15, -7, 5, -7, 15, 20)
ic.stroke(poly([pr.p(15, -7, 5), pr.p(-7, -7, 5), pr.p(-7, 15, 5)], False), A3, AW * 1.3)
add('strat_pencil', svg_of(ic))

# ------------------------------------------------------------- planning ----

ic = Icon('cube'); pr = box(24, 24, 24, 50); pr.box(ic, -12, -12, 0, 12, 12, 24)
CUBE = svg_of(ic)
add('plan_auto', badge(CUBE, mark_spark(), 'Auto-Plan'))

ic = Icon('setup_add', 'Setup hinzufügen')
axes(ic, (26, 38), 1.6, NW)
add('setup_add', badge(svg_of(ic), mark_plus(), 'Setup hinzufügen'))

ic = Icon('op_doc')
ic.stroke(rrect(14, 6, 50, 58, 5), INK, OW, fill=P1)
for y in (18, 28, 38):
    ic.stroke(poly([(21, y), (43, y)], False), P3, OW * 1.4)
OPDOC = svg_of(ic)
add('op_add', badge(OPDOC, mark_plus(), 'Operation hinzufügen'))
add('op_remove', badge(OPDOC, mark_minus(), 'Operation entfernen'))

ic = Icon('paths', 'Bahnen erzeugen'); pr = box(30, 30, 8)
pr.box(ic, -15, -15, 0, 15, 15, 4)
pp = [(-11, -11, 8), (11, -11, 8), (11, -2, 8), (-11, -2, 8), (-11, 7, 8), (6, 7, 8)]
ic.stroke(poly([pr.p(*q) for q in pp], False), A3, AW)
arrow(ic, pr.p(4, 7, 8), pr.p(13, 7, 8), A3, length=8, width=10)
PATHS = svg_of(ic)
add('paths', PATHS)

# ---------------------------------------------------------------- stock ----

ic = Icon('stock_model', 'Rohteil anlegen'); pr = box(34, 34, 24)
pr.box(ic, -9, -9, 0, 9, 9, 14)
o, h = 16, 22
for e in [((-o, -o, h), (o, -o, h)), ((o, -o, h), (o, o, h)), ((o, o, h), (-o, o, h)), ((-o, o, h), (-o, -o, h)),
          ((o, -o, h), (o, -o, 0)), ((o, o, h), (o, o, 0)), ((-o, o, h), (-o, o, 0)),
          ((o, -o, 0), (o, o, 0)), ((o, o, 0), (-o, o, 0))]:
    ic.stroke(poly([pr.p(*e[0]), pr.p(*e[1])], False), A3, AW * 0.6)
STOCK = svg_of(ic)
add('stock_model', STOCK)

ic = Icon('pointer')
ic.stroke('M14 8L14 52L26 40L36 58L44 54L34 36L50 36Z', INK, OW, fill=LINE_DARK)
POINTER = svg_of(ic)
add('stock_select', badge(STOCK, POINTER, 'Rohteil aus Auswahl'))
add('stock_clear', badge(STOCK, TRASH, 'Rohteil entfernen'))

# ------------------------------------------------------------------ WCS ----

ic = Icon('wcs'); axes(ic, (26, 40), 1.7, NW)
WCS = svg_of(ic)
add('wcs_select', badge(WCS, POINTER, 'WCS aus Auswahl'))

ic = Icon('wcs_min', 'WCS an Rohteil-Min'); pr = box(30, 30, 16)
pr.box(ic, -15, -15, 0, 15, 15, 14)
axes(ic, pr.p(-15, 15, 0), 1.1, AW)
add('wcs_min', svg_of(ic))

ic = Icon('wcs_center', 'WCS in Rohteil-Mitte'); pr = box(30, 30, 16)
pr.box(ic, -15, -15, 0, 15, 15, 12)
axes(ic, pr.p(0, 0, 12), 1.1, AW)
add('wcs_center', svg_of(ic))
ic = Icon('reset')
ic.stroke('M50 32A18 18 0 1 1 44.7 19.3', A3, NW)
arrow(ic, (38, 26), (50, 12), A3, length=12, width=16)
add('wcs_reset', badge(WCS, svg_of(ic), 'WCS zurücksetzen'))

# -------------------------------------------------------------- machine ----

ic = Icon('table', 'Maschinentisch'); pr = box(40, 30, 8)
pr.box(ic, -20, -15, 0, 20, 15, 7)
for y in (-8, 0, 8):
    ic.stroke(poly([pr.p(-19, y, 7), pr.p(19, y, 7)], False), P3, OW * 1.3)
TABLE = svg_of(ic)
add('table', TABLE)

ic = Icon('fixtures', 'Spannmittel'); pr = box(40, 24, 16)
pr.box(ic, -20, -12, 0, -11, 12, 14, ACTIVE, ink=A3)
pr.box(ic, -11, -9, 0, 11, 9, 10)
pr.box(ic, 11, -12, 0, 20, 12, 14, ACTIVE, ink=A3)
FIXT = svg_of(ic)
add('fixtures', FIXT)

ic = Icon('plate', 'Opferplatte'); pr = box(32, 32, 14)
pr.box(ic, -16, -16, 0, 16, 16, 4, ACTIVE, ink=A3)
pr.box(ic, -10, -10, 4, 10, 10, 13)
add('plate', svg_of(ic))

# Copies of a part on the sheet: four parts in a grid on a plate.
ic = Icon('nest', 'Vervielfältigen'); pr = box(36, 36, 10)
pr.box(ic, -18, -18, 0, 18, 18, 3, ACTIVE, ink=A3)
for x0, y0 in ((1, 1), (-15, 1), (1, -15), (-15, -15)):
    pr.box(ic, x0, y0, 3, x0 + 14, y0 + 14, 8)
add('nest', svg_of(ic))
add('fixtures_clear', badge(FIXT, TRASH, 'Spannmittel entfernen'))

TOOL = tool_icon()
add('tool', TOOL)

# ------------------------------------------------------------- checking ----

add('report', badge(INTERF, EXPORT, 'Kollisionsbericht'))
add('collision_next', badge(INTERF, mark_arrow(1), 'Nächste Kollision'))


# Oberfläche messen: the rows a ball leaves, and a probe on their top.
def _surface(ic):
    ic.stroke('M6 56L6 40A9 9 0 0 0 23 40A9 9 0 0 0 41 40A9 9 0 0 0 58 40L58 56Z', INK, OW, fill=P2)
    ic.stroke(poly([(8, 46.5), (56, 46.5)], False), A3, AW * 0.8)
    ic.stroke(rrect(27, 6, 37, 24, 2), INK, OW, fill=A2)
    ic.stroke(poly([(32, 24), (32, 46)], False), A3, AW)
    arrow(ic, (32, 34), (32, 46), A3, length=9, width=12)


add('surface', flat('surface', 'Oberfläche messen', _surface))

# ------------------------------------------------------------ simulation ----


def transport(name, title, shapes):
    ic = Icon(name, title)
    for kind, pts in shapes:
        if kind == 'tri':
            ic.stroke(poly(pts), A3, OW, fill=A2)
        else:
            ic.stroke(poly(pts, False), LINE_DARK, NW)
    add(name, svg_of(ic))


transport('sim_start', 'Zum Anfang', [('bar', [(12, 16), (12, 48)]),
                                      ('tri', [(36, 16), (36, 48), (16, 32)]),
                                      ('tri', [(56, 16), (56, 48), (36, 32)])])
transport('sim_end', 'Zum Ende', [('bar', [(52, 16), (52, 48)]),
                                  ('tri', [(28, 16), (28, 48), (48, 32)]),
                                  ('tri', [(8, 16), (8, 48), (28, 32)])])
transport('step_back', 'Segment zurück', [('bar', [(16, 16), (16, 48)]),
                                          ('tri', [(48, 14), (48, 50), (22, 32)])])
transport('step_fwd', 'Segment vor', [('bar', [(48, 16), (48, 48)]),
                                      ('tri', [(16, 14), (16, 50), (42, 32)])])
add('stop_prev', badge(STOP, mark_arrow(-1), 'Vorheriger Programmhalt'))
add('stop_next', badge(STOP, mark_arrow(1), 'Nächster Programmhalt'))
add('tool_prev', badge(TOOL, mark_arrow(-1), 'Vorheriger Werkzeugwechsel'))
add('tool_next', badge(TOOL, mark_arrow(1), 'Nächster Werkzeugwechsel'))
add('op_prev', badge(OPDOC, mark_arrow(-1), 'Vorherige Operation'))
add('op_next', badge(OPDOC, mark_arrow(1), 'Nächste Operation'))

# ---------------------------------------------------------------- export ----

ic = Icon('globe')
ic.ring(32, 32, 24, A3, OW, fill=A1)
ic.stroke(ell(32, 32, 10, 24), A3, OW)
ic.stroke(poly([(8, 32), (56, 32)], False), A3, OW)
add('export_world', badge(EXPORT, svg_of(ic), 'NC exportieren (Welt)'))
add('export_wcs', badge(EXPORT, mark_origin(), 'NC exportieren (WCS)'))
add('path_place', badge(PATHS, mark_origin(), 'Bahn an WCS legen'))
ic = Icon('unlink')
ic.stroke(rrect(6, 22, 30, 42, 10), A3, NW)
ic.stroke(rrect(34, 22, 58, 42, 10), A3, NW)
ic.stroke(poly([(26, 14), (38, 50)], False), LINE_DARK, NW)
add('path_unplace', badge(PATHS, svg_of(ic), 'Bahn von WCS lösen'))
add('auto_wcs', badge(WCS, mark_spark(), 'WCS automatisch'))
add('path_load', IMPORT)
add('path_load_wcs', badge(IMPORT, mark_origin(), 'Bahn laden (an WCS)'))
add('path_clear', badge(PATHS, TRASH, 'Bahnen entfernen'))

# ----------------------------------------------------------------- view ----

add('zoom_path', badge(ZOOM, mark_path(), 'Zoom auf Bahn'))
add('zoom_stock', badge(ZOOM, mark_box(), 'Zoom auf Rohteil'))
add('zoom_wcs', badge(ZOOM, mark_origin(), 'Zoom auf WCS'))
add('show_paths', badge(EYE, mark_path(), 'Bahnen anzeigen'))

# ------------------------------------------------------ browser: objects ----

ic = Icon('obj_holder', 'Werkzeughalter')
from lib import cylinder  # noqa: E402
cylinder(ic, 32, 8, 16, 14, (P1, P2, P3))
ic.fill('M16 22L48 22L40 48L24 48Z', P2)
ic.fill('M36 22L48 22L40 48L33 48Z', P3)
ic.stroke('M16 22L24 48L40 48L48 22', INK, OW)
cylinder(ic, 32, 48, 8, 8, ACTIVE, top=False)
add('obj_holder', svg_of(ic))
add('obj_toolpath', PATHS)
add('obj_stock', STOCK)
add('obj_table', TABLE)
add('obj_fixture', FIXT)
add('obj_tool', TOOL)

# ----------------------------------------------------- browser: features ----

ic = Icon('feat_face', 'Planfläche'); pr = box(30, 30, 10)
pr.box(ic, -15, -15, 0, 15, 15, 9)
top_face = pr.poly((-15, -15, 9), (15, -15, 9), (15, 15, 9), (-15, 15, 9))
ic.fill(top_face, A2); ic.stroke(top_face, INK, OW)
add('feat_face', svg_of(ic))

ic = Icon('feat_pocket', 'Tasche'); pr = box(30, 30, 12)
pr.extrude(ic, [[(-15, -15), (15, -15), (15, 15), (-15, 15)], [(-8, -8), (8, -8), (8, 8), (-8, 8)]], 0, 12)
ic.fill(pr.poly((-8, -8, 4), (8, -8, 4), (8, 8, 4), (-8, 8, 4)), A1)
ic.fill(pr.poly((-8, -8, 12), (-8, 8, 12), (-8, 8, 4), (-8, -8, 4)), A2)
ic.fill(pr.poly((-8, -8, 12), (8, -8, 12), (8, -8, 4), (-8, -8, 4)), A3)
ic.stroke(pr.poly((-8, -8, 12), (8, -8, 12), (8, 8, 12), (-8, 8, 12)), INK, OW)
add('feat_pocket', svg_of(ic))

ic = Icon('feat_slot', 'Nut'); pr = box(30, 30, 12)
pr.box(ic, -15, 5, 0, 15, 15, 12)
pr.box(ic, -15, -5, 0, 15, 5, 5, ACTIVE)
pr.box(ic, -15, -15, 0, 15, -5, 12)
add('feat_slot', svg_of(ic))

ic = Icon('feat_contour', 'Kontur'); pr = box(30, 30, 12)
pr.box(ic, -12, -12, 0, 12, 12, 12)
edge = [pr.p(12, -12, 12), pr.p(12, 12, 12), pr.p(-12, 12, 12), pr.p(-12, 12, 0), pr.p(12, 12, 0), pr.p(12, -12, 0)]
ic.stroke(poly([pr.p(12, -12, 12), pr.p(12, 12, 12), pr.p(-12, 12, 12)], False), A3, AW)
ic.stroke(poly([pr.p(12, 12, 12), pr.p(12, 12, 0)], False), A3, AW)
add('feat_contour', svg_of(ic))

ic = Icon('feat_chamfer', 'Fase'); pr = box(30, 30, 14)
chamfered_box(ic, pr, 12, 14, 5, (A2, A1))
add('feat_chamfer', svg_of(ic))

# ------------------------------------------- general commands (own) ----


def _save(ic):
    ic.stroke(rrect(10, 10, 54, 54, 6), LINE_DARK, NW * 0.8)
    ic.stroke(rrect(20, 10, 44, 26, 2), LINE_DARK, NW * 0.6)
    ic.stroke(rrect(18, 36, 46, 54, 3), A3, NW * 0.6, fill=A2)


add('save', flat('save', 'Speichern', _save))


def _fit(ic):
    for (x, y, dx, dy) in ((8, 8, 1, 1), (56, 8, -1, 1), (8, 56, 1, -1), (56, 56, -1, -1)):
        ic.stroke(poly([(x, y + 12 * dy), (x, y), (x + 12 * dx, y)], False), LINE_DARK, NW)
    pr = Iso(0.9, 32, 32)
    pr.box(ic, -9, -9, -9, 9, 9, 9)


add('fit', flat('fit', 'Einpassen', _fit))
add('zoom', ZOOM)


def _grid(ic):
    pr = box(40, 40, 0.1, 56)
    for i in range(5):
        c = -20 + 10 * i
        ic.stroke(poly([pr.p(c, -20, 0), pr.p(c, 20, 0)], False), LINE_DARK, OW)
        ic.stroke(poly([pr.p(-20, c, 0), pr.p(20, c, 0)], False), LINE_DARK, OW)


add('grid', flat('grid', 'Raster', _grid))


def cube_style(name, title, shaded, edges, hidden):
    def fn(ic):
        pr = box(24, 24, 24, 50)
        if shaded:
            pr.box(ic, -12, -12, 0, 12, 12, 24, ink=A3 if edges else P3, w=OW if edges else 0.6)
        else:
            e = [((-12, -12, 24), (12, -12, 24)), ((12, -12, 24), (12, 12, 24)), ((12, 12, 24), (-12, 12, 24)),
                 ((-12, 12, 24), (-12, -12, 24)), ((12, -12, 24), (12, -12, 0)), ((12, 12, 24), (12, 12, 0)),
                 ((-12, 12, 24), (-12, 12, 0)), ((12, -12, 0), (12, 12, 0)), ((12, 12, 0), (-12, 12, 0))]
            for a, b in e:
                ic.stroke(poly([pr.p(*a), pr.p(*b)], False), A3, OW)
            back = [((-12, -12, 24), (-12, -12, 0)), ((-12, -12, 0), (12, -12, 0)), ((-12, -12, 0), (-12, 12, 0))]
            for a, b in back:
                ic.stroke(poly([pr.p(*a), pr.p(*b)], False), A3 if not hidden else GUIDE, OW,
                          dash='3 3' if hidden else None)
    add(name, flat(name, title, fn))


cube_style('style_shaded', 'Schattiert', True, False, False)
cube_style('style_edges', 'Schattiert mit Kanten', True, True, False)
cube_style('style_wire', 'Drahtmodell', False, False, False)
cube_style('style_hidden', 'Verdeckte Kanten', False, False, True)


def _orient(ic):
    pr = box(24, 24, 24, 40)
    pr.box(ic, -12, -12, 0, 12, 12, 24)
    ic.stroke('M10 46A26 14 0 0 0 54 46', A3, AW)
    arrow(ic, (46, 52), (56, 44), A3, length=8, width=10)


add('view_orient', flat('view_orient', 'Ausrichtung', _orient))


def _gear(ic):
    pts = []
    for k in range(32):
        a = math.radians(k * 360 / 32)
        r = 24 if (k // 2) % 2 == 0 else 18
        pts.append((32 + r * math.cos(a), 32 + r * math.sin(a)))
    ic.stroke(poly(pts), INK, OW, fill=P2)
    ic.ring(32, 32, 8, INK, OW, fill=A2)


add('settings', flat('settings', 'Einstellungen', _gear))


def _toggle(ic):
    ic.stroke(rrect(8, 20, 56, 44, 12), LINE_DARK, NW * 0.7, fill=A2)
    ic.ring(44, 32, 8, INK, OW, fill=LINE_DARK)


add('suppress', flat('suppress', 'Ein/Aus', _toggle))
add('close', flat('close', 'Schließen', lambda ic: ic.stroke('M16 16L48 48M48 16L16 48', LINE_DARK, NW)))


# ---------------------------------------- dialog / window buttons (own) ----


def _calc(ic):
    ic.stroke(rrect(16, 8, 48, 56, 4), INK, OW, fill=P2)
    ic.stroke(rrect(21, 13, 43, 24, 2), INK, OW, fill=P1)
    for y in (32, 40, 48):
        for x in (24, 32, 40):
            ic.dot(x, y, 2.6, A3 if (x, y) == (40, 48) else INK)


def _check(ic):
    ic.stroke(poly([(14, 34), (27, 47), (51, 18)], False), A3, AW * 1.2)


def _undo(ic):
    ic.stroke('M22 24L42 24A12 12 0 0 1 42 48L24 48', A3, AW, fill=None)
    arrow(ic, (30, 24), (12, 24), A3, length=12, width=16)


def _refresh(ic):
    ic.stroke('M48 32A16 16 0 1 1 41 18', A3, AW, fill=None)
    arrow(ic, (36, 14), (49, 21), A3, length=11, width=15)


def _select(ic, checked):
    for i, y in enumerate((12, 28, 44)):
        ic.stroke(rrect(10, y, 22, y + 12, 2), INK, OW, fill=P1)
        if checked:
            ic.stroke(poly([(12, y + 6), (15.5, y + 9.5), (21, y + 2)], False), A3, OW * 1.3)
        ic.stroke(poly([(28, y + 6), (54, y + 6)], False), P3, OW * 1.4)


def _align_bottom(ic):
    ic.stroke(rrect(18, 14, 46, 44, 2), INK, OW, fill=P2)
    ic.stroke(poly([(8, 50), (56, 50)], False), A3, AW)


def _import(ic):
    ic.stroke('M14 34L14 52L50 52L50 34', INK, OW)
    ic.stroke(poly([(32, 8), (32, 30)], False), A3, AW)
    arrow(ic, (32, 24), (32, 44), A3, length=14, width=18)


add('calc', flat('calc', 'Berechnen', _calc))
add('check', flat('check', 'Übernehmen', _check))
add('undo', flat('undo', 'Zurücknehmen', _undo))
add('refresh', flat('refresh', 'Erneut', _refresh))
add('select_all', flat('select_all', 'Alle wählen', lambda ic: _select(ic, True)))
add('select_none', flat('select_none', 'Keine wählen', lambda ic: _select(ic, False)))
add('align_bottom', flat('align_bottom', 'Unten bündig', _align_bottom))
add('import', flat('import', 'Importieren', _import))
add('home', flat('home', 'Startansicht', lambda ic: ic.stroke('M10 32L32 12L54 32M18 26L18 54L46 54L46 26M27 54L27 40L37 40L37 54', LINE_DARK, NW)))
add('pause', flat('pause', 'Pause', lambda ic: (ic.fill(rrect(18, 12, 28, 52, 2), A3), ic.fill(rrect(36, 12, 46, 52, 2), A3))))
add('delete', TRASH)


def _play(ic):
    ic.ring(32, 32, 24, INK, OW, fill=P2)
    ic.stroke('M26 20L46 32L26 44Z', INK, OW, fill=A2)


add('play', flat('play', 'Abspielen', _play))
add('inspect', DOC_CHECK)
add('interference', INTERF)


def _warning(ic):
    ic.stroke('M32 8L58 54L6 54Z', INK, OW, fill=A2)
    ic.stroke(poly([(32, 24), (32, 40)], False), LINE_DARK, NW)
    ic.dot(32, 47, 3.2, LINE_DARK)


add('warning', flat('warning', 'Befunde', _warning))


def _rest(ic):
    pr = box(30, 30, 12)
    pr.box(ic, -15, -15, 0, 15, 15, 6)
    pr.box(ic, -15, 5, 6, -5, 15, 12, ACTIVE, ink=A3)
    pr.box(ic, 6, -15, 6, 15, -6, 10, ACTIVE, ink=A3)


REST = flat('rest', 'Restmaterial', _rest)
add('origin', flat('origin', 'Achsen', lambda ic: axes(ic, (26, 40), 1.7, NW)))


def _bbox(ic):
    pr = box(30, 30, 30, 52)
    pr.box(ic, -8, -8, 6, 8, 8, 22)
    o, h = 15, 30
    for e in [((-o, -o, h), (o, -o, h)), ((o, -o, h), (o, o, h)), ((o, o, h), (-o, o, h)), ((-o, o, h), (-o, -o, h)),
              ((o, -o, h), (o, -o, 0)), ((o, o, h), (o, o, 0)), ((-o, o, h), (-o, o, 0)),
              ((o, -o, 0), (o, o, 0)), ((o, o, 0), (-o, o, 0))]:
        ic.stroke(poly([pr.p(*e[0]), pr.p(*e[1])], False), A3, OW, dash='3 3')


add('bbox', flat('bbox', 'Hüllquader', _bbox))


def _features(ic):
    pr = box(24, 24, 24, 50)
    pr.box(ic, -12, -12, 0, 12, 12, 24)
    face = pr.poly((-12, 12, 24), (12, 12, 24), (12, 12, 0), (-12, 12, 0))
    ic.fill(face, A2); ic.stroke(face, A3, OW)


add('features', flat('features', 'Feature-Umrisse', _features))


def _mesh(ic):
    pr = box(24, 24, 24, 50)
    pr.box(ic, -12, -12, 0, 12, 12, 24)
    for a, b in [((-12, -12, 24), (12, 12, 24)), ((-12, 12, 24), (12, 12, 0)), ((12, -12, 24), (12, 12, 0))]:
        ic.stroke(poly([pr.p(*a), pr.p(*b)], False), A3, OW)


add('mesh', flat('mesh', 'Tessellierung', _mesh))


def _list(ic):
    for y in (18, 32, 46):
        ic.ring(14, y, 4, A3, OW, fill=A2)
        ic.stroke(poly([(26, y), (54, y)], False), LINE_DARK, NW * 0.8)


add('list', flat('list', 'Details', _list))

# browser: objects and features without a CAM motif


def _assembly(ic):
    pr = box(34, 34, 30, 54)
    pr.box(ic, -17, -17, 0, 1, 1, 14)
    pr.box(ic, -1, -1, 0, 17, 17, 14)
    pr.box(ic, -8, -8, 14, 8, 8, 28, ACTIVE, ink=INK)


add('obj_assembly', flat('obj_assembly', 'Baugruppe', _assembly))
add('obj_part', CUBE)
add('obj_rest', REST)
add('obj_other', flat('obj_other', 'Objekt', lambda ic: ic.stroke(rrect(18, 18, 46, 46, 4), GUIDE, OW, dash='3 4')))


def _hole(ic):
    pr = box(30, 30, 12)
    pr.box(ic, -15, -15, 0, 15, 15, 12)
    cx, cy = pr.p(0, 0, 12); rx, ry = pr.ellipse_r(7)
    ic.fill(ell(cx, cy, rx, ry), A2); ic.stroke(ell(cx, cy, rx, ry), INK, OW)


add('feat_hole', flat('feat_hole', 'Bohrung', _hole))


def _boss(ic):
    pr = box(30, 30, 22)
    pr.box(ic, -15, -15, 0, 15, 15, 8)
    cx, cy = pr.p(0, 0, 20); rx, ry = pr.ellipse_r(7)
    from lib import cylinder
    cylinder(ic, cx, cy, rx, (pr.p(0, 0, 8)[1] - cy), ACTIVE, ry=ry)


add('feat_boss', flat('feat_boss', 'Zapfen', _boss))
add('feat_other', flat('feat_other', 'Feature', lambda ic: ic.ring(32, 32, 10, A3, OW, fill=A2)))

# ------------------------------------------------------ menu entries ----


def _file_new(ic):
    ic.stroke('M16 6L38 6L50 18L50 58L16 58Z', INK, OW, fill=P1)
    ic.stroke('M38 6L38 18L50 18Z', INK, OW, fill=P3)


def _folder(ic):
    ic.stroke('M6 14L24 14L30 21L54 21L54 52L6 52Z', INK, OW, fill=P2)
    ic.stroke('M6 52L14 29L61 29L54 52Z', A3, OW, fill=A2)


def _plan_folder(ic):
    ic.stroke('M6 12L24 12L30 19L58 19L58 54L6 54Z', INK, OW, fill=P2)
    ic.stroke(poly([(15, 29), (49, 29), (49, 37), (15, 37), (15, 45), (38, 45)], False), A2, AW)


def _keyboard(ic):
    ic.stroke(rrect(4, 16, 60, 48, 5), INK, OW, fill=P2)
    for y in (25, 33):
        for x in (13, 22.5, 32, 41.5, 51):
            ic.dot(x, y, 2.8, LINE_DARK)
    ic.stroke(poly([(22, 41), (42, 41)], False), A2, AW)


def _info(ic):
    ic.ring(32, 32, 25, A3, OW, fill=A2)
    ic.dot(32, 20, 3.6, LINE_DARK)
    ic.stroke(poly([(32, 30), (32, 46)], False), LINE_DARK, NW * 1.2)


def _update(ic):
    ic.ring(32, 32, 25, A3, OW, fill=A2)
    ic.stroke(poly([(32, 46), (32, 19)], False), LINE_DARK, NW)
    ic.stroke(poly([(21, 30), (32, 18), (43, 30)], False), LINE_DARK, NW)


def _quit(ic):
    ic.stroke('M21 16A22 22 0 1 0 43 16', LINE_DARK, NW, fill=None)
    ic.stroke(poly([(32, 8), (32, 30)], False), A3, NW)


def _coffee(ic):
    ic.stroke('M44 28L50 28A8 8 0 0 1 50 44L43 44', LINE_DARK, NW * 0.8, fill=None)
    ic.stroke('M10 24L46 24L46 42A12 12 0 0 1 34 54L22 54A12 12 0 0 1 10 42Z', A3, OW, fill=A2)
    for x in (20, 30, 40):
        ic.stroke('M%d 17Q%d 13 %d 11T%d 5' % (x - 2, x - 5, x - 2, x - 2), LINE_DARK, OW, fill=None)
    ic.stroke(poly([(8, 60), (48, 60)], False), LINE_DARK, NW * 0.8)


add('coffee', flat('coffee', 'Kaffee', _coffee))


def _duplicate(ic):
    ic.stroke('M10 8L40 8L40 42L10 42Z', INK, OW, fill=P3)
    ic.stroke('M24 22L54 22L54 56L24 56Z', A3, OW, fill=A2)
    ic.stroke(poly([(32, 39), (46, 39)], False), LINE_DARK, NW)
    ic.stroke(poly([(39, 32), (39, 46)], False), LINE_DARK, NW)


add('duplicate', flat('duplicate', 'Duplizieren', _duplicate))
add('file_new', flat('file_new', 'Neu', _file_new))
add('folder', flat('folder', 'Öffnen', _folder))
add('project_open', flat('project_open', 'Projekt öffnen', _plan_folder))
add('part_reload', badge(CUBE, flat('m', '', _refresh), 'Modell neu laden'))
add('part_add', badge(CUBE, mark_plus(), 'Teil hinzufügen'))
add('part_remove', badge(CUBE, mark_minus(), 'Teil entfernen'))
add('keyboard', flat('keyboard', 'Tastatur', _keyboard))
add('info', flat('info', 'Über', _info))
add('update', flat('update', 'Aktualisieren', _update))
add('quit', flat('quit', 'Beenden', _quit))
add('eye', EYE)


def view_cube(name, title, on):
    """Cube with the faces looked at in blue; seen from the front right."""
    def fn(ic):
        pr = box(24, 24, 24, 54)
        a, h = 12, 24
        faces = {
            'bottom': ((-a, -a, 0), (a, -a, 0), (a, a, 0), (-a, a, 0)),
            'back': ((-a, -a, 0), (a, -a, 0), (a, -a, h), (-a, -a, h)),
            'left': ((-a, -a, 0), (-a, a, 0), (-a, a, h), (-a, -a, h)),
            'top': ((-a, -a, h), (a, -a, h), (a, a, h), (-a, a, h)),
            'front': ((-a, a, 0), (a, a, 0), (a, a, h), (-a, a, h)),
            'right': ((a, -a, 0), (a, a, 0), (a, a, h), (a, -a, h)),
        }
        for k, c in zip(on, (A1, A2, A3)):
            ic.fill(pr.poly(*faces[k]), A2 if len(on) == 1 else c)
        for k in faces:
            ic.stroke(pr.poly(*faces[k]), LINE_DARK, OW * 0.9)
    add(name, flat(name, title, fn))


view_cube('view_iso', 'Isometrisch', ('top', 'front', 'right'))
for _k, _t in (('front', 'Vorne'), ('top', 'Oben'), ('right', 'Rechts'), ('back', 'Hinten'), ('left', 'Links'), ('bottom', 'Unten')):
    view_cube('view_' + _k, _t, (_k,))

# ------------------------------------------------------ simple shapes ----


def prism(name, title, points, hole=None, h=14):
    """Plate of a convex outline (counter-clockwise), lit from the left."""
    def fn(ic):
        pr = Iso().fit([(x, y, z) for x, y in points for z in (0, h)], 54, 54)
        def walls(pts, sign):
            for i, (a, b) in enumerate(zip(pts, pts[1:] + pts[:1])):
                q = [pr.p(a[0], a[1], h), pr.p(b[0], b[1], h), pr.p(b[0], b[1], 0), pr.p(a[0], a[1], 0)]
                area = sum(q[k][0] * q[(k + 1) % 4][1] - q[(k + 1) % 4][0] * q[k][1] for k in range(4))
                if area * sign > 1e-6:
                    ic.stroke(poly(q), INK, OW, fill=A3 if (q[0][0] + q[1][0]) / 2 > 32 else A2)
        top = poly([pr.p(x, y, h) for x, y in points])
        if hole:
            walls(hole, -1 * SIDE)
            walls(points, SIDE)
            cut = poly([pr.p(x, y, h) for x, y in hole])
            ic.els.append('<path d="%s%s" fill="%s" fill-rule="evenodd"/>' % (top, cut, A1))
            ic.stroke(cut, INK, OW)
            ic.stroke(top, INK, OW)
        else:
            walls(points, SIDE)
            ic.stroke(top, INK, OW, fill=A1)
    add(name, flat(name, title, fn))


# Sign of a wall seen from outside, taken from the front of a square.
_pr = box(10, 10, 10)
_q = [_pr.p(-5, 5, 10), _pr.p(5, 5, 10), _pr.p(5, 5, 0), _pr.p(-5, 5, 0)]
SIDE = 1 if sum(_q[k][0] * _q[(k + 1) % 4][1] - _q[(k + 1) % 4][0] * _q[k][1] for k in range(4)) < 0 else -1


def _square(a, b):
    return [(-a, -b), (a, -b), (a, b), (-a, b)]


def _round(r, n=48):
    return [(r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)) for k in range(n)]


prism('shape_rect', 'Rechteck', _square(20, 14))
prism('shape_frame', 'Rahmen', _square(20, 20), _square(12, 12), 8)
prism('shape_triangle', 'Dreieck', [(-18, -18), (18, -4), (-8, 20)], None, 12)
prism('shape_polygon', 'Vieleck', _round(18, 6))


def _disc(ic):
    from lib import cylinder
    cylinder(ic, 32, 26, 26, 12, ACTIVE)


def _shaft(ic):
    from lib import cylinder
    cylinder(ic, 32, 13, 13, 38, ACTIVE)


def _tube(ic):
    from lib import cylinder
    cylinder(ic, 32, 15, 18, 34, ACTIVE)
    ic.stroke(ell(32, 15, 11, 11 / math.sqrt(3)), INK, OW, fill=P3)


add('shape_disc', flat('shape_disc', 'Kreis', _disc))
add('shape_shaft', flat('shape_shaft', 'Welle', _shaft))
add('shape_tube', flat('shape_tube', 'Rohr', _tube))


def _drawing(ic):
    pr = box(36, 36, 8)
    pr.box(ic, -18, -18, 0, 18, 18, 6)
    ic.stroke(poly([pr.p(x, y, 6) for x, y in ((-11, -11), (11, -11), (11, 2), (2, 2), (2, 11), (-11, 11))]), A3, AW, fill=A2)


add('drawing_place', flat('drawing_place', 'Zeichnung auflegen', _drawing))


def _text(ic):
    pr = box(36, 36, 8)
    pr.box(ic, -18, -18, 0, 18, 18, 6)
    # A capital T on the plate, its foot to the front.
    ic.stroke(poly([pr.p(x, y, 6) for x, y in ((-12, 12), (-12, 6), (-3, 6), (-3, -12), (3, -12), (3, 6), (12, 6), (12, 12))]), A3, 2.55, fill=A2)


add('drawing_text', flat('drawing_text', 'Text', _text))

# ------------------------------------------------- dark theme and output ----

MAP = {}
for role, v in PAL.items():
    if 'source' in v and 'dark' in v:
        MAP.setdefault(v['source'].lower(), v['dark'])
os.makedirs(OUT, exist_ok=True)
for old in os.listdir(OUT):
    if old.endswith('.svg'):
        os.remove(os.path.join(OUT, old))
for name, svg in sorted(icons.items()):
    d = svg.replace('currentColor', LINE_DARK)
    d = re.sub(r'#[0-9a-fA-F]{6}', lambda m: MAP.get(m.group(0).lower(), m.group(0)), d)
    open(os.path.join(OUT, name + '.svg'), 'w').write(d + '\n')
# Rust table of the embedded files (src/ui/ribbon_icon_files.rs).
rs = ['// Generated by tools/icons/ribbon_icons.py — do not edit.',
      '/// (name, SVG text) of every ribbon icon in assets/icons/ribbon/.',
      'pub(crate) static FILES: &[(&str, &str)] = &[']
for name in sorted(icons):
    rs.append('    ("%s", include_str!("../../assets/icons/ribbon/%s.svg")),' % (name, name))
rs.append('];')
open(os.path.join(ROOT, 'src/ui/ribbon_icon_files.rs'), 'w').write('\n'.join(rs) + '\n')
print(len(icons), 'icons →', OUT)
