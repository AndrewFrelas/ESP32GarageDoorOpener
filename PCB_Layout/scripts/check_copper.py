"""Traces the copper in the finished Gerber file and compares it with the perfboard layout. Does not use KiCad.
Usage: python check_copper.py <perfboard_layout.py> <folder with the Gerber and drill files>
Needs: pip install gerbonara cairosvg opencv-python-headless"""
import glob
import math
import re
import sys
import cairosvg
import cv2
import numpy as np
from gerbonara import GerberFile
from check_netlist import groups, perfboard
import design as d

SCALE = 50  # pixels per mm
FAB = sys.argv[2]


def picture(pattern):
    """Component side view of one Gerber layer, True where the layer is drawn."""
    layer = GerberFile.open(glob.glob(FAB + "/" + pattern)[0])
    x0, y1 = d.ORIGIN[0], -d.ORIGIN[1]
    svg = str(layer.to_svg(force_bounds=((x0, y1 - d.BOARD_H), (x0 + d.BOARD_W, y1)), fg="black", bg="white"))
    png = cairosvg.svg2png(bytestring=svg.encode(), output_width=int(d.BOARD_W * SCALE), output_height=int(d.BOARD_H * SCALE), background_color="white")
    return cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_GRAYSCALE) < 128


def drills(pattern):
    size, tool, out = {}, None, []
    with open(glob.glob(FAB + "/" + pattern)[0]) as f:
        for line in f:
            m = re.match(r"T(\d+)C([\d.]+)", line)
            if m:
                size[m[1]] = float(m[2]); continue
            m = re.match(r"T(\d+)$", line.strip())
            if m:
                tool = m[1]; continue
            m = re.match(r"X([-\d.]+)Y([-\d.]+)", line)
            if m:
                out.append((round(float(m[1]) - d.ORIGIN[0], 3), round(-float(m[2]) - d.ORIGIN[1], 3), size[tool]))
    return out


def legs():
    """Where every leg goes, from the part position and its lead spacing."""
    out = {}
    for ref, (_, fp, x, y, rot) in d.PARTS.items():
        pitch, n = {d.FP_RES: (10.16, 2), d.FP_Q: (2.54, 3), d.FP_HDR: (2.54, 6), d.FP_TERM: (5.08, 2)}[fp]
        dx, dy = {0: (1, 0), 180: (-1, 0), 270: (0, 1)}[rot]
        for i in range(n):
            out[(ref, str(i + 1))] = (round(x + dx * pitch * i, 3), round(y + dy * pitch * i, 3))
    return out


def ring(x, y, r):
    return [(int(round((y + r * math.sin(a)) * SCALE)), int(round((x + r * math.cos(a)) * SCALE))) for a in np.linspace(0, 2 * math.pi, 72, endpoint=False)]


def disc(mm):
    k = int(round(mm * SCALE))
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1))


def nets(copper, where, size, inset):
    _, marks = cv2.connectedComponents(copper.astype(np.uint8), connectivity=4)
    out = {}
    for leg, (x, y) in where.items():
        seen = {int(marks[p]) for p in ring(x, y, size[(x, y)] / 2 + inset)} - {0}
        assert len(seen) == 1, (leg, seen)
        out[leg] = seen.pop()
    return out


ok = True


def report(what, good):
    global ok
    ok = ok and good
    print("OK  " if good else "FAIL", what)


want, value, _ = perfboard(sys.argv[1])
where, pth, npth = legs(), drills("*-PTH.drl"), drills("*NPTH.drl")
size = {(x, y): s for x, y, s in pth}
report("%d drilled holes, one for every leg and none left over" % len(pth), set(size) == set(where.values()) and len(size) == len(where) == len(pth))
report("two 3.2 mm mounting holes, 58 mm apart", sorted(npth) == sorted((x, y, 3.2) for x, y in d.HOLES.values()) and abs(npth[0][0] - npth[1][0]) == 58)

copper, mask, silk = picture("*B_Cu.gbl"), picture("*B_Mask.gbs"), picture("*F_Silkscreen.gto")
drilled = copper.astype(np.uint8)
for x, y, s in pth + npth:
    cv2.circle(drilled, (int(round(x * SCALE)), int(round(y * SCALE))), int(math.ceil(s / 2 * SCALE)), 0, -1)
report("copper ring of 0.35 mm or more all around every hole", all(copper[p] for (x, y), s in size.items() for p in ring(x, y, s / 2 + 0.35)))
report("solder mask open around every hole", all(mask[p] for (x, y), s in size.items() for p in ring(x, y, s / 2 + 0.35)))
spots, _, _, middle = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
off = [min(math.hypot(cx / SCALE - x, cy / SCALE - y) for x, y, _ in pth + npth) for cx, cy in middle[1:]]
report("%d solder mask openings, one on every hole and centred on it" % (spots - 1), spots - 1 == len(pth + npth) and max(off) < 0.03)
found = nets(drilled, where, size, 0.15)
report("copper connections = perfboard connections (%d legs, %d nets)" % (len(found), len(groups(found))), groups(found) == groups(want))

pieces, marks, stats, _ = cv2.connectedComponentsWithStats(drilled, connectivity=4)
loose = [i for i in range(1, pieces) if i not in set(found.values())]
label = [i for i in loose if stats[i][0] / SCALE > 40 and 32.5 < stats[i][1] / SCALE < 36.5]
report("no floating copper except the %d letters of SOLDER SIDE" % len(label), loose == label and len(label) == 10)

keep = cv2.dilate(drilled, disc(0.2))
report("0.4 mm or more between different nets", groups(nets(keep, where, size, 0.15)) == groups(want))
solid = copper.astype(np.uint8)  # pads count as solid here, the solder fills them
thin = cv2.erode(solid, disc(0.42))
report("every connection still there after 0.42 mm is taken off all copper edges", groups(nets(cv2.dilate(thin, disc(0.02)), where, {k: 0 for k in size}, 0.05)) == groups(want))
report("copper 0.4 mm or more from the board edge", not (copper[:20].any() or copper[-20:].any() or copper[:, :20].any() or copper[:, -20:].any()))
clear = np.zeros_like(drilled)
for x, y in d.HOLES.values():
    cv2.circle(clear, (int(x * SCALE), int(y * SCALE)), int(3.2 * SCALE), 1, -1)
    cv2.circle(clear, (int(x * SCALE), int(y * SCALE)), int(1.7 * SCALE), 0, -1)  # the hole itself
report("no pad or part outline within 3.2 mm of a mounting hole", not (clear.astype(bool) & (mask | silk)).any())
print("ALL CHECKS PASSED" if ok else "FAILED")
sys.exit(0 if ok else 1)
