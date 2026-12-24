"""Writes the KiCad 7 schematic. Usage: python make_schematic.py <kicad share folder> <output folder>"""
import json
import os
import sys
import uuid
from design import (COMMENT, DATE, FP_HDR, FP_HOLE, FP_Q, FP_RES, FP_TERM, LIB, NAME, TITLE, VERSION, CLEARANCE, TRACK,
                    EDGE_CLEARANCE, PARTS)

SHARE, OUT = sys.argv[1], sys.argv[2]
SPACE = uuid.UUID("5b1f3c54-6b0b-4c0e-9d7e-6d1f0f0e3a10")
ROOT = str(uuid.uuid5(SPACE, "root"))
SYMBOLS = {"Device:R": "Device", "Device:Q_NPN_EBC": "Device", "Connector_Generic:Conn_01x06": "Connector_Generic",
           "Connector:Screw_Terminal_01x02": "Connector", "Mechanical:MountingHole": "Mechanical", "power:GND": "power",
           "power:+3.3V": "power", "power:PWR_FLAG": "power"}
items, count = [], [0]


def uid():
    count[0] += 1
    return str(uuid.uuid5(SPACE, "item%d" % count[0]))


def block(text, start):
    depth, quoted, i = 0, False, start
    while True:
        c = text[i]
        if c == '"' and text[i - 1] != "\\":
            quoted = not quoted
        elif not quoted and c in "()":
            depth += 1 if c == "(" else -1
            if depth == 0:
                return text[start:i + 1]
        i += 1


def library():
    out = []
    for full, lib in SYMBOLS.items():
        with open(os.path.join(SHARE, "symbols", lib + ".kicad_sym"), encoding="utf-8") as f:
            text = f.read()
        name = full.split(":")[1]
        found = block(text, text.index('(symbol "%s"' % name))
        assert "(extends" not in found, full
        out.append(found.replace('(symbol "%s"' % name, '(symbol "%s"' % full, 1))
    return "\n".join(out)


def wire(*points):
    for a, b in zip(points, points[1:]):
        items.append('(wire (pts (xy %g %g) (xy %g %g)) (stroke (width 0) (type default)) (uuid %s))' % (a + b + (uid(),)))


def dot(x, y):
    items.append('(junction (at %g %g) (diameter 0) (color 0 0 0 0) (uuid %s))' % (x, y, uid()))


def label(text, x, y, side="left"):
    items.append('(label "%s" (at %g %g %d) (effects (font (size 1.27 1.27)) (justify %s bottom)) (uuid %s))'
                 % (text, x, y, 0 if side == "left" else 180, side, uid()))


def note(text, x, y, size=2):
    items.append('(text "%s" (at %g %g 0) (effects (font (size %g %g) bold) (justify left bottom)) (uuid %s))' % (text, x, y, size, size, uid()))


def symbol(lib, ref, value, footprint, x, y, rot=0, mirror="", rpos=(2.54, -1.27), vpos=(2.54, 1.27), pins=2, hide=False, justify="left"):
    angle = 90 if rot in (90, 270) else 0
    just = "" if justify == "center" else " (justify %s)" % justify
    prop = lambda k, v, px, py, h: '(property "%s" "%s" (at %g %g %d) (effects (font (size 1.27 1.27))%s%s))' % (k, v, px, py, angle, just, " hide" if h else "")
    items.append('(symbol (lib_id "%s") (at %g %g %d)%s (unit 1) (in_bom yes) (on_board yes) (dnp no) (uuid %s) %s %s %s %s %s '
                 '(instances (project "%s" (path "/%s" (reference "%s") (unit 1)))))'
                 % (lib, x, y, rot, " (mirror %s)" % mirror if mirror else "", str(uuid.uuid5(SPACE, ref)),
                    prop("Reference", ref, x + rpos[0], y + rpos[1], hide), prop("Value", value, x + vpos[0], y + vpos[1], False),
                    prop("Footprint", footprint, x, y, True), prop("Datasheet", "~", x, y, True),
                    " ".join('(pin "%d" (uuid %s))' % (p, uid()) for p in range(1, pins + 1)), NAME, ROOT, ref))


power = [0]


def supply(kind, x, y):
    power[0] += 1
    symbol("power:" + kind, "#PWR%02d" % power[0], kind, "", x, y, vpos=(0, 4.6 if kind == "GND" else -3.6), pins=1, hide=True, justify="center")


def part(ref, lib, x, y, **kw):
    symbol(lib, ref, PARTS[ref][0], "%s:%s" % (LIB, PARTS[ref][1]), x, y, **kw)


def resistor(ref, x, y, flat=False):
    if flat:
        part(ref, "Device:R", x, y, rot=90, rpos=(0, -4.3), vpos=(0, -2.3), justify="center")
    else:
        part(ref, "Device:R", x, y)


def door(n, y, r, qa, qb):
    """r: 47k, 10k base, 10k pull-up, 10k base, 1k, 1k. Receive on the left, transmit on the right."""
    red, rx, tx = "RED%d" % n, "RX%d" % n, "TX%d" % n
    x = 25.4
    note("Door %d receive" % n, x, y - 21.59)
    resistor(r[0], x + 10.16, y, True)
    wire((x, y), (x + 6.35, y)); label(red, x, y)
    wire((x + 13.97, y), (x + 17.78, y), (x + 24.13, y)); dot(x + 17.78, y); label("BRX%d" % n, x + 18.41, y)
    wire((x + 17.78, y), (x + 17.78, y + 2.54)); resistor(r[1], x + 17.78, y + 6.35)
    wire((x + 17.78, y + 10.16), (x + 17.78, y + 12.7)); supply("GND", x + 17.78, y + 12.7)
    part(qa, "Device:Q_NPN_EBC", x + 29.21, y, rpos=(5.08, -1.27), vpos=(5.08, 1.27), pins=3)
    wire((x + 31.75, y + 5.08), (x + 31.75, y + 12.7)); supply("GND", x + 31.75, y + 12.7)
    wire((x + 31.75, y - 5.08), (x + 31.75, y - 7.62), (x + 31.75, y - 8.89)); dot(x + 31.75, y - 7.62)
    wire((x + 31.75, y - 7.62), (x + 45.72, y - 7.62)); label(rx, x + 40.64, y - 7.62)
    resistor(r[2], x + 31.75, y - 12.7); supply("+3.3V", x + 31.75, y - 16.51)
    x = 96.52
    note("Door %d transmit" % n, x, y - 21.59)
    label(tx, x, y); wire((x, y), (x + 5.08, y)); dot(x + 5.08, y)
    for ref, dy in ((r[4], -5.08), (r[5], 5.08)):
        wire((x + 5.08, y), (x + 5.08, y + dy), (x + 8.89, y + dy)); resistor(ref, x + 12.7, y + dy, True)
        wire((x + 16.51, y + dy), (x + 20.32, y + dy), (x + 20.32, y))
    dot(x + 20.32, y); wire((x + 20.32, y), (x + 27.94, y), (x + 34.29, y)); dot(x + 27.94, y); label("BTX%d" % n, x + 28.57, y)
    wire((x + 27.94, y), (x + 27.94, y + 2.54)); resistor(r[3], x + 27.94, y + 6.35)
    wire((x + 27.94, y + 10.16), (x + 27.94, y + 12.7)); supply("GND", x + 27.94, y + 12.7)
    part(qb, "Device:Q_NPN_EBC", x + 39.37, y, rpos=(5.08, -1.27), vpos=(5.08, 1.27), pins=3)
    wire((x + 41.91, y + 5.08), (x + 41.91, y + 12.7)); supply("GND", x + 41.91, y + 12.7)
    wire((x + 41.91, y - 5.08), (x + 41.91, y - 7.62), (x + 52.07, y - 7.62)); label(red, x + 45.72, y - 7.62)


door(1, 50.8, ("R1", "R2", "R3", "R4", "R5", "R6"), "Q1", "Q2")
door(2, 104.14, ("R7", "R8", "R9", "R10", "R11", "R12"), "Q3", "Q4")

y = 148.59
note("To the openers", 25.4, y - 6.35)
for ref, tx, nets in (("J1", 30.48, ("RED1", "GND")), ("J2", 63.5, ("GND", "RED2"))):
    part(ref, "Connector:Screw_Terminal_01x02", tx, y, mirror="y", rpos=(0, -3.6), vpos=(0, 6.6), justify="center")
    for i, net in enumerate(nets):
        yy = y + i * 2.54
        wire((tx + 5.08, yy), (tx + 15.24, yy))
        if net == "GND":
            wire((tx + 15.24, yy), (tx + 15.24, y + 7.62)); supply("GND", tx + 15.24, y + 7.62)
        else:
            label(net, tx + 7.62, yy)
note("To the ESP32", 104.14, y - 6.35)
part("J3", "Connector_Generic:Conn_01x06", 109.22, y + 2.54, mirror="y", rpos=(0, -6.6), vpos=(0, 10.7), pins=6, justify="center")
info = {"RX1": "GPIO34", "TX1": "GPIO25", "TX2": "GPIO26", "RX2": "GPIO35"}
for i, net in enumerate(("RX1", "TX1", "GND", "TX2", "RX2", "+3.3V")):
    yy = y - 2.54 + i * 2.54
    if net == "GND":
        wire((114.3, yy), (142.24, yy), (142.24, y + 12.7)); supply("GND", 142.24, y + 12.7)
    elif net == "+3.3V":
        wire((114.3, yy), (149.86, yy), (149.86, y - 5.08)); supply("+3.3V", 149.86, y - 5.08)
    else:
        wire((114.3, yy), (124.46, yy)); label(net, 116.84, yy); note(info[net], 125.73, yy + 0.7, 1.27)
symbol("power:PWR_FLAG", "#FLG01", "PWR_FLAG", "", 160.02, y - 5.08, vpos=(0, -3.8), pins=1, hide=True, justify="center")
symbol("power:PWR_FLAG", "#FLG02", "PWR_FLAG", "", 175.26, y - 5.08, vpos=(0, -3.8), pins=1, hide=True, justify="center")
wire((149.86, y - 5.08), (160.02, y - 5.08))
wire((175.26, y - 5.08), (175.26, y)); supply("GND", 175.26, y)
for ref, hx in (("H1", 195.58), ("H2", 215.9)):
    symbol("Mechanical:MountingHole", ref, "3.2 mm", "%s:%s" % (LIB, FP_HOLE), hx, y, pins=0, rpos=(3.81, -1.27), vpos=(3.81, 1.27))
note("Mounting holes", 193.04, y - 6.35)

text = ('(kicad_sch (version 20230121) (generator eeschema)\n(uuid %s)\n(paper "A4")\n(title_block (title "%s") (date "%s") (rev "%s") (comment 1 "%s"))\n'
        '(lib_symbols\n%s\n)\n%s\n(sheet_instances (path "/" (page "1")))\n)\n') % (ROOT, TITLE, DATE, VERSION, COMMENT, library(), "\n".join(items))
with open(os.path.join(OUT, NAME + ".kicad_sch"), "w", encoding="utf-8", newline="\n") as f:
    f.write(text)

project = {"board": {"design_settings": {"rules": {
    "min_clearance": CLEARANCE - 0.001, "min_track_width": TRACK, "min_copper_edge_clearance": EDGE_CLEARANCE, "min_hole_clearance": 0.4,
    "min_hole_to_hole": 0.5, "min_through_hole_diameter": 0.8, "min_via_annular_width": 0.3, "min_resolved_spokes": 2,
    "min_silk_clearance": 0.0, "min_text_height": 0.8, "min_text_thickness": 0.12, "solder_mask_to_copper_clearance": 0.0}}},
    "libraries": {"pinned_footprint_libs": [], "pinned_symbol_libs": []}, "meta": {"filename": NAME + ".kicad_pro", "version": 1},
    "net_settings": {"classes": [{"name": "Default", "clearance": CLEARANCE, "track_width": TRACK, "via_diameter": 2.0, "via_drill": 0.8,
                                  "bus_width": 12, "wire_width": 6, "line_style": 0, "diff_pair_gap": 0.25, "diff_pair_via_gap": 0.25,
                                  "diff_pair_width": 0.2, "microvia_diameter": 0.3, "microvia_drill": 0.1,
                                  "pcb_color": "rgba(0, 0, 0, 0.000)", "schematic_color": "rgba(0, 0, 0, 0.000)"}], "meta": {"version": 3}},
    "schematic": {"meta": {"version": 1}}, "sheets": [[ROOT, ""]], "text_variables": {}}
with open(os.path.join(OUT, NAME + ".kicad_pro"), "w", encoding="ascii", newline="\n") as f:
    json.dump(project, f, indent=2)
with open(os.path.join(OUT, "fp-lib-table"), "w", encoding="ascii", newline="\n") as f:
    f.write('(fp_lib_table\n  (version 7)\n  (lib (name "%s")(type "KiCad")(uri "${KIPRJMOD}/%s.pretty")(options "")(descr ""))\n)\n' % (LIB, LIB))
print("schematic written,", len(items), "items")
