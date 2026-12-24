"""The hole by hole layout of the working perfboard. Draws it as board-layout.svg, and the check scripts read it.
Usage: python perfboard_layout.py <output folder>"""
import os
import sys

OUT = sys.argv[1]
P = 34
GND, RED, BASE, RX, V33, TX = "#222", "#d1242f", "#8e44ad", "#1f6fd1", "#e07b00", "#14904a"


def X(col):
    return 78 + (24 - col) * P


def Y(row):
    return 150 + "ABCDEFGHIJ".index(row) * P


def pt(hole):
    return X(int(hole[1:])), Y(hole[0])


# solder side traces: every hole is named, so the drawing can be checked against a real board
TRACES = [
    (GND, "D20 C20 C19 C18 C17 C16 C15 C14 C13 C12"), (GND, "D20 E20"), (GND, "C16 D16 E16"),
    (BASE, "D19 E19 F19"), (RED, "D14 E14 F14 G14 H14 H15 H16 I16 J16"), (RED, "G19 H19 H18 H17 H16"),
    (RX, "D18 E18 F18"), (V33, "E17 F17"), (BASE, "D15 E15 F15 F16"), (TX, "G15 G16"),
    (RED, "D9 E9 F9 G9 H9 I9 I10 J10"), (RED, "F8 F9"), (BASE, "D6 E6 F6 F7"), (GND, "D7 E7"),
    (GND, "D7 C7 C8 C9 C10 C11 C12"), (GND, "D11 D12"), (GND, "D11 E11 E12"),
    (RX, "D5 C5 B5 B6 B7 B8 B9 B10 A10"), (V33, "A9 A8 A7"), (BASE, "D10 E10 F10 F11"), (TX, "G10 G11"),
    (GND, "A12 B12 C12 D12 E12 F12 G12 H12 I12 J12"), (GND, "J14 J13 J12"),
]
WIRES = [(RX, "F18", "A14"), (TX, "G15", "A13"), (V33, "F17", "A9"), (TX, "G11", "A11")]
RESISTORS = [("10k", "E19", "E20"), ("47k", "G19", "F19"), ("10k", "E17", "E18"), ("10k", "E15", "E16"),
             ("1k", "G15", "F15"), ("1k", "G16", "F16"), ("10k", "E6", "E7"), ("47k", "F7", "F8"),
             ("10k", "A7", "B7"), ("10k", "E10", "E11"), ("1k", "F10", "G10"), ("1k", "F11", "G11")]
TRANSISTORS = [("Q1 2N3904", 20), ("Q2 2N2222", 16), ("Q4 2N2222", 11), ("Q3 2N3904", 7)]
HEADER = [("RX1", 14), ("TX1", 13), ("GND", 12), ("TX2", 11), ("RX2", 10), ("3V3", 9)]
GPIO = {"RX1": "GPIO34", "TX1": "GPIO25", "TX2": "GPIO26", "RX2": "GPIO35", "GND": "GND", "3V3": "3V3"}
TERMINALS = [("RED 1", 16, RED), ("GND", 14, "#111"), ("GND", 12, "#111"), ("RED 2", 10, RED)]

used = {h for _, t in TRACES for h in t.split()} | {h for _, a, b in WIRES for h in (a, b)}
used |= {h for _, a, b in RESISTORS for h in (a, b)}
for c, t in TRACES:
    holes = [pt(h) for h in t.split()]
    for (x1, y1), (x2, y2) in zip(holes, holes[1:]):
        assert abs(x1 - x2) + abs(y1 - y2) == P, t

s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 -10 938 656" role="img" '
     'aria-label="Perfboard layout for both garage doors" font-family="Arial,Helvetica,sans-serif">',
     '<rect y="-10" width="938" height="656" fill="#fff"/>',
     '<rect x="54" y="126" width="830" height="354" rx="6" fill="#f3f8ef" stroke="#7a9a6a" stroke-width="2"/>']


def text(x, y, t, size=11, fill="#777", extra=""):
    s.append('<text x="%g" y="%g" font-size="%g" text-anchor="middle" fill="%s"%s>%s</text>' % (x, y, size, fill, extra, t))


BOLD = ' font-weight="700"'
for c in range(1, 25):
    text(X(c), 116, c)
for r in "ABCDEFGHIJ":
    text(42, Y(r) + 4, r)
    text(896, Y(r) + 4, r)
    for c in range(1, 25):
        on = "%s%d" % (r, c) in used
        s.append('<circle cx="%d" cy="%d" r="%s" fill="%s" stroke="%s" stroke-width="1.5"/>'
                 % (X(c), Y(r), "6" if on else "4.5", "#c9a24a" if on else "#fff", "#8a6d24" if on else "#b8c4b0"))
for x in (316, 452):
    s.append('<rect x="%d" y="376" width="136" height="98" rx="4" fill="#2f6fd6" fill-opacity=".18" stroke="#2f6fd6" stroke-width="2"/>' % x)
for c, t in TRACES:
    s.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="6" stroke-linecap="round" stroke-linejoin="round" opacity=".85"/>'
             % (" ".join("%d,%d" % pt(h) for h in t.split()), c))
for c, a, b in WIRES:
    (x1, y1), (x2, y2) = pt(a), pt(b)
    k = 17 if x2 >= x1 and a != "G11" else -17
    s.append('<path d="M%d,%d C%d,%d %d,210 %d,%d" fill="none" stroke="%s" stroke-width="4" stroke-dasharray="8 5"/>'
             % (x1, y1, x1 + k, y1 - 60, x2 + k, x2, y2, c))
s.append('<rect x="404" y="136" width="198" height="28" rx="3" fill="none" stroke="#111" stroke-width="2"/>')
for n, c in HEADER:
    s.append('<rect x="%d" y="145" width="10" height="10" fill="#111"/>' % (X(c) - 5))
    text(X(c) + 4, 96, n if GPIO[n] == n else n + " = " + GPIO[n], 12, "#000", ' font-weight="600" transform="rotate(-60 %d 96)" style="text-anchor:start"' % (X(c) + 4))
for n, c, col in TERMINALS:
    s.append('<circle cx="%d" cy="456" r="9" fill="#2f6fd6"/>' % X(c))
    text(X(c), 502, n, 13, col, BOLD)
text(452, 522, "screw terminals to the openers", 11, "#555")
for v, body, leg in RESISTORS:
    (x1, y1), (x2, y2) = pt(body), pt(leg)
    s.append('<line x1="%d" y1="%d" x2="%d" y2="%d" stroke="#555" stroke-width="2.5"/>' % (x1, y1, x2, y2))
    s.append('<circle cx="%d" cy="%d" r="11" fill="#f1dcb0" stroke="#7a5b1c" stroke-width="2"/>' % (x1, y1))
    text(x1, y1 + 4, v, 9.5, "#000", BOLD)
for n, c in TRANSISTORS:
    x = X(c)
    s.append('<path d="M%d,264 L%d,264 L%d,252 A50,22 0 0 0 %d,252 Z" fill="#2b2b2b" fill-opacity=".88" stroke="#000" stroke-width="1.5"/>'
             % (x - 16, x + 84, x + 84, x - 16))
    s.append('<line x1="%d" y1="264" x2="%d" y2="264" stroke="#ff9d00" stroke-width="4"/>' % (x - 16, x + 84))
    for k, leg in enumerate("EBC"):
        text(x + k * P, 259, leg, 10, "#fff", BOLD)
    text(x + P, 243, n, 10.5, "#fff", BOLD)
text(180, 502, "Door 1", 16, "#000", BOLD)
text(758, 502, "Door 2", 16, "#000", BOLD)
notes = ["Component side, seen from the top. Orange edge = flat face of the transistor, facing the screw terminals.",
         "Solid lines: solder or bare wire on the back. Dashed lines: insulated wire on the front.",
         "Resistors stand upright: body on the round hole, bent leg in the hole next to it."]
for k, n in enumerate(notes):
    text(469, 560 + 22 * k, n, 13, "#333")
s.append("</svg>")
open(os.path.join(OUT, "board-layout.svg"), "w", encoding="ascii").write("\n".join(s) + "\n")

print("ok")
