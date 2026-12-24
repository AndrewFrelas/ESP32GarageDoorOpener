"""Draws the project box from the inside, to scale, with the board in place. Usage: python draw_box.py <output.svg>"""
import sys
import design as d

K = 6.6  # pixels per mm
OX, OY = 80 + 67 * K, 150 + 35 * K  # middle of the box on the page
W, H = 1080, 812
RED = "#c62828"
OUTSIDE, INSIDE = (134, 70), (127, 65)
CORNERS = [(x, y) for x in (-60, 60) for y in (-29, 29)]
INNER = [(x, y) for x in (-52, 0, 52) for y in (-29, 29)]
s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" role="img" aria-label="Inside of the project box with '
     'all measurements and the board in place" font-family="Arial,Helvetica,sans-serif">' % (W, H),
     '<rect width="%d" height="%d" fill="#fff"/>' % (W, H)]


def X(v):
    return OX + v * K


def Y(v):
    return OY + v * K


def on_box(bx, by):
    """Board position to box position: the terminal edge of the board points to the left end of the box."""
    hx, hy = d.HOLES["H1"]
    return -52 - (by - hy), bx - d.BOARD_W / 2


def rect(x1, y1, x2, y2, fill, stroke, width=2.0, round_=0, extra=""):
    x1, x2, y1, y2 = min(x1, x2), max(x1, x2), min(y1, y2), max(y1, y2)
    s.append('<rect x="%.1f" y="%.1f" width="%.1f" height="%.1f" rx="%g" fill="%s" stroke="%s" stroke-width="%g"%s/>'
             % (X(x1), Y(y1), (x2 - x1) * K, (y2 - y1) * K, round_, fill, stroke, width, extra))


def text(x, y, t, size=15, fill="#222", anchor="middle", bold=False, rot=0):
    s.append('<text x="%.1f" y="%.1f" font-size="%g" fill="%s" text-anchor="%s"%s%s>%s</text>'
             % (x, y, size, fill, anchor, ' font-weight="700"' if bold else "", ' transform="rotate(%d %.1f %.1f)"' % (rot, x, y) if rot else "", t))


def line(x1, y1, x2, y2, color=RED, width=1.6):
    s.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="%g"/>' % (x1, y1, x2, y2, color, width))


def arrow(x, y, dx, dy, color=RED):
    s.append('<path d="M%.1f,%.1f L%.1f,%.1f L%.1f,%.1f Z" fill="%s"/>'
             % (x, y, x + dx * 10 - dy * 4, y + dy * 10 - dx * 4, x + dx * 10 + dy * 4, y + dy * 10 + dx * 4, color))


def across(x1, x2, y, from_y):
    for x in (x1, x2):
        line(X(x), Y(from_y), X(x), y + (6 if y > Y(from_y) else -6), "#d99", 1)
    line(X(x1), y, X(x2), y); arrow(X(x1), y, 1, 0); arrow(X(x2), y, -1, 0)
    m = (X(x1) + X(x2)) / 2
    s.append('<rect x="%.1f" y="%.1f" width="70" height="20" fill="#fff"/>' % (m - 35, y - 10))
    text(m, y + 5, "%g mm" % (x2 - x1), 15, RED, bold=True)


def down(y1, y2, x, from_x):
    for y in (y1, y2):
        line(X(from_x), Y(y), x + (6 if x > X(from_x) else -6), Y(y), "#d99", 1)
    line(x, Y(y1), x, Y(y2)); arrow(x, Y(y1), 0, 1); arrow(x, Y(y2), 0, -1)
    m = (Y(y1) + Y(y2)) / 2
    s.append('<rect x="%.1f" y="%.1f" width="20" height="66" fill="#fff"/>' % (x - 10, m - 33))
    text(x + 5, m, "%g mm" % (y2 - y1), 15, RED, bold=True, rot=-90)


def post(x, y, radius, fill, stroke):
    for r, f in ((radius, fill), (1.1, "#fff")):
        s.append('<circle cx="%.1f" cy="%.1f" r="%.1f" fill="%s" stroke="%s" stroke-width="1.6"/>' % (X(x), Y(y), r * K, f, stroke))


text(W / 2, 34, "Project box: %d x %d x 25 mm outside, screws shut in the four corners" % OUTSIDE, 20, bold=True)
rect(-67, -35, 67, 35, "#d9d9d2", "#777", 2, 14)
rect(-63.5, -32.5, 63.5, 32.5, "#f4f4ef", "#999", 1.5, 6)
rect(8, -14, 63, 14, "#2b2f36", "#111", 2, 3)
text(X(33), Y(-1.2), "ESP32", 18, "#fff", bold=True)
text(X(33), Y(2.6), "dev board, about 55 x 28 mm", 13, "#fff")
rect(63.3, -5.5, 67.2, 5.5, "#fff", "#777", 1.5)
rect(57.5, -4, 64.5, 4, "#c9ccd1", "#666", 1.5, 2)
text(X(61), Y(0.8), "USB", 13, "#222", bold=True)

rect(*on_box(0, 0), *on_box(d.BOARD_W, d.BOARD_H), "#1f6e46", "#0e3d26", 2, 2)
mid = d.BOARD_W / 2
rect(*on_box(mid - 7.68, 4.17), *on_box(mid + 7.68, 6.83), "none", "#fff", 1.4)
rect(*on_box(mid - 10.16, 33.1), *on_box(mid + 10.16, 42.9), "#2f6fd6", "#fff", 1.4)
a, b = on_box(mid, 33.1), on_box(mid, 42.9)
line(X(a[0]), Y(a[1]), X(b[0]), Y(b[1]), "#fff", 1.4)
text(X(-31.5), Y(-17), "the board", 18, "#fff", bold=True)
text(X(-31.5), Y(-13.2), "%g x %g mm" % (d.BOARD_W, d.BOARD_H), 14, "#fff")
text(X(-44), Y(13.5), "screw", 12, "#fff")
text(X(-44), Y(15.8), "terminals", 12, "#fff")
text(X(-21), Y(11.4), "header to", 12, "#fff")
text(X(-21), Y(13.7), "the ESP32", 12, "#fff")
for y in (-7.62, -2.54, 2.54, 7.62):
    line(X(-74), Y(y), X(-55.5), Y(y), "#444", 3)

for x, y in CORNERS:
    post(x, y, 3, "#bdbdb5", "#555")
used = sorted(on_box(*xy) for xy in d.HOLES.values())
assert used == [(-52.0, -29.0), (-52.0, 29.0)], used
for x, y in INNER:
    post(x, y, 2.7, *(("#f2a33a", "#8a5200") if (x, y) in used else ("#dcdcd4", "#777")))

across(-67, 67, 64, -35)
across(-63.5, 63.5, 92, -32.5)
across(-60, 60, 120, -29)
bottom = Y(35) + 34
across(-52, 0, bottom, 29)
across(0, 52, bottom, 29)
down(-29, 29, X(67) + 24, 52)
down(-32.5, 32.5, X(67) + 50, 63.5)
down(-35, 35, X(67) + 76, 67)
text(X(-71), Y(-12.6), "opener", 13, "#444")
text(X(-71), Y(-10.2), "wires", 13, "#444")
y = bottom + 44
for fill, stroke, t in (("#f2a33a", "#8a5200", "The two posts the board screws to, 58 mm apart, through its 3.2 mm holes"),
                        ("#dcdcd4", "#777", "Same kind of post, not used"),
                        ("#bdbdb5", "#555", "Corner posts. They hold the box shut, so leave them free")):
    s.append('<circle cx="98" cy="%g" r="9" fill="%s" stroke="%s" stroke-width="1.8"/>' % (y - 5, fill, stroke))
    text(118, y, t, 15, "#222", "start")
    y += 26
text(98, y + 4, "The USB side of the ESP32 faces a hole in the other end wall.", 14, "#555", "start")
text(98, y + 26, "Measurements are from a seller's drawing. How thick and how tall the posts are is not on it, so measure your own box first.",
     14, "#555", "start")
s.append("</svg>")
with open(sys.argv[1], "w", encoding="ascii", newline="\n") as f:
    f.write("\n".join(s) + "\n")
