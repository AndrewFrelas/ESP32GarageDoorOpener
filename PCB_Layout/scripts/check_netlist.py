"""Compares the KiCad netlist with the perfboard layout, connection by connection.
Usage: python check_netlist.py <perfboard_layout.py> <netlist.xml>"""
import sys
import xml.etree.ElementTree as ET


def perfboard(path):
    """The hole by hole layout of the board that is built and working, as {part leg: net}."""
    src = open(path, encoding="utf-8").read()
    ns = {}
    exec(src[src.index("GND, RED"):src.index("def X(")] + src[src.index("TRACES = ["):src.index("used = ")], ns)
    parent = {}

    def find(a):
        parent.setdefault(a, a)
        while parent[a] != a:
            a = parent[a]
        return a
    for _, trace in ns["TRACES"]:
        holes = trace.split()
        for h in holes[1:]:
            parent[find(h)] = find(holes[0])
    for _, a, b in ns["WIRES"]:
        parent[find(a)] = find(b)
    legs = {}
    # perfboard hole of every resistor leg, by the names used in the KiCad schematic (pin 1, pin 2)
    where = {"R1": ("G19", "F19"), "R2": ("E19", "E20"), "R3": ("E17", "E18"), "R4": ("E15", "E16"), "R5": ("G15", "F15"), "R6": ("G16", "F16"),
             "R7": ("F8", "F7"), "R8": ("E6", "E7"), "R9": ("A7", "B7"), "R10": ("E10", "E11"), "R11": ("G10", "F10"), "R12": ("G11", "F11")}
    values = {frozenset((a, b)): v for v, a, b in ns["RESISTORS"]}
    assert set(values) == {frozenset(v) for v in where.values()}, "resistor holes differ from the layout"
    value = {}
    for ref, holes in where.items():
        value[ref] = values[frozenset(holes)]
        for pin, h in enumerate(holes, 1):
            legs[(ref, str(pin))] = find(h)
    for title, col in ns["TRANSISTORS"]:
        ref, kind = title.split()
        value[ref] = kind
        for i in range(3):  # E B C
            legs[(ref, str(i + 1))] = find("D%d" % (col - i))
    names = {}
    for i, (n, col) in enumerate(ns["HEADER"], 1):
        legs[("J3", str(i))] = find("A%d" % col)
        names[find("A%d" % col)] = n
    for (ref, pin), (n, col, _) in zip((("J1", "1"), ("J1", "2"), ("J2", "1"), ("J2", "2")), ns["TERMINALS"]):
        legs[(ref, pin)] = find("J%d" % col)
    return legs, value, names


def groups(legs):
    out = {}
    for leg, net in legs.items():
        out.setdefault(net, set()).add(leg)
    return {frozenset(g) for g in out.values()}


if __name__ == "__main__":
    legs, value, names = perfboard(sys.argv[1])
    root = ET.parse(sys.argv[2]).getroot()
    kicad = {(p.get("ref"), p.get("pin")): n.get("name") for n in root.iter("net") for p in n.iter("node")}
    kvalue = {c.get("ref"): c.findtext("value") for c in root.iter("comp")}
    ok = groups(legs) == groups(kicad) and set(legs) == set(kicad) and all(kvalue[r] == v for r, v in value.items())
    for g in sorted(groups(kicad), key=lambda g: sorted(g)):
        print("OK  " if g in groups(legs) else "DIFF", kicad[next(iter(g))].lstrip("/").ljust(6), " ".join(sorted("%s.%s" % x for x in g)))
    pins = {n: kicad[("J3", str(i))].lstrip("/") for i, n in enumerate(("RX1", "TX1", "GND", "TX2", "RX2", "3V3"), 1)}
    ok = ok and pins == {"RX1": "RX1", "TX1": "TX1", "GND": "GND", "TX2": "TX2", "RX2": "RX2", "3V3": "+3.3V"}
    print("legs:", len(kicad), "nets:", len(groups(kicad)), "values checked:", len(value))
    print("SCHEMATIC = PERFBOARD" if ok else "NOT EQUAL")
    sys.exit(0 if ok else 1)
