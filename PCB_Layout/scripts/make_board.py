"""Builds the single layer board from the schematic netlist. Run with the Python that comes with KiCad 7.
Usage: python make_board.py <kicad share folder> <project folder> <netlist.xml>"""
import os
import shutil
import sys
import xml.etree.ElementTree as ET
import pcbnew
import design as d

SHARE, OUT, NETLIST = sys.argv[1:4]
MM = pcbnew.FromMM
BOARD_FILE = os.path.join(OUT, d.NAME + ".kicad_pcb")
PRETTY = os.path.join(OUT, d.LIB + ".pretty")
STOCK = {
    d.FP_RES: ("Resistor_THT", "R_Axial_DIN0207_L6.3mm_D2.5mm_P10.16mm_Horizontal", d.PAD_RES, d.DRILL_RES, pcbnew.PAD_SHAPE_CIRCLE),
    d.FP_Q: ("Package_TO_SOT_THT", "TO-92_Inline_Wide", d.PAD_TO92, d.DRILL_TO92, pcbnew.PAD_SHAPE_OVAL),
    d.FP_HDR: ("Connector_PinHeader_2.54mm", "PinHeader_1x06_P2.54mm_Vertical", d.PAD_HDR, d.DRILL_HDR, pcbnew.PAD_SHAPE_OVAL),
    d.FP_TERM: ("TerminalBlock_Phoenix", "TerminalBlock_Phoenix_MKDS-1,5-2-5.08_1x02_P5.08mm_Horizontal", d.PAD_TERM, d.DRILL_TERM, pcbnew.PAD_SHAPE_CIRCLE),
    d.FP_HOLE: ("MountingHole", "MountingHole_3.2mm_M3", None, 3.2, None),
}


def at(x, y):
    return pcbnew.VECTOR2I(MM(d.ORIGIN[0] + x), MM(d.ORIGIN[1] + y))


def layers(*names):
    s = pcbnew.LSET()
    for n in names:
        s.AddLayer(n)
    return s


def make_library():
    """Stock KiCad footprints with bigger pads, copper on the solder side only."""
    if os.path.isdir(PRETTY):
        shutil.rmtree(PRETTY)
    os.makedirs(PRETTY)
    io = pcbnew.PCB_PLUGIN()
    for name, (lib, stock, size, drill, shape) in STOCK.items():
        fp = pcbnew.FootprintLoad(os.path.join(SHARE, "footprints", lib + ".pretty"), stock)
        assert fp, stock
        for pad in fp.Pads():
            pad.SetDrillSize(pcbnew.VECTOR2I(MM(drill), MM(drill)))
            if size is None:
                continue
            pad.SetShape(pcbnew.PAD_SHAPE_RECT if pad.GetNumber() == "1" and shape == pcbnew.PAD_SHAPE_OVAL else shape)
            turn = name == d.FP_HDR
            w, h = size
            pad.SetSize(pcbnew.VECTOR2I(MM(h), MM(w)) if turn else pcbnew.VECTOR2I(MM(w), MM(h)))
            pad.SetLayerSet(layers(pcbnew.B_Cu, pcbnew.B_Mask))
        for item in list(fp.GraphicalItems()):
            if name in (d.FP_TERM, d.FP_HDR) and item.GetLayer() == pcbnew.F_SilkS:
                item.SetLayer(pcbnew.F_Fab)  # plain outlines from design.SILK_LINES are printed instead
            elif name == d.FP_TERM and item.GetLayer() == pcbnew.F_CrtYd:
                # the two blocks lock into each other, so the courtyard is the body itself
                lim = (-2.5, 7.58, -5.21, 4.61)
                move = lambda p: pcbnew.VECTOR2I(min(max(p.x, MM(lim[0])), MM(lim[1])), min(max(p.y, MM(lim[2])), MM(lim[3])))
                item.SetStart(move(item.GetStart())); item.SetEnd(move(item.GetEnd())); item.SetLocalCoord()
        fp.SetFPID(pcbnew.LIB_ID(d.LIB, name))
        fp.Value().SetText(name)
        io.FootprintSave(PRETTY, fp)


def read_netlist():
    root = ET.parse(NETLIST).getroot()
    comps = {c.get("ref"): (c.findtext("value"), c.findtext("footprint"), c.find("tstamps").text) for c in root.iter("comp")}
    nets = {n.get("name"): [(p.get("ref"), p.get("pin")) for p in n.iter("node")] for n in root.iter("net")}
    return comps, nets


def text(board, s, x, y, size, layer=pcbnew.F_SilkS):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(s); t.SetPosition(at(x, y)); t.SetLayer(layer)
    t.SetTextSize(pcbnew.VECTOR2I(MM(size), MM(size))); t.SetTextThickness(MM(0.15))
    if layer == pcbnew.B_Cu:
        t.SetMirrored(True)
    board.Add(t)


def main():
    make_library()
    comps, nets = read_netlist()
    if os.path.exists(BOARD_FILE):
        os.remove(BOARD_FILE)
    board = pcbnew.NewBoard(BOARD_FILE)
    tb = board.GetTitleBlock()
    tb.SetTitle(d.TITLE); tb.SetDate(d.DATE); tb.SetRevision(d.VERSION); tb.SetComment(0, d.COMMENT)
    codes, pin_net = {}, {}
    for name, nodes in nets.items():
        n = pcbnew.NETINFO_ITEM(board, name)
        board.Add(n)
        codes[name.lstrip("/")] = n
        for node in nodes:
            pin_net[node] = n
    places = {ref: v[2:] for ref, v in d.PARTS.items()}
    places.update({ref: xy + (0,) for ref, xy in d.HOLES.items()})
    assert set(places) == set(comps), set(places) ^ set(comps)
    used = set()
    for ref, (value, footprint, stamp) in comps.items():
        fp = pcbnew.FootprintLoad(PRETTY, footprint.split(":")[1])
        fp.SetFPID(pcbnew.LIB_ID(*footprint.split(":")))
        fp.SetReference(ref); fp.SetValue(value)
        fp.SetPath(pcbnew.KIID_PATH("/" + stamp))
        x, y, rot = places[ref]
        fp.SetPosition(at(x, y))
        kind = footprint.split(":")[1]
        fp.SetOrientationDegrees(90 if kind == d.FP_HDR else rot)
        board.Add(fp)
        for pad in fp.Pads():
            if pad.GetNumber():
                key = (ref, pad.GetNumber())
                pad.SetNet(pin_net[key]); used.add(key)
        r, v = fp.Reference(), fp.Value()
        for t in (r, v):
            t.SetTextSize(pcbnew.VECTOR2I(MM(0.9), MM(0.9))); t.SetTextThickness(MM(0.15)); t.SetLayer(pcbnew.F_SilkS)
        if kind == d.FP_RES:
            horizontal = rot in (0, 180)
            sign = 1 if rot in (0, 270) else -1
            cx, cy = (x + sign * 5.08, y) if horizontal else (x, y + sign * 5.08)
            r.SetPosition(at(cx - 1.6, cy) if horizontal else at(cx, cy + 1.6))
            v.SetPosition(at(cx + 1.5, cy) if horizontal else at(cx, cy - 1.5))
            for t in (r, v):
                t.SetKeepUpright(True)
                t.SetTextAngle(pcbnew.EDA_ANGLE(0 if horizontal else 90, pcbnew.DEGREES_T))
        else:
            r.SetVisible(False); v.SetVisible(False)
            r.SetLayer(pcbnew.F_Fab); v.SetLayer(pcbnew.F_Fab)
    assert used == set(pin_net), used ^ set(pin_net)

    def line(a, b, layer, width):
        s = pcbnew.PCB_SHAPE(board, pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(at(*a)); s.SetEnd(at(*b)); s.SetLayer(layer); s.SetWidth(MM(width)); board.Add(s)
    corners = [(0, 0), (d.BOARD_W, 0), (d.BOARD_W, d.BOARD_H), (0, d.BOARD_H)]
    for a, b in zip(corners, corners[1:] + corners[:1]):
        line(a, b, pcbnew.Edge_Cuts, 0.1)
    for x1, y1, x2, y2 in d.SILK_LINES:
        line((x1, y1), (x2, y2), pcbnew.F_SilkS, 0.15)
    for net, width, points in d.TRACKS:
        for a, b in zip(points, points[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(at(*a)); t.SetEnd(at(*b)); t.SetWidth(MM(width)); t.SetLayer(pcbnew.B_Cu); t.SetNet(codes[net]); board.Add(t)
    for s in d.SILK:
        text(board, *s)
    text(board, "SOLDER SIDE", 51.1, 34.5, 1.5, pcbnew.B_Cu)
    z = pcbnew.ZONE(board)
    z.SetLayer(pcbnew.B_Cu); z.SetNet(codes["GND"]); z.SetLocalClearance(MM(d.CLEARANCE)); z.SetMinThickness(MM(0.5))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL); z.SetThermalReliefGap(MM(0.5)); z.SetThermalReliefSpokeWidth(MM(d.THERMAL_SPOKE))
    z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
    z.Outline().NewOutline()
    m = d.EDGE_CLEARANCE
    for x, y in ((m, m), (d.BOARD_W - m, m), (d.BOARD_W - m, d.BOARD_H - m), (m, d.BOARD_H - m)):
        p = at(x, y); z.Outline().Append(p.x, p.y)
    board.Add(z)
    pcbnew.SaveBoard(BOARD_FILE, board, True)
    board = pcbnew.LoadBoard(BOARD_FILE)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    pcbnew.SaveBoard(BOARD_FILE, board, True)
    report = os.path.join(os.path.dirname(NETLIST), "drc_report.txt")
    pcbnew.WriteDRCReport(board, report, pcbnew.EDA_UNITS_MILLIMETRES, True)
    with open(report, encoding="utf-8") as f:
        result = f.read()
    print(result)
    if not all(s in result for s in ("Found 0 DRC violations", "Found 0 unconnected pads", "Found 0 Footprint errors")):
        sys.exit("KiCad design rule check is not clean")


main()
