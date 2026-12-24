"""Garage door interface board: every value that defines the board. Units are mm.

Board origin is the top left corner, component side up, Y grows downwards.
"""
VERSION = "01.00.07"
DATE = "2026-12-24"
NAME = "GarageDoorBoard"
TITLE = "ESP32 garage door interface, two doors"
COMMENT = "UNTESTED DESIGN. Nobody has built this board yet."

BOARD_W, BOARD_H = 64.0, 43.5
ORIGIN = (100.0, 60.0)
HOLES = {"H1": (3.0, 40.0), "H2": (61.0, 40.0)}  # 58 mm apart, for the two posts at the end of the box

CLEARANCE = 0.5
TRACK = 1.0
TRACK_GND = 1.5
EDGE_CLEARANCE = 0.5
THERMAL_SPOKE = 1.0

PAD_RES, DRILL_RES = (2.2, 2.2), 0.9
PAD_TO92, DRILL_TO92 = (1.8, 2.4), 0.8
PAD_HDR, DRILL_HDR = (1.8, 2.6), 1.0
PAD_TERM, DRILL_TERM = (3.2, 3.2), 1.4

LIB = NAME
FP_RES, FP_Q, FP_HDR, FP_TERM, FP_HOLE = "R_Axial_10.16mm", "TO92_EBC_2.54mm", "Header_1x06", "ScrewTerminal_1x02_5.08mm", "Hole_3.2mm"

# ref: (value, footprint, x, y, rotation) - position of pad 1
PARTS = {
    "R1": ("47k", FP_RES, 8.54, 21.4, 0), "R2": ("10k", FP_RES, 18.7, 18.35, 180), "R3": ("10k", FP_RES, 12.32, 9.5, 0),
    "R4": ("10k", FP_RES, 21.84, 30.15, 180), "R5": ("1k", FP_RES, 28.19, 11.0, 270), "R6": ("1k", FP_RES, 25.1, 11.0, 270),
    "R7": ("47k", FP_RES, 41.5, 21.4, 0), "R8": ("10k", FP_RES, 51.66, 18.35, 180), "R9": ("10k", FP_RES, 51.5, 9.5, 180),
    "R10": ("10k", FP_RES, 37.08, 30.15, 180), "R11": ("1k", FP_RES, 33.27, 11.0, 270), "R12": ("1k", FP_RES, 36.36, 11.0, 270),
    "Q1": ("2N3904", FP_Q, 17.4, 14.0, 0), "Q2": ("2N2222", FP_Q, 19.3, 25.7, 0),
    "Q3": ("2N3904", FP_Q, 43.92, 14.0, 0), "Q4": ("2N2222", FP_Q, 34.54, 25.7, 0),
    "J1": ("DOOR 1", FP_TERM, 24.38, 38.3, 0), "J2": ("DOOR 2", FP_TERM, 34.54, 38.3, 0),
    "J3": ("ESP32", FP_HDR, 25.65, 5.5, 0),
}

TRACKS = [
    ("GND", TRACK_GND, [(30.73, 5.5), (30.73, 33.5), (29.46, 34.77), (29.46, 38.3)]),
    ("GND", TRACK_GND, [(30.73, 33.5), (34.54, 37.71), (34.54, 38.3)]),
    ("+3.3V", TRACK, [(38.35, 5.5), (38.35, 3.6), (37.35, 2.6), (16.32, 2.6), (12.32, 6.6), (12.32, 9.5)]),
    ("+3.3V", TRACK, [(38.35, 5.5), (47.5, 5.5), (51.5, 9.5)]),
    ("RX1", TRACK, [(25.65, 5.5), (22.48, 8.67), (22.48, 9.5), (22.48, 14.0)]),
    ("TX1", TRACK, [(28.19, 5.5), (28.19, 11.0), (25.1, 11.0)]),
    ("BRX1", TRACK, [(19.94, 14.0), (19.94, 17.11), (18.7, 18.35), (18.7, 21.4)]),
    ("BTX1", TRACK, [(28.19, 21.16), (25.1, 21.16), (21.84, 24.42), (21.84, 25.7), (21.84, 30.15)]),
    ("RED1", TRACK, [(24.38, 25.7), (24.38, 38.3)]),
    ("RED1", TRACK, [(8.54, 21.4), (8.54, 33.34), (13.5, 38.3), (24.38, 38.3)]),
    ("RX2", TRACK, [(35.81, 5.5), (35.81, 6.6), (38.71, 9.5), (41.34, 9.5), (41.34, 10.5), (42.54, 11.7),
                    (48.1, 11.7), (49, 12.6), (49, 14.0)]),
    ("TX2", TRACK, [(33.27, 5.5), (33.27, 11.0), (36.36, 11.0)]),
    ("BRX2", TRACK, [(46.46, 14.0), (46.46, 15.0), (49.81, 18.35), (51.66, 18.35), (51.66, 21.4)]),
    ("BTX2", TRACK, [(33.27, 21.16), (36.36, 21.16), (37.08, 21.88), (37.08, 25.7), (37.08, 30.15)]),
    ("RED2", TRACK, [(39.62, 38.3), (39.62, 25.7), (39.62, 23.28), (41.5, 21.4)]),
]

# text, x, y, size
SILK = [
    ("RX1", 25.65, 8.9, 0.8), ("TX1", 28.19, 8.9, 0.8), ("GND", 30.73, 8.9, 0.8), ("TX2", 33.27, 8.9, 0.8),
    ("RX2", 35.81, 8.9, 0.8), ("3V3", 38.35, 8.9, 0.8),
    ("34", 25.65, 7.6, 0.8), ("25", 28.19, 7.6, 0.8), ("26", 33.27, 7.6, 0.8), ("35", 35.81, 7.6, 0.8), ("GPIO", 40.9, 7.4, 0.8),
    ("RED", 24.38, 32.3, 0.8), ("GND", 29.46, 32.3, 0.8), ("GND", 34.54, 32.3, 0.8), ("RED", 39.62, 32.3, 0.8),
    ("DOOR 1", 16.5, 40.3, 1.2), ("DOOR 2", 47.5, 40.3, 1.2),
    ("Garage Door Board", 51.1, 27.5, 1.0), (VERSION, 51.1, 29.3, 1.0), ("Security+ 1.0 and 2.0", 51.1, 31.1, 0.9),
    ("Q1", 13.1, 13.3, 1.0), ("2N3904", 13.1, 14.9, 0.9), ("Q2", 14.7, 24.8, 1.0), ("2N2222", 14.7, 26.4, 0.9),
    ("Q3", 53.9, 13.3, 1.0), ("2N3904", 53.9, 14.9, 0.9), ("Q4", 30.4, 24.8, 1.0), ("2N2222", 30.4, 26.4, 0.9),
]
SILK += [("WIRE SIDE", 26.92, 41.4, 1.0), ("WIRE SIDE", 37.08, 41.4, 1.0)]
# part outlines that replace the stock ones: x1, y1, x2, y2
SILK_LINES = []
for left, top, right, bottom in ((24.32, 4.17, 39.68, 6.83), (21.84, 33.1, 42.16, 42.9)):  # header, both terminal blocks
    SILK_LINES += [(left, top, right, top), (right, top, right, bottom), (right, bottom, left, bottom), (left, bottom, left, top)]
SILK_LINES += [(32, 33.1, 32, 42.9)]
SILK += [(leg, PARTS[q][2] + i * 2.54, PARTS[q][3] + 2.45, 0.8) for q in ("Q1", "Q2", "Q3", "Q4") for i, leg in enumerate("EBC")]
