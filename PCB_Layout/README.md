# Garage door interface board 01.00.06

![Both sides of the board, drawn from the manufacturing files](preview/GarageDoorBoard_both_sides.png)

**UNTESTED. Nobody has built or tested this board yet, and it is not guaranteed to work.** It has the same parts and the same wiring as the hand-wired perfboard, which does work. If you order or etch one, do the ohms check and the power-on check from the main README before you connect it to an opener. You use it at your own risk.

- 59 x 43.5 mm, one copper layer on the bottom, 1.6 mm thick, all through-hole parts, no jumper wires.
- Both doors, same parts as the perfboard: 2x 2N3904, 2x 2N2222, 2x 47k, 6x 10k, 4x 1k, two 2-way 5.08 mm screw terminals, one 6-pin 2.54 mm header. Here the resistors lie flat.
- The ESP32 is not on the board. Six wires go from the header to the ESP32, the pin numbers are printed next to it.

## Box

Made for the 134 x 70 x 25 mm box from AliExpress (item 1005001849561764). Two 3.2 mm holes, 52 mm apart, one on each side of the screw terminals. They line up with two neighbouring inner posts along one long side. That puts the terminals right at the wall of the box, so make the holes for the opener wires in the wall straight in front of them. The posts in the corners close the box. The hole positions come from the seller's drawing, so measure your own box first. The drawing doesn't show how tall the posts are or how much height is left inside. Screw terminals come about 10 to 14 mm tall, so check that too and buy the low ones if you can. If the header with plugs on it is too tall, solder the wires straight into the board.

## Ordering

Upload `GarageDoorBoard_01_00_06_manufacturing.zip` and choose **1 layer**, FR4, 1.6 mm. The copper is on the bottom and the parts go on top. In the order preview, "SOLDER SIDE" must be readable when you look at the copper.

## Building

Put the parts in from the printed side and solder on the copper side. The wire openings of the screw terminals go to the side marked WIRE SIDE, at the edge of the board. The terminal holes are 5.08 mm apart and 1.4 mm wide. The flat side of every transistor faces the screw terminals, and E, B and C are printed next to the legs. Check the datasheet first, some 2N2222s have the legs the other way around.

## Files

- `GarageDoorBoard.kicad_pro`, `.kicad_sch`, `.kicad_pcb`: the KiCad 7 project
- `manufacturing/`: Gerber and drill files, the same as in the zip
- `BOM.csv`: parts list
- `preview/`: pictures of the board and the schematic
- `GarageDoorBoard.pretty/`: the footprints. They're KiCad's own ones with bigger pads and copper on the solder side only, so [KiCad's library licence](https://www.kicad.org/libraries/license/) (CC BY-SA 4.0) applies to that folder
- `scripts/`: the scripts that make all of this. `build.ps1` runs them on Windows with KiCad 7.0. `check_netlist.py` compares the schematic with the perfboard, and `check_copper.py` does the same with the copper in the finished Gerber file
