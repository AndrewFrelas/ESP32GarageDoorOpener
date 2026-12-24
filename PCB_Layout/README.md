# Garage door interface board 01.00.07

![Both sides of the board, drawn from the manufacturing files](preview/GarageDoorBoard_both_sides.png)

Please note this PCB has not been tested. Nobody has built one yet, including me, so I can't guarantee that it works. It has the same parts and wiring as the perfboard on my own doors. If you order or etch one, please do the ohms check and the power-on check from the main README before you connect it to an opener. You use it at your own risk.

The board is 64 x 43.5 mm and 1.6 mm thick, with one copper layer on the bottom and no jumper wires. It's for both doors and all the parts are through-hole: 2x 2N3904, 2x 2N2222, 2x 47k, 6x 10k, 4x 1k, two 2-way 5.08 mm screw terminals and one 6-pin 2.54 mm header.

The ESP32 does not go on this board. Six wires go from the header to the ESP32, and the pin numbers are printed next to it.

## Box

![The project box with all measurements and the board in place](preview/box.svg)

This is for a 134 x 70 x 25 mm plastic project box like the ones on AliExpress. I didn't link to one because listings come and go. Compare the box you find with the drawing, mostly the size and the 58 mm between the two inner posts at the end.

The board goes across the end of the box with the screw terminals facing the short wall, and its two 3.2 mm holes line up with the two inner posts there. The posts in the corners are for closing the box, so leave them free.

The ESP32 goes at the other end, as close to the wall as you can get it, with the USB side facing a hole for the cable. That's how I did mine. I used UV-curing resin glue to attach the ESP32 to the box, which is permanent, so test everything before you glue it.

The measurements come from a seller's drawing and it doesn't show the height inside. Please measure your own box first. Screw terminals are about 10 to 14 mm tall, so buy the low ones if you can. If the header is too tall, solder the wires straight into the board.

## Ordering

Upload `GarageDoorBoard_01_00_07_manufacturing.zip` and choose **1 layer**, FR4, 1.6 mm. The copper is on the bottom and the parts go on top, so in the order preview "SOLDER SIDE" must be readable when you look at the copper.

## Building

The parts go in from the printed side and you solder them on the copper side. The wire openings of the screw terminals face the edge marked WIRE SIDE, and their holes are 5.08 mm apart and 1.4 mm wide.

The flat side of every transistor faces the screw terminals, and E, B and C are printed next to the legs. Check the datasheet first, because some 2N2222s have the legs the other way around.

## Files

- `GarageDoorBoard.kicad_pro`, `.kicad_sch`, `.kicad_pcb`: the KiCad 7 project
- `manufacturing/`: Gerber and drill files, the same as in the zip
- `BOM.csv`: parts list
- `preview/`: pictures of the board, the schematic and the box
- `GarageDoorBoard.pretty/`: the footprints, which are KiCad's own with bigger pads and copper on the solder side only, so [KiCad's library licence](https://www.kicad.org/libraries/license/) (CC BY-SA 4.0) applies to that folder
- `scripts/`: the scripts that make all of this. `build.ps1` runs them on Windows with KiCad 7.0, `check_netlist.py` compares the schematic with the perfboard, and `check_copper.py` does the same with the copper in the finished Gerber file
