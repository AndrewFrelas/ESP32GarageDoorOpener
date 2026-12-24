# ESP32 Garage Door Opener

This is an ESP32 board that puts two Chamberlain or LiftMaster garage doors into Google Home using Matter over Wi-Fi. There is no cloud account or subscription, and you don't need to put any sensors on the doors.

My openers are the older kind without Wi-Fi and they still work fine, so I didn't want to replace them just to be able to check if I left the garage open. The ESP32 sits next to the openers and connects to the same two wires as the wall button, and it gets the state of the door from the opener itself.

> Please note this project was made with AI. Claude, Anthropic's AI, did the firmware, the circuit and the board layout, and I decided what it had to do, built the hardware and tested it on my own doors. Please have a look through the code before you use it on yours.

## Read this first

- This only works with Security+ 1.0 and Security+ 2.0 openers, which are made by Chamberlain and also sold as LiftMaster and some Craftsman models.
- You need an ESP32 WROOM with 4 MB flash. It won't work on the C3, S3, C6 or ESP8266.
- The doors show up as blinds in Google Home and need to stay that way, so please leave the setting `matter.type` on `covering`, which is the default.
- You will have to [compile the firmware yourself](#compiling-and-flashing-the-firmware), as I don't put up ready-made binaries.
- You will need to solder a small board, and all the [parts](#what-you-need) and connections are listed below.
- The board can't stop a door that is already moving, so you still need the wall button or your remote for that (see [Safety](#safety)).

## What it does

- Opens and closes each door from Google Home, from a web page on your network, or from a serial console
- Opens a door part way, on Security+ 2.0 only
- Shows if the door is open, opening, closed, closing or stopped, and roughly how far open it is
- Flashes the opener light for 5 seconds before the board closes a door, which you can change or turn off
- Ignores every command while a door is moving, including Stop, so tapping twice doesn't leave it halfway
- Has alert sensors for a door that was left open or stopped part way, which you can turn into phone notifications in Google Home
- Turns the opener light on and off and locks out the remotes, from the web page or the console
- Updates over Wi-Fi, and goes back to the old version by itself if the new one doesn't work
- Has MQTT with Home Assistant discovery, which is off by default. I don't use it myself so it has had the least testing

## Will it work with my opener?

You can tell by the colour of the learn button on the opener.

| Learn button | Protocol | Works? |
|---|---|---|
| Yellow | Security+ 2.0 | Yes, one of my doors is this one |
| Purple | Security+ 1.0 | Yes, my other door is this one |
| Orange or red | Usually Security+ 1.0 | It should, but I haven't tested it. Some red ones don't have the serial signal, and those won't work |
| Green, or any other brand | Not Security+ | No |
| Security+ 3.0 | Security+ 3.0 | No |

A few wall mounted models (8500 and RJ020) have a yellow button but use Security+ 1.0. Mine are both ceiling openers sold in North America, and those are the only ones I've tested.

Each door has its own protocol setting, so you can mix them like I do. It's on `auto` by default, but you can also set it to `v2` for Security+ 2.0, `v1` for Security+ 1.0 with a plain wall button, or `v1panel` for Security+ 1.0 with a smart wall panel.

## What you need

- ESP32 WROOM dev board with 4 MB flash
- A Google hub at home that works with Matter, for example a Nest Hub or Nest Mini
- A USB charger and cable for the ESP32, don't power it from the opener
- Two wires from the board to each opener
- A multimeter and a soldering iron
- A 30 x 70 mm perfboard (24 x 10 holes) and these parts:

| Part | One door | Two doors |
|---|---|---|
| 2N3904 transistor (TO-92) | 1 | 2 |
| 2N2222 transistor (TO-92) | 1 | 2 |
| 47k resistor | 1 | 2 |
| 10k resistor | 3 | 6 |
| 1k resistor | 2 | 4 |
| 2-way screw terminal, 5.08 mm | 1 | 2 |
| 6-pin header, or just solder the wires | 1 | 1 |

It's all through-hole, and you can get everything for pretty cheap on AliExpress or any other online electronics store you like.

### Change the bulbs in your openers too

You don't have to do this, but I would recommend a yellow or red LED bulb in the openers, because the light flashes before the board closes a door and a coloured one is easier to notice. I would not use compact fluorescent (CFL) bulbs, since switching them on and off a lot wears them out.

Make sure the bulb is the right voltage for where you live and that it fits. Chamberlain's limit is 2.375 inches wide and 4.43 inches long, and it shouldn't touch the light cover. Officially they only recommend normal bulbs, CFLs or their own LED bulb, and they warn that some LED bulbs cause interference and cut the range of the remotes. If a remote starts acting up after you change the bulb, try a different one.

## Pinout

These are all the connections for both doors, and the pins are set at the top of the `.ino`.

| | Door 1 | Door 2 |
|---|---|---|
| RX, ESP32 listens to the opener | **GPIO34** | **GPIO35** |
| TX, ESP32 talks to the opener | **GPIO25** | **GPIO26** |
| Opener RED wall button terminal | RED 1 on the board | RED 2 on the board |
| Opener WHITE wall button terminal | GND on the board | GND on the board |

Both doors share one 3V3 wire and one GND wire to the ESP32. On a lot of dev boards the pins are printed as D34, D35, D25 and D26, or just the numbers.

**Please never connect the red wire straight to the ESP32, as it carries about 12 V and the ESP32 pins can only take 3.3 V.**

## How the circuit works

![Schematic for both doors](docs/schematic.svg)

Both doors use the same circuit, with one transistor to listen and one to talk.

To listen, the red wire goes through a 47k resistor to the base of a 2N3904, which pulls the RX pin low when the red wire is high. When the red wire goes low, the 10k pull-up brings the RX pin back to 3.3 V.

To talk, the TX pin drives a 2N2222 through two 1k resistors in parallel, and the transistor pulls the red wire to ground the same way a wall control does it. The 10k from each base to ground keeps the transistors off while the ESP32 is starting.

The signal is inverted in both directions, which the firmware already handles.

## Building the board

> Note: While the perfboard version looks easy, it is cramped and tight. If you are not comfortable with perfboards, maybe try the [PCB version](#theres-a-pcb-version-too-but-its-untested) instead, though it is untested so far as I used a perfboard.

![Perfboard layout for both doors](docs/board-layout.svg)

This is the component side, with the columns going from 24 on the left to 1 on the right and the rows from A at the top to J at the bottom, same as the print on my board. If yours is numbered differently just go by the picture, and remember that everything is mirrored when you flip the board over to solder.

**1. Transistors.** The flat side faces the screw terminals (row J), and looking at the flat side with the legs down they read E, B, C from left to right.

| Transistor | E | B | C |
|---|---|---|---|
| Q1, 2N3904, door 1 receive | D20 | D19 | D18 |
| Q2, 2N2222, door 1 transmit | D16 | D15 | D14 |
| Q3, 2N3904, door 2 receive | D7 | D6 | D5 |
| Q4, 2N2222, door 2 transmit | D11 | D10 | D9 |

Check the datasheet for your own transistors first, because some 2N2222s like the P2N2222A have the legs the other way around.

**2. Resistors.** I had to stand these upright instead of laying them flat to fit everything in, with one leg straight down and the other bent over into the hole next to it. It doesn't matter which way around they go.

| Resistor | Door 1 | Door 2 | Connects |
|---|---|---|---|
| 47k | G19 to F19 | F8 to F7 | Red wire to receive base |
| 10k | E19 to E20 | E6 to E7 | Receive base to GND |
| 10k | E17 to E18 | A7 to B7 | 3V3 to RX (the pull-up) |
| 10k | E15 to E16 | E10 to E11 | Transmit base to GND |
| 1k | G15 to F15 | G10 to F10 | TX to transmit base |
| 1k | G16 to F16 | G11 to F11 | TX to transmit base, in parallel |

**3. Header and screw terminals.**

| Hole | Header pin | ESP32 |
|---|---|---|
| A14 | RX1 | GPIO34 |
| A13 | TX1 | GPIO25 |
| A12 | GND | GND |
| A11 | TX2 | GPIO26 |
| A10 | RX2 | GPIO35 |
| A9 | 3V3 | 3V3 |

The two screw terminal blocks sit side by side on row J, where J16 is RED 1, J14 is GND, J12 is GND and J10 is RED 2.

**4. Connections on the back.** Use solder or bare wire, and join every hole in the line.

| Connection | Holes |
|---|---|
| Ground, top to bottom | A12 B12 C12 D12 E12 F12 G12 H12 I12 J12 |
| Ground, across the board | C20 C19 C18 C17 C16 C15 C14 C13 C12 C11 C10 C9 C8 C7 |
| Ground, door 1 | C20 D20 E20, and C16 D16 E16 |
| Ground, door 2 | C7 D7 E7, and D12 D11, and E12 E11 D11 |
| Ground, terminals | J14 J13 J12 |
| Red, door 1 | D14 E14 F14 G14 H14 H15 H16 I16 J16, and G19 H19 H18 H17 H16 |
| Red, door 2 | D9 E9 F9 G9 H9 I9 I10 J10, and F8 F9 |
| Receive base, door 1 | D19 E19 F19 |
| Receive base, door 2 | D6 E6 F6 F7 |
| Transmit base, door 1 | D15 E15 F15 F16 |
| Transmit base, door 2 | D10 E10 F10 F11 |
| RX, door 1 | D18 E18 F18 |
| RX, door 2 | D5 C5 B5 B6 B7 B8 B9 B10 A10 |
| TX, door 1 | G15 G16 |
| TX, door 2 | G10 G11 |
| 3V3 | A9 A8 A7, and E17 F17 |

**5. Four insulated wires on the front.** These are the dashed lines in the picture.

| From | To | What it is |
|---|---|---|
| F18 | A14 | RX, door 1 |
| G15 | A13 | TX, door 1 |
| G11 | A11 | TX, door 2 |
| F17 | A9 | 3V3 for the door 1 pull-up |

If you only have one door, build the door 1 half plus the ground line and set `doors` to 1 in the settings later.

### There's a PCB version too, but it's untested

![Both sides of the PCB version](PCB_Layout/preview/GarageDoorBoard_both_sides.png)

Please note the PCB version has not been tested. Nobody has built one yet, including me, so I can't guarantee that it works. KiCad finds no errors in it and the wiring matches the perfboard that I'm using, but please do the checks below before you connect it to anything.

It has the same parts as the perfboard and it's a single layer board to keep the cost down. The KiCad project, parts list and Gerber files are in the [`PCB_Layout`](PCB_Layout/) folder, and there is [one zip](PCB_Layout/GarageDoorBoard_01_00_07_manufacturing.zip) you can upload to a PCB manufacturer.

It was made to fit a cheap 134 x 70 x 25 mm project box like the ones on AliExpress, and here is a [drawing of the box](PCB_Layout/preview/box.svg) with the measurements. Please read the [notes in the folder](PCB_Layout/README.md) before you order, since the fit has not been tested either.

### Check it before you connect it

With nothing connected to the board, measure these with the multimeter on ohms:

| Red probe | Black probe | Should read about |
|---|---|---|
| RED 1 | GND | 57k |
| RED 2 | GND | 57k |
| 3V3 | RX1 | 10k |
| 3V3 | RX2 | 10k |
| GND | TX1 | 10.5k |
| GND | TX2 | 10.5k |
| 3V3 | GND | No connection |

If anything reads close to zero you have a solder bridge somewhere, so find it before you go any further.

After that, [put the firmware on the ESP32](#compiling-and-flashing-the-firmware), connect the six header wires and power it from USB with the openers still disconnected. RX1 and RX2 should both be at about 3.3 V, and TX1 and TX2 at about 0 V.

### Connecting it to the openers

1. Measure the DC voltage between the red and white wall button terminals on each opener. Mine reads 12.49 V and the resistors were picked for that, so if yours is well over 15 V, stop and work out the resistors again.
2. Unplug the opener before you touch the terminals.
3. Connect the wires to the same two screws as the wall button, and leave the wall button wires where they are.

| Screw terminal | Goes to |
|---|---|
| RED 1 (J16) | Red wall button terminal, door 1 opener |
| GND (J14) | White wall button terminal, door 1 opener |
| GND (J12) | White wall button terminal, door 2 opener |
| RED 2 (J10) | Red wall button terminal, door 2 opener |

Leave the safety sensor wires alone. If you mix up the two doors you don't have to rewire anything, there is a **Swap doors** button on the web page for that.

## Compiling and flashing the firmware

There are no ready-made binaries here because this opens your garage, and I think you should be able to see what you are putting on your board. If you find a compiled `.bin` of this somewhere else, it did not come from me.

You don't need to know how to program, and the Arduino IDE is free.

### 1. Install the Arduino IDE and the ESP32 package

1. Install the [Arduino IDE](https://www.arduino.cc/en/software), version 2.
2. Open **File > Preferences** and paste this into **Additional boards manager URLs**:

   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```

3. Open **Tools > Board > Boards Manager**, search for **esp32**, and install **esp32 by Espressif Systems**, version **4.0.0**, as that is the version this was built and tested with. It's a couple of GB, so it can take a while.

You don't need to install any libraries, everything comes with that package.

### 2. Get the code

1. On this page, click the green **Code** button, then **Download ZIP**, and unpack it.
2. Open the folder `GarageDoor_01_00_32` and double-click `GarageDoor_01_00_32.ino`.

Keep the `.ino` in a folder with the same name, or Arduino won't open it properly. You don't have to fill anything in before you compile, since your Wi-Fi details go in later on the board's own setup page.

### 3. Pick the board settings

Plug the ESP32 into your computer with a USB cable that carries data, and set these under **Tools**:

| Setting | Value |
|---|---|
| Board | **ESP32 Dev Module** (under esp32) |
| Partition Scheme | **No FS 4MB (2MB APP x2)** |
| Port | The one that shows up when you plug the board in |

Leave everything else on its default. Don't forget the partition scheme, because without it the firmware doesn't fit or you lose updates over Wi-Fi.

If no port shows up, try another cable first, and then install the driver for the USB chip on your board, which is usually a CH340 or a CP2102.

If the board had something else on it before, set **Erase All Flash Before Sketch Upload** to **Enabled** for this first upload and back to **Disabled** afterwards, as it also wipes your Wi-Fi settings and the Google Home pairing.

### 4. Compile it

Click the check mark (**Verify**) at the top left. The first time took about half an hour on my PC because Matter is huge, and at the end you should see something like this:

```
Sketch uses 2018417 bytes (99%) of program storage space. Maximum is 2031616 bytes.
```

99% is normal, but if it says the sketch is too big check the partition scheme again.

### 5. Flash it

1. Click the arrow (**Upload**).
2. If it sits at `Connecting...` and then gives up, hold the **BOOT** button on the ESP32 while it's connecting and let go once it starts writing.
3. The board restarts by itself when it's done. If nothing seems to happen, press the **EN** or **RST** button.

To check that it works, open **Tools > Serial Monitor**, set it to **115200 baud** and the line ending to **Both NL & CR**, then type `version` and press enter. You can type `help` to see everything else it can do.

The first flash has to be over USB, so do it before you mount the board near the ceiling.

### 6. Updating later, without the cable

1. In the Arduino IDE, use the same board settings and click **Sketch > Export Compiled Binary**.
2. Click **Sketch > Show Sketch Folder**, open the `build` folder and then the folder inside it. The file you want ends in **`.ino.bin`**, not the ones with `bootloader`, `partitions` or `merged` in the name.
3. Open the board's web page, go to **System**, pick that file under **Firmware update** and press **Install update**.

Your settings and the Google Home pairing stay. If the new version doesn't start up properly within 5 minutes, the board goes back to the old one by itself. Check that both doors are still closed after an update.

## First start

1. The board makes its own Wi-Fi network called `GarageDoor-` and four characters. Connect to it with your phone and a setup page should pop up, and if it doesn't, go to `http://192.168.4.1`.
2. Pick your home Wi-Fi, type the password and save. It has to be a 2.4 GHz network.
3. Give it a minute to restart, then open `http://garage-door.local` or its IP address, which you can find in your router.
4. Check that both doors show the right state. If it says **No answer from the opener**, press **Check wiring** on that page, which looks for swapped signal wires and corrects them in software without moving the doors. If it still doesn't answer, check your soldering and the red and white wires.
5. Run each door from fully closed to fully open and back once without stopping it, so the board can time it. It uses that to estimate how far open the door is.
6. Go through the **Configuration** page. Please set a web password (`web.pass`), because there isn't one until you do. It also starts on Eastern time with Canadian time servers, so set your own time zone (`tz`) in the POSIX format, for example `PST8PDT,M3.2.0,M11.1.0` for Pacific time.

## Adding it to Google Home

This is a DIY device so it isn't Matter certified, and Google only lets you add it if you register it yourself first. It's free and you only have to do it once.

**Part 1: tell Google about it**

1. Go to the [Google Home Developer Console](https://console.home.google.com/projects) and sign in with **the same Google account your Google Home uses**, otherwise you won't be able to add the doors.
2. Click **Create project** and give it any name.
3. Click **Add integration** and go through the Matter pages (**Next: Develop**, then **Next: Setup**).
4. Fill in:
   - Product name: anything, for example Garage Door
   - Device type: **Blinds** (it may be listed as window covering)
   - Vendor ID: **Test VID**, then **0xFFF1**
   - Product ID: **0x8000**
5. Click **Save & continue**, then **Save**. I didn't have to restart my hub after this.

**Part 2: add the doors**

1. Put your phone on the same Wi-Fi as the board.
2. Open the board's web page and go to **Smart Home**, where you will find a QR code and a pairing code.
3. In the Google Home app, tap to add a device and choose a **Matter** device. Google moves these menus around, so the wording may be a bit different.
4. Scan the QR code or type in the pairing code. It may warn you that the device isn't certified, which is normal for a DIY device, so just accept it.
5. Give the doors names and put them in a room.

If it says it can't find the device, press **Open pairing window** on the Smart Home page and try again. It stays open for 15 minutes.

**What you'll see**

The doors show up as blinds, which looks a bit silly, but opening, closing and the position all work that way. There is a real garage door type in the settings too (`matter.type` set to `closure`), but when I tried it, opening and closing gave an error in the Google Home app, so I would leave it on `covering`. If you do change it, you have to remove the device and pair it again.

"Hey Google" works too and I've tested it on my doors. Just use the name you gave the door, for example "Hey Google, close the left garage door".

You also get two extra sensors for each door, one for when it was left open too long and one for when it was stopped part way too long. Both are set to 10 minutes (`alert.open_min` and `alert.partial_min`). If you want a notification on your phone, make an automation in Google Home for when one of them opens.

To find out which sensor is which, go to the **Console** page and type `matter alert 1 open` for the left open sensor on door 1 or `matter alert 1 part` for the other one, and `matter alert 1 clear` to reset them. This doesn't move the doors.

The web page also has steps for Apple Home, but I haven't tried that one.

## Good to know

- For the first minute or so after a restart the web page might say it's busy, because the ESP32 is short on memory while Matter starts. Just wait a bit and refresh.
- If the board crashes or restarts itself three times in a row without running for at least 3 minutes in between, it starts in safe mode. The doors, Matter and MQTT are off then, but Wi-Fi and the web page still work so you can update it. To get out of it, unplug it and plug it back in. A power cut won't put it in safe mode.
- Restarting the board should not move the doors. I tested that on my Security+ 1.0 door with a restart and with a power cut.
- The serial console runs at 115200 baud, and the web page has the same console.

## What's in here

| | |
|---|---|
| `GarageDoor_01_00_32/GarageDoor_01_00_32.ino` | The whole firmware in one file. Settings are at the top |
| `GarageDoor_01_00_32/web/` | The web pages in readable form. They're already inside the `.ino` |
| `GarageDoor_01_00_32/tools/mkwebpage.py` | Only needed if you change the web pages. It puts them back into the `.ino` |
| `docs/` | The schematic and the board layout |
| `PCB_Layout/` | A PCB version of the board, not tested yet. KiCad project, finished Gerber files and parts list |

This is my working firmware merged into one file so it's easier to read. Please note the merged version has not been tested on a real garage door or with Google Home. It was only run on a spare ESP32 with no opener connected, to check that it starts, that the web page works and that it updates over Wi-Fi. My own doors still run the version from before the merge, which has the same door code split over several files.

## Safety

A garage door is heavy and can hurt someone, so please be careful with this.

- You can't stop a moving door from this board. From the moment you tell it to close, including while the light is flashing, it ignores every command until the door has finished, so use the wall button or your remote if you need to stop it.
- Keep the opener's safety sensors connected and working. This project doesn't change anything about them.
- Leave the warning flash on if you close the door when you can't see it.

You use this at your own risk and there is no warranty. This project has nothing to do with Chamberlain, LiftMaster or Google.

## Thanks and licence

- [gdolib](https://github.com/konnected-io/gdolib) by Konnected does the talking to the opener. It was changed here to run two doors, with some fixes for Security+ 1.0
- [secplus](https://github.com/argilo/secplus) by Clayton Smith does the Security+ encoding
- The [ratgdo](https://github.com/ratgdo) projects worked out a lot of how these openers behave

Licensed under the GPLv3, because gdolib is. See [LICENSE](LICENSE).
