# ESP32 Garage Door Opener

One cheap ESP32 board that puts two Chamberlain or LiftMaster garage doors into Google Home, using Matter over Wi-Fi. No cloud account, no subscription, no extra server, and no sensors on the doors.

My openers are the older kind with no Wi-Fi in them, and I didn't want to replace two perfectly good openers just to see from the kitchen whether I left the garage open. So the ESP32 sits next to the openers, connects to the same two wires as the wall button, and talks to them in their own language. The opener already knows if the door is open, closed or moving, so the board just asks it.

> **This project was made with AI.** The firmware, the circuit and the board layout were made by Claude, Anthropic's AI. I decided what it had to do, built the hardware and tested it on my own doors. Read the code before you trust it with yours.

## Read this first

- **It only works with Security+ 1.0 and Security+ 2.0 openers.** Those are made by Chamberlain and are also sold as LiftMaster and, for some models, Craftsman. Any other opener won't work with this.
- **It's built for the ESP32 WROOM with 4 MB flash.** Not the C3, S3, C6 or ESP8266.
- **The doors are set up as blinds in Google Home.** That's on purpose. Keep the setting `matter.type` on `covering`, which is the default, and pick Blinds when you register the device with Google. More about that [below](#adding-it-to-google-home).
- **You compile it yourself.** There are no ready-made binaries, so you can see exactly what goes on your board. The [steps](#compiling-and-flashing-the-firmware) are in here.
- **You need to solder a small board.** It's 4 transistors and 12 resistors for two doors. The [parts list](#what-you-need) and every connection are in here.
- **You need a Google hub at home**, like a Nest Hub or Nest Mini.
- **It can't stop a door that's already moving.** Use the wall button or your remote for that. More in [Safety](#safety).

## What it does

- Opens and closes each door from Google Home, from a web page on your network, or from a serial console
- Opens a door part way, on Security+ 2.0 only
- Shows the real state from the opener: open, opening, closed, closing, stopped, and roughly how far open it is
- Flashes the opener light for 5 seconds before it closes a door, so nobody gets surprised (you can change this or turn it off). It does this when the board closes the door, not when you use the wall button or a remote. A [yellow or red LED bulb](#change-the-bulbs-in-your-openers-too) makes it easier to notice
- Ignores every command while a door is moving, so tapping twice doesn't leave it halfway. That includes the Stop button
- Alert sensors for "left open" and "stopped part way", which you can turn into phone notifications in Google Home
- Turns the opener light on and off, and locks out the remotes, from the web page or the console
- Updates over Wi-Fi. If the new version doesn't pass its own checks within 5 minutes, the board goes back to the old one
- MQTT with Home Assistant discovery if you want it. It's off by default and I don't use it myself, so it's had the least testing

## Will it work with my opener?

Only if it uses Security+ 1.0 or Security+ 2.0. Look at the colour of the learn button on the opener.

| Learn button | Protocol | Works? |
|---|---|---|
| Yellow | Security+ 2.0 | Yes, one of my doors is this one |
| Purple | Security+ 1.0 | Yes, my other door is this one |
| Orange or red | Usually Security+ 1.0 | It should, but I haven't tested it. Some red ones don't have the serial signal, and those won't work |
| Green, or any other brand | Not Security+ | No |
| Security+ 3.0 | Security+ 3.0 | No |

A few wall mounted models (8500 and RJ020) have a yellow button but use Security+ 1.0. Mine are both ceiling openers sold in North America, and those are the only ones I've tested.

Each door has its own protocol setting, so you can mix them like I do. Leave it on `auto` and the board works it out. If you'd rather set it yourself, it's `v2` for Security+ 2.0, `v1` for Security+ 1.0 with a plain wall button, and `v1panel` for Security+ 1.0 with a smart wall panel.

One thing to know about Security+ 1.0: the opener only has one button command, which means open, stop or close depending on what the door is doing. It also can't do part way open. That only works on Security+ 2.0.

## What you need

- ESP32 WROOM dev board with 4 MB flash (the plain ESP32, not a C3, S3 or C6)
- A Google Home device that works as a Matter hub, for example a Nest Hub or Nest Mini
- A USB charger and cable for the ESP32. Don't power it from the opener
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

It's all through-hole and easy to solder. If you don't have a drawer full of parts, don't worry, none of this is hard to find or expensive. AliExpress has all of it for pretty cheap, and so does any other online electronics store you like. Resistors and transistors usually come in packs, so you'll have spares.

### Change the bulbs in your openers too

You don't have to, but I'd recommend it. The board flashes the opener light before it closes a door, so the bulb is your warning light.

- **Use LED bulbs, not compact fluorescent (CFL).** Switching a CFL on and off a lot shortens its life, and flashing it is exactly that.
- **Go for yellow or red.** A coloured bulb flashing stands out more than a normal white garage light. You can get coloured LED bulbs on AliExpress. Make sure the voltage is right for where you live, and that the bulb fits: Chamberlain's limit is 2.375 inches wide and 4.43 inches long, and it shouldn't touch the light cover.
- **Check your remotes afterwards.** Some LED bulbs cause radio interference and cut the range of the remotes. Chamberlain warns about that, and officially only recommends normal bulbs, CFLs or its own LED bulb in these openers. So if a remote starts acting up after you change the bulb, try a different one.

## Pinout

This is everything that connects, for both doors. These pins are set at the top of the `.ino`.

| | Door 1 | Door 2 |
|---|---|---|
| RX, ESP32 listens to the opener | **GPIO34** | **GPIO35** |
| TX, ESP32 talks to the opener | **GPIO25** | **GPIO26** |
| Opener RED wall button terminal | RED 1 on the board | RED 2 on the board |
| Opener WHITE wall button terminal | GND on the board | GND on the board |

Both doors share one 3V3 wire and one GND wire to the ESP32. On a lot of dev boards the pins are printed as D34, D35, D25 and D26, or just the numbers.

**Never connect the red wire straight to the ESP32.** It carries about 12 V and the ESP32 pins can only take 3.3 V.

## How the circuit works

![Schematic for both doors](docs/schematic.svg)

Both doors use the same circuit, so there are four transistors in total.

- **Receive (Q1 for door 1, Q3 for door 2).** The red wire goes through a 47k resistor to the base of a 2N3904. When the red wire is high the transistor switches on and pulls the RX pin low. When the red wire is low, the 10k pull-up brings the RX pin back to 3.3 V. That way the ESP32 can read a 12 V line without ever seeing 12 V.
- **Transmit (Q2 for door 1, Q4 for door 2).** The TX pin drives the base of a 2N2222 through two 1k resistors in parallel, which is about 500 ohms. When the TX pin goes high the transistor pulls the red wire to ground, the same way a wall control does it.
- **The 10k from each base to ground** keeps the transistors off while the ESP32 is starting, so nothing gets sent by accident.

Both directions come out inverted. The firmware already expects that, so there's nothing to change.

## Building the board

> **Note:** The perfboard version looks easy, but it's cramped and tight. If you're not comfortable with perfboard, maybe try the [PCB version](#theres-a-pcb-version-too-but-its-untested) instead. It's untested so far though, because I used a perfboard.

![Perfboard layout for both doors](docs/board-layout.svg)

You're looking at the component side. Columns run from 24 on the left to 1 on the right, and rows from A at the top to J at the bottom, same as the print on my board. If yours is numbered differently, go by the picture. When you flip the board over to solder, everything is mirrored.

**1. Transistors.** The flat side faces the screw terminals (row J). Looking at the flat side with the legs down, they read E, B, C from left to right.

| Transistor | E | B | C |
|---|---|---|---|
| Q1, 2N3904, door 1 receive | D20 | D19 | D18 |
| Q2, 2N2222, door 1 transmit | D16 | D15 | D14 |
| Q3, 2N3904, door 2 receive | D7 | D6 | D5 |
| Q4, 2N2222, door 2 transmit | D11 | D10 | D9 |

Check the datasheet for your own transistors first. Some 2N2222s, like the P2N2222A, have the legs the other way around.

**2. Resistors.** They stand upright, one leg straight down and the other bent over into the hole next to it. It doesn't matter which way around they go.

| Resistor | Door 1 | Door 2 | Connects |
|---|---|---|---|
| 47k | G19 to F19 | F8 to F7 | Red wire to receive base |
| 10k | E19 to E20 | E6 to E7 | Receive base to GND |
| 10k | E17 to E18 | A7 to B7 | 3V3 to RX (the pull-up) |
| 10k | E15 to E16 | E10 to E11 | Transmit base to GND |
| 1k | G15 to F15 | G10 to F10 | TX to transmit base |
| 1k | G16 to F16 | G11 to F11 | TX to transmit base, in parallel |

Don't skip the 3V3 pull-ups. GPIO34 and GPIO35 don't have any built in.

**3. Header and screw terminals.**

| Hole | Header pin | ESP32 |
|---|---|---|
| A14 | RX1 | GPIO34 |
| A13 | TX1 | GPIO25 |
| A12 | GND | GND |
| A11 | TX2 | GPIO26 |
| A10 | RX2 | GPIO35 |
| A9 | 3V3 | 3V3 |

The two screw terminal blocks sit side by side on row J: J16 is RED 1, J14 is GND, J12 is GND and J10 is RED 2.

**4. Connections on the back.** Use solder or bare wire, and join every hole in the line:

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

**5. Four insulated wires on the front** (the dashed lines):

| From | To | What it is |
|---|---|---|
| F18 | A14 | RX, door 1 |
| G15 | A13 | TX, door 1 |
| G11 | A11 | TX, door 2 |
| F17 | A9 | 3V3 for the door 1 pull-up |

Only have one door? Build the door 1 half plus the ground line, and set `doors` to 1 in the settings later.

### There's a PCB version too, but it's untested

![Both sides of the PCB version](PCB_Layout/preview/GarageDoorBoard_both_sides.png)

If you'd rather order a board than wire up a perfboard, there's a PCB design in [`PCB_Layout`](PCB_Layout/). It has the same parts and the same wiring as the perfboard, on a single copper layer because that's cheaper and easier to make. The folder has the KiCad project and a parts list, and the finished Gerber files are in there too, as [one zip](PCB_Layout/GarageDoorBoard_01_00_07_manufacturing.zip) you can upload to a PCB manufacturer.

**Nobody has built or tested it yet, me included, so there's no guarantee it works.** What runs on my doors is the perfboard above. The PCB was only checked on the computer: KiCad finds no errors, and the wiring matches the perfboard connection by connection. If you try one, do the checks below first.

It's made to fit a cheap 134 x 70 x 25 mm project box, the kind you find on AliExpress. There's a [drawing of the box](PCB_Layout/preview/box.svg) with all the measurements, so you can match it to whatever you find. The fit hasn't been tried either, so read the [notes in the folder](PCB_Layout/README.md) before you order.

### Check it before you connect it

With nothing connected to the board, use the ohms range:

| Red probe | Black probe | Should read about |
|---|---|---|
| RED 1 | GND | 57k |
| RED 2 | GND | 57k |
| 3V3 | RX1 | 10k |
| 3V3 | RX2 | 10k |
| GND | TX1 | 10.5k |
| GND | TX2 | 10.5k |
| 3V3 | GND | No connection |

If anything reads close to zero, you have a solder bridge somewhere. Find it before you go any further.

Then [put the firmware on the ESP32](#compiling-and-flashing-the-firmware), connect the six header wires, and power it from USB with the openers still disconnected. RX1 and RX2 should both sit at about 3.3 V, and TX1 and TX2 at about 0 V.

### Connecting it to the openers

1. Measure the DC voltage between the red and white wall button terminals on each opener. Mine reads 12.49 V, and the resistor values are picked for that. If yours is well over 15 V, stop and work out the resistors again.
2. Unplug the opener before you touch the terminals.
3. Connect the wires. The ones for the wall button stay where they are, the new ones go on the same two screws.

| Screw terminal | Goes to |
|---|---|
| RED 1 (J16) | Red wall button terminal, door 1 opener |
| GND (J14) | White wall button terminal, door 1 opener |
| GND (J12) | White wall button terminal, door 2 opener |
| RED 2 (J10) | Red wall button terminal, door 2 opener |

Leave the safety sensor wires alone. If the red wires of the two doors end up swapped, the board still works, the doors just have each other's names. The **Swap doors** button on the web page fixes that.

## Compiling and flashing the firmware

**There are no ready-made binaries here, on purpose.** This thing opens your garage, so you shouldn't have to trust a file you can't look inside. You get the full source, you compile it yourself, and then you know exactly what's running on your board. If you find a compiled `.bin` of this somewhere else, it didn't come from me.

You don't need to know how to program. It's all in the Arduino IDE, which is free.

### 1. Install the Arduino IDE and the ESP32 package

1. Install the [Arduino IDE](https://www.arduino.cc/en/software), version 2.
2. Open **File > Preferences** and paste this into **Additional boards manager URLs**:

   ```
   https://espressif.github.io/arduino-esp32/package_esp32_index.json
   ```

3. Open **Tools > Board > Boards Manager**, search for **esp32**, and install **esp32 by Espressif Systems**, version **4.0.0**. Pick that version from the list, because it's the one this was built and tested with. It's a big download, a couple of GB.

You don't need to install any libraries. Matter and everything else comes with that package.

### 2. Get the code

1. On this page, click the green **Code** button, then **Download ZIP**, and unpack it.
2. Open the folder `GarageDoor_01_00_32` and double-click `GarageDoor_01_00_32.ino`.

Keep the `.ino` in a folder with the same name, or Arduino won't open it properly. There's nothing to fill in before you compile. Your Wi-Fi details go in later, on the board's own setup page, so they never end up in the code. The settings at the top of the file (pins, timing, names) can stay as they are if you built the board like the drawing.

### 3. Pick the board settings

Plug the ESP32 into your computer with a USB cable that carries data, not just power. Then under **Tools**, set:

| Setting | Value |
|---|---|
| Board | **ESP32 Dev Module** (under esp32) |
| Partition Scheme | **No FS 4MB (2MB APP x2)** |
| Port | The one that shows up when you plug the board in |

Leave everything else on its default. The partition scheme is the one people will miss. Without it the firmware doesn't fit, or you lose updates over Wi-Fi.

If no port shows up, try another cable first. After that, install the driver for the USB chip on your board, usually a CH340 or a CP2102.

If the board had something else on it before, also set **Erase All Flash Before Sketch Upload** to **Enabled** for this first upload. Set it back to **Disabled** afterwards, because it wipes your Wi-Fi settings and the Google Home pairing too.

### 4. Compile it

Click the check mark (**Verify**) at the top left. The first time is slow because Matter is huge. It took about half an hour on my PC, so it isn't stuck.

At the end you should see something like this:

```
Sketch uses 2018417 bytes (99%) of program storage space. Maximum is 2031616 bytes.
```

99% is normal. If it says the sketch is too big, check the partition scheme again.

### 5. Flash it

1. Click the arrow (**Upload**).
2. If it sits at `Connecting...` and then gives up, hold the **BOOT** button on the ESP32 while it's connecting and let go once it starts writing.
3. When it's done, the board restarts by itself. If nothing seems to happen, press the **EN** or **RST** button.

To check that it's alive, open **Tools > Serial Monitor**, set it to **115200 baud**, and set the line ending to **Both NL & CR**. Type `version` and press enter, and it should answer with the version number. `help` shows everything else it can do.

The first flash has to be over USB. Do it at your desk, before the board goes up near the ceiling.

### 6. Updating later, without the cable

1. In the Arduino IDE, use the same board settings and click **Sketch > Export Compiled Binary**.
2. Click **Sketch > Show Sketch Folder** and open the `build` folder, then the folder inside it. The file you want ends in **`.ino.bin`**. Don't use the ones with `bootloader`, `partitions` or `merged` in the name.
3. Open the board's web page, go to **System**, pick that file under **Firmware update** and press **Install update**.

Your settings and the Google Home pairing stay. The new version has to start, get the web page working and get Matter running within 5 minutes, or the board goes back to the old one by itself. After an update, check that both doors are still closed.

## First start

1. The board makes its own Wi-Fi network called `GarageDoor-` and four characters. Connect to it with your phone. A setup page should pop up. If it doesn't, go to `http://192.168.4.1`.
2. Pick your home Wi-Fi, type the password and save. It has to be a 2.4 GHz network.
3. The board restarts and joins your Wi-Fi. Give it a minute, then open `http://garage-door.local` (or its IP address, which you'll find in your router).
4. Check that both doors show a real state. If it says **No answer from the opener**, press **Check wiring** on that page. It looks for swapped signal wires and corrects them in software. It only asks for status while it does that, so it doesn't move the doors. If it still doesn't answer, check your soldering and the red and white wires.
5. Run each door from fully closed to fully open and back once, without stopping it on the way. The board times it, and uses that to work out how far open the door is. That makes the percentage an estimate. Fully open and fully closed come from the opener itself.
6. Go through the **Configuration** page. I'd set a web password (`web.pass`), because there isn't one until you do. Also set your time zone (`tz`), since it starts on Eastern time with Canadian time servers. It wants the POSIX format, for example `PST8PDT,M3.2.0,M11.1.0` for Pacific time.

If doors 1 and 2 are the wrong way around, press **Swap doors**. No need to touch the wires.

## Adding it to Google Home

This is a DIY device, so it isn't Matter certified, and Google only accepts uncertified devices that you've registered yourself. It's free and you only do it once.

**Part 1: tell Google about it**

1. Go to the [Google Home Developer Console](https://console.home.google.com/projects) and sign in with **the same Google account your Google Home uses**. This matters, because Google only lets accounts that belong to the project add the device.
2. Click **Create project** and give it any name.
3. Click **Add integration** and go through the Matter pages (**Next: Develop**, then **Next: Setup**).
4. Fill in:
   - Product name: anything, for example Garage Door
   - Device type: **Blinds** (it may be listed as window covering)
   - Vendor ID: **Test VID**, then **0xFFF1**
   - Product ID: **0x8000**
5. Click **Save & continue**, then **Save**. That's it. I didn't have to restart my hub.

**Part 2: add the doors**

1. Put your phone on the same Wi-Fi as the board.
2. Open the board's web page and go to **Smart Home**. There's a QR code and a pairing code.
3. In the Google Home app, tap to add a device and choose a **Matter** device. Google moves these menus around, so the wording may be a bit different.
4. Scan the QR code, or type in the pairing code. If it warns you that the device isn't certified, accept it. That's normal for a DIY device.
5. Give the doors names and put them in a room.

If it says it can't find the device, press **Open pairing window** on the Smart Home page and try again. It stays open for 15 minutes.

**What you'll see**

**The doors show up as blinds, and they need to stay that way.** It looks a bit silly, but it's the type that works properly: open, close, and the position. The setting for it is `matter.type`, it's already on `covering`, so just leave it alone.

"Hey Google" works too. I've tested it on my doors. Use the name you gave the door, for example "Hey Google, close the left garage door".

There's also a real garage door type in the settings (`matter.type` set to `closure`). Google shows the right icon with it, but when I tried it, opening and closing gave an error in the app. So don't use it yet, unless you want to help figure out why. If you change the type you have to remove the device and pair it again.

You'll also get two extra open/close sensors for each door. One opens when the door has been left open too long, the other when it's been stopped part way too long. Both are set to 10 minutes (`alert.open_min` and `alert.partial_min`). Give them clear names, then make an automation in Google Home that sends you a notification when one of them opens.

To find out which sensor is which, use the **Console** page. `matter alert 1 open` sets off the "left open" sensor for door 1, `matter alert 1 part` sets off the other one, and `matter alert 1 clear` resets them. The doors don't move.

The web page also has steps for Apple Home. I haven't tried that one.

## Good to know

- For the first minute or so after a restart, the web page might say it's busy. The ESP32 is short on memory while Matter starts. Wait a bit and refresh.
- If the board crashes or restarts itself three times without running for at least 3 minutes in between, it starts in safe mode. The doors, Matter and MQTT are off, but Wi-Fi, the web page and the console still work, so you can update it. Unplug it and plug it back in to get out. A power cut never puts it in safe mode.
- Restarting the board shouldn't move a door. An early version did open my Security+ 1.0 door on a restart. That's fixed, and I tested it on the real door with a restart and with a power cut.
- There's a serial console at 115200 baud. Type `help`. The web page has the same console.

## How it works, in short

The red wire carries a serial signal between the wall button and the opener. The board listens to it and sends the same kind of messages a real wall control would. Each door has its own port on the ESP32 and runs separately.

On the other side the ESP32 is a Matter device on your Wi-Fi, so your Google hub talks to it directly at home. The board doesn't use any cloud service. The only thing it gets from the internet is the time.

## What's in here

| | |
|---|---|
| `GarageDoor_01_00_32/GarageDoor_01_00_32.ino` | The whole firmware in one file. Settings are at the top |
| `GarageDoor_01_00_32/web/` | The web pages in readable form. They're already inside the `.ino` |
| `GarageDoor_01_00_32/tools/mkwebpage.py` | Only needed if you change the web pages. It puts them back into the `.ino` |
| `docs/` | The schematic and the board layout |
| `PCB_Layout/` | A PCB version of the board, **untested**. KiCad project, finished Gerber files and parts list |

This version is my working firmware merged into one file. I tested the merged file on a spare board on my desk: start-up, restarts, web page and Wi-Fi update. It hasn't been on my own doors yet. Those run the version right before it, which has the same door code split over several files.

## Safety

A garage door is heavy and can hurt someone.

- **You can't stop a moving door from this board.** From the moment you tell it to close, including while the light is flashing, it ignores every command until the door has finished, and that includes Stop. To stop a door, use the wall button or your remote. The opener's own safety sensors aren't touched by any of this.
- Keep those safety sensors connected and working.
- Leave the warning flash on if you close the door when you can't see it.

You're using this at your own risk, there's no warranty.

This project has nothing to do with Chamberlain, LiftMaster or Google.

## Thanks and licence

- [gdolib](https://github.com/konnected-io/gdolib) by Konnected does the talking to the opener. It's changed here to run two doors, plus fixes for Security+ 1.0
- [secplus](https://github.com/argilo/secplus) by Clayton Smith does the Security+ encoding
- The [ratgdo](https://github.com/ratgdo) projects, for working out a lot of how these openers behave

Licensed under the GPLv3, because gdolib is. See [LICENSE](LICENSE).
