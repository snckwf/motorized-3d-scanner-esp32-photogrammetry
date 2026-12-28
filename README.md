# Motorized 3D scanner with ESP32 and smartphone (photogrammetry)

> 📖 **Full article with step-by-step explanations (in Italian):**
> **[Scanner 3D motorizzato con ESP32 - www.emgi.it](https://www.emgi.it/2026/12/27/scanner-3d-motorizzato-esp32-smartphone/)**
>
> More electronics, Arduino, ESP32, Home Assistant and 3D printing projects at **[www.emgi.it](https://www.emgi.it)**

![Motorized 3D scanner with ESP32 and smartphone](images/cover.png)

Put an object on the turntable and press one button. The scanner turns it a small step at a time, and at every stop the phone takes a photo. At the end the PC puts the photos together and builds the 3D model, with shape and colours.

This is **photogrammetry**: no laser, just many good photos. An **ESP32** moves the turntable by exactly the same angle every time. Around it there are two optional parts, a **three-sided backdrop** and a **phone stand with three click stops**. You can start with the turntable alone and use a tripod.

[![3D animation of the scanner](images/scanner_3d_en.gif)](video/scanner_3d_en.mp4)

*3D animation*

## What it does

- **exact steps**: from 8 to 120 photos per turn, 36 by default
- **waits until everything is still** before each photo
- **web page** on the ESP32 for control and settings, no app to install
- **display, button and buzzer** on the console
- **pauses by itself** if the phone is disconnected, then resumes from the same photo
- **objects up to about 20 cm and 2 kg**, on a 25 cm turntable
- **two turntables**, white and black, swapped without tools
- **optional phone stand**: three stops at 15, 35 and 60 degrees, always 60 cm from the object

### Three ways to shoot

| Mode | Who takes the photo | What you need |
|---|---|---|
| Manual | you, at the beep | any phone or camera |
| Bluetooth | the ESP32, seen by the phone as a remote control | a phone that shoots with the volume key |
| Automatic with PC | the PC, over USB | Windows PC and Android phone |

In the third mode you press **AVVIA** (Start), then you only move the phone to the next height between one turn and the next. The PC takes the photos, copies them and builds the model with RealityScan. The photos are also compatible with 3DF Zephyr Free, which accepts up to 50 photos.

![Turntable and console (render)](images/scanner.png)

## Step-by-step guides

| Guide | English | Italian |
|---|---|---|
| Assembly | [PDF](guides/assembly_guide_en.pdf) · [HTML](guides/assembly_guide_en.html) | [PDF](guides/guida_montaggio.pdf) · [HTML](guides/guida_montaggio.html) |
| Wiring | [PDF](guides/wiring_guide_en.pdf) · [HTML](guides/wiring_guide_en.html) | [PDF](guides/guida_cablaggio.pdf) · [HTML](guides/guida_cablaggio.html) |
| Backdrop | [PDF](guides/backdrop_guide_en.pdf) · [HTML](guides/backdrop_guide_en.html) | [PDF](guides/guida_sfondo.pdf) · [HTML](guides/guida_sfondo.html) |
| Phone stand | [PDF](guides/phone_stand_guide_en.pdf) · [HTML](guides/phone_stand_guide_en.html) | [PDF](guides/guida_supporto_telefono.pdf) · [HTML](guides/guida_supporto_telefono.html) |

## Hardware

| Part | Qty | Notes |
|---|---|---|
| ESP32 DevKit, 30 pins, 51×28 mm | 1 | mounting holes at 47.4×23.8 mm |
| 28BYJ-48 stepper motor, **5 V** | 1 | check the label, a 12 V one exists |
| ULN2003 module | 1 | motor driver |
| 0.96" I2C OLED display, 128×64 | 1 | SSD1306 or SSD1315 |
| USB-C panel socket, 2 wires | 1 | 15.6×9.3 mm front |
| 12×12 mm push button with square cap | 1 | on the console |
| Passive magnetic buzzer 12085, 42 Ω | 1 | always through the transistor |
| BC337 transistor | 1 | drives the buzzer |
| 1N4148 diode | 1 | across the buzzer |
| 1 kΩ and 10 kΩ resistors | 1 + 1 | transistor base |
| 470 µF 25 V capacitor | 1 | on the 5 V of the ULN2003 |
| Perfboard, 20×32 mm | 1 | button and transistor |
| 5 V 2 A power supply, USB-A output | 1 | with a USB-A to USB-C cable |

| Hardware | Scanner | Phone stand |
|---|---|---|
| M3×12 countersunk screw | 20 | 42 |
| M3×16 countersunk screw | 6 | 40 |
| M3×10 cap screw | 2 | – |
| M3 nut | 2 | 40 |
| M2.5×8 self-tapping screw | 10 | – |
| M4×25 hex head screw | – | 7 |
| M4 nut | – | 11 |
| 16014 bearing, 70×110×13 mm | 1 | – |
| Ballast in closed bags | 300-500 g | **at least 1 kg** |
| Thin cable ties | 2 | 1 |

The backdrop has no screws. It needs 6 A4 sheets for the three sides and 4 for the table.

## 3D printing

There are 51 files for 113 parts: 22 files for scanner and backdrop, 29 for the stand. **Backdrop and phone stand are optional.**

| Part | Filament | Weight | Time |
|---|---|---|---|
| Scanner | matt PLA, black and white | about 812 g | about 27 h |
| Scanner | black PETG | about 275 g | about 13 h |
| Scanner | TPU | about 4 g | half an hour |
| Backdrop (optional) | matt black PLA | about 826 g | about 35 h |
| Phone stand (optional) | matt black PLA | about 1417 g | about 53 h |
| Phone stand (optional) | black PETG | about 358 g | about 19 h |
| Phone stand (optional) | TPU | about 2 g | a quarter of an hour |

The scanner alone needs about **1091 g and 40 hours**, everything together about **3.7 kg and 147 hours**. Weights and times are calculated by the slicer.

Ready projects for the Anycubic Kobra 3 Max (Anycubic Slicer Next) are in [`3mf/`](3mf): [scanner](3mf/scanner_kobra3max.3mf), [backdrop](3mf/backdrop_kobra3max.3mf), [phone stand](3mf/phone_stand_kobra3max.3mf) and [two-colour marker ring](3mf/marker_ring_two_colours.3mf). Quantities, walls, infill and brims are already set, with one filament per plate (two for the ring).

- 0.2 mm layers, 0.4 mm nozzle, 3 walls, 15 % infill for the normal parts
- **no print supports**: every file is already oriented
- **stronger gears**: ring gear with 4 walls and 40 %, pinion with 4 walls and 60 %
- **PETG** for motor plate, gears and bearing retainers, because the motor gets warm
- **stand**: arch with 4 walls and 25 %, carriages, head and clamp in PETG with 4 walls and 40 %
- **matt colours only**: shiny filament makes reflections, and reflections become false points
- **two-colour marker ring**: change the filament from white to black at 2.4 mm, or use the 3MF
- **smallest bed**: 280×255 mm for the scanner, about 300×300 mm for the backdrop frames, 250×250 mm for the stand

![Printed parts of scanner and backdrop, numbered (render)](images/printed_parts.png)

![Printed parts of the phone stand, numbered (render)](images/printed_parts_stand.png)

| Folder | Parts |
|---|---|
| `stl/1_black_pla` | `base_shell`, `platter_carrier`, `marker_pin_x3`, `control_panel`, `oled_clip_x2` |
| `stl/2_black_petg` | `motor_plate`, `ring_gear`, `pinion`, `outer_bearing_retainer`, `inner_bearing_retainer` |
| `stl/3_black_tpu` | `tpu_foot_x4` |
| `stl/4_white_and_black_pla` | `turntable_x2`, `marker_hole_plug_x6`, `marker_ring` |
| `stl/5_backdrop_black_pla` | `backdrop_frame_x6`, `backdrop_straight_foot_x5`, `backdrop_top_joint_x3`, `backdrop_corner_bottom_right`, `backdrop_corner_bottom_left`, `backdrop_corner_top_right`, `backdrop_corner_top_left`, `backdrop_clip_x14` |
| `stl/6_stand_black_pla` | `stand_arch_1_right`, `stand_arch_2_right`, `stand_arch_3_right`, `stand_arch_shoulder_right`, `stand_rail_1_right`, `stand_rail_2_right`, `stand_rail_3_right`, `stand_arch_1_left`, `stand_arch_2_left`, `stand_arch_3_left`, `stand_arch_shoulder_left`, `stand_rail_1_left`, `stand_rail_2_left`, `stand_rail_3_left`, `stand_arch_crossbar_x4`, `stand_slide`, `stand_rail_crossbar_x3`, `stand_console_dock` |
| `stl/7_stand_black_petg` | `stand_carriage_right`, `stand_carriage_left`, `stand_end_stop_x2`, `stand_release_button_x2`, `stand_knob_x7`, `stand_head_plate`, `stand_clamp_guide`, `stand_clamp_jaw`, `stand_rail_shoe_x4`, `stand_cable_clip_x4` |
| `stl/8_stand_black_tpu` | `stand_tpu_pad_x8` |

`_x2` or `_x14` in a file name is the number of copies to print. Quantity, orientation, walls, weight and time of every part are in [stl/README.md](stl/README.md).

## Assembly

1. **Upload the firmware to the bare board** and test the electronics on the table. Once the base is closed the USB port of the ESP32 **cannot be reached**.
2. Push the four TPU feet into the base and glue the USB-C socket from inside.
3. Fix the ULN2003 with two cable ties and the ESP32 **upside down**, pins up, with four M2.5×8 screws.
4. Fit buzzer, button board and display on the control panel. The display screws must only touch: do not tighten them, or the glass cracks.
5. Pass the wires through the two channels of the console and close the panel with four M3×12.
6. Fit the motor on its plate with the M3×10 screws, loosely, then the pinion.
7. Press the bearing into the ring gear, close the outer retainer with six M3×12, lower everything onto the hub and close the inner retainer with four M3×12.
8. **Set the gear play**: move the motor until the ring gear turns freely, with very little play, then tighten.
9. Screw on the platter carrier with six M3×16.
10. Put the ballast in the two side bays, plug in the motor, **test again** and close the base from below with six M3×12.
11. Drop the white or black turntable in place.

![Exploded view (render)](images/exploded.png)

![Gears and bearing (render)](images/drivetrain.png)

![Electronics in the base (render)](images/electronics.png)

![Backdrop for A4 sheets (render)](images/backdrop.png)

## Phone stand

The phone slides along an arch with **three click stops**: 1 = 15°, 2 = 35°, 3 = 60°. The lens always stays 60 cm from the centre of the object and aimed at it, so there is nothing to measure when you change height.

> ⚠️ **Ballast required: at least 1 kg in the tray of the slide, better 2.** Use closed bags of sand or weights. Without it, at the 60 degree stop a small sideways push is enough to tip the stand over with the phone.

- **Stops**: loosen the two carriage knobs, pull the right button and push up. To go down pull both buttons and hold the head. Tighten the knobs after the click.
- **Safety ratchet** on the left, every 2.5 degrees: if the head slips, it drops 29 mm at most.
- **Rails with a millimetre scale**, from 450 to 700 mm. The dock at the front fits around the console and keeps everything in line.
- **Tilting head** with a mark every 5 degrees. At 600 mm the aim is right at all three stops for an object about 20 cm tall. For other distances the guide has a table of calculated values.
- **Compatible phones**: width from 62 to 90 mm, case included, landscape or portrait. The model was checked with 158×76×7 mm and 166×90×14 mm.
- **Centre the lens** on the middle of the plate and keep the jaws away from the cameras.

![The complete phone stand (render)](images/stand.png)

![Carriage with the stop button (render)](images/stand_stop.png)

![Rails with the millimetre scale (render)](images/stand_rails_scale.png)

![Head and phone clamp (render)](images/stand_head_clamp.png)

Assembly in short, with all sixteen steps in the [guide](guides/phone_stand_guide_en.pdf):

1. Prepare the seven knobs with the M4×25 screws and put the M4 nuts in the parts: later they cannot be reached.
2. Slide the four shoes into the rails **before** joining them.
3. Join the rails, screw the slide to the shoes and check that it runs freely.
4. Fit the shoulders, then the arch, one section at a time, with the lettering on the outside.
5. Slide the two carriages on from the top and close the arch with the end stops.
6. Fit plate, clamp and cable clips, then **put the ballast in the tray**.

## Wiring

![Schematic](images/schematic.png)

| ESP32 pin | Connection |
|---|---|
| D25, D26, D27, D33 | IN1, IN2, IN3, IN4 of the ULN2003 |
| D23 | 1 kΩ to the base of the BC337, for the buzzer |
| D19 | push button to GND |
| D21 | display SDA |
| D22 | display SCL |
| 3V3 | display VCC |
| VIN | +5 V |
| GND | common ground |

- **Never connect the buzzer straight to the pin.** It is a 42 Ω coil: at 3.3 V it takes about 78 mA, and an ESP32 pin allows 40 mA at most. The BC337 carries the current from the 5 V line.
- The 1N4148 goes across the buzzer, with the band towards +5 V. A 10 kΩ resistor goes from base to GND.
- **No 5 V on any ESP32 pin except VIN**, and 3.3 V only for the display.
- **Never use the ESP32 USB port and the 5 V socket together.**
- Before the first power-up check with a multimeter: no short between +5 V and GND, no 5 V on the GPIO pins, right polarity on the socket.
- Then connect one module at a time: ESP32, display, button and buzzer, motor.

![Button board and buzzer](images/button_board.png)

Wire by wire: [images/wiring_diagram.png](images/wiring_diagram.png). The [wiring guide](guides/wiring_guide_en.pdf) has wire lengths, soldering and tests.

## Firmware

**Upload it before closing the base.** **Use the firmware and the PC program from the same edition of this repository.** The web page **has no password**: use it only on your home network and never open it to the Internet.

1. In the Arduino IDE add `https://espressif.github.io/arduino-esp32/package_esp32_index.json` to the additional boards manager URLs.
2. Install the **esp32** core by Espressif Systems and the **U8g2** and **NimBLE-Arduino** libraries.
3. Open `firmware/scanner_3d/scanner_3d.ino` and select the board **ESP32 Dev Module**.
4. Set the partition scheme to **Minimal SPIFFS**: with the default one the program does not fit.
5. If you like, change `AP_PASSWORD` in the sketch, at least 8 characters. Then upload.
6. Connect the phone to the `Scanner3D-Setup` network, factory password `scanner3d`, and open `http://192.168.4.1`.
7. In **Rete WiFi** choose your network and press **Collega**. From then on use `http://scanner3d.local`, or the address shown on the display.

## PC program

It is needed only for the automatic mode with the PC, on Windows 10 or 11. Details and settings are in [software/README.md](software/README.md).

1. Install Python 3.9 or later and tick **Add python.exe to PATH**.
2. Install Android Platform-Tools (`adb`): `winget install Google.PlatformTools`.
3. Install RealityScan and open it once by hand to log in. Without it you only get the photos.
4. On the Android phone tap **Build number** 7 times, then turn on **USB debugging** and accept the request of the PC.
5. Double-click `software/avvia_scanner.bat` and leave the window open. It finds `adb` and RealityScan by itself; if it does not, copy `config.esempio.json` to `config.json` and write the paths there.
6. Optional: `attiva_avvio_automatico.bat` starts the program together with Windows.

## Scanning

### Automatic, with the PC

1. Put the object on the turntable and the phone at stop 1, unlocked and connected to the PC.
2. On the web page choose **Automatico: scatta il PC**, type the object name and save. **Pronto per la scansione** must appear at the top.
3. Press **AVVIA**, on the page or on the console. If a photo does not arrive the scanner pauses, it never skips one.
4. When the display says **CAMBIA ALTEZZA**, move the phone to the next stop, wait a couple of seconds and press **Continua**.
5. After the last photo the PC copies everything and builds the model. Photos and OBJ model are in `software/scansioni`, in a folder with date and name.

### Manual

1. Choose **Manuale: scatto io al bip**. The **Zephyr Free** button sets 2 orbits of 24 photos, 48 in total.
2. Press **AVVIA**: at every beep the turntable is still and you have 5 seconds to shoot.
3. Change height when asked and press **Continua**.
4. Copy the photos to the PC and load them in the photogrammetry program: align, build the dense cloud and the mesh, add the texture, export.

Computing times, measured with **48 computer-generated photos**, not with real ones, on a PC with a GTX 1650: 55 seconds with RealityScan, less than 95 seconds with 3DF Zephyr Free. Real phone photos are larger and take longer.

![The web page (example data)](images/web_page_pc.png)

*La pagina web (dati di esempio) - the web page, with example data. On the phone: [images/web_page_phone.png](images/web_page_phone.png)*

### Main labels

**The web page, the display and the messages of the PC program are in Italian.**

| Italian | English |
|---|---|
| AVVIA | Start |
| Pausa / Riprendi | Pause / Resume |
| Continua | Continue, after moving the phone |
| Pronto per la scansione | Ready to scan |
| Impostazioni / Salva impostazioni | Settings / Save settings |
| Modo | Mode |
| Manuale: scatto io al bip | Manual: I shoot at the beep |
| Automatico: scatta l'ESP32 via Bluetooth | Automatic: the ESP32 shoots over Bluetooth |
| Automatico: scatta il PC | Automatic: the PC shoots |
| Nome dell'oggetto | Object name |
| Crea il modello 3D | Create the 3D model |
| Foto per giro / Orbite | Photos per turn / Orbits |
| Rete WiFi, Cerca reti, Collega | WiFi network, Search networks, Connect |
| CAMBIA ALTEZZA | Change height |
| Modello pronto | Model ready |

## Good photos

- **60 cm and 2x zoom**: a 20 cm object fits completely
- **three heights**, 15, 35 and 60 degrees; turn the object over for the bottom
- **lock focus and exposure**, no HDR, no flash
- **two diffused lights** at the sides
- **backdrop and table sheets of the same colour**: black for light objects, white for dark ones
- **marker ring** for smooth objects without details
- shiny or transparent objects need a matt scanning spray

![The three phone heights (render)](images/phone_heights.png)

## Files

| Folder | Content |
|---|---|
| `stl/` | parts sorted by part, colour and material, with a table of all the parts |
| `step/` | the same parts in STEP, `assembly.step` and `phone_stand_assembly.step` |
| `3mf/` | print projects for the Kobra 3 Max and two-colour marker ring |
| `source/` | parametric CadQuery source of scanner, backdrop and phone stand |
| `firmware/` | Arduino sketch for the ESP32 |
| `software/` | PC program for Windows |
| `guides/` | guides in English and Italian |
| `images/` | renders, schematics and web page |
| `video/` | 3D animation |
| `downloads/` | zip packages and a preview STL with all the parts |

Last modified: 28/12/2026

## License

- Code: [MIT](LICENSE)
- 3D models, diagrams and images: [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)

---

**Author:** Massimiliano Sandrin - **[eMGi.it](https://www.emgi.it)** · Questions and comments below the article on the website.
