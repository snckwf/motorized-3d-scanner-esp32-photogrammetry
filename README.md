# Motorised 3D scanner with ESP32 and smartphone

[![Motorised 3D scanner with ESP32 and smartphone](images/cover.png)](https://www.emgi.it/en/2026/12/27/motorised-3d-scanner-esp32-smartphone/)

A motorised turntable for **photogrammetry**: an **ESP32** turns the object one small step at a time and at every stop your phone takes a photo. Web page, OLED display, button and buzzer. The photos can be taken by hand, by the ESP32 over **Bluetooth**, or by a **PC program** that also builds the 3D model.

## 📖 [Read the full article on eMGi.it](https://www.emgi.it/en/2026/12/27/motorised-3d-scanner-esp32-smartphone/)

Parts list, costs, 3D printed parts, assembly guide and settings are all there, in one complete download.

## 📦 Download the electronics

**[3d-scanner-esp32-electronics.zip](https://github.com/snckwf/motorized-3d-scanner-esp32-photogrammetry/raw/main/3d-scanner-esp32-electronics.zip)** (0.8 MB): the ESP32 sketch, the PC program in Python, the wiring guide (PDF), the schematic, the wiring diagram and the button board.

**Hardware:** ESP32 DevKit 30 pins, 28BYJ-48 5 V stepper with ULN2003, 0.96" I2C OLED, push button, passive buzzer with BC337, 5 V 2 A power supply.

⚠️ Upload the firmware **before** closing the base, and never connect the ESP32 USB port and the 5 V socket together. The web page has no password: use it only on your home network.

## License

Code: [MIT](LICENSE) · guides, diagrams and images: [CC BY-SA 4.0](https://creativecommons.org/licenses/by-sa/4.0/)

RealityScan and 3DF Zephyr are trademarks of their owners; this is an independent project.

**Massimiliano Sandrin** · [eMGi.it](https://www.emgi.it/en/)
