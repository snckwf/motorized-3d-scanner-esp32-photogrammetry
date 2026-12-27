# 3D scanner: PC program

Versione italiana: [LEGGIMI.md](LEGGIMI.md)

Motorized turntable with an ESP32 for photogrammetry. Press **AVVIA** (Start): the scanner turns the platter, the phone takes the photos, the PC copies them and creates the 3D model. All settings are on the web page, no commands to type.

**Use the firmware and the PC program from the same edition of this repository.** If you update one, update the other too.

**The web page, the display and the messages of the PC program are in Italian.** The main labels are translated in the table below.

## Main labels

| Italian | English |
|---|---|
| AVVIA | Start |
| Pausa / Riprendi | Pause / Resume |
| Continua | Continue (after moving the phone to the next height) |
| Stop | Stop |
| Pronto per la scansione / Non ancora pronto | Ready to scan / Not ready yet |
| Impostazioni / Impostazioni avanzate | Settings / Advanced settings |
| Salva impostazioni | Save settings |
| Modo | Mode |
| Automatico: scatta il PC | Automatic: the PC shoots |
| Automatico: scatta l'ESP32 via Bluetooth | Automatic: the ESP32 shoots over Bluetooth |
| Manuale: scatto io al bip | Manual: I shoot at the beep |
| Nome dell'oggetto | Object name |
| Crea il modello 3D | Create the 3D model |
| Foto per giro / Orbite | Photos per turn / Orbits |
| Rete WiFi, Cerca reti, Collega | WiFi network, Search networks, Connect |
| CAMBIA ALTEZZA | Change height |
| COPIA FOTO / CREO IL MODELLO | Copying photos / Creating the model |
| Modello pronto / Foto copiate | Model ready / Photos copied |
| NON PRONTO / NON PARTE | Not ready / Does not start |

## What you need

- The assembled scanner. The connections are in the wiring guide (`guides/wiring_guide_en`).
- A PC with Windows 10 or 11, on the same WiFi network as the scanner.
- An Android phone, a USB cable **that also carries data** and a steady support for the phone.

| Program | Where to get it | What it does |
|---|---|---|
| Python 3.9 or later | https://www.python.org/downloads/ | runs the PC program |
| Android Platform-Tools | https://developer.android.com/tools/releases/platform-tools | talks to the phone (`adb`) |
| RealityScan 2.x | https://www.realityscan.com | creates the 3D model; without it you only get the photos |
| arduino-cli or Arduino IDE | https://www.arduino.cc/en/software | uploads the firmware to the ESP32 |

## 1. Firmware

**Upload it before closing the base:** once the base is closed, the USB port of the ESP32 cannot be reached.

You need the `esp32` core by Espressif and the `U8g2` and `NimBLE-Arduino` libraries. The partition scheme must be **Minimal SPIFFS**: the program does not fit in the default one. From the repository folder:

```
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs firmware/scanner_3d
arduino-cli upload  --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs -p COMx firmware/scanner_3d
```

Replace `COMx` with your port. The Arduino IDE procedure is in the assembly guide (`guides/assembly_guide_en`).

## 2. WiFi

1. At the first start the scanner opens the `Scanner3D-Setup` network, factory password `scanner3d`. Connect with your phone. To change the password, edit `AP_PASSWORD` in the sketch before uploading it (at least 8 characters).
2. Open `http://192.168.4.1`, section **Rete WiFi**, choose your network and press **Collega**.
3. Go back to your home network and open `http://scanner3d.local`. If it does not open, use the address shown on the display.

## 3. PC

1. Install Python. In the first window tick **Add python.exe to PATH**.
2. Install Platform-Tools in one of these ways:
   - from a command window: `winget install Google.PlatformTools`
   - or download the zip and put the `platform-tools` folder next to `scanner_pc.py`.
3. Install RealityScan with the Epic Games Launcher and **open it once by hand** to log in, otherwise it cannot start by itself.

The program finds `adb` and RealityScan by itself.

## 4. Phone

1. Settings, About phone, Software information: tap **Build number** 7 times.
2. In **Developer options** turn on **USB debugging**. **Stay awake** while charging is also recommended.
3. Connect the cable, unlock the screen and accept **Allow USB debugging**, with the box for this computer ticked.
4. Set up the camera: no HDR and no flash, focus and exposure locked if the phone allows it. If the camera is already open, the program leaves it in the mode you chose.

The program deletes nothing from the phone and does not remove the screen lock: you unlock it yourself.

## 5. First scan

1. On the PC double-click **`avvia_scanner.bat`** and leave the window open.
2. Open `http://scanner3d.local`, choose the mode **Automatico: scatta il PC**, type the object name and save.
3. **Pronto per la scansione** must appear at the top. If something is missing, the page says what to do.
4. Put the object on the platter and the phone on its support, then press **AVVIA** (or the button on the scanner).
5. At the end of each orbit the scanner asks you to change the camera height: move the phone and press **Continua**.
6. At the end the page and the display say **Modello pronto**. Photos and model are in `scansioni`, in a folder named with date and object.

For the next object just change the name and press AVVIA again. **Stop** ends the scan: the photos already taken are still copied.

To start the program together with Windows: `attiva_avvio_automatico.bat`. To undo it: `disattiva_avvio_automatico.bat`.

## PC settings (optional)

Usually not needed. To change them, copy `config.esempio.json` to `config.json` and edit only the items you care about. Use `/` in paths.

| Item | Meaning |
|---|---|
| `esp32` | scanner address if `scanner3d.local` does not work, for example `http://ADDRESS_ON_THE_DISPLAY` |
| `adb`, `realityscan` | path of the program; empty = automatic search |
| `seriale_telefono` | which phone to use if you connect more than one (shown by `adb devices`) |
| `tasto_scatto` | 27 shutter, 24 volume up, 25 volume down |
| `cartella_telefono` | where the camera saves the photos |
| `cartella_uscita` | where to copy photos and models |
| `apri_fotocamera` | `false` if you prefer to open the camera yourself |
| `attesa_foto_s` | maximum seconds to save a photo |
| `lancia_realityscan`, `maschere_ai`, `triangoli` | only for the `scansiona` and `elabora` commands; with AVVIA the web page settings count |

Commands, if you want them: `avvia_scanner.bat prova` checks everything and takes one photo, `avvia_scanner.bat scansiona NAME` runs a single scan, `avvia_scanner.bat elabora FOLDER` builds the model again from photos already copied.

## Common problems

| What you see | What to do |
|---|---|
| Il programma sul PC non risponde (the PC program does not answer) | open `avvia_scanner.bat`; PC and scanner must be on the same network, not the guest one |
| The window says the ESP32 does not answer | write the address shown on the display in `config.json`, item `esp32` |
| Phone not connected | change the cable (many only charge), check USB debugging |
| Phone not authorised | unlock the screen and accept the request; if it does not appear, unplug the cable and plug it in again |
| Phone locked | unlock the screen, then AVVIA or Riprendi; set a longer screen timeout |
| No new photo | the camera must be open; try `tasto_scatto` 24 or 25 and check `cartella_telefono` |
| The phone asks which camera app to use | choose one with **Always** |
| The PC stops answering during a scan | open `avvia_scanner.bat` again and press Riprendi: it continues from where it was |
| RealityScan not found or in error | open it once by hand; the photos are saved, build the model again with `elabora` |
| It stops after a while | turn off PC sleep during scans |
| Incomplete model | more diffused light, plain background, matt object; AI masks help but are slow |

## Security

The web page **has no password**: anyone on your network can use it. Use it only on your home network and never open the scanner to the Internet. If you share this folder, leave out `config.json` and `scansioni`: they contain your paths and your photos.

Last modified: 27/12/2026
