# Scanner 3D: programma per il PC

English version: [README.md](README.md)

**Usa il firmware e il programma PC della stessa edizione di questo repository.** Se aggiorni uno, aggiorna anche l'altro.

Piatto girevole con ESP32 per la fotogrammetria. Premi **AVVIA** e lo scanner gira il piatto, il telefono scatta, il PC copia le foto e crea il modello 3D. Le impostazioni si cambiano dalla pagina web: non serve scrivere comandi.

## Che cosa serve

- Lo scanner montato: ESP32 DevKit WROOM-32, motore 28BYJ-48 con ULN2003, pulsante, cicalino, display OLED. I collegamenti sono nella guida di cablaggio (`guides/guida_cablaggio`).
- Un PC con Windows 10 o 11, sulla stessa rete WiFi dello scanner.
- Un telefono Android, un cavo USB **che passi anche i dati** e un supporto stabile per il telefono.

| Programma | Dove si trova | A cosa serve |
|---|---|---|
| Python 3.9 o successivo | https://www.python.org/downloads/ | fa girare il programma sul PC |
| Android Platform-Tools | https://developer.android.com/tools/releases/platform-tools | parla con il telefono (`adb`) |
| RealityScan 2.x | https://www.realityscan.com | crea il modello 3D; senza, avrai solo le foto |
| arduino-cli o Arduino IDE | https://www.arduino.cc/en/software | carica il firmware sull'ESP32 |

## 1. Firmware

**Caricalo prima di chiudere la base:** a base chiusa la presa USB dell'ESP32 non si raggiunge.

Servono il core `esp32` di Espressif e le librerie `U8g2` e `NimBLE-Arduino`. La partizione deve essere **Minimal SPIFFS**: con quella predefinita il programma non ci sta. Dalla cartella del repository:

```
arduino-cli compile --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs firmware/scanner_3d
arduino-cli upload  --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs -p COMx firmware/scanner_3d
```

Al posto di `COMx` metti la tua porta. La procedura con Arduino IDE è nella guida di montaggio (`guides/guida_montaggio`).

## 2. WiFi

1. Al primo avvio lo scanner apre la rete `Scanner3D-Setup`, password di fabbrica `scanner3d`. Collegati con il telefono. Per cambiarla modifica `AP_PASSWORD` nello sketch prima di caricarlo (almeno 8 caratteri).
2. Apri `http://192.168.4.1`, sezione **Rete WiFi**, scegli la tua rete e premi **Collega**.
3. Torna sulla rete di casa e apri `http://scanner3d.local`. Se non si apre, usa l'indirizzo scritto sul display.

## 3. PC

1. Installa Python. Nella prima finestra spunta **Add python.exe to PATH**.
2. Installa Platform-Tools in uno di questi modi:
   - da una finestra di comando: `winget install Google.PlatformTools`
   - oppure scarica lo zip e metti la cartella `platform-tools` accanto a `scanner_pc.py`.
3. Installa RealityScan con Epic Games Launcher e **aprilo una volta a mano** per fare il login, altrimenti non parte da solo.

Il programma trova `adb` e RealityScan da solo.

## 4. Telefono

1. Impostazioni, Informazioni sul telefono, Informazioni software: tocca 7 volte **Numero build**.
2. In **Opzioni sviluppatore** attiva **Debug USB**. Consigliato anche **Schermo sempre attivo** durante la carica.
3. Collega il cavo, sblocca lo schermo e accetta **Consenti debug USB**, con la spunta su questo computer.
4. Prepara la fotocamera: niente HDR né flash, messa a fuoco ed esposizione bloccate se il telefono lo permette. Se è già aperta, il programma la lascia nella modalità che hai scelto.

Il programma non cancella nulla dal telefono e non toglie il blocco dello schermo: lo sblocchi tu.

## 5. Prima scansione

1. Sul PC fai doppio clic su **`avvia_scanner.bat`** e lascia aperta la finestra.
2. Apri `http://scanner3d.local`, scegli il modo **Automatico: scatta il PC**, scrivi il nome dell'oggetto e salva.
3. In alto deve comparire **Pronto per la scansione**. Se manca qualcosa, c'è scritto che cosa fare.
4. Metti l'oggetto sul piatto, telefono sul supporto, e premi **AVVIA** (o il pulsante sullo scanner).
5. A fine giro lo scanner chiede di cambiare altezza alla camera: spostala e premi **Continua**.
6. Alla fine la pagina e il display dicono **Modello pronto**. Foto e modello sono in `scansioni`, in una cartella con data e nome.

Per l'oggetto dopo basta cambiare il nome e premere di nuovo AVVIA. **Stop** ferma tutto: le foto già fatte vengono copiate lo stesso.

Per far partire il programma insieme a Windows: `attiva_avvio_automatico.bat`. Per toglierlo: `disattiva_avvio_automatico.bat`.

## Impostazioni del PC (facoltative)

Di solito non servono. Per cambiarle copia `config.esempio.json` in `config.json` e modifica solo le voci che ti interessano. Nei percorsi usa `/`.

| Voce | Significato |
|---|---|
| `esp32` | indirizzo dello scanner se `scanner3d.local` non funziona, per esempio `http://INDIRIZZO_SUL_DISPLAY` |
| `adb`, `realityscan` | percorso del programma; vuoto = ricerca automatica |
| `seriale_telefono` | quale telefono usare se ne colleghi più di uno (lo mostra `adb devices`) |
| `tasto_scatto` | 27 scatto, 24 volume su, 25 volume giù |
| `cartella_telefono` | dove la fotocamera salva le foto |
| `cartella_uscita` | dove copiare foto e modelli |
| `apri_fotocamera` | `false` se preferisci aprirla sempre tu |
| `attesa_foto_s` | secondi massimi per salvare una foto |
| `lancia_realityscan`, `maschere_ai`, `triangoli` | valgono solo per i comandi `scansiona` ed `elabora`; con AVVIA contano quelli della pagina |

Comandi per chi li vuole: `avvia_scanner.bat prova` controlla tutto e fa una foto, `avvia_scanner.bat scansiona NOME` fa una scansione sola, `avvia_scanner.bat elabora CARTELLA` rifà il modello da foto già copiate.

## Problemi comuni

| Che cosa vedi | Che cosa fare |
|---|---|
| Il programma sul PC non risponde | apri `avvia_scanner.bat`; PC e scanner devono stare sulla stessa rete (non quella ospiti) |
| La finestra dice che l'ESP32 non risponde | scrivi in `config.json`, voce `esp32`, l'indirizzo che leggi sul display |
| Telefono non collegato | cambia cavo (molti caricano soltanto), controlla il debug USB |
| Telefono non autorizzato | sblocca lo schermo e accetta la richiesta; se non compare, stacca e riattacca il cavo |
| Telefono bloccato | sblocca lo schermo, poi AVVIA o Riprendi; allunga lo spegnimento automatico dello schermo |
| Nessuna foto nuova | la fotocamera deve essere aperta; prova `tasto_scatto` 24 o 25 e controlla `cartella_telefono` |
| Si apre la scelta tra più fotocamere | scegline una con **Sempre** |
| PC non risponde, a scansione iniziata | riapri `avvia_scanner.bat` e premi Riprendi: continua da dov'era |
| RealityScan non trovato o in errore | aprilo una volta a mano; le foto sono salvate, il modello si rifà con `elabora` |
| Si ferma dopo un po' | disattiva la sospensione del PC durante le scansioni |
| Modello incompleto | più luce diffusa, sfondo in tinta unita, oggetto opaco; le maschere AI aiutano ma sono lente |

## Sicurezza

La pagina web **non ha password**: chiunque sia sulla tua rete può usarla. Usala solo nella rete di casa e non aprire lo scanner verso Internet. Se condividi questa cartella, non includere `config.json` né `scansioni`: contengono i tuoi percorsi e le tue foto.

Ultima modifica: 27/12/2026
