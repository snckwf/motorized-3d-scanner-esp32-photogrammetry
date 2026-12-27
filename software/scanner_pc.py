#!/usr/bin/env python3
"""
scanner_pc.py - la parte sul PC dello scanner 3D: scatta le foto con un telefono Android
via USB, le copia e crea il modello con RealityScan.
Usalo con il firmware della stessa edizione. Python 3.9 o successivo, solo libreria standard.

  python scanner_pc.py                          ascolta: aspetta AVVIA e fa tutto da solo
  python scanner_pc.py prova                    controlla tutto e fa UNO scatto
  python scanner_pc.py scansiona tazza_blu      una scansione sola, con le opzioni di config.json
  python scanner_pc.py elabora CARTELLA         modello 3D da foto già copiate

Di solito basta il doppio clic su avvia_scanner.bat: il resto si fa dalla pagina web.
Le regolazioni facoltative stanno in config.json, accanto a questo file (vedi config.esempio.json).
Il programma non cancella mai nulla dal telefono e non aggira il blocco dello schermo.

Codici di uscita: 0 tutto bene, 1 errore, 2 uso o configurazione sbagliata,
3 scansione interrotta (le foto fatte vengono copiate lo stesso), 4 programma già aperto.
"""

import argparse
import datetime
import json
import os
import re
import shlex
import shutil
import socket
import subprocess
import sys
import tempfile
import threading
import time
import unicodedata
import urllib.error
import urllib.parse
import urllib.request
from pathlib import Path

VERSIONE = "1.2.0"
CARTELLA = Path(__file__).resolve().parent
INDIRIZZO_LOCALE = "http://scanner3d.local"
SITO_ADB = "https://developer.android.com/tools/releases/platform-tools"
SITO_REALITYSCAN = "https://www.realityscan.com"
FILE_BLOCCO = Path(tempfile.gettempdir()) / "scanner_3d_pc.lock"

ESTENSIONI = {".jpg", ".jpeg", ".heic", ".heif", ".dng", ".png"}
TASTI = {27: "scatto", 24: "volume su", 25: "volume giù"}
TRIANGOLI_MIN, TRIANGOLI_MAX = 1000, 100_000_000
OGNI_AVVISO_S = 1.5       # stato mandato all'ESP32
OGNI_CONTROLLO_S = 3.0    # controllo del telefono

# chiave: (valore se manca, minimo, massimo). Il tipo è quello del valore.
CHIAVI = {
    "esp32": (INDIRIZZO_LOCALE, None, None),
    "adb": ("", None, None),
    "seriale_telefono": ("", None, None),
    "tasto_scatto": (27, None, None),
    "cartella_telefono": ("/sdcard/DCIM/Camera", None, None),
    "cartella_uscita": ("scansioni", None, None),
    "realityscan": ("", None, None),
    "lancia_realityscan": (True, None, None),
    "maschere_ai": (False, None, None),
    "triangoli": (500_000, TRIANGOLI_MIN, TRIANGOLI_MAX),
    "apri_fotocamera": (True, None, None),
    "attesa_fotocamera_s": (3.0, 0, 20),
    "attesa_foto_s": (15.0, 1, 110),
    "attesa_esp32_s": (60.0, 1, 3600),
    "ore_massime_elaborazione": (12.0, 0.001, 240),
    "intervallo_s": (0.4, 0.05, 2),
}


class Errore(Exception):
    """Problema spiegabile all'utente."""


class ErroreConfig(Errore):
    pass


class ErroreTelefono(Errore):
    """stato: assente, non_autorizzato, bloccato oppure vuoto se il telefono è a posto."""

    def __init__(self, messaggio, stato=""):
        super().__init__(messaggio)
        self.stato = stato


class ErroreEsp32(Errore):
    """L'ESP32 non risponde."""


class Rifiutato(Errore):
    """L'ESP32 ha risposto con un errore (per esempio 409)."""

    def __init__(self, codice, messaggio):
        super().__init__(messaggio)
        self.codice = codice


class GiaAperto(Errore):
    pass


class Fermato(Errore):
    """Lavoro interrotto da Stop o da una scansione nuova."""


def dico(testo):
    print(time.strftime("%H:%M:%S ") + testo, flush=True)


# --------------------------------------------------------------- configurazione
def leggi_config(percorso=None):
    """Tutte le voci sono facoltative. Senza config.json valgono i valori di base."""
    file = Path(percorso) if percorso else CARTELLA / "config.json"
    try:
        letti = json.loads(file.read_text(encoding="utf-8-sig"))
    except FileNotFoundError:
        if percorso:
            raise ErroreConfig(f"manca il file di configurazione {file}")
        letti = {}
    except (OSError, ValueError) as e:
        raise ErroreConfig(f"{file} non è leggibile: {e} (nei percorsi usa \\\\ oppure /)")
    if not isinstance(letti, dict):
        raise ErroreConfig(f"{file}: serve un oggetto JSON")
    dati = {}
    for chiave, (base, minimo, massimo) in CHIAVI.items():
        v = letti.get(chiave, base)
        if type(base) is float and type(v) is int:
            v = float(v)
        if type(v) is not type(base):
            raise ErroreConfig(f"{file}: \"{chiave}\" deve essere di tipo {type(base).__name__}")
        if minimo is not None and not minimo <= v <= massimo:
            raise ErroreConfig(f"{file}: \"{chiave}\" deve stare tra {minimo} e {massimo}")
        dati[chiave] = v
    if dati["tasto_scatto"] not in TASTI:
        raise ErroreConfig("\"tasto_scatto\" deve essere 27, 24 oppure 25")
    if not dati["esp32"].startswith(("http://", "https://")):
        raise ErroreConfig("\"esp32\" deve cominciare con http://")
    dati["esp32"] = dati["esp32"].rstrip("/")
    dati["cartella_telefono"] = dati["cartella_telefono"].rstrip("/")
    if not dati["cartella_telefono"].startswith("/"):
        raise ErroreConfig("\"cartella_telefono\" deve essere un percorso completo, per esempio /sdcard/DCIM/Camera")
    if not dati["cartella_uscita"]:
        raise ErroreConfig("\"cartella_uscita\" è vuota")
    # un percorso breve parte dalla cartella di config.json
    dati["cartella_uscita"] = str(file.resolve().parent / dati["cartella_uscita"])
    return dati


# ---------------------------------------------------------- ricerca dei programmi
def eseguibile(nome):
    return nome + ".exe" if os.name == "nt" else nome


def dischi_fissi():
    """Radici dei dischi interni (niente rete né chiavette: rallenterebbero la ricerca)."""
    if os.name != "nt":
        return []
    import ctypes
    k = ctypes.windll.kernel32
    presenti = k.GetLogicalDrives()
    radici = [f"{chr(65 + i)}:\\" for i in range(26) if presenti >> i & 1]
    return [Path(r) for r in radici if k.GetDriveTypeW(ctypes.c_wchar_p(r)) == 3]


def primo_file(candidati):
    for c in candidati:
        try:
            if c.is_file():
                return str(c)
        except OSError:
            pass
    return None


def cerca_adb():
    """PATH, winget, cartella del programma, SDK Android."""
    nome = eseguibile("adb")
    trovato = shutil.which(nome)
    if trovato:
        return trovato
    posti = []
    locale = os.environ.get("LOCALAPPDATA")
    if locale:
        winget = Path(locale) / "Microsoft" / "WinGet"
        posti.append(winget / "Links" / nome)
        posti += sorted(winget.glob(f"Packages/Google.PlatformTools_*/platform-tools/{nome}"))
    posti += [CARTELLA / "platform-tools" / nome, CARTELLA / nome]
    for variabile in ("ANDROID_HOME", "ANDROID_SDK_ROOT"):
        if os.environ.get(variabile):
            posti.append(Path(os.environ[variabile]) / "platform-tools" / nome)
    if locale:
        posti.append(Path(locale) / "Android" / "Sdk" / "platform-tools" / nome)
    return primo_file(posti)


def dal_manifest_epic():
    """Cartelle di RealityScan scritte da Epic Games Launcher."""
    trovati = []
    manifest = Path(os.environ.get("PROGRAMDATA", "C:/ProgramData")) / "Epic/EpicGamesLauncher/Data/Manifests"
    for f in manifest.glob("*.item"):
        try:
            j = json.loads(f.read_text(encoding="utf-8-sig"))
            if "realityscan" in (str(j.get("DisplayName", "")) + str(j.get("LaunchExecutable", ""))).lower().replace(" ", ""):
                trovati.append(Path(str(j["InstallLocation"])))
        except (OSError, ValueError, KeyError, AttributeError):
            pass
    return trovati


def versione_cartella(cartella):
    """RealityScan_2.10 viene dopo RealityScan_2.9."""
    return [int(n) for n in re.findall(r"\d+", cartella.name)]


def cerca_realityscan():
    """PATH, C:\\Program Files\\Epic Games, manifest di Epic Games Launcher, altri dischi."""
    nome = eseguibile("RealityScan")
    trovato = shutil.which(nome)
    if trovato:
        return trovato

    def in_epic(radice):
        try:
            return sorted(radice.glob("RealityScan*"), key=versione_cartella, reverse=True)
        except OSError:
            return []

    cartelle = in_epic(Path(os.environ.get("PROGRAMFILES", "C:/Program Files")) / "Epic Games")
    cartelle += dal_manifest_epic()
    for disco in dischi_fissi():
        cartelle += in_epic(disco / "Epic Games") + in_epic(disco / "Program Files" / "Epic Games")
    return primo_file(c / nome for c in cartelle)


def trova_programma(valore, nome, cerca, consiglio):
    """Vince il valore di config.json; se è vuoto o non esiste più si cerca da soli."""
    trovato = (shutil.which(valore) if valore else None) or cerca()
    if not trovato:
        dove = f"\"{valore}\" non esiste e la ricerca automatica non ha dato risultati" if valore else "ricerca automatica senza risultati"
        raise ErroreConfig(f"{nome} non trovato ({dove}). {consiglio}")
    return trovato


def trova_adb(cfg):
    return trova_programma(cfg["adb"], "adb", cerca_adb,
                           f"Installa Android Platform-Tools: {SITO_ADB}")


def trova_realityscan(cfg):
    return trova_programma(cfg["realityscan"], "RealityScan", cerca_realityscan,
                           f"Installalo con Epic Games Launcher ({SITO_REALITYSCAN}) e aprilo una volta a mano per il login")


# ------------------------------------------------------------------------- nomi
RISERVATI = {"con", "prn", "aux", "nul"} | {f"{p}{i}" for p in ("com", "lpt") for i in range(10)}


def nome_pulito(nome):
    """Solo lettere semplici, cifre, trattino e underscore: va bene per ogni cartella."""
    semplice = unicodedata.normalize("NFKD", str(nome)).encode("ascii", "ignore").decode()
    semplice = re.sub(r"[^A-Za-z0-9_-]+", "_", semplice).strip("_-")
    semplice = semplice[:40].rstrip("_-") or "oggetto"
    return "oggetto_" + semplice if semplice.lower() in RISERVATI else semplice


def nome_file_sicuro(nome, usati):
    """Nome sul PC di una foto del telefono: senza separatori né caratteri vietati, mai doppio."""
    pulito = re.sub(r'[<>:"/\\|?*\x00-\x1f]', "_", nome).rstrip(". ")
    corpo, punto, estensione = pulito.rpartition(".")
    if corpo.split(".")[0].strip().lower() in RISERVATI:
        corpo = "foto_" + corpo
    corpo, scelto, n = corpo[:150], "", 1
    while not scelto or scelto.lower() in usati:
        scelto = f"{corpo}{'' if n == 1 else f'_{n}'}{punto}{estensione}"
        n += 1
    usati.add(scelto.lower())
    return scelto


# ----------------------------------------------------------------------- ESP32
class Esp32:
    """Prova scanner3d.local, poi l'indirizzo di config.json. Se smette di rispondere, lo ricerca."""

    def __init__(self, indirizzo, attesa=5):
        self.candidati = list(dict.fromkeys([INDIRIZZO_LOCALE, indirizzo]))
        self.attesa = attesa
        self.base = None
        self.falliti = 0
        self.ricerca = threading.Lock()
        # Senza proxy: lo scanner sta sulla rete di casa
        self.apri = urllib.request.build_opener(urllib.request.ProxyHandler({})).open

    def _chiama(self, base, via, dati=None):
        corpo = None if dati is None else urllib.parse.urlencode(dati).encode()
        r = urllib.request.Request(base + via, data=corpo, headers={"X-Scanner-Client": "pc"})
        try:
            with self.apri(r, timeout=self.attesa) as risposta:
                j = json.loads(risposta.read(65536).decode("utf-8", "replace"))
        except urllib.error.HTTPError as e:
            try:
                messaggio = str(json.loads(e.read(65536).decode("utf-8", "replace"))["errore"])
            except Exception:
                messaggio = f"errore HTTP {e.code}"
            raise Rifiutato(e.code, messaggio)
        except Exception as e:  # rete, risposta tagliata a metà, JSON guasto
            raise ErroreEsp32(f"l'ESP32 non risponde su {base} ({getattr(e, 'reason', e)})")
        if not isinstance(j, dict):
            raise ErroreEsp32(f"risposta inattesa da {base}: è davvero lo scanner?")
        return j

    @staticmethod
    def _risolvi(indirizzo):
        """Il nome .local si traduce una volta sola: cercarlo a ogni richiesta è lento."""
        u = urllib.parse.urlsplit(indirizzo)
        if not (u.hostname or "").endswith(".local"):
            return indirizzo
        try:
            ip = socket.gethostbyname(u.hostname)
        except OSError:
            raise ErroreEsp32(f"l'ESP32 non risponde su {indirizzo} (nome non trovato in rete)")
        return f"{u.scheme}://{ip}" + (f":{u.port}" if u.port else "")

    def _trova(self):
        with self.ricerca:
            if self.base:
                return self.base
            problema = None
            for c in self.candidati:
                try:
                    base = self._risolvi(c)
                    self._completo(self._chiama(base, "/api/stato"), base)
                    self.base, self.falliti = base, 0
                    dico(f"Scanner trovato su {base}")
                    return base
                except Errore as e:
                    problema = e if isinstance(e, ErroreEsp32) else ErroreEsp32(str(e))
            raise problema

    @staticmethod
    def _completo(s, base):
        serve = {"stato", "modo", "scatto_id", "orbita", "orbite", "foto", "foto_totali", "scansione", "avvio_id", "annullata", "oggetto"}
        if serve - s.keys():
            raise ErroreEsp32(f"risposta incompleta da {base}: sullo scanner serve il firmware 1.2.0 o successivo")
        return s

    def _chiedi(self, via, dati=None):
        base = self.base or self._trova()
        try:
            j = self._chiama(base, via, dati)
            self.falliti = 0
            return j
        except ErroreEsp32:
            self.falliti += 1
            if self.falliti >= 3:
                self.base = None  # può aver cambiato indirizzo
            raise

    def stato(self):
        return self._completo(self._chiedi("/api/stato"), self.base)

    def impostazioni(self):
        return self._chiedi("/api/impostazioni")

    def scatto_fatto(self, ident):
        return self._chiedi("/api/scatto_fatto", {"id": ident})

    def scatto_errore(self, ident, messaggio):
        return self._chiedi("/api/scatto_errore", {"id": ident, "msg": messaggio[:90]})

    def pc_stato(self, dati):
        return self._chiedi("/api/pc/stato", dati)


# -------------------------------------------------------------------- telefono
class Telefono:
    def __init__(self, cfg):
        self.cfg = cfg
        self.adb = None
        self.cartella = cfg["cartella_telefono"]
        self.tasto = cfg["tasto_scatto"]
        self.attesa_foto = cfg["attesa_foto_s"]
        self.intervallo = cfg["intervallo_s"]
        self.richiesto = cfg["seriale_telefono"]
        self.seriale = None

    def _adb(self, argomenti, attesa=15):
        if not self.adb:
            try:
                self.adb = trova_adb(self.cfg)
            except ErroreConfig as e:
                raise ErroreTelefono(str(e), "assente")
            try:  # il servizio di adb resta acceso: non deve tenersi la nostra uscita
                subprocess.run([self.adb, "start-server"], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                               stderr=subprocess.DEVNULL, timeout=30)
            except (OSError, subprocess.TimeoutExpired):
                pass
        comando = [self.adb] + (["-s", self.seriale] if self.seriale else []) + argomenti
        try:
            r = subprocess.run(comando, stdin=subprocess.DEVNULL, capture_output=True, timeout=attesa)
        except subprocess.TimeoutExpired:
            raise ErroreTelefono("il telefono non risponde ad adb: stacca e riattacca il cavo", "assente")
        except OSError as e:
            self.adb = None  # al prossimo giro si ricerca
            raise ErroreTelefono(f"adb non parte: {e}", "assente")
        uscita = r.stdout.decode("utf-8", "replace")
        if r.returncode != 0:
            dettaglio = (r.stderr.decode("utf-8", "replace").strip() or uscita.strip() or f"codice {r.returncode}").splitlines()[-1]
            if "unauthorized" in dettaglio:
                raise ErroreTelefono("telefono non autorizzato: sblocca lo schermo e accetta \"Consenti debug USB\"", "non_autorizzato")
            if "not found" in dettaglio and "device" in dettaglio or "no devices" in dettaglio or "offline" in dettaglio:
                raise ErroreTelefono("telefono scollegato", "assente")
            raise ErroreTelefono(f"adb: {dettaglio}")
        return uscita

    def _shell(self, *parole, attesa=15):
        # adb passa tutto alla shell del telefono: ogni parola va protetta
        return self._adb(["shell", " ".join(shlex.quote(p) for p in parole)], attesa)

    def collega(self):
        self.seriale = None
        telefoni = {}
        for riga in self._adb(["devices"], 30).splitlines()[1:]:
            campi = riga.split("\t")
            if len(campi) >= 2:
                telefoni[campi[0].strip()] = campi[1].strip()
        if self.richiesto:
            if self.richiesto not in telefoni:
                raise ErroreTelefono(f"il telefono {self.richiesto} non è collegato", "assente")
            seriale = self.richiesto
        elif not telefoni:
            raise ErroreTelefono("nessun telefono collegato: controlla il cavo e attiva il debug USB nelle Opzioni sviluppatore", "assente")
        elif len(telefoni) > 1:
            raise ErroreTelefono("più telefoni collegati: lasciane uno solo, oppure scrivi quello giusto in config.json, voce \"seriale_telefono\"", "assente")
        else:
            seriale = next(iter(telefoni))
        if telefoni[seriale] == "unauthorized":
            raise ErroreTelefono("telefono non autorizzato: sblocca lo schermo e accetta \"Consenti debug USB\"", "non_autorizzato")
        if telefoni[seriale] != "device":
            raise ErroreTelefono(f"telefono non pronto (stato {telefoni[seriale]}): stacca e riattacca il cavo", "assente")
        self.seriale = seriale
        return seriale

    def schermo(self):
        """(bloccato, finestra in primo piano). Legge soltanto."""
        testo = self._adb(["shell", "dumpsys window | grep -E 'mDreamingLockscreen=|isKeyguardShowing=|mKeyguardShowing=|mCurrentFocus='; true"])
        if not re.search(r"(mDreamingLockscreen|isKeyguardShowing|mKeyguardShowing)=", testo):
            testo += self._adb(["shell", "dumpsys activity activities | grep -E 'KeyguardShowing='; true"])
        bloccato = re.search(r"(mDreamingLockscreen|[iI]sKeyguardShowing|m?KeyguardShowing)=true", testo) is not None
        davanti = re.findall(r"mCurrentFocus=(.*)", testo)
        return bloccato, " ".join(davanti).lower()

    def controlla(self):
        """Solleva ErroreTelefono se il telefono non è pronto a scattare."""
        self.collega()
        if self.schermo()[0]:
            raise ErroreTelefono("telefono bloccato: sblocca lo schermo", "bloccato")

    def apri_fotocamera(self):
        """Accende lo schermo e apre la fotocamera. Se c'è il blocco si ferma: lo toglie la persona."""
        self._shell("input", "keyevent", "224")  # WAKEUP: accende lo schermo, non lo sblocca
        bloccato, davanti = self.schermo()
        if bloccato:
            raise ErroreTelefono("telefono bloccato: sblocca lo schermo", "bloccato")
        if not self.cfg["apri_fotocamera"] or "camera" in davanti:
            return  # già aperta: resta nella modalità scelta (per esempio Pro)
        uscita = self._shell("am", "start", "-a", "android.media.action.STILL_IMAGE_CAMERA")
        if "Error" in uscita:
            raise ErroreTelefono("la fotocamera non si apre: aprila a mano")
        time.sleep(self.cfg["attesa_fotocamera_s"])

    def elenco(self):
        """Nomi delle foto nella cartella della fotocamera."""
        nomi = (r.strip("\r") for r in self._shell("ls", "-1", self.cartella).split("\n"))
        return {n for n in nomi if n and not n.startswith(".") and Path(n).suffix.lower() in ESTENSIONI}

    def dimensione(self, nome):
        testo = self._shell("stat", "-c", "%s", f"{self.cartella}/{nome}").strip()
        if not testo.isdigit():
            raise ErroreTelefono(f"dimensione di {nome} non leggibile")
        return int(testo)

    def scatta(self, prima, attesa=None):
        """Preme il tasto e aspetta che compaia almeno una foto nuova, scritta per intero.

        "prima" = nomi già presenti. Restituisce l'insieme dei nomi nuovi.
        """
        fine = time.monotonic() + (attesa or self.attesa_foto)
        self._shell("input", "keyevent", str(self.tasto))
        misure = {}
        while time.monotonic() < fine:
            time.sleep(self.intervallo)
            nuovi = self.elenco() - prima
            ora = {n: self.dimensione(n) for n in nuovi}
            # stabile = stessi file e stesse dimensioni, non vuoti, per due letture di fila
            if ora and ora == misure and all(ora.values()):
                return nuovi
            misure = ora
        if misure:
            raise ErroreTelefono("la foto è comparsa ma il telefono non finisce di salvarla")
        if self.schermo()[0]:
            raise ErroreTelefono("telefono bloccato: sblocca lo schermo", "bloccato")
        raise ErroreTelefono(f"nessuna foto nuova dopo il tasto {self.tasto}: la fotocamera è aperta?")

    def copia(self, nome, finale):
        """Copia una foto sul PC e controlla la dimensione. Non tocca il telefono."""
        attesa = self.dimensione(nome)
        problema = ""
        for _ in range(3):
            try:
                self._adb(["pull", f"{self.cartella}/{nome}", str(finale)], 180)
                avuta = finale.stat().st_size
                if avuta == attesa and attesa > 0:
                    return attesa
                problema = f"{avuta} byte invece di {attesa}"
            except (OSError, ErroreTelefono) as e:
                if getattr(e, "stato", ""):
                    raise
                problema = str(e)
            time.sleep(self.intervallo)
        raise ErroreTelefono(f"copia di {nome} non riuscita: {problema}")


# ------------------------------------------------------------------ RealityScan
# Comandi lunghi, nell'ordine in cui girano: servono per dire a che punto è.
PASSI = {"generateAIMasks": "maschere AI", "align": "allineamento delle foto", "calculateNormalModel": "calcolo della superficie",
         "simplify": "semplificazione", "calculateTexture": "colori", "exportModel": "esportazione"}


def comandi_realityscan(cartelle, uscita, nome, triangoli, maschere=False):
    """Argomenti per RealityScan. Nomi verificati su "All Commands" (dev.epicgames.com)."""
    a = ["-headless", "-silent", str(uscita), "-stdConsole", "-newScene"]
    for c in cartelle:
        a += ["-addFolder", str(c)]
    if maschere:
        a += ["-generateAIMasks"]  # con schede video vecchie gira sul processore: anche 24 s a foto
    a += ["-align", "-selectMaximalComponent", "-setReconstructionRegionAuto",
          "-calculateNormalModel", "-simplify", str(triangoli), "-calculateTexture",
          # -exportModel vuole il nome del modello: glielo diamo noi
          "-renameSelectedModel", nome,
          "-save", str(uscita / f"{nome}.rsproj"),
          "-exportModel", nome, str(uscita / f"{nome}.obj"),
          "-quit"]
    return a


class Gruppo:
    """Lega RealityScan a questo programma: se la finestra viene chiusa, si chiude anche lui (Windows)."""

    def __init__(self, processo):
        self.processo, self.maniglia = processo, None
        if os.name != "nt":
            return
        import ctypes
        from ctypes import wintypes

        class Base(ctypes.Structure):
            _fields_ = [("a", ctypes.c_int64), ("b", ctypes.c_int64), ("LimitFlags", wintypes.DWORD),
                        ("c", ctypes.c_size_t), ("d", ctypes.c_size_t), ("e", wintypes.DWORD),
                        ("f", ctypes.c_size_t), ("g", wintypes.DWORD), ("h", wintypes.DWORD)]

        class Estesa(ctypes.Structure):
            _fields_ = [("base", Base), ("io", ctypes.c_uint64 * 6), ("m", ctypes.c_size_t * 4)]

        k = self.k = ctypes.WinDLL("kernel32", use_last_error=True)
        k.CreateJobObjectW.restype = wintypes.HANDLE
        k.CreateJobObjectW.argtypes = [ctypes.c_void_p, wintypes.LPCWSTR]
        k.SetInformationJobObject.argtypes = [wintypes.HANDLE, ctypes.c_int, ctypes.c_void_p, wintypes.DWORD]
        k.AssignProcessToJobObject.argtypes = [wintypes.HANDLE, wintypes.HANDLE]
        k.TerminateJobObject.argtypes = [wintypes.HANDLE, wintypes.UINT]
        k.CloseHandle.argtypes = [wintypes.HANDLE]
        maniglia = k.CreateJobObjectW(None, None)
        info = Estesa()
        info.base.LimitFlags = 0x2000  # JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE
        if maniglia and k.SetInformationJobObject(maniglia, 9, ctypes.byref(info), ctypes.sizeof(info)) \
                and k.AssignProcessToJobObject(maniglia, int(processo._handle)):
            self.maniglia = maniglia

    def ferma(self):
        if self.maniglia:
            self.k.TerminateJobObject(self.maniglia, 1)
        elif self.processo.poll() is None:
            self.processo.kill()
        self.processo.wait(30)

    def chiudi(self):
        if self.maniglia:
            self.k.CloseHandle(self.maniglia)
            self.maniglia = None


def ha_foto(cartella):
    return sum(1 for f in cartella.iterdir() if f.is_file() and f.suffix.lower() in ESTENSIONI)


def elabora(cfg, base, nome, triangoli, maschere, avanza=lambda percento, testo: None, controlla=lambda: None):
    """Crea il modello in una cartella nuova e ne restituisce il percorso.

    "avanza" riceve i progressi, "controlla" può sollevare Fermato.
    """
    programma = trova_realityscan(cfg)
    cartelle = [c for c in sorted(base.glob("orbita_*")) if c.is_dir() and ha_foto(c)] or ([base] if ha_foto(base) else [])
    totale = sum(ha_foto(c) for c in cartelle)
    if totale < 3:
        raise Errore(f"in {base.name} ci sono solo {totale} foto: ne servono almeno 3")

    # Ogni elaborazione in una cartella nuova: non si sovrascrive un modello già fatto
    uscita = cartella_nuova(base, "modello_" + datetime.datetime.now().strftime("%Y%m%d_%H%M%S"))
    registro, modello = uscita / "elabora_log.txt", uscita / f"{nome}.obj"
    comando = [programma] + comandi_realityscan(cartelle, uscita, nome, triangoli, maschere)
    passi = [p for p in PASSI if "-" + p in comando]
    dico(f"RealityScan su {totale} foto: può durare ore. Log: {registro}")
    inizio, visto = time.monotonic(), 0
    with open(registro, "w", encoding="utf-8") as f:
        f.write("Comando: " + subprocess.list2cmdline(comando) + "\n\n")
        f.flush()
        try:
            processo = subprocess.Popen(comando, stdin=subprocess.DEVNULL, stdout=f, stderr=subprocess.STDOUT)
        except OSError as e:
            raise Errore(f"RealityScan non parte: {e}")
        gruppo = Gruppo(processo)
        try:
            while True:
                try:
                    codice = processo.wait(0.5)
                    break
                except subprocess.TimeoutExpired:
                    pass
                fatti = re.findall(r"Executing command '(\w+)'", registro.read_text(encoding="utf-8", errors="replace"))
                adesso = [i for i, p in enumerate(passi, 1) if p in fatti]
                if adesso and adesso[-1] != visto:
                    visto = adesso[-1]
                    testo = f"Modello 3D, passo {visto} di {len(passi)}: {PASSI[passi[visto - 1]]}"
                    dico(testo)
                    avanza(100 * (visto - 1) // len(passi), testo)
                controlla()
                if time.monotonic() - inizio > cfg["ore_massime_elaborazione"] * 3600:
                    raise Errore(f"RealityScan ha superato il tempo massimo ed è stato chiuso. Log: {registro}")
        except BaseException as e:
            gruppo.ferma()
            f.write(f"\nChiuso dal programma: {type(e).__name__} {e}\n")
            raise
        finally:
            gruppo.chiudi()
        f.write(f"\nCodice di uscita: {codice}\n")
    if codice != 0:
        raise Errore(f"RealityScan è finito con codice {codice}. Log: {registro}")
    if not modello.is_file() or modello.stat().st_size == 0:
        raise Errore(f"RealityScan è finito ma il modello non c'è. Log: {registro}")
    dico(f"Modello pronto in {(time.monotonic() - inizio) / 60:.1f} min: {modello}")
    return modello


def cartella_nuova(dentro, nome):
    for n in range(1, 100):
        c = dentro / (nome if n == 1 else f"{nome}_{n}")
        try:
            c.mkdir(parents=True)
            return c
        except FileExistsError:
            pass
    raise Errore(f"non riesco a creare la cartella {nome}")


# --------------------------------------------------------- stato mandato all'ESP32
class StatoPc:
    """Quello che la pagina web e il display mostrano del PC. Lo usano più thread."""

    def __init__(self):
        self.chiave = threading.Lock()
        self.novita = threading.Event()
        self.v = {"telefono": "assente", "realityscan": 0, "fase": "attesa", "percento": "", "scansione": 0, "messaggio": ""}
        self.nota_telefono = ""

    def cambia(self, **valori):
        with self.chiave:
            prima = dict(self.v), self.nota_telefono
            self.nota_telefono = valori.pop("nota_telefono", self.nota_telefono)
            if "percento" in valori and valori["percento"] is None:
                valori["percento"] = ""
            self.v.update(valori)
            if prima != (self.v, self.nota_telefono):
                self.novita.set()

    def dati(self):
        with self.chiave:
            d = dict(self.v, versione=VERSIONE)
            if d["fase"] in ("attesa", "copia") and self.nota_telefono:
                d["messaggio"] = self.nota_telefono
            d["messaggio"] = d["messaggio"][:110]
            return d


# ------------------------------------------------------------- una scansione
class Lavoro:
    """Una scansione. Lo stato sta in scansione.json: se il programma si chiude, si riprende da lì."""

    def __init__(self, ident, avvio, nome, opzioni):
        self.id, self.avvio, self.nome, self.opzioni = ident, avvio, nome, opzioni
        self.cartella = None
        self.stato = "scatto"      # scatto, copia, elaborazione, finito, errore, incompleta
        self.completa = False
        self.messaggio = ""
        self.foto = {}             # nome sul telefono -> orbita
        self.copiate = {}          # nome sul telefono -> {"file", "orbita", "byte"}
        self.viste = None          # tutto quello che c'era già nella cartella del telefono
        self.riuscito = None       # scatto_id con la foto già fatta
        self.orbita = 0            # orbita dell'ultimo scatto chiesto
        self.prepara = True        # prima del prossimo scatto controlla che la fotocamera sia aperta

    def registra(self, nuove, orbita, uscita):
        for n in nuove:
            self.foto[n] = orbita
        self.viste |= nuove
        if not self.cartella:
            self.cartella = cartella_nuova(Path(uscita), datetime.datetime.now().strftime("%Y%m%d_%H%M%S_") + self.nome)
        self.salva()

    def salva(self):
        if not self.cartella:
            return
        j = {"oggetto": self.nome, "completa": self.completa, "stato": self.stato, "messaggio": self.messaggio,
             "foto": list(self.copiate.values()), "non_copiate": sorted(set(self.foto) - set(self.copiate)),
             "scansione": self.id, "avvio_id": self.avvio, "riuscito": self.riuscito, "opzioni": self.opzioni,
             "foto_telefono": self.foto, "copie": self.copiate}
        provvisorio = self.cartella / "scansione.tmp"
        provvisorio.write_text(json.dumps(j, indent=2, ensure_ascii=False), encoding="utf-8")
        for tentativo in range(5):  # un antivirus può tenere occupato il file per un attimo
            try:
                os.replace(provvisorio, self.cartella / "scansione.json")
                return
            except PermissionError:
                if tentativo == 4:
                    raise
                time.sleep(0.1)

    @classmethod
    def ritrova(cls, uscita, ident):
        """Cerca sul disco una scansione cominciata prima che il programma venisse chiuso."""
        try:
            cartelle = sorted((c for c in Path(uscita).iterdir() if c.is_dir()), key=lambda c: c.name, reverse=True)[:50]
        except OSError:
            return None
        for c in cartelle:
            try:
                j = json.loads((c / "scansione.json").read_text(encoding="utf-8"))
                if j.get("scansione") != ident:
                    continue
                L = cls(ident, j["avvio_id"], nome_pulito(j["oggetto"]), dict(j["opzioni"]))
                L.cartella, L.stato, L.completa, L.messaggio = c, j["stato"], j["completa"], j["messaggio"]
                L.foto, L.copiate, L.riuscito = dict(j["foto_telefono"]), dict(j["copie"]), j["riuscito"]
                L.orbita = max(L.foto.values(), default=0)
                return L
            except (OSError, ValueError, KeyError, TypeError, AttributeError):
                continue
        return None


# ---------------------------------------------------------------------- servizio
class Servizio:
    """Segue lo scanner. Con "nome" fa una scansione sola, con le opzioni di config.json."""

    def __init__(self, cfg, nome=None):
        self.cfg = cfg
        self.nome = nome
        self.esp = Esp32(cfg["esp32"])
        self.tel = Telefono(cfg)
        self.pc = StatoPc()
        self.lavoro = None
        self.chiuse = set()       # scansioni già concluse da questo programma
        self.esito = None         # codice di uscita dell'ultima scansione conclusa
        self.fine = threading.Event()
        self.scattando = threading.Event()
        self._ultimo = None
        self._t_controllo = 0

    def una_volta(self, testo):
        if testo != self._ultimo:
            self._ultimo = testo
            dico(testo)

    # ---- thread di servizio
    def _avvisa(self):
        """Dice all'ESP32 come sta il PC, anche mentre si scatta, si copia o si elabora."""
        while not self.fine.is_set():
            self.pc.novita.clear()
            if self.esp.base:  # la ricerca la fa il ciclo principale
                try:
                    self.esp.pc_stato(self.pc.dati())
                except Errore:
                    pass
            self.pc.novita.wait(OGNI_AVVISO_S)
            self.fine.wait(0.1)

    def _sorveglia(self):
        """Controlla telefono e RealityScan mentre il ciclo principale non sta scattando."""
        tel, t_rs = Telefono(self.cfg), None
        while not self.fine.is_set():
            if t_rs is None or time.monotonic() - t_rs > 30:
                t_rs = time.monotonic()
                try:
                    trova_realityscan(self.cfg)
                    self.pc.cambia(realityscan=1)
                except Errore:
                    self.pc.cambia(realityscan=0)
            if not self.scattando.is_set():
                try:
                    tel.controlla()
                    stato, nota = "pronto", ""
                except ErroreTelefono as e:
                    stato, nota = e.stato or "assente", str(e)
                if not self.scattando.is_set():
                    if nota and nota != self.pc.nota_telefono and not self.lavoro:
                        dico("Telefono: " + nota)
                    elif not nota and self.pc.v["telefono"] != "pronto":
                        dico("Telefono pronto")
                    self.pc.cambia(telefono=stato, nota_telefono=nota)
            self.fine.wait(OGNI_CONTROLLO_S)

    # ---- ciclo principale
    def gira(self):
        for funzione in (self._avvisa, self._sorveglia):
            threading.Thread(target=funzione, daemon=True).start()
        muto_da = None
        try:
            while self.esito is None or self.nome is None:
                pausa = self.cfg["intervallo_s"] * (1 if self.lavoro else 2)
                try:
                    self.giro()
                    muto_da = None
                except ErroreEsp32 as e:
                    muto_da = muto_da or time.monotonic()
                    self.una_volta(f"{e}. Riprovo...")
                    if self.nome is not None and time.monotonic() - muto_da > self.cfg["attesa_esp32_s"]:
                        dico("L'ESP32 non è tornato: chiudo la scansione")
                        self.concludi(False, "lo scanner non risponde più")
                    pausa = 1
                except Rifiutato as e:
                    self.una_volta(f"Lo scanner ha risposto: {e}")
                    pausa = 1
                time.sleep(pausa)
            time.sleep(0.2)
            try:  # l'ultimo stato deve arrivare prima di chiudere
                self.esp.pc_stato(self.pc.dati())
            except Errore:
                pass
            return self.esito
        except KeyboardInterrupt:
            dico("Interrotto da tastiera")
            if self.nome is not None and self.lavoro:
                self.concludi(False, "interrotta sul PC")
            elif self.lavoro:
                dico("La scansione riprende quando riapri il programma")
            return 3 if self.nome is not None else 0
        finally:
            self.fine.set()
            self.pc.novita.set()

    def giro(self):
        s = self.esp.stato()
        if not self.lavoro:
            if s["modo"] != "auto_pc":
                self.una_volta("Collegato. Nella pagina scegli il modo \"Automatico: scatta il PC\"")
                return
            if s["stato"] in ("attesa", "finito") or s["scansione"] in self.chiuse:
                self.una_volta("In attesa: premi AVVIA nella pagina o il pulsante sullo scanner")
                return
            if not self.apri(s):
                return
        L = self.lavoro
        if s["avvio_id"] != L.avvio:
            self.concludi(False, "lo scanner si è riavviato")
        elif s["annullata"] == L.id or s["scansione"] != L.id:
            self.concludi(False, "fermata con Stop")
        elif s["stato"] == "attesa_scatto":
            self.uno_scatto(s)
        elif s["stato"] == "lavoro_pc":
            self.concludi(True)
        elif s["stato"] == "cambio_altezza":
            L.prepara = True
            self.una_volta(f"Orbita {s['orbita']} finita: CAMBIA ALTEZZA alla camera, poi premi Continua")
            self.pc.cambia(messaggio="Cambia altezza alla camera, poi premi Continua")
        elif s["stato"] == "pausa":
            L.prepara = True
            self.una_volta("Scanner in pausa. " + str(s.get("avviso", "")))

    def apri(self, s):
        """Scansione che questo programma non conosce ancora: nuova, oppure da riprendere dal disco."""
        ident = s["scansione"]
        L = Lavoro.ritrova(self.cfg["cartella_uscita"], ident)
        if L and L.stato in ("finito", "errore", "incompleta"):
            self.chiuse.add(ident)
            self.pc.cambia(fase="finito" if L.stato == "finito" else "errore", scansione=ident, percento=None, messaggio=L.messaggio)
            return False
        if not L and (s["foto"] > 1 or s["stato"] == "lavoro_pc"):
            testo = "non trovo le foto già fatte di questa scansione: premi Stop e ricomincia"
            self.una_volta(testo)
            if s["stato"] == "lavoro_pc":
                self.chiuse.add(ident)
                self.pc.cambia(fase="errore", scansione=ident, percento=None, messaggio=testo)
            elif s["stato"] == "attesa_scatto":
                self.esp.scatto_errore(s["scatto_id"], testo)
            return False
        if L:
            dico(f"Riprendo la scansione \"{L.nome}\": {len(L.foto)} foto già fatte")
        else:
            c = self.cfg
            i = self.esp.impostazioni() if self.nome is None else {
                "oggetto": self.nome, "crea_modello": c["lancia_realityscan"], "triangoli": c["triangoli"], "maschere_ai": c["maschere_ai"]}
            triangoli = i.get("triangoli")
            opzioni = {"crea_modello": i.get("crea_modello") is True, "maschere_ai": i.get("maschere_ai") is True,
                       "triangoli": min(max(triangoli, TRIANGOLI_MIN), TRIANGOLI_MAX) if type(triangoli) is int else c["triangoli"]}
            L = Lavoro(ident, s["avvio_id"], nome_pulito(i.get("oggetto", "")), opzioni)
            dico(f"Scansione \"{L.nome}\" partita: {s['foto_totali']} foto, modello 3D {'sì' if opzioni['crea_modello'] else 'no'}")
        self.lavoro = L
        self._ultimo = None
        self.pc.cambia(fase="scatto", scansione=ident, percento=None, messaggio="")
        return True

    # ---- scatto
    def conferma(self, ident):
        try:
            self.esp.scatto_fatto(ident)
        except Rifiutato as e:
            # Stop, o tempo scaduto sull'ESP32: la foto resta valida, decide lo stato successivo
            dico(f"Conferma {ident} rifiutata: {e}")
        except ErroreEsp32 as e:
            # Se la conferma era arrivata lo stato va avanti, altrimenti si ripropone lo stesso id
            dico(f"Conferma {ident} senza risposta: {e}")

    def uno_scatto(self, s):
        L, ident, orbita = self.lavoro, s["scatto_id"], s["orbita"]
        if ident == L.riuscito:
            self.conferma(ident)  # foto già fatta, mancava solo la conferma: niente doppioni
            return
        inizio = time.monotonic()
        # Il programma deve rispondere prima che l'ESP32 vada in pausa
        massimo = float(self.esp.impostazioni().get("attesa_pc", 30))
        numero = f"Foto {s['foto']}/{s['foto_totali']}"
        self.pc.cambia(fase="scatto", percento=100 * (s["foto"] - 1) // s["foto_totali"], messaggio=numero)
        self.scattando.set()
        try:
            if not self.tel.seriale:
                self.tel.collega()
            if L.viste is None:
                L.viste = self.tel.elenco() | set(L.foto)
            # Una foto arrivata in ritardo appartiene allo scatto precedente
            in_ritardo = self.tel.elenco() - L.viste
            if in_ritardo:
                L.registra(in_ritardo, L.orbita or orbita, self.cfg["cartella_uscita"])
            L.orbita = orbita
            if L.prepara:
                self.tel.apri_fotocamera()
                L.prepara = False
            # Intanto qualcuno può aver premuto Stop: si scatta solo se il piatto aspetta ancora questa foto
            ora = self.esp.stato()
            if ora["stato"] != "attesa_scatto" or ora["scatto_id"] != ident or ora["scansione"] != L.id:
                return
            resta = massimo - 2 - (time.monotonic() - inizio)
            if resta < 0.5:
                raise ErroreTelefono("telefono troppo lento a rispondere: premi Riprendi")
            nuove = self.tel.scatta(L.viste, min(resta, self.cfg["attesa_foto_s"]))
            L.riuscito = ident
            L.registra(nuove, orbita, self.cfg["cartella_uscita"])
            self.pc.cambia(telefono="pronto", nota_telefono="")
        except (ErroreTelefono, OSError) as e:
            L.prepara = True
            testo = str(e)
            if isinstance(e, ErroreTelefono):
                self.tel.seriale = None  # al prossimo tentativo si ricontrolla il collegamento
                if e.stato:
                    self.pc.cambia(telefono=e.stato, nota_telefono=testo)
            else:
                testo = "il PC non riesce a scrivere nella cartella delle scansioni"
                dico(str(e))
            dico(f"{numero}: ERRORE, {testo}. Sistema e premi Riprendi.")
            try:
                self.esp.pc_stato(self.pc.dati())  # prima il motivo: così Riprendi sa subito che cosa manca
                self.esp.scatto_errore(ident, testo)
            except Errore as e2:
                dico(f"Avviso allo scanner non arrivato: {e2}")
            return
        finally:
            self.scattando.clear()
        dico(f"{numero}, orbita {orbita}/{s['orbite']}: {', '.join(sorted(nuove))}")
        self.conferma(ident)

    # ---- fine scansione
    def interruzione(self):
        """"nuova" = è partita un'altra scansione, "stop" = Stop su questa. Chiede al massimo una volta al secondo."""
        if time.monotonic() - self._t_controllo < 1:
            return ""
        self._t_controllo = time.monotonic()
        try:
            s = self.esp.stato()
        except Errore:
            return ""
        if s["scansione"] not in (0, self.lavoro.id):
            return "nuova"
        return "stop" if s["annullata"] == self.lavoro.id else ""

    def concludi(self, completa, motivo=""):
        """Copia le foto, crea il modello se richiesto e comunica l'esito."""
        L = self.lavoro
        if not L:
            self.esito = 3
            return
        L.completa = L.completa or completa
        if motivo:
            dico(f"Scansione INCOMPLETA: {motivo}")
        fase, testo = "errore", ""
        try:
            self.copia_tutto(L)
            if not L.completa:
                fase = "attesa"
                testo = f"Scansione incompleta ({motivo}): {len(L.copiate)} foto copiate"
            elif not L.copiate:
                testo = "nessuna foto da copiare"
            elif not L.opzioni["crea_modello"]:
                fase, testo = "finito", f"{len(L.copiate)} foto copiate nella cartella {L.cartella.name}"
            else:
                L.stato = "elaborazione"
                L.salva()
                self.pc.cambia(fase="elaborazione", percento=None, messaggio="Avvio di RealityScan")

                def controlla():
                    if self.interruzione():
                        raise Fermato("fermato con Stop")
                try:
                    self._t_controllo = 0
                    controlla()  # Stop premuto durante la copia
                    modello = elabora(self.cfg, L.cartella, L.nome, L.opzioni["triangoli"], L.opzioni["maschere_ai"],
                                      lambda p, t: self.pc.cambia(percento=p, messaggio=t), controlla)
                    fase, testo = "finito", f"Modello pronto: {modello.name}, cartella {L.cartella.name}"
                except Fermato:
                    fase, testo = "attesa", "Modello fermato con Stop. Le foto sono sul PC"
                except ErroreConfig as e:
                    dico(str(e))
                    testo = f"foto copiate, ma RealityScan non è installato: {SITO_REALITYSCAN}"
                except Errore as e:
                    dico(str(e))
                    testo = "foto copiate, modello non riuscito: " + re.sub(r" ?Log: .*", "", str(e))
        except Fermato as e:
            fase, testo = "attesa", str(e)
        except (Errore, OSError) as e:
            dico(str(e))
            testo = str(e) if isinstance(e, Errore) else "il PC non riesce a scrivere nella cartella delle scansioni"
        L.stato = fase if fase != "attesa" else "incompleta"
        L.messaggio = testo
        try:
            L.salva()
        except OSError as e:
            dico(f"scansione.json non aggiornato: {e}")
        dico(("ERRORE: " if fase == "errore" else "") + testo)
        self.chiuse.add(L.id)
        self.lavoro = None
        self._ultimo = None
        self.esito = {"finito": 0, "errore": 1, "attesa": 3}[fase]
        self.pc.cambia(fase=fase, scansione=L.id, percento=None, messaggio=testo)

    def copia_tutto(self, L):
        if not L.foto:
            return
        L.stato = "copia"
        L.salva()
        ritardo_visto = L.viste is None  # ripresa dal disco: le foto mai annotate non si toccano
        usati = {c["file"].lower() for c in L.copiate.values()}
        difettose = {}
        dico(f"Copio {len(L.foto) - len(L.copiate)} foto in {L.cartella}")
        while True:
            mancano = [n for n in sorted(L.foto) if n not in L.copiate and n not in difettose]
            self.pc.cambia(fase="copia", scansione=L.id, percento=100 * len(L.copiate) // len(L.foto),
                           messaggio=f"Copiate {len(L.copiate)} foto su {len(L.foto)}")
            if not mancano and ritardo_visto:
                break
            if self.interruzione() == "nuova":
                raise Fermato(f"Nuova scansione: copiate {len(L.copiate)} foto su {len(L.foto)}, le altre restano sul telefono")
            try:
                if not self.tel.seriale:
                    self.tel.collega()
                if not ritardo_visto:
                    in_ritardo = self.tel.elenco() - L.viste
                    ritardo_visto = True
                    if in_ritardo and L.orbita:
                        L.registra(in_ritardo, L.orbita, self.cfg["cartella_uscita"])
                    continue
                nome = mancano[0]
                cartella = L.cartella / f"orbita_{int(L.foto[nome])}"
                cartella.mkdir(exist_ok=True)
                locale = nome_file_sicuro(nome, usati)
                byte = self.tel.copia(nome, cartella / locale)
                L.copiate[nome] = {"file": locale, "orbita": L.foto[nome], "byte": byte}
                L.salva()
            except ErroreTelefono as e:
                if e.stato:  # telefono staccato: si aspetta, le foto sono al sicuro
                    self.tel.seriale = None
                    self.una_volta(f"{e}. Ricollegalo: mancano {len(mancano)} foto da copiare")
                    self.pc.cambia(telefono=e.stato, nota_telefono=f"Ricollega il telefono: mancano {len(mancano)} foto da copiare")
                    time.sleep(1)
                elif mancano:
                    dico(f"ERRORE: {e}")
                    difettose[mancano[0]] = str(e)
                else:
                    raise
        if difettose:
            raise Errore(f"{len(difettose)} foto non copiate: sono ancora sul telefono")
        dico(f"Copiate e controllate {len(L.copiate)} foto")


# ------------------------------------------------------------------------ comandi
class UnaSola:
    """Una sola copia alla volta: due programmi scatterebbero insieme. Il blocco cade da solo alla chiusura."""

    def __enter__(self):
        self.file = open(FILE_BLOCCO, "a+")
        try:
            if os.name == "nt":
                import msvcrt
                self.file.seek(0)
                msvcrt.locking(self.file.fileno(), msvcrt.LK_NBLCK, 1)
            else:
                import fcntl
                fcntl.flock(self.file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self.file.close()
            raise GiaAperto("Il programma dello scanner è già aperto in un'altra finestra: usa quella.")

    def __exit__(self, *_):
        self.file.close()


def comando_ascolta(cfg):
    dico(f"Scanner 3D, programma PC {VERSIONE}. Lascia aperta questa finestra; per chiudere premi Ctrl+C.")
    for cerca, nome in ((trova_adb, "adb"), (trova_realityscan, "RealityScan")):
        try:
            dico(f"{nome}: {cerca(cfg)}")
        except ErroreConfig as e:
            dico(str(e))
    dico(f"Foto e modelli in {cfg['cartella_uscita']}")
    return Servizio(cfg).gira()


def comando_scansiona(cfg, nome):
    trova_adb(cfg)
    servizio = Servizio(cfg, nome_pulito(nome))
    s = servizio.esp.stato()
    if s["stato"] not in ("attesa", "finito") and s["foto"] > 1:
        raise Errore("sullo scanner c'è già un ciclo a metà: premi Stop e riparti")
    return servizio.gira()


def comando_prova(cfg):
    tutto_bene = True
    try:
        s = Esp32(cfg["esp32"]).stato()
        dico(f"ESP32: bene, firmware {s.get('versione', '?')}, modo {s['modo']}, stato {s['stato']}")
        if s["modo"] != "auto_pc":
            dico("       per la scansione scegli il modo \"Automatico: scatta il PC\" nella pagina web")
    except Errore as e:
        dico(f"ESP32: ERRORE, {e}")
        tutto_bene = False
    try:
        dico(f"RealityScan: bene, {trova_realityscan(cfg)}")
    except Errore as e:
        dico(f"RealityScan: MANCA, {e}. Le foto si possono fare lo stesso.")
    try:
        tel = Telefono(cfg)
        dico(f"Telefono: bene, {tel.collega()}")
        dico(f"adb: bene, {tel.adb}")
        tel.apri_fotocamera()
        prima = tel.elenco()
        dico(f"Cartella {tel.cartella}: {len(prima)} foto. Scatto con il tasto {tel.tasto} ({TASTI[tel.tasto]})...")
    except Errore as e:
        dico(f"Telefono: ERRORE, {e}")
        return 1
    try:
        nuove = tel.scatta(prima)
        dico("Scatto: bene, foto nuova " + ", ".join(sorted(nuove)))
    except ErroreTelefono as e:
        dico(f"Scatto: ERRORE, {e}")
        altri = " oppure ".join(f"{t} ({TASTI[t]})" for t in TASTI if t != tel.tasto)
        dico(f"       Apri la fotocamera e riprova. Se non basta, in config.json metti \"tasto_scatto\" a {altri}.")
        dico("       Controlla anche \"cartella_telefono\".")
        tutto_bene = False
    return 0 if tutto_bene else 1


def comando_elabora(cfg, cartella):
    base = Path(cartella)
    if not base.is_dir():
        base = Path(cfg["cartella_uscita"]) / cartella
    if not base.is_dir():
        raise Errore(f"la cartella {cartella} non esiste")
    base = base.resolve()
    elabora(cfg, base, nome_pulito(re.sub(r"^\d{8}_\d{6}_", "", base.name)), cfg["triangoli"], cfg["maschere_ai"])
    return 0


def main(argomenti=None):
    p = argparse.ArgumentParser(description="Scatto automatico e fotogrammetria per scanner_3d. Senza comandi: ascolta lo scanner.")
    p.add_argument("--config", help="file di configurazione (di base config.json accanto al programma)")
    sotto = p.add_subparsers(dest="comando")
    sotto.add_parser("ascolta", help="aspetta AVVIA e fa tutto da solo (comando predefinito)")
    sotto.add_parser("prova", help="controlla ESP32 e telefono e fa uno scatto")
    sotto.add_parser("scansiona", help="una scansione sola").add_argument("nome_oggetto")
    sotto.add_parser("elabora", help="modello 3D con RealityScan").add_argument("cartella")
    a = p.parse_args(argomenti)
    try:
        cfg = leggi_config(a.config)
        if a.comando == "elabora":
            return comando_elabora(cfg, a.cartella)
        with UnaSola():
            if a.comando == "prova":
                return comando_prova(cfg)
            if a.comando == "scansiona":
                return comando_scansiona(cfg, a.nome_oggetto)
            return comando_ascolta(cfg)
    except GiaAperto as e:
        dico(str(e))
        return 4
    except ErroreConfig as e:
        dico(f"CONFIGURAZIONE: {e}")
        return 2
    except Errore as e:
        dico(f"ERRORE: {e}")
        return 1
    except KeyboardInterrupt:
        dico("Interrotto da tastiera")
        return 3


if __name__ == "__main__":
    for flusso in (sys.stdout, sys.stderr):
        if hasattr(flusso, "reconfigure"):
            flusso.reconfigure(encoding="utf-8", errors="replace")
    sys.exit(main())
