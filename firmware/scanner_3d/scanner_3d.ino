/*
  ============================================================================
  Scanner 3D: piatto girevole motorizzato per fotogrammetria
  Ultima modifica: 27/12/2026. Usalo con il programma PC della stessa edizione.
  SCHEDA   : ESP32 DevKit WROOM-32D 30 pin, core esp32 4.x
  FQBN     : esp32:esp32:esp32:PartitionScheme=min_spiffs
             (WiFi + Bluetooth non stanno nella partizione predefinita)
  COMPILA  : arduino-cli compile --warnings all
             --fqbn esp32:esp32:esp32:PartitionScheme=min_spiffs scanner_3d
  LIBRERIE : del core (WiFi, WebServer, DNSServer, ESPmDNS, Preferences, Wire)
             + U8g2 (display OLED) + NimBLE-Arduino (telecomando Bluetooth)
  ============================================================================

  COLLEGAMENTI
  +----------------------------+-----------+--------------------------------+
  | Segnale                    | GPIO      | Note                           |
  +----------------------------+-----------+--------------------------------+
  | ULN2003 IN1                | 25        |                                |
  | ULN2003 IN2                | 26        |                                |
  | ULN2003 IN3                | 27        |                                |
  | ULN2003 IN4                | 33        |                                |
  | Cicalino, tramite BC337    | 23        | 1 k verso la base di un BC337, |
  |                            |           | mai diretto al cicalino: e'    |
  |                            |           | magnetico, 42 ohm (vedi schema)|
  | Pulsante Avvia/Pausa       | 19        | verso GND, pull-up interno     |
  | OLED 0,96" SDA             | 21        | SSD1315/SSD1306 128x64, 0x3C/3D|
  | OLED 0,96" SCL             | 22        | alimentazione 3,3 V            |
  +----------------------------+-----------+--------------------------------+
  Motore 28BYJ-48 5V: alimentare l'ULN2003 dai 5 V dell'ingresso, NON dal pin
  3,3 V. Masse in comune.

  TRE MODI, scelti dalla pagina web
  - manuale        : bip, sosta, scatta la persona.
  - auto_bluetooth : l'ESP32 e' un telecomando Bluetooth "Scanner3D"; a piatto
                     fermo preme il tasto volume, aspetta il salvataggio, avanza.
  - auto_pc        : basta premere AVVIA (pagina o pulsante). A piatto fermo entra
                     in "attesa_scatto" con uno scatto_id; il programma sul PC
                     (avvia_scanner.bat) scatta e conferma. Senza conferma va in
                     pausa: non avanza mai da solo. Dopo l'ultima foto resta in
                     "lavoro_pc" finche' il PC copia le foto e crea il modello.

  COME FUNZIONA
  - Ciclo: assestamento -> scatto (secondo il modo) -> passo -> ...
    N foto per giro = N-1 passi tra le foto + 1 passo finale di ritorno.
  - Un timer hardware genera i passi (interrupt sul core 1). Un task FreeRTOS
    gestisce ciclo, pulsante e cicalino. loop() gestisce WiFi e pagina:
    una rete lenta non disturba ne' il motore ne' i tempi del ciclo.
  - Bluetooth e OLED hanno ciascuno il proprio task. Il Bluetooth e' acceso
    solo nel modo auto_bluetooth.
  - Durante uno scatto il piatto non si muove mai: pausa e passi manuali
    aspettano la fine del salvataggio.
  - Regola di accesso: lo stato del ciclo (C, imp, T, P) si tocca SOLO con il
    mutex "lucchetto" preso; lo stato del motore (M) SOLO con lo spinlock
    "muxMotore", perche' e' condiviso con l'interrupt.

  PRIMO AVVIO
  Rete "Scanner3D-Setup", password "scanner3d", pagina http://192.168.4.1
  Poi, dalla rete di casa: http://scanner3d.local

  API HTTP (parametri come form urlencoded oppure nella query string)
  GET  /api/stato
  GET  /api/impostazioni         POST /api/impostazioni
  POST /api/avvia  /api/pausa  /api/riprendi  /api/stop  /api/continua
  POST /api/passo?dir=1  oppure  dir=-1
  POST /api/scatto_fatto?id=N    POST /api/scatto_errore?id=N&msg=testo
  POST /api/prova_scatto         POST /api/bluetooth/dimentica (conferma=si)
  POST /api/pc/stato  (versione, telefono, realityscan, fase, percento, scansione,
       messaggio): il programma del PC dice come sta, ogni 1-2 secondi. Serve
       l'intestazione  X-Scanner-Client: pc
  In /api/stato: "scansione" cambia a ogni Avvia, "avvio_id" a ogni accensione,
  "annullata" e' l'ultima scansione fermata con Stop.
  GET  /api/wifi                 POST /api/wifi  (ssid, password)
  POST /api/wifi/cerca           GET  /api/wifi/reti
  POST /api/wifi/dimentica       (conferma=si)
  Errori: codice HTTP adatto e JSON {"errore":"..."}.
  ============================================================================
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <NimBLEDevice.h>
#include <NimBLEHIDDevice.h>
#include <esp_random.h>
#include <math.h>

// ============================================================================
//  COSTANTI
// ============================================================================
#define VERSIONE_FW "1.2.0"

// --- Pin ---
const uint8_t PIN_BOBINE[4] = {25, 26, 27, 33};  // IN1, IN2, IN3, IN4
const uint8_t PIN_CICALINO = 23;
const uint8_t PIN_PULSANTE = 19;
const uint8_t PIN_SDA = 21;
const uint8_t PIN_SCL = 22;

// --- Motore ---
const double MEZZI_PASSI_GIRO_MOTORE = 4075.7728;  // 64 x 63,68395 (riduttore reale)
const bool INVERTI_VERSO = false;                  // true se "orario" gira al contrario
const uint32_t RAMPA_VEL_INIZIALE = 100;           // mezzi passi/s alla partenza
const uint32_t RAMPA_ACCELERAZIONE = 1000;         // mezzi passi/s^2
const uint32_t TENUTA_PRIMA_DI_SPEGNERE_MS = 100;  // poi le bobine si spengono (se richiesto)

// --- Limiti delle impostazioni ---
const uint16_t FOTO_MIN = 8, FOTO_MAX = 120, FOTO_DEF = 36;
const uint32_t SOSTA_MIN_MS = 1000, SOSTA_MAX_MS = 60000, SOSTA_DEF_MS = 5000;
const uint32_t ASSEST_MIN_MS = 200, ASSEST_MAX_MS = 5000, ASSEST_DEF_MS = 500;
const uint16_t VEL_MIN = 50, VEL_MAX = 500, VEL_DEF = 500;  // mezzi passi/s
const uint8_t ORBITE_MIN = 1, ORBITE_MAX = 6, ORBITE_DEF = 3;
const uint16_t RID_MIN = 1000, RID_MAX = 10000, RID_DEF = 3000;  // millesimi: 3000 = 3,0

const uint32_t SALVA_MIN_MS = 1000, SALVA_MAX_MS = 30000, SALVA_DEF_MS = 3000;    // auto_bluetooth
const uint32_t PC_MIN_MS = 5000, PC_MAX_MS = 120000, PC_DEF_MS = 30000;           // auto_pc
const uint8_t OLED_MINUTI_MAX = 60, OLED_MINUTI_DEF = 5;                          // 0 = mai spento
const uint32_t TRIANGOLI_MIN = 1000, TRIANGOLI_MAX = 10000000, TRIANGOLI_DEF = 500000;
const size_t OGGETTO_MAX = 40;                                                    // caratteri del nome
const char *const OGGETTO_DEF = "oggetto";
const size_t MESSAGGIO_PC_MAX = 120, VERSIONE_PC_MAX = 15;                        // byte

// --- Bluetooth ---
const char *const BT_NOME = "Scanner3D";
const uint16_t TASTO_VOLUME_SU = 0x00E9, TASTO_VOLUME_GIU = 0x00EA;  // pagina HID "Consumer"
const uint32_t TASTO_PREMUTO_MS = 80;
const uint32_t BT_PRONTO_DOPO_MS = 2000;     // dal canale cifrato al primo scatto: il telefono finisce di attivare l'HID
const uint32_t BT_RISPOSTA_MAX_MS = 3000;    // oltre: scatto non riuscito
const uint32_t PC_BLOCCO_MS = 3000;          // piatto bloccato se si interrompe uno scatto del PC
const uint32_t PC_VISTO_MS = 8000;           // oltre: il programma sul PC non risponde

// --- Cicalino (durate in ms: suono, pausa, suono...; 0 = fine) ---
const uint32_t CICALINO_HZ = 2700;
const uint8_t CICALINO_BIT = 10;
const uint16_t BIP_SCATTA[] = {120, 0};
const uint16_t BIP_ALTEZZA[] = {180, 150, 180, 0};
const uint16_t BIP_FINE[] = {1000, 0};
const uint16_t BIP_ERRORE[] = {80, 80, 80, 80, 80, 0};

// --- Tempi ---
const uint32_t TICK_CICLO_MS = 5;
const uint32_t ANTIRIMBALZO_MS = 30;
const uint32_t OLED_AGGIORNA_MS = 100;
const uint32_t OLED_RICERCA_MS = 5000;  // se manca o si stacca, lo ricerca ogni tanto
const uint32_t ERRORE_TASTO_MS = 8000;  // errore del pulsante mostrato sul display

// --- WiFi ---
const char *const NOME_HOST = "scanner3d";
const char *const AP_SSID = "Scanner3D-Setup";
const char *const AP_PASSWORD = "scanner3d";
const uint32_t WIFI_TIMEOUT_MS = 20000;            // oltre: si apre l'access point
const uint32_t WIFI_RIPROVA_MS = 30000;            // nuovo tentativo, nessuno sull'AP
const uint32_t WIFI_RIPROVA_AP_USATO_MS = 300000;  // nuovo tentativo, telefono sull'AP
const uint32_t AP_CHIUDI_DOPO_MS = 60000;          // AP chiuso dopo il collegamento
const uint32_t CLIENT_MUTO_MS = 150;               // connessione web aperta ma muta

// ============================================================================
//  TIPI
// ============================================================================
enum class Stato : uint8_t {
  ATTESA,         // ciclo fermo
  ASSESTAMENTO,   // piatto fermo, si smorzano le vibrazioni
  SOSTA,          // "scatta ora"
  MOVIMENTO,      // passo verso la foto successiva
  RITORNO,        // passo finale che chiude il giro
  PAUSA,
  CAMBIO_ALTEZZA, // aspetta "Continua"
  FINITO,
  SCATTO,         // auto_bluetooth: tasto in partenza
  SALVATAGGIO,    // auto_bluetooth: il telefono salva la foto
  ATTESA_SCATTO,  // auto_pc: aspetta la conferma dello script
  LAVORO_PC       // auto_pc: foto finite, il PC copia ed elabora
};

enum class Modo : uint8_t { MANUALE, BLUETOOTH, PC };

enum class Avviso : uint8_t { NESSUNO, TELEFONO, TASTO, PC_MUTO, PC_ERRORE };

// Stato comunicato dal programma sul PC. L'ordine e' quello dei nomi usati nelle API.
enum class TelefonoPc : uint8_t { ASSENTE, NON_AUTORIZZATO, BLOCCATO, PRONTO };
const char *const NOMI_TELEFONO_PC[] = {"assente", "non_autorizzato", "bloccato", "pronto"};
enum class FasePc : uint8_t { ATTESA, SCATTO, COPIA, ELABORAZIONE, FINITO, ERRORE };
const char *const NOMI_FASE_PC[] = {"attesa", "scatto", "copia", "elaborazione", "finito", "errore"};
const uint8_t PERCENTO_IGNOTO = 255;

struct Impostazioni {
  uint16_t fotoGiro;
  uint32_t sostaMs;
  uint32_t assestMs;
  uint16_t velocita;
  bool antiorario;
  uint8_t orbite;
  bool bip;
  uint16_t riduzioneMilli;
  bool spegniBobine;
  Modo modo;
  bool tastoSu;          // auto_bluetooth: vero = volume su
  uint32_t salvaMs;      // auto_bluetooth: tempo di salvataggio della foto
  uint32_t attesaPcMs;   // auto_pc: tempo massimo per la conferma
  uint8_t oledMinuti;    // spegnimento del display a riposo, 0 = mai
  char oggetto[OGGETTO_MAX + 1];  // auto_pc: nome della cartella e del modello
  bool creaModello;      // auto_pc: a fine scansione il PC lancia RealityScan
  uint32_t triangoli;    // auto_pc: triangoli massimi del modello
  bool maschereAi;       // auto_pc: maschere AI per togliere lo sfondo
};

struct Ciclo {
  Stato stato;
  uint16_t foto;         // foto corrente contata su tutte le orbite: 1..N*orbite, 0 = nessuna
  bool pausaRichiesta;   // pausa chiesta a passo in corso
  int32_t origine;       // posizione motore che vale 0 gradi
  bool eraInMoto;        // serve a riconoscere l'arrivo
  bool assestato;        // piatto fermo da almeno "assestamento"
  bool bobineAccese;
  uint32_t tFermo;       // istante in cui il piatto si e' fermato
  uint32_t tSosta;       // inizio della sosta
  double passiGiro;      // mezzi passi per giro del piatto (con decimali)
  uint32_t msPasso;      // durata stimata di un passo tra due foto
  bool fotoFatta;        // in pausa: la foto corrente e' gia' riuscita, Riprendi avanza
  Avviso avviso;
  char msgPc[101];       // testo ricevuto con /api/scatto_errore
  uint32_t scattoId;     // numero progressivo degli scatti chiesti al PC
  bool idValido;         // lo scatto_id vale ancora per la foto corrente
  uint32_t idConfermato;
  uint32_t ordineBt;     // ordine dato al task Bluetooth per lo scatto corrente
  uint32_t tScatto;      // inizio di SCATTO, SALVATAGGIO o ATTESA_SCATTO
  bool blocco;           // una foto puo' essere ancora in corso: il piatto non si muove
  uint32_t tBlocco, msBlocco;
  uint32_t msPc;         // durata media di uno scatto fatto dal PC
  uint32_t scansione;    // numero casuale, nuovo a ogni Avvia; 0 = nessuna dall'accensione
  uint32_t annullata;    // ultima scansione fermata con Stop: il PC smette di lavorarci
  bool erroreTasto;      // il pulsante fisico non ha potuto eseguire il comando
  uint32_t tErrore;
  char testoErrore[121];
};

struct DatiPc {          // ultimo stato ricevuto dal programma sul PC, sotto lucchetto
  bool visto;
  uint32_t tVisto;
  TelefonoPc telefono;
  bool realityscan;
  FasePc fase;
  uint8_t percento;      // 0-100 oppure PERCENTO_IGNOTO
  uint32_t scansione;    // a quale scansione si riferisce la fase
  char versione[VERSIONE_PC_MAX + 1];
  char messaggio[MESSAGGIO_PC_MAX + 1];
};

struct Telefono {        // scambio con il task Bluetooth, sotto lucchetto
  bool acceso, guasto, collegato, dimentica;
  uint8_t associati;
  uint32_t ordine, fatto;  // ordine diverso da fatto = tasto da premere; ordine 0 = annullato
  bool esito;
};

struct Motore {          // condiviso con l'interrupt
  volatile bool attivo;
  volatile int32_t pos;  // posizione logica, cresce nel verso della scansione
  volatile uint32_t fatti;
  volatile uint32_t totale;
  volatile int8_t dirLogica;
  volatile int8_t dirFisica;
  volatile uint8_t fase;
};

struct Esito {
  int codice;            // 200 = fatto
  const char *messaggio;
};

struct Istantanea {      // copia coerente dello stato, letta sotto lucchetto
  Stato stato;
  uint16_t foto, fotoTotali, fotoGiro;
  uint8_t orbita, orbite;
  bool inMoto, fermo, pausaRichiesta;
  double angolo;
  uint32_t msRimanenti, msSosta, msDurata;
  Modo modo;
  Avviso avviso;
  bool fotoFatta, btCollegato;
  uint32_t scattoId, idConfermato;
  uint8_t oledMinuti;
  char msgPc[101];
  uint32_t scansione, annullata;
  char oggetto[OGGETTO_MAX + 1];
  bool creaModello;
  bool pcAttivo;
  DatiPc pc;
  const char *manca;     // auto_pc: perche' Avvia non partirebbe, vuoto = tutto pronto
  bool erroreTasto;
  char testoErrore[121];
};

struct Schermata {
  char titolo[24];
  char grande[12];   // numero grande del ciclo, vuoto a riposo
  char riga1[32];
  char riga2[32];
  char riga3[32];
  char destra[8];
  uint8_t barra;     // 0-100
  bool inverso;      // avviso: titolo in negativo
  bool testo;        // le tre righe sono un messaggio, tutte in piccolo
};

enum class FaseWifi : uint8_t { NESSUNA_RETE, TENTATIVO, CONNESSO, RIPOSO };

// WebServer del core serve un cliente alla volta e aspetta fino a 5 s una
// connessione aperta ma muta (i browser ne aprono in anticipo). Se intanto un
// altro cliente aspetta, qui la connessione muta viene lasciata subito.
class ServerPronto : public WebServer {
public:
  explicit ServerPronto(int porta) : WebServer(porta) {}
  void handleClient() override {
    if (_currentStatus == HC_WAIT_READ && !client().available() && millis() - _statusChange > CLIENT_MUTO_MS && _server.hasClient()) {
      closeClient();
      _currentStatus = HC_NONE;
    }
    WebServer::handleClient();
  }
};

// ============================================================================
//  VARIABILI GLOBALI
// ============================================================================
SemaphoreHandle_t lucchetto = nullptr;  // protegge C, imp, T, P e il cicalino
Impostazioni imp;
Ciclo C;
Telefono T;
DatiPc P;
uint32_t avvioId = 0;  // numero casuale di questa accensione, scritto solo in setup()
uint32_t ultimoOrdineBt = 0;

portMUX_TYPE muxMotore = portMUX_INITIALIZER_UNLOCKED;  // protegge M
Motore M;
hw_timer_t *timerMotore = nullptr;

// Mezzo passo con ULN2003 e IN1..IN4 in ordine: una sola bobina cambia a ogni passo.
// bit0 = IN1 ... bit3 = IN4:  1, 1+2, 2, 2+3, 3, 3+4, 4, 4+1
const DRAM_ATTR uint8_t SEQUENZA[8] = {0x1, 0x3, 0x2, 0x6, 0x4, 0xC, 0x8, 0x9};

// Rampa: intervalli in microsecondi. Cambia solo a motore fermo.
const uint32_t RAMPA_VOCI_MAX = (VEL_MAX * VEL_MAX) / (2 * RAMPA_ACCELERAZIONE) + 2;
uint32_t rampaUs[RAMPA_VOCI_MAX];
uint32_t rampaVoci = 0;
uint32_t intervalloRegimeUs = 1000000UL / VEL_DEF;

// Cicalino (usato sotto lucchetto)
const uint16_t *bipSequenza = nullptr;
uint8_t bipIndice = 0;
uint32_t bipInizio = 0;

// Rete (usata solo da loop)
ServerPronto server(80);
DNSServer dns;
String retePassword;  // mai restituita dalle API ne' stampata
String reteSsid;
volatile FaseWifi faseWifi = FaseWifi::NESSUNA_RETE;  // letta anche dal task OLED
uint32_t tWifi = 0;
volatile bool apAttivo = false;
bool mdnsAttivo = false;
bool collegaRichiesto = false;  // si esegue dopo aver risposto al browser
bool dimenticaRichiesto = false;
uint32_t tRichiestaWifi = 0;

// Bluetooth (usato solo da taskTelefono)
NimBLEHIDDevice *btHid = nullptr;
NimBLECharacteristic *btTasti = nullptr;
// Report HID: un solo tasto della pagina Consumer (volume, multimedia), 16 bit
uint8_t BT_MAPPA[] = {
  0x05, 0x0C,        // Usage Page (Consumer)
  0x09, 0x01,        // Usage (Consumer Control)
  0xA1, 0x01,        // Collection (Application)
  0x85, 0x01,        //   Report ID (1)
  0x15, 0x00,        //   Logical Minimum (0)
  0x26, 0xFF, 0x03,  //   Logical Maximum (1023)
  0x19, 0x00,        //   Usage Minimum (0)
  0x2A, 0xFF, 0x03,  //   Usage Maximum (1023)
  0x75, 0x10,        //   Report Size (16)
  0x95, 0x01,        //   Report Count (1)
  0x81, 0x00,        //   Input (Data, Array)
  0xC0               // End Collection
};

// OLED (usato da setup e poi solo da taskOled)
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, U8X8_PIN_NONE);
bool oledPresente = false;
uint8_t oledIndirizzo = 0x3C;

// ============================================================================
//  PAGINA WEB
// ============================================================================
const char PAGINA[] PROGMEM = R"HTML(<!DOCTYPE html>
<html lang="it"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="color-scheme" content="dark"><title>Scanner 3D</title>
<style>
:root{--f:#121518;--p:#1c2126;--b:#333b43;--t:#f1f4f6;--s:#a9b4bd;--a:#ffb938;--v:#53d08a;--r:#ff6b5e}
*{box-sizing:border-box}
body{margin:0;background:var(--f);color:var(--t);font:17px/1.45 system-ui,sans-serif}
main{max-width:560px;margin:auto;padding:14px 14px 40px}
@media (min-width:960px){main{max-width:1120px}.colonne{display:grid;grid-template-columns:1fr 1fr;gap:28px;align-items:start}#anello{width:230px}}
header{display:flex;justify-content:space-between;align-items:baseline;gap:10px;color:var(--s);font-size:15px}
h1{font-size:17px;margin:0;color:var(--t)}
h2{font-size:18px;margin:0 0 12px}
#quadro{text-align:center;padding:10px 0 4px}
#stato{font-size:32px;font-weight:700;line-height:1.15;min-height:37px}
#aiuto{color:var(--s);min-height:25px}
#anello{position:relative;width:min(66vw,270px);margin:10px auto}
#anello svg{display:block;width:100%;transform:rotate(-90deg)}
#anello circle{fill:none;stroke-width:9}
#pista{stroke:var(--b)}
#arco{stroke:var(--a);transition:stroke-dashoffset .3s}
#centro{position:absolute;inset:0;display:flex;flex-direction:column;align-items:center;justify-content:center}
#grande{font-size:66px;font-weight:700;line-height:1;font-variant-numeric:tabular-nums}
#sotto{color:var(--s)}
.dati{display:grid;grid-template-columns:repeat(3,1fr);gap:8px;text-align:center;margin:12px 0}
.dati div{font-size:21px;font-weight:600;font-variant-numeric:tabular-nums}
.dati span{display:block;font-size:14px;font-weight:400;color:var(--s)}
.scatta #stato,.scatta #grande{color:var(--v)}.scatta #arco{stroke:var(--v)}
.avviso #stato{color:var(--a)}
button{font:inherit;font-weight:600;min-height:54px;padding:8px 14px;border:1px solid var(--b);border-radius:10px;background:#272e35;color:var(--t);width:100%;touch-action:manipulation}
button:focus-visible,input:focus-visible,select:focus-visible{outline:3px solid var(--a);outline-offset:2px}
button:disabled{opacity:.38}
#principale{min-height:92px;font-size:32px;letter-spacing:.04em;background:var(--a);border-color:var(--a);color:#1b1300}
#bStop{background:#4a1d1a;border-color:var(--r);font-size:20px}
.due{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.pila{display:grid;gap:10px}
section{background:var(--p);border:1px solid var(--b);border-radius:12px;padding:16px;margin-top:18px}
label{display:grid;grid-template-columns:1fr 132px;align-items:center;gap:10px;margin:9px 0}
label small{display:block;color:var(--s);font-size:14px}
input,select{font:inherit;min-height:46px;width:100%;padding:6px 10px;border:1px solid var(--b);border-radius:8px;background:var(--f);color:var(--t)}
.largo{grid-template-columns:1fr}
.nota{color:var(--s);font-size:15px;margin:10px 0}
#avviso{margin:8px 0;padding:10px 12px;border-radius:10px;background:#4a3508;border:1px solid var(--a);font-weight:600;overflow-wrap:anywhere}
#legame{color:var(--s);font-size:15px}
#limite{color:var(--a);font-weight:600}
#sPronto ul{list-style:none;margin:0;padding:0;display:grid;gap:8px}
#sPronto li{display:grid;grid-template-columns:28px 1fr;gap:10px;align-items:start}
#sPronto li small{display:block;color:var(--s);font-size:15px;overflow-wrap:anywhere}
.segno{width:26px;height:26px;border-radius:50%;display:grid;place-items:center;font-size:16px;font-weight:700;background:#5a231f;color:#fff}
.si .segno{background:var(--v);color:#04240f}.forse .segno{background:var(--a);color:#1b1300}
#sPronto.bene{border-color:var(--v)}#sPronto h2{margin-bottom:10px}
#pcMsg{overflow-wrap:anywhere}
details{border-top:1px solid var(--b);margin:14px 0;padding-top:4px}
summary{min-height:48px;display:flex;align-items:center;cursor:pointer;font-weight:600}
summary:before{content:'+';width:26px;font-size:22px;color:var(--a)}details[open] summary:before{content:'\2212'}
summary:focus-visible{outline:3px solid var(--a);outline-offset:2px}
.attento{color:var(--a)}
#messaggio{position:sticky;top:8px;z-index:2;padding:12px 14px;border-radius:10px;background:#5a231f;border:1px solid var(--r)}
#messaggio.ok{background:#173d2a;border-color:var(--v)}
[hidden]{display:none!important}
@media (prefers-reduced-motion:reduce){*{transition:none!important}}
</style></head><body><main>
<header><h1>Scanner 3D</h1><span id="rete">collegamento...</span></header>
<div id="messaggio" role="alert" hidden></div>
<div class="colonne"><div>
<section id="sPronto" hidden><h2 id="tPronto">Pronto per la scansione</h2>
<ul><li id="kPc"><span class="segno" aria-hidden="true"></span><span><b>Programma sul PC</b><small></small></span></li>
<li id="kTel"><span class="segno" aria-hidden="true"></span><span><b>Telefono</b><small></small></span></li>
<li id="kRs"><span class="segno" aria-hidden="true"></span><span><b>RealityScan</b><small></small></span></li></ul>
<p class="nota" id="pcMsg" hidden></p></section>
<div id="quadro">
<div id="stato" aria-live="polite">...</div><div id="aiuto"></div><div id="avviso" role="alert" hidden></div><div id="legame"></div>
<div id="anello"><svg viewBox="0 0 120 120" aria-hidden="true"><circle id="pista" cx="60" cy="60" r="54"/><circle id="arco" cx="60" cy="60" r="54" stroke-dasharray="339.3" stroke-dashoffset="339.3"/></svg>
<div id="centro"><div id="grande">-</div><div id="sotto"></div></div></div>
<div class="dati"><div><span>Foto</span><b id="dFoto">-</b></div><div><span>Orbita</span><b id="dOrbita">-</b></div><div><span id="eTempo">Rimanente</span><b id="dTempo">-</b></div></div>
</div>
<div class="pila"><button id="principale" disabled>AVVIA</button>
<button id="bStop">Stop</button>
<div class="due"><button id="bInd">Indietro di uno</button><button id="bAva">Avanti di uno</button></div></div>

<section id="sBt" hidden><h2>Telecomando Bluetooth</h2>
<p class="nota">Sul telefono: Impostazioni, Bluetooth, associa "Scanner3D". Poi apri la fotocamera e lascia il telefono sul treppiede.</p>
<div class="pila"><button type="button" id="bProva">Prova scatto</button><button type="button" id="bDim">Dimentica il telefono</button>
<div id="bConf" class="pila" hidden><p class="nota">Dopo, elimina "Scanner3D" anche dal menu Bluetooth del telefono.</p><div class="due"><button type="button" id="bNo">Annulla</button><button type="button" id="bSi">Sì, dimentica</button></div></div></div></section>
</div><div>

<section><h2>Impostazioni</h2>
<div class="due"><button type="button" id="pZ">Zephyr Free<br><small>2 orbite x 24 foto</small></button><button type="button" id="pR">RealityScan<br><small>3 orbite x 36 foto</small></button></div>
<form id="modulo"><fieldset id="campi" style="border:0;padding:0;margin:8px 0 0;min-width:0">
<label class="largo">Modo<select name="modo"><option value="manuale">Manuale: scatto io al bip</option><option value="auto_bluetooth">Automatico: scatta l'ESP32 via Bluetooth</option><option value="auto_pc">Automatico: scatta il PC</option></select></label>
<label class="largo" data-modo="auto_pc"><span>Nome dell'oggetto<small>lettere senza accenti, numeri, spazio, - e _</small></span><input name="oggetto" type="text" maxlength="40" pattern="[A-Za-z0-9 _\-]*" placeholder="oggetto" autocomplete="off" title="Solo lettere senza accenti, numeri, spazio, - e _"></label>
<label data-modo="auto_pc"><span>Crea il modello 3D<small>con RealityScan, a fine scansione</small></span><select name="crea_modello"><option value="1">sì</option><option value="0">no, solo foto</option></select></label>
<label>Foto per giro<input name="foto_per_giro" type="number" min="8" max="120" step="1" required></label>
<label>Orbite<input name="orbite" type="number" min="1" max="6" step="1" required></label>
<p class="nota"><span id="totale"></span> <span id="limite"></span></p>
<label data-modo="auto_bluetooth">Tasto<select name="tasto"><option value="volume_su">volume su</option><option value="volume_giu">volume giù</option></select></label>
<label data-modo="auto_bluetooth"><span>Tempo di salvataggio<small>secondi dopo lo scatto</small></span><input name="salvataggio" type="number" min="1" max="30" step="any" required></label>
<label data-modo="manuale"><span>Sosta<small>secondi per scattare</small></span><input name="sosta" type="number" min="1" max="60" step="any" required></label>
<details id="avanzate"><summary>Impostazioni avanzate</summary>
<label data-modo="auto_pc" data-modello><span>Triangoli massimi<small>da 1000 a 10 milioni</small></span><input name="triangoli" type="number" min="1000" max="10000000" step="1" required></label>
<label data-modo="auto_pc" data-modello><span>Maschere AI<small>tolgono lo sfondo dalle foto</small><small class="attento">Molto lente su schede video vecchie: anche 24 secondi a foto</small></span><select name="maschere_ai"><option value="0">no</option><option value="1">sì</option></select></label>
<label data-modo="auto_pc"><span>Attesa massima del PC<small>secondi, poi va in pausa</small></span><input name="attesa_pc" type="number" min="5" max="120" step="any" required></label>
<label><span>Assestamento<small>secondi a piatto fermo prima dello scatto</small></span><input name="assestamento" type="number" min="0.2" max="5" step="any" required></label>
<label><span>Velocità<small>mezzi passi al secondo</small></span><input name="velocita" type="number" min="50" max="500" step="1" required></label>
<label>Verso<select name="verso"><option value="orario">orario</option><option value="antiorario">antiorario</option></select></label>
<label><span>Riduzione<small>giri motore per giro piatto</small></span><input name="riduzione" type="number" min="1" max="10" step="0.001" required></label>
<label>Bip<select name="bip"><option value="1">sì</option><option value="0">no</option></select></label>
<label><span>Spegni bobine a piatto fermo<small>no = il motore tiene la posizione</small></span><select name="spegni_bobine"><option value="0">no</option><option value="1">sì</option></select></label>
<label><span>Spegni display a riposo<small>minuti, 0 = mai</small></span><input name="oled_minuti" type="number" min="0" max="60" step="1" required></label>
</details>
<button>Salva impostazioni</button></fieldset></form>
<p class="nota" id="bloccate" hidden>A ciclo in corso le impostazioni non si possono cambiare.</p>
</section>

<section><h2>Rete WiFi</h2><p class="nota" id="wStato"></p>
<div class="pila"><button type="button" id="wCerca">Cerca reti</button>
<form id="wModulo" class="pila"><label class="largo">Rete trovata<select id="wLista"><option value="">premi "Cerca reti"</option></select></label>
<label class="largo">Nome della rete<input name="ssid" id="wSsid" maxlength="32" required autocomplete="off" autocapitalize="none"></label>
<label class="largo">Password<input name="password" type="password" maxlength="64" autocomplete="off"></label>
<button>Collega</button></form>
<button type="button" id="wDim">Dimentica la rete</button>
<div id="wConf" class="pila" hidden><p class="nota">La rete salvata viene cancellata e lo scanner torna su "Scanner3D-Setup".</p><div class="due"><button type="button" id="wNo">Annulla</button><button type="button" id="wSi">Sì, dimentica</button></div></div></div>
</section>
<p class="nota">Firmware <span id="ver">-</span><span id="verPc"></span></p>
</div></div></main><script>
'use strict';
const $=id=>document.getElementById(id),mod=$('modulo');
let S=null,scadenza=0,sporco=false,timerMsg=0,errori=0,comando='avvia',occupato=false;
const NOMI={attesa:'Pronto',assestamento:'Assestamento',sosta:'Scatta ora',movimento:'Il piatto gira',ritorno:'Ritorno all\'inizio',pausa:'In pausa',cambio_altezza:'Cambia altezza camera',finito:'Finito',scatto:'Scatto...',salvataggio:'Scatto...',attesa_scatto:'Attesa PC',lavoro_pc:'Il PC lavora'};
const AIUTI={attesa:'',assestamento:'Il piatto si assesta',sosta:'Il piatto è fermo',movimento:'Non scattare',ritorno:'Chiusura del giro',pausa:'Riprendi ripete la foto corrente',cambio_altezza:'Sposta la camera, poi premi Continua',finito:'Tutte le foto sono state fatte',scatto:'Invio il tasto al telefono',salvataggio:'Il telefono salva la foto',attesa_scatto:'Il PC scatta e conferma',lavoro_pc:'Foto finite: non spegnere il PC'};
const TEL={assente:'Non collegato: attacca il cavo USB e attiva il debug USB',non_autorizzato:'Non autorizzato: sblocca lo schermo e accetta "Consenti debug USB"',bloccato:'Bloccato: sblocca lo schermo',pronto:'Collegato e sbloccato'};
function msg(t,ok){const m=$('messaggio');m.textContent=t;m.className=ok?'ok':'';m.hidden=false;clearTimeout(timerMsg);timerMsg=setTimeout(()=>{m.hidden=true},ok?4000:8000)}
async function api(via,dati){
  const c=new AbortController(),t=setTimeout(()=>c.abort(),6000);
  try{
    const r=await fetch(via,{method:dati?'POST':'GET',body:dati?new URLSearchParams(dati):undefined,signal:c.signal,cache:'no-store'});
    const j=await r.json().catch(()=>({}));
    if(!r.ok){const e=new Error(j.errore||'Errore '+r.status);e.api=true;throw e}
    return j;
  }catch(e){if(!e.api)e=new Error('Lo scanner non risponde');throw e}finally{clearTimeout(t)}
}
function tempo(s){s=Math.max(0,Math.ceil(s));const m=Math.floor(s/60);return m+':'+String(s%60).padStart(2,'0')}
function spunta(id,come,testo){const l=$(id);l.className=come;l.querySelector('.segno').textContent=come==='si'?'\u2713':come==='forse'?'!':'\u00d7';l.querySelector('small').textContent=testo}
function pronto(j,ciclo){
  const p=j.pc,si=j.modo==='auto_pc';$('sPronto').hidden=!si||(ciclo&&!['pausa','cambio_altezza'].includes(j.stato));
  if(!si)return;
  $('tPronto').textContent=p.pronto?'Pronto per la scansione':'Non ancora pronto';$('sPronto').className=p.pronto?'bene':'';
  spunta('kPc',p.attivo?'si':'no',p.attivo?'Attivo':'Non risponde: sul PC fai doppio clic su avvia_scanner.bat');
  spunta('kTel',p.attivo&&p.telefono==='pronto'?'si':'no',p.attivo?TEL[p.telefono]||'':'In attesa del programma sul PC');
  spunta('kRs',p.attivo&&p.realityscan?'si':j.crea_modello?'forse':'si',!p.attivo?'In attesa del programma sul PC':p.realityscan?'Trovato':j.crea_modello?'Non trovato: le foto si fanno lo stesso, il modello no':'Non trovato, ma non serve: il modello non è richiesto');
  const m=p.attivo?p.messaggio:'';$('pcMsg').hidden=!m;$('pcMsg').textContent=m;
}
function mostra(j){
  S=j;scadenza=performance.now()+j.sosta_rimanente*1000;
  const st=j.stato,ciclo=!['attesa','finito'].includes(st);
  $('stato').textContent=st==='attesa'&&j.in_movimento?'Il piatto gira':NOMI[st]||st;
  $('aiuto').textContent=j.pausa_richiesta?(st==='movimento'?'Pausa a fine passo':'Pausa a fine foto'):st==='pausa'&&j.foto_fatta?'Riprendi passa alla foto successiva':AIUTI[st]||'';
  if(j.modo==='auto_pc'){
    if(st==='attesa'&&!j.in_movimento&&!j.pc.pronto){$('stato').textContent='Non ancora pronto';$('aiuto').textContent=j.pc.manca}
    const p=j.pc,mio=p.attivo&&p.scansione===j.scansione;
    if(st==='lavoro_pc'&&mio){
      const q=p.percento===null?'':' '+p.percento+'%';
      if(p.fase==='copia')$('stato').textContent='Copia delle foto'+q;
      if(p.fase==='elaborazione')$('stato').textContent='Creo il modello 3D'+q;
      if(p.messaggio)$('aiuto').textContent=p.messaggio;
    }
    if(st==='finito'){$('stato').textContent=j.avviso?'Finito con un errore':j.crea_modello?'Modello pronto':'Foto copiate';$('aiuto').textContent=mio&&!j.avviso?p.messaggio:''}
  }
  pronto(j,ciclo);
  $('quadro').className=['sosta','scatto','salvataggio','attesa_scatto'].includes(st)?'scatta':(st==='cambio_altezza'||st==='pausa')?'avviso':'';
  $('avviso').hidden=!j.avviso;if($('avviso').textContent!==j.avviso)$('avviso').textContent=j.avviso;
  $('legame').textContent=j.modo==='auto_bluetooth'?'Bluetooth: telefono '+(j.bluetooth_collegato?'collegato':'non collegato'):j.modo==='auto_pc'?'Oggetto: '+j.oggetto:'';
  $('sBt').hidden=j.modo!=='auto_bluetooth';
  $('bProva').disabled=j.in_movimento||!j.bluetooth_collegato||(ciclo&&st!=='pausa');$('bDim').disabled=ciclo||j.in_movimento;
  $('dFoto').textContent=j.foto+'/'+j.foto_totali;
  $('dOrbita').textContent=j.orbita+'/'+j.orbite;
  $('eTempo').textContent=ciclo?'Rimanente':'Durata';
  $('dTempo').textContent=tempo(ciclo?j.secondi_rimanenti:j.durata_stimata);
  const q=st==='finito'?1:j.foto_giro/j.foto_per_giro;
  $('arco').style.strokeDashoffset=339.3*(1-q);
  const p=$('principale');let nome='AVVIA';comando='avvia';p.disabled=false;
  if(st==='pausa'||j.pausa_richiesta){nome='Riprendi';comando='riprendi'}
  else if(st==='cambio_altezza'){nome='Continua';comando='continua'}
  else if(st==='lavoro_pc'){nome='Attendi il PC';p.disabled=true}
  else if(ciclo){nome='Pausa';comando='pausa';p.disabled=st==='ritorno'}
  else p.disabled=j.in_movimento;
  p.textContent=nome;
  const passo=(!ciclo||st==='pausa')&&!j.in_movimento;
  $('bInd').disabled=!passo||(st==='pausa'&&j.foto_giro<=1);
  $('bAva').disabled=!passo||(st==='pausa'&&j.foto_giro>=j.foto_per_giro);
  const bl=ciclo||j.in_movimento;
  $('campi').disabled=$('pZ').disabled=$('pR').disabled=bl;$('bloccate').hidden=!ciclo;
  $('rete').textContent=j.ip;$('ver').textContent=j.versione;$('verPc').textContent=j.pc.attivo?', programma PC '+j.pc.versione:'';
  conto();
}
function conto(){
  if(!S)return;
  if(S.stato==='sosta'||S.stato==='salvataggio'){$('grande').textContent=Math.max(0,Math.ceil((scadenza-performance.now())/1000));$('sotto').textContent='secondi'}
  else if(S.stato==='lavoro_pc'&&S.pc.percento!==null&&S.pc.scansione===S.scansione){$('grande').textContent=S.pc.percento+'%';$('sotto').textContent=S.oggetto;$('arco').style.strokeDashoffset=339.3*(1-S.pc.percento/100)}
  else if(S.foto){$('grande').textContent=S.foto;$('sotto').textContent='foto su '+S.foto_totali}
  else{$('grande').textContent=Math.round(S.angolo)%360+'°';$('sotto').textContent='posizione'}
}
async function aggiorna(){
  try{const j=await api('/api/stato');if(!occupato)mostra(j);errori=0}
  catch(e){if(++errori>2){$('stato').textContent='Non collegato';$('aiuto').textContent='Lo scanner continua da solo. Riprovo...';$('rete').textContent='non collegato'}}
}
async function ciclo(){await aggiorna();setTimeout(ciclo,document.hidden?3000:600)}
async function manda(via,dati){
  occupato=true;
  try{mostra(await api(via,dati||{}));return true}catch(e){msg(e.message);return false}finally{occupato=false}
}
function totale(){
  const n=(+mod.foto_per_giro.value||0)*(+mod.orbite.value||0);
  $('totale').textContent='Foto totali: '+n+'.';
  $('limite').textContent=n>50&&mod.modo.value!=='auto_pc'?'Oltre il limite di Zephyr Free (50).':'';
}
function perModo(){document.querySelectorAll('[data-modo]').forEach(l=>{const no=l.dataset.modo!==mod.modo.value||('modello' in l.dataset&&mod.crea_modello.value==='0');l.hidden=no;l.querySelector('input,select').disabled=no})}
function riempi(j){for(const k in j)if(mod.elements[k]){const v=j[k];mod.elements[k].value=v===true?'1':v===false?'0':v}sporco=false;totale();perModo()}
async function leggi(){try{riempi(await api('/api/impostazioni'))}catch(e){setTimeout(leggi,2000)}}
async function salva(){
  if(!mod.checkValidity()){mod.reportValidity();return false}
  try{riempi(await api('/api/impostazioni',new FormData(mod)));msg('Impostazioni salvate',true);return true}
  catch(e){msg(e.message);return false}
}
function preset(n,o){mod.foto_per_giro.value=n;mod.orbite.value=o;totale();salva()}
$('principale').onclick=async()=>{const c=comando;if(c==='avvia'&&sporco&&!await salva())return;manda('/api/'+c)};
$('bStop').onclick=()=>manda('/api/stop');
$('bInd').onclick=()=>manda('/api/passo',{dir:-1});
$('bAva').onclick=()=>manda('/api/passo',{dir:1});
$('pZ').onclick=()=>preset(24,2);$('pR').onclick=()=>preset(36,3);
mod.oninput=()=>{sporco=true;totale();perModo()};
mod.addEventListener('invalid',e=>{if($('avanzate').contains(e.target))$('avanzate').open=true},true);
mod.onsubmit=e=>{e.preventDefault();salva()};
$('bProva').onclick=async()=>{$('bProva').disabled=true;try{msg((await api('/api/prova_scatto',{})).messaggio,true)}catch(e){msg(e.message)}};
$('bDim').onclick=()=>{$('bConf').hidden=false};$('bNo').onclick=()=>{$('bConf').hidden=true};
$('bSi').onclick=async()=>{$('bConf').hidden=true;try{await api('/api/bluetooth/dimentica',{conferma:'si'});msg('Telefono dimenticato',true)}catch(e){msg(e.message)}};
async function wifi(){
  try{const w=await api('/api/wifi');
    $('wStato').textContent=w.collegato?'Collegato a "'+w.ssid+'", indirizzo '+w.ip+' (http://scanner3d.local).':w.ssid?'Rete salvata "'+w.ssid+'": '+(w.tentativo?'collegamento in corso...':'non raggiunta, riprovo da solo.'):'Nessuna rete salvata. Lo scanner funziona anche così, da "Scanner3D-Setup".';
    $('wDim').disabled=!w.ssid}catch(e){}
}
async function cicloWifi(){if(!document.hidden)await wifi();setTimeout(cicloWifi,5000)}
$('wCerca').onclick=async()=>{
  const b=$('wCerca');b.disabled=true;b.textContent='Ricerca...';
  try{
    await api('/api/wifi/cerca',{});let r;
    for(let i=0;i<20;i++){await new Promise(f=>setTimeout(f,1000));try{r=await api('/api/wifi/reti')}catch(e){if(e.api)throw e;continue}if(!r.in_corso)break}
    if(!r||r.in_corso)throw new Error('Ricerca troppo lunga, riprova');
    const visti=new Set(),l=$('wLista');l.textContent='';
    const o=document.createElement('option');o.value='';o.textContent=r.reti.length?'scegli la rete':'nessuna rete trovata';l.append(o);
    r.reti.sort((a,b)=>b.segnale-a.segnale).forEach(n=>{if(!n.ssid||visti.has(n.ssid))return;visti.add(n.ssid);const x=document.createElement('option');x.value=n.ssid;x.textContent=n.ssid+' ('+n.segnale+' dBm'+(n.protetta?'':', aperta')+')';l.append(x)});
  }catch(e){msg(e.message)}finally{b.disabled=false;b.textContent='Cerca reti'}
};
$('wLista').onchange=e=>{if(e.target.value)$('wSsid').value=e.target.value};
$('wModulo').onsubmit=async e=>{e.preventDefault();
  try{await api('/api/wifi',new FormData(e.target));e.target.password.value='';msg('Provo a collegarmi. Se la pagina si ferma, metti il telefono sulla stessa rete e apri http://scanner3d.local',true);wifi()}catch(x){msg(x.message)}};
$('wDim').onclick=()=>{$('wConf').hidden=false};$('wNo').onclick=()=>{$('wConf').hidden=true};
$('wSi').onclick=async()=>{$('wConf').hidden=true;try{await api('/api/wifi/dimentica',{conferma:'si'});msg('Rete dimenticata. Collegati a "Scanner3D-Setup".',true)}catch(e){msg(e.message)}};
setInterval(conto,200);leggi();ciclo();cicloWifi();
</script></body></html>)HTML";

// ============================================================================
//  UTILITA'
// ============================================================================
// Differenza senza segno: resta giusta anche quando millis() riparte da zero (49 giorni).
uint32_t trascorsi(uint32_t da) {
  return millis() - da;
}

void prendi() {
  xSemaphoreTake(lucchetto, portMAX_DELAY);
}

void lascia() {
  xSemaphoreGive(lucchetto);
}

const char *nomeStato(Stato s) {
  switch (s) {
    case Stato::ATTESA:         return "attesa";
    case Stato::ASSESTAMENTO:   return "assestamento";
    case Stato::SOSTA:          return "sosta";
    case Stato::MOVIMENTO:      return "movimento";
    case Stato::RITORNO:        return "ritorno";
    case Stato::PAUSA:          return "pausa";
    case Stato::CAMBIO_ALTEZZA: return "cambio_altezza";
    case Stato::FINITO:         return "finito";
    case Stato::SCATTO:         return "scatto";
    case Stato::SALVATAGGIO:    return "salvataggio";
    case Stato::ATTESA_SCATTO:  return "attesa_scatto";
    case Stato::LAVORO_PC:      return "lavoro_pc";
  }
  return "sconosciuto";
}

const char *nomeModo(Modo m) {
  switch (m) {
    case Modo::MANUALE:   return "manuale";
    case Modo::BLUETOOTH: return "auto_bluetooth";
    case Modo::PC:        return "auto_pc";
  }
  return "manuale";
}

// Testo sicuro dentro una stringa JSON (i nomi di rete possono contenere di tutto)
String jsonTesto(const String &testo) {
  String r;
  r.reserve(testo.length() + 8);
  for (size_t i = 0; i < testo.length(); i++) {
    char c = testo[i];
    if (c == '"' || c == '\\') {
      r += '\\';
      r += c;
    } else if ((uint8_t)c < 0x20) {
      char b[8];
      snprintf(b, sizeof(b), "\\u%04x", (unsigned)(uint8_t)c);
      r += b;
    } else {
      r += c;
    }
  }
  return r;
}

// Lunghezza del carattere UTF-8 che comincia in p (al massimo "resto" byte), 0 = non valido.
size_t lungoUtf8(const uint8_t *p, size_t resto) {
  size_t n = p[0] < 0x80 ? 1 : p[0] >= 0xC2 && p[0] <= 0xDF ? 2 : (p[0] & 0xF0) == 0xE0 ? 3 : p[0] >= 0xF0 && p[0] <= 0xF4 ? 4 : 0;
  if (n == 0 || n > resto) {
    return 0;
  }
  for (size_t i = 1; i < n; i++) {
    if ((p[i] & 0xC0) != 0x80) {
      return 0;
    }
  }
  bool vietato = (p[0] == 0xE0 && p[1] < 0xA0) || (p[0] == 0xED && p[1] > 0x9F) || (p[0] == 0xF0 && p[1] < 0x90) || (p[0] == 0xF4 && p[1] > 0x8F);
  return vietato ? 0 : n;
}

// Copia un testo ricevuto dalla rete: niente caratteri di controllo ne' UTF-8 guasto,
// lunghezza limitata senza spezzare un carattere.
void copiaPulito(const String &da, char *a, size_t dimensione) {
  const uint8_t *p = (const uint8_t *)da.c_str();
  size_t resto = da.length(), scritti = 0;
  while (resto > 0) {
    size_t n = lungoUtf8(p, resto);
    size_t occupa = n ? n : 1;
    if (scritti + occupa >= dimensione) {
      break;
    }
    if (n == 0) {
      a[scritti] = '?';
    } else if (n == 1) {
      a[scritti] = p[0] < 0x20 || p[0] == 0x7F ? ' ' : (char)p[0];
    } else {
      memcpy(a + scritti, p, n);
    }
    scritti += occupa;
    p += occupa;
    resto -= occupa;
  }
  a[scritti] = '\0';
}

// Nome dell'oggetto: 1-40 caratteri tra lettere senza accenti, numeri, spazio, - e _
bool nomeValido(const String &nome) {
  if (nome.length() < 1 || nome.length() > OGGETTO_MAX) {
    return false;
  }
  for (size_t i = 0; i < nome.length(); i++) {
    char c = nome[i];
    if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '-' || c == '_')) {
      return false;
    }
  }
  return true;
}

// ============================================================================
//  MOTORE (timer hardware)
// ============================================================================
void ARDUINO_ISR_ATTR scriviBobine(uint8_t maschera) {
  for (uint8_t i = 0; i < 4; i++) {
    digitalWrite(PIN_BOBINE[i], (maschera >> i) & 1);
  }
}

// Intervallo prima del mezzo passo i di un movimento lungo n: rampa simmetrica.
uint32_t ARDUINO_ISR_ATTR intervalloPasso(uint32_t i, uint32_t n) {
  uint32_t daFine = n - 1 - i;
  uint32_t d = i < daFine ? i : daFine;
  return d < rampaVoci ? rampaUs[d] : intervalloRegimeUs;
}

// Il contatore del timer riparte da solo a ogni allarme: nessuna deriva.
void ARDUINO_ISR_ATTR interruptPasso() {
  portENTER_CRITICAL_ISR(&muxMotore);
  if (M.attivo) {
    M.fase = (uint8_t)((M.fase + 8 + M.dirFisica) & 7);
    scriviBobine(SEQUENZA[M.fase]);
    M.pos = M.pos + M.dirLogica;
    M.fatti = M.fatti + 1;
    if (M.fatti >= M.totale) {
      M.attivo = false;
    }
  }
  // A motore fermo l'allarme va lontano (12 giorni): se scatta, non fa nulla.
  timerAlarm(timerMotore, M.attivo ? intervalloPasso(M.fatti, M.totale) : (1ULL << 40), true, 0);
  portEXIT_CRITICAL_ISR(&muxMotore);
}

void leggiMotore(bool &attivo, int32_t &pos) {
  portENTER_CRITICAL(&muxMotore);
  attivo = M.attivo;
  pos = M.pos;
  portEXIT_CRITICAL(&muxMotore);
}

bool motoreInMoto() {
  bool a;
  int32_t p;
  leggiMotore(a, p);
  return a;
}

int32_t motorePosizione() {
  bool a;
  int32_t p;
  leggiMotore(a, p);
  return p;
}

// Con lucchetto preso e motore fermo.
void calcolaRampa(uint16_t velocita) {
  double v0 = velocita < RAMPA_VEL_INIZIALE ? velocita : RAMPA_VEL_INIZIALE;
  rampaVoci = 0;
  intervalloRegimeUs = (uint32_t)lround(1e6 / velocita);
  while (rampaVoci < RAMPA_VOCI_MAX) {
    double v = sqrt(v0 * v0 + 2.0 * RAMPA_ACCELERAZIONE * rampaVoci);
    if (v >= velocita) {
      break;
    }
    rampaUs[rampaVoci++] = (uint32_t)lround(1e6 / v);
  }
}

uint32_t durataMovimentoMs(uint32_t passi) {
  uint64_t us = 0;
  for (uint32_t i = 0; i < passi; i++) {
    us += intervalloPasso(i, passi);
  }
  return (uint32_t)(us / 1000);
}

// Con lucchetto preso e motore fermo.
void motoreVaiA(int32_t bersaglio) {
  int32_t delta = bersaglio - motorePosizione();
  if (delta == 0) {
    return;
  }
  bool avanti = delta > 0;
  bool fisicoAvanti = avanti != (imp.antiorario != INVERTI_VERSO);
  portENTER_CRITICAL(&muxMotore);
  M.dirLogica = avanti ? 1 : -1;
  M.dirFisica = fisicoAvanti ? 1 : -1;
  M.fatti = 0;
  M.totale = (uint32_t)(avanti ? delta : -delta);
  scriviBobine(SEQUENZA[M.fase]);  // riaggancia la fase corrente prima di muovere
  M.attivo = true;
  timerWrite(timerMotore, 0);
  timerAlarm(timerMotore, intervalloPasso(0, M.totale), true, 0);
  portEXIT_CRITICAL(&muxMotore);
  C.bobineAccese = true;
  C.eraInMoto = true;
  C.assestato = false;
}

void motoreFermaSubito() {
  portENTER_CRITICAL(&muxMotore);
  M.attivo = false;
  portEXIT_CRITICAL(&muxMotore);
}

// Bobine a motore fermo: accese sulla fase corrente oppure tutte spente.
void motoreBobine(bool accese) {
  portENTER_CRITICAL(&muxMotore);
  if (!M.attivo) {
    scriviBobine(accese ? SEQUENZA[M.fase] : 0);
  }
  portEXIT_CRITICAL(&muxMotore);
  C.bobineAccese = accese;
}

// ============================================================================
//  CICALINO (senza attese, con lucchetto preso)
// ============================================================================
void cicalino(bool acceso) {
  ledcWrite(PIN_CICALINO, acceso ? (1U << (CICALINO_BIT - 1)) : 0);
}

void bipAvvia(const uint16_t *sequenza) {
  if (!imp.bip) {
    return;
  }
  bipSequenza = sequenza;
  bipIndice = 0;
  bipInizio = millis();
  cicalino(true);
}

void bipFerma() {
  bipSequenza = nullptr;
  cicalino(false);
}

void bipTick() {
  if (!bipSequenza || trascorsi(bipInizio) < bipSequenza[bipIndice]) {
    return;
  }
  bipIndice++;
  bipInizio = millis();
  if (bipSequenza[bipIndice] == 0) {
    bipFerma();
  } else {
    cicalino((bipIndice & 1) == 0);
  }
}

// ============================================================================
//  CICLO (tutte queste funzioni: con lucchetto preso)
// ============================================================================
// Posizione assoluta della foto di indice i (0 = partenza). L'indice continua a
// crescere tra un'orbita e l'altra: l'arrotondamento non si accumula mai e
// l'indice N cade sul giro intero.
int32_t posizioneIndice(int32_t i) {
  return C.origine + (int32_t)llround((double)i * C.passiGiro / imp.fotoGiro);
}

uint16_t fotoTotali() {
  return (uint16_t)(imp.fotoGiro * imp.orbite);
}

bool cicloInCorso() {
  return C.stato != Stato::ATTESA && C.stato != Stato::FINITO;
}

// Da chiamare quando cambiano le impostazioni, a motore fermo.
void ricalcola() {
  C.passiGiro = MEZZI_PASSI_GIRO_MOTORE * imp.riduzioneMilli / 1000.0;
  C.origine = motorePosizione();
  calcolaRampa(imp.velocita);
  C.msPasso = durataMovimentoMs((uint32_t)lround(C.passiGiro / imp.fotoGiro));
}

// Il piatto resta fermo per questo tempo, qualunque comando arrivi.
void bloccaPiatto(uint32_t ms) {
  C.blocco = true;
  C.tBlocco = millis();
  C.msBlocco = ms;
}

void iniziaAssestamento() {
  C.stato = Stato::ASSESTAMENTO;
  C.pausaRichiesta = false;
  C.fotoFatta = false;
  C.assestato = false;
  C.tFermo = millis();
}

// La foto g sta all'indice g-1, quindi il passo dopo la foto g porta all'indice g.
void vaiAvanti() {
  C.fotoFatta = false;
  C.idValido = false;
  bool fineGiro = (C.foto % imp.fotoGiro) == 0;
  motoreVaiA(posizioneIndice(C.foto));
  if (fineGiro) {
    C.stato = Stato::RITORNO;
  } else {
    C.foto++;
    C.stato = Stato::MOVIMENTO;
  }
}

// Foto automatica riuscita: si avanza, oppure ci si ferma se era stata chiesta la pausa.
void fotoConclusa() {
  C.blocco = false;
  C.idValido = false;
  if (C.pausaRichiesta) {
    C.pausaRichiesta = false;
    C.fotoFatta = true;
    C.stato = Stato::PAUSA;
  } else {
    vaiAvanti();
  }
}

// Foto automatica non riuscita: pausa con avviso. Riprendi ripete la stessa foto.
void fotoFallita(Avviso avviso) {
  T.ordine = 0;
  C.avviso = avviso;
  C.pausaRichiesta = false;
  C.fotoFatta = false;
  C.stato = Stato::PAUSA;
  bipAvvia(BIP_ALTEZZA);
}

uint32_t ordinaTasto() {
  if (++ultimoOrdineBt == 0) {
    ultimoOrdineBt = 1;
  }
  T.ordine = ultimoOrdineBt;
  return ultimoOrdineBt;
}

// Controllo comune ai comandi che portano a uno scatto Bluetooth.
Esito telefonoPronto() {
  if (imp.modo != Modo::BLUETOOTH || T.collegato) {
    return {200, ""};
  }
  if (T.guasto) {
    return {500, "il Bluetooth non si accende: spegni e riaccendi lo scanner"};
  }
  if (!T.acceso) {
    return {409, "il Bluetooth si sta accendendo: riprova tra qualche secondo"};
  }
  return {409, "telefono non collegato: associa \"Scanner3D\" dalle impostazioni Bluetooth del telefono"};
}

bool pcAttivo() {
  if (P.visto && trascorsi(P.tVisto) > PC_VISTO_MS) {
    P.visto = false;
  }
  return P.visto;
}

// Il PC sta ancora copiando o elaborando una scansione che nessuno ha fermato.
bool pcOccupato() {
  return pcAttivo() && (P.fase == FasePc::COPIA || P.fase == FasePc::ELABORAZIONE) && P.scansione != C.annullata;
}

Esito pcPronto(bool nuovaScansione) {
  if (!pcAttivo()) {
    return {409, "il programma sul PC non risponde: sul PC fai doppio clic su avvia_scanner.bat"};
  }
  if (nuovaScansione && pcOccupato()) {
    return {409, "il PC lavora alla scansione precedente: aspetta o premi Stop"};
  }
  switch (P.telefono) {
    case TelefonoPc::ASSENTE:         return {409, "telefono non collegato al PC: attacca il cavo USB e attiva il debug USB"};
    case TelefonoPc::NON_AUTORIZZATO: return {409, "sblocca il telefono e accetta \"Consenti debug USB\""};
    case TelefonoPc::BLOCCATO:        return {409, "telefono bloccato: sblocca lo schermo e riprova"};
    case TelefonoPc::PRONTO:          break;
  }
  return {200, ""};
}

// Controllo comune ai comandi che portano a uno scatto, secondo il modo.
Esito scattoPossibile(bool nuovaScansione) {
  return imp.modo == Modo::PC ? pcPronto(nuovaScansione) : telefonoPronto();
}

uint32_t numeroNuovo(uint32_t vecchio) {
  uint32_t n;
  do {
    n = esp_random();
  } while (n == 0 || n == vecchio);
  return n;
}

Esito cmdAvvia() {
  if (!timerMotore) {
    return {500, "timer del motore non disponibile"};
  }
  if (C.stato == Stato::LAVORO_PC) {
    return {409, "il PC lavora alla scansione precedente: aspetta o premi Stop"};
  }
  if (cicloInCorso()) {
    return {409, "ciclo già in corso"};
  }
  if (motoreInMoto()) {
    return {409, "il piatto si sta muovendo: aspetta che sia fermo"};
  }
  Esito tel = scattoPossibile(true);
  if (tel.codice != 200) {
    return tel;
  }
  C.scansione = numeroNuovo(C.scansione);
  C.origine = motorePosizione();
  C.foto = 1;
  C.idValido = false;
  C.avviso = Avviso::NESSUNO;
  motoreBobine(true);
  iniziaAssestamento();
  return {200, ""};
}

Esito cmdPausa() {
  switch (C.stato) {
    case Stato::ASSESTAMENTO:
    case Stato::SOSTA:
      C.stato = Stato::PAUSA;
      return {200, ""};
    case Stato::MOVIMENTO:
    case Stato::SCATTO:
    case Stato::SALVATAGGIO:
    case Stato::ATTESA_SCATTO:
      C.pausaRichiesta = true;  // finisce il passo o la foto e poi si ferma
      return {200, ""};
    case Stato::PAUSA:
      return {409, "già in pausa"};
    case Stato::RITORNO:
      return {409, "giro finito: il piatto si ferma da solo alla partenza"};
    case Stato::LAVORO_PC:
      return {409, "il PC sta lavorando: aspetta la fine oppure premi Stop nella pagina"};
    default:
      return {409, "nessun ciclo da mettere in pausa"};
  }
}

Esito cmdRiprendi() {
  if (C.stato != Stato::PAUSA && !C.pausaRichiesta) {
    return {409, "il ciclo non è in pausa"};
  }
  // Se resta solo il ritorno alla partenza, il telefono non serve piu'.
  bool soloRitorno = C.stato == Stato::PAUSA && C.fotoFatta && C.foto >= fotoTotali();
  Esito tel = scattoPossibile(false);
  if (tel.codice != 200 && !soloRitorno) {
    return tel;
  }
  if (C.fotoFatta && C.blocco) {
    return {409, "scatto in corso: aspetta che la foto sia salvata"};  // Riprendi muoverebbe subito il piatto
  }
  C.avviso = Avviso::NESSUNO;
  if (C.pausaRichiesta) {
    C.pausaRichiesta = false;
    return {200, ""};
  }
  if (C.fotoFatta) {
    vaiAvanti();
  } else if (motoreInMoto()) {
    C.stato = Stato::MOVIMENTO;  // passo manuale ancora in corso
    C.pausaRichiesta = false;
  } else {
    iniziaAssestamento();  // la foto corrente viene riproposta per intero
  }
  return {200, ""};
}

Esito cmdContinua() {
  if (C.stato != Stato::CAMBIO_ALTEZZA) {
    return {409, "nessun cambio di altezza in attesa"};
  }
  Esito tel = scattoPossibile(false);
  if (tel.codice != 200) {
    return tel;
  }
  C.avviso = Avviso::NESSUNO;
  C.idValido = false;
  C.foto++;
  iniziaAssestamento();
  return {200, ""};
}

Esito cmdStop() {
  motoreFermaSubito();
  bipFerma();
  // Una foto appena chiesta puo' essere ancora in corso: niente passi manuali per un po'.
  if (C.stato == Stato::SCATTO) {
    bloccaPiatto(imp.salvaMs);
  } else if (C.stato == Stato::ATTESA_SCATTO) {
    bloccaPiatto(PC_BLOCCO_MS);
  }
  if (cicloInCorso()) {
    C.annullata = C.scansione;
  } else if (pcOccupato()) {
    C.annullata = P.scansione;  // per esempio dopo un riavvio dell'ESP32 a elaborazione in corso
  }
  T.ordine = 0;
  C.stato = Stato::ATTESA;
  C.foto = 0;
  C.pausaRichiesta = false;
  C.fotoFatta = false;
  C.idValido = false;
  C.avviso = Avviso::NESSUNO;
  return {200, ""};
}

Esito cmdPasso(int dir) {
  if (!timerMotore) {
    return {500, "timer del motore non disponibile"};
  }
  if (cicloInCorso() && C.stato != Stato::PAUSA) {
    return {409, "avanti e indietro solo a ciclo fermo o in pausa"};
  }
  if (motoreInMoto()) {
    return {409, "il piatto si sta già muovendo"};
  }
  if (C.blocco) {
    return {409, "scatto in corso: aspetta che la foto sia salvata"};
  }
  if (C.stato == Stato::PAUSA) {
    uint16_t nelGiro = (uint16_t)((C.foto - 1) % imp.fotoGiro) + 1;
    if (dir > 0 && nelGiro == imp.fotoGiro) {
      return {409, "sei all'ultima foto del giro: premi Riprendi"};
    }
    if (dir < 0 && nelGiro == 1) {
      return {409, "sei alla prima foto del giro"};
    }
    C.foto = (uint16_t)(C.foto + dir);
    C.fotoFatta = false;  // nuova posizione, foto da fare
    C.idValido = false;
    motoreVaiA(posizioneIndice(C.foto - 1));
    return {200, ""};
  }
  // Ciclo fermo: prima posizione foto oltre quella attuale, anche dopo uno Stop a meta' passo.
  C.stato = Stato::ATTESA;
  C.foto = 0;
  int32_t pos = motorePosizione();
  int32_t i = (int32_t)floor((double)(pos - C.origine) * imp.fotoGiro / C.passiGiro);
  if (dir > 0) {
    i--;
    while (posizioneIndice(i) <= pos) {
      i++;
    }
  } else {
    i += 2;
    while (posizioneIndice(i) >= pos) {
      i--;
    }
  }
  motoreVaiA(posizioneIndice(i));
  return {200, ""};
}

Esito cmdScattoFatto(uint32_t id) {
  if (C.stato != Stato::ATTESA_SCATTO || id != C.scattoId) {
    return {409, "scatto_id diverso da quello atteso"};
  }
  C.msPc = (C.msPc * 3 + trascorsi(C.tScatto)) / 4;
  C.idConfermato = id;
  fotoConclusa();
  return {200, ""};
}

Esito cmdScattoErrore(uint32_t id, const char *messaggio) {
  if (C.stato != Stato::ATTESA_SCATTO || id != C.scattoId) {
    return {409, "scatto_id diverso da quello atteso"};
  }
  strlcpy(C.msgPc, messaggio, sizeof(C.msgPc));
  fotoFallita(Avviso::PC_ERRORE);
  return {200, ""};
}

Esito cmdProvaScatto() {
  if (imp.modo != Modo::BLUETOOTH) {
    return {409, "la prova vale solo nel modo automatico Bluetooth"};
  }
  if (cicloInCorso() && C.stato != Stato::PAUSA) {
    return {409, "prova possibile solo a ciclo fermo o in pausa"};
  }
  if (motoreInMoto() || C.blocco) {
    return {409, "aspetta che il piatto sia fermo e la foto salvata"};
  }
  Esito tel = telefonoPronto();
  if (tel.codice != 200) {
    return tel;
  }
  ordinaTasto();
  bloccaPiatto(imp.salvaMs + TASTO_PREMUTO_MS);
  return {200, ""};
}

// Piatto fermo e assestato: parte la foto, secondo il modo.
void iniziaFoto() {
  C.tScatto = millis();
  switch (imp.modo) {
    case Modo::MANUALE:
      C.stato = Stato::SOSTA;
      C.tSosta = millis();
      bipAvvia(BIP_SCATTA);
      break;
    case Modo::BLUETOOTH:
      if (!T.collegato) {
        fotoFallita(Avviso::TELEFONO);
      } else {
        C.stato = Stato::SCATTO;
        C.ordineBt = ordinaTasto();
      }
      break;
    case Modo::PC:
      if (!C.idValido) {  // dopo un errore l'id resta lo stesso: e' la stessa foto
        C.scattoId++;
        C.idValido = true;
      }
      C.stato = Stato::ATTESA_SCATTO;
      break;
  }
}

// Foto finite: si aspetta che il PC dica "finito" oppure "errore" per questa scansione.
void seguiPc() {
  if (P.scansione == C.scansione && P.fase == FasePc::FINITO) {
    C.stato = Stato::FINITO;
    C.avviso = Avviso::NESSUNO;
    bipAvvia(BIP_FINE);
  } else if (P.scansione == C.scansione && P.fase == FasePc::ERRORE) {
    C.stato = Stato::FINITO;
    C.avviso = Avviso::PC_ERRORE;
    copiaPulito(P.messaggio[0] ? P.messaggio : "senza dettagli", C.msgPc, sizeof(C.msgPc));
    bipAvvia(BIP_ALTEZZA);
  } else {
    C.avviso = pcAttivo() ? Avviso::NESSUNO : Avviso::PC_MUTO;
  }
}

// Avanza la macchina a stati. Chiamata ogni 5 ms dal task del ciclo.
void cicloTick() {
  bool inMoto = motoreInMoto();
  if (C.eraInMoto && !inMoto) {
    C.eraInMoto = false;
    C.tFermo = millis();
  }
  if (!inMoto && !C.assestato && trascorsi(C.tFermo) >= imp.assestMs) {
    C.assestato = true;
  }
  if (!inMoto && imp.spegniBobine && C.bobineAccese && trascorsi(C.tFermo) >= TENUTA_PRIMA_DI_SPEGNERE_MS) {
    motoreBobine(false);
  }
  if (C.blocco && trascorsi(C.tBlocco) >= C.msBlocco) {
    C.blocco = false;
  }
  if (C.erroreTasto && trascorsi(C.tErrore) >= ERRORE_TASTO_MS) {
    C.erroreTasto = false;
  }
  // Telefono perso a ciclo in corso: si finisce il passo o il salvataggio, poi pausa.
  if (imp.modo == Modo::BLUETOOTH && !T.collegato && !C.pausaRichiesta
      && (C.stato == Stato::MOVIMENTO || C.stato == Stato::SALVATAGGIO)) {
    C.pausaRichiesta = true;
    C.avviso = Avviso::TELEFONO;
  }

  switch (C.stato) {
    case Stato::MOVIMENTO:
      if (!inMoto) {
        C.stato = C.pausaRichiesta ? Stato::PAUSA : Stato::ASSESTAMENTO;
        C.pausaRichiesta = false;
      }
      break;
    case Stato::ASSESTAMENTO:
      if (C.assestato && !C.blocco) {
        iniziaFoto();
      }
      break;
    case Stato::SCATTO:
      if (T.fatto == C.ordineBt) {
        if (T.esito) {
          C.stato = Stato::SALVATAGGIO;
          C.tScatto = millis();
          bloccaPiatto(imp.salvaMs);  // vale anche se arriva uno Stop
        } else {
          bloccaPiatto(imp.salvaMs);  // il tasto potrebbe essere partito prima del distacco
          fotoFallita(T.collegato ? Avviso::TASTO : Avviso::TELEFONO);
        }
      } else if (trascorsi(C.tScatto) >= BT_RISPOSTA_MAX_MS) {
        bloccaPiatto(imp.salvaMs);  // il tasto potrebbe essere partito
        fotoFallita(Avviso::TASTO);
      }
      break;
    case Stato::SALVATAGGIO:
      if (trascorsi(C.tScatto) >= imp.salvaMs) {
        fotoConclusa();
      }
      break;
    case Stato::ATTESA_SCATTO:
      if (trascorsi(C.tScatto) >= imp.attesaPcMs) {
        bloccaPiatto(PC_BLOCCO_MS);
        fotoFallita(Avviso::PC_MUTO);
      }
      break;
    case Stato::SOSTA:
      if (trascorsi(C.tSosta) >= imp.sostaMs) {
        vaiAvanti();
      }
      break;
    case Stato::RITORNO:
      if (!inMoto) {
        bool ultima = C.foto >= fotoTotali();
        C.stato = !ultima ? Stato::CAMBIO_ALTEZZA : imp.modo == Modo::PC ? Stato::LAVORO_PC : Stato::FINITO;
        bipAvvia(ultima ? BIP_FINE : BIP_ALTEZZA);
      }
      break;
    case Stato::LAVORO_PC:
      seguiPc();
      break;
    default:
      break;
  }
}

// Pulsante fisico: Avvia / Pausa / Riprendi / Continua secondo lo stato.
void pulsanteTick() {
  static bool stabile = true;        // vero = premuto; parte "premuto" cosi' un
  static bool ultimaLettura = true;  // pulsante tenuto giu' all'accensione non avvia nulla
  static uint32_t tCambio = 0;
  bool premuto = digitalRead(PIN_PULSANTE) == LOW;
  if (premuto != ultimaLettura) {
    ultimaLettura = premuto;
    tCambio = millis();
    return;
  }
  if (premuto == stabile || trascorsi(tCambio) < ANTIRIMBALZO_MS) {
    return;
  }
  stabile = premuto;
  if (!premuto) {
    return;
  }
  Esito e;
  switch (C.stato) {
    case Stato::ATTESA:
    case Stato::FINITO:         e = cmdAvvia(); break;
    case Stato::PAUSA:          e = cmdRiprendi(); break;
    case Stato::CAMBIO_ALTEZZA: e = cmdContinua(); break;
    default:                    e = C.pausaRichiesta ? cmdRiprendi() : cmdPausa(); break;
  }
  C.erroreTasto = e.codice != 200;
  if (C.erroreTasto) {  // chi preme il pulsante non ha la pagina davanti: display e tre bip
    strlcpy(C.testoErrore, e.messaggio, sizeof(C.testoErrore));
    C.tErrore = millis();
    bipAvvia(BIP_ERRORE);
  }
}

void taskCiclo(void *) {
  for (;;) {
    prendi();
    pulsanteTick();
    cicloTick();
    bipTick();
    lascia();
    vTaskDelay(pdMS_TO_TICKS(TICK_CICLO_MS));
  }
}

// Durata prevista di una foto a piatto fermo, senza assestamento.
uint32_t msFoto() {
  switch (imp.modo) {
    case Modo::BLUETOOTH: return imp.salvaMs + TASTO_PREMUTO_MS;
    case Modo::PC:        return C.msPc;
    default:              return imp.sostaMs;
  }
}

// Tempo che manca alla fine, senza contare i cambi di altezza.
uint32_t msRimanenti(bool inMoto, int32_t pos) {
  if (!cicloInCorso() || C.stato == Stato::LAVORO_PC) {
    return 0;
  }
  uint32_t foto = imp.assestMs + msFoto();
  uint32_t dopo = fotoTotali() - C.foto;       // foto dopo quella corrente
  uint32_t ms = dopo * (foto + C.msPasso);     // ogni foto successiva: un passo, assestamento, sosta
  uint32_t inCorso = 0;                        // resto del movimento in corso
  if (inMoto) {
    int32_t arrivo = posizioneIndice(C.stato == Stato::RITORNO ? C.foto : C.foto - 1);
    double quota = fabs((double)(arrivo - pos)) * imp.fotoGiro / C.passiGiro;
    inCorso = (uint32_t)(C.msPasso * (quota > 1.0 ? 1.0 : quota));
  }
  uint32_t t;
  switch (C.stato) {
    case Stato::RITORNO:
    case Stato::CAMBIO_ALTEZZA:
      return ms + inCorso;
    case Stato::SOSTA:
    case Stato::SCATTO:
    case Stato::SALVATAGGIO:
    case Stato::ATTESA_SCATTO:
      t = trascorsi(C.stato == Stato::SOSTA ? C.tSosta : C.tScatto);
      return ms + C.msPasso + (t < msFoto() ? msFoto() - t : 0);
    case Stato::ASSESTAMENTO:
      t = trascorsi(C.tFermo);
      return ms + C.msPasso + msFoto() + (t < imp.assestMs ? imp.assestMs - t : 0);
    default:  // MOVIMENTO, PAUSA
      return ms + C.msPasso + (C.fotoFatta ? 0 : foto) + inCorso;
  }
}

Istantanea fotografaStato() {
  Istantanea s;
  bool inMoto;
  int32_t pos;
  prendi();
  leggiMotore(inMoto, pos);
  s.stato = C.stato;
  s.foto = C.foto;
  s.fotoTotali = fotoTotali();
  s.fotoGiro = C.foto ? (uint16_t)((C.foto - 1) % imp.fotoGiro) + 1 : 0;
  s.orbita = C.foto ? (uint8_t)((C.foto - 1) / imp.fotoGiro) + 1 : 0;
  s.orbite = imp.orbite;
  s.pausaRichiesta = C.pausaRichiesta;
  // eraInMoto copre i pochi ms tra l'ultimo passo e il controllo del task
  s.inMoto = inMoto || C.eraInMoto;
  s.fermo = !s.inMoto && C.assestato;
  s.angolo = fmod((double)(pos - C.origine) * 360.0 / C.passiGiro, 360.0);
  if (s.angolo < 0) {
    s.angolo += 360.0;
  }
  double soglia = 0.5001 * 360.0 / C.passiGiro;
  if (s.angolo <= soglia || 360.0 - s.angolo <= soglia) {
    s.angolo = 0;  // giro chiuso: a meno di mezzo mezzo-passo e' zero
  }
  s.msRimanenti = msRimanenti(inMoto, pos);
  s.msSosta = 0;
  if (C.stato == Stato::SOSTA || C.stato == Stato::SALVATAGGIO) {
    bool sosta = C.stato == Stato::SOSTA;
    uint32_t t = trascorsi(sosta ? C.tSosta : C.tScatto);
    uint32_t durata = sosta ? imp.sostaMs : imp.salvaMs;
    s.msSosta = t < durata ? durata - t : 0;
  }
  s.msDurata = (uint32_t)s.fotoTotali * (imp.assestMs + msFoto() + C.msPasso);
  s.modo = imp.modo;
  s.avviso = C.avviso;
  s.fotoFatta = C.fotoFatta;
  s.btCollegato = T.collegato;
  s.scattoId = C.scattoId;
  s.idConfermato = C.idConfermato;
  s.oledMinuti = imp.oledMinuti;
  memcpy(s.msgPc, C.msgPc, sizeof(s.msgPc));
  s.scansione = C.scansione;
  s.annullata = C.annullata;
  memcpy(s.oggetto, imp.oggetto, sizeof(s.oggetto));
  s.creaModello = imp.creaModello;
  s.pcAttivo = pcAttivo();
  s.pc = P;
  s.manca = pcPronto(true).messaggio;
  s.erroreTasto = C.erroreTasto;
  memcpy(s.testoErrore, C.testoErrore, sizeof(s.testoErrore));
  lascia();
  return s;
}

// ============================================================================
//  IMPOSTAZIONI (NVS)
// ============================================================================
bool compreso(uint32_t v, uint32_t minimo, uint32_t massimo) {
  return v >= minimo && v <= massimo;
}

void caricaImpostazioni() {
  Preferences p;
  bool ok = p.begin("scanner3d", true);  // alla prima accensione lo spazio non esiste
  uint32_t v;
  v = ok ? p.getUShort("foto", FOTO_DEF) : FOTO_DEF;
  imp.fotoGiro = (uint16_t)(compreso(v, FOTO_MIN, FOTO_MAX) ? v : FOTO_DEF);
  v = ok ? p.getUInt("sosta", SOSTA_DEF_MS) : SOSTA_DEF_MS;
  imp.sostaMs = compreso(v, SOSTA_MIN_MS, SOSTA_MAX_MS) ? v : SOSTA_DEF_MS;
  v = ok ? p.getUInt("assest", ASSEST_DEF_MS) : ASSEST_DEF_MS;
  imp.assestMs = compreso(v, ASSEST_MIN_MS, ASSEST_MAX_MS) ? v : ASSEST_DEF_MS;
  v = ok ? p.getUShort("vel", VEL_DEF) : VEL_DEF;
  imp.velocita = (uint16_t)(compreso(v, VEL_MIN, VEL_MAX) ? v : VEL_DEF);
  v = ok ? p.getUChar("orbite", ORBITE_DEF) : ORBITE_DEF;
  imp.orbite = (uint8_t)(compreso(v, ORBITE_MIN, ORBITE_MAX) ? v : ORBITE_DEF);
  v = ok ? p.getUShort("rid", RID_DEF) : RID_DEF;
  imp.riduzioneMilli = (uint16_t)(compreso(v, RID_MIN, RID_MAX) ? v : RID_DEF);
  imp.antiorario = ok ? p.getBool("antior", false) : false;
  imp.bip = ok ? p.getBool("bip", true) : true;
  imp.spegniBobine = ok ? p.getBool("spegni", false) : false;
  v = ok ? p.getUChar("modo", 0) : 0;
  imp.modo = v == 1 ? Modo::BLUETOOTH : v == 2 ? Modo::PC : Modo::MANUALE;
  imp.tastoSu = ok ? p.getBool("tastosu", true) : true;
  v = ok ? p.getUInt("salva", SALVA_DEF_MS) : SALVA_DEF_MS;
  imp.salvaMs = compreso(v, SALVA_MIN_MS, SALVA_MAX_MS) ? v : SALVA_DEF_MS;
  v = ok ? p.getUInt("attesapc", PC_DEF_MS) : PC_DEF_MS;
  imp.attesaPcMs = compreso(v, PC_MIN_MS, PC_MAX_MS) ? v : PC_DEF_MS;
  v = ok ? p.getUChar("oledmin", OLED_MINUTI_DEF) : OLED_MINUTI_DEF;
  imp.oledMinuti = (uint8_t)(compreso(v, 0, OLED_MINUTI_MAX) ? v : OLED_MINUTI_DEF);
  String nome = ok && p.isKey("oggetto") ? p.getString("oggetto", OGGETTO_DEF) : String(OGGETTO_DEF);
  strlcpy(imp.oggetto, nomeValido(nome) ? nome.c_str() : OGGETTO_DEF, sizeof(imp.oggetto));
  imp.creaModello = ok ? p.getBool("modello", true) : true;
  v = ok ? p.getUInt("triangoli", TRIANGOLI_DEF) : TRIANGOLI_DEF;
  imp.triangoli = compreso(v, TRIANGOLI_MIN, TRIANGOLI_MAX) ? v : TRIANGOLI_DEF;
  imp.maschereAi = ok ? p.getBool("maschere", false) : false;
  p.end();
}

bool salvaImpostazioni(const Impostazioni &s) {
  Preferences p;
  if (!p.begin("scanner3d", false)) {
    return false;
  }
  bool ok = p.putUShort("foto", s.fotoGiro) > 0;
  ok = p.putUInt("sosta", s.sostaMs) > 0 && ok;
  ok = p.putUInt("assest", s.assestMs) > 0 && ok;
  ok = p.putUShort("vel", s.velocita) > 0 && ok;
  ok = p.putUChar("orbite", s.orbite) > 0 && ok;
  ok = p.putUShort("rid", s.riduzioneMilli) > 0 && ok;
  ok = p.putBool("antior", s.antiorario) > 0 && ok;
  ok = p.putBool("bip", s.bip) > 0 && ok;
  ok = p.putBool("spegni", s.spegniBobine) > 0 && ok;
  ok = p.putUChar("modo", (uint8_t)s.modo) > 0 && ok;
  ok = p.putBool("tastosu", s.tastoSu) > 0 && ok;
  ok = p.putUInt("salva", s.salvaMs) > 0 && ok;
  ok = p.putUInt("attesapc", s.attesaPcMs) > 0 && ok;
  ok = p.putUChar("oledmin", s.oledMinuti) > 0 && ok;
  ok = p.putString("oggetto", s.oggetto) > 0 && ok;
  ok = p.putBool("modello", s.creaModello) > 0 && ok;
  ok = p.putUInt("triangoli", s.triangoli) > 0 && ok;
  ok = p.putBool("maschere", s.maschereAi) > 0 && ok;
  p.end();
  return ok;
}

// ============================================================================
//  API HTTP (tutte chiamate da loop)
// ============================================================================
void rispondi(int codice, const String &json) {
  server.sendHeader("Cache-Control", "no-store");
  server.send(codice, "application/json; charset=utf-8", json);
}

void rispondiErrore(int codice, const String &messaggio) {
  rispondi(codice, "{\"errore\":\"" + jsonTesto(messaggio) + "\"}");
}

// Vero se il metodo e' quello giusto, altrimenti risponde 405.
bool metodo(HTTPMethod atteso) {
  if (server.method() == atteso) {
    return true;
  }
  server.sendHeader("Allow", atteso == HTTP_POST ? "POST" : "GET");
  rispondiErrore(405, atteso == HTTP_POST ? "usa il metodo POST" : "usa il metodo GET");
  return false;
}

String indirizzoIp() {
  if (WiFi.status() == WL_CONNECTED) {
    return WiFi.localIP().toString();
  }
  return apAttivo ? WiFi.softAPIP().toString() : String("0.0.0.0");
}

String testoAvviso(const Istantanea &s) {
  switch (s.avviso) {
    case Avviso::NESSUNO:   return "";
    case Avviso::TELEFONO:  return "Telefono scollegato";
    case Avviso::TASTO:     return "Scatto Bluetooth non riuscito";
    case Avviso::PC_MUTO:   return "PC non risponde";
    case Avviso::PC_ERRORE: return String("Errore dal PC: ") + s.msgPc;
  }
  return "";
}

String jsonPc(const Istantanea &s) {
  char percento[8] = "null";
  if (s.pc.percento != PERCENTO_IGNOTO) {
    snprintf(percento, sizeof(percento), "%u", (unsigned)s.pc.percento);
  }
  char b[200];
  snprintf(b, sizeof(b),
           "{\"attivo\":%s,\"pronto\":%s,\"telefono\":\"%s\",\"realityscan\":%s,\"fase\":\"%s\",\"percento\":%s,\"scansione\":%lu,",
           s.pcAttivo ? "true" : "false", s.manca[0] ? "false" : "true", NOMI_TELEFONO_PC[(uint8_t)s.pc.telefono],
           s.pc.realityscan ? "true" : "false", NOMI_FASE_PC[(uint8_t)s.pc.fase], percento, (unsigned long)s.pc.scansione);
  return String(b) + "\"manca\":\"" + jsonTesto(s.manca) + "\",\"versione\":\"" + jsonTesto(s.pc.versione)
         + "\",\"messaggio\":\"" + jsonTesto(s.pc.messaggio) + "\"}";
}

String jsonStato() {
  Istantanea s = fotografaStato();
  char b[1000];
  snprintf(b, sizeof(b),
           "{\"stato\":\"%s\",\"foto\":%u,\"foto_totali\":%u,\"foto_giro\":%u,\"foto_per_giro\":%u,"
           "\"orbita\":%u,\"orbite\":%u,\"in_movimento\":%s,\"fermo\":%s,\"pausa_richiesta\":%s,"
           "\"angolo\":%.2f,\"secondi_rimanenti\":%lu,\"sosta_rimanente\":%.1f,\"durata_stimata\":%lu,"
           "\"versione\":\"%s\",\"ip\":\"%s\",\"modo\":\"%s\",\"foto_fatta\":%s,\"scatto_id\":%lu,"
           "\"scatto_confermato\":%lu,\"bluetooth_collegato\":%s,\"pc_collegato\":%s,"
           "\"scansione\":%lu,\"avvio_id\":%lu,\"annullata\":%lu,\"crea_modello\":%s,"
           "\"memoria_libera\":%lu,\"memoria_minima\":%lu,\"avviso\":\"",
           nomeStato(s.stato), (unsigned)s.foto, (unsigned)s.fotoTotali, (unsigned)s.fotoGiro,
           (unsigned)(s.fotoTotali / s.orbite), (unsigned)s.orbita, (unsigned)s.orbite, s.inMoto ? "true" : "false",
           s.fermo ? "true" : "false", s.pausaRichiesta ? "true" : "false", s.angolo,
           (unsigned long)((s.msRimanenti + 999) / 1000), s.msSosta / 1000.0,
           (unsigned long)((s.msDurata + 999) / 1000), VERSIONE_FW, indirizzoIp().c_str(), nomeModo(s.modo),
           s.fotoFatta ? "true" : "false", (unsigned long)s.scattoId, (unsigned long)s.idConfermato,
           s.btCollegato ? "true" : "false", s.pcAttivo ? "true" : "false",
           (unsigned long)s.scansione, (unsigned long)avvioId, (unsigned long)s.annullata, s.creaModello ? "true" : "false",
           (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap());
  String j = String(b) + jsonTesto(testoAvviso(s)) + "\",\"oggetto\":\"" + jsonTesto(s.oggetto) + "\",\"pc\":";
  return j + jsonPc(s) + "}";
}

void rispondiEsito(const Esito &e) {
  if (e.codice == 200) {
    rispondi(200, jsonStato());
  } else {
    rispondiErrore(e.codice, e.messaggio);
  }
}

void apiComando(Esito (*comando)()) {
  if (!metodo(HTTP_POST)) {
    return;
  }
  prendi();
  Esito e = comando();
  if (e.codice == 200) {
    C.erroreTasto = false;  // il problema segnalato dal pulsante e' superato
  }
  lascia();
  rispondiEsito(e);
}

void apiPasso() {
  if (!metodo(HTTP_POST)) {
    return;
  }
  String d = server.arg("dir");
  if (d != "1" && d != "-1") {
    rispondiErrore(400, "parametro dir mancante o sbagliato: usa 1 oppure -1");
    return;
  }
  prendi();
  Esito e = cmdPasso(d == "1" ? 1 : -1);
  lascia();
  rispondiEsito(e);
}

// Legge un numero di identificazione (solo cifre). Risponde 400 se manca o e' sbagliato.
bool leggiId(const char *nome, uint32_t &id) {
  String t = server.arg(nome);
  bool valido = t.length() > 0 && t.length() <= 10;
  for (size_t i = 0; valido && i < t.length(); i++) {
    valido = t[i] >= '0' && t[i] <= '9';
  }
  unsigned long long v = valido ? strtoull(t.c_str(), nullptr, 10) : 0;
  if (!valido || v > UINT32_MAX) {
    rispondiErrore(400, String("parametro ") + nome + " mancante o sbagliato");
    return false;
  }
  id = (uint32_t)v;
  return true;
}

void apiScattoFatto() {
  uint32_t id;
  if (!metodo(HTTP_POST) || !leggiId("id", id)) {
    return;
  }
  prendi();
  Esito e = cmdScattoFatto(id);
  lascia();
  rispondiEsito(e);
}

void apiScattoErrore() {
  uint32_t id;
  if (!metodo(HTTP_POST) || !leggiId("id", id)) {
    return;
  }
  char testo[101];
  copiaPulito(server.arg("msg"), testo, sizeof(testo));
  prendi();
  Esito e = cmdScattoErrore(id, testo[0] ? testo : "senza dettagli");
  lascia();
  rispondiEsito(e);
}

// Posizione di un testo in un elenco di nomi, -1 = non c'e'.
int cercaNome(const String &testo, const char *const nomi[], int quanti) {
  for (int i = 0; i < quanti; i++) {
    if (testo == nomi[i]) {
      return i;
    }
  }
  return -1;
}

// Il programma sul PC comunica come sta. L'intestazione obbligatoria impedisce a una
// pagina web qualsiasi, aperta nel browser, di fingersi il PC.
void apiPcStato() {
  if (!metodo(HTTP_POST)) {
    return;
  }
  if (server.header("X-Scanner-Client") != "pc") {
    rispondiErrore(403, "riservato al programma sul PC");
    return;
  }
  DatiPc n;
  memset(&n, 0, sizeof(n));
  int telefono = cercaNome(server.arg("telefono"), NOMI_TELEFONO_PC, 4);
  int fase = cercaNome(server.arg("fase"), NOMI_FASE_PC, 6);
  String rs = server.arg("realityscan");
  if (telefono < 0 || fase < 0 || (rs != "0" && rs != "1")) {
    rispondiErrore(400, "telefono, fase o realityscan mancante o sbagliato");
    return;
  }
  if (!leggiId("scansione", n.scansione)) {
    return;
  }
  uint32_t percento = PERCENTO_IGNOTO;
  if (server.arg("percento").length()) {
    if (!leggiId("percento", percento)) {
      return;
    }
    if (percento > 100) {
      rispondiErrore(400, "percento: da 0 a 100, vuoto se non si sa");
      return;
    }
  }
  n.telefono = (TelefonoPc)telefono;
  n.fase = (FasePc)fase;
  n.realityscan = rs == "1";
  n.percento = (uint8_t)percento;
  copiaPulito(server.arg("versione"), n.versione, sizeof(n.versione));
  copiaPulito(server.arg("messaggio"), n.messaggio, sizeof(n.messaggio));
  n.visto = true;
  n.tVisto = millis();
  prendi();
  P = n;
  lascia();
  rispondi(200, "{\"ok\":true}");
}

void apiProvaScatto() {
  if (!metodo(HTTP_POST)) {
    return;
  }
  prendi();
  Esito e = cmdProvaScatto();
  uint32_t ordine = T.ordine;
  lascia();
  if (e.codice != 200) {
    rispondiErrore(e.codice, e.messaggio);
    return;
  }
  // Il tasto dura meno di 200 ms: si aspetta l'esito vero, con un limite.
  bool fatto = false, riuscito = false;
  uint32_t t0 = millis();
  while (!fatto && trascorsi(t0) < 1500) {
    delay(10);
    prendi();
    fatto = T.fatto == ordine;
    riuscito = fatto && T.esito;
    lascia();
  }
  if (riuscito) {
    rispondi(200, "{\"messaggio\":\"tasto inviato: controlla che il telefono abbia scattato\"}");
  } else {
    prendi();
    if (T.ordine == ordine) {
      T.ordine = 0;
    }
    lascia();
    rispondiErrore(503, "tasto non inviato: controlla il collegamento Bluetooth");
  }
}

void apiBluetoothDimentica() {
  if (!metodo(HTTP_POST)) {
    return;
  }
  if (server.arg("conferma") != "si") {
    rispondiErrore(400, "serve conferma=si");
    return;
  }
  prendi();
  bool occupato = cicloInCorso() || motoreInMoto();
  bool acceso = T.acceso;
  if (!occupato && acceso) {
    T.dimentica = true;
  }
  lascia();
  if (occupato) {
    rispondiErrore(409, "telefono non modificabile a ciclo in corso");
  } else if (!acceso) {
    rispondiErrore(409, "scegli prima il modo automatico Bluetooth");
  } else {
    rispondi(200, "{\"messaggio\":\"telefono dimenticato\"}");
  }
}

String jsonImpostazioni() {
  prendi();
  Impostazioni s = imp;
  lascia();
  char b[640];
  snprintf(b, sizeof(b),
           "{\"foto_per_giro\":%u,\"sosta\":%.6g,\"assestamento\":%.6g,\"velocita\":%u,\"verso\":\"%s\","
           "\"orbite\":%u,\"bip\":%s,\"riduzione\":%.5g,\"spegni_bobine\":%s,"
           "\"modo\":\"%s\",\"tasto\":\"%s\",\"salvataggio\":%.6g,\"attesa_pc\":%.6g,\"oled_minuti\":%u,"
           "\"oggetto\":\"%s\",\"crea_modello\":%s,\"triangoli\":%lu,\"maschere_ai\":%s}",
           (unsigned)s.fotoGiro, s.sostaMs / 1000.0, s.assestMs / 1000.0, (unsigned)s.velocita,
           s.antiorario ? "antiorario" : "orario", (unsigned)s.orbite, s.bip ? "true" : "false",
           s.riduzioneMilli / 1000.0, s.spegniBobine ? "true" : "false", nomeModo(s.modo),
           s.tastoSu ? "volume_su" : "volume_giu", s.salvaMs / 1000.0, s.attesaPcMs / 1000.0, (unsigned)s.oledMinuti,
           s.oggetto, s.creaModello ? "true" : "false", (unsigned long)s.triangoli, s.maschereAi ? "true" : "false");
  return String(b);
}

// Legge un parametro numerico, se presente. "scala" = 1000 per valori tenuti in millesimi.
// In caso di errore scrive il messaggio; "valore" cambia solo se tutto e' giusto.
void leggiNumero(const char *nome, uint32_t scala, uint32_t minimo, uint32_t massimo, uint32_t &valore, int &trovati, String &errore) {
  if (!server.hasArg(nome) || errore.length()) {
    return;
  }
  trovati++;
  String t = server.arg(nome);
  t.trim();
  t.replace(',', '.');
  char *fine = nullptr;
  double v = strtod(t.c_str(), &fine);
  bool valido = t.length() > 0 && *fine == '\0' && isfinite(v) && (scala != 1 || v == floor(v));
  double scalato = valido ? round(v * scala) : 0;
  if (!valido || scalato < minimo || scalato > massimo) {
    char b[120];
    snprintf(b, sizeof(b), "%s: serve un numero %sda %g a %g", nome, scala == 1 ? "intero " : "", (double)minimo / scala, (double)massimo / scala);
    errore = b;
    return;
  }
  valore = (uint32_t)scalato;
}

void leggiSiNo(const char *nome, bool &valore, int &trovati, String &errore) {
  if (!server.hasArg(nome) || errore.length()) {
    return;
  }
  trovati++;
  String t = server.arg(nome);
  t.toLowerCase();
  if (t == "1" || t == "true" || t == "si" || t == "sì") {
    valore = true;
  } else if (t == "0" || t == "false" || t == "no") {
    valore = false;
  } else {
    errore = String(nome) + ": usa 1 oppure 0";
  }
}

void apiImpostazioni() {
  if (server.method() == HTTP_GET) {
    rispondi(200, jsonImpostazioni());
    return;
  }
  if (!metodo(HTTP_POST)) {
    return;
  }
  prendi();
  Impostazioni n = imp;
  lascia();

  int trovati = 0;
  String errore;
  uint32_t foto = n.fotoGiro, vel = n.velocita, orbite = n.orbite, rid = n.riduzioneMilli, oledMin = n.oledMinuti;
  leggiNumero("foto_per_giro", 1, FOTO_MIN, FOTO_MAX, foto, trovati, errore);
  leggiNumero("sosta", 1000, SOSTA_MIN_MS, SOSTA_MAX_MS, n.sostaMs, trovati, errore);
  leggiNumero("assestamento", 1000, ASSEST_MIN_MS, ASSEST_MAX_MS, n.assestMs, trovati, errore);
  leggiNumero("velocita", 1, VEL_MIN, VEL_MAX, vel, trovati, errore);
  leggiNumero("orbite", 1, ORBITE_MIN, ORBITE_MAX, orbite, trovati, errore);
  leggiNumero("riduzione", 1000, RID_MIN, RID_MAX, rid, trovati, errore);
  leggiNumero("salvataggio", 1000, SALVA_MIN_MS, SALVA_MAX_MS, n.salvaMs, trovati, errore);
  leggiNumero("attesa_pc", 1000, PC_MIN_MS, PC_MAX_MS, n.attesaPcMs, trovati, errore);
  leggiNumero("oled_minuti", 1, 0, OLED_MINUTI_MAX, oledMin, trovati, errore);
  leggiNumero("triangoli", 1, TRIANGOLI_MIN, TRIANGOLI_MAX, n.triangoli, trovati, errore);
  leggiSiNo("crea_modello", n.creaModello, trovati, errore);
  leggiSiNo("maschere_ai", n.maschereAi, trovati, errore);
  leggiSiNo("bip", n.bip, trovati, errore);
  leggiSiNo("spegni_bobine", n.spegniBobine, trovati, errore);
  if (server.hasArg("oggetto") && !errore.length()) {
    trovati++;
    String v = server.arg("oggetto");
    v.trim();
    if (v.length() == 0) {
      v = OGGETTO_DEF;
    }
    if (nomeValido(v)) {
      strlcpy(n.oggetto, v.c_str(), sizeof(n.oggetto));
    } else {
      errore = "oggetto: al massimo 40 caratteri, solo lettere senza accenti, numeri, spazio, - e _";
    }
  }
  if (server.hasArg("verso") && !errore.length()) {
    trovati++;
    String v = server.arg("verso");
    if (v == "orario" || v == "antiorario") {
      n.antiorario = v == "antiorario";
    } else {
      errore = "verso: usa orario oppure antiorario";
    }
  }
  if (server.hasArg("modo") && !errore.length()) {
    trovati++;
    String v = server.arg("modo");
    if (v == "manuale") {
      n.modo = Modo::MANUALE;
    } else if (v == "auto_bluetooth") {
      n.modo = Modo::BLUETOOTH;
    } else if (v == "auto_pc") {
      n.modo = Modo::PC;
    } else {
      errore = "modo: usa manuale, auto_bluetooth oppure auto_pc";
    }
  }
  if (server.hasArg("tasto") && !errore.length()) {
    trovati++;
    String v = server.arg("tasto");
    if (v == "volume_su" || v == "volume_giu") {
      n.tastoSu = v == "volume_su";
    } else {
      errore = "tasto: usa volume_su oppure volume_giu";
    }
  }
  if (errore.length()) {
    rispondiErrore(400, errore);
    return;
  }
  if (!trovati) {
    rispondiErrore(400, "nessuna impostazione riconosciuta");
    return;
  }
  n.fotoGiro = (uint16_t)foto;
  n.velocita = (uint16_t)vel;
  n.orbite = (uint8_t)orbite;
  n.riduzioneMilli = (uint16_t)rid;
  n.oledMinuti = (uint8_t)oledMin;

  // Controllo e modifica nella stessa presa del lucchetto: il pulsante fisico
  // non puo' avviare un ciclo in mezzo.
  prendi();
  bool occupato = cicloInCorso() || motoreInMoto();
  if (!occupato) {
    imp = n;
    ricalcola();
    C.avviso = Avviso::NESSUNO;
    if (!imp.bip) {
      bipFerma();
    }
    if (C.stato == Stato::FINITO) {
      C.stato = Stato::ATTESA;
      C.foto = 0;
    }
  }
  lascia();
  if (occupato) {
    rispondiErrore(409, "impostazioni non modificabili a ciclo in corso o a piatto in movimento");
    return;
  }
  if (!salvaImpostazioni(n)) {
    rispondiErrore(500, "impostazioni attive ma non salvate in memoria");
    return;
  }
  rispondi(200, jsonImpostazioni());
}

// ============================================================================
//  WIFI
// ============================================================================
void avviaMdns() {
  if (!mdnsAttivo && MDNS.begin(NOME_HOST)) {
    MDNS.addService("http", "tcp", 80);
    mdnsAttivo = true;
  }
}

void apriAP() {
  if (apAttivo) {
    return;
  }
  WiFi.mode(WIFI_AP_STA);
  apAttivo = WiFi.softAP(AP_SSID, AP_PASSWORD, 1, 0, 4, false, WIFI_AUTH_WPA2_PSK);
  if (apAttivo) {
    dns.start();  // ogni nome porta alla pagina dello scanner
    avviaMdns();
    Serial.printf("Access point \"%s\" aperto: http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  } else {
    Serial.println("Access point non aperto, riprovo");
  }
}

void chiudiAP() {
  dns.stop();
  WiFi.softAPdisconnect(true);
  apAttivo = false;
  Serial.println("Access point chiuso");
}

void iniziaCollegamento() {
  Serial.printf("WiFi: collegamento a \"%s\"\n", reteSsid.c_str());
  WiFi.begin(reteSsid.c_str(), retePassword.length() ? retePassword.c_str() : nullptr);
  faseWifi = FaseWifi::TENTATIVO;
  tWifi = millis();
}

void wifiInizio() {
  Preferences p;
  if (p.begin("rete", true)) {
    reteSsid = p.getString("ssid", "");
    retePassword = p.getString("pass", "");
  }
  p.end();
  WiFi.persistent(false);  // le credenziali stanno solo nel nostro spazio NVS
  WiFi.setHostname(NOME_HOST);
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(false);  // la riconnessione la gestisce wifiTick()
  // Con WiFi e Bluetooth insieme il risparmio energetico del WiFi e' obbligatorio
  // (altrimenti il firmware va in errore); senza Bluetooth si spegne: pagina piu' pronta.
  WiFi.setSleep(imp.modo == Modo::BLUETOOTH);
  if (reteSsid.length()) {
    iniziaCollegamento();
  } else {
    apriAP();
    tWifi = millis();
  }
}

// Gira in loop(): il ciclo di scansione, nel suo task, non se ne accorge.
void wifiTick() {
  if ((collegaRichiesto || dimenticaRichiesto) && trascorsi(tRichiestaWifi) > 500) {
    bool collega = collegaRichiesto;
    collegaRichiesto = dimenticaRichiesto = false;
    WiFi.disconnect();
    if (collega) {
      iniziaCollegamento();
    } else {
      faseWifi = FaseWifi::NESSUNA_RETE;
      tWifi = millis();
      apriAP();
    }
    return;
  }

  bool collegato = WiFi.status() == WL_CONNECTED;
  switch (faseWifi) {
    case FaseWifi::NESSUNA_RETE:
      if (!apAttivo && trascorsi(tWifi) > 5000) {
        tWifi = millis();
        apriAP();
      }
      break;
    case FaseWifi::TENTATIVO:
      if (collegato) {
        faseWifi = FaseWifi::CONNESSO;
        tWifi = millis();
        avviaMdns();
        Serial.printf("WiFi collegato: http://%s  http://%s.local\n", WiFi.localIP().toString().c_str(), NOME_HOST);
      } else if (trascorsi(tWifi) > WIFI_TIMEOUT_MS) {
        WiFi.disconnect();
        faseWifi = FaseWifi::RIPOSO;
        tWifi = millis();
        apriAP();
      }
      break;
    case FaseWifi::CONNESSO:
      if (!collegato) {
        Serial.println("WiFi perso, mi ricollego");
        iniziaCollegamento();
      } else if (apAttivo && trascorsi(tWifi) > AP_CHIUDI_DOPO_MS && WiFi.softAPgetStationNum() == 0) {
        chiudiAP();
      }
      break;
    case FaseWifi::RIPOSO: {
      // Un tentativo disturba per qualche secondo chi usa l'access point: con un telefono collegato si riprova di rado.
      uint32_t attesa = (apAttivo && WiFi.softAPgetStationNum() > 0) ? WIFI_RIPROVA_AP_USATO_MS : WIFI_RIPROVA_MS;
      if (trascorsi(tWifi) > attesa && WiFi.scanComplete() != WIFI_SCAN_RUNNING) {
        apriAP();  // se prima non si era aperto
        iniziaCollegamento();
      }
      break;
    }
  }
}

// La memoria flash si scrive solo a ciclo fermo: durante la scrittura gli interrupt aspettano.
bool wifiBloccato() {
  prendi();
  bool b = cicloInCorso() || motoreInMoto();
  lascia();
  if (b) {
    rispondiErrore(409, "rete non modificabile a ciclo in corso");
  }
  return b;
}

void apiWifi() {
  if (server.method() == HTTP_GET) {
    String j = "{\"collegato\":";
    j += WiFi.status() == WL_CONNECTED ? "true" : "false";
    j += ",\"tentativo\":";
    j += (faseWifi == FaseWifi::TENTATIVO || collegaRichiesto) ? "true" : "false";
    j += ",\"access_point\":";
    j += apAttivo ? "true" : "false";
    j += ",\"ssid\":\"" + jsonTesto(reteSsid) + "\",\"ip\":\"" + indirizzoIp() + "\"}";
    rispondi(200, j);
    return;
  }
  if (!metodo(HTTP_POST) || wifiBloccato()) {
    return;
  }
  String s = server.arg("ssid");
  String p = server.arg("password");
  if (s.length() < 1 || s.length() > 32) {
    rispondiErrore(400, "nome della rete: da 1 a 32 caratteri");
    return;
  }
  if (p.length() != 0 && (p.length() < 8 || p.length() > 64)) {
    rispondiErrore(400, "password: da 8 a 64 caratteri, vuota se la rete è aperta");
    return;
  }
  Preferences nv;
  bool ok = nv.begin("rete", false);
  if (ok) {
    ok = nv.putString("ssid", s) > 0;
    if (p.length()) {
      ok = nv.putString("pass", p) > 0 && ok;
    } else if (nv.isKey("pass")) {
      ok = nv.remove("pass") && ok;
    }
  }
  nv.end();
  if (!ok) {
    rispondiErrore(500, "rete non salvata in memoria");
    return;
  }
  reteSsid = s;
  retePassword = p;
  dimenticaRichiesto = false;
  collegaRichiesto = true;
  tRichiestaWifi = millis();
  rispondi(202, "{\"messaggio\":\"collegamento in corso\"}");
}

void apiWifiDimentica() {
  if (!metodo(HTTP_POST) || wifiBloccato()) {
    return;
  }
  if (server.arg("conferma") != "si") {
    rispondiErrore(400, "serve conferma=si");
    return;
  }
  Preferences nv;
  bool ok = nv.begin("rete", false) && nv.clear();
  nv.end();
  if (!ok) {
    rispondiErrore(500, "rete non cancellata dalla memoria");
    return;
  }
  reteSsid = "";
  retePassword = "";
  collegaRichiesto = false;
  dimenticaRichiesto = true;
  tRichiestaWifi = millis();
  rispondi(200, "{\"messaggio\":\"rete dimenticata\"}");
}

void apiWifiCerca() {
  if (!metodo(HTTP_POST)) {
    return;
  }
  if (faseWifi == FaseWifi::TENTATIVO || collegaRichiesto) {
    rispondiErrore(409, "collegamento in corso: riprova tra qualche secondo");
    return;
  }
  if (WiFi.scanComplete() != WIFI_SCAN_RUNNING) {
    WiFi.scanDelete();
    if (WiFi.scanNetworks(true) == WIFI_SCAN_FAILED) {
      rispondiErrore(503, "ricerca non partita: riprova");
      return;
    }
  }
  rispondi(202, "{\"in_corso\":true}");
}

void apiWifiReti() {
  if (!metodo(HTTP_GET)) {
    return;
  }
  int n = WiFi.scanComplete();
  if (n == WIFI_SCAN_RUNNING) {
    rispondi(200, "{\"in_corso\":true,\"reti\":[]}");
    return;
  }
  if (n < 0) {
    rispondiErrore(503, "ricerca non riuscita: riprova");
    return;
  }
  String j = "{\"in_corso\":false,\"reti\":[";
  for (int i = 0; i < n && i < 40; i++) {
    if (i) {
      j += ',';
    }
    j += "{\"ssid\":\"" + jsonTesto(WiFi.SSID(i)) + "\",\"segnale\":" + String((int)WiFi.RSSI(i)) + ",\"protetta\":";
    j += WiFi.encryptionType(i) == WIFI_AUTH_OPEN ? "false}" : "true}";
  }
  j += "]}";
  rispondi(200, j);
}

// ============================================================================
//  ROTTE WEB
// ============================================================================
void paginaPrincipale() {
  if (!metodo(HTTP_GET)) {
    return;
  }
  server.sendHeader("Cache-Control", "no-cache");
  server.send_P(200, "text/html; charset=utf-8", PAGINA);
}

void nonTrovato() {
  if (server.uri().startsWith("/api/") || server.method() != HTTP_GET) {
    rispondiErrore(404, "indirizzo inesistente");
    return;
  }
  // Controllo "captive portal" dei telefoni: si apre la pagina dello scanner.
  server.sendHeader("Location", "http://" + server.client().localIP().toString() + "/");
  server.send(302, "text/plain", "");
}

void webInizio() {
  server.on("/", paginaPrincipale);
  server.on("/favicon.ico", []() { server.send(204, "image/x-icon", ""); });
  server.on("/api/stato", []() {
    if (metodo(HTTP_GET)) {
      rispondi(200, jsonStato());
    }
  });
  server.on("/api/impostazioni", apiImpostazioni);
  server.on("/api/avvia", []() { apiComando(cmdAvvia); });
  server.on("/api/pausa", []() { apiComando(cmdPausa); });
  server.on("/api/riprendi", []() { apiComando(cmdRiprendi); });
  server.on("/api/stop", []() { apiComando(cmdStop); });
  server.on("/api/continua", []() { apiComando(cmdContinua); });
  server.on("/api/passo", apiPasso);
  server.on("/api/scatto_fatto", apiScattoFatto);
  server.on("/api/scatto_errore", apiScattoErrore);
  server.on("/api/pc/stato", apiPcStato);
  server.on("/api/prova_scatto", apiProvaScatto);
  server.on("/api/bluetooth/dimentica", apiBluetoothDimentica);
  server.on("/api/wifi", apiWifi);
  server.on("/api/wifi/cerca", apiWifiCerca);
  server.on("/api/wifi/reti", apiWifiReti);
  server.on("/api/wifi/dimentica", apiWifiDimentica);
  server.onNotFound(nonTrovato);
  static const char *intestazioni[] = {"X-Scanner-Client"};
  server.collectHeaders(intestazioni, 1);
  server.begin();
}

// ============================================================================
//  TELECOMANDO BLUETOOTH (tutto dentro taskTelefono)
// ============================================================================
bool btAccendi() {
  Serial.printf("Bluetooth: accensione, memoria libera %lu\n", (unsigned long)ESP.getFreeHeap());
  WiFi.setSleep(true);  // obbligatorio con WiFi e Bluetooth insieme
  if (!NimBLEDevice::init(BT_NOME)) {
    return false;
  }
  // Associazione semplice (senza codice) con chiavi salvate in memoria. La chiave
  // di identita' serve a riconoscere un telefono Android che cambia indirizzo.
  NimBLEDevice::setSecurityAuth(true, false, true);
  NimBLEDevice::setSecurityIOCap(BLE_HS_IO_NO_INPUT_OUTPUT);
  NimBLEDevice::setSecurityInitKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);
  NimBLEDevice::setSecurityRespKey(BLE_SM_PAIR_KEY_DIST_ENC | BLE_SM_PAIR_KEY_DIST_ID);

  NimBLEServer *srv = NimBLEDevice::createServer();
  srv->advertiseOnDisconnect(true);
  btHid = new NimBLEHIDDevice(srv);
  btHid->setManufacturer("scanner_3d");
  btHid->setPnp(0x01, 0x02E5, 0x0001, 0x0110);  // 0x02E5 = Espressif nel registro Bluetooth SIG
  btHid->setHidInfo(0x00, 0x03);
  btHid->setReportMap(BT_MAPPA, sizeof(BT_MAPPA));
  btTasti = btHid->getInputReport(1);
  btHid->setBatteryLevel(100);
  srv->start();

  NimBLEAdvertising *annuncio = NimBLEDevice::getAdvertising();
  annuncio->setAppearance(0x03C0);  // HID generico: non tastiera, cosi' il telefono non nasconde la sua
  annuncio->addServiceUUID(btHid->getHidService()->getUUID());
  annuncio->setName(BT_NOME);
  bool ok = annuncio->start();
  Serial.printf("Bluetooth: %s, memoria libera %lu\n", ok ? "acceso" : "annuncio non partito", (unsigned long)ESP.getFreeHeap());
  return ok;
}

void btSpegni() {
  NimBLEDevice::deinit(true);
  delete btHid;
  btHid = nullptr;
  btTasti = nullptr;
  WiFi.setSleep(false);
  Serial.println("Bluetooth spento");
}

// Handle del telefono pronto a ricevere tasti, oppure BLE_HS_CONN_HANDLE_NONE.
uint16_t btTelefono() {
  static uint16_t corrente = BLE_HS_CONN_HANDLE_NONE;
  static bool cifrato = false, sicurezzaChiesta = false, pronto = false;
  static uint32_t tFase = 0;
  std::vector<uint16_t> lista = NimBLEDevice::getServer()->getPeerDevices();
  uint16_t h = lista.empty() ? BLE_HS_CONN_HANDLE_NONE : lista[0];
  if (h != corrente) {
    corrente = h;
    cifrato = sicurezzaChiesta = pronto = false;
    tFase = millis();
  }
  if (h == BLE_HS_CONN_HANDLE_NONE) {
    return h;
  }
  bool ora = NimBLEDevice::getServer()->getPeerInfoByHandle(h).isEncrypted();
  if (ora != cifrato) {
    cifrato = ora;
    pronto = false;
    tFase = millis();
  }
  if (!cifrato && !sicurezzaChiesta && trascorsi(tFase) > 1500) {
    sicurezzaChiesta = true;  // il telefono non ha cifrato da solo: glielo si chiede una volta
    NimBLEDevice::startSecurity(h);
  }
  if (cifrato && !pronto && trascorsi(tFase) > BT_PRONTO_DOPO_MS) {
    pronto = true;
  }
  return pronto ? h : BLE_HS_CONN_HANDLE_NONE;
}

// Pressione e rilascio. Il rilascio si ritenta: un tasto rimasto giu' farebbe una raffica.
bool btPremi(uint16_t telefono, bool volumeSu) {
  uint16_t tasto = volumeSu ? TASTO_VOLUME_SU : TASTO_VOLUME_GIU;
  uint8_t giu[2] = {(uint8_t)(tasto & 0xFF), (uint8_t)(tasto >> 8)};
  const uint8_t su[2] = {0, 0};
  if (!btTasti->notify(giu, sizeof(giu), telefono)) {
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(TASTO_PREMUTO_MS));
  for (int i = 0; i < 5 && !btTasti->notify(su, sizeof(su), telefono); i++) {
    vTaskDelay(pdMS_TO_TICKS(20));
  }
  return true;
}

void taskTelefono(void *) {
  bool acceso = false, guasto = false;
  for (;;) {
    prendi();
    bool voluto = imp.modo == Modo::BLUETOOTH;
    bool volumeSu = imp.tastoSu;
    bool dimentica = T.dimentica;
    T.dimentica = false;
    lascia();

    if (voluto && !acceso && !guasto) {
      acceso = btAccendi();
      guasto = !acceso;
    } else if (!voluto) {
      if (acceso) {
        btSpegni();
      }
      acceso = guasto = false;
    }
    if (acceso && dimentica) {
      for (uint16_t h : NimBLEDevice::getServer()->getPeerDevices()) {
        NimBLEDevice::getServer()->disconnect(h);
      }
      vTaskDelay(pdMS_TO_TICKS(300));
      NimBLEDevice::deleteAllBonds();
    }
    uint16_t telefono = acceso ? btTelefono() : BLE_HS_CONN_HANDLE_NONE;
    bool collegato = telefono != BLE_HS_CONN_HANDLE_NONE;

    prendi();
    T.acceso = acceso;
    T.guasto = guasto;
    T.collegato = collegato;
    uint32_t ordine = T.ordine != T.fatto ? T.ordine : 0;
    lascia();

    if (ordine) {
      bool ok = collegato && btPremi(telefono, volumeSu);
      prendi();
      T.fatto = ordine;
      T.esito = ok;
      lascia();
    }
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ============================================================================
//  DISPLAY OLED 0,96" (tutto dentro taskOled, priorita' bassa)
//  Righe 0-15: titolo (fascia gialla su alcuni esemplari). Da 17 in giu': contenuto.
//  Se manca o si stacca, il resto funziona lo stesso.
// ============================================================================
bool oledRisponde(uint8_t indirizzo) {
  Wire.beginTransmission(indirizzo);
  return Wire.endTransmission() == 0;
}

bool oledCerca() {
  if (oledRisponde(0x3C)) {
    oledIndirizzo = 0x3C;
  } else if (oledRisponde(0x3D)) {
    oledIndirizzo = 0x3D;
  } else {
    return false;
  }
  oled.setI2CAddress(oledIndirizzo * 2);
  oled.setBusClock(400000);
  oled.begin();
  return true;
}

// Scrive un testo centrato con il carattere piu' grande che ci sta.
void oledCentrato(const char *testo, int y) {
  oled.setFont(u8g2_font_helvB10_tr);
  if (oled.getStrWidth(testo) > 126) {
    oled.setFont(u8g2_font_helvB08_tr);
  }
  if (oled.getStrWidth(testo) > 126) {
    oled.setFont(u8g2_font_helvR08_tr);
  }
  oled.drawStr((128 - oled.getStrWidth(testo)) / 2, y, testo);
}

// Il carattere del display ha solo l'ASCII: le vocali accentate diventano a', e', ...
void oledSemplice(const char *da, char *a, size_t dimensione) {
  static const char LETTERE[] = "AAAAAA?CEEEEIIII?NOOOOO?OUUUU???aaaaaa?ceeeeiiii?nooooo?ouuuu???";
  size_t n = 0;
  while (*da && n + 2 < dimensione) {
    uint8_t c = (uint8_t)*da++;
    if (c < 0x80) {
      a[n++] = (char)c;
      continue;
    }
    uint8_t d = (uint8_t)*da;
    char lettera = c == 0xC3 && (d & 0xC0) == 0x80 ? LETTERE[d & 0x3F] : '?';
    while (((uint8_t)*da & 0xC0) == 0x80) {
      da++;
    }
    a[n++] = lettera;
    if (lettera != '?') {
      a[n++] = '\'';
    }
  }
  a[n] = '\0';
}

// Accorcia un testo ASCII finche' ci sta in una riga piccola, con i puntini in fondo.
void oledTaglia(char *testo, bool puntini) {
  oled.setFont(u8g2_font_helvR08_tr);
  size_t n = strlen(testo);
  while (n > 0 && (puntini || oled.getStrWidth(testo) > 126)) {
    puntini = false;
    n = n > 28 ? 28 : n - 1;
    while (n > 0 && testo[n - 1] == ' ') {
      n--;
    }
    memcpy(testo + n, "...", 4);
  }
}

// Divide un messaggio in tre righe piccole, a capo tra le parole.
void oledMessaggio(const char *messaggio, Schermata &v) {
  char testo[MESSAGGIO_PC_MAX + 1], prova[sizeof(v.riga1)];
  char *righe[3] = {v.riga1, v.riga2, v.riga3};
  oledSemplice(messaggio, testo, sizeof(testo));
  oled.setFont(u8g2_font_helvR08_tr);
  const char *p = testo;
  for (char *riga : righe) {
    while (*p == ' ') {
      p++;
    }
    size_t n = 0, parola = 0;  // caratteri che ci stanno, e fino all'ultima parola intera
    while (p[n] && n < sizeof(prova) - 1) {
      prova[n] = p[n];
      prova[n + 1] = '\0';
      if (oled.getStrWidth(prova) > 126) {
        break;
      }
      n++;
      if (p[n] == ' ' || p[n] == '\0') {
        parola = n;
      }
    }
    if (parola == 0) {
      parola = n;
    }
    memcpy(riga, p, parola);
    riga[parola] = '\0';
    p += parola;
  }
  while (*p == ' ') {
    p++;
  }
  if (*p) {
    oledTaglia(v.riga3, true);
  }
  v.testo = true;
}

void oledDisegna(const Schermata &v) {
  oled.clearBuffer();
  if (v.inverso) {
    oled.setDrawColor(1);
    oled.drawBox(0, 0, 128, 16);
    oled.setDrawColor(0);
  }
  oledCentrato(v.titolo, 12);
  oled.setDrawColor(1);
  if (v.grande[0]) {
    oled.setFont(u8g2_font_helvB18_tr);
    oled.drawStr((128 - oled.getStrWidth(v.grande)) / 2, 39, v.grande);
    oled.setFont(u8g2_font_helvR08_tr);
    oled.drawStr(0, 52, v.riga1);
    oled.drawStr(128 - oled.getStrWidth(v.destra), 52, v.destra);
    oled.drawFrame(0, 56, 128, 8);
    oled.drawBox(2, 58, 124 * v.barra / 100, 4);
  } else {
    if (v.testo) {
      oled.setFont(u8g2_font_helvR08_tr);
      oled.drawStr((128 - oled.getStrWidth(v.riga1)) / 2, 30, v.riga1);
    } else {
      oledCentrato(v.riga1, 30);
    }
    oled.setFont(u8g2_font_helvR08_tr);
    oled.drawStr((128 - oled.getStrWidth(v.riga2)) / 2, 46, v.riga2);
    oled.drawStr((128 - oled.getStrWidth(v.riga3)) / 2, 61, v.riga3);
  }
  oled.sendBuffer();
}

// Quello che manca per partire nel modo auto_pc, in una riga del display.
const char *oledManca(const Istantanea &s) {
  if (!s.pcAttivo) {
    return "Avvia il programma sul PC";
  }
  switch (s.pc.telefono) {
    case TelefonoPc::ASSENTE:         return "Collega il telefono al PC";
    case TelefonoPc::NON_AUTORIZZATO: return "Autorizza il telefono";
    case TelefonoPc::BLOCCATO:        return "Sblocca il telefono";
    case TelefonoPc::PRONTO:          break;
  }
  return "Il PC sta lavorando";
}

// Foto finite nel modo auto_pc: copia, elaborazione, esito.
void oledFinePc(const Istantanea &s, Schermata &v) {
  if (s.stato == Stato::FINITO) {
    v.inverso = true;
    if (s.avviso != Avviso::NESSUNO) {
      strlcpy(v.titolo, "ERRORE DAL PC", sizeof(v.titolo));
      oledMessaggio(s.msgPc, v);
      return;
    }
    strlcpy(v.titolo, s.creaModello ? "MODELLO PRONTO" : "FOTO COPIATE", sizeof(v.titolo));
    strlcpy(v.riga1, s.oggetto, sizeof(v.riga1));
    oledTaglia(v.riga1, strlen(s.oggetto) >= sizeof(v.riga1));
    snprintf(v.riga2, sizeof(v.riga2), "%u foto", (unsigned)s.fotoTotali);
    strlcpy(v.riga3, "Premi per rifarla", sizeof(v.riga3));
    return;
  }
  bool mio = s.pc.scansione == s.scansione;
  if (!s.pcAttivo) {
    v.inverso = true;
    strlcpy(v.titolo, "PC NON RISPONDE", sizeof(v.titolo));
    oledMessaggio("Foto finite. Sul PC riapri avvia_scanner.bat", v);
  } else if (!mio || (s.pc.fase != FasePc::COPIA && s.pc.fase != FasePc::ELABORAZIONE)) {
    strlcpy(v.titolo, "ATTENDO IL PC", sizeof(v.titolo));
    oledMessaggio("Foto finite. Non spegnere il PC", v);
  } else {
    strlcpy(v.titolo, s.pc.fase == FasePc::COPIA ? "COPIA FOTO" : "CREO IL MODELLO", sizeof(v.titolo));
    if (s.pc.percento == PERCENTO_IGNOTO) {
      oledMessaggio(s.pc.messaggio, v);
      return;
    }
    snprintf(v.grande, sizeof(v.grande), "%u%%", (unsigned)s.pc.percento);
    strlcpy(v.riga1, s.oggetto, sizeof(v.riga1));
    oledTaglia(v.riga1, strlen(s.oggetto) >= sizeof(v.riga1));
    v.barra = s.pc.percento;
  }
}

void oledComponi(const Istantanea &s, Schermata &v) {
  static const char *const MODI[] = {"Manuale", "Auto Bluetooth", "Auto PC"};
  memset(&v, 0, sizeof(v));
  const char *modo = MODI[(uint8_t)s.modo];

  if (s.erroreTasto) {
    strlcpy(v.titolo, s.stato == Stato::ATTESA || s.stato == Stato::FINITO ? "NON PARTE" : "ATTENZIONE", sizeof(v.titolo));
    v.inverso = true;
    oledMessaggio(s.testoErrore, v);
    return;
  }
  if (s.modo == Modo::PC && (s.stato == Stato::LAVORO_PC || s.stato == Stato::FINITO)) {
    oledFinePc(s, v);
    return;
  }
  // In pausa per un errore del PC si alternano il messaggio e il numero della foto, ogni 4 secondi
  if (s.avviso == Avviso::PC_ERRORE && (millis() / 4000) % 2 == 0) {
    strlcpy(v.titolo, "ERRORE DAL PC", sizeof(v.titolo));
    v.inverso = true;
    oledMessaggio(s.msgPc, v);
    return;
  }

  if (s.stato == Stato::ATTESA) {
    bool manca = s.modo == Modo::PC && s.manca[0];
    strlcpy(v.titolo, s.inMoto ? "GIRA" : manca ? "NON PRONTO" : "PRONTO", sizeof(v.titolo));
    strlcpy(v.riga1, modo, sizeof(v.riga1));
    snprintf(v.riga2, sizeof(v.riga2), "%u foto x %u orbite", (unsigned)(s.fotoTotali / s.orbite), (unsigned)s.orbite);
    if (manca) {
      strlcpy(v.riga2, oledManca(s), sizeof(v.riga2));
    }
    if (WiFi.status() == WL_CONNECTED) {
      strlcpy(v.riga3, indirizzoIp().c_str(), sizeof(v.riga3));
    } else if (apAttivo) {
      // Si alternano il nome della rete e l'indirizzo, ogni 4 secondi
      snprintf(v.riga3, sizeof(v.riga3), "%s", (millis() / 4000) % 2 ? "http://192.168.4.1" : "WiFi: Scanner3D-Setup");
    } else {
      strlcpy(v.riga3, "Collegamento WiFi...", sizeof(v.riga3));
    }
    return;
  }

  const char *titolo = "";
  switch (s.stato) {
    case Stato::ATTESA:         break;
    case Stato::ASSESTAMENTO:   titolo = "ASPETTA"; break;
    case Stato::SOSTA:          titolo = "SCATTA ORA"; break;
    case Stato::MOVIMENTO:      titolo = "GIRA"; break;
    case Stato::RITORNO:        titolo = "RITORNO"; break;
    case Stato::PAUSA:          titolo = "PAUSA"; break;
    case Stato::CAMBIO_ALTEZZA: titolo = "CAMBIA ALTEZZA"; v.inverso = true; break;
    case Stato::FINITO:         titolo = "FINITO"; v.inverso = true; break;
    case Stato::SCATTO:
    case Stato::SALVATAGGIO:    titolo = "SCATTO..."; break;
    case Stato::ATTESA_SCATTO:  titolo = "ATTESA PC"; break;
    case Stato::LAVORO_PC:      break;  // gia' disegnato da oledFinePc()
  }
  switch (s.avviso) {
    case Avviso::NESSUNO:   break;
    case Avviso::TELEFONO:  titolo = "TELEFONO SCOLLEGATO"; v.inverso = true; break;
    case Avviso::TASTO:     titolo = "SCATTO FALLITO"; v.inverso = true; break;
    case Avviso::PC_MUTO:   titolo = "PC NON RISPONDE"; v.inverso = true; break;
    case Avviso::PC_ERRORE: titolo = "ERRORE DAL PC"; v.inverso = true; break;
  }
  strlcpy(v.titolo, titolo, sizeof(v.titolo));
  snprintf(v.grande, sizeof(v.grande), "%u/%u", (unsigned)s.fotoGiro, (unsigned)(s.fotoTotali / s.orbite));
  snprintf(v.riga1, sizeof(v.riga1), "Orbita %u/%u  %s", (unsigned)s.orbita, (unsigned)s.orbite, s.modo == Modo::BLUETOOTH ? "Auto BT" : modo);
  if (s.msSosta) {
    snprintf(v.destra, sizeof(v.destra), "%u s", (unsigned)((s.msSosta + 999) / 1000) % 1000);
  }
  v.barra = (uint8_t)(s.fotoTotali ? 100UL * s.foto / s.fotoTotali : 0);
}

void taskOled(void *) {
  Schermata mostrata, nuova;
  memset(&mostrata, 0, sizeof(mostrata));
  bool spento = false;
  uint32_t tAttivo = millis(), tRicerca = millis();
  Stato statoPrima = Stato::ATTESA;
  bool motoPrima = false;
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(OLED_AGGIORNA_MS));
    if (!oledPresente) {
      if (trascorsi(tRicerca) >= OLED_RICERCA_MS) {
        tRicerca = millis();
        oledPresente = oledCerca();
        memset(&mostrata, 0, sizeof(mostrata));
        spento = false;
        tAttivo = millis();
      }
      continue;
    }

    Istantanea s = fotografaStato();
    bool riposo = (s.stato == Stato::ATTESA || s.stato == Stato::FINITO) && !s.inMoto && !s.erroreTasto;
    if (!riposo || s.stato != statoPrima || s.inMoto != motoPrima) {
      tAttivo = millis();
      if (spento) {
        spento = false;
        oled.setPowerSave(0);
      }
    }
    statoPrima = s.stato;
    motoPrima = s.inMoto;
    if (!spento && s.oledMinuti && trascorsi(tAttivo) >= s.oledMinuti * 60000UL) {
      spento = true;
      oled.setPowerSave(1);
    } else if (spento && !s.oledMinuti) {
      spento = false;
      tAttivo = millis();
      oled.setPowerSave(0);
    }
    if (spento) {
      continue;
    }

    oledComponi(s, nuova);
    bool cambiata = memcmp(&nuova, &mostrata, sizeof(nuova)) != 0;
    if (!cambiata && trascorsi(tRicerca) < OLED_RICERCA_MS) {
      continue;
    }
    tRicerca = millis();
    if (!oledRisponde(oledIndirizzo)) {
      oledPresente = false;
      Serial.println("OLED scollegato: proseguo senza");
    } else if (cambiata) {
      oledDisegna(nuova);
      mostrata = nuova;
    }
  }
}

void oledInizio() {
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setTimeOut(20);
  oledPresente = oledCerca();
  if (!oledPresente) {
    Serial.println("OLED non trovato: proseguo senza");
    return;
  }
  Schermata v;
  memset(&v, 0, sizeof(v));
  strlcpy(v.titolo, "SCANNER 3D", sizeof(v.titolo));
  strlcpy(v.riga1, "Avvio...", sizeof(v.riga1));
  strlcpy(v.riga2, "firmware " VERSIONE_FW, sizeof(v.riga2));
  oledDisegna(v);
}

// ============================================================================
//  AVVIO
// ============================================================================
void setup() {
  // Prima di tutto bobine spente e cicalino muto.
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(PIN_BOBINE[i], OUTPUT);
    digitalWrite(PIN_BOBINE[i], LOW);
  }
  pinMode(PIN_PULSANTE, INPUT_PULLUP);
  Serial.begin(115200);
  Serial.println("\nScanner 3D, firmware " VERSIONE_FW);

  lucchetto = xSemaphoreCreateMutex();
  if (!lucchetto) {
    Serial.println("Memoria insufficiente, riavvio");
    ESP.restart();
  }
  if (!ledcAttach(PIN_CICALINO, CICALINO_HZ, CICALINO_BIT)) {
    Serial.println("Cicalino non disponibile");
  }
  cicalino(false);

  avvioId = numeroNuovo(0);
  caricaImpostazioni();
  C.stato = Stato::ATTESA;
  C.assestato = true;
  C.msPc = 4000;  // prima stima, poi si corregge da sola
  ricalcola();

  // setup() gira sul core 1: l'interrupt dei passi resta li', lontano dal WiFi (core 0).
  timerMotore = timerBegin(1000000);  // 1 tacca = 1 microsecondo
  if (timerMotore) {
    timerAttachInterrupt(timerMotore, interruptPasso);
  } else {
    Serial.println("ERRORE: timer del motore non disponibile");
  }

  oledInizio();
  if (xTaskCreatePinnedToCore(taskCiclo, "ciclo", 4096, nullptr, 3, nullptr, 1) != pdPASS) {
    Serial.println("Task del ciclo non creato, riavvio");
    ESP.restart();
  }
  wifiInizio();
  webInizio();
  // Dopo il WiFi: il Bluetooth si accende con il risparmio energetico gia' impostato.
  if (xTaskCreatePinnedToCore(taskTelefono, "telefono", 6144, nullptr, 2, nullptr, 1) != pdPASS
      || xTaskCreatePinnedToCore(taskOled, "oled", 5120, nullptr, 1, nullptr, 0) != pdPASS) {
    Serial.println("Task Bluetooth o OLED non creato, riavvio");
    ESP.restart();
  }
}

void loop() {
  server.handleClient();  // contiene una pausa di 1 ms quando non c'e' lavoro
  wifiTick();
}
