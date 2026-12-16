# CAN-Bus der FCU v3: Konzept CANopen

Stand 11.12.2026, Konzept, noch kein Code. Ziel: (1) die FCU von außen über CAN steuern,
(2) die FCU steuert selbst andere CAN-Geräte.

## Kurzfassung

- **Protokoll: CANopen (CiA 301).** Es ist das Protokoll der Automatisierungstechnik auf CAN, es gibt
  massenhaft Geräte dafür (Antriebe CiA 402, E/A-Module CiA 401, Drehgeber CiA 406, Sensoren CiA 404),
  jede SPS-Welt kann es (CODESYS, Beckhoff EL6751, Siemens/B&R über Module), und es ist der Vorfahr von
  CoE: Das Objektverzeichnis, das die FCU für EtherCAT schon hat, *ist* ein CANopen-Objektverzeichnis.
- **Hardware reicht, mit einer Einschränkung:** klassisches CAN bis 1 Mbit/s, kein CAN FD
  (Transceiver SIT3051). Für 1 Mbit/s sollte R15 (10 kΩ Slope-Control) gegen 0 Ω getauscht werden.
- **Stack: eigener CANopen-Slave in rto5s**, der das vorhandene `rtos::ethercat`-Objektverzeichnis und
  die generierten Tabellen wiederverwendet. CANopenNode (Apache 2.0) bleibt Referenz und Plan B.
- **Reihenfolge:** Slave (NMT, SDO, Heartbeat, EMCY, PDO) → EDS aus dem Generator → Test mit
  MatPerfekt (CANopen-App mit EDS, SDO, PDO, virtueller FCU) und CANable-Adapter → schlanker Master (NMT, SDO-Client, PDO, SYNC, Heartbeat-Überwachung)
  mit Treibern für CiA 402 und CiA 401, getestet gegen die virtuellen Knoten in MatPerfekt.

## 1 Hardware (Schaltplan v3, Netzliste geprüft)

| Was | Bauteil / Netz | Bemerkung |
|---|---|---|
| Controller | STM32H743, **FDCAN1**, PD0 = RX (Pin 81), PD1 = TX (Pin 82), AF9 | in `src/hal/rev3/pins.hpp` schon so konfiguriert |
| Transceiver | **U2 SIT3051TK** (DFN-8, 3,3 V, LCSC C601078) | klassisches CAN, **max. 1 Mbit/s, nicht FD-fähig** |
| TXD | über R13 1 kΩ an U2 Pin 1 | unkritisch |
| Modus-Pin Rs (Pin 8) | **R15 10 kΩ nach GND** | laut Datenblatt: 10–100 kΩ nach GND = Slope-Control, starker Pull-down = High-Speed. Für 500 kbit/s auf kurzen Leitungen meist ok, für 1 Mbit/s **R15 → 0 Ω** (Bestückungsänderung, kein Layout) |
| SHDN (Pin 5) | offen | Datenblatt prüfen, ob intern definiert (vermutlich Pull-down = aktiv) |
| Abschluss | **SW3 (Schiebeschalter „OFF TERM ON“) + R115 120 Ω** zwischen CANH und CANL | einfacher Abschluss, kein Split-Abschluss |
| ESD | D18 NUP2105L an CANH/CANL | |
| Stecker | **J1 JST-XH 3-polig**: Pin 1 CANL, Pin 2 GND, Pin 3 CANH | keine Versorgung auf dem Stecker, **nicht galvanisch getrennt** |

Folgen für die Nutzung:

- **CAN FD ist mit dieser Platine nicht möglich**, auch nicht CANopen FD (CiA 1301). FDCAN1 selbst
  könnte FD, der Transceiver nicht. Für eine spätere Revision wäre ein FD-Transceiver mit 3,3 V
  (z. B. ADM33051E, TCAN1462-Q1 o. ä.) eine Bestückungs-/Footprint-Frage.
- Keine galvanische Trennung: alle Teilnehmer brauchen gemeinsame Masse über Pin 2. Im Labor kein
  Problem, bei Fremdgeräten mit eigenem Netzteil auf Masseschleifen achten.
- JST-XH ist für den Labortisch gut, für Fremdgeräte braucht es einen Adapter auf D-Sub 9
  (CiA 303-1: Pin 2 CANL, Pin 3 GND, Pin 7 CANH) oder M12.

Firmware heute: Treiber `rto5s/port/stm32h743/.../fdcan.hpp` (klassisches CAN, Bit-Timing zur
Compilezeit, RX-FIFO 16 Frames, TX-FIFO 8, alle IDs akzeptiert), Kernel-Takt PLL1 Q 100 MHz,
500 kbit/s. `src/io.cpp` initialisiert ihn und zählt nur empfangene Frames, Fehlerzähler und Buszustand
in die Region „CAN-Bus“ (Register 50–57). Gesendet wird nichts.

## 2 Welche Protokolle kommen in Frage?

| Protokoll | Wofür | Bewertung für die FCU |
|---|---|---|
| **CANopen (CiA 301 + Profile)** | Maschinenbau, Antriebe, E/A, Medizintechnik, Lehre | **erste Wahl**: offen, Geräte günstig erhältlich, passt 1:1 zum CoE-Objektverzeichnis, beide Rollen (Slave und Master) üblich |
| CANopen FD (CiA 1301) | wie oben, 64-Byte-PDOs, USDO | Hardware kann kein FD → später |
| SAE J1939 | Nutzfahrzeuge, Landmaschinen (ISOBUS) | 250/500 kbit/s, PGN-basiert; für Fabrik-Lehre fern, als Exkurs „wie macht es der LKW“ denkbar |
| DeviceNet (ODVA) | früher Allen-Bradley-Welt | auslaufend, Lizenz/Konformität aufwendig → nein |
| „Rohes“ CAN (eigene IDs) | Spielwiese, Sniffer | als erste Übung in der Lehre gut (Frames sehen, Arbitrierung), aber kein Protokoll zum Steuern |
| CAN als Transport für Modbus/ISO-TP/UDS | Fahrzeugdiagnose (UDS über ISO-TP) | nur wenn Diagnose-Thema gewünscht |

Empfehlung: **CANopen**, und zwar beide Richtungen.

## 3 FCU als CANopen-Slave (von außen steuern)

### 3.1 Umfang (CiA 301, Stufe 1)

| Dienst | COB-ID (Pre-defined Connection Set) | Umfang |
|---|---|---|
| NMT Slave | 000h | Start/Stop/Pre-Op/Reset Node/Reset Comm, Boot-up-Nachricht 700h+Node |
| Heartbeat-Producer | 700h+Node | 1017h, Zustand Pre-Op/Op/Stopped |
| SDO-Server | 600h+Node / 580h+Node | expedited **und segmented** (Strings wie 1008h brauchen > 4 Byte); Block-Transfer erst später |
| EMCY-Producer | 080h+Node | 1001h Fehlerregister, 1003h Fehlerhistorie; Quellen: die Diagnosebits, die heute in die Sammelfehler-Register gehen (`io.cpp`, z. B. `bit::can_error`, Versorgung, Übertemperatur) |
| PDO | TPDO 180h/280h/380h/480h+Node, RPDO 200h…500h+Node | 4+4 voreingestellt, weitere mit frei wählbarer COB-ID; Übertragungsart synchron (SYNC) und ereignisgesteuert mit Inhibit-/Event-Timer |
| SYNC-Consumer | 080h | für synchrone PDOs |
| Node-ID, Bitrate | | Parameter in der Register-Map (Flash), Standard Node 0x20, 500 kbit/s; LSS (CiA 305) später |
| Store/Restore | 1010h/1011h | auf die vorhandene Parameterablage im Flash abbilden |

Verhalten wie bei EtherCAT: Ausgänge (RPDO-Daten) wirken nur in OPERATIONAL; Verlassen von OP,
Heartbeat-Ausfall des Masters (1016h Consumer Heartbeat) oder Bus-Off setzen die gemappten Ausgänge auf 0
und erzeugen EMCY. Schreibzugriffe gehen wie bei allen anderen Protokollen durch die Register-Bank
(SPS-Schreibfilter, Write-Hook), damit Modbus, OPC UA, Web und CAN dieselbe Semantik haben.

### 3.2 Objektverzeichnis: Wiederverwendung statt neu

Das CoE-Verzeichnis (`generated/register_map_ethercat.hpp`, `rtos/ethercat/object_dictionary.hpp`)
liefert schon alles, was CANopen im Anwendungsbereich braucht: Index, Subindex, Datentyp, Zugriff,
Name, Quelle (Register-Adresse). Vorschlag:

- **Anwendungsbereich 2000h–8FFFh: unverändert gemeinsam.** Derselbe Index liefert über SDO (CAN) und
  CoE-SDO (EtherCAT) dasselbe Register. Ein Wert, eine Adresse, eine Doku, egal ob Modbus, OPC UA,
  EtherCAT oder CANopen. 1000h Device Type = 0 („kein Standardprofil“).
  Formal ist 6000h–9FFFh in CiA 301 der Bereich der Geräteprofile; ohne Profil ist die Nutzung
  zulässig, aber unüblich. Alternative wäre ein Versatz in den Herstellerbereich (z. B. +2000h → 4000h…),
  das kostet aber die Gleichheit mit EtherCAT. Empfehlung: gleiche Indizes behalten.
- **Kommunikationsbereich 1000h–1FFFh: eigene Tabelle für CANopen.** Hier kollidieren die Welten: Bei
  EtherCAT sind 1600h/1A00h + Regionsadresse Mappings beliebiger Länge, 1C12h/1C13h die Zuordnung,
  1C00h die SyncManager. CANopen braucht 1400h+n/1800h+n (Kommunikationsparameter) zu
  1600h+n/1A00h+n (Mapping, **max. 8 Byte** bei klassischem CAN), dazu 1005h, 1006h, 1014h, 1016h,
  1017h, 1029h. Der Generator erzeugt dafür eine zweite Tabelle `register_map_canopen.hpp`; die
  Anwendungsobjekte (`entries_2xxx…8xxx`) werden aus beiden Dateien referenziert, nicht dupliziert.
- Der SDO-Server kann das vorhandene Lese-/Schreib-Backend von `coe.hpp` nutzen (Objekt suchen,
  Zugriff prüfen, Register lesen/schreiben, Abort-Codes, die in CoE und CANopen identisch sind). Neu
  ist nur die Rahmung (8-Byte-CAN-Frames, Toggle-Bit, Segmentierung) und die Zustandsprüfung nach
  NMT- statt AL-Zustand (`may_read/may_write` mit NMT-Zustand abbilden).

### 3.3 PDOs: kuratierte 8-Byte-Häppchen

Die Prozessdaten sind für CAN zu groß: EtherCAT-Eingänge ca. 160 Byte in 18 Regions-PDOs plus
Struktur-PDOs (eines allein ca. 100 Byte), Ausgänge ca. 44 Byte. Eine Regions-PDO auf mehrere
CAN-Frames zu verteilen wäre konsistenzfrei und unüblich. Daher:

- **Statische Voreinstellung pro Region**, erzeugt vom Generator: Regionen ≤ 8 Byte werden eine PDO,
  größere werden an Registergrenzen in mehrere PDOs zerlegt; Struktur-Register (z. B. Kalibriertabellen)
  bleiben SDO-only wie bei EtherCAT.
- Nur **4 TPDO + 4 RPDO aktiv nach Reset** (Predefined Connection Set), Auswahl über ein neues
  Schema-Attribut, z. B. `[CanOpenPdo(Tx, 1)]` an der Region. Alle weiteren sind angelegt, aber mit
  gesetztem Bit 31 der COB-ID (ungültig) und können vom Master aktiviert werden.
- **Dynamisches Mapping** (1600h/1A00h im Pre-Op schreibbar) in Stufe 2, damit eine SPS sich ihre
  Signale selbst zusammenstellt.
- Buslast als Richtwert: ein 8-Byte-Frame braucht mit Bitstuffing ca. 130 Bit = 0,26 ms bei
  500 kbit/s. 20 PDOs alle 10 ms ≈ 52 % Buslast. Für die Lehre ein schönes Rechenbeispiel, für den Betrieb
  heißt es: Zyklen ≥ 10 ms, ereignisgesteuert mit Inhibit-Zeit.

### 3.4 EDS aus dem Generator

`rto5s/tools/builder/universal_register_access` hat schon den `EtherCatGenerator` (ESI-XML + C++-Tabellen).
Dazu ein `CanOpenGenerator`:

- schreibt `generated/register_map_canopen.hpp` (Kommunikationsbereich, PDO-Voreinstellung),
- schreibt `generated/FactoryControlUnit.eds` (CiA 306, INI-Format: `[DeviceInfo]`, `[MandatoryObjects]`,
  `[OptionalObjects]`, `[ManufacturerObjects]`, je Objekt `ParameterName`, `ObjectType`, `DataType`,
  `AccessType`, `DefaultValue`, `PDOMapping`), Identity aus `builder/Program.cs` wie beim ESI,
- optional die Markdown-Übersicht der PDOs für `docs/generated`.

Prüfen lässt sich die EDS mit dem freien CANopen-Editor von CANopenNode (EDS lesen/prüfen) und durch
Import in CODESYS bzw. python-canopen (`canopen.import_od()`).

### 3.5 Stack-Wahl

| | **Eigen in rto5s** (Empfehlung) | CANopenNode v4 | kommerziell (emotas, MicroControl, port, …) |
|---|---|---|---|
| Lizenz | MIT wie rto5s | Apache 2.0 (ältere Stände GPLv2 + Ausnahme, Lizenzdatei des Tags prüfen) | kostenpflichtig |
| Objektverzeichnis | das vorhandene, generierte | eigenes OD (`OD.c/h` aus EDS-Editor) → zweite Quelle der Wahrheit oder Adapter `OD_extension` je Objekt | eigenes Werkzeug |
| Flash (Schätzung) | Slave ca. 10–15 KB, Master +10 KB | Slave ca. 20–30 KB laut Erfahrungswerten, OD zusätzlich | 20–90 KB |
| Integration | passt zu rto5s (constexpr-Tabellen, kein Heap, Host-Tests, Emulator) | C, eigene Mutex-/Timer-Hooks, Treiber-Port auf `Fdcan` nötig | ähnlich |
| Konformität | selbst prüfen (python-canopen, CiA-Testtool optional) | weitgehend erprobt | zertifiziert |

Speicher ist kein Engpass: Das rev3-Image hat 931 KB Code von 2 MB Flash, RAM-Bedarf für CANopen
liegt bei wenigen KB (zur Erinnerung: die 640-KB-Grenze betrifft das RAM der H563-Variante; auch dort
reicht es). Entscheidend ist die Doppelpflege des Objektverzeichnisses, und die spricht für die eigene
Lösung. Der Aufwand ist überschaubar, weil die schwierigen Teile (OD, Register-Backend, Abort-Codes,
Generator, ESI-Pendant) schon existieren. CANopenNode dient als Referenz für Grenzfälle und als Plan B.

### 3.6 Firmware-Einbettung

- Eigener Thread `can` (wie `ecat`), getrieben vom FDCAN-RX-Interrupt; heute wird der RX-FIFO nur im
  IO-Zyklus abgefragt, für SDO/NMT/SYNC-Latenz braucht es den Interrupt.
- Filter im FDCAN statt „alles annehmen“ (000h, 080h, eigene 200h–500h, 600h+Node, Heartbeats der
  überwachten Knoten), damit fremder Busverkehr den 16er-FIFO nicht flutet.
- Die bestehende Region „CAN-Bus“ (Register 50–57) bleibt und bekommt NMT-Zustand, Node-ID und
  Bitrate dazu; die Web-Oberfläche zeigt sie auf der Systemseite wie EtherCAT.
- EtherCAT und CANopen gleichzeitig: technisch möglich, aber zwei Master, die dieselben Ausgänge
  schreiben, sind ein Unfall. Vorschlag: ein Parameter „Feldbus-Hoheit“ (keiner / EtherCAT / CANopen),
  Ausgänge über PDO nur für den Inhaber.

## 4 FCU als CANopen-Master (andere Geräte steuern)

### 4.1 Umfang

| Funktion | Inhalt |
|---|---|
| NMT-Master | Netz hochfahren (CiA 302-2 vereinfacht): Boot-up abwarten, Identität 1018h prüfen, konfigurieren, Start Node |
| SDO-Client | expedited + segmented; Konfiguration der Slaves aus einer Liste (Concise DCF oder eigene JSON-Liste aus dem Web) |
| PDO | RPDOs der Slaves erzeugen/TPDOs verbrauchen, Abbildung auf neue Register der FCU |
| SYNC-Producer | 1005h/1006h, z. B. 10 ms |
| Heartbeat-Consumer | Ausfall eines Slaves → Register, EMCY-Log, Sicherheitsreaktion |
| EMCY-Consumer | Fehler der Slaves ins Diagnose-Log und die Web-Oberfläche |

### 4.2 Geräteprofile als „Treiber“

Wie die vorhandenen Feature-Module (`src/features/…`) bekommt jedes Profil ein Modul mit einer kleinen
Register-Region, sodass Modbus, OPC UA, Web und die FCU-SPS das Fremdgerät steuern können:

- **CiA 402 Antrieb** (Schrittmotor-/Servo-Treiber mit CANopen sind günstig zu haben): Zustandsmaschine
  über Controlword 6040h / Statusword 6041h, Betriebsarten 6060h Profile Position / Profile Velocity /
  Homing, Sollwerte 607Ah/60FFh, Istwerte 6064h/606Ch. Didaktisch schön, weil die FU-20-Zustandsmaschine
  (STW1/ZSW1) schon dasselbe Prinzip zeigt.
- **CiA 401 E/A-Modul**: digitale Ein-/Ausgänge 6000h/6200h, analoge 6401h/6411h.
- später CiA 406 Drehgeber, CiA 404 Messwertaufnehmer.

Die SPS der FCU (`docs/plc-iec61131.md`) kann die Master-Funktionen als Funktionsbausteine nutzen
(angelehnt an CiA 405: SDO lesen/schreiben, NMT), damit der Unterricht vom Rohframe bis zur Achse geht.

### 4.3 Geht Master und Slave gleichzeitig?

Ja: Eine FCU kann Master für ihre lokalen Fremdgeräte sein und zugleich Slave für eine übergeordnete
SPS, aber nur auf getrennten Bussen. Mit nur einem CAN-Anschluss auf v3 heißt das: pro Platine eine
Rolle wählen (Parameter). Ein zweiter Bus (FDCAN2 ist im H743 vorhanden) wäre eine Erweiterung für die
nächste Revision.

## 5 Testaufbau

- **USB-CAN-Adapter am PC (protzklotz):** PEAK PCAN-USB (unter Windows mit python-can am problemlosesten)
  oder ein günstiger CANable 2.0 (candleLight-Firmware, `gs_usb`; oder slcan). Kabel: JST-XH-3 auf
  D-Sub 9, Abschluss: SW3 an der FCU auf ON, am Adapter ebenfalls 120 Ω.
- **Weitere Werkzeuge:** python-can (`candump`-artig), python-canopen für automatisierte Tests von
  NMT, SDO (inkl. segmented), PDO und EDS-Import; Wireshark mit SocketCAN geht unter Windows nicht,
  stattdessen PCAN-View bzw. `python -m can.viewer`.
- **Automatisierte Tests:** wie bei EtherCAT ein simulierter Bus in den rto5s-Host-Tests
  (SDO-Sequenzen, Toggle-Fehler, Timeouts, Abort-Codes, NMT-Übergänge, PDO-Längen), dazu ein
  pytest-Skript in `tools/`, das mit python-canopen gegen die echte Platine läuft (Boot-up, 1018h lesen,
  1008h segmented lesen, Parameter schreiben/zurücklesen, PDO-Zyklus messen, Heartbeat-Ausfall → Ausgänge 0).
- **Gegenstelle: MatPerfekt** (`C:\repos\matperfekt`, App CANopen, `docs/canopen.md`). Es kann NMT,
  SDO (beschleunigt, segmentiert, Block), PDO-Dekodierung aus der EDS, EMCY im Klartext, Heartbeat-Überwachung
  und hat eine **virtuelle FCU** nach diesem Konzept (Node 20h, 500 kbit/s, gleiche Indizes). Mit einem
  CANable (candleLight/slcan) am Bus wird aus dem Tester ein Master für die echte FCU; die virtuelle FCU ist
  die Referenz, gegen die die echte sich gleich verhalten soll. Die EDS in MatPerfekt
  (`examples/canopen/FactoryControlUnit.eds`, aus `tools/fcu-eds.mjs`) ist nur eine Vorschau: Sobald der
  `CanOpenGenerator` der FCU läuft, gilt dessen EDS, und MatPerfekt übernimmt sie.
- **Master-Test:** die FCU als Master gegen die virtuellen Knoten in MatPerfekt, dann FCU gegen FCU.
- Fehlerfälle für die Lehre: Abschluss weg (SW3 OFF), falsche Bitrate, Kurzschluss CANH/CANL → Bus-Off,
  Error-Passive; alles sichtbar in Register 54–57.

## 6 Vorschlag für die Schritte

1. Hardware-Check: Loopback und Frames mit PC-Adapter bei 500 kbit/s.
2. rto5s: CANopen-Slave-Kern (NMT, Heartbeat, SDO expedited/segmented auf dem vorhandenen OD), Host-Tests.
3. Generator: `CanOpenGenerator` (Kommunikationsbereich, PDO-Voreinstellung, EDS), neues Schema-Attribut.
4. Firmware: Thread `can`, Filter, PDO, EMCY, Feldbus-Hoheit, Web-Anzeige; Test mit MatPerfekt.
5. rto5s: Master-Kern (NMT-Master, SDO-Client, SYNC, Heartbeat-Consumer); Test gegen MatPerfekt, dann FCU gegen FCU.
6. Profile CiA 402 und CiA 401 als Feature-Module mit Register-Regionen.
7. Optional: dynamisches PDO-Mapping, LSS, Block-SDO; für eine neue Platinenrevision FD-Transceiver,
   galvanische Trennung, zweiter Bus.

## 7 Entscheidungen (Klaus, 11.12.2026)

- **Indizes:** im Anwendungsbereich dieselben wie bei EtherCAT (kein Versatz in den Herstellerbereich).
- **Bitrate:** 500 kbit/s. R15 bleibt mit 10 kΩ bestückt, 1 Mbit/s ist vorerst kein Ziel.
- **Fremdgeräte:** werden vorerst nicht beschafft. Die Master-Seite wird deshalb gegen die
  virtuellen Knoten in MatPerfekt und FCU gegen FCU getestet; die Profilmodule CiA 402/401 (Schritt 6) warten, bis Geräte da sind.
- **Testgegenstelle:** MatPerfekt (Klaus bringt ihm parallel CANopen bei), siehe Abschnitt 5.

## 8 Stand (11.12.2026)

- **Schritte 2 und 3 erledigt, dazu aus Schritt 4 und 7:** Der Slave in rto5s (`include/rtos/canopen/`,
  Doku `rto5s/docs/canopen.md`) kann NMT, Heartbeat-Producer und -Consumer (1016h, 1029h), SDO
  beschleunigt, segmentiert und Block, PDO mit dynamischem Mapping, SYNC-Consumer, EMCY (1003h, 1014h,
  8130h, 8210h) und 1010h/1011h. Die PDO-Regeln folgen der virtuellen FCU in MatPerfekt.
- **Generator:** `register_map_canopen.hpp` und `generated/FactoryControlUnit.eds`; die EDS stimmt
  Objekt für Objekt mit der Referenz-EDS aus MatPerfekt überein (nur die Kopfzeilen weichen ab).
- **Firmware:** Thread `can` (`src/canopen.cpp`, Konfiguration `src/canopen_config.hpp`, Host-Test
  `tests/host/canopen_config_test.cpp`). Er fragt den RX-FIFO jede Millisekunde ab und schreibt einmal pro
  Sekunde die Zähler und den Buszustand in die Region „CAN-Bus“. Bei Bus-Off fährt er den Controller
  wieder hoch.
- **Testsuite am Bus (16.12.2026):** `tools/canopen_suite` (pytest, python-canopen als Master über
  slcan, rohe Frames für die Fehlerfälle, Dauerlauf), ohne Hardware gegen den FCU-Slave am PC
  (`tests/host/canopen_fcu_iut.cpp`). Gegen den PC-Slave grün, am Bus noch nicht gelaufen. Befund: Die
  EDS listet bei den PDO-Mappings nur die voreingestellten Einträge, der Slave bedient 8.
- **Offen:** RX-Interrupt statt Abfrage, Hardware-Filter, Feldbus-Hoheit, Web-Anzeige, Speichern von
  1010h über einen Neustart hinaus (heute nur im RAM, wie in MatPerfekt), Test an der echten FCU gegen
  MatPerfekt.
- **Abweichungen vom Verhalten der virtuellen FCU in MatPerfekt:**
  - Der Heartbeat geht bei jedem NMT-Zustandswechsel sofort raus und nicht erst im nächsten Takt.
  - Alle TPDOs werden beim Eintritt in OPERATIONAL einmal gesendet.
  - Es gibt kein RTR, also weder Node Guarding noch die Übertragungsarten 252 und 253.
