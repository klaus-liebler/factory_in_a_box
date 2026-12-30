# CANopen-Testsuite der FCU

pytest-Suite, die den CANopen-Slave der FCU (Knoten 20h, 500 kbit/s) über einen slcan-Adapter am
echten Bus prüft. Gegenstelle ist [python-canopen](https://pypi.org/project/canopen/) 2.4.1 als
Master, also eine fremde Implementierung, dazu rohe Frames für alles, was ein korrekter Master nie
sendet. Erwartet wird, was CiA 301 und die EDS (`generated/FactoryControlUnit.eds`) sagen.

## Einrichten

```
python -m pip install python-can canopen pytest pyserial
```

Adapter: WeAct USB2CANFD v1 mit Werks-slcan (COM15 an HonorKL). Kabel an J1 der FCU (Pin 1 CANL,
Pin 2 GND, Pin 3 CANH), SW3 auf ON, am Adapter ebenfalls 120 Ω.

## Laufen lassen

Aus `firmware_factory_control_unit/`:

```
python -m pytest tools/canopen_suite --channel COM15
```

| Option | Bedeutung |
|---|---|
| `--interface`, `--channel`, `--bitrate` | python-can-Bus, Standard `slcan`, `COM15`, `500000` (z. B. `--interface pcan --channel PCAN_USBBUS1`) |
| `--node 0x20` | Node-ID der FCU |
| `--allow-outputs` | auch Tests, die Ventile über RPDO schalten (Ventil 1 kurz an). Ohne den Schalter erreicht kein Test einen Ausgang |
| `--soak-minutes N` | Dauerlauf über N Minuten (zufällige Frames, SDO, PDO in OPERATIONAL) |
| `--report datei.md` | Prüfprotokoll schreiben (siehe unten) |
| `--iut-exe PFAD` | statt Bus der FCU-Slave am PC (siehe unten) |
| `-k sdo`, `-x`, `-v` | pytest wie üblich |

Ein Lauf ohne Dauertest dauert am Bus etwa 2 Minuten. Jeder Test beginnt und endet mit „Reset
Communication“: Danach gelten wieder die Kommunikationsparameter nach dem Einschalten.

**Wirkung auf die FCU:** Tests, die nach OPERATIONAL gehen, setzen beim Verlassen alle Ausgänge der
gültigen RPDOs auf 0 (der sichere Zustand nach CiA 301). Geschrieben werden sonst nur
Kommunikationsobjekte (1005h–1029h, PDO-Parameter); 1010h „save“ hält die FCU nur bis zum
Ausschalten, die Suite nimmt es am Ende mit 1011h „load“ zurück. Die zufälligen Frames senden ohne
`--allow-outputs` keine RPDOs, kein NMT-Start und keine SDO-Schreibzugriffe außerhalb von 1000h–1FFFh.

## Was geprüft wird: Prüfbereiche in Anlehnung an CiA 310-1

Das offizielle CANopen Conformance Test Tool der CiA setzt den Prüfplan CiA 310-1 v1.1.0 um („lower
test“ eines NMT-Slaves nach CiA 301 v4.2.0). Der Prüfplan selbst ist nur für CiA-Mitglieder
erhältlich. Übernommen sind deshalb die Prüfbereiche, die die CiA für ihr Werkzeug öffentlich nennt
(EDS, Objektverzeichnis gegen EDS, Dienste, NMT, Fehlerüberwachung, Speichern und Laden), nicht seine
einzelnen Testfälle. Jeder Test trägt eine ID aus Bereich und laufender Nummer (A5.12). Mit
`--report datei.md` entsteht wie beim CiA-Werkzeug ein Prüfprotokoll: Prüfling mit Identität aus 1008h
bis 1018h, EDS mit Prüfsumme, Übersicht je Bereich und jede Prüfung mit Ergebnis.

| Bereich | Datei | Inhalt |
|---|---|---|
| A1 EDS-Prüfung (CiA 306) | `test_a1_eds_file.py` | nur die Datei, ohne Bus: Abschnitte und Schlüssel, Objektlisten (jedes Objekt genau einmal, in der richtigen Liste, beschrieben), ObjectType/SubNumber/Sub-Index 0, Datentypen, Zugriff, PDOMapping, Voreinstellungen im Wertebereich ihres Typs, PDO-Anzahl und -Paare, voreingestellte Mappings, COB-IDs nach CiA 301 |
| A2 Objektverzeichnis gegen EDS | `test_a2_object_dictionary.py` | Identität; jeder der rund 1200 Einträge lesbar und mit der Länge seines Typs; Voreinstellungen des Kommunikationsbereichs; Sub-Index 0; hinter dem letzten Sub-Index 06090011; jeder nicht gelistete Index in 1000h–1FFFh und jeder 16. dahinter 06020000; ro-Einträge lehnen Schreiben ab |
| A3 NMT-Zustandsmaschine | `test_a3_nmt.py` | Boot-up nach beiden Resets, alle Übergänge mit sofortigem Heartbeat, Befehl an alle, fremde und kaputte Befehle, STOPPED ohne SDO |
| A4 Fehlerüberwachung | `test_a4_error_control.py` | Heartbeat-Periode (Mittel ±5 ms, keine Lücke über 1,5 Perioden), 1017h = 0; Heartbeat-Consumer: wartet auf den ersten Heartbeat, Ausfall → EMCY 8130h und 1029h (PRE-OP, bleiben, STOPPED), Rückkehr → EMCY 0000h, Knoten doppelt → 06040043, Ausgänge auf 0 (`--allow-outputs`) |
| A5 SDO | `test_a5_sdo.py`, `test_a5_sdo_errors.py` | beschleunigt, segmentiert, Block hoch und runter (mit/ohne CRC, kleine Unterblöcke, Protokollwechsel); 15 Abort-Codes, falsches Toggle-Bit, Länge passt nicht, Server-Timeout, Client-Abbruch, kurze Frames, Block: falsche CRC, verlorenes Segment, zu viele Daten, ungültige Blockgröße, falsch quittiert |
| A6 PDO | `test_a6_pdo.py` | Pre-defined Connection Set, keine PDOs außerhalb OPERATIONAL, alle TPDOs beim Eintritt, Event-Timer, eigenes Mapping (von Hand und mit `tpdo.save()`), Mapping-Regeln und -Plätze, COB-ID-Regeln, Inhibit-Zeit (PC-Slave), RPDO schaltet Ventil (`--allow-outputs`) |
| A7 SYNC | `test_a7_sync.py` | Übertragungsart 0, 1, 3; kein SYNC-PDO in PRE-OP; 1005h |
| A8 EMCY | `test_a8_emcy.py` | kurzes RPDO → 8210h, 1001h, 1003h (8 Einträge, Löschen mit 0), 1014h Bit 31, nicht in STOPPED, Reset Node löscht |
| A9 Speichern und Laden | `test_a9_store_restore.py` | 1010h „save“ über beide Resets, mit umgemapptem PDO; 1011h „load“ |
| B1 Robustheit (über CiA 310-1 hinaus) | `test_b1_robustness.py` | 3 × 3000 Zufallsframes, SDO-Salve, Volllast mit Fremdverkehr, danach kein ungewollter Neustart; Zähler und Buszustand (nur Hardware); Dauerlauf (`--soak-minutes`) |

Die Suite ohne Hardware prüfen (der Slave-Code der FCU mit ihrem Objektverzeichnis und ihren
PDO-Tabellen am PC, `tests/host/canopen_fcu_iut.cpp`, Zeit läuft mit der echten Zeit mit):

```
cd tests/host; cmake --preset host; cmake --build --preset host; cd ../..
python -m pytest tools/canopen_suite --allow-outputs --iut-exe build/host-tests/canopen_fcu_iut.exe
```

Stand 30.12.2026 gegen den PC-Slave mit `--soak-minutes 10`: 120 bestanden, 2 übersprungen (B1.06/B1.07
lesen Zähler und Buszustand des CAN-Controllers aus 6032h, die gibt es nur am Bus).
Am Bus ist die Suite noch nicht gelaufen.

## Befunde

- **EDS (behoben 30.12.2026):** Die PDO-Mappings 1600h/1A00h listeten nur die voreingestellten
  Einträge, der Slave bedient aber immer 8 (dynamisches Mapping). Der Generator (rto5s,
  `CanOpenGenerator`) schreibt jetzt alle 8, die freien mit 0; A1.08 prüft das.
- **python-canopen 2.4.1:** Beim Block-Upload prüft es die CRC, sobald der Server sie kann, auch wenn
  es selbst keine angefordert hat. Nach CiA 301 gilt die CRC nur, wenn beide sie wollen; der Slave
  schickt dann 0. Der Fall ohne CRC wird deshalb von Hand geprüft.

## Grenzen

- slcan kann keine gestörten Bits, Stuff- oder Formfehler erzeugen. Bus-Off: CANH und CANL kurz
  verbinden, Zustand in 6032h:05 (2 = Bus-Off), die FCU fährt danach selbst wieder hoch.
- Zeitstempel kommen vom PC (USB-Latenz etwa 1 ms); die Zeittoleranzen sind darauf ausgelegt.
- Das offizielle CiA-Prüfwerkzeug (CiA 310-1) braucht einen COTI-Treiber, für slcan gibt es keinen.
