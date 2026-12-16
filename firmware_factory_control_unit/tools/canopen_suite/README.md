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
| `--iut-exe PFAD` | statt Bus der FCU-Slave am PC (siehe unten) |
| `-k sdo`, `-x`, `-v` | pytest wie üblich |

Ein Lauf ohne Dauertest dauert am Bus etwa 2 Minuten. Jeder Test beginnt und endet mit „Reset
Communication“: Danach gelten wieder die Kommunikationsparameter nach dem Einschalten.

**Wirkung auf die FCU:** Tests, die nach OPERATIONAL gehen, setzen beim Verlassen alle Ausgänge der
gültigen RPDOs auf 0 (der sichere Zustand nach CiA 301). Geschrieben werden sonst nur
Kommunikationsobjekte (1005h–1029h, PDO-Parameter); 1010h „save“ hält die FCU nur bis zum
Ausschalten, die Suite nimmt es am Ende mit 1011h „load“ zurück. Die zufälligen Frames senden ohne
`--allow-outputs` keine RPDOs, kein NMT-Start und keine SDO-Schreibzugriffe außerhalb von 1000h–1FFFh.

## Was geprüft wird

| Datei | Inhalt |
|---|---|
| `test_eds.py` | Identität (1000h, 1008h–100Ah, 1018h, 1200h); jeder der rund 1200 Einträge der EDS lesbar und mit der Länge seines Datentyps; alle Voreinstellungen des Kommunikationsbereichs wie in der EDS; Sub-Index 0 der Records; Sub-Index hinter dem letzten → 06090011; jeder nicht gelistete Index in 1000h–1FFFh und jeder 16. dahinter → 06020000; jeder ro-Eintrag lehnt Schreiben ab (06010002) und bleibt unverändert; Zähler in 6032h (nur Hardware) |
| `test_nmt.py` | Boot-up nach beiden Resets, alle Zustandsübergänge mit sofortigem Heartbeat, Befehl an alle, fremde und kaputte NMT-Befehle ignoriert, STOPPED ohne SDO, Heartbeat-Periode (Mittel ±5 ms, keine Lücke über 1,5 Perioden), 1017h = 0 |
| `test_sdo.py` | beschleunigt, segmentiert und Block hoch und runter (mit und ohne CRC, Unterblöcke von 2 Segmenten, Protokollwechsel unter der Schwelle), Größe angegeben oder nicht, SDO in OPERATIONAL, 500 Anfragen hintereinander |
| `test_sdo_faults.py` | 15 Abort-Codes beim Schreiben, Lesen unbekannter Objekte, unbekannter Befehl, Segment ohne Transfer, falsches Toggle-Bit hoch und runter, Länge passt nicht zur Ankündigung, Server-Timeout (05040000), Client-Abbruch, neuer Transfer ersetzt alten, zu kurze SDO-Frames, Block: falsche CRC, verlorenes Segment wird wiederholt, zu viele Daten, ungültige Blockgröße, weniger/zu viel quittiert, doppelter Start |
| `test_pdo.py` | Pre-defined Connection Set, keine PDOs außerhalb OPERATIONAL, alle TPDOs beim Eintritt, Event-Timer, Master bildet TPDO selbst ab (von Hand und mit `tpdo.save()`), Mapping-Regeln, 8 Mapping-Plätze und der 9. (06040042), COB-ID-Regeln, SYNC mit Übertragungsart 0/1/3, SYNC in PRE-OP, geänderte SYNC-COB-ID; RPDO schaltet Ventil und Verlassen von OP setzt es zurück (`--allow-outputs`) |
| `test_emcy_store.py` | kurzes RPDO → EMCY 8210h, 1001h, 1003h (8 Einträge, Löschen mit 0), EMCY aus mit Bit 31, kein EMCY in STOPPED, Reset Node löscht Fehler; Heartbeat-Überwachung: wartet auf den ersten Heartbeat, Ausfall → EMCY 8130h und 1029h (PRE-OP, bleiben, STOPPED), Rückkehr → EMCY 0000h, Ausgänge auf 0 (`--allow-outputs`), Knoten doppelt → 06040043; 1010h/1011h mit Heartbeat und umgemapptem PDO |
| `test_robustness.py` | 3 × 3000 zufällige Frames auf alle Kennungen des Knotens, 64 SDO-Anfragen ohne Warten, 5 s Fremdverkehr bei voller Last mit laufendem SDO, danach kein ungewollter Neustart und Bus fehleraktiv; Dauerlauf (`--soak-minutes`) |

Die Suite ohne Hardware prüfen (der Slave-Code der FCU mit ihrem Objektverzeichnis und ihren
PDO-Tabellen am PC, `tests/host/canopen_fcu_iut.cpp`, Zeit läuft mit der echten Zeit mit):

```
cd tests/host; cmake --preset host; cmake --build --preset host; cd ../..
python -m pytest tools/canopen_suite --allow-outputs --iut-exe build/host-tests/canopen_fcu_iut.exe
```

Stand 16.12.2026 gegen den PC-Slave: 111 bestanden, 3 übersprungen (nur Hardware, Dauerlauf),
1 erwarteter Fehlschlag (Befund unten). Am Bus ist die Suite noch nicht gelaufen.

## Befunde

- **EDS:** Die PDO-Mappings 1600h/1A00h listen nur die voreingestellten Einträge, der Slave bedient
  aber immer 8 (dynamisches Mapping). Ein Master, der sich nach der EDS richtet, sieht nicht, wie viel
  er abbilden darf. `test_the_eds_lists_all_eight_entries_of_a_pdo_mapping` steht deshalb auf xfail.
- **python-canopen 2.4.1:** Beim Block-Upload prüft es die CRC, sobald der Server sie kann, auch wenn
  es selbst keine angefordert hat. Nach CiA 301 gilt die CRC nur, wenn beide sie wollen; der Slave
  schickt dann 0. Der Fall ohne CRC wird deshalb von Hand geprüft.

## Grenzen

- slcan kann keine gestörten Bits, Stuff- oder Formfehler erzeugen. Bus-Off: CANH und CANL kurz
  verbinden, Zustand in 6032h:05 (2 = Bus-Off), die FCU fährt danach selbst wieder hoch.
- Zeitstempel kommen vom PC (USB-Latenz etwa 1 ms); die Zeittoleranzen sind darauf ausgelegt.
- Das offizielle CiA-Prüfwerkzeug (CiA 310-1) braucht einen COTI-Treiber, für slcan gibt es keinen.
