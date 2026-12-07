# IO-Link-Lichtschranke RL-16 IOL (simuliert, in der FCU)

Die FCU enthält eine simulierte Reflexions-Lichtschranke mit IO-Link, die wie ein reales Industriegerät
bedient und parametriert wird: am Gerät (Teach-Taste, Drehschalter L/D/M, LEDs) und über eine
Konfigurationssoftware (Web-Workspace „IO-Link-Sensor“). Vorbild für Bauform und Bedienung ist die
SICK W16 (WL16), die Parameter folgen dem IO-Link Smart Sensor Profile (SSP). Es ist ein Lehrmodell, kein
Originalprodukt: eigener Name, keine Logos, Vendor-ID 0x0F1A frei erfunden.

Das Gerät läuft vollständig in der Firmware (`src/features/iolink_sensor`), im I/O-Zyklus alle 50 ms, intern in
Schritten von 1 ms (Zeitfunktionen, kurze Objekte). Es gibt keine externe Kommunikation: Web-Oberfläche,
Modbus, OPC UA, MQTT, EtherCAT und die SPS sehen nur die Register 500..599.

## Aufbau der Simulation

```
Förderband (Szene) ──Lichtstrahl──► RL-16 IOL ──Pin 4 C/Q, Pin 2──► IO-Link-Master Port X1 ──► Register 500..599
      ▲                                  ▲                                     │
 ConveyorPwm (40)            Teach-Taste, Drehschalter                optional: Lichtschranke 1 (180)
```

- **Szene**: Werkstücke (Holz, Acryl transparent, Folie, Metall, flach 8 mm) fahren mit der Bandgeschwindigkeit
  (fest oder aus `ConveyorPwm`, 1000 ‰ = 120 mm/s) durch den Strahl; Abstand zum Reflektor, Fehlausrichtung,
  Verschmutzung, Strahlhöhe und „von Hand halten“ verändern den Empfangspegel.
- **Gerät**: Empfangspegel 0..16383 Digits, zwei Schaltkanäle SSC1 (Q1) und SSC2 (Einpunkt, Fenster,
  Zweipunkt, Hysterese), Zeitfunktion, Funktionsreserve mit Reinigungswarnung, Teach (Taste, Einpunkt,
  Zweipunkt, dynamisch), Zugriffssperren, Ereignisse, Betriebsstunden, Schaltspiele.
- **Master/Port X1**: Betriebsart (deaktiviert, DI, IO-Link), Validierung (keine, typkompatibel, identisch),
  Data Storage (Backup + Restore, nur Restore, aus), Gerätetausch.

## Register

Die vollständige Liste mit Wertebereichen steht im Schema (`schema/register_map/IoLinkSensor*.cs`).

| Adressen | Tabelle | Inhalt |
|---|---|---|
| 500..530 | Input | Prozessdaten (Bit 0 Q1, Bit 1 Pin 2, Bit 2..15 Pegel), Pegel, Funktionsreserve, Device Status, Teach-Ergebnis, anstehende Ereignisse, Ereigniszähler, Schaltspiele, Betriebsstunden, Port-Zustand, Temperatur, Ergebnis des letzten Kommandos, Werkstücke für die 3D-Ansicht, Verschmutzung, Seriennummer, Bandgeschwindigkeit |
| 540..555 | Input | Ereignisprotokoll: die letzten 8 Ereignisse (Code, Modus 1 einmalig/2 kommt/3 geht, Bit 8 = vom Master) |
| 500..523 | Holding | Geräteparameter (Spiegel der IODD-Indizes 58..63, 80, 91, 92, 97, 121, 179, 204, 1085..1088, Sperren Index 12), Systemkommando, lokale Bedienung (Drehschalter Bit 0..1, Teach-Taste Bit 2) |
| 524..543 | Holding | ISDU-Postfach: Index, Subindex, Steuerwort, Status, 32 Byte Daten |
| 544..547 | Holding | Port X1: Betriebsart, Validierung, Data Storage, Aktion (1 Gerät übernehmen, 2 DS löschen, 3/4 Gerät tauschen) |
| 560..572 | Holding | Szene und Fehler-Einspeisung (Kurzschluss, Kabelbruch, Übertemperatur), Quelle für Lichtschranke 1 |

### Parameter schreiben

Ein Parameter-Register zu schreiben ist ein ISDU-Schreibzugriff des Masters auf das zugehörige Element (z. B.
`IolSp1` = Index 60, Subindex 1). Lehnt das Gerät ab, zeigt das Register im nächsten Zyklus wieder den alten
Wert, und `IolCommandResult` (Input 519) enthält den ISDU-Fehlercode:

| Code | Bedeutung |
|---|---|
| 0x8011 / 0x8012 | Index / Subindex nicht vorhanden |
| 0x8020 | Dienst vorübergehend nicht verfügbar (z. B. dynamischer Teach läuft) |
| 0x8021 | gesperrt durch lokale Bedienung (Logik Q1, solange der Drehschalter nicht auf M steht) |
| 0x8023 | Zugriff verweigert (nur lesbar, Parametriersperre) |
| 0x8030 | Wert außerhalb des Bereichs |
| 0x8033 / 0x8034 | Länge zu groß / zu klein |
| 0x8035 | Funktion nicht verfügbar (unbekanntes Systemkommando) |
| 0x8040 | ungültiger Parametersatz (Fenster/Zweipunkt ohne passenden SP2, Teach ohne Teach-Punkte) |
| 0x7001 / 0x7002 | Master: Port nicht im IO-Link-Betrieb / keine Kommunikation (kein Gerät, Validierung fehlgeschlagen) |

Systemkommandos (`IolSystemCommand`, Holding 522, liest danach 0): 0x40 Teach Apply, 0x41 Teach Einpunkt,
0x43/0x44 Teach-Punkt 1/2, 0x47/0x48 dynamischer Teach Start/Stop, 0x4F Teach abbrechen, 0x80 Device Reset,
0x81 Application Reset, 0x82 Werkseinstellung, 0xA0 Diagnosezähler zurücksetzen.

### ISDU-Postfach (beliebige Indizes, z. B. Tags, Identifikation)

1. `IolIsduIndex`, `IolIsduSubindex` und beim Schreiben die Daten (`IolIsduData0..15`, je Register 2 Byte, erstes
   Byte im High-Byte) setzen.
2. `IolIsduControl` schreiben: Lesen = 0x0100, Schreiben = 0x0200 | Länge in Byte (1..32).
3. Im nächsten Zyklus setzt die Firmware Bit 15 (fertig), bei Fehler auch Bit 14; `IolIsduStatus` = Fehlercode.
   Beim Lesen stehen die Länge im Low-Byte von `IolIsduControl` und die Daten in `IolIsduData0..15`.

Längere Parameter als 32 Byte (Vendor Text, Product Text) liefert das Postfach mit 0x8033.

## Lichtschranke 1 ersetzen

Die RL-16 IOL sitzt wie die reale Lichtschranke 1 am zweiten Aufhänger (Sortierbrücke) und erkennt die Teile
kurz bevor sie in den Schacht fallen (Strahl bei x = 0,304 m im Fabrikmodell, Bandende 0,38 m).

Für Lichtschranke 1 gibt es drei Sichten (Input-Register), alle in jedem I/O-Zyklus aktuell:

| Register | Name | Inhalt |
|---|---|---|
| 556 | `IolLb1Gpio` | roher Pegel des GPIO (1 = high; die reale NPN-Lichtschranke zieht bei Unterbrechung auf 0), ohne die per EXTI gespeicherten kurzen Unterbrechungen |
| 557 | `IolLb1Mixed` | das **reale** Teil (Lichtschranke 1, wie die FCU sie liest) im Strahl der simulierten RL-16 IOL, verarbeitet mit **deren Einstellungen**; 1 = unterbrochen |
| 558 | `IolLb1Simulated` | Q1 der RL-16 IOL am **simulierten** Förderband der 3D-Ansicht; 1 = unterbrochen |

`IolLightbarrier1Source` (Holding 572) wählt, was in `Lightbarrier1` (Input 180) landet und damit die SPS, Modbus,
OPC UA und MQTT sehen: **2 = gemischt (Voreinstellung)**, 1 = simuliertes Band, 0 = reale Lichtschranke direkt.

Für 557 läuft in der Firmware eine zweite Auswertung desselben Geräts: gleiche Parameter, Port, Drehschalter,
Fehler und Optik (Abstand, Ausrichtung, Verschmutzung), aber ohne die simulierten Klötze – nur das reale Teil
unterbricht den Strahl. Schaltlogik, Zeitstufen, Sender aus, Port-Modus und Ausgangsschaltung wirken so auf
die echte Anlage. Das simulierte Band (558) läuft ebenfalls in der Firmware; der Browser zeigt es nur an und
überträgt keine Bewegung.

Wie die FCU Q1 wertet (557 und 558):

- **DI-Betrieb** (Port-Modus 1): Pin 4 (Q1) liegt am NPN-Eingang der FCU, der 1 meldet, wenn der Pin auf 0 V
  liegt. Ab Werk (Gegentakt, hellschaltend) liefert der freie Strahl 24 V, ein Teil im Strahl 0 V: passt.
  NPN schaltet aktiv nach 0 V und meldet deshalb hellschaltend den freien Strahl als „unterbrochen“, PNP zieht
  den Eingang nie nach 0 V. Parameter lassen sich im DI-Betrieb nicht schreiben (0x7001) – wie beim realen
  Master: erst im IO-Link-Betrieb einstellen, dann umschalten.
- **IO-Link-Betrieb** (Port-Modus 3, Voreinstellung): der Master gibt das Prozessdatenbit Q1 weiter, ebenso
  gewertet (Q1 aktiv = Strahl frei bei hellschaltend). Ohne Kommunikation (Port-Fehler, Kabelbruch,
  falsches Gerät) 0 wie ein offener NPN-Eingang.
- Port aus (Modus 0): 0.

Übungen mit echter Wirkung (Quelle 2): Dunkelschaltung → die SPS zählt Lücken statt Teile; Einschalt-
verzögerung von Q1 → kurze Teile werden verlängert, dicht folgende verschmelzen; NPN im DI-Betrieb →
invertiert; Sender aus/Kabelbruch → Anlage steht, Ursache über die Ereignisse finden.

## Neustart der FCU

Wie beim realen Gerät überstehen die Einstellungen einen Neustart: die Parameter des Sensors (auch Teach-Werte
und Tags), Seriennummer und Gerätetyp, die Stellung des Drehschalters sowie Port-Konfiguration und
Data-Storage-Kopie des Masters. Sie liegen im gemeinsamen Einstellungsspeicher (`src/settings_store.hpp`,
NVS-Schlüssel `iolsens.params`) und werden 2 s nach der letzten Änderung vom Log-Thread geschrieben. Eine
Firmware mit anderem Parameterlayout verwirft den Datensatz (Werkseinstellung). Die Szene (Band, Objekte,
Verschmutzung, Fehler) und die Quelle von Lichtschranke 1 beginnen nach jedem Start mit der Voreinstellung.

## Übungen (Auswahl)

- Teach-in per Taste (1..3 s) und per Systemkommando, Qualität des Teach (Index 114) vergleichen.
- Hell-/Dunkelschaltung: Drehschalter L/D gegen Parameter 61.1 (Fehler 0x8021 bei Schalter ≠ M).
- Transparente Objekte (Acryl, Folie): Einpunkt-Teach versagt, Zweipunkt-Teach oder Teach-Empfindlichkeit
  „transparent“ (Index 80) hilft.
- Zeitfunktionen: kurze flache Teile mit Ausschaltverzögerung oder Impuls sicher erfassen.
- Verschmutzung: Funktionsreserve sinkt, Ereignis 0x8C40, Device Status „Wartung“, Reinigen.
- Gerätetausch mit Data Storage, Validierung „identisch“, falsches Gerät (andere Device-ID, Ereignis 0x1803).

## Prototyp und Tests

- Browser-Prototyp mit Referenzmodell: Projektordner `io-link-sensor/` (`quelle/src/model.js`).
- Host-Test des Gerätemodells: `tests/host/iolink_sensor_test.cpp` (gleiche Szenarien wie der Prototyp).
