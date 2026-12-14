# Wägetransmitter WT-40 (Lehrgerät, in der FCU eingebettet)

Status: **Entwurf zur Prüfung**. Logik in TypeScript und C++ gegen gemeinsame
Szenarien getestet; die Firmware ist noch nicht mit GCC 16 und dem Registergenerator gebaut.

Die Wägezelle A der FCU (HX711, Register 220 `ScaleAWeight`) wird als industrieller Hutschienen-Wägetransmitter
nachgebildet. Das simulierte Gerät läuft **in der Firmware** (`src/features/weighing/`), ohne externe
Kommunikation. Sein Registerblock **400–499** bildet die öffentliche Modbus-Registerkarte des Vorbilds nach.
Der Web-Workspace „Wägetransmitter“ (`/waage`) zeigt das Gerät in 3D (`web/src/core/3d`, wie RoArm) mit Anzeige und Tasten,
dazu eine Konfigurationssoftware. Beide bedienen das Gerät **nur über diese Register**, so wie Bedienfeld und
PC-Werkzeug ein echtes Gerät bedienen.

## 1. Vorbild

| Kriterium | Laumas TLB4 | Siemens SIWAREX WP231 | HBM/HBK PW15iA / WTX |
|---|---|---|---|
| Bedienung am Gerät | 6-stellige Anzeige, 4 Tasten, Menübaum beschrieben | keine Tasten/Anzeige (nur TIA/Webserver) | teils nur Software |
| Modbus-Registerkarte | vollständig öffentlich (CMDR 40006, SR1 40007, Befehle 7/8/9/99/100/101 …) | über S7-Datensätze | teils |
| Kalibrierung | theoretisch (mV/V) **und** mit Gewicht | beides | beides |
| Filter, Stillstand, Grenzwerte | Filter 0–9, Stillstand, 3 Grenzwerte mit Hysterese, Analogausgang | ja | ja |

**Entscheidung: Laumas TLB4.** Es ist das einzige der drei, bei dem Tastenbedienung, Menü und Modbus-Karte
gleichermaßen öffentlich beschrieben sind. Das deckt alle Lernziele ab. Gerät und Software heißen „WT-40“
und „WT-Konfigurator“, ohne Logos oder Markennamen. Die Texte sind eigene Formulierungen.

## 2. Registerblock 400–499

FCU-Adresse = 400 + (Registernummer des Vorbilds − 40001). Lesbare Werte sind Input-Register (FC04),
schreibbare sind Holding-Register (FC03/06/16). Beim Vorbild ist alles Holding. 32-Bit-Werte stehen mit dem
High-Word zuerst. Brutto und Netto sind Beträge, ihr Vorzeichen steht in SR1 (Bit 7/8). Kommastellen ergeben
sich aus dem Ziffernschritt.

| Adresse | Vorbild | Art | Inhalt |
|---|---|---|---|
| 400, 401, 404 | 40001 … | In | Firmware-Version, Gerätetyp, Programmtyp |
| 405 | 40006 CMDR | Hold | Befehl. Die FCU setzt ihn nach Ausführung auf 0 und das Ergebnis steht in 420. |
| 406 | 40007 SR1 | In | Status: 0 Zellenfehler, 1 A/D-Fehler, 2 > Höchstlast + 9 d, 3 > 110 %, 7/8 Vorzeichen, 10 Netto, 11 Stillstand, 12 Nullpunkt, 15 Fühlerleitung |
| 407/409 | 40008/40010 | In | Brutto/Netto (Betrag, 32 Bit) |
| 413 | 40014 | In | Einheit (High-Byte) / Ziffernschritt (Low-Byte) |
| 416 / 417 | 40017 / 40018 | In / Hold | Eingänge / Ausgänge (fernbediente Ausgänge schreibbar) |
| 418–423 | 40019 … | Hold | Grenzwerte 1–3 |
| 438–443 | 40039 … | Hold | Hysteresen 1–3 |
| 450 | 40051 R1/W1 | Hold | Austauschregister für Befehle 65xx (ungerade Codes schreiben aus 450, gerade lesen nach 450, z. B. 6503/6504 Kennwert) |
| 452 | – | Hold | Simulierter A/D-Wert (wenn die Signalquelle 498 = 1 ist) |
| 464 | 40065 CALW | Hold | Kalibriergewicht für Befehl 101 |
| 466 / 468 | 40067 / 40069 | Hold | Analogausgang: Gewicht bei Anfang / Ende |
| 472 | 40073 PT | Hold | Tara-Vorgabe (Befehl 130) |
| 474–499 | – | Hold | Einstellungen direkt: Nennlast, Kennwert (mV/V × 100 000), Ziffernschritt, Einheit, Höchstlast, Filter, Stillstand, Nullstellbereich, Nachführung, Einschalt-Null, Unterlast, Ausgänge 1–3, Eingänge, Analog, Eingangsklemmen, Signalquelle, Fehlersimulation |
| 420–439 | – | In | Diagnose: Befehlsergebnis, erweiterter Status, A/D-Wert, Signal mV/V, Kalibrierung (Null/Spanne), Analogwert, Brutto/Netto mit Vorzeichen, Nullstellung, Tara |

Befehle: 7 Tarieren, 8 Nullstellen, 9 Tara löschen, 99 Speichern (SD, `/WT/WT40.BIN`), 100 Nullpunkt
kalibrieren, 101 mit Gewicht kalibrieren, 104 Kalibrierung verwerfen, 130 Tara-Vorgabe, 65xx Austausch.
Die Befehle 7, 8, 100 und 101 warten bis zu 3 s auf Stillstand. Ergebnis in 420: 0 ausgeführt, 1 läuft,
2 kein Stillstand, 3 außerhalb des Bereichs, 4 Störung, 5 Kalibrierung abgelehnt, 6 unbekannt, 7 Wert
ungültig, 8 Speichern fehlgeschlagen.

Ein ungültiger Schreibwert wird abgewiesen: Die FCU stellt den alten Wert wieder her. Kalibrierungen werden
automatisch gespeichert, andere Einstellungen erst mit Befehl 99. Das Bit „nicht gespeichert“ in 421 zeigt das an.

## 3. Bedienung am Gerät

Die Tasten sind →0← (Esc), T (◄), B/N (▲) und ↵. Ein langer Druck dauert 2 s. →0← und ↵ zusammen öffnen
das Setup.

- Wiegen: →0← stellt Null, T tariert, lang gedrückt löscht T die Tara. B/N schaltet Brutto/Netto, lang
  gedrückt zeigt es den mV/V-Test. ↵ öffnet die Grenzwerte.
- Setup: `CALib` (FS, SEnS, diV, Unit, ZEro, rEAL, tHEor), `FiLtEr`, `StAbiL`, `ZEr-P`, `LiMit`, `OUtPut`,
  `InPut`, `AnALoG`, `tESt`, `inFo`, `StorE`. Werte werden ziffernweise eingegeben (◄ wählt die Stelle,
  ▲ erhöht die Ziffer).
- Anzeigen: `ErCEL` Zellenfehler, `ErAd` A/D-Fehler, `OL` Überlast, `UL` Unterlast, `-Con-` keine Verbindung
  zur FCU.

Tastatur im Browser: Esc, ←, ↑, Enter. Die Taste S öffnet das Setup.

## 4. Simulation

Die **Signalquelle** steht in Register 498. Bei 0 kommt das Signal von der echten Wägezelle A der FCU. Bei 1
rechnet der Web-Workspace eine Waage (`wt-plant.ts`) und schreibt ihren A/D-Wert zehnmal je Sekunde in
Register 452. Die simulierte Waage hat:

- eine Wägezelle 1 kg mit Typenschild 1,0 ± 0,1 mV/V; die wahren Werte weichen davon ab;
- eine Plattform von 186 g;
- Prüfgewichte (50 g bis 1 kg) und ein Werkstück;
- Eigenschwingung bei 7,5 Hz, Bodenschwingung, Rauschen und Drift;
- Kraftnebenschluss;
- über 150 % eine bleibende Verformung, danach lässt sich die Zelle tauschen.

Die **Fehlersimulation** in Register 499 wirkt in der Firmware: Bit 1 Speisung/Fühler offen, 2 Signal offen,
4 Kurzschluss, 8 verpolt. **Eingangsklemmen** (Register 497) simulieren IN1 und IN2.

## 5. Dateien

- `schema/register_map/WeighingTransmitter.cs`: Registerdefinition
- `src/features/weighing/weighing_transmitter.hpp`: Transmitter-Logik, rein und ohne Hardware
- `src/features/weighing/weighing.cpp`: Register, SD-Speicherung, Aufruf in `io.cpp`
- `tests/host/weighing_transmitter_test.cpp` und `web/src/workspaces/scale/wt-core.test.ts`: dieselben
  Szenarien `web/src/workspaces/scale/wt-scenarios.txt` für C++ und TypeScript
- `web/src/workspaces/scale/`:
  - `wt-core.ts`: Zwilling der C++-Logik für die Offline-Simulation
  - `wt-sim-backend.ts`: Backend der Offline-Simulation (Zwilling und Strecke); nur die Offline-Einzeldatei
    bündelt es, die FCU-Web-App liest die Register der Firmware
  - `wt-panel.ts`: Tasten und Menü
  - `wt-3d.ts`: 3D-Ansicht
  - `wt-software.ts`: Konfigurator
  - `wt-ui.ts`: Zusammenbau
  - `scale-app.ts`: Workspace
  - `wt-standalone.ts`: Offline-Einzeldatei
- `web/src/core/3d/scene-renderer.ts`: `createTexturedQuad` für die bedruckte Front

Die Offline-Einzeldatei wird mit esbuild gebaut, als IIFE mit eingebettetem CSS in eine HTML-Datei
(ca. 140 KiB). Sie läuft ohne FCU und speichert Einstellungen und Kalibrierung im `localStorage`.

## 6. Übungen (Vorschlag)

1. **Theoretisch kalibrieren:** Typenschild-Kennwert eintragen, Nullpunkt kalibrieren, 500 g auflegen. Wie
   groß ist die Abweichung, und warum?
2. **Mit Gewicht kalibrieren:** Mit 500 g kalibrieren und mit 200 g + 50 g prüfen. Was zeigt
   „Kraftnebenschluss“ ab 350 g?
3. **Tara und Nullstellen:** Behälter (Werkstück) tarieren, dann den Nullstellbereich überschreiten.
4. **Filter und Stillstand:** Bodenschwingung einschalten. Filter 0 und Filter 9 im Trend vergleichen und
   den Stillstand einstellen, sodass Tarieren noch geht.
5. **Grenzwerte:** OUT1 als Grob- und OUT2 als Feinstrom (Dosieren) einstellen, mit Hysterese und
   Verzögerung. Die Signalsäule beobachten.
6. **Störungen:** Jede Fehlersimulation am Gerät und in der Diagnose erkennen. Überlast über 150 %, danach
   Nullpunkt prüfen und die Zelle tauschen.
7. **Feldbus:** Mit Modbus-Werkzeug oder IEC-61131-Programm über 405, 406, 407 und 464 tarieren und
   kalibrieren, ohne Web-Oberfläche.

## 7. Offene Punkte

- Die Firmware ist in der Cloud nicht gebaut (GCC 16, Registergenerator in `rto5s/tools/builder`). Die reine Logik
  ist per Host-Test geprüft, `weighing.cpp` nur gegen nachgebildete Generator-Header.
- `docs/generated/modbus-registers.md` enthält den Block 400–499 erst nach dem nächsten Generatorlauf.
- Die neuen Register können die OPC-UA-NodeIds verschieben. Das ist zu prüfen.

Der Workspace liest nur den Block 400–499 beider Tabellen, mit einer Anfrage alle 200 ms
(`GetRegistersRequest` mit Start 400 und Anzahl 100, `wt-ws-backend.ts`).
