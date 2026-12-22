# RoArm-M3: Servos in Betrieb nehmen

Web-Seite **RoArm-Servos** (`/roarm-servos`, Gruppe Anlage, ab Rolle Programmierer;
`web/src/workspaces/roarm/servo-setup-app.ts`). Firmware: WebSocket-Nachrichten `roarm.Servo*`
(`schema/best_binary_buffers/roarm.cs`), ausgeführt im I/O-Thread (`src/features/roarm/roarm.cpp`),
Busprotokoll im Treiber `rto5s/include/rtos/devices/feetech_sts.hpp`.

## IDs der Arm-Servos

Die Firmware (RoArm Teach, Missionen, IEC-Bausteine) spricht genau diese IDs an (`servo_ids` und
`servo_positions()` in `src/features/roarm/roarm.cpp`, wie in der Waveshare-Referenzfirmware des RoArm-M3).
Die Seite zeigt dieselbe Tabelle (`ARM_SERVOS` in `web/src/workspaces/roarm/servo-setup-model.ts`).

| ID | Gelenk | Bedeutung |
|---|---|---|
| 11 | Basis | Drehung um die senkrechte Achse, Richtung invertiert, ±180° |
| 12 | Schulter | antreibender Schulterservo, ±90° |
| 13 | Schulter (gespiegelt) | zweiter Schulterservo, bekommt den negierten Winkel von 12 |
| 14 | Ellbogen | Servostellung 1024 bis 3071 (0° = 1024) |
| 15 | Handgelenk | Neigung (Pitch), ±90° |
| 16 | Roll | Drehung der Hand, Richtung invertiert, ±180° |
| 17 | Greifer | Öffnung, Servostellung 700 bis 3396 |

Servostellung: 0 bis 4095 pro Umdrehung, Mitte 2048 (2047 in der Firmware). Neue Feetech-STS-Servos haben
ab Werk die ID 1.

## Ablauf

1. **Arm-Servos prüfen**: antworten 11 bis 17? Sonst **Bus scannen** (alle IDs 0 bis 253, ca. 2 s).
2. Neue Servos **einzeln** anschließen (zwei Servos mit derselben ID stören sich), in der Tabelle wählen,
   unter *Neue ID* das Gelenk wählen, **ID setzen**. Eine ID, die am Bus schon antwortet, lehnt die Seite ab.
3. **Kommunikationstest**: 100 Pings an den gewählten Servo, Antwortquote und Umlaufzeit (min/Ø/max).
4. Servo abfragen: Live-Werte (Position, Drehzahl, Last, Strom, Spannung, Temperatur, Fehlerbits),
   Firmware-Version, ganze Speichertabelle (hex).
5. Konfigurieren: Winkelgrenzen, Spannungs- und Temperaturgrenzen, Drehmoment, PID, Mittenkorrektur,
   Betriebsart (EEPROM: die Firmware entsperrt es für den Schreibzugriff und sperrt es danach wieder);
   Drehmoment an/aus, **Mitte setzen** (die jetzige Stellung wird 2048), Position anfahren.
6. Seite verlassen oder **Beenden**: der Arm-Betrieb läuft wieder.

## Servicebetrieb

Jede Servo-Anfrage der Seite startet oder verlängert den Servicebetrieb: die Firmware sendet keine
Stellungen an den Arm und fragt keine Rückmeldungen ab, Teach wird abgelehnt, ein Missionsstart meldet
in `RoArmMissionControl` **-4**. Abgelehnt (Busy) wird die Inbetriebnahme, solange eine Mission läuft oder
das IEC-Programm Steuerquelle ist. Der Servicebetrieb endet mit *Beenden*, beim Verlassen der Seite oder
10 s nach der letzten Anfrage; danach sucht die Firmware die Servos 11 bis 17 neu (kein Neustart nötig)
und der Arm fährt in die Stellung von vor der Inbetriebnahme.
