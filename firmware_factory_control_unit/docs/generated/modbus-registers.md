<!-- GENERIERT von UniversalRegisterAccess -- nicht von Hand editieren. Aenderungen gehoeren in die jeweilige Schema-*.cs-Datei, anschliessend die Codegenerierung erneut ausfuehren. -->

# Modbus-Register

Input-Register (nur lesen): Funktionscode 04. Holding-Register (lesen/schreiben): Funktionscodes 03/06/16. Adressen sind 0-basiert (PDU-Adresse). Mehrwort-Werte belegen aufeinanderfolgende Register[^byteorder].

| Bank | Anzahl Register-Definitionen | Adressbereich |
|---|---|---|
| Input | 87 | 0..318 |
| Holding | 77 | 20..361 |

## Nach Gruppe

### CAN-Bus

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `can_tx_count` | Input (R) | 50..51 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5000 | Gesendete CAN-Frames |
| `can_rx_count` | Input (R) | 52..53 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5001 | Empfangene CAN-Frames |
| `can_error_count` | Input (R) | 54..55 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5002 | CAN-Fehlerzaehler |
| `can_last_error` | Input (R) | 56 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5003 | Letzter CAN-Fehlercode |
| `can_bus_state` | Input (R) | 57 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5004 | CAN-Bus-Zustand |

### Farbsensor

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `color_clear` | Input (R) | 160 | 1 | uint16 |  |  |  | decimal | I2C_1 (IRQ Rev1 PH0, Rev2 PH1) | ns=1;i=5005 | Farbsensor TCS34725, Clear-Kanal |
| `color_red` | Input (R) | 161 | 1 | uint16 |  |  |  | decimal | I2C_1 (IRQ Rev1 PH0, Rev2 PH1) | ns=1;i=5006 | Farbsensor TCS34725, Rot-Kanal |
| `color_green` | Input (R) | 162 | 1 | uint16 |  |  |  | decimal | I2C_1 (IRQ Rev1 PH0, Rev2 PH1) | ns=1;i=5007 | Farbsensor TCS34725, Gruen-Kanal |
| `color_blue` | Input (R) | 163 | 1 | uint16 |  |  |  | decimal | I2C_1 (IRQ Rev1 PH0, Rev2 PH1) | ns=1;i=5008 | Farbsensor TCS34725, Blau-Kanal |

### Diagnostik

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `health_state` | Input (R) | 0 | 1 | Bitfeld (HealthBits) |  |  |  | binary |  | ns=1;i=5009 | Health-Bitfeld (siehe HealthBits) |
| `chip_id` | Input (R) | 1..6 | 6 | Struct (Uid96)[^byteorder] |  |  |  | hex |  | ns=1;i=5010 | 96-Bit Chip-UID |
| `fw_version_major` | Input (R) | 7 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5011 | Firmware-Version Major |
| `fw_version_minor` | Input (R) | 8 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5012 | Firmware-Version Minor |
| `fw_version_patch` | Input (R) | 9 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5013 | Firmware-Version Patch |
| `timer_tick` | Input (R) | 10 | 1 | uint16 | ticks |  |  | decimal |  | ns=1;i=5014 | Freilaufender Systick-Zaehler, Ueberlauf nach 65535 |
| `cpu_temperature_c` | Input (R) | 12 | 1 | int16 | C |  |  | decimal |  | ns=1;i=5015 | Chip-Temperatur (interner DTS-Sensor, RM0481 Kap. 29, werksseitig je Chip kalibriert) |

### Ethernet

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `eth_link_status` | Input (R) | 80 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5016 | 0 = down, 1 = up |
| `eth_link_speed` | Input (R) | 81 | 1 | uint16 | Mbit/s |  |  | decimal |  | ns=1;i=5017 | Verbindungsgeschwindigkeit (0 = kein Link) |
| `eth_link_duplex` | Input (R) | 82 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5018 | 0=half, 1=full |
| `eth_tx_count` | Input (R) | 83..84 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5019 | Gesendete Ethernet-Frames |
| `eth_rx_count` | Input (R) | 85..86 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5020 | Empfangene Ethernet-Frames |
| `eth_error_count` | Input (R) | 87..88 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5021 | Ethernet-Fehlerzaehler |
| `eth_last_error` | Input (R) | 89 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5022 | Letzter Ethernet/PHY-Fehlercode |

### EtherCAT

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ecat_al_status` | Input (R) | 90 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5023 | AL-Status: 1 INIT, 2 PRE-OP, 4 SAFE-OP, 8 OP; Bit 4 (0x10) Fehler angezeigt; 0 = kein ESC |
| `ecat_al_status_code` | Input (R) | 91 | 1 | uint16 |  |  |  | status |  | ns=1;i=5024 | AL-Statuscode (ETG.1000.6), 0 = kein Fehler |
| `ecat_dl_status` | Input (R) | 92 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5025 | DL-Status: Bit 0 PDI betriebsbereit, Bit 4/5 Link Port 0/1, Bit 9/11 Kommunikation Port 0/1 |
| `ecat_station_address` | Input (R) | 93 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5026 | Vom Master vergebene Stationsadresse |
| `ecat_rx_errors` | Input (R) | 94 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5027 | Empfangsfehler beider Ports (ungueltige Frames, RX-Fehler, weitergeleitete Fehler), saettigend |
| `ecat_lost_links` | Input (R) | 95 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5028 | Link-Verluste beider Ports, saettigend |

### FU-20 Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `fu20_enable` | Holding (R/W, Parameter) | 300 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5029 | 0 = Foerderband-PWM (ConveyorPwm) frei wie bisher, 1 = der FU-20 stellt ConveyorPwm aus seiner Drehzahl (Schreibzugriffe auf ConveyorPwm werden dann im naechsten Zyklus ueberschrieben). |
| `fu20_stw1` | Holding (R/W) | 301 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5030 | Steuerwort STW1 (wirkt bei P0700 = 5): Bit 0 EIN/AUS1, 1 kein AUS2, 2 kein AUS3, 3 Betrieb freigeben, 7 Quittieren (Flanke), 8 JOG, 10 Fuehrung durch Feldbus, 11 Reversieren. Ruhewert 047E hex, Start 047F hex. |
| `fu20_hsw` | Holding (R/W) | 302 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5031 | Hauptsollwert HSW (wirkt bei P1000 = 5): 4000 hex (16384) = P2000, negativ = links. |
| `fu20_bop_cmd` | Holding (R/W, Command) | 303 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5032 | Taste am Bedienfeld: 1 EIN, 2 AUS1, 3 AUS2, 4 JOG gedrueckt (alle 500 ms wiederholen), 5 JOG los, 6 Reversieren, 7 Quittieren, 8 Betriebsart HAND/JOG/AUTO, 9/10 MOP +/- 0,1 Hz, 11/12 MOP +/- 1 Hz, 13 Setup verlassen. Die Firmware antwortet mit 0 (ausgefuehrt) oder -1 (abgelehnt). |
| `fu20_di` | Holding (R/W) | 304 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5033 | Simulierte Digitaleingaenge DI1..DI4 (Bit 0..3), Funktion nach P0701..P0704. |
| `fu20_ai1` | Holding (R/W) | 305 | 1 | uint16 | 0,01 V | 0 | 1000 | range |  | ns=1;i=5034 | Simulierter Analogeingang AI1, 0..10 V (0,01 V), 10 V = P1082. |
| `fu20_load_torque` | Holding (R/W, Parameter) | 306 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5035 | Simulierte Last: Lastmoment in Prozent des Motornennmoments (0..200). |
| `fu20_load_inertia` | Holding (R/W, Parameter) | 307 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5036 | Simulierte Last: Schwungmasse als Vielfaches der Motortraegheit (0,1). |
| `fu20_mains` | Holding (R/W, Parameter) | 308 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5037 | Simuliertes Netz: 1 = vorhanden, 0 = ausgefallen (Unterspannung F3). |
| `fu20_pwm_at_rated` | Holding (R/W, Parameter) | 309 | 1 | uint16 | Promille | 0 | 1000 | range |  | ns=1;i=5038 | Tastgrad des Foerderband-MOSFET bei Motornenndrehzahl P0311 (Promille). |
| `fu20_conn_macro` | Holding (R/W, Command) | 360 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5039 | Verschaltungsmakro Cn anwenden (1 BOP, 2 Klemmen+AI1, 3 Festfrequenzen, 11 Feldbus), nur im Stillstand. Antwort 0 oder -1. |
| `fu20_app_macro` | Holding (R/W, Command) | 361 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5040 | Anwendungsmakro AP anwenden (10 Pumpe, 20 Luefter, 30 Foerderband), nur im Stillstand. Antwort 0 oder -1. |

### FU-20 Parameter

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `fu20_p0003` | Holding (R/W, Parameter) | 310 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5041 | P0003 Benutzerzugriffsstufe: Bestimmt, welche Parameter im Parametermenue sichtbar sind. |
| `fu20_p0005` | Holding (R/W, Parameter) | 311 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5042 | P0005 Anzeigeauswahl: Welcher Istwert im Statusbildschirm zuerst angezeigt wird. |
| `fu20_p0010` | Holding (R/W, Parameter) | 312 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5043 | P0010 Inbetriebnahmeparameter: Muss vor dem Start wieder 0 sein. 30 + P0970 = 1 setzt alles zurueck. |
| `fu20_p0100` | Holding (R/W, Parameter) | 313 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5044 | P0100 Europa / Nordamerika: 50/60-Hz-Auswahl; setzt Bemessungsfrequenz und Maximalfrequenz vor. |
| `fu20_p0970` | Holding (R/W, Parameter) | 314 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5045 | P0970 Werkseinstellung laden: Nur wirksam, wenn P0010 = 30. |
| `fu20_p3900` | Holding (R/W, Parameter) | 315 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5046 | P3900 Ende Schnellinbetriebnahme: Schliesst die Schnellinbetriebnahme ab (nur bei P0010 = 1) und berechnet Motor-Ersatzdaten. |
| `fu20_p0304` | Holding (R/W, Parameter) | 316 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5047 | P0304 Motorbemessungsspannung: Typenschild: Nennspannung der gewaehlten Schaltung (Stern/Dreieck). |
| `fu20_p0305` | Holding (R/W, Parameter) | 317 | 1 | uint16 | A |  |  | decimal |  | ns=1;i=5048 | P0305 Motorbemessungsstrom: Typenschild: Nennstrom. Skalierung: Registerwert = Wert x 100. |
| `fu20_p0307` | Holding (R/W, Parameter) | 318 | 1 | uint16 | kW |  |  | decimal |  | ns=1;i=5049 | P0307 Motorbemessungsleistung: Typenschild: mechanische Nennleistung an der Welle. Skalierung: Registerwert = Wert x 100. |
| `fu20_p0308` | Holding (R/W, Parameter) | 319 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5050 | P0308 Motorbemessungs-cos phi: Typenschild: Leistungsfaktor. Skalierung: Registerwert = Wert x 1000. |
| `fu20_p0309` | Holding (R/W, Parameter) | 320 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5051 | P0309 Motorbemessungswirkungsgrad: Typenschild: Wirkungsgrad. Skalierung: Registerwert = Wert x 10. |
| `fu20_p0310` | Holding (R/W, Parameter) | 321 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5052 | P0310 Motorbemessungsfrequenz: Typenschild: Nennfrequenz. Skalierung: Registerwert = Wert x 100. |
| `fu20_p0311` | Holding (R/W, Parameter) | 322 | 1 | uint16 | 1/min |  |  | decimal |  | ns=1;i=5053 | P0311 Motorbemessungsdrehzahl: Typenschild: Nenndrehzahl; daraus folgen Polpaarzahl und Nennschlupf. |
| `fu20_p0335` | Holding (R/W, Parameter) | 323 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5054 | P0335 Motorkuehlung: Eigenbelueftete Motoren kuehlen bei kleiner Drehzahl schlechter (I2t-Modell). |
| `fu20_p0640` | Holding (R/W, Parameter) | 324 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5055 | P0640 Motorueberlastfaktor: Stromgrenze in % von P0305. Wird sie erreicht, greift der Imax-Regler (Warnung A501). Skalierung: Registerwert = Wert x 10. |
| `fu20_p1900` | Holding (R/W, Parameter) | 325 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5056 | P1900 Motordatenidentifikation: Misst beim naechsten Start den Staenderwiderstand (simuliert: 3 s, Warnung A541). |
| `fu20_p0700` | Holding (R/W, Parameter) | 326 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5057 | P0700 Auswahl Befehlsquelle: Woher EIN/AUS und Drehrichtung im AUTO-Betrieb kommen. |
| `fu20_p1000` | Holding (R/W, Parameter) | 327 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5058 | P1000 Auswahl Frequenzsollwert: Woher der Frequenzsollwert im AUTO-Betrieb kommt. |
| `fu20_p1040` | Holding (R/W, Parameter) | 328 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5059 | P1040 Sollwert Motorpotentiometer: Sollwert des MOP (mit Auf/Ab im Statusbildschirm verstellbar). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `fu20_p1031` | Holding (R/W, Parameter) | 329 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5060 | P1031 MOP-Sollwert speichern: 1 = MOP-Sollwert bleibt nach AUS erhalten. |
| `fu20_p1001` | Holding (R/W, Parameter) | 330 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5061 | P1001 Festfrequenz 1: Festfrequenz 1 (DI2 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `fu20_p1002` | Holding (R/W, Parameter) | 331 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5062 | P1002 Festfrequenz 2: Festfrequenz 2 (DI3 bei Makro Cn003). Mehrere aktiv: Summe. Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `fu20_p1003` | Holding (R/W, Parameter) | 332 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5063 | P1003 Festfrequenz 3: Festfrequenz 3 (DI4 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `fu20_p1058` | Holding (R/W, Parameter) | 333 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5064 | P1058 JOG-Frequenz: Tippfrequenz im JOG-Betrieb. Skalierung: Registerwert = Wert x 100. |
| `fu20_p1060` | Holding (R/W, Parameter) | 334 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5065 | P1060 JOG-Hochlaufzeit: Rampe im JOG-Betrieb (bezogen auf P1082). Skalierung: Registerwert = Wert x 100. |
| `fu20_p1080` | Holding (R/W, Parameter) | 335 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5066 | P1080 Minimalfrequenz: Kleinste Frequenz im Betrieb, unabhaengig vom Sollwert. Skalierung: Registerwert = Wert x 100. |
| `fu20_p1082` | Holding (R/W, Parameter) | 336 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5067 | P1082 Maximalfrequenz: Groesste Frequenz; Bezug fuer die Rampenzeiten und den Analogeingang. Skalierung: Registerwert = Wert x 100. |
| `fu20_p2000` | Holding (R/W, Parameter) | 337 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5068 | P2000 Bezugsfrequenz: Feldbus-Hauptsollwert 4000 hex (16384) entspricht dieser Frequenz. Skalierung: Registerwert = Wert x 100. |
| `fu20_p1110` | Holding (R/W, Parameter) | 338 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5069 | P1110 Negativen Sollwert sperren: 1 = Reversieren gesperrt (z. B. Foerderband nur vorwaerts). |
| `fu20_p1120` | Holding (R/W, Parameter) | 339 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5070 | P1120 Hochlaufzeit: Zeit von 0 Hz bis P1082 (Maximalfrequenz), ohne Verrundung. Skalierung: Registerwert = Wert x 100. |
| `fu20_p1121` | Holding (R/W, Parameter) | 340 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5071 | P1121 Ruecklaufzeit: Zeit von P1082 bis 0 Hz bei AUS1. Skalierung: Registerwert = Wert x 100. |
| `fu20_p1130` | Holding (R/W, Parameter) | 341 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5072 | P1130 Verrundungszeit (vereinfacht): S-Kurve: Zeit, in der die Beschleunigung auf- bzw. abgebaut wird (hier eine gemeinsame Zeit fuer alle vier Ecken). Skalierung: Registerwert = Wert x 100. |
| `fu20_p1135` | Holding (R/W, Parameter) | 342 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5073 | P1135 AUS3-Ruecklaufzeit: Schnellhalt-Rampe. Skalierung: Registerwert = Wert x 100. |
| `fu20_p1300` | Holding (R/W, Parameter) | 343 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5074 | P1300 Steuerungs-/Regelungsart: Form der Spannungs-Frequenz-Kennlinie. Quadratisch fuer Luefter/Pumpen, linear fuer Foerderbaender. |
| `fu20_p1310` | Holding (R/W, Parameter) | 344 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5075 | P1310 Spannungsanhebung (Boost) dauernd: Zusaetzliche Spannung bei kleinen Frequenzen gegen Staenderwiderstand. Skalierung: Registerwert = Wert x 10. |
| `fu20_p1312` | Holding (R/W, Parameter) | 345 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5076 | P1312 Anfahr-Boost: Zusaetzliche Anhebung nur beim Beschleunigen - hilft bei Losbrechmoment (Foerderband). Skalierung: Registerwert = Wert x 10. |
| `fu20_p1800` | Holding (R/W, Parameter) | 346 | 1 | uint16 | kHz |  |  | decimal |  | ns=1;i=5077 | P1800 Pulsfrequenz: Schaltfrequenz der IGBTs: hoeher = leiser, aber mehr Verluste. |
| `fu20_p1240` | Holding (R/W, Parameter) | 347 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5078 | P1240 Konfiguration Vdc-Regler: Verlaengert die Ruecklauframpe automatisch, bevor Ueberspannung (F2) auftritt (Warnung A502). |
| `fu20_p0701` | Holding (R/W, Parameter) | 348 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5079 | P0701 Funktion DI1: Funktion von Digitaleingang 1. |
| `fu20_p0702` | Holding (R/W, Parameter) | 349 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5080 | P0702 Funktion DI2: Funktion von Digitaleingang 2. |
| `fu20_p0703` | Holding (R/W, Parameter) | 350 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5081 | P0703 Funktion DI3: Funktion von Digitaleingang 3. |
| `fu20_p0704` | Holding (R/W, Parameter) | 351 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5082 | P0704 Funktion DI4: Funktion von Digitaleingang 4. |
| `fu20_p0731` | Holding (R/W, Parameter) | 352 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5083 | P0731 Funktion Relaisausgang DO1: Was der Relaisausgang meldet. |

### FU-20 Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `fu20_zsw1` | Input (R) | 300 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5084 | Zustandswort ZSW1 (r0052): Bit 0 einschaltbereit, 1 betriebsbereit, 2 Betrieb, 3 Stoerung, 4 kein AUS2, 5 kein AUS3, 6 Einschaltsperre, 7 Warnung, 8 Soll = Ist, 9 Fuehrung gefordert, 10 Maximalfrequenz erreicht, 11 Stromgrenze, 14 Motor dreht rechts. |
| `fu20_hiw` | Input (R) | 301 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5085 | Hauptistwert HIW, normiert wie Fu20Hsw (4000 hex = P2000). |
| `fu20_state` | Input (R) | 302 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5086 | Bit 0..1 Betriebsart (0 AUTO, 1 HAND, 2 JOG), 2..3 AUS-Art (0 keine, 1 AUS1, 2 AUS2, 3 AUS3), 4..5 Befehlsquelle (0 Bedienfeld, 1 Klemmen, 2 Feldbus), 8 Impulse frei, 9 Bedienfeld reversiert. |
| `fu20_fault` | Input (R) | 303 | 1 | uint16 |  |  |  | status |  | ns=1;i=5087 | Aktive Stoerung F-Nummer (1 Ueberstrom, 2 Ueberspannung, 3 Unterspannung, 11 Motor I2t), 0 = keine. |
| `fu20_warning` | Input (R) | 304 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5088 | Aktive Warnung A-Nummer (501, 502, 511, 541; die erste), 0 = keine. |
| `fu20_warning_bits` | Input (R) | 305 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5089 | Alle aktiven Warnungen: Bit 0 A501, 1 A502, 2 A511, 3 A541. |
| `fu20_r0947` | Input (R) | 306 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5090 | r0947 letzte Stoerung. |
| `fu20_r0020` | Input (R) | 307 | 1 | int16 | 0,01 Hz |  |  | decimal |  | ns=1;i=5091 | r0020 Frequenzsollwert vor dem Hochlaufgeber (0,01 Hz). |
| `fu20_r0021` | Input (R) | 308 | 1 | int16 | 0,01 Hz |  |  | decimal |  | ns=1;i=5092 | r0021 Istfrequenz (0,01 Hz). |
| `fu20_r0022` | Input (R) | 309 | 1 | int16 | 1/min |  |  | decimal |  | ns=1;i=5093 | r0022 Drehzahl. |
| `fu20_r0025` | Input (R) | 310 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5094 | r0025 Ausgangsspannung. |
| `fu20_r0026` | Input (R) | 311 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5095 | r0026 Zwischenkreisspannung. |
| `fu20_r0027` | Input (R) | 312 | 1 | uint16 | 0,01 A |  |  | decimal |  | ns=1;i=5096 | r0027 Ausgangsstrom (0,01 A). |
| `fu20_r0031` | Input (R) | 313 | 1 | int16 | 0,01 Nm |  |  | decimal |  | ns=1;i=5097 | r0031 Drehmoment (0,01 Nm). |
| `fu20_r0032` | Input (R) | 314 | 1 | int16 | W |  |  | decimal |  | ns=1;i=5098 | r0032 Wirkleistung. |
| `fu20_r0034` | Input (R) | 315 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5099 | r0034 Motorauslastung I2t (100 = Warnung A511, 110 = Stoerung F11). |
| `fu20_ident_remaining` | Input (R) | 316 | 1 | uint16 | 0,1 s |  |  | decimal |  | ns=1;i=5100 | Restzeit der Motordatenidentifikation (0,1 s). |
| `fu20_param_error` | Input (R) | 317 | 1 | uint16 |  |  |  | status |  | ns=1;i=5101 | Letzter abgelehnter Parameterzugriff: 1 Wertebereich, 2 kein Auswahlwert, 3 nur bei P0010 = 1, 4 nur im Stillstand, 5 ohne Wirkung (P0970/P3900). |
| `fu20_param_error_par` | Input (R) | 318 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5102 | Nummer des zuletzt abgelehnten Parameters (z. B. 1120). |

### Digitaleingaenge

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `gpio1` | Input (R) | 185 | 1 | uint16 |  |  |  | bool | Rev3 PE2 | ns=1;i=5103 | GPIO 1 (J30), binaerer Eingang, aktiv=HIGH (interner Pull-down) -- nur Hardware-Revision 3 |
| `gpio2` | Input (R) | 186 | 1 | uint16 |  |  |  | bool | Rev3 PE3 | ns=1;i=5104 | GPIO 2 (J31), binaerer Eingang, aktiv=HIGH (interner Pull-down) -- nur Hardware-Revision 3 |

### Lichtschranken

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `lightbarrier1` | Input (R) | 180 | 1 | uint16 |  |  |  | bool | Rev1 PC6, Rev2 PC7 | ns=1;i=5105 | Lichtschranke 1 (NPN, aktiv=LOW) |
| `lightbarrier2` | Input (R) | 181 | 1 | uint16 |  |  |  | bool | Rev1 PC7, Rev2 PC8 | ns=1;i=5106 | Lichtschranke 2 (NPN, aktiv=LOW) |
| `lightbarrier3` | Input (R) | 182 | 1 | uint16 |  |  |  | bool | Rev1 PC8 | ns=1;i=5107 | Lichtschranke 3 (NPN, aktiv=LOW) -- nur Hardware-Revision 1 |

### Malibotti Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `malibotti_mission_control` | Holding (R/W, Command) | 111 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5108 | Mission-Start/-Status wie RoArmMissionControl: >0 = Mission mit dieser Nummer starten bzw. sie laeuft, 0 = Leerlauf/letzter Lauf erfolgreich, <0 = Leerlauf/letzter Lauf mit Fehlercode -Wert (-1 Roboter antwortet nicht, -2 Mission unbekannt, -3 abgebrochen, sonst Fehler des Roboters). Ein Schreiben wird nur angenommen, wenn der Wert <=0 ist; waehrend einer Mission schreibt die Firmware die laufende Nummer zurueck. Nur Hardware-Revision 3 (USART6, J16). |

### Malibotti Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `malibotti_status` | Input (R) | 260 | 1 | Bitfeld (MalibottiStatusBits) |  |  |  | binary |  | ns=1;i=5109 | Status-Bitfeld (siehe MalibottiStatusBits) |
| `malibotti_active_mission` | Input (R) | 261 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5110 | Die Mission, die der Roboter gerade abarbeitet (0: keine) |

### Motor-PWM

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `conveyor_pwm` | Holding (R/W) | 40 | 1 | uint16 | Promille | 0 | 1000 | range | TIM4_CH3/PD14 | ns=1;i=5111 | Foerderband-Motor Duty |
| `compressor_pwm` | Holding (R/W) | 41 | 1 | uint16 | Promille | 0 | 1000 | range | TIM4_CH4/PD15 | ns=1;i=5112 | Kompressor-Motor Duty |

### Stromversorgung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `pwr_bus_voltage_mv` | Input (R) | 110 | 1 | uint16 | mV |  |  | decimal | I2C_4 | ns=1;i=5113 | Busspannung (INA226, 2 mOhm Shunt) |
| `pwr_shunt_voltage_uv` | Input (R) | 111 | 1 | int16 | uV |  |  | decimal | I2C_4 | ns=1;i=5114 | Shunt-Spannung (INA226, 2 mOhm Shunt) |
| `pwr_current_ma` | Input (R) | 112 | 1 | int16 | mA |  |  | decimal | I2C_4 | ns=1;i=5115 | Stromaufnahme (INA226, 2 mOhm Shunt) |
| `pwr_power_mw` | Input (R) | 113 | 1 | uint16 | mW |  |  | decimal | I2C_4 | ns=1;i=5116 | Leistungsaufnahme (INA226) |
| `pwr_pd_voltage_mv` | Input (R) | 114 | 1 | uint16 | mV |  |  | decimal |  | ns=1;i=5117 | Aktiv ausgehandelte USB-PD-Spannung, PDSink::activeVoltage |
| `pwr_pd_current_ma` | Input (R) | 115 | 1 | uint16 | mA |  |  | decimal |  | ns=1;i=5118 | Aktiv ausgehandelter USB-PD-Maximalstrom, PDSink::activeCurrent |
| `pwr_pd_status` | Input (R) | 116 | 1 | uint16 |  |  |  | status |  | ns=1;i=5119 | 0 = verbunden und Spannung eingestellt, 1 = verbunden aber Spannung nicht einstellbar, 2 = kein USB-PD-Netzteil erkannt |
| `pwr_status` | Input (R) | 117 | 1 | uint16 |  |  |  | status | I2C_4 | ns=1;i=5120 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = INA226 nicht erkannt/Init fehlgeschlagen) |
| `pwr_pd_protocol` | Input (R) | 118 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5121 | USB-Ladeprotokoll (Bitfeld wie CH224Q-Register 0x09): Bit0 BC, Bit1 QC2, Bit2 QC3, Bit3 PD, Bit4 EPR ausgehandelt; Bit5 Netzteil bietet EPR, Bit6 bietet AVS (Revision 3: CH224Q ueber I2C; Revision 1: nur Bit3 vom eigenen USB-PD-Sink; Revision 2: 0) |

### Drucksensor

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `pressure_raw` | Input (R) | 200 | 1 | uint16 |  |  |  | decimal | PA4 | ns=1;i=5122 | Analoger Drucksensor, Rohwert (ADC1 CH10) |

### RoArm-M3 Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ro_arm_mission_control` | Holding (R/W, Command) | 110 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5123 | Mission-Start/-Status: >0 = Mission mit diesem Index laeuft, 0 = Leerlauf/letzter Lauf erfolgreich, <0 = Leerlauf/letzter Lauf mit Fehlercode -Wert. Ein Schreiben durch den Client wird nur uebernommen, wenn der aktuelle Wert <=0 ist; versucht ein Client waehrend einer laufenden Mission zu ueberschreiben, schreibt die Firmware im naechsten Zyklus (<=50ms) den tatsaechlich laufenden Index zurueck (siehe RoArmSetupAndLoop::Loop()). |

### RoArm-M3 Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `status` | Input (R) | 250 | 1 | Bitfeld (RoArmStatusBits) |  |  |  | binary |  | ns=1;i=5124 | Status-Bitfeld (siehe RoArmStatusBits) |
| `ro_arm_active_mission` | Input (R) | 251 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5125 | Spiegel von RoArmMissionControl fuer lesende OPC-UA-/Modbus-Clients |
| `ro_arm_joint1_angle_centi_deg` | Input (R) | 252 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5126 | Aktueller Winkel Gelenk 1 (Base) |
| `ro_arm_joint2_angle_centi_deg` | Input (R) | 253 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5127 | Aktueller Winkel Gelenk 2 (Shoulder) |
| `ro_arm_joint3_angle_centi_deg` | Input (R) | 254 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5128 | Aktueller Winkel Gelenk 3 (Elbow) |
| `ro_arm_joint4_angle_centi_deg` | Input (R) | 255 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5129 | Aktueller Winkel Gelenk 4 (Wrist) |
| `ro_arm_joint5_angle_centi_deg` | Input (R) | 256 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5130 | Aktueller Winkel Gelenk 5 (Roll) |
| `ro_arm_joint6_angle_centi_deg` | Input (R) | 257 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5131 | Aktueller Winkel Gelenk 6 (Gripper) |

### Waegezelle

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `scale_a_weight` | Input (R) | 220..221 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5132 | Gewicht Waegezelle A |
| `scale_a_status` | Input (R) | 222 | 1 | uint16 |  |  |  | status |  | ns=1;i=5133 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = keine gueltige Messung) |
| `scale_b_raw` | Input (R) | 223..224 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5134 | Rohwert Waegezelle B (Reserve/Erweiterung) |
| `scale_b_status` | Input (R) | 225 | 1 | uint16 |  |  |  | status |  | ns=1;i=5135 | 0 = ok, ungleich 0 = Fehler -- auf dieser Platinen-Revision nicht bestueckt, Register bleibt ungeschrieben (zeigt daher immer 0) |

### Stepper-Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `stepper_enable` | Holding (R/W) | 60 | 1 | uint16 |  |  |  | bool | PB7 | ns=1;i=5136 | Stepper-Treiber global freigeben |
| `stepper1_target` | Holding (R/W) | 61..62 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5137 | Zielposition Stepper 1 |
| `stepper1_speed` | Holding (R/W) | 63 | 1 | uint16 | Schritte/s |  |  | decimal |  | ns=1;i=5138 | Geschwindigkeit Stepper 1 |
| `stepper1_accel` | Holding (R/W) | 64 | 1 | uint16 | Schritte/s^2 |  |  | decimal |  | ns=1;i=5139 | Beschleunigung Stepper 1 |
| `stepper2_target` | Holding (R/W) | 65..66 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5140 | Zielposition Stepper 2 |
| `stepper2_speed` | Holding (R/W) | 67 | 1 | uint16 | Schritte/s |  |  | decimal |  | ns=1;i=5141 | Geschwindigkeit Stepper 2 |
| `stepper2_accel` | Holding (R/W) | 68 | 1 | uint16 | Schritte/s^2 |  |  | decimal |  | ns=1;i=5142 | Beschleunigung Stepper 2 |
| `stepper1_start_homing` | Holding (R/W, Command) | 69 | 1 | uint16 |  | 0 | 255 | decimal |  | ns=1;i=5143 | 1=Homing starten (stoppt Stepper1, sensorloses Homing per StallGuard; beim Start automatisch, wenn die Motorversorgung da ist), 0=erfolgreich beendet, 2=Timeout (kein Anschlag), 3=TMC2209 antwortet nicht |
| `stepper2_start_homing` | Holding (R/W, Command) | 70 | 1 | uint16 |  | 0 | 255 | decimal |  | ns=1;i=5144 | 1=Homing starten (stoppt Stepper2, sensorloses Homing per StallGuard; beim Start automatisch, wenn die Motorversorgung da ist), 0=erfolgreich beendet, 2=Timeout (kein Anschlag), 3=TMC2209 antwortet nicht |

### Stepper-Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `stepper1_position` | Input (R) | 240..241 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5145 | Aktuelle Position Stepper 1 |
| `stepper1_status` | Input (R) | 242 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5146 | Bit0 Enabled, Bit1 Moving, Bit2 Homing fehlgeschlagen, Bit3 InPosition, Bit4 Homing laeuft, Bit5 referenziert (Homing erfolgreich, beim Start oder per StartHoming) |
| `stepper2_position` | Input (R) | 243..244 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5147 | Aktuelle Position Stepper 2 |
| `stepper2_status` | Input (R) | 245 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5148 | Bit0 Enabled, Bit1 Moving, Bit2 Homing fehlgeschlagen, Bit3 InPosition, Bit4 Homing laeuft, Bit5 referenziert (Homing erfolgreich, beim Start oder per StartHoming) |

### ToF-Sensoren

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `tof1_distance_mm` | Input (R) | 140 | 1 | uint16 | mm |  |  | decimal | I2C_1 (IRQ Rev1 PC15, Rev2 PC14) | ns=1;i=5149 | Abstand Sensor 1 (VL53L0X) |
| `tof1_status` | Input (R) | 141 | 1 | uint16 |  |  |  | status | I2C_1 (IRQ Rev1 PC15, Rev2 PC14) | ns=1;i=5150 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige Messung) |
| `tof2_distance_mm` | Input (R) | 142 | 1 | uint16 | mm |  |  | decimal | I2C_2 (IRQ Rev1 PH1, Rev2 PE15) | ns=1;i=5151 | Abstand Sensor 2 (VL53L0X) |
| `tof2_status` | Input (R) | 143 | 1 | uint16 |  |  |  | status | I2C_2 (IRQ Rev1 PH1, Rev2 PE15) | ns=1;i=5152 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige Messung) |
| `tof3_distance_mm` | Input (R) | 144 | 1 | uint16 | mm |  |  | decimal | I2C_4 (IRQ Rev1 PA3, Rev2 PD10) | ns=1;i=5153 | Abstand Sensor 3 (VL53L0X) |
| `tof3_status` | Input (R) | 145 | 1 | uint16 |  |  |  | status | I2C_4 (IRQ Rev1 PA3, Rev2 PD10) | ns=1;i=5154 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige Messung) |

### Pneumatikventile

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `valve1` | Holding (R/W) | 20 | 1 | uint16 |  |  |  | bool | Rev1 PD10, Rev2 PA8 | ns=1;i=5155 | Pneumatikventil 1 |
| `valve2` | Holding (R/W) | 21 | 1 | uint16 |  |  |  | bool | Rev1 PD5, Rev2 PC6 | ns=1;i=5156 | Pneumatikventil 2 |
| `valve3` | Holding (R/W) | 22 | 1 | uint16 |  |  |  | bool | PD11 | ns=1;i=5157 | Pneumatikventil 3 |
| `vacuum_valve` | Holding (R/W) | 23 | 1 | uint16 |  |  |  | bool | Rev2 PB14 | ns=1;i=5158 | Vakuumventil (nur Hardware-Revision 2) |
| `vacuum_pump` | Holding (R/W) | 24 | 1 | uint16 |  |  |  | bool | Rev2 PC11 | ns=1;i=5159 | Vakuumpumpe (nur Hardware-Revision 2) |

### WS2812

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ws2812_ch1_pattern` | Holding (R/W) | 100 | 1 | uint16 |  |  |  | decimal | PE5/TIM15_CH1 | ns=1;i=5160 | Lichtmuster (0 aus, 1 rot, 2 gelb, 3 gruen, 4 blau/weiss); 0xFFFF: einzelne LEDs ueber WS2812_CH1_PIXEL gesetzt |
| `ws2812_ch2_pattern` | Holding (R/W) | 101 | 1 | uint16 |  |  |  | decimal | PE6/TIM15_CH2 | ns=1;i=5161 | Farbe aus der Palette (0 schwarz, 1 rot, 2 gruen, 3 blau, 4 weiss, 5 gelb, 6 cyan, 7 magenta); 0xFFFF: ueber WS2812_CH2_PIXEL gesetzt |
| `ws2812_ch1_pixel` | Holding (R/W, Command) | 102..103 | 2 | uint32[^byteorder] |  |  |  | index-rgb565 | PE5/TIM15_CH1 | ns=1;i=5162 | Eine LED des Streifens setzen: hohes Wort LED-Index (0..7), niedriges Wort Farbe RGB565; beide Worte in einem Schreibvorgang; liest danach 0xFFFFFFFF (bereit) |
| `ws2812_ch2_pixel` | Holding (R/W, Command) | 104..105 | 2 | uint32[^byteorder] |  |  |  | index-rgb565 | PE6/TIM15_CH2 | ns=1;i=5163 | Die einzelne LED setzen: hohes Wort LED-Index (0), niedriges Wort Farbe RGB565; beide Worte in einem Schreibvorgang; liest danach 0xFFFFFFFF (bereit) |

## Input-Register nach Adresse (FC04)

| Adresse | Worte | Gruppe | Bezeichnung | Typ | Einheit |
|---:|---:|---|---|---|---|
| 0 | 1 | Diagnostik | `health_state` | Bitfeld (HealthBits) |  |
| 1..6 | 6 | Diagnostik | `chip_id` | Struct (Uid96)[^byteorder] |  |
| 7 | 1 | Diagnostik | `fw_version_major` | uint16 |  |
| 8 | 1 | Diagnostik | `fw_version_minor` | uint16 |  |
| 9 | 1 | Diagnostik | `fw_version_patch` | uint16 |  |
| 10 | 1 | Diagnostik | `timer_tick` | uint16 | ticks |
| 12 | 1 | Diagnostik | `cpu_temperature_c` | int16 | C |
| 50..51 | 2 | CAN-Bus | `can_tx_count` | uint32[^byteorder] |  |
| 52..53 | 2 | CAN-Bus | `can_rx_count` | uint32[^byteorder] |  |
| 54..55 | 2 | CAN-Bus | `can_error_count` | uint32[^byteorder] |  |
| 56 | 1 | CAN-Bus | `can_last_error` | uint16 |  |
| 57 | 1 | CAN-Bus | `can_bus_state` | uint16 |  |
| 80 | 1 | Ethernet | `eth_link_status` | uint16 |  |
| 81 | 1 | Ethernet | `eth_link_speed` | uint16 | Mbit/s |
| 82 | 1 | Ethernet | `eth_link_duplex` | uint16 |  |
| 83..84 | 2 | Ethernet | `eth_tx_count` | uint32[^byteorder] |  |
| 85..86 | 2 | Ethernet | `eth_rx_count` | uint32[^byteorder] |  |
| 87..88 | 2 | Ethernet | `eth_error_count` | uint32[^byteorder] |  |
| 89 | 1 | Ethernet | `eth_last_error` | uint16 |  |
| 90 | 1 | EtherCAT | `ecat_al_status` | uint16 |  |
| 91 | 1 | EtherCAT | `ecat_al_status_code` | uint16 |  |
| 92 | 1 | EtherCAT | `ecat_dl_status` | uint16 |  |
| 93 | 1 | EtherCAT | `ecat_station_address` | uint16 |  |
| 94 | 1 | EtherCAT | `ecat_rx_errors` | uint16 |  |
| 95 | 1 | EtherCAT | `ecat_lost_links` | uint16 |  |
| 110 | 1 | Stromversorgung | `pwr_bus_voltage_mv` | uint16 | mV |
| 111 | 1 | Stromversorgung | `pwr_shunt_voltage_uv` | int16 | uV |
| 112 | 1 | Stromversorgung | `pwr_current_ma` | int16 | mA |
| 113 | 1 | Stromversorgung | `pwr_power_mw` | uint16 | mW |
| 114 | 1 | Stromversorgung | `pwr_pd_voltage_mv` | uint16 | mV |
| 115 | 1 | Stromversorgung | `pwr_pd_current_ma` | uint16 | mA |
| 116 | 1 | Stromversorgung | `pwr_pd_status` | uint16 |  |
| 117 | 1 | Stromversorgung | `pwr_status` | uint16 |  |
| 118 | 1 | Stromversorgung | `pwr_pd_protocol` | uint16 |  |
| 140 | 1 | ToF-Sensoren | `tof1_distance_mm` | uint16 | mm |
| 141 | 1 | ToF-Sensoren | `tof1_status` | uint16 |  |
| 142 | 1 | ToF-Sensoren | `tof2_distance_mm` | uint16 | mm |
| 143 | 1 | ToF-Sensoren | `tof2_status` | uint16 |  |
| 144 | 1 | ToF-Sensoren | `tof3_distance_mm` | uint16 | mm |
| 145 | 1 | ToF-Sensoren | `tof3_status` | uint16 |  |
| 160 | 1 | Farbsensor | `color_clear` | uint16 |  |
| 161 | 1 | Farbsensor | `color_red` | uint16 |  |
| 162 | 1 | Farbsensor | `color_green` | uint16 |  |
| 163 | 1 | Farbsensor | `color_blue` | uint16 |  |
| 180 | 1 | Lichtschranken | `lightbarrier1` | uint16 |  |
| 181 | 1 | Lichtschranken | `lightbarrier2` | uint16 |  |
| 182 | 1 | Lichtschranken | `lightbarrier3` | uint16 |  |
| 185 | 1 | Digitaleingaenge | `gpio1` | uint16 |  |
| 186 | 1 | Digitaleingaenge | `gpio2` | uint16 |  |
| 200 | 1 | Drucksensor | `pressure_raw` | uint16 |  |
| 220..221 | 2 | Waegezelle | `scale_a_weight` | int32[^byteorder] |  |
| 222 | 1 | Waegezelle | `scale_a_status` | uint16 |  |
| 223..224 | 2 | Waegezelle | `scale_b_raw` | uint32[^byteorder] |  |
| 225 | 1 | Waegezelle | `scale_b_status` | uint16 |  |
| 240..241 | 2 | Stepper-Status | `stepper1_position` | int32[^byteorder] |  |
| 242 | 1 | Stepper-Status | `stepper1_status` | uint16 |  |
| 243..244 | 2 | Stepper-Status | `stepper2_position` | int32[^byteorder] |  |
| 245 | 1 | Stepper-Status | `stepper2_status` | uint16 |  |
| 250 | 1 | RoArm-M3 Status | `status` | Bitfeld (RoArmStatusBits) |  |
| 251 | 1 | RoArm-M3 Status | `ro_arm_active_mission` | int16 |  |
| 252 | 1 | RoArm-M3 Status | `ro_arm_joint1_angle_centi_deg` | int16 | 0.01deg |
| 253 | 1 | RoArm-M3 Status | `ro_arm_joint2_angle_centi_deg` | int16 | 0.01deg |
| 254 | 1 | RoArm-M3 Status | `ro_arm_joint3_angle_centi_deg` | int16 | 0.01deg |
| 255 | 1 | RoArm-M3 Status | `ro_arm_joint4_angle_centi_deg` | int16 | 0.01deg |
| 256 | 1 | RoArm-M3 Status | `ro_arm_joint5_angle_centi_deg` | int16 | 0.01deg |
| 257 | 1 | RoArm-M3 Status | `ro_arm_joint6_angle_centi_deg` | int16 | 0.01deg |
| 260 | 1 | Malibotti Status | `malibotti_status` | Bitfeld (MalibottiStatusBits) |  |
| 261 | 1 | Malibotti Status | `malibotti_active_mission` | int16 |  |
| 300 | 1 | FU-20 Status | `fu20_zsw1` | uint16 |  |
| 301 | 1 | FU-20 Status | `fu20_hiw` | int16 |  |
| 302 | 1 | FU-20 Status | `fu20_state` | uint16 |  |
| 303 | 1 | FU-20 Status | `fu20_fault` | uint16 |  |
| 304 | 1 | FU-20 Status | `fu20_warning` | uint16 |  |
| 305 | 1 | FU-20 Status | `fu20_warning_bits` | uint16 |  |
| 306 | 1 | FU-20 Status | `fu20_r0947` | uint16 |  |
| 307 | 1 | FU-20 Status | `fu20_r0020` | int16 | 0,01 Hz |
| 308 | 1 | FU-20 Status | `fu20_r0021` | int16 | 0,01 Hz |
| 309 | 1 | FU-20 Status | `fu20_r0022` | int16 | 1/min |
| 310 | 1 | FU-20 Status | `fu20_r0025` | uint16 | V |
| 311 | 1 | FU-20 Status | `fu20_r0026` | uint16 | V |
| 312 | 1 | FU-20 Status | `fu20_r0027` | uint16 | 0,01 A |
| 313 | 1 | FU-20 Status | `fu20_r0031` | int16 | 0,01 Nm |
| 314 | 1 | FU-20 Status | `fu20_r0032` | int16 | W |
| 315 | 1 | FU-20 Status | `fu20_r0034` | uint16 | % |
| 316 | 1 | FU-20 Status | `fu20_ident_remaining` | uint16 | 0,1 s |
| 317 | 1 | FU-20 Status | `fu20_param_error` | uint16 |  |
| 318 | 1 | FU-20 Status | `fu20_param_error_par` | uint16 |  |

## Holding-Register nach Adresse (FC03/06/16)

| Adresse | Worte | Gruppe | Bezeichnung | Typ | Einheit |
|---:|---:|---|---|---|---|
| 20 | 1 | Pneumatikventile | `valve1` | uint16 |  |
| 21 | 1 | Pneumatikventile | `valve2` | uint16 |  |
| 22 | 1 | Pneumatikventile | `valve3` | uint16 |  |
| 23 | 1 | Pneumatikventile | `vacuum_valve` | uint16 |  |
| 24 | 1 | Pneumatikventile | `vacuum_pump` | uint16 |  |
| 40 | 1 | Motor-PWM | `conveyor_pwm` | uint16 | Promille |
| 41 | 1 | Motor-PWM | `compressor_pwm` | uint16 | Promille |
| 60 | 1 | Stepper-Steuerung | `stepper_enable` | uint16 |  |
| 61..62 | 2 | Stepper-Steuerung | `stepper1_target` | int32[^byteorder] |  |
| 63 | 1 | Stepper-Steuerung | `stepper1_speed` | uint16 | Schritte/s |
| 64 | 1 | Stepper-Steuerung | `stepper1_accel` | uint16 | Schritte/s^2 |
| 65..66 | 2 | Stepper-Steuerung | `stepper2_target` | int32[^byteorder] |  |
| 67 | 1 | Stepper-Steuerung | `stepper2_speed` | uint16 | Schritte/s |
| 68 | 1 | Stepper-Steuerung | `stepper2_accel` | uint16 | Schritte/s^2 |
| 69 | 1 | Stepper-Steuerung | `stepper1_start_homing` | uint16 |  |
| 70 | 1 | Stepper-Steuerung | `stepper2_start_homing` | uint16 |  |
| 100 | 1 | WS2812 | `ws2812_ch1_pattern` | uint16 |  |
| 101 | 1 | WS2812 | `ws2812_ch2_pattern` | uint16 |  |
| 102..103 | 2 | WS2812 | `ws2812_ch1_pixel` | uint32[^byteorder] |  |
| 104..105 | 2 | WS2812 | `ws2812_ch2_pixel` | uint32[^byteorder] |  |
| 110 | 1 | RoArm-M3 Steuerung | `ro_arm_mission_control` | int16 |  |
| 111 | 1 | Malibotti Steuerung | `malibotti_mission_control` | int16 |  |
| 300 | 1 | FU-20 Steuerung | `fu20_enable` | uint16 |  |
| 301 | 1 | FU-20 Steuerung | `fu20_stw1` | uint16 |  |
| 302 | 1 | FU-20 Steuerung | `fu20_hsw` | int16 |  |
| 303 | 1 | FU-20 Steuerung | `fu20_bop_cmd` | int16 |  |
| 304 | 1 | FU-20 Steuerung | `fu20_di` | uint16 |  |
| 305 | 1 | FU-20 Steuerung | `fu20_ai1` | uint16 | 0,01 V |
| 306 | 1 | FU-20 Steuerung | `fu20_load_torque` | uint16 | % |
| 307 | 1 | FU-20 Steuerung | `fu20_load_inertia` | uint16 |  |
| 308 | 1 | FU-20 Steuerung | `fu20_mains` | uint16 |  |
| 309 | 1 | FU-20 Steuerung | `fu20_pwm_at_rated` | uint16 | Promille |
| 310 | 1 | FU-20 Parameter | `fu20_p0003` | uint16 |  |
| 311 | 1 | FU-20 Parameter | `fu20_p0005` | uint16 |  |
| 312 | 1 | FU-20 Parameter | `fu20_p0010` | uint16 |  |
| 313 | 1 | FU-20 Parameter | `fu20_p0100` | uint16 |  |
| 314 | 1 | FU-20 Parameter | `fu20_p0970` | uint16 |  |
| 315 | 1 | FU-20 Parameter | `fu20_p3900` | uint16 |  |
| 316 | 1 | FU-20 Parameter | `fu20_p0304` | uint16 | V |
| 317 | 1 | FU-20 Parameter | `fu20_p0305` | uint16 | A |
| 318 | 1 | FU-20 Parameter | `fu20_p0307` | uint16 | kW |
| 319 | 1 | FU-20 Parameter | `fu20_p0308` | uint16 |  |
| 320 | 1 | FU-20 Parameter | `fu20_p0309` | uint16 | % |
| 321 | 1 | FU-20 Parameter | `fu20_p0310` | uint16 | Hz |
| 322 | 1 | FU-20 Parameter | `fu20_p0311` | uint16 | 1/min |
| 323 | 1 | FU-20 Parameter | `fu20_p0335` | uint16 |  |
| 324 | 1 | FU-20 Parameter | `fu20_p0640` | uint16 | % |
| 325 | 1 | FU-20 Parameter | `fu20_p1900` | uint16 |  |
| 326 | 1 | FU-20 Parameter | `fu20_p0700` | uint16 |  |
| 327 | 1 | FU-20 Parameter | `fu20_p1000` | uint16 |  |
| 328 | 1 | FU-20 Parameter | `fu20_p1040` | int16 | Hz |
| 329 | 1 | FU-20 Parameter | `fu20_p1031` | uint16 |  |
| 330 | 1 | FU-20 Parameter | `fu20_p1001` | int16 | Hz |
| 331 | 1 | FU-20 Parameter | `fu20_p1002` | int16 | Hz |
| 332 | 1 | FU-20 Parameter | `fu20_p1003` | int16 | Hz |
| 333 | 1 | FU-20 Parameter | `fu20_p1058` | uint16 | Hz |
| 334 | 1 | FU-20 Parameter | `fu20_p1060` | uint16 | s |
| 335 | 1 | FU-20 Parameter | `fu20_p1080` | uint16 | Hz |
| 336 | 1 | FU-20 Parameter | `fu20_p1082` | uint16 | Hz |
| 337 | 1 | FU-20 Parameter | `fu20_p2000` | uint16 | Hz |
| 338 | 1 | FU-20 Parameter | `fu20_p1110` | uint16 |  |
| 339 | 1 | FU-20 Parameter | `fu20_p1120` | uint16 | s |
| 340 | 1 | FU-20 Parameter | `fu20_p1121` | uint16 | s |
| 341 | 1 | FU-20 Parameter | `fu20_p1130` | uint16 | s |
| 342 | 1 | FU-20 Parameter | `fu20_p1135` | uint16 | s |
| 343 | 1 | FU-20 Parameter | `fu20_p1300` | uint16 |  |
| 344 | 1 | FU-20 Parameter | `fu20_p1310` | uint16 | % |
| 345 | 1 | FU-20 Parameter | `fu20_p1312` | uint16 | % |
| 346 | 1 | FU-20 Parameter | `fu20_p1800` | uint16 | kHz |
| 347 | 1 | FU-20 Parameter | `fu20_p1240` | uint16 |  |
| 348 | 1 | FU-20 Parameter | `fu20_p0701` | uint16 |  |
| 349 | 1 | FU-20 Parameter | `fu20_p0702` | uint16 |  |
| 350 | 1 | FU-20 Parameter | `fu20_p0703` | uint16 |  |
| 351 | 1 | FU-20 Parameter | `fu20_p0704` | uint16 |  |
| 352 | 1 | FU-20 Parameter | `fu20_p0731` | uint16 |  |
| 360 | 1 | FU-20 Steuerung | `fu20_conn_macro` | int16 |  |
| 361 | 1 | FU-20 Steuerung | `fu20_app_macro` | int16 |  |

## Bitfeld-Typen

### HealthBits

Health-Bitfeld (siehe HealthState) -- Bit-Positionen, keine Registerwerte.

| Bit | Name |
|---:|---|
| 0 | `Ok` |
| 1 | `Overtemperature` |
| 2 | `PowerFault` |
| 3 | `CanError` |
| 4 | `EthLinkDown` |
| 5 | `I2cSensorFault` |
| 6 | `StepperFault` |

### MalibottiStatusBits

Malibotti-Status-Bitfeld (siehe MalibottiStatus.MalibottiStatus) -- Bit-Positionen, keine Registerwerte.

| Bit | Name |
|---:|---|
| 0 | `Connected` |
| 1 | `Busy` |
| 2 | `Error` |

### RoArmStatusBits

RoArm-Status-Bitfeld (siehe RoArmStatus.Status) -- Bit-Positionen, keine Registerwerte.

| Bit | Name |
|---:|---|
| 0 | `TorqueEnabled` |
| 1 | `Moving` |
| 2 | `Error` |
| 3 | `TeachModeActive` |

[^byteorder]: Byte-Order durchgehend Big-Endian ("ABCD"): Jedes Register wird High-Byte zuerst uebertragen (Modbus-Standard), und bei 32-Bit-Werten liegt das hoeherwertige Wort (High-Word) auf der niedrigeren Adresse, das niederwertige Wort (Low-Word) auf der Adresse +1. Vorzeichenbehaftete Werte (int32) sind im Zweierkomplement codiert. Structs bestehen aus 32-Bit-Feldern in Deklarationsreihenfolge, jedes Feld ebenfalls High-Word zuerst.

    Beispiel: `scale_a_weight` (int32, Input-Register 220..221) mit dem Wert -100000 = 0xFFFE7960 (Zweierkomplement):

    - Register 220 (High-Word) = 0xFFFE, Register 221 (Low-Word) = 0x7960
    - Datenbytes in der FC04-Antwort (ab Startadresse 220, Anzahl 2): `FF FE 79 60`
    - Zusammensetzen: `(0xFFFE << 16) | 0x7960` = 0xFFFE7960, als int32 interpretiert -100000
    - Bei Clients mit einstellbarer Wort-Reihenfolge (z. B. "Word Swap"/"CDAB") also KEINEN Wort-Tausch waehlen.
