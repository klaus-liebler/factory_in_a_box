<!-- GENERIERT von UniversalRegisterAccess -- nicht von Hand editieren. Aenderungen gehoeren in die jeweilige Schema-*.cs-Datei, anschliessend die Codegenerierung erneut ausfuehren. -->

# Modbus-Register

Input-Register (nur lesen): Funktionscode 04. Holding-Register (lesen/schreiben): Funktionscodes 03/06/16. Adressen sind 0-basiert (PDU-Adresse). Mehrwort-Werte belegen aufeinanderfolgende Register[^byteorder].

| Bank | Anzahl Register-Definitionen | Adressbereich |
|---|---|---|
| Input | 178 | 0..558 |
| Holding | 227 | 20..572 |

## Nach Gruppe

### Blockerkennung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `block_slot` | Input (R) | 160 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5000 | Erkannter Slot des Blocks: 1, 2 oder 3; 0 = noch kein Block erkannt |
| `block_count` | Input (R) | 161 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5001 | Zaehlt jede Erkennung (auch denselben Slot zweimal hintereinander): eine neue Erkennung ist eine Aenderung dieses Zaehlers |
| `block_source` | Input (R) | 162 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5002 | Quelle der Erkennung: 0 = KI-Kamera, 1 = Zufallsgenerator (keine Kamera) |

### CAN-Bus

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `can_tx_count` | Input (R) | 50..51 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5003 | Gesendete CAN-Frames |
| `can_rx_count` | Input (R) | 52..53 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5004 | Empfangene CAN-Frames |
| `can_error_count` | Input (R) | 54..55 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5005 | CAN-Fehlerzaehler |
| `can_last_error` | Input (R) | 56 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5006 | Letzter CAN-Fehlercode |
| `can_bus_state` | Input (R) | 57 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5007 | CAN-Bus-Zustand |

### Diagnostik

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `health_state` | Input (R) | 0 | 1 | Bitfeld (HealthBits) |  |  |  | binary |  | ns=1;i=5008 | Health-Bitfeld (siehe HealthBits) |
| `chip_id` | Input (R) | 1..6 | 6 | Struct (Uid96)[^byteorder] |  |  |  | hex |  | ns=1;i=5009 | 96-Bit Chip-UID |
| `fw_version_major` | Input (R) | 7 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5010 | Firmware-Version Major |
| `fw_version_minor` | Input (R) | 8 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5011 | Firmware-Version Minor |
| `fw_version_patch` | Input (R) | 9 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5012 | Firmware-Version Patch |
| `timer_tick` | Input (R) | 10 | 1 | uint16 | ticks |  |  | decimal |  | ns=1;i=5013 | Freilaufender Systick-Zaehler, Ueberlauf nach 65535 |
| `cpu_temperature_c` | Input (R) | 12 | 1 | int16 | C |  |  | decimal |  | ns=1;i=5014 | Chip-Temperatur (interner DTS-Sensor, RM0481 Kap. 29, werksseitig je Chip kalibriert) |

### Ethernet

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `eth_link_status` | Input (R) | 80 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5015 | 0 = down, 1 = up |
| `eth_link_speed` | Input (R) | 81 | 1 | uint16 | Mbit/s |  |  | decimal |  | ns=1;i=5016 | Verbindungsgeschwindigkeit (0 = kein Link) |
| `eth_link_duplex` | Input (R) | 82 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5017 | 0=half, 1=full |
| `eth_tx_count` | Input (R) | 83..84 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5018 | Gesendete Ethernet-Frames |
| `eth_rx_count` | Input (R) | 85..86 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5019 | Empfangene Ethernet-Frames |
| `eth_error_count` | Input (R) | 87..88 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5020 | Ethernet-Fehlerzaehler |
| `eth_last_error` | Input (R) | 89 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5021 | Letzter Ethernet/PHY-Fehlercode |

### EtherCAT

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ecat_al_status` | Input (R) | 90 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5022 | AL-Status: 1 INIT, 2 PRE-OP, 4 SAFE-OP, 8 OP; Bit 4 (0x10) Fehler angezeigt; 0 = kein ESC |
| `ecat_al_status_code` | Input (R) | 91 | 1 | uint16 |  |  |  | status |  | ns=1;i=5023 | AL-Statuscode (ETG.1000.6), 0 = kein Fehler |
| `ecat_dl_status` | Input (R) | 92 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5024 | DL-Status: Bit 0 PDI betriebsbereit, Bit 4/5 Link Port 0/1, Bit 9/11 Kommunikation Port 0/1 |
| `ecat_station_address` | Input (R) | 93 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5025 | Vom Master vergebene Stationsadresse |
| `ecat_rx_errors` | Input (R) | 94 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5026 | Empfangsfehler beider Ports (ungueltige Frames, RX-Fehler, weitergeleitete Fehler), saettigend |
| `ecat_lost_links` | Input (R) | 95 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5027 | Link-Verluste beider Ports, saettigend |

### Digitaleingaenge

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `gpio1` | Input (R) | 185 | 1 | uint16 |  |  |  | bool | Rev3 PE2 | ns=1;i=5028 | GPIO 1 (J30), binaerer Eingang, aktiv=HIGH (interner Pull-down) -- nur Hardware-Revision 3 |
| `gpio2` | Input (R) | 186 | 1 | uint16 |  |  |  | bool | Rev3 PE3 | ns=1;i=5029 | GPIO 2 (J31), binaerer Eingang, aktiv=HIGH (interner Pull-down) -- nur Hardware-Revision 3 |

### IO-Link-Sensor Parameter

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `iol_sp1` | Holding (R/W, Parameter) | 500 | 1 | uint16 | Digits | 100 | 16000 | range |  | ns=1;i=5030 | SSC1 Schaltpunkt SP1 (Index 60.1), Empfangspegel |
| `iol_sp2` | Holding (R/W, Parameter) | 501 | 1 | uint16 | Digits | 0 | 16000 | decimal |  | ns=1;i=5031 | SSC1 Schaltpunkt SP2 (Index 60.2), nur Fenster/Zweipunkt |
| `iol_logic1` | Holding (R/W, Parameter) | 502 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5032 | SSC1 Logik (Index 61.1): 0 hellschaltend (High active), 1 dunkelschaltend; Drehschalter L/D uebersteuert |
| `iol_mode1` | Holding (R/W, Parameter) | 503 | 1 | uint16 |  | 0 | 3 | decimal |  | ns=1;i=5033 | SSC1 Modus (Index 61.2): 0 aus, 1 Einpunkt, 2 Fenster, 3 Zweipunkt |
| `iol_hyst1` | Holding (R/W, Parameter) | 504 | 1 | uint16 | Digits | 0 | 4000 | decimal |  | ns=1;i=5034 | SSC1 Hysterese (Index 61.3), 0 = automatisch 10 % von SP1 |
| `iol_sp1_b` | Holding (R/W, Parameter) | 505 | 1 | uint16 | Digits | 100 | 16000 | decimal |  | ns=1;i=5035 | SSC2 Schaltpunkt SP1 (Index 62.1) |
| `iol_sp2_b` | Holding (R/W, Parameter) | 506 | 1 | uint16 | Digits | 0 | 16000 | decimal |  | ns=1;i=5036 | SSC2 Schaltpunkt SP2 (Index 62.2) |
| `iol_logic2` | Holding (R/W, Parameter) | 507 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5037 | SSC2 Logik (Index 63.1) |
| `iol_mode2` | Holding (R/W, Parameter) | 508 | 1 | uint16 |  | 0 | 3 | decimal |  | ns=1;i=5038 | SSC2 Modus (Index 63.2) |
| `iol_hyst2` | Holding (R/W, Parameter) | 509 | 1 | uint16 | Digits | 0 | 4000 | decimal |  | ns=1;i=5039 | SSC2 Hysterese (Index 63.3) |
| `iol_teach_mode` | Holding (R/W, Parameter) | 510 | 1 | uint16 |  | 0 | 2 | decimal |  | ns=1;i=5040 | Teach-Empfindlichkeit (Index 80): 0 Standard 50 %, 1 transparent 85 %, 2 hohe Reserve 25 % |
| `iol_timer_mode` | Holding (R/W, Parameter) | 511 | 1 | uint16 |  | 0 | 4 | decimal |  | ns=1;i=5041 | Zeitfunktion Q1 (Index 1085): 0 aus, 1 Einschalt-, 2 Ausschalt-, 3 Ein/Aus-Verzoegerung, 4 Impuls |
| `iol_time1` | Holding (R/W, Parameter) | 512 | 1 | uint16 | ms | 1 | 30000 | decimal |  | ns=1;i=5042 | Zeit 1 (Index 1087) |
| `iol_time2` | Holding (R/W, Parameter) | 513 | 1 | uint16 | ms | 1 | 30000 | decimal |  | ns=1;i=5043 | Zeit 2 (Index 1088) |
| `iol_pin2_config` | Holding (R/W, Parameter) | 514 | 1 | uint16 |  | 0 | 3 | decimal |  | ns=1;i=5044 | Pin 2 (Index 121): 0 aus, 1 Q1 invertiert, 2 SSC2, 3 Warnausgang |
| `iol_out_type` | Holding (R/W, Parameter) | 515 | 1 | uint16 |  | 1 | 3 | decimal |  | ns=1;i=5045 | Q1 Ausgangsschaltung Pin 4 (Index 91): 1 PNP, 2 NPN, 3 Gegentakt |
| `iol_out_type2` | Holding (R/W, Parameter) | 516 | 1 | uint16 |  | 1 | 3 | decimal |  | ns=1;i=5046 | Pin 2 Ausgangsschaltung (Index 92): 1 PNP, 2 NPN, 3 Gegentakt |
| `iol_qor_warn` | Holding (R/W, Parameter) | 517 | 1 | uint16 |  | 11 | 40 | decimal |  | ns=1;i=5047 | Warnschwelle Funktionsreserve (Index 179) in 0,1 |
| `iol_access_locks` | Holding (R/W, Parameter) | 518 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5048 | Device Access Locks (Index 12): Bit 0 Parameter, Bit 1 Data Storage, Bit 3 lokale Bedienung |
| `iol_find_me` | Holding (R/W, Parameter) | 519 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5049 | Find me (Index 204): alle LEDs blinken |
| `iol_sender_off` | Holding (R/W, Parameter) | 520 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5050 | Sender aus (Index 97), Testfunktion |
| `iol_teach_channel` | Holding (R/W, Parameter) | 521 | 1 | uint16 |  | 0 | 2 | decimal |  | ns=1;i=5051 | Teach-in Channel (Index 58): 0 Standard, 1 SSC1, 2 SSC2 |
| `iol_system_command` | Holding (R/W, Command) | 522 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5052 | Systemkommando (Index 2), z. B. 0x41 Teach SP1, 0x43/0x44 TP1/TP2, 0x40 Apply, 0x47/0x48 dynamisch, 0x82 Werkseinstellung; liest danach 0, Ergebnis in IolCommandResult |
| `iol_local_ui` | Holding (R/W, Parameter) | 523 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5053 | Lokale Bedienung am Geraet (schreibt die 3D-Ansicht): Bit 0..1 Drehschalter (0 L, 1 D, 2 M), Bit 2 Teach-Taste gedrueckt |
| `iol_isdu_index` | Holding (R/W, Parameter) | 524 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5054 | ISDU-Postfach: Index |
| `iol_isdu_subindex` | Holding (R/W, Parameter) | 525 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5055 | ISDU-Postfach: Subindex (0 = ganzer Datensatz) |
| `iol_isdu_control` | Holding (R/W, Command) | 526 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5056 | ISDU-Postfach Auftrag: Bit 0..7 Datenlaenge beim Schreiben, Bit 8 Lesen, Bit 9 Schreiben; die Firmware setzt Bit 15 (fertig) und bei Fehler Bit 14 |
| `iol_isdu_status` | Holding (R/W, Parameter) | 527 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5057 | ISDU-Postfach Ergebnis: 0 ok bzw. Fehlercode 0x80xx; nach dem Lesen Laenge der Antwort in Bit 0..7 von IolIsduControl |
| `iol_isdu_data0` | Holding (R/W, Parameter) | 528 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5058 | ISDU-Postfach Daten, Byte 0 (hohes Byte) und 1 |
| `iol_isdu_data1` | Holding (R/W, Parameter) | 529 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5059 | ISDU-Postfach Daten, Byte 2 (hohes Byte) und 3 |
| `iol_isdu_data2` | Holding (R/W, Parameter) | 530 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5060 | ISDU-Postfach Daten, Byte 4 (hohes Byte) und 5 |
| `iol_isdu_data3` | Holding (R/W, Parameter) | 531 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5061 | ISDU-Postfach Daten, Byte 6 (hohes Byte) und 7 |
| `iol_isdu_data4` | Holding (R/W, Parameter) | 532 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5062 | ISDU-Postfach Daten, Byte 8 (hohes Byte) und 9 |
| `iol_isdu_data5` | Holding (R/W, Parameter) | 533 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5063 | ISDU-Postfach Daten, Byte 10 (hohes Byte) und 11 |
| `iol_isdu_data6` | Holding (R/W, Parameter) | 534 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5064 | ISDU-Postfach Daten, Byte 12 (hohes Byte) und 13 |
| `iol_isdu_data7` | Holding (R/W, Parameter) | 535 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5065 | ISDU-Postfach Daten, Byte 14 (hohes Byte) und 15 |
| `iol_isdu_data8` | Holding (R/W, Parameter) | 536 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5066 | ISDU-Postfach Daten, Byte 16 (hohes Byte) und 17 |
| `iol_isdu_data9` | Holding (R/W, Parameter) | 537 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5067 | ISDU-Postfach Daten, Byte 18 (hohes Byte) und 19 |
| `iol_isdu_data10` | Holding (R/W, Parameter) | 538 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5068 | ISDU-Postfach Daten, Byte 20 (hohes Byte) und 21 |
| `iol_isdu_data11` | Holding (R/W, Parameter) | 539 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5069 | ISDU-Postfach Daten, Byte 22 (hohes Byte) und 23 |
| `iol_isdu_data12` | Holding (R/W, Parameter) | 540 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5070 | ISDU-Postfach Daten, Byte 24 (hohes Byte) und 25 |
| `iol_isdu_data13` | Holding (R/W, Parameter) | 541 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5071 | ISDU-Postfach Daten, Byte 26 (hohes Byte) und 27 |
| `iol_isdu_data14` | Holding (R/W, Parameter) | 542 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5072 | ISDU-Postfach Daten, Byte 28 (hohes Byte) und 29 |
| `iol_isdu_data15` | Holding (R/W, Parameter) | 543 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5073 | ISDU-Postfach Daten, Byte 30 (hohes Byte) und 31 |
| `iol_port_mode` | Holding (R/W, Parameter) | 544 | 1 | uint16 |  | 0 | 3 | decimal |  | ns=1;i=5074 | Port X1 Betriebsart: 0 aus, 1 DI (SIO), 3 IO-Link |
| `iol_port_validation` | Holding (R/W, Parameter) | 545 | 1 | uint16 |  | 0 | 2 | decimal |  | ns=1;i=5075 | Port X1 Validierung: 0 keine, 1 typkompatibel, 2 identisch |
| `iol_port_ds_mode` | Holding (R/W, Parameter) | 546 | 1 | uint16 |  | 0 | 2 | decimal |  | ns=1;i=5076 | Port X1 Data Storage: 0 aus, 1 Sichern + Wiederherstellen, 2 nur Wiederherstellen |
| `iol_port_action` | Holding (R/W, Command) | 547 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5077 | Port X1 Aktion: 1 gestecktes Geraet projektieren, 2 Data-Storage-Kopie loeschen, 3 gleiches Geraet tauschen, 4 anderen Typ stecken; liest danach 0 |

### IO-Link-Sensor Szene

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `iol_scene_speed_source` | Holding (R/W, Parameter) | 560 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5078 | Band: 0 Geschwindigkeit aus IolSceneSpeed, 1 aus dem Foerderband-Motor (ConveyorPwm, Register 40) |
| `iol_scene_speed` | Holding (R/W, Parameter) | 561 | 1 | uint16 | mm/s | 0 | 200 | decimal |  | ns=1;i=5079 | Bandgeschwindigkeit bei manueller Vorgabe |
| `iol_scene_objects` | Holding (R/W, Parameter) | 562 | 1 | uint16 |  | 0 | 6 | decimal |  | ns=1;i=5080 | Werkstuecke: 0 keine, 1 Holz, 2 Acryl, 3 Folie, 4 Metall, 5 flach, 6 gemischt |
| `iol_scene_gap` | Holding (R/W, Parameter) | 563 | 1 | uint16 | mm | 10 | 300 | decimal |  | ns=1;i=5081 | Luecke zwischen Werkstuecken |
| `iol_scene_beam_height` | Holding (R/W, Parameter) | 564 | 1 | uint16 | mm | 4 | 30 | decimal |  | ns=1;i=5082 | Hoehe des Lichtstrahls ueber dem Band |
| `iol_scene_distance` | Holding (R/W, Parameter) | 565 | 1 | uint16 | mm | 190 | 6000 | decimal |  | ns=1;i=5083 | Abstand Sensor - Reflektor |
| `iol_scene_align` | Holding (R/W, Parameter) | 566 | 1 | uint16 |  | 0 | 60 | decimal |  | ns=1;i=5084 | Fehlausrichtung in 0,1 Grad |
| `iol_scene_dirt_rate` | Holding (R/W, Parameter) | 567 | 1 | uint16 | %/min | 0 | 60 | decimal |  | ns=1;i=5085 | Zunahme der Verschmutzung |
| `iol_scene_hold` | Holding (R/W, Parameter) | 568 | 1 | uint16 |  | 0 | 5 | decimal |  | ns=1;i=5086 | Werkstueck von Hand im Strahl: 0 keins, sonst Art wie IolSceneObjects |
| `iol_scene_faults` | Holding (R/W, Parameter) | 569 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5087 | Fehler einspeisen: Bit 0 Kurzschluss Q1, Bit 1 Kabelbruch, Bit 2 Uebertemperatur |
| `iol_scene_action` | Holding (R/W, Command) | 570 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5088 | Aktion: 1 reinigen, 2 ein Werkstueck auflegen; liest danach 0 |
| `iol_scene_run` | Holding (R/W, Parameter) | 571 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5089 | Band laeuft (in der Simulation) |
| `iol_lightbarrier1_source` | Holding (R/W, Parameter) | 572 | 1 | uint16 |  | 0 | 2 | decimal |  | ns=1;i=5090 | Quelle von Lichtschranke 1 (Register 180): 0 reale Lichtschranke, 1 simuliertes Band (IolLb1Simulated), 2 (Voreinstellung) reales Teil durch die simulierte RL-16 IOL (IolLb1Mixed) |

### IO-Link-Sensor Prozessdaten

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `iol_pd_in` | Input (R) | 500 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5091 | Prozessdaten wie auf der IO-Link-Leitung: Bit 0 QL1 (Q1), Bit 1 QL2 (Pin 2), Bit 2..15 Empfangspegel (14 bit); 0 bei ungueltigen Prozessdaten |
| `iol_level` | Input (R) | 501 | 1 | uint16 | Digits |  |  | decimal |  | ns=1;i=5092 | Empfangspegel (Index 180) |
| `iol_quality_of_run` | Input (R) | 502 | 1 | uint16 | 0,01 |  |  | decimal |  | ns=1;i=5093 | Funktionsreserve = freier Pegel / SP1 (Index 115), in 0,01 |
| `iol_device_status` | Input (R) | 503 | 1 | uint16 |  |  |  | status |  | ns=1;i=5094 | Device Status (Index 36): 0 ok, 1 Wartung, 2 ausserhalb Spezifikation, 3 Funktionspruefung, 4 Fehler |
| `iol_teach_result` | Input (R) | 504 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5095 | Teach-in Result (Index 59): Bit 0..3 Zustand (0 IDLE, 1 SP1 ok, 2 SP2 ok, 4 wartet, 5 laeuft, 7 Fehler), Bit 4 TP1, Bit 5 TP2 |
| `iol_quality_of_teach` | Input (R) | 505 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5096 | Quality of Teach SSC1 (Index 114.1) |
| `iol_event1` | Input (R) | 506 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5097 | Anstehendes Ereignis 1 (Code, 0 = keins; Detailed Device Status Index 37) |
| `iol_event2` | Input (R) | 507 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5098 | Anstehendes Ereignis 2 |
| `iol_event3` | Input (R) | 508 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5099 | Anstehendes Ereignis 3 |
| `iol_event_counter` | Input (R) | 509 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5100 | Zaehlt jedes gemeldete Ereignis (Geraet und Port), fuer die Ereignisliste |
| `iol_last_event_code` | Input (R) | 510 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5101 | Code des zuletzt gemeldeten Ereignisses |
| `iol_last_event_mode` | Input (R) | 511 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5102 | Modus des letzten Ereignisses: 1 einmalig, 2 kommt, 3 geht; Bit 8 = vom Master (Port) |
| `iol_teach_flash` | Input (R) | 512 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5103 | Rueckmeldung der lokalen Bedienung fuer die LEDs: 0 keine, 1 Teach ok, 2 Teach fehlgeschlagen, 3 abgebrochen, 4 gesperrt |
| `iol_switch_count` | Input (R) | 513..514 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5104 | Schaltspiele Q1 seit Reset (Index 191) |
| `iol_operating_hours` | Input (R) | 515..516 | 2 | uint32[^byteorder] | h |  |  | decimal |  | ns=1;i=5105 | Betriebsstunden gesamt (Index 190.1) |
| `iol_port_state` | Input (R) | 517 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5106 | Port X1: Bit 0..3 Zustand (0 aus, 1 Hochlauf, 2 IO-Link Betrieb, 3 DI, 4 kein Geraet, 5 Fehler Validierung), Bit 8 Data-Storage-Kopie vorhanden, Bit 9 andere Device-ID gesteckt |
| `iol_temperature` | Input (R) | 518 | 1 | int16 | degC |  |  | decimal |  | ns=1;i=5107 | Geraetetemperatur (Index 154) |
| `iol_command_result` | Input (R) | 519 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5108 | Ergebnis des letzten Systemkommandos bzw. Parameter-Schreibens: 0 ok, sonst ISDU-Fehlercode 0x80xx |
| `iol_object1` | Input (R) | 520 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5109 | Werkstueck 1 fuer die 3D-Ansicht: hohes Byte Art (0 keins, 1 Holz, 2 Acryl, 3 Folie, 4 Metall, 5 flach, Bit 7 = von Hand gehalten), niedriges Byte reserviert |
| `iol_object1_x` | Input (R) | 521 | 1 | int16 | mm |  |  | decimal |  | ns=1;i=5110 | Lage Werkstueck 1 relativ zum Lichtstrahl |
| `iol_object2` | Input (R) | 522 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5111 | Werkstueck 2 (wie IolObject1) |
| `iol_object2_x` | Input (R) | 523 | 1 | int16 | mm |  |  | decimal |  | ns=1;i=5112 | Lage Werkstueck 2 |
| `iol_object3` | Input (R) | 524 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5113 | Werkstueck 3 (wie IolObject1) |
| `iol_object3_x` | Input (R) | 525 | 1 | int16 | mm |  |  | decimal |  | ns=1;i=5114 | Lage Werkstueck 3 |
| `iol_object4` | Input (R) | 526 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5115 | Werkstueck 4 (wie IolObject1) |
| `iol_object4_x` | Input (R) | 527 | 1 | int16 | mm |  |  | decimal |  | ns=1;i=5116 | Lage Werkstueck 4 |
| `iol_dirt` | Input (R) | 528 | 1 | uint16 | Promille |  |  | decimal |  | ns=1;i=5117 | Verschmutzung von Frontscheibe und Reflektor (nur Simulation, das echte Geraet kennt sie nicht) |
| `iol_serial` | Input (R) | 529 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5118 | Seriennummer des gesteckten Geraets (letzte 4 Ziffern, aendert sich beim Geraetetausch) |
| `iol_belt_speed` | Input (R) | 530 | 1 | uint16 | mm/s |  |  | decimal |  | ns=1;i=5119 | Bandgeschwindigkeit in der Simulation |
| `iol_history0_code` | Input (R) | 540 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5120 | Ereignisprotokoll Eintrag 0 (neuestes): Code, 0 = leer |
| `iol_history0_mode` | Input (R) | 541 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5121 | Ereignisprotokoll Eintrag 0: Modus wie IolLastEventMode |
| `iol_history1_code` | Input (R) | 542 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5122 | Ereignisprotokoll Eintrag 1 (1 davor): Code, 0 = leer |
| `iol_history1_mode` | Input (R) | 543 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5123 | Ereignisprotokoll Eintrag 1: Modus wie IolLastEventMode |
| `iol_history2_code` | Input (R) | 544 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5124 | Ereignisprotokoll Eintrag 2 (2 davor): Code, 0 = leer |
| `iol_history2_mode` | Input (R) | 545 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5125 | Ereignisprotokoll Eintrag 2: Modus wie IolLastEventMode |
| `iol_history3_code` | Input (R) | 546 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5126 | Ereignisprotokoll Eintrag 3 (3 davor): Code, 0 = leer |
| `iol_history3_mode` | Input (R) | 547 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5127 | Ereignisprotokoll Eintrag 3: Modus wie IolLastEventMode |
| `iol_history4_code` | Input (R) | 548 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5128 | Ereignisprotokoll Eintrag 4 (4 davor): Code, 0 = leer |
| `iol_history4_mode` | Input (R) | 549 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5129 | Ereignisprotokoll Eintrag 4: Modus wie IolLastEventMode |
| `iol_history5_code` | Input (R) | 550 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5130 | Ereignisprotokoll Eintrag 5 (5 davor): Code, 0 = leer |
| `iol_history5_mode` | Input (R) | 551 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5131 | Ereignisprotokoll Eintrag 5: Modus wie IolLastEventMode |
| `iol_history6_code` | Input (R) | 552 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5132 | Ereignisprotokoll Eintrag 6 (6 davor): Code, 0 = leer |
| `iol_history6_mode` | Input (R) | 553 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5133 | Ereignisprotokoll Eintrag 6: Modus wie IolLastEventMode |
| `iol_history7_code` | Input (R) | 554 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5134 | Ereignisprotokoll Eintrag 7 (7 davor): Code, 0 = leer |
| `iol_history7_mode` | Input (R) | 555 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5135 | Ereignisprotokoll Eintrag 7: Modus wie IolLastEventMode |
| `iol_lb1_gpio` | Input (R) | 556 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5136 | Lichtschranke 1 roh: Pegel des GPIO (1 = high; die reale NPN-Lichtschranke zieht bei Unterbrechung auf 0), ohne Speicherung kurzer Unterbrechungen |
| `iol_lb1_mixed` | Input (R) | 557 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5137 | Lichtschranke 1 gemischt: das reale Teil (Lightbarrier1, wie die FCU es liest) im Strahl der simulierten RL-16 IOL, verarbeitet mit deren Einstellungen (Schaltlogik, Zeitstufe, Ausgangsschaltung, Port); 1 = unterbrochen |
| `iol_lb1_simulated` | Input (R) | 558 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5138 | Lichtschranke 1 simuliert: Q1 der RL-16 IOL am simulierten Förderband (3D-Ansicht); 1 = unterbrochen |

### Lichtschranken

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `lightbarrier1` | Input (R) | 180 | 1 | uint16 |  |  |  | bool | Rev1 PC6, Rev2 PC7 | ns=1;i=5139 | Lichtschranke 1 (NPN, aktiv=LOW) |
| `lightbarrier2` | Input (R) | 181 | 1 | uint16 |  |  |  | bool | Rev1 PC7, Rev2 PC8 | ns=1;i=5140 | Lichtschranke 2 (NPN, aktiv=LOW) |
| `lightbarrier3` | Input (R) | 182 | 1 | uint16 |  |  |  | bool | Rev1 PC8 | ns=1;i=5141 | Lichtschranke 3 (NPN, aktiv=LOW) -- nur Hardware-Revision 1 |

### Malibotti Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `malibotti_mission_control` | Holding (R/W, Command) | 111 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5142 | Mission-Start/-Status wie RoArmMissionControl: >0 = Mission mit dieser Nummer starten bzw. sie laeuft, 0 = Leerlauf/letzter Lauf erfolgreich, <0 = Leerlauf/letzter Lauf mit Fehlercode -Wert (-1 Roboter antwortet nicht, -2 Mission unbekannt, -3 abgebrochen, sonst Fehler des Roboters). Ein Schreiben wird nur angenommen, wenn der Wert <=0 ist; waehrend einer Mission schreibt die Firmware die laufende Nummer zurueck. Nur Hardware-Revision 3 (USART6, J16). |

### Malibotti Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `malibotti_status` | Input (R) | 260 | 1 | Bitfeld (MalibottiStatusBits) |  |  |  | binary |  | ns=1;i=5143 | Status-Bitfeld (siehe MalibottiStatusBits) |
| `malibotti_active_mission` | Input (R) | 261 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5144 | Die Mission, die der Roboter gerade abarbeitet (0: keine) |

### Motor-PWM

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `conveyor_pwm` | Holding (R/W) | 40 | 1 | uint16 | Promille | 0 | 1000 | range | TIM4_CH3/PD14 | ns=1;i=5145 | Foerderband-Motor Duty |
| `compressor_pwm` | Holding (R/W) | 41 | 1 | uint16 | Promille | 0 | 1000 | range | TIM4_CH4/PD15 | ns=1;i=5146 | Kompressor-Motor Duty |

### Stromversorgung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `pwr_bus_voltage_mv` | Input (R) | 110 | 1 | uint16 | mV |  |  | decimal | I2C_4 | ns=1;i=5147 | Busspannung (INA226, 2 mOhm Shunt) |
| `pwr_shunt_voltage_uv` | Input (R) | 111 | 1 | int16 | uV |  |  | decimal | I2C_4 | ns=1;i=5148 | Shunt-Spannung (INA226, 2 mOhm Shunt) |
| `pwr_current_ma` | Input (R) | 112 | 1 | int16 | mA |  |  | decimal | I2C_4 | ns=1;i=5149 | Stromaufnahme (INA226, 2 mOhm Shunt) |
| `pwr_power_mw` | Input (R) | 113 | 1 | uint16 | mW |  |  | decimal | I2C_4 | ns=1;i=5150 | Leistungsaufnahme (INA226) |
| `pwr_pd_voltage_mv` | Input (R) | 114 | 1 | uint16 | mV |  |  | decimal |  | ns=1;i=5151 | Aktiv ausgehandelte USB-PD-Spannung, PDSink::activeVoltage |
| `pwr_pd_current_ma` | Input (R) | 115 | 1 | uint16 | mA |  |  | decimal |  | ns=1;i=5152 | Aktiv ausgehandelter USB-PD-Maximalstrom, PDSink::activeCurrent |
| `pwr_pd_status` | Input (R) | 116 | 1 | uint16 |  |  |  | status |  | ns=1;i=5153 | 0 = verbunden und Spannung eingestellt, 1 = verbunden aber Spannung nicht einstellbar, 2 = kein USB-PD-Netzteil erkannt |
| `pwr_status` | Input (R) | 117 | 1 | uint16 |  |  |  | status | I2C_4 | ns=1;i=5154 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = INA226 nicht erkannt/Init fehlgeschlagen) |
| `pwr_pd_protocol` | Input (R) | 118 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5155 | USB-Ladeprotokoll (Bitfeld wie CH224Q-Register 0x09): Bit0 BC, Bit1 QC2, Bit2 QC3, Bit3 PD, Bit4 EPR ausgehandelt; Bit5 Netzteil bietet EPR, Bit6 bietet AVS (Revision 3: CH224Q ueber I2C; Revision 1: nur Bit3 vom eigenen USB-PD-Sink; Revision 2: 0) |
| `pwr_efuse_good` | Input (R) | 119 | 1 | uint16 |  |  |  | bool | Rev3 PA10 | ns=1;i=5156 | eFuse (TPS26631) PGOOD: 1 = Ausgang eingeschaltet und gut, 0 = abgeschaltet (Ueberstrom, Unter-/Ueberspannung); Revisionen 2/3, Revision 1 ohne eFuse: immer 1 |
| `pwr_usb_vbus` | Input (R) | 120 | 1 | uint16 |  |  |  | bool | Rev3 PC0 | ns=1;i=5157 | USB-Geraeteanschluss: 1 = VBUS vorhanden (ein Host ist angesteckt) |

### Drucksensor

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `pressure_raw` | Input (R) | 200 | 1 | uint16 |  |  |  | decimal | PA4 | ns=1;i=5158 | Analoger Drucksensor, Rohwert (ADC1 CH10) |

### RoArm-M3 Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ro_arm_mission_control` | Holding (R/W, Command) | 110 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5159 | Mission-Start/-Status: >0 = Mission mit diesem Index laeuft, 0 = Leerlauf/letzter Lauf erfolgreich, <0 = Leerlauf/letzter Lauf mit Fehlercode -Wert. Ein Schreiben durch den Client wird nur uebernommen, wenn der aktuelle Wert <=0 ist; versucht ein Client waehrend einer laufenden Mission zu ueberschreiben, schreibt die Firmware im naechsten Zyklus (<=50ms) den tatsaechlich laufenden Index zurueck (siehe RoArmSetupAndLoop::Loop()). |

### RoArm-M3 Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `status` | Input (R) | 250 | 1 | Bitfeld (RoArmStatusBits) |  |  |  | binary |  | ns=1;i=5160 | Status-Bitfeld (siehe RoArmStatusBits) |
| `ro_arm_active_mission` | Input (R) | 251 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5161 | Spiegel von RoArmMissionControl fuer lesende OPC-UA-/Modbus-Clients |
| `ro_arm_joint1_angle_centi_deg` | Input (R) | 252 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5162 | Aktueller Winkel Gelenk 1 (Base) |
| `ro_arm_joint2_angle_centi_deg` | Input (R) | 253 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5163 | Aktueller Winkel Gelenk 2 (Shoulder) |
| `ro_arm_joint3_angle_centi_deg` | Input (R) | 254 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5164 | Aktueller Winkel Gelenk 3 (Elbow) |
| `ro_arm_joint4_angle_centi_deg` | Input (R) | 255 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5165 | Aktueller Winkel Gelenk 4 (Wrist) |
| `ro_arm_joint5_angle_centi_deg` | Input (R) | 256 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5166 | Aktueller Winkel Gelenk 5 (Roll) |
| `ro_arm_joint6_angle_centi_deg` | Input (R) | 257 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5167 | Aktueller Winkel Gelenk 6 (Gripper) |
| `ro_arm_supply_mv` | Input (R) | 258 | 1 | uint16 | mV |  |  | decimal |  | ns=1;i=5168 | Versorgungsspannung des Arms, von den Servos gemessen (die niedrigste der antwortenden); 0 = kein Servo antwortet |

### Waegezelle

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `scale_a_weight` | Input (R) | 220..221 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5169 | Gewicht Waegezelle A |
| `scale_a_status` | Input (R) | 222 | 1 | uint16 |  |  |  | status |  | ns=1;i=5170 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = keine gueltige Messung) |
| `scale_b_raw` | Input (R) | 223..224 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5171 | Rohwert Waegezelle B (Reserve/Erweiterung) |
| `scale_b_status` | Input (R) | 225 | 1 | uint16 |  |  |  | status |  | ns=1;i=5172 | 0 = ok, ungleich 0 = Fehler -- auf dieser Platinen-Revision nicht bestueckt, Register bleibt ungeschrieben (zeigt daher immer 0) |

### Stepper-Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `stepper_enable` | Holding (R/W) | 60 | 1 | uint16 |  |  |  | bool | PB7 | ns=1;i=5173 | Stepper-Treiber global freigeben |
| `stepper1_target` | Holding (R/W) | 61..62 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5174 | Zielposition Stepper 1 |
| `stepper1_speed` | Holding (R/W) | 63 | 1 | uint16 | Schritte/s |  |  | decimal |  | ns=1;i=5175 | Geschwindigkeit Stepper 1 |
| `stepper1_accel` | Holding (R/W) | 64 | 1 | uint16 | Schritte/s^2 |  |  | decimal |  | ns=1;i=5176 | Beschleunigung Stepper 1 |
| `stepper2_target` | Holding (R/W) | 65..66 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5177 | Zielposition Stepper 2 |
| `stepper2_speed` | Holding (R/W) | 67 | 1 | uint16 | Schritte/s |  |  | decimal |  | ns=1;i=5178 | Geschwindigkeit Stepper 2 |
| `stepper2_accel` | Holding (R/W) | 68 | 1 | uint16 | Schritte/s^2 |  |  | decimal |  | ns=1;i=5179 | Beschleunigung Stepper 2 |
| `stepper1_start_homing` | Holding (R/W, Command) | 69 | 1 | uint16 |  | 0 | 255 | decimal |  | ns=1;i=5180 | 1=Homing starten (stoppt Stepper1, sensorloses Homing per StallGuard; beim Start automatisch, wenn die Motorversorgung da ist), 0=erfolgreich beendet, 2=Timeout (kein Anschlag), 3=TMC2209 antwortet nicht |
| `stepper2_start_homing` | Holding (R/W, Command) | 70 | 1 | uint16 |  | 0 | 255 | decimal |  | ns=1;i=5181 | 1=Homing starten (stoppt Stepper2, sensorloses Homing per StallGuard; beim Start automatisch, wenn die Motorversorgung da ist), 0=erfolgreich beendet, 2=Timeout (kein Anschlag), 3=TMC2209 antwortet nicht |

### Stepper-Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `stepper1_position` | Input (R) | 240..241 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5182 | Aktuelle Position Stepper 1 |
| `stepper1_status` | Input (R) | 242 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5183 | Bit0 Enabled, Bit1 Moving, Bit2 Homing fehlgeschlagen, Bit3 InPosition, Bit4 Homing laeuft, Bit5 referenziert (Homing erfolgreich, beim Start oder per StartHoming) |
| `stepper2_position` | Input (R) | 243..244 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5184 | Aktuelle Position Stepper 2 |
| `stepper2_status` | Input (R) | 245 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5185 | Bit0 Enabled, Bit1 Moving, Bit2 Homing fehlgeschlagen, Bit3 InPosition, Bit4 Homing laeuft, Bit5 referenziert (Homing erfolgreich, beim Start oder per StartHoming) |

### ToF-Sensoren

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `tof1_distance_mm` | Input (R) | 140 | 1 | uint16 | mm |  |  | decimal | ToF-Bus 0x09 | ns=1;i=5186 | Abstand Sensor 1 (TOFSense-F2 Mini, ID 1, Adresse 0x09); gilt, wenn Tof1Status 0 ist |
| `tof1_status` | Input (R) | 141 | 1 | uint16 |  |  |  | status | ToF-Bus 0x09 | ns=1;i=5187 | 0 = gueltiger Abstand, 1 = nicht gefunden/antwortet nicht, 2 = keine gueltige Messung (nichts im Messbereich, zu wenig Signal) |
| `tof2_distance_mm` | Input (R) | 142 | 1 | uint16 | mm |  |  | decimal | ToF-Bus 0x0A | ns=1;i=5188 | Abstand Sensor 2 (TOFSense-F2 Mini, ID 2, Adresse 0x0A); gilt, wenn Tof2Status 0 ist |
| `tof2_status` | Input (R) | 143 | 1 | uint16 |  |  |  | status | ToF-Bus 0x0A | ns=1;i=5189 | 0 = gueltiger Abstand, 1 = nicht gefunden/antwortet nicht, 2 = keine gueltige Messung (nichts im Messbereich, zu wenig Signal) |
| `tof3_distance_mm` | Input (R) | 144 | 1 | uint16 | mm |  |  | decimal | ToF-Bus 0x0B | ns=1;i=5190 | Abstand Sensor 3 (TOFSense-F2 Mini, ID 3, Adresse 0x0B); gilt, wenn Tof3Status 0 ist |
| `tof3_status` | Input (R) | 145 | 1 | uint16 |  |  |  | status | ToF-Bus 0x0B | ns=1;i=5191 | 0 = gueltiger Abstand, 1 = nicht gefunden/antwortet nicht, 2 = keine gueltige Messung (nichts im Messbereich, zu wenig Signal) |
| `tof1_signal` | Input (R) | 146 | 1 | uint16 |  |  |  | decimal | ToF-Bus 0x09 | ns=1;i=5192 | Signalstaerke Sensor 1 (groesser = staerkeres Echo, haengt vom Reflexionsgrad des Ziels ab) |
| `tof2_signal` | Input (R) | 147 | 1 | uint16 |  |  |  | decimal | ToF-Bus 0x0A | ns=1;i=5193 | Signalstaerke Sensor 2 |
| `tof3_signal` | Input (R) | 148 | 1 | uint16 |  |  |  | decimal | ToF-Bus 0x0B | ns=1;i=5194 | Signalstaerke Sensor 3 |

### Pneumatikventile

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `valve1` | Holding (R/W) | 20 | 1 | uint16 |  |  |  | bool | Rev1 PD10, Rev2 PA8 | ns=1;i=5195 | Pneumatikventil 1 |
| `valve2` | Holding (R/W) | 21 | 1 | uint16 |  |  |  | bool | Rev1 PD5, Rev2 PC6 | ns=1;i=5196 | Pneumatikventil 2 |
| `valve3` | Holding (R/W) | 22 | 1 | uint16 |  |  |  | bool | PD11 | ns=1;i=5197 | Pneumatikventil 3 |
| `vacuum_valve` | Holding (R/W) | 23 | 1 | uint16 |  |  |  | bool | Rev2 PB14 | ns=1;i=5198 | Vakuumventil (nur Hardware-Revision 2) |
| `vacuum_pump` | Holding (R/W) | 24 | 1 | uint16 |  |  |  | bool | Rev2 PC11 | ns=1;i=5199 | Vakuumpumpe (nur Hardware-Revision 2) |

### FU Kompressor Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `vfd_compressor_enable` | Holding (R/W, Parameter) | 200 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5200 | 0 = Kompressor-PWM (CompressorPwm) frei wie bisher, 1 = der FU-20 stellt CompressorPwm aus seiner Drehzahl (Schreibzugriffe auf CompressorPwm werden dann im naechsten Zyklus ueberschrieben). |
| `vfd_compressor_stw1` | Holding (R/W) | 201 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5201 | Steuerwort STW1 (wirkt bei P0700 = 5): Bit 0 EIN/AUS1, 1 kein AUS2, 2 kein AUS3, 3 Betrieb freigeben, 7 Quittieren (Flanke), 8 JOG, 10 Fuehrung durch Feldbus, 11 Reversieren. Ruhewert 047E hex, Start 047F hex. |
| `vfd_compressor_hsw` | Holding (R/W) | 202 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5202 | Hauptsollwert HSW (wirkt bei P1000 = 5): 4000 hex (16384) = P2000, negativ = links. |
| `vfd_compressor_bop_cmd` | Holding (R/W, Command) | 203 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5203 | Taste am Bedienfeld: 1 EIN, 2 AUS1, 3 AUS2, 4 JOG gedrueckt (alle 500 ms wiederholen), 5 JOG los, 6 Reversieren, 7 Quittieren, 8 Betriebsart HAND/JOG/AUTO, 9/10 MOP +/- 0,1 Hz, 11/12 MOP +/- 1 Hz, 13 Setup verlassen. Die Firmware antwortet mit 0 (ausgefuehrt) oder -1 (abgelehnt). |
| `vfd_compressor_di` | Holding (R/W) | 204 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5204 | Simulierte Digitaleingaenge DI1..DI4 (Bit 0..3), Funktion nach P0701..P0704. |
| `vfd_compressor_ai1` | Holding (R/W) | 205 | 1 | uint16 | 0,01 V | 0 | 1000 | range |  | ns=1;i=5205 | Simulierter Analogeingang AI1, 0..10 V (0,01 V), 10 V = P1082. |
| `vfd_compressor_load_torque` | Holding (R/W, Parameter) | 206 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5206 | Simulierte Last: Lastmoment in Prozent des Motornennmoments (0..200). |
| `vfd_compressor_load_inertia` | Holding (R/W, Parameter) | 207 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5207 | Simulierte Last: Schwungmasse als Vielfaches der Motortraegheit (0,1). |
| `vfd_compressor_mains` | Holding (R/W, Parameter) | 208 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5208 | Simuliertes Netz: 1 = vorhanden, 0 = ausgefallen (Unterspannung F3). |
| `vfd_compressor_pwm_at_rated` | Holding (R/W, Parameter) | 209 | 1 | uint16 | Promille | 0 | 1000 | range |  | ns=1;i=5209 | Tastgrad des Kompressor-MOSFET bei Motornenndrehzahl P0311 (Promille). |
| `vfd_compressor_conn_macro` | Holding (R/W, Command) | 260 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5210 | Verschaltungsmakro Cn anwenden (1 BOP, 2 Klemmen+AI1, 3 Festfrequenzen, 11 Feldbus), nur im Stillstand. Antwort 0 oder -1. |
| `vfd_compressor_app_macro` | Holding (R/W, Command) | 261 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5211 | Anwendungsmakro AP anwenden (10 Pumpe, 20 Luefter, 30 Foerderband), nur im Stillstand. Antwort 0 oder -1. |

### FU Kompressor Parameter

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `vfd_compressor_p0003` | Holding (R/W, Parameter) | 210 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5212 | P0003 Benutzerzugriffsstufe: Bestimmt, welche Parameter im Parametermenue sichtbar sind. |
| `vfd_compressor_p0005` | Holding (R/W, Parameter) | 211 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5213 | P0005 Anzeigeauswahl: Welcher Istwert im Statusbildschirm zuerst angezeigt wird. |
| `vfd_compressor_p0010` | Holding (R/W, Parameter) | 212 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5214 | P0010 Inbetriebnahmeparameter: Muss vor dem Start wieder 0 sein. 30 + P0970 = 1 setzt alles zurueck. |
| `vfd_compressor_p0100` | Holding (R/W, Parameter) | 213 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5215 | P0100 Europa / Nordamerika: 50/60-Hz-Auswahl; setzt Bemessungsfrequenz und Maximalfrequenz vor. |
| `vfd_compressor_p0970` | Holding (R/W, Parameter) | 214 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5216 | P0970 Werkseinstellung laden: Nur wirksam, wenn P0010 = 30. |
| `vfd_compressor_p3900` | Holding (R/W, Parameter) | 215 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5217 | P3900 Ende Schnellinbetriebnahme: Schliesst die Schnellinbetriebnahme ab (nur bei P0010 = 1) und berechnet Motor-Ersatzdaten. |
| `vfd_compressor_p0304` | Holding (R/W, Parameter) | 216 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5218 | P0304 Motorbemessungsspannung: Typenschild: Nennspannung der gewaehlten Schaltung (Stern/Dreieck). |
| `vfd_compressor_p0305` | Holding (R/W, Parameter) | 217 | 1 | uint16 | A |  |  | decimal |  | ns=1;i=5219 | P0305 Motorbemessungsstrom: Typenschild: Nennstrom. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p0307` | Holding (R/W, Parameter) | 218 | 1 | uint16 | kW |  |  | decimal |  | ns=1;i=5220 | P0307 Motorbemessungsleistung: Typenschild: mechanische Nennleistung an der Welle. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p0308` | Holding (R/W, Parameter) | 219 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5221 | P0308 Motorbemessungs-cos phi: Typenschild: Leistungsfaktor. Skalierung: Registerwert = Wert x 1000. |
| `vfd_compressor_p0309` | Holding (R/W, Parameter) | 220 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5222 | P0309 Motorbemessungswirkungsgrad: Typenschild: Wirkungsgrad. Skalierung: Registerwert = Wert x 10. |
| `vfd_compressor_p0310` | Holding (R/W, Parameter) | 221 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5223 | P0310 Motorbemessungsfrequenz: Typenschild: Nennfrequenz. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p0311` | Holding (R/W, Parameter) | 222 | 1 | uint16 | 1/min |  |  | decimal |  | ns=1;i=5224 | P0311 Motorbemessungsdrehzahl: Typenschild: Nenndrehzahl; daraus folgen Polpaarzahl und Nennschlupf. |
| `vfd_compressor_p0335` | Holding (R/W, Parameter) | 223 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5225 | P0335 Motorkuehlung: Eigenbelueftete Motoren kuehlen bei kleiner Drehzahl schlechter (I2t-Modell). |
| `vfd_compressor_p0640` | Holding (R/W, Parameter) | 224 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5226 | P0640 Motorueberlastfaktor: Stromgrenze in % von P0305. Wird sie erreicht, greift der Imax-Regler (Warnung A501). Skalierung: Registerwert = Wert x 10. |
| `vfd_compressor_p1900` | Holding (R/W, Parameter) | 225 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5227 | P1900 Motordatenidentifikation: Misst beim naechsten Start den Staenderwiderstand (simuliert: 3 s, Warnung A541). |
| `vfd_compressor_p0700` | Holding (R/W, Parameter) | 226 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5228 | P0700 Auswahl Befehlsquelle: Woher EIN/AUS und Drehrichtung im AUTO-Betrieb kommen. |
| `vfd_compressor_p1000` | Holding (R/W, Parameter) | 227 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5229 | P1000 Auswahl Frequenzsollwert: Woher der Frequenzsollwert im AUTO-Betrieb kommt. |
| `vfd_compressor_p1040` | Holding (R/W, Parameter) | 228 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5230 | P1040 Sollwert Motorpotentiometer: Sollwert des MOP (mit Auf/Ab im Statusbildschirm verstellbar). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_compressor_p1031` | Holding (R/W, Parameter) | 229 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5231 | P1031 MOP-Sollwert speichern: 1 = MOP-Sollwert bleibt nach AUS erhalten. |
| `vfd_compressor_p1001` | Holding (R/W, Parameter) | 230 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5232 | P1001 Festfrequenz 1: Festfrequenz 1 (DI2 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_compressor_p1002` | Holding (R/W, Parameter) | 231 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5233 | P1002 Festfrequenz 2: Festfrequenz 2 (DI3 bei Makro Cn003). Mehrere aktiv: Summe. Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_compressor_p1003` | Holding (R/W, Parameter) | 232 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5234 | P1003 Festfrequenz 3: Festfrequenz 3 (DI4 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_compressor_p1058` | Holding (R/W, Parameter) | 233 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5235 | P1058 JOG-Frequenz: Tippfrequenz im JOG-Betrieb. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1060` | Holding (R/W, Parameter) | 234 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5236 | P1060 JOG-Hochlaufzeit: Rampe im JOG-Betrieb (bezogen auf P1082). Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1080` | Holding (R/W, Parameter) | 235 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5237 | P1080 Minimalfrequenz: Kleinste Frequenz im Betrieb, unabhaengig vom Sollwert. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1082` | Holding (R/W, Parameter) | 236 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5238 | P1082 Maximalfrequenz: Groesste Frequenz; Bezug fuer die Rampenzeiten und den Analogeingang. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p2000` | Holding (R/W, Parameter) | 237 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5239 | P2000 Bezugsfrequenz: Feldbus-Hauptsollwert 4000 hex (16384) entspricht dieser Frequenz. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1110` | Holding (R/W, Parameter) | 238 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5240 | P1110 Negativen Sollwert sperren: 1 = Reversieren gesperrt (z. B. Foerderband nur vorwaerts). |
| `vfd_compressor_p1120` | Holding (R/W, Parameter) | 239 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5241 | P1120 Hochlaufzeit: Zeit von 0 Hz bis P1082 (Maximalfrequenz), ohne Verrundung. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1121` | Holding (R/W, Parameter) | 240 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5242 | P1121 Ruecklaufzeit: Zeit von P1082 bis 0 Hz bei AUS1. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1130` | Holding (R/W, Parameter) | 241 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5243 | P1130 Verrundungszeit (vereinfacht): S-Kurve: Zeit, in der die Beschleunigung auf- bzw. abgebaut wird (hier eine gemeinsame Zeit fuer alle vier Ecken). Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1135` | Holding (R/W, Parameter) | 242 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5244 | P1135 AUS3-Ruecklaufzeit: Schnellhalt-Rampe. Skalierung: Registerwert = Wert x 100. |
| `vfd_compressor_p1300` | Holding (R/W, Parameter) | 243 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5245 | P1300 Steuerungs-/Regelungsart: Form der Spannungs-Frequenz-Kennlinie. Quadratisch fuer Luefter/Pumpen, linear fuer Foerderbaender. |
| `vfd_compressor_p1310` | Holding (R/W, Parameter) | 244 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5246 | P1310 Spannungsanhebung (Boost) dauernd: Zusaetzliche Spannung bei kleinen Frequenzen gegen Staenderwiderstand. Skalierung: Registerwert = Wert x 10. |
| `vfd_compressor_p1312` | Holding (R/W, Parameter) | 245 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5247 | P1312 Anfahr-Boost: Zusaetzliche Anhebung nur beim Beschleunigen - hilft bei Losbrechmoment (Foerderband). Skalierung: Registerwert = Wert x 10. |
| `vfd_compressor_p1800` | Holding (R/W, Parameter) | 246 | 1 | uint16 | kHz |  |  | decimal |  | ns=1;i=5248 | P1800 Pulsfrequenz: Schaltfrequenz der IGBTs: hoeher = leiser, aber mehr Verluste. |
| `vfd_compressor_p1240` | Holding (R/W, Parameter) | 247 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5249 | P1240 Konfiguration Vdc-Regler: Verlaengert die Ruecklauframpe automatisch, bevor Ueberspannung (F2) auftritt (Warnung A502). |
| `vfd_compressor_p0701` | Holding (R/W, Parameter) | 248 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5250 | P0701 Funktion DI1: Funktion von Digitaleingang 1. |
| `vfd_compressor_p0702` | Holding (R/W, Parameter) | 249 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5251 | P0702 Funktion DI2: Funktion von Digitaleingang 2. |
| `vfd_compressor_p0703` | Holding (R/W, Parameter) | 250 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5252 | P0703 Funktion DI3: Funktion von Digitaleingang 3. |
| `vfd_compressor_p0704` | Holding (R/W, Parameter) | 251 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5253 | P0704 Funktion DI4: Funktion von Digitaleingang 4. |
| `vfd_compressor_p0731` | Holding (R/W, Parameter) | 252 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5254 | P0731 Funktion Relaisausgang DO1: Was der Relaisausgang meldet. |

### FU Kompressor Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `vfd_compressor_zsw1` | Input (R) | 270 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5255 | Zustandswort ZSW1 (r0052): Bit 0 einschaltbereit, 1 betriebsbereit, 2 Betrieb, 3 Stoerung, 4 kein AUS2, 5 kein AUS3, 6 Einschaltsperre, 7 Warnung, 8 Soll = Ist, 9 Fuehrung gefordert, 10 Maximalfrequenz erreicht, 11 Stromgrenze, 14 Motor dreht rechts. |
| `vfd_compressor_hiw` | Input (R) | 271 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5256 | Hauptistwert HIW, normiert wie VfdConveyorHsw (4000 hex = P2000). |
| `vfd_compressor_state` | Input (R) | 272 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5257 | Bit 0..1 Betriebsart (0 AUTO, 1 HAND, 2 JOG), 2..3 AUS-Art (0 keine, 1 AUS1, 2 AUS2, 3 AUS3), 4..5 Befehlsquelle (0 Bedienfeld, 1 Klemmen, 2 Feldbus), 8 Impulse frei, 9 Bedienfeld reversiert. |
| `vfd_compressor_fault` | Input (R) | 273 | 1 | uint16 |  |  |  | status |  | ns=1;i=5258 | Aktive Stoerung F-Nummer (1 Ueberstrom, 2 Ueberspannung, 3 Unterspannung, 11 Motor I2t), 0 = keine. |
| `vfd_compressor_warning` | Input (R) | 274 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5259 | Aktive Warnung A-Nummer (501, 502, 511, 541; die erste), 0 = keine. |
| `vfd_compressor_warning_bits` | Input (R) | 275 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5260 | Alle aktiven Warnungen: Bit 0 A501, 1 A502, 2 A511, 3 A541. |
| `vfd_compressor_r0947` | Input (R) | 276 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5261 | r0947 letzte Stoerung. |
| `vfd_compressor_r0020` | Input (R) | 277 | 1 | int16 | 0,01 Hz |  |  | decimal |  | ns=1;i=5262 | r0020 Frequenzsollwert vor dem Hochlaufgeber (0,01 Hz). |
| `vfd_compressor_r0021` | Input (R) | 278 | 1 | int16 | 0,01 Hz |  |  | decimal |  | ns=1;i=5263 | r0021 Istfrequenz (0,01 Hz). |
| `vfd_compressor_r0022` | Input (R) | 279 | 1 | int16 | 1/min |  |  | decimal |  | ns=1;i=5264 | r0022 Drehzahl. |
| `vfd_compressor_r0025` | Input (R) | 280 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5265 | r0025 Ausgangsspannung. |
| `vfd_compressor_r0026` | Input (R) | 281 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5266 | r0026 Zwischenkreisspannung. |
| `vfd_compressor_r0027` | Input (R) | 282 | 1 | uint16 | 0,01 A |  |  | decimal |  | ns=1;i=5267 | r0027 Ausgangsstrom (0,01 A). |
| `vfd_compressor_r0031` | Input (R) | 283 | 1 | int16 | 0,01 Nm |  |  | decimal |  | ns=1;i=5268 | r0031 Drehmoment (0,01 Nm). |
| `vfd_compressor_r0032` | Input (R) | 284 | 1 | int16 | W |  |  | decimal |  | ns=1;i=5269 | r0032 Wirkleistung. |
| `vfd_compressor_r0034` | Input (R) | 285 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5270 | r0034 Motorauslastung I2t (100 = Warnung A511, 110 = Stoerung F11). |
| `vfd_compressor_ident_remaining` | Input (R) | 286 | 1 | uint16 | 0,1 s |  |  | decimal |  | ns=1;i=5271 | Restzeit der Motordatenidentifikation (0,1 s). |
| `vfd_compressor_param_error` | Input (R) | 287 | 1 | uint16 |  |  |  | status |  | ns=1;i=5272 | Letzter abgelehnter Parameterzugriff: 1 Wertebereich, 2 kein Auswahlwert, 3 nur bei P0010 = 1, 4 nur im Stillstand, 5 ohne Wirkung (P0970/P3900). |
| `vfd_compressor_param_error_par` | Input (R) | 288 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5273 | Nummer des zuletzt abgelehnten Parameters (z. B. 1120). |

### FU Foerderband Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `vfd_conveyor_enable` | Holding (R/W, Parameter) | 300 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5274 | 0 = Foerderband-PWM (ConveyorPwm) frei wie bisher, 1 = der FU-20 stellt ConveyorPwm aus seiner Drehzahl (Schreibzugriffe auf ConveyorPwm werden dann im naechsten Zyklus ueberschrieben). |
| `vfd_conveyor_stw1` | Holding (R/W) | 301 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5275 | Steuerwort STW1 (wirkt bei P0700 = 5): Bit 0 EIN/AUS1, 1 kein AUS2, 2 kein AUS3, 3 Betrieb freigeben, 7 Quittieren (Flanke), 8 JOG, 10 Fuehrung durch Feldbus, 11 Reversieren. Ruhewert 047E hex, Start 047F hex. |
| `vfd_conveyor_hsw` | Holding (R/W) | 302 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5276 | Hauptsollwert HSW (wirkt bei P1000 = 5): 4000 hex (16384) = P2000, negativ = links. |
| `vfd_conveyor_bop_cmd` | Holding (R/W, Command) | 303 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5277 | Taste am Bedienfeld: 1 EIN, 2 AUS1, 3 AUS2, 4 JOG gedrueckt (alle 500 ms wiederholen), 5 JOG los, 6 Reversieren, 7 Quittieren, 8 Betriebsart HAND/JOG/AUTO, 9/10 MOP +/- 0,1 Hz, 11/12 MOP +/- 1 Hz, 13 Setup verlassen. Die Firmware antwortet mit 0 (ausgefuehrt) oder -1 (abgelehnt). |
| `vfd_conveyor_di` | Holding (R/W) | 304 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5278 | Simulierte Digitaleingaenge DI1..DI4 (Bit 0..3), Funktion nach P0701..P0704. |
| `vfd_conveyor_ai1` | Holding (R/W) | 305 | 1 | uint16 | 0,01 V | 0 | 1000 | range |  | ns=1;i=5279 | Simulierter Analogeingang AI1, 0..10 V (0,01 V), 10 V = P1082. |
| `vfd_conveyor_load_torque` | Holding (R/W, Parameter) | 306 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5280 | Simulierte Last: Lastmoment in Prozent des Motornennmoments (0..200). |
| `vfd_conveyor_load_inertia` | Holding (R/W, Parameter) | 307 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5281 | Simulierte Last: Schwungmasse als Vielfaches der Motortraegheit (0,1). |
| `vfd_conveyor_mains` | Holding (R/W, Parameter) | 308 | 1 | uint16 |  |  |  | bool |  | ns=1;i=5282 | Simuliertes Netz: 1 = vorhanden, 0 = ausgefallen (Unterspannung F3). |
| `vfd_conveyor_pwm_at_rated` | Holding (R/W, Parameter) | 309 | 1 | uint16 | Promille | 0 | 1000 | range |  | ns=1;i=5283 | Tastgrad des Foerderband-MOSFET bei Motornenndrehzahl P0311 (Promille). |
| `vfd_conveyor_conn_macro` | Holding (R/W, Command) | 360 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5284 | Verschaltungsmakro Cn anwenden (1 BOP, 2 Klemmen+AI1, 3 Festfrequenzen, 11 Feldbus), nur im Stillstand. Antwort 0 oder -1. |
| `vfd_conveyor_app_macro` | Holding (R/W, Command) | 361 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5285 | Anwendungsmakro AP anwenden (10 Pumpe, 20 Luefter, 30 Foerderband), nur im Stillstand. Antwort 0 oder -1. |

### FU Foerderband Parameter

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `vfd_conveyor_p0003` | Holding (R/W, Parameter) | 310 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5286 | P0003 Benutzerzugriffsstufe: Bestimmt, welche Parameter im Parametermenue sichtbar sind. |
| `vfd_conveyor_p0005` | Holding (R/W, Parameter) | 311 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5287 | P0005 Anzeigeauswahl: Welcher Istwert im Statusbildschirm zuerst angezeigt wird. |
| `vfd_conveyor_p0010` | Holding (R/W, Parameter) | 312 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5288 | P0010 Inbetriebnahmeparameter: Muss vor dem Start wieder 0 sein. 30 + P0970 = 1 setzt alles zurueck. |
| `vfd_conveyor_p0100` | Holding (R/W, Parameter) | 313 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5289 | P0100 Europa / Nordamerika: 50/60-Hz-Auswahl; setzt Bemessungsfrequenz und Maximalfrequenz vor. |
| `vfd_conveyor_p0970` | Holding (R/W, Parameter) | 314 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5290 | P0970 Werkseinstellung laden: Nur wirksam, wenn P0010 = 30. |
| `vfd_conveyor_p3900` | Holding (R/W, Parameter) | 315 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5291 | P3900 Ende Schnellinbetriebnahme: Schliesst die Schnellinbetriebnahme ab (nur bei P0010 = 1) und berechnet Motor-Ersatzdaten. |
| `vfd_conveyor_p0304` | Holding (R/W, Parameter) | 316 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5292 | P0304 Motorbemessungsspannung: Typenschild: Nennspannung der gewaehlten Schaltung (Stern/Dreieck). |
| `vfd_conveyor_p0305` | Holding (R/W, Parameter) | 317 | 1 | uint16 | A |  |  | decimal |  | ns=1;i=5293 | P0305 Motorbemessungsstrom: Typenschild: Nennstrom. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p0307` | Holding (R/W, Parameter) | 318 | 1 | uint16 | kW |  |  | decimal |  | ns=1;i=5294 | P0307 Motorbemessungsleistung: Typenschild: mechanische Nennleistung an der Welle. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p0308` | Holding (R/W, Parameter) | 319 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5295 | P0308 Motorbemessungs-cos phi: Typenschild: Leistungsfaktor. Skalierung: Registerwert = Wert x 1000. |
| `vfd_conveyor_p0309` | Holding (R/W, Parameter) | 320 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5296 | P0309 Motorbemessungswirkungsgrad: Typenschild: Wirkungsgrad. Skalierung: Registerwert = Wert x 10. |
| `vfd_conveyor_p0310` | Holding (R/W, Parameter) | 321 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5297 | P0310 Motorbemessungsfrequenz: Typenschild: Nennfrequenz. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p0311` | Holding (R/W, Parameter) | 322 | 1 | uint16 | 1/min |  |  | decimal |  | ns=1;i=5298 | P0311 Motorbemessungsdrehzahl: Typenschild: Nenndrehzahl; daraus folgen Polpaarzahl und Nennschlupf. |
| `vfd_conveyor_p0335` | Holding (R/W, Parameter) | 323 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5299 | P0335 Motorkuehlung: Eigenbelueftete Motoren kuehlen bei kleiner Drehzahl schlechter (I2t-Modell). |
| `vfd_conveyor_p0640` | Holding (R/W, Parameter) | 324 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5300 | P0640 Motorueberlastfaktor: Stromgrenze in % von P0305. Wird sie erreicht, greift der Imax-Regler (Warnung A501). Skalierung: Registerwert = Wert x 10. |
| `vfd_conveyor_p1900` | Holding (R/W, Parameter) | 325 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5301 | P1900 Motordatenidentifikation: Misst beim naechsten Start den Staenderwiderstand (simuliert: 3 s, Warnung A541). |
| `vfd_conveyor_p0700` | Holding (R/W, Parameter) | 326 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5302 | P0700 Auswahl Befehlsquelle: Woher EIN/AUS und Drehrichtung im AUTO-Betrieb kommen. |
| `vfd_conveyor_p1000` | Holding (R/W, Parameter) | 327 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5303 | P1000 Auswahl Frequenzsollwert: Woher der Frequenzsollwert im AUTO-Betrieb kommt. |
| `vfd_conveyor_p1040` | Holding (R/W, Parameter) | 328 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5304 | P1040 Sollwert Motorpotentiometer: Sollwert des MOP (mit Auf/Ab im Statusbildschirm verstellbar). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_conveyor_p1031` | Holding (R/W, Parameter) | 329 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5305 | P1031 MOP-Sollwert speichern: 1 = MOP-Sollwert bleibt nach AUS erhalten. |
| `vfd_conveyor_p1001` | Holding (R/W, Parameter) | 330 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5306 | P1001 Festfrequenz 1: Festfrequenz 1 (DI2 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_conveyor_p1002` | Holding (R/W, Parameter) | 331 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5307 | P1002 Festfrequenz 2: Festfrequenz 2 (DI3 bei Makro Cn003). Mehrere aktiv: Summe. Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_conveyor_p1003` | Holding (R/W, Parameter) | 332 | 1 | int16 | Hz |  |  | decimal |  | ns=1;i=5308 | P1003 Festfrequenz 3: Festfrequenz 3 (DI4 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz. |
| `vfd_conveyor_p1058` | Holding (R/W, Parameter) | 333 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5309 | P1058 JOG-Frequenz: Tippfrequenz im JOG-Betrieb. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1060` | Holding (R/W, Parameter) | 334 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5310 | P1060 JOG-Hochlaufzeit: Rampe im JOG-Betrieb (bezogen auf P1082). Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1080` | Holding (R/W, Parameter) | 335 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5311 | P1080 Minimalfrequenz: Kleinste Frequenz im Betrieb, unabhaengig vom Sollwert. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1082` | Holding (R/W, Parameter) | 336 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5312 | P1082 Maximalfrequenz: Groesste Frequenz; Bezug fuer die Rampenzeiten und den Analogeingang. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p2000` | Holding (R/W, Parameter) | 337 | 1 | uint16 | Hz |  |  | decimal |  | ns=1;i=5313 | P2000 Bezugsfrequenz: Feldbus-Hauptsollwert 4000 hex (16384) entspricht dieser Frequenz. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1110` | Holding (R/W, Parameter) | 338 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5314 | P1110 Negativen Sollwert sperren: 1 = Reversieren gesperrt (z. B. Foerderband nur vorwaerts). |
| `vfd_conveyor_p1120` | Holding (R/W, Parameter) | 339 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5315 | P1120 Hochlaufzeit: Zeit von 0 Hz bis P1082 (Maximalfrequenz), ohne Verrundung. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1121` | Holding (R/W, Parameter) | 340 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5316 | P1121 Ruecklaufzeit: Zeit von P1082 bis 0 Hz bei AUS1. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1130` | Holding (R/W, Parameter) | 341 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5317 | P1130 Verrundungszeit (vereinfacht): S-Kurve: Zeit, in der die Beschleunigung auf- bzw. abgebaut wird (hier eine gemeinsame Zeit fuer alle vier Ecken). Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1135` | Holding (R/W, Parameter) | 342 | 1 | uint16 | s |  |  | decimal |  | ns=1;i=5318 | P1135 AUS3-Ruecklaufzeit: Schnellhalt-Rampe. Skalierung: Registerwert = Wert x 100. |
| `vfd_conveyor_p1300` | Holding (R/W, Parameter) | 343 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5319 | P1300 Steuerungs-/Regelungsart: Form der Spannungs-Frequenz-Kennlinie. Quadratisch fuer Luefter/Pumpen, linear fuer Foerderbaender. |
| `vfd_conveyor_p1310` | Holding (R/W, Parameter) | 344 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5320 | P1310 Spannungsanhebung (Boost) dauernd: Zusaetzliche Spannung bei kleinen Frequenzen gegen Staenderwiderstand. Skalierung: Registerwert = Wert x 10. |
| `vfd_conveyor_p1312` | Holding (R/W, Parameter) | 345 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5321 | P1312 Anfahr-Boost: Zusaetzliche Anhebung nur beim Beschleunigen - hilft bei Losbrechmoment (Foerderband). Skalierung: Registerwert = Wert x 10. |
| `vfd_conveyor_p1800` | Holding (R/W, Parameter) | 346 | 1 | uint16 | kHz |  |  | decimal |  | ns=1;i=5322 | P1800 Pulsfrequenz: Schaltfrequenz der IGBTs: hoeher = leiser, aber mehr Verluste. |
| `vfd_conveyor_p1240` | Holding (R/W, Parameter) | 347 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5323 | P1240 Konfiguration Vdc-Regler: Verlaengert die Ruecklauframpe automatisch, bevor Ueberspannung (F2) auftritt (Warnung A502). |
| `vfd_conveyor_p0701` | Holding (R/W, Parameter) | 348 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5324 | P0701 Funktion DI1: Funktion von Digitaleingang 1. |
| `vfd_conveyor_p0702` | Holding (R/W, Parameter) | 349 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5325 | P0702 Funktion DI2: Funktion von Digitaleingang 2. |
| `vfd_conveyor_p0703` | Holding (R/W, Parameter) | 350 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5326 | P0703 Funktion DI3: Funktion von Digitaleingang 3. |
| `vfd_conveyor_p0704` | Holding (R/W, Parameter) | 351 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5327 | P0704 Funktion DI4: Funktion von Digitaleingang 4. |
| `vfd_conveyor_p0731` | Holding (R/W, Parameter) | 352 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5328 | P0731 Funktion Relaisausgang DO1: Was der Relaisausgang meldet. |

### FU Foerderband Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `vfd_conveyor_zsw1` | Input (R) | 300 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5329 | Zustandswort ZSW1 (r0052): Bit 0 einschaltbereit, 1 betriebsbereit, 2 Betrieb, 3 Stoerung, 4 kein AUS2, 5 kein AUS3, 6 Einschaltsperre, 7 Warnung, 8 Soll = Ist, 9 Fuehrung gefordert, 10 Maximalfrequenz erreicht, 11 Stromgrenze, 14 Motor dreht rechts. |
| `vfd_conveyor_hiw` | Input (R) | 301 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5330 | Hauptistwert HIW, normiert wie VfdConveyorHsw (4000 hex = P2000). |
| `vfd_conveyor_state` | Input (R) | 302 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5331 | Bit 0..1 Betriebsart (0 AUTO, 1 HAND, 2 JOG), 2..3 AUS-Art (0 keine, 1 AUS1, 2 AUS2, 3 AUS3), 4..5 Befehlsquelle (0 Bedienfeld, 1 Klemmen, 2 Feldbus), 8 Impulse frei, 9 Bedienfeld reversiert. |
| `vfd_conveyor_fault` | Input (R) | 303 | 1 | uint16 |  |  |  | status |  | ns=1;i=5332 | Aktive Stoerung F-Nummer (1 Ueberstrom, 2 Ueberspannung, 3 Unterspannung, 11 Motor I2t), 0 = keine. |
| `vfd_conveyor_warning` | Input (R) | 304 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5333 | Aktive Warnung A-Nummer (501, 502, 511, 541; die erste), 0 = keine. |
| `vfd_conveyor_warning_bits` | Input (R) | 305 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5334 | Alle aktiven Warnungen: Bit 0 A501, 1 A502, 2 A511, 3 A541. |
| `vfd_conveyor_r0947` | Input (R) | 306 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5335 | r0947 letzte Stoerung. |
| `vfd_conveyor_r0020` | Input (R) | 307 | 1 | int16 | 0,01 Hz |  |  | decimal |  | ns=1;i=5336 | r0020 Frequenzsollwert vor dem Hochlaufgeber (0,01 Hz). |
| `vfd_conveyor_r0021` | Input (R) | 308 | 1 | int16 | 0,01 Hz |  |  | decimal |  | ns=1;i=5337 | r0021 Istfrequenz (0,01 Hz). |
| `vfd_conveyor_r0022` | Input (R) | 309 | 1 | int16 | 1/min |  |  | decimal |  | ns=1;i=5338 | r0022 Drehzahl. |
| `vfd_conveyor_r0025` | Input (R) | 310 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5339 | r0025 Ausgangsspannung. |
| `vfd_conveyor_r0026` | Input (R) | 311 | 1 | uint16 | V |  |  | decimal |  | ns=1;i=5340 | r0026 Zwischenkreisspannung. |
| `vfd_conveyor_r0027` | Input (R) | 312 | 1 | uint16 | 0,01 A |  |  | decimal |  | ns=1;i=5341 | r0027 Ausgangsstrom (0,01 A). |
| `vfd_conveyor_r0031` | Input (R) | 313 | 1 | int16 | 0,01 Nm |  |  | decimal |  | ns=1;i=5342 | r0031 Drehmoment (0,01 Nm). |
| `vfd_conveyor_r0032` | Input (R) | 314 | 1 | int16 | W |  |  | decimal |  | ns=1;i=5343 | r0032 Wirkleistung. |
| `vfd_conveyor_r0034` | Input (R) | 315 | 1 | uint16 | % |  |  | decimal |  | ns=1;i=5344 | r0034 Motorauslastung I2t (100 = Warnung A511, 110 = Stoerung F11). |
| `vfd_conveyor_ident_remaining` | Input (R) | 316 | 1 | uint16 | 0,1 s |  |  | decimal |  | ns=1;i=5345 | Restzeit der Motordatenidentifikation (0,1 s). |
| `vfd_conveyor_param_error` | Input (R) | 317 | 1 | uint16 |  |  |  | status |  | ns=1;i=5346 | Letzter abgelehnter Parameterzugriff: 1 Wertebereich, 2 kein Auswahlwert, 3 nur bei P0010 = 1, 4 nur im Stillstand, 5 ohne Wirkung (P0970/P3900). |
| `vfd_conveyor_param_error_par` | Input (R) | 318 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5347 | Nummer des zuletzt abgelehnten Parameters (z. B. 1120). |

### Waegetransmitter

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `wt_firmware_version` | Input (R) | 400 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5348 | Firmware-Version des Transmitters (100 = 1.00) |
| `wt_instrument_type` | Input (R) | 401 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5349 | Geraetetyp (40 = WT-40) |
| `wt_program_type` | Input (R) | 404 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5350 | Programmtyp (0 = BASE: Waegen mit 3 Grenzwerten) |
| `wt_command` | Holding (R/W, Command) | 405 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5351 | Befehlsregister: 7 Tarieren, 8 Nullstellen, 9 Tara loeschen, 99 Einstellungen speichern, 100 Nullpunkt kalibrieren (Waage leer), 101 Kalibrieren mit Gewicht WtCalibrationWeight, 104 Kalibrierung mit Gewicht verwerfen (zurueck zur theoretischen), 130 Tara-Vorgabe WtPresetTare, 65xx Einstellung ueber WtExchange lesen/schreiben (docs/waegetransmitter.md). Die FCU setzt das Register nach Annahme auf 0; das Ergebnis steht in WtCommandResult. |
| `wt_status` | Input (R) | 406 | 1 | Bitfeld (WtStatusBits) |  |  |  | binary |  | ns=1;i=5352 | Statusregister (siehe WtStatusBits) |
| `wt_gross_weight` | Input (R) | 407..408 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5353 | Bruttogewicht, Betrag ohne Komma (Vorzeichen: WtStatus Bit 7) |
| `wt_net_weight` | Input (R) | 409..410 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5354 | Nettogewicht, Betrag ohne Komma (Vorzeichen: WtStatus Bit 8) |
| `wt_divisions_units` | Input (R) | 413 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5355 | High-Byte Einheit (0 kg, 1 g), Low-Byte Ziffernschritt-Index (9 = 0,1 ... 3 = 10) |
| `wt_inputs` | Input (R) | 416 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5356 | Digitaleingaenge: Bit 0 Eingang 1, Bit 1 Eingang 2 |
| `wt_outputs` | Holding (R/W) | 417 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5357 | Schaltausgaenge: Bit 0..2 = Ausgang 1..3 geschlossen. Schreibbar fuer Ausgaenge mit Funktion "fernbedient"; die anderen Bits ueberschreibt die FCU. |
| `wt_setpoint1` | Holding (R/W) | 418..419 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5358 | Grenzwert 1 (ohne Komma) |
| `wt_setpoint2` | Holding (R/W) | 420..421 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5359 | Grenzwert 2 (ohne Komma) |
| `wt_setpoint3` | Holding (R/W) | 422..423 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5360 | Grenzwert 3 (ohne Komma) |
| `wt_hysteresis1` | Holding (R/W) | 438..439 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5361 | Hysterese 1 (ohne Komma) |
| `wt_hysteresis2` | Holding (R/W) | 440..441 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5362 | Hysterese 2 (ohne Komma) |
| `wt_hysteresis3` | Holding (R/W) | 442..443 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5363 | Hysterese 3 (ohne Komma) |
| `wt_exchange` | Holding (R/W) | 450..451 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5364 | Austauschregister R1/W1 fuer die Befehle 65xx (Einstellung lesen/schreiben) |
| `wt_calibration_weight` | Holding (R/W) | 464..465 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5365 | Kalibriergewicht fuer Befehl 101 (ohne Komma); die FCU setzt es nach erfolgreicher Kalibrierung auf 0 |
| `wt_analog_zero` | Holding (R/W) | 466..467 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5366 | Analogausgang: Gewicht bei Bereichsanfang (4 mA / 0 mA / 0 V), ohne Komma |
| `wt_analog_full_scale` | Holding (R/W) | 468..469 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5367 | Analogausgang: Gewicht bei Bereichsende (20 mA / 10 V / 5 V), ohne Komma |
| `wt_preset_tare` | Holding (R/W) | 472..473 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5368 | Tara-Vorgabe fuer Befehl 130 (ohne Komma) |
| `wt_full_scale` | Holding (R/W) | 474..475 | 2 | uint32[^byteorder] |  | 1 | 999999 | decimal |  | ns=1;i=5369 | Nennlast (Messbereichsendwert) in ganzen Einheiten, z. B. 1000 g |
| `wt_sensitivity` | Holding (R/W) | 476..477 | 2 | uint32[^byteorder] |  | 50000 | 700000 | decimal |  | ns=1;i=5370 | Kennwert der Waegezelle in mV/V x 100000 (z. B. 100000 = 1,00000 mV/V) |
| `wt_division` | Holding (R/W) | 478 | 1 | uint16 |  | 3 | 12 | decimal |  | ns=1;i=5371 | Ziffernschritt-Index (3 = 10, 4 = 5, 5 = 2, 6 = 1, 7 = 0,5, 8 = 0,2, 9 = 0,1, 10 = 0,05, 11 = 0,02, 12 = 0,01) |
| `wt_unit` | Holding (R/W) | 479 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5372 | Einheit: 0 = kg, 1 = g |
| `wt_max_capacity` | Holding (R/W) | 480..481 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5373 | Hoechstlast (ohne Komma); Ueberlast ab Hoechstlast + 9 d. 0 = Nennlast |
| `wt_filter` | Holding (R/W) | 482 | 1 | uint16 |  | 0 | 9 | decimal |  | ns=1;i=5374 | Filterstufe 0..9 (gleitender Mittelwert, ca. 0,05 ... 7 s) |
| `wt_stability_range` | Holding (R/W) | 483 | 1 | uint16 |  | 1 | 10 | decimal |  | ns=1;i=5375 | Stillstandsbereich in Ziffernschritten (1..10) |
| `wt_stability_time` | Holding (R/W) | 484 | 1 | uint16 | 0.1s | 1 | 30 | decimal |  | ns=1;i=5376 | Stillstandszeit in 0,1 s (1..30) |
| `wt_zero_range` | Holding (R/W) | 485..486 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5377 | Nullstellbereich: Summe aller Nullstellungen hoechstens +/- dieses Gewicht (ohne Komma) |
| `wt_zero_tracking` | Holding (R/W) | 487 | 1 | uint16 |  | 0 | 5 | decimal |  | ns=1;i=5378 | Nullnachfuehrung in Ziffernschritten (0 = aus, 1..5) |
| `wt_power_on_zero` | Holding (R/W) | 488..489 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5379 | Einschalt-Nullstellen: beim Start auf Null, wenn \|Brutto\| hoechstens so gross (0 = aus) |
| `wt_underload` | Holding (R/W) | 490..491 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5380 | Unterlastgrenze: Meldung, wenn Brutto kleiner als -Wert (ohne Komma) |
| `wt_output1_config` | Holding (R/W) | 492 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5381 | Ausgang 1: Bit 0..2 Funktion (0 aus, 1 Gewicht, 2 Gewicht bei Stillstand, 3 Sammelalarm, 4 fernbedient), Bit 4 Bezug Netto, Bit 5 Oeffner, Bit 8..15 Verzoegerung in 0,1 s |
| `wt_output2_config` | Holding (R/W) | 493 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5382 | Ausgang 2 (wie WtOutput1Config) |
| `wt_output3_config` | Holding (R/W) | 494 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5383 | Ausgang 3 (wie WtOutput1Config) |
| `wt_input_config` | Holding (R/W) | 495 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5384 | Eingangsfunktionen: Bit 0..3 Eingang 1, Bit 4..7 Eingang 2 (0 keine, 1 Nullstellen, 2 Tarieren, 3 Tara loeschen, 4 Anzeige halten) |
| `wt_analog_config` | Holding (R/W) | 496 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5385 | Analogausgang: 0 = 4..20 mA, 1 = 0..20 mA, 2 = 0..10 V, 3 = 0..5 V; Bit 4 Bezug Netto |
| `wt_input_terminals` | Holding (R/W) | 497 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5386 | Virtuelle Eingangsklemmen (Bit 0 Eingang 1, Bit 1 Eingang 2): die FCU hat keine eigenen 24-V-Eingaenge fuer den Transmitter, SPS oder Web-Oberflaeche schalten sie hier |
| `wt_signal_source` | Holding (R/W) | 498 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5387 | Messsignal-Quelle: 0 = Waegezelle A (HX711), 1 = Simulation (WtSimulatedRaw, z. B. von der Web-Oberflaeche mit virtuellen Gewichten) |
| `wt_simulated_raw` | Holding (R/W) | 452..453 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5388 | Simulierter A/D-Wert (wie Register 220: 1 mV/V = 2147484) |
| `wt_fault_simulation` | Holding (R/W) | 499 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5389 | Fehler-Simulation fuer den Unterricht: Bit 0 Speisung/Fuehler unterbrochen, Bit 1 Signalleitung unterbrochen, Bit 2 Signalleitungen kurzgeschlossen, Bit 3 Signal verpolt |
| `wt_command_result` | Input (R) | 420 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5390 | Ergebnis des letzten Befehls: 0 ausgefuehrt, 1 laeuft (wartet auf Stillstand), 2 kein Stillstand, 3 ausserhalb des Bereichs, 4 Stoerung steht an, 5 Kalibrierung abgelehnt, 6 unbekannter Befehl, 7 Wert ungueltig, 8 Speichern fehlgeschlagen |
| `wt_ext_status` | Input (R) | 421 | 1 | Bitfeld (WtExtStatusBits) |  |  |  | binary |  | ns=1;i=5391 | Weitere Zustaende (siehe WtExtStatusBits) |
| `wt_raw_counts` | Input (R) | 422..423 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5392 | A/D-Rohwert, der verarbeitet wird (nach Quelle und Fehler-Simulation) |
| `wt_signal` | Input (R) | 424..425 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5393 | Messsignal in mV/V x 100000 (mV/V-Test) |
| `wt_calibration_zero` | Input (R) | 426..427 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5394 | Kalibrierung: A/D-Wert des Nullpunkts (Waage leer) |
| `wt_calibration_span` | Input (R) | 428..429 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5395 | Kalibrierung: A/D-Spanne fuer die Nennlast (theoretisch: Kennwert x 2147484) |
| `wt_analog_value` | Input (R) | 430 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5396 | Analogausgang in uA (Strom) bzw. mV (Spannung) |
| `wt_gross_signed` | Input (R) | 432..433 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5397 | Bruttogewicht mit Vorzeichen (ohne Komma) - bequemer als Betrag + Statusbit |
| `wt_net_signed` | Input (R) | 434..435 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5398 | Nettogewicht mit Vorzeichen (ohne Komma) |
| `wt_zero_offset` | Input (R) | 436..437 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5399 | Nullstellspeicher: Summe aller Nullstellungen seit der Kalibrierung (ohne Komma) |
| `wt_tare` | Input (R) | 438..439 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5400 | Aktive Tara (ohne Komma) |

### WS2812

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ws2812_ch1_pattern` | Holding (R/W) | 100 | 1 | uint16 |  |  |  | decimal | PE5/TIM15_CH1 | ns=1;i=5401 | Lichtmuster (0 aus, 1 rot, 2 gelb, 3 gruen, 4 blau/weiss); 0xFFFF: einzelne LEDs ueber WS2812_CH1_PIXEL gesetzt |
| `ws2812_ch2_pattern` | Holding (R/W) | 101 | 1 | uint16 |  |  |  | decimal | PE6/TIM15_CH2 | ns=1;i=5402 | Farbe aus der Palette (0 schwarz, 1 rot, 2 gruen, 3 blau, 4 weiss, 5 gelb, 6 cyan, 7 magenta); 0xFFFF: ueber WS2812_CH2_PIXEL gesetzt |
| `ws2812_ch1_pixel` | Holding (R/W, Command) | 102..103 | 2 | uint32[^byteorder] |  |  |  | index-rgb565 | PE5/TIM15_CH1 | ns=1;i=5403 | Eine LED des Streifens setzen: hohes Wort LED-Index (0..7), niedriges Wort Farbe RGB565; beide Worte in einem Schreibvorgang; liest danach 0xFFFFFFFF (bereit) |
| `ws2812_ch2_pixel` | Holding (R/W, Command) | 104..105 | 2 | uint32[^byteorder] |  |  |  | index-rgb565 | PE6/TIM15_CH2 | ns=1;i=5404 | Die einzelne LED setzen: hohes Wort LED-Index (0), niedriges Wort Farbe RGB565; beide Worte in einem Schreibvorgang; liest danach 0xFFFFFFFF (bereit) |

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
| 119 | 1 | Stromversorgung | `pwr_efuse_good` | uint16 |  |
| 120 | 1 | Stromversorgung | `pwr_usb_vbus` | uint16 |  |
| 140 | 1 | ToF-Sensoren | `tof1_distance_mm` | uint16 | mm |
| 141 | 1 | ToF-Sensoren | `tof1_status` | uint16 |  |
| 142 | 1 | ToF-Sensoren | `tof2_distance_mm` | uint16 | mm |
| 143 | 1 | ToF-Sensoren | `tof2_status` | uint16 |  |
| 144 | 1 | ToF-Sensoren | `tof3_distance_mm` | uint16 | mm |
| 145 | 1 | ToF-Sensoren | `tof3_status` | uint16 |  |
| 146 | 1 | ToF-Sensoren | `tof1_signal` | uint16 |  |
| 147 | 1 | ToF-Sensoren | `tof2_signal` | uint16 |  |
| 148 | 1 | ToF-Sensoren | `tof3_signal` | uint16 |  |
| 160 | 1 | Blockerkennung | `block_slot` | uint16 |  |
| 161 | 1 | Blockerkennung | `block_count` | uint16 |  |
| 162 | 1 | Blockerkennung | `block_source` | uint16 |  |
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
| 258 | 1 | RoArm-M3 Status | `ro_arm_supply_mv` | uint16 | mV |
| 260 | 1 | Malibotti Status | `malibotti_status` | Bitfeld (MalibottiStatusBits) |  |
| 261 | 1 | Malibotti Status | `malibotti_active_mission` | int16 |  |
| 270 | 1 | FU Kompressor Status | `vfd_compressor_zsw1` | uint16 |  |
| 271 | 1 | FU Kompressor Status | `vfd_compressor_hiw` | int16 |  |
| 272 | 1 | FU Kompressor Status | `vfd_compressor_state` | uint16 |  |
| 273 | 1 | FU Kompressor Status | `vfd_compressor_fault` | uint16 |  |
| 274 | 1 | FU Kompressor Status | `vfd_compressor_warning` | uint16 |  |
| 275 | 1 | FU Kompressor Status | `vfd_compressor_warning_bits` | uint16 |  |
| 276 | 1 | FU Kompressor Status | `vfd_compressor_r0947` | uint16 |  |
| 277 | 1 | FU Kompressor Status | `vfd_compressor_r0020` | int16 | 0,01 Hz |
| 278 | 1 | FU Kompressor Status | `vfd_compressor_r0021` | int16 | 0,01 Hz |
| 279 | 1 | FU Kompressor Status | `vfd_compressor_r0022` | int16 | 1/min |
| 280 | 1 | FU Kompressor Status | `vfd_compressor_r0025` | uint16 | V |
| 281 | 1 | FU Kompressor Status | `vfd_compressor_r0026` | uint16 | V |
| 282 | 1 | FU Kompressor Status | `vfd_compressor_r0027` | uint16 | 0,01 A |
| 283 | 1 | FU Kompressor Status | `vfd_compressor_r0031` | int16 | 0,01 Nm |
| 284 | 1 | FU Kompressor Status | `vfd_compressor_r0032` | int16 | W |
| 285 | 1 | FU Kompressor Status | `vfd_compressor_r0034` | uint16 | % |
| 286 | 1 | FU Kompressor Status | `vfd_compressor_ident_remaining` | uint16 | 0,1 s |
| 287 | 1 | FU Kompressor Status | `vfd_compressor_param_error` | uint16 |  |
| 288 | 1 | FU Kompressor Status | `vfd_compressor_param_error_par` | uint16 |  |
| 300 | 1 | FU Foerderband Status | `vfd_conveyor_zsw1` | uint16 |  |
| 301 | 1 | FU Foerderband Status | `vfd_conveyor_hiw` | int16 |  |
| 302 | 1 | FU Foerderband Status | `vfd_conveyor_state` | uint16 |  |
| 303 | 1 | FU Foerderband Status | `vfd_conveyor_fault` | uint16 |  |
| 304 | 1 | FU Foerderband Status | `vfd_conveyor_warning` | uint16 |  |
| 305 | 1 | FU Foerderband Status | `vfd_conveyor_warning_bits` | uint16 |  |
| 306 | 1 | FU Foerderband Status | `vfd_conveyor_r0947` | uint16 |  |
| 307 | 1 | FU Foerderband Status | `vfd_conveyor_r0020` | int16 | 0,01 Hz |
| 308 | 1 | FU Foerderband Status | `vfd_conveyor_r0021` | int16 | 0,01 Hz |
| 309 | 1 | FU Foerderband Status | `vfd_conveyor_r0022` | int16 | 1/min |
| 310 | 1 | FU Foerderband Status | `vfd_conveyor_r0025` | uint16 | V |
| 311 | 1 | FU Foerderband Status | `vfd_conveyor_r0026` | uint16 | V |
| 312 | 1 | FU Foerderband Status | `vfd_conveyor_r0027` | uint16 | 0,01 A |
| 313 | 1 | FU Foerderband Status | `vfd_conveyor_r0031` | int16 | 0,01 Nm |
| 314 | 1 | FU Foerderband Status | `vfd_conveyor_r0032` | int16 | W |
| 315 | 1 | FU Foerderband Status | `vfd_conveyor_r0034` | uint16 | % |
| 316 | 1 | FU Foerderband Status | `vfd_conveyor_ident_remaining` | uint16 | 0,1 s |
| 317 | 1 | FU Foerderband Status | `vfd_conveyor_param_error` | uint16 |  |
| 318 | 1 | FU Foerderband Status | `vfd_conveyor_param_error_par` | uint16 |  |
| 400 | 1 | Waegetransmitter | `wt_firmware_version` | uint16 |  |
| 401 | 1 | Waegetransmitter | `wt_instrument_type` | uint16 |  |
| 404 | 1 | Waegetransmitter | `wt_program_type` | uint16 |  |
| 406 | 1 | Waegetransmitter | `wt_status` | Bitfeld (WtStatusBits) |  |
| 407..408 | 2 | Waegetransmitter | `wt_gross_weight` | uint32[^byteorder] |  |
| 409..410 | 2 | Waegetransmitter | `wt_net_weight` | uint32[^byteorder] |  |
| 413 | 1 | Waegetransmitter | `wt_divisions_units` | uint16 |  |
| 416 | 1 | Waegetransmitter | `wt_inputs` | uint16 |  |
| 420 | 1 | Waegetransmitter | `wt_command_result` | uint16 |  |
| 421 | 1 | Waegetransmitter | `wt_ext_status` | Bitfeld (WtExtStatusBits) |  |
| 422..423 | 2 | Waegetransmitter | `wt_raw_counts` | int32[^byteorder] |  |
| 424..425 | 2 | Waegetransmitter | `wt_signal` | int32[^byteorder] |  |
| 426..427 | 2 | Waegetransmitter | `wt_calibration_zero` | int32[^byteorder] |  |
| 428..429 | 2 | Waegetransmitter | `wt_calibration_span` | int32[^byteorder] |  |
| 430 | 1 | Waegetransmitter | `wt_analog_value` | uint16 |  |
| 432..433 | 2 | Waegetransmitter | `wt_gross_signed` | int32[^byteorder] |  |
| 434..435 | 2 | Waegetransmitter | `wt_net_signed` | int32[^byteorder] |  |
| 436..437 | 2 | Waegetransmitter | `wt_zero_offset` | int32[^byteorder] |  |
| 438..439 | 2 | Waegetransmitter | `wt_tare` | int32[^byteorder] |  |
| 500 | 1 | IO-Link-Sensor Prozessdaten | `iol_pd_in` | uint16 |  |
| 501 | 1 | IO-Link-Sensor Prozessdaten | `iol_level` | uint16 | Digits |
| 502 | 1 | IO-Link-Sensor Prozessdaten | `iol_quality_of_run` | uint16 | 0,01 |
| 503 | 1 | IO-Link-Sensor Prozessdaten | `iol_device_status` | uint16 |  |
| 504 | 1 | IO-Link-Sensor Prozessdaten | `iol_teach_result` | uint16 |  |
| 505 | 1 | IO-Link-Sensor Prozessdaten | `iol_quality_of_teach` | uint16 | % |
| 506 | 1 | IO-Link-Sensor Prozessdaten | `iol_event1` | uint16 |  |
| 507 | 1 | IO-Link-Sensor Prozessdaten | `iol_event2` | uint16 |  |
| 508 | 1 | IO-Link-Sensor Prozessdaten | `iol_event3` | uint16 |  |
| 509 | 1 | IO-Link-Sensor Prozessdaten | `iol_event_counter` | uint16 |  |
| 510 | 1 | IO-Link-Sensor Prozessdaten | `iol_last_event_code` | uint16 |  |
| 511 | 1 | IO-Link-Sensor Prozessdaten | `iol_last_event_mode` | uint16 |  |
| 512 | 1 | IO-Link-Sensor Prozessdaten | `iol_teach_flash` | uint16 |  |
| 513..514 | 2 | IO-Link-Sensor Prozessdaten | `iol_switch_count` | uint32[^byteorder] |  |
| 515..516 | 2 | IO-Link-Sensor Prozessdaten | `iol_operating_hours` | uint32[^byteorder] | h |
| 517 | 1 | IO-Link-Sensor Prozessdaten | `iol_port_state` | uint16 |  |
| 518 | 1 | IO-Link-Sensor Prozessdaten | `iol_temperature` | int16 | degC |
| 519 | 1 | IO-Link-Sensor Prozessdaten | `iol_command_result` | uint16 |  |
| 520 | 1 | IO-Link-Sensor Prozessdaten | `iol_object1` | uint16 |  |
| 521 | 1 | IO-Link-Sensor Prozessdaten | `iol_object1_x` | int16 | mm |
| 522 | 1 | IO-Link-Sensor Prozessdaten | `iol_object2` | uint16 |  |
| 523 | 1 | IO-Link-Sensor Prozessdaten | `iol_object2_x` | int16 | mm |
| 524 | 1 | IO-Link-Sensor Prozessdaten | `iol_object3` | uint16 |  |
| 525 | 1 | IO-Link-Sensor Prozessdaten | `iol_object3_x` | int16 | mm |
| 526 | 1 | IO-Link-Sensor Prozessdaten | `iol_object4` | uint16 |  |
| 527 | 1 | IO-Link-Sensor Prozessdaten | `iol_object4_x` | int16 | mm |
| 528 | 1 | IO-Link-Sensor Prozessdaten | `iol_dirt` | uint16 | Promille |
| 529 | 1 | IO-Link-Sensor Prozessdaten | `iol_serial` | uint16 |  |
| 530 | 1 | IO-Link-Sensor Prozessdaten | `iol_belt_speed` | uint16 | mm/s |
| 540 | 1 | IO-Link-Sensor Prozessdaten | `iol_history0_code` | uint16 |  |
| 541 | 1 | IO-Link-Sensor Prozessdaten | `iol_history0_mode` | uint16 |  |
| 542 | 1 | IO-Link-Sensor Prozessdaten | `iol_history1_code` | uint16 |  |
| 543 | 1 | IO-Link-Sensor Prozessdaten | `iol_history1_mode` | uint16 |  |
| 544 | 1 | IO-Link-Sensor Prozessdaten | `iol_history2_code` | uint16 |  |
| 545 | 1 | IO-Link-Sensor Prozessdaten | `iol_history2_mode` | uint16 |  |
| 546 | 1 | IO-Link-Sensor Prozessdaten | `iol_history3_code` | uint16 |  |
| 547 | 1 | IO-Link-Sensor Prozessdaten | `iol_history3_mode` | uint16 |  |
| 548 | 1 | IO-Link-Sensor Prozessdaten | `iol_history4_code` | uint16 |  |
| 549 | 1 | IO-Link-Sensor Prozessdaten | `iol_history4_mode` | uint16 |  |
| 550 | 1 | IO-Link-Sensor Prozessdaten | `iol_history5_code` | uint16 |  |
| 551 | 1 | IO-Link-Sensor Prozessdaten | `iol_history5_mode` | uint16 |  |
| 552 | 1 | IO-Link-Sensor Prozessdaten | `iol_history6_code` | uint16 |  |
| 553 | 1 | IO-Link-Sensor Prozessdaten | `iol_history6_mode` | uint16 |  |
| 554 | 1 | IO-Link-Sensor Prozessdaten | `iol_history7_code` | uint16 |  |
| 555 | 1 | IO-Link-Sensor Prozessdaten | `iol_history7_mode` | uint16 |  |
| 556 | 1 | IO-Link-Sensor Prozessdaten | `iol_lb1_gpio` | uint16 |  |
| 557 | 1 | IO-Link-Sensor Prozessdaten | `iol_lb1_mixed` | uint16 |  |
| 558 | 1 | IO-Link-Sensor Prozessdaten | `iol_lb1_simulated` | uint16 |  |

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
| 200 | 1 | FU Kompressor Steuerung | `vfd_compressor_enable` | uint16 |  |
| 201 | 1 | FU Kompressor Steuerung | `vfd_compressor_stw1` | uint16 |  |
| 202 | 1 | FU Kompressor Steuerung | `vfd_compressor_hsw` | int16 |  |
| 203 | 1 | FU Kompressor Steuerung | `vfd_compressor_bop_cmd` | int16 |  |
| 204 | 1 | FU Kompressor Steuerung | `vfd_compressor_di` | uint16 |  |
| 205 | 1 | FU Kompressor Steuerung | `vfd_compressor_ai1` | uint16 | 0,01 V |
| 206 | 1 | FU Kompressor Steuerung | `vfd_compressor_load_torque` | uint16 | % |
| 207 | 1 | FU Kompressor Steuerung | `vfd_compressor_load_inertia` | uint16 |  |
| 208 | 1 | FU Kompressor Steuerung | `vfd_compressor_mains` | uint16 |  |
| 209 | 1 | FU Kompressor Steuerung | `vfd_compressor_pwm_at_rated` | uint16 | Promille |
| 210 | 1 | FU Kompressor Parameter | `vfd_compressor_p0003` | uint16 |  |
| 211 | 1 | FU Kompressor Parameter | `vfd_compressor_p0005` | uint16 |  |
| 212 | 1 | FU Kompressor Parameter | `vfd_compressor_p0010` | uint16 |  |
| 213 | 1 | FU Kompressor Parameter | `vfd_compressor_p0100` | uint16 |  |
| 214 | 1 | FU Kompressor Parameter | `vfd_compressor_p0970` | uint16 |  |
| 215 | 1 | FU Kompressor Parameter | `vfd_compressor_p3900` | uint16 |  |
| 216 | 1 | FU Kompressor Parameter | `vfd_compressor_p0304` | uint16 | V |
| 217 | 1 | FU Kompressor Parameter | `vfd_compressor_p0305` | uint16 | A |
| 218 | 1 | FU Kompressor Parameter | `vfd_compressor_p0307` | uint16 | kW |
| 219 | 1 | FU Kompressor Parameter | `vfd_compressor_p0308` | uint16 |  |
| 220 | 1 | FU Kompressor Parameter | `vfd_compressor_p0309` | uint16 | % |
| 221 | 1 | FU Kompressor Parameter | `vfd_compressor_p0310` | uint16 | Hz |
| 222 | 1 | FU Kompressor Parameter | `vfd_compressor_p0311` | uint16 | 1/min |
| 223 | 1 | FU Kompressor Parameter | `vfd_compressor_p0335` | uint16 |  |
| 224 | 1 | FU Kompressor Parameter | `vfd_compressor_p0640` | uint16 | % |
| 225 | 1 | FU Kompressor Parameter | `vfd_compressor_p1900` | uint16 |  |
| 226 | 1 | FU Kompressor Parameter | `vfd_compressor_p0700` | uint16 |  |
| 227 | 1 | FU Kompressor Parameter | `vfd_compressor_p1000` | uint16 |  |
| 228 | 1 | FU Kompressor Parameter | `vfd_compressor_p1040` | int16 | Hz |
| 229 | 1 | FU Kompressor Parameter | `vfd_compressor_p1031` | uint16 |  |
| 230 | 1 | FU Kompressor Parameter | `vfd_compressor_p1001` | int16 | Hz |
| 231 | 1 | FU Kompressor Parameter | `vfd_compressor_p1002` | int16 | Hz |
| 232 | 1 | FU Kompressor Parameter | `vfd_compressor_p1003` | int16 | Hz |
| 233 | 1 | FU Kompressor Parameter | `vfd_compressor_p1058` | uint16 | Hz |
| 234 | 1 | FU Kompressor Parameter | `vfd_compressor_p1060` | uint16 | s |
| 235 | 1 | FU Kompressor Parameter | `vfd_compressor_p1080` | uint16 | Hz |
| 236 | 1 | FU Kompressor Parameter | `vfd_compressor_p1082` | uint16 | Hz |
| 237 | 1 | FU Kompressor Parameter | `vfd_compressor_p2000` | uint16 | Hz |
| 238 | 1 | FU Kompressor Parameter | `vfd_compressor_p1110` | uint16 |  |
| 239 | 1 | FU Kompressor Parameter | `vfd_compressor_p1120` | uint16 | s |
| 240 | 1 | FU Kompressor Parameter | `vfd_compressor_p1121` | uint16 | s |
| 241 | 1 | FU Kompressor Parameter | `vfd_compressor_p1130` | uint16 | s |
| 242 | 1 | FU Kompressor Parameter | `vfd_compressor_p1135` | uint16 | s |
| 243 | 1 | FU Kompressor Parameter | `vfd_compressor_p1300` | uint16 |  |
| 244 | 1 | FU Kompressor Parameter | `vfd_compressor_p1310` | uint16 | % |
| 245 | 1 | FU Kompressor Parameter | `vfd_compressor_p1312` | uint16 | % |
| 246 | 1 | FU Kompressor Parameter | `vfd_compressor_p1800` | uint16 | kHz |
| 247 | 1 | FU Kompressor Parameter | `vfd_compressor_p1240` | uint16 |  |
| 248 | 1 | FU Kompressor Parameter | `vfd_compressor_p0701` | uint16 |  |
| 249 | 1 | FU Kompressor Parameter | `vfd_compressor_p0702` | uint16 |  |
| 250 | 1 | FU Kompressor Parameter | `vfd_compressor_p0703` | uint16 |  |
| 251 | 1 | FU Kompressor Parameter | `vfd_compressor_p0704` | uint16 |  |
| 252 | 1 | FU Kompressor Parameter | `vfd_compressor_p0731` | uint16 |  |
| 260 | 1 | FU Kompressor Steuerung | `vfd_compressor_conn_macro` | int16 |  |
| 261 | 1 | FU Kompressor Steuerung | `vfd_compressor_app_macro` | int16 |  |
| 300 | 1 | FU Foerderband Steuerung | `vfd_conveyor_enable` | uint16 |  |
| 301 | 1 | FU Foerderband Steuerung | `vfd_conveyor_stw1` | uint16 |  |
| 302 | 1 | FU Foerderband Steuerung | `vfd_conveyor_hsw` | int16 |  |
| 303 | 1 | FU Foerderband Steuerung | `vfd_conveyor_bop_cmd` | int16 |  |
| 304 | 1 | FU Foerderband Steuerung | `vfd_conveyor_di` | uint16 |  |
| 305 | 1 | FU Foerderband Steuerung | `vfd_conveyor_ai1` | uint16 | 0,01 V |
| 306 | 1 | FU Foerderband Steuerung | `vfd_conveyor_load_torque` | uint16 | % |
| 307 | 1 | FU Foerderband Steuerung | `vfd_conveyor_load_inertia` | uint16 |  |
| 308 | 1 | FU Foerderband Steuerung | `vfd_conveyor_mains` | uint16 |  |
| 309 | 1 | FU Foerderband Steuerung | `vfd_conveyor_pwm_at_rated` | uint16 | Promille |
| 310 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0003` | uint16 |  |
| 311 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0005` | uint16 |  |
| 312 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0010` | uint16 |  |
| 313 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0100` | uint16 |  |
| 314 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0970` | uint16 |  |
| 315 | 1 | FU Foerderband Parameter | `vfd_conveyor_p3900` | uint16 |  |
| 316 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0304` | uint16 | V |
| 317 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0305` | uint16 | A |
| 318 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0307` | uint16 | kW |
| 319 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0308` | uint16 |  |
| 320 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0309` | uint16 | % |
| 321 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0310` | uint16 | Hz |
| 322 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0311` | uint16 | 1/min |
| 323 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0335` | uint16 |  |
| 324 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0640` | uint16 | % |
| 325 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1900` | uint16 |  |
| 326 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0700` | uint16 |  |
| 327 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1000` | uint16 |  |
| 328 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1040` | int16 | Hz |
| 329 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1031` | uint16 |  |
| 330 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1001` | int16 | Hz |
| 331 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1002` | int16 | Hz |
| 332 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1003` | int16 | Hz |
| 333 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1058` | uint16 | Hz |
| 334 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1060` | uint16 | s |
| 335 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1080` | uint16 | Hz |
| 336 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1082` | uint16 | Hz |
| 337 | 1 | FU Foerderband Parameter | `vfd_conveyor_p2000` | uint16 | Hz |
| 338 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1110` | uint16 |  |
| 339 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1120` | uint16 | s |
| 340 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1121` | uint16 | s |
| 341 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1130` | uint16 | s |
| 342 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1135` | uint16 | s |
| 343 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1300` | uint16 |  |
| 344 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1310` | uint16 | % |
| 345 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1312` | uint16 | % |
| 346 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1800` | uint16 | kHz |
| 347 | 1 | FU Foerderband Parameter | `vfd_conveyor_p1240` | uint16 |  |
| 348 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0701` | uint16 |  |
| 349 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0702` | uint16 |  |
| 350 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0703` | uint16 |  |
| 351 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0704` | uint16 |  |
| 352 | 1 | FU Foerderband Parameter | `vfd_conveyor_p0731` | uint16 |  |
| 360 | 1 | FU Foerderband Steuerung | `vfd_conveyor_conn_macro` | int16 |  |
| 361 | 1 | FU Foerderband Steuerung | `vfd_conveyor_app_macro` | int16 |  |
| 405 | 1 | Waegetransmitter | `wt_command` | uint16 |  |
| 417 | 1 | Waegetransmitter | `wt_outputs` | uint16 |  |
| 418..419 | 2 | Waegetransmitter | `wt_setpoint1` | int32[^byteorder] |  |
| 420..421 | 2 | Waegetransmitter | `wt_setpoint2` | int32[^byteorder] |  |
| 422..423 | 2 | Waegetransmitter | `wt_setpoint3` | int32[^byteorder] |  |
| 438..439 | 2 | Waegetransmitter | `wt_hysteresis1` | int32[^byteorder] |  |
| 440..441 | 2 | Waegetransmitter | `wt_hysteresis2` | int32[^byteorder] |  |
| 442..443 | 2 | Waegetransmitter | `wt_hysteresis3` | int32[^byteorder] |  |
| 450..451 | 2 | Waegetransmitter | `wt_exchange` | int32[^byteorder] |  |
| 452..453 | 2 | Waegetransmitter | `wt_simulated_raw` | int32[^byteorder] |  |
| 464..465 | 2 | Waegetransmitter | `wt_calibration_weight` | int32[^byteorder] |  |
| 466..467 | 2 | Waegetransmitter | `wt_analog_zero` | int32[^byteorder] |  |
| 468..469 | 2 | Waegetransmitter | `wt_analog_full_scale` | int32[^byteorder] |  |
| 472..473 | 2 | Waegetransmitter | `wt_preset_tare` | int32[^byteorder] |  |
| 474..475 | 2 | Waegetransmitter | `wt_full_scale` | uint32[^byteorder] |  |
| 476..477 | 2 | Waegetransmitter | `wt_sensitivity` | uint32[^byteorder] |  |
| 478 | 1 | Waegetransmitter | `wt_division` | uint16 |  |
| 479 | 1 | Waegetransmitter | `wt_unit` | uint16 |  |
| 480..481 | 2 | Waegetransmitter | `wt_max_capacity` | uint32[^byteorder] |  |
| 482 | 1 | Waegetransmitter | `wt_filter` | uint16 |  |
| 483 | 1 | Waegetransmitter | `wt_stability_range` | uint16 |  |
| 484 | 1 | Waegetransmitter | `wt_stability_time` | uint16 | 0.1s |
| 485..486 | 2 | Waegetransmitter | `wt_zero_range` | uint32[^byteorder] |  |
| 487 | 1 | Waegetransmitter | `wt_zero_tracking` | uint16 |  |
| 488..489 | 2 | Waegetransmitter | `wt_power_on_zero` | uint32[^byteorder] |  |
| 490..491 | 2 | Waegetransmitter | `wt_underload` | uint32[^byteorder] |  |
| 492 | 1 | Waegetransmitter | `wt_output1_config` | uint16 |  |
| 493 | 1 | Waegetransmitter | `wt_output2_config` | uint16 |  |
| 494 | 1 | Waegetransmitter | `wt_output3_config` | uint16 |  |
| 495 | 1 | Waegetransmitter | `wt_input_config` | uint16 |  |
| 496 | 1 | Waegetransmitter | `wt_analog_config` | uint16 |  |
| 497 | 1 | Waegetransmitter | `wt_input_terminals` | uint16 |  |
| 498 | 1 | Waegetransmitter | `wt_signal_source` | uint16 |  |
| 499 | 1 | Waegetransmitter | `wt_fault_simulation` | uint16 |  |
| 500 | 1 | IO-Link-Sensor Parameter | `iol_sp1` | uint16 | Digits |
| 501 | 1 | IO-Link-Sensor Parameter | `iol_sp2` | uint16 | Digits |
| 502 | 1 | IO-Link-Sensor Parameter | `iol_logic1` | uint16 |  |
| 503 | 1 | IO-Link-Sensor Parameter | `iol_mode1` | uint16 |  |
| 504 | 1 | IO-Link-Sensor Parameter | `iol_hyst1` | uint16 | Digits |
| 505 | 1 | IO-Link-Sensor Parameter | `iol_sp1_b` | uint16 | Digits |
| 506 | 1 | IO-Link-Sensor Parameter | `iol_sp2_b` | uint16 | Digits |
| 507 | 1 | IO-Link-Sensor Parameter | `iol_logic2` | uint16 |  |
| 508 | 1 | IO-Link-Sensor Parameter | `iol_mode2` | uint16 |  |
| 509 | 1 | IO-Link-Sensor Parameter | `iol_hyst2` | uint16 | Digits |
| 510 | 1 | IO-Link-Sensor Parameter | `iol_teach_mode` | uint16 |  |
| 511 | 1 | IO-Link-Sensor Parameter | `iol_timer_mode` | uint16 |  |
| 512 | 1 | IO-Link-Sensor Parameter | `iol_time1` | uint16 | ms |
| 513 | 1 | IO-Link-Sensor Parameter | `iol_time2` | uint16 | ms |
| 514 | 1 | IO-Link-Sensor Parameter | `iol_pin2_config` | uint16 |  |
| 515 | 1 | IO-Link-Sensor Parameter | `iol_out_type` | uint16 |  |
| 516 | 1 | IO-Link-Sensor Parameter | `iol_out_type2` | uint16 |  |
| 517 | 1 | IO-Link-Sensor Parameter | `iol_qor_warn` | uint16 |  |
| 518 | 1 | IO-Link-Sensor Parameter | `iol_access_locks` | uint16 |  |
| 519 | 1 | IO-Link-Sensor Parameter | `iol_find_me` | uint16 |  |
| 520 | 1 | IO-Link-Sensor Parameter | `iol_sender_off` | uint16 |  |
| 521 | 1 | IO-Link-Sensor Parameter | `iol_teach_channel` | uint16 |  |
| 522 | 1 | IO-Link-Sensor Parameter | `iol_system_command` | uint16 |  |
| 523 | 1 | IO-Link-Sensor Parameter | `iol_local_ui` | uint16 |  |
| 524 | 1 | IO-Link-Sensor Parameter | `iol_isdu_index` | uint16 |  |
| 525 | 1 | IO-Link-Sensor Parameter | `iol_isdu_subindex` | uint16 |  |
| 526 | 1 | IO-Link-Sensor Parameter | `iol_isdu_control` | uint16 |  |
| 527 | 1 | IO-Link-Sensor Parameter | `iol_isdu_status` | uint16 |  |
| 528 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data0` | uint16 |  |
| 529 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data1` | uint16 |  |
| 530 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data2` | uint16 |  |
| 531 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data3` | uint16 |  |
| 532 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data4` | uint16 |  |
| 533 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data5` | uint16 |  |
| 534 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data6` | uint16 |  |
| 535 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data7` | uint16 |  |
| 536 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data8` | uint16 |  |
| 537 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data9` | uint16 |  |
| 538 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data10` | uint16 |  |
| 539 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data11` | uint16 |  |
| 540 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data12` | uint16 |  |
| 541 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data13` | uint16 |  |
| 542 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data14` | uint16 |  |
| 543 | 1 | IO-Link-Sensor Parameter | `iol_isdu_data15` | uint16 |  |
| 544 | 1 | IO-Link-Sensor Parameter | `iol_port_mode` | uint16 |  |
| 545 | 1 | IO-Link-Sensor Parameter | `iol_port_validation` | uint16 |  |
| 546 | 1 | IO-Link-Sensor Parameter | `iol_port_ds_mode` | uint16 |  |
| 547 | 1 | IO-Link-Sensor Parameter | `iol_port_action` | uint16 |  |
| 560 | 1 | IO-Link-Sensor Szene | `iol_scene_speed_source` | uint16 |  |
| 561 | 1 | IO-Link-Sensor Szene | `iol_scene_speed` | uint16 | mm/s |
| 562 | 1 | IO-Link-Sensor Szene | `iol_scene_objects` | uint16 |  |
| 563 | 1 | IO-Link-Sensor Szene | `iol_scene_gap` | uint16 | mm |
| 564 | 1 | IO-Link-Sensor Szene | `iol_scene_beam_height` | uint16 | mm |
| 565 | 1 | IO-Link-Sensor Szene | `iol_scene_distance` | uint16 | mm |
| 566 | 1 | IO-Link-Sensor Szene | `iol_scene_align` | uint16 |  |
| 567 | 1 | IO-Link-Sensor Szene | `iol_scene_dirt_rate` | uint16 | %/min |
| 568 | 1 | IO-Link-Sensor Szene | `iol_scene_hold` | uint16 |  |
| 569 | 1 | IO-Link-Sensor Szene | `iol_scene_faults` | uint16 |  |
| 570 | 1 | IO-Link-Sensor Szene | `iol_scene_action` | uint16 |  |
| 571 | 1 | IO-Link-Sensor Szene | `iol_scene_run` | uint16 |  |
| 572 | 1 | IO-Link-Sensor Szene | `iol_lightbarrier1_source` | uint16 |  |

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

### WtStatusBits

Bits des Statusregisters WtStatus (wie SR1 des Vorbilds).

| Bit | Name |
|---:|---|
| 0 | `CellError` |
| 1 | `AdError` |
| 2 | `MaxExceeded` |
| 3 | `Over110Percent` |
| 4 | `GrossOutOfRange` |
| 5 | `NetOutOfRange` |
| 7 | `GrossNegative` |
| 8 | `NetNegative` |
| 10 | `NetMode` |
| 11 | `Stable` |
| 12 | `CenterOfZero` |
| 15 | `ReferenceMissing` |

### WtExtStatusBits

Bits von WtExtStatus (FCU-Erweiterung, beim Vorbild nicht vorhanden).

| Bit | Name |
|---:|---|
| 0 | `Underload` |
| 1 | `Hold` |
| 2 | `CommandBusy` |
| 3 | `RealCalibration` |
| 4 | `Simulation` |
| 5 | `NotStored` |

[^byteorder]: Byte-Order durchgehend Big-Endian ("ABCD"): Jedes Register wird High-Byte zuerst uebertragen (Modbus-Standard), und bei 32-Bit-Werten liegt das hoeherwertige Wort (High-Word) auf der niedrigeren Adresse, das niederwertige Wort (Low-Word) auf der Adresse +1. Vorzeichenbehaftete Werte (int32) sind im Zweierkomplement codiert. Structs bestehen aus 32-Bit-Feldern in Deklarationsreihenfolge, jedes Feld ebenfalls High-Word zuerst.

    Beispiel: `scale_a_weight` (int32, Input-Register 220..221) mit dem Wert -100000 = 0xFFFE7960 (Zweierkomplement):

    - Register 220 (High-Word) = 0xFFFE, Register 221 (Low-Word) = 0x7960
    - Datenbytes in der FC04-Antwort (ab Startadresse 220, Anzahl 2): `FF FE 79 60`
    - Zusammensetzen: `(0xFFFE << 16) | 0x7960` = 0xFFFE7960, als int32 interpretiert -100000
    - Bei Clients mit einstellbarer Wort-Reihenfolge (z. B. "Word Swap"/"CDAB") also KEINEN Wort-Tausch waehlen.
