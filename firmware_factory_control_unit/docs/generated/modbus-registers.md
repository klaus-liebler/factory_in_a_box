<!-- GENERIERT von UniversalRegisterAccess -- nicht von Hand editieren. Aenderungen gehoeren in die jeweilige Schema-*.cs-Datei, anschliessend die Codegenerierung erneut ausfuehren. -->

# Modbus-Register

Input-Register (nur lesen): Funktionscode 04. Holding-Register (lesen/schreiben): Funktionscodes 03/06/16. Adressen sind 0-basiert (PDU-Adresse). Mehrwort-Werte belegen aufeinanderfolgende Register[^byteorder].

| Bank | Anzahl Register-Definitionen | Adressbereich |
|---|---|---|
| Input | 87 | 0..439 |
| Holding | 56 | 20..499 |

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

### Digitaleingaenge

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `gpio1` | Input (R) | 185 | 1 | uint16 |  |  |  | bool | Rev3 PE2 | ns=1;i=5029 | GPIO 1 (J30), binaerer Eingang, aktiv=HIGH (interner Pull-down) -- nur Hardware-Revision 3 |
| `gpio2` | Input (R) | 186 | 1 | uint16 |  |  |  | bool | Rev3 PE3 | ns=1;i=5030 | GPIO 2 (J31), binaerer Eingang, aktiv=HIGH (interner Pull-down) -- nur Hardware-Revision 3 |

### Lichtschranken

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `lightbarrier1` | Input (R) | 180 | 1 | uint16 |  |  |  | bool | Rev1 PC6, Rev2 PC7 | ns=1;i=5031 | Lichtschranke 1 (NPN, aktiv=LOW) |
| `lightbarrier2` | Input (R) | 181 | 1 | uint16 |  |  |  | bool | Rev1 PC7, Rev2 PC8 | ns=1;i=5032 | Lichtschranke 2 (NPN, aktiv=LOW) |
| `lightbarrier3` | Input (R) | 182 | 1 | uint16 |  |  |  | bool | Rev1 PC8 | ns=1;i=5033 | Lichtschranke 3 (NPN, aktiv=LOW) -- nur Hardware-Revision 1 |

### Malibotti Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `malibotti_mission_control` | Holding (R/W, Command) | 111 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5034 | Mission-Start/-Status wie RoArmMissionControl: >0 = Mission mit dieser Nummer starten bzw. sie laeuft, 0 = Leerlauf/letzter Lauf erfolgreich, <0 = Leerlauf/letzter Lauf mit Fehlercode -Wert (-1 Roboter antwortet nicht, -2 Mission unbekannt, -3 abgebrochen, sonst Fehler des Roboters). Ein Schreiben wird nur angenommen, wenn der Wert <=0 ist; waehrend einer Mission schreibt die Firmware die laufende Nummer zurueck. Nur Hardware-Revision 3 (USART6, J16). |

### Malibotti Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `malibotti_status` | Input (R) | 260 | 1 | Bitfeld (MalibottiStatusBits) |  |  |  | binary |  | ns=1;i=5035 | Status-Bitfeld (siehe MalibottiStatusBits) |
| `malibotti_active_mission` | Input (R) | 261 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5036 | Die Mission, die der Roboter gerade abarbeitet (0: keine) |

### Motor-PWM

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `conveyor_pwm` | Holding (R/W) | 40 | 1 | uint16 | Promille | 0 | 1000 | range | TIM4_CH3/PD14 | ns=1;i=5037 | Foerderband-Motor Duty |
| `compressor_pwm` | Holding (R/W) | 41 | 1 | uint16 | Promille | 0 | 1000 | range | TIM4_CH4/PD15 | ns=1;i=5038 | Kompressor-Motor Duty |

### Stromversorgung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `pwr_bus_voltage_mv` | Input (R) | 110 | 1 | uint16 | mV |  |  | decimal | I2C_4 | ns=1;i=5039 | Busspannung (INA226, 2 mOhm Shunt) |
| `pwr_shunt_voltage_uv` | Input (R) | 111 | 1 | int16 | uV |  |  | decimal | I2C_4 | ns=1;i=5040 | Shunt-Spannung (INA226, 2 mOhm Shunt) |
| `pwr_current_ma` | Input (R) | 112 | 1 | int16 | mA |  |  | decimal | I2C_4 | ns=1;i=5041 | Stromaufnahme (INA226, 2 mOhm Shunt) |
| `pwr_power_mw` | Input (R) | 113 | 1 | uint16 | mW |  |  | decimal | I2C_4 | ns=1;i=5042 | Leistungsaufnahme (INA226) |
| `pwr_pd_voltage_mv` | Input (R) | 114 | 1 | uint16 | mV |  |  | decimal |  | ns=1;i=5043 | Aktiv ausgehandelte USB-PD-Spannung, PDSink::activeVoltage |
| `pwr_pd_current_ma` | Input (R) | 115 | 1 | uint16 | mA |  |  | decimal |  | ns=1;i=5044 | Aktiv ausgehandelter USB-PD-Maximalstrom, PDSink::activeCurrent |
| `pwr_pd_status` | Input (R) | 116 | 1 | uint16 |  |  |  | status |  | ns=1;i=5045 | 0 = verbunden und Spannung eingestellt, 1 = verbunden aber Spannung nicht einstellbar, 2 = kein USB-PD-Netzteil erkannt |
| `pwr_status` | Input (R) | 117 | 1 | uint16 |  |  |  | status | I2C_4 | ns=1;i=5046 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = INA226 nicht erkannt/Init fehlgeschlagen) |
| `pwr_pd_protocol` | Input (R) | 118 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5047 | USB-Ladeprotokoll (Bitfeld wie CH224Q-Register 0x09): Bit0 BC, Bit1 QC2, Bit2 QC3, Bit3 PD, Bit4 EPR ausgehandelt; Bit5 Netzteil bietet EPR, Bit6 bietet AVS (Revision 3: CH224Q ueber I2C; Revision 1: nur Bit3 vom eigenen USB-PD-Sink; Revision 2: 0) |

### Drucksensor

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `pressure_raw` | Input (R) | 200 | 1 | uint16 |  |  |  | decimal | PA4 | ns=1;i=5048 | Analoger Drucksensor, Rohwert (ADC1 CH10) |

### RoArm-M3 Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ro_arm_mission_control` | Holding (R/W, Command) | 110 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5049 | Mission-Start/-Status: >0 = Mission mit diesem Index laeuft, 0 = Leerlauf/letzter Lauf erfolgreich, <0 = Leerlauf/letzter Lauf mit Fehlercode -Wert. Ein Schreiben durch den Client wird nur uebernommen, wenn der aktuelle Wert <=0 ist; versucht ein Client waehrend einer laufenden Mission zu ueberschreiben, schreibt die Firmware im naechsten Zyklus (<=50ms) den tatsaechlich laufenden Index zurueck (siehe RoArmSetupAndLoop::Loop()). |

### RoArm-M3 Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `status` | Input (R) | 250 | 1 | Bitfeld (RoArmStatusBits) |  |  |  | binary |  | ns=1;i=5050 | Status-Bitfeld (siehe RoArmStatusBits) |
| `ro_arm_active_mission` | Input (R) | 251 | 1 | int16 |  |  |  | decimal |  | ns=1;i=5051 | Spiegel von RoArmMissionControl fuer lesende OPC-UA-/Modbus-Clients |
| `ro_arm_joint1_angle_centi_deg` | Input (R) | 252 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5052 | Aktueller Winkel Gelenk 1 (Base) |
| `ro_arm_joint2_angle_centi_deg` | Input (R) | 253 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5053 | Aktueller Winkel Gelenk 2 (Shoulder) |
| `ro_arm_joint3_angle_centi_deg` | Input (R) | 254 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5054 | Aktueller Winkel Gelenk 3 (Elbow) |
| `ro_arm_joint4_angle_centi_deg` | Input (R) | 255 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5055 | Aktueller Winkel Gelenk 4 (Wrist) |
| `ro_arm_joint5_angle_centi_deg` | Input (R) | 256 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5056 | Aktueller Winkel Gelenk 5 (Roll) |
| `ro_arm_joint6_angle_centi_deg` | Input (R) | 257 | 1 | int16 | 0.01deg |  |  | decimal |  | ns=1;i=5057 | Aktueller Winkel Gelenk 6 (Gripper) |

### Waegezelle

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `scale_a_weight` | Input (R) | 220..221 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5058 | Gewicht Waegezelle A |
| `scale_a_status` | Input (R) | 222 | 1 | uint16 |  |  |  | status |  | ns=1;i=5059 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = keine gueltige Messung) |
| `scale_b_raw` | Input (R) | 223..224 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5060 | Rohwert Waegezelle B (Reserve/Erweiterung) |
| `scale_b_status` | Input (R) | 225 | 1 | uint16 |  |  |  | status |  | ns=1;i=5061 | 0 = ok, ungleich 0 = Fehler -- auf dieser Platinen-Revision nicht bestueckt, Register bleibt ungeschrieben (zeigt daher immer 0) |

### Stepper-Steuerung

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `stepper_enable` | Holding (R/W) | 60 | 1 | uint16 |  |  |  | bool | PB7 | ns=1;i=5062 | Stepper-Treiber global freigeben |
| `stepper1_target` | Holding (R/W) | 61..62 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5063 | Zielposition Stepper 1 |
| `stepper1_speed` | Holding (R/W) | 63 | 1 | uint16 | Schritte/s |  |  | decimal |  | ns=1;i=5064 | Geschwindigkeit Stepper 1 |
| `stepper1_accel` | Holding (R/W) | 64 | 1 | uint16 | Schritte/s^2 |  |  | decimal |  | ns=1;i=5065 | Beschleunigung Stepper 1 |
| `stepper2_target` | Holding (R/W) | 65..66 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5066 | Zielposition Stepper 2 |
| `stepper2_speed` | Holding (R/W) | 67 | 1 | uint16 | Schritte/s |  |  | decimal |  | ns=1;i=5067 | Geschwindigkeit Stepper 2 |
| `stepper2_accel` | Holding (R/W) | 68 | 1 | uint16 | Schritte/s^2 |  |  | decimal |  | ns=1;i=5068 | Beschleunigung Stepper 2 |
| `stepper1_start_homing` | Holding (R/W, Command) | 69 | 1 | uint16 |  | 0 | 255 | decimal |  | ns=1;i=5069 | 1=Homing starten (stoppt Stepper1, sensorloses Homing per StallGuard; beim Start automatisch, wenn die Motorversorgung da ist), 0=erfolgreich beendet, 2=Timeout (kein Anschlag), 3=TMC2209 antwortet nicht |
| `stepper2_start_homing` | Holding (R/W, Command) | 70 | 1 | uint16 |  | 0 | 255 | decimal |  | ns=1;i=5070 | 1=Homing starten (stoppt Stepper2, sensorloses Homing per StallGuard; beim Start automatisch, wenn die Motorversorgung da ist), 0=erfolgreich beendet, 2=Timeout (kein Anschlag), 3=TMC2209 antwortet nicht |

### Stepper-Status

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `stepper1_position` | Input (R) | 240..241 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5071 | Aktuelle Position Stepper 1 |
| `stepper1_status` | Input (R) | 242 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5072 | Bit0 Enabled, Bit1 Moving, Bit2 Homing fehlgeschlagen, Bit3 InPosition, Bit4 Homing laeuft, Bit5 referenziert (Homing erfolgreich, beim Start oder per StartHoming) |
| `stepper2_position` | Input (R) | 243..244 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5073 | Aktuelle Position Stepper 2 |
| `stepper2_status` | Input (R) | 245 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5074 | Bit0 Enabled, Bit1 Moving, Bit2 Homing fehlgeschlagen, Bit3 InPosition, Bit4 Homing laeuft, Bit5 referenziert (Homing erfolgreich, beim Start oder per StartHoming) |

### ToF-Sensoren

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `tof1_distance_mm` | Input (R) | 140 | 1 | uint16 | mm |  |  | decimal | I2C_1 (IRQ Rev1 PC15, Rev2 PC14) | ns=1;i=5075 | Abstand Sensor 1 (VL53L0X) |
| `tof1_status` | Input (R) | 141 | 1 | uint16 |  |  |  | status | I2C_1 (IRQ Rev1 PC15, Rev2 PC14) | ns=1;i=5076 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige Messung) |
| `tof2_distance_mm` | Input (R) | 142 | 1 | uint16 | mm |  |  | decimal | I2C_2 (IRQ Rev1 PH1, Rev2 PE15) | ns=1;i=5077 | Abstand Sensor 2 (VL53L0X) |
| `tof2_status` | Input (R) | 143 | 1 | uint16 |  |  |  | status | I2C_2 (IRQ Rev1 PH1, Rev2 PE15) | ns=1;i=5078 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige Messung) |
| `tof3_distance_mm` | Input (R) | 144 | 1 | uint16 | mm |  |  | decimal | I2C_4 (IRQ Rev1 PA3, Rev2 PD10) | ns=1;i=5079 | Abstand Sensor 3 (VL53L0X) |
| `tof3_status` | Input (R) | 145 | 1 | uint16 |  |  |  | status | I2C_4 (IRQ Rev1 PA3, Rev2 PD10) | ns=1;i=5080 | 0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige Messung) |

### Pneumatikventile

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `valve1` | Holding (R/W) | 20 | 1 | uint16 |  |  |  | bool | Rev1 PD10, Rev2 PA8 | ns=1;i=5081 | Pneumatikventil 1 |
| `valve2` | Holding (R/W) | 21 | 1 | uint16 |  |  |  | bool | Rev1 PD5, Rev2 PC6 | ns=1;i=5082 | Pneumatikventil 2 |
| `valve3` | Holding (R/W) | 22 | 1 | uint16 |  |  |  | bool | PD11 | ns=1;i=5083 | Pneumatikventil 3 |
| `vacuum_valve` | Holding (R/W) | 23 | 1 | uint16 |  |  |  | bool | Rev2 PB14 | ns=1;i=5084 | Vakuumventil (nur Hardware-Revision 2) |
| `vacuum_pump` | Holding (R/W) | 24 | 1 | uint16 |  |  |  | bool | Rev2 PC11 | ns=1;i=5085 | Vakuumpumpe (nur Hardware-Revision 2) |

### Waegetransmitter

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `wt_firmware_version` | Input (R) | 400 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5086 | Firmware-Version des Transmitters (100 = 1.00) |
| `wt_instrument_type` | Input (R) | 401 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5087 | Geraetetyp (40 = WT-40) |
| `wt_program_type` | Input (R) | 404 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5088 | Programmtyp (0 = BASE: Waegen mit 3 Grenzwerten) |
| `wt_command` | Holding (R/W, Command) | 405 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5089 | Befehlsregister: 7 Tarieren, 8 Nullstellen, 9 Tara loeschen, 99 Einstellungen speichern, 100 Nullpunkt kalibrieren (Waage leer), 101 Kalibrieren mit Gewicht WtCalibrationWeight, 104 Kalibrierung mit Gewicht verwerfen (zurueck zur theoretischen), 130 Tara-Vorgabe WtPresetTare, 65xx Einstellung ueber WtExchange lesen/schreiben (docs/waegetransmitter.md). Die FCU setzt das Register nach Annahme auf 0; das Ergebnis steht in WtCommandResult. |
| `wt_status` | Input (R) | 406 | 1 | Bitfeld (WtStatusBits) |  |  |  | binary |  | ns=1;i=5090 | Statusregister (siehe WtStatusBits) |
| `wt_gross_weight` | Input (R) | 407..408 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5091 | Bruttogewicht, Betrag ohne Komma (Vorzeichen: WtStatus Bit 7) |
| `wt_net_weight` | Input (R) | 409..410 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5092 | Nettogewicht, Betrag ohne Komma (Vorzeichen: WtStatus Bit 8) |
| `wt_divisions_units` | Input (R) | 413 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5093 | High-Byte Einheit (0 kg, 1 g), Low-Byte Ziffernschritt-Index (9 = 0,1 ... 3 = 10) |
| `wt_inputs` | Input (R) | 416 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5094 | Digitaleingaenge: Bit 0 Eingang 1, Bit 1 Eingang 2 |
| `wt_outputs` | Holding (R/W) | 417 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5095 | Schaltausgaenge: Bit 0..2 = Ausgang 1..3 geschlossen. Schreibbar fuer Ausgaenge mit Funktion "fernbedient"; die anderen Bits ueberschreibt die FCU. |
| `wt_setpoint1` | Holding (R/W) | 418..419 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5096 | Grenzwert 1 (ohne Komma) |
| `wt_setpoint2` | Holding (R/W) | 420..421 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5097 | Grenzwert 2 (ohne Komma) |
| `wt_setpoint3` | Holding (R/W) | 422..423 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5098 | Grenzwert 3 (ohne Komma) |
| `wt_hysteresis1` | Holding (R/W) | 438..439 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5099 | Hysterese 1 (ohne Komma) |
| `wt_hysteresis2` | Holding (R/W) | 440..441 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5100 | Hysterese 2 (ohne Komma) |
| `wt_hysteresis3` | Holding (R/W) | 442..443 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5101 | Hysterese 3 (ohne Komma) |
| `wt_exchange` | Holding (R/W) | 450..451 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5102 | Austauschregister R1/W1 fuer die Befehle 65xx (Einstellung lesen/schreiben) |
| `wt_calibration_weight` | Holding (R/W) | 464..465 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5103 | Kalibriergewicht fuer Befehl 101 (ohne Komma); die FCU setzt es nach erfolgreicher Kalibrierung auf 0 |
| `wt_analog_zero` | Holding (R/W) | 466..467 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5104 | Analogausgang: Gewicht bei Bereichsanfang (4 mA / 0 mA / 0 V), ohne Komma |
| `wt_analog_full_scale` | Holding (R/W) | 468..469 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5105 | Analogausgang: Gewicht bei Bereichsende (20 mA / 10 V / 5 V), ohne Komma |
| `wt_preset_tare` | Holding (R/W) | 472..473 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5106 | Tara-Vorgabe fuer Befehl 130 (ohne Komma) |
| `wt_full_scale` | Holding (R/W) | 474..475 | 2 | uint32[^byteorder] |  | 1 | 999999 | decimal |  | ns=1;i=5107 | Nennlast (Messbereichsendwert) in ganzen Einheiten, z. B. 1000 g |
| `wt_sensitivity` | Holding (R/W) | 476..477 | 2 | uint32[^byteorder] |  | 50000 | 700000 | decimal |  | ns=1;i=5108 | Kennwert der Waegezelle in mV/V x 100000 (z. B. 100000 = 1,00000 mV/V) |
| `wt_division` | Holding (R/W) | 478 | 1 | uint16 |  | 3 | 12 | decimal |  | ns=1;i=5109 | Ziffernschritt-Index (3 = 10, 4 = 5, 5 = 2, 6 = 1, 7 = 0,5, 8 = 0,2, 9 = 0,1, 10 = 0,05, 11 = 0,02, 12 = 0,01) |
| `wt_unit` | Holding (R/W) | 479 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5110 | Einheit: 0 = kg, 1 = g |
| `wt_max_capacity` | Holding (R/W) | 480..481 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5111 | Hoechstlast (ohne Komma); Ueberlast ab Hoechstlast + 9 d. 0 = Nennlast |
| `wt_filter` | Holding (R/W) | 482 | 1 | uint16 |  | 0 | 9 | decimal |  | ns=1;i=5112 | Filterstufe 0..9 (gleitender Mittelwert, ca. 0,05 ... 7 s) |
| `wt_stability_range` | Holding (R/W) | 483 | 1 | uint16 |  | 1 | 10 | decimal |  | ns=1;i=5113 | Stillstandsbereich in Ziffernschritten (1..10) |
| `wt_stability_time` | Holding (R/W) | 484 | 1 | uint16 | 0.1s | 1 | 30 | decimal |  | ns=1;i=5114 | Stillstandszeit in 0,1 s (1..30) |
| `wt_zero_range` | Holding (R/W) | 485..486 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5115 | Nullstellbereich: Summe aller Nullstellungen hoechstens +/- dieses Gewicht (ohne Komma) |
| `wt_zero_tracking` | Holding (R/W) | 487 | 1 | uint16 |  | 0 | 5 | decimal |  | ns=1;i=5116 | Nullnachfuehrung in Ziffernschritten (0 = aus, 1..5) |
| `wt_power_on_zero` | Holding (R/W) | 488..489 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5117 | Einschalt-Nullstellen: beim Start auf Null, wenn \|Brutto\| hoechstens so gross (0 = aus) |
| `wt_underload` | Holding (R/W) | 490..491 | 2 | uint32[^byteorder] |  |  |  | decimal |  | ns=1;i=5118 | Unterlastgrenze: Meldung, wenn Brutto kleiner als -Wert (ohne Komma) |
| `wt_output1_config` | Holding (R/W) | 492 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5119 | Ausgang 1: Bit 0..2 Funktion (0 aus, 1 Gewicht, 2 Gewicht bei Stillstand, 3 Sammelalarm, 4 fernbedient), Bit 4 Bezug Netto, Bit 5 Oeffner, Bit 8..15 Verzoegerung in 0,1 s |
| `wt_output2_config` | Holding (R/W) | 493 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5120 | Ausgang 2 (wie WtOutput1Config) |
| `wt_output3_config` | Holding (R/W) | 494 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5121 | Ausgang 3 (wie WtOutput1Config) |
| `wt_input_config` | Holding (R/W) | 495 | 1 | uint16 |  |  |  | hex |  | ns=1;i=5122 | Eingangsfunktionen: Bit 0..3 Eingang 1, Bit 4..7 Eingang 2 (0 keine, 1 Nullstellen, 2 Tarieren, 3 Tara loeschen, 4 Anzeige halten) |
| `wt_analog_config` | Holding (R/W) | 496 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5123 | Analogausgang: 0 = 4..20 mA, 1 = 0..20 mA, 2 = 0..10 V, 3 = 0..5 V; Bit 4 Bezug Netto |
| `wt_input_terminals` | Holding (R/W) | 497 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5124 | Virtuelle Eingangsklemmen (Bit 0 Eingang 1, Bit 1 Eingang 2): die FCU hat keine eigenen 24-V-Eingaenge fuer den Transmitter, SPS oder Web-Oberflaeche schalten sie hier |
| `wt_signal_source` | Holding (R/W) | 498 | 1 | uint16 |  | 0 | 1 | decimal |  | ns=1;i=5125 | Messsignal-Quelle: 0 = Waegezelle A (HX711), 1 = Simulation (WtSimulatedRaw, z. B. von der Web-Oberflaeche mit virtuellen Gewichten) |
| `wt_simulated_raw` | Holding (R/W) | 452..453 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5126 | Simulierter A/D-Wert (wie Register 220: 1 mV/V = 2147484) |
| `wt_fault_simulation` | Holding (R/W) | 499 | 1 | uint16 |  |  |  | binary |  | ns=1;i=5127 | Fehler-Simulation fuer den Unterricht: Bit 0 Speisung/Fuehler unterbrochen, Bit 1 Signalleitung unterbrochen, Bit 2 Signalleitungen kurzgeschlossen, Bit 3 Signal verpolt |
| `wt_command_result` | Input (R) | 420 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5128 | Ergebnis des letzten Befehls: 0 ausgefuehrt, 1 laeuft (wartet auf Stillstand), 2 kein Stillstand, 3 ausserhalb des Bereichs, 4 Stoerung steht an, 5 Kalibrierung abgelehnt, 6 unbekannter Befehl, 7 Wert ungueltig, 8 Speichern fehlgeschlagen |
| `wt_ext_status` | Input (R) | 421 | 1 | Bitfeld (WtExtStatusBits) |  |  |  | binary |  | ns=1;i=5129 | Weitere Zustaende (siehe WtExtStatusBits) |
| `wt_raw_counts` | Input (R) | 422..423 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5130 | A/D-Rohwert, der verarbeitet wird (nach Quelle und Fehler-Simulation) |
| `wt_signal` | Input (R) | 424..425 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5131 | Messsignal in mV/V x 100000 (mV/V-Test) |
| `wt_calibration_zero` | Input (R) | 426..427 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5132 | Kalibrierung: A/D-Wert des Nullpunkts (Waage leer) |
| `wt_calibration_span` | Input (R) | 428..429 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5133 | Kalibrierung: A/D-Spanne fuer die Nennlast (theoretisch: Kennwert x 2147484) |
| `wt_analog_value` | Input (R) | 430 | 1 | uint16 |  |  |  | decimal |  | ns=1;i=5134 | Analogausgang in uA (Strom) bzw. mV (Spannung) |
| `wt_gross_signed` | Input (R) | 432..433 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5135 | Bruttogewicht mit Vorzeichen (ohne Komma) - bequemer als Betrag + Statusbit |
| `wt_net_signed` | Input (R) | 434..435 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5136 | Nettogewicht mit Vorzeichen (ohne Komma) |
| `wt_zero_offset` | Input (R) | 436..437 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5137 | Nullstellspeicher: Summe aller Nullstellungen seit der Kalibrierung (ohne Komma) |
| `wt_tare` | Input (R) | 438..439 | 2 | int32[^byteorder] |  |  |  | decimal |  | ns=1;i=5138 | Aktive Tara (ohne Komma) |

### WS2812

| Bezeichnung | Bank | Adresse | Worte | Typ | Einheit | Min | Max | Anzeige | GPIO/I2C | OPC-UA-NodeId | Beschreibung |
|---|---|---:|---:|---|---|---:|---:|---|---|---|---|
| `ws2812_ch1_pattern` | Holding (R/W) | 100 | 1 | uint16 |  |  |  | decimal | PE5/TIM15_CH1 | ns=1;i=5139 | Lichtmuster (0 aus, 1 rot, 2 gelb, 3 gruen, 4 blau/weiss); 0xFFFF: einzelne LEDs ueber WS2812_CH1_PIXEL gesetzt |
| `ws2812_ch2_pattern` | Holding (R/W) | 101 | 1 | uint16 |  |  |  | decimal | PE6/TIM15_CH2 | ns=1;i=5140 | Farbe aus der Palette (0 schwarz, 1 rot, 2 gruen, 3 blau, 4 weiss, 5 gelb, 6 cyan, 7 magenta); 0xFFFF: ueber WS2812_CH2_PIXEL gesetzt |
| `ws2812_ch1_pixel` | Holding (R/W, Command) | 102..103 | 2 | uint32[^byteorder] |  |  |  | index-rgb565 | PE5/TIM15_CH1 | ns=1;i=5141 | Eine LED des Streifens setzen: hohes Wort LED-Index (0..7), niedriges Wort Farbe RGB565; beide Worte in einem Schreibvorgang; liest danach 0xFFFFFFFF (bereit) |
| `ws2812_ch2_pixel` | Holding (R/W, Command) | 104..105 | 2 | uint32[^byteorder] |  |  |  | index-rgb565 | PE6/TIM15_CH2 | ns=1;i=5142 | Die einzelne LED setzen: hohes Wort LED-Index (0), niedriges Wort Farbe RGB565; beide Worte in einem Schreibvorgang; liest danach 0xFFFFFFFF (bereit) |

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
