// Parameterliste des Lehrumrichters "FU-20".
// Nummern, Bedeutung und Wertebereiche sind an die öffentlich dokumentierte Parameterliste eines
// Kompaktumrichters der Klasse 0,12–30 kW angelehnt (SINAMICS-V20-Betriebsanleitung). Die Auswahl ist
// bewusst klein und didaktisch vereinfacht; Texte sind eigene Formulierungen.

export const GROUPS = {
  ANZ: 'Anzeige / Istwerte',
  ALL: 'Allgemein & Zugriff',
  MOT: 'Motordaten',
  CMD: 'Befehls- und Sollwertquelle',
  SPK: 'Sollwertkanal & Festfrequenzen',
  RMP: 'Hochlaufgeber (Rampen)',
  REG: 'Steuerung / Regelung',
  SCH: 'Schutzfunktionen',
  KLE: 'Klemmen (E/A)',
};

const E = (o) => o; // Lesbarkeit

/** @type {Array<{id:string,name:string,unit?:string,min?:number,max?:number,def?:number,dec?:number,level:number,group:string,enum?:Object<number,string>,ro?:boolean,desc:string,offline?:boolean}>} */
export const PARAMS = [
  // ---- Istwerte (r-Parameter, nur lesbar) -------------------------------------------------------
  E({ id: 'r0021', name: 'Istfrequenz geglättet', unit: 'Hz', dec: 2, level: 1, group: 'ANZ', ro: true, desc: 'Ausgangsfrequenz des Umrichters (geglättet).' }),
  E({ id: 'r0022', name: 'Istdrehzahl Rotor', unit: '1/min', dec: 0, level: 2, group: 'ANZ', ro: true, desc: 'Berechnete Motordrehzahl unter Berücksichtigung des Schlupfs.' }),
  E({ id: 'r0020', name: 'Frequenzsollwert vor Hochlaufgeber', unit: 'Hz', dec: 2, level: 2, group: 'ANZ', ro: true, desc: 'Sollwert nach Begrenzung, bevor die Rampe wirkt.' }),
  E({ id: 'r0025', name: 'Ausgangsspannung', unit: 'V', dec: 0, level: 1, group: 'ANZ', ro: true, desc: 'Effektivwert der Motorspannung (U/f-Kennlinie).' }),
  E({ id: 'r0026', name: 'Zwischenkreisspannung', unit: 'V', dec: 0, level: 1, group: 'ANZ', ro: true, desc: 'Gleichspannung im Zwischenkreis (≈ 1,35 × Netzspannung).' }),
  E({ id: 'r0027', name: 'Ausgangsstrom', unit: 'A', dec: 2, level: 1, group: 'ANZ', ro: true, desc: 'Effektivwert des Motorstroms.' }),
  E({ id: 'r0031', name: 'Drehmoment', unit: 'Nm', dec: 2, level: 2, group: 'ANZ', ro: true, desc: 'Geschätztes Motordrehmoment.' }),
  E({ id: 'r0032', name: 'Wirkleistung', unit: 'kW', dec: 3, level: 2, group: 'ANZ', ro: true, desc: 'Abgegebene Wirkleistung.' }),
  E({ id: 'r0034', name: 'Motorauslastung I²t', unit: '%', dec: 0, level: 2, group: 'ANZ', ro: true, desc: 'Thermisches Motormodell; 100 % = Warnung, 110 % = Abschaltung.' }),
  E({ id: 'r0052', name: 'Zustandswort 1', unit: 'hex', dec: 0, level: 2, group: 'ANZ', ro: true, desc: 'Bitweise Zustandsanzeige (Bereit, Betrieb, Störung, Warnung, …).' }),
  E({ id: 'r0947', name: 'Letzter Störcode', dec: 0, level: 2, group: 'ANZ', ro: true, desc: 'Nummer der zuletzt aufgetretenen Störung (0 = keine).' }),

  // ---- Allgemein --------------------------------------------------------------------------------
  E({ id: 'P0003', name: 'Benutzerzugriffsstufe', min: 1, max: 3, def: 1, dec: 0, level: 1, group: 'ALL', enum: { 1: 'Standard', 2: 'Erweitert', 3: 'Experte' }, desc: 'Bestimmt, welche Parameter im Parametermenü sichtbar sind.' }),
  E({ id: 'P0005', name: 'Anzeigeauswahl', min: 21, max: 27, def: 21, dec: 0, level: 2, group: 'ALL', enum: { 21: 'r0021 Istfrequenz', 22: 'r0022 Drehzahl', 25: 'r0025 Spannung', 26: 'r0026 Zwischenkreis', 27: 'r0027 Strom' }, desc: 'Welcher Istwert im Statusbildschirm zuerst angezeigt wird.' }),
  E({ id: 'P0010', name: 'Inbetriebnahmeparameter', min: 0, max: 30, def: 0, dec: 0, level: 1, group: 'ALL', enum: { 0: 'Bereit', 1: 'Schnellinbetriebnahme', 30: 'Werkseinstellung' }, desc: 'Muss vor dem Start wieder 0 sein. 30 + P0970 = 1 setzt alles zurück.' }),
  E({ id: 'P0100', name: 'Europa / Nordamerika', min: 0, max: 2, def: 0, dec: 0, level: 1, group: 'ALL', enum: { 0: 'Europa [kW], 50 Hz', 1: 'Nordamerika [hp], 60 Hz', 2: 'Nordamerika [kW], 60 Hz' }, offline: true, desc: '50/60-Hz-Auswahl; setzt Bemessungsfrequenz und Maximalfrequenz vor.' }),
  E({ id: 'P0970', name: 'Werkseinstellung laden', min: 0, max: 1, def: 0, dec: 0, level: 1, group: 'ALL', enum: { 0: 'gesperrt', 1: 'Rücksetzen' }, desc: 'Nur wirksam, wenn P0010 = 30.' }),
  E({ id: 'P3900', name: 'Ende Schnellinbetriebnahme', min: 0, max: 3, def: 0, dec: 0, level: 1, group: 'ALL', enum: { 0: 'keine Berechnung', 1: 'mit Werkseinst. übriger Param.', 3: 'nur Motordaten berechnen' }, offline: true, desc: 'Schließt die Schnellinbetriebnahme ab (nur bei P0010 = 1) und berechnet Motor-Ersatzdaten.' }),

  // ---- Motordaten (Typenschild) ---------------------------------------------------------------
  E({ id: 'P0304', name: 'Motorbemessungsspannung', unit: 'V', min: 10, max: 2000, def: 400, dec: 0, level: 1, group: 'MOT', offline: true, desc: 'Typenschild: Nennspannung der gewählten Schaltung (Stern/Dreieck).' }),
  E({ id: 'P0305', name: 'Motorbemessungsstrom', unit: 'A', min: 0.01, max: 10000, def: 0.73, dec: 2, level: 1, group: 'MOT', offline: true, desc: 'Typenschild: Nennstrom.' }),
  E({ id: 'P0307', name: 'Motorbemessungsleistung', unit: 'kW', min: 0.01, max: 2000, def: 0.25, dec: 2, level: 1, group: 'MOT', offline: true, desc: 'Typenschild: mechanische Nennleistung an der Welle.' }),
  E({ id: 'P0308', name: 'Motorbemessungs-cos φ', min: 0, max: 1, def: 0.75, dec: 3, level: 2, group: 'MOT', offline: true, desc: 'Typenschild: Leistungsfaktor.' }),
  E({ id: 'P0309', name: 'Motorbemessungswirkungsgrad', unit: '%', min: 0, max: 99.9, def: 69, dec: 1, level: 2, group: 'MOT', offline: true, desc: 'Typenschild: Wirkungsgrad.' }),
  E({ id: 'P0310', name: 'Motorbemessungsfrequenz', unit: 'Hz', min: 12, max: 550, def: 50, dec: 2, level: 1, group: 'MOT', offline: true, desc: 'Typenschild: Nennfrequenz.' }),
  E({ id: 'P0311', name: 'Motorbemessungsdrehzahl', unit: '1/min', min: 0, max: 40000, def: 1370, dec: 0, level: 1, group: 'MOT', offline: true, desc: 'Typenschild: Nenndrehzahl; daraus folgen Polpaarzahl und Nennschlupf.' }),
  E({ id: 'P0335', name: 'Motorkühlung', min: 0, max: 1, def: 0, dec: 0, level: 2, group: 'MOT', enum: { 0: 'Eigenbelüftung', 1: 'Fremdbelüftung' }, desc: 'Eigenbelüftete Motoren kühlen bei kleiner Drehzahl schlechter (I²t-Modell).' }),
  E({ id: 'P0640', name: 'Motorüberlastfaktor', unit: '%', min: 10, max: 400, def: 150, dec: 1, level: 2, group: 'MOT', desc: 'Stromgrenze in % von P0305. Wird sie erreicht, greift der Imax-Regler (Warnung A501).' }),
  E({ id: 'P1900', name: 'Motordatenidentifikation', min: 0, max: 2, def: 0, dec: 0, level: 2, group: 'MOT', enum: { 0: 'gesperrt', 2: 'Identifikation im Stillstand' }, desc: 'Misst beim nächsten Start den Ständerwiderstand (simuliert: 3 s, Warnung A541).' }),

  // ---- Befehls- und Sollwertquelle ------------------------------------------------------------
  E({ id: 'P0700', name: 'Auswahl Befehlsquelle', min: 0, max: 5, def: 1, dec: 0, level: 1, group: 'CMD', enum: { 1: 'Bedienfeld (BOP)', 2: 'Klemmen (DI)', 5: 'Feldbus (FCU / Modbus)' }, desc: 'Woher EIN/AUS und Drehrichtung im AUTO-Betrieb kommen.' }),
  E({ id: 'P1000', name: 'Auswahl Frequenzsollwert', min: 0, max: 7, def: 1, dec: 0, level: 1, group: 'CMD', enum: { 1: 'Motorpotentiometer (MOP)', 2: 'Analogeingang AI1', 3: 'Festfrequenzen', 5: 'Feldbus (FCU / Modbus)' }, desc: 'Woher der Frequenzsollwert im AUTO-Betrieb kommt.' }),
  E({ id: 'P1040', name: 'Sollwert Motorpotentiometer', unit: 'Hz', min: -550, max: 550, def: 5, dec: 2, level: 2, group: 'SPK', desc: 'Sollwert des MOP (mit ▲/▼ im Statusbildschirm verstellbar).' }),
  E({ id: 'P1031', name: 'MOP-Sollwert speichern', min: 0, max: 1, def: 0, dec: 0, level: 2, group: 'SPK', enum: { 0: 'nein', 1: 'ja' }, desc: '1 = MOP-Sollwert bleibt nach AUS erhalten.' }),
  E({ id: 'P1001', name: 'Festfrequenz 1', unit: 'Hz', min: -550, max: 550, def: 10, dec: 2, level: 1, group: 'SPK', desc: 'Festfrequenz 1 (DI2 bei Makro Cn003).' }),
  E({ id: 'P1002', name: 'Festfrequenz 2', unit: 'Hz', min: -550, max: 550, def: 15, dec: 2, level: 1, group: 'SPK', desc: 'Festfrequenz 2 (DI3 bei Makro Cn003). Mehrere aktiv: Summe.' }),
  E({ id: 'P1003', name: 'Festfrequenz 3', unit: 'Hz', min: -550, max: 550, def: 25, dec: 2, level: 1, group: 'SPK', desc: 'Festfrequenz 3 (DI4 bei Makro Cn003).' }),
  E({ id: 'P1058', name: 'JOG-Frequenz', unit: 'Hz', min: 0, max: 550, def: 5, dec: 2, level: 1, group: 'SPK', desc: 'Tippfrequenz im JOG-Betrieb.' }),
  E({ id: 'P1060', name: 'JOG-Hochlaufzeit', unit: 's', min: 0, max: 650, def: 10, dec: 2, level: 1, group: 'SPK', desc: 'Rampe im JOG-Betrieb (bezogen auf P1082).' }),
  E({ id: 'P1080', name: 'Minimalfrequenz', unit: 'Hz', min: 0, max: 550, def: 0, dec: 2, level: 1, group: 'SPK', desc: 'Kleinste Frequenz im Betrieb, unabhängig vom Sollwert.' }),
  E({ id: 'P1082', name: 'Maximalfrequenz', unit: 'Hz', min: 0, max: 550, def: 50, dec: 2, level: 1, group: 'SPK', desc: 'Größte Frequenz; Bezug für die Rampenzeiten und den Analogeingang.' }),
  E({ id: 'P2000', name: 'Bezugsfrequenz', unit: 'Hz', min: 1, max: 550, def: 50, dec: 2, level: 2, group: 'CMD', desc: 'Feldbus-Hauptsollwert 4000 hex (16384) entspricht dieser Frequenz.' }),
  E({ id: 'P1110', name: 'Negativen Sollwert sperren', min: 0, max: 1, def: 0, dec: 0, level: 2, group: 'SPK', enum: { 0: 'nein', 1: 'ja' }, desc: '1 = Reversieren gesperrt (z. B. Förderband nur vorwärts).' }),

  // ---- Rampen -----------------------------------------------------------------------------------
  E({ id: 'P1120', name: 'Hochlaufzeit', unit: 's', min: 0, max: 650, def: 10, dec: 2, level: 1, group: 'RMP', desc: 'Zeit von 0 Hz bis P1082 (Maximalfrequenz), ohne Verrundung.' }),
  E({ id: 'P1121', name: 'Rücklaufzeit', unit: 's', min: 0, max: 650, def: 10, dec: 2, level: 1, group: 'RMP', desc: 'Zeit von P1082 bis 0 Hz bei AUS1.' }),
  E({ id: 'P1130', name: 'Verrundungszeit (vereinfacht)', unit: 's', min: 0, max: 40, def: 0, dec: 2, level: 2, group: 'RMP', desc: 'S-Kurve: Zeit, in der die Beschleunigung auf- bzw. abgebaut wird (hier eine gemeinsame Zeit für alle vier Ecken).' }),
  E({ id: 'P1135', name: 'AUS3-Rücklaufzeit', unit: 's', min: 0, max: 650, def: 5, dec: 2, level: 2, group: 'RMP', desc: 'Schnellhalt-Rampe.' }),

  // ---- Regelung -----------------------------------------------------------------------------------
  E({ id: 'P1300', name: 'Steuerungs-/Regelungsart', min: 0, max: 20, def: 0, dec: 0, level: 2, group: 'REG', enum: { 0: 'U/f linear', 2: 'U/f quadratisch', 20: 'Vektorregelung geberlos (nur Anzeige)' }, desc: 'Form der Spannungs-Frequenz-Kennlinie. Quadratisch für Lüfter/Pumpen, linear für Förderbänder.' }),
  E({ id: 'P1310', name: 'Spannungsanhebung (Boost) dauernd', unit: '%', min: 0, max: 250, def: 50, dec: 1, level: 2, group: 'REG', desc: 'Zusätzliche Spannung bei kleinen Frequenzen gegen Ständerwiderstand.' }),
  E({ id: 'P1312', name: 'Anfahr-Boost', unit: '%', min: 0, max: 250, def: 0, dec: 1, level: 2, group: 'REG', desc: 'Zusätzliche Anhebung nur beim Beschleunigen – hilft bei Losbrechmoment (Förderband).' }),
  E({ id: 'P1800', name: 'Pulsfrequenz', unit: 'kHz', min: 2, max: 16, def: 4, dec: 0, level: 2, group: 'REG', desc: 'Schaltfrequenz der IGBTs: höher = leiser, aber mehr Verluste.' }),
  E({ id: 'P1240', name: 'Konfiguration Vdc-Regler', min: 0, max: 1, def: 1, dec: 0, level: 3, group: 'SCH', enum: { 0: 'gesperrt', 1: 'Vdc-max-Regler frei' }, desc: 'Verlängert die Rücklauframpe automatisch, bevor Überspannung (F2) auftritt (Warnung A502).' }),

  // ---- Klemmen -----------------------------------------------------------------------------------
  E({ id: 'P0701', name: 'Funktion DI1', min: 0, max: 99, def: 1, dec: 0, level: 2, group: 'KLE', enum: { 0: 'gesperrt', 1: 'EIN/AUS1', 12: 'Reversieren', 9: 'Quittieren', 15: 'Festfrequenz', 10: 'JOG rechts' }, desc: 'Funktion von Digitaleingang 1.' }),
  E({ id: 'P0702', name: 'Funktion DI2', min: 0, max: 99, def: 12, dec: 0, level: 2, group: 'KLE', enum: { 0: 'gesperrt', 1: 'EIN/AUS1', 12: 'Reversieren', 9: 'Quittieren', 15: 'Festfrequenz', 10: 'JOG rechts' }, desc: 'Funktion von Digitaleingang 2.' }),
  E({ id: 'P0703', name: 'Funktion DI3', min: 0, max: 99, def: 9, dec: 0, level: 2, group: 'KLE', enum: { 0: 'gesperrt', 1: 'EIN/AUS1', 12: 'Reversieren', 9: 'Quittieren', 15: 'Festfrequenz', 10: 'JOG rechts' }, desc: 'Funktion von Digitaleingang 3.' }),
  E({ id: 'P0704', name: 'Funktion DI4', min: 0, max: 99, def: 0, dec: 0, level: 2, group: 'KLE', enum: { 0: 'gesperrt', 1: 'EIN/AUS1', 12: 'Reversieren', 9: 'Quittieren', 15: 'Festfrequenz', 10: 'JOG rechts' }, desc: 'Funktion von Digitaleingang 4.' }),
  E({ id: 'P0731', name: 'Funktion Relaisausgang DO1', min: 0, max: 3, def: 2, dec: 0, level: 2, group: 'KLE', enum: { 0: 'inaktiv', 1: 'Umrichter in Betrieb', 2: 'Störung aktiv', 3: 'Warnung aktiv' }, desc: 'Was der Relaisausgang meldet.' }),
];

export const PARAM_BY_ID = Object.fromEntries(PARAMS.map((p) => [p.id, p]));

/** Schnellinbetriebnahme-Reihenfolge (Setup-Menü am BOP). */
export const SETUP_MOTOR = ['P0100', 'P0304', 'P0305', 'P0307', 'P0308', 'P0309', 'P0310', 'P0311', 'P1900'];
export const SETUP_COMMON = ['P1080', 'P1082', 'P1120', 'P1121', 'P1058', 'P1060', 'P1001', 'P1002', 'P1003'];

/** Verschaltungsmakros (Auswahl). */
export const CONN_MACROS = {
  0: { name: 'Werkseinstellung (keine Änderung)', set: {} },
  1: { name: 'Nur Bedienfeld (BOP)', set: { P0700: 1, P1000: 1 } },
  2: { name: 'Klemmen: DI1 EIN, DI2 Reversieren, DI3 Quittieren, AI1 Sollwert', set: { P0700: 2, P1000: 2, P0701: 1, P0702: 12, P0703: 9, P0704: 0 } },
  3: { name: 'Festfrequenzen: DI1 EIN, DI2..DI4 Festfrequenz 1..3', set: { P0700: 2, P1000: 3, P0701: 1, P0702: 15, P0703: 15, P0704: 15 } },
  11: { name: 'Feldbus: Befehl und Sollwert von der FCU (Modbus/MQTT)', set: { P0700: 5, P1000: 5 } },
};

/** Anwendungsmakros (Auswahl, vereinfacht). */
export const APP_MACROS = {
  0: { name: 'Werkseinstellung (keine Änderung)', set: {} },
  10: { name: 'Einfache Pumpe', set: { P1300: 2, P1080: 15, P1120: 10, P1121: 10, P1110: 1 } },
  20: { name: 'Einfacher Lüfter', set: { P1300: 2, P1080: 10, P1120: 10, P1121: 20, P1110: 1 } },
  30: { name: 'Förderband', set: { P1300: 0, P1312: 30, P1120: 5, P1121: 5, P1130: 0.5, P1110: 1 } },
};

/** Störungen und Warnungen (Code → Text, Ursache, Abhilfe), eigene Formulierungen. */
export const FAULTS = {
  1: { text: 'Überstrom', cause: 'Rampe zu kurz für die Schwungmasse, Kurzschluss/Erdschluss oder Motor zu groß für den Umrichter.', fix: 'Hochlaufzeit P1120 verlängern, Motordaten (P0304…P0311) prüfen, Anfahr-Boost P1312 reduzieren.' },
  2: { text: 'Überspannung', cause: 'Beim Bremsen speist der Motor Energie in den Zwischenkreis zurück; Rücklaufzeit zu kurz.', fix: 'Rücklaufzeit P1121 verlängern oder Vdc-max-Regler freigeben (P1240 = 1), ggf. Bremswiderstand.' },
  3: { text: 'Unterspannung', cause: 'Netzspannung fehlt oder ist eingebrochen.', fix: 'Versorgung prüfen.' },
  4: { text: 'Übertemperatur Umrichter', cause: 'Kühlung unzureichend oder Überlast bei hoher Pulsfrequenz.', fix: 'Last, Lüfter, Pulsfrequenz P1800 prüfen.' },
  11: { text: 'Übertemperatur Motor (I²t)', cause: 'Motor dauerhaft überlastet, bei Eigenbelüftung auch langer Betrieb bei kleiner Drehzahl.', fix: 'Last reduzieren, P0335 / P0640 prüfen, Abkühlen lassen (r0034 < 100 %).' },
};
export const WARNINGS = {
  501: { text: 'Stromgrenze aktiv', cause: 'Imax-Regler begrenzt den Strom, die Rampe wird gestreckt.', fix: 'Hochlaufzeit verlängern oder Last verringern.' },
  502: { text: 'Überspannungsgrenze aktiv', cause: 'Vdc-max-Regler verlängert die Rücklauframpe.', fix: 'Rücklaufzeit P1121 verlängern.' },
  511: { text: 'Motorüberlast I²t', cause: 'Thermisches Motormodell über 100 %.', fix: 'Last reduzieren.' },
  541: { text: 'Motordatenidentifikation aktiv', cause: 'P1900 = 2: beim nächsten Start wird gemessen.', fix: 'Start drücken und warten.' },
};
