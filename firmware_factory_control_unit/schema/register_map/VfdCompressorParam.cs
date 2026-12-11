using UniversalRegisterAccess;

// Zweiter FU-20 (Kompressor), Parameter wie VfdConveyorParam.cs, aber ab 210 (VfdCompressorCtrl.cs)
// (src/features/fu20/fu20_device.hpp param_table, gleiche Reihenfolge).
// Jeder P-Parameter ein Register mit fester Skalierung wie am realen Geraet am Feldbus; ein unzulaessiger
// Wert wird nicht uebernommen (die Firmware schreibt den gueltigen zurueck, Grund in VfdCompressorParamError).

[ModbusRegion("FU Kompressor Parameter")]
public class VfdCompressorParam
{
    /// <summary>P0003 Benutzerzugriffsstufe: Bestimmt, welche Parameter im Parametermenue sichtbar sind.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 210)]
    public ushort VfdCompressorP0003;

    /// <summary>P0005 Anzeigeauswahl: Welcher Istwert im Statusbildschirm zuerst angezeigt wird.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 211)]
    public ushort VfdCompressorP0005;

    /// <summary>P0010 Inbetriebnahmeparameter: Muss vor dem Start wieder 0 sein. 30 + P0970 = 1 setzt alles zurueck.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 212)]
    public ushort VfdCompressorP0010;

    /// <summary>P0100 Europa / Nordamerika: 50/60-Hz-Auswahl; setzt Bemessungsfrequenz und Maximalfrequenz vor.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 213)]
    public ushort VfdCompressorP0100;

    /// <summary>P0970 Werkseinstellung laden: Nur wirksam, wenn P0010 = 30.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 214)]
    public ushort VfdCompressorP0970;

    /// <summary>P3900 Ende Schnellinbetriebnahme: Schliesst die Schnellinbetriebnahme ab (nur bei P0010 = 1) und berechnet Motor-Ersatzdaten.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 215)]
    public ushort VfdCompressorP3900;

    /// <summary>P0304 Motorbemessungsspannung: Typenschild: Nennspannung der gewaehlten Schaltung (Stern/Dreieck).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "V"), ModbusMapping(Address = 216)]
    public ushort VfdCompressorP0304;

    /// <summary>P0305 Motorbemessungsstrom: Typenschild: Nennstrom. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "A"), ModbusMapping(Address = 217)]
    public ushort VfdCompressorP0305;

    /// <summary>P0307 Motorbemessungsleistung: Typenschild: mechanische Nennleistung an der Welle. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "kW"), ModbusMapping(Address = 218)]
    public ushort VfdCompressorP0307;

    /// <summary>P0308 Motorbemessungs-cos phi: Typenschild: Leistungsfaktor. Skalierung: Registerwert = Wert x 1000.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 219)]
    public ushort VfdCompressorP0308;

    /// <summary>P0309 Motorbemessungswirkungsgrad: Typenschild: Wirkungsgrad. Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 220)]
    public ushort VfdCompressorP0309;

    /// <summary>P0310 Motorbemessungsfrequenz: Typenschild: Nennfrequenz. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 221)]
    public ushort VfdCompressorP0310;

    /// <summary>P0311 Motorbemessungsdrehzahl: Typenschild: Nenndrehzahl; daraus folgen Polpaarzahl und Nennschlupf.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "1/min"), ModbusMapping(Address = 222)]
    public ushort VfdCompressorP0311;

    /// <summary>P0335 Motorkuehlung: Eigenbelueftete Motoren kuehlen bei kleiner Drehzahl schlechter (I2t-Modell).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 223)]
    public ushort VfdCompressorP0335;

    /// <summary>P0640 Motorueberlastfaktor: Stromgrenze in % von P0305. Wird sie erreicht, greift der Imax-Regler (Warnung A501). Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 224)]
    public ushort VfdCompressorP0640;

    /// <summary>P1900 Motordatenidentifikation: Misst beim naechsten Start den Staenderwiderstand (simuliert: 3 s, Warnung A541).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 225)]
    public ushort VfdCompressorP1900;

    /// <summary>P0700 Auswahl Befehlsquelle: Woher EIN/AUS und Drehrichtung im AUTO-Betrieb kommen.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 226)]
    public ushort VfdCompressorP0700;

    /// <summary>P1000 Auswahl Frequenzsollwert: Woher der Frequenzsollwert im AUTO-Betrieb kommt.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 227)]
    public ushort VfdCompressorP1000;

    /// <summary>P1040 Sollwert Motorpotentiometer: Sollwert des MOP (mit Auf/Ab im Statusbildschirm verstellbar). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 228)]
    public short VfdCompressorP1040;

    /// <summary>P1031 MOP-Sollwert speichern: 1 = MOP-Sollwert bleibt nach AUS erhalten.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 229)]
    public ushort VfdCompressorP1031;

    /// <summary>P1001 Festfrequenz 1: Festfrequenz 1 (DI2 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 230)]
    public short VfdCompressorP1001;

    /// <summary>P1002 Festfrequenz 2: Festfrequenz 2 (DI3 bei Makro Cn003). Mehrere aktiv: Summe. Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 231)]
    public short VfdCompressorP1002;

    /// <summary>P1003 Festfrequenz 3: Festfrequenz 3 (DI4 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 232)]
    public short VfdCompressorP1003;

    /// <summary>P1058 JOG-Frequenz: Tippfrequenz im JOG-Betrieb. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 233)]
    public ushort VfdCompressorP1058;

    /// <summary>P1060 JOG-Hochlaufzeit: Rampe im JOG-Betrieb (bezogen auf P1082). Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 234)]
    public ushort VfdCompressorP1060;

    /// <summary>P1080 Minimalfrequenz: Kleinste Frequenz im Betrieb, unabhaengig vom Sollwert. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 235)]
    public ushort VfdCompressorP1080;

    /// <summary>P1082 Maximalfrequenz: Groesste Frequenz; Bezug fuer die Rampenzeiten und den Analogeingang. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 236)]
    public ushort VfdCompressorP1082;

    /// <summary>P2000 Bezugsfrequenz: Feldbus-Hauptsollwert 4000 hex (16384) entspricht dieser Frequenz. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 237)]
    public ushort VfdCompressorP2000;

    /// <summary>P1110 Negativen Sollwert sperren: 1 = Reversieren gesperrt (z. B. Foerderband nur vorwaerts).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 238)]
    public ushort VfdCompressorP1110;

    /// <summary>P1120 Hochlaufzeit: Zeit von 0 Hz bis P1082 (Maximalfrequenz), ohne Verrundung. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 239)]
    public ushort VfdCompressorP1120;

    /// <summary>P1121 Ruecklaufzeit: Zeit von P1082 bis 0 Hz bei AUS1. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 240)]
    public ushort VfdCompressorP1121;

    /// <summary>P1130 Verrundungszeit (vereinfacht): S-Kurve: Zeit, in der die Beschleunigung auf- bzw. abgebaut wird (hier eine gemeinsame Zeit fuer alle vier Ecken). Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 241)]
    public ushort VfdCompressorP1130;

    /// <summary>P1135 AUS3-Ruecklaufzeit: Schnellhalt-Rampe. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 242)]
    public ushort VfdCompressorP1135;

    /// <summary>P1300 Steuerungs-/Regelungsart: Form der Spannungs-Frequenz-Kennlinie. Quadratisch fuer Luefter/Pumpen, linear fuer Foerderbaender.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 243)]
    public ushort VfdCompressorP1300;

    /// <summary>P1310 Spannungsanhebung (Boost) dauernd: Zusaetzliche Spannung bei kleinen Frequenzen gegen Staenderwiderstand. Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 244)]
    public ushort VfdCompressorP1310;

    /// <summary>P1312 Anfahr-Boost: Zusaetzliche Anhebung nur beim Beschleunigen - hilft bei Losbrechmoment (Foerderband). Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 245)]
    public ushort VfdCompressorP1312;

    /// <summary>P1800 Pulsfrequenz: Schaltfrequenz der IGBTs: hoeher = leiser, aber mehr Verluste.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "kHz"), ModbusMapping(Address = 246)]
    public ushort VfdCompressorP1800;

    /// <summary>P1240 Konfiguration Vdc-Regler: Verlaengert die Ruecklauframpe automatisch, bevor Ueberspannung (F2) auftritt (Warnung A502).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 247)]
    public ushort VfdCompressorP1240;

    /// <summary>P0701 Funktion DI1: Funktion von Digitaleingang 1.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 248)]
    public ushort VfdCompressorP0701;

    /// <summary>P0702 Funktion DI2: Funktion von Digitaleingang 2.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 249)]
    public ushort VfdCompressorP0702;

    /// <summary>P0703 Funktion DI3: Funktion von Digitaleingang 3.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 250)]
    public ushort VfdCompressorP0703;

    /// <summary>P0704 Funktion DI4: Funktion von Digitaleingang 4.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 251)]
    public ushort VfdCompressorP0704;

    /// <summary>P0731 Funktion Relaisausgang DO1: Was der Relaisausgang meldet.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 252)]
    public ushort VfdCompressorP0731;
}
