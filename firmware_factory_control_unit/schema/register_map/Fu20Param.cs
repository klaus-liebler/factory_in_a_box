using UniversalRegisterAccess;

// FU-20 Lehrumrichter, Parameter (src/features/fu20/fu20_device.hpp param_table, gleiche Reihenfolge).
// Jeder P-Parameter ein Register mit fester Skalierung wie am realen Geraet am Feldbus; ein unzulaessiger
// Wert wird nicht uebernommen (die Firmware schreibt den gueltigen zurueck, Grund in Fu20ParamError).

[ModbusRegion("FU-20 Parameter")]
public class Fu20Param
{
    /// <summary>P0003 Benutzerzugriffsstufe: Bestimmt, welche Parameter im Parametermenue sichtbar sind.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 310)]
    public ushort Fu20P0003;

    /// <summary>P0005 Anzeigeauswahl: Welcher Istwert im Statusbildschirm zuerst angezeigt wird.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 311)]
    public ushort Fu20P0005;

    /// <summary>P0010 Inbetriebnahmeparameter: Muss vor dem Start wieder 0 sein. 30 + P0970 = 1 setzt alles zurueck.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 312)]
    public ushort Fu20P0010;

    /// <summary>P0100 Europa / Nordamerika: 50/60-Hz-Auswahl; setzt Bemessungsfrequenz und Maximalfrequenz vor.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 313)]
    public ushort Fu20P0100;

    /// <summary>P0970 Werkseinstellung laden: Nur wirksam, wenn P0010 = 30.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 314)]
    public ushort Fu20P0970;

    /// <summary>P3900 Ende Schnellinbetriebnahme: Schliesst die Schnellinbetriebnahme ab (nur bei P0010 = 1) und berechnet Motor-Ersatzdaten.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 315)]
    public ushort Fu20P3900;

    /// <summary>P0304 Motorbemessungsspannung: Typenschild: Nennspannung der gewaehlten Schaltung (Stern/Dreieck).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "V"), ModbusMapping(Address = 316)]
    public ushort Fu20P0304;

    /// <summary>P0305 Motorbemessungsstrom: Typenschild: Nennstrom. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "A"), ModbusMapping(Address = 317)]
    public ushort Fu20P0305;

    /// <summary>P0307 Motorbemessungsleistung: Typenschild: mechanische Nennleistung an der Welle. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "kW"), ModbusMapping(Address = 318)]
    public ushort Fu20P0307;

    /// <summary>P0308 Motorbemessungs-cos phi: Typenschild: Leistungsfaktor. Skalierung: Registerwert = Wert x 1000.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 319)]
    public ushort Fu20P0308;

    /// <summary>P0309 Motorbemessungswirkungsgrad: Typenschild: Wirkungsgrad. Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 320)]
    public ushort Fu20P0309;

    /// <summary>P0310 Motorbemessungsfrequenz: Typenschild: Nennfrequenz. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 321)]
    public ushort Fu20P0310;

    /// <summary>P0311 Motorbemessungsdrehzahl: Typenschild: Nenndrehzahl; daraus folgen Polpaarzahl und Nennschlupf.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "1/min"), ModbusMapping(Address = 322)]
    public ushort Fu20P0311;

    /// <summary>P0335 Motorkuehlung: Eigenbelueftete Motoren kuehlen bei kleiner Drehzahl schlechter (I2t-Modell).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 323)]
    public ushort Fu20P0335;

    /// <summary>P0640 Motorueberlastfaktor: Stromgrenze in % von P0305. Wird sie erreicht, greift der Imax-Regler (Warnung A501). Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 324)]
    public ushort Fu20P0640;

    /// <summary>P1900 Motordatenidentifikation: Misst beim naechsten Start den Staenderwiderstand (simuliert: 3 s, Warnung A541).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 325)]
    public ushort Fu20P1900;

    /// <summary>P0700 Auswahl Befehlsquelle: Woher EIN/AUS und Drehrichtung im AUTO-Betrieb kommen.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 326)]
    public ushort Fu20P0700;

    /// <summary>P1000 Auswahl Frequenzsollwert: Woher der Frequenzsollwert im AUTO-Betrieb kommt.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 327)]
    public ushort Fu20P1000;

    /// <summary>P1040 Sollwert Motorpotentiometer: Sollwert des MOP (mit Auf/Ab im Statusbildschirm verstellbar). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 328)]
    public short Fu20P1040;

    /// <summary>P1031 MOP-Sollwert speichern: 1 = MOP-Sollwert bleibt nach AUS erhalten.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 329)]
    public ushort Fu20P1031;

    /// <summary>P1001 Festfrequenz 1: Festfrequenz 1 (DI2 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 330)]
    public short Fu20P1001;

    /// <summary>P1002 Festfrequenz 2: Festfrequenz 2 (DI3 bei Makro Cn003). Mehrere aktiv: Summe. Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 331)]
    public short Fu20P1002;

    /// <summary>P1003 Festfrequenz 3: Festfrequenz 3 (DI4 bei Makro Cn003). Skalierung: Registerwert = Wert x 100. Vorzeichenbehaftet, +-320 Hz.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 332)]
    public short Fu20P1003;

    /// <summary>P1058 JOG-Frequenz: Tippfrequenz im JOG-Betrieb. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 333)]
    public ushort Fu20P1058;

    /// <summary>P1060 JOG-Hochlaufzeit: Rampe im JOG-Betrieb (bezogen auf P1082). Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 334)]
    public ushort Fu20P1060;

    /// <summary>P1080 Minimalfrequenz: Kleinste Frequenz im Betrieb, unabhaengig vom Sollwert. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 335)]
    public ushort Fu20P1080;

    /// <summary>P1082 Maximalfrequenz: Groesste Frequenz; Bezug fuer die Rampenzeiten und den Analogeingang. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 336)]
    public ushort Fu20P1082;

    /// <summary>P2000 Bezugsfrequenz: Feldbus-Hauptsollwert 4000 hex (16384) entspricht dieser Frequenz. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Hz"), ModbusMapping(Address = 337)]
    public ushort Fu20P2000;

    /// <summary>P1110 Negativen Sollwert sperren: 1 = Reversieren gesperrt (z. B. Foerderband nur vorwaerts).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 338)]
    public ushort Fu20P1110;

    /// <summary>P1120 Hochlaufzeit: Zeit von 0 Hz bis P1082 (Maximalfrequenz), ohne Verrundung. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 339)]
    public ushort Fu20P1120;

    /// <summary>P1121 Ruecklaufzeit: Zeit von P1082 bis 0 Hz bei AUS1. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 340)]
    public ushort Fu20P1121;

    /// <summary>P1130 Verrundungszeit (vereinfacht): S-Kurve: Zeit, in der die Beschleunigung auf- bzw. abgebaut wird (hier eine gemeinsame Zeit fuer alle vier Ecken). Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 341)]
    public ushort Fu20P1130;

    /// <summary>P1135 AUS3-Ruecklaufzeit: Schnellhalt-Rampe. Skalierung: Registerwert = Wert x 100.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "s"), ModbusMapping(Address = 342)]
    public ushort Fu20P1135;

    /// <summary>P1300 Steuerungs-/Regelungsart: Form der Spannungs-Frequenz-Kennlinie. Quadratisch fuer Luefter/Pumpen, linear fuer Foerderbaender.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 343)]
    public ushort Fu20P1300;

    /// <summary>P1310 Spannungsanhebung (Boost) dauernd: Zusaetzliche Spannung bei kleinen Frequenzen gegen Staenderwiderstand. Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 344)]
    public ushort Fu20P1310;

    /// <summary>P1312 Anfahr-Boost: Zusaetzliche Anhebung nur beim Beschleunigen - hilft bei Losbrechmoment (Foerderband). Skalierung: Registerwert = Wert x 10.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 345)]
    public ushort Fu20P1312;

    /// <summary>P1800 Pulsfrequenz: Schaltfrequenz der IGBTs: hoeher = leiser, aber mehr Verluste.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "kHz"), ModbusMapping(Address = 346)]
    public ushort Fu20P1800;

    /// <summary>P1240 Konfiguration Vdc-Regler: Verlaengert die Ruecklauframpe automatisch, bevor Ueberspannung (F2) auftritt (Warnung A502).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 347)]
    public ushort Fu20P1240;

    /// <summary>P0701 Funktion DI1: Funktion von Digitaleingang 1.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 348)]
    public ushort Fu20P0701;

    /// <summary>P0702 Funktion DI2: Funktion von Digitaleingang 2.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 349)]
    public ushort Fu20P0702;

    /// <summary>P0703 Funktion DI3: Funktion von Digitaleingang 3.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 350)]
    public ushort Fu20P0703;

    /// <summary>P0704 Funktion DI4: Funktion von Digitaleingang 4.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 351)]
    public ushort Fu20P0704;

    /// <summary>P0731 Funktion Relaisausgang DO1: Was der Relaisausgang meldet.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 352)]
    public ushort Fu20P0731;
}
