using UniversalRegisterAccess;

// Waegetransmitter WT-40: die Waegezelle A (HX711, Register 220), Registerblock 400..499 als industrieller Waegetransmitter
// (src/features/weighing/, docs/waegetransmitter.md). Die Prozessschnittstelle bildet die oeffentlich
// dokumentierte Modbus-Registerkarte eines Hutschienen-Waegetransmitters nach (angelehnt an Laumas TLB4):
//
//     FCU-Adresse = 400 + (Registernummer des Vorbilds - 40001)
//
// Wie beim Vorbild sind Brutto/Netto Betraege, das Vorzeichen steht im Statusregister; die Gewichte sind
// ganze Zahlen ohne Komma (Kommastellen aus dem Ziffernschritt, WtDivisionsUnits). Lesbare Werte liegen
// in der FCU in Input-Registern (FC04), schreibbare in Holding-Registern (FC03/06/16) - beim Vorbild ist
// alles Holding. Die Einstellungen des Vorbilds, die dort nur ueber das Austauschregister R1/W1 und
// Befehlscodes 65xx erreichbar sind, gibt es zusaetzlich direkt im FCU-Erweiterungsblock (Holding 474..499, 452; Diagnose Input 420..439).

/// <summary>Bits des Statusregisters WtStatus (wie SR1 des Vorbilds).</summary>
[ModbusType]
public enum WtStatusBits : ushort
{
    CellError = 0,
    AdError = 1,
    MaxExceeded = 2,
    Over110Percent = 3,
    GrossOutOfRange = 4,
    NetOutOfRange = 5,
    GrossNegative = 7,
    NetNegative = 8,
    NetMode = 10,
    Stable = 11,
    CenterOfZero = 12,
    ReferenceMissing = 15,
}

/// <summary>Bits von WtExtStatus (FCU-Erweiterung, beim Vorbild nicht vorhanden).</summary>
[ModbusType]
public enum WtExtStatusBits : ushort
{
    Underload = 0,
    Hold = 1,
    CommandBusy = 2,
    RealCalibration = 3,
    Simulation = 4,
    NotStored = 5,
}

[ModbusRegion("Waegetransmitter")]
public class WeighingTransmitter
{
    // ---------------------------------------------------------------- Kennung (Vorbild 40001..40005)

    /// <summary>Firmware-Version des Transmitters (100 = 1.00)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 400)]
    public ushort WtFirmwareVersion;

    /// <summary>Geraetetyp (40 = WT-40)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 401)]
    public ushort WtInstrumentType;

    /// <summary>Programmtyp (0 = BASE: Waegen mit 3 Grenzwerten)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 404)]
    public ushort WtProgramType;

    // ---------------------------------------------------------------- Prozess (Vorbild 40006..40074)

    /// <summary>Befehlsregister: 7 Tarieren, 8 Nullstellen, 9 Tara loeschen, 99 Einstellungen speichern,
    /// 100 Nullpunkt kalibrieren (Waage leer), 101 Kalibrieren mit Gewicht WtCalibrationWeight,
    /// 104 Kalibrierung mit Gewicht verwerfen (zurueck zur theoretischen), 130 Tara-Vorgabe WtPresetTare,
    /// 65xx Einstellung ueber WtExchange lesen/schreiben (docs/waegetransmitter.md). Die FCU setzt das
    /// Register nach Annahme auf 0; das Ergebnis steht in WtCommandResult.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 405)]
    public ushort WtCommand;

    /// <summary>Statusregister (siehe WtStatusBits)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 406)]
    public WtStatusBits WtStatus;

    /// <summary>Bruttogewicht, Betrag ohne Komma (Vorzeichen: WtStatus Bit 7)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 407)]
    public uint WtGrossWeight;

    /// <summary>Nettogewicht, Betrag ohne Komma (Vorzeichen: WtStatus Bit 8)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 409)]
    public uint WtNetWeight;

    /// <summary>High-Byte Einheit (0 kg, 1 g), Low-Byte Ziffernschritt-Index (9 = 0,1 ... 3 = 10)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 413)]
    public ushort WtDivisionsUnits;

    /// <summary>Digitaleingaenge: Bit 0 Eingang 1, Bit 1 Eingang 2</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 416)]
    public ushort WtInputs;

    /// <summary>Schaltausgaenge: Bit 0..2 = Ausgang 1..3 geschlossen. Schreibbar fuer Ausgaenge mit
    /// Funktion "fernbedient"; die anderen Bits ueberschreibt die FCU.</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary"), ModbusMapping(Address = 417)]
    public ushort WtOutputs;

    /// <summary>Grenzwert 1 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 418)]
    public int WtSetpoint1;

    /// <summary>Grenzwert 2 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 420)]
    public int WtSetpoint2;

    /// <summary>Grenzwert 3 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 422)]
    public int WtSetpoint3;

    /// <summary>Hysterese 1 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 438)]
    public int WtHysteresis1;

    /// <summary>Hysterese 2 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 440)]
    public int WtHysteresis2;

    /// <summary>Hysterese 3 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 442)]
    public int WtHysteresis3;

    /// <summary>Austauschregister R1/W1 fuer die Befehle 65xx (Einstellung lesen/schreiben)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 450)]
    public int WtExchange;

    /// <summary>Kalibriergewicht fuer Befehl 101 (ohne Komma); die FCU setzt es nach erfolgreicher
    /// Kalibrierung auf 0</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 464)]
    public int WtCalibrationWeight;

    /// <summary>Analogausgang: Gewicht bei Bereichsanfang (4 mA / 0 mA / 0 V), ohne Komma</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 466)]
    public int WtAnalogZero;

    /// <summary>Analogausgang: Gewicht bei Bereichsende (20 mA / 10 V / 5 V), ohne Komma</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 468)]
    public int WtAnalogFullScale;

    /// <summary>Tara-Vorgabe fuer Befehl 130 (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 472)]
    public int WtPresetTare;

    // ---------------------------------------------------------------- FCU-Erweiterung: Einstellungen

    /// <summary>Nennlast (Messbereichsendwert) in ganzen Einheiten, z. B. 1000 g</summary>
    [ModbusRegister(Access.ReadWrite, Min = 1, Max = 999999), ModbusMapping(Address = 474)]
    public uint WtFullScale;

    /// <summary>Kennwert der Waegezelle in mV/V x 100000 (z. B. 100000 = 1,00000 mV/V)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 50000, Max = 700000), ModbusMapping(Address = 476)]
    public uint WtSensitivity;

    /// <summary>Ziffernschritt-Index (3 = 10, 4 = 5, 5 = 2, 6 = 1, 7 = 0,5, 8 = 0,2, 9 = 0,1, 10 = 0,05,
    /// 11 = 0,02, 12 = 0,01)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 3, Max = 12), ModbusMapping(Address = 478)]
    public ushort WtDivision;

    /// <summary>Einheit: 0 = kg, 1 = g</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 1), ModbusMapping(Address = 479)]
    public ushort WtUnit;

    /// <summary>Hoechstlast (ohne Komma); Ueberlast ab Hoechstlast + 9 d. 0 = Nennlast</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 480)]
    public uint WtMaxCapacity;

    /// <summary>Filterstufe 0..9 (gleitender Mittelwert, ca. 0,05 ... 7 s)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 9), ModbusMapping(Address = 482)]
    public ushort WtFilter;

    /// <summary>Stillstandsbereich in Ziffernschritten (1..10)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 1, Max = 10), ModbusMapping(Address = 483)]
    public ushort WtStabilityRange;

    /// <summary>Stillstandszeit in 0,1 s (1..30)</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "0.1s", Min = 1, Max = 30), ModbusMapping(Address = 484)]
    public ushort WtStabilityTime;

    /// <summary>Nullstellbereich: Summe aller Nullstellungen hoechstens +/- dieses Gewicht (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 485)]
    public uint WtZeroRange;

    /// <summary>Nullnachfuehrung in Ziffernschritten (0 = aus, 1..5)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 5), ModbusMapping(Address = 487)]
    public ushort WtZeroTracking;

    /// <summary>Einschalt-Nullstellen: beim Start auf Null, wenn |Brutto| hoechstens so gross (0 = aus)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 488)]
    public uint WtPowerOnZero;

    /// <summary>Unterlastgrenze: Meldung, wenn Brutto kleiner als -Wert (ohne Komma)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 490)]
    public uint WtUnderload;

    /// <summary>Ausgang 1: Bit 0..2 Funktion (0 aus, 1 Gewicht, 2 Gewicht bei Stillstand, 3 Sammelalarm,
    /// 4 fernbedient), Bit 4 Bezug Netto, Bit 5 Oeffner, Bit 8..15 Verzoegerung in 0,1 s</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex"), ModbusMapping(Address = 492)]
    public ushort WtOutput1Config;

    /// <summary>Ausgang 2 (wie WtOutput1Config)</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex"), ModbusMapping(Address = 493)]
    public ushort WtOutput2Config;

    /// <summary>Ausgang 3 (wie WtOutput1Config)</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex"), ModbusMapping(Address = 494)]
    public ushort WtOutput3Config;

    /// <summary>Eingangsfunktionen: Bit 0..3 Eingang 1, Bit 4..7 Eingang 2 (0 keine, 1 Nullstellen,
    /// 2 Tarieren, 3 Tara loeschen, 4 Anzeige halten)</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex"), ModbusMapping(Address = 495)]
    public ushort WtInputConfig;

    /// <summary>Analogausgang: 0 = 4..20 mA, 1 = 0..20 mA, 2 = 0..10 V, 3 = 0..5 V; Bit 4 Bezug Netto</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 496)]
    public ushort WtAnalogConfig;

    /// <summary>Virtuelle Eingangsklemmen (Bit 0 Eingang 1, Bit 1 Eingang 2): die FCU hat keine eigenen
    /// 24-V-Eingaenge fuer den Transmitter, SPS oder Web-Oberflaeche schalten sie hier</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary"), ModbusMapping(Address = 497)]
    public ushort WtInputTerminals;

    /// <summary>Messsignal-Quelle: 0 = Waegezelle A (HX711), 1 = Simulation (WtSimulatedRaw, z. B. von
    /// der Web-Oberflaeche mit virtuellen Gewichten)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 1), ModbusMapping(Address = 498)]
    public ushort WtSignalSource;

    /// <summary>Simulierter A/D-Wert (wie Register 220: 1 mV/V = 2147484)</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 452)]
    public int WtSimulatedRaw;

    /// <summary>Fehler-Simulation fuer den Unterricht: Bit 0 Speisung/Fuehler unterbrochen, Bit 1
    /// Signalleitung unterbrochen, Bit 2 Signalleitungen kurzgeschlossen, Bit 3 Signal verpolt</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary"), ModbusMapping(Address = 499)]
    public ushort WtFaultSimulation;

    // ---------------------------------------------------------------- FCU-Erweiterung: Diagnose

    /// <summary>Ergebnis des letzten Befehls: 0 ausgefuehrt, 1 laeuft (wartet auf Stillstand),
    /// 2 kein Stillstand, 3 ausserhalb des Bereichs, 4 Stoerung steht an, 5 Kalibrierung abgelehnt,
    /// 6 unbekannter Befehl, 7 Wert ungueltig, 8 Speichern fehlgeschlagen</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 420)]
    public ushort WtCommandResult;

    /// <summary>Weitere Zustaende (siehe WtExtStatusBits)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 421)]
    public WtExtStatusBits WtExtStatus;

    /// <summary>A/D-Rohwert, der verarbeitet wird (nach Quelle und Fehler-Simulation)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 422)]
    public int WtRawCounts;

    /// <summary>Messsignal in mV/V x 100000 (mV/V-Test)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 424)]
    public int WtSignal;

    /// <summary>Kalibrierung: A/D-Wert des Nullpunkts (Waage leer)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 426)]
    public int WtCalibrationZero;

    /// <summary>Kalibrierung: A/D-Spanne fuer die Nennlast (theoretisch: Kennwert x 2147484)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 428)]
    public int WtCalibrationSpan;

    /// <summary>Analogausgang in uA (Strom) bzw. mV (Spannung)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 430)]
    public ushort WtAnalogValue;

    /// <summary>Bruttogewicht mit Vorzeichen (ohne Komma) - bequemer als Betrag + Statusbit</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 432)]
    public int WtGrossSigned;

    /// <summary>Nettogewicht mit Vorzeichen (ohne Komma)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 434)]
    public int WtNetSigned;

    /// <summary>Nullstellspeicher: Summe aller Nullstellungen seit der Kalibrierung (ohne Komma)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 436)]
    public int WtZeroOffset;

    /// <summary>Aktive Tara (ohne Komma)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 438)]
    public int WtTare;
}
