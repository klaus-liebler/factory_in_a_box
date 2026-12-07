using UniversalRegisterAccess;

// Simulierte Reflexions-Lichtschranke RL-16 IOL mit IO-Link (Lehrmodell, angelehnt an SICK W16 und das
// IO-Link Smart Sensor Profile) an Port X1 eines simulierten IO-Link-Masters. Das Geraetemodell laeuft in
// der Firmware (src/features/iolink_sensor), Block 500..599 (FU-20 300..399, Waage 400..499).
// Konzept und Prototyp: Projektordner io-link-sensor/, Workspace web/src/workspaces/iolink-sensor.
[ModbusRegion("IO-Link-Sensor Prozessdaten")]
public class IoLinkSensorStatus
{
    /// <summary>Prozessdaten wie auf der IO-Link-Leitung: Bit 0 QL1 (Q1), Bit 1 QL2 (Pin 2), Bit 2..15 Empfangspegel (14 bit); 0 bei ungueltigen Prozessdaten</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 500)]
    public ushort IolPdIn;

    /// <summary>Empfangspegel (Index 180)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "Digits"), ModbusMapping(Address = 501)]
    public ushort IolLevel;

    /// <summary>Funktionsreserve = freier Pegel / SP1 (Index 115), in 0,01</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "0,01"), ModbusMapping(Address = 502)]
    public ushort IolQualityOfRun;

    /// <summary>Device Status (Index 36): 0 ok, 1 Wartung, 2 ausserhalb Spezifikation, 3 Funktionspruefung, 4 Fehler</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status"), ModbusMapping(Address = 503)]
    public ushort IolDeviceStatus;

    /// <summary>Teach-in Result (Index 59): Bit 0..3 Zustand (0 IDLE, 1 SP1 ok, 2 SP2 ok, 4 wartet, 5 laeuft, 7 Fehler), Bit 4 TP1, Bit 5 TP2</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 504)]
    public ushort IolTeachResult;

    /// <summary>Quality of Teach SSC1 (Index 114.1)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "%"), ModbusMapping(Address = 505)]
    public ushort IolQualityOfTeach;

    /// <summary>Anstehendes Ereignis 1 (Code, 0 = keins; Detailed Device Status Index 37)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 506)]
    public ushort IolEvent1;

    /// <summary>Anstehendes Ereignis 2</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 507)]
    public ushort IolEvent2;

    /// <summary>Anstehendes Ereignis 3</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 508)]
    public ushort IolEvent3;

    /// <summary>Zaehlt jedes gemeldete Ereignis (Geraet und Port), fuer die Ereignisliste</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 509)]
    public ushort IolEventCounter;

    /// <summary>Code des zuletzt gemeldeten Ereignisses</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 510)]
    public ushort IolLastEventCode;

    /// <summary>Modus des letzten Ereignisses: 1 einmalig, 2 kommt, 3 geht; Bit 8 = vom Master (Port)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 511)]
    public ushort IolLastEventMode;

    /// <summary>Rueckmeldung der lokalen Bedienung fuer die LEDs: 0 keine, 1 Teach ok, 2 Teach fehlgeschlagen, 3 abgebrochen, 4 gesperrt</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 512)]
    public ushort IolTeachFlash;

    /// <summary>Schaltspiele Q1 seit Reset (Index 191)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 513)]
    public uint IolSwitchCount;

    /// <summary>Betriebsstunden gesamt (Index 190.1)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "h"), ModbusMapping(Address = 515)]
    public uint IolOperatingHours;

    /// <summary>Port X1: Bit 0..3 Zustand (0 aus, 1 Hochlauf, 2 IO-Link Betrieb, 3 DI, 4 kein Geraet, 5 Fehler Validierung), Bit 8 Data-Storage-Kopie vorhanden, Bit 9 andere Device-ID gesteckt</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 517)]
    public ushort IolPortState;

    /// <summary>Geraetetemperatur (Index 154)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "degC"), ModbusMapping(Address = 518)]
    public short IolTemperature;

    /// <summary>Ergebnis des letzten Systemkommandos bzw. Parameter-Schreibens: 0 ok, sonst ISDU-Fehlercode 0x80xx</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 519)]
    public ushort IolCommandResult;

    /// <summary>Werkstueck 1 fuer die 3D-Ansicht: hohes Byte Art (0 keins, 1 Holz, 2 Acryl, 3 Folie, 4 Metall, 5 flach, Bit 7 = von Hand gehalten), niedriges Byte reserviert</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 520)]
    public ushort IolObject1;

    /// <summary>Lage Werkstueck 1 relativ zum Lichtstrahl</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm"), ModbusMapping(Address = 521)]
    public short IolObject1X;

    /// <summary>Werkstueck 2 (wie IolObject1)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 522)]
    public ushort IolObject2;

    /// <summary>Lage Werkstueck 2</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm"), ModbusMapping(Address = 523)]
    public short IolObject2X;

    /// <summary>Werkstueck 3 (wie IolObject1)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 524)]
    public ushort IolObject3;

    /// <summary>Lage Werkstueck 3</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm"), ModbusMapping(Address = 525)]
    public short IolObject3X;

    /// <summary>Werkstueck 4 (wie IolObject1)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 526)]
    public ushort IolObject4;

    /// <summary>Lage Werkstueck 4</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm"), ModbusMapping(Address = 527)]
    public short IolObject4X;

    /// <summary>Verschmutzung von Frontscheibe und Reflektor (nur Simulation, das echte Geraet kennt sie nicht)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "Promille"), ModbusMapping(Address = 528)]
    public ushort IolDirt;

    /// <summary>Seriennummer des gesteckten Geraets (letzte 4 Ziffern, aendert sich beim Geraetetausch)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 529)]
    public ushort IolSerial;

    /// <summary>Bandgeschwindigkeit in der Simulation</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm/s"), ModbusMapping(Address = 530)]
    public ushort IolBeltSpeed;

    /// <summary>Ereignisprotokoll Eintrag 0 (neuestes): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 540)]
    public ushort IolHistory0Code;

    /// <summary>Ereignisprotokoll Eintrag 0: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 541)]
    public ushort IolHistory0Mode;

    /// <summary>Ereignisprotokoll Eintrag 1 (1 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 542)]
    public ushort IolHistory1Code;

    /// <summary>Ereignisprotokoll Eintrag 1: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 543)]
    public ushort IolHistory1Mode;

    /// <summary>Ereignisprotokoll Eintrag 2 (2 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 544)]
    public ushort IolHistory2Code;

    /// <summary>Ereignisprotokoll Eintrag 2: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 545)]
    public ushort IolHistory2Mode;

    /// <summary>Ereignisprotokoll Eintrag 3 (3 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 546)]
    public ushort IolHistory3Code;

    /// <summary>Ereignisprotokoll Eintrag 3: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 547)]
    public ushort IolHistory3Mode;

    /// <summary>Ereignisprotokoll Eintrag 4 (4 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 548)]
    public ushort IolHistory4Code;

    /// <summary>Ereignisprotokoll Eintrag 4: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 549)]
    public ushort IolHistory4Mode;

    /// <summary>Ereignisprotokoll Eintrag 5 (5 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 550)]
    public ushort IolHistory5Code;

    /// <summary>Ereignisprotokoll Eintrag 5: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 551)]
    public ushort IolHistory5Mode;

    /// <summary>Ereignisprotokoll Eintrag 6 (6 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 552)]
    public ushort IolHistory6Code;

    /// <summary>Ereignisprotokoll Eintrag 6: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 553)]
    public ushort IolHistory6Mode;

    /// <summary>Ereignisprotokoll Eintrag 7 (7 davor): Code, 0 = leer</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 554)]
    public ushort IolHistory7Code;

    /// <summary>Ereignisprotokoll Eintrag 7: Modus wie IolLastEventMode</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 555)]
    public ushort IolHistory7Mode;

    /// <summary>Lichtschranke 1 roh: Pegel des GPIO (1 = high; die reale NPN-Lichtschranke zieht bei Unterbrechung auf 0), ohne Speicherung kurzer Unterbrechungen</summary>
    [ModbusRegister(Access.ReadOnly, Display = "bool"), ModbusMapping(Address = 556)]
    public ushort IolLb1Gpio;

    /// <summary>Lichtschranke 1 gemischt: das reale Teil (Lightbarrier1, wie die FCU es liest) im Strahl der simulierten RL-16 IOL, verarbeitet mit deren Einstellungen (Schaltlogik, Zeitstufe, Ausgangsschaltung, Port); 1 = unterbrochen</summary>
    [ModbusRegister(Access.ReadOnly, Display = "bool"), ModbusMapping(Address = 557)]
    public ushort IolLb1Mixed;

    /// <summary>Lichtschranke 1 simuliert: Q1 der RL-16 IOL am simulierten Förderband (3D-Ansicht); 1 = unterbrochen</summary>
    [ModbusRegister(Access.ReadOnly, Display = "bool"), ModbusMapping(Address = 558)]
    public ushort IolLb1Simulated;
}
