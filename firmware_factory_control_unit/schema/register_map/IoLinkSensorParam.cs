using UniversalRegisterAccess;

// Simulierte Reflexions-Lichtschranke RL-16 IOL mit IO-Link (Lehrmodell, angelehnt an SICK W16 und das
// IO-Link Smart Sensor Profile) an Port X1 eines simulierten IO-Link-Masters. Das Geraetemodell laeuft in
// der Firmware (src/features/iolink_sensor), Block 500..599 (FU-20 300..399, Waage 400..499).
// Konzept und Prototyp: Projektordner io-link-sensor/, Workspace web/src/workspaces/iolink-sensor.
[ModbusRegion("IO-Link-Sensor Parameter")]
public class IoLinkSensorParam
{
    /// <summary>SSC1 Schaltpunkt SP1 (Index 60.1), Empfangspegel</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Digits", Display = "range", Min = 100, Max = 16000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 500)]
    public ushort IolSp1;

    /// <summary>SSC1 Schaltpunkt SP2 (Index 60.2), nur Fenster/Zweipunkt</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Digits", Min = 0, Max = 16000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 501)]
    public ushort IolSp2;

    /// <summary>SSC1 Logik (Index 61.1): 0 hellschaltend (High active), 1 dunkelschaltend; Drehschalter L/D uebersteuert</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 1, Kind = RegisterKind.Parameter), ModbusMapping(Address = 502)]
    public ushort IolLogic1;

    /// <summary>SSC1 Modus (Index 61.2): 0 aus, 1 Einpunkt, 2 Fenster, 3 Zweipunkt</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 3, Kind = RegisterKind.Parameter), ModbusMapping(Address = 503)]
    public ushort IolMode1;

    /// <summary>SSC1 Hysterese (Index 61.3), 0 = automatisch 10 % von SP1</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Digits", Min = 0, Max = 4000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 504)]
    public ushort IolHyst1;

    /// <summary>SSC2 Schaltpunkt SP1 (Index 62.1)</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Digits", Min = 100, Max = 16000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 505)]
    public ushort IolSp1B;

    /// <summary>SSC2 Schaltpunkt SP2 (Index 62.2)</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Digits", Min = 0, Max = 16000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 506)]
    public ushort IolSp2B;

    /// <summary>SSC2 Logik (Index 63.1)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 1, Kind = RegisterKind.Parameter), ModbusMapping(Address = 507)]
    public ushort IolLogic2;

    /// <summary>SSC2 Modus (Index 63.2)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 3, Kind = RegisterKind.Parameter), ModbusMapping(Address = 508)]
    public ushort IolMode2;

    /// <summary>SSC2 Hysterese (Index 63.3)</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Digits", Min = 0, Max = 4000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 509)]
    public ushort IolHyst2;

    /// <summary>Teach-Empfindlichkeit (Index 80): 0 Standard 50 %, 1 transparent 85 %, 2 hohe Reserve 25 %</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 2, Kind = RegisterKind.Parameter), ModbusMapping(Address = 510)]
    public ushort IolTeachMode;

    /// <summary>Zeitfunktion Q1 (Index 1085): 0 aus, 1 Einschalt-, 2 Ausschalt-, 3 Ein/Aus-Verzoegerung, 4 Impuls</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 4, Kind = RegisterKind.Parameter), ModbusMapping(Address = 511)]
    public ushort IolTimerMode;

    /// <summary>Zeit 1 (Index 1087)</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "ms", Min = 1, Max = 30000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 512)]
    public ushort IolTime1;

    /// <summary>Zeit 2 (Index 1088)</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "ms", Min = 1, Max = 30000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 513)]
    public ushort IolTime2;

    /// <summary>Pin 2 (Index 121): 0 aus, 1 Q1 invertiert, 2 SSC2, 3 Warnausgang</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 3, Kind = RegisterKind.Parameter), ModbusMapping(Address = 514)]
    public ushort IolPin2Config;

    /// <summary>Q1 Ausgangsschaltung Pin 4 (Index 91): 1 PNP, 2 NPN, 3 Gegentakt</summary>
    [ModbusRegister(Access.ReadWrite, Min = 1, Max = 3, Kind = RegisterKind.Parameter), ModbusMapping(Address = 515)]
    public ushort IolOutType;

    /// <summary>Pin 2 Ausgangsschaltung (Index 92): 1 PNP, 2 NPN, 3 Gegentakt</summary>
    [ModbusRegister(Access.ReadWrite, Min = 1, Max = 3, Kind = RegisterKind.Parameter), ModbusMapping(Address = 516)]
    public ushort IolOutType2;

    /// <summary>Warnschwelle Funktionsreserve (Index 179) in 0,1</summary>
    [ModbusRegister(Access.ReadWrite, Min = 11, Max = 40, Kind = RegisterKind.Parameter), ModbusMapping(Address = 517)]
    public ushort IolQorWarn;

    /// <summary>Device Access Locks (Index 12): Bit 0 Parameter, Bit 1 Data Storage, Bit 3 lokale Bedienung</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary", Kind = RegisterKind.Parameter), ModbusMapping(Address = 518)]
    public ushort IolAccessLocks;

    /// <summary>Find me (Index 204): alle LEDs blinken</summary>
    [ModbusRegister(Access.ReadWrite, Display = "bool", Kind = RegisterKind.Parameter), ModbusMapping(Address = 519)]
    public ushort IolFindMe;

    /// <summary>Sender aus (Index 97), Testfunktion</summary>
    [ModbusRegister(Access.ReadWrite, Display = "bool", Kind = RegisterKind.Parameter), ModbusMapping(Address = 520)]
    public ushort IolSenderOff;

    /// <summary>Teach-in Channel (Index 58): 0 Standard, 1 SSC1, 2 SSC2</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 2, Kind = RegisterKind.Parameter), ModbusMapping(Address = 521)]
    public ushort IolTeachChannel;

    /// <summary>Systemkommando (Index 2), z. B. 0x41 Teach SP1, 0x43/0x44 TP1/TP2, 0x40 Apply, 0x47/0x48 dynamisch, 0x82 Werkseinstellung; liest danach 0, Ergebnis in IolCommandResult</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Command), ModbusMapping(Address = 522)]
    public ushort IolSystemCommand;

    /// <summary>Lokale Bedienung am Geraet (schreibt die 3D-Ansicht): Bit 0..1 Drehschalter (0 L, 1 D, 2 M), Bit 2 Teach-Taste gedrueckt</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 523)]
    public ushort IolLocalUi;

    /// <summary>ISDU-Postfach: Index</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 524)]
    public ushort IolIsduIndex;

    /// <summary>ISDU-Postfach: Subindex (0 = ganzer Datensatz)</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 525)]
    public ushort IolIsduSubindex;

    /// <summary>ISDU-Postfach Auftrag: Bit 0..7 Datenlaenge beim Schreiben, Bit 8 Lesen, Bit 9 Schreiben; die Firmware setzt Bit 15 (fertig) und bei Fehler Bit 14</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Command), ModbusMapping(Address = 526)]
    public ushort IolIsduControl;

    /// <summary>ISDU-Postfach Ergebnis: 0 ok bzw. Fehlercode 0x80xx; nach dem Lesen Laenge der Antwort in Bit 0..7 von IolIsduControl</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 527)]
    public ushort IolIsduStatus;

    /// <summary>ISDU-Postfach Daten, Byte 0 (hohes Byte) und 1</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 528)]
    public ushort IolIsduData0;

    /// <summary>ISDU-Postfach Daten, Byte 2 (hohes Byte) und 3</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 529)]
    public ushort IolIsduData1;

    /// <summary>ISDU-Postfach Daten, Byte 4 (hohes Byte) und 5</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 530)]
    public ushort IolIsduData2;

    /// <summary>ISDU-Postfach Daten, Byte 6 (hohes Byte) und 7</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 531)]
    public ushort IolIsduData3;

    /// <summary>ISDU-Postfach Daten, Byte 8 (hohes Byte) und 9</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 532)]
    public ushort IolIsduData4;

    /// <summary>ISDU-Postfach Daten, Byte 10 (hohes Byte) und 11</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 533)]
    public ushort IolIsduData5;

    /// <summary>ISDU-Postfach Daten, Byte 12 (hohes Byte) und 13</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 534)]
    public ushort IolIsduData6;

    /// <summary>ISDU-Postfach Daten, Byte 14 (hohes Byte) und 15</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 535)]
    public ushort IolIsduData7;

    /// <summary>ISDU-Postfach Daten, Byte 16 (hohes Byte) und 17</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 536)]
    public ushort IolIsduData8;

    /// <summary>ISDU-Postfach Daten, Byte 18 (hohes Byte) und 19</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 537)]
    public ushort IolIsduData9;

    /// <summary>ISDU-Postfach Daten, Byte 20 (hohes Byte) und 21</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 538)]
    public ushort IolIsduData10;

    /// <summary>ISDU-Postfach Daten, Byte 22 (hohes Byte) und 23</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 539)]
    public ushort IolIsduData11;

    /// <summary>ISDU-Postfach Daten, Byte 24 (hohes Byte) und 25</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 540)]
    public ushort IolIsduData12;

    /// <summary>ISDU-Postfach Daten, Byte 26 (hohes Byte) und 27</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 541)]
    public ushort IolIsduData13;

    /// <summary>ISDU-Postfach Daten, Byte 28 (hohes Byte) und 29</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 542)]
    public ushort IolIsduData14;

    /// <summary>ISDU-Postfach Daten, Byte 30 (hohes Byte) und 31</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex", Kind = RegisterKind.Parameter), ModbusMapping(Address = 543)]
    public ushort IolIsduData15;

    /// <summary>Port X1 Betriebsart: 0 aus, 1 DI (SIO), 3 IO-Link</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 3, Kind = RegisterKind.Parameter), ModbusMapping(Address = 544)]
    public ushort IolPortMode;

    /// <summary>Port X1 Validierung: 0 keine, 1 typkompatibel, 2 identisch</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 2, Kind = RegisterKind.Parameter), ModbusMapping(Address = 545)]
    public ushort IolPortValidation;

    /// <summary>Port X1 Data Storage: 0 aus, 1 Sichern + Wiederherstellen, 2 nur Wiederherstellen</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 2, Kind = RegisterKind.Parameter), ModbusMapping(Address = 546)]
    public ushort IolPortDsMode;

    /// <summary>Port X1 Aktion: 1 gestecktes Geraet projektieren, 2 Data-Storage-Kopie loeschen, 3 gleiches Geraet tauschen, 4 anderen Typ stecken; liest danach 0</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 547)]
    public ushort IolPortAction;
}
