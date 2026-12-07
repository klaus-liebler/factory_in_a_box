using UniversalRegisterAccess;

// Simulierte Reflexions-Lichtschranke RL-16 IOL mit IO-Link (Lehrmodell, angelehnt an SICK W16 und das
// IO-Link Smart Sensor Profile) an Port X1 eines simulierten IO-Link-Masters. Das Geraetemodell laeuft in
// der Firmware (src/features/iolink_sensor), Block 500..599 (FU-20 300..399, Waage 400..499).
// Konzept und Prototyp: Projektordner io-link-sensor/, Workspace web/src/workspaces/iolink-sensor.
[ModbusRegion("IO-Link-Sensor Szene")]
public class IoLinkSensorScene
{
    /// <summary>Band: 0 Geschwindigkeit aus IolSceneSpeed, 1 aus dem Foerderband-Motor (ConveyorPwm, Register 40)</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 1, Kind = RegisterKind.Parameter), ModbusMapping(Address = 560)]
    public ushort IolSceneSpeedSource;

    /// <summary>Bandgeschwindigkeit bei manueller Vorgabe</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "mm/s", Min = 0, Max = 200, Kind = RegisterKind.Parameter), ModbusMapping(Address = 561)]
    public ushort IolSceneSpeed;

    /// <summary>Werkstuecke: 0 keine, 1 Holz, 2 Acryl, 3 Folie, 4 Metall, 5 flach, 6 gemischt</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 6, Kind = RegisterKind.Parameter), ModbusMapping(Address = 562)]
    public ushort IolSceneObjects;

    /// <summary>Luecke zwischen Werkstuecken</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "mm", Min = 10, Max = 300, Kind = RegisterKind.Parameter), ModbusMapping(Address = 563)]
    public ushort IolSceneGap;

    /// <summary>Hoehe des Lichtstrahls ueber dem Band</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "mm", Min = 4, Max = 30, Kind = RegisterKind.Parameter), ModbusMapping(Address = 564)]
    public ushort IolSceneBeamHeight;

    /// <summary>Abstand Sensor - Reflektor</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "mm", Min = 190, Max = 6000, Kind = RegisterKind.Parameter), ModbusMapping(Address = 565)]
    public ushort IolSceneDistance;

    /// <summary>Fehlausrichtung in 0,1 Grad</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 60, Kind = RegisterKind.Parameter), ModbusMapping(Address = 566)]
    public ushort IolSceneAlign;

    /// <summary>Zunahme der Verschmutzung</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "%/min", Min = 0, Max = 60, Kind = RegisterKind.Parameter), ModbusMapping(Address = 567)]
    public ushort IolSceneDirtRate;

    /// <summary>Werkstueck von Hand im Strahl: 0 keins, sonst Art wie IolSceneObjects</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 5, Kind = RegisterKind.Parameter), ModbusMapping(Address = 568)]
    public ushort IolSceneHold;

    /// <summary>Fehler einspeisen: Bit 0 Kurzschluss Q1, Bit 1 Kabelbruch, Bit 2 Uebertemperatur</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary", Kind = RegisterKind.Parameter), ModbusMapping(Address = 569)]
    public ushort IolSceneFaults;

    /// <summary>Aktion: 1 reinigen, 2 ein Werkstueck auflegen; liest danach 0</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 570)]
    public ushort IolSceneAction;

    /// <summary>Band laeuft (in der Simulation)</summary>
    [ModbusRegister(Access.ReadWrite, Display = "bool", Kind = RegisterKind.Parameter), ModbusMapping(Address = 571)]
    public ushort IolSceneRun;

    /// <summary>Quelle von Lichtschranke 1 (Register 180): 1 (Voreinstellung) Q1 des simulierten Sensors (DI-Betrieb: Pin 4 am NPN-Eingang der FCU, IO-Link-Betrieb: Prozessdatenbit Q1), 0 reale Lichtschranke</summary>
    [ModbusRegister(Access.ReadWrite, Min = 0, Max = 1, Kind = RegisterKind.Parameter), ModbusMapping(Address = 572)]
    public ushort IolLightbarrier1Source;
}
