using UniversalRegisterAccess;

// FU-20 Lehrumrichter (src/features/fu20, docs/fu20.md): Prozessdaten, Bedienfeld, simulierte Klemmen
// und Last. Block 300..399 (Holding und Input; der zweite FU-20 fuer den Kompressor: VfdCompressorCtrl.cs); die Parameter stehen in VfdConveyorParam.cs (310..352).

[ModbusRegion("FU Foerderband Steuerung")]
public class VfdConveyorCtrl
{
    /// <summary>0 = Foerderband-PWM (ConveyorPwm) frei wie bisher, 1 = der FU-20 stellt ConveyorPwm
    /// aus seiner Drehzahl (Schreibzugriffe auf ConveyorPwm werden dann im naechsten Zyklus ueberschrieben).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Display = "bool"), ModbusMapping(Address = 300)]
    public ushort VfdConveyorEnable;

    /// <summary>Steuerwort STW1 (wirkt bei P0700 = 5): Bit 0 EIN/AUS1, 1 kein AUS2, 2 kein AUS3,
    /// 3 Betrieb freigeben, 7 Quittieren (Flanke), 8 JOG, 10 Fuehrung durch Feldbus, 11 Reversieren.
    /// Ruhewert 047E hex, Start 047F hex.</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex"), ModbusMapping(Address = 301)]
    public ushort VfdConveyorStw1;

    /// <summary>Hauptsollwert HSW (wirkt bei P1000 = 5): 4000 hex (16384) = P2000, negativ = links.</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 302)]
    public short VfdConveyorHsw;

    /// <summary>Taste am Bedienfeld: 1 EIN, 2 AUS1, 3 AUS2, 4 JOG gedrueckt (alle 500 ms wiederholen),
    /// 5 JOG los, 6 Reversieren, 7 Quittieren, 8 Betriebsart HAND/JOG/AUTO, 9/10 MOP +/- 0,1 Hz,
    /// 11/12 MOP +/- 1 Hz, 13 Setup verlassen. Die Firmware antwortet mit 0 (ausgefuehrt) oder -1 (abgelehnt).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 303)]
    public short VfdConveyorBopCmd;

    /// <summary>Simulierte Digitaleingaenge DI1..DI4 (Bit 0..3), Funktion nach P0701..P0704.</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary"), ModbusMapping(Address = 304)]
    public ushort VfdConveyorDi;

    /// <summary>Simulierter Analogeingang AI1, 0..10 V (0,01 V), 10 V = P1082.</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "0,01 V", Display = "range", Min = 0, Max = 1000), ModbusMapping(Address = 305)]
    public ushort VfdConveyorAi1;

    /// <summary>Simulierte Last: Lastmoment in Prozent des Motornennmoments (0..200).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 306)]
    public ushort VfdConveyorLoadTorque;

    /// <summary>Simulierte Last: Schwungmasse als Vielfaches der Motortraegheit (0,1).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 307)]
    public ushort VfdConveyorLoadInertia;

    /// <summary>Simuliertes Netz: 1 = vorhanden, 0 = ausgefallen (Unterspannung F3).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Display = "bool"), ModbusMapping(Address = 308)]
    public ushort VfdConveyorMains;

    /// <summary>Tastgrad des Foerderband-MOSFET bei Motornenndrehzahl P0311 (Promille).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Promille", Display = "range", Min = 0, Max = 1000), ModbusMapping(Address = 309)]
    public ushort VfdConveyorPwmAtRated;

    /// <summary>Verschaltungsmakro Cn anwenden (1 BOP, 2 Klemmen+AI1, 3 Festfrequenzen, 11 Feldbus),
    /// nur im Stillstand. Antwort 0 oder -1.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 360)]
    public short VfdConveyorConnMacro;

    /// <summary>Anwendungsmakro AP anwenden (10 Pumpe, 20 Luefter, 30 Foerderband), nur im Stillstand.
    /// Antwort 0 oder -1.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 361)]
    public short VfdConveyorAppMacro;
}
