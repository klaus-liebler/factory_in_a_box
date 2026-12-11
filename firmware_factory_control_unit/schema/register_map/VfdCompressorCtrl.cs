using UniversalRegisterAccess;

// Zweiter FU-20 Lehrumrichter, er stellt den Kompressor (src/features/fu20, docs/fu20.md). Register fuer
// Register wie der Foerderband-FU-20 (VfdConveyorCtrl.cs, VfdConveyorParam.cs, VfdConveyorStatus.cs): Holding 200..261 (dort
// 300..361), Input 270..288 (dort 300..318). Unter 512, weil EtherCAT die PDO-Nummer aus der Adresse
// bildet (1600h/1A00h + Adresse). Aenderungen an den VfdConveyor-Dateien hier nachziehen; fu20.cpp prueft die Lage.

[ModbusRegion("FU Kompressor Steuerung")]
public class VfdCompressorCtrl
{
    /// <summary>0 = Kompressor-PWM (CompressorPwm) frei wie bisher, 1 = der FU-20 stellt CompressorPwm
    /// aus seiner Drehzahl (Schreibzugriffe auf CompressorPwm werden dann im naechsten Zyklus ueberschrieben).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Display = "bool"), ModbusMapping(Address = 200)]
    public ushort VfdCompressorEnable;

    /// <summary>Steuerwort STW1 (wirkt bei P0700 = 5): Bit 0 EIN/AUS1, 1 kein AUS2, 2 kein AUS3,
    /// 3 Betrieb freigeben, 7 Quittieren (Flanke), 8 JOG, 10 Fuehrung durch Feldbus, 11 Reversieren.
    /// Ruhewert 047E hex, Start 047F hex.</summary>
    [ModbusRegister(Access.ReadWrite, Display = "hex"), ModbusMapping(Address = 201)]
    public ushort VfdCompressorStw1;

    /// <summary>Hauptsollwert HSW (wirkt bei P1000 = 5): 4000 hex (16384) = P2000, negativ = links.</summary>
    [ModbusRegister(Access.ReadWrite), ModbusMapping(Address = 202)]
    public short VfdCompressorHsw;

    /// <summary>Taste am Bedienfeld: 1 EIN, 2 AUS1, 3 AUS2, 4 JOG gedrueckt (alle 500 ms wiederholen),
    /// 5 JOG los, 6 Reversieren, 7 Quittieren, 8 Betriebsart HAND/JOG/AUTO, 9/10 MOP +/- 0,1 Hz,
    /// 11/12 MOP +/- 1 Hz, 13 Setup verlassen. Die Firmware antwortet mit 0 (ausgefuehrt) oder -1 (abgelehnt).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 203)]
    public short VfdCompressorBopCmd;

    /// <summary>Simulierte Digitaleingaenge DI1..DI4 (Bit 0..3), Funktion nach P0701..P0704.</summary>
    [ModbusRegister(Access.ReadWrite, Display = "binary"), ModbusMapping(Address = 204)]
    public ushort VfdCompressorDi;

    /// <summary>Simulierter Analogeingang AI1, 0..10 V (0,01 V), 10 V = P1082.</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "0,01 V", Display = "range", Min = 0, Max = 1000), ModbusMapping(Address = 205)]
    public ushort VfdCompressorAi1;

    /// <summary>Simulierte Last: Lastmoment in Prozent des Motornennmoments (0..200).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "%"), ModbusMapping(Address = 206)]
    public ushort VfdCompressorLoadTorque;

    /// <summary>Simulierte Last: Schwungmasse als Vielfaches der Motortraegheit (0,1).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter), ModbusMapping(Address = 207)]
    public ushort VfdCompressorLoadInertia;

    /// <summary>Simuliertes Netz: 1 = vorhanden, 0 = ausgefallen (Unterspannung F3).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Display = "bool"), ModbusMapping(Address = 208)]
    public ushort VfdCompressorMains;

    /// <summary>Tastgrad des Kompressor-MOSFET bei Motornenndrehzahl P0311 (Promille).</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Parameter, Unit = "Promille", Display = "range", Min = 0, Max = 1000), ModbusMapping(Address = 209)]
    public ushort VfdCompressorPwmAtRated;

    /// <summary>Verschaltungsmakro Cn anwenden (1 BOP, 2 Klemmen+AI1, 3 Festfrequenzen, 11 Feldbus),
    /// nur im Stillstand. Antwort 0 oder -1.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 260)]
    public short VfdCompressorConnMacro;

    /// <summary>Anwendungsmakro AP anwenden (10 Pumpe, 20 Luefter, 30 Foerderband), nur im Stillstand.
    /// Antwort 0 oder -1.</summary>
    [ModbusRegister(Access.ReadWrite, Kind = RegisterKind.Command), ModbusMapping(Address = 261)]
    public short VfdCompressorAppMacro;
}
