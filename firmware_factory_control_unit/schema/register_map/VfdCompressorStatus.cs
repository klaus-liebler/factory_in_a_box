using UniversalRegisterAccess;

// Zweiter FU-20 (Kompressor): Zustand und Istwerte wie VfdConveyorStatus.cs, Input-Register 270..288 (VfdCompressorCtrl.cs).

[ModbusRegion("FU Kompressor Status")]
public class VfdCompressorStatus
{
    /// <summary>Zustandswort ZSW1 (r0052): Bit 0 einschaltbereit, 1 betriebsbereit, 2 Betrieb, 3 Stoerung,
    /// 4 kein AUS2, 5 kein AUS3, 6 Einschaltsperre, 7 Warnung, 8 Soll = Ist, 9 Fuehrung gefordert,
    /// 10 Maximalfrequenz erreicht, 11 Stromgrenze, 14 Motor dreht rechts.</summary>
    [ModbusRegister(Access.ReadOnly, Display = "hex"), ModbusMapping(Address = 270)]
    public ushort VfdCompressorZsw1;

    /// <summary>Hauptistwert HIW, normiert wie VfdConveyorHsw (4000 hex = P2000).</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 271)]
    public short VfdCompressorHiw;

    /// <summary>Bit 0..1 Betriebsart (0 AUTO, 1 HAND, 2 JOG), 2..3 AUS-Art (0 keine, 1 AUS1, 2 AUS2, 3 AUS3),
    /// 4..5 Befehlsquelle (0 Bedienfeld, 1 Klemmen, 2 Feldbus), 8 Impulse frei, 9 Bedienfeld reversiert.</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 272)]
    public ushort VfdCompressorState;

    /// <summary>Aktive Stoerung F-Nummer (1 Ueberstrom, 2 Ueberspannung, 3 Unterspannung, 11 Motor I2t), 0 = keine.</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status"), ModbusMapping(Address = 273)]
    public ushort VfdCompressorFault;

    /// <summary>Aktive Warnung A-Nummer (501, 502, 511, 541; die erste), 0 = keine.</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 274)]
    public ushort VfdCompressorWarning;

    /// <summary>Alle aktiven Warnungen: Bit 0 A501, 1 A502, 2 A511, 3 A541.</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 275)]
    public ushort VfdCompressorWarningBits;

    /// <summary>r0947 letzte Stoerung.</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 276)]
    public ushort VfdCompressorR0947;

    /// <summary>r0020 Frequenzsollwert vor dem Hochlaufgeber (0,01 Hz).</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "0,01 Hz"), ModbusMapping(Address = 277)]
    public short VfdCompressorR0020;

    /// <summary>r0021 Istfrequenz (0,01 Hz).</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "0,01 Hz"), ModbusMapping(Address = 278)]
    public short VfdCompressorR0021;

    /// <summary>r0022 Drehzahl.</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "1/min"), ModbusMapping(Address = 279)]
    public short VfdCompressorR0022;

    /// <summary>r0025 Ausgangsspannung.</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "V"), ModbusMapping(Address = 280)]
    public ushort VfdCompressorR0025;

    /// <summary>r0026 Zwischenkreisspannung.</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "V"), ModbusMapping(Address = 281)]
    public ushort VfdCompressorR0026;

    /// <summary>r0027 Ausgangsstrom (0,01 A).</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "0,01 A"), ModbusMapping(Address = 282)]
    public ushort VfdCompressorR0027;

    /// <summary>r0031 Drehmoment (0,01 Nm).</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "0,01 Nm"), ModbusMapping(Address = 283)]
    public short VfdCompressorR0031;

    /// <summary>r0032 Wirkleistung.</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "W"), ModbusMapping(Address = 284)]
    public short VfdCompressorR0032;

    /// <summary>r0034 Motorauslastung I2t (100 = Warnung A511, 110 = Stoerung F11).</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "%"), ModbusMapping(Address = 285)]
    public ushort VfdCompressorR0034;

    /// <summary>Restzeit der Motordatenidentifikation (0,1 s).</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "0,1 s"), ModbusMapping(Address = 286)]
    public ushort VfdCompressorIdentRemaining;

    /// <summary>Letzter abgelehnter Parameterzugriff: 1 Wertebereich, 2 kein Auswahlwert, 3 nur bei P0010 = 1,
    /// 4 nur im Stillstand, 5 ohne Wirkung (P0970/P3900).</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status"), ModbusMapping(Address = 287)]
    public ushort VfdCompressorParamError;

    /// <summary>Nummer des zuletzt abgelehnten Parameters (z. B. 1120).</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 288)]
    public ushort VfdCompressorParamErrorPar;
}
