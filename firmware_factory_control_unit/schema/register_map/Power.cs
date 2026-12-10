using UniversalRegisterAccess;

[ModbusRegion("Stromversorgung")]
public class Power
{
    /// <summary>Busspannung (INA226, 2 mOhm Shunt)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mV", I2cBus = "I2C_4"), ModbusMapping(Address = 110)]
    [BacnetObject(BacnetObjectType.AnalogInput, 3, Name = "Versorgung Spannung", Units = "Volts", Scale = 0.001, CovIncrement = 0.1, FaultRegister = nameof(Power.PwrStatus))]
    [BacnetAlarm(1, LowLimit = 18, Deadband = 0.5, TimeDelay = 5)]
    public ushort PwrBusVoltageMv;

    /// <summary>Shunt-Spannung (INA226, 2 mOhm Shunt)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "uV", I2cBus = "I2C_4"), ModbusMapping(Address = 111)]
    public short PwrShuntVoltageUv;

    /// <summary>Stromaufnahme (INA226, 2 mOhm Shunt)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mA", I2cBus = "I2C_4"), ModbusMapping(Address = 112)]
    [BacnetObject(BacnetObjectType.AnalogInput, 4, Name = "Versorgung Strom", Units = "Amperes", Scale = 0.001, CovIncrement = 0.05, FaultRegister = nameof(Power.PwrStatus))]
    public short PwrCurrentMa;

    /// <summary>Leistungsaufnahme (INA226)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mW", I2cBus = "I2C_4"), ModbusMapping(Address = 113)]
    [BacnetObject(BacnetObjectType.AnalogInput, 5, Name = "Versorgung Leistung", Units = "Watts", Scale = 0.001, CovIncrement = 0.5, FaultRegister = nameof(Power.PwrStatus))]
    [BacnetTrend(2, Name = "Versorgung Leistung Verlauf", IntervalS = 10, Records = 360)]
    public ushort PwrPowerMw;

    /// <summary>Aktiv ausgehandelte USB-PD-Spannung, PDSink::activeVoltage</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mV"), ModbusMapping(Address = 114)]
    public ushort PwrPdVoltageMv;

    /// <summary>Aktiv ausgehandelter USB-PD-Maximalstrom, PDSink::activeCurrent</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mA"), ModbusMapping(Address = 115)]
    public ushort PwrPdCurrentMa;

    /// <summary>0 = verbunden und Spannung eingestellt, 1 = verbunden aber Spannung nicht
    /// einstellbar, 2 = kein USB-PD-Netzteil erkannt</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status"), ModbusMapping(Address = 116)]
    [BacnetObject(BacnetObjectType.MultiStateInput, 1, Name = "USB-PD Zustand",
        States = ["Spannung eingestellt", "Spannung nicht einstellbar", "kein USB-PD-Netzteil"])]
    [BacnetAlarm(1, AlarmStates = [2, 3], TimeDelay = 5)]
    public ushort PwrPdStatus;

    /// <summary>0 = ok, ungleich 0 = Fehler (aktuell: 1 = INA226 nicht erkannt/Init
    /// fehlgeschlagen)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "I2C_4"), ModbusMapping(Address = 117)]
    public ushort PwrStatus;

    /// <summary>USB-Ladeprotokoll (Bitfeld wie CH224Q-Register 0x09): Bit0 BC, Bit1 QC2, Bit2 QC3,
    /// Bit3 PD, Bit4 EPR ausgehandelt; Bit5 Netzteil bietet EPR, Bit6 bietet AVS (Revision 3: CH224Q
    /// ueber I2C; Revision 1: nur Bit3 vom eigenen USB-PD-Sink; Revision 2: 0)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "binary"), ModbusMapping(Address = 118)]
    public ushort PwrPdProtocol;

    /// <summary>eFuse (TPS26631) PGOOD: 1 = Ausgang eingeschaltet und gut, 0 = abgeschaltet
    /// (Ueberstrom, Unter-/Ueberspannung); Revisionen 2/3, Revision 1 ohne eFuse: immer 1</summary>
    [ModbusRegister(Access.ReadOnly, Gpio = "Rev3 PA10", Display = "bool"), ModbusMapping(Address = 119)]
    public ushort PwrEfuseGood;

    /// <summary>USB-Geraeteanschluss: 1 = VBUS vorhanden (ein Host ist angesteckt)</summary>
    [ModbusRegister(Access.ReadOnly, Gpio = "Rev3 PC0", Display = "bool"), ModbusMapping(Address = 120)]
    public ushort PwrUsbVbus;
}
