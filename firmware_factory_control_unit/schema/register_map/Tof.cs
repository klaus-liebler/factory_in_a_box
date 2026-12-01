using UniversalRegisterAccess;

[ModbusRegion("ToF-Sensoren")]
public class Tof
{
    /// <summary>Abstand Sensor 1 (VL53L0X)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm", I2cBus = "I2C_1", I2cIrqPin = "Rev1 PC15, Rev2 PC14"), ModbusMapping(Address = 140)]
    [BacnetObject(BacnetObjectType.AnalogInput, 6, Name = "Abstand 1", Units = "Millimeters", CovIncrement = 5, FaultRegister = nameof(Tof1Status))]
    public ushort Tof1DistanceMm;

    /// <summary>0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige
    /// Messung)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "I2C_1", I2cIrqPin = "Rev1 PC15, Rev2 PC14"), ModbusMapping(Address = 141)]
    public ushort Tof1Status;

    /// <summary>Abstand Sensor 2 (VL53L0X)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm", I2cBus = "I2C_2", I2cIrqPin = "Rev1 PH1, Rev2 PE15"), ModbusMapping(Address = 142)]
    [BacnetObject(BacnetObjectType.AnalogInput, 7, Name = "Abstand 2", Units = "Millimeters", CovIncrement = 5, FaultRegister = nameof(Tof2Status))]
    public ushort Tof2DistanceMm;

    /// <summary>0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige
    /// Messung)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "I2C_2", I2cIrqPin = "Rev1 PH1, Rev2 PE15"), ModbusMapping(Address = 143)]
    public ushort Tof2Status;

    /// <summary>Abstand Sensor 3 (VL53L0X)</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm", I2cBus = "I2C_4", I2cIrqPin = "Rev1 PA3, Rev2 PD10"), ModbusMapping(Address = 144)]
    [BacnetObject(BacnetObjectType.AnalogInput, 8, Name = "Abstand 3", Units = "Millimeters", CovIncrement = 5, FaultRegister = nameof(Tof3Status))]
    public ushort Tof3DistanceMm;

    /// <summary>0 = ok, ungleich 0 = Fehler (aktuell: 1 = nicht erkannt/keine gueltige
    /// Messung)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "I2C_4", I2cIrqPin = "Rev1 PA3, Rev2 PD10"), ModbusMapping(Address = 145)]
    public ushort Tof3Status;
}
