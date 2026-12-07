using UniversalRegisterAccess;

// Drei Laser-Entfernungssensoren Nooploop TOFSense-F2 Mini (Waveshare SKU 28761, 0,02 .. 7,8 m, 50 Hz,
// 5-V-Versorgung) am ToF-Bus (Rev3 I2C4, Rev1 I2C2): per NAssistant auf I2C und ID 1..3 gestellt,
// Adresse 0x08 + ID. Ein fehlendes Modul sucht die Firmware jede Sekunde neu.
[ModbusRegion("ToF-Sensoren")]
public class Tof
{
    /// <summary>Abstand Sensor 1 (TOFSense-F2 Mini, ID 1, Adresse 0x09); gilt, wenn Tof1Status 0 ist</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm", I2cBus = "ToF-Bus 0x09"), ModbusMapping(Address = 140)]
    [BacnetObject(BacnetObjectType.AnalogInput, 6, Name = "Abstand 1", Units = "Millimeters", CovIncrement = 5, FaultRegister = nameof(Tof1Status))]
    public ushort Tof1DistanceMm;

    /// <summary>0 = gueltiger Abstand, 1 = nicht gefunden/antwortet nicht, 2 = keine gueltige Messung
    /// (nichts im Messbereich, zu wenig Signal)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "ToF-Bus 0x09"), ModbusMapping(Address = 141)]
    public ushort Tof1Status;

    /// <summary>Abstand Sensor 2 (TOFSense-F2 Mini, ID 2, Adresse 0x0A); gilt, wenn Tof2Status 0 ist</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm", I2cBus = "ToF-Bus 0x0A"), ModbusMapping(Address = 142)]
    [BacnetObject(BacnetObjectType.AnalogInput, 7, Name = "Abstand 2", Units = "Millimeters", CovIncrement = 5, FaultRegister = nameof(Tof2Status))]
    public ushort Tof2DistanceMm;

    /// <summary>0 = gueltiger Abstand, 1 = nicht gefunden/antwortet nicht, 2 = keine gueltige Messung
    /// (nichts im Messbereich, zu wenig Signal)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "ToF-Bus 0x0A"), ModbusMapping(Address = 143)]
    public ushort Tof2Status;

    /// <summary>Abstand Sensor 3 (TOFSense-F2 Mini, ID 3, Adresse 0x0B); gilt, wenn Tof3Status 0 ist</summary>
    [ModbusRegister(Access.ReadOnly, Unit = "mm", I2cBus = "ToF-Bus 0x0B"), ModbusMapping(Address = 144)]
    [BacnetObject(BacnetObjectType.AnalogInput, 8, Name = "Abstand 3", Units = "Millimeters", CovIncrement = 5, FaultRegister = nameof(Tof3Status))]
    public ushort Tof3DistanceMm;

    /// <summary>0 = gueltiger Abstand, 1 = nicht gefunden/antwortet nicht, 2 = keine gueltige Messung
    /// (nichts im Messbereich, zu wenig Signal)</summary>
    [ModbusRegister(Access.ReadOnly, Display = "status", I2cBus = "ToF-Bus 0x0B"), ModbusMapping(Address = 145)]
    public ushort Tof3Status;

    /// <summary>Signalstaerke Sensor 1 (groesser = staerkeres Echo, haengt vom Reflexionsgrad des Ziels ab)</summary>
    [ModbusRegister(Access.ReadOnly, I2cBus = "ToF-Bus 0x09"), ModbusMapping(Address = 146)]
    public ushort Tof1Signal;

    /// <summary>Signalstaerke Sensor 2</summary>
    [ModbusRegister(Access.ReadOnly, I2cBus = "ToF-Bus 0x0A"), ModbusMapping(Address = 147)]
    public ushort Tof2Signal;

    /// <summary>Signalstaerke Sensor 3</summary>
    [ModbusRegister(Access.ReadOnly, I2cBus = "ToF-Bus 0x0B"), ModbusMapping(Address = 148)]
    public ushort Tof3Signal;
}
