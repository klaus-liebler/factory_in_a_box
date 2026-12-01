using UniversalRegisterAccess;

[ModbusRegion("Drucksensor")]
public class Pressure
{
    /// <summary>Analoger Drucksensor, Rohwert (ADC1 CH10)</summary>
    [ModbusRegister(Access.ReadOnly, Gpio = "PA4"), ModbusMapping(Address = 200)]
    [BacnetObject(BacnetObjectType.AnalogInput, 2, Name = "Druck Rohwert", CovIncrement = 20)]
    [BacnetTrend(1, Name = "Druck Verlauf", IntervalS = 10, Records = 360)]
    public ushort PressureRaw;
}
