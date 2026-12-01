using UniversalRegisterAccess;

[ModbusRegion("Motor-PWM")]
public class Motor
{
    /// <summary>Foerderband-Motor Duty</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Promille", Gpio = "TIM4_CH3/PD14", Display = "range", Min = 0, Max = 1000), ModbusMapping(Address = 40)]
    [BacnetObject(BacnetObjectType.AnalogOutput, 1, Name = "Foerderband Drehzahl", Units = "Percent", Scale = 0.1, CovIncrement = 1)]
    public ushort ConveyorPwm;

    /// <summary>Kompressor-Motor Duty</summary>
    [ModbusRegister(Access.ReadWrite, Unit = "Promille", Gpio = "TIM4_CH4/PD15", Display = "range", Min = 0, Max = 1000), ModbusMapping(Address = 41)]
    [BacnetObject(BacnetObjectType.AnalogOutput, 2, Name = "Kompressor Drehzahl", Units = "Percent", Scale = 0.1, CovIncrement = 1)]
    public ushort CompressorPwm;
}
