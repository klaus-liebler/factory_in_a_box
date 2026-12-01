using UniversalRegisterAccess;

[ModbusRegion("Lichtschranken")]
public class Lightbarrier
{
    /// <summary>Lichtschranke 1 (NPN, aktiv=LOW)</summary>
    [ModbusRegister(Access.ReadOnly, Gpio = "Rev1 PC6, Rev2 PC7", Display = "bool"), ModbusMapping(Address = 180)]
    [BacnetObject(BacnetObjectType.BinaryInput, 1, Name = "Lichtschranke 1", ActiveText = "unterbrochen", InactiveText = "frei")]
    public ushort Lightbarrier1;

    /// <summary>Lichtschranke 2 (NPN, aktiv=LOW)</summary>
    [ModbusRegister(Access.ReadOnly, Gpio = "Rev1 PC7, Rev2 PC8", Display = "bool"), ModbusMapping(Address = 181)]
    [BacnetObject(BacnetObjectType.BinaryInput, 2, Name = "Lichtschranke 2", ActiveText = "unterbrochen", InactiveText = "frei")]
    public ushort Lightbarrier2;

    /// <summary>Lichtschranke 3 (NPN, aktiv=LOW) -- nur Hardware-Revision 1</summary>
    [ModbusRegister(Access.ReadOnly, Gpio = "Rev1 PC8", Display = "bool"), ModbusMapping(Address = 182)]
    [BacnetObject(BacnetObjectType.BinaryInput, 3, Name = "Lichtschranke 3", ActiveText = "unterbrochen", InactiveText = "frei")]
    public ushort Lightbarrier3;
}
