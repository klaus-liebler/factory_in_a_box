using UniversalRegisterAccess;

// Blockerkennung: in welchen Slot (1, 2 oder 3) der erkannte Block gehoert. Spaeter liefert das eine
// KI-Kamera als I2C-Slave, die die FCU abfragt (Schnittstelle noch offen); bis dahin schreibt ein
// Zufallsgenerator alle 5 s einen neuen Slot (src/features/block_detection).
[ModbusRegion("Blockerkennung")]
public class BlockDetection
{
    /// <summary>Erkannter Slot des Blocks: 1, 2 oder 3; 0 = noch kein Block erkannt</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 160)]
    public ushort BlockSlot;

    /// <summary>Zaehlt jede Erkennung (auch denselben Slot zweimal hintereinander): eine neue Erkennung
    /// ist eine Aenderung dieses Zaehlers</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 161)]
    public ushort BlockCount;

    /// <summary>Quelle der Erkennung: 0 = KI-Kamera, 1 = Zufallsgenerator (keine Kamera)</summary>
    [ModbusRegister(Access.ReadOnly), ModbusMapping(Address = 162)]
    public ushort BlockSource;
}
