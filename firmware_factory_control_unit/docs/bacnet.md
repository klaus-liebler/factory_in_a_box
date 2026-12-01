# BACnet/IP

The FCU is a BACnet device (BACnet/IP, UDP 47808, rto5s `rtos::bacnet`, rto5s docs/bacnet.md) on both interfaces: Ethernet (DHCP) and USB CDC-NCM (192.168.173.1). It shows the components of the factory that have an equivalent in building automation; the robot arm, the Malibotti and the steppers stay with Modbus, OPC UA and the web UI.

- Device instance: `DEVICE_BACNET_INSTANCE` (`generated/device_ids.hh`), derived from the chip UID by the builder like the MAC addresses (FNV-1a modulo 4194303), so it is stable per board and needs no configuration. Object_Name: the host name (`factory-box-xxxxxx`).
- Vendor identifier 0: no ASHRAE vendor ID of our own yet (like the EtherCAT vendor ID).
- Objects: from the register map schema (`schema/register_map/*.cs`, attributes `[BacnetObject]`, `[BacnetAlarm]`, `[BacnetTrend]`) via UniversalRegisterAccess → `generated/register_map_bacnet.hpp`. Writes go through the register bank: the PLC's write filter applies (WRITE_ACCESS_DENIED while a program owns an output).
- Notification Class 1 "Stoerungen" (`src/network.cpp`): priorities 64 (to-offnormal), 32 (to-fault), 128 (to-normal), acknowledgment for to-offnormal and to-fault; the building management system writes its Recipient_List (unconfirmed notifications only).
- Time: Local_Date/Local_Time from SNTP (CET, EU summer time); a BACnet TimeSynchronization does not change it. Trend logs record only while the clock is synchronised.
- ReinitializeDevice warmstart/coldstart resets the controller; no password (writes are open, like Modbus TCP).
- Everything written over BACnet besides outputs (limits, COV increments, recipients, trend log settings) is lost on restart.

## Objects

| Object | Name | Register | Building equivalent |
|---|---|---|---|
| AI 1 | Steuerung Temperatur (°C) | CpuTemperatureC | temperature sensor; alarm above 80 °C (deadband 3, 10 s); Trend Log 3 (60 s, 288 records) |
| AI 2 | Druck Rohwert | PressureRaw | duct pressure sensor (raw ADC); Trend Log 1 (10 s, 360 records) |
| AI 3 | Versorgung Spannung (V) | PwrBusVoltageMv | supply monitoring; alarm below 18 V (deadband 0.5, 5 s); fault: PwrStatus |
| AI 4 | Versorgung Strom (A) | PwrCurrentMa | energy meter; fault: PwrStatus |
| AI 5 | Versorgung Leistung (W) | PwrPowerMw | energy meter; Trend Log 2 (10 s, 360 records); fault: PwrStatus |
| AI 6..8 | Abstand 1..3 (mm) | Tof1..3DistanceMm | level / presence sensor; fault: Tof1..3Status (NO_SENSOR) |
| AI 9 | Helligkeit | ColorClear | brightness sensor (raw counts) |
| AI 10 | Waage | ScaleAWeight | load sensor (raw); fault: ScaleAStatus |
| AO 1, 2 | Foerderband / Kompressor Drehzahl (%) | ConveyorPwm, CompressorPwm | fan or pump speed (drive); priority array |
| BI 1..3 | Lichtschranke 1..3 (frei/unterbrochen) | Lightbarrier1..3 | presence / door contact |
| BI 4, 5 | Eingang 1, 2 | Gpio1, Gpio2 | digital inputs (revision 3) |
| BI 6 | Ethernet Verbindung | EthLinkStatus | fault message: alarm when disconnected (5 s) |
| BO 1..3 | Ventil 1..3 (offen/geschlossen) | Valve1..3 | valve / damper actuator; priority array |
| BO 4, 5 | Vakuumventil, Vakuumpumpe | VacuumValve, VacuumPump | valve, pump (revision 2) |
| MSI 1 | USB-PD Zustand | PwrPdStatus | supply state; alarm for "nicht einstellbar" and "kein USB-PD-Netzteil" |
| MSI 2 | CAN-Bus Zustand | CanBusState | field bus state; alarm at Bus-Off |
| MSO 1 | Lichtszene Streifen | Ws2812Ch1Pattern | lighting scene: Aus, Rot, Gelb, Gruen, Blau/Weiss, Einzel-LEDs (0xFFFF) |
| MSO 2 | Lichtszene Einzel-LED | Ws2812Ch2Pattern | lighting scene of the single LED (palette) |
| NC 1 | Stoerungen | - | the alarms above |
| Network Port 1, 2 | Ethernet, USB | - | IP addresses, link speed, DHCP |

## Adding an object

```csharp
/// <summary>Abstand Sensor 1 (VL53L0X)</summary>
[ModbusRegister(Access.ReadOnly, Unit = "mm"), ModbusMapping(Address = 140)]
[BacnetObject(BacnetObjectType.AnalogInput, 6, Name = "Abstand 1", Units = "Millimeters", CovIncrement = 5,
    FaultRegister = nameof(Tof1Status))]
[BacnetAlarm(1, HighLimit = 1500, Deadband = 20, TimeDelay = 2)]   // optional
[BacnetTrend(4, IntervalS = 30, Records = 120)]                     // optional
public ushort Tof1DistanceMm;
```

Analog: `Scale`/`Offset` convert the raw value (Min/Max of the register bound it), `Units` is an `rtos::bacnet::Units` name. Binary: `ActiveText`/`InactiveText`. Multi-state: `States` (and `StateValues` if the raw values are not 0..N-1). Outputs need a ReadWrite register; `RelinquishDefault` is the value when all priorities are relinquished. The generator checks types, instances, names and references (builder tests: `tests/builder/BacnetGeneratorTests.cs`), the firmware `static_assert`s the table. Then `dotnet run -- GenerateRegisterAccessFiles` (builder) and rebuild.

## Trying it from a PC

Any BACnet tool works over Ethernet or the USB network (the PC is 192.168.173.2 there), e.g. YABE (Add device → port 0xBAC0 on the adapter's address → Who-Is) or the bacnet-stack command line tools:

```
bacwi                                   # Who-Is: the FCU answers with its I-Am
bacrp <instance> 8 <instance> 76        # Object_List of the device
bacrp <instance> 0 3 85                 # Present_Value of AI 3 (supply voltage)
bacwp <instance> 4 1 85 8 -1 9 1        # Ventil 1 open at priority 8
bacwp <instance> 4 1 85 8 -1 0 0        # relinquish priority 8 (Relinquish_Default: closed)
bacepics <instance>                     # every object and property
```
