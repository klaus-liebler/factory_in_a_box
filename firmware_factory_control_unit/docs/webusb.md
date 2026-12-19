# WebUSB: the register map for a page in the browser

MatPerfekt (and any other page in Chrome or Edge) reads the sensors and writes the actuators of the FCU over the board's USB-C port, without a driver, a network or a login. Code: `src/usb_registers.hpp` (protocol, no hardware, host test `tests/host/usb_registers_test.cpp`), `src/network.cpp` (descriptors, service in the network thread), rto5s `rtos::usb::WebUsb`.

## USB

| Function | Interfaces | Endpoints |
|---|---|---|
| CDC-NCM (network) | 0, 1 | 0x81, 0x02/0x82 |
| CDC-ACM (Modbus RTU) | 2, 3 | 0x83, 0x04/0x84 |
| WebUSB (vendor class, WinUSB) | 4 | 0x05/0x85, bulk, 64 bytes |

Endpoints 6 and 7 are still free in both directions. The device is a USB 2.1 device with a BOS (WebUSB, Microsoft OS 2.0 descriptors for interface 4 only), `bcdDevice` 2.00: Windows remembers per VID/PID/release whether a device has these descriptors. VID/PID stay 1209:0001, the test PID of pid.codes, which MatPerfekt's STM32G431 firmware uses too; a host tells them apart by INFO.

## Frames

As in MatPerfekt's protocol: `0xA5`, u8 type, u16 length, payload; little endian. A frame is one transfer, cut into packets of 64 bytes; one of whole packets is followed by an empty packet. The host may send the next frame at once.

| Type | Name | Payload |
|---|---|---|
| `0x01` | HELLO | - ; answer INFO |
| `0x04` | STOP | - ; ends the setup, written outputs get their safe value; no answer |
| `0x13` | REG_CONFIG | u16 period in ms (from 10), u16 time limit in ms (from 100), u8 ranges (up to 32), each: u8 table (0 input, 1 holding), u16 first address, u8 registers; u8 outputs (up to 32), each: u16 address, u8 registers (1 or 2), u8 flags (bit 0: has a safe value, bit 1: command), u16 safe value per register. Answer REG_VALUES or ERROR |
| `0x14` | REG_WRITE | u16 per register of the outputs, in the order of the setup; no answer unless refused |
| `0x81` | INFO | u8 protocol version (3), u32 1000 (ticks per second), u8 0, u8 0, str name, str firmware ("0.2.0"), str board ("fcu") |
| `0x8D` | REG_VALUES | u32 time in ms, u8 registers (up to 200), u16 each, in the order of the ranges; every period |
| `0xEE` | ERROR | u8 code (1 unknown type, 2 length, 4 argument, 5 refused), str message |

Registers: [generated/modbus-registers.md](generated/modbus-registers.md). 32-bit values are two registers, the high word first.

## Rules for writing

- A register is written when its value in REG_WRITE **changes**; the first REG_WRITE writes all. Other masters keep what they write in between.
- Without a REG_WRITE for the time limit, on STOP, a new REG_CONFIG or when the cable is pulled, every output written so far goes to its safe value (the host gives it in the setup: 0 for a valve, 047E hex for a drive's control word). After a time limit the next REG_WRITE writes everything again.
- A **command** (homing, a robot's mission) is written only when its value changes to one other than 0, never by the time limit.
- Writes go through the register bank like Modbus: while a PLC program is the control source they are refused (ERROR 5, once), and the write hook runs (WS2812 pixels).

A homing sets the target of its axis to 0 (firmware.md): a host that keeps sending the same target has to change it to move the axis again.

No login: whoever plugs in the cable is at the machine, and Modbus RTU on the same port writes registers without one already ([security.md](security.md)).
