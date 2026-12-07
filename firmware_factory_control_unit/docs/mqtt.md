# MQTT

The control unit connects to an MQTT broker and makes its registers - the same ones Modbus and OPC UA serve - available as topics. Client and topics come from rto5s ([mqtt.md](../rto5s/docs/mqtt.md)); the FCU's part is `src/mqtt.cpp`.

## Setting it up

Web page **MQTT** (role Programmierer): enter the broker, tick **Mit dem Broker verbinden**, tick the values to publish when they change, then **Übernehmen** in the ribbon. The device keeps the settings in its flash.

## Topics

The base topic is the host name unless changed; the names are those of the OPC UA address space (`CanTxCount`, `Valve1`).

| Topic | Direction | Payload |
|---|---|---|
| `<base>/value/<Name>` | from the device | `{"value":1,"time":1700000000123}`: ticked values when they change, others after a `get` |
| `<base>/set/<Name>` | to the device | `1`, `true` or `{"value":1}` |
| `<base>/set` | to the device | `{"Valve1":1,"ConveyorPwm":500}` |
| `<base>/get/<Name>` | to the device | anything: the current value is published once |
| `<base>/get` | to the device | empty: all values; `["Valve1","CanTxCount"]`: these |
| `<base>/error` | from the device | why a command had no effect |
| `<base>/status` | from the device, retained | `online`, `offline` |

```
mosquitto_sub -h <broker> -t '<base>/#' -v
mosquitto_pub -h <broker> -t '<base>/set/Valve1' -m 1
```

- **Writing** follows the rules of Modbus and OPC UA: while the PLC is the control source, the outputs it owns are refused.
- **Values** are checked every 100 ms (adjustable): a shorter change is not published.
- **Variables** are the registers of one or two words (all but the chip ID). PLC variables that are not in the register map are not available.

## Security

- The connection is not encrypted: the password and all values are readable in the network. Whoever may publish on the broker can write the registers.
- The password lies unencrypted in the device's flash. The web page never gets it back, and it is not sent to another broker: changing broker, port or user needs the password again.

## Code and tests

| Part | File |
|---|---|
| Service, settings in the flash (store: `src/settings_store.hpp`), WebSocket requests | `src/mqtt.cpp` |
| Rules of the settings; variables from the register map | `src/mqtt_settings.hpp`, `src/mqtt_variables.hpp`; `tests/host/mqtt_settings_test.cpp` |
| Web page | `web/src/workspaces/mqtt/`, `web/src/core/mqtt.ts` |
| End to end in Renode, with a broker | `tools/test-mqtt-renode.py` |

The settings are one NVS record (`mqtt.settings`) in two sectors below the web accounts: 0x081B8000 (STM32H563), 0x08140000 (STM32H743). The selection is one bit per address, 0..599 in both tables (`fcu::register_space::address_space`, `src/register_space.hpp`). The record is the settings struct as it is: one stored by a firmware with another layout (before the address space grew: 32/64 selection bytes) counts as not there, the defaults apply and the settings must be entered again.
