# Communication monitor

The web page "Kommunikation" shows every communication link of the device in one table, for every role. A link is one protocol on one transport.

| Protocol | Transport | Partner known by |
|---|---|---|
| EtherCAT (revisions 1 and 3) | the ESC's own ports | messages of the master |
| CANopen, node 20h | CAN (FDCAN1) | frames on the bus |
| OPC UA, TCP 4840, 2 clients | Ethernet, USB-NCM | connection |
| Modbus TCP, TCP 502, 2 clients | Ethernet, USB-NCM | connection |
| Modbus RTU, unit 1 | USB-CDC | requests |
| MQTT client | the route to the broker: Ethernet or USB-NCM | connection |
| BACnet/IP, UDP 47808 | Ethernet, USB-NCM | datagrams |
| Web UI: HTTPS and WebSocket, 2 browsers | Ethernet, USB-NCM | connection |

## Columns

- **State:** off (not on this revision, MQTT switched off), disconnected (no cable, host or address; MQTT: no broker), ready, active, fault (CAN bus-off). Active means a connected client. Protocols without connections are active for 10 s after a message.
- **Received, sent:** messages of the protocol since the start, not bytes. EtherCAT counts process data and mailbox, CAN every frame on the bus, the web UI requests and WebSocket messages (this page's own polling included). The browser computes the rates and the history.
- **Errors:** malformed or refused messages, failed sends, TLS and certificate failures, lost MQTT connections. EtherCAT adds the ESC's error counters, which stop at 255. The details stay on the pages "System" (EtherCAT) and "MQTT", and in the log.
- **Last received:** EtherCAT to the second, because its status is taken once a second.

Nothing is sent while the page is closed. While it is open, the browser asks once a second.

## Code and tests

| Part | File |
|---|---|
| Counters per interface, clients | rto5s `include/rtos/net/activity.hpp`, `each_client()` of the TCP servers |
| The table, WebSocket requests | `src/comm.cpp`, `collect_links()` in `src/network.cpp` and `src/mqtt.cpp` |
| State of a link | `src/comm_state.hpp`; `tests/host/comm_state_test.cpp` |
| Message format | `schema/best_binary_buffers/comm.cs` |
| Web page | `web/src/workspaces/communication/`, `web/src/core/comm.ts` |
