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

## Trace

The lower half of the page shows the last operations on all links, one line each: time, protocol, transport, partner, operation, target, value, result. A line is a request with its result (Modbus read, OPC UA Write, SDO upload, HTTP request), an MQTT message, or an event (EtherCAT state, NMT command, emergency, lost broker).

- The device always records, into a ring of 128 entries of 64 bytes. So the page also shows what happened just before it was opened. Nothing is stored across a restart.
- The browser collects up to 1000 lines, filters them by protocol, text and errors, and exports the filtered ones as CSV (semicolons, for a German Excel). "Festhalten" freezes the lines, the browser goes on collecting. "verpasst" counts entries that were overwritten before the browser fetched them.
- With several registers or nodes in one request, the value is the first one. Names longer than 32 bytes are cut, MQTT topics at the front.
- **Never recorded:** cyclic traffic (process data, PDOs, SYNC, heartbeats, OPC UA Publish, WebSocket messages), because it would push everything else out. It is only counted.
- **No secrets:** no HTTP query or body, no OPC UA identity token, no BACnet or MQTT password. MQTT payloads and register values are visible to every role that can read registers.

## Code and tests

| Part | File |
|---|---|
| Counters per interface, clients | rto5s `include/rtos/net/activity.hpp`, `each_client()` of the TCP servers |
| The table, WebSocket requests | `src/comm.cpp`, `collect_links()` in `src/network.cpp` and `src/mqtt.cpp` |
| State of a link | `src/comm_state.hpp`; `tests/host/comm_state_test.cpp` |
| Trace: what is recorded per protocol | rto5s `include/rtos/trace.hpp`, `set_trace()` of the servers and slaves |
| Trace: ring and entry | `src/comm_trace.hpp`; `tests/host/comm_trace_test.cpp` |
| Trace: lines, filter, CSV | `web/src/core/comm-trace.ts`; `comm-trace.test.ts` |
| Message format | `schema/best_binary_buffers/comm.cs` |
| Web page | `web/src/workspaces/communication/`, `web/src/core/comm.ts` |
