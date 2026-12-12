// Monitoring of every communication link (web page "Kommunikation", docs/communication-monitor.md): EtherCAT,
// CANopen, and the network thread's protocols per transport (net::collect_links()). The counters are kept
// where the messages pass, mostly in rto5s; here they are put into one table, when a browser asks.
#pragma once

#include <cstddef>
#include <cstdint>
#include <inplace_vector>
#include <span>

#include "ws_protocol.hh"

namespace fcu::comm {

/// The answer while it is put together; the capacities are those of the schema (comm.cs).
struct Table {
    std::inplace_vector<WsProtocol::comm::Link, 12> links;
    std::inplace_vector<WsProtocol::comm::Client, 7> clients;
};

/// WebSocket requests of the namespace comm (schema/best_binary_buffers/comm.cs). Network thread.
void on_message(WsProtocol::Responder& reply, std::span<const std::uint8_t> frame) noexcept;

}  // namespace fcu::comm
