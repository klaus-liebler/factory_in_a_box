// The PLC project requests of the web UI (docs/plc-iec61131.md 4.5): Put/Get/List/DeleteProject on the
// SD card (the files: plc_project_store.hpp). The network thread queues the requests, the I/O thread -
// which owns the card - answers them in its cycle (through the outbox).
#pragma once

#include <cstdint>

#include <span>

#include "network.hpp"
#include "ws_protocol.hh"

namespace fcu::plc::project {

/// Network thread: queue a project request (`frame`: the whole message); the I/O thread answers.
/// false: not one of them.
bool post(net::Server::SessionId id, WsProtocol::Responder& reply, std::span<const std::uint8_t> frame) noexcept;

/// I/O thread, every cycle: answer the queued requests.
void cycle() noexcept;

}  // namespace fcu::plc::project
