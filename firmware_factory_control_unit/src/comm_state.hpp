// The state of a communication link on the web page "Kommunikation" (comm.hpp), without hardware: what
// the counters and the clients of a link say about it.
#pragma once

#include <cstddef>
#include <cstdint>

#include "ws_protocol.hh"

namespace fcu::comm {

using WsProtocol::comm::LinkState;

/// Link::idleMs and Client::idleMs: no message yet.
inline constexpr std::uint32_t never = 0xFFFF'FFFF;
/// A link without connections (BACnet, Modbus RTU, CAN, EtherCAT) counts as active this long after a message.
inline constexpr std::uint32_t active_ms = 10'000;

/// Milliseconds since the last message (tick arithmetic: right across the wrap of the kernel time).
[[nodiscard]] constexpr std::uint32_t idle_ms(bool any, std::uint32_t last_ms, std::uint32_t now) noexcept {
    return any ? now - last_ms : never;
}

/// A protocol with connections: a client makes it active, however silent it is.
[[nodiscard]] constexpr LinkState connection_state(bool up, std::size_t clients) noexcept {
    return !up ? LinkState::Down : clients != 0 ? LinkState::Active : LinkState::Ready;
}

/// A protocol without connections: only its messages show a partner.
[[nodiscard]] constexpr LinkState message_state(bool up, std::uint32_t idle) noexcept {
    return !up ? LinkState::Down : idle < active_ms ? LinkState::Active : LinkState::Ready;
}

/// A link that is off and has seen nothing yet.
[[nodiscard]] constexpr WsProtocol::comm::Link quiet_link(WsProtocol::comm::Protocol protocol, WsProtocol::comm::Transport transport) noexcept {
    WsProtocol::comm::Link l{};
    l.protocol = protocol;
    l.transport = transport;
    l.state = LinkState::Off;
    l.idleMs = never;
    return l;
}

}  // namespace fcu::comm
