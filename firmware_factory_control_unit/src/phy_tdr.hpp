// When the LAN8742A's cable test (TDR, register TCSR bit 15) may run: only without a link. The test sends
// its pulses on the pair the link uses; on a running link the PHY drops it, the switch renegotiates, and
// every TCP connection (the web app's WebSocket) breaks. The system info request runs it, and the overview
// asks for system info every 10 s: with the test on a running link the web app lost its connection every
// few seconds (FCU revision 3 at a switch, 11.12.2026).
#pragma once

#include <cstdint>

namespace fcu::net {

/// LAN8742A BSR (register 1) bit 2: link status. It latches low: `bsr_now` is the second of two reads.
inline constexpr std::uint16_t bsr_link_status = 0x0004;

[[nodiscard]] constexpr bool tdr_allowed(std::uint16_t bsr_now) noexcept {
    return (bsr_now & bsr_link_status) == 0;
}

}  // namespace fcu::net
