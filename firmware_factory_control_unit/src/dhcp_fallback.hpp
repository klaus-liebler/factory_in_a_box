// Static address for an interface without a DHCP server (e.g. the FCU plugged directly into a PC).
//
// The DHCP client keeps running: it goes on sending DISCOVER, and a lease replaces the fallback address at
// once. The fallback is claimed (RFC 5227: probed with ARP first), so a second FCU on the same network does
// not take an address in use; after a conflict it is tried again `wait_ms` later. While a server is
// answering (Requesting, Checking) the fallback stays out of the way.
//
// A lease from another network survives replugging the cable (RFC 2131 3.7: kept until it expires when no
// server answers), so the fallback comes only after a restart then.
#pragma once

#include <cstdint>

#include "rtos/net/dhcp.hpp"
#include "rtos/time.hpp"

namespace fcu::net {

template <class Stack>
class DhcpFallback {
public:
    using Dhcp = rtos::net::DhcpClient<Stack>;
    /// DISCOVER goes out 0, 4 and 12 s after link up: three attempts before the fallback.
    static constexpr std::uint32_t wait_ms = 15'000;

    DhcpFallback(Stack& stack, const Dhcp& dhcp, const rtos::net::Ipv4Config& config) noexcept
        : stack_(stack), dhcp_(dhcp), config_(config) {}

    void service() noexcept {
        if (!wanted()) {
            waiting_ = false;
        } else if (!waiting_) {
            waiting_ = true;
            at_ = stack_.now_ms() + wait_ms;
        } else if (rtos::reached(stack_.now_ms(), at_)) {
            waiting_ = false;
            stack_.claim_address(dhcp_.interface(), config_);
        }
    }

    /// 0: nothing to wait for.
    [[nodiscard]] std::uint32_t next_deadline() const noexcept { return waiting_ ? at_ : 0; }

private:
    /// Link, no address (nor one being probed), and no DHCP server answering.
    [[nodiscard]] bool wanted() const noexcept {
        const rtos::net::InterfaceId i = dhcp_.interface();
        return stack_.link_up(i) && dhcp_.state() == Dhcp::State::Selecting && !stack_.configured(i) &&
               !stack_.claiming(i);
    }

    Stack& stack_;
    const Dhcp& dhcp_;
    rtos::net::Ipv4Config config_;
    std::uint32_t at_ = 0;
    bool waiting_ = false;
};

}  // namespace fcu::net
