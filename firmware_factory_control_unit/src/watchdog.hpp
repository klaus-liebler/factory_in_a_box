// The independent watchdog's supervision (hw::Watchdog: revision 3's IWDG1, 5 s; the H563
// revisions have none yet). Pure logic: tests/host/watchdog_test.cpp.
//
// The I/O thread kicks the watchdog every cycle (50 ms) - but only while the network thread shows
// that it runs: it checks in every pass of its loop (at most 1 s apart, NetRuntime::max_sleep_ms).
// So a reset follows within about 5 s when the I/O thread stops (or an interrupt starves every
// thread: the FCU hung in an endless I2C3 event interrupt on 16.12.2026, USB and the log dead), and
// within about 15 s when the network thread stops alone. Before its loop the network thread sets up
// TLS and OPC UA (seconds): it is supervised from its first check-in on.
//
// The watchdog starts with the I/O cycle (main.cpp), after the boot (the supply wait, the settings
// mount); it stays frozen while a debugger halts the core. The reset shows as "independent
// watchdog" in the start banner and on the system page (boot.cpp).
#pragma once

#include <atomic>
#include <cstdint>

namespace fcu::watchdog {

/// How long the network thread may go without a check-in before the kicks stop.
inline constexpr std::uint32_t net_stall_ms = 10'000;

class Supervisor {
public:
    /// The network thread: one pass of its loop.
    void net_alive(std::uint32_t now_ms) noexcept {
        last_net_.store(now_ms, std::memory_order_relaxed);
        net_seen_.store(true, std::memory_order_release);
    }

    /// The I/O thread, every cycle: kick now?
    [[nodiscard]] bool may_kick(std::uint32_t now_ms) const noexcept {
        if (!net_seen_.load(std::memory_order_acquire)) return true;  // still setting up
        return now_ms - last_net_.load(std::memory_order_relaxed) <= net_stall_ms;
    }

private:
    std::atomic<std::uint32_t> last_net_{0};
    std::atomic<bool> net_seen_{false};
};

inline Supervisor supervisor;

}  // namespace fcu::watchdog
