// The watchdog's supervision (src/watchdog.hpp): the I/O thread kicks only while the network
// thread checks in.
#include <gtest/gtest.h>

#include "watchdog.hpp"

namespace {

using fcu::watchdog::net_stall_ms;
using fcu::watchdog::Supervisor;

TEST(Watchdog, KicksWhileTheNetworkThreadSetsUp) {
    const Supervisor s;
    EXPECT_TRUE(s.may_kick(0));
    EXPECT_TRUE(s.may_kick(60'000)) << "TLS and OPC UA setup take seconds: not supervised yet";
}

TEST(Watchdog, KicksWhileTheNetworkThreadChecksIn) {
    Supervisor s;
    for (std::uint32_t t = 1'000; t < 30'000; t += 1'000) {  // NetRuntime sleeps at most 1 s
        s.net_alive(t);
        EXPECT_TRUE(s.may_kick(t + 500));
    }
}

TEST(Watchdog, StopsKickingWhenTheNetworkThreadStalls) {
    Supervisor s;
    s.net_alive(5'000);
    EXPECT_TRUE(s.may_kick(5'000 + net_stall_ms));
    EXPECT_FALSE(s.may_kick(5'000 + net_stall_ms + 1));
    s.net_alive(20'000);  // back again (before the reset): kicks again
    EXPECT_TRUE(s.may_kick(20'100));
}

TEST(Watchdog, MillisecondCounterWraps) {
    Supervisor s;
    s.net_alive(0xFFFF'FF00u);
    EXPECT_TRUE(s.may_kick(0x0000'0100u));
    EXPECT_FALSE(s.may_kick(0xFFFF'FF00u + net_stall_ms + 1));
}

}  // namespace
