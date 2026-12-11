// tdr_allowed (src/phy_tdr.hpp): the LAN8742A's cable test only without a link.
#include "phy_tdr.hpp"

#include <gtest/gtest.h>

using fcu::net::tdr_allowed;

TEST(PhyTdr, AllowedWithoutLink) {
    EXPECT_TRUE(tdr_allowed(0x7809));  // BSR: capabilities, auto-negotiation able, no link
    EXPECT_TRUE(tdr_allowed(0x0000));
}

// The combination: the overview asks for system info every 10 s, system info ran the TDR test, the test
// drops a running link - the web app lost its WebSocket every few seconds. With a link: no test.
TEST(PhyTdr, NeverOnARunningLink) {
    EXPECT_FALSE(tdr_allowed(0x782D));  // BSR of a 100 Mbit/s link: link up, auto-negotiation complete
    EXPECT_FALSE(tdr_allowed(0x0004));
}
