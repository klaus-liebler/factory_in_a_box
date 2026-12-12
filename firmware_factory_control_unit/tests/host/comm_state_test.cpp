// The link states of the page "Kommunikation" (src/comm_state.hpp).
#include <gtest/gtest.h>

#include "comm_state.hpp"

namespace {

using namespace fcu::comm;

TEST(CommState, IdleTimeRunsAcrossTheWrapOfTheKernelTime) {
    EXPECT_EQ(idle_ms(false, 0, 5000), never);
    EXPECT_EQ(idle_ms(true, 1000, 5000), 4000u);
    EXPECT_EQ(idle_ms(true, 0xFFFF'FF00, 0x100), 0x200u);
}

TEST(CommState, AClientMakesAConnectionActive) {
    EXPECT_EQ(connection_state(false, 0), LinkState::Down);
    EXPECT_EQ(connection_state(false, 1), LinkState::Down);  // the cable was pulled, TCP has not noticed yet
    EXPECT_EQ(connection_state(true, 0), LinkState::Ready);
    EXPECT_EQ(connection_state(true, 1), LinkState::Active);
}

TEST(CommState, WithoutConnectionsTheLastMessageDecides) {
    EXPECT_EQ(message_state(true, never), LinkState::Ready);
    EXPECT_EQ(message_state(true, active_ms - 1), LinkState::Active);
    EXPECT_EQ(message_state(true, active_ms), LinkState::Ready);
    EXPECT_EQ(message_state(false, 0), LinkState::Down);
}

}  // namespace
