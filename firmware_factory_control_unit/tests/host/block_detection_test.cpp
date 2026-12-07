// Block detection (src/features/block_detection/model.hpp): which detections count, the random slots,
// the random generator's period.
#include "block_detection/model.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace bd = fcu::block_detection;

TEST(BlockDetection, OnlySlotsOneToThreeCount) {
    bd::Result r;
    EXPECT_FALSE(r.take(0));  // no block
    EXPECT_FALSE(r.take(4));
    EXPECT_EQ(r.slot, 0);
    EXPECT_EQ(r.count, 0);
    EXPECT_TRUE(r.take(2));
    EXPECT_TRUE(r.take(2));  // the same slot again is a new detection
    EXPECT_EQ(r.slot, 2);
    EXPECT_EQ(r.count, 2);
}

TEST(BlockDetection, CountWraps) {
    bd::Result r{.slot = 1, .count = 65535};
    EXPECT_TRUE(r.take(3));
    EXPECT_EQ(r.count, 0);
}

TEST(BlockDetection, RandomSlotsAreOneToThreeAndAllOccur) {
    std::array<unsigned, 4> seen{};
    std::uint32_t x = 2463534242u;  // xorshift32 as the random source
    for (int i = 0; i < 3000; ++i) {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        const unsigned s = bd::random_slot(x);
        ASSERT_GE(s, 1u);
        ASSERT_LE(s, 3u);
        ++seen[s];
    }
    for (unsigned s = 1; s <= 3; ++s) {
        EXPECT_GT(seen[s], 800u) << "slot " << s;
    }
    EXPECT_EQ(bd::random_slot(0xFFFF'FFFFu), 1u);  // 2^32 - 1 = 0 mod 3
}

TEST(BlockDetection, RandomClockFiresAtOnceThenEveryPeriod) {
    bd::RandomClock c;
    const std::uint32_t t0 = 0xFFFF'F000u;  // across the 32-bit wrap of the ms clock
    EXPECT_TRUE(c.due(t0));
    EXPECT_FALSE(c.due(t0 + 50));
    EXPECT_FALSE(c.due(t0 + bd::random_period_ms - 1));
    EXPECT_TRUE(c.due(t0 + bd::random_period_ms));
    EXPECT_FALSE(c.due(t0 + bd::random_period_ms + 50));
}
