// DevicePresence (src/device_presence.hpp): probed at the start, dropped after failures in a row,
// never back without a restart.
#include "device_presence.hpp"

#include <gtest/gtest.h>

using fcu::DevicePresence;

TEST(DevicePresence, NotFoundAtStartStaysAbsent) {
    DevicePresence d;
    d.found(false);
    EXPECT_FALSE(d.present());
    EXPECT_FALSE(d.result(true));  // an answer later does not bring it back (no hot plugging)
    EXPECT_FALSE(d.present());
}

TEST(DevicePresence, DropsAfterThreeFailuresInARow) {
    DevicePresence d;
    d.found(true);
    EXPECT_FALSE(d.result(false));
    EXPECT_FALSE(d.result(false));
    EXPECT_TRUE(d.present());
    EXPECT_TRUE(d.result(false));  // the third in a row: drops out, reported once
    EXPECT_FALSE(d.present());
    EXPECT_FALSE(d.result(false));
    EXPECT_FALSE(d.result(true));
    EXPECT_FALSE(d.present());
}

TEST(DevicePresence, AnAnswerResetsTheCount) {
    DevicePresence d;
    d.found(true);
    EXPECT_FALSE(d.result(false));
    EXPECT_FALSE(d.result(false));
    EXPECT_FALSE(d.result(true));
    EXPECT_FALSE(d.result(false));
    EXPECT_FALSE(d.result(false));
    EXPECT_TRUE(d.present());
}

TEST(DevicePresence, OwnLimit) {
    DevicePresence d{1};
    d.found(true);
    EXPECT_TRUE(d.result(false));
    EXPECT_FALSE(d.present());
}
