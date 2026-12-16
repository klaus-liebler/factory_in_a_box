// The steppers' configuration per axis (src/features/steppers/axis_config.hpp): firmware defaults,
// the record in the settings store, saving and resetting each axis on its own.
#include <gtest/gtest.h>

#include "nor_flash.hpp"
#include "rtos/storage/nvs.hpp"
#include "steppers/axis_config.hpp"

namespace {

using namespace fcu::steppers;
using Flash = test::Nor<8192, 2, 16>;
using Nvs = rtos::storage::Nvs<Flash>;

AxisConfig tuned() {
    AxisConfig c = default_configs[1];
    c.settings.irun = 6;
    c.homing = {.speed = -300, .sgThrs = 55, .timeoutMs = 25'000};
    c.profile.cruiseHz = 2000;
    return c;
}

TEST(StepperConfig, NothingStoredGivesTheDefaultsOfTheAxis) {
    Flash flash;
    Nvs nvs{flash};
    nvs.mount();
    for (std::size_t i = 0; i < axis_count; ++i) {
        const Loaded l = load(i, nvs.get(config_keys[i]));
        EXPECT_FALSE(l.stored);
        EXPECT_TRUE(same(l.config, default_configs[i]));
    }
}

TEST(StepperConfig, DefaultsPerAxis) {
    for (const AxisConfig& c : default_configs) {
        EXPECT_EQ(settings_problem(c.settings), nullptr);
        EXPECT_EQ(homing_problem(c.homing), nullptr);
        EXPECT_TRUE(profile_plausible(c.profile));
    }
    // stepper 1 (NEMA17, belt): as it always homed
    EXPECT_EQ(default_configs[0].settings.irun, 12);
    EXPECT_EQ(default_configs[0].homing.speed, -200);
    EXPECT_EQ(default_configs[0].homing.sgThrs, 100);
    EXPECT_EQ(default_configs[0].homing.timeoutMs, 20'000);
    // 450 mm on a GT2 belt: 200 full steps/s = 1 rev/s = 32 mm/s even with a 16-tooth pulley
    const double belt_s = 450.0 / 32.0 + 0.8 + 0.3;
    EXPECT_LT(belt_s * 1000 * 1.3, default_configs[0].homing.timeoutMs);
    // stepper 2 (NEMA11 0.6 A, 100 mm at 12 mm/rev: two-start screw, 6 mm pitch): (7+1)/32 x 1.92 A = 0.48 A
    EXPECT_EQ(default_configs[1].settings.irun, 7);
    EXPECT_EQ(default_configs[1].settings.ihold, 3);
    EXPECT_EQ(default_configs[1].homing.speed, -250);
    EXPECT_EQ(default_configs[1].homing.sgThrs, 40);
    EXPECT_EQ(default_configs[1].homing.timeoutMs, 20'000);
    // the stroke at the homing speed (200 full steps per revolution) fits into the timeout with margin
    const double seconds = 100.0 / (250.0 / 200.0 * 12.0) + 0.8 + 0.3;
    EXPECT_LT(seconds * 1000 * 1.3, default_configs[1].homing.timeoutMs);
}

TEST(StepperConfig, RecordRoundTrip) {
    const AxisConfig c = tuned();
    const auto back = decode(encode(c));
    ASSERT_TRUE(back.has_value());
    EXPECT_TRUE(same(*back, c));
    EXPECT_EQ(back->homing.speed, -300);
    EXPECT_EQ(back->homing.sgThrs, 55);
    EXPECT_EQ(back->settings.irun, 6);
}

TEST(StepperConfig, InvalidRecordGivesTheDefaults) {
    const auto refused = [](auto change) {
        Record r = encode(tuned());
        change(r);
        const Loaded l = load(1, r);
        return !l.stored && same(l.config, default_configs[1]);
    };
    EXPECT_TRUE(refused([](Record& r) { r = {}; }));            // nothing stored
    EXPECT_TRUE(refused([](Record& r) { r[0] = record_format + 1; }));  // another format
    EXPECT_TRUE(refused([](Record& r) { r[1] = 40; }));          // IRUN 40 > 31
    EXPECT_TRUE(refused([](Record& r) {                          // homing speed 0
        AxisConfig c = tuned();
        c.homing.speed = 0;
        r = encode(c);
    }));
    EXPECT_TRUE(refused([](Record& r) {                          // timeout below 500 ms
        AxisConfig c = tuned();
        c.homing.timeoutMs = 100;
        r = encode(c);
    }));
    EXPECT_TRUE(refused([](Record& r) {                          // micro steps not a power of 2
        AxisConfig c = tuned();
        c.settings.microsteps = 12;
        r = encode(c);
    }));
    EXPECT_FALSE(refused([](Record&) {}));
}

TEST(StepperConfig, SaveAndResetPerAxis) {
    Flash flash;
    {
        Nvs nvs{flash};
        nvs.mount();
        ASSERT_EQ(nvs.set(config_keys[1], encode(tuned())), rtos::storage::NvsStatus::Ok);
    }
    {  // after a restart: axis 2 runs on its saved values, axis 1 still on its defaults
        Nvs nvs{flash};
        nvs.mount();
        const Loaded l1 = load(0, nvs.get(config_keys[0]));
        const Loaded l2 = load(1, nvs.get(config_keys[1]));
        EXPECT_FALSE(l1.stored);
        EXPECT_TRUE(same(l1.config, default_configs[0]));
        EXPECT_TRUE(l2.stored);
        EXPECT_TRUE(same(l2.config, tuned()));
        // saving axis 1 leaves axis 2 alone
        AxisConfig c1 = default_configs[0];
        c1.homing.sgThrs = 90;
        ASSERT_EQ(nvs.set(config_keys[0], encode(c1)), rtos::storage::NvsStatus::Ok);
        EXPECT_TRUE(same(load(1, nvs.get(config_keys[1])).config, tuned()));
        EXPECT_EQ(load(0, nvs.get(config_keys[0])).config.homing.sgThrs, 90);
        // reset axis 2: the key is gone, its defaults apply; axis 1 keeps its values
        ASSERT_EQ(nvs.erase(config_keys[1]), rtos::storage::NvsStatus::Ok);
    }
    Nvs nvs{flash};
    nvs.mount();
    const Loaded l2 = load(1, nvs.get(config_keys[1]));
    EXPECT_FALSE(l2.stored);
    EXPECT_TRUE(same(l2.config, default_configs[1]));
    EXPECT_TRUE(load(0, nvs.get(config_keys[0])).stored);
}

}  // namespace
