// The steppers' configuration per axis (src/features/steppers/axis_config.hpp): firmware defaults,
// the record in the settings store, saving and resetting each axis on its own.
#include <gtest/gtest.h>

#include "nor_flash.hpp"
#include "rtos/storage/nvs.hpp"
#include "steppers/axis_config.hpp"
#include "steppers/sg_record.hpp"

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
    // stepper 1 (NEMA17, belt): towards the end stop it always homed against (VACTUAL -200, as before)
    EXPECT_EQ(default_configs[0].settings.irun, 12);
    EXPECT_EQ(default_configs[0].homing.speed, 200);
    EXPECT_EQ(homing_params(default_configs[0].homing).speed, -200);
    EXPECT_EQ(default_configs[0].homing.sgThrs, 120);
    EXPECT_EQ(default_configs[0].homing.timeoutMs, 20'000);
    // 450 mm on a GT2 belt: 200 full steps/s = 1 rev/s = 32 mm/s even with a 16-tooth pulley
    const double belt_s = 450.0 / 32.0 + 0.8 + 0.3;
    EXPECT_LT(belt_s * 1000 * 1.3, default_configs[0].homing.timeoutMs);
    // stepper 2 (NEMA11 0.6 A, 100 mm at 12 mm/rev: two-start screw, 6 mm pitch): (7+1)/32 x 1.92 A = 0.48 A
    EXPECT_EQ(default_configs[1].settings.irun, 7);
    EXPECT_EQ(default_configs[1].settings.ihold, 3);
    EXPECT_EQ(default_configs[1].homing.speed, -400);  // backwards: away from the motor
    EXPECT_EQ(default_configs[1].homing.sgThrs, 65);
    EXPECT_EQ(default_configs[1].homing.timeoutMs, 20'000);
    // the stroke at the homing speed (200 full steps per revolution) fits into the timeout with margin
    const double seconds = 100.0 / (400.0 / 200.0 * 12.0) + 0.8 + 0.3;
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

// The homing speed's sign means the direction of manual moves (negative: the way negative steps go).
// On the board VACTUAL's sign is the opposite of the STEP/DIR direction (with DIR low, as the homing
// sets it): the driver gets the negated speed - towards the end stop, and the back-off the other way.
TEST(StepperConfig, HomingSpeedSignIsTheDirectionOfManualMoves) {
    EXPECT_FALSE(homing_dir_level);
    EXPECT_EQ(homing_vactual_speed(-250), 250);
    EXPECT_EQ(homing_vactual_speed(200), -200);
    const auto p = homing_params({.speed = -250, .sgThrs = 40, .timeoutMs = 20'000});
    EXPECT_EQ(p.speed, 250);
    EXPECT_EQ(p.stall_threshold, 40);
    EXPECT_EQ(p.timeout_ms, 20'000u);
}

// The homing at the start runs with what the web page saved for the axis: setup() loads the record,
// applies its TMC settings, and tick_homing() hands homing_params(homing) to the driver - the homing's
// own SGTHRS, speed and timeout, not the TMC settings' SGTHRS; the same path as a homing from the page.
TEST(StepperConfig, BootHomingUsesTheStoredValues) {
    Flash flash;
    AxisConfig saved = default_configs[1];
    saved.settings.irun = 5;
    saved.settings.ihold = 2;
    saved.settings.microsteps = 32;
    saved.settings.spreadCycle = true;
    saved.settings.sgThrs = 11;  // operating SGTHRS: not the homing's
    saved.homing = {.speed = 180, .sgThrs = 33, .timeoutMs = 15'000};
    {
        Nvs nvs{flash};
        nvs.mount();
        ASSERT_EQ(nvs.set(config_keys[1], encode(saved)), rtos::storage::NvsStatus::Ok);
    }
    Nvs nvs{flash};  // the restart
    nvs.mount();
    const Loaded l = load(1, nvs.get(config_keys[1]));
    ASSERT_TRUE(l.stored);
    EXPECT_TRUE(same(l.config, saved));
    EXPECT_EQ(l.config.settings.irun, 5);
    EXPECT_EQ(l.config.settings.microsteps, 32);
    const auto p = homing_params(l.config.homing);
    EXPECT_EQ(p.speed, -180);
    EXPECT_EQ(p.stall_threshold, 33);
    EXPECT_EQ(p.timeout_ms, 15'000u);
}

// A record from before the sign fix (format 1: the speed was the raw VACTUAL sign) is not taken: the
// axis runs on its firmware defaults instead of homing the other way.
TEST(StepperConfig, RecordOfTheOldSignMeaningIsIgnored) {
    Record r = encode(tuned());
    r[0] = 1;
    const Loaded l = load(1, r);
    EXPECT_FALSE(l.stored);
    EXPECT_TRUE(same(l.config, default_configs[1]));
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

// The log names the flags of a driver error behind DIAG (TMC2209 DRV_STATUS, GSTAT).
TEST(StepperConfig, DiagFlagsNameTheDriverError) {
    EXPECT_STREQ(diag_flags(1u << 2, 0).text.data(), "s2ga");
    EXPECT_STREQ(diag_flags((1u << 1) | (1u << 7), 1u << 2).text.data(), "ot olb uv_cp");
    EXPECT_STREQ(diag_flags(0xC0000000u, 1u).text.data(), "reset") << "bits above 7: stst, stealth - no error";
    EXPECT_STREQ(diag_flags(0, 0).text.data(), "none");
    EXPECT_STREQ(diag_flags(0xFF, 0x7).text.data(), "otpw ot s2ga s2gb s2vsa s2vsb ola olb reset drv_err uv_cp");
}

// The software limits: 0 at the end stop the homing ran against, the stroke on the side it came from.
TEST(StepperConfig, SoftRangeLiesOnTheSideAwayFromTheEndStop) {
    EXPECT_FALSE(soft_range(false, -250, 1660, 16)) << "not referenced: no limit";
    EXPECT_FALSE(soft_range(true, -250, 0, 16)) << "stroke 0: no limit";
    const auto back = soft_range(true, -250, 1660, 16);  // stepper 2: homes backwards
    ASSERT_TRUE(back);
    EXPECT_EQ(back->min, 0);
    EXPECT_EQ(back->max, 1660 * 16);
    const auto fwd = soft_range(true, 200, 2250, 16);  // stepper 1: homes forwards
    ASSERT_TRUE(fwd);
    EXPECT_EQ(fwd->min, -2250 * 16);
    EXPECT_EQ(fwd->max, 0);
    EXPECT_EQ(clamp_to(back, -400), 0);
    EXPECT_EQ(clamp_to(back, 30'000), 1660 * 16);
    EXPECT_EQ(clamp_to(back, 800), 800);
    EXPECT_EQ(clamp_to(std::nullopt, -400), -400);
}

TEST(StepperConfig, LimitsRecordRoundTrip) {
    const wsp::Limits l{.strokeFs = 1234, .stallStop = true, .moveSgThrs = 77, .moveMinFs = 321};
    const auto d = decode_limits(encode_limits(l));
    ASSERT_TRUE(d);
    EXPECT_EQ(d->strokeFs, 1234);
    EXPECT_TRUE(d->stallStop);
    EXPECT_EQ(d->moveSgThrs, 77);
    EXPECT_EQ(d->moveMinFs, 321);
    EXPECT_FALSE(decode_limits(LimitsRecord{})) << "nothing stored: the defaults";
    LimitsRecord old = encode_limits(l);
    old[0] = 1;  // saved before the stall stop had its own values, with the stall stop on
    EXPECT_FALSE(decode_limits(old)) << "ignored: the defaults, stall stop off";
    EXPECT_FALSE(decode_limits(encode_limits({.strokeFs = 1234, .stallStop = true, .moveSgThrs = 77, .moveMinFs = 0})));
    EXPECT_EQ(default_limits[1].strokeFs, 1660);
    for (const auto& d0 : default_limits) {
        EXPECT_FALSE(d0.stallStop) << "off by default";
        EXPECT_EQ(limits_problem(d0), nullptr);
    }
}

// The stall stop used one threshold for every speed and also counted in the ramps: stepper 2 was stopped
// in the middle of its stroke with nothing in the way (2026-12-21).
TEST(StepperConfig, StallStopHasItsOwnThresholdAndMinimumSpeed) {
    wsp::TmcSettings s = default_configs[1].settings;
    wsp::Limits l{.strokeFs = 1660, .stallStop = true, .moveSgThrs = 30, .moveMinFs = 250};
    const auto& h = default_configs[1].homing;
    EXPECT_EQ(move_sgthrs(s, l), 30) << "the moves' own";
    EXPECT_EQ(homing_params(h, l.strokeFs).stall_threshold, 65) << "the homing keeps its own";
    EXPECT_EQ(move_tcoolthrs(s, l), 199u);  // TSTEP 187 at 250 full steps/s, 1/16 more
    s.tcoolThrs = 300;
    EXPECT_EQ(move_tcoolthrs(s, l), 199u);
    s.coolStep = true;
    EXPECT_EQ(move_tcoolthrs(s, l), 300u) << "CoolStep keeps its lower speed limit";
    l.stallStop = false;
    EXPECT_EQ(move_tcoolthrs(s, l), 300u);
    EXPECT_EQ(move_sgthrs(s, l), s.sgThrs);
}

TEST(StepperConfig, StallStopWatchesOnlyTheCruise) {
    wsp::Limits l{.strokeFs = 1660, .stallStop = true, .moveSgThrs = 30, .moveMinFs = 250};
    // 250 full steps/s = 4000 micro steps/s, ramp 1000, 10000 steps; settled 200 ms = 800 steps later
    const auto at = [](std::uint32_t done) { return MoveProgress{.done = done, .total = 10'000, .ramp = 1000, .cruise_hz = 4000}; };
    EXPECT_FALSE(stall_stop_watches(l, at(0), 16));
    EXPECT_FALSE(stall_stop_watches(l, at(999), 16)) << "accelerates";
    EXPECT_FALSE(stall_stop_watches(l, at(1799), 16)) << "just at the cruise rate";
    EXPECT_TRUE(stall_stop_watches(l, at(1800), 16));
    EXPECT_TRUE(stall_stop_watches(l, at(8999), 16));
    EXPECT_FALSE(stall_stop_watches(l, at(9000), 16)) << "brakes";
    for (std::uint32_t d = 0; d <= 1500; d += 50) {  // too short for the full ramp
        EXPECT_FALSE(stall_stop_watches(l, {.done = d, .total = 1500, .ramp = 1000, .cruise_hz = 4000}, 16));
    }
    l.moveMinFs = 251;
    EXPECT_FALSE(stall_stop_watches(l, at(5000), 16)) << "slower than the minimum speed";
    l.moveMinFs = 250;
    l.stallStop = false;
    EXPECT_FALSE(stall_stop_watches(l, at(5000), 16)) << "off";
}

// The recording keeps every read until it is full, then merges pairs (the lower SG_RESULT stays) and
// covers twice as many reads per point: a stall (a minimum) never drops out.
TEST(StepperConfig, SgRecordKeepsTheMinimumWhenItMerges) {
    SgRecord<8> r;
    for (std::uint32_t i = 0; i < 8; ++i) r.add(i * 10, static_cast<std::uint16_t>(300 + i));
    EXPECT_EQ(r.size(), 8u);
    EXPECT_EQ(r.stride(), 1u);
    r.add(80, 50);  // the stall
    EXPECT_EQ(r.stride(), 2u);
    EXPECT_EQ(r.size(), 5u) << "merged to 4, then the new read";
    r.finish();
    ASSERT_EQ(r.size(), 5u);
    EXPECT_EQ(r.sg()[0], 300u);
    EXPECT_EQ(r.t_ms()[0], 0u);
    EXPECT_EQ(r.sg()[3], 306u);
    EXPECT_EQ(r.sg()[4], 50u);
    EXPECT_EQ(r.t_ms()[4], 80u);
    for (std::uint32_t i = 0; i < 1000; ++i) r.add(100 + i, i == 500 ? 7 : 400);
    r.finish();
    EXPECT_LE(r.size(), 8u);
    EXPECT_EQ(*std::min_element(r.sg().begin(), r.sg().end()), 7u) << "the stall is still there";
    r.add(70'000, 1);
    r.finish();
    EXPECT_EQ(r.t_ms().back(), 0xFFFFu) << "the time saturates";
    r.reset();
    EXPECT_EQ(r.size(), 0u);
}

}  // namespace

// Before every homing the registers are written again and checked: GCONF as init() and the settings
// leave it, CHOPCONF's MRES as the axis' micro steps; a driver with its reset values fails the check.
TEST(StepperConfig, DriverCheckBeforeTheHomingFindsAResetDriver) {
    namespace tm = rtos::devices::tmc2209;
    const auto& s = default_configs[0].settings;  // 16 micro steps, StealthChop
    EXPECT_EQ(mres_of(256), 0u);
    EXPECT_EQ(mres_of(16), 4u);
    EXPECT_EQ(mres_of(1), 8u);
    const std::uint32_t chop16 = 0x1000'0053u | (4u << tm::chopconf_mres_pos);
    EXPECT_EQ(driver_check_problem(expected_gconf(false), chop16, s), nullptr);
    // after a reset: GCONF 0x00000041 (pdn_disable from OTP, no mstep_reg_select), MRES 0 (256)
    EXPECT_NE(driver_check_problem(0x41u, 0x1000'0053u, s), nullptr);
    EXPECT_NE(driver_check_problem(expected_gconf(false), 0x1000'0053u, s), nullptr);
    EXPECT_NE(driver_check_problem(expected_gconf(true), chop16, s), nullptr);  // SpreadCycle not asked for
    EXPECT_NE(driver_check_problem(std::nullopt, chop16, s), nullptr);
}

// A missed end stop rattles at most for the stroke plus the back-off at the homing speed (+20 %), not
// for the full timeout: stepper 1 rattled 20 s at the end stop (SGTHRS 100, SG_RESULT 206).
TEST(StepperConfig, HomingTimeoutIsCappedByTheStroke) {
    EXPECT_EQ(homing_stroke_timeout_ms(200, 2250), 14'460u);   // (11250 + 800) x 1.2
    EXPECT_EQ(homing_stroke_timeout_ms(-400, 1660), 5'940u);   // (4150 + 800) x 1.2
    EXPECT_EQ(homing_stroke_timeout_ms(200, 0), 0u);           // no stroke: no cap
    EXPECT_EQ(homing_stroke_timeout_ms(2000, 10), 966u);    // (5 + 800) x 1.2
    EXPECT_EQ(homing_params(default_configs[0].homing, default_limits[0].strokeFs).timeout_ms, 14'460u);
    EXPECT_EQ(homing_params(default_configs[1].homing, default_limits[1].strokeFs).timeout_ms, 5'940u);
    EXPECT_EQ(homing_params(default_configs[0].homing).timeout_ms, 20'000u);  // a measurement: its own
    // a shorter timeout of its own stays
    EXPECT_EQ(homing_params({.speed = 200, .sgThrs = 120, .timeoutMs = 5'000}, 2250).timeout_ms, 5'000u);
    // at the start stepper 2 homes first, stepper 1 after it
    EXPECT_EQ(boot_homing_first, 1u);
}

// A PLC program with autostart requested stepper 1's homing right after a reset, while stepper 2's boot
// homing ran: both homed at once, which the order at the start is there to prevent (DIAG stopped them on
// the way). End to end: tools/test-plc-renode.py.
TEST(StepperConfig, ARequestedHomingWaitsForTheOtherAxis) {
    for (const std::size_t axis : {0u, 1u}) {
        EXPECT_TRUE(may_start_homing(axis, false, false));
        EXPECT_FALSE(may_start_homing(axis, true, false));  // the other one homes
        EXPECT_FALSE(may_start_homing(axis, true, true));
    }
    // both requested: exactly one starts, the one that is first at the start
    EXPECT_TRUE(may_start_homing(boot_homing_first, false, true));
    EXPECT_FALSE(may_start_homing(1 - boot_homing_first, false, true));
}
