// The device model of the IO-Link light barrier RL-16 IOL (src/features/iolink_sensor/model.hpp): the same
// scenarios as the browser prototype's test (io-link-sensor/quelle/test/model.test.mjs).
#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "iolink_sensor/model.hpp"

namespace il = fcu::iolink_sensor;

namespace {

/// The belt stands, no objects.
il::Sensor quiet_sensor() {
    il::Sensor s(1234);
    s.scene().objects_mode = 0;
    s.scene().run = false;
    s.step_ms(500);
    return s;
}

bool has_event(const il::Sensor& s, std::uint16_t code) {
    const std::uint32_t n = s.event_seq();
    const std::uint32_t from = n > il::Sensor::event_history ? n - static_cast<std::uint32_t>(il::Sensor::event_history) : 0;
    for (std::uint32_t i = from; i < n; ++i)
        if (s.event(i).code == code) return true;
    return false;
}

std::uint16_t write_u8(il::Sensor& s, std::uint16_t idx, std::uint8_t sub, std::uint8_t v) {
    const std::uint8_t b[1] = {v};
    return s.isdu_write(idx, sub, b);
}
std::uint16_t write_u16(il::Sensor& s, std::uint16_t idx, std::uint8_t sub, std::uint16_t v) {
    const std::uint8_t b[2] = {static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v)};
    return s.isdu_write(idx, sub, b);
}

}  // namespace

TEST(IoLinkSensor, FreeBeamLightSwitching) {
    auto s = quiet_sensor();
    EXPECT_GT(s.level(), 12000.0f);
    EXPECT_TRUE(s.q1());   // light switching, beam free: Q1 on
    EXPECT_FALSE(s.ql2());  // pin 2 antivalent
    EXPECT_EQ(s.port().state, il::PortState::operate);
    EXPECT_TRUE(s.port().ds_valid);  // the master backed the device up at the start
    EXPECT_EQ(s.pd_word() & 3u, 1u);
    EXPECT_EQ(s.pd_word() >> 2, static_cast<int>(std::lround(s.level())));
}

TEST(IoLinkSensor, TeachButtonAndKnob) {
    auto s = quiet_sensor();
    const float free = s.level();
    s.button(true);
    s.step_ms(1500);
    s.button(false);
    EXPECT_NEAR(s.params().sp1, free * 0.5f, 300.0f);
    EXPECT_TRUE(has_event(s, il::event_code::ds_upload_request));
    EXPECT_EQ(s.port().ds.sp1, s.params().sp1);  // the master backed it up
    EXPECT_EQ(s.flash(), il::Flash::ok);

    s.scene().hold = il::ObjectType::wood;
    s.step_ms(100);
    EXPECT_FALSE(s.q1());
    s.set_knob(1);  // D: dark switching
    s.step_ms(50);
    EXPECT_TRUE(s.q1());
    EXPECT_EQ(write_u8(s, 61, 1, 0), il::isdu_error::local_ui);  // the knob overrides index 61.1
    s.set_knob(2);
    EXPECT_EQ(write_u8(s, 61, 1, 1), il::isdu_error::ok);
    EXPECT_EQ(s.params().logic1, 1);
}

TEST(IoLinkSensor, ButtonTooLongAborts) {
    auto s = quiet_sensor();
    const auto sp1 = s.params().sp1;
    s.button(true);
    s.step_ms(3500);
    s.button(false);
    EXPECT_EQ(s.params().sp1, sp1);
    EXPECT_EQ(s.flash(), il::Flash::abort);
}

TEST(IoLinkSensor, TwoPointTeachDetectsAcrylic) {
    auto s = quiet_sensor();
    ASSERT_EQ(write_u8(s, 61, 1, 1), il::isdu_error::ok);  // dark switching
    s.scene().hold = il::ObjectType::acrylic;
    s.step_ms(100);
    EXPECT_FALSE(s.q1());  // the standard teach (SP1 7200) does not see the acrylic cube
    s.scene().hold = il::ObjectType::none;
    s.step_ms(50);
    EXPECT_EQ(s.command(0x43), il::isdu_error::ok);
    s.scene().hold = il::ObjectType::acrylic;
    s.step_ms(50);
    EXPECT_EQ(s.command(0x44), il::isdu_error::ok);
    EXPECT_EQ(s.teach_result(), 0x34);  // waiting, TP1 and TP2 set
    EXPECT_EQ(s.command(0x40), il::isdu_error::ok);
    EXPECT_EQ(s.teach_result(), 0x01);
    s.step_ms(50);
    EXPECT_TRUE(s.q1());
}

TEST(IoLinkSensor, TeachApplyWithoutPointsFails) {
    auto s = quiet_sensor();
    EXPECT_EQ(s.command(0x40), il::isdu_error::invalid_set);
    EXPECT_EQ(s.teach_result() & 0x0F, 7);
    EXPECT_TRUE(has_event(s, il::event_code::teach_failed));
}

TEST(IoLinkSensor, IsduErrors) {
    auto s = quiet_sensor();
    EXPECT_EQ(write_u16(s, 60, 1, 0xFFFF), il::isdu_error::range);
    EXPECT_EQ(write_u8(s, 99, 0, 1), il::isdu_error::index);
    EXPECT_EQ(write_u8(s, 36, 0, 1), il::isdu_error::denied);
    EXPECT_EQ(write_u8(s, 58, 3, 1), il::isdu_error::subindex);
    EXPECT_EQ(write_u8(s, 1087, 0, 1), il::isdu_error::too_short);
    EXPECT_EQ(write_u8(s, 91, 0, 0), il::isdu_error::range);  // PNP/NPN/push-pull: 1..3
    std::array<std::uint8_t, il::isdu_max> buf{};
    auto r = s.isdu_read(60, 0, buf);
    EXPECT_EQ(r.error, il::isdu_error::ok);
    EXPECT_EQ(r.length, 4u);
    EXPECT_EQ((buf[0] << 8) | buf[1], 7200);  // SP1 at bit offset 16
    r = s.isdu_read(2, 0, buf);
    EXPECT_EQ(r.error, il::isdu_error::denied);  // write only
    r = s.isdu_read(18, 0, buf);
    EXPECT_EQ(r.length, 9u);
    EXPECT_EQ(std::memcmp(buf.data(), "RL-16 IOL", 9), 0);
    r = s.isdu_read(21, 0, buf);
    EXPECT_EQ(r.length, 8u);
    r = s.isdu_read(61, 2, buf);  // mode1 alone
    EXPECT_EQ(r.length, 1u);
    EXPECT_EQ(buf[0], 1);
    EXPECT_EQ(write_u8(s, 61, 2, 3), il::isdu_error::invalid_set);  // two point without SP2
    // whole record: SP1 8000, SP2 3000, then two point mode allowed
    const std::uint8_t rec[4] = {0x1F, 0x40, 0x0B, 0xB8};
    EXPECT_EQ(s.isdu_write(60, 0, rec), il::isdu_error::ok);
    EXPECT_EQ(s.params().sp2, 3000);
    EXPECT_EQ(write_u8(s, 61, 2, 3), il::isdu_error::ok);
}

TEST(IoLinkSensor, AccessLocks) {
    auto s = quiet_sensor();
    const std::uint8_t lock[2] = {0, 0x01};
    EXPECT_EQ(s.isdu_write(12, 0, lock), il::isdu_error::ok);
    EXPECT_EQ(write_u16(s, 60, 1, 5000), il::isdu_error::denied);
    EXPECT_EQ(s.command(0x41), il::isdu_error::denied);
    const std::uint8_t ui[2] = {0, 0x08};
    EXPECT_EQ(s.isdu_write(12, 0, ui), il::isdu_error::ok);  // index 12 stays writable
    s.button(true);
    s.step_ms(1500);
    s.button(false);
    EXPECT_EQ(s.flash(), il::Flash::locked);
    EXPECT_EQ(s.params().sp1, 7200);
}

TEST(IoLinkSensor, Tags) {
    auto s = quiet_sensor();
    const char* tag = "Band 1 Einlauf";
    EXPECT_EQ(s.isdu_write(24, 0, std::span(reinterpret_cast<const std::uint8_t*>(tag), std::strlen(tag))),
              il::isdu_error::ok);
    std::array<std::uint8_t, il::isdu_max> buf{};
    const auto r = s.isdu_read(24, 0, buf);
    EXPECT_EQ(r.length, std::strlen(tag));
    EXPECT_EQ(std::memcmp(buf.data(), tag, r.length), 0);
    std::vector<std::uint8_t> too_long(33, 'x');
    EXPECT_EQ(s.isdu_write(24, 0, too_long), il::isdu_error::too_long);
}

TEST(IoLinkSensor, DeviceSwapRestoresFromDataStorage) {
    auto s = quiet_sensor();
    ASSERT_EQ(write_u16(s, 60, 1, 5000), il::isdu_error::ok);
    ASSERT_EQ(write_u8(s, 61, 1, 1), il::isdu_error::ok);
    s.step_ms(1000);  // the upload follows 600 ms after the last change
    EXPECT_EQ(s.port().ds.sp1, 5000);
    s.swap_device(false);
    EXPECT_EQ(s.params().sp1, 5000);
    EXPECT_EQ(s.params().logic1, 1);
    EXPECT_TRUE(has_event(s, il::event_code::ds_restored));
    s.swap_device(true);
    EXPECT_EQ(s.port().state, il::PortState::error);
    EXPECT_EQ(s.isdu_read(60, 0, std::span<std::uint8_t>{}).error, il::isdu_error::no_comm);
    s.set_port(3, 0, 1);  // no validation
    EXPECT_EQ(s.port().state, il::PortState::operate);
}

TEST(IoLinkSensor, IdenticalValidationNeedsAdoption) {
    auto s = quiet_sensor();
    s.set_port(3, 2, 1);
    EXPECT_EQ(s.port().state, il::PortState::operate);
    s.swap_device(false);  // same type, other serial number
    EXPECT_EQ(s.port().state, il::PortState::error);
    s.adopt_device();
    EXPECT_EQ(s.port().state, il::PortState::operate);
}

TEST(IoLinkSensor, CableBreak) {
    auto s = quiet_sensor();
    s.set_fault(1, true);
    s.step_ms(10);
    EXPECT_EQ(s.port().state, il::PortState::no_device);
    EXPECT_EQ(s.level(), 0.0f);
    EXPECT_FALSE(s.q1());
    s.set_fault(1, false);
    EXPECT_EQ(s.port().state, il::PortState::operate);
}

TEST(IoLinkSensor, DirtRaisesCleaningWarning) {
    il::Sensor s(99);
    s.scene().objects_mode = 0;
    s.step_ms(300);
    s.scene().dirt_rate = 30;
    s.step_ms(40000);
    const auto a = s.active_events();
    EXPECT_NE(std::find(a.begin(), a.end(), il::event_code::cleaning), a.end());
    EXPECT_EQ(s.device_status(), 1);
    s.clean();
    s.step_ms(15000);
    EXPECT_EQ(s.device_status(), 0);
}

TEST(IoLinkSensor, PulseTimer) {
    il::Sensor s(7);
    s.scene().objects_mode = static_cast<std::uint8_t>(il::ObjectType::wood);
    s.scene().speed = 100;
    s.scene().gap = 60;
    ASSERT_EQ(write_u8(s, 61, 1, 1), il::isdu_error::ok);
    ASSERT_EQ(write_u8(s, 1085, 0, 4), il::isdu_error::ok);
    ASSERT_EQ(write_u16(s, 1087, 0, 20), il::isdu_error::ok);
    s.step_ms(9000);  // the first object needs about 4.5 s from the belt start to the beam
    EXPECT_GE(s.switch_count(), 3u);
}

TEST(IoLinkSensor, OffDelayStretchesShortObjects) {
    auto s = quiet_sensor();
    ASSERT_EQ(write_u8(s, 61, 1, 1), il::isdu_error::ok);  // dark switching
    ASSERT_EQ(write_u8(s, 1085, 0, 2), il::isdu_error::ok);
    ASSERT_EQ(write_u16(s, 1088, 0, 200), il::isdu_error::ok);
    s.scene().hold = il::ObjectType::wood;
    s.step_ms(20);
    EXPECT_TRUE(s.q1());
    s.scene().hold = il::ObjectType::none;
    s.step_ms(150);
    EXPECT_TRUE(s.q1());  // still on: off delay 200 ms
    s.step_ms(100);
    EXPECT_FALSE(s.q1());
}

TEST(IoLinkSensor, EvalSscHysteresis) {
    EXPECT_TRUE(il::eval_ssc(5500, 6000, 0, 1, 0, true));    // hysteresis (600) holds
    EXPECT_FALSE(il::eval_ssc(5500, 6000, 0, 1, 0, false));
    EXPECT_FALSE(il::eval_ssc(5300, 6000, 0, 1, 0, true));
    EXPECT_TRUE(il::eval_ssc(5000, 4000, 8000, 2, 0, false));  // window
    EXPECT_FALSE(il::eval_ssc(9000, 4000, 8000, 2, 0, false));
}

// ---- non-volatile memory (Stored, NVS key "iolsens.params" in iolink_sensor.cpp)

TEST(IoLinkSensorStored, RestartKeepsParametersIdentityAndPort) {
    auto s = quiet_sensor();
    ASSERT_EQ(write_u16(s, 60, 1, 5000), il::isdu_error::ok);
    ASSERT_EQ(write_u8(s, 91, 0, 2), il::isdu_error::ok);  // Q1 NPN
    s.set_knob(1);
    s.set_port(3, 2, 1);  // identical: serial number checked
    s.step_ms(1000);      // data storage upload
    static il::Stored saved;
    s.stored(saved);
    EXPECT_EQ(saved.layout, il::stored_layout());

    il::Sensor after(999);  // the FCU restarts: another seed, another serial number from the factory
    ASSERT_NE(after.serial(), s.serial());
    ASSERT_TRUE(after.restore(saved));
    after.scene().objects_mode = 0;
    after.scene().run = false;
    after.step_ms(500);
    EXPECT_EQ(after.params().sp1, 5000);
    EXPECT_EQ(after.params().out_type, 2);
    EXPECT_EQ(after.knob(), 1);
    EXPECT_EQ(after.serial(), s.serial());
    EXPECT_EQ(after.port().validation, 2);
    EXPECT_EQ(after.port().state, il::PortState::operate);  // same serial: the validation passes
    EXPECT_TRUE(after.port().ds_valid);
    EXPECT_EQ(after.port().ds.sp1, 5000);
    static il::Stored again;
    after.stored(again);
    EXPECT_TRUE(again == saved);  // nothing changed: nothing to save
}

TEST(IoLinkSensorStored, NothingOrOtherLayoutKeepsFactorySettings) {
    il::Sensor s(5);
    const std::uint16_t sp1 = s.params().sp1;
    EXPECT_FALSE(s.restore(il::Stored{}));  // the NVS default: layout 0
    static il::Stored other;
    s.stored(other);
    other.layout = static_cast<std::uint16_t>(other.layout + 1);
    other.params[0] = 0x12;
    EXPECT_FALSE(s.restore(other));
    s.stored(other);
    other.knob = 7;  // out of range
    EXPECT_FALSE(s.restore(other));
    EXPECT_EQ(s.params().sp1, sp1);
}

TEST(IoLinkSensorStored, ChangesShowInTheSnapshot) {
    auto s = quiet_sensor();
    static il::Stored a, b;
    s.stored(a);
    s.stored(b);
    EXPECT_TRUE(a == b);
    ASSERT_EQ(s.command(0x41), il::isdu_error::ok);  // teach SP1
    s.step_ms(100);
    s.stored(b);
    EXPECT_FALSE(a == b);
}

// ---- mixed mode: the same device with the real light barrier in its beam (iolink_sensor.cpp)

TEST(IoLinkSensorMirror, RealObjectThroughTheSameSettings) {
    auto s = quiet_sensor();
    s.scene().objects_mode = static_cast<std::uint8_t>(il::ObjectType::wood);
    s.scene().run = true;  // the simulated belt runs: the mirror must not see its objects
    ASSERT_EQ(write_u16(s, 60, 1, 5000), il::isdu_error::ok);
    il::Sensor real(77);
    real.mirror(s);
    real.step_ms(300);
    EXPECT_EQ(real.params().sp1, 5000);
    EXPECT_EQ(real.scene().object_count, 0u);
    EXPECT_TRUE(real.q1());  // light switching, free
    real.scene().real_object = true;
    real.mirror(s);
    real.step_ms(50);
    EXPECT_FALSE(real.q1());  // the real part interrupts
    ASSERT_EQ(write_u8(s, 61, 1, 1), il::isdu_error::ok);  // dark switching on the device
    real.mirror(s);
    real.step_ms(50);
    EXPECT_TRUE(real.q1());
}
