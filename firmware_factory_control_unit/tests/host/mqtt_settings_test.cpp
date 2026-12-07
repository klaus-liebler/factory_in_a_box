// The MQTT settings (src/mqtt_settings.hpp) and the variables taken from the register map
// (src/mqtt_variables.hpp).
#include <gtest/gtest.h>

#include "mqtt_settings.hpp"
#include "mqtt_variables.hpp"
#include "nor_flash.hpp"
#include "rtos/storage/nvs.hpp"

namespace {

using namespace fcu::mqtt;
using rtos::modbus::Table;

Settings broker() {
    Settings s{.enabled = true};
    EXPECT_TRUE(assign(s.host, "broker.example") && assign(s.user, "fcu") && assign(s.password, "secret") && assign(s.base, "fcu"));
    return s;
}

const rtos::net::MqttVariable* variable(std::string_view name) {
    const auto v = std::ranges::find(variables, name, &rtos::net::MqttVariable::name);
    return v == variables.end() ? nullptr : &*v;
}

TEST(MqttSettings, Validity) {
    EXPECT_TRUE(valid(broker()));
    EXPECT_FALSE(valid(Settings{}));  // no base topic
    const auto invalid = [](auto change) {
        Settings s = broker();
        change(s);
        return !valid(s);
    };
    EXPECT_TRUE(invalid([](Settings& s) { s.host = {}; }));
    EXPECT_FALSE(invalid([](Settings& s) { s.host = {}, s.enabled = false; }));
    EXPECT_TRUE(invalid([](Settings& s) { s.port = 0; }));
    EXPECT_TRUE(invalid([](Settings& s) { s.interval_ms = min_interval_ms - 1; }));
    EXPECT_TRUE(invalid([](Settings& s) { (void)assign(s.base, "fcu/#"); }));
}

TEST(MqttSettings, TextKeepsItsTerminator) {
    std::array<char, 4> a{};
    EXPECT_TRUE(assign(a, "abc"));
    EXPECT_EQ(text(a), "abc");
    EXPECT_FALSE(assign(a, "abcd"));
    EXPECT_TRUE(assign(a, "x"));
    EXPECT_EQ(a, (std::array<char, 4>{'x'}));  // nothing left of the old text
}

TEST(MqttSettings, StoredPasswordGoesToItsBrokerOnly) {
    const Settings stored = broker();
    const auto kept = [&](auto change) {
        Settings next = stored;
        next.password = {};
        change(next);
        const bool ok = keep_password(next, stored);
        EXPECT_EQ(text(next.password), ok ? "secret" : "");
        return ok;
    };
    EXPECT_TRUE(kept([](Settings& s) { s.interval_ms = 500; }));
    EXPECT_FALSE(kept([](Settings& s) { (void)assign(s.host, "evil.example"); }));
    EXPECT_FALSE(kept([](Settings& s) { s.port = 1884; }));
    EXPECT_FALSE(kept([](Settings& s) { (void)assign(s.user, "other"); }));
    Settings next = stored;
    next.password = {};
    (void)assign(next.host, "other.example");
    EXPECT_TRUE(keep_password(next, Settings{}));  // nothing stored: nothing to leak
}

TEST(MqttSettings, OnlyTheSelectionChanged) {
    Settings next = broker();
    next.input[3] = 1;
    EXPECT_TRUE(same_connection(next, broker()));
    next.port = 1884;
    EXPECT_FALSE(same_connection(next, broker()));
}

TEST(MqttSettings, SelectionByAddress) {
    const std::array<rtos::net::MqttVariable, 3> v{{
        {.name = "H10", .table = Table::Holding, .address = 10},
        {.name = "I10", .table = Table::Input, .address = 10},
        {.name = "I600", .table = Table::Input, .address = 600},  // beyond the stored bits: never selected
    }};
    Settings s;
    s.holding[1] = 1 << 2;
    EXPECT_EQ(selection(s, v).to_ulong(), 0b001u);
    s.input.fill(0xFF);
    EXPECT_EQ(selection(s, v).to_ulong(), 0b011u);
}

TEST(MqttSettings, TheWholeAddressSpaceCanBeSelected) {
    // FU-20 300..399, scale 400..499, IO-Link sensor 500..599: the last address of each table
    const std::array<rtos::net::MqttVariable, 4> v{{
        {.name = "H300", .table = Table::Holding, .address = 300},
        {.name = "H599", .table = Table::Holding, .address = 599},
        {.name = "I500", .table = Table::Input, .address = 500},
        {.name = "I599", .table = Table::Input, .address = 599},
    }};
    static_assert(selection_bytes * 8 >= fcu::register_space::address_space);
    Settings s;
    s.holding[599 / 8] = 1 << (599 % 8);
    s.input[599 / 8] = 1 << (599 % 8);
    EXPECT_EQ(selection(s, v).to_ulong(), 0b1010u);
    s.holding.fill(0xFF);
    s.input.fill(0xFF);
    EXPECT_TRUE(selection(s, v).all());
}

TEST(MqttSettings, SettingsOfTheOldLayoutAreDiscarded) {
    // The layout before the address space grew to 600: 32 + 64 selection bytes. Stored by an older
    // firmware under the same key, they must not be read as the new layout - the defaults apply.
    struct OldSettings {
        std::array<char, 64> host{};
        std::array<char, 32> user{};
        std::array<char, 64> password{};
        std::array<char, rtos::net::mqtt_max_base> base{};
        std::array<std::uint8_t, 32> holding{};
        std::array<std::uint8_t, 64> input{};
        std::uint16_t port = 1883;
        std::uint16_t interval_ms = 100;
        bool enabled = false;
        std::uint8_t reserved = 0;
    };
    static_assert(sizeof(OldSettings) != sizeof(Settings));
    using Flash = test::Nor<8192, 2, 16>;
    Flash flash;
    {
        rtos::storage::Nvs<Flash> nvs{flash};
        nvs.mount();
        OldSettings old;
        old.enabled = true;
        old.holding.fill(0xFF);
        (void)assign(old.host, "old.broker");
        constexpr rtos::storage::NvsKey<OldSettings> old_key{settings_name};
        ASSERT_EQ(nvs.set(old_key, old), rtos::storage::NvsStatus::Ok);
    }
    static constexpr Settings fallback = [] {
        Settings s;
        (void)assign(s.base, "fcu");
        return s;
    }();
    constexpr rtos::storage::NvsKey<Settings> key{settings_name, fallback};
    rtos::storage::Nvs<Flash> nvs{flash};
    nvs.mount();
    EXPECT_EQ(nvs.get(key), fallback);
    Settings stored = broker();
    stored.holding[599 / 8] = 0x80;
    ASSERT_EQ(nvs.set(key, stored), rtos::storage::NvsStatus::Ok);  // the new layout replaces the old
    EXPECT_EQ(nvs.get(key), stored);
}

TEST(MqttVariables, NamesTypesAndAccessOfTheRegisterMap) {
    const auto* valve = variable("Valve1");
    ASSERT_NE(valve, nullptr);
    EXPECT_TRUE(valve->writable && valve->table == Table::Holding && valve->words == 1 && !valve->is_signed);
    const auto* frames = variable("CanTxCount");
    ASSERT_NE(frames, nullptr);
    EXPECT_TRUE(!frames->writable && frames->table == Table::Input && frames->words == 2);
    const auto* shunt = variable("PwrShuntVoltageUv");
    ASSERT_NE(shunt, nullptr);
    EXPECT_TRUE(shunt->is_signed);
    EXPECT_EQ(variable("ChipId"), nullptr);  // six registers
}

TEST(MqttVariables, EveryOneCanBeSelected) {
    Settings s;
    s.holding.fill(0xFF);
    s.input.fill(0xFF);
    EXPECT_TRUE(selection(s, variables).all());
}

}  // namespace
