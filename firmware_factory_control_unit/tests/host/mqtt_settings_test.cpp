// The MQTT settings (src/mqtt_settings.hpp) and the variables taken from the register map
// (src/mqtt_variables.hpp).
#include <gtest/gtest.h>

#include "mqtt_settings.hpp"
#include "mqtt_variables.hpp"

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
