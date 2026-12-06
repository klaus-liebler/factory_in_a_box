// The settings of the MQTT connection as they are stored (NVS key mqtt.settings) and their rules.
// Pure functions: tests/host/mqtt_settings_test.cpp.
#pragma once

#include <algorithm>
#include <array>
#include <bitset>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "rtos/net/mqtt_registers.hpp"

namespace fcu::mqtt {

/// Text in a fixed array, the rest zero (so settings compare and store as a whole).
template <std::size_t N>
[[nodiscard]] constexpr std::string_view text(const std::array<char, N>& a) noexcept {
    return {a.begin(), std::ranges::find(a, '\0')};
}
/// False: too long (the last byte stays zero).
template <std::size_t N>
[[nodiscard]] constexpr bool assign(std::array<char, N>& a, std::string_view s) noexcept {
    if (s.size() >= N) {
        return false;
    }
    a = {};
    std::ranges::copy(s, a.begin());
    return true;
}

struct Settings {
    std::array<char, 64> host{};
    std::array<char, 32> user{};
    std::array<char, 64> password{};
    std::array<char, rtos::net::mqtt_max_base> base{};
    /// Registers to publish when they change, by address (bit address % 8 of byte address / 8): a
    /// new register map keeps the selection.
    std::array<std::uint8_t, 32> holding{};
    std::array<std::uint8_t, 64> input{};
    std::uint16_t port = 1883;
    std::uint16_t interval_ms = 100;
    bool enabled = false;
    std::uint8_t reserved = 0;

    friend constexpr bool operator==(const Settings&, const Settings&) = default;
};

inline constexpr std::uint16_t min_interval_ms = 20;

[[nodiscard]] constexpr bool valid(const Settings& s) noexcept {
    return rtos::net::valid_mqtt_topic(text(s.base), rtos::net::mqtt_max_base) && s.port != 0 && s.interval_ms >= min_interval_ms &&
           (!s.enabled || s.host[0] != '\0');
}

/// The stored password may go only to the broker and user it was entered for: whoever may change the
/// settings could otherwise send it to a broker of their own. False: it must be entered again.
[[nodiscard]] constexpr bool keep_password(Settings& next, const Settings& stored) noexcept {
    if (stored.password[0] != '\0' && (next.host != stored.host || next.port != stored.port || next.user != stored.user)) {
        return false;
    }
    next.password = stored.password;
    return true;
}

/// Same connection: a new selection alone needs no reconnect.
[[nodiscard]] constexpr bool same_connection(Settings a, const Settings& b) noexcept {
    a.holding = b.holding;
    a.input = b.input;
    return a == b;
}

/// The selected ones of `variables`.
template <std::size_t N>
[[nodiscard]] constexpr std::bitset<N> selection(const Settings& s, const std::array<rtos::net::MqttVariable, N>& variables) noexcept {
    std::bitset<N> out;
    for (std::size_t i = 0; i < N; ++i) {
        const std::size_t a = variables[i].address;
        const std::span<const std::uint8_t> bits =
            variables[i].table == rtos::modbus::Table::Holding ? std::span<const std::uint8_t>(s.holding) : std::span<const std::uint8_t>(s.input);
        out[i] = a / 8 < bits.size() && (bits[a / 8] >> a % 8 & 1) != 0;
    }
    return out;
}

}  // namespace fcu::mqtt
