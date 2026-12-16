// The configuration of one stepper axis - TMC2209 settings, speed profile, homing -, its firmware
// defaults per axis and its record in the settings store (settings_store.hpp; NVS keys
// "stepper1.config" and "stepper2.config"). Pure functions: tests/host/stepper_config_test.cpp.
//
// The record is the protocol's wire encoding (ws_protocol.hh: no padding, fixed byte order) behind a
// format byte: a record of another size or format, or with a value out of its range, counts as not
// there - the axis runs on its firmware defaults.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "rtos/storage/nvs.hpp"
#include "ws_protocol.hh"

namespace fcu::steppers {

namespace wsp = WsProtocol::stepper;

struct AxisConfig {
    wsp::TmcSettings settings;
    wsp::Profile profile;
    wsp::Homing homing;
};

inline constexpr std::size_t axis_count = 2;

/// Stepper 1 (sorter, NEMA17 on a GT2 belt drive, 450 mm stroke): the values it homes with; 200 full
/// steps/s = 1 rev/s = 40 mm/s with a 20-tooth pulley (32 mm/s with 16 teeth): 450 mm in 11 to 14 s,
/// plus back-off and margin = 20 s. Stepper 2 (slide of 100 mm, lead
/// screw with 12 mm lead = two-start, 6 mm pitch, NEMA11 28HB30-401A, 0.6 A rated): IRUN 7 = 8/32 x
/// 1.92 A = 0.48 A (about 80 % of the rated current; 12 would be 0.78 A), SGTHRS 40 as the start value
/// to tune (a small motor gives a small SG_RESULT), 250 full steps/s = 15 mm/s: 100 mm in about 7 s,
/// plus back-off (800 ms, about 12 mm) and a generous margin = 20 s.
inline constexpr std::array<AxisConfig, axis_count> default_configs{{
    {.settings = {.irun = 12, .ihold = 4, .iholdDelay = 6, .tpowerdown = 20, .spreadCycle = false, .tpwmThrs = 0, .pwmAutoscale = true,
                  .pwmAutograd = true, .microsteps = 16, .sgThrs = 100, .tcoolThrs = 0, .coolStep = false, .semin = 5, .semax = 2,
                  .seup = 0, .sedn = 0, .seimin = false},
     // 100 -> 1000 micro steps/s, sigmoid (about 0.5 s)
     .profile = {.startHz = 100, .cruiseHz = 1000, .accel = 1800, .shape = wsp::RampShape::Sigmoid},
     .homing = {.speed = -200, .sgThrs = 100, .timeoutMs = 20'000}},
    {.settings = {.irun = 7, .ihold = 3, .iholdDelay = 6, .tpowerdown = 20, .spreadCycle = false, .tpwmThrs = 0, .pwmAutoscale = true,
                  .pwmAutograd = true, .microsteps = 16, .sgThrs = 40, .tcoolThrs = 0, .coolStep = false, .semin = 5, .semax = 2,
                  .seup = 0, .sedn = 0, .seimin = false},
     .profile = {.startHz = 100, .cruiseHz = 1000, .accel = 1800, .shape = wsp::RampShape::Sigmoid},
     .homing = {.speed = -250, .sgThrs = 40, .timeoutMs = 20'000}},
}};

/// The TMC2209 settings' ranges (datasheet 5); nullptr: valid.
[[nodiscard]] constexpr const char* settings_problem(const wsp::TmcSettings& s) noexcept {
    const unsigned ms = s.microsteps;
    if (ms == 0 || ms > 256 || (ms & (ms - 1)) != 0) return "micro steps: 1, 2, 4 ... 256";
    if (s.irun > 31 || s.ihold > 31 || s.iholdDelay > 15 || s.semin > 15 || s.semax > 15 || s.seup > 3 || s.sedn > 3 ||
        s.tpwmThrs > 0xFFFFF || s.tcoolThrs > 0xFFFFF) {
        return "a value is out of its range";
    }
    return nullptr;
}

/// Homing below about 110 full steps/s works only over UART (TCOOLTHRS 450 gates DIAG), and StallGuard
/// needs some back-EMF; this is only the hard range.
inline constexpr int max_homing_speed = 2000;  ///< full steps/s
inline constexpr unsigned min_homing_timeout_ms = 500;

[[nodiscard]] constexpr const char* homing_problem(const wsp::Homing& h) noexcept {
    if (h.speed == 0) return "homing speed 0";
    if (h.speed > max_homing_speed || h.speed < -max_homing_speed) return "homing speed above 2000 full steps/s";
    if (h.timeoutMs < min_homing_timeout_ms) return "homing timeout below 500 ms";
    return nullptr;
}

/// The profile's simple rules (the step generator checks the rest when it is configured).
[[nodiscard]] constexpr bool profile_plausible(const wsp::Profile& p) noexcept {
    return p.startHz > 0 && p.cruiseHz >= p.startHz && p.accel > 0 &&
           (p.shape == wsp::RampShape::Linear || p.shape == wsp::RampShape::Sigmoid);
}

// ---- the record in the settings store -------------------------------------------------------------
inline constexpr std::uint8_t record_format = 1;  ///< raise when the meaning of a field changes
inline constexpr std::size_t record_bytes = 1 + wsp::TmcSettings_SIZE + wsp::Profile_SIZE + wsp::Homing_SIZE;
using Record = std::array<std::uint8_t, record_bytes>;

/// One key per axis; nothing stored: an all-zero record (format 0), which decode() refuses.
inline constexpr std::array<rtos::storage::NvsKey<Record>, axis_count> config_keys{{
    rtos::storage::NvsKey<Record>{"stepper1.config"},
    rtos::storage::NvsKey<Record>{"stepper2.config"},
}};

[[nodiscard]] inline Record encode(const AxisConfig& c) noexcept {
    Record r{};
    r[0] = record_format;
    std::size_t pos = 1;
    pos = wsp::TmcSettingsEncode(c.settings, r.data(), pos, r.size());
    pos = wsp::ProfileEncode(c.profile, r.data(), pos, r.size());
    (void)wsp::HomingEncode(c.homing, r.data(), pos, r.size());
    return r;
}

/// The configuration in `r`, nothing if it is not a valid record.
[[nodiscard]] inline std::optional<AxisConfig> decode(const Record& r) noexcept {
    if (r[0] != record_format) return std::nullopt;
    AxisConfig c{};
    std::size_t pos = 1;
    if (!wsp::TmcSettingsDecode(r.data(), r.size(), pos, c.settings) || !wsp::ProfileDecode(r.data(), r.size(), pos, c.profile) ||
        !wsp::HomingDecode(r.data(), r.size(), pos, c.homing) || pos != r.size()) {
        return std::nullopt;
    }
    if (settings_problem(c.settings) != nullptr || homing_problem(c.homing) != nullptr || !profile_plausible(c.profile)) {
        return std::nullopt;
    }
    return c;
}

/// What axis `axis` starts with: the stored record if it is valid, else the firmware defaults.
struct Loaded {
    AxisConfig config;
    bool stored;  ///< from the record
};
[[nodiscard]] inline Loaded load(std::size_t axis, const Record& stored) noexcept {
    if (const auto c = decode(stored)) return {*c, true};
    return {default_configs[axis], false};
}

[[nodiscard]] inline bool same(const AxisConfig& a, const AxisConfig& b) noexcept { return encode(a) == encode(b); }

}  // namespace fcu::steppers
