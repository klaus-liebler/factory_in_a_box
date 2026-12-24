// The configuration of one stepper axis - TMC2209 settings, speed profile, homing -, its firmware
// defaults per axis and its record in the settings store (settings_store.hpp; NVS keys
// "stepper1.config" and "stepper2.config"), and the protection of its moves (stroke, stall stop;
// "stepper1.limits", "stepper2.limits"). Pure functions: tests/host/stepper_config_test.cpp.
//
// The record is the protocol's wire encoding (ws_protocol.hh: no padding, fixed byte order) behind a
// format byte: a record of another size or format, or with a value out of its range, counts as not
// there - the axis runs on its firmware defaults.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "rtos/devices/tmc2209.hpp"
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

/// The homing speed's sign is the direction as in a manual move: negative = the way a move of negative
/// steps goes (homing_vactual_speed()).
///
/// Stepper 1 (sorter, NEMA17 on a GT2 belt drive, 450 mm stroke): the values it homes with; 200 full
/// steps/s = 1 rev/s = 40 mm/s with a 20-tooth pulley (32 mm/s with 16 teeth): 450 mm in 11 to 14 s,
/// plus back-off and margin = 20 s. Its speed is +200: the firmware before the sign fix wrote -200
/// straight into VACTUAL, which on the board goes the way of positive steps - the axis keeps the end
/// stop it always homed against. Stepper 2 (slide of 100 mm, lead
/// screw with 12 mm lead = two-start, 6 mm pitch, NEMA11 28HB30-401A, 0.6 A rated): IRUN 7 = 8/32 x
/// 1.92 A = 0.48 A (about 80 % of the rated current; 12 would be 0.78 A), SGTHRS 40 as the start value
/// to tune (a small motor gives a small SG_RESULT), 250 full steps/s = 15 mm/s: 100 mm in about 7 s,
/// plus back-off (800 ms, about 12 mm) and a generous margin = 20 s. Its speed is -250: backwards,
/// away from the motor (forwards = the slide towards the motor); the reference point is the end away
/// from the motor, positions grow towards the motor.
inline constexpr std::array<AxisConfig, axis_count> default_configs{{
    {.settings = {.irun = 12, .ihold = 4, .iholdDelay = 6, .tpowerdown = 20, .spreadCycle = false, .tpwmThrs = 0, .pwmAutoscale = true,
                  .pwmAutograd = true, .microsteps = 16, .sgThrs = 100, .tcoolThrs = 0, .coolStep = false, .semin = 5, .semax = 2,
                  .seup = 0, .sedn = 0, .seimin = false},
     // 100 -> 1000 micro steps/s, sigmoid (about 0.5 s)
     .profile = {.startHz = 100, .cruiseHz = 1000, .accel = 1800, .shape = wsp::RampShape::Sigmoid},
     .homing = {.speed = 200, .sgThrs = 120, .timeoutMs = 20'000}},  // 100: SG_RESULT 206 at the stop, missed (2026-12-16)
    {.settings = {.irun = 7, .ihold = 3, .iholdDelay = 6, .tpowerdown = 20, .spreadCycle = false, .tpwmThrs = 0, .pwmAutoscale = true,
                  .pwmAutograd = true, .microsteps = 16, .sgThrs = 40, .tcoolThrs = 0, .coolStep = false, .semin = 5, .semax = 2,
                  .seup = 0, .sedn = 0, .seimin = false},
     .profile = {.startHz = 100, .cruiseHz = 1000, .accel = 1800, .shape = wsp::RampShape::Sigmoid},
     .homing = {.speed = -400, .sgThrs = 65, .timeoutMs = 20'000}},  // tested on the bench 2026-12-16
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

// ---- the homing's direction -----------------------------------------------------------------------
// Measured on the board (FCU revision 3, stepper 2, DIR low as after the reset): VACTUAL -200 drove the
// way a manual move of positive steps (DIR high) goes. So VACTUAL's sign is opposite to the STEP/DIR
// direction of moves. Whether the DIR pin also changes VACTUAL's direction (an XOR with the pin) is
// not settled (the datasheet speaks of VACTUAL's sign only) and not measured: the homing therefore
// always runs with DIR at the level of the measurement.
// The firmware before this fix left DIR as the last move set it - after a move of positive steps the
// homing could have gone the other way.

/// The DIR pin's level during a homing (the level the sign mapping was measured with).
inline constexpr bool homing_dir_level = false;

/// The VACTUAL speed (full steps/s, the driver's Tmc2209Homing::speed: towards the end stop, the
/// back-off the other way) for the axis' homing speed in the sense of manual moves.
[[nodiscard]] constexpr std::int32_t homing_vactual_speed(std::int32_t speed) noexcept { return -speed; }

/// What a homing of the axis hands to the driver - the same for the homing at the start, one from the
/// web page and one by Modbus: the homing's own SGTHRS, speed and timeout (not the TMC settings' SGTHRS).
/// The longest a homing may look for the end stop (the driver's timeout counts from the start of the
/// stall detection): the whole stroke plus the back-off at the homing speed, +20 %. An end stop the
/// stall detection misses then rattles for at most this long, not for the full timeout (stepper 1
/// rattled for 20 s, 2026-12-16). 0: no stroke known, no cap.
inline constexpr std::uint32_t homing_back_off_ms = rtos::devices::Tmc2209Homing{}.back_off_ms;
[[nodiscard]] constexpr std::uint32_t homing_stroke_timeout_ms(std::int32_t speed, std::uint16_t stroke_fs) noexcept {
    const std::uint32_t v = static_cast<std::uint32_t>(speed < 0 ? -speed : speed);
    if (v == 0 || stroke_fs == 0) return 0;
    const std::uint32_t ms = std::uint32_t{stroke_fs} * 1000u / v + homing_back_off_ms;
    return std::max<std::uint32_t>(min_homing_timeout_ms, ms + ms / 5);
}

/// `stroke_fs`: the axis' stroke (full steps) caps the timeout (homing_stroke_timeout_ms); 0 (a
/// measurement, which runs until its timeout on purpose): the homing's own timeout only.
[[nodiscard]] constexpr rtos::devices::Tmc2209Homing homing_params(const wsp::Homing& h, std::uint16_t stroke_fs = 0) noexcept {
    const std::uint32_t cap = homing_stroke_timeout_ms(h.speed, stroke_fs);
    return {.speed = homing_vactual_speed(h.speed), .stall_threshold = h.sgThrs,
            .timeout_ms = cap != 0 ? std::min<std::uint32_t>(h.timeoutMs, cap) : std::uint32_t{h.timeoutMs}};
}

/// At the start the axes home one after the other: stepper 2 first, stepper 1 when it is done. When
/// both homed at once, DIAG stopped them on the way (stepper 1 at SG_RESULT 78, stepper 2 at 304 -
/// no stall) while each homed cleanly alone (2026-12-16). Index of the axis that homes first.
inline constexpr std::size_t boot_homing_first = 1;

/// The same for every requested homing (StartHoming = 1), whoever wrote it: a PLC program that runs by
/// itself after a reset requested stepper 1's homing while stepper 2's boot homing ran, past the order
/// above. `axis` starts when the other one does not home; both requested: boot_homing_first goes first.
/// Until then the request stays (StartHoming keeps the 1, "busy").
[[nodiscard]] constexpr bool may_start_homing(std::size_t axis, bool other_homing, bool other_requested) noexcept {
    return !other_homing && (!other_requested || axis == boot_homing_first);
}

// ---- before every homing: the driver's registers again ------------------------------------------------
// The boot homing of stepper 1 stopped early while one started from the web page worked (2026-12-16):
// a TMC2209 that reset after setup() wrote its settings (the motor supply came up later, an
// undervoltage) homes with its reset values. So every homing (boot, web page, Modbus) writes the
// axis' active settings again and reads GCONF and CHOPCONF back (IHOLD_IRUN, SGTHRS, TCOOLTHRS are
// write-only: IFCNT counts the writes that arrived).

/// The micro step resolution as CHOPCONF MRES (256 -> 0 ... 1 -> 8).
[[nodiscard]] constexpr unsigned mres_of(unsigned microsteps) noexcept {
    unsigned mres = 0;
    while (mres < 8 && (256u >> mres) != microsteps) ++mres;
    return mres;
}

/// GCONF as the driver's init() and the settings leave it (UART control, register micro steps).
[[nodiscard]] constexpr std::uint32_t expected_gconf(bool spread_cycle) noexcept {
    namespace tm = rtos::devices::tmc2209;
    return tm::gconf_pdn_disable | tm::gconf_mstep_reg_select | tm::gconf_multistep_filt |
           (spread_cycle ? tm::gconf_en_spreadcycle : 0u);
}

/// The read-back of the registers before a homing; nullptr: they hold what was written.
[[nodiscard]] constexpr const char* driver_check_problem(std::optional<std::uint32_t> gconf, std::optional<std::uint32_t> chopconf,
                                                        const wsp::TmcSettings& s) noexcept {
    namespace tm = rtos::devices::tmc2209;
    if (!gconf || !chopconf) return "GCONF/CHOPCONF not read back";
    if ((*gconf & 0x3FFu) != expected_gconf(s.spreadCycle)) return "GCONF differs";
    if (((*chopconf & tm::chopconf_mres_mask) >> tm::chopconf_mres_pos) != mres_of(s.microsteps)) return "CHOPCONF MRES differs";
    return nullptr;
}

/// The flags behind a DIAG that rose from a driver error, for the log: DRV_STATUS (TMC2209 datasheet
/// 5.5.3: otpw, ot, s2ga, s2gb, s2vsa, s2vsb, ola, olb = bits 0..7) and GSTAT (5.1: reset, drv_err,
/// uv_cp = bits 0..2), the names of the set bits separated by blanks; "none" if no bit is set.
struct DiagText {
    std::array<char, 96> text{};
};
[[nodiscard]] constexpr DiagText diag_flags(std::uint32_t drv_status, std::uint32_t gstat) noexcept {
    constexpr std::array<const char*, 8> drv{"otpw", "ot", "s2ga", "s2gb", "s2vsa", "s2vsb", "ola", "olb"};
    constexpr std::array<const char*, 3> gs{"reset", "drv_err", "uv_cp"};
    DiagText d;
    std::size_t n = 0;
    const auto add = [&](const char* name) {
        if (n != 0 && n + 1 < d.text.size()) d.text[n++] = ' ';
        for (; *name != 0 && n + 1 < d.text.size(); ++name) d.text[n++] = *name;
    };
    for (std::size_t b = 0; b < drv.size(); ++b)
        if ((drv_status >> b) & 1u) add(drv[b]);
    for (std::size_t b = 0; b < gs.size(); ++b)
        if ((gstat >> b) & 1u) add(gs[b]);
    if (n == 0) add("none");
    return d;
}

/// The profile's simple rules (the step generator checks the rest when it is configured).
[[nodiscard]] constexpr bool profile_plausible(const wsp::Profile& p) noexcept {
    return p.startHz > 0 && p.cruiseHz >= p.startHz && p.accel > 0 &&
           (p.shape == wsp::RampShape::Linear || p.shape == wsp::RampShape::Sigmoid);
}

// ---- the record in the settings store -------------------------------------------------------------
/// Raise when the meaning of a field changes. 2: the homing speed's sign is the direction of manual
/// moves (1: the raw VACTUAL sign) - records of format 1 are ignored, the axis runs on its defaults.
inline constexpr std::uint8_t record_format = 2;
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

// ---- the protection of the moves (a record of its own: the axis record above stays as it is) ------
/// Stepper 1: 450 mm of GT2 belt at 40 mm per revolution (20-tooth pulley assumed) = 2250 full steps;
/// stepper 2: 100 mm at 12 mm lead = 1666 full steps, 1660 leaves a margin. The stall stop is off: it
/// stopped stepper 2 in the middle of its stroke with nothing in the way (2026-12-21). SG_RESULT falls
/// with the speed, so a threshold holds only from about the speed it was measured at: the values here
/// are those of the homings (stepper 1: 120 at 200 full steps/s, stepper 2: 65 at 400).
inline constexpr std::array<wsp::Limits, axis_count> default_limits{{
    {.strokeFs = 2250, .stallStop = false, .moveSgThrs = 120, .moveMinFs = 200},
    {.strokeFs = 1660, .stallStop = false, .moveSgThrs = 65, .moveMinFs = 400},
}};

inline constexpr unsigned min_move_min_fs = 20, max_move_min_fs = 2000;  ///< range of moveMinFs, full steps/s

/// nullptr: valid.
[[nodiscard]] constexpr const char* limits_problem(const wsp::Limits& l) noexcept {
    return l.moveMinFs < min_move_min_fs || l.moveMinFs > max_move_min_fs ? "stall stop: minimum speed 20 to 2000 full steps/s" : nullptr;
}

/// 2: the stall stop has its own SGTHRS and minimum speed. A record of format 1 (stall stop on by
/// default) is ignored: the axis runs on default_limits, the stall stop off.
inline constexpr std::uint8_t limits_format = 2;
using LimitsRecord = std::array<std::uint8_t, 1 + wsp::Limits_SIZE>;
inline constexpr std::array<rtos::storage::NvsKey<LimitsRecord>, axis_count> limits_keys{{
    rtos::storage::NvsKey<LimitsRecord>{"stepper1.limits"},
    rtos::storage::NvsKey<LimitsRecord>{"stepper2.limits"},
}};

[[nodiscard]] inline LimitsRecord encode_limits(const wsp::Limits& l) noexcept {
    LimitsRecord r{};
    r[0] = limits_format;
    (void)wsp::LimitsEncode(l, r.data(), 1, r.size());
    return r;
}
[[nodiscard]] inline std::optional<wsp::Limits> decode_limits(const LimitsRecord& r) noexcept {
    if (r[0] != limits_format) return std::nullopt;
    wsp::Limits l{};
    std::size_t pos = 1;
    if (!wsp::LimitsDecode(r.data(), r.size(), pos, l) || pos != r.size() || limits_problem(l) != nullptr) return std::nullopt;
    return l;
}

/// The positions (micro steps) a referenced axis may go to: the homing puts 0 at the end stop it ran
/// against - with a negative homing speed the stroke lies on the positive side, with a positive one on
/// the negative side. Nothing: no limit (not referenced, or stroke 0).
struct SoftRange {
    std::int32_t min, max;
};
[[nodiscard]] constexpr std::optional<SoftRange> soft_range(bool homed, std::int32_t homing_speed, std::uint16_t stroke_fs,
                                                            std::uint16_t microsteps) noexcept {
    if (!homed || stroke_fs == 0 || homing_speed == 0) return std::nullopt;
    const std::int32_t span = static_cast<std::int32_t>(stroke_fs) * microsteps;
    return homing_speed < 0 ? SoftRange{0, span} : SoftRange{-span, 0};
}
[[nodiscard]] constexpr std::int32_t clamp_to(const std::optional<SoftRange>& r, std::int32_t target) noexcept {
    return r ? std::clamp(target, r->min, r->max) : target;
}

// ---- the stall stop of the moves --------------------------------------------------------------------
/// SGTHRS outside a homing (which writes Homing::sgThrs and end_homing() this one again).
[[nodiscard]] constexpr std::uint8_t move_sgthrs(const wsp::TmcSettings& s, const wsp::Limits& l) noexcept {
    return l.stallStop ? l.moveSgThrs : s.sgThrs;
}

/// TCOOLTHRS outside a homing. With the stall stop DIAG shows a stall from moveMinFs on: TSTEP =
/// 12 MHz / (256 x full steps/s), 1/16 more so that a move cruising exactly at moveMinFs is well
/// inside. CoolStep shares the register: with it on, its own (lower) speed limit stays.
[[nodiscard]] constexpr std::uint32_t move_tcoolthrs(const wsp::TmcSettings& s, const wsp::Limits& l) noexcept {
    const std::uint32_t own = s.tcoolThrs & 0xFFFFFu;
    if (!l.stallStop || l.moveMinFs == 0) return own;
    const std::uint32_t tstep = 12'000'000u / 256u / l.moveMinFs;
    const std::uint32_t t = tstep + tstep / 16u + 1u;
    return s.coolStep ? std::max(own, t) : t;
}

/// Where a move is: steps done and planned, the steps of a full ramp, the cruise rate (micro steps).
struct MoveProgress {
    std::uint32_t done, total, ramp, cruise_hz;
};
/// After the ramp SG_RESULT gets this time to settle at the cruise rate.
inline constexpr std::uint32_t stall_stop_settle_ms = 200;

/// A stall on DIAG counts now: the stall stop is on and the move cruises at moveMinFs or faster - not
/// while it accelerates or brakes, where SG_RESULT is low without a stall (a move too short to reach
/// the cruise rate is never watched).
[[nodiscard]] constexpr bool stall_stop_watches(const wsp::Limits& l, const MoveProgress& m, std::uint16_t microsteps) noexcept {
    if (!l.stallStop || std::uint64_t{m.cruise_hz} < std::uint64_t{l.moveMinFs} * microsteps) return false;
    const std::uint64_t settled = std::uint64_t{m.ramp} + std::uint64_t{m.cruise_hz} * stall_stop_settle_ms / 1000u;
    return m.done >= settled && std::uint64_t{m.done} + m.ramp < m.total;
}

}  // namespace fcu::steppers
