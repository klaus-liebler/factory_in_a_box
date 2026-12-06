// The weighing transmitter WT-40 (docs/waegetransmitter.md): from the A/D raw value of load cell A
// (HX711) to gross/net weight, status word, zero/tare, calibration, filter, stability, setpoints and
// analog output - the behaviour of an industrial DIN-rail weighing transmitter (modelled on the publicly
// documented Laumas TLB4). Pure logic without hardware or registers: weighing.cpp connects it to the
// register map (block 400..499) and the I/O cycle, tests/host/weighing_transmitter_test.cpp runs it
// against the scenarios of web/src/workspaces/scale/wt-scenarios.txt.
//
// The offline simulator in the web UI runs a TypeScript twin of this class
// (web/src/workspaces/scale/wt-core.ts): the same scenarios check both - keep them in step.
//
// All weights inside are in the transmitter's unit (g or kg) as double; the registers carry integers
// without the decimal point: value = weight * 10^decimals(division).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <type_traits>

namespace fcu::weighing {

/// 1 mV/V at the HX711's gain 128 (input range +-0.5 * AVDD / 128): 2^23 counts per 3.90625 mV/V.
inline constexpr double counts_per_mv_v = 2147483.648;
/// The A/D's end stops (24 bit): a reading this close counts as out of range.
inline constexpr std::int32_t ad_limit = 8'380'000;

/// Division index (as the modelled device: 0 = 100 ... 18 = 0.0001) -> step.
inline constexpr std::array<double, 19> divisions{100, 50, 20, 10, 5, 2, 1, 0.5, 0.2, 0.1, 0.05, 0.02, 0.01, 0.005, 0.002, 0.001, 0.0005, 0.0002, 0.0001};
inline constexpr std::uint16_t div_min = 3, div_max = 12;
/// Settling time of the filter levels in seconds (moving average over this time).
inline constexpr std::array<double, 10> filter_s{0.05, 0.15, 0.26, 0.425, 0.85, 1.7, 2.5, 4.0, 6.0, 7.0};

namespace st {
inline constexpr std::uint16_t cell_error = 1u << 0, ad_error = 1u << 1, max_exceeded = 1u << 2, over110 = 1u << 3, gross_range = 1u << 4,
                               net_range = 1u << 5, gross_neg = 1u << 7, net_neg = 1u << 8, net_mode = 1u << 10, stable = 1u << 11,
                               center_zero = 1u << 12, ref_missing = 1u << 15;
}
namespace ext {
inline constexpr std::uint16_t underload = 1u << 0, hold = 1u << 1, busy = 1u << 2, real_cal = 1u << 3, simulation = 1u << 4, not_stored = 1u << 5;
}
enum class Result : std::uint16_t { ok = 0, busy = 1, no_stability = 2, out_of_range = 3, alarm = 4, cal_rejected = 5, unknown = 6, bad_value = 7, store_failed = 8 };
namespace fault {
inline constexpr std::uint16_t excitation = 1, signal_open = 2, signal_short = 4, reversed = 8;
}
enum class OutType : std::uint16_t { off = 0, weight = 1, stable = 2, alarm = 3, remote = 4 };
enum class InFun : std::uint16_t { none = 0, zero = 1, tare = 2, tare_clear = 3, hold = 4 };

namespace cmd {
inline constexpr std::uint16_t tare = 7, zero = 8, tare_clear = 9, store = 99, cal_zero = 100, cal_real = 101, cal_cancel = 104, preset_tare = 130;
}

/// The settings, as the registers carry them (integers).
struct Config {
    std::uint32_t full_scale = 1000;      ///< whole units
    std::uint32_t sensitivity = 200000;   ///< mV/V * 100000
    std::uint16_t division = 9;           ///< index into divisions
    std::uint16_t unit = 1;               ///< 0 kg, 1 g
    std::uint32_t max_capacity = 10000;   ///< register integer, 0 = full scale
    std::uint16_t filter = 4;             ///< 0..9
    std::uint16_t stab_range = 2;         ///< divisions 1..10
    std::uint16_t stab_time = 10;         ///< 0.1 s, 1..30
    std::uint32_t zero_range = 200;       ///< register integer
    std::uint16_t zero_tracking = 0;      ///< divisions 0..5
    std::uint32_t power_on_zero = 0;      ///< register integer, 0 = off
    std::uint32_t underload = 200;        ///< register integer
    std::array<std::int32_t, 3> setpoint{2000, 5000, 0};
    std::array<std::int32_t, 3> hysteresis{100, 100, 0};
    std::array<std::uint16_t, 3> out_cfg{1, 1, 3};  ///< bits 0..2 type, 4 net, 5 NC, 8..15 delay 0.1 s
    std::uint16_t in_cfg = 1 | (2 << 4);           ///< bits 0..3 input 1, 4..7 input 2
    std::uint16_t analog_cfg = 0;                  ///< bits 0..3 range, 4 net
    std::int32_t analog_zero = 0;                  ///< register integers
    std::int32_t analog_full = 10000;
    bool operator==(const Config&) const = default;
};

struct Calibration {
    std::int32_t zero = 0;   ///< raw counts of the empty scale
    std::int32_t span = 0;   ///< raw counts for the full scale
    bool real = false;       ///< span from a reference weight (else from the sensitivity)
    bool operator==(const Calibration&) const = default;
};

/// JavaScript's Math.round (halves towards +infinity): the TypeScript twin rounds so, the scenarios
/// compare integers.
[[nodiscard]] inline double round_half_up(double x) noexcept { return std::floor(x + 0.5); }

[[nodiscard]] inline std::int32_t theoretical_span(std::uint32_t sensitivity) noexcept {
    return static_cast<std::int32_t>(round_half_up(static_cast<double>(sensitivity) * counts_per_mv_v / 100000.0));
}

/// Decimals of a division (0.5 -> 1, 0.05 -> 2, 5 -> 0).
[[nodiscard]] inline int decimals(std::uint16_t division) noexcept {
    const double d = divisions[division];
    int n = 0;
    while (n < 6 && std::fabs(round_half_up(d * std::pow(10.0, n)) - d * std::pow(10.0, n)) > 1e-9) ++n;
    return n;
}

[[nodiscard]] inline bool valid(const Config& c) noexcept {
    const auto in = [](auto v, long long lo, long long hi) { return static_cast<long long>(v) >= lo && static_cast<long long>(v) <= hi; };
    bool ok = in(c.full_scale, 1, 999999) && in(c.sensitivity, 50000, 700000) && in(c.division, div_min, div_max) && in(c.unit, 0, 1) &&
              in(c.max_capacity, 0, 99'999'999) && in(c.filter, 0, 9) && in(c.stab_range, 1, 10) && in(c.stab_time, 1, 30) &&
              in(c.zero_range, 0, 99'999'999) && in(c.zero_tracking, 0, 5) && in(c.power_on_zero, 0, 99'999'999) && in(c.underload, 0, 99'999'999) &&
              in(c.in_cfg & 15, 0, 4) && in((c.in_cfg >> 4) & 15, 0, 4) && in(c.analog_cfg & 15, 0, 3);
    for (auto o : c.out_cfg) ok = ok && (o & 7) <= 4;
    return ok;
}

struct CycleInput {
    std::int32_t raw = 0;
    bool raw_valid = true;           ///< false: no reading (HX711 silent)
    std::uint16_t faults = 0;        ///< fault bits
    std::uint16_t terminals = 0;     ///< input terminals, bit 0/1
    std::uint16_t remote_outputs = 0;
    std::uint32_t dt_ms = 50;
};

struct CycleOutput {
    std::uint16_t status = 0, ext = 0;
    std::int32_t gross = 0, net = 0;  ///< register integers, signed
    std::int32_t raw = 0;
    std::int32_t signal = 0;          ///< mV/V * 100000
    std::uint16_t outputs = 0;
    std::uint16_t analog = 0;         ///< uA or mV
    std::uint16_t inputs = 0;
    std::int32_t zero_offset = 0, tare = 0;
};

struct CommandRegisters {
    std::int32_t exchange = 0, cal_weight = 0, preset_tare = 0;
};

class WeighingTransmitter {
public:
    WeighingTransmitter() noexcept : cal_{.zero = 0, .span = theoretical_span(cfg_.sensitivity), .real = false} {}
    WeighingTransmitter(const Config& c, const Calibration& cal) noexcept : cfg_(c), cal_(cal) {}

    [[nodiscard]] const Config& config() const noexcept { return cfg_; }
    [[nodiscard]] const Calibration& calibration() const noexcept { return cal_; }
    [[nodiscard]] const CycleOutput& out() const noexcept { return out_; }
    [[nodiscard]] Result result() const noexcept { return result_; }
    [[nodiscard]] std::int32_t exchange() const noexcept { return exchange_; }
    [[nodiscard]] bool not_stored() const noexcept { return not_stored_; }
    [[nodiscard]] std::uint16_t pending() const noexcept { return pending_; }
    /// A successful command 101 clears WtCalibrationWeight (once; reset by the caller).
    bool cal_weight_cleared = false;

    /// Settings and calibration loaded from the SD card at start (no other state changes).
    void restore(const Config& c, const Calibration& cal) noexcept {
        cfg_ = c;
        cal_ = cal;
        filter_len_ = 0;
    }

    void stored(bool ok) noexcept {
        if (ok) not_stored_ = false;
        else result_ = Result::store_failed;
    }

    /// A new configuration; false: rejected. Full scale or sensitivity changed: the real calibration is
    /// dropped (theoretical span), as the modelled device does.
    bool set_config(const Config& c) noexcept {
        if (!valid(c)) return false;
        const Config old = cfg_;
        cfg_ = c;
        if (old.full_scale != c.full_scale || old.sensitivity != c.sensitivity) {
            cal_ = {.zero = cal_.zero, .span = theoretical_span(c.sensitivity), .real = false};
        }
        if (old.filter != c.filter) filter_len_ = 0;
        if (!(old == c)) not_stored_ = true;
        return true;
    }

    void command(std::uint16_t code, const CommandRegisters& r) noexcept {
        exchange_ = r.exchange;
        const bool alarm = (out_.status & (st::cell_error | st::ad_error)) != 0;
        switch (code) {
            case cmd::tare:
            case cmd::zero:
            case cmd::cal_zero:
            case cmd::cal_real:
                if (alarm) {
                    result_ = Result::alarm;
                    return;
                }
                pending_ = code;
                pending_ms_ = 0;
                cal_weight_ = r.cal_weight;
                result_ = Result::busy;
                return;
            case cmd::tare_clear:
                tare_ = 0;
                net_mode_ = false;
                result_ = Result::ok;
                return;
            case cmd::preset_tare:
                tare_ = to_units(r.preset_tare);
                net_mode_ = tare_ != 0;
                result_ = Result::ok;
                return;
            case cmd::cal_cancel:
                cal_ = {.zero = cal_.zero, .span = theoretical_span(cfg_.sensitivity), .real = false};
                not_stored_ = true;
                result_ = Result::ok;
                return;
            case cmd::store:
                result_ = Result::ok;
                not_stored_ = false;  // the caller persists and reports a failure with stored(false)
                return;
            default:
                break;
        }
        if (code >= 6501 && code <= 6582) {
            exchange_command(code);
            return;
        }
        result_ = Result::unknown;
    }

    const CycleOutput& cycle(const CycleInput& in) noexcept {
        const Config& c = cfg_;
        const double dt = static_cast<double>(in.dt_ms) / 1000.0;
        std::uint16_t status = 0, ex = 0;
        // ---- signal and faults
        double raw = in.raw;
        if (in.raw_valid) {
            if (in.faults & fault::signal_short) raw = round_half_up(raw * 0.0005);
            if (in.faults & fault::reversed) raw = -raw;
            if (in.faults & fault::signal_open) raw = 8'388'607;
            if (in.faults & fault::excitation) raw = round_half_up(raw * 0.001);
        } else {
            raw = 0;
        }
        if (in.faults & fault::excitation) status |= st::cell_error | st::ref_missing;
        if (!in.raw_valid || std::fabs(raw) >= ad_limit) status |= st::ad_error;

        // ---- filter
        const std::size_t want = static_cast<std::size_t>(
            std::clamp(round_half_up(filter_s[c.filter] / std::max(dt, 0.001)), 1.0, static_cast<double>(ring_size)));
        if (filter_len_ != want) {
            filter_len_ = want;
            ring_n_ = 0;
            ring_pos_ = 0;
        }
        ring_[ring_pos_] = raw;
        ring_pos_ = (ring_pos_ + 1) % filter_len_;
        ring_n_ = std::min(ring_n_ + 1, filter_len_);
        double sum = 0;
        for (std::size_t i = 0; i < ring_n_; ++i) sum += ring_[i];
        filtered_ = sum / static_cast<double>(ring_n_);

        // ---- weight
        const double span = cal_.span != 0 ? cal_.span : 1;
        gross_ = (filtered_ - cal_.zero) * c.full_scale / span - zero_offset_;
        const double div = divisions[c.division];
        const double gross_r = round_half_up(gross_ / div) * div;

        // ---- stability
        stab_[stab_pos_] = gross_;
        stab_pos_ = (stab_pos_ + 1) % stab_size;
        stab_n_ = std::min(stab_n_ + 1, stab_size);
        const std::size_t m = static_cast<std::size_t>(
            std::clamp(round_half_up((c.stab_time / 10.0) / std::max(dt, 0.001)) + 1, 2.0, static_cast<double>(stab_size)));
        bool stable = stab_n_ >= m && (status & (st::ad_error | st::cell_error)) == 0;
        if (stable) {
            double lo = stab_[(stab_pos_ + stab_size - 1) % stab_size], hi = lo;
            for (std::size_t k = 1; k <= m; ++k) {
                const double v = stab_[(stab_pos_ + stab_size - k) % stab_size];
                lo = std::min(lo, v);
                hi = std::max(hi, v);
            }
            stable = hi - lo <= c.stab_range * div;
        }

        // ---- limits
        const double max_cap = c.max_capacity > 0 ? to_units(static_cast<std::int32_t>(c.max_capacity)) : static_cast<double>(c.full_scale);
        const bool alarm_base = (status & (st::cell_error | st::ad_error)) != 0;
        if (!alarm_base && gross_r > max_cap + 9 * div) status |= st::max_exceeded;
        if (!alarm_base && gross_r > 1.1 * c.full_scale) status |= st::over110;
        if (!alarm_base && gross_r < -to_units(static_cast<std::int32_t>(c.underload))) ex |= ext::underload;

        // ---- power-on zero
        if (!power_on_done_) {
            power_on_ms_ += in.dt_ms;
            if (c.power_on_zero == 0 || power_on_ms_ > 5000 || alarm_base) {
                power_on_done_ = true;
            } else if (stable) {
                if (std::fabs(gross_) <= to_units(static_cast<std::int32_t>(c.power_on_zero))) {
                    zero_offset_ += gross_;
                    gross_ = 0;
                }
                power_on_done_ = true;
            }
        }

        // ---- inputs
        const std::uint16_t inputs = in.terminals & 3;
        const std::uint16_t rising = inputs & static_cast<std::uint16_t>(~last_terminals_);
        last_terminals_ = inputs;
        bool hold = false;
        for (int n = 0; n < 2; ++n) {
            const auto fun = static_cast<InFun>((c.in_cfg >> (4 * n)) & 15);
            if (fun == InFun::hold && (inputs & (1u << n))) hold = true;
            if (!(rising & (1u << n))) continue;
            const std::uint16_t code = fun == InFun::zero ? cmd::zero : fun == InFun::tare ? cmd::tare : fun == InFun::tare_clear ? cmd::tare_clear : 0;
            if (code) command(code, {.exchange = exchange_, .cal_weight = 0, .preset_tare = 0});
        }

        // ---- pending commands
        if (pending_) {
            if (alarm_base) {
                result_ = Result::alarm;
                pending_ = 0;
            } else if (stable) {
                execute(pending_);
                pending_ = 0;
            } else if ((pending_ms_ += in.dt_ms) > 3000) {
                result_ = Result::no_stability;
                pending_ = 0;
            }
        }

        // ---- zero tracking
        if (c.zero_tracking > 0 && stable && !alarm_base && std::fabs(gross_) <= c.zero_tracking * div && gross_ != 0) {
            const double step = (gross_ > 0 ? 1 : -1) * std::min(std::fabs(gross_), 0.5 * div * dt);
            if (std::fabs(zero_offset_ + step) <= to_units(static_cast<std::int32_t>(c.zero_range))) {
                zero_offset_ += step;
                gross_ -= step;
            }
        }

        // ---- final values
        const double g = round_half_up(gross_ / div) * div;
        const double n = round_half_up((gross_ - tare_) / div) * div;
        std::int32_t g_reg = to_reg(g), n_reg = to_reg(n);
        if (hold) {
            if (!held_) {
                held_ = true;
                held_gross_ = g_reg;
                held_net_ = n_reg;
            }
            g_reg = held_gross_;
            n_reg = held_net_;
            ex |= ext::hold;
        } else {
            held_ = false;
        }
        if (std::abs(g_reg) > 999999) status |= st::gross_range;
        if (std::abs(n_reg) > 999999) status |= st::net_range;
        if (g_reg < 0) status |= st::gross_neg;
        if (n_reg < 0) status |= st::net_neg;
        if (net_mode_) status |= st::net_mode;
        if (stable) status |= st::stable;
        if (std::fabs(gross_) <= 0.25 * div && !alarm_base) status |= st::center_zero;
        if (pending_) ex |= ext::busy;
        if (cal_.real) ex |= ext::real_cal;
        if (not_stored_) ex |= ext::not_stored;
        const bool alarm = alarm_base || (status & st::max_exceeded) != 0 || (ex & ext::underload) != 0;

        // ---- outputs
        std::uint16_t outputs = 0;
        for (std::size_t k = 0; k < 3; ++k) {
            const std::uint16_t oc = c.out_cfg[k];
            const auto type = static_cast<OutType>(oc & 7);
            const bool nc = (oc & 0x20) != 0;
            const std::uint32_t delay_ms = ((oc >> 8) & 0xffu) * 100u;
            const double v = (oc & 0x10) ? n : g;
            const double sp = to_units(c.setpoint[k]), hy = to_units(c.hysteresis[k]);
            bool closed = false;
            if (type == OutType::remote) {
                closed = (in.remote_outputs & (1u << k)) != 0;
            } else if (type == OutType::alarm) {
                closed = !alarm != nc;
            } else if (type == OutType::weight || type == OutType::stable) {
                bool cond = out_cand_[k];
                if (type == OutType::weight || stable) cond = out_state_[k] ? v >= sp - hy : v >= sp;
                if (cond != out_state_[k]) {
                    if (cond != out_cand_[k]) {
                        out_cand_[k] = cond;
                        out_timer_[k] = 0;
                    }
                    out_timer_[k] += in.dt_ms;
                    if (out_timer_[k] >= delay_ms) out_state_[k] = cond;
                } else {
                    out_cand_[k] = cond;
                    out_timer_[k] = 0;
                }
                closed = alarm ? false : out_state_[k] != nc;
            }
            if (closed) outputs |= static_cast<std::uint16_t>(1u << k);
        }

        // ---- analog output
        struct Range { double lo, hi, max, err, min; };
        constexpr std::array<Range, 4> ranges{{{4000, 20000, 20500, 3500, 3800}, {0, 20000, 20500, 0, 0}, {0, 10000, 10250, 0, 0}, {0, 5000, 5125, 0, 0}}};
        const Range& rg = ranges[c.analog_cfg & 3];
        const double av = (c.analog_cfg & 0x10) ? n : g;
        const double a0 = to_units(c.analog_zero), a1 = to_units(c.analog_full);
        double analog = a1 != a0 ? rg.lo + (av - a0) / (a1 - a0) * (rg.hi - rg.lo) : rg.lo;
        analog = alarm ? rg.err : std::clamp(analog, rg.min, rg.max);

        stable_ = stable;
        out_ = {.status = status, .ext = ex, .gross = g_reg, .net = n_reg, .raw = static_cast<std::int32_t>(round_half_up(raw)),
                .signal = static_cast<std::int32_t>(round_half_up(raw / counts_per_mv_v * 100000.0)), .outputs = outputs,
                .analog = static_cast<std::uint16_t>(round_half_up(analog)), .inputs = inputs, .zero_offset = to_reg(zero_offset_), .tare = to_reg(tare_)};
        return out_;
    }

    [[nodiscard]] double filtered_raw() const noexcept { return filtered_; }
    [[nodiscard]] bool stable() const noexcept { return stable_; }

private:
    static constexpr std::size_t ring_size = 160;  ///< 7 s at 50 ms + margin
    static constexpr std::size_t stab_size = 64;

    [[nodiscard]] double scale() const noexcept { return std::pow(10.0, decimals(cfg_.division)); }
    [[nodiscard]] double to_units(std::int32_t v) const noexcept { return v / scale(); }
    [[nodiscard]] std::int32_t to_reg(double w) const noexcept { return static_cast<std::int32_t>(round_half_up(w * scale())); }

    void exchange_command(std::uint16_t code) noexcept {
        const bool write = code % 2 == 1;
        const std::uint16_t key = write ? code : static_cast<std::uint16_t>(code - 1);
        Config c = cfg_;
        auto access = [&](auto& field) {
            if (write) {
                field = static_cast<std::remove_reference_t<decltype(field)>>(key == 6519 ? (exchange_ & 0xff) : exchange_);
                if (exchange_ < 0 || (key != 6519 && static_cast<std::int64_t>(field) != exchange_)) {
                    result_ = Result::bad_value;  // did not fit the field
                    return;
                }
                result_ = set_config(c) ? Result::ok : Result::bad_value;
            } else {
                exchange_ = static_cast<std::int32_t>(field);
                result_ = Result::ok;
            }
        };
        switch (key) {
            case 6501: access(c.full_scale); break;
            case 6503: access(c.sensitivity); break;
            case 6505: access(c.division); break;
            case 6511: access(c.max_capacity); break;
            case 6519: access(c.filter); break;
            case 6521: access(c.power_on_zero); break;
            case 6523: access(c.unit); break;
            case 6529: access(c.zero_range); break;
            case 6531: access(c.zero_tracking); break;
            case 6579: access(c.stab_range); break;
            case 6581: access(c.stab_time); break;
            default: result_ = Result::unknown; break;
        }
    }

    void execute(std::uint16_t code) noexcept {
        const Config& c = cfg_;
        const double div = divisions[c.division];
        const double gross_r = round_half_up(gross_ / div) * div;
        switch (code) {
            case cmd::zero: {
                const double z = zero_offset_ + gross_;
                if (std::fabs(z) > to_units(static_cast<std::int32_t>(c.zero_range))) {
                    result_ = Result::out_of_range;
                    return;
                }
                zero_offset_ = z;
                gross_ = 0;
                result_ = Result::ok;
                return;
            }
            case cmd::tare:
                if (gross_r <= 0 || (out_.status & st::max_exceeded)) {
                    result_ = Result::out_of_range;
                    return;
                }
                tare_ = gross_r;
                net_mode_ = true;
                result_ = Result::ok;
                return;
            case cmd::cal_zero:
                cal_.zero = static_cast<std::int32_t>(round_half_up(filtered_));
                zero_offset_ = 0;
                tare_ = 0;
                net_mode_ = false;
                not_stored_ = true;
                result_ = Result::ok;
                return;
            case cmd::cal_real: {
                const double w = to_units(cal_weight_);
                const double delta = filtered_ - cal_.zero;
                // at least 1 % of the full scale and 1000 counts (about 0.5 uV/V): else the span is noise
                if (w < 0.01 * c.full_scale || delta < 1000) {
                    result_ = Result::cal_rejected;
                    return;
                }
                cal_ = {.zero = cal_.zero, .span = static_cast<std::int32_t>(round_half_up(delta * c.full_scale / w)), .real = true};
                zero_offset_ = 0;
                tare_ = 0;
                net_mode_ = false;
                not_stored_ = true;
                cal_weight_cleared = true;
                result_ = Result::ok;
                return;
            }
            default:
                return;
        }
    }

    Config cfg_{};
    Calibration cal_{};
    CycleOutput out_{};
    Result result_ = Result::ok;
    bool not_stored_ = false;
    double zero_offset_ = 0, tare_ = 0;
    bool net_mode_ = false;

    std::array<double, ring_size> ring_{};
    std::size_t ring_n_ = 0, ring_pos_ = 0, filter_len_ = 0;
    std::array<double, stab_size> stab_{};
    std::size_t stab_n_ = 0, stab_pos_ = 0;
    double filtered_ = 0, gross_ = 0;
    bool stable_ = false;
    std::uint16_t pending_ = 0;
    std::uint32_t pending_ms_ = 0;
    std::int32_t cal_weight_ = 0;
    std::int32_t exchange_ = 0;
    std::uint16_t last_terminals_ = 0;
    std::array<bool, 3> out_state_{}, out_cand_{};
    std::array<std::uint32_t, 3> out_timer_{};
    bool power_on_done_ = false;
    std::uint32_t power_on_ms_ = 0;
    bool held_ = false;
    std::int32_t held_gross_ = 0, held_net_ = 0;
};

}  // namespace fcu::weighing
