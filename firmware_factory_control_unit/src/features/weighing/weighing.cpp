// The weighing transmitter WT-40 in the register map (see weighing.hpp, weighing_transmitter.hpp).
#include "weighing/weighing.hpp"

#include <array>
#include <cstddef>
#include <cstring>
#include <span>

#include "rtos/log/log.hpp"
#include "storage.hpp"
#include "system.hpp"
#include "weighing/weighing_transmitter.hpp"

namespace fcu::weighing {
namespace {

namespace rm = register_map;
using rtos::fs::OpenMode;
using rtos::fs::Path;

constexpr std::uint16_t firmware_version = 100;  ///< 1.00
constexpr std::uint16_t instrument_type = 40;    ///< WT-40
constexpr Path directory = "/WT";
constexpr Path file = "/WT/WT40.BIN";
constexpr Path file_tmp = "/WT/WT40.TMP";
constexpr std::uint32_t file_magic = 0x3034'5457;  ///< "WT40"
constexpr std::uint16_t file_layout = 1;           ///< bump when Config/Calibration change

/// The file: settings and calibration, with a checksum (a torn or foreign file is ignored).
struct Stored {
    std::uint32_t magic;
    std::uint16_t layout;
    std::uint16_t size;
    Config config;
    Calibration calibration;
    std::uint32_t sum;
};

/// Zeroed first: the checksum runs over the padding bytes too.
Stored make_stored(const Config& c, const Calibration& cal) noexcept {
    Stored s;
    std::memset(static_cast<void*>(&s), 0, sizeof s);
    s.magic = file_magic;
    s.layout = file_layout;
    s.size = sizeof(Stored);
    s.config = c;
    s.calibration = cal;
    return s;
}

WeighingTransmitter wt;
Config written{};              ///< the settings as last written into the registers
Calibration last_cal{};        ///< to store a changed calibration
std::uint32_t last_now = 0;

std::uint32_t checksum(const Stored& s) noexcept {
    const auto* p = reinterpret_cast<const std::uint8_t*>(&s);
    std::uint32_t h = 2166136261u;  // FNV-1a over everything before `sum`
    for (std::size_t i = 0; i < offsetof(Stored, sum); ++i) h = (h ^ p[i]) * 16777619u;
    return h;
}

bool store() noexcept {
    storage::Volume* v = storage::volume();
    if (v == nullptr) {
        RTOS_LOG_ERROR("weighing: no SD card, settings not stored");
        return false;
    }
    if (auto r = storage::ensure_directory(*v, directory); !r) {
        storage::failed("weighing", r.error());
        return false;
    }
    Stored s = make_stored(wt.config(), wt.calibration());
    s.sum = checksum(s);
    {
        auto f = v->open(file_tmp, rtos::fs::replace);
        if (!f) {
            storage::failed("weighing", f.error());
            return false;
        }
        const auto bytes = std::span(reinterpret_cast<const std::uint8_t*>(&s), sizeof s);
        if (auto n = f->write(bytes); !n || *n != bytes.size()) {
            if (!n) storage::failed("weighing", n.error());
            return false;
        }
        if (auto r = f->close(); !r) {
            storage::failed("weighing", r.error());
            return false;
        }
    }
    (void)v->remove(file);  // rename does not replace
    if (auto r = v->rename(file_tmp, file).and_then([v] { return v->sync(); }); !r) {
        storage::failed("weighing", r.error());
        return false;
    }
    RTOS_LOG_INFO("weighing: settings and calibration stored on the %s", storage::medium);
    return true;
}

bool load(Stored& s) noexcept {
    storage::Volume* v = storage::volume();
    if (v == nullptr) return false;
    auto f = v->open(file, OpenMode::read);
    if (!f) {
        storage::failed("weighing", f.error());  // NotFound: never stored, the volume is fine
        return false;
    }
    auto bytes = std::span(reinterpret_cast<std::uint8_t*>(&s), sizeof s);
    auto n = f->read(bytes);
    if (!n || *n != sizeof s || s.magic != file_magic || s.layout != file_layout || s.size != sizeof s || s.sum != checksum(s) || !valid(s.config)) {
        RTOS_LOG_ERROR("weighing: %s ignored (other layout or damaged), defaults", "/WT/WT40.BIN");
        return false;
    }
    return true;
}

Config from_registers() noexcept {
    Config c = wt.config();
    c.full_scale = rm::wt_full_scale(registers);
    c.sensitivity = rm::wt_sensitivity(registers);
    c.division = rm::wt_division(registers);
    c.unit = rm::wt_unit(registers);
    c.max_capacity = rm::wt_max_capacity(registers);
    c.filter = rm::wt_filter(registers);
    c.stab_range = rm::wt_stability_range(registers);
    c.stab_time = rm::wt_stability_time(registers);
    c.zero_range = rm::wt_zero_range(registers);
    c.zero_tracking = rm::wt_zero_tracking(registers);
    c.power_on_zero = rm::wt_power_on_zero(registers);
    c.underload = rm::wt_underload(registers);
    c.setpoint = {rm::wt_setpoint1(registers), rm::wt_setpoint2(registers), rm::wt_setpoint3(registers)};
    c.hysteresis = {rm::wt_hysteresis1(registers), rm::wt_hysteresis2(registers), rm::wt_hysteresis3(registers)};
    c.out_cfg = {rm::wt_output1_config(registers), rm::wt_output2_config(registers), rm::wt_output3_config(registers)};
    c.in_cfg = rm::wt_input_config(registers);
    c.analog_cfg = rm::wt_analog_config(registers);
    c.analog_zero = rm::wt_analog_zero(registers);
    c.analog_full = rm::wt_analog_full_scale(registers);
    return c;
}

void to_registers(const Config& c) noexcept {
    rm::set_wt_full_scale(registers, c.full_scale);
    rm::set_wt_sensitivity(registers, c.sensitivity);
    rm::set_wt_division(registers, c.division);
    rm::set_wt_unit(registers, c.unit);
    rm::set_wt_max_capacity(registers, c.max_capacity);
    rm::set_wt_filter(registers, c.filter);
    rm::set_wt_stability_range(registers, c.stab_range);
    rm::set_wt_stability_time(registers, c.stab_time);
    rm::set_wt_zero_range(registers, c.zero_range);
    rm::set_wt_zero_tracking(registers, c.zero_tracking);
    rm::set_wt_power_on_zero(registers, c.power_on_zero);
    rm::set_wt_underload(registers, c.underload);
    rm::set_wt_setpoint1(registers, c.setpoint[0]);
    rm::set_wt_setpoint2(registers, c.setpoint[1]);
    rm::set_wt_setpoint3(registers, c.setpoint[2]);
    rm::set_wt_hysteresis1(registers, c.hysteresis[0]);
    rm::set_wt_hysteresis2(registers, c.hysteresis[1]);
    rm::set_wt_hysteresis3(registers, c.hysteresis[2]);
    rm::set_wt_output1_config(registers, c.out_cfg[0]);
    rm::set_wt_output2_config(registers, c.out_cfg[1]);
    rm::set_wt_output3_config(registers, c.out_cfg[2]);
    rm::set_wt_input_config(registers, c.in_cfg);
    rm::set_wt_analog_config(registers, c.analog_cfg);
    rm::set_wt_analog_zero(registers, c.analog_zero);
    rm::set_wt_analog_full_scale(registers, c.analog_full);
    written = c;
}

std::uint32_t magnitude(std::int32_t v) noexcept { return v < 0 ? static_cast<std::uint32_t>(-static_cast<std::int64_t>(v)) : static_cast<std::uint32_t>(v); }

}  // namespace

void setup() noexcept {
    rm::set_wt_firmware_version(registers, firmware_version);
    rm::set_wt_instrument_type(registers, instrument_type);
    rm::set_wt_program_type(registers, 0);
    Stored s = make_stored({}, {});
    if (load(s)) {
        wt.restore(s.config, s.calibration);
        RTOS_LOG_INFO("weighing: settings and calibration loaded (%s)", s.calibration.real ? "calibrated with a weight" : "theoretical");
    }
    to_registers(wt.config());
    last_cal = wt.calibration();
}

void cycle(std::uint32_t now) noexcept {
    const std::uint32_t dt = last_now == 0 ? 50 : now - last_now;
    last_now = now;

    // settings written from outside (Modbus, OPC UA, web UI, PLC): taken over if valid, else restored
    if (const Config c = from_registers(); !(c == written)) {
        if (!wt.set_config(c)) RTOS_LOG_WARN("weighing: invalid setting written, restored");
        to_registers(wt.config());
    }

    // the command register
    if (const std::uint16_t code = rm::wt_command(registers); code != 0) {
        rm::set_wt_command(registers, 0);
        wt.command(code, {.exchange = rm::wt_exchange(registers), .cal_weight = rm::wt_calibration_weight(registers),
                          .preset_tare = rm::wt_preset_tare(registers)});
        if (code == cmd::store) wt.stored(store());
        if (code >= 6501 && code <= 6582) {
            rm::set_wt_exchange(registers, wt.exchange());
            to_registers(wt.config());
        }
    }

    // the signal: load cell A or the simulated value, then the transmitter
    const bool simulated = rm::wt_signal_source(registers) == 1;
    const CycleInput in{.raw = simulated ? rm::wt_simulated_raw(registers) : rm::scale_a_weight(registers),
                        .raw_valid = simulated || rm::scale_a_status(registers) == 0,
                        .faults = rm::wt_fault_simulation(registers),
                        .terminals = rm::wt_input_terminals(registers),
                        .remote_outputs = rm::wt_outputs(registers),
                        .dt_ms = dt};
    const CycleOutput& o = wt.cycle(in);

    // a calibration changed: stored at once (as the modelled device keeps it in its EEPROM)
    if (!(wt.calibration() == last_cal)) {
        last_cal = wt.calibration();
        wt.stored(store());
    }
    if (wt.cal_weight_cleared) {
        wt.cal_weight_cleared = false;
        rm::set_wt_calibration_weight(registers, 0);
    }

    rm::set_wt_status(registers, o.status);
    rm::set_wt_ext_status(registers, static_cast<std::uint16_t>(o.ext | (simulated ? ext::simulation : 0)));
    rm::set_wt_gross_weight(registers, magnitude(o.gross));
    rm::set_wt_net_weight(registers, magnitude(o.net));
    rm::set_wt_divisions_units(registers, static_cast<std::uint16_t>((wt.config().unit << 8) | wt.config().division));
    rm::set_wt_inputs(registers, o.inputs);
    rm::set_wt_outputs(registers, o.outputs);
    rm::set_wt_command_result(registers, static_cast<std::uint16_t>(wt.result()));
    rm::set_wt_raw_counts(registers, o.raw);
    rm::set_wt_signal(registers, o.signal);
    rm::set_wt_calibration_zero(registers, wt.calibration().zero);
    rm::set_wt_calibration_span(registers, wt.calibration().span);
    rm::set_wt_analog_value(registers, o.analog);
    rm::set_wt_gross_signed(registers, o.gross);
    rm::set_wt_net_signed(registers, o.net);
    rm::set_wt_zero_offset(registers, o.zero_offset);
    rm::set_wt_tare(registers, o.tare);
}

}  // namespace fcu::weighing
