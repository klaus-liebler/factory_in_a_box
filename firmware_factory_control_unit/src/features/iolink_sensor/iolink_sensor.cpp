// The simulated IO-Link light barrier in the register map (see iolink_sensor.hpp).
#include "iolink_sensor/iolink_sensor.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <span>

#include "iolink_sensor/model.hpp"
#include "settings_store.hpp"
#include "system.hpp"

namespace fcu::iolink_sensor {
namespace {

namespace rm = register_map;
namespace hr = register_map::holding;
namespace ir = register_map::input;

Sensor sensor;       // the device: simulated belt, ISDU, events, the web workspace
Sensor real_sensor;  // the same device with the real light barrier 1 in its beam (mixed mode)
std::uint32_t last_ms = 0;

// ---- non-volatile memory (settings_store.hpp): saved once nothing changed for save_delay_ms (teach, knob
//      and parameter writes come in quick succession, every save costs flash); static, not on the stack
constexpr rtos::storage::NvsKey<Stored> stored_key{"iolsens.params"};  // default: layout 0, nothing stored
constexpr std::uint32_t save_delay_ms = 2000;
Stored now_state{}, last_state{};  // I/O thread
bool save_waiting = false;         // I/O thread
std::uint32_t changed_ms = 0;      // I/O thread
Stored staged{};                   // the copy the log thread writes: under the kernel lock
std::atomic<bool> save_pending{false};

void persist(std::uint32_t now) noexcept {
    sensor.stored(now_state);
    if (!(now_state == last_state)) {
        last_state = now_state;
        changed_ms = now;
        save_waiting = true;
    }
    if (save_waiting && now - changed_ms >= save_delay_ms) {
        save_waiting = false;
        {
            const Kernel::Lock lock;
            staged = last_state;
        }
        save_pending = true;  // the log thread writes (store_pending_changes)
    }
}

bool real_lb1 = false;  // light barrier 1 as io.cpp read it (1 = interrupted)

/// The pin's level at the FCU input (NPN input with pull-up, register 1 = pin at 0 V): PNP never pulls
/// it down, NPN when active, push-pull when inactive.
bool pin_low(bool active, std::uint8_t out_type) noexcept {
    switch (out_type) {
        case 2: return active;
        case 3: return !active;
        default: return false;
    }
}

/// What the FCU's light barrier input reads from Q1 of `s` (1 = interrupted). DI mode: pin 4 at the NPN
/// input, 1 when the pin is at 0 V (push-pull from the factory, light switching: the free beam drives
/// 24 V). IO-Link mode: the master passes on the process data bit Q1 the same way (Q1 active = beam free
/// with light switching); without communication, or with the device unpowered, 0 like an open NPN input.
bool input_from_q1(const Sensor& s) noexcept {
    const Port& port = s.port();
    if (port.mode == 1 && s.powered()) return pin_low(s.q1(), s.params().out_type);
    if (port.mode == 3 && s.comm_ok()) return !s.q1();
    return false;
}

/// The longest step at once: after a stall of the I/O thread the model does not catch up for seconds.
constexpr std::uint32_t max_step_ms = 200;

// ---- the parameter registers: each one is an element of an index (written through ISDU, as a PLC
//      would do it through the master), the registers show the device's values.
struct ParamReg {
    std::uint16_t address;
    std::uint16_t index;
    std::uint8_t subindex;
    std::uint8_t bytes;
};
constexpr ParamReg param_regs[] = {
    {hr::iol_sp1, 60, 1, 2},          {hr::iol_sp2, 60, 2, 2},         {hr::iol_logic1, 61, 1, 1},
    {hr::iol_mode1, 61, 2, 1},        {hr::iol_hyst1, 61, 3, 2},       {hr::iol_sp1_b, 62, 1, 2},
    {hr::iol_sp2_b, 62, 2, 2},        {hr::iol_logic2, 63, 1, 1},      {hr::iol_mode2, 63, 2, 1},
    {hr::iol_hyst2, 63, 3, 2},        {hr::iol_teach_mode, 80, 0, 1},  {hr::iol_timer_mode, 1085, 0, 1},
    {hr::iol_time1, 1087, 0, 2},      {hr::iol_time2, 1088, 0, 2},     {hr::iol_pin2_config, 121, 0, 1},
    {hr::iol_out_type, 91, 0, 1},     {hr::iol_out_type2, 92, 0, 1},   {hr::iol_qor_warn, 179, 0, 1},
    {hr::iol_access_locks, 12, 0, 2}, {hr::iol_find_me, 204, 0, 1},    {hr::iol_sender_off, 97, 0, 1},
    {hr::iol_teach_channel, 58, 0, 1},
};

std::uint16_t param_value(const Params& p, std::uint16_t address) noexcept {
    switch (address) {
        case hr::iol_sp1: return p.sp1;
        case hr::iol_sp2: return p.sp2;
        case hr::iol_logic1: return p.logic1;
        case hr::iol_mode1: return p.mode1;
        case hr::iol_hyst1: return p.hyst1;
        case hr::iol_sp1_b: return p.sp1b;
        case hr::iol_sp2_b: return p.sp2b;
        case hr::iol_logic2: return p.logic2;
        case hr::iol_mode2: return p.mode2;
        case hr::iol_hyst2: return p.hyst2;
        case hr::iol_teach_mode: return p.teach_mode;
        case hr::iol_timer_mode: return p.timer_mode;
        case hr::iol_time1: return p.time1;
        case hr::iol_time2: return p.time2;
        case hr::iol_pin2_config: return p.pin2_cfg;
        case hr::iol_out_type: return p.out_type;
        case hr::iol_out_type2: return p.out_type2;
        case hr::iol_qor_warn: return p.qor_warn;
        case hr::iol_access_locks:
            return static_cast<std::uint16_t>((p.lock_param ? 1u : 0u) | (p.lock_ds ? 2u : 0u) | (p.lock_ui ? 8u : 0u));
        case hr::iol_find_me: return p.find_me;
        case hr::iol_sender_off: return p.sender_off;
        case hr::iol_teach_channel: return p.teach_ch;
        default: return 0;
    }
}

/// What the registers showed after the last cycle: a difference is a write since then.
std::array<std::uint16_t, std::size(param_regs)> shown{};
std::uint16_t shown_port_mode = 3, shown_validation = 1, shown_ds_mode = 1, shown_faults = 0, shown_ui = 2;

void result(std::uint16_t code) noexcept { rm::set_iol_command_result(registers, code); }

void params_written() noexcept {
    for (std::size_t i = 0; i < std::size(param_regs); ++i) {
        const auto& r = param_regs[i];
        const std::uint16_t v = registers.holding(r.address);
        if (v == shown[i]) continue;
        std::array<std::uint8_t, 2> b{};
        std::span<const std::uint8_t> data;
        if (r.bytes == 2) {
            b = {static_cast<std::uint8_t>(v >> 8), static_cast<std::uint8_t>(v)};
            data = b;
        } else {
            if (v > 0xFF) {
                result(isdu_error::range);
                continue;
            }
            b[0] = static_cast<std::uint8_t>(v);
            data = std::span(b).first(1);
        }
        result(sensor.isdu_write(r.index, r.subindex, data));  // refused: the register shows the old value again
    }
}

void isdu_mailbox() noexcept {
    const std::uint16_t control = rm::iol_isdu_control(registers);
    const bool read = (control & 0x0100) != 0, write = (control & 0x0200) != 0;
    if ((control & 0x8000) != 0 || (!read && !write)) return;
    const std::uint16_t index = rm::iol_isdu_index(registers);
    const auto sub = static_cast<std::uint8_t>(rm::iol_isdu_subindex(registers));
    std::array<std::uint8_t, 32> data{};
    for (std::size_t i = 0; i < 16; ++i) {
        const std::uint16_t w = registers.holding(static_cast<std::uint16_t>(hr::iol_isdu_data0 + i));
        data[2 * i] = static_cast<std::uint8_t>(w >> 8);
        data[2 * i + 1] = static_cast<std::uint8_t>(w);
    }
    std::uint16_t error = 0;
    std::size_t length = 0;
    if (write) {
        length = std::min<std::size_t>(control & 0xFF, data.size());
        error = sensor.isdu_write(index, sub, std::span(data).first(length));
        length = 0;
    } else {
        std::array<std::uint8_t, isdu_max> out{};
        const IsduRead r = sensor.isdu_read(index, sub, out);
        error = r.error;
        if (error == isdu_error::ok && r.length > data.size()) error = isdu_error::too_long;  // > 32 bytes: not here
        if (error == isdu_error::ok) {
            length = r.length;
            data = {};
            std::copy_n(out.begin(), length, data.begin());
            for (std::size_t i = 0; i < 16; ++i)
                registers.set_holding(static_cast<std::uint16_t>(hr::iol_isdu_data0 + i),
                                      static_cast<std::uint16_t>((data[2 * i] << 8) | data[2 * i + 1]));
        }
    }
    rm::set_iol_isdu_status(registers, error);
    rm::set_iol_isdu_control(registers, static_cast<std::uint16_t>(0x8000u | (error != 0 ? 0x4000u : 0u) | length));
}

void port_written() noexcept {
    const std::uint16_t mode = rm::iol_port_mode(registers), validation = rm::iol_port_validation(registers),
                        ds_mode = rm::iol_port_ds_mode(registers);
    if (mode != shown_port_mode || validation != shown_validation || ds_mode != shown_ds_mode) {
        if ((mode == 0 || mode == 1 || mode == 3) && validation <= 2 && ds_mode <= 2) {
            sensor.set_port(static_cast<std::uint8_t>(mode), static_cast<std::uint8_t>(validation),
                            static_cast<std::uint8_t>(ds_mode));
            result(isdu_error::ok);
        } else {
            result(isdu_error::range);
        }
    }
    switch (rm::iol_port_action(registers)) {
        case 0: break;
        case 1: sensor.adopt_device(); break;
        case 2: sensor.clear_ds(); break;
        case 3: sensor.swap_device(false); break;
        case 4: sensor.swap_device(true); break;
        default: result(isdu_error::range); break;
    }
    rm::set_iol_port_action(registers, 0);
}

void scene_written() noexcept {
    Scene& sc = sensor.scene();
    sc.speed_from_conveyor = rm::iol_scene_speed_source(registers) == 1;
    sc.conveyor_pwm = rm::conveyor_pwm(registers);
    sc.speed = static_cast<float>(std::min<std::uint16_t>(rm::iol_scene_speed(registers), 500));
    sc.objects_mode = static_cast<std::uint8_t>(std::min<std::uint16_t>(rm::iol_scene_objects(registers), 6));
    sc.gap = static_cast<float>(std::clamp<std::uint16_t>(rm::iol_scene_gap(registers), 10, 1000));
    sc.beam_h = static_cast<float>(std::clamp<std::uint16_t>(rm::iol_scene_beam_height(registers), 2, 40));
    sc.dist = static_cast<float>(std::clamp<std::uint16_t>(rm::iol_scene_distance(registers), 50, 4000)) / 1000.0f;
    sc.align = static_cast<float>(std::min<std::uint16_t>(rm::iol_scene_align(registers), 150)) / 10.0f;
    sc.dirt_rate = static_cast<float>(std::min<std::uint16_t>(rm::iol_scene_dirt_rate(registers), 100));
    sc.hold = static_cast<ObjectType>(std::min<std::uint16_t>(rm::iol_scene_hold(registers), object_type_count));
    sc.run = rm::iol_scene_run(registers) != 0;
    // light barrier 1 as io.cpp read it this cycle (before show() may replace it): the object for the
    // mixed evaluation; with source 0 it also interrupts the simulated beam (the 3D view shows it)
    real_lb1 = rm::lightbarrier1(registers) != 0;
    sc.real_object = rm::iol_lightbarrier1_source(registers) == 0 && real_lb1;

    const std::uint16_t faults = rm::iol_scene_faults(registers);
    for (int i = 0; i < 3; ++i) {
        const std::uint16_t bit = static_cast<std::uint16_t>(1u << i);
        if ((faults & bit) != (shown_faults & bit)) sensor.set_fault(i, (faults & bit) != 0);
    }
    shown_faults = faults;
    switch (rm::iol_scene_action(registers)) {
        case 1: sensor.clean(); break;
        case 2: sensor.add_object(sc.objects_mode >= 1 && sc.objects_mode <= 5 ? static_cast<ObjectType>(sc.objects_mode)
                                                                               : ObjectType::wood);
            break;
        default: break;
    }
    rm::set_iol_scene_action(registers, 0);

    const std::uint16_t ui = rm::iol_local_ui(registers);
    if ((ui & 3u) != (shown_ui & 3u)) sensor.set_knob(static_cast<std::uint8_t>(ui & 3u));
    sensor.button((ui & 4u) != 0);
}


void show() noexcept {
    const Params& p = sensor.params();
    for (std::size_t i = 0; i < std::size(param_regs); ++i) {
        shown[i] = param_value(p, param_regs[i].address);
        registers.set_holding(param_regs[i].address, shown[i]);
    }
    const Port& port = sensor.port();
    shown_port_mode = port.mode;
    shown_validation = port.validation;
    shown_ds_mode = port.ds_mode;
    rm::set_iol_port_mode(registers, port.mode);
    rm::set_iol_port_validation(registers, port.validation);
    rm::set_iol_port_ds_mode(registers, port.ds_mode);
    shown_ui = static_cast<std::uint16_t>(sensor.knob() | (rm::iol_local_ui(registers) & 4u));
    rm::set_iol_local_ui(registers, shown_ui);

    const bool comm = sensor.comm_ok();
    rm::set_iol_pd_in(registers, comm ? sensor.pd_word() : 0);
    rm::set_iol_level(registers, static_cast<std::uint16_t>(sensor.level() + 0.5f));
    rm::set_iol_quality_of_run(registers, sensor.qor_centi());
    rm::set_iol_device_status(registers, sensor.device_status());
    rm::set_iol_teach_result(registers, sensor.teach_result());
    rm::set_iol_quality_of_teach(registers, sensor.qot1());
    const auto active = sensor.active_events();
    rm::set_iol_event1(registers, active.size() > 0 ? active[0] : 0);
    rm::set_iol_event2(registers, active.size() > 1 ? active[1] : 0);
    rm::set_iol_event3(registers, active.size() > 2 ? active[2] : 0);
    const std::uint32_t seq = sensor.event_seq();
    rm::set_iol_event_counter(registers, static_cast<std::uint16_t>(seq));
    auto mode_of = [](const Event& e) {
        return static_cast<std::uint16_t>(static_cast<unsigned>(e.mode) | (e.master ? 0x100u : 0u));
    };
    for (std::uint32_t k = 0; k < 8; ++k) {
        const bool have = k < seq;
        const Event e = have ? sensor.event(seq - 1 - k) : Event{};
        registers.set_input(static_cast<std::uint16_t>(ir::iol_history0_code + 2 * k), have ? e.code : 0);
        registers.set_input(static_cast<std::uint16_t>(ir::iol_history0_code + 2 * k + 1), have ? mode_of(e) : 0);
        if (k == 0) {
            rm::set_iol_last_event_code(registers, have ? e.code : 0);
            rm::set_iol_last_event_mode(registers, have ? mode_of(e) : 0);
        }
    }
    rm::set_iol_teach_flash(registers, static_cast<std::uint16_t>(sensor.flash()));
    rm::set_iol_switch_count(registers, sensor.switch_count());
    rm::set_iol_operating_hours(registers, sensor.hours_total());
    rm::set_iol_port_state(registers, static_cast<std::uint16_t>(static_cast<unsigned>(port.state) |
                                                                 (port.ds_valid ? 0x100u : 0u) |
                                                                 (sensor.plugged_device_id() != device_id ? 0x200u : 0u)));
    rm::set_iol_temperature(registers, static_cast<std::int16_t>(sensor.temperature() + 0.5f));

    // the 4 objects nearest to the beam (the held one first)
    const Scene& sc = sensor.scene();
    std::array<std::uint16_t, 4> kind{};
    std::array<std::int16_t, 4> pos{};
    std::size_t n = 0;
    if (sc.hold != ObjectType::none) kind[n++] = static_cast<std::uint16_t>((static_cast<unsigned>(sc.hold) | 0x80u) << 8);
    std::array<std::size_t, Scene::max_objects> order{};
    for (std::size_t i = 0; i < sc.object_count; ++i) order[i] = i;
    auto dist = [&](std::size_t i) { return std::abs(sc.objects[i].x - beam_x); };
    std::sort(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(sc.object_count),
              [&](std::size_t a, std::size_t b) { return dist(a) < dist(b); });
    for (std::size_t j = 0; j < sc.object_count && n < kind.size(); ++j, ++n) {
        const Object& o = sc.objects[order[j]];
        kind[n] = static_cast<std::uint16_t>(static_cast<unsigned>(o.type) << 8);
        pos[n] = static_cast<std::int16_t>((o.x - beam_x) * 1000.0f);
    }
    for (std::size_t i = 0; i < kind.size(); ++i) {
        registers.set_input(static_cast<std::uint16_t>(ir::iol_object1 + 2 * i), kind[i]);
        registers.set_input(static_cast<std::uint16_t>(ir::iol_object1 + 2 * i + 1), static_cast<std::uint16_t>(pos[i]));
    }
    rm::set_iol_dirt(registers, static_cast<std::uint16_t>(sc.dirt * 1000.0f + 0.5f));
    rm::set_iol_serial(registers, static_cast<std::uint16_t>(sensor.serial() % 10000u));
    rm::set_iol_belt_speed(registers, static_cast<std::uint16_t>(sensor.belt_speed() * 1000.0f + 0.5f));

    // light barrier 1: three views, and IolLightbarrier1Source picks the one in register 180
    const bool mixed = input_from_q1(real_sensor), simulated = input_from_q1(sensor);
    rm::set_iol_lb1_mixed(registers, mixed ? 1 : 0);
    rm::set_iol_lb1_simulated(registers, simulated ? 1 : 0);
    switch (rm::iol_lightbarrier1_source(registers)) {
        case 1: rm::set_lightbarrier1(registers, simulated ? 1 : 0); break;
        case 2: rm::set_lightbarrier1(registers, mixed ? 1 : 0); break;
        default: break;  // 0: the real input as io.cpp read it
    }
}

}  // namespace

void setup() noexcept {
    sensor.reset(0x5EED0000u ^ kernel.now());
    if (sensor.restore(settings::get(stored_key))) {
        RTOS_LOG_INFO("iolink_sensor: parameters loaded");
    }
    sensor.stored(last_state);  // loaded or from the factory: nothing to save yet
    real_sensor.reset(0x5EED0001u ^ kernel.now());
    real_sensor.mirror(sensor);
    last_ms = kernel.now();
    rm::set_iol_scene_speed_source(registers, 0);
    rm::set_iol_scene_speed(registers, 60);
    rm::set_iol_scene_objects(registers, 1);
    rm::set_iol_scene_gap(registers, 90);
    rm::set_iol_scene_beam_height(registers, 15);
    rm::set_iol_scene_distance(registers, 190);
    rm::set_iol_scene_align(registers, 0);
    rm::set_iol_scene_dirt_rate(registers, 0);
    rm::set_iol_scene_hold(registers, 0);
    rm::set_iol_scene_faults(registers, 0);
    rm::set_iol_scene_action(registers, 0);
    rm::set_iol_scene_run(registers, 1);
    rm::set_iol_lightbarrier1_source(registers, 2);  // Klaus 7.12.: the real part through the simulated sensor
    rm::set_iol_local_ui(registers, 2);
    rm::set_iol_isdu_control(registers, 0);
    rm::set_iol_system_command(registers, 0);
    show();
}

void cycle(std::uint32_t now) noexcept {
    scene_written();
    port_written();
    params_written();
    if (const std::uint16_t code = rm::iol_system_command(registers); code != 0) {
        result(code > 0xFF ? isdu_error::range : sensor.command(static_cast<std::uint8_t>(code)));
        rm::set_iol_system_command(registers, 0);
    }
    isdu_mailbox();
    const std::uint32_t ms = std::min(now - last_ms, max_step_ms);
    sensor.step_ms(ms);
    real_sensor.scene().real_object = real_lb1;
    real_sensor.mirror(sensor);
    real_sensor.step_ms(ms);
    last_ms = now;
    show();
    persist(now);
}

void store_pending_changes() noexcept {
    if (!save_pending.exchange(false)) {
        return;
    }
    static Stored copy;
    {
        const Kernel::Lock lock;
        copy = staged;
    }
    if (settings::set(stored_key, copy)) {
        RTOS_LOG_INFO("iolink_sensor: parameters saved");
    } else {
        RTOS_LOG_ERROR("iolink_sensor: parameters could not be written to the flash");
    }
}

}  // namespace fcu::iolink_sensor
