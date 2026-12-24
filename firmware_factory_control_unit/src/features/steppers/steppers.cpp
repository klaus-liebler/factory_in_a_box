// The steppers (see steppers.hpp).
#include "steppers/steppers.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <optional>
#include <type_traits>

#include "device_presence.hpp"
#include "hardware.hpp"
#include "plc.hpp"
#include "rtos/devices/tmc2209.hpp"
#include "settings_store.hpp"
#include "steppers/axis_config.hpp"
#include "steppers/sg_record.hpp"
#include "system.hpp"
#include "web.hpp"

namespace fcu::steppers {
namespace {

namespace chip = board::chip;
namespace dev = rtos::devices;
namespace tm = dev::tmc2209;
namespace rm = register_map;
namespace wst = WsProtocol::stepper;
using chip::gpio::write;

struct KernelClock {
    static std::uint32_t now_ms() noexcept { return kernel.now(); }
    static void sleep_ms(std::uint32_t ms) noexcept { kernel.sleep(ms); }
};
using Tmc = dev::Tmc2209<hw::StepperUart, KernelClock>;
using HomingResult = Tmc::HomingResult;

// TMC2209 x2 on UART5 (single wire with echo, nodes 0b10 and 0b00)
hw::StepperUart uart;

// The firmware keeps the TMC2209 settings (most of these registers cannot be read back), the speed
// profile and the homing of each axis (axis_config.hpp: defaults per axis, saved values in the
// settings store); the test bench reads, changes, saves and resets them.

/// What the log thread is to do with an axis' record (store_pending_changes()).
enum class Pending : std::uint8_t { none, save, erase };
struct Staged {
    Pending action = Pending::none;
    Record record{};
    LimitsRecord limits{};
};
std::array<Staged, axis_count> staged{};  // under the kernel lock
std::atomic<bool> store_pending{false};

void stage(std::size_t axis, Pending action, const Record& record, const LimitsRecord& limits) noexcept {
    {
        const Kernel::Lock lock;
        staged[axis] = {.action = action, .record = record, .limits = limits};
    }
    store_pending = true;
}

/// The last homing (the test bench shows it).
enum class Homed : std::uint8_t { none = 0, done = 1, timeout = 2, error = 3, measured = 4 };

/// Points of the SG_RESULT recording per axis (4 bytes each).
inline constexpr std::size_t record_points = 500;

/// One axis: its step generator (timer + DMA), DIR pin, TMC2209 and registers, and its state.
template <class Stepper, class Timer>
struct Axis {
    const std::size_t index;
    Stepper& stepper;
    const pins::Pin dir;
    const std::uint16_t start_homing_reg;
    std::int32_t (*const target)(const Registers&) noexcept;
    void (*const set_target)(Registers&, std::int32_t) noexcept;
    void (*const set_position)(Registers&, std::int32_t) noexcept;
    void (*const set_status)(Registers&, std::uint16_t) noexcept;
    Tmc tmc;
    /// The TMC2209 answered at the start (src/device_presence.hpp); otherwise only steps go out.
    DevicePresence driver{};

    // setup() loads them (saved values or the defaults)
    wst::TmcSettings settings = default_configs[0].settings;
    wst::Profile profile = default_configs[0].profile;
    wst::Homing homing_config = default_configs[0].homing;
    wst::Limits limits = default_limits[0];
    std::optional<Record> stored{};  ///< the record in the settings store (as staged last)
    std::optional<LimitsRecord> stored_limits{};
    bool manual = false;         ///< the test bench controls the axis (the register target rests)
    bool homing = false;         ///< a homing runs
    bool homed = false;          ///< the position is referenced: the last homing found the end stop
    std::int32_t homed_speed = 0;  ///< the homing speed of the referencing homing (its sign: which end is 0)
    std::uint8_t homing_sg_thrs = 0;  ///< SGTHRS of the last homing (the status reports it with the SG trace)
    Homed last_homing = Homed::none;
    std::atomic<bool> diag_stall{false};  ///< DIAG rose (EXTI), taken by tick_homing()
    bool measure_next = false;   ///< the next homing started is a measurement (the web page)
    bool boot_homing_waits = false;  ///< its boot homing starts when the other axis' is done (cycle())
    bool measuring = false;      ///< the homing running (or the last one) is a measurement
    bool stall_stopped = false;  ///< the last move ended by a stall on DIAG
    std::int32_t move_from = 0;  ///< the position the last move started at
    SgRecord<record_points> sg_record{};
    std::uint32_t record_reads = 0, record_t0 = 0;

    [[nodiscard]] unsigned number() const noexcept { return static_cast<unsigned>(index + 1); }

    [[nodiscard]] AxisConfig config() const noexcept { return {.settings = settings, .profile = profile, .homing = homing_config}; }
    /// The values differ from the saved ones (none saved: from the firmware defaults).
    [[nodiscard]] bool unsaved() const noexcept {
        const bool cfg = stored ? encode(config()) != *stored : !same(config(), default_configs[index]);
        const bool lim = encode_limits(limits) != (stored_limits ? *stored_limits : encode_limits(default_limits[index]));
        return cfg || lim;
    }

    /// The software limits now (micro steps), nothing: none.
    [[nodiscard]] std::optional<SoftRange> range() const noexcept {
        return soft_range(homed, homed_speed, limits.strokeFs, settings.microsteps);
    }

    void move(std::int32_t steps) noexcept {
        write(dir, steps > 0);
        diag_stall = false;  // an edge from before the move is not its stall
        stall_stopped = false;
        move_from = stepper.position();
        (void)stepper.start(steps);
    }

    /// No homing runs: a stall on DIAG stops a move that cruises (axis_config.hpp, stall_stop_watches()).
    /// The level counts besides the edge: DIAG may have risen in the ramp, where it is ignored, and stay
    /// high. The steps lost against the stop make the position wrong: not referenced.
    void check_stall() noexcept {
        const bool rose = diag_stall.exchange(false);
        if (!limits.stallStop || !stepper.moving()) return;
        const std::int32_t way = stepper.position() - move_from;
        const auto& plan = stepper.plan();
        const MoveProgress progress{.done = static_cast<std::uint32_t>(way < 0 ? -way : way), .total = plan.total(),
                                    .ramp = plan.ramp_steps(), .cruise_hz = profile.cruiseHz};
        if (!stall_stop_watches(limits, progress, settings.microsteps)) return;
        const auto diag = index == 0 ? pins::stepper1_diag : pins::stepper2_diag;
        if (!rose && !(diag && chip::gpio::read(*diag))) return;
        stepper.stop();
        stall_stopped = true;
        const bool was_homed = homed;
        homed = false;
        RTOS_LOG_WARN("stepper %u: stall on DIAG during the move - stopped at %ld%s", number(),
                      static_cast<long>(stepper.position()), was_homed ? ", no longer referenced" : "");
    }

    const char* configure_profile(const wst::Profile& p) noexcept {
        auto* m = stepper.motion();
        if (m == nullptr || homing) return "the axis is moving";
        const rtos::motion::StepProfile sp{
            .start_hz = p.startHz, .cruise_hz = p.cruiseHz, .accel = p.accel,
            .shape = p.shape == wst::RampShape::Linear ? rtos::motion::RampShape::Linear : rtos::motion::RampShape::Sigmoid};
        if (const char* e = m->configure(sp, Timer::tick_hz, Stepper::max_ticks)) return e;
        profile = p;
        return nullptr;
    }

    /// CoolStep, TCOOLTHRS and SGTHRS for the moves (a homing switches CoolStep off and writes its own
    /// TCOOLTHRS and SGTHRS): move_tcoolthrs(), move_sgthrs().
    void apply_cool() noexcept {
        const wst::TmcSettings& s = settings;
        const std::uint32_t coolconf =
            !s.coolStep ? 0u  // semin 0: CoolStep off
                        : (s.semin & 0xFu) | ((s.seup & 3u) << 5) | ((s.semax & 0xFu) << 8) | ((s.sedn & 3u) << 13) |
                              (s.seimin ? 1u << 15 : 0u);
        (void)tmc.write(tm::sgthrs, move_sgthrs(s, limits));
        (void)tmc.write(tm::tcoolthrs, move_tcoolthrs(s, limits));
        (void)tmc.write(tm::coolconf, coolconf);
    }

    /// All settings into the TMC2209 (kept also if it does not answer: written when it does).
    const char* apply_settings(const wst::TmcSettings& s) noexcept {
        if (const char* e = settings_problem(s)) return e;
        unsigned mres = 0;
        while ((256u >> mres) != s.microsteps) ++mres;
        settings = s;
        if (!driver.present()) return "the TMC2209 is not addressed (missing since the start or dropped out)";
        std::uint32_t pwm = tmc.read(tm::pwmconf).value_or(tm::pwmconf_reset);
        pwm = s.pwmAutoscale ? pwm | tm::pwmconf_autoscale : pwm & ~tm::pwmconf_autoscale;
        pwm = s.pwmAutograd ? pwm | tm::pwmconf_autograd : pwm & ~tm::pwmconf_autograd;
        (void)tmc.set_current(s.ihold, s.irun, s.iholdDelay);
        (void)tmc.write(tm::tpowerdown, s.tpowerdown);
        (void)tmc.set_spreadcycle(s.spreadCycle);
        (void)tmc.write(tm::tpwmthrs, s.tpwmThrs & 0xFFFFFu);
        (void)tmc.write(tm::pwmconf, pwm);
        (void)tmc.set_microsteps(static_cast<dev::Tmc2209Microsteps>(mres));
        apply_cool();
        // the writes are not answered: one read shows whether the chip is there
        const bool answered = tmc.read(tm::gconf).has_value();
        report(answered);
        return answered ? nullptr : "the TMC2209 does not answer (the settings are kept)";
    }

    /// Before every homing: the driver initialised again and all settings of this axis written, then
    /// GCONF/CHOPCONF read back (axis_config.hpp, "before every homing"); logs what the homing runs
    /// with. nullptr: ready; otherwise why not.
    const char* refresh_driver() noexcept {
        const auto gstat = tmc.read(tm::gstat);  // init() clears it: reset/uv_cp since the last homing?
        const auto if0 = tmc.read(tm::ifcnt);
        if (!tmc.init(static_cast<dev::Tmc2209Microsteps>(mres_of(settings.microsteps)))) {
            report(false);
            return "TMC2209 does not answer";
        }
        if (const char* e = apply_settings(settings)) return e;
        const auto if1 = tmc.read(tm::ifcnt);
        const char* problem = driver_check_problem(tmc.read(tm::gconf), tmc.read(tm::chopconf), settings);
        RTOS_LOG_INFO("stepper %u: before the homing GSTAT 0x%02lx, IFCNT +%u; IRUN %u, IHOLD %u, %u micro steps, "
                      "homing %d full steps/s, SGTHRS %u: %s",
                      number(), gstat ? static_cast<unsigned long>(*gstat) : 0xFFul,
                      (if0 && if1) ? static_cast<unsigned>((*if1 - *if0) & 0xFFu) : 0u, unsigned{settings.irun},
                      unsigned{settings.ihold}, unsigned{settings.microsteps}, int{homing_config.speed},
                      unsigned{homing_config.sgThrs}, problem != nullptr ? problem : "read back ok");
        if (gstat && (*gstat & tm::gstat_errors) != 0) {
            RTOS_LOG_WARN("stepper %u: the TMC2209 had %s%s%s since the last check (settings written again)", number(),
                          (*gstat & 1u) ? "reset " : "", (*gstat & 2u) ? "drv_err " : "", (*gstat & 4u) ? "uv_cp" : "");
        }
        return problem;
    }

    /// One answered (or unanswered) access; three failures in a row drop the driver.
    void report(bool answered) noexcept {
        if (driver.result(answered)) {
            RTOS_LOG_WARN("stepper %u: TMC2209 does not answer - no longer addressed until a restart", number());
        }
    }

    /// A homing is requested and has not started yet (a move ends first, or the other axis homes).
    [[nodiscard]] bool homing_requested() const noexcept { return !homing && registers.holding(start_homing_reg) == 1; }

    /// StartHoming: 1 starts a homing (Modbus, the test bench, the boot), the result 0 done, 2 timeout, 3 error.
    /// `may_start`: the other axis lets it (axis_config.hpp, may_start_homing()).
    void tick_homing(std::uint32_t now, bool may_start) noexcept {
        if (!homing) {
            check_stall();
            if (homing_requested() && may_start && !stepper.moving()) {
                diag_stall = false;
                // the boot, the web page and Modbus all start here, with the axis' homing_config (loaded
                // from the settings store by setup()); DIR at the level the sign was measured with
                // (axis_config.hpp)
                write(dir, homing_dir_level);
                measuring = std::exchange(measure_next, false);
                rtos::devices::Tmc2209Homing params = homing_params(homing_config, measuring ? 0 : limits.strokeFs);
                params.stop_on_stall = !measuring;
                const char* why = driver.present() ? refresh_driver() : "TMC2209 not addressed";
                homing = why == nullptr && tmc.start_homing(params, now);
                if (why == nullptr && !homing) why = "TMC2209 does not answer";
                homing_sg_thrs = homing_config.sgThrs;
                homed = false;
                stall_stopped = false;
                last_homing = Homed::none;
                sg_record.reset();
                record_reads = 0;
                if (!homing) {
                    last_homing = Homed::error;
                    registers.set_holding(start_homing_reg, 3);
                    RTOS_LOG_WARN("stepper %u: homing not started (%s)", number(), why);
                } else if (measuring) {
                    RTOS_LOG_INFO("stepper %u: SG_RESULT measurement (%d full steps/s, %u ms, no stop at a stall)", number(),
                                  int{homing_config.speed}, unsigned{homing_config.timeoutMs});
                }
            }
            return;
        }
        const HomingResult result = tmc.tick_homing(now, diag_stall);
        record_sg(now);
        if (result != HomingResult::InProgress) {
            sg_record.finish();
            const auto& sg = tmc.sg_trace();
            RTOS_LOG_INFO("stepper %u: homing SG_RESULT min %u, max %u, at the stop %u (%lu reads; stall at <= %u)", number(),
                          unsigned{sg.min}, unsigned{sg.max}, unsigned{sg.last}, static_cast<unsigned long>(sg.count),
                          2u * homing_sg_thrs);
        }
        if (measuring && (result == HomingResult::Timeout || result == HomingResult::Done)) {
            last_homing = Homed::measured;
            registers.set_holding(start_homing_reg, 2);
            RTOS_LOG_INFO("stepper %u: measurement done (%u points), the axis is not referenced", number(),
                          static_cast<unsigned>(sg_record.size()));
            end_homing();
            return;
        }
        switch (result) {
            case HomingResult::InProgress: return;
            case HomingResult::Done:
                last_homing = Homed::done;
                stepper.set_position(0);
                registers.set_holding(start_homing_reg, 0);
                set_target(registers, 0);  // no move right after it to a target written before
                homed = true;
                homed_speed = homing_config.speed;
                RTOS_LOG_INFO("stepper %u: homed (StallGuard at the end stop, seen %s), position 0", number(),
                              tmc.stall_by_signal() ? "on DIAG" : "over UART");
                if (hw::has_stepper_diag && !tmc.stall_by_signal()) {
                    RTOS_LOG_WARN("stepper %u: the stall did not show on DIAG - is the DIAG wire there?", number());
                }
                break;
            case HomingResult::Timeout:
                last_homing = Homed::timeout;
                registers.set_holding(start_homing_reg, 2);
                RTOS_LOG_WARN("stepper %u: homing timed out, no end stop found", number());
                break;
            case HomingResult::Error:
                last_homing = Homed::error;
                registers.set_holding(start_homing_reg, 3);
                RTOS_LOG_WARN("stepper %u: homing failed (%s)", number(),
                              tmc.stall_by_signal() ? "DIAG rose from a driver error" : "TMC2209 UART");
                if (tmc.stall_by_signal()) {
                    const auto& c = tmc.diag_cause();
                    if (c.drv_status && c.gstat) {
                        RTOS_LOG_WARN("stepper %u: DRV_STATUS 0x%08lx, GSTAT 0x%02lx: %s", number(),
                                      static_cast<unsigned long>(*c.drv_status), static_cast<unsigned long>(*c.gstat),
                                      diag_flags(*c.drv_status, *c.gstat).text.data());
                    } else {
                        RTOS_LOG_WARN("stepper %u: DRV_STATUS/GSTAT not read (TMC2209 does not answer)", number());
                    }
                }
                break;
        }
        end_homing();
    }

    /// The settings the homing changed back: CoolStep, TCOOLTHRS and SGTHRS (the homing wrote its own).
    void end_homing() noexcept {
        apply_cool();
        homing = false;
    }

    /// A new SG_RESULT read of the stall detection into the recording (the driver counts its reads).
    void record_sg(std::uint32_t now) noexcept {
        const auto& tr = tmc.sg_trace();
        if (tr.count == record_reads) return;
        if (record_reads == 0 || tr.count < record_reads) record_t0 = now;  // the stall detection began
        record_reads = tr.count;
        sg_record.add(now - record_t0, tr.last);
    }

    void abort_homing(const char* by) noexcept {
        stepper.stop();
        if (homing_requested()) {  // it waits: it must not start after the stop
            last_homing = Homed::error;
            registers.set_holding(start_homing_reg, 3);
            RTOS_LOG_WARN("stepper %u: requested homing cancelled (%s)", number(), by);
        }
        if (!homing) return;
        tmc.abort_homing();
        sg_record.finish();
        if (measuring) {
            last_homing = Homed::measured;
            registers.set_holding(start_homing_reg, 2);
            end_homing();
            RTOS_LOG_INFO("stepper %u: measurement stopped (%s), %u points", number(), by, static_cast<unsigned>(sg_record.size()));
            return;
        }
        last_homing = Homed::error;
        registers.set_holding(start_homing_reg, 3);
        end_homing();
        RTOS_LOG_WARN("stepper %u: homing aborted (%s)", number(), by);
    }

    /// A new register target starts when the current move is done (no change of plan mid-ramp); only on
    /// a referenced axis: without homing the position means nothing, the target waits.
    void follow_target(bool enabled) noexcept {
        const std::int32_t t = clamp_to(range(), target(registers));  // within the software limits
        if (enabled && homed && !manual && !homing && !stepper.moving() && stepper.position() != t) {
            move(t - stepper.position());
        }
        set_position(registers, stepper.position());
        // Bit0 enabled, Bit1 moving, Bit2 homing failed, Bit3 in position, Bit4 homing, Bit5 homed
        set_status(registers, static_cast<std::uint16_t>((enabled ? 1u : 0u) | (stepper.moving() ? 2u : 0u) |
                                                         (registers.holding(start_homing_reg) >= 2 ? 4u : 0u) |
                                                         (!stepper.moving() && stepper.position() == t ? 8u : 0u) |
                                                         (homing ? 16u : 0u) | (homed ? 32u : 0u)));
    }
};

RTOS_DMA_BUFFER hw::Stepper1 stepper1;  // the period buffers are DMA sources
RTOS_DMA_BUFFER hw::Stepper2 stepper2;

Axis<hw::Stepper1, hw::Stepper1Timer> axis1{
    .index = 0, .stepper = stepper1, .dir = pins::stepper1_dir, .start_homing_reg = rm::holding::stepper1_start_homing,
    .target = [](const Registers& r) noexcept { return rm::stepper1_target(r); },
    .set_target = [](Registers& r, std::int32_t v) noexcept { rm::set_stepper1_target(r, v); },
    .set_position = [](Registers& r, std::int32_t v) noexcept { rm::set_stepper1_position(r, v); },
    .set_status = [](Registers& r, std::uint16_t v) noexcept { rm::set_stepper1_status(r, v); },
    .tmc = {uart, 0b10}};
Axis<hw::Stepper2, hw::Stepper2Timer> axis2{
    .index = 1, .stepper = stepper2, .dir = pins::stepper2_dir, .start_homing_reg = rm::holding::stepper2_start_homing,
    .target = [](const Registers& r) noexcept { return rm::stepper2_target(r); },
    .set_target = [](Registers& r, std::int32_t v) noexcept { rm::set_stepper2_target(r, v); },
    .set_position = [](Registers& r, std::int32_t v) noexcept { rm::set_stepper2_position(r, v); },
    .set_status = [](Registers& r, std::uint16_t v) noexcept { rm::set_stepper2_status(r, v); },
    .tmc = {uart, 0b00}};

template <class F>
void for_each_axis(F f) noexcept {
    f(axis1);
    f(axis2);
}
/// `f(axis)` for axis `i` (0 or 1).
template <class F>
auto with_axis(std::size_t i, F f) noexcept {
    return i == 0 ? f(axis1) : f(axis2);
}

/// The drivers are on (ENN low): the register says so, or an axis homes or is under manual control.
bool drivers_enabled() noexcept {
    bool any = rm::stepper_enable(registers) != 0;
    for_each_axis([&](const auto& a) { any = any || a.homing || a.manual; });
    return any;
}

/// The boot homing that waits (setup()) starts once the first axis' homing is over (done, failed or
/// never started: its StartHoming is no longer 1 and it does not home).
void start_waiting_boot_homing() noexcept {
    for_each_axis([](auto& a) {
        if (!a.boot_homing_waits) return;
        const bool other_busy = with_axis(1 - a.index, [](const auto& o) {
            return o.homing || registers.holding(o.start_homing_reg) == 1;
        });
        if (other_busy) return;
        a.boot_homing_waits = false;
        registers.set_holding(a.start_homing_reg, 1);
    });
}

void tick_homings(std::uint32_t now) noexcept {
    for_each_axis([&](auto& a) {
        a.tick_homing(now, with_axis(1 - a.index, [&](const auto& o) {
            return may_start_homing(a.index, o.homing, o.homing_requested());
        }));
    });
}

// ---- the test bench: WebSocket requests (queued by the network thread) -----------------------------
constexpr std::size_t max_request = std::max({wst::SettingsRequest::SettingsRequest_MAX_SIZE, wst::ManualRequest::ManualRequest_MAX_SIZE,
                                              wst::MoveRequest::MoveRequest_MAX_SIZE, wst::StopRequest::StopRequest_MAX_SIZE,
                                              wst::HomeRequest::HomeRequest_MAX_SIZE, wst::StatusRequest::StatusRequest_MAX_SIZE,
                                              wst::SaveRequest::SaveRequest_MAX_SIZE, wst::ResetRequest::ResetRequest_MAX_SIZE,
                                              wst::TraceRequest::TraceRequest_MAX_SIZE});
web::FrameQueue<max_request, 4> requests{"steppers"};
constexpr std::size_t max_answer = std::max({wst::SettingsResponse::SettingsResponse_MAX_SIZE, wst::StatusResponse::StatusResponse_MAX_SIZE,
                                             wst::TraceResponse::TraceResponse_MAX_SIZE, std::size_t{256}});
std::array<std::uint8_t, max_answer> answer;

using WsProtocol::Responder;

/// Decodes the request and calls `handler(respond, axis, request)` for the axis it names.
template <class Payload, class Handler>
void dispatch(Responder& reply, std::span<const std::uint8_t> frame, bool (*decode)(const std::uint8_t*, std::size_t, Payload&),
              Handler handler) noexcept {
    WsProtocol::Dispatch(reply, frame.data(), frame.size(), decode, [handler](Responder& respond, const Payload& q) {
                             if (q.axis > 1) return respond.Error(WsProtocol::ErrorCode::Malformed, "no such axis");
                             with_axis(q.axis, [&](auto& a) { handler(respond, a, q); });
                         });
}

void send_settings(Responder& respond, const auto& a, const char* e) noexcept {
    respond.Send(wst::SettingsResponse::Encode,
                 wst::SettingsResponse::Payload{.ok = e == nullptr, .message = e ? e : "", .settings = a.settings, .profile = a.profile,
                                                .homing = a.homing_config, .limits = a.limits, .stored = a.stored.has_value(),
                                                .unsaved = a.unsaved()});
}

void on_settings(Responder& respond, auto& a, const wst::SettingsRequest::Payload& q) noexcept {
    const char* e = nullptr;
    if (q.write) {
        e = homing_problem(q.homing);
        if (e == nullptr) e = limits_problem(q.limits);
        if (e == nullptr) e = a.configure_profile(q.profile);
        if (e == nullptr) {
            a.homing_config = q.homing;
            a.limits = q.limits;  // before the settings: apply_cool() writes SGTHRS and TCOOLTHRS of the stall stop
            e = a.apply_settings(q.settings);
        }
    }
    send_settings(respond, a, e);
}

/// The current values into the settings store (the log thread writes them).
void on_save(Responder& respond, auto& a, const wst::SaveRequest::Payload&) noexcept {
    const Record r = encode(a.config());
    const LimitsRecord l = encode_limits(a.limits);
    a.stored = r;
    a.stored_limits = l;
    stage(a.index, Pending::save, r, l);
    RTOS_LOG_INFO("stepper %u: settings, profile, homing and limits saved", a.number());
    respond.Send(wst::SaveResponse::Encode, wst::SaveResponse::Payload{.ok = true, .message = ""});
}

/// The saved values erased, the firmware defaults applied at once.
void on_reset(Responder& respond, auto& a, const wst::ResetRequest::Payload&) noexcept {
    const AxisConfig& d = default_configs[a.index];
    const char* e = a.stepper.moving() || a.homing ? "the axis is moving" : a.configure_profile(d.profile);
    if (e == nullptr) {
        a.homing_config = d.homing;
        a.limits = default_limits[a.index];
        e = a.apply_settings(d.settings);  // kept also if the TMC2209 does not answer
        a.stored.reset();
        a.stored_limits.reset();
        stage(a.index, Pending::erase, {}, {});
        RTOS_LOG_INFO("stepper %u: back to the firmware defaults (saved values erased)", a.number());
    }
    send_settings(respond, a, e);
}

/// Refusal of the test bench while the IEC 61131 program is the control source (docs/plc-iec61131.md 6.2):
/// the program owns the axes then, as every other output.
constexpr const char* plc_owns_axes = "the PLC program is the control source (switch on the System page)";

void on_manual(Responder& respond, auto& a, const wst::ManualRequest::Payload& q) noexcept {
    if (q.on && plc::iec_controls()) {
        respond.Send(wst::ManualResponse::Encode, wst::ManualResponse::Payload{.ok = false, .message = plc_owns_axes});
        return;
    }
    if (!q.on && a.manual) {
        a.set_target(registers, a.stepper.position());  // the register control again: from where the axis is
    }
    a.manual = q.on;
    RTOS_LOG_INFO("stepper %u: %s", a.number(), q.on ? "manual control (web page)" : "register control again");
    respond.Send(wst::ManualResponse::Encode, wst::ManualResponse::Payload{.ok = true, .message = ""});
}

/// A referenced axis stays within its stroke: a move beyond it goes to the limit (the answer says so),
/// one at the limit outwards is refused.
void on_move(Responder& respond, auto& a, const wst::MoveRequest::Payload& q) noexcept {
    const char* e = !a.manual                          ? "manual control is off"
                    : a.stepper.moving() || a.homing ? "the axis is moving"
                    : q.steps == 0                     ? "0 steps"
                                                       : nullptr;
    const char* note = "";
    if (e == nullptr) {
        const std::int32_t from = a.stepper.position();
        const std::int32_t to = clamp_to(a.range(), from + q.steps);
        if (to == from) {
            e = "at the software limit (stroke of the axis)";
        } else {
            if (to != from + q.steps) note = "limited to the software limit (stroke of the axis)";
            a.move(to - from);
        }
    }
    respond.Send(wst::MoveResponse::Encode, wst::MoveResponse::Payload{.ok = e == nullptr, .message = e ? e : note});
}

void on_stop(Responder& respond, auto& a, const wst::StopRequest::Payload&) noexcept {
    a.abort_homing("web page");
    respond.Send(wst::StopResponse::Encode, wst::StopResponse::Payload{.ok = true});
}

void on_home(Responder& respond, auto& a, const wst::HomeRequest::Payload& q) noexcept {
    const wst::Homing h{.speed = q.speed, .sgThrs = q.sgThrs, .timeoutMs = q.timeoutMs};
    const char* e = plc::iec_controls()                ? plc_owns_axes
                    : a.stepper.moving() || a.homing ? "the axis is moving"
                                                       : homing_problem(h);
    if (e == nullptr) {
        a.homing_config = h;                           // the axis' homing from now on (saved by SaveRequest)
        a.measure_next = q.measure;
        a.last_homing = Homed::none;                   // the result of this one, not of the last
        registers.set_holding(a.start_homing_reg, 1);  // tick_homing() starts it, as a write by Modbus would
    }
    respond.Send(wst::HomeResponse::Encode, wst::HomeResponse::Payload{.ok = e == nullptr, .message = e ? e : ""});
}

void on_status(Responder& respond, auto& a, const wst::StatusRequest::Payload&) noexcept {
    // a TMC2209 that is not addressed: its fields stay empty (tmcOk false) without five reply timeouts
    using Reg = std::optional<std::uint32_t>;
    Reg drv, sg, ts, pwm, gs;
    if (a.driver.present()) {
        drv = a.tmc.read(tm::drv_status);
        sg = a.tmc.read(tm::sg_result);
        ts = a.tmc.read(tm::tstep);
        pwm = a.tmc.read(tm::pwm_scale);
        gs = a.tmc.read(tm::gstat);
        a.report(drv.has_value());
    }
    wst::StatusResponse::Payload p{};
    p.tmcOk = drv && sg && ts && pwm && gs;
    p.position = a.stepper.position();
    p.moving = a.stepper.moving();
    p.manual = a.manual;
    p.homing = a.homing || a.homing_requested();  // also while it waits for the other axis
    p.homed = a.homed;
    p.homingResult = static_cast<std::uint8_t>(a.last_homing);
    p.stallByDiag = a.tmc.stall_by_signal();
    p.homingSgMin = a.tmc.sg_trace().min;
    p.homingSgMax = a.tmc.sg_trace().max;
    p.homingSgStop = a.tmc.sg_trace().last;
    p.homingSgThrs = a.homing_sg_thrs;
    p.hasDiag = hw::has_stepper_diag;
    p.enabled = drivers_enabled();
    p.drvStatus = drv.value_or(0);
    p.sgResult = static_cast<std::uint16_t>(sg.value_or(0) & 0x3FFu);
    p.tstep = ts.value_or(0);
    p.pwmScale = pwm.value_or(0);
    p.gstat = static_cast<std::uint8_t>(gs.value_or(0));
    p.uptimeMs = kernel.now();
    p.stallStopped = a.stall_stopped;
    p.traceCount = static_cast<std::uint16_t>(a.sg_record.size());
    if (const auto r = a.range()) {
        p.limited = true;
        p.strokeMin = r->min;
        p.strokeMax = r->max;
    }
    respond.Send(wst::StatusResponse::Encode, p);
}

void on_trace(Responder& respond, auto& a, const wst::TraceRequest::Payload& q) noexcept {
    constexpr std::size_t per_answer = 100;  // [BinaryMaxItemCount(100)]
    const auto t = a.sg_record.t_ms();
    const auto sg = a.sg_record.sg();
    const std::size_t from = std::min<std::size_t>(q.offset, t.size());
    const std::size_t n = std::min(per_answer, t.size() - from);
    respond.Send(wst::TraceResponse::Encode,
                 wst::TraceResponse::Payload{.total = static_cast<std::uint16_t>(t.size()), .offset = static_cast<std::uint16_t>(from),
                                             .sgThrs = a.homing_sg_thrs, .measure = a.measuring,
                                             .tMsData = reinterpret_cast<const std::uint8_t*>(t.data() + from), .tMsCount = n,
                                             .sgData = reinterpret_cast<const std::uint8_t*>(sg.data() + from), .sgCount = n});
}

void handle(Responder& reply, const WsProtocol::FrameHeader& header, std::span<const std::uint8_t> frame) noexcept {
    switch (header.messageTypeId) {
        case wst::SettingsRequest::TYPE_ID:
            return dispatch(reply, frame, wst::SettingsRequest::Decode, [](auto& r, auto& a, const auto& q) { on_settings(r, a, q); });
        case wst::ManualRequest::TYPE_ID:
            return dispatch(reply, frame, wst::ManualRequest::Decode, [](auto& r, auto& a, const auto& q) { on_manual(r, a, q); });
        case wst::MoveRequest::TYPE_ID:
            return dispatch(reply, frame, wst::MoveRequest::Decode, [](auto& r, auto& a, const auto& q) { on_move(r, a, q); });
        case wst::StopRequest::TYPE_ID:
            return dispatch(reply, frame, wst::StopRequest::Decode, [](auto& r, auto& a, const auto& q) { on_stop(r, a, q); });
        case wst::HomeRequest::TYPE_ID:
            return dispatch(reply, frame, wst::HomeRequest::Decode, [](auto& r, auto& a, const auto& q) { on_home(r, a, q); });
        case wst::StatusRequest::TYPE_ID:
            return dispatch(reply, frame, wst::StatusRequest::Decode, [](auto& r, auto& a, const auto& q) { on_status(r, a, q); });
        case wst::SaveRequest::TYPE_ID:
            return dispatch(reply, frame, wst::SaveRequest::Decode, [](auto& r, auto& a, const auto& q) { on_save(r, a, q); });
        case wst::ResetRequest::TYPE_ID:
            return dispatch(reply, frame, wst::ResetRequest::Decode, [](auto& r, auto& a, const auto& q) { on_reset(r, a, q); });
        case wst::TraceRequest::TYPE_ID:
            return dispatch(reply, frame, wst::TraceRequest::Decode, [](auto& r, auto& a, const auto& q) { on_trace(r, a, q); });
        default: return reply.Error(WsProtocol::ErrorCode::UnknownMessage, "unknown message");
    }
}

}  // namespace

void setup(bool supply_up) noexcept {
    if constexpr (hw::has_stepper_diag) {
        hw::Diag1::init();
        hw::Diag2::init();
        hw::Diag1::enable();
        hw::Diag2::enable();
        enable_irq(hw::Diag1::irq, irq_priority_net);  // kernel-aware: wakes the I/O thread
        enable_irq(hw::Diag2::irq, irq_priority_net);
    }
    uart.start();
    enable_irq(hw::StepperUart::irq, irq_priority_net);
    // Sensorless homing at the start, one after the other: the I/O cycle runs it (tick_homing()). Not without
    // the motor supply: StallGuard could then report an end stop that is not there. An axis that is
    // not homed says so in its status (Bit5 clear); homing again: write 1 to StartHoming.
    for_each_axis([&](auto& a) {
        const Record record = settings::get(config_keys[a.index]);
        const Loaded loaded = load(a.index, record);
        a.settings = loaded.config.settings;
        a.profile = loaded.config.profile;
        a.homing_config = loaded.config.homing;
        if (loaded.stored) {
            a.stored = record;
            RTOS_LOG_INFO("stepper %u: saved settings loaded", a.number());
        }
        const LimitsRecord limits = settings::get(limits_keys[a.index]);
        if (const auto l = decode_limits(limits)) {
            a.limits = *l;
            a.stored_limits = limits;
        } else {
            a.limits = default_limits[a.index];
        }
        RTOS_LOG_INFO("stepper %u: stroke %u full steps%s, stall stop %s", a.number(), unsigned{a.limits.strokeFs},
                      a.stored_limits ? " (saved)" : "", a.limits.stallStop ? "on" : "off");
        const bool ok = a.tmc.init(dev::Tmc2209Microsteps::M16);
        a.driver.found(ok);
        if (!ok) {
            RTOS_LOG_WARN("stepper %u: TMC2209 does not answer - not addressed until a restart (steps still go out)",
                          a.number());
        } else {
            (void)a.apply_settings(a.settings);
            // one after the other (axis_config.hpp, boot_homing_first): the other one waits (cycle())
            if (supply_up && a.index == boot_homing_first) registers.set_holding(a.start_homing_reg, 1);
            else if (supply_up) a.boot_homing_waits = true;
        }
        a.stepper.init();
        if (const char* e = a.configure_profile(a.profile)) {  // a saved profile the step generator refuses
            RTOS_LOG_WARN("stepper %u: profile refused (%s), the default profile applies", a.number(), e);
            (void)a.configure_profile(default_configs[a.index].profile);
        }
    });
    if (!supply_up) {
        RTOS_LOG_WARN("steppers: no homing at the start (motor supply not up)");
    }
    for (const unsigned irq : {unsigned{hw::Stepper1Timer::irq}, unsigned{hw::Stepper2Timer::irq},
                               unsigned{hw::Stepper1Dma::irq}, unsigned{hw::Stepper2Dma::irq}}) {
        enable_irq(irq, irq_priority_motion);
    }
}

void cycle(std::uint32_t now) noexcept {
    requests.drain(answer, handle);
    if (plc::iec_controls()) {  // switched to IEC: the test bench gives the axes to the program
        for_each_axis([](auto& a) {
            if (!a.manual) return;
            a.stepper.stop();
            a.manual = false;
            RTOS_LOG_INFO("stepper %u: manual control ended (the PLC program is the control source)", a.number());
        });
    }
    start_waiting_boot_homing();
    tick_homings(now);
    const bool enabled = drivers_enabled();
    write(pins::stepper_enable, !enabled);  // active low
    for_each_axis([&](auto& a) { a.follow_target(enabled); });
}

std::uint32_t homing_poll_ms() noexcept { return axis1.homing || axis2.homing ? homing_poll_period_ms : 0; }

void homing_poll(std::uint32_t now) noexcept { tick_homings(now); }

void stall_from_isr(std::size_t axis) noexcept {
    with_axis(axis, [](auto& a) { a.diag_stall = true; });
}

void post(net::Server::SessionId session, WsProtocol::Responder& reply, std::span<const std::uint8_t> message) noexcept {
    requests.post(session, reply, message);
}

void store_pending_changes() noexcept {
    if (!store_pending.exchange(false)) return;
    for (std::size_t i = 0; i < axis_count; ++i) {
        Staged s;
        {
            const Kernel::Lock lock;
            s = staged[i];
            staged[i].action = Pending::none;
        }
        if (s.action == Pending::none) continue;
        const bool ok = s.action == Pending::save
                            ? settings::set(config_keys[i], s.record) && settings::set(limits_keys[i], s.limits)
                            : settings::erase(config_keys[i]) && settings::erase(limits_keys[i]);
        if (!ok) {
            RTOS_LOG_ERROR("stepper %u: settings could not be %s the flash", static_cast<unsigned>(i + 1),
                           s.action == Pending::save ? "written to" : "erased from");
        }
    }
}

}  // namespace fcu::steppers

extern "C" void UART5_IRQHandler() noexcept { fcu::steppers::uart.on_irq(); }
extern "C" void FCU_STEPPER1_DMA_IRQ_HANDLER() noexcept { fcu::steppers::stepper1.on_dma_irq(); }
extern "C" void FCU_STEPPER2_DMA_IRQ_HANDLER() noexcept { fcu::steppers::stepper2.on_dma_irq(); }
extern "C" void TIM2_IRQHandler() noexcept { (void)fcu::steppers::stepper1.on_timer_irq(); }
extern "C" void TIM3_IRQHandler() noexcept { (void)fcu::steppers::stepper2.on_timer_irq(); }
