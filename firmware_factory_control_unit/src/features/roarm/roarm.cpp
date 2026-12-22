// RoArm-M3 (see roarm.hpp).
#include "roarm/roarm.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <numbers>
#include <type_traits>

#include "device_presence.hpp"
#include "hardware.hpp"
#include "plc.hpp"
#include "roarm/kinematics.hpp"
#include "roarm/missions.hpp"
#include "roarm/motion.hpp"
#include "rtos/devices/feetech_sts.hpp"
#include "rtos/time.hpp"
#include "system.hpp"
#include "web.hpp"
#include "ws_protocol.hh"

namespace fcu::roarm {
namespace {

namespace ws = WsProtocol::roarm;
namespace rm = register_map;
using std::numbers::pi;

struct KernelClock {
    static std::uint32_t now_ms() noexcept { return kernel.now(); }
    static void sleep_ms(std::uint32_t ms) noexcept { kernel.sleep(ms); }
};

hw::ServoUart servo_uart;
rtos::devices::FeetechBus<hw::ServoUart, KernelClock> servos{servo_uart};

// ---- servos ---------------------------------------------------------------------------------
constexpr std::array<std::uint8_t, 7> servo_ids{11, 12, 13, 14, 15, 16, 17};  // base, shoulder (2), elbow, wrist, roll, gripper
constexpr std::int16_t middle = 2047;
constexpr double counts_per_rad = 4096.0 / (2.0 * pi);

std::int16_t counts(double rad) { return static_cast<std::int16_t>(std::lround(rad * counts_per_rad)); }

/// Servo positions for the joint angles (the RoArm-M3 reference firmware's mapping).
std::array<std::int16_t, 7> servo_positions(const Joints& j) {
    return {static_cast<std::int16_t>(middle + counts(-std::clamp(j[Base], -pi, pi))),
            static_cast<std::int16_t>(middle + counts(std::clamp(j[Shoulder], -pi / 2, pi / 2))),
            static_cast<std::int16_t>(middle - counts(std::clamp(j[Shoulder], -pi / 2, pi / 2))),
            std::clamp<std::int16_t>(static_cast<std::int16_t>(counts(j[Elbow]) + 1024), 1024, 3071),
            static_cast<std::int16_t>(middle + counts(std::clamp(j[Wrist], -pi / 2, pi / 2))),
            static_cast<std::int16_t>(middle - counts(std::clamp(j[Roll], -pi, pi))),
            std::clamp<std::int16_t>(counts(j[Gripper]), 700, 3396)};
}

constexpr double max_velocity = 90.0 * pi / 180.0;
constexpr double max_acceleration = 180.0 * pi / 180.0;
ArmTracker tracker{Joints{}, max_velocity, max_acceleration};
std::array<ws::ServoStatusBits, 7> servo_status{};
bool teach_mode = false;
std::uint32_t last_tick = 0;
/// Commissioning (page "RoArm-Servos", servo requests below): until this time the arm rests - no
/// positions to the servos, no feedback, no missions, no teach mode (0: off). Every servo request
/// extends it by service_hold_ms; it ends with ServoServiceEndRequest or when that time has passed.
std::uint32_t service_until = 0;
constexpr std::uint32_t service_hold_ms = 10'000;

[[nodiscard]] bool service_active(std::uint32_t now) { return service_until != 0 && !rtos::reached(now, service_until); }

// ---- mission GPIOs: none wired yet (the former roarm_mission_gpio.hh) ---------------------------------
constexpr std::array<const char*, 4> mission_gpio_names{"Mission GPIO 1", "Mission GPIO 2", "Mission GPIO 3",
                                                        "Mission GPIO 4"};
bool set_mission_gpio(std::uint8_t id, bool) {
    return id < mission_gpio_names.size() && false;  // no pin assigned
}

// ---- missions ---------------------------------------------------------------------------------
enum class StepKind : std::uint8_t { JointMove, Gpio, Delay };
struct Step {
    StepKind kind = StepKind::Delay;
    Joints joints{};
    std::uint8_t gpio = 0;
    bool state = false;
    std::uint32_t delay_ms = 0;
};
constexpr std::size_t max_steps = 64;
std::array<Step, max_steps> steps{};
std::size_t step_count = 0, step_index = 0;
std::uint32_t step_start = 0;
bool running = false;
std::int16_t running_mission = 0;
std::array<std::uint8_t, ws::Mission::Mission_MAX_SIZE> mission_buffer;

void begin_step(std::uint32_t now) {
    const Step& s = steps[step_index];
    step_start = now;
    if (s.kind == StepKind::JointMove) {
        tracker.set_targets(s.joints);
    } else if (s.kind == StepKind::Gpio && !set_mission_gpio(s.gpio, s.state)) {
        RTOS_LOG_WARN("RoArm: mission GPIO %u has no pin, step skipped", s.gpio);
    }
}

void start_mission(std::int16_t index, std::uint32_t now) {
    const std::size_t size = missions::load(static_cast<std::uint16_t>(index), mission_buffer);
    if (size == 0) {
        RTOS_LOG_WARN("RoArm: mission %d not found", index);
        rm::set_ro_arm_mission_control(registers, -1);
        return;
    }
    ws::Mission::Payload m{};
    step_count = 0;
    const bool ok = ws::Mission::Decode(mission_buffer.data(), size, m) &&
                    ws::DecodeMissionStepsElements(m.stepsData, m.stepsDataSize, m.stepsCount, [](auto&& item) {
                        if (step_count >= max_steps) {
                            return;  // longer missions are cut (as before)
                        }
                        using T = std::decay_t<decltype(item)>;
                        Step& s = steps[step_count++];
                        if constexpr (std::is_same_v<T, ws::JointMoveStep::Payload>) {
                            s.kind = StepKind::JointMove;
                            for (int i = 0; i < joint_count; ++i) s.joints[i] = centideg_to_rad(item.jointAnglesCentiDeg[i]);
                        } else if constexpr (std::is_same_v<T, ws::GpioStep::Payload>) {
                            s.kind = StepKind::Gpio;
                            s.gpio = item.gpioId;
                            s.state = item.state;
                        } else if constexpr (std::is_same_v<T, ws::DelayStep::Payload>) {
                            s.kind = StepKind::Delay;
                            s.delay_ms = item.durationMs;
                        }
                    });
    if (!ok || step_count == 0) {
        RTOS_LOG_ERROR("RoArm: mission %d has no readable steps", index);
        rm::set_ro_arm_mission_control(registers, -3);
        return;
    }
    running = true;
    running_mission = index;
    step_index = 0;
    begin_step(now);
    rm::set_ro_arm_active_mission(registers, index);
    RTOS_LOG_INFO("RoArm: mission %d started, %u steps", index, static_cast<unsigned>(step_count));
}

void mission_control(std::uint32_t now) {
    const std::int16_t control = rm::ro_arm_mission_control(registers);
    if (running) {
        if (control != running_mission) {
            rm::set_ro_arm_mission_control(registers, running_mission);  // a running mission is not interrupted
        }
        return;
    }
    if (control <= 0) {
        return;
    }
    if (teach_mode) {
        RTOS_LOG_WARN("RoArm: mission %d refused, teach mode active", control);
        rm::set_ro_arm_mission_control(registers, -2);
        return;
    }
    if (service_active(now)) {
        RTOS_LOG_WARN("RoArm: mission %d refused, servo commissioning active", control);
        rm::set_ro_arm_mission_control(registers, -4);
        return;
    }
    start_mission(control, now);
}

void tick_mission(std::uint32_t now) {
    const Step& s = steps[step_index];
    const bool done = s.kind == StepKind::JointMove ? !tracker.moving()
                      : s.kind == StepKind::Gpio    ? true
                                                    : now - step_start >= s.delay_ms;
    if (!done) {
        return;
    }
    if (++step_index < step_count) {
        begin_step(now);
        return;
    }
    running = false;
    rm::set_ro_arm_mission_control(registers, 0);
    rm::set_ro_arm_active_mission(registers, 0);
    RTOS_LOG_INFO("RoArm: mission %d done", running_mission);
}

// ---- servo bus: positions out, feedback in -----------------------------------------------------------
/// The servos found at the start (src/device_presence.hpp): only they are asked for feedback.
/// Without the arm on the bus, seven reply timeouts (FeetechBus: 5 ms each, waited out) filled 41 of
/// the I/O cycle's 50 ms.
std::array<DevicePresence, 7> present_servos{};

void probe_servos() {
    unsigned found = 0;
    for (std::size_t i = 0; i < servo_ids.size(); ++i) {
        present_servos[i].found(servos.feedback(servo_ids[i]).has_value());
        found += present_servos[i].present() ? 1u : 0u;
    }
    if (found == servo_ids.size()) {
        RTOS_LOG_INFO("roarm: %u servos answer", found);
    } else {
        RTOS_LOG_WARN("roarm: %u of %u servos answer - the others are not addressed until a restart", found,
                      static_cast<unsigned>(servo_ids.size()));
    }
}

void servo_io() {
    const bool any_present =
        std::ranges::any_of(present_servos, [](const DevicePresence& p) { return p.present(); });
    if (any_present) {
        const auto positions = servo_positions(tracker.current());
        constexpr std::array<std::uint16_t, 7> speeds{};  // 0: the servos' default; the tracker shapes the motion
        (void)servos.sync_write_positions(servo_ids, positions, speeds, 20);  // broadcast: no reply to wait for
    }
    bool any_error = false;
    unsigned supply_dv = 0;  // the lowest supply voltage the answering servos measure
    for (std::size_t i = 0; i < servo_ids.size(); ++i) {
        if (!present_servos[i].present()) {
            servo_status[i] = ws::ServoStatusBits::CommError;
            any_error = true;
            continue;
        }
        const auto f = servos.feedback(servo_ids[i]);
        if (present_servos[i].result(f.has_value())) {
            RTOS_LOG_WARN("roarm: servo %u does not answer - no longer addressed until a restart",
                          static_cast<unsigned>(servo_ids[i]));
        }
        servo_status[i] = !f                              ? ws::ServoStatusBits::CommError
                          : f->temperature_c > 70          ? ws::ServoStatusBits::Overheat
                          : std::abs(f->load) > 900        ? ws::ServoStatusBits::Overload
                          : f->voltage_dv < 60             ? ws::ServoStatusBits::Undervoltage
                                                           : ws::ServoStatusBits::Ok;
        any_error = any_error || !f;
        if (f && (supply_dv == 0 || f->voltage_dv < supply_dv)) supply_dv = f->voltage_dv;
    }
    rm::set_ro_arm_supply_mv(registers, static_cast<std::uint16_t>(supply_dv * 100));
    const Joints j = tracker.current();
    rm::set_ro_arm_joint1_angle_centi_deg(registers, rad_to_centideg(j[0]));
    rm::set_ro_arm_joint2_angle_centi_deg(registers, rad_to_centideg(j[1]));
    rm::set_ro_arm_joint3_angle_centi_deg(registers, rad_to_centideg(j[2]));
    rm::set_ro_arm_joint4_angle_centi_deg(registers, rad_to_centideg(j[3]));
    rm::set_ro_arm_joint5_angle_centi_deg(registers, rad_to_centideg(j[4]));
    rm::set_ro_arm_joint6_angle_centi_deg(registers, rad_to_centideg(j[5]));
    // bit 0 torque on (always), 1 moving, 2 a servo does not answer, 3 teach mode
    rm::set_status(registers, static_cast<std::uint16_t>(1u | (tracker.moving() ? 2u : 0u) | (any_error ? 4u : 0u) |
                                                         (teach_mode ? 8u : 0u)));
}

// ---- commissioning (page "RoArm-Servos"): the arm rests while the page talks to the servos ------------
void end_service() {
    service_until = 0;
    probe_servos();  // the IDs may have changed: find the arm's servos again
    RTOS_LOG_INFO("roarm: commissioning ended");
}

/// Enters or extends service mode; false (Busy) while a mission runs or the IEC program moves the arm.
bool enter_service() {
    if (running || plc::iec_controls()) {
        return false;
    }
    const std::uint32_t now = KernelClock::now_ms();
    if (!service_active(now)) {
        RTOS_LOG_INFO("roarm: commissioning: the arm rests");
    }
    teach_mode = false;
    service_until = now + service_hold_ms;
    if (service_until == 0) service_until = 1;
    return true;
}

void servo_ping(WsProtocol::Responder& reply, const ws::ServoPingRequest::Payload& q) {
    std::array<std::uint8_t, 8> found{};
    std::size_t n = 0;
    ws::ServoResult r = ws::ServoResult::Ok;
    if (q.count > found.size() || q.firstId + q.count > rtos::devices::feetech::broadcast) {
        r = ws::ServoResult::Invalid;
    } else if (!enter_service()) {
        r = ws::ServoResult::Busy;
    } else {
        for (unsigned i = 0; i < q.count; ++i) {
            const auto id = static_cast<std::uint8_t>(q.firstId + i);
            if (servos.ping(id)) found[n++] = id;
        }
    }
    reply.Send(ws::ServoPingResponse::Encode, ws::ServoPingResponse::Payload{.result = r, .foundData = found.data(), .foundCount = n});
}

void servo_read(WsProtocol::Responder& reply, const ws::ServoReadRequest::Payload& q) {
    ws::ServoReadResponse::Payload p{.result = ws::ServoResult::Ok, .id = q.id, .memory = {}};
    if (q.id >= rtos::devices::feetech::broadcast) {
        p.result = ws::ServoResult::Invalid;
    } else if (!enter_service()) {
        p.result = ws::ServoResult::Busy;
    } else {
        constexpr std::size_t chunk = 32;  // FeetechBus::read: at most 32 bytes per reply
        for (std::size_t a = 0; a < std::size(p.memory) && p.result == ws::ServoResult::Ok; a += chunk) {
            const std::size_t len = std::min(chunk, std::size(p.memory) - a);
            if (!servos.read(q.id, static_cast<std::uint8_t>(a), std::span(p.memory + a, len))) {
                p.result = ws::ServoResult::NoAnswer;
            }
        }
    }
    reply.Send(ws::ServoReadResponse::Encode, p);
}

void servo_write(WsProtocol::Responder& reply, const ws::ServoWriteRequest::Payload& q) {
    namespace ft = rtos::devices::feetech;
    ws::ServoResult r = ws::ServoResult::Ok;
    const std::span<const std::uint8_t> data{q.dataData, q.dataCount};
    if (q.id >= ft::broadcast || data.empty() || q.address + data.size() > 71 ||
        (q.address <= ft::id_address && q.address + data.size() > ft::id_address) || q.address == ft::lock) {
        r = ws::ServoResult::Invalid;  // the ID only through ServoSetIdRequest, the lock is the firmware's
    } else if (!enter_service()) {
        r = ws::ServoResult::Busy;
    } else if (!(q.address < ft::torque_enable ? servos.store(q.id, q.address, data) : servos.write(q.id, q.address, data))) {
        r = ws::ServoResult::NoAnswer;
    }
    reply.Send(ws::ServoWriteResponse::Encode, ws::ServoWriteResponse::Payload{.result = r});
}

void servo_set_id(WsProtocol::Responder& reply, const ws::ServoSetIdRequest::Payload& q) {
    namespace ft = rtos::devices::feetech;
    ws::ServoResult r = ws::ServoResult::Ok;
    if (q.id >= ft::broadcast || q.newId >= ft::broadcast) {
        r = ws::ServoResult::Invalid;
    } else if (!enter_service()) {
        r = ws::ServoResult::Busy;
    } else if (!servos.set_id(q.id, q.newId)) {
        r = ws::ServoResult::NoAnswer;
    } else {
        RTOS_LOG_INFO("roarm: servo %u now has ID %u", static_cast<unsigned>(q.id), static_cast<unsigned>(q.newId));
    }
    reply.Send(ws::ServoSetIdResponse::Encode, ws::ServoSetIdResponse::Payload{.result = r});
}

void servo_service_end(WsProtocol::Responder& reply, const ws::ServoServiceEndRequest::Payload&) {
    end_service();
    const auto answering = std::ranges::count_if(present_servos, [](const DevicePresence& p) { return p.present(); });
    reply.Send(ws::ServoServiceEndResponse::Encode,
               ws::ServoServiceEndResponse::Payload{.answering = static_cast<std::uint8_t>(answering)});
}

// ---- WebSocket requests (queued by the network thread) -------------------------------------------------
web::FrameQueue<net::max_ws_message, 3> requests{"RoArm"};

std::array<std::uint8_t, net::max_ws_message> answer;
std::array<std::uint8_t, net::max_ws_message> build;

using WsProtocol::Responder;

void start_teach_mode(Responder& reply, const ws::StartTeachModeRequest::Payload&) {
    // IEC mode: the program moves the arm; commissioning: the arm rests
    const bool ok = !running && !plc::iec_controls() && !service_active(KernelClock::now_ms());
    teach_mode = teach_mode || ok;
    reply.Send(ws::StartTeachModeResponse::Encode, ws::StartTeachModeResponse::Payload{.success = ok});
}

void stop_teach_mode(Responder& reply, const ws::StopTeachModeRequest::Payload&) {
    teach_mode = false;
    reply.Send(ws::StopTeachModeResponse::Encode, ws::StopTeachModeResponse::Payload{.success = true});
}

void joint_jog(Responder&, const ws::JointJogTarget::Payload& q) {
    if (!teach_mode || running) return;
    Joints t{};
    for (int i = 0; i < joint_count; ++i) t[i] = clamp_joint(i, centideg_to_rad(q.jointAnglesCentiDeg[i]));
    tracker.set_targets(t);
}

void cartesian_jog(Responder&, const ws::CartesianJogTarget::Payload& q) {
    if (!teach_mode || running) return;
    auto ik = inverse({static_cast<double>(q.xMm), static_cast<double>(q.yMm), static_cast<double>(q.zMm),
                       centideg_to_rad(q.pitchCentiDeg), centideg_to_rad(q.rollCentiDeg), centideg_to_rad(q.gripperCentiDeg)});
    if (!ik.reachable) return;
    for (int i = 0; i < joint_count; ++i) ik.joints[i] = clamp_joint(i, ik.joints[i]);
    tracker.set_targets(ik.joints);
}

void list_missions(Responder& reply, const ws::ListMissionsRequest::Payload&) {
    std::array<MissionSummary, 32> list{};
    const std::size_t count = missions::list(list);
    std::size_t pos = 0, n = 0;
    for (; n < count; ++n) {
        const ws::MissionSummary::Payload item{.missionIndex = list[n].index, .name = list[n].name.data()};
        const std::size_t next = ws::AppendListMissionsResponseMissionsMissionSummaryElement(item, build.data(), pos, build.size());
        if (next == 0) break;  // full: the rest of the list is cut
        pos = next;
    }
    reply.Send(ws::ListMissionsResponse::Encode,
               ws::ListMissionsResponse::Payload{.missionsData = build.data(), .missionsCount = n, .missionsDataSize = pos});
}

void get_mission(Responder& reply, const ws::GetMissionRequest::Payload& q) {
    ws::GetMissionResponse::Payload p{.found = false, .missionIndex = q.missionIndex,
                                      .name = "", .stepsData = nullptr, .stepsCount = 0, .stepsDataSize = 0};
    ws::Mission::Payload m{};
    const std::size_t size = running ? 0 : missions::load(q.missionIndex, mission_buffer);
    if (size != 0 && ws::Mission::Decode(mission_buffer.data(), size, m)) {
        p.found = true;
        p.name = m.name;
        p.stepsData = m.stepsData;
        p.stepsCount = m.stepsCount;
        p.stepsDataSize = m.stepsDataSize;
    }
    reply.Send(ws::GetMissionResponse::Encode, p);
}

void save_mission(Responder& reply, const ws::SaveMissionRequest::Payload& q) {
    const bool ok = missions::save(q.missionIndex, q.name, {q.stepsData, q.stepsDataSize}, q.stepsCount);
    reply.Send(ws::SaveMissionResponse::Encode,
               ws::SaveMissionResponse::Payload{.success = ok, .errorCode = static_cast<std::int16_t>(ok ? 0 : -1)});
}

void delete_mission(Responder& reply, const ws::DeleteMissionRequest::Payload& q) {
    reply.Send(ws::DeleteMissionResponse::Encode, ws::DeleteMissionResponse::Payload{.success = missions::remove(q.missionIndex)});
}

void mission_gpio_list(Responder& reply, const ws::GetMissionGpioListRequest::Payload&) {
    std::size_t pos = 0;
    for (const char* name : mission_gpio_names) {
        const std::size_t l = std::strlen(name) + 1;
        std::memcpy(build.data() + pos, name, l);
        pos += l;
    }
    reply.Send(ws::GetMissionGpioListResponse::Encode,
               ws::GetMissionGpioListResponse::Payload{.namesData = build.data(), .namesCount = mission_gpio_names.size(),
                                                       .namesDataSize = pos});
}

void handle(Responder& reply, const WsProtocol::FrameHeader& header, std::span<const std::uint8_t> frame) {
    const auto on = [&](auto decode, auto handler) { WsProtocol::Dispatch(reply, frame.data(), frame.size(), decode, handler); };
    switch (header.messageTypeId) {
        case ws::StartTeachModeRequest::TYPE_ID: return on(ws::StartTeachModeRequest::Decode, start_teach_mode);
        case ws::StopTeachModeRequest::TYPE_ID: return on(ws::StopTeachModeRequest::Decode, stop_teach_mode);
        case ws::JointJogTarget::TYPE_ID: return on(ws::JointJogTarget::Decode, joint_jog);
        case ws::CartesianJogTarget::TYPE_ID: return on(ws::CartesianJogTarget::Decode, cartesian_jog);
        case ws::ListMissionsRequest::TYPE_ID: return on(ws::ListMissionsRequest::Decode, list_missions);
        case ws::GetMissionRequest::TYPE_ID: return on(ws::GetMissionRequest::Decode, get_mission);
        case ws::SaveMissionRequest::TYPE_ID: return on(ws::SaveMissionRequest::Decode, save_mission);
        case ws::DeleteMissionRequest::TYPE_ID: return on(ws::DeleteMissionRequest::Decode, delete_mission);
        case ws::GetMissionGpioListRequest::TYPE_ID: return on(ws::GetMissionGpioListRequest::Decode, mission_gpio_list);
        case ws::ServoPingRequest::TYPE_ID: return on(ws::ServoPingRequest::Decode, servo_ping);
        case ws::ServoReadRequest::TYPE_ID: return on(ws::ServoReadRequest::Decode, servo_read);
        case ws::ServoWriteRequest::TYPE_ID: return on(ws::ServoWriteRequest::Decode, servo_write);
        case ws::ServoSetIdRequest::TYPE_ID: return on(ws::ServoSetIdRequest::Decode, servo_set_id);
        case ws::ServoServiceEndRequest::TYPE_ID: return on(ws::ServoServiceEndRequest::Decode, servo_service_end);
        default: return reply.Error(WsProtocol::ErrorCode::UnknownMessage, "unknown message");
    }
}

std::uint32_t next_pose = 0;

void pose_broadcast(std::uint32_t now) {
    if (!teach_mode || !rtos::reached(now, next_pose)) {
        return;
    }
    next_pose = now + 100;
    const Joints j = tracker.current();
    const Pose p = forward(j);
    ws::PoseFeedback::Payload f{};
    for (int i = 0; i < joint_count; ++i) f.jointAnglesCentiDeg[i] = rad_to_centideg(j[i]);
    f.xMm = static_cast<std::int16_t>(std::lround(p.x_mm));
    f.yMm = static_cast<std::int16_t>(std::lround(p.y_mm));
    f.zMm = static_cast<std::int16_t>(std::lround(p.z_mm));
    f.pitchCentiDeg = rad_to_centideg(p.pitch);
    f.rollCentiDeg = rad_to_centideg(p.roll);
    std::copy(servo_status.begin(), servo_status.end(), f.servoStatus);
    std::array<std::uint8_t, 64> buf{};
    if (const std::size_t n = ws::PoseFeedback::Encode(f, buf.data(), buf.size()); n > 0) {
        web::broadcast_from_io(std::span(buf).first(n));
    }
}

}  // namespace

void setup() noexcept {
    servo_uart.start();
    enable_irq(hw::ServoUart::irq, irq_priority_net);
    probe_servos();
    (void)missions::mount();  // the SD card; without one the missions come when it does (missions.hpp)
}

void cycle(std::uint32_t now) noexcept {
    if (teach_mode && plc::iec_controls()) {
        teach_mode = false;  // switched to IEC: jogging ends, the arm holds its position
        RTOS_LOG_INFO("roarm: teach mode ended: the IEC program is the control source");
    }
    requests.drain(answer, handle);
    double dt = last_tick == 0 ? 0.05 : (now - last_tick) / 1000.0;
    last_tick = now;
    if (!(dt > 0.0) || dt > 1.0) dt = 0.05;
    mission_control(now);
    if (running) {
        tick_mission(now);
    }
    tracker.tick(dt);
    if (service_until != 0 && !service_active(now)) {
        RTOS_LOG_WARN("roarm: no servo request for %u s", static_cast<unsigned>(service_hold_ms / 1000));
        end_service();
    }
    if (!service_active(now)) {
        servo_io();  // commissioning: the page has the bus, the arm rests
    }
    pose_broadcast(now);
}

void post(net::Server::SessionId id, WsProtocol::Responder& reply, std::span<const std::uint8_t> message) noexcept {
    requests.post(id, reply, message);
}

}  // namespace fcu::roarm

extern "C" void FCU_SERVO_UART_IRQ_HANDLER() noexcept { fcu::roarm::servo_uart.on_irq(); }
