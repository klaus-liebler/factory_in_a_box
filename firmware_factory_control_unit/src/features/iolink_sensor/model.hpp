// Simulated reflex light barrier "RL-16 IOL" (teaching model, after the SICK W16 and the IO-Link Smart
// Sensor Profile) on port X1 of a simulated IO-Link master, at the conveyor of the Factory-in-a-Box.
// The device model only: no registers, no rtos, no heap - the host tests run it on the PC
// (tests/host/iolink_sensor_test.cpp); iolink_sensor.cpp maps it onto the register block 500..599.
// Reference: the browser prototype io-link-sensor/quelle/src/model.js (same behaviour, same numbers).
//
// Time runs in steps of 1 ms (step_ms): the time functions, short objects, the dynamic teach.
// The device's parameters follow its IODD (indices/subindices, see the table in model.cpp):
//   2 System Command, 12 Device Access Locks, 16..26 identification and tags, 36/37 device status,
//   40 process data, 58..63 Smart Sensor Profile (teach channel, teach result, SSC1/SSC2),
//   80.. vendor specific (teach sensitivity, outputs, time function, diagnosis).
#pragma once

#include <array>
#include <type_traits>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fcu::iolink_sensor {

inline constexpr std::uint16_t vendor_id = 0x0F1A;      ///< invented, no registered vendor
inline constexpr std::uint32_t device_id = 0x00A216;    ///< RL-16 IOL
inline constexpr std::uint32_t device_id_alt = 0x00A217;  ///< RL-16 IOL-T (exercise "wrong device plugged")

/// ISDU error codes (ErrorType 0x80xx of the IO-Link specification) and two of the master (0x70xx,
/// chosen here): the port does not talk IO-Link with the device.
namespace isdu_error {
inline constexpr std::uint16_t ok = 0;
inline constexpr std::uint16_t index = 0x8011;        ///< index not available
inline constexpr std::uint16_t subindex = 0x8012;     ///< subindex not available
inline constexpr std::uint16_t busy = 0x8020;         ///< service temporarily not available
inline constexpr std::uint16_t local_ui = 0x8021;     ///< ... because of the local operation
inline constexpr std::uint16_t denied = 0x8023;       ///< access denied
inline constexpr std::uint16_t range = 0x8030;        ///< value out of range
inline constexpr std::uint16_t too_long = 0x8033;     ///< parameter length overrun
inline constexpr std::uint16_t too_short = 0x8034;    ///< parameter length underrun
inline constexpr std::uint16_t no_function = 0x8035;  ///< function not available
inline constexpr std::uint16_t invalid_set = 0x8040;  ///< invalid parameter set
inline constexpr std::uint16_t port_mode = 0x7001;    ///< master: port not in IO-Link mode
inline constexpr std::uint16_t no_comm = 0x7002;      ///< master: no communication with the device
}  // namespace isdu_error

/// Event codes (device: standard and vendor specific; master/port: 0x18xx).
namespace event_code {
inline constexpr std::uint16_t temperature = 0x4210, short_circuit = 0x7710, cleaning = 0x8C40,
                               weak_signal = 0x8C30, local_change = 0x8CA1, teach_failed = 0x8CA5,
                               teach_timeout = 0x8DC0, ds_upload_request = 0xFF91, port_no_device = 0x1800,
                               port_vendor_id = 0x1802, port_device_id = 0x1803, ds_restored = 0x1809,
                               ds_saved = 0x180A, ds_locked = 0x180B;
}

enum class EventMode : std::uint8_t { single = 1, appears = 2, disappears = 3 };
struct Event {
    std::uint16_t code = 0;
    EventMode mode = EventMode::single;
    bool master = false;  ///< from the master (port), else from the device
};

enum class PortState : std::uint8_t { off = 0, startup = 1, operate = 2, di = 3, no_device = 4, error = 5 };
enum class ObjectType : std::uint8_t { none = 0, wood = 1, acrylic = 2, foil = 3, metal = 4, flat = 5 };
inline constexpr std::size_t object_type_count = 5;
/// Width along the belt and height in m, transmission (0 opaque).
struct ObjectSpec {
    float w, h, transmission;
};
[[nodiscard]] constexpr ObjectSpec object_spec(ObjectType t) noexcept {
    switch (t) {
        case ObjectType::acrylic: return {0.025f, 0.025f, 0.62f};
        case ObjectType::foil: return {0.040f, 0.020f, 0.86f};
        case ObjectType::flat: return {0.030f, 0.008f, 0.0f};
        default: return {0.025f, 0.025f, 0.0f};  // wood, metal
    }
}

/// Feedback of the teach for the LEDs (blue bar, yellow).
enum class Flash : std::uint8_t { none = 0, ok = 1, fail = 2, abort = 3, locked = 4 };

// Belt geometry (factory-data.ts, part "conveyor"), in m along the belt
inline constexpr float belt_x0 = -0.150f, belt_x1 = 0.380f;
inline constexpr float beam_x = 0.304f;     ///< position of the beam along the belt: upstream face of the second hanger (sorting bridge, x 0.313..0.343), shortly before the chute
inline constexpr float beam_diam = 0.008f;  ///< light spot at the belt

using Tag = std::array<char, 33>;  ///< StringT of 32 bytes, NUL terminated here

/// The parameters in the data storage (backed up and restored by the master).
struct DsParams {
    std::uint16_t sp1 = 6000, sp2 = 0;
    std::uint8_t logic1 = 0, mode1 = 1;
    std::uint16_t hyst1 = 0;
    std::uint16_t sp1b = 9000, sp2b = 0;
    std::uint8_t logic2 = 0, mode2 = 0;
    std::uint16_t hyst2 = 0;
    std::uint8_t teach_mode = 0, timer_mode = 0;
    std::uint16_t time1 = 100, time2 = 100;
    std::uint8_t pin2_cfg = 1, out_type = 3, out_type2 = 3, qor_warn = 15;
    Tag app_tag{"***"}, func_tag{"***"}, loc_tag{"***"};
    std::uint8_t reserved = 0;  ///< fills the padding: Stored copies the struct's bytes into the flash
    bool operator==(const DsParams&) const = default;
};

/// All parameters: plus the ones outside the data storage.
struct Params : DsParams {
    bool lock_param = false, lock_ds = false, lock_ui = false;
    std::uint8_t find_me = 0, sender_off = 0, teach_ch = 0;
};
static_assert(std::has_unique_object_representations_v<DsParams> && sizeof(Params) == sizeof(DsParams) + 6,
              "no padding bytes: Stored copies and compares the structs' bytes");

struct Port {
    std::uint8_t mode = 3;        ///< 0 deactivated, 1 DI, 3 IO-Link
    std::uint8_t validation = 1;  ///< 0 none, 1 type compatible (vendor + device ID), 2 identical (+ serial)
    std::uint8_t ds_mode = 1;     ///< 0 off, 1 backup + restore, 2 restore only
    PortState state = PortState::startup;
    bool ds_valid = false;
    std::uint32_t ds_device_id = 0;
    DsParams ds{};
    std::uint32_t expected_device_id = device_id, expected_serial = 0;
};

/// What survives a restart of the FCU (NVS key "iolsens.params", iolink_sensor.cpp), as on the real devices:
/// the sensor's parameters, its identity (serial, device ID) and knob position, and the master's port
/// configuration with its data storage copy. Plain bytes: the NVS needs a type without padding.
/// `layout` 0 = nothing stored; another layout (other parameter structs) discards the stored values.
struct Stored {
    std::uint32_t serial = 0, device_id = 0, ds_device_id = 0, expected_device_id = 0, expected_serial = 0;
    std::uint16_t layout = 0;
    std::uint8_t knob = 2, port_mode = 3, validation = 1, ds_mode = 1, ds_valid = 0, reserved0 = 0;
    std::array<std::uint8_t, sizeof(Params)> params{};
    std::array<std::uint8_t, sizeof(DsParams)> ds{};
    std::array<std::uint8_t, (4 - (sizeof(Params) + sizeof(DsParams)) % 4) % 4> reserved1{};
    friend constexpr bool operator==(const Stored&, const Stored&) = default;
};
static_assert(std::has_unique_object_representations_v<Stored>, "the NVS stores the bytes as they are");

/// Layout of Stored: changes with the parameter structs (FNV-1a over their sizes and a version), never 0.
[[nodiscard]] consteval std::uint16_t stored_layout() noexcept {
    std::uint32_t h = 2166136261u;
    for (const std::size_t v : {std::size_t{1}, sizeof(Params), sizeof(DsParams), sizeof(Stored)}) h = (h ^ (v & 0xFFu)) * 16777619u;
    const auto folded = static_cast<std::uint16_t>(h ^ (h >> 16));
    return folded == 0 ? 1 : folded;
}

struct Object {
    ObjectType type = ObjectType::none;
    float x = 0;  ///< centre along the belt, m
};

struct Scene {
    bool speed_from_conveyor = false;  ///< the belt speed follows ConveyorPwm (0..1000 = 0..120 mm/s)
    float speed = 60;                  ///< mm/s, manual
    std::uint16_t conveyor_pwm = 0;    ///< 0..1000
    std::uint8_t objects_mode = 1;     ///< 0 none, 1..5 one ObjectType, 6 mixed
    float gap = 90;                    ///< mm between the objects
    bool run = true;
    float dist = 0.19f;   ///< m sensor - reflector
    float align = 0;      ///< deg misalignment
    float beam_h = 15;    ///< mm above the belt
    float dirt_rate = 0;  ///< %/min
    float dirt = 0;       ///< 0..0.95
    ObjectType hold = ObjectType::none;  ///< held into the beam by hand
    bool real_object = false;           ///< the FCU's real light barrier is interrupted
    static constexpr std::size_t max_objects = 8;
    std::array<Object, max_objects> objects{};
    std::size_t object_count = 0;
    float since_spawn = 1e9f;  ///< m
};

struct Faults {
    bool short_circuit = false, cable = false, hot = false;
};

/// Result of an ISDU read: the bytes in the caller's buffer.
struct IsduRead {
    std::uint16_t error = isdu_error::ok;
    std::size_t length = 0;
};
inline constexpr std::size_t isdu_max = 48;  ///< the longest parameter (Product Text)

class Sensor {
public:
    explicit Sensor(std::uint32_t seed = 1) noexcept;
    void reset(std::uint32_t seed) noexcept;

    /// Advance by `ms` steps of 1 ms.
    void step_ms(std::uint32_t ms) noexcept;

    // ---- acyclic access through the master (ISDU)
    [[nodiscard]] IsduRead isdu_read(std::uint16_t index, std::uint8_t subindex, std::span<std::uint8_t> out) noexcept;
    [[nodiscard]] std::uint16_t isdu_write(std::uint16_t index, std::uint8_t subindex,
                                           std::span<const std::uint8_t> data) noexcept;
    /// Index 2: one byte.
    [[nodiscard]] std::uint16_t command(std::uint8_t code) noexcept {
        const std::uint8_t b[1] = {code};
        return isdu_write(2, 0, b);
    }

    // ---- local operation at the device
    void set_knob(std::uint8_t pos) noexcept;  ///< 0 L, 1 D, 2 M
    void button(bool down) noexcept;            ///< teach button: 1..3 s = teach, > 3 s abort
    [[nodiscard]] std::uint32_t button_held() const noexcept;

    // ---- master port X1
    void set_port(std::uint8_t mode, std::uint8_t validation, std::uint8_t ds_mode) noexcept;
    void adopt_device() noexcept;  ///< the plugged device becomes the expected one
    void clear_ds() noexcept;
    void swap_device(bool other_type) noexcept;  ///< a new device from the factory
    void set_fault(int which, bool on) noexcept;  ///< 0 short circuit, 1 cable, 2 overtemperature

    // ---- non-volatile memory (sensor EEPROM, master configuration)
    void stored(Stored& out) const noexcept;  ///< into `out`: about 300 bytes, kept off the stack
    /// After reset(): take over what was stored and start the port again. False: nothing or another layout
    /// stored, or a value out of range - the device stays as from the factory.
    bool restore(const Stored& s) noexcept;

    /// A second evaluation with the same device: parameters, port, knob, faults and the optics of `other`'s
    /// scene (distance, alignment, dirt, beam height), but an empty belt - only `real_object` (set by the
    /// caller) interrupts the beam. Each cycle before step_ms(); keeps its own switching and timer state.
    void mirror(const Sensor& other) noexcept;

    // ---- scene
    Scene& scene() noexcept { return scene_; }
    const Scene& scene() const noexcept { return scene_; }
    void clean() noexcept { scene_.dirt = 0; }
    void add_object(ObjectType type) noexcept;
    [[nodiscard]] float belt_speed() const noexcept;  ///< m/s

    // ---- state
    [[nodiscard]] const Params& params() const noexcept { return p_; }
    [[nodiscard]] const Port& port() const noexcept { return port_; }
    [[nodiscard]] const Faults& faults() const noexcept { return faults_; }
    [[nodiscard]] float level() const noexcept { return level_; }
    [[nodiscard]] bool q1() const noexcept { return q1_; }
    [[nodiscard]] bool ql2() const noexcept { return ql2_; }
    [[nodiscard]] std::uint16_t pd_word() const noexcept;
    [[nodiscard]] std::uint8_t device_status() const noexcept;
    [[nodiscard]] std::uint8_t teach_result() const noexcept;
    [[nodiscard]] std::uint16_t qor_centi() const noexcept;  ///< quality of run x 0.01
    [[nodiscard]] std::uint8_t qot1() const noexcept { return qot1_; }
    [[nodiscard]] std::uint8_t qot2() const noexcept { return qot2_; }
    [[nodiscard]] float temperature() const noexcept { return temp_; }
    [[nodiscard]] std::uint32_t switch_count() const noexcept { return switch_count_; }
    [[nodiscard]] std::uint32_t hours_total() const noexcept;
    [[nodiscard]] std::uint32_t hours_since_reset() const noexcept;
    [[nodiscard]] std::uint32_t serial() const noexcept { return serial_; }
    [[nodiscard]] std::uint32_t plugged_device_id() const noexcept { return dev_id_; }
    [[nodiscard]] std::uint8_t knob() const noexcept { return knob_; }
    [[nodiscard]] Flash flash() const noexcept { return t_ < flash_until_ ? flash_ : Flash::none; }
    [[nodiscard]] bool comm_ok() const noexcept { return port_.mode == 3 && port_.state == PortState::operate; }
    [[nodiscard]] bool powered() const noexcept { return !faults_.cable && port_.mode != 0; }
    [[nodiscard]] std::uint64_t now_ms() const noexcept { return t_; }
    /// Pending events (device status details, index 37), up to 3 shown.
    [[nodiscard]] std::span<const std::uint16_t> active_events() const noexcept { return {active_.data(), active_count_}; }
    /// Events in order: `event_seq()` counts them all; the last `event_history` are kept.
    static constexpr std::size_t event_history = 32;
    [[nodiscard]] std::uint32_t event_seq() const noexcept { return event_seq_; }
    /// The event with sequence number `seq` (event_seq()-event_history <= seq < event_seq()).
    [[nodiscard]] Event event(std::uint32_t seq) const noexcept { return events_[seq % event_history]; }

private:
    void emit(std::uint16_t code, EventMode mode, bool master = false) noexcept;
    void appear(std::uint16_t code) noexcept;
    void disappear(std::uint16_t code) noexcept;
    [[nodiscard]] bool active(std::uint16_t code) const noexcept;
    void startup() noexcept;
    void data_storage_check() noexcept;
    void request_upload() noexcept;
    void ds_save() noexcept;
    [[nodiscard]] std::uint8_t eff_logic1() const noexcept;
    [[nodiscard]] std::uint8_t teach_channel() const noexcept { return p_.teach_ch == 2 ? 2 : 1; }
    bool teach_single(std::uint8_t ch) noexcept;
    bool teach_apply(std::uint8_t ch, float a, float b) noexcept;
    void teach_fail() noexcept;
    [[nodiscard]] std::uint16_t system_command(std::uint8_t code) noexcept;
    void factory_defaults(bool keep_tags) noexcept;
    void tick() noexcept;
    bool timer(bool in) noexcept;
    [[nodiscard]] float coverage(const Object& o) const noexcept;
    [[nodiscard]] float transmission() const noexcept;
    [[nodiscard]] float free_level() const noexcept;
    [[nodiscard]] float random01() noexcept;
    [[nodiscard]] std::uint32_t new_serial() noexcept;

    Params p_{};
    Port port_{};
    Scene scene_{};
    Faults faults_{};
    std::uint32_t rng_ = 1;
    std::uint32_t serial_ = 0, dev_id_ = device_id;
    bool ds_upload_ = false;
    std::uint64_t t_ = 0, schedule_upload_ = 0;
    float level_ = 0, fr_ = 14000, qor_ = 0;
    bool internal1_ = true, internal2_ = false, q1_ = false, ql2_ = false;
    struct {
        bool in = false, out = false;
        std::uint64_t since = 0, pulse_until = 0;
    } timer_;
    bool warn_pending_ = false, clear_pending_ = false;
    std::uint64_t warn_since_ = 0, clear_since_ = 0, last_free_ = 0;
    // teach
    std::uint8_t teach_state_ = 0;
    bool tp1_set_ = false, tp2_set_ = false, dyn_ = false;
    float tp1_ = 0, tp2_ = 0, dyn_min_ = 0, dyn_max_ = 0;
    std::uint64_t dyn_start_ = 0;
    Flash flash_ = Flash::none;
    std::uint64_t flash_until_ = 0;
    bool button_down_ = false;
    std::uint64_t button_since_ = 0;
    std::uint8_t knob_ = 2;
    std::uint32_t switch_count_ = 0;
    float hours_base_ = 18734, hours_reset_base_ = 0;
    float temp_ = 31;
    std::uint8_t qot1_ = 100, qot2_ = 0;
    std::array<std::uint16_t, 8> active_{};
    std::size_t active_count_ = 0;
    std::array<Event, event_history> events_{};
    std::uint32_t event_seq_ = 0;

    friend struct ParamAccess;
};

/// Switching signal channel of the Smart Sensor Profile: the "internal" state (level high).
/// mode 1 single point, 2 window, 3 two point; hysteresis 0 = automatic (10 % of SP1).
[[nodiscard]] bool eval_ssc(float level, std::uint16_t sp1, std::uint16_t sp2, std::uint8_t mode, std::uint16_t hyst,
                            bool prev) noexcept;

}  // namespace fcu::iolink_sensor
