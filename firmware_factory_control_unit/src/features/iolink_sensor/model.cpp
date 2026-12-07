// The device model of the RL-16 IOL (see model.hpp).
#include "iolink_sensor/model.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string_view>

namespace fcu::iolink_sensor {

// ================================================================== IODD: the parameters by index
namespace {

using namespace std::string_view_literals;

enum class Ty : std::uint8_t { u, i, b, s };
enum class Acc : std::uint8_t { ro, wo, rw };
enum class K : std::uint8_t {
    sys_cmd, lock_param, lock_ds, lock_ui, vendor_name, vendor_text, product_name, product_id, product_text, serial,
    hw_rev, fw_rev, app_tag, func_tag, loc_tag, dev_status, det_status, pd_in, teach_ch, teach_state, flag_tp1,
    flag_tp2, sp1, sp2, logic1, mode1, hyst1, sp1b, sp2b, logic2, mode2, hyst2, teach_mode, out_type, out_type2,
    sender_off, pin2_cfg, knob, timer_mode, time1, time2, qor_warn, qot1, qot2, qor, temp, level, hours_total,
    hours_reset, switch_count, find_me,
};

/// One value: a simple parameter (sub 0) or an element of a record (bit offset from the record's LSB,
/// big endian on the line, as the IODD describes it).
struct Var {
    std::uint16_t idx;
    std::uint8_t sub;
    K key;
    Ty ty;
    std::uint16_t bits;
    std::uint8_t offset;
    std::int32_t min = 0, max = -1;  ///< range; max < min: none
    std::uint16_t enums = 0;         ///< bit v set: value v allowed; 0: no list
    bool ds = false;                 ///< in the data storage
};
/// One index: its length in bytes (strings: the maximum), access, whether a record.
struct Param {
    std::uint16_t idx;
    std::uint8_t bytes;
    Acc acc;
    bool record;
};

constexpr Param params[] = {
    {2, 1, Acc::wo, false},     {12, 2, Acc::rw, true},     {16, 16, Acc::ro, false},   {17, 40, Acc::ro, false},
    {18, 16, Acc::ro, false},   {19, 12, Acc::ro, false},   {20, 48, Acc::ro, false},   {21, 8, Acc::ro, false},
    {22, 4, Acc::ro, false},    {23, 8, Acc::ro, false},    {24, 32, Acc::rw, false},   {25, 32, Acc::rw, false},
    {26, 32, Acc::rw, false},   {36, 1, Acc::ro, false},    {37, 9, Acc::ro, false},    {40, 2, Acc::ro, false},
    {58, 1, Acc::rw, false},    {59, 1, Acc::ro, true},     {60, 4, Acc::rw, true},     {61, 4, Acc::rw, true},
    {62, 4, Acc::rw, true},     {63, 4, Acc::rw, true},     {80, 1, Acc::rw, false},    {91, 1, Acc::rw, false},
    {92, 1, Acc::rw, false},    {97, 1, Acc::rw, false},    {121, 1, Acc::rw, false},   {123, 1, Acc::ro, false},
    {1085, 1, Acc::rw, false},  {1087, 2, Acc::rw, false},  {1088, 2, Acc::rw, false},  {179, 1, Acc::rw, false},
    {114, 2, Acc::ro, true},    {115, 2, Acc::ro, false},   {154, 1, Acc::ro, false},   {180, 2, Acc::ro, false},
    {190, 8, Acc::ro, true},    {191, 4, Acc::ro, false},   {204, 1, Acc::rw, false},
};

constexpr Var vars[] = {
    {2, 0, K::sys_cmd, Ty::u, 8, 0},
    {12, 1, K::lock_param, Ty::b, 1, 0},
    {12, 2, K::lock_ds, Ty::b, 1, 1},
    {12, 4, K::lock_ui, Ty::b, 1, 3},
    {16, 0, K::vendor_name, Ty::s, 16 * 8, 0},
    {17, 0, K::vendor_text, Ty::s, 40 * 8, 0},
    {18, 0, K::product_name, Ty::s, 16 * 8, 0},
    {19, 0, K::product_id, Ty::s, 12 * 8, 0},
    {20, 0, K::product_text, Ty::s, 48 * 8, 0},
    {21, 0, K::serial, Ty::s, 8 * 8, 0},
    {22, 0, K::hw_rev, Ty::s, 4 * 8, 0},
    {23, 0, K::fw_rev, Ty::s, 8 * 8, 0},
    {24, 0, K::app_tag, Ty::s, 32 * 8, 0, 0, -1, 0, true},
    {25, 0, K::func_tag, Ty::s, 32 * 8, 0, 0, -1, 0, true},
    {26, 0, K::loc_tag, Ty::s, 32 * 8, 0, 0, -1, 0, true},
    {36, 0, K::dev_status, Ty::u, 8, 0},
    {37, 0, K::det_status, Ty::u, 72, 0},
    {40, 0, K::pd_in, Ty::u, 16, 0},
    {58, 0, K::teach_ch, Ty::u, 8, 0, 0, -1, 0b111},
    {59, 1, K::teach_state, Ty::u, 4, 0},
    {59, 2, K::flag_tp1, Ty::b, 1, 4},
    {59, 3, K::flag_tp2, Ty::b, 1, 5},
    {60, 1, K::sp1, Ty::u, 16, 16, 100, 16000, 0, true},
    {60, 2, K::sp2, Ty::u, 16, 0, 0, 16000, 0, true},
    {61, 1, K::logic1, Ty::u, 8, 24, 0, -1, 0b11, true},
    {61, 2, K::mode1, Ty::u, 8, 16, 0, -1, 0b1111, true},
    {61, 3, K::hyst1, Ty::u, 16, 0, 0, 4000, 0, true},
    {62, 1, K::sp1b, Ty::u, 16, 16, 100, 16000, 0, true},
    {62, 2, K::sp2b, Ty::u, 16, 0, 0, 16000, 0, true},
    {63, 1, K::logic2, Ty::u, 8, 24, 0, -1, 0b11, true},
    {63, 2, K::mode2, Ty::u, 8, 16, 0, -1, 0b1111, true},
    {63, 3, K::hyst2, Ty::u, 16, 0, 0, 4000, 0, true},
    {80, 0, K::teach_mode, Ty::u, 8, 0, 0, -1, 0b111, true},
    {91, 0, K::out_type, Ty::u, 8, 0, 0, -1, 0b1110, true},
    {92, 0, K::out_type2, Ty::u, 8, 0, 0, -1, 0b1110, true},
    {97, 0, K::sender_off, Ty::u, 8, 0, 0, -1, 0b11},
    {121, 0, K::pin2_cfg, Ty::u, 8, 0, 0, -1, 0b1111, true},
    {123, 0, K::knob, Ty::u, 8, 0},
    {1085, 0, K::timer_mode, Ty::u, 8, 0, 0, -1, 0b11111, true},
    {1087, 0, K::time1, Ty::u, 16, 0, 1, 30000, 0, true},
    {1088, 0, K::time2, Ty::u, 16, 0, 1, 30000, 0, true},
    {179, 0, K::qor_warn, Ty::u, 8, 0, 11, 40, 0, true},
    {114, 1, K::qot1, Ty::u, 8, 8},
    {114, 2, K::qot2, Ty::u, 8, 0},
    {115, 0, K::qor, Ty::u, 16, 0},
    {154, 0, K::temp, Ty::i, 8, 0},
    {180, 0, K::level, Ty::u, 16, 0},
    {190, 1, K::hours_total, Ty::u, 32, 32},
    {190, 2, K::hours_reset, Ty::u, 32, 0},
    {191, 0, K::switch_count, Ty::u, 32, 0},
    {204, 0, K::find_me, Ty::u, 8, 0, 0, -1, 0b11},
};

const Param* find_param(std::uint16_t idx) noexcept {
    for (const auto& p : params)
        if (p.idx == idx) return &p;
    return nullptr;
}
const Var* find_var(std::uint16_t idx, std::uint8_t sub) noexcept {
    for (const auto& v : vars)
        if (v.idx == idx && v.sub == sub) return &v;
    return nullptr;
}

constexpr std::string_view vendor_name = "FiaB Lehrmodelle"sv;
constexpr std::string_view vendor_text = "Didaktische Simulation \xE2\x80\x93 kein Originalprodukt"sv;
constexpr std::string_view product_name = "RL-16 IOL"sv;
constexpr std::string_view product_id = "RL16-P2IQ"sv;
constexpr std::string_view product_text = "Reflexions-Lichtschranke, Polfilter, IO-Link, Teach-Taste"sv;
constexpr std::string_view hw_rev = "B1"sv;
constexpr std::string_view fw_rev = "V1.2.0"sv;

// Up to the first NUL, at most size() - 1 characters (std::find: newlib declares no strnlen in strict C++).
std::string_view tag_view(const Tag& t) noexcept {
    const char* end = std::find(t.data(), t.data() + t.size() - 1, '\0');
    return {t.data(), static_cast<std::size_t>(end - t.data())};
}

std::uint64_t big_from(std::span<const std::uint8_t> b) noexcept {
    std::uint64_t n = 0;
    for (auto x : b) n = (n << 8) | x;
    return n;
}
void big_to(std::uint64_t n, std::span<std::uint8_t> out) noexcept {
    for (std::size_t i = 0; i < out.size(); ++i) out[out.size() - 1 - i] = static_cast<std::uint8_t>(n >> (8 * i));
}
std::uint64_t mask(unsigned bits) noexcept { return bits >= 64 ? ~0ull : (1ull << bits) - 1; }

constexpr std::size_t var_bytes(const Var& v) noexcept { return (v.bits + 7u) / 8u; }

}  // namespace

/// The model's values by key (ISDU).
struct ParamAccess {
    static std::int64_t get(const Sensor& s, K k) noexcept {
        const auto& p = s.p_;
        switch (k) {
            case K::lock_param: return p.lock_param;
            case K::lock_ds: return p.lock_ds;
            case K::lock_ui: return p.lock_ui;
            case K::dev_status: return s.device_status();
            case K::pd_in: return s.pd_word();
            case K::teach_ch: return p.teach_ch;
            case K::teach_state: return s.teach_state_;
            case K::flag_tp1: return s.tp1_set_;
            case K::flag_tp2: return s.tp2_set_;
            case K::sp1: return p.sp1;
            case K::sp2: return p.sp2;
            case K::logic1: return p.logic1;
            case K::mode1: return p.mode1;
            case K::hyst1: return p.hyst1;
            case K::sp1b: return p.sp1b;
            case K::sp2b: return p.sp2b;
            case K::logic2: return p.logic2;
            case K::mode2: return p.mode2;
            case K::hyst2: return p.hyst2;
            case K::teach_mode: return p.teach_mode;
            case K::out_type: return p.out_type;
            case K::out_type2: return p.out_type2;
            case K::sender_off: return p.sender_off;
            case K::pin2_cfg: return p.pin2_cfg;
            case K::knob: return s.knob_;
            case K::timer_mode: return p.timer_mode;
            case K::time1: return p.time1;
            case K::time2: return p.time2;
            case K::qor_warn: return p.qor_warn;
            case K::qot1: return s.qot1_;
            case K::qot2: return s.qot2_;
            case K::qor: return s.qor_centi();
            case K::temp: return std::lround(s.temp_);
            case K::level: return std::lround(s.level_);
            case K::hours_total: return s.hours_total();
            case K::hours_reset: return s.hours_since_reset();
            case K::switch_count: return s.switch_count_;
            case K::find_me: return p.find_me;
            default: return 0;
        }
    }
    static void set(Params& p, K k, std::int64_t v) noexcept {
        const auto u8 = static_cast<std::uint8_t>(v);
        const auto u16 = static_cast<std::uint16_t>(v);
        switch (k) {
            case K::lock_param: p.lock_param = v != 0; break;
            case K::lock_ds: p.lock_ds = v != 0; break;
            case K::lock_ui: p.lock_ui = v != 0; break;
            case K::teach_ch: p.teach_ch = u8; break;
            case K::sp1: p.sp1 = u16; break;
            case K::sp2: p.sp2 = u16; break;
            case K::logic1: p.logic1 = u8; break;
            case K::mode1: p.mode1 = u8; break;
            case K::hyst1: p.hyst1 = u16; break;
            case K::sp1b: p.sp1b = u16; break;
            case K::sp2b: p.sp2b = u16; break;
            case K::logic2: p.logic2 = u8; break;
            case K::mode2: p.mode2 = u8; break;
            case K::hyst2: p.hyst2 = u16; break;
            case K::teach_mode: p.teach_mode = u8; break;
            case K::out_type: p.out_type = u8; break;
            case K::out_type2: p.out_type2 = u8; break;
            case K::sender_off: p.sender_off = u8; break;
            case K::pin2_cfg: p.pin2_cfg = u8; break;
            case K::timer_mode: p.timer_mode = u8; break;
            case K::time1: p.time1 = u16; break;
            case K::time2: p.time2 = u16; break;
            case K::qor_warn: p.qor_warn = u8; break;
            case K::find_me: p.find_me = u8; break;
            default: break;
        }
    }
    static std::string_view str(const Sensor& s, K k, std::array<char, 12>& buf) noexcept {
        switch (k) {
            case K::vendor_name: return vendor_name;
            case K::vendor_text: return vendor_text;
            case K::product_name: return product_name;
            case K::product_id: return product_id;
            case K::product_text: return product_text;
            case K::hw_rev: return hw_rev;
            case K::fw_rev: return fw_rev;
            case K::serial: {
                const int n = std::snprintf(buf.data(), buf.size(), "%08lu", static_cast<unsigned long>(s.serial_));
                return {buf.data(), static_cast<std::size_t>(std::max(0, n))};
            }
            case K::app_tag: return tag_view(s.p_.app_tag);
            case K::func_tag: return tag_view(s.p_.func_tag);
            case K::loc_tag: return tag_view(s.p_.loc_tag);
            default: return {};
        }
    }
    static Tag* tag(Params& p, K k) noexcept {
        switch (k) {
            case K::app_tag: return &p.app_tag;
            case K::func_tag: return &p.func_tag;
            case K::loc_tag: return &p.loc_tag;
            default: return nullptr;
        }
    }
};

// ================================================================== construction, events
Sensor::Sensor(std::uint32_t seed) noexcept { reset(seed); }

void Sensor::reset(std::uint32_t seed) noexcept {
    rng_ = seed != 0 ? seed : 1;
    p_ = Params{};
    p_.sp1 = 7200;  // taught in at the factory: 50 % of the typical free level
    port_ = Port{};
    scene_ = Scene{};
    faults_ = Faults{};
    serial_ = new_serial();
    dev_id_ = device_id;
    ds_upload_ = false;
    t_ = schedule_upload_ = 0;
    level_ = 0;
    fr_ = 14000;
    qor_ = 0;
    internal1_ = true;
    internal2_ = q1_ = ql2_ = false;
    timer_ = {};
    warn_pending_ = clear_pending_ = false;
    warn_since_ = clear_since_ = last_free_ = 0;
    teach_state_ = 0;
    tp1_set_ = tp2_set_ = dyn_ = false;
    flash_ = Flash::none;
    flash_until_ = 0;
    button_down_ = false;
    knob_ = 2;
    switch_count_ = 0;
    hours_base_ = 18734;
    hours_reset_base_ = 0;
    temp_ = 31;
    qot1_ = 100;
    qot2_ = 0;
    active_count_ = 0;
    events_ = {};
    event_seq_ = 0;
    port_.expected_serial = serial_;
    startup();
}

float Sensor::random01() noexcept {
    rng_ ^= rng_ << 13;
    rng_ ^= rng_ >> 17;
    rng_ ^= rng_ << 5;
    return static_cast<float>(rng_ >> 8) / static_cast<float>(1u << 24);
}
std::uint32_t Sensor::new_serial() noexcept { return 2600000u + static_cast<std::uint32_t>(random01() * 99999.0f); }

void Sensor::emit(std::uint16_t code, EventMode mode, bool master) noexcept {
    events_[event_seq_ % event_history] = Event{code, mode, master};
    ++event_seq_;
}
bool Sensor::active(std::uint16_t code) const noexcept {
    return std::find(active_.begin(), active_.begin() + static_cast<std::ptrdiff_t>(active_count_), code) !=
           active_.begin() + static_cast<std::ptrdiff_t>(active_count_);
}
void Sensor::appear(std::uint16_t code) noexcept {
    if (active(code) || active_count_ == active_.size()) return;
    active_[active_count_++] = code;
    if (comm_ok()) emit(code, EventMode::appears);
}
void Sensor::disappear(std::uint16_t code) noexcept {
    auto end = active_.begin() + static_cast<std::ptrdiff_t>(active_count_);
    auto it = std::find(active_.begin(), end, code);
    if (it == end) return;
    std::move(it + 1, end, it);
    --active_count_;
    if (comm_ok()) emit(code, EventMode::disappears);
}

// ================================================================== port, master, data storage
void Sensor::startup() noexcept {
    if (port_.mode == 0) {
        port_.state = PortState::off;
        return;
    }
    if (faults_.cable) {
        port_.state = PortState::no_device;
        return;
    }
    if (port_.mode == 1) {
        port_.state = PortState::di;
        return;
    }
    if (port_.validation >= 1 && dev_id_ != port_.expected_device_id) {
        port_.state = PortState::error;
        emit(event_code::port_device_id, EventMode::appears, true);
        return;
    }
    if (port_.validation == 2 && serial_ != port_.expected_serial) {
        port_.state = PortState::error;
        emit(event_code::port_device_id, EventMode::appears, true);
        return;
    }
    port_.state = PortState::operate;
    data_storage_check();
}

void Sensor::ds_save() noexcept {
    port_.ds = p_;
    port_.ds_device_id = dev_id_;
    port_.ds_valid = true;
    ds_upload_ = false;
    emit(event_code::ds_saved, EventMode::single, true);
}

void Sensor::data_storage_check() noexcept {
    if (port_.ds_mode == 0) return;
    if ((!port_.ds_valid || ds_upload_) && port_.ds_mode == 1) {
        ds_save();
        return;
    }
    const bool same_type = port_.ds_valid && port_.ds_device_id == dev_id_;
    if (same_type && !(port_.ds == static_cast<const DsParams&>(p_))) {
        if (p_.lock_ds) {
            emit(event_code::ds_locked, EventMode::single, true);
            return;
        }
        static_cast<DsParams&>(p_) = port_.ds;
        emit(event_code::ds_restored, EventMode::single, true);
    }
}

void Sensor::request_upload() noexcept {
    if (p_.lock_ds) return;
    ds_upload_ = true;
    emit(event_code::ds_upload_request, EventMode::single);
    if (port_.ds_mode == 1 && comm_ok()) ds_save();
}

void Sensor::stored(Stored& s) const noexcept {
    s = Stored{};  // no padding (static_assert at Stored): all bytes defined
    s.serial = serial_;
    s.device_id = dev_id_;
    s.ds_device_id = port_.ds_device_id;
    s.expected_device_id = port_.expected_device_id;
    s.expected_serial = port_.expected_serial;
    s.layout = stored_layout();
    s.knob = knob_;
    s.port_mode = port_.mode;
    s.validation = port_.validation;
    s.ds_mode = port_.ds_mode;
    s.ds_valid = port_.ds_valid ? 1 : 0;
    // the structs as bytes (they have no padding, static_assert at Params)
    std::memcpy(s.params.data(), &p_, sizeof p_);
    std::memcpy(s.ds.data(), &port_.ds, sizeof port_.ds);
}

void Sensor::mirror(const Sensor& o) noexcept {
    p_ = o.p_;
    port_ = o.port_;
    knob_ = o.knob_;
    faults_ = o.faults_;
    serial_ = o.serial_;
    dev_id_ = o.dev_id_;
    const bool real = scene_.real_object;
    scene_.dist = o.scene_.dist;
    scene_.align = o.scene_.align;
    scene_.beam_h = o.scene_.beam_h;
    scene_.dirt = o.scene_.dirt;
    scene_.dirt_rate = 0;
    scene_.objects_mode = 0;
    scene_.object_count = 0;
    scene_.hold = ObjectType::none;
    scene_.run = false;
    scene_.real_object = real;
}

bool Sensor::restore(const Stored& s) noexcept {
    if (s.layout != stored_layout()) return false;
    // ParamAccess checks ranges for ISDU writes; here the bytes come from this firmware's own stored()
    if (s.knob > 2 || (s.port_mode != 0 && s.port_mode != 1 && s.port_mode != 3) || s.validation > 2 || s.ds_mode > 2 ||
        (s.device_id != device_id && s.device_id != device_id_alt)) {
        return false;
    }
    Params p{};
    std::memcpy(&p, s.params.data(), sizeof p);
    DsParams d{};
    std::memcpy(&d, s.ds.data(), sizeof d);
    p_ = p;
    serial_ = s.serial;
    dev_id_ = s.device_id;
    knob_ = s.knob;
    port_.mode = s.port_mode;
    port_.validation = s.validation;
    port_.ds_mode = s.ds_mode;
    port_.ds_valid = s.ds_valid != 0;
    port_.ds_device_id = s.ds_device_id;
    port_.ds = d;
    port_.expected_device_id = s.expected_device_id;
    port_.expected_serial = s.expected_serial;
    events_ = {};
    event_seq_ = 0;
    active_count_ = 0;
    startup();
    return true;
}

void Sensor::set_port(std::uint8_t mode, std::uint8_t validation, std::uint8_t ds_mode) noexcept {
    port_.mode = mode;
    port_.validation = validation;
    port_.ds_mode = ds_mode;
    startup();
}
void Sensor::adopt_device() noexcept {
    port_.expected_device_id = dev_id_;
    port_.expected_serial = serial_;
    startup();
}
void Sensor::clear_ds() noexcept { port_.ds_valid = false; }

void Sensor::swap_device(bool other_type) noexcept {
    p_ = Params{};
    p_.sp1 = 7200;
    serial_ = new_serial();
    dev_id_ = other_type ? device_id_alt : device_id;
    ds_upload_ = false;
    schedule_upload_ = 0;
    switch_count_ = 0;
    hours_base_ = 3;
    hours_reset_base_ = 0;
    qot1_ = 100;
    qot2_ = 0;
    active_count_ = 0;
    fr_ = 14000;
    teach_state_ = 0;
    tp1_set_ = tp2_set_ = dyn_ = false;
    flash_ = Flash::none;
    faults_.short_circuit = faults_.hot = false;
    startup();
}

void Sensor::set_fault(int which, bool on) noexcept {
    switch (which) {
        case 0: faults_.short_circuit = on; break;
        case 1:
            if (faults_.cable == on) return;
            faults_.cable = on;
            emit(event_code::port_no_device, on ? EventMode::appears : EventMode::disappears, true);
            if (on) port_.state = PortState::no_device;
            else startup();
            break;
        case 2: faults_.hot = on; break;
        default: break;
    }
}

// ================================================================== local operation
void Sensor::set_knob(std::uint8_t pos) noexcept {
    if (pos > 2 || knob_ == pos) return;
    knob_ = pos;
    if (p_.lock_ui || !powered()) return;
    emit(event_code::local_change, EventMode::single);
    if (pos != 2) request_upload();
}

void Sensor::button(bool down) noexcept {
    if (down) {
        if (!button_down_) {
            button_down_ = true;
            button_since_ = t_;
        }
        return;
    }
    if (!button_down_) return;
    button_down_ = false;
    const std::uint64_t held = t_ - button_since_;
    if (p_.lock_ui) {
        flash_ = Flash::locked;
        flash_until_ = t_ + 1200;
        return;
    }
    if (held >= 1000 && held <= 3000) {
        if (teach_single(1)) {
            emit(event_code::local_change, EventMode::single);
            request_upload();
        }
    } else if (held > 3000) {
        flash_ = Flash::abort;
        flash_until_ = t_ + 1000;
    }
}
std::uint32_t Sensor::button_held() const noexcept {
    return button_down_ ? static_cast<std::uint32_t>(t_ - button_since_) : 0;
}

std::uint8_t Sensor::eff_logic1() const noexcept {
    if (!p_.lock_ui && knob_ != 2) return knob_;
    return p_.logic1;
}

// ================================================================== teach
void Sensor::teach_fail() noexcept {
    teach_state_ = 7;
    flash_ = Flash::fail;
    flash_until_ = t_ + 1500;
    emit(event_code::teach_failed, EventMode::single);
}

bool Sensor::teach_single(std::uint8_t ch) noexcept {
    const float lvl = level_;
    if (lvl < 1500) {
        teach_fail();
        return false;
    }
    static constexpr float factors[] = {0.5f, 0.85f, 0.25f};
    const float f = factors[p_.teach_mode < 3 ? p_.teach_mode : 0];
    const auto sp = static_cast<std::uint16_t>(std::lround(lvl * f));
    const auto q = static_cast<std::uint8_t>(std::lround(std::min(100.0f, (1 - f) * 200) * std::min(1.0f, lvl / 6000)));
    if (ch == 2) {
        p_.sp1b = sp;
        qot2_ = q;
    } else {
        p_.sp1 = sp;
        qot1_ = q;
    }
    fr_ = lvl;
    teach_state_ = ch == 2 ? 2 : 1;
    flash_ = Flash::ok;
    flash_until_ = t_ + 1200;
    return true;
}

bool Sensor::teach_apply(std::uint8_t ch, float a, float b) noexcept {
    const float diff = std::fabs(a - b);
    if (diff < 400) {
        teach_fail();
        return false;
    }
    const auto sp = static_cast<std::uint16_t>(std::lround((a + b) / 2));
    const auto q = static_cast<std::uint8_t>(std::lround(std::min(100.0f, diff / std::max(a, b) * 150)));
    if (ch == 2) {
        p_.sp1b = sp;
        qot2_ = q;
    } else {
        p_.sp1 = sp;
        qot1_ = q;
    }
    teach_state_ = ch == 2 ? 2 : 1;
    flash_ = Flash::ok;
    flash_until_ = t_ + 1200;
    return true;
}

void Sensor::factory_defaults(bool keep_tags) noexcept {
    const Params old = p_;
    p_ = Params{};
    p_.sp1 = 7200;
    if (keep_tags) {
        p_.app_tag = old.app_tag;
        p_.func_tag = old.func_tag;
        p_.loc_tag = old.loc_tag;
    }
    qot1_ = 100;
    qot2_ = 0;
}

std::uint16_t Sensor::system_command(std::uint8_t code) noexcept {
    const std::uint8_t ch = teach_channel();
    const float lvl = level_;
    if (dyn_ && code != 0x48 && code != 0x4F) return isdu_error::busy;
    switch (code) {
        case 0x41:  // Teach SP1 (single point)
            if (teach_single(ch)) request_upload();
            break;
        case 0x43:  // TP1
            tp1_ = lvl;
            tp1_set_ = true;
            teach_state_ = 4;
            break;
        case 0x44:  // TP2
            tp2_ = lvl;
            tp2_set_ = true;
            teach_state_ = 4;
            break;
        case 0x40:  // Teach Apply
            if (!tp1_set_ || !tp2_set_) {
                teach_state_ = 7;
                emit(event_code::teach_failed, EventMode::single);
                return isdu_error::invalid_set;
            }
            if (teach_apply(ch, tp1_, tp2_)) request_upload();
            tp1_set_ = tp2_set_ = false;
            break;
        case 0x47:  // dynamic teach start
            dyn_ = true;
            dyn_min_ = dyn_max_ = lvl;
            dyn_start_ = t_;
            teach_state_ = 5;
            break;
        case 0x48:  // dynamic teach stop
            if (!dyn_) return isdu_error::busy;
            if (teach_apply(ch, dyn_min_, dyn_max_)) request_upload();
            dyn_ = false;
            break;
        case 0x4F:  // Teach Cancel
            dyn_ = tp1_set_ = tp2_set_ = false;
            teach_state_ = 0;
            break;
        case 0x80: startup(); break;  // Device Reset
        case 0x81:                     // Application Reset
        case 0x82:                     // Restore Factory Settings
            factory_defaults(code == 0x81);
            request_upload();
            break;
        case 0xA0:  // diagnosis counters (vendor specific)
            switch_count_ = 0;
            hours_reset_base_ = static_cast<float>(hours_base_ + static_cast<double>(t_) / 3.6e6);
            break;
        default: return isdu_error::no_function;
    }
    return isdu_error::ok;
}

// ================================================================== status values
std::uint8_t Sensor::device_status() const noexcept {
    if (active(event_code::short_circuit)) return 4;
    if (active(event_code::weak_signal) || active(event_code::temperature)) return 2;
    if (active(event_code::cleaning)) return 1;
    if (p_.sender_off != 0) return 3;
    return 0;
}
std::uint16_t Sensor::pd_word() const noexcept {
    const auto lvl = static_cast<std::uint16_t>(std::min(16383L, std::lround(level_)));
    return static_cast<std::uint16_t>(((lvl & 0x3FFFu) << 2) | (ql2_ ? 2u : 0u) | (q1_ ? 1u : 0u));
}
std::uint8_t Sensor::teach_result() const noexcept {
    return static_cast<std::uint8_t>((teach_state_ & 0x0F) | (tp1_set_ ? 0x10 : 0) | (tp2_set_ ? 0x20 : 0));
}
std::uint16_t Sensor::qor_centi() const noexcept {
    return static_cast<std::uint16_t>(std::clamp(std::lround(qor_ * 100), 0L, 65535L));
}
std::uint32_t Sensor::hours_total() const noexcept {
    return static_cast<std::uint32_t>(hours_base_ + static_cast<double>(t_) / 3.6e6);
}
std::uint32_t Sensor::hours_since_reset() const noexcept {
    return static_cast<std::uint32_t>(hours_base_ + static_cast<double>(t_) / 3.6e6 - hours_reset_base_);
}

// ================================================================== ISDU
IsduRead Sensor::isdu_read(std::uint16_t index, std::uint8_t subindex, std::span<std::uint8_t> out) noexcept {
    if (port_.mode != 3) return {isdu_error::port_mode, 0};
    if (port_.state != PortState::operate) return {isdu_error::no_comm, 0};
    const Param* p = find_param(index);
    if (p == nullptr) return {isdu_error::index, 0};
    if (subindex != 0 && !p->record) return {isdu_error::subindex, 0};
    const Var* target = p->record && subindex != 0 ? find_var(index, subindex) : nullptr;
    if (p->record && subindex != 0 && target == nullptr) return {isdu_error::subindex, 0};
    if (p->acc == Acc::wo) return {isdu_error::denied, 0};

    if (target != nullptr) {  // one element of a record
        const std::size_t n = var_bytes(*target);
        if (out.size() < n) return {isdu_error::too_long, 0};
        big_to(static_cast<std::uint64_t>(ParamAccess::get(*this, target->key)) & mask(target->bits), out.first(n));
        return {isdu_error::ok, n};
    }
    if (out.size() < p->bytes) return {isdu_error::too_long, 0};
    if (p->record) {
        std::uint64_t n = 0;
        for (const auto& v : vars) {
            if (v.idx != index) continue;
            n |= (static_cast<std::uint64_t>(ParamAccess::get(*this, v.key)) & mask(v.bits)) << v.offset;
        }
        big_to(n, out.first(p->bytes));
        return {isdu_error::ok, p->bytes};
    }
    if (index == 37) {  // detailed device status: up to 3 events, qualifier + code
        for (std::size_t i = 0; i < 3; ++i) {
            std::uint8_t* e = &out[i * 3];
            if (i >= active_count_) {
                e[0] = e[1] = e[2] = 0;
                continue;
            }
            const std::uint16_t c = active_[i];
            e[0] = c == event_code::short_circuit ? 0xF4 : 0xE4;  // error / warning, device, appears
            e[1] = static_cast<std::uint8_t>(c >> 8);
            e[2] = static_cast<std::uint8_t>(c);
        }
        return {isdu_error::ok, 9};
    }
    const Var* v = find_var(index, 0);
    if (v->ty == Ty::s) {
        std::array<char, 12> buf{};
        const auto s = ParamAccess::str(*this, v->key, buf).substr(0, p->bytes);
        std::memcpy(out.data(), s.data(), s.size());
        return {isdu_error::ok, s.size()};
    }
    big_to(static_cast<std::uint64_t>(ParamAccess::get(*this, v->key)) & mask(v->bits), out.first(p->bytes));
    return {isdu_error::ok, p->bytes};
}

std::uint16_t Sensor::isdu_write(std::uint16_t index, std::uint8_t subindex, std::span<const std::uint8_t> data) noexcept {
    if (port_.mode != 3) return isdu_error::port_mode;
    if (port_.state != PortState::operate) return isdu_error::no_comm;
    const Param* p = find_param(index);
    if (p == nullptr) return isdu_error::index;
    if (subindex != 0 && !p->record) return isdu_error::subindex;
    const Var* target = p->record && subindex != 0 ? find_var(index, subindex) : nullptr;
    if (p->record && subindex != 0 && target == nullptr) return isdu_error::subindex;
    if (p->acc == Acc::ro) return isdu_error::denied;
    if (p_.lock_param && index != 12) return isdu_error::denied;
    if (data.empty()) return isdu_error::too_short;
    if (index == 2) {
        if (data.size() != 1) return isdu_error::too_long;
        return system_command(data[0]);
    }

    if (!p->record) {
        const Var* v = find_var(index, 0);
        if (v->ty == Ty::s) {  // a tag
            if (data.size() > p->bytes) return isdu_error::too_long;
            Tag* t = ParamAccess::tag(p_, v->key);
            if (t == nullptr) return isdu_error::denied;
            std::size_t n = data.size();
            while (n > 0 && data[n - 1] == 0) --n;
            t->fill(0);
            std::memcpy(t->data(), data.data(), n);
            schedule_upload_ = t_ + 600;
            return isdu_error::ok;
        }
        target = v;
    }
    const std::size_t need = target != nullptr ? var_bytes(*target) : p->bytes;
    if (data.size() > need) return isdu_error::too_long;
    if (data.size() < need) return isdu_error::too_short;

    // decode: the values written, by var
    struct Val {
        const Var* v;
        std::int64_t value;
    };
    std::array<Val, 4> vals{};
    std::size_t count = 0;
    const std::uint64_t raw = big_from(data);
    if (target != nullptr) {
        vals[count++] = {target, static_cast<std::int64_t>(raw & mask(target->bits))};
    } else {
        for (const auto& v : vars)
            if (v.idx == index && count < vals.size())
                vals[count++] = {&v, static_cast<std::int64_t>((raw >> v.offset) & mask(v.bits))};
    }
    bool has_logic1 = false;
    for (std::size_t i = 0; i < count; ++i) {
        const Var& v = *vals[i].v;
        const std::int64_t x = vals[i].value;
        if (v.key == K::logic1) has_logic1 = true;
        if (v.ty == Ty::b) continue;
        if (v.enums != 0 && (x > 15 || (v.enums & (1u << x)) == 0)) return isdu_error::range;
        if (v.max >= v.min && (x < v.min || x > v.max)) return isdu_error::range;
    }
    if (has_logic1 && knob_ != 2 && !p_.lock_ui) return isdu_error::local_ui;
    Params next = p_;
    for (std::size_t i = 0; i < count; ++i) ParamAccess::set(next, vals[i].v->key, vals[i].value);
    auto inconsistent = [](std::uint8_t mode, std::uint16_t a, std::uint16_t b) {
        return (mode == 2 || mode == 3) && (b == 0 || std::abs(int{a} - int{b}) < 100);
    };
    if (inconsistent(next.mode1, next.sp1, next.sp2) || inconsistent(next.mode2, next.sp1b, next.sp2b))
        return isdu_error::invalid_set;
    const bool unlock_ds = p_.lock_ds && !next.lock_ds;
    p_ = next;
    for (std::size_t i = 0; i < count; ++i)
        if (vals[i].v->ds) schedule_upload_ = t_ + 600;
    if (unlock_ds && ds_upload_) request_upload();
    return isdu_error::ok;
}

// ================================================================== scene
void Sensor::add_object(ObjectType type) noexcept {
    if (type == ObjectType::none || scene_.object_count == Scene::max_objects) return;
    scene_.objects[scene_.object_count++] = Object{type, belt_x0 + object_spec(type).w / 2};
    scene_.since_spawn = 0;
}

float Sensor::belt_speed() const noexcept {
    if (!scene_.run) return 0;
    if (scene_.speed_from_conveyor) return static_cast<float>(std::min<std::uint16_t>(scene_.conveyor_pwm, 1000)) * 0.12f / 1000;
    return scene_.speed / 1000;
}

float Sensor::coverage(const Object& o) const noexcept {
    const ObjectSpec ty = object_spec(o.type);
    const float r = beam_diam / 2;
    const float ov =
        std::max(0.0f, std::min(o.x + ty.w / 2, beam_x + r) - std::max(o.x - ty.w / 2, beam_x - r)) / beam_diam;
    if (ov <= 0) return 0;
    const float top = ty.h * 1000, bh = scene_.beam_h, rr = beam_diam * 500;
    const float vert = std::clamp((top - (bh - rr)) / (2 * rr), 0.0f, 1.0f);
    return ov * vert;
}

float Sensor::transmission() const noexcept {
    float t = 1;
    for (std::size_t i = 0; i < scene_.object_count; ++i) {
        const float c = coverage(scene_.objects[i]);
        if (c > 0) t *= 1 - c * (1 - object_spec(scene_.objects[i].type).transmission);
    }
    if (scene_.hold != ObjectType::none) {
        const ObjectSpec ty = object_spec(scene_.hold);
        const float vert = std::clamp((ty.h * 1000 - (scene_.beam_h - 4)) / 8, 0.0f, 1.0f);
        t *= 1 - vert * (1 - ty.transmission);
    }
    if (scene_.real_object) t *= 0.02f;
    return t;
}

float Sensor::free_level() const noexcept {
    const float d = scene_.dist / 2.4f;
    const float dist = 1 / (1 + d * d);
    const float a = scene_.align / std::max(1.2f, 3.5f - scene_.dist * 0.5f);
    const float align = std::exp(-(a * a));
    const float clean = 1 - scene_.dirt;
    return 15500 * dist * align * clean * clean;
}

// ================================================================== the cycle
void Sensor::step_ms(std::uint32_t ms) noexcept {
    for (std::uint32_t i = 0; i < ms; ++i) tick();
}

bool Sensor::timer(bool in) noexcept {
    auto& tm = timer_;
    const std::uint64_t now = t_;
    if (in != tm.in) {
        tm.in = in;
        tm.since = now;
        if (in && p_.timer_mode == 4 && now >= tm.pulse_until) tm.pulse_until = now + p_.time1;
    }
    const std::uint64_t dt = now - tm.since;
    switch (p_.timer_mode) {
        case 1: tm.out = in && dt >= p_.time1; break;                                 // on delay
        case 2: tm.out = in || (tm.out && dt < p_.time2); break;                      // off delay
        case 3: tm.out = in ? (tm.out || dt >= p_.time1) : (tm.out && dt < p_.time2); break;  // both
        case 4: tm.out = now < tm.pulse_until; break;                                 // pulse
        default: tm.out = in; break;
    }
    return tm.out;
}

void Sensor::tick() noexcept {
    ++t_;
    auto& sc = scene_;
    // ---- belt
    const float v = belt_speed();
    std::size_t kept = 0;
    for (std::size_t i = 0; i < sc.object_count; ++i) {
        Object o = sc.objects[i];
        o.x += v * 0.001f;
        if (o.x - object_spec(o.type).w / 2 < belt_x1) sc.objects[kept++] = o;
    }
    sc.object_count = kept;
    sc.since_spawn += std::fabs(v) * 0.001f;
    if (sc.objects_mode != 0 && v > 0 && sc.since_spawn * 1000 >= sc.gap + 25) {
        const auto type = sc.objects_mode >= 6
                              ? static_cast<ObjectType>(1 + std::min<unsigned>(object_type_count - 1,
                                                                               static_cast<unsigned>(random01() * object_type_count)))
                              : static_cast<ObjectType>(sc.objects_mode);
        add_object(type);
    }
    sc.dirt = std::min(0.95f, sc.dirt + sc.dirt_rate / 100 / 60000);

    if (!powered()) {
        level_ = 0;
        q1_ = ql2_ = false;
        return;
    }

    // ---- receive level
    const float noise = 1 + (random01() - 0.5f) * 0.012f;
    const float level = std::clamp(p_.sender_off != 0 ? 40.0f : free_level() * transmission() * noise + 30, 0.0f, 16383.0f);
    level_ = level;

    // ---- switching channels
    internal1_ = eval_ssc(level, p_.sp1, p_.sp2, p_.mode1, p_.hyst1, internal1_);
    internal2_ = eval_ssc(level, p_.sp1b, p_.sp2b, p_.mode2, p_.hyst2, internal2_);
    const bool out1 = p_.mode1 != 0 && (eff_logic1() == 0 ? internal1_ : !internal1_);
    const bool out2 = p_.mode2 != 0 && (p_.logic2 == 0 ? internal2_ : !internal2_);

    // ---- time function, output
    const bool q = timer(out1);
    const bool q_out = faults_.short_circuit ? false : q;
    if (q_out && !q1_) ++switch_count_;
    q1_ = q_out;

    // ---- quality of run (function reserve)
    const bool free = level > p_.sp1;
    if (free) {
        fr_ += (level - fr_) / 250;
        last_free_ = t_;
    }
    qor_ = p_.sp1 != 0 ? fr_ / p_.sp1 : 0;
    const float warn_thr = static_cast<float>(p_.qor_warn) / 10;
    if (qor_ < warn_thr) {
        clear_pending_ = false;
        if (!warn_pending_) {
            warn_pending_ = true;
            warn_since_ = t_;
        }
        if (t_ - warn_since_ > 1000) appear(event_code::cleaning);
    } else if (qor_ > warn_thr + 0.1f) {
        warn_pending_ = false;
        if (!clear_pending_) {
            clear_pending_ = true;
            clear_since_ = t_;
        }
        if (t_ - clear_since_ > 1000) disappear(event_code::cleaning);
    }
    const bool moving = std::fabs(v) > 0.002f && sc.hold == ObjectType::none;
    if (!free && moving && t_ - last_free_ > 8000) appear(event_code::weak_signal);
    if (free) disappear(event_code::weak_signal);
    const bool warn = active(event_code::cleaning) || active(event_code::weak_signal);

    // ---- pin 2
    bool pin2 = false;
    switch (p_.pin2_cfg) {
        case 1: pin2 = !q; break;
        case 2: pin2 = out2; break;
        case 3: pin2 = warn; break;
        default: break;
    }
    ql2_ = faults_.short_circuit ? false : pin2;

    // ---- temperature, short circuit
    const float t_target = faults_.hot ? 78.0f : 31.0f + std::min(4.0f, static_cast<float>(t_) / 600000);
    temp_ += (t_target - temp_) * 0.0004f;
    if (temp_ > 70) appear(event_code::temperature);
    else if (temp_ < 67) disappear(event_code::temperature);
    if (faults_.short_circuit) appear(event_code::short_circuit);
    else disappear(event_code::short_circuit);

    // ---- dynamic teach
    if (dyn_) {
        dyn_min_ = std::min(dyn_min_, level);
        dyn_max_ = std::max(dyn_max_, level);
        if (t_ - dyn_start_ > 60000) {
            dyn_ = false;
            teach_state_ = 7;
            emit(event_code::teach_timeout, EventMode::single);
        }
    }
    if (schedule_upload_ != 0 && t_ >= schedule_upload_) {
        schedule_upload_ = 0;
        request_upload();
    }
}

bool eval_ssc(float level, std::uint16_t sp1, std::uint16_t sp2, std::uint8_t mode, std::uint16_t hyst, bool prev) noexcept {
    const float h = hyst != 0 ? static_cast<float>(hyst) : static_cast<float>(std::lround(sp1 * 0.1));
    const float lo = std::min(sp1, sp2), hi = std::max(sp1, sp2);
    switch (mode) {
        case 1: return prev ? level > sp1 - h : level >= sp1;
        case 2: return prev ? level >= lo - h / 2 && level <= hi + h / 2 : level >= lo && level <= hi;
        case 3: return prev ? level > lo : level >= hi;
        default: return false;
    }
}

}  // namespace fcu::iolink_sensor
