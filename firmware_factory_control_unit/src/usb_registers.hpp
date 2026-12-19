// The register map over WebUSB: a page in the browser (MatPerfekt) reads sensors and writes actuators
// without a driver, a network or a login. Protocol: docs/webusb.md.
//
// The frames are MatPerfekt's (its docs/protocol.md): 0xA5, type, u16 length, payload, all numbers little
// endian; a frame is cut into USB packets of 64 bytes and ends with a short one. The host greets (HELLO,
// answered with INFO: board and firmware version) and sets up what it needs once (REG_CONFIG): input ranges
// the device then sends periodically (REG_VALUES), and outputs with the value that is safe for each. After
// that REG_WRITE carries only the outputs' values, in the order of the setup.
//
//   * a register is written only when its value in REG_WRITE changes: other masters (Modbus, OPC UA, the web
//     page) keep what they wrote meanwhile, as with EtherCAT
//   * writes go through the register bank's protocol side: PLC write filter and write hook apply. A refused
//     write is answered with ERROR once and tried again with every REG_WRITE
//   * without a REG_WRITE for `timeout_ms`, on STOP, a new setup or when USB goes away, every output
//     written so far gets its safe value. After a timeout the next REG_WRITE writes everything again
//   * a command output (homing, a robot's mission) is written when its value changes to one other than 0,
//     never by a timeout or the write after it
//
// No hardware: `Usb` is rtos::usb::WebUsb or a stand-in (tests/host/usb_registers_test.cpp). One thread.
#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "rtos/modbus/modbus.hpp"
#include "rtos/time.hpp"

namespace fcu::usb_registers {

namespace modbus = rtos::modbus;

inline constexpr std::uint8_t sync = 0xA5;
inline constexpr std::uint8_t protocol_version = 3;  ///< MatPerfekt's protocol version in INFO

enum class Type : std::uint8_t {
    hello = 0x01,
    stop = 0x04,
    reg_config = 0x13,
    reg_write = 0x14,
    info = 0x81,
    reg_values = 0x8D,
    error = 0xEE,
};
/// Codes of ERROR, as in MatPerfekt's firmware (mt_protocol.h).
enum class Error : std::uint8_t { type = 1, length = 2, argument = 4, io = 5 };

/// Limits of one setup. The largest REG_CONFIG fits max_rx, the largest REG_VALUES max_tx.
inline constexpr std::size_t max_ranges = 32, max_values = 200, max_outputs = 32, max_output_registers = 2;
inline constexpr std::size_t max_rx = 5 + 4 * max_ranges + 1 + (4 + 2 * max_output_registers) * max_outputs;
inline constexpr std::size_t max_tx = 5 + 2 * max_values;
inline constexpr std::uint16_t min_period_ms = 10, min_timeout_ms = 100;

inline constexpr std::size_t packet_size = 64;
/// Packets of the largest frame, with the empty one that ends a frame of whole packets: the send queue
/// holds an answer to every message and a periodic one.
inline constexpr std::size_t frame_packets = (4 + max_tx) / packet_size + 1;

struct Identity {
    std::string_view name;      ///< for people
    std::string_view firmware;  ///< "major.minor.patch"
    std::string_view board;     ///< MatPerfekt's board id
};

template <class Usb>
class Service {
public:
    Service(Usb& usb, modbus::RegisterMap& map, const Identity& identity) noexcept
        : usb_(usb), map_(map), identity_(identity) {}
    Service(const Service&) = delete;
    Service& operator=(const Service&) = delete;

    /// Work that is due at `now` (ms). True: packets were queued, the USB device has to run.
    bool service(std::uint32_t now) noexcept {
        now_ = now;
        queued_ = false;
        if (!usb_.configured()) {
            release();
            rx_used_ = 0;
            return false;
        }
        while (usb_.send_space() >= frame_packets) {  // room for an answer, else the packet waits
            const auto p = usb_.receive();
            if (!p) {
                break;
            }
            receive(p->bytes());
        }
        if (output_count_ != 0 && !expired_ && rtos::reached(now, last_write_ + timeout_ms_)) {
            apply_safe();
            expired_ = true;
        }
        if (range_count_ != 0 && rtos::reached(now, next_values_)) {
            // after a pause no burst; a full queue (nobody reads) drops this one
            next_values_ = now + period_ms_;
            send_values();
        }
        return queued_;
    }

    /// Absolute time service() must run again without USB traffic, 0: none.
    [[nodiscard]] std::uint32_t next_deadline() const noexcept {
        std::uint32_t at = 0;
        if (range_count_ != 0) {
            at = next_values_ | 1U;  // 0 means none; a millisecond does not matter
        }
        if (output_count_ != 0 && !expired_) {
            const std::uint32_t limit = (last_write_ + timeout_ms_) | 1U;
            at = at == 0 || rtos::earlier(limit, at) ? limit : at;
        }
        return at;
    }

private:
    struct Range {
        modbus::Table table;
        std::uint16_t start;
        std::uint8_t count;
    };
    struct Output {
        std::uint16_t start = 0;
        std::uint8_t count = 0;
        bool has_safe = false, command = false;
        bool known = false;    ///< `last` is what the host last had written
        bool touched = false;  ///< written since the setup: gets the safe value at the end
        std::array<std::uint16_t, max_output_registers> safe{}, last{};
    };

    /// Reads little endian numbers; short input sets `ok` to false and yields 0.
    struct Reader {
        std::span<const std::byte> data;
        bool ok = true;
        std::uint8_t u8() noexcept {
            if (data.empty()) {
                ok = false;
                return 0;
            }
            const auto v = std::to_integer<std::uint8_t>(data.front());
            data = data.subspan(1);
            return v;
        }
        std::uint16_t u16() noexcept {
            const std::uint8_t lo = u8();
            return static_cast<std::uint16_t>(lo | (u8() << 8));
        }
    };

    // ---- receive ----------------------------------------------------------------------
    void receive(std::span<const std::byte> bytes) noexcept {
        for (const std::byte b : bytes) {
            if (rx_used_ == 0 && b != std::byte{sync}) {
                continue;  // out of step: on to the next sync
            }
            rx_[rx_used_++] = b;
            if (rx_used_ < 4) {
                continue;
            }
            const std::size_t length = std::to_integer<std::size_t>(rx_[2]) | (std::to_integer<std::size_t>(rx_[3]) << 8);
            if (length > max_rx) {
                rx_used_ = 0;
                error(Error::length, "Nachricht zu lang");
                continue;
            }
            if (rx_used_ == 4 + length) {
                rx_used_ = 0;
                message(static_cast<Type>(rx_[1]), std::span<const std::byte>(rx_).subspan(4, length));
            }
        }
    }

    void message(Type type, std::span<const std::byte> payload) noexcept {
        switch (type) {
            case Type::hello: send_info(); return;
            case Type::stop: release(); return;
            case Type::reg_config: configure(payload); return;
            case Type::reg_write: write(payload); return;
            default: error(Error::type, "Die Factory Control Unit kennt diese Nachricht nicht"); return;
        }
    }

    void configure(std::span<const std::byte> payload) noexcept {
        release();
        Reader in{payload};
        const std::uint16_t period = in.u16(), timeout = in.u16();
        const std::size_t ranges = in.u8();
        std::size_t values = 0;
        bool good = period >= min_period_ms && timeout >= min_timeout_ms && ranges <= max_ranges;
        for (std::size_t i = 0; good && i < ranges; ++i) {
            const std::uint8_t table = in.u8();
            Range& r = ranges_[i];
            r.table = table == 0 ? modbus::Table::Input : modbus::Table::Holding;
            r.start = in.u16();
            r.count = in.u8();
            values += r.count;
            good = table <= 1 && r.count != 0 && values <= max_values && std::size_t{r.start} + r.count <= map_.size(r.table);
        }
        const std::size_t outputs = good ? in.u8() : 0;
        good = good && outputs <= max_outputs;
        for (std::size_t i = 0; good && i < outputs; ++i) {
            Output& o = outputs_[i];
            o = {};
            o.start = in.u16();
            o.count = in.u8();
            const std::uint8_t flags = in.u8();
            o.has_safe = (flags & 1U) != 0;
            o.command = (flags & 2U) != 0;
            good = flags <= 3 && o.count != 0 && o.count <= max_output_registers &&
                   std::size_t{o.start} + o.count <= map_.size(modbus::Table::Holding);
            for (std::size_t k = 0; good && k < o.count; ++k) {
                o.safe[k] = in.u16();
            }
        }
        if (!good || !in.ok || !in.data.empty()) {
            error(Error::argument, "REG_CONFIG: Register, Anzahl oder Zeiten ungültig");
            return;
        }
        period_ms_ = period;
        timeout_ms_ = timeout;
        range_count_ = ranges;
        value_count_ = values;
        output_count_ = outputs;
        refused_ = expired_ = false;
        last_write_ = now_;
        next_values_ = now_ + period;
        send_values();  // the answer, also without any range
    }

    void write(std::span<const std::byte> payload) noexcept {
        std::size_t registers = 0;
        for (const Output& o : outputs()) {
            registers += o.count;
        }
        if (output_count_ == 0 || payload.size() != 2 * registers) {
            error(Error::length, "REG_WRITE passt nicht zu REG_CONFIG");
            return;
        }
        last_write_ = now_;
        expired_ = false;
        Reader in{payload};
        bool refused = false;
        for (Output& o : outputs()) {
            std::array<std::uint16_t, max_output_registers> value{};
            for (std::size_t k = 0; k < o.count; ++k) {
                value[k] = in.u16();
            }
            if (o.known && value == o.last) {
                continue;
            }
            const bool idle = o.command && std::ranges::all_of(value, [](std::uint16_t v) { return v == 0; });
            if (!idle && !put(o, value)) {
                refused = true;
                continue;  // `last` stays: tried again
            }
            o.last = value;
            o.known = true;
            o.touched = o.touched || !idle;
        }
        if (refused && !refused_) {
            error(Error::io, "Schreiben abgelehnt: Das SPS-Programm (IEC 61131) steuert die Ausgänge");
        }
        refused_ = refused;
    }

    // ---- outputs ------------------------------------------------------------------------
    [[nodiscard]] std::span<Output> outputs() noexcept { return std::span(outputs_).first(output_count_); }

    bool put(const Output& o, const std::array<std::uint16_t, max_output_registers>& value) noexcept {
        return map_.write(o.start, std::span<const std::uint16_t>(value).first(o.count)) == modbus::Exception::None;
    }

    /// Everything the host has written goes to its safe value. The last setup entry first: what enables a
    /// drive is set up before its set points.
    void apply_safe() noexcept {
        for (std::size_t i = output_count_; i-- > 0;) {
            Output& o = outputs_[i];
            if (o.command) {
                continue;  // its `last` stays: the same value again is no new command
            }
            if (o.touched && o.has_safe) {
                (void)put(o, o.safe);
            }
            o.known = o.touched = false;
        }
    }

    void release() noexcept {
        if (!expired_) {
            apply_safe();
        }
        output_count_ = range_count_ = value_count_ = 0;
        expired_ = false;
    }

    // ---- send ---------------------------------------------------------------------------
    void begin(Type type) noexcept {
        tx_[0] = std::byte{sync};
        tx_[1] = static_cast<std::byte>(type);
        tx_used_ = 4;
    }
    void u8(std::uint8_t v) noexcept { tx_[tx_used_++] = std::byte{v}; }
    void u16(std::uint16_t v) noexcept {
        u8(static_cast<std::uint8_t>(v));
        u8(static_cast<std::uint8_t>(v >> 8));
    }
    void u32(std::uint32_t v) noexcept {
        u16(static_cast<std::uint16_t>(v));
        u16(static_cast<std::uint16_t>(v >> 16));
    }
    void text(std::string_view s) noexcept {
        s = s.substr(0, 100);  // INFO has three of them and stays below max_tx
        u8(static_cast<std::uint8_t>(s.size()));
        for (const char c : s) {
            tx_[tx_used_++] = static_cast<std::byte>(c);
        }
    }
    /// A whole frame or nothing. One that ends on a packet boundary gets an empty packet: only a short
    /// packet ends the browser's transferIn().
    void end() noexcept {
        const std::size_t length = tx_used_ - 4;
        tx_[2] = static_cast<std::byte>(length);
        tx_[3] = static_cast<std::byte>(length >> 8);
        if (usb_.send_space() < tx_used_ / packet_size + 1) {
            return;
        }
        for (std::size_t at = 0; at <= tx_used_; at += packet_size) {
            (void)usb_.send(std::span<const std::byte>(tx_).subspan(at, std::min(packet_size, tx_used_ - at)));
        }
        queued_ = true;
    }

    void send_info() noexcept {
        begin(Type::info);
        u8(protocol_version);
        u32(1000);  // ticks are milliseconds
        u8(0);      // no signals, no parameters of its own
        u8(0);
        text(identity_.name);
        text(identity_.firmware);
        text(identity_.board);
        end();
    }

    void send_values() noexcept {
        begin(Type::reg_values);
        u32(now_);
        u8(static_cast<std::uint8_t>(value_count_));
        std::array<std::uint16_t, max_values> values{};
        for (const Range& r : std::span(ranges_).first(range_count_)) {
            const auto part = std::span(values).first(r.count);
            (void)map_.read(r.table, r.start, part);
            for (const std::uint16_t v : part) {
                u16(v);
            }
        }
        end();
    }

    void error(Error code, std::string_view message) noexcept {
        begin(Type::error);
        u8(static_cast<std::uint8_t>(code));
        text(message);
        end();
    }

    Usb& usb_;
    modbus::RegisterMap& map_;
    const Identity identity_;

    std::array<std::byte, 4 + max_rx> rx_{};
    std::size_t rx_used_ = 0;
    std::array<std::byte, 4 + max_tx> tx_{};
    std::size_t tx_used_ = 0;
    bool queued_ = false;

    std::array<Range, max_ranges> ranges_{};
    std::array<Output, max_outputs> outputs_{};
    std::size_t range_count_ = 0, value_count_ = 0, output_count_ = 0;
    std::uint16_t period_ms_ = 0, timeout_ms_ = 0;
    std::uint32_t now_ = 0, last_write_ = 0, next_values_ = 0;
    bool expired_ = false;  ///< the safe values are out, the host has been silent for timeout_ms
    bool refused_ = false;  ///< the last REG_WRITE was refused: one ERROR, not one per message
};

}  // namespace fcu::usb_registers
