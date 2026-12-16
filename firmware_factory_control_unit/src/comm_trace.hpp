// The trace of the communication links (comm.hpp): the last operations of every protocol in one ring, as
// they go to the web page. Recorded from the network, EtherCAT and CAN threads, read by the network thread.
// No hardware: tests/host/comm_trace_test.cpp.
#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>

#include "rtos/trace.hpp"
#include "ws_protocol.hh"

namespace fcu::comm {

using Entry = WsProtocol::comm::TraceEntry;

namespace trace_detail {

[[nodiscard]] constexpr bool continuation(char c) noexcept { return (static_cast<unsigned char>(c) & 0xC0) == 0x80; }

/// The first `n` bytes at most, no UTF-8 character cut.
[[nodiscard]] constexpr std::string_view head(std::string_view s, std::size_t n) noexcept {
    if (s.size() <= n) return s;
    while (n > 0 && continuation(s[n])) --n;
    return s.substr(0, n);
}
/// The last `n` bytes at most.
[[nodiscard]] constexpr std::string_view tail(std::string_view s, std::size_t n) noexcept {
    if (s.size() <= n) return s;
    std::size_t from = s.size() - n;
    while (from < s.size() && continuation(s[from])) ++from;
    return s.substr(from);
}

/// The number of an MQTT payload: "12", or the register gateway's {"value":12,...}.
[[nodiscard]] inline std::optional<std::int64_t> number(std::string_view payload) noexcept {
    constexpr std::string_view member = "{\"value\":";
    const bool object = payload.starts_with(member);
    if (object) payload.remove_prefix(member.size());
    std::int64_t v = 0;
    const auto [end, error] = std::from_chars(payload.data(), payload.data() + payload.size(), v);
    if (error != std::errc{}) return std::nullopt;
    const bool whole = end == payload.data() + payload.size();
    return whole || (object && (*end == ',' || *end == '}')) ? std::optional(v) : std::nullopt;
}

struct Text {
    std::span<std::uint8_t> out;
    std::size_t size = 0;
    void add(std::string_view s) noexcept {
        for (const char c : head(s, out.size() - size)) out[size++] = static_cast<std::uint8_t>(c);
    }
};

}  // namespace trace_detail

/// An operation as it goes to the browser. Long names are cut at the end, MQTT topics at the front.
[[nodiscard]] inline Entry make_entry(WsProtocol::comm::Protocol protocol, WsProtocol::comm::Transport transport, std::uint32_t now,
                                      const rtos::trace::Operation& op) noexcept {
    using WsProtocol::comm::Protocol;
    using WsProtocol::comm::ValueKind;
    static_assert(static_cast<int>(ValueKind::Boolean) == static_cast<int>(rtos::trace::ValueKind::Boolean));
    Entry e{};
    e.protocol = protocol;
    e.transport = transport;
    e.kind = static_cast<ValueKind>(op.kind);
    e.error = op.error ? 1 : 0;
    e.code = op.code;
    e.count = op.count;
    e.timeMs = now;
    e.peer = op.peer.v4().value;  // the FCU serves IPv4 only
    e.target = op.object;
    e.item = op.item;
    e.value = op.value;
    e.status = op.status;
    trace_detail::Text text{e.text};
    if (protocol == Protocol::Mqtt) {
        std::string_view payload = trace_detail::head(op.detail, 10);
        if (const auto v = trace_detail::number(op.detail); v && *v >= INT32_MIN && *v <= INT64_C(0xFFFF'FFFF)) {
            e.kind = *v < 0 ? ValueKind::Signed : ValueKind::Unsigned;
            e.value = static_cast<std::uint32_t>(*v);
            payload = {};
        }
        const std::size_t room = text.out.size() - (payload.empty() ? 0 : payload.size() + 1);
        if (op.text.size() > room) {
            text.add("..");
            text.add(trace_detail::tail(op.text, room - 2));
        } else {
            text.add(op.text);
        }
        if (!payload.empty()) {
            text.add(" ");
            text.add(payload);
        }
    } else if (protocol == Protocol::Https) {
        text.add(op.detail);
        text.add(" ");
        text.add(op.text);
    } else {
        text.add(op.text);
        if (!op.detail.empty()) {
            text.add(" ");
            text.add(op.detail);
        }
    }
    return e;
}

/// The last `Capacity` entries, numbered from 0 since the start (the number wraps after 2^32).
template <std::size_t Capacity, class Lock>
class Trace {
    static_assert(Capacity != 0 && (Capacity & (Capacity - 1)) == 0);

public:
    void add(const Entry& e) noexcept {
        [[maybe_unused]] const Lock lock;
        ring_[total_ % Capacity] = e;
        ++total_;
    }

    struct Part {
        std::uint32_t first = 0, total = 0;
        std::size_t count = 0;
    };
    /// Entries from number `from` on into `out`. From the oldest one if `from` is gone or never was.
    [[nodiscard]] Part read(std::uint32_t from, std::span<Entry> out) const noexcept {
        Part p;
        {
            [[maybe_unused]] const Lock lock;
            p.total = total_;
            const std::uint32_t held = std::min<std::uint32_t>(total_, Capacity);
            p.first = total_ - from <= held ? from : total_ - held;
        }
        for (; p.count < out.size(); ++p.count) {  // one entry per lock: the other threads wait for one copy only
            [[maybe_unused]] const Lock lock;
            const std::uint32_t n = p.first + static_cast<std::uint32_t>(p.count);
            if (total_ - n > Capacity) {  // overwritten meanwhile: start again behind the gap
                p.first = total_ - Capacity;
                p.count = static_cast<std::size_t>(-1);
                continue;
            }
            if (n == total_) break;
            out[p.count] = ring_[n % Capacity];
        }
        return p;
    }

private:
    std::array<Entry, Capacity> ring_{};
    std::uint32_t total_ = 0;
};

}  // namespace fcu::comm
