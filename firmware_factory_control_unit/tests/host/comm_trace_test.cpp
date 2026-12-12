// The trace behind the page "Kommunikation" (src/comm_trace.hpp).
#include <gtest/gtest.h>

#include <string>

#include "comm_trace.hpp"

namespace {

using namespace fcu::comm;
using WsProtocol::comm::Protocol;
using WsProtocol::comm::Transport;
using WsProtocol::comm::ValueKind;

std::string text_of(const Entry& e) {
    std::string s(reinterpret_cast<const char*>(std::data(e.text)), std::size(e.text));
    return s.substr(0, s.find('\0'));
}
Entry entry(Protocol p, const rtos::trace::Operation& op) { return make_entry(p, Transport::Ethernet, 5, op); }

/// Runs `interrupt` when the lock is taken for the `at`-th time: another thread between two copies.
struct HookedLock {
    static inline int count = 0, at = -1;
    static inline void (*interrupt)() = nullptr;
    HookedLock() {
        if (++count == at) interrupt();
    }
    ~HookedLock() {}
};

using Ring = Trace<8, HookedLock>;

void fill(Ring& ring, std::uint32_t from, std::uint32_t to) {
    for (std::uint32_t i = from; i < to; ++i) ring.add(entry(Protocol::ModbusTcp, {.object = i}));
}

TEST(CommTrace, ReadsFromANumberOn) {
    Ring ring;
    std::array<Entry, 5> out{};
    EXPECT_EQ(ring.read(0, out).count, 0u);
    fill(ring, 0, 7);
    auto p = ring.read(0, out);
    EXPECT_EQ(p.first, 0u);
    EXPECT_EQ(p.count, 5u);
    EXPECT_EQ(p.total, 7u);
    p = ring.read(5, out);
    EXPECT_EQ(p.first, 5u);
    ASSERT_EQ(p.count, 2u);
    EXPECT_EQ(out[1].target, 6u);
    EXPECT_EQ(ring.read(7, out).count, 0u);
}

TEST(CommTrace, AGapAndARestartStartAtTheOldestEntry) {
    Ring ring;
    std::array<Entry, 5> out{};
    fill(ring, 0, 20);
    auto p = ring.read(3, out);
    EXPECT_EQ(p.first, 12u);
    EXPECT_EQ(out[0].target, 12u);
    p = ring.read(4000, out);  // a browser that knew the device before its restart
    EXPECT_EQ(p.first, 12u);
    EXPECT_EQ(p.count, 5u);
}

TEST(CommTrace, EntriesOverwrittenWhileReadingAreNotMixed) {
    static Ring ring;
    fill(ring, 0, 8);
    HookedLock::count = 0;
    HookedLock::at = 4;  // after two entries were copied
    HookedLock::interrupt = [] { fill(ring, 8, 14); };
    std::array<Entry, 5> out{};
    const auto p = ring.read(0, out);
    HookedLock::at = -1;
    EXPECT_EQ(p.first, 6u);
    ASSERT_EQ(p.count, 5u);
    for (std::uint32_t i = 0; i < 5; ++i) EXPECT_EQ(out[i].target, 6 + i);
}

TEST(CommTrace, MqttShowsTheValueAndTheEndOfTheTopic) {
    Entry e = entry(Protocol::Mqtt, {.text = "fcu/value/CPU_TEMPERATURE", .detail = R"({"value":-41,"time":1796000000000})"});
    EXPECT_EQ(text_of(e), "fcu/value/CPU_TEMPERATURE");
    EXPECT_EQ(e.kind, ValueKind::Signed);
    EXPECT_EQ(static_cast<std::int32_t>(e.value), -41);
    e = entry(Protocol::Mqtt, {.text = "factory/hall-1/station-12/value/CPU_TEMPERATURE", .detail = "7"});
    EXPECT_EQ(text_of(e), "..ation-12/value/CPU_TEMPERATURE");
    EXPECT_EQ(e.value, 7u);
    e = entry(Protocol::Mqtt, {.text = "fcu/status", .detail = "online"});
    EXPECT_EQ(text_of(e), "fcu/status online");
    EXPECT_EQ(e.kind, ValueKind::None);
    e = entry(Protocol::Mqtt, {.text = "fcu/set/x", .detail = "12 V"});  // no number
    EXPECT_EQ(text_of(e), "fcu/set/x 12 V");
}

TEST(CommTrace, LongTextsAreCutBetweenCharacters) {
    Entry e = entry(Protocol::Bacnet, {.text = "Versorgung Spannung Schrank 01 \xC3\xA4"});  // 31 bytes, then an umlaut of two
    EXPECT_EQ(text_of(e), "Versorgung Spannung Schrank 01 ");
    e = entry(Protocol::Https, {.text = "/api/login", .detail = "POST"});
    EXPECT_EQ(text_of(e), "POST /api/login");
    e = entry(Protocol::CanOpen, {.text = "HEALTH_STATE", .detail = "client"});
    EXPECT_EQ(text_of(e), "HEALTH_STATE client");
}

}  // namespace
