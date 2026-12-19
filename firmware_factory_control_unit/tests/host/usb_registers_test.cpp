// The register map over WebUSB (src/usb_registers.hpp): frames in packets, setup, writes, safe values.
#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
#include <string>
#include <vector>

#include "register_map.hpp"
#include "rtos/modbus/register_bank.hpp"
#include "usb_registers.hpp"

namespace {

using namespace fcu::usb_registers;
namespace rm = register_map;
using Bytes = std::vector<std::uint8_t>;

/// rtos::usb::WebUsb without USB: the packets as they are.
struct FakeUsb {
    struct Packet {
        std::vector<std::byte> data;
        [[nodiscard]] std::span<const std::byte> bytes() const noexcept { return data; }
    };
    std::deque<Packet> rx, tx;
    std::size_t capacity = 16;
    bool up = true;
    [[nodiscard]] bool configured() const noexcept { return up; }
    [[nodiscard]] std::size_t send_space() const noexcept { return capacity - tx.size(); }
    std::optional<Packet> receive() noexcept {
        if (rx.empty()) return std::nullopt;
        Packet p = rx.front();
        rx.pop_front();
        return p;
    }
    bool send(std::span<const std::byte> p) noexcept {
        EXPECT_LE(p.size(), packet_size);
        if (send_space() == 0) return false;
        tx.push_back({{p.begin(), p.end()}});
        return true;
    }
};

struct Frame {
    std::uint8_t type = 0;
    Bytes payload;
    [[nodiscard]] std::uint16_t u16(std::size_t at) const { return static_cast<std::uint16_t>(payload.at(at) | payload.at(at + 1) << 8); }
};

class UsbRegisters : public testing::Test {
protected:
    rtos::modbus::RegisterBank<600, 600> bank;
    FakeUsb usb;
    Service<FakeUsb> link{usb, bank, {.name = "FactoryControl Unit", .firmware = "0.2.0", .board = "fcu"}};
    std::uint32_t now = 1000;

    static void add16(Bytes& b, unsigned v) {
        b.push_back(static_cast<std::uint8_t>(v));
        b.push_back(static_cast<std::uint8_t>(v >> 8));
    }
    /// The host's transferOut: one transfer, cut into packets.
    void host(std::uint8_t type, const Bytes& payload) {
        Bytes f{sync, type};
        add16(f, static_cast<unsigned>(payload.size()));
        f.insert(f.end(), payload.begin(), payload.end());
        raw(f);
    }
    void raw(const Bytes& f) {
        for (std::size_t at = 0; at < f.size(); at += packet_size) {
            FakeUsb::Packet p;
            for (std::size_t i = at; i < std::min(f.size(), at + packet_size); ++i) p.data.push_back(std::byte{f[i]});
            usb.rx.push_back(p);
        }
    }
    /// What the device has sent, as the browser gets it: transfers end with a short packet.
    std::vector<Frame> device() {
        std::vector<Frame> frames;
        Bytes transfer;
        while (!usb.tx.empty()) {
            const auto p = usb.tx.front().data;
            usb.tx.pop_front();
            for (const std::byte b : p) transfer.push_back(std::to_integer<std::uint8_t>(b));
            if (p.size() == packet_size) continue;
            EXPECT_EQ(transfer.at(0), sync);
            EXPECT_EQ(transfer.size(), 4u + (transfer.at(2) | transfer.at(3) << 8));
            frames.push_back({transfer.at(1), {transfer.begin() + 4, transfer.end()}});
            transfer.clear();
        }
        EXPECT_TRUE(transfer.empty()) << "a transfer without an end";
        return frames;
    }
    std::vector<Frame> run(std::uint32_t ms = 0) {
        now += ms;
        link.service(now);
        return device();
    }

    struct Out {
        unsigned start;
        std::vector<unsigned> safe;
        unsigned flags = 1;
    };
    struct In {
        unsigned table, start, count;
    };
    static Bytes config(const std::vector<In>& in, const std::vector<Out>& out, unsigned period = 20, unsigned timeout = 500) {
        Bytes b;
        add16(b, period);
        add16(b, timeout);
        b.push_back(static_cast<std::uint8_t>(in.size()));
        for (const In& r : in) {
            b.push_back(static_cast<std::uint8_t>(r.table));
            add16(b, r.start);
            b.push_back(static_cast<std::uint8_t>(r.count));
        }
        b.push_back(static_cast<std::uint8_t>(out.size()));
        for (const Out& o : out) {
            add16(b, o.start);
            b.push_back(static_cast<std::uint8_t>(o.safe.size()));
            b.push_back(static_cast<std::uint8_t>(o.flags));
            for (const unsigned s : o.safe) add16(b, s);
        }
        return b;
    }
    void setup(const std::vector<In>& in, const std::vector<Out>& out) {
        host(0x13, config(in, out));
        const auto f = run();
        ASSERT_EQ(f.size(), 1u);
        ASSERT_EQ(f[0].type, 0x8D);
    }
    void values(const std::vector<unsigned>& v) {
        Bytes b;
        for (const unsigned x : v) add16(b, x);
        host(0x14, b);
    }
};

TEST_F(UsbRegisters, HelloTellsBoardAndFirmware) {
    host(0x04, {});
    host(0x01, {});
    const auto f = run();
    ASSERT_EQ(f.size(), 1u);  // STOP has no answer
    EXPECT_EQ(f[0].type, 0x81);
    const std::string text(f[0].payload.begin() + 7, f[0].payload.end());
    EXPECT_EQ(text, std::string("\x13") + "FactoryControl Unit" + "\x05" + "0.2.0" + "\x03" + "fcu");
}

TEST_F(UsbRegisters, SensorValuesComePeriodicallyInTheOrderOfTheSetup) {
    bank.set_input(rm::input::lightbarrier1, 1);
    rm::set_stepper1_position(bank, -2);
    bank.set_holding(110, 0xFFFE);
    setup({{0, 240, 2}, {0, 180, 1}, {1, 110, 1}}, {});
    EXPECT_TRUE(run(19).empty());
    const auto f = run(1);
    ASSERT_EQ(f.size(), 1u);
    EXPECT_EQ(f[0].u16(0), 1020);
    EXPECT_EQ(f[0].payload.at(4), 4);
    EXPECT_EQ(f[0].u16(5), 0xFFFF);  // int32: high word first, as in the register map
    EXPECT_EQ(f[0].u16(7), 0xFFFE);
    EXPECT_EQ(f[0].u16(9), 1);
    EXPECT_EQ(f[0].u16(11), 0xFFFE);
    EXPECT_EQ(run(500).size(), 1u) << "no burst after a pause";
}

TEST_F(UsbRegisters, AFrameOfWholePacketsEndsWithAnEmptyOne) {
    // 4 + 5 + 2 * n is odd and never a multiple of 64; INFO can be
    Service<FakeUsb> other{usb, bank, {.name = "123456789012345678901234567890123456789012", .firmware = "1.2.3", .board = "fcu"}};
    host(0x01, {});
    other.service(now);
    ASSERT_EQ(usb.tx.size(), 2u);
    EXPECT_EQ(usb.tx[0].data.size(), 64u);
    EXPECT_TRUE(usb.tx[1].data.empty());
    EXPECT_EQ(device().size(), 1u);
}

TEST_F(UsbRegisters, TheLargestSetupAndAnswerFit) {
    std::vector<In> in(max_ranges, In{0, 0, 1});
    in[0].count = max_values - (max_ranges - 1);
    const std::vector<Out> out(max_outputs, Out{61, {0, 0}});
    host(0x13, config(in, out));
    const auto f = run();
    ASSERT_EQ(f.size(), 1u);
    EXPECT_EQ(f[0].type, 0x8D);
    EXPECT_EQ(f[0].payload.size(), 5u + 2 * max_values);
}

TEST_F(UsbRegisters, WritesOnlyWhatChanges) {
    setup({}, {{20, {0}}, {61, {0, 0}, 0}});
    EXPECT_EQ(bank.holding(20), 0);
    values({1, 0xFFFF, 0xFF00});
    EXPECT_TRUE(run().empty());
    EXPECT_EQ(bank.holding(20), 1);
    EXPECT_EQ(rm::stepper1_target(bank), -256);
    bank.set_holding(20, 0);  // another master
    values({1, 0xFFFF, 0xFF01});
    run(100);
    EXPECT_EQ(bank.holding(20), 0) << "unchanged for this host: the other master keeps its value";
    EXPECT_EQ(rm::stepper1_target(bank), -255);
}

TEST_F(UsbRegisters, SafeValuesWhenTheHostFallsSilentAndBackAgain) {
    setup({}, {{20, {0}}, {201, {0x047E}}, {61, {0, 0}, 0}, {21, {0}}});
    values({1, 0x047F, 0, 500, 0});
    run();
    EXPECT_EQ(link.next_deadline(), (now + 500) | 1U);
    run(499);
    EXPECT_EQ(bank.holding(20), 1);
    run(1);
    EXPECT_EQ(bank.holding(20), 0);
    EXPECT_EQ(bank.holding(201), 0x047E);
    EXPECT_EQ(bank.holding(62), 500) << "no safe value: stays";
    EXPECT_EQ(link.next_deadline(), 0u);
    values({1, 0x047F, 0, 500, 0});  // the host is back: everything again
    run(50);
    EXPECT_EQ(bank.holding(20), 1);
    EXPECT_EQ(bank.holding(201), 0x047F);
}

TEST_F(UsbRegisters, StopUnplugAndANewSetupSetTheSafeValues) {
    const auto on = [&] {
        setup({{0, 180, 1}}, {{40, {0}}});
        values({700});
        run();
        ASSERT_EQ(bank.holding(40), 700);
    };
    on();
    host(0x04, {});
    run();
    EXPECT_EQ(bank.holding(40), 0);
    EXPECT_TRUE(run(100).empty()) << "STOP ends the values too";
    on();
    usb.up = false;
    run();
    EXPECT_EQ(bank.holding(40), 0);
    usb.up = true;
    EXPECT_TRUE(run(100).empty());
    on();
    setup({}, {{41, {0}}});
    EXPECT_EQ(bank.holding(40), 0);
}

TEST_F(UsbRegisters, OnlyWrittenOutputsGetTheirSafeValue) {
    bank.set_holding(40, 300);  // the conveyor runs for another master
    setup({}, {{40, {0}}});
    run(500);
    host(0x04, {});
    run();
    EXPECT_EQ(bank.holding(40), 300);
}

TEST_F(UsbRegisters, ACommandIsWrittenOncePerEdge) {
    bank.set_holding(69, 3);
    setup({}, {{69, {0}, 2}});
    values({0});
    run();
    EXPECT_EQ(bank.holding(69), 3) << "0 is no command";
    values({1});
    run();
    EXPECT_EQ(bank.holding(69), 1);
    bank.set_holding(69, 0);  // the firmware's answer: done
    values({1});
    run(100);
    EXPECT_EQ(bank.holding(69), 0);
    run(600);  // silence, then the same value: no new homing
    values({1});
    run();
    EXPECT_EQ(bank.holding(69), 0);
    values({0});
    run();
    values({1});
    run();
    EXPECT_EQ(bank.holding(69), 1);
}

TEST_F(UsbRegisters, ARefusedWriteIsReportedOnceAndTriedAgain) {
    bool iec = true;
    bank.set_write_filter({&iec, [](void* c, std::uint16_t, std::uint16_t) noexcept { return !*static_cast<bool*>(c); }});
    setup({}, {{20, {0}}});
    values({1});
    const auto f = run();
    ASSERT_EQ(f.size(), 1u);
    EXPECT_EQ(f[0].type, 0xEE);
    EXPECT_EQ(f[0].payload.at(0), 5);
    values({1});
    EXPECT_TRUE(run(100).empty());
    iec = false;
    values({1});
    EXPECT_TRUE(run(100).empty());
    EXPECT_EQ(bank.holding(20), 1);
}

TEST_F(UsbRegisters, BadMessagesAreRefusedAndChangeNothing) {
    const auto refused = [&](std::uint8_t type, const Bytes& payload, int code) {
        host(type, payload);
        const auto f = run();
        ASSERT_EQ(f.size(), 1u);
        EXPECT_EQ(f[0].type, 0xEE);
        EXPECT_EQ(f[0].payload.at(0), code);
    };
    refused(0x07, {1, 2, 3}, 1);  // IO_CONFIG: pins, not here
    refused(0x14, {1, 0}, 2);     // values without a setup
    refused(0x13, {}, 4);
    refused(0x13, config({{0, 599, 2}}, {}), 4);             // beyond the table
    refused(0x13, config({{0, 0, 0}}, {}), 4);               // an empty range
    refused(0x13, config({{2, 0, 1}}, {}), 4);               // no such table
    refused(0x13, config({{0, 0, 150}, {0, 0, 150}}, {}), 4);  // too many values
    refused(0x13, config({}, {{599, {0, 0}}}), 4);
    refused(0x13, config({}, {{20, {0}, 4}}), 4);            // unknown flag
    refused(0x13, config({}, {}, 9), 4);
    refused(0x13, config({}, {}, 20, 99), 4);
    Bytes cut = config({{0, 1, 1}}, {{20, {0}}});
    cut.pop_back();
    refused(0x13, cut, 4);
    cut.insert(cut.end(), {0, 0, 0});
    refused(0x13, cut, 4);
    refused(0x14, {1, 0}, 2);  // none of them left a setup behind
    EXPECT_EQ(bank.holding(20), 0);
}

// The bytes MatPerfekt sends: the same vectors in its web/test/fiab.test.ts.
TEST_F(UsbRegisters, MatPerfektsBytes) {
    rm::set_stepper1_position(bank, -256);
    bank.set_input(242, 0x2A);
    raw({0xA5, 0x13, 0x22, 0x00, 0x0A, 0x00, 0xF4, 0x01, 0x02, 0x00, 0xF0, 0x00, 0x03, 0x01, 0x6E, 0x00, 0x01, 0x03, 0xC9,
         0x00, 0x01, 0x01, 0x7E, 0x04, 0x3D, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x45, 0x00, 0x01, 0x02, 0x00, 0x00});
    const auto f = run();
    ASSERT_EQ(f.size(), 1u);
    ASSERT_EQ(f[0].type, 0x8D);
    EXPECT_EQ(Bytes(f[0].payload.begin() + 4, f[0].payload.end()), (Bytes{4, 0xFF, 0xFF, 0x00, 0xFF, 0x2A, 0x00, 0x00, 0x00}));
    raw({0xA5, 0x14, 0x08, 0x00, 0x7F, 0x04, 0xFF, 0xFF, 0x00, 0xFF, 0x01, 0x00});
    EXPECT_TRUE(run().empty());
    EXPECT_EQ(bank.holding(201), 0x047F);
    EXPECT_EQ(rm::stepper1_target(bank), -256);
    EXPECT_EQ(bank.holding(69), 1);
    run(500);
    EXPECT_EQ(bank.holding(201), 0x047E);
    EXPECT_EQ(rm::stepper1_target(bank), -256);
}

TEST_F(UsbRegisters, FindsTheNextFrameAfterGarbage) {
    raw({1, 2, 3, sync, 0x01, 0xFF, 0xFF});  // too long
    auto f = run();
    ASSERT_EQ(f.size(), 1u);
    EXPECT_EQ(f[0].type, 0xEE);
    host(0x01, {});
    f = run();
    ASSERT_EQ(f.size(), 1u);
    EXPECT_EQ(f[0].type, 0x81);
}

TEST_F(UsbRegisters, AHostThatDoesNotReadBlocksNothing) {
    setup({{0, 0, 100}}, {{20, {0}}});
    for (int i = 0; i < 50; ++i) {
        link.service(now += 20);
    }
    EXPECT_LE(usb.tx.size(), usb.capacity);
    EXPECT_EQ(bank.holding(20), 0);
    for (const Frame& f : device()) EXPECT_EQ(f.payload.size(), 205u);  // whole frames only
}

}  // namespace
