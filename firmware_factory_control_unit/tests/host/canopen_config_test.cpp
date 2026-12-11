// The FCU's CANopen configuration (src/canopen_config.hpp): the generated dictionary and PDO defaults
// with the rto5s slave - what MatPerfekt's CANopen app expects of node 20h (docs/canopen-konzept.md).
#include <gtest/gtest.h>

#include <cstdint>
#include <vector>

#include "canopen_config.hpp"
#include "register_map.hpp"
#include "rtos/modbus/register_bank.hpp"

namespace {

namespace co = rtos::canopen;
namespace ec = rtos::ethercat;
namespace rm = register_map;
namespace rmc = register_map::canopen;
constexpr std::string_view software = "test";
using Od = fcu::canopen::Dictionary<3, 0xCAFE'F00D, &software>;
constexpr std::uint8_t node = 0x20;

const ec::OdEntry* entry_of(std::uint32_t mapping) {
    for (const auto& o : Od::objects) {
        if (o.index == mapping >> 16) return o.entry(static_cast<std::uint8_t>(mapping >> 8));
    }
    return nullptr;
}

TEST(CanopenConfig, EveryDefaultMappingIsMappable) {
    const auto check = [](const auto& pdos, std::uint16_t access) {
        for (const auto& p : pdos) {
            for (std::size_t i = 0; i < p.count; ++i) {
                const std::uint32_t m = rmc::pdos.entry(p, i);
                const ec::OdEntry* e = entry_of(m);
                ASSERT_NE(e, nullptr) << std::hex << m;
                EXPECT_NE(e->access & access, 0) << std::hex << m;
                EXPECT_EQ(8 * ec::entry_bytes(*e), m & 0xFF) << std::hex << m;
            }
        }
    };
    check(rmc::rpdos, ec::access::rxpdo);
    check(rmc::tpdos, ec::access::txpdo);
}

TEST(CanopenConfig, MatPerfektsNode) {
    EXPECT_EQ(rmc::default_node_id, 0x20);
    EXPECT_EQ(rmc::bitrate, 500'000u);
    EXPECT_EQ(rmc::heartbeat_ms, 1000);
    const auto valid = [](const auto& pdos) {
        std::size_t n = 0;
        for (const auto& p : pdos) n += p.valid() ? 1 : 0;
        return n;
    };
    EXPECT_EQ(valid(rmc::rpdos), 4u);  // the pre-defined connection set
    EXPECT_EQ(valid(rmc::tpdos), 4u);
    for (const auto& p : rmc::tpdos) {
        EXPECT_EQ(p.transmission, 254);
        if (p.valid()) EXPECT_EQ(p.event_ms, 100);
    }
}

struct CanopenFcu : ::testing::Test {
    rtos::modbus::RegisterBank<rm::holding_count, rm::input_count> bank;
    fcu::canopen::Slave slave{Od::objects, bank, fcu::canopen::slave_config, rmc::pdos};

    std::vector<co::Frame> sent() {
        std::vector<co::Frame> v;
        co::Frame f;
        while (slave.pop(f)) v.push_back(f);
        return v;
    }
    std::uint32_t upload(std::uint16_t index, std::uint8_t sub) {
        slave.receive({.id = 0x600 + node, .length = 8, .data = {0x40, static_cast<std::uint8_t>(index), static_cast<std::uint8_t>(index >> 8), sub}}, 0);
        const auto v = sent();
        if (v.size() != 1 || v[0].data[0] == 0x80) return 0xDEAD'BEEF;
        return v[0].data[4] | (v[0].data[5] << 8) | (v[0].data[6] << 16) | (std::uint32_t{v[0].data[7]} << 24);
    }
};

TEST_F(CanopenFcu, BootsServesTheIdentityAndSendsTheFourTpdosInOperational) {
    slave.boot(0);
    auto v = sent();
    ASSERT_EQ(v.size(), 1u);
    EXPECT_EQ(v[0].id, 0x720);
    EXPECT_EQ(upload(0x1018, 1), rm::ethercat::vendor_id);
    EXPECT_EQ(upload(0x1018, 4), 0xCAFE'F00Du);
    EXPECT_EQ(upload(0x1017, 0), 1000u);
    slave.receive({.id = 0, .length = 2, .data = {co::nmt::start, node}}, 0);
    v = sent();
    ASSERT_EQ(v.size(), 5u);  // the heartbeat, then TPDO 1..4
    EXPECT_EQ(v[0].id, 0x720);
    for (std::size_t i = 0; i < 4; ++i) {
        EXPECT_EQ(v[1 + i].id, 0x180 + 0x100 * i + node);
        EXPECT_EQ(v[1 + i].length, rmc::pdos.bits(rmc::tpdos[i]) / 8);
    }
}

TEST_F(CanopenFcu, RpdoOneSetsTheValvesOnlyInOperational) {
    slave.boot(0);
    slave.receive({.id = 0, .length = 2, .data = {co::nmt::start, node}}, 0);
    (void)sent();
    const auto& p = rmc::rpdos[0];
    co::Frame f{.id = 0x200 + node, .length = static_cast<std::uint8_t>(rmc::pdos.bits(p) / 8), .data = {1, 0, 1, 0, 0, 0, 1, 0}};
    slave.receive(f, 0);
    EXPECT_EQ(upload(static_cast<std::uint16_t>(rmc::pdos.entry(p, 0) >> 16), static_cast<std::uint8_t>(rmc::pdos.entry(p, 0) >> 8)), 1u);
    EXPECT_EQ(upload(static_cast<std::uint16_t>(rmc::pdos.entry(p, 2) >> 16), static_cast<std::uint8_t>(rmc::pdos.entry(p, 2) >> 8)), 0u);
    slave.receive({.id = 0, .length = 2, .data = {co::nmt::enter_pre_operational, node}}, 0);
    (void)sent();
    EXPECT_EQ(upload(static_cast<std::uint16_t>(rmc::pdos.entry(p, 0) >> 16), static_cast<std::uint8_t>(rmc::pdos.entry(p, 0) >> 8)), 0u);  // left OPERATIONAL
}

}  // namespace
