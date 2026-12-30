// DhcpFallback (src/dhcp_fallback.hpp): static address without a DHCP server, the DHCP client keeps running.
#include "dhcp_fallback.hpp"

#include <gtest/gtest.h>

#include "net_fixture.hpp"  // rto5s/tests
#include "net_grant.hpp"

namespace {

using namespace test;
using State = DhcpClient<TestStack>::State;

constexpr Ipv4Address fallback_ip = Ipv4Address::from(192, 168, 250, 2);
constexpr Ipv4Config fallback_config{.address = fallback_ip, .netmask = Ipv4Address::from(255, 255, 255, 0)};

class DhcpFallbackTest : public NetTest {
protected:
    void SetUp() override {
        NetTest::SetUp();
        stack.set_config(eth, {});
        EXPECT_TRUE(client.start(granted(client)));
    }

    void run(std::uint32_t ms) {
        for (std::uint32_t t = 0; t < ms; t += 100) {
            poll(100);
            client.service();
            fallback.service();
            for (const Frame& f : sent()) {
                if (f.ethertype() == ethertype_ipv4 && f.ip_protocol() == ip_proto_udp && f.udp_dst_port() == 67) {
                    xid = load_be32(reinterpret_cast<const std::byte*>(f.udp_payload().data()) + 4);
                    ++requests;
                }
            }
        }
    }

    /// The server's OFFER (2) or ACK (5) of `device_ip` for the last request.
    void reply(std::uint8_t type) {
        std::vector<std::byte> m(240);
        m[0] = std::byte{2};
        m[1] = std::byte{1};
        m[2] = std::byte{6};
        store_be32(m.data() + 4, xid);
        device_ip.store(m.data() + 16);
        device_mac.store(m.data() + 28);
        store_be32(m.data() + 236, dhcp::magic_cookie);
        for (int b : {53, 1, int{type}, 54, 4, 192, 168, 77, 1, 1, 4, 255, 255, 255, 0, 51, 4, 0, 0, 14, 16, 255}) {
            m.push_back(static_cast<std::byte>(b));
        }
        deliver(udp(67, 68, m, Ipv4Address::broadcast(), peer_ip));
    }

    DhcpClient<TestStack> client{stack, eth, "fcu", {}};
    fcu::net::DhcpFallback<TestStack> fallback{stack, client, fallback_config};
    std::uint32_t xid = 0;
    int requests = 0;
};

TEST_F(DhcpFallbackTest, AddressWithoutServer) {
    run(14'000);
    EXPECT_FALSE(stack.configured(eth));
    EXPECT_FALSE(stack.claiming(eth));
    run(12'000);  // 15 s, then the RFC 5227 probes
    EXPECT_EQ(stack.local_address(eth), fallback_ip);
}

TEST_F(DhcpFallbackTest, LeaseReplacesTheFallback) {
    run(30'000);
    ASSERT_EQ(stack.local_address(eth), fallback_ip);
    const int before = requests;
    run(70'000);
    EXPECT_GT(requests, before);  // still asking
    EXPECT_EQ(stack.local_address(eth), fallback_ip);
    reply(2);
    run(100);
    reply(5);
    run(12'000);
    EXPECT_TRUE(client.bound());
    EXPECT_EQ(stack.local_address(eth), device_ip);
    run(60'000);
    EXPECT_EQ(stack.local_address(eth), device_ip);  // the fallback does not come back
}

TEST_F(DhcpFallbackTest, StaysAwayWhileAServerAnswers) {
    run(14'900);
    reply(2);
    run(200);
    ASSERT_EQ(client.state(), State::Requesting);
    reply(5);
    run(12'000);
    EXPECT_EQ(stack.local_address(eth), device_ip);
}

TEST_F(DhcpFallbackTest, WaitsForTheLink) {
    driver.link = false;
    run(60'000);
    EXPECT_FALSE(stack.configured(eth));
    EXPECT_FALSE(stack.claiming(eth));
    driver.link = true;
    run(14'000);
    EXPECT_FALSE(stack.claiming(eth));  // the 15 s count from the link
    run(12'000);
    EXPECT_EQ(stack.local_address(eth), fallback_ip);
}

}  // namespace
