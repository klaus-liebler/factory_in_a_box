// The network thread: one rtos::net::NetRuntime with every network service.
//
//   Ethernet  DHCP client (host name DEVICE_HOSTNAME; 192.168.250.2/24 while no server answers,
//             dhcp_fallback.hpp), mDNS <hostname>.local, SNTP
//   USB       composite device: CDC-NCM (Ethernet to the PC, 192.168.173.1, DHCP server
//             leasing 192.168.173.2) and CDC-ACM (Modbus RTU, unit 1); connected while
//             USB_VSENSE sees VBUS
//   HTTPS     https://<hostname>.local/ web app (every path: the single-page app),
//             /api/ login, logout, accounts (auth.hpp), wss://<hostname>.local/ws binary protocol
//             (ws_protocol.hh, see web.cpp) for logged-in users only
//   Modbus    TCP port 502, RTU over CDC-ACM: the register map (register_map.hpp)
//   OPC UA    opc.tcp://<hostname>.local:4840, Objects/FactoryControlUnit (register_map_opcua.hpp)
//   BACnet    BACnet/IP UDP 47808 on both interfaces, device instance DEVICE_BACNET_INSTANCE: the
//             objects of register_map_bacnet.hpp, Notification Class 1, Trend Logs (network.cpp)
//   MQTT      client of a broker, if one is set up (mqtt.hpp)
//
// Services reach every interface; the certificates come from the builder (build/assets).
#pragma once

#include <array>
#include <cstdint>
#include <span>
#include <string_view>

#include "comm.hpp"
#include "rtos/net/address.hpp"
#include "rtos/net/dns_resolver.hpp"
#include "rtos/net/https_server.hpp"
#include "rtos/net/stack.hpp"
#include "rtos/net/websocket_outbox.hpp"
#include "system.hpp"

namespace fcu::net {

using Pool = rtos::net::PacketPool<36>;  // the 64 KB DMA region also holds USB, UCPD and LED buffers
/// Every TCP port the FCU serves. The services start with these constants and the stack gets one listener
/// for each: a new TCP server gets its port here, otherwise its start finds no free listener.
namespace tcp_port {
inline constexpr std::uint16_t http = 80;  // HttpsServer's redirect to HTTPS
inline constexpr std::uint16_t https = 443;
inline constexpr std::uint16_t modbus = 502;
inline constexpr std::uint16_t opcua = 4840;
inline constexpr std::array all{http, https, modbus, opcua};
}  // namespace tcp_port
struct StackConfig : rtos::net::DefaultStackConfig {
    static constexpr std::size_t udp_sockets = 8;      // DHCP client+server, mDNS, SNTP, DNS, BACnet, spare
    static constexpr std::size_t tcp_connections = 12;  // browsers, Modbus TCP, OPC UA, MQTT, TIME_WAIT
    static constexpr std::size_t tcp_listeners = tcp_port::all.size();
    static constexpr std::size_t tcp_bulk_connections = 2;
};
using Stack = rtos::net::Stack<Pool, StackConfig>;
inline constexpr std::size_t max_https_sessions = 2;  // at most two browsers at once (each holds its WebSocket)
/// WebSocket messages up to 1280 bytes: the largest of ws_protocol.hh is 1160 (ListMissionsResponse).
inline constexpr std::size_t max_ws_message = 1280;
using Server = rtos::net::HttpsServer<Stack, max_https_sessions, max_ws_message>;
static_assert(Server::http_port == tcp_port::http);
/// WebSocket messages from the I/O thread (broadcasts).
using Outbox = rtos::net::WebSocketOutbox<Server, 4096, Kernel::Lock>;

/// The interfaces: Ethernet first, USB CDC-NCM second (a session over USB proves physical presence).
inline constexpr rtos::net::InterfaceId ethernet_interface = 0;
inline constexpr rtos::net::InterfaceId usb_interface = 1;
[[nodiscard]] constexpr WsProtocol::comm::Transport transport_of(rtos::net::InterfaceId id) noexcept {
    return id == ethernet_interface ? WsProtocol::comm::Transport::Ethernet
           : id == usb_interface    ? WsProtocol::comm::Transport::UsbNcm
                                    : WsProtocol::comm::Transport::None;
}

extern Stack stack;
extern rtos::net::DnsResolver<Stack> dns;
extern Server server;
extern Outbox outbox;

/// Starts the network thread (after the supply is up: the PHY and USB are power consumers).
void start() noexcept;

struct Status {
    bool ethernet_link = false;
    std::uint16_t ethernet_mbps = 0;
    bool ethernet_full_duplex = false;
    rtos::net::Ipv4Address ethernet_address{}, ethernet_netmask{};
    bool usb_configured = false;
    std::uint32_t rx_frames = 0, tx_frames = 0;
};
/// Snapshot for the I/O thread (registers, health bits).
[[nodiscard]] Status status() noexcept;

/// LAN8742 registers for the system page; the TDR cable test (about 2 ms) only without a link, it would
/// drop a running one (phy_tdr.hpp).
/// Network thread only (WebSocket handlers).
struct PhyDiagnostics {
    bool read_ok = false, tdr_available = false;
    std::uint16_t bsr = 0, physcsr = 0, mcsr = 0, secr = 0, scsir = 0, tcsr = 0, clr = 0;
};
[[nodiscard]] PhyDiagnostics phy_diagnostics() noexcept;

/// Adds this thread's links to the page "Kommunikation": OPC UA, Modbus TCP, BACnet and the web UI on
/// Ethernet and USB, Modbus RTU, MQTT (comm.hpp). Network thread only.
void collect_links(comm::Table& table, std::uint32_t now) noexcept;

/// Packet buffers: total, free now and the fewest free ever (task manager).
struct PoolUse {
    std::uint32_t capacity = 0, available = 0, min_available = 0;
};
[[nodiscard]] PoolUse packet_pool_use() noexcept;

/// The mDNS name, ".local" included ("<hostname>.local", after a conflict "<hostname>-2.local"). Read by
/// the display thread while the network thread may rename: at worst one picture with a torn name.
[[nodiscard]] std::string_view mdns_name() noexcept;

/// Unix time in ms from SNTP, 0 while not synchronised.
[[nodiscard]] std::uint64_t unix_ms() noexcept;

}  // namespace fcu::net
