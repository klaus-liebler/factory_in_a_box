// Network thread of the FCU firmware (see network.hpp).
#include "network.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <optional>
#include <string_view>

#include "auth.hpp"
#include "board/chip.hpp"
#include "board/fcu.hpp"
#include "comm_state.hpp"
#include "device_ids.hh"
#include "dhcp_fallback.hpp"
#include "firmware_constants.hh"
#include "mqtt.hpp"
#include "phy_tdr.hpp"
#include "pins.hpp"
#include "register_map_bacnet.hpp"
#include "register_map_opcua.hpp"
#include "rtos/bacnet/device.hpp"
#include "rtos/modbus/rtu_service.hpp"
#include "rtos/net/bacnet_ip.hpp"
#include "rtos/net/dhcp.hpp"
#include "rtos/net/dhcp_server.hpp"
#include "rtos/net/mdns.hpp"
#include "rtos/net/modbus_tcp_server.hpp"
#include "rtos/net/opcua_server.hpp"
#include "rtos/net/service.hpp"
#include "rtos/net/sntp.hpp"
#include "rtos/net/tls.hpp"
#include "rtos/net/tls_memory.hpp"
#include "rtos/opcua/clock.hpp"
#include "rtos/opcua/ns0_base.hpp"
#include "rtos/opcua/registers.hpp"
#include "rtos/time.hpp"
#include "rtos/usb/cdc_acm.hpp"
#include "rtos/usb/cdc_ncm.hpp"
#include "rtos/usb/descriptors.hpp"
#include "rtos/usb/device.hpp"
#include "rtos/usb/webusb.hpp"
#include "task_monitor.hpp"
#include "usb_registers.hpp"
#include "watchdog.hpp"
#include "web.hpp"

namespace fcu::net {
namespace {

namespace rn = rtos::net;
namespace ua = rtos::opcua;

// ---- assets from the builder (build/assets, #embed) -------------------------------------------
constexpr unsigned char index_html_br[] = {
#embed "index.html.br"
};
constexpr unsigned char https_certificate[] = {
#embed "device_https_certificate.der"
};
constexpr unsigned char https_private_key[] = {
#embed "device_https_key.der"
};
constexpr unsigned char opcua_certificate[] = {
#embed "device_certificate.der"
};
constexpr unsigned char opcua_private_key[] = {
#embed "device_key.der"
};
constexpr unsigned char ca_certificate[] = {
#embed "root_ca.der"
};

template <std::size_t N>
std::span<const std::byte> as_span(const unsigned char (&a)[N]) {
    return {reinterpret_cast<const std::byte*>(a), N};
}

constexpr rn::MacAddress mac(const std::uint8_t (&m)[6]) {
    return rn::MacAddress::from(m[0], m[1], m[2], m[3], m[4], m[5]);
}

// ---- stack and drivers ------------------------------------------------------------------------
constexpr std::size_t eth_rx_descriptors = 8;
using Ethernet = board::Ethernet<Pool, eth_rx_descriptors>;
static_assert(Pool::capacity() >= eth_rx_descriptors + StackConfig::rx_reserve + StackConfig::tcp_connections,
              "packet pool too small for RX ring + receive reserve + one segment per connection");

RTOS_DMA_BUFFER Pool packet_pool;
RTOS_DMA_BUFFER Ethernet ethernet{packet_pool, mac(DEVICE_ETH_MAC), board::phy_address};
}  // namespace
Stack stack{packet_pool};
namespace {
constexpr rn::InterfaceId eth_if = ethernet_interface;  // first attach(): unconfigured until DHCP

// ---- USB: CDC-NCM (interfaces 0, 1) + CDC-ACM for Modbus RTU (2, 3) + WebUSB for the registers (4) ---
namespace usb = rtos::usb;
// The PC's NIC gets DEVICE_USB_NCM_MAC (iMACAddress); this end uses the same address with the
// lowest bit of the last octet flipped, so the two ends of the link differ.
constexpr rn::MacAddress usb_device_mac = rn::MacAddress::from(
    DEVICE_USB_NCM_MAC[0], DEVICE_USB_NCM_MAC[1], DEVICE_USB_NCM_MAC[2], DEVICE_USB_NCM_MAC[3],
    DEVICE_USB_NCM_MAC[4], static_cast<std::uint8_t>(DEVICE_USB_NCM_MAC[5] ^ 0x01));
constexpr usb::CdcNcmInfo ncm_info{.interface = 0, .notify_ep = 0x81, .out_ep = 0x02, .in_ep = 0x82,
                                   .string = 4, .mac_string = 5};
constexpr usb::CdcAcmInfo acm_info{.interface = 2, .notify_ep = 0x83, .out_ep = 0x04, .in_ep = 0x84, .string = 6};
/// The registers for a page in the browser (usb_registers.hpp, docs/webusb.md).
constexpr usb::WebUsbInfo webusb_info{.interface = 4, .out_ep = 0x05, .in_ep = 0x85, .string = 7};
// release 2.00: Windows remembers per VID/PID/release whether a device has Microsoft OS descriptors (1.00
// had none, 1.01 is MatPerfekt's STM32G431, which has the same test VID/PID)
constexpr auto usb_device_descriptor = usb::device_descriptor({.release = 0x0200, .usb_version = 0x0210});
constexpr auto usb_configuration = usb::configuration_descriptor(
    {.max_power_ma = 100, .self_powered = true}, usb::cdc_ncm_function(ncm_info), usb::cdc_acm_function(acm_info),
    usb::webusb_function(webusb_info));
/// Windows binds WinUSB to interface 4 only; NCM and ACM keep their drivers.
constexpr auto usb_winusb = usb::ms_os_20_winusb("{0E9B4C52-6A0F-4D0B-9C57-2F61D8A3B7C4}", webusb_info.interface);
constexpr auto usb_bos = usb::webusb_bos(usb_winusb);
constexpr std::array<std::string_view, 7> usb_strings{
    "Klaus Liebler", "FactoryControl Unit", DEVICE_USB_SERIAL_STRING, "FactoryControl Network",
    DEVICE_USB_NCM_MAC_STRING, "FactoryControl Modbus RTU", "FactoryControl WebUSB"};
constexpr usb::DeviceDescriptors usb_descriptors{.device = usb_device_descriptor,
                                                .configuration = usb_configuration,
                                                .strings = usb_strings,
                                                .bos = usb_bos,
                                                .ms_os_20 = usb_winusb};

using UsbController = board::UsbDevice;
UsbController usb_fs;
RTOS_DMA_BUFFER usb::CdcNcm<Pool> ncm{ncm_info, packet_pool, usb_device_mac};
usb::CdcAcm<> acm{acm_info};
usb::WebUsb<8, 16> webusb{webusb_info};  // 16 packets: an answer and a periodic message at their largest
static_assert(2 * usb_registers::frame_packets <= 16 && usb_registers::packet_size == decltype(webusb)::packet_size);
std::array<usb::Function*, 3> usb_functions{&ncm, &acm, &webusb};
usb::Device<UsbController> usb_device{usb_fs, usb_descriptors, usb_functions};

constexpr rn::Ipv4Config usb_address{.address = rn::Ipv4Address::from(192, 168, 173, 1),
                                     .netmask = rn::Ipv4Address::from(255, 255, 255, 0)};
rn::DhcpServer<Stack> usb_dhcp{stack, 1, {.first = rn::Ipv4Address::from(192, 168, 173, 2), .count = 1}};
rtos::modbus::RtuService<usb::CdcAcm<>, Stack> modbus_rtu{acm, stack, registers, 1, 5};

// ---- name services, time ------------------------------------------------------------------------
rn::MdnsResponder<Stack> mdns{stack, DEVICE_HOSTNAME};
rn::SntpClient<Stack> sntp{stack, rn::Ipv4Address::any(), 123, 3'600'000};
}  // namespace
rtos::net::DnsResolver<Stack> dns{stack};

std::string_view mdns_name() noexcept { return mdns.name(); }
namespace {
constexpr std::string_view sntp_host = "pool.ntp.org";

// ---- TLS + HTTPS ------------------------------------------------------------------------------
// wolfSSL static pool of TLS and OPC UA: the rto5s fcu_net sizing (measured with 6 sessions,
// 2 concurrent handshakes and the OPC UA RSA opens), see rto5s apps/net/main.cpp.
constexpr std::array<std::uint32_t, 7> tls_bucket_sizes{64, 128, 256, 512, 1024, 2176, 5632};
constexpr std::array<std::uint32_t, 7> tls_bucket_counts{64, 24, 36, 8, 6, 10, 3};
alignas(16) std::array<std::byte, 72 * 1024> tls_memory;
rn::TlsServerContext tls_context;

// Every path is the single-page app (it routes by window.location.pathname).
const std::array<rn::HttpResource, 1> resources{{
    {"*", "text/html; charset=utf-8", "br", as_span(index_html_br)},
}};

const Server::WebSocketHandler ws_handler{nullptr, &web::on_opened, &web::on_message, &web::on_closed};

// ---- Modbus TCP, OPC UA ------------------------------------------------------------------------
rn::ModbusTcpServer<Stack, 2> modbus_tcp{stack, registers};

// The generated nodes and references are checked as full entries at compile time; flash holds
// them compact (address_space.hpp): the namespace-0 skeleton as Node entries, the generated nodes
// as CompactAppNode (40 instead of 184 bytes), the references by node index (8 instead of 100).
constexpr auto ua_all_nodes = ua::JoinNodes(ua::kBaseNodes, register_map::opcua::nodes);
constexpr auto ua_references = ua::JoinReferences(ua::kBaseReferences, register_map::opcua::references);
static_assert(ua::AllTypedNodesHaveDataType(ua_all_nodes));
static_assert(ua::AllDataTypesResolve(ua_all_nodes));
static_assert(ua::AllReferencesResolve(ua_all_nodes, ua_references));
OPCUA_RODATA constexpr auto ua_base_nodes = ua::kBaseNodes;
OPCUA_RODATA constexpr auto ua_app_nodes = ua::CompactNodes(register_map::opcua::nodes);
constexpr auto ua_indexed_references = ua::IndexReferences(ua_base_nodes, ua_references, nullptr, ua_app_nodes);
constexpr ua::AddressSpace ua_space(ua_base_nodes, ua_indexed_references, nullptr, ua_app_nodes);

constexpr auto opcua_endpoint = [] {
    std::array<char, 64> url{};
    constexpr std::string_view prefix = "opc.tcp://", suffix = ".local:4840";
    std::size_t n = 0;
    for (const std::string_view part : {prefix, std::string_view(DEVICE_HOSTNAME), suffix}) {
        for (const char c : part) {
            url[n++] = c;
        }
    }
    return url;
}();
rn::OpcUaServer<Stack, 2> opcua{stack, ua_space, std::string_view(opcua_endpoint.data())};

// ---- BACnet/IP (UDP 47808): the building automation view of the register map ---------------------
// The objects come from the schema ([BacnetObject], register_map_bacnet.hpp): sensors as Analog/Binary
// Inputs, valves and the vacuum pump as Binary Outputs, the conveyor and compressor drives as Analog
// Outputs (percent), the WS2812 patterns as Multi-state Outputs (lighting scenes). Writes go through
// the register bank like Modbus and OPC UA writes (the PLC's write filter applies). Configuration
// written over BACnet (limits, recipients, trend log settings) lives in RAM until the next restart.
namespace bn = rtos::bacnet;
namespace rb = register_map::bacnet;
/// Notification Class 1: every alarm of the schema ([BacnetAlarm(1)]); recipients are written by
/// the building management system (Recipient_List). To-offnormal and to-fault need an acknowledgment.
constexpr std::array<bn::NotificationClassDef, 1> bacnet_classes{{
    {.instance = 1, .name = "Stoerungen", .description = "Stoermeldungen der Factory Control Unit",
     .priority = {64, 32, 128}, .ack_required = bn::transition::to_offnormal | bn::transition::to_fault},
}};
constexpr auto firmware_revision = [] {
    std::array<char, 24> v{};
    std::size_t n = 0;
    for (const unsigned part : {unsigned{FW_VERSION_MAJOR}, unsigned{FW_VERSION_MINOR}, unsigned{FW_VERSION_PATCH}}) {
        if (n != 0) {
            v[n++] = '.';
        }
        char digits[6]{};
        std::size_t d = 0;
        unsigned x = part;
        do {
            digits[d++] = static_cast<char>('0' + x % 10);
            x /= 10;
        } while (x != 0);
        while (d != 0) {
            v[n++] = digits[--d];
        }
    }
    return v;
}();
constexpr bn::DeviceConfig bacnet_config{
    .instance = DEVICE_BACNET_INSTANCE,
    .name = DEVICE_HOSTNAME,
    .description = "Factory Control Unit",
    .location = "Factory in a box",
    .vendor_name = "Klaus Liebler",
    .vendor_id = 0,  // no ASHRAE vendor identifier of our own yet (like the EtherCAT vendor id 0)
    .model_name = "FactoryControl Unit",
    .firmware_revision = std::string_view(firmware_revision.data()),
    .application_software_version = std::string_view(firmware_revision.data()),
    .serial_number = DEVICE_USB_SERIAL_STRING,
    .utc_offset_min = -60,  // CET
    .eu_summer_time = true,
};
/// The WebUSB register service in the network thread; what it queues goes out at once.
struct WebUsbRegisters {
    usb_registers::Service<decltype(webusb)> registers_link{
        webusb, registers,
        {.name = "FactoryControl Unit", .firmware = std::string_view(firmware_revision.data()), .board = "fcu"}};
    void service() noexcept {
        if (registers_link.service(stack.now_ms())) {
            usb_device.service();
        }
    }
    [[nodiscard]] std::uint32_t next_deadline() const noexcept { return registers_link.next_deadline(); }
} webusb_registers;
bn::DeviceStorage<rb::points.size(), bacnet_classes.size(), rb::trend_logs.size(), rb::trend_records> bacnet_storage;
/// The wall clock is SNTP's; a BACnet TimeSynchronization does not set it (set_unix_ms null).
const bn::Clock bacnet_clock{nullptr, [](void*) noexcept { return unix_ms(); }, nullptr};
const bn::DeviceHooks bacnet_hooks{nullptr, [](void*, bn::ReinitializeState state) noexcept {
                                       RTOS_LOG_WARN("bacnet: ReinitializeDevice (%s), resetting",
                                                     state == bn::ReinitializeState::Coldstart ? "coldstart" : "warmstart");
                                       kernel.sleep(100);  // the log line goes out first
                                       Port::system_reset();
                                   }};
bn::Device bacnet{bacnet_config, {rb::points, bacnet_classes, rb::trend_logs}, bacnet_storage.view(), registers,
                  bacnet_clock, bacnet_hooks};
constexpr std::array<std::string_view, 2> bacnet_port_names{"Ethernet", "USB"};
float bacnet_link_speed(void*, rn::InterfaceId i) noexcept;
rn::BacnetIpServer<Stack> bacnet_ip{stack, bacnet,
                                    {.port_names = bacnet_port_names,
                                     .link_speed = &bacnet_link_speed,
                                     .dhcp = rn::InterfaceSet::of({ethernet_interface})}};

// ---- thread ------------------------------------------------------------------------------------
Kernel::Thread net_tcb;
// Deepest path: an OPC UA OpenSecureChannel step with the RSA-2048 key, ~13.5 KB (rto5s fcu_net).
alignas(8) std::array<std::byte, 20 * 1024> net_stack;
constexpr std::size_t slot_wake = 0;

std::atomic<bool> link_up{false};
std::atomic<std::uint32_t> eth_address{0}, eth_netmask{0};
std::atomic<bool> usb_configured{false};

void on_sntp_host(void*, std::string_view name, std::optional<rn::IpAddress> address) noexcept {
    if (!address) {
        RTOS_LOG_WARN("sntp: %.*s not resolved", RTOS_SV(name));
        return;
    }
    sntp.set_server(*address, 123);
}

void on_dhcp_bound(void*, const rn::DhcpLease& lease, bool renewed) noexcept {
    const unsigned a = lease.config.address.value;
    RTOS_LOG_INFO("dhcp: %s %u.%u.%u.%u, lease %u s", renewed ? "renewed" : "bound", a >> 24, (a >> 16) & 0xFF,
                  (a >> 8) & 0xFF, a & 0xFF, static_cast<unsigned>(lease.lease_s));
    if (!renewed) {
        dns.set_servers(lease.dns);
        if (lease.ntp[0] != rn::Ipv4Address::any()) {
            sntp.set_server(lease.ntp[0], 123);
        } else if (!dns.resolve(sntp_host, &on_sntp_host, nullptr)) {
            RTOS_LOG_WARN("sntp: no DNS server for %.*s", RTOS_SV(sntp_host));
        }
    }
}
void on_dhcp_lost(void*) noexcept { RTOS_LOG_WARN("dhcp: lease lost"); }
void on_dhcp_declined(void*, rn::Ipv4Address) noexcept { RTOS_LOG_WARN("dhcp: offered address in use, declined"); }
void on_mdns_renamed(void*, std::string_view name) noexcept {
    RTOS_LOG_WARN("mdns: name conflict, now %.*s", RTOS_SV(name));
}

const rn::DhcpClient<Stack>::Handler dhcp_handler{nullptr, &on_dhcp_bound, &on_dhcp_lost, &on_dhcp_declined};
rn::DhcpClient<Stack> dhcp{stack, eth_if, DEVICE_HOSTNAME, dhcp_handler};

/// Without a DHCP server (a PC plugged in directly, set to 192.168.250.1): this address. No gateway.
constexpr rn::Ipv4Config eth_fallback{.address = rn::Ipv4Address::from(192, 168, 250, 2),
                                      .netmask = rn::Ipv4Address::from(255, 255, 255, 0)};
DhcpFallback<Stack> dhcp_fallback{stack, dhcp, eth_fallback};

/// The Ethernet address for status(), leased or fallback.
void on_address_changed(void*, rn::InterfaceId id, const rn::Ipv4Config& config) noexcept {
    if (id != eth_if) {
        return;
    }
    eth_address = config.address.value;
    eth_netmask = config.netmask.value;
    if (config.address == eth_fallback.address && !dhcp.bound()) {
        RTOS_LOG_WARN("net: no DHCP server, static 192.168.250.2 (DHCP goes on)");
    }
}
const rn::NetEventHandler address_events{nullptr, nullptr, &on_address_changed, nullptr};

/// Link and VBUS polling (USB device: connected while VBUS is there), SNTP log line.
struct LinkTasks {
    using NetParts = rn::NetPartList<rn::EventHandlerSlot>;
    static constexpr rtos::Tick poll_ms = 250;
    rtos::Tick next_poll = 0;
    bool link = false, vbus = false, synced = false;

    [[nodiscard]] bool start(rn::NetGrant<LinkTasks> grant) noexcept {
        return stack.subscribe(grant.part(rn::EventHandlerSlot{}), address_events);
    }
    void service() noexcept {
        const rtos::Tick now = stack.now_ms();
        if (!rtos::reached(now, next_poll)) {
            return;
        }
        next_poll = now + poll_ms;
        if (ethernet.poll_link() != link) {  // the stack sees it at its next poll
            link = !link;
            link_up = link;
            RTOS_LOG_INFO("net: ethernet link %s", link ? "up" : "down");
        }
        // Without a digital VBUS sense (the Nucleo) the device is always connected: without a host
        // that is only the D+ pull-up.
        if (const bool v = !pins::usb_vbus_sensed || pins::gpio::read(pins::usb_vsense); v != vbus) {
            vbus = v;
            if (v) {
                usb_device.connect();
            } else {
                usb_device.disconnect();
            }
            RTOS_LOG_INFO("usb: VBUS %s", v ? "present, connected" : "gone, disconnected");
        }
        usb_configured = usb_device.state() == usb::DeviceState::Configured;
        if (sntp.synchronized() && !synced) {
            synced = true;
            RTOS_LOG_INFO("net: sntp synchronized");
        }
    }
    [[nodiscard]] std::uint32_t next_deadline() const noexcept { return next_poll; }
} link_tasks;

// ---- runtime: every network service, in the order they run ----------------------------------------
// The TCP listeners, UDP sockets and event handlers they take are checked against StackConfig here.
rn::NetRuntime runtime{stack,
                       rn::service<"usb">(usb_device),  // first: drains the controller's events
                       rn::service<"link">(link_tasks),
                       rn::service<"dhcp">(dhcp),
                       rn::service<"dhcp-fallback">(dhcp_fallback),  // after dhcp: sees its new state
                       rn::service<"usb-dhcp">(usb_dhcp),
                       rn::service<"dns">(dns),
                       rn::service<"mdns">(mdns),
                       rn::service<"sntp">(sntp),
                       rn::service<"https">(server),
                       rn::service<"auth">(auth::service()),
                       rn::service<"ws-outbox">(outbox),
                       rn::service<"log-mirror">(web::log_mirror()),
                       rn::service<"modbus">(modbus_tcp),
                       rn::service<"modbus-rtu">(modbus_rtu),
                       rn::service<"webusb">(webusb_registers),
                       rn::service<"opcua">(opcua),
                       rn::service<"bacnet">(bacnet_ip),
                       rn::service<"mqtt">(mqtt::service())};

/// Network Port Link_Speed: the negotiated Ethernet speed; USB full speed for CDC-NCM.
float bacnet_link_speed(void*, rn::InterfaceId i) noexcept {
    if (i == ethernet_interface) {
        return link_up ? static_cast<float>(ethernet.speed_mbps()) * 1e6f : 0.0f;
    }
    return 12e6f;
}

bool rng_fill(std::span<std::byte> out) noexcept {
    for (std::size_t i = 0; i < out.size(); i += 4) {
        const std::uint32_t r = board::Rng::next();
        for (std::size_t j = 0; j < 4 && i + j < out.size(); ++j) {
            out[i + j] = static_cast<std::byte>(r >> (8 * j));
        }
    }
    return true;
}

void net_main(void*) {
    board::init_ethernet();
    if (!ethernet.init(board::hclk_hz)) {
        RTOS_LOG_ERROR("net: ETH DMA reset timed out (no RMII reference clock?)");
    }
    board::Rng::init();
    [[maybe_unused]] const rn::InterfaceId e = stack.attach(ethernet);
    contract_assert(e == eth_if);
    [[maybe_unused]] const rn::InterfaceId u = stack.attach(ncm, usb_address);
    contract_assert(u == usb_interface);
    stack.set_random([](void*) noexcept { return board::Rng::next(); }, nullptr);

    enable_irq(Ethernet::irq_number, irq_priority_net);

    if (!rn::TlsServerContext::initialize_library(
            &rng_fill, []() noexcept -> std::uint32_t { return kernel.now() / 1000; },
            []() noexcept { return board::CycleCounter::now(); })) {
        RTOS_LOG_ERROR("tls: library init failed");
        return;
    }
    rn::tls_pool_tracking_start();
    if (const auto r = tls_context.init(tls_memory, {as_span(https_certificate), as_span(https_private_key)},
                                        static_cast<int>(max_https_sessions), {tls_bucket_sizes, tls_bucket_counts});
        r != rn::TlsInitResult::Ok) {
        RTOS_LOG_ERROR("tls: context init failed, step %u", static_cast<unsigned>(r));
        return;
    }
    ua::SetClock([]() noexcept { return sntp.unix_ms(kernel.now()); }, []() noexcept { return kernel.now64(); });
    if (const auto r = opcua.init({as_span(opcua_certificate), as_span(opcua_private_key), as_span(ca_certificate)}, {});
        r != rn::OpcUaInitResult::Ok) {
        RTOS_LOG_ERROR("opcua: init failed, step %u", static_cast<unsigned>(r));
        return;
    }
    ua::registers::Bind(registers);
    auth::init();
    server.set_api(auth::api_handler());

    runtime.start<"dns">();
    runtime.start<"mqtt">();
    if (!runtime.start<"mdns">(rn::InterfaceSet::all(), &on_mdns_renamed)) {
        RTOS_LOG_ERROR("mdns: start failed");
    }
    [[maybe_unused]] const bool subscribed = runtime.start<"link">();
    contract_assert(subscribed);
    if (!runtime.start<"dhcp">() || !runtime.start<"usb-dhcp">()) {
        RTOS_LOG_ERROR("dhcp: start failed");
    }
    if (!runtime.start<"sntp">()) {
        RTOS_LOG_ERROR("sntp: start failed");
    }
    {
        using enum WsProtocol::comm::Protocol;
        server.set_trace(comm::trace_sink<Https>);
        modbus_tcp.set_trace(comm::trace_sink<ModbusTcp>);
        modbus_rtu.server().set_trace(comm::trace_sink<ModbusRtu, WsProtocol::comm::Transport::UsbCdc>);
        opcua.set_trace(comm::trace_sink<OpcUa>);
        bacnet_ip.set_trace(comm::trace_sink<Bacnet>);
    }
    if (!runtime.start<"https">(tcp_port::https)) {
        RTOS_LOG_ERROR("https: listen failed");
    }
    if (!runtime.start<"modbus">(tcp_port::modbus)) {
        RTOS_LOG_ERROR("modbus: listen failed");
    }
    if (!runtime.start<"opcua">(tcp_port::opcua)) {
        RTOS_LOG_ERROR("opcua: listen failed");
    }
    if (!runtime.start<"bacnet">()) {  // after both interfaces are attached: one Network Port each
        RTOS_LOG_ERROR("bacnet: bind failed");
    }
    outbox.set_wake([](void*) noexcept { kernel.notify(net_tcb, slot_wake, 1, rtos::NotifyAction::SetBits); },
                    nullptr);

    runtime.set_cycle_counter([]() noexcept { return board::CycleCounter::now(); });
    // USB last: the PC sees the device (pull-up on) only now that the loop serves it and the DHCP
    // server answers. Started before the TLS and OPC UA setup (seconds: certificates, RSA key), the
    // PC's first DHCP requests went unanswered and Windows gave the adapter a 169.254 address,
    // asking again only minutes later.
    board::init_usb();
    usb_fs.start();
    enable_irq(UsbController::irq, irq_priority_net);
    RTOS_LOG_INFO("net: https://%s.local/, opc.tcp://%s.local:4840, modbus tcp 502", DEVICE_HOSTNAME, DEVICE_HOSTNAME);
    RTOS_LOG_INFO("net: bacnet/ip udp 47808, device %lu", static_cast<unsigned long>(DEVICE_BACNET_INSTANCE));
    for (;;) {
        watchdog::supervisor.net_alive(kernel.now());
        const std::uint32_t wake = runtime.run_once(kernel.now());
        (void)kernel.notify_wait(slot_wake, runtime.sleep_ms(wake, kernel.now()));
    }
}

}  // namespace

constexpr rn::HttpsServerConfig https_config{};
Server server{stack, tls_context, resources, "/ws", ws_handler, https_config};
Outbox outbox{server};

void start() noexcept {
    task_monitor::spawn(net_tcb, {.name = "net", .entry = &net_main, .stack = net_stack, .priority = net_priority});
}

Status status() noexcept {
    return {.ethernet_link = link_up,
            .ethernet_mbps = ethernet.speed_mbps(),
            .ethernet_full_duplex = ethernet.full_duplex(),
            .ethernet_address = rn::Ipv4Address{eth_address},
            .ethernet_netmask = rn::Ipv4Address{eth_netmask},
            .usb_configured = usb_configured,
            .rx_frames = stack.stats().rx_frames,
            .tx_frames = stack.stats().tx_frames};
}

void collect_links(comm::Table& table, std::uint32_t now) noexcept {
    namespace wc = WsProtocol::comm;
    const auto up = [](rn::InterfaceId i) { return stack.link_up(i) && stack.configured(i); };
    const auto link = [&](wc::Protocol protocol, rn::InterfaceId i, const rn::Activity& a) {
        wc::Link l = comm::quiet_link(protocol, transport_of(i));
        l.rx = a.received;
        l.tx = a.sent;
        l.errors = a.errors;
        l.idleMs = comm::idle_ms(a.received != 0, a.last_ms, now);
        l.peer = a.peer.v4().value;
        return l;
    };
    // a TCP server: its clients, then a link per interface
    const auto tcp = [&](wc::Protocol protocol, const auto& service) {
        std::array<std::size_t, Stack::max_interfaces> clients{};
        service.each_client([&](const Stack::TcpConnection& c, std::uint32_t last_ms) {
            const rn::InterfaceId i = c.arrival_interface();
            ++clients[i];
            table.clients.push_back({.protocol = protocol, .transport = transport_of(i), .port = c.remote_port(),
                                     .address = c.remote_address().v4().value, .idleMs = now - last_ms});
        });
        for (rn::InterfaceId i = 0; i < Stack::max_interfaces; ++i) {
            wc::Link l = link(protocol, i, service.activity()[i]);
            l.state = comm::connection_state(up(i), clients[i]);
            table.links.push_back(l);
        }
    };
    tcp(wc::Protocol::OpcUa, opcua);
    tcp(wc::Protocol::ModbusTcp, modbus_tcp);
    const rtos::modbus::RtuStats& rtu = modbus_rtu.server().stats();
    wc::Link serial = comm::quiet_link(wc::Protocol::ModbusRtu, wc::Transport::UsbCdc);
    serial.errors = rtu.crc_errors + rtu.overruns;
    serial.rx = rtu.frames + rtu.other_address + serial.errors;
    serial.tx = rtu.frames - rtu.broadcasts;  // a broadcast gets no answer
    serial.idleMs = comm::idle_ms(modbus_rtu.last_rx_ms() != 0, modbus_rtu.last_rx_ms(), now);
    serial.state = comm::message_state(acm.configured(), serial.idleMs);
    table.links.push_back(serial);
    mqtt::collect_links(table, now);
    for (rn::InterfaceId i = 0; i < Stack::max_interfaces; ++i) {
        wc::Link l = link(wc::Protocol::Bacnet, i, bacnet_ip.activity()[i]);
        l.state = comm::message_state(up(i), l.idleMs);
        table.links.push_back(l);
    }
    tcp(wc::Protocol::Https, server);
}

PoolUse packet_pool_use() noexcept {
    return {.capacity = static_cast<std::uint32_t>(Pool::capacity()),
            .available = static_cast<std::uint32_t>(packet_pool.available()),
            .min_available = static_cast<std::uint32_t>(packet_pool.min_available())};
}

std::uint64_t unix_ms() noexcept { return sntp.unix_ms(kernel.now()); }

PhyDiagnostics phy_diagnostics() noexcept {
    // LAN8742A registers (datasheet section 4.2; ST's lan8742.h)
    constexpr unsigned bsr = 0x01, mcsr = 0x11, tcsr = 0x19, secr = 0x1A, scsir = 0x1B, clr = 0x1C, physcsr = 0x1F;
    constexpr std::uint16_t tcsr_tdr_enable = 0x8000;
    PhyDiagnostics d;
    d.bsr = ethernet.phy_read(bsr);
    d.physcsr = ethernet.phy_read(physcsr);
    d.mcsr = ethernet.phy_read(mcsr);
    d.secr = ethernet.phy_read(secr);  // clears on read: errors since the last call
    d.scsir = ethernet.phy_read(scsir);
    d.read_ok = d.bsr != 0xFFFF;       // no PHY answers: the bus floats high
    if (!d.read_ok) {
        return d;
    }
    d.clr = ethernet.phy_read(clr);  // the cable length class: valid with a link only
    if (!tdr_allowed(ethernet.phy_read(bsr))) {  // the second read: the link now (BSR latches low)
        return d;                                // the test would drop the running link (phy_tdr.hpp)
    }
    ethernet.phy_write(tcsr, tcsr_tdr_enable);
    const std::uint32_t start = board::CycleCounter::now();
    while (board::CycleCounter::now() - start < board::sysclk_hz / 500) {  // 2 ms for the reflection measurement
    }
    d.tcsr = ethernet.phy_read(tcsr);
    d.tdr_available = true;
    return d;
}

}  // namespace fcu::net

extern "C" void ETH_IRQHandler() noexcept {
    if (fcu::net::ethernet.irq()) {
        kernel.notify_from_isr(fcu::net::net_tcb, fcu::net::slot_wake, 1, rtos::NotifyAction::SetBits);
    }
}

extern "C" void RTOS_BOARD_USB_IRQ_HANDLER() noexcept {
    fcu::net::usb_fs.on_irq();
    kernel.notify_from_isr(fcu::net::net_tcb, fcu::net::slot_wake, 1, rtos::NotifyAction::SetBits);
}
