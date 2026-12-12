// The CANopen slave (see canopen.hpp).
#include "canopen.hpp"

#include <optional>
#include <string_view>

#include "canopen_config.hpp"
#include "comm.hpp"
#include "device_ids.hh"
#include "gitconstants.hh"
#include "hardware.hpp"
#include "rtos/time.hpp"
#include "system.hpp"
#include "task_monitor.hpp"

namespace fcu::canopen {
namespace {

namespace co = rtos::canopen;
namespace rm = register_map;
namespace chip = board::chip;

/// The dictionary (canopen_config.hpp); reads and writes go through the register bank like Modbus and
/// EtherCAT (the PLC's write filter and the write hook apply).
constexpr std::uint32_t serial = DEVICE_CHIP_UID_W0 ^ DEVICE_CHIP_UID_W1 ^ DEVICE_CHIP_UID_W2;
constexpr std::string_view software_version = git::VERSION;
using Od = Dictionary<board::revision, serial, &software_version>;
Slave slave{Od::objects, ::registers, slave_config, rmc::pdos};

// ---- frames ----------------------------------------------------------------------------------------------
std::uint32_t rx_count = 0, tx_count = 0, rx_overflows = 0, bus_offs = 0, last_rx_ms = 0;
std::optional<chip::CanFrame> pending;  ///< taken from the slave, the TX FIFO was full

void receive(std::uint32_t now) noexcept {
    chip::CanFrame f;
    while (hw::Can::receive(f)) {
        ++rx_count;
        last_rx_ms = now;
        if (f.extended || f.id > 0x7FF) continue;  // CANopen: 11-bit identifiers only
        const co::Event e = slave.receive({.id = static_cast<std::uint16_t>(f.id), .length = f.length, .data = f.data}, now);
        switch (e) {
            case co::Event::state_changed:
                RTOS_LOG_INFO("canopen: NMT %s", slave.state() == co::NmtState::operational ? "OPERATIONAL"
                                                 : slave.state() == co::NmtState::stopped   ? "STOPPED"
                                                                                            : "PRE-OPERATIONAL");
                break;
            case co::Event::reset_node: RTOS_LOG_INFO("canopen: NMT reset node"); break;
            case co::Event::reset_communication: RTOS_LOG_INFO("canopen: NMT reset communication"); break;
            case co::Event::store_parameters: RTOS_LOG_INFO("canopen: 1010h save - kept until power-off"); break;
            case co::Event::restore_defaults: RTOS_LOG_INFO("canopen: 1011h load - the defaults after the next reset"); break;
            case co::Event::none: break;
        }
    }
    if (hw::Can::rx_overflowed()) ++rx_overflows;
}

void transmit() noexcept {
    for (;;) {
        if (!pending) {
            co::Frame f;
            if (!slave.pop(f)) return;
            pending = chip::CanFrame{.id = f.id, .extended = false, .length = f.length, .data = f.data};
        }
        if (!hw::Can::send(*pending)) return;  // the TX FIFO is full: again in a millisecond
        ++tx_count;
        pending.reset();
    }
}

// ---- status ------------------------------------------------------------------------------------------
Status snapshot{};
bool logged_bus_off = false;

void take_status(std::uint32_t now) noexcept {
    const chip::CanStatus s = hw::Can::status();
    rm::set_can_tx_count(registers, tx_count);
    rm::set_can_rx_count(registers, rx_count);
    rm::set_can_error_count(registers, std::uint32_t{s.tx_errors} + s.rx_errors);
    rm::set_can_last_error(registers, s.last_error);
    rm::set_can_bus_state(registers, s.bus_off ? 2 : (s.error_passive ? 1 : 0));
    if (s.bus_off) {
        if (!logged_bus_off) RTOS_LOG_WARN("canopen: bus-off (TEC %u) - recovering", s.tx_errors);
        hw::Can::recover();  // back after 128 x 11 recessive bits
    }
    bus_offs += s.bus_off && !logged_bus_off;
    logged_bus_off = s.bus_off;
    Status st{.running = true,
              .state = slave.state(),
              .node_id = slave.node_id(),
              .error_register = slave.error_register(),
              .rx = rx_count,
              .tx = tx_count,
              .tx_dropped = slave.counters().tx_overflows,
              .rx_overflows = rx_overflows,
              .bus_offs = bus_offs,
              .last_rx_ms = last_rx_ms,
              .bus_off = s.bus_off,
              .counters = slave.counters(),
              .taken_ms = now};
    [[maybe_unused]] const Kernel::Lock lock;
    snapshot = st;
}

// ---- the thread ------------------------------------------------------------------------------------------
Kernel::Thread can_tcb;
// deepest path: can_main -> Slave::receive (SDO block transfer, RPDO write) -> the register bank's
// write hook (WS2812 pixel) -> log -> vsnprintf about 1 KB
alignas(8) std::array<std::byte, 3 * 1024> can_stack;

void can_main(void*) {
    std::uint32_t now = kernel.now();
    slave.set_trace(comm::trace_sink<WsProtocol::comm::Protocol::CanOpen, WsProtocol::comm::Transport::Can>);
    slave.boot(now);
    RTOS_LOG_INFO("canopen: node 0x%02x, %lu kbit/s, %u RPDOs and %u TPDOs, heartbeat %u ms", slave.node_id(),
                  static_cast<unsigned long>(rmc::bitrate / 1000), static_cast<unsigned>(slave.rpdo_count()),
                  static_cast<unsigned>(slave.tpdo_count()), slave.heartbeat_ms());
    rtos::Tick next_status = now;
    for (;;) {
        now = kernel.now();
        receive(now);
        slave.tick(now);
        transmit();
        if (rtos::reached(now, next_status)) {
            next_status = now + 1000;
            take_status(now);
        }
        kernel.sleep(1);
    }
}

}  // namespace

void start() noexcept {
    if (!hw::Can::init()) {
        RTOS_LOG_WARN("canopen: FDCAN1 init failed - no CANopen");
        return;
    }
    task_monitor::spawn(can_tcb, {.name = "can", .entry = &can_main, .stack = can_stack, .priority = canopen_priority});
}

Status status() noexcept {
    [[maybe_unused]] const Kernel::Lock lock;
    return snapshot;
}

}  // namespace fcu::canopen
