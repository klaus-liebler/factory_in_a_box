// The CANopen slave (FDCAN1, every revision): its own thread drives rtos::canopen::Slave over the CAN
// driver - NMT, heartbeat producer and consumer, SDO server, PDOs, SYNC and EMCY over the register
// map's object dictionary (generated register_map_canopen.hpp: the same objects as EtherCAT's CoE,
// docs/canopen-konzept.md). Node 20h, 500 kbit/s; MatPerfekt's CANopen app is the test master.
//
// The thread polls the RX FIFO every millisecond (16 frames deep: at 500 kbit/s at most about 8 frames
// arrive in a millisecond) and the slave's transmit queue; once a second the counters and the bus state
// go into the register region "CAN-Bus".
#pragma once

#include <cstdint>

#include "rtos/canopen/slave.hpp"

namespace fcu::canopen {

/// Starts the CAN thread (after io::setup: FDCAN1 is initialized).
void start() noexcept;

/// The last snapshot (taken once a second by the CAN thread).
struct Status {
    bool running = false;  ///< FDCAN1 initialized, the thread runs
    rtos::canopen::NmtState state = rtos::canopen::NmtState::initializing;
    std::uint8_t node_id = 0, error_register = 0;
    std::uint32_t rx = 0, tx = 0, tx_dropped = 0, rx_overflows = 0, bus_offs = 0;
    std::uint32_t last_rx_ms = 0;  ///< kernel time of the last frame on the bus (valid if rx != 0)
    bool bus_off = false;
    rtos::canopen::Counters counters{};
    std::uint32_t taken_ms = 0;
};
[[nodiscard]] Status status() noexcept;

}  // namespace fcu::canopen
