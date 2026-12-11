// System-wide objects of the FCU firmware: kernel, register bank, log journal.
//
// Threads (0 = most urgent):
//   net   8   network thread: IP stack, HTTPS/WebSocket, Modbus TCP/RTU, OPC UA, USB, mDNS,
//             DHCP, SNTP (rtos::net::NetRuntime)
//   ecat  9   EtherCAT slave (ethercat.hpp): woken by the ESC's IRQ or polling every 2 ms
//   io   10   boot sequence (supply voltage, USB-PD, power consumers), then the I/O cycle
//             every 50 ms: sensors, actuators, steppers, RoArm, heartbeat
//   plc  11   the IEC 61131-3 program (plc.hpp): one cycle after each I/O cycle
//   ui   13   the operating display and its button (revision 3: features/display), reads registers only
//   log  14   console: writes the log journal to USART3; writes changed web accounts to the flash
//             (auth.hpp: a flash erase may block, the network thread must not)
//
// The chip comes from the board package (board/chip.hpp): STM32H563 (Cortex-M33) on revisions
// 1/2, STM32H743 (Cortex-M7) on revision 3.
#pragma once

#include <cstddef>
#include <cstdint>

#include "board/chip.hpp"
#include "register_map.hpp"
#include "rtos/log/log.hpp"
#include "rtos/modbus/register_bank.hpp"
#include "rtos/rtos.hpp"
#include "rtos/sync/semaphore.hpp"

namespace fcu {

struct KernelConfig : rtos::DefaultConfig {
    static constexpr std::size_t max_threads = 8;  // net, ecat, can, io, plc, log, ui (revision 3) and one spare
    static constexpr std::size_t notify_slots = 2;
};

using Port = board::Port;
using Kernel = rtos::Kernel<Port, KernelConfig>;

/// The Modbus/OPC UA register map (schema/register_map/*.cs, generated register_map.hpp):
/// shared by the network thread (protocols) and the I/O thread (values).
using Registers = rtos::modbus::RegisterBank<register_map::holding_count, register_map::input_count, Kernel::Lock>;

/// A small buffer only: records go to the console and to every browser right away; the
/// browser keeps the history (Terminal page).
using Journal = rtos::log::Journal<48, 120, Kernel::Lock>;

inline constexpr std::uint8_t net_priority = 8;
inline constexpr std::uint8_t ethercat_priority = 9;  ///< below net: the bit-banged SPI must not starve the network
inline constexpr std::uint8_t canopen_priority = 9;  ///< as ethercat: SDO and PDO latency within a millisecond
inline constexpr std::uint8_t io_priority = 10;
inline constexpr std::uint8_t plc_priority = 11;  ///< below io: the I/O cycle never waits for the program
inline constexpr std::uint8_t log_priority = 14;

/// NVIC priorities (0..15). 5 and above are kernel-aware (Kernel::Lock masks them); 0..4 are
/// never masked and must not call the kernel.
inline constexpr std::uint8_t irq_priority_motion = 4; ///< stepper DMA refill (deadline: one step), no kernel calls
inline constexpr std::uint8_t irq_priority_net = 6;    ///< ETH, USB, I2C (wakes the waiting thread)
inline constexpr std::uint8_t irq_priority_pd = 7;     ///< UCPD and its deadline timer (same level)

/// Sets the NVIC priority of `irq` and enables it.
inline void enable_irq(unsigned irq, std::uint8_t priority) noexcept {
    board::nvic::ipr(irq) = static_cast<std::uint8_t>(priority << (8 - board::irq_priority_bits));
    board::nvic::enable(irq);
}

}  // namespace fcu

extern fcu::Kernel kernel;
extern fcu::Registers registers;
extern fcu::Journal journal;
/// The flash interface (erase, program) has one user at a time: the PLC's program slots (PLC thread)
/// and the web accounts and MQTT settings (log thread) take this before they write.
extern rtos::Semaphore<fcu::Kernel> flash_lock;
