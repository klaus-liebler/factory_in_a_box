// Start-up of the FCU: identity, reset cause, banner, and the supply gate.
//
// The power consumers (Ethernet PHY, steppers, servos, valves) start only when the supply
// carries at least 18 V. If it does not, the board asks a USB-C supply for 20 V and waits - the
// former App::WaitForSupplyVoltage(). The revision's USB-PD (power_delivery.hpp): revision 1 a
// sink on the MCU's UCPD1; revisions 2/3 a CH224K/CH224Q that negotiates 20 V by itself - the
// firmware only waits for the voltage.
#pragma once

#include <cstdint>
#include <optional>

namespace fcu::boot {

/// Values of the system page's reset cause (the former App::ResetCauseCode()).
enum class ResetCause : std::uint8_t {
    Unknown = 0,
    IndependentWatchdog = 1,
    WindowWatchdog = 2,
    Software = 3,
    LowPower = 4,
    BrownOut = 5,
    PinOrPowerOn = 6,
};

/// Reads and clears the reset flags (once, first thing).
void read_reset_cause() noexcept;
[[nodiscard]] ResetCause reset_cause() noexcept;

/// The firmware embeds the identity of one board (the builder's device_ids.hh): false if this
/// chip is another one.
[[nodiscard]] bool identity_matches() noexcept;

/// Boot banner and the identity registers (chip ID, version).
void announce() noexcept;

/// Blocks until the supply is up (see above). False if the supply monitor does not answer.
bool wait_for_supply() noexcept;

/// USB-PD state for the registers and the log (I/O thread). With a CH224: derived from the
/// INA226 bus voltage (status 0 from 18 V, else 2; current unknown: 0). `bus_mv`: the caller's
/// latest INA226 measurement, nothing without one.
void update_pd_registers(std::optional<std::int32_t> bus_mv) noexcept;
/// The PD controller and the PD registers (every 500 ms), from the I/O cycle.
void poll_pd_events(std::optional<std::int32_t> bus_mv) noexcept;

}  // namespace fcu::boot
