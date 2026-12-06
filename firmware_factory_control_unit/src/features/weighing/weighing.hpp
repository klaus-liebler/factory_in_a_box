// The weighing transmitter WT-40 in the FCU (docs/waegetransmitter.md): load cell A (HX711, register
// ScaleAWeight) or a simulated A/D value goes through weighing_transmitter.hpp into the register block
// 400..499, which imitates the Modbus register map of an industrial weighing transmitter. Settings and
// calibration live on the SD card (/WT/WT40.BIN, written by command 99 and after each calibration).
#pragma once

#include <cstdint>

namespace fcu::weighing {

/// Loads the stored settings and calibration (defaults without a card or file) into the registers.
/// I/O thread, after the storage is usable.
void setup() noexcept;
/// One I/O cycle, after the HX711 average went into ScaleAWeight: settings written from outside,
/// the command register, the transmitter, its result registers.
void cycle(std::uint32_t now) noexcept;

}  // namespace fcu::weighing
