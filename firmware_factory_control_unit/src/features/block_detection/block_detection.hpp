// Block detection (register region Blockerkennung, 160..162): the slot 1, 2 or 3 the detected block
// belongs in. An AI camera on I2C will name it (an I2C slave the FCU polls; its interface is still
// open). Until it exists, a random generator writes a new slot every 5 s (model.hpp).
//
// Adding the camera: its driver in hardware.hpp, probed in setup(); when present, cycle() takes
// its reading (Result::take, BlockSource = Camera) instead of the random generator's.
#pragma once

#include <cstdint>

namespace fcu::block_detection {

/// The source of the detections into the registers. I/O thread, after the I2C buses.
void setup() noexcept;
/// One I/O cycle: a new detection into BlockSlot and BlockCount.
void cycle(std::uint32_t now) noexcept;

}  // namespace fcu::block_detection
