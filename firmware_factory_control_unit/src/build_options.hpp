#pragma once
// Build options of the firmware, set by CMake (CMakeLists.txt) as compile definitions.

#ifndef FCU_DEVICE_SIMULATORS
#define FCU_DEVICE_SIMULATORS 1
#endif

namespace fcu::build {

/// The simulated devices FU-20 (src/features/fu20), WT-40 (weighing) and IO-Link sensor (iolink_sensor).
/// Off (CMake -DFCU_DEVICE_SIMULATORS=OFF, the small "640K" image): their sources are not built and the
/// I/O cycle skips them; their register blocks stay in the register map, unused.
inline constexpr bool device_simulators = FCU_DEVICE_SIMULATORS != 0;

}  // namespace fcu::build
