// USB-PD of the NUCLEO-H563ZI test rig: none - the host powers its USB-C port (5 V), the board takes
// its supply from the ST-LINK USB. The firmware asks for nothing (boot.cpp: hw::test_rig).
#include "power_delivery.hpp"

namespace fcu::pd {

void request(int) noexcept {}
void poll() noexcept {}
std::optional<Status> status() noexcept { return std::nullopt; }

}  // namespace fcu::pd
