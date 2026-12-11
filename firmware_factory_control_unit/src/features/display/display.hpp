// The operating display of FCU revision 3: an ST7789 TFT (240 x 240, colour) on the UEXT jack J15 and
// one button (GPIO 2, J31), with the one-button UI of rto5s (rtos/ui): dashboard pages and a menu.
//
//   Dashboard  Network (addresses, mDNS name), Supply (INA226), Inputs (light barriers, pressure),
//              System (firmware, uptime, CPU load, memory, chip temperature) - one tile per page
//   Button     short press: next page, in the menu the next line or value; long press (400 ms): menu,
//              in the menu open / edit / take. The menu leaves by "Back" or after 60 s without a press.
//
// Its own thread ("ui", the lowest priority but the log's), started at boot before the supply is up:
// the panel runs on 3V3. It reads the register bank only, it never drives the process.
// Only revisions with hw::has_display build this module (their hal.cmake lists display.cpp).
#pragma once

namespace fcu::display {

/// Creates the display thread (main(), before the kernel starts).
void start() noexcept;

}  // namespace fcu::display
