// Settings in the flash (rtos::storage::Nvs): one store for every module that keeps settings -
// the MQTT connection ("mqtt.settings", mqtt.cpp), the FU-20s' parameters ("vfd_conveyor.params" and "vfd_compressor.params",
// features/fu20/fu20.cpp), the IO-Link sensor's ("iolsens.params", features/iolink_sensor/iolink_sensor.cpp) and the steppers'
// ("stepper1.config", "stepper2.config", features/steppers/axis_config.hpp). Two sectors right below the web accounts (auth.cpp), which have two
// below the PLC's slots; FLASH_DATA_START in CMakeLists.txt keeps the image out of all of them.
//
// Threads: an Nvs serves one user at a time, the store several threads (the network thread and the
// I/O thread read, the log thread writes). Every access takes flash_lock, which the flash's other
// writers (PLC slots, web accounts) take too. Writing may erase a sector (STM32H7: up to seconds):
// set() and erase() only from the log thread - a module stages its value and the log thread stores it
// (store_pending_changes() of mqtt.cpp, fu20.cpp, iolink_sensor.cpp and steppers.cpp, called from log_main in main.cpp).
#pragma once

#include <cstdint>

#include "board/chip.hpp"
#include "board/fcu.hpp"
#include "mcu.h"  // the revision's MCU: its flash_program.hpp
#include "rtos/storage/nvs.hpp"
#include "system.hpp"

namespace fcu::settings {

inline constexpr std::uintptr_t base = 0x081C'0000 - 4 * board::chip::flash::sector_bytes;
using Flash = board::chip::flash::Region<base, 2 * board::chip::flash::sector_bytes, board::sysclk_hz>;
using Store = rtos::storage::Nvs<Flash>;

/// The store itself; use get()/set(), which take flash_lock.
Store& store() noexcept;

/// Once at boot, before a module reads its settings (I/O thread, io_main).
void mount() noexcept;

/// The stored value of `key`, its default if none (or one of another type or size) is stored.
template <rtos::storage::NvsValue T>
[[nodiscard]] T get(const rtos::storage::NvsKey<T>& key) noexcept {
    flash_lock.take();
    const T value = store().get(key);
    flash_lock.give();
    return value;
}

/// Log thread only: may block while the flash erases. False: not stored (the store is full).
template <rtos::storage::NvsValue T>
[[nodiscard]] bool set(const rtos::storage::NvsKey<T>& key, const T& value) noexcept {
    flash_lock.take();
    const bool ok = store().set(key, value) == rtos::storage::NvsStatus::Ok;
    flash_lock.give();
    return ok;
}

/// Log thread only: removes `key` (get() gives its default again). False: the flash refused.
template <rtos::storage::NvsValue T>
[[nodiscard]] bool erase(const rtos::storage::NvsKey<T>& key) noexcept {
    flash_lock.take();
    const bool ok = store().erase(key) == rtos::storage::NvsStatus::Ok;
    flash_lock.give();
    return ok;
}

}  // namespace fcu::settings
