// The file volume's block device (storage.hpp) on the NUCLEO-H563ZI, which has no SD slot: 512 KB of
// the internal flash as 512-byte blocks (rtos::storage::FlashDisk).
//
//   0x08100000 .. 0x0817FFFF   the volume: 64 sectors of 8 KB, bank 2 (FAT12, 1 KB clusters)
//   0x08180000 .. 0x081B7FFF   unused
//   0x081B8000 .. 0x081BBFFF   settings: MQTT, FU-20, IO-Link sensor (src/settings_store.hpp)
//   0x081BC000 .. 0x081BFFFF   the web accounts (auth.cpp)
//   0x081C0000 .. 0x081FFFFF   the PLC's program slots (plc.cpp)
//
// The image ends below 0x08100000 (FCU_FLASH_DATA_START in hal.cmake), so the code runs from bank 1
// while this bank is erased or programmed. FlashDisk caches one 8 KB sector and erases only where it
// must (a power loss during a sector's rewrite loses that sector - fine for a test rig). Flash writes
// take flash_lock like the PLC slots and the web accounts (system.hpp).
#pragma once

#include <cstddef>
#include <cstdint>
#include <span>

#include "board/fcu.hpp"
#include "mcu.h"  // flash_program.hpp
#include "rtos/storage/flash_disk.hpp"
#include "system.hpp"

/// Where the volume goes: anywhere (no DMA; FlashDisk copies).
#define FCU_STORAGE_PLACEMENT [[gnu::aligned(4)]]

namespace fcu::storage {

namespace flash_volume {

inline constexpr std::uintptr_t base = 0x0810'0000;
inline constexpr std::size_t bytes = 512 * 1024;
static_assert(base + bytes <= 0x081B'C000, "below the web accounts (auth.cpp) and the PLC slots");
using Region = board::chip::flash::Region<base, bytes, board::sysclk_hz>;

/// The region, with flash_lock around every erase and program.
struct LockedRegion {
    static constexpr std::uint32_t block_bytes = Region::block_bytes;
    static constexpr std::uint32_t block_count = Region::block_count;
    static constexpr std::uint32_t program_bytes = Region::program_bytes;
    Region region;

    bool read(std::uint32_t block, std::uint32_t offset, std::span<std::byte> out) noexcept {
        return region.read(block, offset, out);
    }
    bool program(std::uint32_t block, std::uint32_t offset, std::span<const std::byte> data) noexcept {
        flash_lock.take();
        const bool ok = region.program(block, offset, data);
        flash_lock.give();
        return ok;
    }
    bool erase(std::uint32_t block) noexcept {
        flash_lock.take();
        const bool ok = region.erase(block);
        flash_lock.give();
        return ok;
    }
};
static_assert(rtos::storage::FlashMemory<LockedRegion>);

}  // namespace flash_volume

using Device = rtos::storage::FlashDisk<flash_volume::LockedRegion>;
/// For the log.
inline constexpr const char* medium = "flash volume";
/// Not removable: a volume without a file system (erased flash) is formatted at the first mount.
inline constexpr bool removable = false;

/// The flash region and its one-sector cache.
class Medium {
public:
    [[nodiscard]] Device& device() noexcept { return disk_; }
    /// Before a mount attempt: nothing to bring up.
    [[nodiscard]] static constexpr bool start() noexcept { return true; }

private:
    flash_volume::LockedRegion region_;
    Device disk_{region_};
};

}  // namespace fcu::storage