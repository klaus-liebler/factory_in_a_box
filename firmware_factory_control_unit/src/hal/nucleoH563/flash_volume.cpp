// The NUCLEO-H563ZI has no SD slot: the "SD card" (sd_card.hpp, for the PLC project and the RoArm
// missions) is a FAT volume in the internal flash instead, replacing src/sd_card.cpp (hal.cmake).
//
//   0x08100000 .. 0x0817FFFF   this volume: 512 KB (64 sectors of 8 KB, bank 2), FAT12, 1 KB clusters
//   0x08180000 .. 0x081BBFFF   unused
//   0x081BC000 .. 0x081BFFFF   the web accounts (auth.cpp)
//   0x081C0000 .. 0x081FFFFF   the PLC's program slots (plc.cpp)
//
// The image ends below 0x08100000 (FCU_FLASH_DATA_START in hal.cmake), so the code runs from bank 1
// while this volume's bank is erased or programmed. Erased flash holds no file system: the first mount
// formats it. rtos::storage::FlashDisk caches one 8 KB sector and erases only where it must (a power
// loss during a sector's rewrite loses that sector - fine for a test rig). Flash writes take flash_lock
// like the PLC slots and the web accounts (system.hpp).
#include "board/fcu.hpp"
#include "mcu.h"  // flash_program.hpp
#include "rtos/log/log.hpp"
#include "rtos/storage/filex_media.hpp"
#include "rtos/storage/flash_disk.hpp"
#include "sd_card.hpp"
#include "system.hpp"

namespace fcu::sd {
namespace {

namespace flash = board::chip::flash;

constexpr std::uintptr_t volume_base = 0x0810'0000;
constexpr std::size_t volume_bytes = 512 * 1024;
using Region = flash::Region<volume_base, volume_bytes, board::sysclk_hz>;
static_assert(volume_base + volume_bytes <= 0x081B'C000, "below the web accounts (auth.cpp) and the PLC slots");

/// The region, with flash_lock around every erase and program (FlashMemory).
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

using Disk = rtos::storage::FlashDisk<LockedRegion>;
LockedRegion region;
Disk disk{region};
rtos::storage::FileXMedia<Disk> volume{disk};
bool mounted = false;
bool failed = false;  ///< reported once; the flash does not come back by itself
std::uint32_t mounts = 0;

}  // namespace

bool mount() noexcept {
    if (mounted) {
        return true;
    }
    if (failed) {
        return false;
    }
    if (volume.open("flash") != FX_SUCCESS) {
        RTOS_LOG_INFO("sd: no file system in the flash volume yet - formatting (512 KB, FAT12)");
        if (const UINT s = volume.format_fat("FLASH", 2); s != FX_SUCCESS) {
            RTOS_LOG_ERROR("sd: formatting the flash volume failed (0x%02X)", s);
            failed = true;
            return false;
        }
        if (const UINT s = volume.open("flash"); s != FX_SUCCESS || volume.flush() != FX_SUCCESS) {
            RTOS_LOG_ERROR("sd: the formatted flash volume does not open (0x%02X)", s);
            failed = true;
            return false;
        }
    }
    mounted = true;
    ++mounts;
    RTOS_LOG_INFO("sd: flash volume mounted (NUCLEO-H563ZI, no SD slot), %lu KB", static_cast<unsigned long>(volume_bytes / 1024));
    return true;
}

FX_MEDIA* media() noexcept { return volume.media(); }

std::uint32_t generation() noexcept { return mounts; }

std::uint32_t megabytes() noexcept { return 0; }  // 512 KB: less than one

bool flush() noexcept { return volume.flush() == FX_SUCCESS; }

void lost(const char* who) noexcept {
    if (mounted) {
        RTOS_LOG_WARN("%s: flash volume error, mounting again", who);
        (void)volume.close();
        mounted = false;
    }
}

bool ensure_directory(const char* path) noexcept {
    const UINT s = fx_directory_create(media(), fx(path));
    return s == FX_SUCCESS || s == FX_ALREADY_CREATED;
}

}  // namespace fcu::sd
