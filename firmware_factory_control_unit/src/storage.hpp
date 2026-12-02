// The file volume of the RoArm missions (/MISSIONS) and the PLC project sources (/PLC): FAT12/16/32
// with long names (rtos::fs::Fat), on the SD card (revisions 1-3, J3: a PC reads and writes it; not
// exFAT) or, on the NUCLEO-H563ZI test rig, in the internal flash. The block device is the HAL's
// (storage_device.hpp: storage::Device, storage::medium).
//
//   if (auto* v = storage::volume()) {
//       if (auto f = v->open("/PLC/x.json", rtos::fs::OpenMode::read)) { ... }
//       else storage::failed("plc project", f.error());
//   }
//
// volume() mounts at the first use and, after a failure, again at a later one (an SD card at most
// every 5 s: a card inserted later is found). Time stamps are UTC from SNTP (1980-01-01 before the
// first answer). Owned by the I/O thread: the volume has no locks.
#pragma once

#include <cstdint>

#include "rtos/fs/fat.hpp"
#include "storage_device.hpp"

namespace fcu::storage {

/// UTC from SNTP for the time stamps; FAT's epoch (1980-01-01) while there is none.
struct Clock {
    static rtos::fs::DateTime now() noexcept;
};

/// 4 sectors of cache (directory, FAT, a partial file sector); the PLC project upload keeps one file
/// open, a read of another and a mission make three.
using Volume = rtos::fs::Fat<Device, rtos::fs::FatConfig{.cache_sectors = 4, .max_open_files = 3}, Clock>;

/// The mounted volume, mounted now if necessary; nullptr: none usable (logged).
[[nodiscard]] Volume* volume() noexcept;

/// Counts the mounts: a user that prepares something per volume (its directories) compares it.
[[nodiscard]] std::uint32_t generation() noexcept;

/// An operation of `who` failed with `e`: errors of the medium (gone, I/O, a damaged file system)
/// unmount it - the next volume() mounts again; the others (not found, exists, ...) leave it.
void failed(const char* who, rtos::fs::Error e) noexcept;

/// Creates the directory `path` unless it exists.
[[nodiscard]] rtos::fs::Result<> ensure_directory(Volume& v, const rtos::fs::Path& path) noexcept;

}  // namespace fcu::storage
