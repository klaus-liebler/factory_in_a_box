// Simulated file volume for the host tests: implements src/storage.hpp (fcu::storage) on a RAM card
// (sim/storage_device.hpp) instead of src/storage.cpp + SDMMC. The test controls the card through
// fcu::storage::sim.
//
// Differences to src/storage.cpp: no "at most every 5 s" retry throttling (volume() tries at every
// call), time stamps from a fixed clock.
#pragma once

#include <cstdint>
#include <span>

namespace fcu::storage::sim {

/// A new, empty, FAT-formatted card is inserted (the previous one is gone).
void insert_blank_card(std::uint64_t blocks = 16384) noexcept;

/// The card is pulled out: volume() fails, a mounted volume is unmounted (like after a failure).
void remove_card() noexcept;

/// The same card again (keeps its contents).
void reinsert_card() noexcept;

/// Writes `content` to `path` on the card (mounting it if necessary) -- e.g. a file in an old format.
[[nodiscard]] bool write_file(const char* path, std::span<const std::uint8_t> content) noexcept;

}  // namespace fcu::storage::sim