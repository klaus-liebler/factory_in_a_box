// Host test stand-in for the HAL's storage_device.hpp (src/hal/<revision>/): the block device under
// the file volume (storage.hpp) is a simulated SD card in RAM (sim/storage_sim.cpp).
#pragma once

#include <cstdint>
#include <cstring>
#include <span>
#include <vector>

#include "rtos/storage/block_device.hpp"

namespace fcu::storage {

/// A card in the slot: RAM blocks, "present" while inserted.
struct RamCard {
    std::vector<std::byte> data;
    bool present = false;

    rtos::storage::SdStatus read(std::uint64_t block, std::span<std::byte> out) noexcept { return transfer(block, out.size(), out.data(), nullptr); }
    rtos::storage::SdStatus write(std::uint64_t block, std::span<const std::byte> in) noexcept { return transfer(block, in.size(), nullptr, in.data()); }
    [[nodiscard]] std::uint64_t blocks() const noexcept { return data.size() / rtos::storage::sd_block_size; }

private:
    rtos::storage::SdStatus transfer(std::uint64_t block, std::size_t bytes, std::byte* to, const std::byte* from) noexcept {
        if (!present) {
            return rtos::storage::SdStatus::NoCard;
        }
        if (block * rtos::storage::sd_block_size + bytes > data.size()) {
            return rtos::storage::SdStatus::CardError;
        }
        std::byte* at = data.data() + block * rtos::storage::sd_block_size;
        if (to != nullptr) {
            std::memcpy(to, at, bytes);
        } else {
            std::memcpy(at, from, bytes);
        }
        return rtos::storage::SdStatus::Ok;
    }
};
static_assert(rtos::storage::BlockDevice<RamCard>);

using Device = RamCard;
inline constexpr const char* medium = "SD card";
inline constexpr bool removable = true;

}  // namespace fcu::storage