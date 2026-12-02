// The file volume's block device (storage.hpp): the SD card in J3 on SDMMC1 (hw::SdHost, 1-bit bus).
#pragma once

#include "board/fcu.hpp"
#include "hardware.hpp"
#include "rtos/log/log.hpp"
#include "rtos/storage/sd_card.hpp"

/// Where the volume (its sector cache) goes: where SDMMC1's IDMA reaches.
#define FCU_STORAGE_PLACEMENT RTOS_SDMMC_BUFFER

namespace fcu::storage {

using Device = rtos::storage::SdCard<hw::SdHost>;
/// For the log.
inline constexpr const char* medium = "SD card";
/// A removable card: looked for again after a failure, never formatted by the device (a blank or
/// foreign card is the user's to format, on a PC).
inline constexpr bool removable = true;

/// The card and its slot.
class Medium {
public:
    [[nodiscard]] Device& device() noexcept { return card_; }
    /// Before a mount attempt: the card is there and answers (identified anew: it may be another one).
    [[nodiscard]] bool start() noexcept {
        if (!pins_ready_) {
            board::init_sdcard();
            pins_ready_ = true;
        }
        if (const auto s = card_.init(); s != rtos::storage::SdStatus::Ok) {
            RTOS_LOG_WARN("storage: no SD card (%s)", s == rtos::storage::SdStatus::NoCard ? "none inserted" : "does not answer");
            return false;
        }
        return true;
    }

private:
    hw::SdHost host_;
    Device card_{host_};
    bool pins_ready_ = false;
};

}  // namespace fcu::storage