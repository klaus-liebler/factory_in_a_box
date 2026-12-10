// Whether a device on a bus (I2C, UART) is addressed: probed once at the start; one that does not
// answer then, or that fails `limit` accesses in a row later, is not addressed again until the next
// start. Plugging in or exchanging a device while the FCU runs is not intended - and a missing device
// would otherwise cost its reply timeout in every I/O cycle (seven RoArm servos: 41 of 50 ms).
#pragma once

#include <cstdint>

namespace fcu {

class DevicePresence {
public:
    static constexpr std::uint8_t default_limit = 3;

    constexpr DevicePresence() noexcept = default;
    constexpr explicit DevicePresence(std::uint8_t limit) noexcept : limit_(limit) {}

    /// The probe at the start.
    constexpr void found(bool answered) noexcept {
        present_ = answered;
        failures_ = 0;
    }
    [[nodiscard]] constexpr bool present() const noexcept { return present_; }

    /// The outcome of one access to a present device. True exactly when this access made it drop
    /// out (the caller logs that once).
    constexpr bool result(bool answered) noexcept {
        if (!present_) {
            return false;
        }
        if (answered) {
            failures_ = 0;
            return false;
        }
        if (++failures_ < limit_) {
            return false;
        }
        present_ = false;
        return true;
    }

private:
    bool present_ = false;
    std::uint8_t failures_ = 0;
    std::uint8_t limit_ = default_limit;
};

}  // namespace fcu
