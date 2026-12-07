// Block detection without registers or hardware (host tests): which detections count, and the
// random generator that stands in for the AI camera until it exists.
#pragma once

#include <cstdint>

namespace fcu::block_detection {

/// Where the detections come from (register BlockSource).
enum class Source : std::uint16_t { Camera = 0, Random = 1 };

/// The random generator's period: a new slot every 5 s.
inline constexpr std::uint32_t random_period_ms = 5'000;

/// The result as the registers show it: slot 1..3 (0 = none yet) and the number of detections.
struct Result {
    std::uint16_t slot = 0;
    std::uint16_t count = 0;

    /// A detection: slots 1..3 become the result and count; anything else (0 = no block, a value out
    /// of range) is none. True when taken.
    constexpr bool take(unsigned detected) noexcept {
        if (detected < 1 || detected > 3) {
            return false;
        }
        slot = static_cast<std::uint16_t>(detected);
        ++count;  // wraps at 65535, like every counter in the register map
        return true;
    }
};

/// The random generator's slot for 32 random bits: 1, 2 or 3 (the bias of 2^32 mod 3 is negligible).
[[nodiscard]] constexpr unsigned random_slot(std::uint32_t random) noexcept { return 1 + random % 3; }

/// The random generator's clock: true once per period (first at `now` of the first call).
class RandomClock {
public:
    [[nodiscard]] constexpr bool due(std::uint32_t now) noexcept {
        if (started_ && now - last_ < random_period_ms) {
            return false;
        }
        started_ = true;
        last_ = now;
        return true;
    }

private:
    bool started_ = false;
    std::uint32_t last_ = 0;
};

}  // namespace fcu::block_detection
