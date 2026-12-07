// Block detection into the registers (see block_detection.hpp).
#include "block_detection/block_detection.hpp"

#include "block_detection/model.hpp"
#include "system.hpp"

namespace fcu::block_detection {
namespace {

namespace rm = register_map;

Result result;
RandomClock clock;

}  // namespace

void setup() noexcept {
    board::Rng::init();  // the network starts it too; enabling it twice does no harm
    rm::set_block_source(registers, static_cast<std::uint16_t>(Source::Random));
    RTOS_LOG_INFO("block detection: no AI camera yet, a random slot every %u s",
                  static_cast<unsigned>(random_period_ms / 1000));
}

void cycle(std::uint32_t now) noexcept {
    if (clock.due(now) && result.take(random_slot(board::Rng::next()))) {
        rm::set_block_slot(registers, result.slot);
        rm::set_block_count(registers, result.count);
    }
}

}  // namespace fcu::block_detection
