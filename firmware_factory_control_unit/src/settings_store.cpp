// Settings in the flash (see settings_store.hpp).
#include "settings_store.hpp"

namespace fcu::settings {
namespace {

Flash flash;
Store nvs{flash};

}  // namespace

Store& store() noexcept { return nvs; }

void mount() noexcept {
    flash_lock.take();
    nvs.mount();
    flash_lock.give();
}

}  // namespace fcu::settings
