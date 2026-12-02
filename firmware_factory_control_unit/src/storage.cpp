// The file volume (see storage.hpp).
#include "storage.hpp"

#include "network.hpp"
#include "rtos/log/log.hpp"
#include "system.hpp"

namespace fcu::storage {
namespace {

using rtos::fs::Error;

Medium the_medium;
FCU_STORAGE_PLACEMENT Volume the_volume{the_medium.device()};
bool attempted = false;
bool given_up = false;  ///< a fixed medium that cannot be formatted: it does not get better by itself
rtos::Tick last_attempt = 0;
std::uint32_t mounts = 0;
constexpr rtos::Tick retry_ms = 5'000;  ///< a missing card is looked for again at most this often

[[nodiscard]] constexpr bool medium_error(Error e) noexcept {
    return e == Error::NoMedia || e == Error::Io || e == Error::Corrupt || e == Error::NotMounted;
}

[[nodiscard]] constexpr unsigned fat_bits(rtos::fs::fat::FatType t) noexcept {
    return t == rtos::fs::fat::FatType::Fat12 ? 12 : t == rtos::fs::fat::FatType::Fat16 ? 16 : 32;
}

}  // namespace

rtos::fs::DateTime Clock::now() noexcept {
    const std::uint64_t ms = net::unix_ms();
    return ms == 0 ? rtos::fs::DateTime{} : rtos::fs::from_unix_seconds(ms / 1000);
}

Volume* volume() noexcept {
    if (the_volume.mounted()) {
        return &the_volume;
    }
    const rtos::Tick now = kernel.now();
    if (given_up || (attempted && now - last_attempt < retry_ms)) {
        return nullptr;
    }
    attempted = true;
    last_attempt = now;
    if (!the_medium.start()) {
        return nullptr;
    }
    auto r = the_volume.mount();
    if (!r && r.error() == Error::Corrupt && !removable) {
        RTOS_LOG_INFO("storage: no file system in the %s yet - formatting", medium);
        r = the_volume.format();
        if (r) {
            r = the_volume.mount();
        }
    }
    if (!r) {
        if (removable) {
            RTOS_LOG_ERROR("storage: no usable FAT file system on the %s (%s; exFAT cards need FAT32)", medium,
                           rtos::fs::describe(r.error()).data());
        } else {
            RTOS_LOG_ERROR("storage: the %s does not mount (%s)", medium, rtos::fs::describe(r.error()).data());
            given_up = true;
        }
        return nullptr;
    }
    ++mounts;
    const auto space = the_volume.space();
    RTOS_LOG_INFO("storage: %s mounted, FAT%u, %lu of %lu KB free", medium, fat_bits(the_volume.type()),
                  static_cast<unsigned long>(space ? space->free / 1024 : 0),
                  static_cast<unsigned long>(space ? space->capacity / 1024 : 0));
    return &the_volume;
}

std::uint32_t generation() noexcept { return mounts; }

void failed(const char* who, Error e) noexcept {
    if (!medium_error(e) || !the_volume.mounted()) {
        return;
    }
    RTOS_LOG_WARN("%s: %s error (%s), mounting again", who, medium, rtos::fs::describe(e).data());
    (void)the_volume.unmount();
}

rtos::fs::Result<> ensure_directory(Volume& v, const rtos::fs::Path& path) noexcept {
    if (auto r = v.create_directory(path); r || r.error() != Error::Exists) {
        return r;
    }
    const auto st = v.status(path);
    if (!st) {
        return rtos::fs::fail(st.error());
    }
    return st->directory ? rtos::fs::Result<>{} : rtos::fs::fail(Error::NotADirectory);
}

}  // namespace fcu::storage
