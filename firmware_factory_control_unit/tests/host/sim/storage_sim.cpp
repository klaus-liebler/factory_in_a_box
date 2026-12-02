// Simulated file volume (see storage_sim.hpp).
#include "storage_sim.hpp"

#include "storage.hpp"

namespace fcu::storage {
namespace {

using rtos::fs::Error;

RamCard card;
Volume the_volume{card};
std::uint32_t mounts = 0;

}  // namespace

rtos::fs::DateTime Clock::now() noexcept { return {.year = 2026, .month = 12, .day = 2, .hour = 12}; }

Volume* volume() noexcept {
    if (the_volume.mounted()) {
        return &the_volume;
    }
    if (!card.present || !the_volume.mount()) {
        return nullptr;
    }
    ++mounts;
    return &the_volume;
}

std::uint32_t generation() noexcept { return mounts; }

void failed(const char*, Error e) noexcept {
    if (e == Error::NoMedia || e == Error::Io || e == Error::Corrupt || e == Error::NotMounted) {
        (void)the_volume.unmount();
    }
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

namespace sim {

void insert_blank_card(std::uint64_t blocks) noexcept {
    (void)the_volume.unmount();
    card.data.assign(blocks * rtos::storage::sd_block_size, std::byte{0});
    card.present = true;
    (void)the_volume.format({.label = "SIMCARD"});
}

void remove_card() noexcept {
    card.present = false;
    (void)the_volume.unmount();  // fails to write back: the card is gone
}

void reinsert_card() noexcept { card.present = true; }

bool write_file(const char* path, std::span<const std::uint8_t> content) noexcept {
    Volume* v = volume();
    const auto p = rtos::fs::Path::parse(path);
    if (v == nullptr || !p) {
        return false;
    }
    auto f = v->open(*p, rtos::fs::replace);
    return f && f->write(content) && f->close();
}

}  // namespace sim
}  // namespace fcu::storage