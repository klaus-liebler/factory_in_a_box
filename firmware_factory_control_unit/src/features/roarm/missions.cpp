// RoArm mission store (see missions.hpp).
#include "roarm/missions.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "rtos/log/log.hpp"
#include "storage.hpp"
#include "ws_protocol.hh"

namespace fcu::roarm::missions {
namespace {

using rtos::fs::Error;
using rtos::fs::OpenMode;
using rtos::fs::Path;

constexpr Path directory = "/MISSIONS";
std::uint32_t prepared = 0;  ///< the volume (storage::generation()) the directory was created on

// encoded mission (save, and the whole file while listing -- both only run from the roarm request
// handlers, never concurrently)
std::array<std::uint8_t, max_mission_bytes> scratch;

/// "/MISSIONS/<index>.<extension>"
Path path_of(std::uint16_t index, const char* extension = "msn") noexcept {
    std::array<char, 16> f{};
    std::snprintf(f.data(), f.size(), "%u.%s", static_cast<unsigned>(index), extension);
    return *directory.join(f.data());  // digits and a known extension: always valid
}

/// "<n>.msn" (any case: older devices wrote 8.3 names upper case) -> n.
bool parse_index(std::string_view name, unsigned& index) noexcept {
    index = 0;
    std::size_t i = 0;
    for (; i < name.size() && name[i] >= '0' && name[i] <= '9'; ++i) {
        index = index * 10 + static_cast<unsigned>(name[i] - '0');
        if (index > 0xFFFF) {
            return false;
        }
    }
    const auto lower = [](char c) { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; };
    return i != 0 && name.size() == i + 4 && name[i] == '.' && lower(name[i + 1]) == 'm' && lower(name[i + 2]) == 's' &&
           lower(name[i + 3]) == 'n';
}

/// Replaces "<index>.msn" by `data`: written as "<index>.tmp" first, renamed over it once complete and
/// synced, so a power loss leaves the old mission or the new one.
rtos::fs::Result<> store(storage::Volume& v, std::uint16_t index, std::span<const std::uint8_t> data) noexcept {
    const Path tmp = path_of(index, "tmp");
    {
        auto f = v.open(tmp, rtos::fs::replace);
        if (!f) {
            return rtos::fs::fail(f.error());
        }
        if (auto n = f->write(data); !n) {
            return rtos::fs::fail(n.error());
        }
        if (auto r = f->close(); !r) {
            return r;
        }
    }
    if (auto r = v.rename(tmp, path_of(index)); !r) {
        return r;
    }
    return v.sync();
}

/// The volume mounted (storage::volume()) and, once per volume, the mission directory created.
storage::Volume* ready() noexcept {
    storage::Volume* v = storage::volume();
    if (v == nullptr || prepared == storage::generation()) {
        return v;
    }
    if (auto r = storage::ensure_directory(*v, directory); !r) {
        RTOS_LOG_ERROR("missions: %s not created (%s)", directory.c_str(), rtos::fs::describe(r.error()).data());
        storage::failed("missions", r.error());
        return nullptr;
    }
    prepared = storage::generation();
    RTOS_LOG_INFO("missions: in %s", directory.c_str());
    return v;
}

}  // namespace

bool mount() noexcept { return ready() != nullptr; }

std::size_t list(std::span<MissionSummary> out) noexcept {
    storage::Volume* v = ready();
    if (v == nullptr) {
        return 0;
    }
    // first the indices, then the files' names (out holds the indices meanwhile)
    std::size_t found = 0;
    auto d = v->open_directory(directory);
    if (!d) {
        storage::failed("missions", d.error());
        return 0;
    }
    while (found < out.size()) {
        auto e = d->next();
        if (!e) {
            storage::failed("missions", e.error());
            return 0;
        }
        if (!*e) {
            break;
        }
        unsigned index = 0;
        if (!(*e)->directory && parse_index((*e)->name(), index)) {
            out[found++].index = static_cast<std::uint16_t>(index);
        }
    }
    std::size_t n = 0;
    for (std::size_t i = 0; i < found; ++i) {
        const std::uint16_t index = out[i].index;
        // Whole file, not just its beginning: Decode() checks the byte-length prefix of the steps list
        // against the data actually present, so a truncated read would be rejected.
        const std::size_t got = load(index, scratch);
        WsProtocol::roarm::Mission::Payload p{};
        if (got == 0 || !WsProtocol::roarm::Mission::Decode(scratch.data(), got, p)) {
            continue;
        }
        out[n] = MissionSummary{};
        out[n].index = index;
        std::strncpy(out[n].name.data(), p.name, max_name);
        ++n;
    }
    std::sort(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(n),
              [](const MissionSummary& a, const MissionSummary& b) { return a.index < b.index; });
    return n;
}

std::size_t load(std::uint16_t index, std::span<std::uint8_t> out) noexcept {
    storage::Volume* v = ready();
    if (v == nullptr) {
        return 0;
    }
    auto f = v->open(path_of(index), OpenMode::read);
    if (!f) {
        storage::failed("missions", f.error());  // NotFound: no such mission, the volume is fine
        return 0;
    }
    std::size_t got = 0;
    while (got < out.size()) {
        auto n = f->read(out.subspan(got));
        if (!n) {
            storage::failed("missions", n.error());
            return 0;
        }
        if (*n == 0) {
            break;
        }
        got += *n;
    }
    return got;
}
bool save(std::uint16_t index, std::string_view name, std::span<const std::uint8_t> steps, std::size_t step_count) noexcept {
    storage::Volume* v = ready();
    if (v == nullptr) {
        return false;
    }
    std::array<char, max_name + 1> n{};
    std::memcpy(n.data(), name.data(), std::min(name.size(), max_name));
    WsProtocol::roarm::Mission::Payload p{};
    p.name = n.data();
    p.stepsData = steps.data();
    p.stepsDataSize = steps.size();
    p.stepsCount = step_count;
    if (WsProtocol::roarm::Mission::EncodedSize(p) > scratch.size()) {
        RTOS_LOG_ERROR("missions: mission %u too large", static_cast<unsigned>(index));
        return false;
    }
    const std::size_t size = WsProtocol::roarm::Mission::Encode(p, scratch.data(), scratch.size());
    if (size == 0) {
        return false;
    }
    if (auto r = store(*v, index, {scratch.data(), size}); !r) {
        RTOS_LOG_ERROR("missions: mission %u not stored (%s)", static_cast<unsigned>(index), rtos::fs::describe(r.error()).data());
        storage::failed("missions", r.error());
        return false;
    }
    return true;
}

bool remove(std::uint16_t index) noexcept {
    storage::Volume* v = ready();
    if (v == nullptr) {
        return false;
    }
    if (auto r = v->remove(path_of(index)); !r) {
        storage::failed("missions", r.error());
        return false;
    }
    if (auto r = v->sync(); !r) {
        storage::failed("missions", r.error());
        return false;
    }
    return true;
}
}  // namespace fcu::roarm::missions
