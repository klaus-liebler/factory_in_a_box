// The PLC project sources on the SD card (see plc_project_store.hpp).
#include "plc_project_store.hpp"

#include <cstdio>
#include <cstring>

#include "rtos/log/log.hpp"
#include "storage.hpp"

namespace fcu::plc::project {
namespace {

using rtos::fs::Error;
using rtos::fs::OpenMode;
using rtos::fs::Path;

constexpr Path plc_directory = "/PLC";
constexpr Path list_directory = "/PLC/PROJECTS";
constexpr std::string_view extension = ".fcuplc.json";

/// The file of project `name` ("": the program's source) with `ext` (".fcuplc.json" or ".tmp");
/// `name` passed name_problem(): always a valid path.
Path path_of(const char* name, std::string_view ext) noexcept {
    std::array<char, max_name + 16> file{};
    std::snprintf(file.data(), file.size(), "%s%.*s", name[0] == '\0' ? "project" : name, static_cast<int>(ext.size()), ext.data());
    return *(name[0] == '\0' ? plc_directory : list_directory).join(file.data());
}

std::uint32_t prepared = 0;  ///< the volume (storage::generation()) the directories were created on
storage::Volume::File tmp;   ///< open while a put is under way
std::array<char, max_name + 1> writing_name{};  ///< the project being written
std::uint32_t written = 0;   ///< bytes of it in tmp

[[nodiscard]] bool writing() noexcept { return tmp.is_open(); }

/// The volume mounted and the directories on it; else why not.
const char* ready(storage::Volume*& v) noexcept {
    v = storage::volume();
    if (v == nullptr) return "no SD card in the device";
    if (prepared != storage::generation()) {
        for (const Path& d : {plc_directory, list_directory}) {
            if (auto r = storage::ensure_directory(*v, d); !r) {
                storage::failed("plc project", r.error());
                return "/PLC/PROJECTS could not be created on the SD card";
            }
        }
        prepared = storage::generation();
    }
    return nullptr;
}

void abandon(storage::Volume& v) noexcept {
    if (writing()) {
        (void)tmp.close();
        (void)v.remove(path_of(writing_name.data(), ".tmp"));
    }
}
char lower(char c) noexcept { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }

/// `file` ends with ".fcuplc.json" (any case: FAT keeps names case-insensitive): its length without it, else 0.
std::size_t project_name_length(std::string_view file) noexcept {
    const std::size_t n = file.size();
    const std::size_t e = extension.size();
    if (n <= e) return 0;
    for (std::size_t i = 0; i < e; ++i) {
        if (lower(file[n - e + i]) != extension[i]) return 0;
    }
    return n - e;
}

}  // namespace

const char* name_problem(const char* name) noexcept {
    const std::size_t n = std::strlen(name);
    if (n == 0) return nullptr;
    if (n > max_name) return "the project name is longer than 40 characters";
    for (std::size_t i = 0; i < n; ++i) {
        const char c = name[i];
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == ' ' || c == '-' ||
                        c == '_' || c == '(' || c == ')' || c == '.';
        if (!ok) return "the project name may only contain letters, digits, space and - _ ( ) .";
    }
    if (name[0] == ' ' || name[0] == '.' || name[n - 1] == ' ' || name[n - 1] == '.') {
        return "the project name must not start or end with a space or a dot";
    }
    return nullptr;
}

const char* put(const char* name, std::uint32_t total, std::uint32_t offset, std::span<const std::uint8_t> data) noexcept {
    if (const char* e = name_problem(name)) return e;
    if (total == 0 || total > max_bytes) return "the project is too large for the device";
    storage::Volume* v = nullptr;
    if (const char* e = ready(v)) {
        tmp = {};  // a lost volume ended every handle
        return e;
    }
    if (offset == 0) {
        abandon(*v);
        std::snprintf(writing_name.data(), writing_name.size(), "%s", name);
        auto f = v->open(path_of(name, ".tmp"), rtos::fs::replace);
        if (!f) {
            storage::failed("plc project", f.error());
            return "the project could not be written to the SD card";
        }
        tmp = std::move(*f);
        written = 0;
    }
    if (!writing() || std::strcmp(writing_name.data(), name) != 0 || offset != written || data.empty() || offset + data.size() > total) {
        abandon(*v);
        return "chunk out of order";
    }
    if (auto n = tmp.write(data); !n || *n != data.size()) {
        const Error e = n ? Error::NoSpace : n.error();
        abandon(*v);
        storage::failed("plc project", e);
        return e == Error::NoSpace ? "the SD card is full" : "the project could not be written to the SD card";
    }
    written += static_cast<std::uint32_t>(data.size());
    if (written < total) return nullptr;
    if (auto r = tmp.close(); !r) {
        storage::failed("plc project", r.error());
        return "the project could not be written to the SD card";
    }
    if (auto r = v->rename(path_of(name, ".tmp"), path_of(name, extension)).and_then([v] { return v->sync(); }); !r) {
        storage::failed("plc project", r.error());
        return "the project could not be stored on the SD card";
    }
    RTOS_LOG_INFO("plc: project %s stored on the %s (%lu bytes)", name[0] ? name : "of the program", storage::medium,
                  static_cast<unsigned long>(written));
    return nullptr;
}

const char* get(const char* name, std::uint32_t offset, std::span<std::uint8_t> out, std::uint32_t& total, std::size_t& got) noexcept {
    total = 0;
    got = 0;
    if (const char* e = name_problem(name)) return e;
    if (writing() && std::strcmp(writing_name.data(), name) == 0) return "the project is being written";
    storage::Volume* v = nullptr;
    if (const char* e = ready(v)) return e;
    auto f = v->open(path_of(name, extension), OpenMode::read);
    if (!f) {
        if (f.error() == Error::NotFound) return name[0] ? "no such project on the device" : "no project stored on the device";
        storage::failed("plc project", f.error());
        return "the project could not be read from the SD card";
    }
    total = f->size();
    if (offset > total) return "offset beyond the project";
    if (offset == total) return nullptr;
    auto n = f->seek(offset).and_then([&] { return f->read(out); });
    if (!n) {
        storage::failed("plc project", n.error());
        return "the project could not be read from the SD card";
    }
    got = *n;
    return nullptr;
}

const char* list(std::uint16_t start, std::span<Entry> out, std::size_t& n, std::uint16_t& total) noexcept {
    n = 0;
    total = 0;
    storage::Volume* v = nullptr;
    if (const char* e = ready(v)) return e;
    auto d = v->open_directory(list_directory);
    if (!d) {
        storage::failed("plc project", d.error());
        return "/PLC/PROJECTS could not be read on the SD card";
    }
    for (;;) {
        auto e = d->next();
        if (!e) {
            storage::failed("plc project", e.error());
            break;
        }
        if (!*e) return nullptr;
        const auto file = (*e)->name();
        const std::size_t len = project_name_length(file);
        if ((*e)->directory || len == 0 || len > max_name) continue;
        if (total >= start && n < out.size()) {
            Entry& x = out[n++];
            x = Entry{};
            std::memcpy(x.name.data(), file.data(), len);
            x.bytes = (*e)->size;
        }
        ++total;
    }
    return "/PLC/PROJECTS could not be read on the SD card";
}

const char* remove(const char* name) noexcept {
    if (const char* e = name_problem(name)) return e;
    if (name[0] == '\0') return "the source of the program cannot be deleted";
    if (writing() && std::strcmp(writing_name.data(), name) == 0) return "the project is being written";
    storage::Volume* v = nullptr;
    if (const char* e = ready(v)) return e;
    if (auto r = v->remove(path_of(name, extension)).and_then([v] { return v->sync(); }); !r) {
        if (r.error() == Error::NotFound) return "no such project on the device";
        storage::failed("plc project", r.error());
        return "the project could not be deleted on the SD card";
    }
    RTOS_LOG_INFO("plc: project %s deleted from the %s", name, storage::medium);
    return nullptr;
}
}  // namespace fcu::plc::project
