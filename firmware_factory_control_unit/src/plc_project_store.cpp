// The PLC project sources on the SD card (see plc_project_store.hpp).
#include "plc_project_store.hpp"

#include <cstdio>
#include <cstring>

#include "rtos/log/log.hpp"
#include "sd_card.hpp"

namespace fcu::plc::project {
namespace {

using sd::fx;

constexpr const char* plc_directory = "/PLC";
constexpr const char* list_directory = "/PLC/PROJECTS";
constexpr const char* extension = ".fcuplc.json";

using Path = std::array<char, 80>;

/// The file of project `name` ("": the program's source) with `ext` (".fcuplc.json" or ".tmp").
Path path_of(const char* name, const char* ext) noexcept {
    Path p{};
    if (name[0] == '\0') {
        std::snprintf(p.data(), p.size(), "%s/project%s", plc_directory, ext);
    } else {
        std::snprintf(p.data(), p.size(), "%s/%s%s", list_directory, name, ext);
    }
    return p;
}

std::uint32_t prepared = 0;  ///< the card (sd::generation()) the directories were created on
FX_FILE tmp{};
bool writing = false;        ///< tmp is open: a put is under way
Path writing_name{};         ///< the project being written
std::uint32_t written = 0;   ///< bytes of it in tmp
std::array<CHAR, FX_MAX_LONG_NAME_LEN + 1> entry_name;
std::array<CHAR, FX_MAXIMUM_PATH + 1> saved_default;

/// The card mounted and the directories on it; else why not.
const char* ready() noexcept {
    if (!sd::mount()) return "no SD card in the device";
    if (prepared != sd::generation()) {
        if (!sd::ensure_directory(plc_directory) || !sd::ensure_directory(list_directory)) {
            sd::lost("plc project");
            return "/PLC/PROJECTS could not be created on the SD card";
        }
        prepared = sd::generation();
    }
    return nullptr;
}

void abandon() noexcept {
    if (writing) {
        (void)fx_file_close(&tmp);
        const Path t = path_of(writing_name.data(), ".tmp");
        (void)fx_file_delete(sd::media(), fx(t.data()));
        writing = false;
    }
}

char lower(char c) noexcept { return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c; }

/// `file` ends with ".fcuplc.json" (any case: FAT keeps names case-insensitive): its length without it, else 0.
std::size_t project_name_length(const char* file) noexcept {
    const std::size_t n = std::strlen(file);
    const std::size_t e = std::strlen(extension);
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
    if (const char* e = ready()) {
        writing = false;  // a lost card closed every file
        return e;
    }
    FX_MEDIA* m = sd::media();
    if (offset == 0) {
        abandon();
        std::snprintf(writing_name.data(), writing_name.size(), "%s", name);
        const Path t = path_of(name, ".tmp");
        (void)fx_file_delete(m, fx(t.data()));
        if (fx_file_create(m, fx(t.data())) != FX_SUCCESS || fx_file_open(m, &tmp, fx(t.data()), FX_OPEN_FOR_WRITE) != FX_SUCCESS) {
            sd::lost("plc project");
            return "the project could not be written to the SD card";
        }
        writing = true;
        written = 0;
    }
    if (!writing || std::strcmp(writing_name.data(), name) != 0 || offset != written || data.empty() || offset + data.size() > total) {
        abandon();
        return "chunk out of order";
    }
    if (fx_file_write(&tmp, const_cast<std::uint8_t*>(data.data()), static_cast<ULONG>(data.size())) != FX_SUCCESS) {
        abandon();
        sd::lost("plc project");
        return "the project could not be written to the SD card";
    }
    written += static_cast<std::uint32_t>(data.size());
    if (written < total) return nullptr;
    writing = false;
    if (fx_file_close(&tmp) != FX_SUCCESS) {
        sd::lost("plc project");
        return "the project could not be written to the SD card";
    }
    const Path t = path_of(name, ".tmp");
    const Path p = path_of(name, extension);
    (void)fx_file_delete(m, fx(p.data()));
    if (fx_file_rename(m, fx(t.data()), fx(p.data())) != FX_SUCCESS || !sd::flush()) {
        sd::lost("plc project");
        return "the project could not be stored on the SD card";
    }
    RTOS_LOG_INFO("plc: project %s stored on the SD card (%lu bytes)", name[0] ? name : "of the program", static_cast<unsigned long>(written));
    return nullptr;
}

const char* get(const char* name, std::uint32_t offset, std::span<std::uint8_t> out, std::uint32_t& total, std::size_t& got) noexcept {
    total = 0;
    got = 0;
    if (const char* e = name_problem(name)) return e;
    if (writing && std::strcmp(writing_name.data(), name) == 0) return "the project is being written";
    if (const char* e = ready()) return e;
    FX_FILE f{};
    const Path p = path_of(name, extension);
    if (const UINT s = fx_file_open(sd::media(), &f, fx(p.data()), FX_OPEN_FOR_READ); s != FX_SUCCESS) {
        if (s == FX_NOT_FOUND) return name[0] ? "no such project on the device" : "no project stored on the device";
        sd::lost("plc project");
        return "the project could not be read from the SD card";
    }
    total = static_cast<std::uint32_t>(f.fx_file_current_file_size);
    const char* e = nullptr;
    if (offset > total) {
        e = "offset beyond the project";
    } else if (offset < total) {
        ULONG n = 0;
        const UINT r = fx_file_seek(&f, offset);
        if (r != FX_SUCCESS || (fx_file_read(&f, out.data(), static_cast<ULONG>(out.size()), &n) != FX_SUCCESS)) {
            e = "the project could not be read from the SD card";
        }
        got = n;
    }
    (void)fx_file_close(&f);
    if (e != nullptr && got == 0 && offset <= total) sd::lost("plc project");
    return e;
}

const char* list(std::uint16_t start, std::span<Entry> out, std::size_t& n, std::uint16_t& total) noexcept {
    n = 0;
    total = 0;
    if (const char* e = ready()) return e;
    FX_MEDIA* m = sd::media();
    // the directory search runs in the default directory: the RoArm missions keep theirs there
    // (missions.cpp), so it is set back afterwards
    if (fx_directory_default_get_copy(m, saved_default.data(), static_cast<UINT>(saved_default.size())) != FX_SUCCESS) {
        saved_default[0] = '\0';
    }
    if (fx_directory_default_set(m, fx(list_directory)) != FX_SUCCESS) {
        sd::lost("plc project");
        return "/PLC/PROJECTS could not be read on the SD card";
    }
    UINT attributes = 0, year = 0, month = 0, day = 0, hour = 0, minute = 0, second = 0;
    ULONG size = 0;
    for (UINT s = fx_directory_first_full_entry_find(m, entry_name.data(), &attributes, &size, &year, &month, &day, &hour, &minute, &second);
         s == FX_SUCCESS;
         s = fx_directory_next_full_entry_find(m, entry_name.data(), &attributes, &size, &year, &month, &day, &hour, &minute, &second)) {
        const char* file = reinterpret_cast<const char*>(entry_name.data());
        const std::size_t len = project_name_length(file);
        if ((attributes & FX_DIRECTORY) != 0 || len == 0 || len > max_name) continue;
        if (total >= start && n < out.size()) {
            Entry& x = out[n++];
            x = Entry{};
            std::memcpy(x.name.data(), file, len);
            x.bytes = static_cast<std::uint32_t>(size);
        }
        ++total;
    }
    const bool restored = fx_directory_default_set(m, saved_default[0] ? saved_default.data() : fx("/")) == FX_SUCCESS;
    if (!restored) {
        sd::lost("plc project");
        return "the SD card's default directory could not be set back";
    }
    return nullptr;
}

const char* remove(const char* name) noexcept {
    if (const char* e = name_problem(name)) return e;
    if (name[0] == '\0') return "the source of the program cannot be deleted";
    if (writing && std::strcmp(writing_name.data(), name) == 0) return "the project is being written";
    if (const char* e = ready()) return e;
    const Path p = path_of(name, extension);
    const UINT s = fx_file_delete(sd::media(), fx(p.data()));
    if (s == FX_NOT_FOUND) return "no such project on the device";
    if (s != FX_SUCCESS || !sd::flush()) {
        sd::lost("plc project");
        return "the project could not be deleted on the SD card";
    }
    RTOS_LOG_INFO("plc: project %s deleted from the SD card", name);
    return nullptr;
}

}  // namespace fcu::plc::project
