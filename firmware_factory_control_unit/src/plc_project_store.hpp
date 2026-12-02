// The PLC project sources on the SD card (docs/plc-iec61131.md 4.5): the IDE's project JSON.
//   /PLC/project.fcuplc.json             the source of the program in the flash (name ""): the IDE writes
//                                        it after every download, the HMI and "open" read it
//   /PLC/PROJECTS/<name>.fcuplc.json     the device's project list (open, save, save as, delete)
// The program itself lives in the flash slots (plc.hpp) and runs without a card; the sources are only
// for the IDE. A project is written in chunks into a .tmp file and renamed once complete (a power loss
// keeps the old project or the new one). I/O thread only (it owns the volume, storage.hpp).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fcu::plc::project {

/// The largest project source the device keeps.
inline constexpr std::uint32_t max_bytes = 512 * 1024;
/// The longest project name (bytes, without the file extension).
inline constexpr std::size_t max_name = 40;

/// Why `name` is no project name (nullptr: it is one). "" is the source of the program in the flash;
/// a list entry has 1..40 characters: letters, digits, space, - _ ( ) . - neither starting nor ending
/// with a space or a dot.
[[nodiscard]] const char* name_problem(const char* name) noexcept;

/// A chunk of a project: offset 0 starts, chunks come in order, the last one (offset + data = total)
/// replaces the stored project. nullptr: done.
[[nodiscard]] const char* put(const char* name, std::uint32_t total, std::uint32_t offset, std::span<const std::uint8_t> data) noexcept;

/// A chunk of a stored project from `offset` into `out`; `total`: its size, `got`: the bytes read.
[[nodiscard]] const char* get(const char* name, std::uint32_t offset, std::span<std::uint8_t> out, std::uint32_t& total,
                              std::size_t& got) noexcept;

struct Entry {
    std::array<char, max_name + 1> name{};
    std::uint32_t bytes = 0;
};

/// The project list in directory order: the entries from `start` into `out` (`n` of them), `total` all.
[[nodiscard]] const char* list(std::uint16_t start, std::span<Entry> out, std::size_t& n, std::uint16_t& total) noexcept;

/// Deletes a project of the list.
[[nodiscard]] const char* remove(const char* name) noexcept;

}  // namespace fcu::plc::project
