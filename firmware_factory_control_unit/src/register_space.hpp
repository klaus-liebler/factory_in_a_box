// The address space of the register map and the pages in which the web page reads it.
//
// Holding and input registers both use addresses 0 .. address_space - 1: the regions planned for the
// frequency inverter FU-20 (300-399), the scale (400-499) and the IO-Link sensor (500-599) included.
// What depends on it: the MQTT selection (one bit per address, mqtt_settings.hpp, schema mqtt.cs)
// and the pages of the register answer.
//
// The web page reads the registers in pages (schema modbus.cs GetRegistersRequest/RegistersMessage):
// all registers of both tables in one answer no longer fit a WebSocket message (net::max_ws_message).
// A request names start and count per table; the answer carries the values from start, at most count
// and at most page_size, and the table's size, so the page knows where to go on. Pure functions:
// tests/host/register_space_test.cpp.
#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>

#include "register_map.hpp"

namespace fcu::register_space {

/// Addresses 0 .. 599 in both tables.
inline constexpr std::size_t address_space = 600;
/// Registers per table and answer: [BinaryMaxItemCount(300)] of RegistersMessage.holding/input in
/// schema/best_binary_buffers/modbus.cs (web.cpp checks the message size at compile time; the web
/// page's REGISTER_PAGE in web/src/core/registers.ts is the same). 300: two pages cover the space,
/// and the answer (8 + 2 * 6 + 2 * 300 * 2 = 1220 bytes) stays below a WebSocket message (1280).
inline constexpr std::size_t page_size = 300;

static_assert(register_map::holding_count <= address_space && register_map::input_count <= address_space,
              "the register map leaves the address space: raise address_space (and the MQTT bits with it)");
static_assert(address_space <= 0xFFFF && page_size <= 0xFFFF);

/// The registers a request gets of one table.
struct Page {
    std::uint16_t start;
    std::uint16_t count;
    friend constexpr bool operator==(const Page&, const Page&) = default;
};

/// The part of a table of `size` registers that `start`/`count` asks for: from start, at most count,
/// at most page_size, not beyond the table (start == size: an empty page, the end). Nothing: start
/// beyond the table or count above page_size - a request no page of this firmware makes.
[[nodiscard]] constexpr std::optional<Page> page(std::size_t start, std::size_t count, std::size_t size) noexcept {
    if (start > size || count > page_size) {
        return std::nullopt;
    }
    return Page{static_cast<std::uint16_t>(start), static_cast<std::uint16_t>(std::min(count, size - start))};
}

}  // namespace fcu::register_space
