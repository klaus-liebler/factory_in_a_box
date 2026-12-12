// MQTT (docs/mqtt.md): the register map as topics of a broker. Values are published when they change -
// which ones is chosen on the web page "MQTT" -, written with <base>/set and read with <base>/get.
// The settings lie in the flash (settings_store.hpp: rtos::storage::Nvs, two sectors below the web accounts).
#pragma once

#include <cstdint>
#include <span>

#include "comm.hpp"
#include "ws_protocol.hh"

namespace fcu::mqtt {

/// Loads the settings and connects. Network thread, once, before the service runs.
void init() noexcept;

/// Network-thread service.
struct Service {
    void service() noexcept;
    [[nodiscard]] std::uint32_t next_deadline() const noexcept;
};
Service& service() noexcept;

/// The connection to the broker for the page "Kommunikation" (comm.hpp). Network thread.
void collect_links(comm::Table& table, std::uint32_t now) noexcept;

/// WebSocket requests of the namespace mqtt (schema/best_binary_buffers/mqtt.cs). Network thread.
void on_message(WsProtocol::Responder& reply, std::span<const std::uint8_t> frame) noexcept;

/// Log thread: writes the settings if they changed (blocks while the flash erases).
void store_pending_changes() noexcept;

}  // namespace fcu::mqtt
