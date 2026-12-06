// MQTT of the FCU (see mqtt.hpp).
#include "mqtt.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>

#include "board/chip.hpp"
#include "board/fcu.hpp"
#include "device_ids.hh"
#include "mcu.h"  // the revision's MCU: its flash_program.hpp
#include "mqtt_settings.hpp"
#include "mqtt_variables.hpp"
#include "network.hpp"
#include "rtos/storage/nvs.hpp"
#include "system.hpp"

namespace fcu::mqtt {
namespace {

namespace rn = rtos::net;
namespace ws = WsProtocol::mqtt;

// ---- settings in the flash ----------------------------------------------------------------------------
// Two sectors right below the web accounts (auth.cpp), which have two below the PLC's slots;
// FLASH_DATA_START in CMakeLists.txt keeps the image out of all of them.
constexpr std::uintptr_t nvs_base = 0x081C'0000 - 4 * board::chip::flash::sector_bytes;
using NvsFlash = board::chip::flash::Region<nvs_base, 2 * board::chip::flash::sector_bytes, board::sysclk_hz>;
NvsFlash nvs_flash;
rtos::storage::Nvs<NvsFlash> nvs{nvs_flash};  // init(): network thread; afterwards the log thread's

consteval Settings default_settings() {
    Settings s;
    (void)assign(s.base, DEVICE_HOSTNAME);
    return s;
}
static_assert(valid(default_settings()));
constexpr rtos::storage::NvsKey<Settings> settings_key{"mqtt.settings", default_settings()};

Settings settings;  // network thread; the gateway's configuration points into it
Settings staged;    // the copy the log thread writes: under the kernel lock
std::atomic<bool> save_pending{false};

// ---- the gateway --------------------------------------------------------------------------------------
rn::MqttRegisters<net::Stack, variables.size()> gateway{net::stack, net::dns, registers, variables, &net::unix_ms};

void apply() noexcept {
    gateway.select(selection(settings, variables));
    if (settings.enabled) {
        gateway.start({.client = {.host = text(settings.host),
                                  .port = settings.port,
                                  .connect = {.client_id = DEVICE_HOSTNAME, .user = text(settings.user), .password = text(settings.password)}},
                       .base = text(settings.base),
                       .interval_ms = settings.interval_ms});
    }
}

// ---- web page -----------------------------------------------------------------------------------------
using WsProtocol::Responder;

static_assert(static_cast<int>(ws::State::Online) == static_cast<int>(rn::MqttState::Online));
static_assert(static_cast<int>(ws::Error::Protocol) == static_cast<int>(rn::MqttError::Protocol));

void get_status(Responder& reply, const ws::StatusRequest::Payload&) {
    const auto& client = gateway.client();
    reply.Send(ws::StatusResponse::Encode, ws::StatusResponse::Payload{.state = static_cast<ws::State>(client.state()),
                                                                       .lastError = static_cast<ws::Error>(client.last_error()),
                                                                       .connections = client.stats().connections,
                                                                       .published = client.stats().published,
                                                                       .received = client.stats().received});
}

void get_settings(Responder& reply, const ws::SettingsRequest::Payload&) {
    reply.Send(ws::SettingsResponse::Encode, ws::SettingsResponse::Payload{.enabled = settings.enabled,
                                                                           .port = settings.port,
                                                                           .intervalMs = settings.interval_ms,
                                                                           .hasPassword = settings.password[0] != '\0',
                                                                           .host = settings.host.data(),
                                                                           .user = settings.user.data(),
                                                                           .baseTopic = settings.base.data(),
                                                                           .holdingData = settings.holding.data(),
                                                                           .holdingCount = settings.holding.size(),
                                                                           .inputData = settings.input.data(),
                                                                           .inputCount = settings.input.size()});
}

ws::SetResult set(const ws::SetSettingsRequest::Payload& req) noexcept {
    Settings next{.port = req.port, .interval_ms = req.intervalMs, .enabled = req.enabled};
    if (!assign(next.host, req.host) || !assign(next.user, req.user) || !assign(next.password, req.password) ||
        !assign(next.base, req.baseTopic) || req.holdingCount > next.holding.size() || req.inputCount > next.input.size() || !valid(next)) {
        return ws::SetResult::Invalid;
    }
    std::copy_n(req.holdingData, req.holdingCount, next.holding.begin());
    std::copy_n(req.inputData, req.inputCount, next.input.begin());
    if (req.keepPassword && !keep_password(next, settings)) {
        return ws::SetResult::PasswordNeeded;
    }
    if (next == settings) {
        return ws::SetResult::Ok;
    }
    if (same_connection(next, settings)) {
        settings = next;
        gateway.select(selection(settings, variables));
    } else {
        gateway.stop();  // before its texts change
        settings = next;
        apply();
    }
    {
        const Kernel::Lock lock;
        staged = settings;
    }
    save_pending = true;
    RTOS_LOG_INFO("mqtt: new settings, %s", settings.enabled ? "enabled" : "disabled");
    return ws::SetResult::Ok;
}

void set_settings(Responder& reply, const ws::SetSettingsRequest::Payload& req) {
    reply.Send(ws::SetSettingsResponse::Encode, ws::SetSettingsResponse::Payload{.result = set(req)});
}

Service instance;

}  // namespace

void init() noexcept {
    nvs.mount();
    settings = nvs.get(settings_key);
    apply();
}

void Service::service() noexcept { gateway.service(); }
std::uint32_t Service::next_deadline() const noexcept { return gateway.next_deadline(); }
Service& service() noexcept { return instance; }

void on_message(Responder& reply, std::span<const std::uint8_t> frame) noexcept {
    const auto dispatch = [&](auto decode, auto handler) { WsProtocol::Dispatch(reply, frame.data(), frame.size(), decode, handler); };
    switch (reply.Request().messageTypeId) {
        case ws::StatusRequest::TYPE_ID: return dispatch(ws::StatusRequest::Decode, get_status);
        case ws::SettingsRequest::TYPE_ID: return dispatch(ws::SettingsRequest::Decode, get_settings);
        case ws::SetSettingsRequest::TYPE_ID: return dispatch(ws::SetSettingsRequest::Decode, set_settings);
        default: return reply.Error(WsProtocol::ErrorCode::UnknownMessage, "unknown message");
    }
}

void store_pending_changes() noexcept {
    if (!save_pending.exchange(false)) {
        return;
    }
    static Settings copy;
    {
        const Kernel::Lock lock;
        copy = staged;
    }
    flash_lock.take();
    const bool ok = nvs.set(settings_key, copy) == rtos::storage::NvsStatus::Ok;
    flash_lock.give();
    if (ok) {
        RTOS_LOG_INFO("mqtt: settings saved");
    } else {
        RTOS_LOG_ERROR("mqtt: settings could not be written to the flash");
    }
}

}  // namespace fcu::mqtt
