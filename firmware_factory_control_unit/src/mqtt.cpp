// MQTT of the FCU (see mqtt.hpp).
#include "mqtt.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <optional>

#include "board/chip.hpp"
#include "board/fcu.hpp"
#include "comm_state.hpp"
#include "device_ids.hh"
#include "mqtt_settings.hpp"
#include "mqtt_variables.hpp"
#include "network.hpp"
#include "settings_store.hpp"
#include "system.hpp"

namespace fcu::mqtt {
namespace {

namespace rn = rtos::net;
namespace ws = WsProtocol::mqtt;

// ---- settings in the flash (settings_store.hpp) --------------------------------------------------------

consteval Settings default_settings() {
    Settings s;
    (void)assign(s.base, DEVICE_HOSTNAME);
    return s;
}
static_assert(valid(default_settings()));
constexpr rtos::storage::NvsKey<Settings> settings_key{settings_name, default_settings()};

Settings settings;  // network thread; the gateway's configuration points into it
Settings staged;    // the copy the log thread writes: under the kernel lock
std::atomic<bool> save_pending{false};

// ---- the gateway --------------------------------------------------------------------------------------
Gateway gateway{net::stack, net::dns, registers, variables, &net::unix_ms};

std::optional<rn::NetGrant<Service>> grant;  // from Service::start()

void apply() noexcept {
    gateway.select(selection(settings, variables));
    if (settings.enabled) {
        contract_assert(grant);
        gateway.start(grant->part(gateway),
                      {.client = {.host = text(settings.host),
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

void Service::start(rn::NetGrant<Service> service_grant) noexcept {
    grant = service_grant;
    settings = fcu::settings::get(settings_key);
    gateway.set_trace(comm::trace_sink<WsProtocol::comm::Protocol::Mqtt>);
    apply();
}

void Service::service() noexcept { gateway.service(); }
std::uint32_t Service::next_deadline() const noexcept { return gateway.next_deadline(); }
Service& service() noexcept { return instance; }

void collect_links(comm::Table& table, std::uint32_t now) noexcept {
    namespace wc = WsProtocol::comm;
    const auto& client = gateway.client();
    const auto& s = client.stats();
    const rn::MqttState state = client.state();
    const auto* c = client.connection();
    wc::Link l{.protocol = wc::Protocol::Mqtt,
               .transport = c != nullptr ? net::transport_of(c->arrival_interface()) : wc::Transport::None,
               .state = state == rn::MqttState::Stopped  ? wc::LinkState::Off
                        : state == rn::MqttState::Online ? wc::LinkState::Active
                                                         : wc::LinkState::Down,
               .detail = static_cast<std::uint8_t>(state),
               .rx = s.received,
               .tx = s.published,
               .errors = s.failures + s.oversized + s.refused_subscriptions,
               .idleMs = comm::idle_ms(s.connections != 0, s.last_rx_ms, now),
               .peer = c != nullptr ? c->remote_address().v4().value : 0};
    table.links.push_back(l);
    if (client.online() && c != nullptr) {
        table.clients.push_back({.protocol = l.protocol, .transport = l.transport, .port = c->remote_port(), .address = l.peer, .idleMs = l.idleMs});
    }
}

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
    if (fcu::settings::set(settings_key, copy)) {
        RTOS_LOG_INFO("mqtt: settings saved");
    } else {
        RTOS_LOG_ERROR("mqtt: settings could not be written to the flash");
    }
}

}  // namespace fcu::mqtt
