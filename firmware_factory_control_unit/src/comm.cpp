// The table of the communication links (see comm.hpp).
#include "comm.hpp"

#include <array>
#include <bit>

#include "canopen.hpp"
#include "comm_state.hpp"
#include "comm_trace.hpp"
#include "ethercat.hpp"
#include "network.hpp"
#include "pins.hpp"
#include "system.hpp"

namespace fcu::comm {
namespace {

namespace ws = WsProtocol::comm;

Trace<128, Kernel::Lock> trace;

ws::Link ethercat_link(std::uint32_t now) noexcept {
    ws::Link l = quiet_link(ws::Protocol::EtherCat, ws::Transport::EtherCatPorts);
    if constexpr (pins::ethercat.has_value()) {
        const ethercat::Status s = ethercat::status();
        const auto& d = s.diagnostics;
        const auto& c = s.counters;
        namespace dl = rtos::ethercat::dl_status;
        const bool up = s.ready && (dl::link(d.dl_status, 0) || dl::link(d.dl_status, 1));
        l.detail = static_cast<std::uint8_t>(d.al_status);
        l.rx = c.outputs_received + c.mailbox_requests;
        l.tx = c.inputs_written + c.mailbox_responses;
        l.errors = c.al_refused + c.mailbox_errors + c.watchdog_expired + s.coe.aborts + d.processing_unit_errors + d.pdi_errors;
        for (const auto& p : d.ports) l.errors += p.invalid_frames + p.rx_errors + p.forwarded_errors;
        l.idleMs = idle_ms(s.any_rx, s.last_rx_ms, now);
        l.state = message_state(up, l.idleMs);
    }
    return l;
}

ws::Link canopen_link(std::uint32_t now) noexcept {
    ws::Link l = quiet_link(ws::Protocol::CanOpen, ws::Transport::Can);
    const canopen::Status s = canopen::status();
    if (s.running) {
        l.detail = static_cast<std::uint8_t>(s.state);
        l.rx = s.rx;
        l.tx = s.tx;
        l.errors = s.rx_overflows + s.tx_dropped + s.counters.aborts + s.bus_offs;
        l.idleMs = idle_ms(s.rx != 0, s.last_rx_ms, now);
        l.state = s.bus_off ? LinkState::Error : message_state(true, l.idleMs);
    }
    return l;
}

void get_status(WsProtocol::Responder& reply, const ws::StatusRequest::Payload&) noexcept {
    const std::uint32_t now = kernel.now();
    Table t;
    t.links.push_back(ethercat_link(now));
    t.links.push_back(canopen_link(now));
    net::collect_links(t, now);
    std::array<std::uint8_t, t.links.capacity() * ws::StatusResponseLinks_ELEMENT_SIZE> links{};
    std::array<std::uint8_t, t.clients.capacity() * ws::StatusResponseClients_ELEMENT_SIZE> clients{};
    (void)ws::EncodeStatusResponseLinksElements(t.links, links.data(), links.size());
    (void)ws::EncodeStatusResponseClientsElements(t.clients, clients.data(), clients.size());
    reply.Send(ws::StatusResponse::Encode, ws::StatusResponse::Payload{.linksData = links.data(),
                                                                       .linksCount = t.links.size(),
                                                                       .clientsData = clients.data(),
                                                                       .clientsCount = t.clients.size()});
}

void get_trace(WsProtocol::Responder& reply, const ws::TraceRequest::Payload& q) noexcept {
    // an Entry in memory is the element on the wire (little endian, no padding): sent as it is
    static_assert(sizeof(Entry) == ws::TraceResponseEntries_ELEMENT_SIZE && std::endian::native == std::endian::little);
    [[indeterminate]] std::array<Entry, 18> entries;
    static_assert(ws::TraceResponse::TraceResponse_MAX_SIZE - sizeof entries < sizeof(Entry), "as many as the schema allows");
    const auto part = trace.read(q.from, entries);
    reply.Send(ws::TraceResponse::Encode, ws::TraceResponse::Payload{.first = part.first,
                                                                     .total = part.total,
                                                                     .nowMs = kernel.now(),
                                                                     .entriesData = reinterpret_cast<const std::uint8_t*>(entries.data()),
                                                                     .entriesCount = part.count});
}

}  // namespace

void record(ws::Protocol protocol, ws::Transport transport, const rtos::trace::Operation& op) noexcept {
    trace.add(make_entry(protocol, transport != ws::Transport::None ? transport : net::transport_of(op.interface), kernel.now(), op));
}

void on_message(WsProtocol::Responder& reply, std::span<const std::uint8_t> frame) noexcept {
    switch (reply.Request().messageTypeId) {
        case ws::StatusRequest::TYPE_ID: return WsProtocol::Dispatch(reply, frame.data(), frame.size(), ws::StatusRequest::Decode, get_status);
        case ws::TraceRequest::TYPE_ID: return WsProtocol::Dispatch(reply, frame.data(), frame.size(), ws::TraceRequest::Decode, get_trace);
        default: return reply.Error(WsProtocol::ErrorCode::UnknownMessage, "unknown message");
    }
}

}  // namespace fcu::comm
