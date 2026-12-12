// WebSocket application protocol (see web.hpp).
#include "web.hpp"

#include <array>
#include <cstdio>
#include <cstring>
#include <ranges>

#include "auth.hpp"
#include "boot.hpp"
#include "comm.hpp"
#include "ethercat.hpp"
#include "io.hpp"
#include "mqtt.hpp"
#include "plc.hpp"
#include "plc_project.hpp"
#include "register_space.hpp"
#include "roarm/roarm.hpp"
#include "steppers/steppers.hpp"
#include "rtos/time.hpp"
#include "task_monitor.hpp"
#include "terminal.hpp"
#include "ws_permissions.hpp"
#include "ws_protocol.hh"

namespace fcu::web {
namespace {

namespace ws = WsProtocol;
namespace rs = fcu::register_space;
using SessionId = net::Server::SessionId;
using ws::Responder;

// ---- answering: directly (network thread) or through the outbox (other threads) ----------------------

void* as_context(SessionId id) { return reinterpret_cast<void*>(static_cast<std::uintptr_t>(id)); }
SessionId session_of(void* context) { return static_cast<SessionId>(reinterpret_cast<std::uintptr_t>(context)); }

void log_too_small(SessionId id) {
    // Encode() found its buffer too small: the client waits in vain - say so
    RTOS_LOG_ERROR("ws: answer could not be encoded (buffer too small), client %u gets none", static_cast<unsigned>(id));
}

void send_direct(void* context, const std::uint8_t* data, std::size_t len) {
    if (len == 0) return log_too_small(session_of(context));
    (void)net::server.send(session_of(context), {reinterpret_cast<const std::byte*>(data), len});
}

void send_outbox(void* context, const std::uint8_t* data, std::size_t len) {
    if (len == 0) return log_too_small(session_of(context));
    (void)net::outbox.send(session_of(context), {reinterpret_cast<const std::byte*>(data), len});
}

// The network thread answers one request at a time: one buffer for every answer.
std::array<std::uint8_t, net::max_ws_message> answer;

// ---- modbus ---------------------------------------------------------------------------------

// The registers in pages (src/register_space.hpp, rs): a page of each table per answer. The page size
// is the schema bound (modbus.cs [BinaryMaxItemCount(300)]): the largest answer must fit a WebSocket
// message - header, start and size of each table, two array lengths, 2 bytes per register.
static_assert(ws::modbus::RegistersMessage::RegistersMessage_MAX_SIZE ==
                  ws::HEADER_SIZE + 2 * (3 * 2) + 2 * rs::page_size * ws::modbus::RegistersMessageHolding_ELEMENT_SIZE,
              "RegistersMessage bounds (modbus.cs) differ from fcu::register_space::page_size");
static_assert(ws::modbus::RegistersMessage::RegistersMessage_MAX_SIZE <= net::max_ws_message,
              "RegistersMessage larger than a WebSocket message: a smaller page_size");

// one page of each table; the network thread answers one request at a time, like `answer`
std::array<std::uint16_t, rs::page_size> page_values;
std::array<std::uint8_t, rs::page_size * ws::modbus::RegistersMessageHolding_ELEMENT_SIZE> holding_bytes;
std::array<std::uint8_t, rs::page_size * ws::modbus::RegistersMessageInput_ELEMENT_SIZE> input_bytes;

void get_registers(Responder& reply, const ws::modbus::GetRegistersRequest::Payload& req) {
    const auto holding = rs::page(req.holdingStart, req.holdingCount, register_map::holding_count);
    const auto input = rs::page(req.inputStart, req.inputCount, register_map::input_count);
    if (!holding || !input) {
        return reply.Error(ws::ErrorCode::Failed, "register range");
    }
    const std::span<std::uint16_t> h{page_values.data(), holding->count};
    registers.read_holdings(holding->start, h);
    (void)ws::modbus::EncodeRegistersMessageHoldingElements(h, holding_bytes.data(), holding_bytes.size());
    const std::span<std::uint16_t> i{page_values.data(), input->count};
    registers.read_inputs(input->start, i);
    (void)ws::modbus::EncodeRegistersMessageInputElements(i, input_bytes.data(), input_bytes.size());
    reply.Send(ws::modbus::RegistersMessage::Encode,
               ws::modbus::RegistersMessage::Payload{.holdingStart = holding->start,
                                                     .holdingTotal = register_map::holding_count,
                                                     .holdingData = holding_bytes.data(),
                                                     .holdingCount = holding->count,
                                                     .inputStart = input->start,
                                                     .inputTotal = register_map::input_count,
                                                     .inputData = input_bytes.data(),
                                                     .inputCount = input->count});
}

void write_holding(Responder& reply, const ws::modbus::WriteHoldingRequest::Payload& req) {
    // one write of 1..8 registers (a 32-bit value never arrives half); the decoder does not bound the
    // count, so it is checked here. The protocol path: the write filter refuses the program's outputs
    // in IEC mode (plc.hpp), the write hook applies commands (io::holding_written).
    constexpr std::size_t max_values = 8;
    std::array<std::uint16_t, max_values> values{};
    bool ok = req.valuesCount >= 1 && req.valuesCount <= max_values &&
              std::size_t{req.address} + req.valuesCount <= register_map::holding_count;
    for (std::size_t i = 0; ok && i < req.valuesCount; ++i) {
        ok = ws::modbus::DecodeWriteHoldingRequestValuesElementAt(req.valuesData, i, values[i]);
    }
    ok = ok && registers.write(req.address, {values.data(), req.valuesCount}) == rtos::modbus::Exception::None;
    reply.Send(ws::modbus::WriteHoldingResponse::Encode, ws::modbus::WriteHoldingResponse::Payload{.success = ok});
}

// ---- system ---------------------------------------------------------------------------------

/// pneumatics: the Druckregelstrecke page asks every 500 ms while it is shown; only the asker is answered.
void pressure_feedback(Responder& reply, const ws::pneumatics::PressureControlFeedbackRequest::Payload&) {
    namespace rm = register_map;
    reply.Send(ws::pneumatics::PressureControlFeedback::Encode,
               ws::pneumatics::PressureControlFeedback::Payload{.pressureRaw = rm::pressure_raw(registers),
                                                                .compressorPwmPermille = rm::compressor_pwm(registers),
                                                                .valve1Open = rm::valve1(registers) != 0,
                                                                .valve2Open = rm::valve2(registers) != 0,
                                                                .valve3Open = rm::valve3(registers) != 0});
}

void system_info(Responder& reply, const ws::system::SystemInfoRequest::Payload&) {
    ws::system::SystemInfoMessage::Payload resp{};
    resp.uptimeSeconds = kernel.now() / 1000;
    const net::Status s = net::status();
    const std::uint32_t ip = s.ethernet_address.value;
    for (int i = 0; i < 4; ++i) {
        resp.ipAddress[i] = static_cast<std::uint8_t>(ip >> (24 - 8 * i));
    }
    const std::uint32_t mask = s.ethernet_address.value != 0 ? s.ethernet_netmask.value : 0;
    for (int i = 0; i < 4; ++i) {
        resp.netMask[i] = static_cast<std::uint8_t>(mask >> (24 - 8 * i));
    }
    resp.resetCauseCode = static_cast<std::uint8_t>(boot::reset_cause());
    const net::PhyDiagnostics phy = net::phy_diagnostics();
    resp.phy = {.readOk = phy.read_ok, .tdrAvailable = phy.tdr_available, .bsr = phy.bsr, .physcsr = phy.physcsr,
                .mcsr = phy.mcsr, .secr = phy.secr, .scsir = phy.scsir, .tcsr = phy.tcsr, .clr = phy.clr};
    // every bus with its number on this revision (the page labels them I2Cn)
    std::array<std::uint8_t, io::i2c_bus_count * ws::system::SystemInfoMessageI2cScans_ELEMENT_SIZE> scans{};
    constexpr std::array<io::I2cBus, io::i2c_bus_count> buses{io::I2cBus::I2c1, io::I2cBus::Tof, io::I2cBus::Supply};
    (void)ws::system::EncodeSystemInfoMessageI2cScansElements(buses, scans.data(), scans.size(), [](io::I2cBus bus) {
        ws::system::I2cBusScan s{};
        s.bus = static_cast<std::uint8_t>(io::i2c_bus_number(bus));
        std::memcpy(s.devices, io::i2c_scan(bus).data(), sizeof s.devices);
        return s;
    });
    resp.i2cScansData = scans.data();
    resp.i2cScansCount = io::i2c_bus_count;
    reply.Send(ws::system::SystemInfoMessage::Encode, resp);
}

// ---- EtherCAT: the slave's last snapshot (ethercat.hpp), raw - the page interprets it ------------------

void ethercat_status(Responder& reply, const ws::ethercat::StatusRequest::Payload&) {
    namespace we = ws::ethercat;
    const fcu::ethercat::Status s = fcu::ethercat::status();
    const auto& d = s.diagnostics;
    std::array<std::uint8_t, 2 * we::StatusResponsePorts_ELEMENT_SIZE> ports{};
    (void)we::EncodeStatusResponsePortsElements(std::views::iota(std::size_t{0}, d.ports.size()), ports.data(), ports.size(), [&](std::size_t i) {
        const auto& c = d.ports[i];
        const auto& phy = s.phys[i];
        const bool present = i < s.phy_count && phy.present;
        return we::EcatPort{.invalidFrames = c.invalid_frames, .rxErrors = c.rx_errors, .forwardedErrors = c.forwarded_errors,
                            .lostLinks = c.lost_links, .phyPresent = present, .phyAddress = phy.address, .phyLink = present && phy.link,
                            .phyAutonegotiationComplete = present && phy.autonegotiation_complete, .phyEnergy = present && phy.energy,
                            .phyAutoMdix = present && phy.auto_mdix, .phyBasicControl = phy.basic_control, .phyBasicStatus = phy.basic_status};
    });
    std::array<std::uint8_t, 4 * we::StatusResponseSyncManagers_ELEMENT_SIZE> sms{};
    (void)we::EncodeStatusResponseSyncManagersElements(d.sm, sms.data(), sms.size(), [](const auto& sm) {
        return we::EcatSyncManager{.start = sm.start, .length = sm.length, .control = sm.control, .status = sm.status,
                                   .activate = sm.activate, .pdiControl = sm.pdi_control};
    });
    std::array<std::uint8_t, 3 * we::StatusResponseFmmus_ELEMENT_SIZE> fmmus{};
    (void)we::EncodeStatusResponseFmmusElements(d.fmmu, fmmus.data(), fmmus.size(), [](const auto& f) {
        return we::EcatFmmu{.logicalStart = f.logical_start, .length = f.length, .physicalStart = f.physical_start, .type = f.type,
                            .active = f.active};
    });
    const auto& c = s.counters;
    reply.Send(we::StatusResponse::Encode,
               we::StatusResponse::Payload{
                   .mode = static_cast<std::uint8_t>(s.mode), .ready = s.ready, .irq = s.irq, .idRev = s.id_rev, .hwCfg = s.hw_cfg,
                   .statusAgeMs = kernel.now() - s.taken_ms, .escType = d.esc_type, .escRevision = d.esc_revision,
                   .escBuild = d.esc_build, .fmmuCount = d.fmmus, .syncManagerCount = d.sync_managers, .ramKb = d.ram_kb,
                   .portDescriptor = d.port_descriptor, .features = d.features, .stationAddress = d.station_address,
                   .stationAlias = d.station_alias, .dlStatus = d.dl_status, .alStatus = d.al_status, .alStatusCode = d.al_status_code,
                   .pdiControl = d.pdi_control, .escConfig = d.esc_config, .processingUnitErrors = d.processing_unit_errors,
                   .pdiErrors = d.pdi_errors, .watchdogDivider = d.watchdog_divider,
                   .watchdogTimeProcessData = d.watchdog_time_process_data,
                   .watchdogCounterProcessData = d.watchdog_counter_process_data, .watchdogCounterPdi = d.watchdog_counter_pdi,
                   .eepromStatus = d.eeprom_status, .systemTimeNs = d.system_time_ns, .eepromReads = c.eeprom_reads,
                   .eepromWrites = c.eeprom_writes, .alTransitions = c.al_transitions, .alRefused = c.al_refused,
                   .lastRefusedCode = c.last_refused_code, .lastRefusedFrom = c.last_refused_from, .lastRefusedTo = c.last_refused_to,
                   .mailboxRequests = c.mailbox_requests, .mailboxResponses = c.mailbox_responses, .mailboxErrors = c.mailbox_errors,
                   .mailboxRepeats = c.mailbox_repeats, .sdoUploads = s.coe.uploads, .sdoDownloads = s.coe.downloads,
                   .sdoAborts = s.coe.aborts, .sdoInfoRequests = s.coe.info_requests, .lastAbortCode = s.coe.last_abort,
                   .lastAbortIndex = s.coe.last_abort_index, .lastAbortSubindex = s.coe.last_abort_subindex,
                   .outputsBytes = s.outputs_bytes, .inputsBytes = s.inputs_bytes, .outputsReceived = c.outputs_received,
                   .outputWrites = s.coe.output_writes, .outputRefused = s.coe.output_refused, .inputsWritten = c.inputs_written,
                   .watchdogExpired = c.watchdog_expired, .safeStates = c.safe_states,
                   .portsData = ports.data(), .portsCount = d.ports.size(), .syncManagersData = sms.data(),
                   .syncManagersCount = d.sm.size(), .fmmusData = fmmus.data(), .fmmusCount = d.fmmu.size()});
}

// ---- terminal: queued for the I/O thread, which answers ------------------------------------------------

void terminal_lookup(SessionId id, Responder& reply, const ws::terminal::LookupRequest::Payload& q) {
    switch (terminal::post_lookup(id, reply.Request().correlationId, q.lookup)) {
        case terminal::Posted::queued: break;
        case terminal::Posted::full: reply.Error(ws::ErrorCode::Busy, "terminal busy"); break;
        case terminal::Posted::invalid:
            reply.Send(ws::terminal::LookupResponse::Encode, ws::terminal::LookupResponse::Payload{.ok = false, .values = ""});
            break;
    }
}

void terminal_command(SessionId id, Responder& reply, const ws::terminal::CommandRequest::Payload& q) {
    if (terminal::post(id, reply.Request().correlationId, {q.line, std::strlen(q.line)}) != terminal::Posted::queued) {
        reply.Error(ws::ErrorCode::Busy, "terminal busy");
    }
}

void unknown(Responder& reply) { reply.Error(ws::ErrorCode::UnknownMessage, "unknown message"); }

// ---- log: every record to every browser, at once ------------------------------------------------------

LogMirror mirror;
rtos::log::Cursor log_cursor;
rtos::Tick next_log_poll = 0;
constexpr rtos::Tick log_poll_ms = 20;
constexpr std::size_t log_records_per_pass = 16;  // bounded foreground work (service.hpp)
std::uint32_t log_sequence = 0;

/// "io.cpp" -> "io"
std::string_view logger_name(const char* file) {
    std::string_view f(file);
    return f.substr(0, std::min<std::size_t>(f.find('.'), 16));
}

}  // namespace

void LogMirror::service() noexcept {
    const rtos::Tick now = kernel.now();
    if (!rtos::reached(now, next_log_poll)) {
        return;
    }
    next_log_poll = now + log_poll_ms;
    std::array<char, 120> text{};
    rtos::log::Record record;
    std::uint32_t lost = 0;
    for (std::size_t i = 0; i < log_records_per_pass && journal.read(log_cursor, record, text, lost); ++i) {
        ++log_sequence;
        if (net::server.websocket_clients() == 0) {
            continue;  // nobody watches: the record is gone (no history in the device)
        }
        std::array<char, 121> line{};
        std::memcpy(line.data(), record.text.data(), record.text.size());
        std::array<char, 17> logger{};
        const std::string_view name = logger_name(record.file);
        std::memcpy(logger.data(), name.data(), name.size());
        const std::uint64_t unix_now = net::unix_ms();
        const ws::system::LogMessage::Payload p{
            .level = static_cast<ws::system::LogLevel>(record.level),
            .sequence = log_sequence,
            .uptimeMs = record.time_ms,
            .unixMs = unix_now != 0 ? unix_now - (now - record.time_ms) : 0,
            .lost = static_cast<std::uint16_t>(std::min<std::uint32_t>(lost, 0xFFFF)),
            .logger = logger.data(),
            .text = line.data()};
        std::array<std::uint8_t, ws::system::LogMessage::LogMessage_MAX_SIZE> buf{};
        if (const std::size_t n = ws::system::LogMessage::Encode(p, buf.data(), buf.size()); n > 0) {
            (void)net::server.broadcast({reinterpret_cast<const std::byte*>(buf.data()), n});
        }
        next_log_poll = now;  // more may be waiting
    }
}

std::uint32_t LogMirror::next_deadline() const noexcept { return next_log_poll; }

LogMirror& log_mirror() noexcept { return mirror; }

void on_opened(void*, SessionId id) noexcept { RTOS_LOG_INFO("ws: client %u connected", static_cast<unsigned>(id)); }
void on_closed(void*, SessionId id) noexcept {
    auth::websocket_closed(id);
    plc::session_closed(id);  // its debug lease ends
    // a session the server reset because its TLS failed (e.g. MEMORY_E from the static pool) says so
    static std::uint32_t tls_failures = 0;
    if (const std::uint32_t f = net::server.tls_failures(); f != tls_failures) {
        tls_failures = f;
        RTOS_LOG_WARN("ws: client %u closed: TLS failed (wolfSSL error %d)", static_cast<unsigned>(id), net::server.last_tls_error());
        return;
    }
    RTOS_LOG_INFO("ws: client %u closed", static_cast<unsigned>(id));
}

void on_message(void*, SessionId id, std::span<const std::byte> message, bool binary) noexcept {
    const std::span<const std::uint8_t> frame{reinterpret_cast<const std::uint8_t*>(message.data()), message.size()};
    ws::FrameHeader header{};
    if (!binary || !ws::ReadHeader(frame.data(), frame.size(), header)) {
        return;
    }
    Responder reply(header, answer.data(), answer.size(), send_direct, as_context(id));
    // the role table (ws_permissions.hpp), on the device: the UI only hides what a role cannot do
    std::array<char, 24> what{};
    std::snprintf(what.data(), what.size(), "ws %u/%u", static_cast<unsigned>(header.namespaceId),
                  static_cast<unsigned>(header.messageTypeId));
    const auto need = auth::ws_permission(header.namespaceId, header.messageTypeId, !auth::plc_download_without_presence());
    switch (auth::authorize(id, need, what.data())) {
        case auth::Decision::Allowed: break;
        case auth::Decision::NotAuthenticated:
            reply.Error(static_cast<ws::ErrorCode>(auth::error_not_authenticated), "not logged in");
            return;
        case auth::Decision::RoleTooLow:
            reply.Error(static_cast<ws::ErrorCode>(auth::error_role), "your role may not do this");
            return;
        case auth::Decision::PresenceRequired:
            reply.Error(static_cast<ws::ErrorCode>(auth::error_presence), "physical presence required (USB connection)");
            return;
        case auth::Decision::PasswordChangeRequired:
            reply.Error(static_cast<ws::ErrorCode>(auth::error_password_change), "change the password first");
            return;
    }
    const auto dispatch = [&](auto decode, auto handler) { ws::Dispatch(reply, frame.data(), frame.size(), decode, handler); };
    const std::uint16_t type = header.messageTypeId;
    switch (header.namespaceId) {
        case ws::modbus::NAMESPACE_ID:
            if (type == ws::modbus::GetRegistersRequest::TYPE_ID) return dispatch(ws::modbus::GetRegistersRequest::Decode, get_registers);
            if (type == ws::modbus::WriteHoldingRequest::TYPE_ID) return dispatch(ws::modbus::WriteHoldingRequest::Decode, write_holding);
            return unknown(reply);
        case ws::system::NAMESPACE_ID:
            if (type == ws::system::SystemInfoRequest::TYPE_ID) return dispatch(ws::system::SystemInfoRequest::Decode, system_info);
            return unknown(reply);
        case ws::ethercat::NAMESPACE_ID:
            if (type == ws::ethercat::StatusRequest::TYPE_ID) return dispatch(ws::ethercat::StatusRequest::Decode, ethercat_status);
            return unknown(reply);
        case ws::mqtt::NAMESPACE_ID: return mqtt::on_message(reply, frame);
        case ws::comm::NAMESPACE_ID: return comm::on_message(reply, frame);
        case ws::terminal::NAMESPACE_ID: {
            const auto with_session = [id](auto handler) { return [id, handler](Responder& r, const auto& q) { handler(id, r, q); }; };
            if (type == ws::terminal::LookupRequest::TYPE_ID) return dispatch(ws::terminal::LookupRequest::Decode, with_session(terminal_lookup));
            if (type == ws::terminal::CommandRequest::TYPE_ID) return dispatch(ws::terminal::CommandRequest::Decode, with_session(terminal_command));
            return unknown(reply);
        }
        case ws::plc::NAMESPACE_ID:
            // the project (SD card): the I/O thread; everything else: the PLC module
            if (!plc::project::post(id, reply, frame)) plc::on_message(id, reply, frame);
            return;
        case ws::roarm::NAMESPACE_ID: return roarm::post(id, reply, frame);        // the I/O thread answers
        case ws::stepper::NAMESPACE_ID: return steppers::post(id, reply, frame);  // the I/O thread owns the TMC2209 UART
        case ws::tasks::NAMESPACE_ID: return task_monitor::handle_message(reply, frame);
        case ws::pneumatics::NAMESPACE_ID:
            if (type == ws::pneumatics::PressureControlFeedbackRequest::TYPE_ID) {
                return dispatch(ws::pneumatics::PressureControlFeedbackRequest::Decode, pressure_feedback);
            }
            return unknown(reply);
        default: return unknown(reply);
    }
}

void broadcast_from_io(std::span<const std::uint8_t> message) noexcept {
    (void)net::outbox.broadcast({reinterpret_cast<const std::byte*>(message.data()), message.size()});
}

Responder responder_from_io(SessionId id, const ws::FrameHeader& request, std::span<std::uint8_t> buffer) noexcept {
    return Responder(request, buffer.data(), buffer.size(), send_outbox, as_context(id));
}

}  // namespace fcu::web
