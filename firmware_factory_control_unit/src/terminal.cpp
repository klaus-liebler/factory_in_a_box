// Browser terminal (see terminal.hpp): the FCU's commands on rto5s' terminal (rtos/terminal).
#include "terminal.hpp"

#include <array>
#include <optional>
#include <string_view>

#include "board/fcu.hpp"
#include "device_ids.hh"
#include "gitconstants.hh"
#include "hardware.hpp"
#include "plc.hpp"
#include "rtos/sync/message_queue.hpp"
#include "rtos/terminal/terminal.hpp"
#include "system.hpp"
#include "terminal_commands.hh"
#include "web.hpp"
#include "ws_protocol.hh"

namespace fcu::terminal {
namespace {

namespace gpio = board::chip::gpio;
namespace rm = register_map;
using gpio::GpioPort;
using gpio::Pin;

namespace ws = WsProtocol::terminal;
namespace cat = terminal_catalog;

constexpr std::size_t max_message =
    std::max(ws::CommandResponse::CommandResponse_MAX_SIZE, ws::LookupResponse::LookupResponse_MAX_SIZE);
constexpr std::size_t max_output =
    std::min(ws::CommandResponse::CommandResponse_MAX_SIZE, ws::LookupResponse::LookupResponse_MAX_SIZE) - 16;

using Out = rtos::terminal::Output<max_output>;
using rtos::terminal::Args;
using Handler = rtos::terminal::Handler<cat::Command, Out>;

// ---- helpers --------------------------------------------------------------------------------------
using rtos::terminal::number;
using gpio::parse_pin;
using gpio::port_letter;
constexpr auto parse_level = rtos::terminal::level;

// ---- named inputs and outputs ------------------------------------------------------------------------
struct NamedPin {
    std::string_view name;
    Pin pin;
    bool active_low;
};

std::span<const NamedPin> inputs() {
    static constexpr auto common = std::array{
        NamedPin{"light_barrier1", pins::light_barrier1, true}, NamedPin{"light_barrier2", pins::light_barrier2, true},
        NamedPin{"tof1_irq", pins::tof1_irq, true},             NamedPin{"tof2_irq", pins::tof2_irq, true},
        NamedPin{"tof3_irq", pins::tof3_irq, true},             NamedPin{"color_irq", pins::color_irq, true},
        NamedPin{"usb_vsense", pins::usb_vsense, false},        NamedPin{"current_alert", pins::current_alert, true},
        NamedPin{"hx711_dout", pins::hx711_dout, false},
    };
    // light_barrier3 exists on revision 1 only, power_good on revisions 2/3 (pins.hpp: std::optional)
    static constexpr auto all = [] {
        std::array<NamedPin, common.size() + 1> a{};
        for (std::size_t i = 0; i < common.size(); ++i) a[i] = common[i];
        if (pins::light_barrier3) a[common.size()] = {"light_barrier3", *pins::light_barrier3, true};
        if (pins::power_good) a[common.size()] = {"power_good", *pins::power_good, pins::power_good_active_low};
        return a;
    }();
    return all;
}

struct NamedOutput {
    std::string_view name;
    std::uint16_t holding;  ///< the register the I/O cycle drives the pin from
    bool exists;
};
constexpr std::array outputs{
    NamedOutput{"valve1", rm::holding::valve1, true},
    NamedOutput{"valve2", rm::holding::valve2, true},
    NamedOutput{"valve3", rm::holding::valve3, true},
    NamedOutput{"vacuum_valve", rm::holding::vacuum_valve, pins::vacuum_valve.has_value()},
    NamedOutput{"vacuum_pump", rm::holding::vacuum_pump, pins::vacuum_pump.has_value()},
    NamedOutput{"stepper_enable", rm::holding::stepper_enable, true},
};

// ---- commands (schema/terminal/commands.cs) -------------------------------------------------------------
bool cmd_info(Args, Out& o) {
    o.line("%s.local, hardware revision %u", DEVICE_HOSTNAME, board::revision);
    o.line("firmware %.*s (%.*s)", RTOS_SV(git::VERSION),
           RTOS_SV(git::COMMIT_HASH));
    const auto s = net::status();
    const unsigned a = s.ethernet_address.value;
    o.line("uptime %lu s, ethernet %s %u.%u.%u.%u, %u Mbit/s", static_cast<unsigned long>(kernel.now() / 1000),
           s.ethernet_link ? "up" : "down", a >> 24, (a >> 16) & 0xFF, (a >> 8) & 0xFF, a & 0xFF, s.ethernet_mbps);
    return true;
}

bool cmd_in(Args a, Out& o) {
    if (a.size() > 1) return false;
    bool found = false;
    for (const NamedPin& p : inputs()) {
        if (a.empty() || a[0] == p.name) {
            const bool level = gpio::read(p.pin);
            o.line("%-15s P%c%-2u %s%s", p.name.data(), port_letter(p.pin), p.pin.number, level ? "high" : "low",
                   level != p.active_low ? "  (active)" : "");
            found = true;
        }
    }
    return found;
}

/// The terminal writes like a protocol (Modbus, web UI): through the register bank's write filter -
/// in IEC mode the outputs belong to the program (docs/plc-iec61131.md 6.2), the write then changes
/// nothing and says so - and its write hook (WS2812 pixels). False: refused.
bool write(std::uint16_t reg, std::span<const std::uint16_t> words, Out& o) {
    if (registers.write(reg, words) == rtos::modbus::Exception::None) return true;
    o.line("holding %u is controlled by the IEC program (control source IEC; switch on the PLC page)", reg);
    return false;
}
bool write(std::uint16_t reg, std::uint16_t value, Out& o) { return write(reg, std::array{value}, o); }
bool write(std::uint16_t reg, std::int32_t value, Out& o) {
    const auto v = static_cast<std::uint32_t>(value);
    return write(reg, std::array{static_cast<std::uint16_t>(v >> 16), static_cast<std::uint16_t>(v)}, o);  // high word first
}

bool cmd_out(Args a, Out& o) {
    if (a.empty()) {
        for (const NamedOutput& out : outputs) {
            if (out.exists) {
                o.line("%-15s %s", out.name.data(), registers.holding(out.holding) != 0 ? "on" : "off");
            }
        }
        return true;
    }
    if (a.size() != 2) return false;
    const auto level = parse_level(a[1]);
    for (const NamedOutput& out : outputs) {
        if (out.exists && out.name == a[0] && level) {
            if (!write(out.holding, static_cast<std::uint16_t>(*level ? 1 : 0), o)) return true;  // the I/O cycle drives the pin
            o.line("%s %s", out.name.data(), *level ? "on" : "off");
            return true;
        }
    }
    return false;
}

bool cmd_pwm(Args a, Out& o) {
    const auto permille = a.size() == 2 ? number<unsigned>(a[1]) : std::nullopt;
    if (!permille || *permille > 1000 || (a[0] != "conveyor" && a[0] != "compressor")) return false;
    const std::uint16_t reg = a[0] == "conveyor" ? rm::holding::conveyor_pwm : rm::holding::compressor_pwm;
    if (!write(reg, static_cast<std::uint16_t>(*permille), o)) return true;
    o.line("%.*s %u.%u %%", RTOS_SV(a[0]), *permille / 10, *permille % 10);
    return true;
}

bool cmd_gpio(Args a, Out& o) {
    const auto pin = a.empty() ? std::nullopt : parse_pin(a[0]);
    if (!pin || a.size() > 2) return false;
    if (a.size() == 2) {
        const auto level = parse_level(a[1]);
        if (!level) return false;
        gpio::write(*pin, *level);
        o.line("P%c%u <- %s (an output pin of the I/O cycle is overwritten by it within 50 ms)", port_letter(*pin),
               pin->number, *level ? "high" : "low");
    }
    o.line("P%c%u = %s", port_letter(*pin), pin->number, gpio::read(*pin) ? "high" : "low");
    return true;
}

bool cmd_adc(Args, Out& o) {
    o.line("pressure sensor (ADC1 INP18): %u of 4095", hw::pressure_raw());
    return true;
}

bool cmd_power(Args, Out& o) {
    if (const auto m = hw::Supply::read()) {
        o.line("bus %ld mV, shunt %ld uV, current %ld mA, power %lu mW", static_cast<long>(m->bus_mv),
               static_cast<long>(m->shunt_uv), static_cast<long>(m->current_ma), static_cast<unsigned long>(m->power_mw));
        return true;
    }
    o.line("INA226 does not answer");
    return true;
}

bool cmd_temp(Args, Out& o) {
    o.line("CPU %d C", rm::cpu_temperature_c(registers));
    return true;
}

bool cmd_sensors(Args, Out& o) {
    o.line("ToF 1/2/3: %u / %u / %u mm (status %u %u %u)", rm::tof1_distance_mm(registers), rm::tof2_distance_mm(registers),
           rm::tof3_distance_mm(registers), rm::tof1_status(registers), rm::tof2_status(registers), rm::tof3_status(registers));
    o.line("block: slot %u, %u detections (%s)", rm::block_slot(registers), rm::block_count(registers),
           rm::block_source(registers) == 0 ? "AI camera" : "random");
    o.line("scale A: %ld (status %u)", static_cast<long>(rm::scale_a_weight(registers)), rm::scale_a_status(registers));
    return true;
}

template <class Bus>
void scan(unsigned bus, Out& o) {
    unsigned found = 0;
    for (std::uint8_t addr = 0x08; addr < 0x78; ++addr) {
        if (Bus::probe(addr)) {
            o.line("I2C%u: device at 0x%02X", bus, addr);
            ++found;
        }
    }
    o.line("I2C%u: %u device(s)", bus, found);
}

bool cmd_i2c(Args a, Out& o) {
    const auto bus = a.size() == 1 ? number<unsigned>(a[0]) : std::nullopt;
    if (!bus) return false;
    switch (*bus) {
        case 1: scan<hw::I2c1>(1, o); return true;
        case hw::i2c_tof_bus:
            if constexpr (!hw::has_tof_bus) return false;  // not started on this revision
            scan<hw::I2cTof>(hw::i2c_tof_bus, o);
            return true;
        case hw::i2c_supply_bus: scan<hw::I2cSupply>(hw::i2c_supply_bus, o); return true;
        default: return false;
    }
}

bool cmd_reg(Args a, Out& o) {
    if (a.size() < 2 || (a[0] != "h" && a[0] != "i")) return false;
    const bool holding = a[0] == "h";
    const auto addr = number<unsigned>(a[1]);
    const std::size_t count = holding ? register_map::holding_count : register_map::input_count;
    if (!addr || *addr >= count) return false;
    if (a.size() == 3) {
        const auto value = number<int>(a[2]);
        if (!holding || !value || *value < -32768 || *value > 65535) return false;
        if (!write(static_cast<std::uint16_t>(*addr), static_cast<std::uint16_t>(*value), o)) return true;
    }
    const std::uint16_t v = holding ? registers.holding(static_cast<std::uint16_t>(*addr))
                                    : registers.input(static_cast<std::uint16_t>(*addr));
    o.line("%s %u = %u (0x%04X, signed %d)", holding ? "holding" : "input", *addr, v, v, static_cast<std::int16_t>(v));
    return true;
}

bool cmd_stepper(Args a, Out& o) {
    const auto n = a.size() == 2 ? number<unsigned>(a[0]) : std::nullopt;
    const auto target = a.size() == 2 ? number<std::int32_t>(a[1]) : std::nullopt;
    if (!n || (*n != 1 && *n != 2) || !target) return false;
    if (!write(*n == 1 ? rm::holding::stepper1_target : rm::holding::stepper2_target, *target, o) ||
        !write(rm::holding::stepper_enable, std::uint16_t{1}, o)) {
        return true;
    }
    o.line("stepper %u: enabled, target %ld (position now %ld)", *n, static_cast<long>(*target),
           static_cast<long>(*n == 1 ? rm::stepper1_position(registers) : rm::stepper2_position(registers)));
    const std::uint16_t status = *n == 1 ? rm::stepper1_status(registers) : rm::stepper2_status(registers);
    if ((status & 16u) != 0) {
        o.line("not homed yet: the move starts after the homing");
    } else if ((status & 32u) == 0) {
        o.line("not homed: the move waits - 'home %u' first", *n);
    }
    return true;
}

bool cmd_home(Args a, Out& o) {
    const auto n = a.size() == 1 ? number<unsigned>(a[0]) : std::nullopt;
    if (!n || (*n != 1 && *n != 2)) return false;
    const std::uint16_t reg = *n == 1 ? rm::holding::stepper1_start_homing : rm::holding::stepper2_start_homing;
    if (!write(reg, std::uint16_t{1}, o)) return true;  // IEC mode: FCU_StepperHome in the program
    o.line("stepper %u: homing (sensorless, towards the end stop); result in the status and the log", *n);
    return true;
}

bool cmd_led(Args a, Out& o) {
    const auto ch = a.size() == 2 ? number<unsigned>(a[0]) : std::nullopt;
    const auto pattern = a.size() == 2 ? number<unsigned>(a[1]) : std::nullopt;
    if (!ch || (*ch != 1 && *ch != 2) || !pattern || *pattern > 0xFFFF) return false;
    const std::uint16_t reg = *ch == 1 ? rm::holding::ws2812_ch1_pattern : rm::holding::ws2812_ch2_pattern;
    if (!write(reg, static_cast<std::uint16_t>(*pattern), o)) return true;
    o.line("WS2812 channel %u: pattern %u", *ch, *pattern);
    return true;
}

/// The PLC (docs/plc-iec61131.md 6.2): its state, or a command for the PLC thread (result in the log).
bool cmd_plc(Args a, Out& o) {
    if (a.empty()) {
        const plc::Status s = plc::status();
        o.line("%s, control source %s, autostart %s", s.state, s.iec ? "IEC 61131" : "fieldbus", s.autostart ? "on" : "off");
        o.line("program %lu of %lu bytes, %lu cycles, %lu instructions in the last (max %lu)",
               static_cast<unsigned long>(s.image_bytes), static_cast<unsigned long>(s.max_image_bytes),
               static_cast<unsigned long>(s.cycles), static_cast<unsigned long>(s.last_instructions),
               static_cast<unsigned long>(s.max_instructions));
        if (s.trap != 0) {
            o.line("runtime error %u (code %u) at pc %lu", s.trap, s.trap_code, static_cast<unsigned long>(s.trap_pc));
        }
        if (s.forces != 0) o.line("%u forced value(s) - 'plc unforce' releases them", static_cast<unsigned>(s.forces));
        return true;
    }
    using C = WsProtocol::plc::PlcCommand;
    const std::string_view action = a[0];
    const std::string_view option = a.size() > 1 ? a[1] : std::string_view{};
    if (a.size() > 2) return false;
    std::optional<C> c;
    if (action == "run" && option.empty()) c = C::Run;
    else if (action == "stop" && option.empty()) c = C::Stop;
    else if (action == "reset" && option == "warm") c = C::ResetWarm;
    else if (action == "reset" && option == "cold") c = C::ResetCold;
    else if (action == "source" && option == "fieldbus") c = C::SourceFieldbus;
    else if (action == "source" && option == "iec") c = C::SourceIec;
    else if (action == "autostart" && option == "on") c = C::AutostartOn;
    else if (action == "autostart" && option == "off") c = C::AutostartOff;
    else if (action == "unforce" && option.empty()) c = C::UnforceAll;
    else if (action == "continue" && option.empty()) c = C::Continue;
    if (!c) return false;
    if (!plc::command(*c)) {
        o.line("the PLC is busy (request queue full), try again");
        return true;
    }
    o.line("plc %.*s%s%.*s: sent to the PLC thread, the result follows in the log", RTOS_SV(action), option.empty() ? "" : " ", RTOS_SV(option));
    return true;
}

bool cmd_reset(Args a, Out& o) {
    if (a.size() != 1 || a[0] != "now") return false;
    o.line("resetting");
    RTOS_LOG_WARN("terminal: reset requested");
    kernel.sleep(200);  // the answer and the log line go out first
    Port::system_reset();
}

constexpr std::array handlers{
    Handler{cat::Command::info, &cmd_info},       Handler{cat::Command::in, &cmd_in},
    Handler{cat::Command::out, &cmd_out},         Handler{cat::Command::pwm, &cmd_pwm},
    Handler{cat::Command::gpio, &cmd_gpio},       Handler{cat::Command::adc, &cmd_adc},
    Handler{cat::Command::power, &cmd_power},     Handler{cat::Command::temp, &cmd_temp},
    Handler{cat::Command::sensors, &cmd_sensors}, Handler{cat::Command::i2c, &cmd_i2c},
    Handler{cat::Command::reg, &cmd_reg},         Handler{cat::Command::stepper, &cmd_stepper},
    Handler{cat::Command::home, &cmd_home},       Handler{cat::Command::plc, &cmd_plc},
    Handler{cat::Command::led, &cmd_led},         Handler{cat::Command::reset, &cmd_reset},
};

static_assert(rtos::terminal::complete(cat::commands, handlers),
              "schema/terminal/commands.cs and the handlers in terminal.cpp differ");

// ---- lookups (schema/terminal/commands.cs): one "value \t description" line per value ----------------
void lookup(cat::Lookup l, Out& o) {
    switch (l) {  // no default: -Wswitch reports a lookup without an answer
        case cat::Lookup::inputs:
            for (const NamedPin& p : inputs()) {
                const bool level = gpio::read(p.pin);
                o.line("%s\tP%c%u %s%s", p.name.data(), port_letter(p.pin), p.pin.number, level ? "high" : "low",
                       level != p.active_low ? " (active)" : "");
            }
            return;
        case cat::Lookup::outputs:
            for (const NamedOutput& out : outputs) {
                if (out.exists) {
                    o.line("%s\t%s", out.name.data(), registers.holding(out.holding) != 0 ? "on" : "off");
                }
            }
            return;
        case cat::Lookup::pins:
            for (const auto& [port, number] : gpio::package_pins) {
                const Pin p{port, number};
                o.line("P%c%u\t%s", port_letter(p), p.number, gpio::read(p) ? "high" : "low");
            }
            return;
    }
}

// ---- queue: network thread -> I/O thread --------------------------------------------------------------
using Request = rtos::terminal::Request<net::Server::SessionId, cat::Lookup, 200>;  // ws CommandRequest.line
rtos::MessageQueue<Kernel, Request, 4> requests{kernel};

void run(const Request& r) {
    Out out;
    std::array<std::uint8_t, max_message> buf{};
    // request_id of the rto5s request: the correlation of the request's frame header
    const WsProtocol::FrameHeader request{.namespaceId = ws::NAMESPACE_ID,
                                          .messageTypeId = r.lookup ? ws::LookupRequest::TYPE_ID : ws::CommandRequest::TYPE_ID,
                                          .correlationId = r.request_id, .flags = 0};
    WsProtocol::Responder reply = web::responder_from_io(r.session, request, buf);
    if (r.lookup) {
        lookup(*r.lookup, out);
        reply.Send(ws::LookupResponse::Encode, ws::LookupResponse::Payload{.ok = true, .values = out.c_str()});
        return;
    }
    const bool ok = rtos::terminal::execute(r.text(), cat::commands, handlers, out);
    reply.Send(ws::CommandResponse::Encode, ws::CommandResponse::Payload{.ok = ok, .output = out.c_str()});
}

}  // namespace

Posted post(net::Server::SessionId id, std::uint16_t correlation, std::span<const char> line) noexcept {
    if (!requests.try_send(Request::command(id, correlation, line))) {
        RTOS_LOG_WARN("terminal: command queue full, command dropped");
        return Posted::full;
    }
    return Posted::queued;
}

Posted post_lookup(net::Server::SessionId id, std::uint16_t correlation, std::uint8_t lookup) noexcept {
    if (lookup >= cat::lookup_count) {
        return Posted::invalid;
    }
    if (!requests.try_send({.session = id, .request_id = correlation, .lookup = static_cast<cat::Lookup>(lookup)})) {
        RTOS_LOG_WARN("terminal: command queue full, lookup dropped");
        return Posted::full;
    }
    return Posted::queued;
}

void cycle() noexcept {
    while (const auto r = requests.try_receive()) {
        run(*r);
    }
}

}  // namespace fcu::terminal
