// The FCU's CANopen slave on the PC, for the CANopen test suite (tools/canopen_suite): the slave type,
// object dictionary and PDO defaults of src/canopen_config.hpp over a plain register bank (no write
// filter, no hooks), in virtual time, as a CAN bus over stdin/stdout - so the suite that runs against the
// real board over slcan can be checked without hardware. The protocol is the one of rto5s's
// canopen_iut (rto5s/tests/canopen_interop/canopen_iut.cpp):
//
//   > rx <id> <hex>     a frame to the slave (id hexadecimal, 0..8 data bytes)
//   > run <ms>          advance time in 1 ms steps (tick); stops early once the slave sent something
//   > set i|h <address> <value>   write an input or holding register
//   > get i|h <address> < val <value>
//   < tx <id> <hex>     a frame the slave sent
//   < ev <event>        what a received frame did (state_changed, reset_node, ...)
//   < ok <now_ms>       end of the answer
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <string_view>

#include "canopen_config.hpp"
#include "register_map.hpp"
#include "rtos/modbus/register_bank.hpp"

namespace {

namespace co = rtos::canopen;
namespace rm = register_map;
namespace rmc = register_map::canopen;

constexpr std::string_view software = "0.1.0";
using Od = fcu::canopen::Dictionary<3, 0xCAFE'F00D, &software>;

struct Iut {
    rtos::modbus::RegisterBank<rm::holding_count, rm::input_count> bank;
    fcu::canopen::Slave slave{Od::objects, bank, fcu::canopen::slave_config, rmc::pdos};
    std::uint32_t now;

    explicit Iut(std::uint32_t at) : now(at) {
        defaults();
        slave.boot(now);
    }
    /// Every register 0 (outputs off, as after power-on), a few inputs with a value to see in PDOs.
    void defaults() {
        for (std::uint16_t a = 0; a < rm::holding_count; ++a) bank.set_holding(a, 0);
        for (std::uint16_t a = 0; a < rm::input_count; ++a) bank.set_input(a, 0);
    }
};

std::string hex(const co::Frame& f) {
    std::string s;
    char b[3];
    for (std::size_t i = 0; i < f.length; ++i) {
        std::snprintf(b, sizeof b, "%02x", f.data[i]);
        s += b;
    }
    return s;
}

void flush(Iut& iut, bool& any) {
    co::Frame f;
    while (iut.slave.pop(f)) {
        std::printf("tx %x %s\n", f.id, hex(f).c_str());
        any = true;
    }
}

const char* event_name(co::Event e) {
    switch (e) {
        case co::Event::state_changed: return "state_changed";
        case co::Event::reset_node: return "reset_node";
        case co::Event::reset_communication: return "reset_communication";
        case co::Event::store_parameters: return "store_parameters";
        case co::Event::restore_defaults: return "restore_defaults";
        default: return nullptr;
    }
}

}  // namespace

int main() {
    auto iut = std::make_unique<Iut>(1000);
    bool any = false;
    flush(*iut, any);  // the boot-up message goes out with the first answer
    std::string line;
    while (std::getline(std::cin, line)) {
        std::istringstream in(line);
        std::string cmd;
        in >> cmd;
        any = false;
        if (cmd == "rx") {
            std::string id, data;
            in >> id >> data;
            co::Frame f{.id = static_cast<std::uint16_t>(std::stoul(id, nullptr, 16)),
                        .length = static_cast<std::uint8_t>(data.size() / 2)};
            for (std::size_t i = 0; i < f.length && i < 8; ++i) {
                f.data[i] = static_cast<std::uint8_t>(std::stoul(data.substr(2 * i, 2), nullptr, 16));
            }
            // as src/canopen.cpp: the firmware does not reset the application's values on reset node
            const co::Event e = iut->slave.receive(f, iut->now);
            if (const char* n = event_name(e)) std::printf("ev %s\n", n);
            flush(*iut, any);
        } else if (cmd == "run") {
            std::uint32_t ms = 0;
            in >> ms;
            for (std::uint32_t t = 0; t < ms && !any; ++t) {
                ++iut->now;
                iut->slave.tick(iut->now);
                flush(*iut, any);
            }
        } else if (cmd == "set" || cmd == "get") {
            std::string table;
            unsigned address = 0, value = 0;
            in >> table >> address >> value;
            const auto a = static_cast<std::uint16_t>(address);
            if (cmd == "get") {
                std::printf("val %u\n", table == "h" ? iut->bank.holding(a) : iut->bank.input(a));
            } else if (table == "h") {
                iut->bank.set_holding(a, static_cast<std::uint16_t>(value));
            } else {
                iut->bank.set_input(a, static_cast<std::uint16_t>(value));
            }
        } else if (!cmd.empty()) {
            std::printf("error unknown command %s\n", cmd.c_str());
        }
        std::printf("ok %u\n", iut->now);
        std::fflush(stdout);
    }
}
