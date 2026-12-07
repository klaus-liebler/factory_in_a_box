// FU-20 Lehrumrichter (fu20.hpp): verbindet fu20_device.hpp mit der Registerbank der FCU.
#include "fu20/fu20.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <span>

#include "fu20/fu20_device.hpp"
#include "system.hpp"

namespace fcu::fu20 {
namespace {

namespace rm = register_map;

constexpr std::uint16_t hold_base = rm::holding::fu20_enable;  // 300
constexpr std::uint16_t input_base = rm::input::fu20_zsw1;     // 300
static_assert(rm::holding::fu20_p0003 == hold_base + hold::params);
static_assert(rm::holding::fu20_p0731 == hold_base + hold::params + param_count - 1);
static_assert(rm::holding::fu20_conn_macro == hold_base + hold::conn_macro);
static_assert(rm::holding::fu20_app_macro == hold_base + hold::app_macro);
static_assert(rm::input::fu20_param_error_par == input_base + input::param_error_par);
static_assert(hold_base + hold::count <= rm::holding_count && input_base + input::count <= rm::input_count);

Device device;
std::array<std::uint16_t, hold::count> hold_now{}, hold_before{};
std::array<std::uint16_t, input::count> in_now{};
std::uint32_t last_ms = 0;
bool started = false;

}  // namespace

void setup() noexcept {
    // TODO(HonorKL): Parameter aus dem NVS laden (Schlüssel "fu20.params", siehe mqtt.cpp) und in
    // device.model.p übernehmen; take_changed() in cycle() zeigt, wann gespeichert werden muss.
}

void cycle(std::uint32_t now) noexcept {
    const float dt = started ? static_cast<float>(now - last_ms) / 1000.0f : 0.0f;
    last_ms = now;
    started = true;

    registers.read_holdings(hold_base, hold_now);
    hold_before = hold_now;
    const std::uint16_t duty = device.cycle(hold_now, in_now, std::min(dt, 0.2f), now);

    // nur zurückschreiben, was die Firmware geändert hat (Antworten, abgelehnte/abgeleitete Parameter):
    // ein Schreibzugriff von außen auf ein anderes Register in diesem Zyklus bleibt so erhalten
    for (std::size_t i = 0; i < hold_now.size(); ++i) {
        if (hold_now[i] != hold_before[i]) registers.set_holding(static_cast<std::uint16_t>(hold_base + i), hold_now[i]);
    }
    for (std::size_t i = 0; i < in_now.size(); ++i) {
        registers.set_input(static_cast<std::uint16_t>(input_base + i), in_now[i]);
    }
    if (hold_now[hold::enable] != 0) {
        rm::set_conveyor_pwm(registers, duty);
    }
    if (device.take_changed()) {
        // TODO(HonorKL): Parameter verzögert (z. B. 2 s nach der letzten Änderung) im NVS speichern.
    }
}

}  // namespace fcu::fu20
