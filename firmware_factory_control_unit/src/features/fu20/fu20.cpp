// FU-20 Lehrumrichter (fu20.hpp): verbindet fu20_device.hpp mit der Registerbank der FCU. Zwei Geräte:
// eines stellt das Förderband (Holding/Input ab 300, ConveyorPwm), eines den Kompressor (Holding ab
// 200, Input ab 270, CompressorPwm). Beide sind dasselbe Modell mit eigenem Registerblock und eigenen Parametern im Flash.
#include "fu20/fu20.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <span>

#include "fu20/fu20_device.hpp"
#include "settings_store.hpp"
#include "system.hpp"

namespace fcu::fu20 {
namespace {

namespace rm = register_map;

/// Lage eines Geräts in der Registerbank. Der Kompressor hat Register für Register denselben Aufbau wie
/// das Förderband (schema/register_map/VfdCompressor*.cs sind Kopien von VfdConveyor*.cs), nur an anderer Stelle:
/// Holding 200..261 statt 300..361, Input 270..288 statt 300..318 (EtherCAT braucht Adressen unter 512).
template <std::uint16_t HoldBase, std::uint16_t InputBase>
constexpr bool block_fits() {
    return HoldBase + hold::count <= rm::holding_count && InputBase + input::count <= rm::input_count;
}

constexpr std::uint16_t conveyor_hold = rm::holding::vfd_conveyor_enable;  // 300
constexpr std::uint16_t conveyor_input = rm::input::vfd_conveyor_zsw1;     // 300
static_assert(rm::holding::vfd_conveyor_p0003 == conveyor_hold + hold::params);
static_assert(rm::holding::vfd_conveyor_p0731 == conveyor_hold + hold::params + param_count - 1);
static_assert(rm::holding::vfd_conveyor_conn_macro == conveyor_hold + hold::conn_macro);
static_assert(rm::holding::vfd_conveyor_app_macro == conveyor_hold + hold::app_macro);
static_assert(rm::input::vfd_conveyor_param_error_par == conveyor_input + input::param_error_par);
static_assert(block_fits<conveyor_hold, conveyor_input>());

constexpr std::uint16_t compressor_hold = rm::holding::vfd_compressor_enable;  // 200
constexpr std::uint16_t compressor_input = rm::input::vfd_compressor_zsw1;     // 270
constexpr int hold_shift = compressor_hold - conveyor_hold;
constexpr int input_shift = compressor_input - conveyor_input;
static_assert(rm::holding::vfd_compressor_pwm_at_rated == rm::holding::vfd_conveyor_pwm_at_rated + hold_shift);
static_assert(rm::holding::vfd_compressor_p0003 == rm::holding::vfd_conveyor_p0003 + hold_shift);
static_assert(rm::holding::vfd_compressor_p1120 == rm::holding::vfd_conveyor_p1120 + hold_shift);
static_assert(rm::holding::vfd_compressor_p0731 == rm::holding::vfd_conveyor_p0731 + hold_shift);
static_assert(rm::holding::vfd_compressor_conn_macro == rm::holding::vfd_conveyor_conn_macro + hold_shift);
static_assert(rm::holding::vfd_compressor_app_macro == rm::holding::vfd_conveyor_app_macro + hold_shift);
static_assert(rm::input::vfd_compressor_r0021 == rm::input::vfd_conveyor_r0021 + input_shift);
static_assert(rm::input::vfd_compressor_param_error_par == rm::input::vfd_conveyor_param_error_par + input_shift);
static_assert(block_fits<compressor_hold, compressor_input>());
static_assert(compressor_hold + hold::count <= conveyor_hold);  // die Blöcke überlappen nicht

using Key = rtos::storage::NvsKey<StoredParams>;
using SetOutput = void (*)(std::uint16_t duty) noexcept;

class Instance {
public:
    constexpr Instance(const char* name, std::uint16_t hold_base, std::uint16_t input_base, rtos::storage::NvsKey<StoredParams> key, SetOutput out) noexcept
        : name_(name), hold_base_(hold_base), input_base_(input_base), key_(key), out_(out) {}

    void setup() noexcept {
        if (device_.restore(settings::get(key_))) {
            RTOS_LOG_INFO("%s: parameters loaded", name_);
        }
    }

    void cycle(std::uint32_t now) noexcept {
        const float dt = started_ ? static_cast<float>(now - last_ms_) / 1000.0f : 0.0f;
        last_ms_ = now;
        started_ = true;

        registers.read_holdings(hold_base_, hold_now_);
        hold_before_ = hold_now_;
        const std::uint16_t duty = device_.cycle(hold_now_, in_now_, std::min(dt, 0.2f), now);

        // nur zurückschreiben, was die Firmware geändert hat (Antworten, abgelehnte/abgeleitete Parameter):
        // ein Schreibzugriff von außen auf ein anderes Register in diesem Zyklus bleibt so erhalten
        for (std::size_t i = 0; i < hold_now_.size(); ++i) {
            if (hold_now_[i] != hold_before_[i]) registers.set_holding(static_cast<std::uint16_t>(hold_base_ + i), hold_now_[i]);
        }
        for (std::size_t i = 0; i < in_now_.size(); ++i) {
            registers.set_input(static_cast<std::uint16_t>(input_base_ + i), in_now_[i]);
        }
        if (hold_now_[hold::enable] != 0) {
            out_(duty);
        }
        if (device_.take_changed()) {
            save_delay_.changed(now);
        }
        if (save_delay_.due(now)) {
            const StoredParams params = device_.stored();
            {
                const Kernel::Lock lock;
                staged_ = params;
            }
            save_pending_ = true;  // der Log-Thread schreibt (store_pending_changes)
        }
    }

    void store_pending_changes() noexcept {
        if (!save_pending_.exchange(false)) {
            return;
        }
        static StoredParams copy;  // Log-Thread, eine Instanz nach der anderen
        {
            const Kernel::Lock lock;
            copy = staged_;
        }
        if (settings::set(key_, copy)) {
            RTOS_LOG_INFO("%s: parameters saved", name_);
        } else {
            RTOS_LOG_ERROR("%s: parameters could not be written to the flash", name_);
        }
    }

private:
    const char* name_;
    std::uint16_t hold_base_, input_base_;
    rtos::storage::NvsKey<StoredParams> key_;  // Vorgabe: layout 0, nichts gespeichert
    SetOutput out_;

    Device device_;
    std::array<std::uint16_t, hold::count> hold_now_{}, hold_before_{};
    std::array<std::uint16_t, input::count> in_now_{};
    std::uint32_t last_ms_ = 0;
    bool started_ = false;

    // ---- Parameter im Flash (settings_store.hpp) -------------------------------------------------------
    SaveDelay save_delay_;           // I/O-Thread
    StoredParams staged_;            // die Kopie, die der Log-Thread schreibt: unter dem Kernel-Lock
    std::atomic<bool> save_pending_{false};
};

void set_conveyor(std::uint16_t duty) noexcept { rm::set_conveyor_pwm(registers, duty); }
void set_compressor(std::uint16_t duty) noexcept { rm::set_compressor_pwm(registers, duty); }

Instance conveyor{"vfd_conveyor", conveyor_hold, conveyor_input, Key{"vfd_conveyor.params"}, &set_conveyor};
Instance compressor{"vfd_compressor", compressor_hold, compressor_input, Key{"vfd_compressor.params"}, &set_compressor};

}  // namespace

void setup() noexcept {
    conveyor.setup();
    compressor.setup();
}

void cycle(std::uint32_t now) noexcept {
    conveyor.cycle(now);
    compressor.cycle(now);
}

void store_pending_changes() noexcept {
    conveyor.store_pending_changes();
    compressor.store_pending_changes();
}

}  // namespace fcu::fu20
