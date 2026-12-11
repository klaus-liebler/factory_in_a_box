// The I/O cycle (see io.hpp).
#include "io.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstring>

#include "block_detection/block_detection.hpp"
#include "boot.hpp"
#include "build_options.hpp"
#include "device_presence.hpp"
#include "hardware.hpp"
#include "network.hpp"
#include "plc_project.hpp"
#include "ethercat.hpp"
#include "fu20/fu20.hpp"
#include "iolink_sensor/iolink_sensor.hpp"
#include "malibotti/malibotti.hpp"
#include "roarm/roarm.hpp"
#include "steppers/steppers.hpp"
#include "rtos/time.hpp"
#include "system.hpp"
#include "terminal.hpp"
#include "weighing/weighing.hpp"
#include "web.hpp"
#include "ws2812.hpp"
#include "ws_protocol.hh"

namespace fcu::io {
namespace {

namespace chip = board::chip;
namespace dev = rtos::devices;
namespace rm = register_map;
using chip::gpio::read;
using chip::gpio::write;

// ---- I2C boot scans ---------------------------------------------------------------------------
std::array<std::array<std::uint8_t, 16>, 3> scans{};

// ---- diagnostics for the heartbeat: interrupts per source, wake-ups, busy time ---------------------
/// The interrupt sources the heartbeat counts (a floating input shows up as a storm here).
enum class Source : std::uint8_t { Barrier1, Barrier2, Barrier3, Hx711Dout, Spi2, Alert, Diag1, Diag2, Esc, Count };
std::array<std::atomic<std::uint32_t>, static_cast<std::size_t>(Source::Count)> irq_count{};
void count(Source s) noexcept { irq_count[static_cast<std::size_t>(s)].fetch_add(1, std::memory_order_relaxed); }
/// I/O thread only: since the last heartbeat
std::uint32_t wakeups = 0, cycles = 0, busy_max_cycles = 0;
std::uint64_t busy_cycles = 0;
void busy(std::uint32_t since) noexcept {
    const std::uint32_t c = board::CycleCounter::now() - since;
    busy_cycles += c;
    busy_max_cycles = std::max(busy_max_cycles, c);
}
/// The sections of the cycle (real FCU) with their time since the last heartbeat: the heartbeat
/// names the most expensive ones.
enum Section : std::uint8_t {
    SInputs, SPower, STof1, STof2, STof3, SBlocks, SScale, SWeighing, SCpuTemp, SCan, SPd, SSteppers, SRoarm,
    SMalibotti, SFu20, SIolink, SPlc, STerminal, SLeds, SOutputs, SHealth, SPneumatics, SCount
};
inline constexpr std::array<const char*, SCount> section_names{
    "inputs", "power", "tof1", "tof2", "tof3", "blocks", "scale", "weighing", "cputemp", "can", "pd",
    "steppers", "roarm", "malibotti", "fu20", "iolink", "plc", "terminal", "leds", "outputs", "health", "pneumatics"};
std::array<std::uint64_t, SCount> section_cycles{};
template <class F>
void timed(Section s, F&& f) noexcept {
    const std::uint32_t start = board::CycleCounter::now();
    f();
    section_cycles[s] += board::CycleCounter::now() - start;
}

template <class Bus>
void scan(unsigned bus, std::array<std::uint8_t, 16>& out) noexcept {
    out = {};
    unsigned found = 0;
    auto b = RTOS_LOG_BLOCK(Info);
    for (std::uint8_t a = 0x08; a < 0x78; ++a) {  // 7-bit addresses without the reserved ones
        if (Bus::probe(a)) {
            out[a / 8] |= static_cast<std::uint8_t>(1u << (a % 8));
            b.add("I2C%u: device at 0x%02X", bus, a);
            ++found;
        }
    }
    b.add("I2C%u: %u device(s)", bus, found);
}

// ---- events from interrupts -----------------------------------------------------------------------
Kernel::Thread* event_thread = nullptr;
std::atomic<bool> barrier_interrupted[3] = {};  // latched by EXTI, taken by inputs()
std::atomic<std::uint32_t> scale_readings_seen{0};

// ---- sensors ------------------------------------------------------------------------------------
/// Probed in setup(); not addressed again once absent (src/device_presence.hpp).
DevicePresence supply, tofs[3];
std::uint32_t last_supply_read = 0;

/// The INA226 measurement into the registers; acknowledge() releases ALERT for the next one.
void read_supply(std::uint32_t now) noexcept {
    last_supply_read = now;
    const auto m = hw::Supply::read();
    (void)hw::Supply::acknowledge();
    if (m) {
        rm::set_pwr_bus_voltage_mv(registers, static_cast<std::uint16_t>(m->bus_mv));
        rm::set_pwr_shunt_voltage_uv(registers, static_cast<std::uint16_t>(m->shunt_uv));
        rm::set_pwr_current_ma(registers, static_cast<std::uint16_t>(m->current_ma));
        rm::set_pwr_power_mw(registers, static_cast<std::uint16_t>(m->power_mw));
    } else {
        hw::I2cSupply::recover();  // a hung bus: the next read gets a fresh one
    }
    if (supply.result(m.has_value())) {
        RTOS_LOG_ERROR("INA226: %u reads failed in a row - no longer addressed until a restart",
                       static_cast<unsigned>(DevicePresence::default_limit));
    }
}

void power(std::uint32_t now) noexcept {
    rm::set_pwr_status(registers, supply.present() ? 0 : 1);
    // eFuse PGOOD (revisions 2/3; revision 1 has no eFuse) and VBUS of the USB device port
    rm::set_pwr_efuse_good(registers, !pins::power_good || read(*pins::power_good) != pins::power_good_active_low ? 1 : 0);
    rm::set_pwr_usb_vbus(registers, !pins::usb_vbus_sensed || read(pins::usb_vsense) ? 1 : 0);
    // normally ALERT wakes the thread (events()); without one for 200 ms - a lost edge, a failed
    // acknowledge - read anyway, which also releases ALERT
    if (supply.present() && now - last_supply_read >= 200) {
        read_supply(now);
    }
}

/// One ToF (TOFSense, measuring by itself at 50 Hz): its latest result into the registers. Status 0 =
/// valid distance, 1 = not found (or not answering), 2 = no valid measurement (nothing in range, too
/// little signal). Found at the start or never; three failed reads in a row drop it.
template <class Tof>
void tof(std::size_t i, std::uint32_t, std::uint16_t distance_reg, std::uint16_t status_reg,
         std::uint16_t signal_reg) noexcept {
    if (!tofs[i].present()) {
        registers.set_input(status_reg, 1);
        return;
    }
    const auto m = Tof::read();
    if (tofs[i].result(m.has_value())) {
        RTOS_LOG_WARN("ToF %u (TOFSense at 0x%02X) does not answer - no longer addressed until a restart",
                      static_cast<unsigned>(i + 1), Tof::address);
    }
    if (!m) {
        return;
    }
    registers.set_input(signal_reg, m->signal_strength);
    if (!m->valid) {
        registers.set_input(status_reg, 2);
        return;
    }
    registers.set_input(distance_reg, static_cast<std::uint16_t>(std::min<std::uint32_t>(m->distance_mm, 0xFFFF)));
    registers.set_input(status_reg, 0);
}

/// The HX711 is read by interrupts alone (DOUT edge -> SPI -> end of transfer); here only the
/// average goes into the registers, and status 1 when no reading came for a second. With the SPI in
/// software (revision 3, gpio_spi.hpp) it is read here instead, a ready conversion each cycle: 64 bits
/// at 1 us in the I/O thread, not in the DOUT interrupt: there (70 us) the FCU hung within seconds
/// in an endless I2C3 event interrupt (TXIS, no byte left; 11.12.2026), here it runs.
std::uint32_t scale_last_count = 0, scale_last_change = 0;
void scale(std::uint32_t now) noexcept {
    if constexpr (!hw::hx711_on_spi_block) (void)hw::Scale::poll();
    const std::uint32_t n = hw::Scale::readings();
    if (n != scale_last_count) {
        scale_last_count = n;
        scale_last_change = now;
    }
    const auto w = hw::Scale::average();
    if (w && now - scale_last_change < 1'000) {
        rm::set_scale_a_weight(registers, *w);
        rm::set_scale_a_status(registers, 0);
    } else {
        rm::set_scale_a_status(registers, 1);
    }
}

void cpu_temperature() noexcept {
    if (const auto t = hw::CpuTemperature::centi_celsius()) {
        rm::set_cpu_temperature_c(registers, static_cast<std::int16_t>(*t / 100));
    }
    if (hw::CpuTemperature::ready()) {
        hw::CpuTemperature::start();  // the value for the next cycle
    }
}

std::uint32_t can_rx = 0;
void can() noexcept {
    chip::CanFrame f;
    while (hw::Can::receive(f)) {
        ++can_rx;
    }
    const chip::CanStatus s = hw::Can::status();
    rm::set_can_rx_count(registers, can_rx);
    rm::set_can_error_count(registers, std::uint32_t{s.tx_errors} + s.rx_errors);
    rm::set_can_last_error(registers, s.last_error);
    rm::set_can_bus_state(registers, s.bus_off ? 2 : (s.error_passive ? 1 : 0));
}

// ---- pneumatics, motors ------------------------------------------------------------------------
void outputs() noexcept {
    write(pins::valve1, rm::valve1(registers) != 0);
    write(pins::valve2, rm::valve2(registers) != 0);
    write(pins::valve3, rm::valve3(registers) != 0);
    if constexpr (pins::vacuum_valve.has_value() && pins::vacuum_pump.has_value()) {
        write(*pins::vacuum_valve, rm::vacuum_valve(registers) != 0);
        write(*pins::vacuum_pump, rm::vacuum_pump(registers) != 0);
    }
    hw::MotorPwm::set_duty_permille<3>(rm::conveyor_pwm(registers));
    hw::MotorPwm::set_duty_permille<4>(rm::compressor_pwm(registers));
}

// ---- the NUCLEO-H563ZI test rig (hw::test_rig) -------------------------------------------------------
/// The valves are the user LEDs; nothing else is driven (the motor, WS2812 and stepper registers are
/// written and read back like on the plant, but reach no hardware).
void outputs_test_rig() noexcept {
    write(pins::valve1, rm::valve1(registers) != 0);
    write(pins::valve2, rm::valve2(registers) != 0);
    write(pins::valve3, rm::valve3(registers) != 0);
}

/// Light barrier 1 is the user button B1 (pressed = high = the beam interrupted), a press latched by EXTI
/// like a short interruption; every other input keeps its rest value (0: not interrupted, no pressure, no
/// distance, no weight).
void inputs_test_rig() noexcept {
    rm::set_lightbarrier1(registers, read(pins::light_barrier1) || barrier_interrupted[0].exchange(false) ? 1 : 0);
    rm::set_iol_lb1_gpio(registers, read(pins::light_barrier1) ? 1 : 0);  // raw pin level (IO-Link sensor block)
}

void inputs() noexcept {
    // NPN: active low. An interruption since the last cycle counts too, however short it was
    // (EXTI latches it): one cycle of 1 for an object that passed between two looks.
    rm::set_lightbarrier1(registers, !read(pins::light_barrier1) || barrier_interrupted[0].exchange(false) ? 1 : 0);
    rm::set_iol_lb1_gpio(registers, read(pins::light_barrier1) ? 1 : 0);  // raw pin level (IO-Link sensor block)
    rm::set_lightbarrier2(registers, !read(pins::light_barrier2) || barrier_interrupted[1].exchange(false) ? 1 : 0);
    if constexpr (hw::has_barrier3) {
        rm::set_lightbarrier3(registers, !read(*pins::light_barrier3) || barrier_interrupted[2].exchange(false) ? 1 : 0);
    }
    if constexpr (pins::gpio1.has_value()) {
        rm::set_gpio1(registers, read(*pins::gpio1) ? 1 : 0);  // active high
        rm::set_gpio2(registers, read(*pins::gpio2) ? 1 : 0);
    }
    rm::set_pressure_raw(registers, hw::pressure_raw());  // continuous conversion
}

// ---- WS2812: CH1 strip of 8 LEDs, CH2 one LED (ws2812.hpp: patterns and single LEDs) ---------------
RTOS_DMA_BUFFER std::array<std::uint16_t, dev::ws2812_slots(ws2812::strip_leds)> strip_slots;
RTOS_DMA_BUFFER std::array<std::uint16_t, dev::ws2812_slots(1)> single_slots;
ws2812::Strip<Kernel::Lock> strip;
ws2812::Single<Kernel::Lock> single;

void set_pixel_ready(std::uint16_t pixel_reg) noexcept {
    constexpr std::array<std::uint16_t, 2> ready{ws2812::pixel_ready >> 16, ws2812::pixel_ready & 0xFFFF};
    registers.set_holdings(pixel_reg, ready);
}

/// A write that covers both words of a pixel register (one write: never half a value - a write of one
/// word alone is no command).
template <class Channel>
void pixel_written(Channel& channel, std::uint16_t pattern_reg, std::uint16_t pixel_reg, std::uint16_t start,
                   std::uint16_t count) noexcept {
    if (start > pixel_reg || start + count < pixel_reg + 2) return;
    const std::uint32_t value = (std::uint32_t{registers.holding(pixel_reg)} << 16) | registers.holding(pixel_reg + 1);
    if (channel.pixel(registers.holding(pattern_reg), value)) {
        registers.set_holding(pattern_reg, ws2812::individual);
    } else {
        RTOS_LOG_WARN("ws2812: LED %u does not exist (register %u) - ignored", ws2812::pixel_index(value), pixel_reg);
    }
    set_pixel_ready(pixel_reg);
}

/// Starts the DMA for a changed frame (when the previous transfer is done; else the next cycle).
template <class Dma, class Channel, std::size_t Slots>
void show(Channel& channel, std::uint16_t pattern, std::array<std::uint16_t, Slots>& slots, std::uint32_t target) noexcept {
    channel.sync(pattern);
    if (Dma::busy()) return;
    const auto frame = channel.take();
    if (!frame) return;
    dev::ws2812_encode(*frame, slots, hw::ws2812);
    Dma::stop();
    (void)Dma::start(target, slots.data(), slots.size());
}

void leds() noexcept {
    show<hw::LedStripDma>(strip, rm::ws2812_ch1_pattern(registers), strip_slots, hw::LedTimer::compare_address<1>());
    show<hw::LedSingleDma>(single, rm::ws2812_ch2_pattern(registers), single_slots, hw::LedTimer::dmar_address());
}

// ---- health, diagnostics ---------------------------------------------------------------------------
void health(std::uint32_t now) noexcept {
    const net::Status s = net::status();
    rm::set_eth_link_status(registers, s.ethernet_link ? 1 : 0);
    rm::set_eth_link_speed(registers, s.ethernet_mbps);
    rm::set_eth_link_duplex(registers, s.ethernet_full_duplex ? 1 : 0);
    rm::set_eth_rx_count(registers, s.rx_frames);
    rm::set_eth_tx_count(registers, s.tx_frames);
    namespace bit = rm::input::health_state_bit;
    std::uint16_t h = 0;
    if (!s.ethernet_link) h |= 1u << bit::eth_link_down;
    if (!supply.present() && !hw::test_rig) h |= 1u << bit::power_fault;  // the test rig has no supply monitor
    if (rm::can_bus_state(registers) == 2) h |= 1u << bit::can_error;
    if (rm::cpu_temperature_c(registers) > 85) h |= 1u << bit::overtemperature;
    if (h == 0) h = 1u << bit::ok;
    rm::set_health_state(registers, h);
    rm::set_timer_tick(registers, static_cast<std::uint16_t>(now));
}

std::uint32_t next_heartbeat = 0, next_pneumatics = 0, next_led = 0, last_heartbeat = 0;

/// The info LED blinks slowly (1 Hz) while the I/O cycle runs: it stops when the cycle hangs.
void info_led(std::uint32_t now) noexcept {
    if (!rtos::reached(now, next_led)) {
        return;
    }
    next_led = now + 500;
    board::led_info_toggle();
}

/// The ADC temperature sensor (revision 3) has raw values; the DTS of the STM32H563 none.
template <class Temperature>
void adc_diagnostics() noexcept {
    if constexpr (requires { Temperature::raw(); }) {
        RTOS_LOG_INFO("adc: CPU temperature raw %u (TS_CAL1 %u, TS_CAL2 %u), pressure raw %u",
                      static_cast<unsigned>(Temperature::raw()), static_cast<unsigned>(Temperature::cal1()),
                      static_cast<unsigned>(Temperature::cal2()), static_cast<unsigned>(rm::pressure_raw(registers)));
    }
}

/// Busy time of the I/O thread (cycle and events), its wake-ups and the interrupts per source since
/// the last heartbeat; on revision 3 the ADC's raw values (CPU temperature, pressure).
void diagnostics(std::uint32_t now) noexcept {
    constexpr std::uint32_t cycles_per_us = board::sysclk_hz / 1'000'000;
    const std::uint32_t window_ms = std::max<std::uint32_t>(1, now - last_heartbeat);
    last_heartbeat = now;
    const auto busy_us = static_cast<std::uint32_t>(busy_cycles / cycles_per_us);
    const std::uint32_t permille = static_cast<std::uint32_t>(std::min<std::uint64_t>(1000, busy_us / window_ms));
    RTOS_LOG_INFO("io: busy %u.%u %% (cycle avg %u us, max %u us), %u cycles, %u wake-ups in %u ms",
                  static_cast<unsigned>(permille / 10), static_cast<unsigned>(permille % 10),
                  static_cast<unsigned>(cycles != 0 ? busy_us / cycles : 0),
                  static_cast<unsigned>(busy_max_cycles / cycles_per_us), static_cast<unsigned>(cycles),
                  static_cast<unsigned>(wakeups), static_cast<unsigned>(window_ms));
    // the five most expensive sections, average per cycle
    std::array<std::uint8_t, SCount> order{};
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = static_cast<std::uint8_t>(i);
    std::partial_sort(order.begin(), order.begin() + 5, order.end(),
                      [](std::uint8_t a, std::uint8_t b) { return section_cycles[a] > section_cycles[b]; });
    auto avg_us = [&](std::uint8_t s) {
        return static_cast<unsigned>(cycles != 0 ? section_cycles[s] / cycles_per_us / cycles : 0);
    };
    RTOS_LOG_INFO("io top: %s %u, %s %u, %s %u, %s %u, %s %u (us/cycle)", section_names[order[0]], avg_us(order[0]),
                  section_names[order[1]], avg_us(order[1]), section_names[order[2]], avg_us(order[2]),
                  section_names[order[3]], avg_us(order[3]), section_names[order[4]], avg_us(order[4]));
    section_cycles = {};
    busy_cycles = 0;
    busy_max_cycles = 0;
    cycles = 0;
    wakeups = 0;
    std::array<std::uint32_t, static_cast<std::size_t>(Source::Count)> n{};
    for (std::size_t i = 0; i < n.size(); ++i) {
        n[i] = irq_count[i].exchange(0, std::memory_order_relaxed);
    }
    using enum Source;
    auto at = [&](Source s) { return static_cast<unsigned>(n[static_cast<std::size_t>(s)]); };
    RTOS_LOG_INFO("irq: lb1 %u lb2 %u lb3 %u hx711 %u spi2 %u alert %u diag1 %u diag2 %u esc %u", at(Barrier1),
                  at(Barrier2), at(Barrier3), at(Hx711Dout), at(Spi2), at(Alert), at(Diag1), at(Diag2), at(Esc));
    adc_diagnostics<hw::CpuTemperature>();
}

void heartbeat(std::uint32_t now) noexcept {
    if (!rtos::reached(now, next_heartbeat)) {
        return;
    }
    next_heartbeat = now + 3'000;
    if (hw::test_rig) {
        RTOS_LOG_INFO("heartbeat: CPU %d C (NUCLEO-H563ZI test rig)", rm::cpu_temperature_c(registers));
    } else if (supply.present()) {
        RTOS_LOG_INFO("heartbeat: CPU %d C, bus %u mV, %d mA", rm::cpu_temperature_c(registers),
                      rm::pwr_bus_voltage_mv(registers), static_cast<std::int16_t>(rm::pwr_current_ma(registers)));
    } else {
        RTOS_LOG_INFO("heartbeat: CPU %d C, supply monitor missing", rm::cpu_temperature_c(registers));
    }
    diagnostics(now);
}

void pneumatics_broadcast(std::uint32_t now) noexcept {
    if (!rtos::reached(now, next_pneumatics)) {
        return;
    }
    next_pneumatics = now + 500;
    const WsProtocol::pneumatics::PressureControlFeedback::Payload p{
        .pressureRaw = rm::pressure_raw(registers),
        .compressorPwmPermille = rm::compressor_pwm(registers),
        .valve1Open = rm::valve1(registers) != 0,
        .valve2Open = rm::valve2(registers) != 0,
        .valve3Open = rm::valve3(registers) != 0};
    std::array<std::uint8_t, 16> buf{};
    if (const std::size_t n = WsProtocol::pneumatics::PressureControlFeedback::Encode(p, buf.data(), buf.size()); n > 0) {
        web::broadcast_from_io(std::span(buf).first(n));
    }
}

}  // namespace

/// The test rig: the pins at rest, the button's EXTI, the internal sensor (CPU temperature) and the
/// modules whose web pages expect answers (steppers, RoArm: their buses run, nobody answers). No I2C, no
/// SPI, no ADC, no CAN, no motor or WS2812 timers.
void setup_test_rig(bool supply_up) noexcept {
    chip::gpio::configure<pins::io_pins>();
    hw::Barrier1::init();
    hw::Barrier1::enable();
    enable_irq(hw::Barrier1::irq, irq_priority_net);
    hw::CpuTemperature::init();
    set_pixel_ready(rm::holding::ws2812_ch1_pixel);
    set_pixel_ready(rm::holding::ws2812_ch2_pixel);
    steppers::setup(supply_up);
    roarm::setup();
    malibotti::setup();
    if constexpr (build::device_simulators) {
        weighing::setup();
        fu20::setup();
        iolink_sensor::setup();
    }
    block_detection::setup();
    RTOS_LOG_INFO("NUCLEO-H563ZI test rig: valves 1-3 = LD1-LD3, light barrier 1 = button B1, every other process value at rest");
}

void setup(bool supply_up) noexcept {
    if constexpr (hw::test_rig) {
        setup_test_rig(supply_up);
        return;
    }
    hw::close_analog_switches();
    chip::gpio::configure<pins::io_pins>();
    hw::I2c1::init();
    hw::enable_i2c_irqs<hw::I2c1>();
    if constexpr (hw::has_tof_bus) {
        hw::I2cTof::init();
        hw::enable_i2c_irqs<hw::I2cTof>();
    }
    // the scans first: the sensors' own probing (NACKs) must not colour them
    scan<hw::I2c1>(1, scans[0]);
    if constexpr (hw::has_tof_bus) {
        scan<hw::I2cTof>(hw::i2c_tof_bus, scans[1]);
    }
    scan<hw::I2cSupply>(hw::i2c_supply_bus, scans[2]);

    supply.found(hw::Supply::probe() && hw::Supply::init() && hw::Supply::enable_conversion_ready_alert());
    hw::SupplyAlert::init();
    hw::SupplyAlert::enable();
    enable_irq(hw::SupplyAlert::irq, irq_priority_net);  // kernel-aware: notifies the I/O thread
    hw::Barrier1::init();
    hw::Barrier2::init();
    hw::Barrier1::enable();
    hw::Barrier2::enable();
    enable_irq(hw::Barrier1::irq, irq_priority_net);
    enable_irq(hw::Barrier2::irq, irq_priority_net);
    if constexpr (hw::has_barrier3) {
        hw::Barrier3::init();
        hw::Barrier3::enable();
        enable_irq(hw::Barrier3::irq, irq_priority_net);
    }
    if constexpr (hw::has_tof_bus) {
        tofs[0].found(hw::Tof1::probe());
        tofs[1].found(hw::Tof2::probe());
        tofs[2].found(hw::Tof3::probe());
        for (std::size_t i = 0; i < 3; ++i) {
            if (!tofs[i].present()) {
                RTOS_LOG_WARN("ToF %u (TOFSense at 0x%02X) not found - not addressed until a restart", static_cast<unsigned>(i + 1),
                              static_cast<unsigned>(hw::Tof1::address + i));
            }
        }
    }  // without a ToF bus the ToFs stay "not found" (status 1)
    block_detection::setup();

    hw::Spi2::init();
    (void)hw::Scale::init();
    if constexpr (hw::hx711_on_spi_block) {  // else polled in scale()
        hw::ScaleReady::init();
        enable_irq(hw::ScaleReady::irq, irq_priority_net);
        enable_irq(hw::Spi2::irq, irq_priority_net);
        hw::ScaleReady::enable();
        hw::ScaleReady::trigger();  // DOUT may be low already: the handler looks at the level
    }
    if (!hw::Pressure::init()) {
        RTOS_LOG_WARN("ADC1: calibration failed");
    }
    hw::Pressure::start_continuous();
    hw::CpuTemperature::init();
    if (!hw::Can::init()) {
        RTOS_LOG_WARN("FDCAN1: init failed");
    }

    hw::MotorPwm::init();
    hw::MotorPwm::configure_pwm<3>();
    hw::MotorPwm::configure_pwm<4>();
    hw::MotorPwm::start();

    steppers::setup(supply_up);

    hw::LedTimer::init();
    hw::LedTimer::configure_pwm<1>();
    hw::LedTimer::configure_pwm<2>();
    hw::LedTimer::enable_compare_dma<1>();
    hw::LedTimer::enable_update_dma();
    hw::configure_led_burst<hw::LedTimer>();  // DMAR -> CCR2 at each update
    hw::LedTimer::start();
    set_pixel_ready(rm::holding::ws2812_ch1_pixel);  // before the network starts: no write seen yet
    set_pixel_ready(rm::holding::ws2812_ch2_pixel);
    hw::LedStripDma::init();
    hw::LedSingleDma::init();

    roarm::setup();
    malibotti::setup();
    if constexpr (build::device_simulators) {
        weighing::setup();
        fu20::setup();
        iolink_sensor::setup();
    }
    ethercat::start();  // its own thread: releases the ESC from reset (until now it was held there)
}

void set_event_thread(Kernel::Thread& thread) noexcept { event_thread = &thread; }

void holding_written(void*, std::uint16_t start, std::uint16_t count) noexcept {
    pixel_written(strip, rm::holding::ws2812_ch1_pattern, rm::holding::ws2812_ch1_pixel, start, count);
    pixel_written(single, rm::holding::ws2812_ch2_pattern, rm::holding::ws2812_ch2_pixel, start, count);
}

void events(std::uint32_t bits) noexcept {
    const std::uint32_t start = board::CycleCounter::now();
    ++wakeups;
    if ((bits & event_stall) != 0) {
        steppers::homing_poll(kernel.now());  // the stop at once, not at the next poll
    }
    if ((bits & event_supply) != 0 && supply.present()) {
        read_supply(kernel.now());
    }
    busy(start);
}

namespace {
void cycle_work(std::uint32_t now) noexcept;
}

void cycle(std::uint32_t now) noexcept {
    const std::uint32_t start = board::CycleCounter::now();
    ++cycles;
    cycle_work(now);
    busy(start);
}

namespace {
void cycle_work(std::uint32_t now) noexcept {
    if constexpr (hw::test_rig) {
        inputs_test_rig();
        block_detection::cycle(now);
        cpu_temperature();
        steppers::cycle(now);
        roarm::cycle(now);
        malibotti::cycle(now);
        if constexpr (build::device_simulators) {
            weighing::cycle(now);  // no load cell on the test rig: signal source simulation
            fu20::cycle(now);  // before the outputs: it sets ConveyorPwm
            iolink_sensor::cycle(now);  // after the inputs: it may replace light barrier 1
        }
        plc::project::cycle();
        terminal::cycle();
        outputs_test_rig();
        health(now);
        heartbeat(now);
        pneumatics_broadcast(now);
        return;
    }
    timed(SInputs, [] { inputs(); });
    timed(SPower, [&] { power(now); });
    timed(STof1, [&] { tof<hw::Tof1>(0, now, rm::input::tof1_distance_mm, rm::input::tof1_status, rm::input::tof1_signal); });
    timed(STof2, [&] { tof<hw::Tof2>(1, now, rm::input::tof2_distance_mm, rm::input::tof2_status, rm::input::tof2_signal); });
    timed(STof3, [&] { tof<hw::Tof3>(2, now, rm::input::tof3_distance_mm, rm::input::tof3_status, rm::input::tof3_signal); });
    timed(SBlocks, [&] { block_detection::cycle(now); });
    timed(SScale, [&] { scale(now); });
    if constexpr (build::device_simulators) timed(SWeighing, [&] { weighing::cycle(now); });  // after scale(): the new HX711 average in ScaleAWeight
    timed(SCpuTemp, [] { cpu_temperature(); });
    timed(SCan, [] { can(); });
    // the bus voltage as measured above: the PD registers do not read the INA226 a second time
    timed(SPd, [] {
        boot::poll_pd_events(supply.present() ? std::optional<std::int32_t>(rm::pwr_bus_voltage_mv(registers))
                                              : std::nullopt);
    });
    timed(SSteppers, [&] { steppers::cycle(now); });
    timed(SRoarm, [&] { roarm::cycle(now); });
    timed(SMalibotti, [&] { malibotti::cycle(now); });
    if constexpr (build::device_simulators) {
        timed(SFu20, [&] { fu20::cycle(now); });  // before the outputs: it sets ConveyorPwm
        timed(SIolink, [&] { iolink_sensor::cycle(now); });
    }  // after the inputs: it may replace light barrier 1
    timed(SPlc, [] { plc::project::cycle(); });
    timed(STerminal, [] { terminal::cycle(); });
    timed(SLeds, [] { leds(); });
    timed(SOutputs, [] { outputs(); });
    timed(SHealth, [&] { health(now); });
    info_led(now);
    heartbeat(now);
    timed(SPneumatics, [&] { pneumatics_broadcast(now); });
}
}  // namespace

std::span<const std::uint8_t, 16> i2c_scan(I2cBus bus) noexcept { return scans[static_cast<std::size_t>(bus)]; }

unsigned i2c_bus_number(I2cBus bus) noexcept {
    switch (bus) {
        case I2cBus::I2c1: return 1;
        case I2cBus::Tof: return hw::i2c_tof_bus;
        case I2cBus::Supply: return hw::i2c_supply_bus;
    }
    return 0;
}

}  // namespace fcu::io

namespace fcu::io {
namespace {
/// DIAG of stepper `i` rose: latched for its homing, which the I/O thread runs at once.
void stall_from_isr(std::size_t i) noexcept {
    steppers::stall_from_isr(i);
    if (event_thread != nullptr) {
        kernel.notify_from_isr(*event_thread, event_slot, event_stall, rtos::NotifyAction::SetBits);
    }
}

/// The EXTI interrupt `Irq`: the lines of this revision that use it (STM32H563: one interrupt per
/// line, EXTI0..15 = 11..26; STM32H743: EXTI0..4 = 6..10, lines 5-9 share 23, lines 10-15 40).
template <unsigned Irq>
void exti_irq() noexcept {
    if constexpr (hw::ScaleReady::irq == Irq) {
        if (hw::ScaleReady::take()) {
            count(Source::Hx711Dout);
            hw::ScaleReady::disable();  // the data bits toggle DOUT: no edges until the reading is done
            if (!hw::Scale::start_read()) {
                hw::ScaleReady::enable();  // not ready (the software trigger with DOUT high)
            }
        }
    }
    if constexpr (hw::SupplyAlert::irq == Irq) {
        if (hw::SupplyAlert::take()) {
            count(Source::Alert);
            if (event_thread != nullptr) {
                kernel.notify_from_isr(*event_thread, event_slot, event_supply, rtos::NotifyAction::SetBits);
            }
        }
    }
    if constexpr (hw::Barrier1::irq == Irq) {
        const auto edge = hw::Barrier1::take();
        if (edge.rising || edge.falling) count(Source::Barrier1);
        if (hw::test_rig ? edge.rising : edge.falling) barrier_interrupted[0] = true;  // test rig: the button
    }
    if constexpr (hw::Barrier2::irq == Irq) {
        const auto edge = hw::Barrier2::take();
        if (edge.rising || edge.falling) count(Source::Barrier2);
        if (edge.falling) barrier_interrupted[1] = true;
    }
    if constexpr (hw::has_barrier3 && hw::Barrier3::irq == Irq) {
        const auto edge = hw::Barrier3::take();
        if (edge.rising || edge.falling) count(Source::Barrier3);
        if (edge.falling) barrier_interrupted[2] = true;
    }
    if constexpr (hw::has_stepper_diag && hw::Diag1::irq == Irq) {
        const auto edge = hw::Diag1::take();
        if (edge.rising || edge.falling) count(Source::Diag1);
        if (edge.rising) stall_from_isr(0);
    }
    if constexpr (hw::has_stepper_diag && hw::Diag2::irq == Irq) {
        const auto edge = hw::Diag2::take();
        if (edge.rising || edge.falling) count(Source::Diag2);
        if (edge.rising) stall_from_isr(1);
    }
    if constexpr (hw::has_ethercat_irq && hw::EscIrq::irq == Irq) {
        if (hw::EscIrq::take()) {
            count(Source::Esc);
            ethercat::irq_from_isr();
        }
    }
}
}  // namespace
}  // namespace fcu::io

// The EXTI vectors of the revision (FCU_EXTI_HANDLERS, its peripherals.hpp), each to exti_irq<IRQ>
// (hardware.hpp checks that every line used is among them).
#define FCU_DEFINE_EXTI_HANDLER(handler, irq) \
    extern "C" void handler() noexcept { fcu::io::exti_irq<irq>(); }
FCU_EXTI_HANDLERS(FCU_DEFINE_EXTI_HANDLER)
#undef FCU_DEFINE_EXTI_HANDLER

/// HX711: the SPI's end of transfer - the reading that the DOUT edge started.
extern "C" void SPI2_IRQHandler() noexcept {
    fcu::io::count(fcu::io::Source::Spi2);
    (void)fcu::hw::Scale::complete();
    (void)fcu::hw::ScaleReady::take();  // the edges of the data bits
    fcu::hw::ScaleReady::enable();
}

extern "C" void I2C1_EV_IRQHandler() noexcept { fcu::hw::I2c1::on_event_irq(); }
extern "C" void I2C1_ER_IRQHandler() noexcept { fcu::hw::I2c1::on_error_irq(); }
#ifdef FCU_I2C_TOF_EV_IRQ_HANDLER  // a revision with a ToF bus (hw::has_tof_bus) names its vectors
extern "C" void FCU_I2C_TOF_EV_IRQ_HANDLER() noexcept { fcu::hw::I2cTof::on_event_irq(); }
extern "C" void FCU_I2C_TOF_ER_IRQ_HANDLER() noexcept { fcu::hw::I2cTof::on_error_irq(); }
#endif
extern "C" void FCU_I2C_SUPPLY_EV_IRQ_HANDLER() noexcept { fcu::hw::I2cSupply::on_event_irq(); }
extern "C" void FCU_I2C_SUPPLY_ER_IRQ_HANDLER() noexcept { fcu::hw::I2cSupply::on_error_irq(); }

