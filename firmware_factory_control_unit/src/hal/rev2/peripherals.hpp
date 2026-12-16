// Peripherals of FCU revision 2 (STM32H563), every configuration a compile-time value:
//
//   ToF bus     I2C2 (ToF 1..3 TOFSense-F2 Mini (0x09..0x0B))                     100 kHz
//   supply bus  I2C4 (INA226)                                          100 kHz
//   servo bus   UART7 (Feetech servos of the RoArm-M3)                1 Mbit/s
//   DMA         GPDMA1 channels 2-5 (LED strip, single LED, steppers 1/2)
//   ADC1        pressure sensor (INP18, 12 bits); CPU temperature: the DTS
//   USB-PD      CH224K (20 V by CFG1): nothing for the MCU to do
#pragma once

#include <array>
#include <cstdint>
#include <string_view>

#include "hal_types.hpp"
#include "mcu.h"
#include "pins.hpp"

// Interrupt vectors of the firmware's handlers (names: the chip's vector table).
#define FCU_I2C_TOF_EV_IRQ_HANDLER I2C2_EV_IRQHandler
#define FCU_I2C_TOF_ER_IRQ_HANDLER I2C2_ER_IRQHandler
#define FCU_I2C_SUPPLY_EV_IRQ_HANDLER I2C4_EV_IRQHandler
#define FCU_I2C_SUPPLY_ER_IRQ_HANDLER I2C4_ER_IRQHandler
#define FCU_STEPPER1_DMA_IRQ_HANDLER GPDMA1_CH4_IRQHandler
#define FCU_STEPPER2_DMA_IRQ_HANDLER GPDMA1_CH5_IRQHandler
#define FCU_SERVO_UART_IRQ_HANDLER UART7_IRQHandler
/// The EXTI vectors the firmware's lines use, with their IRQ numbers (one vector per line on the
/// H563: EXTIn = IRQ 11 + n). hardware.hpp checks that every line used has its vector here.
#define FCU_EXTI_HANDLERS(X) \
    X(EXTI0_IRQHandler, 11)  /* DIAG 2 (PE0) */ \
    X(EXTI2_IRQHandler, 13)  /* HX711 DOUT (PC2) */ \
    X(EXTI6_IRQHandler, 17)  /* DIAG 1 (PD6) */ \
    X(EXTI7_IRQHandler, 18)  /* light barrier 1 (PC7) */ \
    X(EXTI8_IRQHandler, 19)  /* light barrier 2 (PC8) */ \
    X(EXTI9_IRQHandler, 20)  /* INA226 ALERT (PC9) */

namespace fcu::hw {

// ---- buses ------------------------------------------------------------------------------------
inline constexpr unsigned i2c_tof_bus = 2, i2c_supply_bus = 4;  ///< the buses' numbers (logs, terminal)
using I2c1 = chip::I2cMaster<chip::I2cId::I2c1, {.kernel_hz = clocks.pclk1_hz(), .cpu_hz = board::sysclk_hz}, I2cWait<1>>;
using I2cTof = chip::I2cMaster<chip::I2cId::I2c2, {.kernel_hz = clocks.pclk1_hz(), .cpu_hz = board::sysclk_hz}, I2cWait<2>>;
using I2cSupply = chip::I2cMaster<chip::I2cId::I2c4, {.kernel_hz = clocks.pclk3_hz(), .cpu_hz = board::sysclk_hz}, I2cWait<4>>;
using ServoUart = chip::BufferedUart<chip::UsartId::Uart7, {.kernel_hz = clocks.pclk1_hz(), .baud = 1'000'000}, 256, 256>;

// ---- analog -----------------------------------------------------------------------------------
using Pressure = chip::Adc<chip::AdcId::Adc1, {.kernel_hz = clocks.hclk_hz(), .cpu_hz = board::sysclk_hz, .channel = 18,
                                               .sample = chip::AdcSample::Cycles2_5}>;
inline constexpr unsigned pressure_shift = 0;  ///< 12-bit conversions already
using CpuTemperature = chip::Dts<{.pclk_hz = clocks.pclk1_hz()}>;

// ---- DMA: GPDMA1 channels 2-5; memory items of 16 bits widened to the 32-bit ARR ---------------
using LedStripDma = chip::DmaChannel<{.channel = 2, .request = chip::DmaRequest::Tim15Ch1,
                                      .direction = chip::DmaDirection::MemoryToPeripheral, .memory_bytes = 2,
                                      .peripheral_bytes = 2}>;
using LedSingleDma = chip::DmaChannel<{.channel = 3, .request = chip::DmaRequest::Tim15Up,
                                       .direction = chip::DmaDirection::MemoryToPeripheral, .memory_bytes = 2,
                                       .peripheral_bytes = 2}>;
using Stepper1Dma = chip::DmaChannel<{.channel = 4, .request = chip::DmaRequest::Tim2Up,
                                      .direction = chip::DmaDirection::MemoryToPeripheral, .memory_bytes = 2,
                                      .peripheral_bytes = 4, .priority = 3}>;
using Stepper2Dma = chip::DmaChannel<{.channel = 5, .request = chip::DmaRequest::Tim3Up,
                                      .direction = chip::DmaDirection::MemoryToPeripheral, .memory_bytes = 2,
                                      .peripheral_bytes = 4, .priority = 3}>;
/// TIM15 (`LedTimer`): DMAR -> CCR2 at each update (DCR: base CCR2, one transfer, update source).
template <class LedTimer>
void configure_led_burst() noexcept {
    LedTimer::configure_dma_burst(0x38, 1, 1);
}
/// The STM32H563 has no PC2_C/PC3_C analog switches.
inline void close_analog_switches() noexcept {}

/// A real FCU, not the NUCLEO-H563ZI test rig (src/hal/nucleoH563).
inline constexpr bool test_rig = false;
/// ToF 1..3 on the ToF bus (I2cTof).
inline constexpr bool has_tof_bus = true;
/// No display on this revision (revision 3: the ST7789 on J15, src/features/display).
inline constexpr bool has_display = false;

// ---- watchdog: none yet on the STM32H563 (no IWDG binding in rto5s) --------------------------
inline constexpr bool has_watchdog = false;
struct Watchdog {
    static void start() noexcept {}
    static void kick() noexcept {}
    struct Registers {
        static constexpr std::uint32_t earliest_ms() noexcept { return 0; }
    };
    static constexpr Registers registers{};  ///< as the IWDG binding's (main.cpp logs the timeout)
};
inline void watchdog_freeze_in_debug() noexcept {}
/// HX711 on the SPI2 block (false: clocked in software, gpio_spi.hpp).
inline constexpr bool hx711_on_spi_block = true;

// ---- USB Power Delivery -------------------------------------------------------------------------
/// The CH224K negotiates alone; the firmware sees the result on the INA226 only.
inline constexpr bool mcu_power_delivery = false;
inline constexpr std::string_view pd_controller = "CH224K";
/// The CH224K has no I2C: the firmware sees the result on the INA226 only.
inline constexpr bool pd_status_over_i2c = false;

// ---- what only this revision adds to the resource checks (hardware.hpp) ----------------------------
inline constexpr std::array<std::uintptr_t, 0> revision_timers{};
inline constexpr std::array<unsigned, 0> revision_dma_channels{};
inline constexpr std::array<std::uintptr_t, 0> revision_uarts{};
inline constexpr std::array<chip::gpio::PinConfig, 0> revision_pins{};
/// Every pin the board package configures.
inline constexpr auto board_package_pins = hal::join(board::pins::base, board::pins::ethernet, board::pins::sdcard);

}  // namespace fcu::hw
