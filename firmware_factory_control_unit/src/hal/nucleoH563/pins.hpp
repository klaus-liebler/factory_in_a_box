// I/O pins of the NUCLEO-H563ZI test rig (UM3115, MB1404): revision 1's pin map on the same chip in the
// LQFP144, with what the Nucleo has on board instead of the plant:
//
//   valve 1 .. 3     LD1 green (PB0), LD2 yellow (PF4), LD3 red (PG4) - active high: valve open = LED on
//   light barrier 1  user button B1 (PC13, pressed = high, the board's own pull-down): pressed = the beam
//                    interrupted (an object in front of the barrier)
//
// Every other process value exists (registers, PLC, web UI) but touches no hardware: hw::test_rig
// (peripherals.hpp) keeps the I/O cycle away from the sensors and buses (io.cpp). Their pins are revision
// 1's, inputs pulled to their rest level, so that nothing on the Nucleo's headers floats. Not here:
// EtherCAT (revision 1 has the LAN9253 on PB0/PC13, the Nucleo's LD1 and B1), the vacuum, a PHY reset.
//
// Console, LED_INFO (PE15, unconnected on the Nucleo), Ethernet (PG11/PG13 for TX_EN/TXD0) and the SD
// pins belong to the board package (rto5s boards/fcu, revision 0).
#pragma once

#include <array>
#include <optional>

#include "hal_types.hpp"

namespace fcu::pins {

// ---- pneumatics: the user LEDs ---------------------------------------------------------------------
inline constexpr Pin valve1{GpioPort::B, 0};  ///< LD1 green
inline constexpr Pin valve2{GpioPort::F, 4};  ///< LD2 yellow
inline constexpr Pin valve3{GpioPort::G, 4};  ///< LD3 red
inline constexpr std::optional<Pin> vacuum_valve = std::nullopt;
inline constexpr std::optional<Pin> vacuum_pump = std::nullopt;
inline constexpr Pin pressure_sensor{GpioPort::A, 4};  ///< ADC1 INP18 (not read on the test rig)

// ---- light barriers --------------------------------------------------------------------------------
inline constexpr Pin light_barrier1{GpioPort::C, 13};  ///< user button B1, active high (io.cpp: test rig)
inline constexpr Pin light_barrier2{GpioPort::C, 7};   ///< nothing attached: pulled up = not interrupted
inline constexpr std::optional<Pin> light_barrier3 = Pin{GpioPort::C, 8};

// ---- motors (the timers run, nothing is attached) -----------------------------------------------------
inline constexpr Pin conveyor_pwm{GpioPort::D, 14};    ///< TIM4_CH3
inline constexpr Pin compressor_pwm{GpioPort::D, 15};  ///< TIM4_CH4
inline constexpr Pin stepper1_step{GpioPort::A, 15};   ///< TIM2_CH1
inline constexpr Pin stepper1_dir{GpioPort::D, 6};
inline constexpr Pin stepper2_step{GpioPort::B, 4};    ///< TIM3_CH1
inline constexpr Pin stepper2_dir{GpioPort::D, 7};
inline constexpr Pin stepper_enable{GpioPort::B, 7};   ///< TMC2209 EN, active low
inline constexpr std::optional<Pin> stepper1_diag = std::nullopt;
inline constexpr std::optional<Pin> stepper2_diag = std::nullopt;
inline constexpr Pin stepper_rx{GpioPort::B, 5};       ///< UART5
inline constexpr Pin stepper_tx{GpioPort::B, 6};
inline constexpr Pin robot_rx{GpioPort::E, 7};         ///< UART7 (RoArm-M3 servo bus)
inline constexpr Pin robot_tx{GpioPort::E, 8};

// ---- sensors (not read on the test rig) ------------------------------------------------------------
inline constexpr Pin i2c1_scl{GpioPort::B, 8}, i2c1_sda{GpioPort::B, 9};
inline constexpr Pin i2c_tof_scl{GpioPort::B, 10}, i2c_tof_sda{GpioPort::B, 12};
inline constexpr Pin i2c_supply_scl{GpioPort::D, 12}, i2c_supply_sda{GpioPort::D, 13};
inline constexpr Pin hx711_dout{GpioPort::C, 2};
inline constexpr Pin hx711_clock{GpioPort::C, 3};
inline constexpr Pin tof1_irq{GpioPort::C, 15};  ///< OSC32_OUT on the Nucleo: an input only
inline constexpr Pin tof2_irq{GpioPort::H, 1};
inline constexpr Pin tof3_irq{GpioPort::A, 3};
inline constexpr Pin color_irq{GpioPort::H, 0};  ///< OSC_IN (the ST-LINK's MCO) on the Nucleo: an input only
inline constexpr Pin current_alert{GpioPort::D, 4};
inline constexpr std::optional<Pin> power_good = std::nullopt;
inline constexpr bool power_good_active_low = true;

// ---- other -----------------------------------------------------------------------------------------
inline constexpr Pin ws2812_1{GpioPort::E, 5};  ///< TIM15_CH1
inline constexpr Pin ws2812_2{GpioPort::E, 6};  ///< TIM15_CH2
inline constexpr Pin can_rx{GpioPort::D, 0}, can_tx{GpioPort::D, 1};  ///< FDCAN1
inline constexpr Pin usb_vsense{GpioPort::C, 0};  ///< revision 1's pin, not connected on the Nucleo
/// The Nucleo senses CN13's VBUS through a 1:7.61 divider on PA4 (ADC1 INP18, UM3115; ST's BSP
/// stm32h5xx_nucleo_usbpd_pwr.c): ~0.66 V at 5 V, never a logic high. network.cpp takes VBUS as present.
inline constexpr bool usb_vbus_sensed = false;
inline constexpr Pin usb_pd_cc1{GpioPort::B, 13}, usb_pd_cc2{GpioPort::B, 14};  ///< UCPD1, unused
/// No ESC: never configured or driven (PC14 is OSC32_IN on the Nucleo); named for the shared code only.
inline constexpr Pin ethercat_reset{GpioPort::C, 14};
inline constexpr std::optional<Pin> uext_cs = std::nullopt;
inline constexpr std::optional<EthercatPins> ethercat = std::nullopt;
inline constexpr bool ethercat_irq_wired = false;
inline constexpr bool ethercat_run_led = false;
inline constexpr bool ethercat_err_led = false;
inline constexpr std::optional<Pin> gpio1 = std::nullopt;
inline constexpr std::optional<Pin> gpio2 = std::nullopt;

/// The supply bus before the supply check (the test rig skips the check: no INA226), pulled up so that
/// the bus is idle.
inline constexpr auto supply_pins = std::array{
    gpio::alternate(i2c_supply_scl, S::I2C4_SCL, gpio::Speed::Low, gpio::Pull::Up, /*open_drain*/ true),
    gpio::alternate(i2c_supply_sda, S::I2C4_SDA, gpio::Speed::Low, gpio::Pull::Up, true),
    gpio::input(current_alert, gpio::Pull::Up),
};

/// The LEDs (off) and the button; the rest at its rest level: outputs inactive, inputs and buses pulled.
inline constexpr auto io_pins = std::array{
    gpio::output(valve1), gpio::output(valve2), gpio::output(valve3),
    gpio::input(light_barrier1),  // B1 has its own pull-down
    gpio::input(light_barrier2, gpio::Pull::Up), gpio::input(*light_barrier3, gpio::Pull::Up),
    gpio::alternate(conveyor_pwm, S::TIM4_CH3, gpio::Speed::Low), gpio::alternate(compressor_pwm, S::TIM4_CH4, gpio::Speed::Low),
    gpio::analog(pressure_sensor, S::ADC1_INP18),
    gpio::alternate(stepper1_step, S::TIM2_CH1, gpio::Speed::Medium), gpio::output(stepper1_dir),
    gpio::alternate(stepper2_step, S::TIM3_CH1, gpio::Speed::Medium), gpio::output(stepper2_dir),
    gpio::output(stepper_enable, /*high = disabled*/ true),
    gpio::alternate(stepper_rx, S::UART5_RX, gpio::Speed::Low, gpio::Pull::Up), gpio::alternate(stepper_tx, S::UART5_TX, gpio::Speed::Low),
    gpio::alternate(robot_rx, S::UART7_RX, gpio::Speed::Low, gpio::Pull::Up), gpio::alternate(robot_tx, S::UART7_TX, gpio::Speed::Low),
    gpio::alternate(i2c1_scl, S::I2C1_SCL, gpio::Speed::Low, gpio::Pull::Up, true),
    gpio::alternate(i2c1_sda, S::I2C1_SDA, gpio::Speed::Low, gpio::Pull::Up, true),
    gpio::alternate(i2c_tof_scl, S::I2C2_SCL, gpio::Speed::Low, gpio::Pull::Up, true),
    gpio::alternate(i2c_tof_sda, S::I2C2_SDA, gpio::Speed::Low, gpio::Pull::Up, true),
    gpio::alternate(hx711_dout, S::SPI2_MISO, gpio::Speed::Low, gpio::Pull::Up), gpio::alternate(hx711_clock, S::SPI2_MOSI, gpio::Speed::Low),
    gpio::input(tof1_irq, gpio::Pull::Up), gpio::input(tof2_irq), gpio::input(tof3_irq, gpio::Pull::Up),
    gpio::input(color_irq),
    gpio::alternate(ws2812_1, S::TIM15_CH1, gpio::Speed::Medium), gpio::alternate(ws2812_2, S::TIM15_CH2, gpio::Speed::Medium),
    gpio::alternate(can_rx, S::FDCAN1_RX, gpio::Speed::Low, gpio::Pull::Up), gpio::alternate(can_tx, S::FDCAN1_TX, gpio::Speed::Low),
    gpio::input(usb_vsense),
};

}  // namespace fcu::pins
