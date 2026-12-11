// src/gpio_spi.hpp: the HX711 clocked by the SPI in software (FCU revision 3, whose SPI2 never
// clocks a frame), through rtos::devices::Hx711 as the firmware uses it: start_read() in the DOUT
// interrupt, complete() in the end-of-transfer interrupt. The pins are an HX711 model.
#include "gpio_spi.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <array>
#include <cstdint>

#include "rtos/devices/hx711.hpp"

namespace {

/// HX711 at the pins: DOUT shifts the next data bit out on each PD_SCK rising edge (MSB first,
/// 24 bits), then goes high; the pulses after the 24th select the gain. Time: one cycle per now().
struct Hx711Pins {
    static constexpr unsigned irq = 36;
    static inline std::uint32_t value = 0;  ///< 24-bit two's complement
    static inline bool sck = false, dout = false, masked = false;
    static inline int pulses = 0, unmasked_highs = 0, pended = 0;
    static inline std::uint32_t t = 0, rise = 0, longest_high = 0;

    static void reset(std::int32_t v) {
        value = static_cast<std::uint32_t>(v) & 0xFF'FFFFu;
        sck = masked = false;
        dout = false;  // a conversion is ready
        pulses = unmasked_highs = pended = 0;
        t = rise = longest_high = 0;
    }
    static void mosi(bool high) {
        if (high && !sck) {
            ++pulses;
            rise = t;
            if (!masked) ++unmasked_highs;
            dout = pulses <= 24 ? ((value >> (24 - pulses)) & 1u) != 0 : true;
        } else if (!high && sck) {
            longest_high = std::max(longest_high, t - rise);
        }
        sck = high;
    }
    static bool miso() { return dout; }
    static std::uint32_t now() { return t++; }
    static std::uint32_t mask() {
        const std::uint32_t old = masked ? 1u : 0u;
        masked = true;
        return old;
    }
    static void restore(std::uint32_t primask) { masked = primask != 0; }
    static void pend() { ++pended; }
};

constexpr std::uint32_t half_bit = 10;  // cycles
using Spi = fcu::hw::GpioSpi<Hx711Pins, half_bit>;
bool ready() noexcept { return !Hx711Pins::dout; }

template <rtos::devices::Hx711Gain Gain>
using Scale = rtos::devices::Hx711<Spi, &ready, Gain, 1>;

template <rtos::devices::Hx711Gain Gain>
std::int32_t read(std::int32_t v) {
    Hx711Pins::reset(v);
    EXPECT_TRUE(Scale<Gain>::start_read());
    EXPECT_EQ(Hx711Pins::pended, 1);  // the end-of-transfer interrupt
    const auto r = Scale<Gain>::complete();
    EXPECT_TRUE(r.has_value());
    return r.value_or(0x7FFF'FFFF);
}

TEST(GpioSpi, Hx711ReadsTheValueWithGain128) {
    for (const std::int32_t v : {0, 1, -1, 41'056, -2'147'484 / 2, 0x7F'FFFF, -0x80'0000}) {
        EXPECT_EQ(read<rtos::devices::Hx711Gain::A128>(v), v);
        EXPECT_EQ(Hx711Pins::pulses, 25);  // 24 data bits + 1: channel A, gain 128
    }
}

TEST(GpioSpi, GainSelectsTheExtraPulses) {
    EXPECT_EQ(read<rtos::devices::Hx711Gain::B32>(-5), -5);
    EXPECT_EQ(Hx711Pins::pulses, 26);
    EXPECT_EQ(read<rtos::devices::Hx711Gain::A64>(123'456), 123'456);
    EXPECT_EQ(Hx711Pins::pulses, 27);
}

TEST(GpioSpi, PdSckHighOnlyWithInterruptsMaskedAndBriefly) {
    (void)read<rtos::devices::Hx711Gain::A128>(0x55'AA55);
    EXPECT_EQ(Hx711Pins::unmasked_highs, 0);  // an interrupt could stretch the pulse: power-down after 60 us
    EXPECT_LE(Hx711Pins::longest_high, 2 * half_bit + 4);  // one bit: 1 us on the FCU
    EXPECT_FALSE(Hx711Pins::sck);                           // ends low
    EXPECT_FALSE(Hx711Pins::masked);                        // interrupts on again
}

TEST(GpioSpi, OneTransferUntilFinishTakesIt) {
    Hx711Pins::reset(7);
    const std::array<std::byte, 8> tx = rtos::devices::hx711::clock_pattern(rtos::devices::Hx711Gain::A128);
    EXPECT_TRUE(Spi::start(tx));
    EXPECT_FALSE(Spi::start(tx));  // the last one not taken yet
    std::array<std::byte, 8> rx{};
    EXPECT_TRUE(Spi::finish(rx));
    EXPECT_FALSE(Spi::finish(rx));
    EXPECT_EQ(rtos::devices::hx711::decode(rx), 7);
}

}  // namespace
