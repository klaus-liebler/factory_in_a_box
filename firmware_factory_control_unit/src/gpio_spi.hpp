// An SPI master in software for the HX711 (rtos::devices::Hx711): MOSI and MISO as plain GPIOs,
// the same interface as chip::SpiMaster (init, write, transfer, start, finish, irq, fifo_frames).
//
// Why: on FCU revision 3 (STM32H743VIT6, rev V) SPI2 never clocks a frame. With TSIZE > 0 the
// master sits at CSTART = 1 without EOT and its RxFIFO stays empty, from the first transfer on;
// found on 11.12.2026 with the registers written by the debugger - after an RCC reset of SPI2,
// with the kernel clock from pll1_q or HSI, bus rates of 781 kHz .. 25 MHz, SPI4's working
// configuration and an SCK pin mapped. SPI4 (display) works with the same driver. PC2/PC3 reach
// no other SPI, so the HX711 is clocked here instead.
//
// Mode 0, MSB first: each bit puts MOSI out, waits half a bit, samples MISO, waits the other half -
// the sampling instants of the hardware master, so hx711::decode() reads the same bits. MOSI high
// is PD_SCK high: from the bit that sets it until the one that clears it all interrupts are masked
// (PRIMASK), so no interrupt can stretch a pulse past the HX711's 60 us power-down; while MOSI is
// low interrupts run. At 1 us per bit, 0x55 bytes mask interrupts for 1 us at a time.
//
// start() runs the whole transfer at once (64 bits: about 70 us in the caller, the DOUT interrupt)
// and pends the end-of-transfer interrupt, so its handler runs as with the hardware SPI and
// finish() hands over the received bytes.
//
// `Io` (hardware.hpp GpioSpiPins; a model in tests/host/gpio_spi_test.cpp):
//   static void mosi(bool high);  static bool miso();  static std::uint32_t now();   // CPU cycles
//   static std::uint32_t mask();  static void restore(std::uint32_t);                // PRIMASK
//   static void pend();           static constexpr unsigned irq;                     // end of transfer
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace fcu::hw {

template <class Io, std::uint32_t HalfBitCycles>
class GpioSpi {
public:
    static constexpr unsigned irq = Io::irq;       ///< pended by start(): the end of a transfer
    static constexpr std::size_t fifo_frames = 8;  ///< start() takes up to 8 bytes (the HX711's transfer)

    /// MOSI low.
    static void init() noexcept { Io::mosi(false); }

    /// Full duplex: send `tx`, receive as many frames into `rx`.
    static bool transfer(std::span<const std::byte> tx, std::span<std::byte> rx, std::uint32_t = 0) noexcept {
        if (tx.size() != rx.size()) return false;
        shift(tx, rx.data());
        return true;
    }

    /// Send only.
    static bool write(std::span<const std::byte> tx, std::uint32_t = 0) noexcept {
        shift(tx, nullptr);
        return true;
    }

    /// The whole transfer now, then the end-of-transfer interrupt pended. False if the last one
    /// was not taken by finish() yet or `tx` is too long.
    static bool start(std::span<const std::byte> tx) noexcept {
        if (tx.empty() || tx.size() > fifo_frames || size_ != 0) return false;
        shift(tx, rx_.data());
        size_ = tx.size();
        Io::pend();
        return true;
    }

    /// In the end-of-transfer handler: the received frames of start()'s transfer; false if none.
    static bool finish(std::span<std::byte> rx) noexcept {
        if (size_ == 0) return false;
        for (std::size_t i = 0; i < rx.size(); ++i) rx[i] = i < size_ ? rx_[i] : std::byte{0xFF};
        size_ = 0;
        return true;
    }

private:
    static void wait(std::uint32_t from, std::uint32_t cycles) noexcept {
        while (Io::now() - from < cycles) {
        }
    }

    static void shift(std::span<const std::byte> tx, std::byte* rx) noexcept {
        bool masked = false;
        std::uint32_t primask = 0;
        for (std::size_t i = 0; i < tx.size(); ++i) {
            const auto out = std::to_integer<std::uint32_t>(tx[i]);
            std::uint32_t in = 0;
            for (int bit = 7; bit >= 0; --bit) {
                const bool high = ((out >> bit) & 1u) != 0;
                if (high && !masked) {
                    primask = Io::mask();
                    masked = true;
                }
                Io::mosi(high);
                if (!high && masked) {
                    Io::restore(primask);
                    masked = false;
                }
                const std::uint32_t t = Io::now();
                wait(t, HalfBitCycles);
                in = (in << 1) | (Io::miso() ? 1u : 0u);
                wait(t, 2 * HalfBitCycles);
            }
            if (rx != nullptr) rx[i] = static_cast<std::byte>(in);
        }
        Io::mosi(false);
        if (masked) Io::restore(primask);
    }

    static inline std::array<std::byte, fifo_frames> rx_{};
    static inline volatile std::size_t size_ = 0;
};

}  // namespace fcu::hw
