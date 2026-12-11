// The operating display (display.hpp): ST7789 on SPI4 without a frame buffer, as rto5s's display demo
// (apps/display_demo): the dashboard through a draw list rendered in bands, the menu through its line
// backend; two 4.8 KB strips, the DMA sends one while the CPU renders the next.
#include "display/display.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string_view>

#include "board/chip.hpp"
#include "board/fcu.hpp"
#include "device_ids.hh"
#include "firmware_constants.hh"
#include "hardware.hpp"
#include "network.hpp"
#include "register_map.hpp"
#include "rtos/devices/st7789.hpp"
#include "rtos/display/color.hpp"
#include "rtos/display/draw_list.hpp"
#include "rtos/display/fonts/display_symbols.hpp"
#include "rtos/display/fonts/font_sans_30.hpp"
#include "rtos/log/log.hpp"
#include "rtos/ui/button.hpp"
#include "rtos/ui/dashboard.hpp"
#include "rtos/ui/menu.hpp"
#include "rtos/ui/menu_lines.hpp"
#include "rtos/ui/network_tile.hpp"
#include "system.hpp"
#include "task_monitor.hpp"

namespace fcu::display {
namespace {

namespace ui = rtos::ui;
namespace rm = register_map;
namespace chip = board::chip;

inline constexpr std::uint8_t ui_priority = 13;  ///< below the PLC (11), above the log (14)
inline constexpr std::uint8_t irq_priority_display = 7;  ///< kernel-aware: wakes the display thread
inline constexpr std::size_t slot_lcd = 0;  ///< the display thread's notify slot: a band is out

Kernel::Thread ui_tcb;
// the band renderer and the menu's line backend render on the stack (one text line, the draw list's
// walk); measured in the task manager
alignas(8) std::array<std::byte, 4096> ui_stack;

bool light_theme = false;
std::uint16_t cpu_permille = 0;    ///< sampled by the display thread every second
unsigned memory_percent = 0;
task_monitor::LoadSample load_sample;
bool apply_theme = false;  ///< set by the menu hook, done by the display thread

// ---- the dashboard -------------------------------------------------------------------------------
struct SupplyTile final : ui::Tile {
    SupplyTile() : Tile("Supply", G_ZAP) {}
    std::size_t rows() const override { return 3; }
    void row(std::size_t i, ui::Line& l, ui::Line& v) const override {
        if (rm::pwr_status(registers) != 0) {
            l << (i == 0 ? "INA226" : "");
            v << (i == 0 ? "absent" : "");
            return;
        }
        switch (i) {
            case 0: l << "Voltage"; v << ui::fixed(rm::pwr_bus_voltage_mv(registers) / 10, 2) << " V"; break;
            case 1: l << "Current"; v << ui::fixed(rm::pwr_current_ma(registers) / 10, 2) << " A"; break;
            default: l << "Power"; v << ui::fixed(rm::pwr_power_mw(registers) / 100, 1) << " W"; break;
        }
    }
    bool alert() const override { return rm::pwr_status(registers) != 0; }
};

struct InputsTile final : ui::Tile {
    InputsTile() : Tile("Inputs", G_SIGNAL) {}
    std::size_t rows() const override { return 3; }
    void row(std::size_t i, ui::Line& l, ui::Line& v) const override {
        switch (i) {
            case 0: l << "Barrier 1"; v << (rm::lightbarrier1(registers) != 0 ? "blocked" : "free"); break;
            case 1: l << "Barrier 2"; v << (rm::lightbarrier2(registers) != 0 ? "blocked" : "free"); break;
            default: l << "Pressure"; v << rm::pressure_raw(registers); break;
        }
    }
};

struct SystemTile final : ui::Tile {
    SystemTile() : Tile("System", G_CPU) {}
    std::size_t rows() const override { return 5; }
    void row(std::size_t i, ui::Line& l, ui::Line& v) const override {
        switch (i) {
            case 0:
                l << "Firmware";
                v << FW_VERSION_MAJOR << '.' << FW_VERSION_MINOR << '.' << FW_VERSION_PATCH;
                break;
            case 1: {
                const auto s = static_cast<std::uint32_t>(kernel.now()) / 1000;
                l << "Uptime";
                v << s / 3600 << ':' << (s / 60 % 60 < 10 ? "0" : "") << s / 60 % 60 << ':' << (s % 60 < 10 ? "0" : "")
                  << s % 60;
                break;
            }
            case 2: l << "CPU"; v << ui::fixed(cpu_permille, 1) << " %"; break;
            case 3: l << "Memory"; v << memory_percent << " %"; break;
            default: l << "Chip"; v << rm::cpu_temperature_c(registers) << " \xc2\xb0" "C"; break;
        }
    }
};

ui::NetworkTile<net::Stack> network_tile{net::stack, &net::mdns_name};
SupplyTile supply_tile;
InputsTile inputs_tile;
SystemTile system_tile;
std::array<ui::Tile*, 4> tiles{&network_tile, &supply_tile, &inputs_tile, &system_tile};
ui::Dashboard dashboard{tiles};

// ---- the menu ------------------------------------------------------------------------------------
ui::BoolItem theme_item{"Light theme", light_theme, {[](void*, bool) { apply_theme = true; }, nullptr}};
std::array<ui::Item*, 1> display_items{&theme_item};
ui::Folder display_folder{"Display", display_items};
ui::InfoItem name_item{"Name", {[](void*, ui::Line& l) { l << DEVICE_HOSTNAME; }, nullptr}};
ui::InfoItem firmware_item{"Firmware", {[](void*, ui::Line& l) {
                                            l << FW_VERSION_MAJOR << '.' << FW_VERSION_MINOR << '.' << FW_VERSION_PATCH;
                                        },
                                        nullptr}};
ui::InfoItem chip_item{"Chip", {[](void*, ui::Line& l) { l << board::mcu_name; }, nullptr}};
std::array<ui::Item*, 4> top_items{&display_folder, &name_item, &firmware_item, &chip_item};
ui::Folder root{"Settings", top_items};
ui::Menu menu{root};
ui::Ui screen{dashboard, menu, {1, 1}};  // one tile per page: the large font needs the room

// ---- the ST7789 ------------------------------------------------------------------------------------
struct LcdPins {
    static void dc(bool data) noexcept { chip::gpio::write(pins::lcd_dc, data); }
    static void reset(bool active) noexcept { chip::gpio::write(pins::lcd_reset, !active); }
    static void delay_ms(std::uint32_t ms) noexcept { kernel.sleep(ms); }
};

/// Commands by polling, pixel rows by DMA; the thread sleeps until the SPI's EOT interrupt
/// (FCU_LCD_SPI_IRQ_HANDLER) says they are out.
struct LcdBus {
    static bool write(std::span<const std::byte> tx) noexcept { return hw::LcdSpi::write(tx); }
    static bool start_write(std::span<const std::byte> tx) noexcept {
        return hw::LcdSpi::start_dma_write<hw::LcdDma>(tx);
    }
    static bool wait_write() noexcept {
        if (kernel.notify_wait(slot_lcd, 50).has_value()) {  // 4.8 KB take 3 ms at 12.5 MHz
            return true;
        }
        hw::LcdSpi::abort_dma_write<hw::LcdDma>();
        return false;
    }
};
using Lcd = rtos::devices::St7789<LcdBus, LcdPins, {.width = 240, .height = 240}>;

using LcdList = rtos::display::DrawList<Lcd::width, Lcd::height, 512, 1024>;
using LcdBands = rtos::display::BandRenderer<Lcd::width, Lcd::height, 10, 320>;
using LcdLines = ui::TftMenuLines<Lcd, Lcd::width, Lcd::height, 10>;
RTOS_DMA_BUFFER LcdBands::Strip strip_a;
RTOS_DMA_BUFFER LcdBands::Strip strip_b;

const rtos::display::Font& font = rtos::display::fonts::sans_30::font;
LcdList list;
LcdBands bands{strip_a, strip_b};
LcdLines lines{strip_a, strip_b, rtos::display::fonts::sans_30::font, [](std::uint32_t ms) { kernel.sleep(ms); }};
bool in_menu = false;

constexpr std::uint32_t dark_paper = 0x0A1628, light_paper = 0xE8ECF2;

void set_theme() noexcept {
    list.target().paper = rtos::display::rgb565(light_theme ? light_paper : dark_paper);
    ui::Theme t{};
    t.background = light_theme ? light_paper : dark_paper;
    if (light_theme) {  // light background: dark text
        t.text = 0x14202E, t.label = 0x55657A, t.frame = 0xB4C0D0, t.value = 0x00806C, t.highlight = 0xE08A00;
    }
    dashboard.theme = menu.theme = t;
    menu.invalidate();
    bands.invalidate();
}

/// The draw list in bands; the rows below the title are the menu's ring, shown from its start.
bool flush() noexcept {
    if (list.overflowed()) {
        RTOS_LOG_WARN("display: draw list full");
    }
    return bands.present<Lcd>(list, {lines.line_height(), lines.ring_rows(), 0});
}

/// The menu by its lines, the dashboard by the draw list; the other one's picture is gone then.
bool show() noexcept {
    if (screen.screen() == ui::Ui::Screen::Menu) {
        if (!in_menu) {
            in_menu = true;
            menu.invalidate();
        }
        return menu.render(lines);
    }
    if (in_menu) {
        in_menu = false;
        bands.invalidate();
        if (!lines.home()) {
            return false;
        }
    }
    screen.draw(list, font);
    return flush();
}

[[nodiscard]] bool pressed() noexcept {
    return chip::gpio::read(pins::ui_button) != pins::ui_button_active_low;
}

void ui_main(void*) {
    chip::gpio::configure<hw::revision_pins>();
    hw::LcdSpi::init();
    hw::LcdDma::init();
    enable_irq(hw::LcdSpi::irq, irq_priority_display);
    set_theme();
    if (!Lcd::init(list.target().paper) || !lines.init()) {
        RTOS_LOG_ERROR("display: ST7789 init failed");
    } else {
        RTOS_LOG_INFO("display: ST7789 240 x 240 on SPI4 (UEXT J15), button on GPIO 2 (J31)");
    }
    ui::Button button;
    std::uint32_t last_refresh = 0, last_load = 0;
    (void)task_monitor::cpu_load_permille(load_sample);
    bool redraw = true;
    for (;;) {
        const auto now = static_cast<std::uint32_t>(kernel.now());
        redraw |= screen.update(button.update(pressed(), now), now);
        if (now - last_load >= 1000) {  // CPU load over the last second
            last_load = now;
            cpu_permille = task_monitor::cpu_load_permille(load_sample);
            memory_percent = task_monitor::memory_use_percent();
        }
        if (now - last_refresh >= 500) {  // live values on the dashboard
            last_refresh = now;
            redraw |= screen.screen() == ui::Ui::Screen::Dashboard;
        }
        if (apply_theme) {
            apply_theme = false;
            set_theme();
            redraw = true;
        }
        if (redraw) {
            redraw = false;
            if (!show()) {
                RTOS_LOG_WARN("display: transfer failed");
            }
        }
        kernel.sleep(10);
    }
}

}  // namespace

void start() noexcept {
    task_monitor::spawn(ui_tcb, {.name = "ui", .entry = &ui_main, .stack = ui_stack, .priority = ui_priority});
}

extern "C" void FCU_LCD_SPI_IRQ_HANDLER() noexcept {
    if (hw::LcdSpi::finish_dma_write()) {
        kernel.notify_from_isr(ui_tcb, slot_lcd, 1, rtos::NotifyAction::SetBits);
    }
}

}  // namespace fcu::display
