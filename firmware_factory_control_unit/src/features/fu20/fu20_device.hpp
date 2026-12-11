// FU-20 Lehrumrichter: das Registerabbild des Geräts (Block 300..399, schema/register_map/VfdConveyor*.cs, VfdCompressor*.cs)
// über dem Umrichtermodell (drive_model.hpp). Header only und ohne Hardware, damit die Host-Tests
// (tests/host/fu20_device_test.cpp) es direkt prüfen; fu20.cpp verbindet es mit der Registerbank und
// stellt daraus ConveyorPwm.
//
// Wie am realen Gerät am Feldbus:
// - Prozessdaten: Steuerwort STW1 und Hauptsollwert HSW (4000 hex = P2000) schreiben, Zustandswort ZSW1
//   und Hauptistwert HIW lesen.
// - Parameter: jeder P-Parameter ist ein Holding-Register mit fester Skalierung (z. B. P1120 in 0,01 s),
//   die Istwerte (r-Parameter) sind Input-Register. Ein unzulässiger Wert (Bereich, Auswahlliste,
//   "nur bei P0010 = 1", "nur im Stillstand") wird nicht übernommen: die Firmware schreibt den gültigen
//   Wert zurück und meldet den Grund in VfdConveyorParamError.
// - Bedienfeld: die Tasten kommen als Befehle in VfdConveyorBopCmd (die Menüführung der Anzeige läuft im
//   Web-Workspace, jede Wirkung hier).
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <span>

#include "fu20/drive_model.hpp"

namespace fcu::fu20 {

/// Lage der Register relativ zum Blockanfang (Holding und Input jeweils ab 300).
namespace hold {
inline constexpr std::size_t enable = 0;        ///< 0: ConveyorPwm frei, 1: FU-20 stellt das Band
inline constexpr std::size_t stw1 = 1;          ///< Steuerwort (P0700 = 5)
inline constexpr std::size_t hsw = 2;           ///< Hauptsollwert (P1000 = 5), 4000 hex = P2000
inline constexpr std::size_t bop_cmd = 3;       ///< Taste am Bedienfeld (BopCommand), Antwort 0 / -1
inline constexpr std::size_t di = 4;            ///< simulierte Digitaleingänge DI1..DI4 (Bit 0..3)
inline constexpr std::size_t ai1 = 5;           ///< simulierter Analogeingang, 0,01 V (0..1000)
inline constexpr std::size_t load_torque = 6;   ///< Lastmoment in % des Nennmoments
inline constexpr std::size_t load_inertia = 7;  ///< Schwungmasse der Last, 0,1-fache Motorträgheit
inline constexpr std::size_t mains = 8;         ///< Netz 1 = da, 0 = weg (F3)
inline constexpr std::size_t pwm_at_rated = 9;  ///< Tastgrad des Bands bei Nenndrehzahl, Promille
inline constexpr std::size_t params = 10;       ///< P0003 ... (param_table, ein Register je Parameter)
inline constexpr std::size_t conn_macro = 60;   ///< Verschaltungsmakro Cn anwenden, Antwort 0 / -1
inline constexpr std::size_t app_macro = 61;    ///< Anwendungsmakro AP anwenden, Antwort 0 / -1
inline constexpr std::size_t count = 62;
}  // namespace hold

namespace input {
inline constexpr std::size_t zsw1 = 0;         ///< Zustandswort r0052
inline constexpr std::size_t hiw = 1;          ///< Hauptistwert (normiert wie HSW)
inline constexpr std::size_t state = 2;        ///< Bit 0..1 Betriebsart (0 AUTO, 1 HAND, 2 JOG), 2..3 AUS-Art, 4..5 Quelle, 8 Impulse
inline constexpr std::size_t fault = 3;        ///< aktive Störung (F-Nummer, 0 = keine)
inline constexpr std::size_t warning = 4;      ///< aktive Warnung (A-Nummer, die erste), 0 = keine
inline constexpr std::size_t warning_bits = 5; ///< Bit 0 A501, 1 A502, 2 A511, 3 A541
inline constexpr std::size_t last_fault = 6;   ///< r0947
inline constexpr std::size_t r0020 = 7;        ///< Sollwert vor Hochlaufgeber, 0,01 Hz
inline constexpr std::size_t r0021 = 8;        ///< Istfrequenz, 0,01 Hz
inline constexpr std::size_t r0022 = 9;        ///< Drehzahl, 1/min
inline constexpr std::size_t r0025 = 10;       ///< Ausgangsspannung, V
inline constexpr std::size_t r0026 = 11;       ///< Zwischenkreisspannung, V
inline constexpr std::size_t r0027 = 12;       ///< Ausgangsstrom, 0,01 A
inline constexpr std::size_t r0031 = 13;       ///< Drehmoment, 0,01 Nm
inline constexpr std::size_t r0032 = 14;       ///< Wirkleistung, W
inline constexpr std::size_t r0034 = 15;       ///< Motorauslastung I²t, %
inline constexpr std::size_t ident = 16;       ///< Restzeit der Motordatenidentifikation, 0,1 s
inline constexpr std::size_t param_error = 17; ///< letzter abgelehnter Parameterzugriff (ParamError)
inline constexpr std::size_t param_error_par = 18;  ///< ... und welcher Parameter (z. B. 1120)
inline constexpr std::size_t count = 19;
}  // namespace input

/// Tasten des Bedienfelds (VfdConveyorBopCmd). Die Firmware antwortet mit 0 (ausgeführt) oder -1 (abgelehnt).
enum class BopCommand : std::int16_t {
    None = 0,
    On = 1,          ///< I: EIN (nur Befehlsquelle Bedienfeld)
    Off1 = 2,        ///< O: AUS1 (wirkt immer)
    Off2 = 3,        ///< O doppelt / lang: AUS2, Austrudeln (wirkt immer)
    JogPressed = 4,  ///< JOG: Taste gedrückt; muss alle <= 500 ms wiederholt werden, sonst gilt sie als los
    JogReleased = 5,
    Reverse = 6,     ///< ▲+▼: Drehrichtung umkehren
    Acknowledge = 7, ///< OK: Störung quittieren
    CycleMode = 8,   ///< M+OK: HAND -> JOG -> AUTO
    MopUp = 9,       ///< ▲ im Statusbild: P1040 + 0,1 Hz
    MopDown = 10,
    MopUpFast = 11,  ///< ▲ gehalten: + 1 Hz
    MopDownFast = 12,
    LeaveSetup = 13, ///< Setup-Menü ohne Abschluss verlassen (P0010 = 1 -> 0)
};

/// Warum ein Parameter nicht übernommen wurde (VfdConveyorParamError).
enum class ParamError : std::uint16_t {
    None = 0,
    Range = 1,          ///< außerhalb min..max
    NotInList = 2,      ///< kein zulässiger Auswahlwert
    NeedsSetup = 3,     ///< nur bei P0010 = 1 änderbar
    NeedsStandstill = 4,///< nur im Stillstand änderbar
    NoEffect = 5,       ///< P0970 ohne P0010 = 30, P3900 ohne P0010 = 1
};

/// Ein P-Parameter: Nummer, Register (relativ zu hold::params), Skalierung, Grenzen, Auswahlliste.
struct ParamDef {
    std::uint16_t number;
    std::uint8_t decimals;  ///< Registerwert = Wert * 10^decimals
    bool is_signed;
    float min, max;
    bool offline;  ///< nur bei P0010 = 1 und im Stillstand (Motordaten)
    std::array<std::int16_t, 8> list;  ///< zulässige Werte; list[0] == -1: keine Liste
    float Params::* f = nullptr;
    std::uint16_t Params::* u = nullptr;
    int di = -1;  ///< P0701..P0704: Index in Params::P070x
};

namespace detail {
inline constexpr std::array<std::int16_t, 8> any{-1, -1, -1, -1, -1, -1, -1, -1};
constexpr std::array<std::int16_t, 8> one_of(std::initializer_list<std::int16_t> v) {
    std::array<std::int16_t, 8> a{-2, -2, -2, -2, -2, -2, -2, -2};  // -2: frei
    std::size_t i = 0;
    for (const auto x : v) a[i++] = x;
    return a;
}
constexpr ParamDef pf(std::uint16_t n, std::uint8_t dec, bool sig, float mn, float mx, bool off, float Params::* m) {
    return {n, dec, sig, mn, mx, off, any, m, nullptr, -1};
}
constexpr ParamDef pu(std::uint16_t n, float mn, float mx, std::array<std::int16_t, 8> l, std::uint16_t Params::* m, bool off = false) {
    return {n, 0, false, mn, mx, off, l, nullptr, m, -1};
}
constexpr ParamDef pdi(std::uint16_t n, int k) {
    return {n, 0, false, 0, 99, false, one_of({0, 1, 9, 10, 12, 15}), nullptr, nullptr, k};
}
}  // namespace detail

/// Die Parameter in Registerreihenfolge: hold::params + Index (schema/register_map/VfdConveyorParam.cs).
/// Signierte Frequenzen (P1040, P1001..P1003) als int16 in 0,01 Hz, deshalb ±320 Hz statt ±550 Hz.
inline constexpr std::array<ParamDef, 40> param_table{{
    detail::pu(3, 1, 3, detail::one_of({1, 2, 3}), &Params::P0003),
    detail::pu(5, 21, 27, detail::one_of({21, 22, 25, 26, 27}), &Params::P0005),
    detail::pu(10, 0, 30, detail::one_of({0, 1, 30}), &Params::P0010),
    detail::pu(100, 0, 2, detail::one_of({0, 1, 2}), &Params::P0100, true),
    detail::pu(970, 0, 1, detail::one_of({0, 1}), &Params::P0970),
    detail::pu(3900, 0, 3, detail::one_of({0, 1, 3}), &Params::P3900, true),
    detail::pf(304, 0, false, 10, 2000, true, &Params::P0304),
    detail::pf(305, 2, false, 0.01f, 600, true, &Params::P0305),
    detail::pf(307, 2, false, 0.01f, 600, true, &Params::P0307),
    detail::pf(308, 3, false, 0, 1, true, &Params::P0308),
    detail::pf(309, 1, false, 0, 99.9f, true, &Params::P0309),
    detail::pf(310, 2, false, 12, 550, true, &Params::P0310),
    detail::pf(311, 0, false, 0, 40000, true, &Params::P0311),
    detail::pu(335, 0, 1, detail::one_of({0, 1}), &Params::P0335),
    detail::pf(640, 1, false, 10, 400, false, &Params::P0640),
    detail::pu(1900, 0, 2, detail::one_of({0, 2}), &Params::P1900),
    detail::pu(700, 0, 5, detail::one_of({1, 2, 5}), &Params::P0700),
    detail::pu(1000, 0, 7, detail::one_of({1, 2, 3, 5}), &Params::P1000),
    detail::pf(1040, 2, true, -320, 320, false, &Params::P1040),
    detail::pu(1031, 0, 1, detail::one_of({0, 1}), &Params::P1031),
    detail::pf(1001, 2, true, -320, 320, false, &Params::P1001),
    detail::pf(1002, 2, true, -320, 320, false, &Params::P1002),
    detail::pf(1003, 2, true, -320, 320, false, &Params::P1003),
    detail::pf(1058, 2, false, 0, 550, false, &Params::P1058),
    detail::pf(1060, 2, false, 0, 650, false, &Params::P1060),
    detail::pf(1080, 2, false, 0, 550, false, &Params::P1080),
    detail::pf(1082, 2, false, 0, 550, false, &Params::P1082),
    detail::pf(2000, 2, false, 1, 550, false, &Params::P2000),
    detail::pu(1110, 0, 1, detail::one_of({0, 1}), &Params::P1110),
    detail::pf(1120, 2, false, 0, 650, false, &Params::P1120),
    detail::pf(1121, 2, false, 0, 650, false, &Params::P1121),
    detail::pf(1130, 2, false, 0, 40, false, &Params::P1130),
    detail::pf(1135, 2, false, 0, 650, false, &Params::P1135),
    detail::pu(1300, 0, 20, detail::one_of({0, 2, 20}), &Params::P1300),
    detail::pf(1310, 1, false, 0, 250, false, &Params::P1310),
    detail::pf(1312, 1, false, 0, 250, false, &Params::P1312),
    detail::pu(1800, 2, 16, detail::any, &Params::P1800),
    detail::pu(1240, 0, 1, detail::one_of({0, 1}), &Params::P1240),
    detail::pdi(701, 0),
    detail::pdi(702, 1),
}};
/// P0703, P0704, P0731 folgen param_table (Register 310..352).
inline constexpr std::array<ParamDef, 3> param_table_tail{{
    detail::pdi(703, 2),
    detail::pdi(704, 3),
    detail::pu(731, 0, 3, detail::one_of({0, 1, 2, 3}), &Params::P0731),
}};
inline constexpr std::size_t param_count = param_table.size() + param_table_tail.size();
static_assert(hold::params + param_count <= hold::conn_macro);

constexpr const ParamDef& param_def(std::size_t i) noexcept {
    return i < param_table.size() ? param_table[i] : param_table_tail[i - param_table.size()];
}

/// Die Parameter, wie sie im Flash liegen (NVS-Schlüssel "fu20.params", fu20.cpp): die Registerwerte in
/// Registerreihenfolge und eine Kennung der Tabelle. Ändert eine neue Firmware die Tabelle (andere
/// Parameter, Reihenfolge oder Skalierung), passt die Kennung nicht mehr: die gespeicherten Werte
/// werden verworfen statt falsch zugeordnet (eine andere Parameterzahl verwirft schon die NVS).
struct StoredParams {
    std::uint16_t layout = 0;  ///< 0: nichts gespeichert
    std::array<std::uint16_t, param_count> values{};
    friend constexpr bool operator==(const StoredParams&, const StoredParams&) = default;
};

/// Kennung der Parametertabelle: FNV-1a über Nummer, Nachkommastellen und Vorzeichen, nie 0.
consteval std::uint16_t params_layout() {
    std::uint32_t h = 2166136261u;
    const auto mix = [&h](std::uint32_t byte) { h = (h ^ (byte & 0xFFu)) * 16777619u; };
    for (std::size_t i = 0; i < param_count; ++i) {
        const ParamDef& d = param_def(i);
        mix(d.number), mix(d.number >> 8), mix(d.decimals), mix(d.is_signed ? 1 : 0);
    }
    const auto folded = static_cast<std::uint16_t>(h ^ (h >> 16));
    return folded == 0 ? 1 : folded;
}

/// Verzögertes Speichern: erst wenn sich die Parameter delay_ms lang nicht mehr geändert haben (das MOP
/// verstellt P1040 in schneller Folge, jedes Speichern kostet Flash).
class SaveDelay {
public:
    static constexpr std::uint32_t delay_ms = 2000;

    void changed(std::uint32_t now_ms) noexcept {
        pending_ = true;
        last_ms_ = now_ms;
    }
    /// True einmal, sobald delay_ms seit der letzten Änderung vergangen sind.
    [[nodiscard]] bool due(std::uint32_t now_ms) noexcept {
        if (!pending_ || now_ms - last_ms_ < delay_ms) return false;
        pending_ = false;
        return true;
    }
    [[nodiscard]] bool pending() const noexcept { return pending_; }

private:
    bool pending_ = false;
    std::uint32_t last_ms_ = 0;
};

/// Makros (Auswahl wie im Web-Simulator, src/.../fu20/params.js CONN_MACROS / APP_MACROS).
struct MacroSet {
    std::uint16_t number;
    float value;
};
struct Macro {
    std::uint16_t nr;
    std::array<MacroSet, 6> set;
    std::size_t count;
};
inline constexpr std::array<Macro, 5> conn_macros{{
    {0, {}, 0},
    {1, {{{700, 1}, {1000, 1}}}, 2},
    {2, {{{700, 2}, {1000, 2}, {701, 1}, {702, 12}, {703, 9}, {704, 0}}}, 6},
    {3, {{{700, 2}, {1000, 3}, {701, 1}, {702, 15}, {703, 15}, {704, 15}}}, 6},
    {11, {{{700, 5}, {1000, 5}}}, 2},
}};
inline constexpr std::array<Macro, 4> app_macros{{
    {0, {}, 0},
    {10, {{{1300, 2}, {1080, 15}, {1120, 10}, {1121, 10}, {1110, 1}}}, 5},
    {20, {{{1300, 2}, {1080, 10}, {1120, 10}, {1121, 20}, {1110, 1}}}, 5},
    {30, {{{1300, 0}, {1312, 30}, {1120, 5}, {1121, 5}, {1130, 0.5f}, {1110, 1}}}, 6},
}};

class Device {
public:
    DriveModel model;

    Device() { model.p = Params{}; }

    // ---------------------------------------------------------------- Parameter
    [[nodiscard]] static float get(const Params& p, const ParamDef& d) noexcept {
        if (d.f) return p.*(d.f);
        if (d.u) return static_cast<float>(p.*(d.u));
        return static_cast<float>(p.P070x[static_cast<std::size_t>(d.di)]);
    }
    static void put(Params& p, const ParamDef& d, float v) noexcept {
        if (d.f) p.*(d.f) = v;
        else if (d.u) p.*(d.u) = static_cast<std::uint16_t>(v);
        else p.P070x[static_cast<std::size_t>(d.di)] = static_cast<std::uint16_t>(v);
    }
    [[nodiscard]] static std::uint16_t to_register(const ParamDef& d, float v) noexcept {
        const float s = std::round(v * std::pow(10.0f, static_cast<float>(d.decimals)));
        if (d.is_signed) return static_cast<std::uint16_t>(static_cast<std::int16_t>(std::clamp(s, -32768.0f, 32767.0f)));
        return static_cast<std::uint16_t>(std::clamp(s, 0.0f, 65535.0f));
    }
    [[nodiscard]] static float from_register(const ParamDef& d, std::uint16_t r) noexcept {
        const float raw = d.is_signed ? static_cast<float>(static_cast<std::int16_t>(r)) : static_cast<float>(r);
        return raw / std::pow(10.0f, static_cast<float>(d.decimals));
    }
    [[nodiscard]] static const ParamDef* find(std::uint16_t number) noexcept {
        for (std::size_t i = 0; i < param_count; ++i) {
            if (param_def(i).number == number) return &param_def(i);
        }
        return nullptr;
    }

    /// Wert und Auswahlliste: ParamError::None, NotInList oder Range.
    [[nodiscard]] static ParamError check(const ParamDef& d, float v) noexcept {
        if (d.list[0] != -1) {
            bool found = false;
            for (const auto x : d.list) found = found || (x >= 0 && static_cast<float>(x) == v);
            if (!found) return ParamError::NotInList;
        }
        if (v < d.min - 1e-4f || v > d.max + 1e-4f) return ParamError::Range;
        return ParamError::None;
    }

    /// Einen Parameter setzen, Regeln wie im Web-Simulator (model.js Drive.set).
    ParamError set(const ParamDef& d, float v) noexcept {
        Params& p = model.p;
        if (const ParamError e = check(d, v); e != ParamError::None) return e;
        if (d.offline && p.P0010 != 1) return ParamError::NeedsSetup;
        if (d.offline && model.pulses) return ParamError::NeedsStandstill;
        if (d.number == 10 && v != 0 && model.pulses) return ParamError::NeedsStandstill;
        put(p, d, v);
        if (d.number == 100) {
            const float hz = v == 0 ? 50.0f : 60.0f;
            p.P0310 = hz;
            p.P1082 = hz;
            p.P2000 = hz;
        }
        if (d.number == 970 && v == 1) {
            if (p.P0010 != 30) {
                p.P0970 = 0;
                return ParamError::NoEffect;
            }
            factory_reset();
        }
        if (d.number == 3900 && v > 0) {
            if (p.P0010 != 1) {
                p.P3900 = 0;
                return ParamError::NoEffect;
            }
            finish_quick_commissioning(static_cast<std::uint16_t>(v));
        }
        if (d.number == 1900 && v == 2) model.warnings |= WarnIdent;
        changed_ = true;
        return ParamError::None;
    }

    void factory_reset() noexcept {
        model.p = Params{};
        changed_ = true;
    }

    void finish_quick_commissioning(std::uint16_t mode) noexcept {
        Params& p = model.p;
        if (mode == 1) {
            // übrige Parameter auf Werkseinstellung, Motordaten und Grundeinstellungen behalten
            const Params keep = p;
            p = Params{};
            p.P0100 = keep.P0100;
            p.P0304 = keep.P0304, p.P0305 = keep.P0305, p.P0307 = keep.P0307, p.P0308 = keep.P0308;
            p.P0309 = keep.P0309, p.P0310 = keep.P0310, p.P0311 = keep.P0311;
            p.P0700 = keep.P0700, p.P1000 = keep.P1000, p.P1080 = keep.P1080, p.P1082 = keep.P1082;
            p.P1120 = keep.P1120, p.P1121 = keep.P1121;
        }
        p.P3900 = 0;
        p.P0010 = 0;
    }

    bool apply_macro(bool connection, std::uint16_t nr) noexcept {
        if (model.pulses) return false;
        const auto apply = [&](const auto& macros) {
            for (const Macro& m : macros) {
                if (m.nr != nr) continue;
                for (std::size_t i = 0; i < m.count; ++i) {
                    if (const ParamDef* d = find(m.set[i].number)) put(model.p, *d, m.set[i].value);
                }
                changed_ = true;
                return true;
            }
            return false;
        };
        return connection ? apply(conn_macros) : apply(app_macros);
    }

    bool command(BopCommand c, std::uint32_t now_ms) noexcept {
        switch (c) {
            case BopCommand::None: return true;
            case BopCommand::On:
                if (model.source() != Source::Bop) return false;
                if (model.p.P0010 != 0) return false;  // Inbetriebnahme: EIN gesperrt
                model.in.bop_on = true;
                return true;
            case BopCommand::Off1: model.bop_stop(false); return true;
            case BopCommand::Off2: model.bop_stop(true); return true;
            case BopCommand::JogPressed:
                if (model.mode != Mode::Jog) return false;
                model.in.bop_jog = true;
                jog_seen_ms_ = now_ms;
                return true;
            case BopCommand::JogReleased: model.in.bop_jog = false; return true;
            case BopCommand::Reverse:
                if (model.source() != Source::Bop) return false;
                if (!model.in.bop_reverse && model.p.P1110) return false;
                model.in.bop_reverse = !model.in.bop_reverse;
                return true;
            case BopCommand::Acknowledge: return model.acknowledge();
            case BopCommand::CycleMode: model.cycle_mode(); return true;
            case BopCommand::MopUp: return mop(1, false);
            case BopCommand::MopDown: return mop(-1, false);
            case BopCommand::MopUpFast: return mop(1, true);
            case BopCommand::MopDownFast: return mop(-1, true);
            case BopCommand::LeaveSetup:
                if (model.p.P0010 == 1) {
                    model.p.P0010 = 0;
                    changed_ = true;
                }
                return true;
        }
        return false;
    }

    // ---------------------------------------------------------------- Zyklus
    /// Ein Zyklus über dem Registerabbild: hold/in sind die Blöcke ab 300 (hold::count / input::count
    /// Register). hold wird gelesen und dort zurückgeschrieben, wo die Firmware antwortet (Befehle,
    /// abgelehnte oder vom Gerät geänderte Parameter). Rückgabe: Tastgrad des Bands in Promille.
    std::uint16_t cycle(std::span<std::uint16_t> hold, std::span<std::uint16_t> in, float dt, std::uint32_t now_ms) noexcept {
        if (!initialized_) {
            publish_params(hold);
            if (hold[hold::pwm_at_rated] == 0) hold[hold::pwm_at_rated] = 1000;
            if (hold[hold::load_torque] == 0 && hold[hold::load_inertia] == 0) {
                hold[hold::load_torque] = static_cast<std::uint16_t>(model.load.torque_pct);
                hold[hold::load_inertia] = static_cast<std::uint16_t>(model.load.inertia * 10);
                hold[hold::mains] = 1;
            }
            hold[hold::stw1] = model.in.stw;
            initialized_ = true;
        }

        // 1. Parameterschreibzugriffe von außen
        for (std::size_t i = 0; i < param_count; ++i) {
            const std::size_t r = hold::params + i;
            if (hold[r] == shadow_[i]) continue;
            const ParamDef& d = param_def(i);
            const ParamError e = set(d, from_register(d, hold[r]));
            if (e != ParamError::None) {
                error_ = e;
                error_par_ = d.number;
            }
        }

        // 2. Befehle: Bedienfeld, Makros
        if (const auto c = static_cast<std::int16_t>(hold[hold::bop_cmd]); c > 0) {
            hold[hold::bop_cmd] = command(static_cast<BopCommand>(c), now_ms) ? 0 : static_cast<std::uint16_t>(-1);
        }
        if (const auto m = static_cast<std::int16_t>(hold[hold::conn_macro]); m > 0) {
            hold[hold::conn_macro] = apply_macro(true, static_cast<std::uint16_t>(m)) ? 0 : static_cast<std::uint16_t>(-1);
        }
        if (const auto m = static_cast<std::int16_t>(hold[hold::app_macro]); m > 0) {
            hold[hold::app_macro] = apply_macro(false, static_cast<std::uint16_t>(m)) ? 0 : static_cast<std::uint16_t>(-1);
        }
        if (model.in.bop_jog && now_ms - jog_seen_ms_ > jog_timeout_ms) model.in.bop_jog = false;

        // 3. Klemmen, Feldbus, Last
        model.in.stw = hold[hold::stw1];
        model.in.hsw = static_cast<std::int16_t>(hold[hold::hsw]);
        for (std::size_t k = 0; k < 4; ++k) model.in.di[k] = (hold[hold::di] >> k) & 1u;
        model.in.ai1 = std::clamp(static_cast<float>(hold[hold::ai1]) / 100.0f, 0.0f, 10.0f);
        model.in.mains = hold[hold::mains] != 0;
        model.load.torque_pct = std::min(static_cast<float>(hold[hold::load_torque]), 200.0f);
        model.load.inertia = std::min(static_cast<float>(hold[hold::load_inertia]) / 10.0f, 200.0f);

        // 4. rechnen
        const std::uint16_t p1040 = Device::to_register(*find(1040), model.p.P1040);
        model.step(dt);
        if (Device::to_register(*find(1040), model.p.P1040) != p1040) changed_ = true;

        // 5. Parameter, die das Gerät selbst geändert hat (Makros, MOP, P0100, Identifikation ...)
        publish_params(hold);

        // 6. Istwerte
        write_actuals(in);

        // 7. Band: Tastgrad proportional zur Drehzahl, rückwärts steht das Band
        const float n = model.speed_rpm();
        const float rated = std::max(1.0f, model.p.P0311);
        const float duty = n > 0 ? n / rated * static_cast<float>(std::min<std::uint16_t>(hold[hold::pwm_at_rated], 1000)) : 0.0f;
        return static_cast<std::uint16_t>(std::clamp(std::round(duty), 0.0f, 1000.0f));
    }

    /// Die Parameter zum Speichern im Flash.
    [[nodiscard]] StoredParams stored() const noexcept {
        StoredParams out{.layout = params_layout()};
        for (std::size_t i = 0; i < param_count; ++i) out.values[i] = to_register(param_def(i), get(model.p, param_def(i)));
        return out;
    }

    /// Gespeicherte Parameter übernehmen (beim Start, vor dem ersten cycle()). False: nichts oder eine
    /// andere Parametertabelle gespeichert - die Werkseinstellung bleibt. Ein einzelner Wert außerhalb
    /// von Bereich oder Auswahlliste bleibt auf Werkseinstellung; das zählt nicht als Änderung.
    bool restore(const StoredParams& s) noexcept {
        if (s.layout != params_layout()) return false;
        for (std::size_t i = 0; i < param_count; ++i) {
            const ParamDef& d = param_def(i);
            const float v = from_register(d, s.values[i]);
            if (check(d, v) == ParamError::None) put(model.p, d, v);
        }
        return true;
    }

    /// Haben sich Parameter geändert (für das Speichern im Flash)? Setzt das Merkmal zurück.
    bool take_changed() noexcept {
        const bool c = changed_;
        changed_ = false;
        return c;
    }

    static constexpr std::uint32_t jog_timeout_ms = 500;

private:
    std::array<std::uint16_t, param_count> shadow_{};
    bool initialized_ = false, changed_ = false;
    ParamError error_ = ParamError::None;
    std::uint16_t error_par_ = 0;
    std::uint32_t jog_seen_ms_ = 0;

    bool mop(int dir, bool fast) noexcept {
        model.mop_step(dir, fast);
        changed_ = true;
        return true;
    }

    void publish_params(std::span<std::uint16_t> hold) noexcept {
        for (std::size_t i = 0; i < param_count; ++i) {
            const std::uint16_t v = to_register(param_def(i), get(model.p, param_def(i)));
            shadow_[i] = v;
            hold[hold::params + i] = v;
        }
    }

    static std::uint16_t s16(float v) noexcept {
        return static_cast<std::uint16_t>(static_cast<std::int16_t>(std::clamp(std::round(v), -32768.0f, 32767.0f)));
    }
    static std::uint16_t u16(float v) noexcept { return static_cast<std::uint16_t>(std::clamp(std::round(v), 0.0f, 65535.0f)); }

    void write_actuals(std::span<std::uint16_t> in) const noexcept {
        const DriveModel& m = model;
        in[input::zsw1] = m.status_word();
        in[input::hiw] = s16(m.f_ramp / std::max(1.0f, m.p.P2000) * 16384.0f);
        const auto src = m.source() == Source::Bop ? 0u : m.source() == Source::Di ? 1u : 2u;
        in[input::state] = static_cast<std::uint16_t>((static_cast<unsigned>(m.mode == Mode::Auto ? 0 : m.mode == Mode::Hand ? 1 : 2)) |
                                                      (static_cast<unsigned>(m.off) << 2) | (src << 4) | (m.pulses ? 1u << 8 : 0u) |
                                                      (m.in.bop_reverse ? 1u << 9 : 0u));
        in[input::fault] = m.fault;
        std::uint16_t warn = 0;
        for (std::size_t b = 0; b < warning_numbers.size(); ++b) {
            if ((m.warnings >> b) & 1u) {
                warn = warning_numbers[b];
                break;
            }
        }
        in[input::warning] = warn;
        in[input::warning_bits] = m.warnings;
        in[input::last_fault] = m.last_fault;
        in[input::r0020] = s16(m.f_set * 100.0f);
        in[input::r0021] = s16(m.f_ramp * 100.0f);
        in[input::r0022] = s16(m.speed_rpm());
        in[input::r0025] = u16(m.voltage);
        in[input::r0026] = u16(m.vdc);
        in[input::r0027] = u16(m.current * 100.0f);
        in[input::r0031] = s16(m.torque * 100.0f);
        in[input::r0032] = s16(m.power_kw * 1000.0f);
        in[input::r0034] = u16(m.i2t);
        in[input::ident] = u16(m.ident * 10.0f);
        in[input::param_error] = static_cast<std::uint16_t>(error_);
        in[input::param_error_par] = error_par_;
    }
};

}  // namespace fcu::fu20
