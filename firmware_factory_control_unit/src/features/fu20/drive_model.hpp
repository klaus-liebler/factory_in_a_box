// FU-20 Lehrumrichter: das Umrichtermodell ohne Hardware (header only, Host-Tests in
// tests/host/fu20_model_test.cpp). Portierung von web/src/workspaces/fu20/sim/model.js; beide müssen gleich rechnen,
// die Referenzverläufe kommen aus dem JS-Modell (tests/host/fu20_reference.inc, tools/fu20/gen_reference.mjs).
//
// Inhalt: Befehls-/Sollwertquelle (P0700/P1000, Betriebsart HAND/JOG/AUTO), Hochlaufgeber mit
// Verrundung (P1120/P1121/P1130, AUS3 P1135, JOG P1060), Grenzen P1080/P1082, Reversiersperre P1110,
// Asynchronmotor mit Schlupf aus den Typenschilddaten, Last (Moment, Losbrechmoment, Schwungmasse),
// Imax-Regler (A501) und F1, Zwischenkreis mit Rückspeisung, Vdc-max-Regler (P1240, A502) und F2,
// Netzausfall F3, thermisches Motormodell r0034 (A511/F11), Einschaltsperre, Zustandswort r0052.
// Die Physik ist didaktisch vereinfacht.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace fcu::fu20 {

inline constexpr float tau = 6.28318530718f;

/// Parameter in physikalischen Einheiten (Registerskalierung macht fu20.cpp).
struct Params {
    std::uint16_t P0003 = 1, P0005 = 21, P0010 = 0, P0100 = 0, P0970 = 0, P3900 = 0;
    float P0304 = 400, P0305 = 0.73f, P0307 = 0.25f, P0308 = 0.75f, P0309 = 69, P0310 = 50, P0311 = 1370;
    std::uint16_t P0335 = 0;
    float P0640 = 150;
    std::uint16_t P1900 = 0;
    std::uint16_t P0700 = 1, P1000 = 1;
    float P1040 = 5;
    std::uint16_t P1031 = 0;
    float P1001 = 10, P1002 = 15, P1003 = 25, P1058 = 5, P1060 = 10, P1080 = 0, P1082 = 50, P2000 = 50;
    std::uint16_t P1110 = 0;
    float P1120 = 10, P1121 = 10, P1130 = 0, P1135 = 5;
    std::uint16_t P1300 = 0;
    float P1310 = 50, P1312 = 0;
    std::uint16_t P1800 = 4, P1240 = 1;
    std::array<std::uint16_t, 4> P070x{1, 12, 9, 0};  // P0701..P0704
    std::uint16_t P0731 = 2;
};

/// Funktionen der Digitaleingänge (P0701..P0704).
enum DiFunction : std::uint16_t { DiOff = 0, DiOn = 1, DiJog = 10, DiAck = 9, DiReverse = 12, DiFixed = 15 };

enum class Mode : std::uint8_t { Auto, Hand, Jog };
enum class Off : std::uint8_t { None, Off1, Off2, Off3 };
enum class Source : std::uint8_t { Bop, Di, Fieldbus };

/// Warnungen als Bits (Anzeige A501 ...).
enum Warning : std::uint16_t { WarnCurrentLimit = 1u << 0, WarnVdcMax = 1u << 1, WarnI2t = 1u << 2, WarnIdent = 1u << 3 };
inline constexpr std::array<std::uint16_t, 4> warning_numbers{501, 502, 511, 541};

struct Converter {
    float rated_current = 1.3f, mains = 400, capacitance = 220e-6f, vdc_warn = 780, vdc_trip = 820, vdc_under = 380;
};

/// Simulierte Last am Förderband.
struct Load {
    float torque_pct = 40, breakaway_pct = 20, inertia = 5;  // inertia: Vielfache der Motorträgheit
};

/// Eingänge, die nicht Parameter sind: Bedienfeld, Klemmen, Feldbus.
struct Inputs {
    bool bop_on = false, bop_jog = false, bop_reverse = false;
    std::array<bool, 4> di{};
    float ai1 = 0;  // V, 0..10
    std::uint16_t stw = 0x047E;
    std::int16_t hsw = 0;
    bool mains = true;
};

class DriveModel {
public:
    Params p;
    Inputs in;
    Load load;
    Converter conv;
    Mode mode = Mode::Auto;

    // Zustand / Istwerte
    float f_set = 0, f_ramp = 0, accel = 0, wm = 0, torque = 0, current = 0, voltage = 0, vdc = 540, power_kw = 0, i2t = 0;
    bool pulses = false;
    Off off = Off::Off1;
    bool switch_on_inhibit = false;
    std::uint16_t fault = 0, last_fault = 0, warnings = 0;
    float ident = 0;
    bool start_refused = false;  ///< letzter EIN wurde wegen P0010 != 0 abgelehnt

    // ------------------------------------------------------------ Motor-Kenngrößen
    [[nodiscard]] int pole_pairs() const {
        const int pp = static_cast<int>(std::lround(60.0f * p.P0310 / std::max(1.0f, p.P0311) - 0.25f));
        return std::max(1, pp);
    }
    [[nodiscard]] float rated_slip() const {
        const float ns = 60.0f * p.P0310 / static_cast<float>(pole_pairs());
        return std::clamp((ns - p.P0311) / ns, 0.005f, 0.3f);
    }
    [[nodiscard]] float rated_torque() const { return p.P0307 * 1000.0f / (p.P0311 * tau / 60.0f); }
    [[nodiscard]] float rotor_inertia() const { return 0.0007f * std::pow(p.P0307 / 0.25f, 1.2f); }
    [[nodiscard]] float current_limit() const { return std::min(p.P0305 * p.P0640 / 100.0f, 2.0f * conv.rated_current); }
    [[nodiscard]] float speed_rpm() const { return wm * 60.0f / tau; }

    [[nodiscard]] Source source() const {
        if (mode != Mode::Auto) return Source::Bop;
        if (p.P0700 == 2) return Source::Di;
        if (p.P0700 == 5) return Source::Fieldbus;
        return Source::Bop;
    }

    // ------------------------------------------------------------ Bedienhandlungen
    bool acknowledge() {
        if (fault == 0) return false;
        if (fault == 11 && i2t > 100) return false;
        if (fault == 3 && !in.mains) return false;
        fault = 0;
        switch_on_inhibit = true;
        in.bop_on = false;
        return true;
    }
    void cycle_mode() {
        Mode next = mode == Mode::Hand ? Mode::Jog : mode == Mode::Jog ? Mode::Auto : Mode::Hand;
        if (next == Mode::Jog && pulses) next = Mode::Auto;
        if (next != Mode::Hand) in.bop_on = false;
        mode = next;
    }
    void bop_stop(bool off2) {
        in.bop_on = false;
        in.bop_jog = false;
        if (off2) coast();
    }
    void mop_step(int dir, bool fast) {
        float v = p.P1040 + static_cast<float>(dir) * (fast ? 1.0f : 0.1f);
        v = std::clamp(v, p.P1110 ? 0.0f : -p.P1082, p.P1082);
        p.P1040 = std::round(v * 100.0f) / 100.0f;
    }
    void trip(std::uint16_t code) {
        if (fault) return;
        fault = code;
        last_fault = code;
        coast();
    }

    // ------------------------------------------------------------ Zeitschritt (Teilschritte <= 2 ms)
    void step(float dt) {
        const int n = std::max(1, static_cast<int>(std::ceil(dt / 0.002f)));
        for (int i = 0; i < n; ++i) substep(dt / static_cast<float>(n));
    }

    [[nodiscard]] std::uint16_t status_word() const {
        std::uint16_t w = 0;
        if (!fault && !switch_on_inhibit) w |= 1;
        if (!fault && vdc > conv.vdc_under) w |= 2;
        if (pulses) w |= 4;
        if (fault) w |= 8;
        if (off != Off::Off2 || pulses) w |= 16;
        if (off != Off::Off3) w |= 32;
        if (switch_on_inhibit) w |= 64;
        if (warnings) w |= 128;
        if (pulses && std::fabs(f_ramp - f_set) < 0.5f) w |= 256;
        if (source() == Source::Fieldbus) w |= 512;
        if (pulses && std::fabs(f_ramp) >= p.P1082 - 0.01f) w |= 1024;
        if (warnings & WarnCurrentLimit) w |= 2048;
        if (f_ramp > 0.01f) w |= 0x4000;
        return w;
    }

private:
    bool prev_on_ = false, prev_ack_ = false;

    void coast() {
        pulses = false;
        f_ramp = 0;
        accel = 0;
        off = Off::Off2;
    }

    struct Command {
        bool on, jog, off3;
        float f_raw;
    };

    Command commands() {
        const Source src = source();
        bool on = false, rev = false, jog = false, ack = false, off3 = false;
        if (src == Source::Bop) {
            on = mode == Mode::Jog ? in.bop_jog : in.bop_on;
            rev = in.bop_reverse;
            jog = mode == Mode::Jog;
        } else if (src == Source::Di) {
            for (std::size_t k = 0; k < 4; ++k) {
                if (!in.di[k]) continue;
                switch (p.P070x[k]) {
                    case DiOn: on = true; break;
                    case DiReverse: rev = true; break;
                    case DiAck: ack = true; break;
                    case DiJog: on = true; jog = true; break;
                    default: break;
                }
            }
        } else {
            const std::uint16_t w = in.stw;
            on = (w & 1) && (w & 8);
            rev = w & 0x800;
            ack = w & 0x80;
            jog = (w & 0x100) && !(w & 1);
            if (w & 0x100) on = true;
            if (!(w & 2)) {
                if (pulses) coast();
                on = false;
            }
            if (!(w & 4)) off3 = true;
        }
        if (ack && !prev_ack_) acknowledge();
        prev_ack_ = ack;
        const bool external = src == Source::Di || src == Source::Fieldbus;
        if (!on) switch_on_inhibit = false;
        if (switch_on_inhibit && external && on && !prev_on_) switch_on_inhibit = false;
        const bool inhibited = switch_on_inhibit && external;
        prev_on_ = on;

        float f = 0;
        if (jog) {
            f = p.P1058;
        } else if (mode == Mode::Hand) {
            f = p.P1040;
        } else {
            switch (p.P1000) {
                case 2: f = in.ai1 / 10.0f * p.P1082; break;
                case 3: {
                    const std::array<float, 3> ff{p.P1001, p.P1002, p.P1003};
                    std::size_t k = 0;
                    for (std::size_t i = 0; i < 4; ++i)
                        if (p.P070x[i] == DiFixed) {
                            if (in.di[i] && k < 3) f += ff[k];
                            ++k;
                        }
                    break;
                }
                case 5: f = static_cast<float>(in.hsw) / 16384.0f * p.P2000; break;
                default: f = p.P1040; break;
            }
        }
        if (rev) f = -f;
        return {on && !inhibited, jog, off3, f};
    }

    void substep(float dt) {
        warnings &= static_cast<std::uint16_t>(~(WarnCurrentLimit | WarnVdcMax));
        if (!in.mains && !fault && vdc < conv.vdc_under) trip(3);
        const Command cmd = commands();

        float f = cmd.f_raw;
        if (p.P1110 && f < 0) f = 0;
        const float sign = f < 0 ? -1.0f : 1.0f;
        float mag = std::min(std::fabs(f), p.P1082);
        if (!cmd.jog) mag = std::max(mag, p.P1080);
        f_set = sign * mag;

        if (cmd.on && !pulses && !fault) {
            if (p.P0010 != 0) {
                start_refused = true;
            } else if (vdc > conv.vdc_under) {
                pulses = true;
                off = Off::None;
                start_refused = false;
                if (p.P1900 == 2) ident = 3;
            }
        }
        if (!cmd.on && pulses && off == Off::None) off = cmd.off3 ? Off::Off3 : Off::Off1;
        if (cmd.on && pulses && off != Off::None) off = Off::None;

        if (ident > 0 && pulses) {
            ident -= dt;
            f_ramp = 0;
            current = p.P0305 * 0.6f;
            voltage = p.P0304 * 0.05f;
            torque = 0;
            if (ident <= 0) {
                ident = 0;
                p.P1900 = 0;
                warnings &= static_cast<std::uint16_t>(~WarnIdent);
                pulses = false;
                in.bop_on = false;
                off = Off::Off1;
            }
            return;
        }

        const float target = (pulses && off == Off::None) ? f_set : 0.0f;
        const float fmax = std::max(1.0f, p.P1082);
        const float t_up = cmd.jog ? p.P1060 : p.P1120;
        const float t_dn = off == Off::Off3 ? p.P1135 : cmd.jog ? p.P1060 : p.P1121;
        const float a_up = t_up > 0 ? fmax / t_up : 1e5f;
        const float a_dn = t_dn > 0 ? fmax / t_dn : 1e5f;
        const float tr = p.P1130;

        float a = accel;
        const float err = target - f_ramp;
        auto away = [&](float dir) { return f_ramp == 0.0f || (dir > 0) == (f_ramp > 0); };
        const float dir_wanted = err > 0 ? 1.0f : err < 0 ? -1.0f : 0.0f;
        const float a_lim = away(dir_wanted) ? a_up : a_dn;
        if (tr <= 0) {
            a = std::clamp(err / dt, -a_lim, a_lim);
        } else {
            const float jerk = a_lim / tr;
            const float brake = a * std::fabs(a) / (2 * jerk);
            const float d = err - brake;
            const float a_des = std::fabs(err) < 1e-4f ? 0.0f : (d > 0 ? a_lim : d < 0 ? -a_lim : 0.0f);
            a += std::clamp(a_des - a, -jerk * dt, jerk * dt);
            a = std::clamp(a, -a_lim, a_lim);
            if (std::fabs(err) < 0.002f && std::fabs(a) < jerk * dt * 2) a = err / dt;
            if ((err > 0 && a * dt > err) || (err < 0 && a * dt < err)) a = err / dt;  // nie über das Ziel hinaus
        }

        const int pp = pole_pairs();
        const float J = rotor_inertia() * (1 + load.inertia);
        const float TN = rated_torque();
        const float sN = rated_slip();
        const float wsN = tau * p.P0310 / static_cast<float>(pp);
        const float m = std::sqrt(1 - p.P0308 * p.P0308);
        const float IN = p.P0305;

        auto slip_of = [&](float fr) { return pulses ? (tau * fr / static_cast<float>(pp) - wm) / (wsN * sN) : 0.0f; };
        auto torque_at = [&](float fr) {
            if (!pulses) return 0.0f;
            const bool accelerating = std::fabs(a) > 0 && away(a > 0 ? 1.0f : -1.0f);
            const float boost_k = std::clamp(0.55f + (p.P1310 + (accelerating ? p.P1312 : 0.0f)) / 200.0f, 0.55f, 1.0f);
            const float low_f = std::clamp(std::fabs(fr) / (0.2f * p.P0310), 0.0f, 1.0f);
            const float Tk = TN * 2.5f * (boost_k + (1 - boost_k) * low_f);
            return std::clamp(TN * slip_of(fr), -Tk, Tk);
        };
        auto cur_of = [&](float fr) {
            if (!pulses) return 0.0f;
            const float s = slip_of(fr);
            return IN * std::sqrt(m * m + (1 - m * m) * std::min(36.0f, s * s));
        };

        float f_next = f_ramp + a * dt;
        if (err != 0 && ((f_next - target > 0) == (err > 0)) && std::fabs(f_next - f_ramp) > std::fabs(err)) f_next = target;

        // Imax-Regler
        const float i_lim = current_limit();
        float I = cur_of(f_next);
        if (pulses && I > 2.5f * conv.rated_current && t_up < 0.2f) {
            trip(1);
            return;
        }
        if (pulses && I > i_lim) {
            warnings |= WarnCurrentLimit;
            const float slip_allowed = std::sqrt(std::max(0.0f, ((i_lim / IN) * (i_lim / IN) - m * m) / (1 - m * m)));
            const float f_rotor = wm * static_cast<float>(pp) / tau;
            const float dir = f_next - f_rotor >= 0 ? 1.0f : -1.0f;
            const float f_lim = (wm + dir * slip_allowed * wsN * sN) * static_cast<float>(pp) / tau;
            if (std::fabs(f_next - f_rotor) > std::fabs(f_lim - f_rotor)) f_next = f_lim;
            a = (f_next - f_ramp) / dt;
            I = cur_of(f_next);
        }
        float T = torque_at(f_next);

        // Zwischenkreis
        const float C = conv.capacitance;
        const float v_nom = (in.mains ? conv.mains : 0.0f) * 1.35f;
        auto vdc_after = [&](float Tq, float Ic) {
            const float Pm = Tq * wm;
            const float Ploss = 15 + 0.25f * std::fabs(Pm) + 20 * (Ic / IN) * (Ic / IN);
            const float E = 0.5f * C * vdc * vdc + (-Pm - Ploss) * dt;
            float v = std::sqrt(std::max(0.0f, 2 * E / C));
            if (in.mains && v < v_nom - 8 * (Ic / IN)) v = v_nom - 8 * (Ic / IN);
            return v;
        };
        float v = vdc_after(T, I);
        if (p.P1240 && v > conv.vdc_warn && v > vdc && pulses) {
            warnings |= WarnVdcMax;
            const float f_rotor = wm * static_cast<float>(pp) / tau;
            if (std::fabs(f_next) < std::fabs(f_rotor)) f_next = f_rotor * 0.999f;
            a = (f_next - f_ramp) / dt;
            T = torque_at(f_next);
            I = cur_of(f_next);
            v = vdc_after(T, I);
        }
        vdc = v;
        if (v > conv.vdc_trip) {
            trip(2);
            return;
        }
        const float Pmech = T * wm;

        // Mechanik
        const float T_load = load.torque_pct / 100 * TN + (std::fabs(wm) < 0.5f ? load.breakaway_pct / 100 * TN : 0.0f);
        float T_net = T;
        if (std::fabs(wm) > 1e-3f) T_net -= (wm > 0 ? 1.0f : -1.0f) * T_load;
        else if (std::fabs(T) > T_load) T_net -= (T > 0 ? 1.0f : -1.0f) * T_load;
        else T_net = 0;
        wm += T_net / J * dt;
        if (!pulses) {
            const float dw = (T_load + 0.02f * TN) / J * dt;
            wm = std::fabs(wm) <= dw ? 0.0f : wm - (wm > 0 ? dw : -dw);
        }

        f_ramp = pulses ? f_next : 0.0f;
        accel = (pulses && f_next != target) ? a : 0.0f;  // am Ziel: kein Überschwingen
        torque = T;
        current = I;
        const float f0 = std::fabs(f_ramp);
        const float uf = p.P1300 == 2 ? (f0 / p.P0310) * (f0 / p.P0310) : f0 / p.P0310;
        const float boost_v = p.P1310 / 100 * 0.04f * p.P0304 * std::clamp(1 - f0 / (0.5f * p.P0310), 0.0f, 1.0f);
        voltage = pulses ? std::min(p.P0304 * uf + boost_v, vdc / 1.41421356f) : 0.0f;
        power_kw = Pmech / 1000;

        if (pulses && off != Off::None && std::fabs(f_ramp) < 0.01f) {
            pulses = false;
            f_ramp = 0;
            accel = 0;
        }

        // I²t (Zeitkonstante 60 s für den Unterricht)
        const float n_rel = std::fabs(wm) / (tau * p.P0311 / 60);
        const float cool = p.P0335 ? 1.0f : 0.4f + 0.6f * std::min(1.0f, n_rel);
        const float target2 = (I / IN) * (I / IN) * 85 / cool;
        i2t += (target2 - i2t) / 60 * dt;
        if (i2t >= 100) warnings |= WarnI2t;
        else warnings &= static_cast<std::uint16_t>(~WarnI2t);
        if (i2t >= 110) trip(11);
    }
};

}  // namespace fcu::fu20
