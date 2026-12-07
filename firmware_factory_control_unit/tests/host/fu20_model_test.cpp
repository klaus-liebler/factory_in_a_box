// src/features/fu20/drive_model.hpp: das Umrichtermodell gegen Referenzverläufe aus dem JS-Modell
// (web/src/workspaces/fu20/sim/model.js, erzeugt mit tools/fu20/gen_reference.mjs) und die
// Lehr-Effekte (Rampe, Imax, F1, F2, Vdc-Regler, Grenzen, Einschaltsperre).
#include "fu20/drive_model.hpp"

#include <gtest/gtest.h>

#include <string_view>

namespace {

using fcu::fu20::DriveModel;

struct Ref {
    std::string_view scenario;
    float t, f, n, i, vdc;
    int fault;
};
constexpr Ref reference[] = {
#include "fu20_reference.inc"
};

void setup(DriveModel& d, std::string_view s) {
    d.p.P1040 = 50;
    if (s == "rampe_kurz_imax") { d.p.P1120 = 0.5f; d.load.inertia = 30; }
    if (s == "rampe_null_f1") d.p.P1120 = 0;
    if (s == "verrundung") { d.p.P1040 = 40; d.p.P1120 = 4; d.p.P1130 = 1; }
    d.in.bop_on = true;
}

void run(DriveModel& d, float seconds) {
    for (int i = 0; i < static_cast<int>(seconds / 0.05f + 0.5f); ++i) d.step(0.05f);
}

TEST(Fu20Model, MatchesJsReferenceStart) {
    for (std::string_view s : {"hochlauf", "rampe_kurz_imax", "rampe_null_f1", "verrundung"}) {
        DriveModel d;
        setup(d, s);
        float t = 0;
        for (const Ref& r : reference) {
            if (r.scenario != s) continue;
            run(d, r.t - t);
            t = r.t;
            EXPECT_NEAR(d.f_ramp, r.f, 0.05f) << s << " t=" << r.t;
            EXPECT_NEAR(d.speed_rpm(), r.n, 2.0f) << s << " t=" << r.t;
            EXPECT_NEAR(d.current, r.i, 0.01f) << s << " t=" << r.t;
            EXPECT_NEAR(d.vdc, r.vdc, 2.0f) << s << " t=" << r.t;
            EXPECT_EQ(d.fault, r.fault) << s << " t=" << r.t;
        }
    }
}

TEST(Fu20Model, MatchesJsReferenceBraking) {
    for (int ctl : {0, 1}) {
        const std::string_view s = ctl ? "bremsen_vdc_regler" : "bremsen_f2";
        DriveModel d;
        d.p.P1040 = 50;
        d.in.bop_on = true;
        run(d, 12);
        d.p.P1240 = static_cast<std::uint16_t>(ctl);
        d.p.P1121 = 0.5f;
        d.load.inertia = 40;
        run(d, 3);
        d.bop_stop(false);
        float t = 0;
        for (const Ref& r : reference) {
            if (r.scenario != s) continue;
            run(d, r.t - t);
            t = r.t;
            EXPECT_NEAR(d.f_ramp, r.f, 0.1f) << s << " t=" << r.t;
            EXPECT_NEAR(d.speed_rpm(), r.n, 3.0f) << s << " t=" << r.t;
            EXPECT_NEAR(d.vdc, r.vdc, 3.0f) << s << " t=" << r.t;
            EXPECT_EQ(d.fault, r.fault) << s << " t=" << r.t;
        }
    }
}

TEST(Fu20Model, LimitsAndReverseInhibit) {
    DriveModel d;
    d.p.P1082 = 40;
    d.p.P1040 = 60;
    d.in.bop_on = true;
    run(d, 12);
    EXPECT_NEAR(d.f_ramp, 40, 0.01f);
    d.p.P1110 = 1;
    d.in.bop_reverse = true;
    run(d, 12);
    EXPECT_NEAR(d.f_ramp, 0, 0.01f);  // negativer Sollwert gesperrt
}

TEST(Fu20Model, StartRefusedDuringCommissioning) {
    DriveModel d;
    d.p.P0010 = 1;
    d.in.bop_on = true;
    run(d, 1);
    EXPECT_FALSE(d.pulses);
    EXPECT_TRUE(d.start_refused);
}

TEST(Fu20Model, SwitchOnInhibitAfterFaultWithTerminals) {
    DriveModel d;
    d.p.P0700 = 2;
    d.p.P1000 = 2;
    d.in.ai1 = 10;
    d.p.P1120 = 0;
    d.in.di[0] = true;  // DI1 EIN
    run(d, 0.5f);
    ASSERT_EQ(d.fault, 1);  // Rampe 0 -> Überstrom
    d.p.P1120 = 5;
    EXPECT_TRUE(d.acknowledge());
    run(d, 0.5f);
    EXPECT_FALSE(d.pulses);  // EIN liegt noch an: Einschaltsperre
    d.in.di[0] = false;
    run(d, 0.1f);
    d.in.di[0] = true;
    run(d, 0.5f);
    EXPECT_TRUE(d.pulses);
}

TEST(Fu20Model, FieldbusControlWord) {
    DriveModel d;
    d.p.P0700 = 5;
    d.p.P1000 = 5;
    d.in.hsw = 0x2000;  // 50 % von P2000 = 25 Hz
    d.in.stw = 0x047E;
    run(d, 1);
    EXPECT_FALSE(d.pulses);
    d.in.stw = 0x047F;
    run(d, 10);
    EXPECT_NEAR(d.f_ramp, 25, 0.01f);
    EXPECT_TRUE(d.status_word() & 4);
}

}  // namespace
