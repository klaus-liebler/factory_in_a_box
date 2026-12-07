// src/features/fu20/fu20_device.hpp: das Registerabbild des FU-20 (Block 300..399) über dem
// Umrichtermodell -- Parameter mit Skalierung und Ablehnung, Bedienfeld-Befehle, Makros, Feldbus,
// Istwerte und der Tastgrad des Förderbands.
#include "fu20/fu20_device.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

namespace {

using namespace fcu::fu20;

struct Rig {
    Device dev;
    std::array<std::uint16_t, hold::count> h{};
    std::array<std::uint16_t, input::count> in{};
    std::uint32_t now = 0;
    std::uint16_t pwm = 0;

    Rig() { run(0.05f); }
    void run(float seconds) {
        for (float t = 0; t < seconds - 1e-4f; t += 0.05f) {
            now += 50;
            pwm = dev.cycle(h, in, 0.05f, now);
        }
    }
    std::size_t reg(std::uint16_t number) const {
        for (std::size_t i = 0; i < param_count; ++i) {
            if (param_def(i).number == number) return hold::params + i;
        }
        return 0;
    }
    void cmd(BopCommand c) {
        h[hold::bop_cmd] = static_cast<std::uint16_t>(c);
        run(0.05f);
    }
};

TEST(Fu20Device, PublishesDefaultsScaled) {
    Rig r;
    EXPECT_EQ(r.h[r.reg(1120)], 1000);  // 10,00 s
    EXPECT_EQ(r.h[r.reg(1082)], 5000);  // 50,00 Hz
    EXPECT_EQ(r.h[r.reg(305)], 73);     // 0,73 A
    EXPECT_EQ(r.h[r.reg(308)], 750);    // 0,750
    EXPECT_EQ(r.h[r.reg(700)], 1);
    EXPECT_EQ(r.h[hold::pwm_at_rated], 1000);
    EXPECT_EQ(r.h[hold::stw1], 0x047E);
    EXPECT_EQ(r.in[input::r0026], 540);
}

TEST(Fu20Device, AcceptsAndRejectsParameters) {
    Rig r;
    r.h[r.reg(1120)] = 250;  // 2,5 s
    r.run(0.05f);
    EXPECT_FLOAT_EQ(r.dev.model.p.P1120, 2.5f);
    EXPECT_TRUE(r.dev.take_changed());

    r.h[r.reg(1120)] = 65535;  // 655,35 s > 650
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(1120)], 250);
    EXPECT_EQ(r.in[input::param_error], static_cast<std::uint16_t>(ParamError::Range));
    EXPECT_EQ(r.in[input::param_error_par], 1120);

    r.h[r.reg(700)] = 3;  // nicht in der Auswahlliste
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(700)], 1);
    EXPECT_EQ(r.in[input::param_error], static_cast<std::uint16_t>(ParamError::NotInList));

    r.h[r.reg(311)] = 1400;  // Motordaten nur bei P0010 = 1
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(311)], 1370);
    EXPECT_EQ(r.in[input::param_error], static_cast<std::uint16_t>(ParamError::NeedsSetup));

    r.h[r.reg(10)] = 1;
    r.h[r.reg(311)] = 1400;
    r.run(0.05f);
    EXPECT_FLOAT_EQ(r.dev.model.p.P0311, 1400.0f);
}

TEST(Fu20Device, SignedFrequencies) {
    Rig r;
    r.h[r.reg(1040)] = static_cast<std::uint16_t>(static_cast<std::int16_t>(-1250));
    r.run(0.05f);
    EXPECT_FLOAT_EQ(r.dev.model.p.P1040, -12.5f);
}

TEST(Fu20Device, QuickCommissioningAndFactoryReset) {
    Rig r;
    r.h[r.reg(10)] = 1;
    r.run(0.05f);
    r.h[r.reg(100)] = 1;  // 60 Hz
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(310)], 6000);
    EXPECT_EQ(r.h[r.reg(1082)], 6000);
    r.h[r.reg(3900)] = 3;
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(10)], 0);
    EXPECT_EQ(r.h[r.reg(3900)], 0);

    r.h[r.reg(970)] = 1;  // ohne P0010 = 30: keine Wirkung
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(970)], 0);
    EXPECT_EQ(r.in[input::param_error], static_cast<std::uint16_t>(ParamError::NoEffect));
    r.h[r.reg(10)] = 30;
    r.run(0.05f);
    r.h[r.reg(970)] = 1;
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(310)], 5000);
    EXPECT_EQ(r.h[r.reg(10)], 0);
}

TEST(Fu20Device, BopStartRampAndConveyorDuty) {
    Rig r;
    r.h[r.reg(1040)] = 5000;  // MOP 50 Hz
    r.h[r.reg(1120)] = 200;   // 2 s
    r.run(0.05f);
    r.cmd(BopCommand::On);
    EXPECT_EQ(r.h[hold::bop_cmd], 0);
    r.run(4.0f);
    EXPECT_NEAR(r.in[input::r0021], 5000, 2);
    EXPECT_GT(r.in[input::r0022], 1300);
    EXPECT_GT(r.pwm, 950);  // Nenndrehzahl ~ 1000 Promille
    EXPECT_TRUE(r.in[input::zsw1] & 4);
    r.cmd(BopCommand::Off1);
    r.run(12.0f);
    EXPECT_EQ(r.in[input::r0021], 0);
    EXPECT_EQ(r.pwm, 0);
}

TEST(Fu20Device, BopRefusedOutsideItsSource) {
    Rig r;
    r.h[hold::conn_macro] = 11;  // Feldbus
    r.run(0.05f);
    EXPECT_EQ(r.h[hold::conn_macro], 0);
    EXPECT_EQ(r.h[r.reg(700)], 5);
    r.cmd(BopCommand::On);
    EXPECT_EQ(r.h[hold::bop_cmd], 0xFFFF);  // -1: abgelehnt
    r.h[hold::conn_macro] = 7;  // unbekannt
    r.run(0.05f);
    EXPECT_EQ(r.h[hold::conn_macro], 0xFFFF);
}

TEST(Fu20Device, FieldbusControlWordAndSetpoint) {
    Rig r;
    r.h[hold::conn_macro] = 11;
    r.h[hold::app_macro] = 30;  // Förderband: 5 s Rampen, Reversiersperre
    r.run(0.05f);
    EXPECT_EQ(r.h[r.reg(1121)], 500);
    r.h[hold::hsw] = 0x2000;  // 50 % von P2000 = 25 Hz
    r.h[hold::stw1] = 0x047F;
    r.run(6.0f);
    EXPECT_NEAR(static_cast<std::int16_t>(r.in[input::hiw]), 0x2000, 20);
    EXPECT_NEAR(r.in[input::r0021], 2500, 3);
    EXPECT_TRUE(r.in[input::zsw1] & 512);  // Führung gefordert
    r.h[hold::stw1] = 0x047E;
    r.run(6.0f);
    EXPECT_EQ(r.in[input::r0021], 0);
}

TEST(Fu20Device, JogStopsWithoutRepeat) {
    Rig r;
    r.cmd(BopCommand::CycleMode);  // HAND
    r.cmd(BopCommand::CycleMode);  // JOG
    EXPECT_EQ(r.in[input::state] & 3, 2);
    r.cmd(BopCommand::JogPressed);
    r.run(0.3f);
    EXPECT_TRUE(r.dev.model.in.bop_jog);
    r.run(0.5f);  // keine Wiederholung: Taste gilt als losgelassen
    EXPECT_FALSE(r.dev.model.in.bop_jog);
}

TEST(Fu20Device, FaultAndAcknowledge) {
    Rig r;
    r.h[r.reg(1040)] = 5000;
    r.h[r.reg(1120)] = 0;  // Rampe 0: Überstrom
    r.h[hold::load_inertia] = 300;
    r.run(0.05f);
    r.cmd(BopCommand::On);
    r.run(1.0f);
    EXPECT_EQ(r.in[input::fault], 1);
    EXPECT_EQ(r.in[input::last_fault], 1);
    EXPECT_EQ(r.pwm, 0);
    r.cmd(BopCommand::Acknowledge);
    EXPECT_EQ(r.h[hold::bop_cmd], 0);
    EXPECT_EQ(r.in[input::fault], 0);
}

TEST(Fu20Device, MopChangesTheParameterRegister) {
    Rig r;
    r.cmd(BopCommand::MopUpFast);
    EXPECT_EQ(r.h[r.reg(1040)], 600);  // 5 + 1 Hz
    EXPECT_TRUE(r.dev.take_changed());
}

TEST(Fu20Device, ReverseRunsTheConveyorNot) {
    Rig r;
    r.h[r.reg(1040)] = 3000;
    r.h[r.reg(1120)] = 100;
    r.run(0.05f);
    r.cmd(BopCommand::Reverse);
    r.cmd(BopCommand::On);
    r.run(3.0f);
    EXPECT_LT(static_cast<std::int16_t>(r.in[input::r0021]), -2900);
    EXPECT_EQ(r.pwm, 0);
}

}  // namespace
