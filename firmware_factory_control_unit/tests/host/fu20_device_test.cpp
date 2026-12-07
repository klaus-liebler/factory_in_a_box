// src/features/fu20/fu20_device.hpp: das Registerabbild des FU-20 (Block 300..399) über dem
// Umrichtermodell -- Parameter mit Skalierung und Ablehnung, Bedienfeld-Befehle, Makros, Feldbus,
// Istwerte und der Tastgrad des Förderbands.
#include "fu20/fu20_device.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>

#include "nor_flash.hpp"
#include "rtos/storage/nvs.hpp"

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

// ---- Parameter im Flash (fu20.cpp: NVS-Schlüssel "fu20.params") ------------------------------------

TEST(Fu20Params, StoredParametersComeBackAfterARestart) {
    Rig r;
    r.h[r.reg(1120)] = 250;   // 2,5 s
    r.h[r.reg(1040)] = static_cast<std::uint16_t>(-1500);  // -15 Hz
    r.h[r.reg(700)] = 5;
    r.run(0.05f);
    const StoredParams saved = r.dev.stored();
    EXPECT_NE(saved.layout, 0);

    Device fresh;
    EXPECT_TRUE(fresh.restore(saved));
    EXPECT_FALSE(fresh.take_changed());  // geladen ist nicht geändert: kein erneutes Speichern
    EXPECT_FLOAT_EQ(fresh.model.p.P1120, 2.5f);
    EXPECT_FLOAT_EQ(fresh.model.p.P1040, -15.0f);
    EXPECT_EQ(fresh.model.p.P0700, 5);
    EXPECT_EQ(fresh.stored(), saved);
    // die geladenen Werte stehen nach dem ersten Zyklus in den Registern
    std::array<std::uint16_t, hold::count> h{};
    std::array<std::uint16_t, input::count> in{};
    (void)fresh.cycle(h, in, 0.05f, 50);
    EXPECT_EQ(h[r.reg(1120)], 250);
}

TEST(Fu20Params, NothingOrAnotherTableKeepsTheFactorySettings) {
    Device d;
    EXPECT_FALSE(d.restore(StoredParams{}));  // die NVS-Vorgabe: nichts gespeichert
    StoredParams other = d.stored();
    other.layout = static_cast<std::uint16_t>(other.layout + 1);  // eine andere Parametertabelle
    other.values.fill(0);
    EXPECT_FALSE(d.restore(other));
    EXPECT_EQ(d.stored(), Device{}.stored());
}

TEST(Fu20Params, AnInvalidStoredValueStaysAtTheFactorySetting) {
    Rig r;
    StoredParams s = r.dev.stored();
    s.values[r.reg(1120) - hold::params] = 65535;  // 655,35 s > 650 s
    s.values[r.reg(700) - hold::params] = 4;        // nicht in der Auswahlliste {1, 2, 5}
    s.values[r.reg(1082) - hold::params] = 6000;    // 60 Hz: gültig
    Device d;
    EXPECT_TRUE(d.restore(s));
    EXPECT_FLOAT_EQ(d.model.p.P1120, Params{}.P1120);
    EXPECT_EQ(d.model.p.P0700, Params{}.P0700);
    EXPECT_FLOAT_EQ(d.model.p.P1082, 60.0f);
}

TEST(Fu20Params, SavedTwoSecondsAfterTheLastChange) {
    SaveDelay delay;
    EXPECT_FALSE(delay.due(10'000));  // nichts geändert
    delay.changed(1000);
    EXPECT_FALSE(delay.due(2999));
    delay.changed(2500);              // MOP: noch eine Änderung, die Frist beginnt neu
    EXPECT_FALSE(delay.due(4000));
    EXPECT_TRUE(delay.due(4500));
    EXPECT_FALSE(delay.due(4550));    // einmal
    delay.changed(0xFFFF'FF00u);       // über den Überlauf der Millisekunden hinweg
    EXPECT_FALSE(delay.due(0x0000'0100u));
    EXPECT_TRUE(delay.due(0x0000'0700u));
}

TEST(Fu20Params, MopChangesAreSavedOnceAfterTheyStop) {
    Rig r;
    r.h[r.reg(700)] = 1;
    r.h[r.reg(1000)] = 1;
    r.run(0.05f);
    (void)r.dev.take_changed();
    SaveDelay delay;
    int saves = 0;
    for (int i = 0; i < 10; ++i) {  // 10 x MOP +0,1 Hz im Abstand von 100 ms
        r.cmd(BopCommand::MopUp);
        r.run(0.05f);
        if (r.dev.take_changed()) delay.changed(r.now);
        saves += delay.due(r.now);
    }
    for (int i = 0; i < 60; ++i) {  // 3 s nichts
        r.run(0.05f);
        if (r.dev.take_changed()) delay.changed(r.now);
        saves += delay.due(r.now);
    }
    EXPECT_EQ(saves, 1);
}

TEST(Fu20Params, TheFlashRecordSurvivesAndAnOldOneIsDiscarded) {
    using Flash = test::Nor<8192, 2, 16>;
    constexpr rtos::storage::NvsKey<StoredParams> key{"fu20.params"};
    Flash flash;
    Rig r;
    r.h[r.reg(1121)] = 300;
    r.run(0.05f);
    {
        rtos::storage::Nvs<Flash> nvs{flash};
        nvs.mount();
        EXPECT_EQ(nvs.get(key), StoredParams{});  // leer: die Vorgabe
        ASSERT_EQ(nvs.set(key, r.dev.stored()), rtos::storage::NvsStatus::Ok);
    }
    rtos::storage::Nvs<Flash> again{flash};
    again.mount();
    Device d;
    EXPECT_TRUE(d.restore(again.get(key)));
    EXPECT_FLOAT_EQ(d.model.p.P1121, 3.0f);
    // ein Datensatz einer Firmware mit weniger Parametern (andere Größe) zählt als nicht vorhanden
    struct Fewer {
        std::uint16_t layout;
        std::array<std::uint16_t, param_count - 1> values;
    };
    constexpr rtos::storage::NvsKey<Fewer> fewer{"fu20.params"};
    ASSERT_EQ(again.set(fewer, Fewer{.layout = params_layout(), .values = {}}), rtos::storage::NvsStatus::Ok);
    EXPECT_EQ(again.get(key), StoredParams{});
}

}  // namespace
