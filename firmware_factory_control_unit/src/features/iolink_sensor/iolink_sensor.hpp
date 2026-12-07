// The simulated IO-Link light barrier RL-16 IOL at the conveyor (teaching model, after the SICK W16 and the
// IO-Link Smart Sensor Profile), with its IO-Link master port X1: the device model (model.hpp) runs in
// the I/O cycle; its process data, parameters, ISDU mailbox, port and scene are the register block
// 500..599 (schema/register_map/IoLinkSensor*.cs, docs/iolink-sensor.md). No external communication:
// the web workspace "IO-Link-Sensor" and every protocol (Modbus, OPC UA, MQTT, PLC) see only registers.
#pragma once

#include <cstdint>

namespace fcu::iolink_sensor {

/// Power on: the device as stored in the flash (parameters, identity, knob, port configuration with its data
/// storage; settings_store.hpp, key "iolsens.params"), from the factory if nothing is stored; the default
/// scene into the registers. After settings::mount().
void setup() noexcept;

/// One I/O cycle (after the inputs, before the PLC): the register writes since the last cycle (parameters,
/// commands, ISDU, port, scene), the model for the elapsed time in steps of 1 ms, its state into the
/// registers. Light barrier 1 three ways: raw GPIO (556, written by io.cpp), the real part through the
/// sensor's settings (557, a second evaluation of the same device), the simulated belt (558);
/// IolLightbarrier1Source picks register 180 (2 mixed by default, 1 simulated, 0 real).
/// Changes are handed to the log thread 2 s after the last one (store_pending_changes()).
void cycle(std::uint32_t now) noexcept;

/// Log thread only (main.cpp, like fu20::store_pending_changes()): writes the staged state to the flash.
void store_pending_changes() noexcept;

}  // namespace fcu::iolink_sensor
