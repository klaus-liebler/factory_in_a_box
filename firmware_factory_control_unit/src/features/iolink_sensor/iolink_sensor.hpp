// The simulated IO-Link light barrier RL-16 IOL at the conveyor (teaching model, after the SICK W16 and the
// IO-Link Smart Sensor Profile), with its IO-Link master port X1: the device model (model.hpp) runs in
// the I/O cycle; its process data, parameters, ISDU mailbox, port and scene are the register block
// 500..599 (schema/register_map/IoLinkSensor*.cs, docs/iolink-sensor.md). No external communication:
// the web workspace "IO-Link-Sensor" and every protocol (Modbus, OPC UA, MQTT, PLC) see only registers.
#pragma once

#include <cstdint>

namespace fcu::iolink_sensor {

/// Power on: the device from the factory, the port in IO-Link mode, the default scene into the registers.
void setup() noexcept;

/// One I/O cycle (after the inputs, before the PLC): the register writes since the last cycle (parameters,
/// commands, ISDU, port, scene), the model for the elapsed time in steps of 1 ms, its state into the
/// registers. With IolLightbarrier1Source = 1 the simulated output replaces light barrier 1 (register 180),
/// wired like the real one to the FCU's NPN input.
void cycle(std::uint32_t now) noexcept;

}  // namespace fcu::iolink_sensor
