// The FCU's CANopen configuration (src/canopen.cpp): the object dictionary - the CANopen standard
// objects (1000h-1018h, the identity as for EtherCAT) joined with the register map's application objects
// (generated register_map_canopen.hpp: the CoE entry tables, the same indexes) - and the slave type with
// the generated PDO defaults. The EDS is generated from the same options. Pure and constexpr:
// tests/host/canopen_config_test.cpp.
#pragma once

#include <cstdint>
#include <string_view>

#include "ethercat_config.hpp"
#include "register_map_canopen.hpp"
#include "rtos/canopen/slave.hpp"

namespace fcu::canopen {

namespace rmc = register_map::canopen;

/// The slave: 16 frames transmit queue, 256 bytes SDO buffer, the generated PDOs, 8 of them remappable
/// at a time (the defaults stay in flash).
using Slave = rtos::canopen::Slave<16, 256, rmc::rpdos.size(), rmc::tpdos.size(), 8>;
static_assert(Slave::error_history == rmc::error_history && Slave::heartbeat_consumers == rmc::heartbeat_consumers,
              "the EDS describes what the slave serves");

/// The object dictionary of a device (hardware revision, serial, firmware version as for EtherCAT).
template <unsigned HardwareRevision, std::uint32_t Serial, const std::string_view* Software>
struct Dictionary {
    using Ecat = ethercat::Dictionary<HardwareRevision, Serial, Software>;
    static constexpr auto objects = rtos::ethercat::join_objects(rtos::canopen::standard_objects(Ecat::standard), rmc::objects);
    static_assert(rtos::canopen::valid_dictionary(objects), "the CANopen dictionary: no EtherCAT-only or slave-served objects");
};

/// The slave's configuration after power-on.
inline constexpr rtos::canopen::SlaveConfig slave_config{.node_id = rmc::default_node_id, .heartbeat_ms = rmc::heartbeat_ms};

}  // namespace fcu::canopen
