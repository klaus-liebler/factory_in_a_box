// The MQTT variables: the register map, with the names and types of the OPC UA address space.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>

#include "register_map_opcua.hpp"
#include "rtos/net/mqtt_registers.hpp"
#include "rtos/opcua/registers.hpp"

namespace fcu::mqtt {

namespace detail {

namespace ua = rtos::opcua;

consteval const ua::registers::Register& register_of(const ua::Node& n) {
    return *static_cast<const ua::registers::Register*>(static_cast<const void*>(n.userContext));
}
/// Variables of one or two registers (the chip UID has six).
consteval bool usable(const ua::Node& n) { return n.nodeClass == ua::NodeClass::Variable && register_of(n).words <= 2; }

consteval std::size_t count() {
    std::size_t n = 0;
    for (const ua::Node& node : register_map::opcua::nodes) {
        n += usable(node);
    }
    return n;
}

}  // namespace detail

inline constexpr auto variables = [] consteval {
    namespace ua = rtos::opcua;
    std::array<rtos::net::MqttVariable, detail::count()> out{};
    auto to = out.begin();
    for (const ua::Node& n : register_map::opcua::nodes) {
        if (detail::usable(n)) {
            const ua::registers::Register& r = detail::register_of(n);
            *to++ = {.name = n.browseName.name,
                     .table = r.table,
                     .address = r.address,
                     .words = static_cast<std::uint8_t>(r.words),
                     .is_signed = n.dataType == ua::NodeId(0, ua::ns0::DataType_Int16) || n.dataType == ua::NodeId(0, ua::ns0::DataType_Int32),
                     .writable = (n.accessLevel & ua::ns0::ACCESS_LEVEL_CURRENT_WRITE) != 0};
        }
    }
    return out;
}();
static_assert(rtos::net::valid_mqtt_variables(variables));

}  // namespace fcu::mqtt
