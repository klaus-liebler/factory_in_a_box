// Which role a WebSocket request needs (docs/security.md "Roles"): one table for every message the
// device accepts, checked on the device before the request is dispatched (web.cpp) - the web UI
// only hides what a role cannot do. A message missing here needs the admin role: a new request type
// is closed until it is classified. Host test: tests/host/ws_permissions_test.cpp.
//
//   read              Observer    status, values, logs, lists
//   operate           Operator    write registers, move actuators, robots and axes
//   program           Programmer  PLC project, online changes, debugging, missions, axis settings, MQTT
//   program_critical  + presence  PLC download/commit, forcing
//   admin             Admin       the terminal (its commands reach everything)
//
// plc_download_needs_presence = false (WebAuth:PlcDownloadWithoutPresence of the builder): the PLC
// download and commit need the Programmer role only; forcing keeps the presence rule.
#pragma once

#include <cstdint>

#include "rtos/auth/access.hpp"
#include "ws_protocol.hh"

namespace fcu::auth {

namespace perm = rtos::auth::permission;

[[nodiscard]] constexpr rtos::auth::Permission ws_permission(std::uint16_t ns, std::uint16_t type,
                                                             bool plc_download_needs_presence = true) noexcept {
    namespace w = WsProtocol;
    switch (ns) {
        case w::system::NAMESPACE_ID:
            if (type == w::system::SystemInfoRequest::TYPE_ID) return perm::read;
            break;
        case w::modbus::NAMESPACE_ID:
            if (type == w::modbus::GetRegistersRequest::TYPE_ID) return perm::read;
            if (type == w::modbus::WriteHoldingRequest::TYPE_ID) return perm::operate;
            break;
        case w::ethercat::NAMESPACE_ID:
            if (type == w::ethercat::StatusRequest::TYPE_ID) return perm::read;
            break;
        case w::comm::NAMESPACE_ID:
            if (type == w::comm::StatusRequest::TYPE_ID || type == w::comm::TraceRequest::TYPE_ID) return perm::read;
            break;
        case w::mqtt::NAMESPACE_ID:
            if (type == w::mqtt::StatusRequest::TYPE_ID) return perm::read;
            if (type == w::mqtt::SettingsRequest::TYPE_ID || type == w::mqtt::SetSettingsRequest::TYPE_ID) return perm::program;
            break;
        case w::tasks::NAMESPACE_ID:
            if (type == w::tasks::TaskManagerRequest::TYPE_ID || type == w::tasks::PoolListRequest::TYPE_ID) return perm::read;
            break;
        case w::pneumatics::NAMESPACE_ID:
            if (type == w::pneumatics::PressureControlFeedbackRequest::TYPE_ID) return perm::read;
            break;
        case w::terminal::NAMESPACE_ID:
            if (type == w::terminal::LookupRequest::TYPE_ID) return perm::read;
            if (type == w::terminal::CommandRequest::TYPE_ID) return perm::admin;
            break;
        case w::plc::NAMESPACE_ID:
            switch (type) {
                case w::plc::StatusRequest::TYPE_ID:
                case w::plc::GetProjectRequest::TYPE_ID:
                case w::plc::ListProjectsRequest::TYPE_ID:
                case w::plc::WatchRequest::TYPE_ID: return perm::read;
                case w::plc::ControlRequest::TYPE_ID:  // RUN/STOP, control source, autostart
                case w::plc::WriteRequest::TYPE_ID:    // online change of a variable
                case w::plc::PutProjectRequest::TYPE_ID:
                case w::plc::DeleteProjectRequest::TYPE_ID:
                case w::plc::UnforceRequest::TYPE_ID:
                case w::plc::BreakpointsRequest::TYPE_ID:
                case w::plc::HaltRequest::TYPE_ID: return perm::program;
                case w::plc::UploadRequest::TYPE_ID:  // the program download
                case w::plc::CommitRequest::TYPE_ID: return plc_download_needs_presence ? perm::program_critical : perm::program;
                case w::plc::ForceRequest::TYPE_ID: return perm::program_critical;
                default: break;
            }
            break;
        case w::roarm::NAMESPACE_ID:
            switch (type) {
                case w::roarm::ListMissionsRequest::TYPE_ID:
                case w::roarm::GetMissionRequest::TYPE_ID:
                case w::roarm::GetMissionGpioListRequest::TYPE_ID: return perm::read;
                case w::roarm::StartTeachModeRequest::TYPE_ID:
                case w::roarm::StopTeachModeRequest::TYPE_ID:
                case w::roarm::JointJogTarget::TYPE_ID:
                case w::roarm::CartesianJogTarget::TYPE_ID:
                case w::roarm::Mission::TYPE_ID: return perm::operate;
                case w::roarm::SaveMissionRequest::TYPE_ID:
                case w::roarm::DeleteMissionRequest::TYPE_ID:
                case w::roarm::ServoPingRequest::TYPE_ID:  // commissioning: the arm rests meanwhile
                case w::roarm::ServoReadRequest::TYPE_ID:
                case w::roarm::ServoWriteRequest::TYPE_ID:
                case w::roarm::ServoSetIdRequest::TYPE_ID:
                case w::roarm::ServoServiceEndRequest::TYPE_ID: return perm::program;
                default: break;
            }
            break;
        case w::stepper::NAMESPACE_ID:
            switch (type) {
                case w::stepper::StatusRequest::TYPE_ID:
                case w::stepper::TraceRequest::TYPE_ID: return perm::read;
                case w::stepper::ManualRequest::TYPE_ID:
                case w::stepper::MoveRequest::TYPE_ID:
                case w::stepper::StopRequest::TYPE_ID:
                case w::stepper::HomeRequest::TYPE_ID: return perm::operate;
                case w::stepper::SettingsRequest::TYPE_ID:
                case w::stepper::SaveRequest::TYPE_ID:
                case w::stepper::ResetRequest::TYPE_ID: return perm::program;
                default: break;
            }
            break;
        case w::malibotti::NAMESPACE_ID:
            if (type == w::malibotti::Command::TYPE_ID) return perm::operate;
            break;
        default: break;
    }
    return perm::admin;  // not classified: closed
}

}  // namespace fcu::auth
