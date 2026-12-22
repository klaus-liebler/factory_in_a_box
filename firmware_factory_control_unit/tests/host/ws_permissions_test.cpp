// The role table of the WebSocket requests (src/ws_permissions.hpp, docs/security.md "Roles"):
// each request type needs the role the concept gives it, the critical ones also physical presence,
// and a message the table does not know needs the admin role (closed by default).
#include <gtest/gtest.h>

#include "ws_permissions.hpp"

namespace {

namespace w = WsProtocol;
using fcu::auth::ws_permission;
using rtos::auth::Decision;
using rtos::auth::Permission;
using rtos::auth::Role;
using rtos::auth::decide;

bool same(Permission a, Permission b) { return a.least == b.least && a.presence == b.presence; }
namespace perm = rtos::auth::permission;

struct Row {
    std::uint16_t ns, type;
    Permission need;
    const char* name;
};

const Row rows[] = {
    {w::system::NAMESPACE_ID, w::system::SystemInfoRequest::TYPE_ID, perm::read, "system info"},
    {w::modbus::NAMESPACE_ID, w::modbus::GetRegistersRequest::TYPE_ID, perm::read, "read registers"},
    {w::modbus::NAMESPACE_ID, w::modbus::WriteHoldingRequest::TYPE_ID, perm::operate, "write registers"},
    {w::ethercat::NAMESPACE_ID, w::ethercat::StatusRequest::TYPE_ID, perm::read, "EtherCAT status"},
    {w::comm::NAMESPACE_ID, w::comm::StatusRequest::TYPE_ID, perm::read, "communication links"},
    {w::comm::NAMESPACE_ID, w::comm::TraceRequest::TYPE_ID, perm::read, "communication trace"},
    {w::mqtt::NAMESPACE_ID, w::mqtt::StatusRequest::TYPE_ID, perm::read, "MQTT status"},
    {w::mqtt::NAMESPACE_ID, w::mqtt::SettingsRequest::TYPE_ID, perm::program, "MQTT settings"},
    {w::mqtt::NAMESPACE_ID, w::mqtt::SetSettingsRequest::TYPE_ID, perm::program, "change the MQTT settings"},
    {w::tasks::NAMESPACE_ID, w::tasks::TaskManagerRequest::TYPE_ID, perm::read, "task list"},
    {w::tasks::NAMESPACE_ID, w::tasks::PoolListRequest::TYPE_ID, perm::read, "pool list"},
    {w::pneumatics::NAMESPACE_ID, w::pneumatics::PressureControlFeedbackRequest::TYPE_ID, perm::read, "pressure feedback"},
    {w::terminal::NAMESPACE_ID, w::terminal::LookupRequest::TYPE_ID, perm::read, "terminal completion"},
    {w::terminal::NAMESPACE_ID, w::terminal::CommandRequest::TYPE_ID, perm::admin, "terminal command"},
    {w::plc::NAMESPACE_ID, w::plc::StatusRequest::TYPE_ID, perm::read, "PLC status"},
    {w::plc::NAMESPACE_ID, w::plc::WatchRequest::TYPE_ID, perm::read, "PLC watch"},
    {w::plc::NAMESPACE_ID, w::plc::GetProjectRequest::TYPE_ID, perm::read, "PLC project upload"},
    {w::plc::NAMESPACE_ID, w::plc::ListProjectsRequest::TYPE_ID, perm::read, "PLC project list"},
    {w::plc::NAMESPACE_ID, w::plc::DeleteProjectRequest::TYPE_ID, perm::program, "PLC project delete"},
    {w::plc::NAMESPACE_ID, w::plc::ControlRequest::TYPE_ID, perm::program, "PLC run/stop"},
    {w::plc::NAMESPACE_ID, w::plc::WriteRequest::TYPE_ID, perm::program, "PLC online write"},
    {w::plc::NAMESPACE_ID, w::plc::PutProjectRequest::TYPE_ID, perm::program, "PLC project save"},
    {w::plc::NAMESPACE_ID, w::plc::BreakpointsRequest::TYPE_ID, perm::program, "breakpoints"},
    {w::plc::NAMESPACE_ID, w::plc::HaltRequest::TYPE_ID, perm::program, "halt/step"},
    {w::plc::NAMESPACE_ID, w::plc::UnforceRequest::TYPE_ID, perm::program, "unforce"},
    {w::plc::NAMESPACE_ID, w::plc::UploadRequest::TYPE_ID, perm::program_critical, "PLC download"},
    {w::plc::NAMESPACE_ID, w::plc::CommitRequest::TYPE_ID, perm::program_critical, "PLC commit"},
    {w::plc::NAMESPACE_ID, w::plc::ForceRequest::TYPE_ID, perm::program_critical, "force"},
    {w::roarm::NAMESPACE_ID, w::roarm::ListMissionsRequest::TYPE_ID, perm::read, "list missions"},
    {w::roarm::NAMESPACE_ID, w::roarm::JointJogTarget::TYPE_ID, perm::operate, "jog the arm"},
    {w::roarm::NAMESPACE_ID, w::roarm::Mission::TYPE_ID, perm::operate, "play a mission"},
    {w::roarm::NAMESPACE_ID, w::roarm::SaveMissionRequest::TYPE_ID, perm::program, "save a mission"},
    {w::roarm::NAMESPACE_ID, w::roarm::ServoSetIdRequest::TYPE_ID, perm::program, "give a servo a new ID"},
    {w::stepper::NAMESPACE_ID, w::stepper::StatusRequest::TYPE_ID, perm::read, "stepper status"},
    {w::stepper::NAMESPACE_ID, w::stepper::TraceRequest::TYPE_ID, perm::read, "SG recording of a homing"},
    {w::stepper::NAMESPACE_ID, w::stepper::MoveRequest::TYPE_ID, perm::operate, "move an axis"},
    {w::stepper::NAMESPACE_ID, w::stepper::StopRequest::TYPE_ID, perm::operate, "stop an axis"},
    {w::stepper::NAMESPACE_ID, w::stepper::SettingsRequest::TYPE_ID, perm::program, "axis settings"},
    {w::stepper::NAMESPACE_ID, w::stepper::SaveRequest::TYPE_ID, perm::program, "save axis settings"},
    {w::stepper::NAMESPACE_ID, w::stepper::ResetRequest::TYPE_ID, perm::program, "axis settings to the defaults"},
};

TEST(WsPermissions, EveryRequestHasTheRoleOfTheConcept) {
    for (const Row& r : rows) {
        EXPECT_TRUE(same(ws_permission(r.ns, r.type), r.need)) << r.name;
    }
}

TEST(WsPermissions, UnknownMessagesAndResponsesNeedAdmin) {
    EXPECT_TRUE(same(ws_permission(0xFFFF, 1), perm::admin));
    EXPECT_TRUE(same(ws_permission(w::plc::NAMESPACE_ID, 0xFFFF), perm::admin));
    // a response type sent to the device is no request: closed as well
    EXPECT_TRUE(same(ws_permission(w::modbus::NAMESPACE_ID, w::modbus::RegistersMessage::TYPE_ID), perm::admin));
    EXPECT_TRUE(same(ws_permission(w::pneumatics::NAMESPACE_ID, w::pneumatics::PressureControlFeedback::TYPE_ID), perm::admin));
}

// The escalation paths of docs/security.md: who may do the critical things, from where.
TEST(WsPermissions, RolesAndPresenceTogether) {
    const auto download = ws_permission(w::plc::NAMESPACE_ID, w::plc::UploadRequest::TYPE_ID);
    const auto write = ws_permission(w::modbus::NAMESPACE_ID, w::modbus::WriteHoldingRequest::TYPE_ID);
    EXPECT_EQ(decide({.role = Role::Observer}, write), Decision::RoleTooLow);
    EXPECT_EQ(decide({.role = Role::Operator}, write), Decision::Allowed);
    EXPECT_EQ(decide({.role = Role::Operator, .present = true}, download), Decision::RoleTooLow);
    EXPECT_EQ(decide({.role = Role::Admin}, download), Decision::PresenceRequired);     // LAN
    EXPECT_EQ(decide({.role = Role::Programmer, .present = true}, download), Decision::Allowed);  // USB
    EXPECT_EQ(decide({.role = Role::Admin, .must_change_password = true, .present = true}, write),
              Decision::PasswordChangeRequired);
}

// WebAuth:PlcDownloadWithoutPresence: download and commit need the Programmer role only, from the LAN too;
// forcing keeps the presence rule, and nothing else changes.
TEST(WsPermissions, PlcDownloadWithoutPresence) {
    const auto relaxed = [](std::uint16_t type) { return ws_permission(w::plc::NAMESPACE_ID, type, false); };
    EXPECT_TRUE(same(relaxed(w::plc::UploadRequest::TYPE_ID), perm::program));
    EXPECT_TRUE(same(relaxed(w::plc::CommitRequest::TYPE_ID), perm::program));
    EXPECT_TRUE(same(relaxed(w::plc::ForceRequest::TYPE_ID), perm::program_critical));
    EXPECT_EQ(decide({.role = Role::Programmer}, relaxed(w::plc::UploadRequest::TYPE_ID)), Decision::Allowed);  // LAN
    EXPECT_EQ(decide({.role = Role::Operator}, relaxed(w::plc::UploadRequest::TYPE_ID)), Decision::RoleTooLow);
    EXPECT_EQ(decide({.role = Role::Programmer}, relaxed(w::plc::ForceRequest::TYPE_ID)), Decision::PresenceRequired);
    for (const Row& r : rows) {
        if (r.ns == w::plc::NAMESPACE_ID && (r.type == w::plc::UploadRequest::TYPE_ID || r.type == w::plc::CommitRequest::TYPE_ID)) continue;
        EXPECT_TRUE(same(ws_permission(r.ns, r.type, false), r.need)) << r.name;
    }
}

}  // namespace
