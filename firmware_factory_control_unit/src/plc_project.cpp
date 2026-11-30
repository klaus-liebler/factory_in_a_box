// The PLC project requests of the web UI (see plc_project.hpp); the files: plc_project_store.cpp.
#include "plc_project.hpp"

#include <algorithm>
#include <array>
#include <span>

#include "plc_project_store.hpp"
#include "web.hpp"
#include "ws_protocol.hh"

namespace fcu::plc::project {
namespace {

namespace ws = WsProtocol::plc;

constexpr std::size_t max_request = std::max({ws::PutProjectRequest::PutProjectRequest_MAX_SIZE, ws::GetProjectRequest::GetProjectRequest_MAX_SIZE,
                                               ws::ListProjectsRequest::ListProjectsRequest_MAX_SIZE,
                                               ws::DeleteProjectRequest::DeleteProjectRequest_MAX_SIZE});
constexpr std::size_t max_answer = std::max({ws::PutProjectResponse::PutProjectResponse_MAX_SIZE, ws::GetProjectResponse::GetProjectResponse_MAX_SIZE,
                                             ws::ListProjectsResponse::ListProjectsResponse_MAX_SIZE,
                                             ws::DeleteProjectResponse::DeleteProjectResponse_MAX_SIZE});

web::FrameQueue<max_request, 2> requests{"plc project"};
std::array<std::uint8_t, max_answer> answer;
std::array<std::uint8_t, 1024> chunk;  ///< a GetProject chunk (static: not on the I/O thread's stack)
std::array<Entry, 16> entries;
std::array<std::uint8_t, ws::ListProjectsResponse::ListProjectsResponse_MAX_SIZE> encoded_entries;

void put_project(WsProtocol::Responder& reply, const ws::PutProjectRequest::Payload& q) noexcept {
    const char* e = put(q.name, q.totalBytes, q.offset, {q.dataData, q.dataCount});
    reply.Send(ws::PutProjectResponse::Encode, ws::PutProjectResponse::Payload{.ok = e == nullptr, .message = e ? e : ""});
}

void get_project(WsProtocol::Responder& reply, const ws::GetProjectRequest::Payload& q) noexcept {
    std::uint32_t total = 0;
    std::size_t got = 0;
    const char* e = get(q.name, q.offset, chunk, total, got);
    reply.Send(ws::GetProjectResponse::Encode,
               ws::GetProjectResponse::Payload{.ok = e == nullptr, .totalBytes = total, .offset = q.offset, .dataData = chunk.data(),
                                               .dataCount = got, .message = e ? e : ""});
}

void list_projects(WsProtocol::Responder& reply, const ws::ListProjectsRequest::Payload& q) noexcept {
    std::size_t n = 0;
    std::uint16_t total = 0;
    const char* e = list(q.start, entries, n, total);
    std::size_t size = 0;
    for (std::size_t i = 0; i < n; ++i) {
        size = ws::AppendListProjectsResponseEntriesProjectEntryElement(
            ws::ProjectEntry::Payload{.name = entries[i].name.data(), .bytes = entries[i].bytes}, encoded_entries.data(), size,
            encoded_entries.size());
    }
    reply.Send(ws::ListProjectsResponse::Encode,
               ws::ListProjectsResponse::Payload{.ok = e == nullptr, .total = total, .entriesData = encoded_entries.data(),
                                                 .entriesCount = n, .entriesDataSize = size, .message = e ? e : ""});
}

void delete_project(WsProtocol::Responder& reply, const ws::DeleteProjectRequest::Payload& q) noexcept {
    const char* e = remove(q.name);
    reply.Send(ws::DeleteProjectResponse::Encode, ws::DeleteProjectResponse::Payload{.ok = e == nullptr, .message = e ? e : ""});
}

void handle(WsProtocol::Responder& reply, const WsProtocol::FrameHeader& h, std::span<const std::uint8_t> frame) noexcept {
    switch (h.messageTypeId) {
        case ws::PutProjectRequest::TYPE_ID:
            WsProtocol::Dispatch(reply, frame.data(), frame.size(), ws::PutProjectRequest::Decode, put_project);
            break;
        case ws::GetProjectRequest::TYPE_ID:
            WsProtocol::Dispatch(reply, frame.data(), frame.size(), ws::GetProjectRequest::Decode, get_project);
            break;
        case ws::ListProjectsRequest::TYPE_ID:
            WsProtocol::Dispatch(reply, frame.data(), frame.size(), ws::ListProjectsRequest::Decode, list_projects);
            break;
        default:
            WsProtocol::Dispatch(reply, frame.data(), frame.size(), ws::DeleteProjectRequest::Decode, delete_project);
            break;
    }
}

}  // namespace

bool post(net::Server::SessionId id, WsProtocol::Responder& reply, std::span<const std::uint8_t> frame) noexcept {
    const std::uint16_t type = reply.Request().messageTypeId;
    if (type != ws::PutProjectRequest::TYPE_ID && type != ws::GetProjectRequest::TYPE_ID && type != ws::ListProjectsRequest::TYPE_ID &&
        type != ws::DeleteProjectRequest::TYPE_ID) {
        return false;
    }
    requests.post(id, reply, frame);
    return true;
}

void cycle() noexcept {
    // one request per cycle: a chunk is one FileX write of 1 KB
    requests.drain(answer, handle, 1);
}

}  // namespace fcu::plc::project
