// Task manager of the web UI (WebSocket namespace tasks): the threads with state, priority,
// stack use (painted stacks) and CPU share since the last request (kernel run statistics),
// and the memory pools (packet buffers, wolfSSL pools).
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

#include "system.hpp"
#include "ws_protocol.hh"

namespace fcu::task_monitor {

/// Creates a thread (Kernel::create_thread) that the task manager shows: its stack painted first, so
/// that the stack use can be measured. Every thread of the firmware starts this way.
void spawn(Kernel::Thread& thread, const Kernel::ThreadParams& params) noexcept;

/// Network thread: answer a tasks message (`frame`: header included).
void handle_message(WsProtocol::Responder& reply, std::span<const std::uint8_t> frame) noexcept;

/// A caller's own sample of the threads' run time, for cpu_load_permille (the task manager keeps its own).
struct LoadSample {
    std::array<std::uint64_t, KernelConfig::max_threads> cycles{};
    std::uint32_t at = 0;  ///< CycleCounter at the sample (wraps after 10.7 s at 400 MHz: sample more often)
    bool valid = false;
};
/// CPU load in per mille since the last call with `s`: the run time of every thread but the idle thread
/// (interrupts not counted). 0 on the first call.
[[nodiscard]] std::uint16_t cpu_load_permille(LoadSample& s) noexcept;

/// The fuller of the run-time memory pools (packet buffers, wolfSSL), per cent used. The rest of the RAM
/// is static: no heap at run time.
[[nodiscard]] unsigned memory_use_percent() noexcept;

/// Bytes of `stack` ever used (from the deepest touched byte).
[[nodiscard]] std::size_t stack_used(std::span<const std::byte> stack) noexcept;

}  // namespace fcu::task_monitor
