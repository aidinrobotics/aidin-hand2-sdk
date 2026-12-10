#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

// SCHED_FIFO, CPU affinity and memory locking for the calling thread, best effort
// Nothing here fails the caller: what was applied comes back in a RealtimeReport

namespace aidin_hand2
{

// What apply_realtime_scheduling() got, for the connect log
struct RealtimeReport {
  // 0 = SCHED_FIFO not applied
  int  fifo_priority{0};
  int  running_cpu{-1};
  // CPUs the thread may run on after the call, as taskset lists them: "0-3,8"
  std::string allowed_cpus;
  bool memory_locked{false};
};

// Lowest stack address to lock, a fixed size below top and above the guard page
[[nodiscard]] std::uintptr_t locked_stack_floor(std::uintptr_t top);

// SCHED_FIFO and the CPU for the calling thread, cpu_affinity -1 keeps the inherited CPUs
// Locks the stack range, the object and the SDK's code in RAM, once before the loop
[[nodiscard]] RealtimeReport apply_realtime_scheduling(std::uintptr_t stack_floor,
                                                       std::uintptr_t stack_top, const void* object,
                                                       std::size_t object_size, int cpu_affinity);

// Unlocks the stack and the object, the SDK's code stays locked for the other hands
void release_realtime_memory(std::uintptr_t stack_floor, std::uintptr_t stack_top,
                             const void* object, std::size_t object_size);

}  // namespace aidin_hand2
