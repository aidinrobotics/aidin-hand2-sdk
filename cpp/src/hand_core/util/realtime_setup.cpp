#include "hand_core/util/realtime_setup.hpp"

#include <link.h>
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>

namespace aidin_hand2
{

namespace
{

// Below the kernel critical threads at 99, above the PREEMPT_RT IRQ threads at 50
constexpr int kThreadPriority = 90;

// Stack kept in RAM below the loop's frame
constexpr std::uintptr_t kLockedStackBytes = 512 * 1024;

// Locks the loaded segments of the object file holding address for the rest of the process
// errno of the first failure, 0 when all are locked
int lock_segments_holding(const void* address);

// The CPUs the calling thread may run on, as taskset lists them
std::string allowed_cpus_of_this_thread();

}  // namespace

// ------------------------------ Realtime setup ------------------------------

std::uintptr_t locked_stack_floor(std::uintptr_t top)
{
  void* stack = nullptr;
  std::size_t size = 0;
  pthread_attr_t attributes;
  if (pthread_getattr_np(pthread_self(), &attributes) == 0) {
    (void)pthread_attr_getstack(&attributes, &stack, &size);
    pthread_attr_destroy(&attributes);
  }
  const auto page = static_cast<std::uintptr_t>(sysconf(_SC_PAGESIZE));
  return std::max(reinterpret_cast<std::uintptr_t>(stack) + page, top - kLockedStackBytes);
}

RealtimeReport apply_realtime_scheduling(std::uintptr_t stack_floor, std::uintptr_t stack_top,
                                         const void* object, std::size_t object_size,
                                         int cpu_affinity)
{
  // mlock also faults the pages in, and the loop takes no first-touch fault on them
  int lock_error = 0;
  if (mlock(reinterpret_cast<const void*>(stack_floor), stack_top - stack_floor) != 0) lock_error = errno;
  if (mlock(object, object_size) != 0 && lock_error == 0) lock_error = errno;
  const int code_error = lock_segments_holding(&kThreadPriority);
  if (lock_error == 0) lock_error = code_error;

  sched_param param{};
  param.sched_priority = kThreadPriority;
  const bool fifo_applied = pthread_setschedparam(pthread_self(), SCHED_FIFO, &param) == 0;

  if (cpu_affinity >= 0 && cpu_affinity < CPU_SETSIZE) {
    cpu_set_t cpu_set;
    CPU_ZERO(&cpu_set);
    CPU_SET(cpu_affinity, &cpu_set);
    (void)pthread_setaffinity_np(pthread_self(), sizeof(cpu_set), &cpu_set);
  }

  // Shown in the scheduler, affinity and memory rows of Connection Info
  RealtimeReport report{};
  report.fifo_priority = fifo_applied ? kThreadPriority : 0;
  report.running_cpu   = sched_getcpu();
  report.allowed_cpus  = allowed_cpus_of_this_thread();
  report.memory_locked = lock_error == 0;
  return report;
}

void release_realtime_memory(std::uintptr_t stack_floor, std::uintptr_t stack_top,
                             const void* object, std::size_t object_size)
{
  (void)munlock(reinterpret_cast<const void*>(stack_floor), stack_top - stack_floor);
  (void)munlock(object, object_size);
}

// --------------------------------- Helpers ----------------------------------

namespace
{

int lock_segments_holding(const void* address)
{
  struct Search {
    std::uintptr_t address;
    int error;
  } search{reinterpret_cast<std::uintptr_t>(address), 0};
  dl_iterate_phdr(
      [](dl_phdr_info* info, std::size_t, void* data) -> int {
        auto& found = *static_cast<Search*>(data);
        bool holds = false;
        for (int i = 0; i < info->dlpi_phnum; ++i) {
          const ElfW(Phdr)& segment = info->dlpi_phdr[i];
          const std::uintptr_t start = info->dlpi_addr + segment.p_vaddr;
          if (segment.p_type == PT_LOAD && found.address >= start &&
              found.address < start + segment.p_memsz) {
            holds = true;
          }
        }
        if (!holds) return 0;
        for (int i = 0; i < info->dlpi_phnum; ++i) {
          const ElfW(Phdr)& segment = info->dlpi_phdr[i];
          if (segment.p_type != PT_LOAD) continue;
          const auto* start = reinterpret_cast<const void*>(info->dlpi_addr + segment.p_vaddr);
          if (mlock(start, segment.p_memsz) != 0 && found.error == 0) found.error = errno;
        }
        return 1;
      },
      &search);
  return search.error;
}

std::string allowed_cpus_of_this_thread()
{
  cpu_set_t cpu_set;
  CPU_ZERO(&cpu_set);
  if (pthread_getaffinity_np(pthread_self(), sizeof(cpu_set), &cpu_set) != 0) return "unknown";

  // Runs of consecutive CPUs as first-last
  std::string text;
  int cpu = 0;
  while (cpu < CPU_SETSIZE) {
    if (!CPU_ISSET(cpu, &cpu_set)) {
      ++cpu;
      continue;
    }
    int last = cpu;
    while (last + 1 < CPU_SETSIZE && CPU_ISSET(last + 1, &cpu_set)) ++last;
    if (!text.empty()) text += ',';
    text += std::to_string(cpu);
    if (last > cpu) text += '-' + std::to_string(last);
    cpu = last + 1;
  }
  return text;
}

}  // namespace

}  // namespace aidin_hand2
