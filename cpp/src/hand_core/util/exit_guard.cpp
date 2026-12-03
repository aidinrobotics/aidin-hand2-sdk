#include "hand_core/util/exit_guard.hpp"

#include <errno.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>

#include <array>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <string>

// flush_log
#include <aidin_hand2/logging/logging.hpp>

#include "logging/log.hpp"

namespace aidin_hand2
{

namespace
{

// Hands guarded at once in one process
constexpr std::size_t kSlotCount = 16;

// How long a handler waits for the stops before the program goes on to end or stop
constexpr long kStopWaitNanoseconds = 100000000L;

// Each is left to its default action once the hands are stopped
// Ending the program, held back in the SDK threads so an app thread takes them
constexpr int kEndSignals[] = {SIGHUP, SIGINT, SIGQUIT, SIGPIPE, SIGTERM};

// Stopping it until SIGCONT, Ctrl+Z among them, held back in the same way
constexpr int kStopSignals[] = {SIGTSTP, SIGTTIN, SIGTTOU};

// A crash, raised in the thread that caused it whatever its mask
constexpr int kCrashSignals[] = {SIGABRT, SIGBUS, SIGFPE, SIGILL, SIGSEGV};

std::array<ExitSlot, kSlotCount> g_slots;
std::terminate_handler g_previous_terminate = nullptr;

// Taken by acquire, release and the exit() handler, never by a signal handler
std::mutex g_slots_mutex;

// ------------------------------- Stop and wait ------------------------------

// Only clock_gettime, nanosleep and lock-free atomics, so a signal handler can call it
// Returns a bit per slot asked for a stop
std::uint32_t stop_moving_hands() noexcept
{
  std::uint32_t asked = 0;
  for (std::size_t i = 0; i < kSlotCount; ++i) {
    if (!g_slots[i].taken.load() || !g_slots[i].moving.load()) continue;
    g_slots[i].stop_requested.store(true);
    asked |= 1U << i;
  }
  if (asked == 0) return 0;

  timespec now{};
  clock_gettime(CLOCK_MONOTONIC, &now);
  const long deadline = now.tv_sec * 1000000000L + now.tv_nsec + kStopWaitNanoseconds;
  while (true) {
    bool moving = false;
    for (std::size_t i = 0; i < kSlotCount; ++i) {
      if ((asked & (1U << i)) && g_slots[i].moving.load()) moving = true;
    }
    clock_gettime(CLOCK_MONOTONIC, &now);
    if (!moving || now.tv_sec * 1000000000L + now.tv_nsec >= deadline) break;
    timespec pause{0, 1000000L};
    nanosleep(&pause, nullptr);
  }
  return asked;
}

// Outside a signal handler, where the logger may run
void log_stops(std::uint32_t asked, const char* event) noexcept
{
  try {
    for (std::size_t i = 0; i < kSlotCount; ++i) {
      if (!(asked & (1U << i))) continue;
      log_critical(g_slots[i].side, std::string(event) + " while running, quick stop sent");
    }
  } catch (...) {
    // Nothing may leave a handler of the program's end
  }
}

// --------------------------------- Handlers ---------------------------------

void on_terminate()
{
  log_stops(stop_moving_hands(), "std::terminate called");
  if (g_previous_terminate != nullptr) g_previous_terminate();
  std::abort();
}

// exit() destroys the static objects the hand threads use right after its handlers, so every
// open hand is closed here as its destructor would, the stop confirmed and the threads joined
void on_program_exit()
{
  try {
    std::lock_guard<std::mutex> lock(g_slots_mutex);
    for (ExitSlot& slot : g_slots) {
      if (!slot.taken.load() || slot.close == nullptr) continue;
      if (slot.moving.load()) log_warn(slot.side, "program exiting while running, closing the hand");
      slot.close(slot.owner);
    }
  } catch (...) {
    // Nothing may leave a handler of the program's end
  }
}

// quick_exit() leaves the static objects alone, so a quick stop is all it needs
void on_quick_exit()
{
  log_stops(stop_moving_hands(), "quick_exit called");
}

bool is_stop_signal(int signal_number) noexcept
{
  for (const int stop : kStopSignals) {
    if (stop == signal_number) return true;
  }
  return false;
}

void set_action(int signal_number, void (*handler)(int)) noexcept
{
  struct sigaction action{};
  action.sa_handler = handler;
  action.sa_flags = SA_RESTART;
  sigemptyset(&action.sa_mask);
  sigaction(signal_number, &action, nullptr);
}

// Back to the default action first, so the same signal again acts at once
// The process then ends or stops as it would have without the SDK
void on_signal(int signal_number)
{
  const int saved_errno = errno;
  set_action(signal_number, SIG_DFL);
  if (stop_moving_hands() != 0) {
    static const char kMessage[] = "[aidin_hand2] quick stop sent before the signal acts\n";
    const ssize_t written = write(STDERR_FILENO, kMessage, sizeof(kMessage) - 1);
    (void)written;
  }

  if (is_stop_signal(signal_number)) {
    // Stops right here until SIGCONT, then guards the next one
    sigset_t this_signal;
    sigemptyset(&this_signal);
    sigaddset(&this_signal, signal_number);
    pthread_sigmask(SIG_UNBLOCK, &this_signal, nullptr);
    raise(signal_number);
    set_action(signal_number, on_signal);
  } else {
    // Held while the handler runs, then the default action ends the process
    raise(signal_number);
  }
  errno = saved_errno;
}

// Swapped in one call, so a handler another thread installs meanwhile is put back
void guard(int signal_number, const sigset_t& blocked) noexcept
{
  struct sigaction current{};
  if (sigaction(signal_number, nullptr, &current) != 0) return;
  if ((current.sa_flags & SA_SIGINFO) != 0 || current.sa_handler != SIG_DFL) return;

  // A blocked signal is one the app reads itself with sigwait or signalfd
  if (sigismember(&blocked, signal_number) == 1) return;

  struct sigaction action{};
  action.sa_handler = on_signal;
  action.sa_flags = SA_RESTART;
  sigemptyset(&action.sa_mask);
  struct sigaction previous{};
  if (sigaction(signal_number, &action, &previous) != 0) return;
  if ((previous.sa_flags & SA_SIGINFO) != 0 || previous.sa_handler != SIG_DFL) {
    sigaction(signal_number, &previous, nullptr);
  }
}

void install_exit_handlers()
{
  // Built first, so the logger outlives the exit handler registered after it
  flush_log();
  g_previous_terminate = std::set_terminate(on_terminate);
  std::atexit(on_program_exit);
  std::at_quick_exit(on_quick_exit);
}

}  // namespace

// ----------------------------------- Slots ----------------------------------

ExitSlot* acquire_exit_slot(HandSide side, void* owner, void (*close)(void* owner)) noexcept
{
  static std::once_flag installed;
  try {
    std::call_once(installed, install_exit_handlers);
    std::lock_guard<std::mutex> lock(g_slots_mutex);
    for (ExitSlot& slot : g_slots) {
      if (slot.taken.load()) continue;
      slot.side  = side;
      slot.owner = owner;
      slot.close = close;
      slot.moving.store(false);
      slot.stop_requested.store(false);
      slot.taken.store(true);
      return &slot;
    }
  } catch (...) {
    // Unguarded rather than failing the hand
  }
  return nullptr;
}

void release_exit_slot(ExitSlot* slot) noexcept
{
  if (slot == nullptr) return;
  try {
    std::lock_guard<std::mutex> lock(g_slots_mutex);
    slot->taken.store(false);
    slot->moving.store(false);
    slot->stop_requested.store(false);
    slot->owner = nullptr;
    slot->close = nullptr;
  } catch (...) {
    // A lock that cannot be taken leaves the slot taken, which only costs one slot
  }
}

// ---------------------------------- Signals ---------------------------------

void guard_default_signals() noexcept
{
  sigset_t blocked;
  pthread_sigmask(SIG_BLOCK, nullptr, &blocked);
  for (const int signal_number : kEndSignals) guard(signal_number, blocked);
  for (const int signal_number : kStopSignals) guard(signal_number, blocked);
  for (const int signal_number : kCrashSignals) guard(signal_number, blocked);
}

sigset_t block_guarded_signals() noexcept
{
  sigset_t outside;
  sigemptyset(&outside);
  for (const int signal_number : kEndSignals) sigaddset(&outside, signal_number);
  for (const int signal_number : kStopSignals) sigaddset(&outside, signal_number);
  sigset_t previous;
  pthread_sigmask(SIG_BLOCK, &outside, &previous);
  return previous;
}

void restore_signal_mask(const sigset_t& mask) noexcept
{
  pthread_sigmask(SIG_SETMASK, &mask, nullptr);
}

}  // namespace aidin_hand2
