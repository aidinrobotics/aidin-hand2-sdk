#pragma once

#include <signal.h>

#include <atomic>

#include <aidin_hand2/types/description.hpp>

// Stops the running hands when the process ends or stops without destroying them
// An uncaught exception, quick_exit() and a signal the app leaves at its default action get a
// quick stop, and exit() closes every open hand as its destructor would
// The handlers reach a hand only through static slots, so none of them reaches a destroyed one

namespace aidin_hand2
{

// One hand's flags between its RT loop and the handlers
struct ExitSlot {
  std::atomic<bool> taken{false};

  // Written by the RT loop: running, or a stop not confirmed yet
  std::atomic<bool> moving{false};

  // Written by a handler, taken by the RT loop as a stop() request
  std::atomic<bool> stop_requested{false};

  // Fixed while the slot is taken, for the log lines and the exit() handler, never read by a
  // signal handler
  HandSide side{HandSide::Left};
  void*    owner{nullptr};
  void (*close)(void* owner){nullptr};
};

// A free slot, nullptr when all are taken, which leaves that hand unguarded
// close ends owner the way its destructor does, for exit(), which destroys the static objects the
// hand's threads use right after its handlers
// The first call installs the terminate, exit and quick_exit handlers
[[nodiscard]] ExitSlot* acquire_exit_slot(HandSide side, void* owner, void (*close)(void* owner)) noexcept;
void release_exit_slot(ExitSlot* slot) noexcept;

// Puts the SDK handler on each guarded signal the calling thread neither blocks nor has a
// handler or SIG_IGN for, keeping whatever the app chose for the rest
void guard_default_signals() noexcept;

// Blocks the guarded signals other than the crashes and returns the previous mask, so the
// threads started in between leave them to the app's threads
[[nodiscard]] sigset_t block_guarded_signals() noexcept;
void restore_signal_mask(const sigset_t& mask) noexcept;

}  // namespace aidin_hand2
