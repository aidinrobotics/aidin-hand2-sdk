#pragma once

#include <signal.h>

#include <atomic>

#include <aidin_hand2/types/description.hpp>

// Stops the running hands when the process ends or stops without destroying them
// std::terminate, quick_exit() and default-action signals quick stop, exit() closes hands
// A handler reaches a hand only through a taken slot

namespace aidin_hand2
{

// One hand's flags between its RT loop and the handlers
struct ExitSlot {
  std::atomic<bool> taken{false};

  // Written by the RT loop: running, or a stop not confirmed yet
  std::atomic<bool> moving{false};

  // Written by a handler, taken by the RT loop as a stop() request
  std::atomic<bool> stop_requested{false};

  // Fixed while the slot is taken, never read by a signal handler
  HandSide side{HandSide::Left};
  void*    owner{nullptr};
  void (*close)(void* owner){nullptr};
};

// A free slot or nullptr, the first call also installing the exit handlers
// close ends owner as its destructor does, called from the exit() handler
[[nodiscard]] ExitSlot* acquire_exit_slot(HandSide side, void* owner, void (*close)(void* owner)) noexcept;
void release_exit_slot(ExitSlot* slot) noexcept;

// Puts the SDK handler on each guarded signal left at SIG_DFL and unblocked in this thread
void guard_default_signals() noexcept;

// Blocks the end and stop signals, inherited by the threads started before the restore
[[nodiscard]] sigset_t block_guarded_signals() noexcept;
void restore_signal_mask(const sigset_t& mask) noexcept;

}  // namespace aidin_hand2
