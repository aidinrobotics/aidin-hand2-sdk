// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, who owns the hand and what a Hand handle actually is
//
// HandManager owns the resources; Hand is a handle that points at them. A Hand cannot be
// copied, only moved, so each create() gives exactly one handle, and destroy() invalidates it.
// This example calls a method on that stale handle to show what that looks like.
//
// Nothing moves: no run(), no home(), no set_command(). It does not even connect, because
// ownership is decided before any CAN traffic.
//
// Run as: 01_create_and_destroy [right|left] [interface=can0] [hand_model=gen2|gen2b]
// Runs without a hand attached, since create() validates the config and allocates only.

#include <atomic>
#include <cstdio>
#include <csignal>
#include <string>
#include <utility>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// SIGINT, SIGTERM, SIGHUP and SIGTSTP are caught so that Ctrl-C, a kill or Ctrl-Z leaves through
// the destructors below rather than killing the process mid-call. Nothing here loops, so the flag
// is only read on the way out.
std::atomic<bool> g_shutdown{false};
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "left") ? HandSide::Left : HandSide::Right;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    std::fprintf(stderr, "[example] hand_model must be gen2 or gen2b, got %s\n", argv[3]);
    return 1;
  }

  // 1) The constructor rejects an empty interface name, or a side or hand model outside its enum.
  HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
  config.auto_home = false;  // nothing here asks for control, so homing never comes up

  std::printf("[example] config: interface=%s  side=%s\n\n",
              config.interface_name.c_str(),
              side == HandSide::Left ? "Left" : "Right");

  try {
    // 2) The manager holds the HandCore. It is move-only, so there is exactly one owner.
    HandManager manager;

    Hand created = manager.create(config);
    std::printf("[example] create() returned a handle, lifecycle = %s\n",
                to_string(created.get_lifecycle()));

    // 3) A Hand cannot be copied, so there is never a second handle to the same HandCore.
    //    Moving hands the one handle to a new name, and the old name is not used again.
    Hand hand = std::move(created);
    std::printf("[example] moved the handle, and the new name reads lifecycle = %s\n",
                to_string(hand.get_lifecycle()));

    // 4) destroy() releases the HandCore that this handle points at. If it were connected it
    //    would confirm the quick stop and close the link first, so a disconnect() beforehand
    //    is never required.
    manager.destroy(hand);
    std::printf("\n[example] destroy() released the HandCore\n");

    // 5) The handle is stale now. A method on it throws instead of touching freed resources.
    try {
      (void)hand.get_lifecycle();
      std::printf("[example] the handle still answered, which the SDK is not supposed to allow\n");
    } catch (const Exception& error) {
      std::printf("[example] the handle is invalid now: %s\n", error.what());
    }

    // 6) destroy_all() is the same for everything the manager owns, and the destructor does
    //    it anyway. Calling it with nothing left is harmless.
    manager.destroy_all();
    std::printf("\n[example] destroy_all() on an empty manager is a no-op\n");
  } catch (const Exception& error) {
    std::printf("\n[example] failed: %s\n", error.what());
    return 1;
  }

  std::printf("[example] done — the manager went out of scope with nothing left to release\n");
  return 0;
}
