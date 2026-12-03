#pragma once

#include <cstdint>

#include <aidin_hand2/types/state.hpp>

namespace aidin_hand2
{

// Recorded once on the transition, not repeated while the condition holds
enum class RealtimeEventKind : std::int32_t {
  // Fault the hand, FaultEntered for the causes with no detail of their own
  ReceiveSilence,
  TransmitFailure,
  ControlLoopFailure,
  FaultEntered,

  // Actuator and homing observations
  ActuatorErrorSet,
  ActuatorErrorCleared,
  HomingPhaseEntered,
  HomingCompleted,
  HomingFailed,
  HomingInterrupted,

  // The cycle a tactile bias request took effect
  TactileBiasSet,
  TactileBiasReset,

  // The cycle the link settled with a frame still missing or an actuator still silent
  LinkSettled,
};

// Fixed size POD with no strings, rendered into text by the event logging thread
struct RealtimeEvent {
  RealtimeEventKind kind{};
  std::uint64_t cycle{};

  // -1 for a whole-hand event
  std::int32_t actuator_index{-1};

  // Per kind: DecodeResult, errno, error code number, drive error code or HomingPhase, and for
  // LinkSettled the missing frames, bit i being canfd::StateFrame i
  std::int32_t detail{};

  // HomingFailed and LinkSettled: bit i is actuator i, ReceiveSilence: bit i is canfd::StateFrame i
  std::int32_t mask{};
};

// Written before Faulted is stored, so read it only after lifecycle reads Faulted
struct FaultCause {
  // A number of error_codes.hpp, 0 = none recorded
  std::uint16_t code{};
  std::uint64_t cycle{};

  // Same meaning as in RealtimeEvent
  std::int32_t detail{};
};

}  // namespace aidin_hand2
