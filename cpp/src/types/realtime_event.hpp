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
  FaultEntered,

  // Actuator observations
  ActuatorErrorSet,
  ActuatorErrorCleared,
  ActuatorEnableLost,

  // The E507 and E506 faults, each followed by one FaultActuator per actuator it names
  ErrorLimitReached,
  ErrorNotCleared,
  FaultActuator,

  // Homing observations
  HomingPhaseEntered,
  HomingCompleted,
  HomingFailed,
  HomingInterrupted,

  // The cycle a tactile bias request took effect
  TactileBiasSet,
  TactileBiasReset,

  // The cycle the link settled with a frame still missing or an actuator still silent
  LinkSettled,

  // Tactile frames seen before that went silent, and ones that arrive again, when no fault follows
  TactileLost,
  TactileRestored,

  // A 1 s mean loop period that reached the slow limit, and the first one back under it
  LoopPeriodSlow,
  LoopPeriodNormal,

  // The loop ended in Faulted, its last diagnostics waiting in a buffer of their own
  FaultRecorded,
};

// Fixed size POD with no strings, rendered into text by the event logging thread
struct RealtimeEvent {
  RealtimeEventKind kind{};
  std::uint64_t cycle{};

  // -1 for a whole-hand event
  std::int32_t actuator_index{-1};

  // Per kind, 0 for the kinds not listed
  //   ReceiveSilence                    canfd::DecodeResult
  //   TransmitFailure                   errno
  //   FaultEntered                      error code number
  //   ActuatorErrorSet                  ActuatorErrorCode
  //   FaultActuator                     ActuatorErrorCode, 0 = EnableLost
  //   HomingPhaseEntered                HomingPhase
  //   HomingCompleted, HomingFailed     HomingOutcome
  //   LinkSettled                       missing frames, bit i = canfd::StateFrame i
  //   TactileLost, TactileRestored      changed frames, bit i = canfd::StateFrame i
  //   LoopPeriodSlow, LoopPeriodNormal  mean period in us
  //   FaultRecorded                     error code number
  std::int32_t detail{};

  // Per kind, 0 for the kinds not listed
  //   ReceiveSilence                         lost frames, bit i = canfd::StateFrame i
  //   ActuatorErrorSet, ActuatorEnableLost   count in this run, 0 = not counted
  //   ErrorLimitReached, ErrorNotCleared     named actuators, bit i = actuator i
  //   FaultActuator after ErrorLimitReached  count in this run
  //   FaultActuator after ErrorNotCleared    recovery time in ms it ran out
  //   HomingFailed                           failed actuators, bit i = actuator i
  //   LinkSettled                            silent actuators, bit i = actuator i
  //   FaultRecorded                          count of the run it ended, 0 outside a run
  std::int32_t mask{};

  // CLOCK_REALTIME ns of the cycle it happened in, which its log line is written at
  std::int64_t time{};
};

// Written before Faulted is stored, read only after lifecycle reads Faulted
struct FaultCause {
  // A number of error_codes.hpp, 0 = none recorded
  std::uint16_t code{};
  std::uint64_t cycle{};

  // As in RealtimeEvent for ReceiveSilence and TransmitFailure, 0 otherwise
  std::int32_t detail{};
};

}  // namespace aidin_hand2
