#include <aidin_hand2/hand/hand.hpp>

#include <exception>
#include <memory>
#include <utility>

#include "hand_core/hand_core.hpp"
#include "hand_core/lifecycle/action_check.hpp"
#include "types/status.hpp"

namespace aidin_hand2
{

namespace
{

// Throws when the handle outlived its core
std::shared_ptr<HandCore> lock_core(const std::weak_ptr<HandCore>& core, HandSide side);

// Runs the action on the locked core and raises a failed Status as an exception
template <class Action>
void invoke(const std::weak_ptr<HandCore>& core, HandSide side, Action&& action);

using SetCall = HandCore::SetCall;

// Runs a set_*() action on the locked core, false for a refusal or any failure, which log_rejection() logs
template <class Action>
bool accept(const std::weak_ptr<HandCore>& core, HandSide side, SetCall call, const char* action,
            Action&& run) noexcept;

}  // namespace

// ------------------------------- Construction -------------------------------

Hand::Hand(std::weak_ptr<HandCore> core, HandSide side, const HandDescription* description)
: core_(std::move(core)), side_(side), description_(description)
{
}

// -------------------------------- Connection --------------------------------

void Hand::connect()
{
  guard_boundary(side_, "connect hand", [&] { invoke(core_, side_, [](HandCore& c) { return c.connect(); }); });
}

void Hand::disconnect()
{
  guard_boundary(side_, "disconnect hand", [&] { invoke(core_, side_, [](HandCore& c) { return c.disconnect(); }); });
}

void Hand::clear_fault()
{
  guard_boundary(side_, "clear fault", [&] { invoke(core_, side_, [](HandCore& c) { return c.clear_fault(); }); });
}

// -------------------------------- Operation ---------------------------------

void Hand::run()
{
  guard_boundary(side_, "run hand", [&] { invoke(core_, side_, [](HandCore& c) { return c.run(); }); });
}

void Hand::stop()
{
  guard_boundary(side_, "stop hand", [&] { invoke(core_, side_, [](HandCore& c) { return c.stop(); }); });
}

void Hand::home()
{
  guard_boundary(side_, "home hand", [&] { invoke(core_, side_, [](HandCore& c) { return c.home(); }); });
}

// --------------------------------- Command ----------------------------------

bool Hand::set_command(const Idle& command) noexcept
{
  return accept(core_, side_, SetCall::Command, "set command", [&](HandCore& c) { return c.set_command(command); });
}

bool Hand::set_command(const JointPositionCommand& command) noexcept
{
  return accept(core_, side_, SetCall::Command, "set command", [&](HandCore& c) { return c.set_command(command); });
}

bool Hand::set_command(const JointImpedanceCommand& command) noexcept
{
  return accept(core_, side_, SetCall::Command, "set command", [&](HandCore& c) { return c.set_command(command); });
}

bool Hand::set_command(const ActuatorPositionCommand& command) noexcept
{
  return accept(core_, side_, SetCall::Command, "set command", [&](HandCore& c) { return c.set_command(command); });
}

bool Hand::set_command(const ActuatorEffortCommand& command) noexcept
{
  return accept(core_, side_, SetCall::Command, "set command", [&](HandCore& c) { return c.set_command(command); });
}

// ---------------------------------- Config ----------------------------------

bool Hand::set_max_effort(double limit) noexcept
{
  return accept(core_, side_, SetCall::MaxEffort, "set max effort", [&](HandCore& c) { return c.set_max_effort(limit); });
}

bool Hand::set_max_effort(const std::vector<double>& limit) noexcept
{
  return accept(core_, side_, SetCall::MaxEffort, "set max effort", [&](HandCore& c) { return c.set_max_effort(limit); });
}

std::vector<double> Hand::get_max_effort() const
{
  return guard_boundary(side_, "read max effort", [&] { return lock_core(core_, side_)->max_effort(); });
}

bool Hand::set_controller_config(const JointPositionConfig& config) noexcept
{
  return accept(core_, side_, SetCall::ControllerConfig, "set controller config",
                [&](HandCore& c) { return c.set_controller_config(config); });
}

bool Hand::set_controller_config(const JointImpedanceConfig& config) noexcept
{
  return accept(core_, side_, SetCall::ControllerConfig, "set controller config",
                [&](HandCore& c) { return c.set_controller_config(config); });
}

JointPositionConfig Hand::get_joint_position_config() const
{
  return guard_boundary(side_, "read controller config",
                        [&] { return lock_core(core_, side_)->joint_position_config(); });
}

JointImpedanceConfig Hand::get_joint_impedance_config() const
{
  return guard_boundary(side_, "read controller config",
                        [&] { return lock_core(core_, side_)->joint_impedance_config(); });
}

bool Hand::set_workspace_clamp(WorkspaceClamp mode) noexcept
{
  return accept(core_, side_, SetCall::WorkspaceClamp, "set workspace clamp",
                [&](HandCore& c) { return c.set_workspace_clamp(mode); });
}

WorkspaceClamp Hand::get_workspace_clamp() const
{
  return guard_boundary(side_, "read workspace clamp", [&] { return lock_core(core_, side_)->workspace_clamp(); });
}

// --------------------------------- Tactile ----------------------------------

bool Hand::set_tactile_bias() noexcept
{
  return accept(core_, side_, SetCall::SetTactileBias, "set tactile bias",
                [](HandCore& c) { return c.set_tactile_bias(); });
}

bool Hand::reset_tactile_bias() noexcept
{
  return accept(core_, side_, SetCall::ResetTactileBias, "reset tactile bias",
                [](HandCore& c) { return c.reset_tactile_bias(); });
}

TactileState Hand::get_tactile_bias() const
{
  return guard_boundary(side_, "read tactile bias", [&] { return lock_core(core_, side_)->tactile_bias(); });
}

// ------------------------------- Observation --------------------------------

HandLifecycle Hand::get_lifecycle() const
{
  return guard_boundary(side_, "read lifecycle", [&] { return lock_core(core_, side_)->lifecycle(); });
}

void Hand::get_state(HandState& out) const
{
  guard_boundary(side_, "read state", [&] { lock_core(core_, side_)->state(out); });
}

void Hand::get_diagnostics(Diagnostics& out) const
{
  guard_boundary(side_, "read diagnostics", [&] { lock_core(core_, side_)->diagnostics(out); });
}

HandInfo Hand::get_hand_info() const
{
  return guard_boundary(side_, "read hand info", [&] { return lock_core(core_, side_)->hand_info(); });
}

const HandDescription& Hand::get_description() const
{
  return *description_;
}

CommandMode Hand::get_command_mode() const
{
  return guard_boundary(side_, "read command mode", [&] { return lock_core(core_, side_)->command_mode(); });
}

// --------------------------------- Helpers ----------------------------------

namespace
{

std::shared_ptr<HandCore> lock_core(const std::weak_ptr<HandCore>& core, HandSide side)
{
  auto locked = core.lock();
  if (!locked) {
    throw_if_error(side, hand_destroyed());
  }
  return locked;
}

template <class Action>
void invoke(const std::weak_ptr<HandCore>& core, HandSide side, Action&& action)
{
  throw_if_error(side, action(*lock_core(core, side)));
}

// For a refusal with no core to log through: a destroyed hand or an unexpected failure
RejectionLog& coreless_rejection_log(HandSide side, SetCall call)
{
  static RejectionLog logs[2][static_cast<std::size_t>(SetCall::WorkspaceClamp) + 1];
  return logs[side == HandSide::Left ? 0 : 1][static_cast<std::size_t>(call)];
}

// A failure while logging is dropped, so that the call still returns
void log_unexpected(HandSide side, SetCall call, const char* action, const char* detail) noexcept
{
  try {
    std::uint64_t left_out = 0;
    if (take_rejection(coreless_rejection_log(side, call), 0, error_code::kUnexpectedException, left_out)) {
      log_rejection(side, error_code::kUnexpectedException, unexpected_failure(action, detail), left_out);
    }
  } catch (...) {
  }
}

template <class Action>
bool accept(const std::weak_ptr<HandCore>& core, HandSide side, SetCall call, const char* action,
            Action&& run) noexcept
{
  try {
    // The core logs its own refusals
    if (const std::shared_ptr<HandCore> locked = core.lock()) return run(*locked).ok();

    std::uint64_t left_out = 0;
    if (take_rejection(coreless_rejection_log(side, call), 0, error_code::kHandDestroyed, left_out)) {
      log_rejection(side, error_code::kHandDestroyed, hand_destroyed().message, left_out);
    }
  } catch (const std::exception& unexpected) {
    log_unexpected(side, call, action, unexpected.what());
  } catch (...) {
    log_unexpected(side, call, action, "unknown exception");
  }
  return false;
}

}  // namespace

}  // namespace aidin_hand2
