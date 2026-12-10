// The 500 Hz calls allocate nothing on the calling thread once each has run once
// A wrong length is refused with E109 and leaves the previous value in place
// A refusal repeating within 10 s allocates nothing either

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <string>
#include <thread>
#include <vector>

#include <aidin_hand2/aidin_hand2.hpp>

#include "hand_core/hand_core.hpp"
#include "tests/liveness/mock_transport.hpp"

namespace
{

thread_local bool t_counting = false;
thread_local std::size_t t_allocations = 0;

}  // namespace

// GCC takes the inlined malloc and free of the replacement pair for a mismatch
#pragma GCC diagnostic ignored "-Wmismatched-new-delete"

void* operator new(std::size_t size)
{
  if (t_counting) ++t_allocations;
  if (void* memory = std::malloc(size == 0 ? 1 : size)) return memory;
  throw std::bad_alloc();
}

void operator delete(void* memory) noexcept { std::free(memory); }
void operator delete(void* memory, std::size_t) noexcept { std::free(memory); }

namespace aidin_hand2::test
{
// The mock drives never complete a homing
struct HandCoreTestPeer {
  static void mark_homed(HandCore& core) { core.homing_state_.store(HomingState::Succeeded); }
  static void mark_unhomed(HandCore& core) { core.homing_state_.store(HomingState::NotRun); }
};
}  // namespace aidin_hand2::test

namespace
{

using namespace aidin_hand2;
using test::HandCoreTestPeer;

int g_failures = 0;

void check(bool ok, const std::string& what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what.c_str());
    ++g_failures;
  }
}

// The call is refused with E109 and logs one line naming the lengths
template <class Call>
void check_length_error(Call&& call, const std::string& message)
{
  std::vector<std::string> lines;
  set_log_callback([&lines](const LogRecord& record) {
    if (record.code == error_code::kArrayLengthInvalid) lines.push_back(record.message);
  });
  const Status status = call();
  set_log_callback(nullptr);
  check(status.code == error_code::kArrayLengthInvalid, "E109: " + message);
  check(lines == std::vector<std::string>{message}, "logged: " + message);
}

// Whether the state echo shows mode within 50 ms, state left at the last read
bool read_until(HandCore& core, HandState& state, CommandMode mode)
{
  for (int attempt = 0; attempt < 50; ++attempt) {
    core.state(state);
    if (state.commanded.command_mode == mode) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

void test_no_allocation(HandCore& core)
{
  const HandDescription& description = core.description();
  HandState state(description);
  Diagnostics diagnostics(description);
  const JointPositionCommand joint(description);
  ActuatorPositionCommand actuator(description);
  actuator.target.assign(description.actuator_count, 2000.0);

  // Each call runs once first, sizing every buffer
  bool accepted = core.set_command(joint).ok() && core.set_command(actuator).ok() && core.set_command(Idle{}).ok();
  core.state(state);
  core.diagnostics(diagnostics);
  check(accepted, "the commands are accepted");

  // A default HandState is sized by its first read, with room for the longest target
  HandState fresh;
  core.state(fresh);

  // The counter itself sees an allocation on this thread
  t_allocations = 0;
  t_counting = true;
  { const std::vector<int> probe(4); }
  t_counting = false;
  check(t_allocations == 1, "the counter sees one allocation, got " + std::to_string(t_allocations));

  // Each command shows in the echo before the next one is set
  constexpr int kRounds = 300;
  int seen_joint = 0;
  int seen_actuator = 0;
  int seen_idle = 0;
  bool lengths = true;
  t_allocations = 0;
  t_counting = true;
  for (int round = 0; round < kRounds; ++round) {
    accepted = core.set_command(joint).ok() && accepted;
    if (read_until(core, state, CommandMode::JointPosition)) {
      ++seen_joint;
      lengths = lengths && state.commanded.target.size() == description.active_joint_count;
    }
    core.state(fresh);
    accepted = core.set_command(actuator).ok() && accepted;
    if (read_until(core, state, CommandMode::ActuatorPosition)) {
      ++seen_actuator;
      lengths = lengths && state.commanded.target.size() == description.actuator_count;
    }
    core.state(fresh);
    accepted = core.set_command(Idle{}).ok() && accepted;
    if (read_until(core, state, CommandMode::Idle)) {
      ++seen_idle;
      lengths = lengths && state.commanded.target.empty();
    }
    core.diagnostics(diagnostics);
    accepted = core.set_max_effort(600.0).ok() && accepted;
  }
  t_counting = false;

  check(accepted, "every command in the loop is accepted");
  check(seen_joint == kRounds && seen_actuator == kRounds && seen_idle == kRounds,
        "every command shows in the echo, joint " + std::to_string(seen_joint) + ", actuator " +
            std::to_string(seen_actuator) + ", idle " + std::to_string(seen_idle));
  check(t_allocations == 0, "no allocation after the first calls, got " + std::to_string(t_allocations));
  check(lengths, "commanded.target is 16, 16 and 0 for the joint, actuator and Idle commands");
}

void test_length_errors(HandCore& core)
{
  const HandDescription& description = core.description();
  JointPositionCommand kept(description);
  kept.target.assign(description.active_joint_count, 0.1);
  check(core.set_command(kept).ok(), "a right length is accepted");
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  HandState before(description);
  core.state(before);
  Diagnostics diagnostics(description);
  core.diagnostics(diagnostics);
  const std::uint64_t rejected = diagnostics.rejected_command_count;

  JointPositionCommand wrong(description);
  wrong.target.assign(21, 0.0);
  check_length_error([&] { return core.set_command(wrong); }, "cannot set command: target has 21 values, expected 16");
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  HandState after(description);
  core.state(after);
  check(after.commanded.command_mode == before.commanded.command_mode &&
            after.commanded.target == before.commanded.target,
        "the previous command stays");
  core.diagnostics(diagnostics);
  check(diagnostics.rejected_command_count == rejected, "a wrong length is not a rejected command");

  const std::vector<double> max_effort = core.max_effort();
  check_length_error([&] { return core.set_max_effort(std::vector<double>(15, 500.0)); },
                     "cannot set max effort: limit has 15 values, expected 16");
  check(core.max_effort() == max_effort, "the previous max effort stays");

  const JointImpedanceConfig config = core.joint_impedance_config();
  JointImpedanceConfig empty(description);
  empty.stiffness.clear();
  check_length_error([&] { return core.set_controller_config(empty); },
                     "cannot set controller config: stiffness has 0 values, expected 16");
  check(core.joint_impedance_config().stiffness == config.stiffness, "the previous config stays");
}

// Allocations of 300 calls of a refusal that already ran once, so that only its first one is logged
template <class Call>
std::size_t allocations_of_repeated(Call&& call)
{
  call();
  t_allocations = 0;
  t_counting = true;
  for (int round = 0; round < 300; ++round) call();
  t_counting = false;
  return t_allocations;
}

// A refusal repeating within 10 s allocates nothing, only the line that logs it does
void test_repeated_refusals(HandCore& core)
{
  const HandDescription& description = core.description();
  const JointPositionCommand joint(description);
  JointPositionCommand wrong(description);
  wrong.target.assign(21, 0.0);
  JointPositionCommand broken(description);
  broken.target[0] = std::nan("");

  HandCoreTestPeer::mark_unhomed(core);
  const Status idle_unhomed = core.set_command(Idle{});
  const std::size_t not_homed = allocations_of_repeated([&] { (void)core.set_command(joint); });
  const std::size_t idle_not_homed = allocations_of_repeated([&] { (void)core.set_command(Idle{}); });
  HandCoreTestPeer::mark_homed(core);
  const std::size_t length = allocations_of_repeated([&] { (void)core.set_command(wrong); });
  const std::size_t value = allocations_of_repeated([&] { (void)core.set_command(broken); });
  const std::size_t max_effort = allocations_of_repeated([&] { (void)core.set_max_effort(std::nan("")); });

  check(idle_unhomed.code == error_code::kNotHomed,
        "Idle before homing is refused with E205, got " + std::to_string(idle_unhomed.code));
  check(not_homed == 0, "a repeated E205 refusal allocates nothing, got " + std::to_string(not_homed));
  check(idle_not_homed == 0, "a repeated E205 refusal of Idle allocates nothing, got " + std::to_string(idle_not_homed));
  check(length == 0, "a repeated E109 refusal allocates nothing, got " + std::to_string(length));
  check(value == 0, "a repeated E112 refusal allocates nothing, got " + std::to_string(value));
  check(max_effort == 0, "a repeated E105 refusal allocates nothing, got " + std::to_string(max_effort));
}

}  // namespace

int main()
{
  mock::set_mode(mock::Mode::Drives);
  HandConfig config{"mock0", HandSide::Left, HandModel::Gen2};
  config.auto_home = false;
  HandCore core(config);
  const Status connected = core.connect();
  const Status running = connected.ok() ? core.run() : connected;
  check(running.ok(), "connect() and run() on the mock drives: " + running.message);
  if (running.ok()) {
    HandCoreTestPeer::mark_homed(core);
    test_no_allocation(core);
    test_length_errors(core);
    test_repeated_refusals(core);
    (void)core.stop();
  }
  core.close();
  if (g_failures == 0) {
    std::printf("no_allocation_test: PASS\n");
  }
  return g_failures;
}
