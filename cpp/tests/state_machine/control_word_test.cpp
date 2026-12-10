// compute_control_word: the CiA402 enable ladder and the fixed command modes
// enable_settled: the condition run() waits on

#include <array>
#include <cstdint>
#include <cstdio>

#include "hand_core/comms/state_machine/cia402.hpp"

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

using aidin_hand2::compute_control_word;
using aidin_hand2::ControlWordMode;

constexpr std::uint16_t kReady   = aidin_hand2::status_word::kReadyToSwitchOn;   // bit0
constexpr std::uint16_t kSwitched = aidin_hand2::status_word::kSwitchedOn;       // bit1
constexpr std::uint16_t kEnabled = aidin_hand2::status_word::kOperationEnabled;  // bit2
constexpr std::uint16_t kFault   = aidin_hand2::status_word::kFault;             // bit3

constexpr std::uint16_t kShutdown = aidin_hand2::control_word::kShutdown;               // 0x06
constexpr std::uint16_t kSwitchOn = aidin_hand2::control_word::kSwitchOn;               // 0x07
constexpr std::uint16_t kEnable   = aidin_hand2::control_word::kEnableOperation;        // 0x0F
constexpr std::uint16_t kHoming   = aidin_hand2::control_word::kEnableOperationHoming;  // 0x1F
constexpr std::uint16_t kReset    = aidin_hand2::control_word::kFaultReset;             // 0x80
constexpr std::uint16_t kQuick    = aidin_hand2::control_word::kQuickStop;              // 0x02

// The last control word only drives the fault reset toggle
std::uint16_t enable_cw(std::uint16_t status_word, std::uint16_t last = 0)
{
  return compute_control_word(ControlWordMode::Enable, status_word, last);
}

}  // namespace

int main()
{
  // Enable ladder: the status word picks the next step
  check(enable_cw(0) == kShutdown,               "cold(status 0) → Shutdown");
  check(enable_cw(kReady) == kSwitchOn,          "ReadyToSwitchOn → SwitchOn");
  check(enable_cw(kReady | kSwitched) == kEnable, "SwitchedOn → EnableOperation");
  check(enable_cw(kReady | kSwitched | kEnabled) == kEnable, "OperationEnabled → EnableOperation");
  // SwitchedOn and OperationEnabled take precedence over ReadyToSwitchOn
  check(enable_cw(kSwitched) == kEnable,         "SwitchedOn(no ready bit) → EnableOperation");

  // Fault: a bit7 rising edge toggle that takes precedence over every other bit
  check(enable_cw(kFault, 0) == kReset,          "fault, last!=reset → FaultReset");
  check(enable_cw(kFault, kReset) == kShutdown,  "fault, last==reset → Shutdown (falling edge)");
  check(enable_cw(kFault | kReady | kEnabled, 0) == kReset, "fault wins over enable bits");

  // Fixed command modes ignore the status word
  check(compute_control_word(ControlWordMode::Homing, 0, 0) == kHoming,          "Homing → 0x1F");
  check(compute_control_word(ControlWordMode::Homing, kFault, kReset) == kHoming, "Homing ignores fault");
  check(compute_control_word(ControlWordMode::SwitchOn, kEnabled, 0) == kSwitchOn,   "SwitchOn → 0x07 forced");
  check(compute_control_word(ControlWordMode::Shutdown, kEnabled, 0) == kShutdown,    "Shutdown → 0x06");
  check(compute_control_word(ControlWordMode::QuickStop, kEnabled, 0) == kQuick,      "QuickStop → 0x02 forced");
  check(compute_control_word(ControlWordMode::QuickStop, kFault, kReset) == kQuick,   "QuickStop ignores fault (stop first)");

  // enable_settled skips faulted and disabled actuators
  {
    using aidin_hand2::status_word::enable_settled;
    constexpr std::size_t kN = 4;
    constexpr std::uint16_t kOn = 0x27;   // Operation Enabled pattern
    constexpr std::uint16_t kOff = 0x21;  // still Ready to Switch On

    std::array<std::uint16_t, kN> status{kOn, kOn, kOn, kOn};
    std::array<std::uint16_t, kN> error{0, 0, 0, 0};
    std::array<bool, kN> disabled{false, false, false, false};
    check(enable_settled(status, error, disabled), "all enabled → settled");

    status[2] = kOff;
    check(!enable_settled(status, error, disabled), "not up, no fault → not settled (wait again)");

    error[2] = 0x8611;  // FollowingError
    check(enable_settled(status, error, disabled), "faulted actuator skipped, settled on the rest");

    disabled[2] = true;
    error[2] = 0;
    check(enable_settled(status, error, disabled), "disabled actuator always excluded");

    disabled[2] = false;
    error = {0x8611, 0x8611, 0x8611, 0x8611};
    status = {kOff, kOff, kOff, kOff};
    check(!enable_settled(status, error, disabled), "all faulted → nothing came up, not settled");

    disabled = {true, true, true, true};
    check(enable_settled(status, error, disabled), "no present actuator → nothing to wait for");
  }

  // control_word_reached: whether the drive is in the state the control word leads to
  {
    using aidin_hand2::control_word_reached;
    constexpr std::uint16_t kSwitchOnDisabled = 0x40;
    constexpr std::uint16_t kReadyState       = 0x21;
    constexpr std::uint16_t kSwitchedState    = 0x23;
    constexpr std::uint16_t kEnabledState     = 0x27;
    constexpr std::uint16_t kQuickStopActive  = 0x07;

    check(control_word_reached(kEnable, kEnabledState),    "EnableOperation reached in Operation Enabled");
    check(!control_word_reached(kEnable, kSwitchedState),  "EnableOperation not reached in Switched On");
    check(control_word_reached(kHoming, kEnabledState),    "homing start reached in Operation Enabled");
    check(control_word_reached(kSwitchOn, kSwitchedState), "SwitchOn reached in Switched On");
    check(!control_word_reached(kSwitchOn, kEnabledState), "SwitchOn not reached in Operation Enabled");
    check(control_word_reached(kShutdown, kReadyState),    "Shutdown reached in Ready to Switch On");
    check(!control_word_reached(kShutdown, kSwitchOnDisabled), "Shutdown not reached in Switch On Disabled");
    check(control_word_reached(kQuick, kQuickStopActive),  "QuickStop reached in Quick Stop Active");
    check(control_word_reached(kQuick, kSwitchOnDisabled), "QuickStop reached in Switch On Disabled");
    check(!control_word_reached(kQuick, kEnabledState),    "QuickStop not reached in Operation Enabled");
    check(control_word_reached(kQuick, kFault),            "QuickStop reached on a faulted drive, which holds no torque");
    check(!control_word_reached(kReset, kFault),           "FaultReset not reached while the fault stays");
    check(control_word_reached(kReset, kSwitchOnDisabled), "FaultReset reached once the fault clears");
  }

  if (g_failures == 0) std::printf("control_word: all passed\n");
  return g_failures == 0 ? 0 : 1;
}