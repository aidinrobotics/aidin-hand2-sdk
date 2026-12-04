// Purpose: the Diagnostics::alert table, through the static HandCore::compute_alert()
// No HandCore is built, the peer calls the function directly
//   Error  Faulted, an issue on an actuator not disabled, a hand frame lost (-1) or still 0 after
//          the settle time, an actuator not disabled and not enabled while Running
//   Warn   an actuator error code with no issue, a tactile frame lost or still 0 after the settle
//          time, a mean loop period of 3 ms or more
//   None   everything else, and Disconnected always
// The side the connection mode leaves out is not read, tactile for HandOnly and the hand for
// TactileOnly
// Method: change one field of a healthy Diagnostics at a time, Error wins over Warn

#include <cstdio>

#include "hand_core/hand_core.hpp"

namespace aidin_hand2::test
{
struct HandCoreTestPeer {
  using AlertContext = HandCore::AlertContext;

  static Alert compute_alert(const DiagnosticsSnapshot& diagnostics, const AlertContext& context)
  {
    return HandCore::compute_alert(diagnostics, context);
  }
};
}  // namespace aidin_hand2::test

namespace
{
using namespace aidin_hand2;
using test::HandCoreTestPeer;
using AlertContext = HandCoreTestPeer::AlertContext;

Alert compute_alert(const DiagnosticsSnapshot& diagnostics, const AlertContext& context)
{
  return HandCoreTestPeer::compute_alert(diagnostics, context);
}

int g_failures = 0;
void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

// Connected and settled, every frame on its own period, no actuator problem
DiagnosticsSnapshot healthy(HandLifecycle lifecycle = HandLifecycle::Connected)
{
  DiagnosticsSnapshot d{};
  d.lifecycle = lifecycle;
  LinkHealth& link = d.link_health;
  link.position = link.velocity = link.current = link.status_word = 2.0f;
  link.thumb = link.index = link.middle = link.ring = link.baby = 10.0f;
  link.palm1_upper = link.palm1_lower = link.palm2 = 10.0f;
  d.loop_health.period_ms = 2.0;
  for (ActuatorHealth& actuator : d.actuator_health) {
    actuator.enabled = lifecycle == HandLifecycle::Running;
  }
  return d;
}

AlertContext context(ConnectionMode mode = ConnectionMode::HandAndTactile, bool settled = true)
{
  AlertContext c{};
  c.connection_mode = mode;
  c.settled = settled;
  return c;
}

void test_lifecycle()
{
  check(compute_alert(healthy(), context()) == Alert::None, "healthy Connected is None");
  check(compute_alert(healthy(HandLifecycle::Running), context()) == Alert::None, "healthy Running is None");
  check(compute_alert(healthy(HandLifecycle::Faulted), context()) == Alert::Error, "Faulted is Error");

  // Disconnected holds the values of the moment it closed and is still None
  DiagnosticsSnapshot d = healthy(HandLifecycle::Disconnected);
  d.actuator_health[3].issue = ActuatorIssue::NoResponse;
  d.link_health.position = -1.0f;
  check(compute_alert(d, context()) == Alert::None, "Disconnected is None");
}

void test_actuator_issue()
{
  for (int value = 1; value <= 10; ++value) {
    DiagnosticsSnapshot d = healthy();
    d.actuator_health[5].issue = static_cast<ActuatorIssue>(value);
    check(compute_alert(d, context()) == Alert::Error, "an actuator issue is Error");
  }

  // A disabled actuator is not read
  DiagnosticsSnapshot d = healthy();
  d.actuator_health[5].issue = ActuatorIssue::NoResponse;
  AlertContext c = context();
  c.disabled[5] = true;
  check(compute_alert(d, c) == Alert::None, "an issue on a disabled actuator is None");
}

void test_actuator_error_code()
{
  DiagnosticsSnapshot d = healthy(HandLifecycle::Running);
  d.actuator_health[2].actuator_error_code = ActuatorErrorCode::UnderVoltageError;
  check(compute_alert(d, context()) == Alert::Warn, "an error code with no issue is Warn");

  d.actuator_health[2].issue = ActuatorIssue::ErrorLimitReached;
  check(compute_alert(d, context()) == Alert::Error, "an error code with an issue is Error");

  DiagnosticsSnapshot disabled = healthy(HandLifecycle::Running);
  disabled.actuator_health[2].actuator_error_code = ActuatorErrorCode::HallSensorError;
  AlertContext c = context();
  c.disabled[2] = true;
  check(compute_alert(disabled, c) == Alert::None, "an error code on a disabled actuator is None");
}

void test_enabled_while_running()
{
  DiagnosticsSnapshot d = healthy(HandLifecycle::Running);
  d.actuator_health[7].enabled = false;
  check(compute_alert(d, context()) == Alert::Error, "not enabled while Running is Error");

  AlertContext c = context();
  c.disabled[7] = true;
  check(compute_alert(d, c) == Alert::None, "only a disabled actuator not enabled while Running is None");

  DiagnosticsSnapshot connected = healthy(HandLifecycle::Connected);
  connected.actuator_health[7].enabled = false;
  check(compute_alert(connected, context()) == Alert::None, "not enabled while Connected is None");
}

void test_hand_frames()
{
  float LinkHealth::*const hand_frames[] = {&LinkHealth::position, &LinkHealth::velocity,
                                            &LinkHealth::current, &LinkHealth::status_word};
  for (float LinkHealth::*frame : hand_frames) {
    DiagnosticsSnapshot lost = healthy();
    lost.link_health.*frame = -1.0f;
    check(compute_alert(lost, context()) == Alert::Error, "a lost hand frame is Error");

    DiagnosticsSnapshot never = healthy();
    never.link_health.*frame = 0.0f;
    check(compute_alert(never, context()) == Alert::Error, "a hand frame still missing after settling is Error");
    check(compute_alert(never, context(ConnectionMode::HandAndTactile, false)) == Alert::None,
          "a hand frame at 0 before settling is None");
    check(compute_alert(lost, context(ConnectionMode::TactileOnly)) == Alert::None,
          "TactileOnly does not read the hand frames");
  }
}

void test_tactile_frames()
{
  float LinkHealth::*const tactile_frames[] = {&LinkHealth::thumb,       &LinkHealth::index,
                                               &LinkHealth::middle,      &LinkHealth::ring,
                                               &LinkHealth::baby,        &LinkHealth::palm1_upper,
                                               &LinkHealth::palm1_lower, &LinkHealth::palm2};
  for (float LinkHealth::*frame : tactile_frames) {
    DiagnosticsSnapshot lost = healthy();
    lost.link_health.*frame = -1.0f;
    check(compute_alert(lost, context()) == Alert::Warn, "a lost tactile frame is Warn");

    DiagnosticsSnapshot never = healthy();
    never.link_health.*frame = 0.0f;
    check(compute_alert(never, context()) == Alert::Warn, "a tactile frame still missing after settling is Warn");
    check(compute_alert(never, context(ConnectionMode::HandAndTactile, false)) == Alert::None,
          "a tactile frame at 0 before settling is None");
    check(compute_alert(lost, context(ConnectionMode::HandOnly)) == Alert::None,
          "HandOnly does not read the tactile frames");
  }
}

void test_tactile_only_ignores_actuators()
{
  DiagnosticsSnapshot d = healthy(HandLifecycle::Connected);
  d.actuator_health[0].issue = ActuatorIssue::NoResponse;
  d.actuator_health[1].actuator_error_code = ActuatorErrorCode::OverCurrentError;
  check(compute_alert(d, context(ConnectionMode::TactileOnly)) == Alert::None,
        "TactileOnly does not read the actuators");
}

void test_loop_period()
{
  DiagnosticsSnapshot slow = healthy();
  slow.loop_health.period_ms = 3.0;
  check(compute_alert(slow, context()) == Alert::Warn, "a mean loop period of 3 ms is Warn");
  slow.loop_health.period_ms = 2.9;
  check(compute_alert(slow, context()) == Alert::None, "a mean loop period of 2.9 ms is None");
}

void test_error_wins()
{
  DiagnosticsSnapshot d = healthy(HandLifecycle::Running);
  d.loop_health.period_ms = 5.0;
  d.link_health.thumb = -1.0f;
  d.actuator_health[4].actuator_error_code = ActuatorErrorCode::OverTemperatureError;
  check(compute_alert(d, context()) == Alert::Warn, "several Warn conditions are Warn");
  d.link_health.status_word = -1.0f;
  check(compute_alert(d, context()) == Alert::Error, "Error wins over Warn");
}

}  // namespace

int main()
{
  test_lifecycle();
  test_actuator_issue();
  test_actuator_error_code();
  test_enabled_while_running();
  test_hand_frames();
  test_tactile_frames();
  test_tactile_only_ignores_actuators();
  test_loop_period();
  test_error_wins();
  if (g_failures == 0) {
    std::printf("alert_test: PASS\n");
  }
  return g_failures;
}
