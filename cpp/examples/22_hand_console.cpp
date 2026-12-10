// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, one screen for the whole hand
//
// Keys call the lifecycle, send the example pose and change the settings. The screen shows
// HandState, Diagnostics, the settings in effect and the SDK log, redrawn every 100 ms. Lifecycle
// calls run on a second thread, so the screen keeps updating while home() runs.
//
// Run as: 22_hand_console [left|right] [interface=can0] [hand_model=gen2|gen2b]
// Needs a real hand and a terminal of at least 140 columns and 60 rows. Key 3 drives every finger
// into its hard stop, and keys p, i and z move the fingers. Esc or Ctrl-C ends.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <csignal>
#include <deque>
#include <future>
#include <mutex>
#include <string>
#include <vector>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
// A signal only asks the loop to stop, so the HandManager destructor still stops the hand.
std::atomic<bool> g_shutdown{false};

constexpr const char* kName = "[example22]";

// The logger name on this example's own lines in the log pane
constexpr const char* kLogger = "example22";

// The example pose in active joint order. Index and middle j1 lie outside the workspace.
const std::vector<double> kPose = {
    1.5708, 0.0,    0.0,    1.2217,  // thumb   j0 j1 j2 j3   90  0  0 70 deg
   -0.2618, 0.0,    0.0,             // index   j1 j2 j3     -15  0  0
    0.2618, 0.0,    0.0,             // middle                15  0  0
    0.0,    1.5708, 1.3963,          // ring                   0 90 80
    0.0,    1.5708, 1.3963};         // baby                   0 90 80

// How far one keypress moves a setting
constexpr double kEffortStep    = 100.0;
constexpr double kCutoffStep    = 1.0;  // Hz
constexpr double kStiffnessStep = 0.1;

// The lifecycle calls on keys 1 to 6
constexpr const char* kCallNames[] = {"connect()", "run()", "home()", "stop()", "disconnect()", "clear_fault()"};

constexpr const char* kDim    = "\033[90m";
constexpr const char* kBold   = "\033[1m";
constexpr const char* kRed    = "\033[31m";
constexpr const char* kYellow = "\033[33m";
constexpr const char* kGreen  = "\033[32m";
constexpr const char* kReset  = "\033[0m";

// The newest log lines, shown at the bottom of the screen
constexpr std::size_t   kLogLines = 8;
std::mutex              g_log_mutex;
std::deque<std::string> g_log;

// The alternate screen with single keypresses and no echo, all restored on the way out
class Screen
{
public:
  Screen() : raw_(::isatty(STDIN_FILENO) == 1)
  {
    if (raw_) {
      ::tcgetattr(STDIN_FILENO, &saved_);
      termios raw = saved_;
      raw.c_lflag &= ~(static_cast<tcflag_t>(ICANON) | static_cast<tcflag_t>(ECHO));
      raw.c_cc[VMIN]  = 0;
      raw.c_cc[VTIME] = 0;
      ::tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    }
    std::printf("\033[?1049h\033[?25l");
    std::fflush(stdout);
  }

  ~Screen()
  {
    std::printf("\033[?25h\033[?1049l");
    std::fflush(stdout);
    if (raw_) ::tcsetattr(STDIN_FILENO, TCSANOW, &saved_);
  }

  Screen(const Screen&)            = delete;
  Screen& operator=(const Screen&) = delete;

private:
  bool    raw_;
  termios saved_{};
};

// What the screen shows besides HandState and Diagnostics
struct View {
  std::string         title;               // side, interface and model
  std::vector<double> sent;                // the last joint target sent, NaN when none
  std::string         last_command{"none"};
  std::string         busy;                // the lifecycle call running, empty when none
};

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);
const char* level_name(LogLevel level);
// A colour per state: green while all is well, red on a failure
const char* color_of(HandLifecycle lifecycle);
const char* color_of(HomingState homing);
const char* color_of(Alert alert);
// One line of the screen appended to out, cleared to its end first
void append(std::string& out, const char* format, ...);
// The interval while Ok, otherwise the status in grey or red
std::string link_cell(CommsStatus status, float interval_ms);
// A value cell that shows NaN as "-"
std::string number_cell(double value, const char* format);
// Adds a line to the log pane in the layout of the SDK console log
void add_log(const char* logger, LogLevel level, std::uint16_t code, const std::string& message,
             std::chrono::system_clock::time_point time);
// Runs one lifecycle call, and puts a refusal in the log pane
void call_lifecycle(Hand& hand, int index);
// Applies one setting key, and returns false for a key that is not a setting
bool change_setting(Hand& hand, char key);
// Draws the whole screen from one copy of the state and the diagnostics
void draw(const Hand& hand, const HandState& state, const Diagnostics& diagnostics, const View& view);
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "right") ? HandSide::Right : HandSide::Left;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 3 ? argv[3] : "gen2");
  if (!hand_model) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[3]);
    return 1;
  }

  try {
    // The SDK log goes to the log pane, so it cannot write through the screen.
    set_log_to_console(false);
    set_log_callback([](const LogRecord& record) {
      if (record.level >= LogLevel::Info) add_log(record.logger.c_str(), record.level, record.code, record.message, record.time);
    });

    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;  // home() is key 3

    HandManager manager;
    Hand hand = manager.create(config);
    const HandDescription& description = hand.get_description();

    // 1) The settings start from the usage guide's examples. They take any lifecycle state.
    hand.set_max_effort({
        1000, 1000, 1000, 1000,   // thumb   a0 a1 a2 a3
         800,  800,  800,         // index   a1 a2 a3
         800,  800,  800,         // middle
         800,  800,  800,         // ring
         800,  800,  800});       // baby

    JointPositionConfig position_config;
    position_config.filter_enabled = true;
    position_config.cutoff_freq    = 10.0;      // Hz
    position_config.deadband       = 0.000873;  // rad
    hand.set_controller_config(position_config);

    JointImpedanceConfig impedance_config(description);
    impedance_config.stiffness = {
        0.8, 0.8, 0.6, 0.8,   // thumb   j0 j1 j2 j3
        0.8, 0.6, 0.8,        // index   j1 j2 j3
        0.8, 0.6, 0.8,        // middle
        0.8, 0.6, 0.8,        // ring
        0.8, 0.6, 0.8};       // baby
    hand.set_controller_config(impedance_config);

    // 2) The commands on keys p, i and z.
    JointPositionCommand position_pose(description);
    position_pose.target = kPose;
    JointImpedanceCommand impedance_pose(description);
    impedance_pose.target = kPose;
    const JointPositionCommand zero(description);

    View view;
    view.title = std::string(side == HandSide::Right ? "right" : "left") + "   " + config.interface_name + "   " +
                 to_string(*hand_model);
    view.sent.assign(description.active_joint_count, std::nan(""));
    HandState   state(description);
    Diagnostics diagnostics(description);

    {
      const Screen screen;
      std::future<void> call;  // the lifecycle call on the second thread
      struct pollfd stdin_poll = {STDIN_FILENO, POLLIN, 0};

      while (!g_shutdown.load()) {
        if (call.valid() && call.wait_for(std::chrono::seconds(0)) == std::future_status::ready) {
          call.get();
          view.busy.clear();
        }

        hand.get_state(state);
        hand.get_diagnostics(diagnostics);
        draw(hand, state, diagnostics, view);

        if (poll(&stdin_poll, 1, 100) <= 0) continue;  // nothing typed: redraw and wait again

        char       buffer[8] = {0};
        const auto count     = ::read(STDIN_FILENO, buffer, sizeof(buffer));
        if (count <= 0) break;  // Ctrl-D, or stdin closed
        const char key = buffer[0];

        // 3) A lone Esc ends. An arrow or function key also starts with Esc, with more bytes after it.
        if (key == '\033') {
          if (count == 1 && poll(&stdin_poll, 1, 50) <= 0) break;
          if (count == 1 && ::read(STDIN_FILENO, buffer, sizeof(buffer)) < 0) break;
          continue;
        }

        // 4) Keys 1 to 6 run a lifecycle call on the second thread, one at a time.
        if (key >= '1' && key <= '6') {
          if (call.valid()) {
            add_log(kLogger, LogLevel::Warn, 0, view.busy + " is still running", std::chrono::system_clock::now());
            continue;
          }
          const int index = key - '1';
          view.busy       = kCallNames[index];
          call            = std::async(std::launch::async, [&hand, index] { call_lifecycle(hand, index); });
          continue;
        }

        // 5) Commands. A refused call returns false, and the log pane shows why.
        switch (key) {
          case 'p':
            if (hand.set_command(position_pose)) {
              view.sent         = kPose;
              view.last_command = "example pose, JointPositionCommand";
            }
            break;
          case 'i':
            if (hand.set_command(impedance_pose)) {
              view.sent         = kPose;
              view.last_command = "example pose, JointImpedanceCommand";
            }
            break;
          case 'z':
            if (hand.set_command(zero)) {
              view.sent         = zero.target;
              view.last_command = "all joints 0, JointPositionCommand";
            }
            break;
          case 'l':
            if (hand.set_command(Idle{})) {
              view.sent.assign(description.active_joint_count, std::nan(""));
              view.last_command = "Idle";
            }
            break;
          default:
            change_setting(hand, key);
            break;
        }
      }
    }  // the screen closes here, before the lines below print

    // The console gets the log back before the manager logs its stop on the way out.
    set_log_callback(nullptr);
    set_log_to_console(true);
    print_line("info", "leaving, the manager stops the hand and closes the link");
  } catch (const Exception& error) {
    // Only create() throws out here. Lifecycle calls are caught on their own thread.
    print_line("error", "%s", error.what());
    return 1;
  }

  return 0;
}

namespace
{
const char* level_name(LogLevel level)
{
  switch (level) {
    case LogLevel::Trace: return "trace";
    case LogLevel::Debug: return "debug";
    case LogLevel::Info: return "info";
    case LogLevel::Warn: return "warn";
    case LogLevel::Error: return "error";
    case LogLevel::Critical: return "critical";
    case LogLevel::Off: return "off";
  }
  return "log";
}

const char* color_of(HandLifecycle lifecycle)
{
  switch (lifecycle) {
    case HandLifecycle::Disconnected: return kDim;
    case HandLifecycle::Connected: return "\033[36m";
    case HandLifecycle::Running: return "\033[1;32m";
    case HandLifecycle::Faulted: return "\033[1;31m";
  }
  return kReset;
}

const char* color_of(HomingState homing)
{
  switch (homing) {
    case HomingState::NotRun: return kDim;
    case HomingState::InProgress: return kYellow;
    case HomingState::Succeeded: return kGreen;
    case HomingState::Failed: return kRed;
  }
  return kReset;
}

const char* color_of(Alert alert)
{
  switch (alert) {
    case Alert::None: return kGreen;
    case Alert::Warn: return kYellow;
    case Alert::Error: return kRed;
  }
  return kReset;
}

void append(std::string& out, const char* format, ...)
{
  char    line[1024];
  va_list args;
  va_start(args, format);
  std::vsnprintf(line, sizeof(line), format, args);
  va_end(args);
  out += line;
  out += "\033[K\n";
}

std::string link_cell(CommsStatus status, float interval_ms)
{
  char cell[32];
  switch (status) {
    case CommsStatus::Ok:
      if (std::isnan(interval_ms)) {
        std::snprintf(cell, sizeof(cell), "%8s", "-");
      } else {
        std::snprintf(cell, sizeof(cell), "%8.2f", interval_ms);
      }
      break;
    case CommsStatus::Lost:
    case CommsStatus::Failed:
      std::snprintf(cell, sizeof(cell), "%s%8s%s", kRed, to_string(status), kReset);
      break;
    case CommsStatus::Inactive:
    default:
      std::snprintf(cell, sizeof(cell), "%s%8s%s", kDim, to_string(status), kReset);
      break;
  }
  return cell;
}

std::string number_cell(double value, const char* format)
{
  char cell[32];
  if (std::isnan(value)) {
    std::snprintf(cell, sizeof(cell), "%8s", "-");
  } else {
    std::snprintf(cell, sizeof(cell), format, value);
  }
  return cell;
}

void print_prefix(const char* level)
{
  const long long ns = std::chrono::duration_cast<std::chrono::nanoseconds>(
                           std::chrono::system_clock::now().time_since_epoch())
                           .count();
  char level_field[16];
  std::snprintf(level_field, sizeof(level_field), "[%s]", level);
  std::printf("[%lld.%09lld] %-13s %-10s ", ns / 1000000000, ns % 1000000000, kName, level_field);
}

void print_line(const char* level, const char* format, ...)
{
  print_prefix(level);
  va_list args;
  va_start(args, format);
  std::vprintf(format, args);
  va_end(args);
  std::printf("\n");
  std::fflush(stdout);
}

void add_log(const char* logger, LogLevel level, std::uint16_t code, const std::string& message,
             std::chrono::system_clock::time_point time)
{
  const long long ns =
      std::chrono::duration_cast<std::chrono::nanoseconds>(time.time_since_epoch()).count();
  const char* color = level >= LogLevel::Error ? kRed : (level == LogLevel::Warn ? kYellow : "");

  char head[96];
  char logger_field[40];
  char level_field[16];
  std::snprintf(logger_field, sizeof(logger_field), "[%s]", logger);
  std::snprintf(level_field, sizeof(level_field), "[%s]", level_name(level));
  std::snprintf(head, sizeof(head), "[%lld.%09lld] %-20s %-10s ", ns / 1000000000, ns % 1000000000, logger_field,
                level_field);
  // A fault message ends with a multi-line Diagnostics block, which the screen already draws, and one
  // pane entry must stay one line or the redraw leaves pieces of it behind
  const std::string first_line = message.substr(0, message.find('\n'));
  const std::string line = std::string(color) + head + (code == 0 ? "" : "[E" + std::to_string(code) + "] ") +
                           first_line + kReset;

  std::lock_guard<std::mutex> lock(g_log_mutex);
  g_log.push_back(line);
  while (g_log.size() > kLogLines) g_log.pop_front();
}

void call_lifecycle(Hand& hand, int index)
{
  try {
    switch (index) {
      case 0: hand.connect(); break;
      case 1: hand.run(); break;
      case 2: hand.home(); break;
      case 3: hand.stop(); break;
      case 4: hand.disconnect(); break;
      case 5: hand.clear_fault(); break;
      default: break;
    }
  } catch (const Exception& error) {
    // A refused lifecycle call throws, and the SDK does not log it at Info.
    add_log(kLogger, LogLevel::Error, 0, error.what(), std::chrono::system_clock::now());
  }
}

bool change_setting(Hand& hand, char key)
{
  switch (key) {
    case 'a':
    case 's': {
      // Max effort, the same step on every actuator.
      const double step = key == 'a' ? -kEffortStep : kEffortStep;
      std::vector<double> cap = hand.get_max_effort();
      for (double& value : cap) value = std::clamp(value + step, 0.0, 2000.0);
      hand.set_max_effort(cap);
      return true;
    }
    case 'd':
    case 'f': {
      // Cutoff of both controllers' target filter.
      const double step = key == 'd' ? -kCutoffStep : kCutoffStep;
      JointPositionConfig position = hand.get_joint_position_config();
      position.cutoff_freq         = std::max(1.0, position.cutoff_freq + step);
      hand.set_controller_config(position);
      JointImpedanceConfig impedance = hand.get_joint_impedance_config();
      impedance.cutoff_freq          = std::max(1.0, impedance.cutoff_freq + step);
      hand.set_controller_config(impedance);
      return true;
    }
    case 'g':
    case 'h': {
      // Impedance stiffness, the same step on every active joint, kept within 0..1.
      const double step = key == 'g' ? -kStiffnessStep : kStiffnessStep;
      JointImpedanceConfig impedance = hand.get_joint_impedance_config();
      for (double& value : impedance.stiffness) value = std::clamp(std::round((value + step) * 10.0) / 10.0, 0.0, 1.0);
      hand.set_controller_config(impedance);
      return true;
    }
    case 't': {
      // Both controllers' target filter on or off.
      JointPositionConfig position = hand.get_joint_position_config();
      position.filter_enabled      = !position.filter_enabled;
      hand.set_controller_config(position);
      JointImpedanceConfig impedance = hand.get_joint_impedance_config();
      impedance.filter_enabled       = position.filter_enabled;
      hand.set_controller_config(impedance);
      return true;
    }
    case 'b':
      hand.set_tactile_bias();
      return true;
    default:
      return false;
  }
}

void draw(const Hand& hand, const HandState& state, const Diagnostics& diagnostics, const View& view)
{
  const HandDescription&  description = hand.get_description();
  const CommandedState&   commanded   = state.commanded;
  const LoopHealth&       loop        = diagnostics.loop_health;
  const CommsHealth&      comms       = diagnostics.comms_health;
  const std::vector<double> cap       = hand.get_max_effort();
  const JointPositionConfig  position  = hand.get_joint_position_config();
  const JointImpedanceConfig impedance = hand.get_joint_impedance_config();
  const std::string rule(140, '-');

  std::string out = "\033[H";

  // Header and Diagnostics
  const HandInfo info = hand.get_hand_info();
  append(out, "%sAIDIN Hand Gen2%s   %s   serial %s   firmware %s", kBold, kReset, view.title.c_str(),
         info.serial_number.empty() ? "-" : info.serial_number.c_str(),
         info.firmware_version.empty() ? "-" : info.firmware_version.c_str());
  append(out, "%s%s%s", kDim, rule.c_str(), kReset);
  append(out, "LIFECYCLE  %s%-12s%s homing %s%-10s%s alert %s%-5s%s error_code %-5u rejected commands %llu   %s%s%s",
         color_of(diagnostics.lifecycle), to_string(diagnostics.lifecycle), kReset,
         color_of(diagnostics.homing_state), to_string(diagnostics.homing_state), kReset,
         color_of(diagnostics.alert), to_string(diagnostics.alert), kReset, diagnostics.error_code,
         static_cast<unsigned long long>(diagnostics.rejected_command_count), kYellow,
         view.busy.empty() ? "" : (view.busy + " running").c_str(), kReset);
  append(out, "LOOP       cycles %-12llu period %6.3f ms   compute %6.3f ms   deadline misses %s%llu%s",
         static_cast<unsigned long long>(loop.cycles), loop.period_ms, loop.compute_ms,
         loop.deadline_misses > 0 ? kYellow : "", static_cast<unsigned long long>(loop.deadline_misses), kReset);

  // Comms, one cell per frame in receive_names and transmit_names order
  std::string receive = "RECEIVE ms";
  for (std::size_t i = 0; i < comms.receive_interval_ms.size(); ++i) {
    if (i == 6) {
      append(out, "%s", receive.c_str());
      receive = "          ";
    }
    char name[24];
    std::snprintf(name, sizeof(name), "  %10s ", description.receive_names[i].c_str());
    receive += name + link_cell(comms.receive_status[i], comms.receive_interval_ms[i]);
  }
  append(out, "%s", receive.c_str());
  std::string transmit = "TRANSMIT ms";
  for (std::size_t i = 0; i < comms.transmit_interval_ms.size(); ++i) {
    char name[24];
    std::snprintf(name, sizeof(name), " %10s ", description.transmit_names[i].c_str());
    transmit += name + link_cell(comms.transmit_status[i], comms.transmit_interval_ms[i]);
  }
  append(out, "%s", transmit.c_str());
  append(out, "%s%s%s", kDim, rule.c_str(), kReset);

  // Active joints on the left, actuators on the right, one row each
  append(out, "%s%-16s %8s %8s %8s %8s %8s  | %-16s %-3s %-13s %-22s %8s %6s %6s %5s %9s%s", kDim, "JOINT (rad)",
         "sent", "applied", "measured", "rad/s", "Nm", "ACTUATOR", "on", "issue", "error", "count", "rpm", "mA",
         "cap", "setpoint", kReset);
  const std::size_t rows = std::max(description.active_joint_count, description.actuator_count);
  for (std::size_t row = 0; row < rows; ++row) {
    std::string left;
    if (row < description.active_joint_count) {
      const std::size_t joint   = description.active_joints[row];
      const double      applied = commanded.target.size() > row ? commanded.target[row] : std::nan("");
      char cells[160];
      std::snprintf(cells, sizeof(cells), "%-16s %s %s %8.3f %8.3f %8.3f", description.joint_names[joint].c_str(),
                    number_cell(view.sent[row], "%8.3f").c_str(), number_cell(applied, "%8.3f").c_str(),
                    state.joints.position_rad[joint], state.joints.velocity_rad_s[joint], state.joints.effort_Nm[joint]);
      left = cells;
    }
    std::string right;
    if (row < description.actuator_count) {
      const ActuatorHealth& health = diagnostics.actuator_health[row];
      char cells[200];
      std::snprintf(cells, sizeof(cells), "%-16s %-3s %s%-13s%s %s%-22s%s %8d %6d %6d %5.0f %s",
                    description.actuator_names[row].c_str(), health.enabled ? "on" : "off",
                    health.issue == ActuatorIssue::None ? "" : kRed, to_string(health.issue), kReset,
                    health.actuator_error_code == ActuatorErrorCode::None ? "" : kYellow,
                    to_string(health.actuator_error_code), kReset, state.actuators.position_count[row],
                    state.actuators.velocity_rpm[row], state.actuators.current_mA[row], cap[row],
                    number_cell(commanded.setpoint[row], "%9.0f").c_str());
      right = cells;
    }
    append(out, "%-61s  | %s", left.c_str(), right.c_str());
  }

  // Tactile: the largest value per area, the difference from the bias once one is set
  std::string tactile = "TACTILE    ";
  for (const TactileArea area : description.tactile_areas) {
    std::int32_t peak = 0;
    for (const std::int32_t value : state.tactile[area]) peak = std::max(peak, value);
    char cell[40];
    std::snprintf(cell, sizeof(cell), "%s %7d   ", to_string(area), peak);
    tactile += cell;
  }
  append(out, "%s", tactile.c_str());
  append(out, "%s%s%s", kDim, rule.c_str(), kReset);

  // Settings in effect, read back from the hand
  append(out, "COMMAND    %s   setpoint_mode %s   source %s", view.last_command.c_str(),
         to_string(commanded.setpoint_mode), to_string(commanded.source));
  append(out, "POSITION   filter %-3s  cutoff %5.1f Hz   deadband %.6f rad", position.filter_enabled ? "on" : "off",
         position.cutoff_freq, position.deadband);
  std::string stiffness;
  for (std::size_t i = 0; i < impedance.stiffness.size(); ++i) {
    char cell[16];
    std::snprintf(cell, sizeof(cell), "%s%.1f", (i == 4 || i == 7 || i == 10 || i == 13) ? " | " : " ", impedance.stiffness[i]);
    stiffness += cell;
  }
  append(out, "IMPEDANCE  filter %-3s  cutoff %5.1f Hz   stiffness%s", impedance.filter_enabled ? "on" : "off",
         impedance.cutoff_freq, stiffness.c_str());
  append(out, "%s%s%s", kDim, rule.c_str(), kReset);

  // Keys
  append(out, "%slifecycle%s   %s1%s connect   %s2%s run   %s3%s home   %s4%s stop   %s5%s disconnect   %s6%s clear_fault",
         kDim, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset);
  append(out, "%scommand%s     %sp%s example pose (position)   %si%s example pose (impedance)   %sz%s all joints 0   %sl%s Idle",
         kDim, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset);
  append(out, "%ssettings%s    %sa/s%s max effort -/+   %sd/f%s cutoff -/+   %sg/h%s stiffness -/+   %st%s filter on/off   "
         "%sb%s tactile bias", kDim, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset, kBold, kReset);
  append(out, "            %sEsc%s quit", kBold, kReset);
  append(out, "%s%s%s", kDim, rule.c_str(), kReset);

  // The log pane, newest last
  {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    for (const std::string& line : g_log) append(out, "%s", line.c_str());
  }
  out += "\033[J";

  std::fwrite(out.data(), 1, out.size(), stdout);
  std::fflush(stdout);
}
}  // namespace
