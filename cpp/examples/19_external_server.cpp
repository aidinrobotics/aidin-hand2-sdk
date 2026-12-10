// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, a server that lets something outside drive the lifecycle
//
// create -> loop { publish a state change -> apply one incoming command -> answer it }
// The client decides when to connect, run or stop, and this loop only carries out its commands.
// Each command is answered "ok" or "err <message>", and a lifecycle change is sent as
// "state <lifecycle> <homing_state>"
//
// Run as: 19_external_server [left|right] [interface=can0] [port=5555] [hand_model=gen2|gen2b]
// Needs a real hand. Drive it with 19_external_client, or with nc localhost 5555 and the
// commands connect / run / home / grip 0.4 / stop / disconnect / clear_fault / quit

#include <netinet/in.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <thread>

#include <aidin_hand2/aidin_hand2.hpp>

using namespace aidin_hand2;

namespace
{
constexpr const char* kName = "[example19]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);

std::atomic<bool> g_shutdown{false};
std::string       g_rx;

int open_listener(int port);
// Pulls one newline-terminated line out of the receive buffer. False while none is complete
bool read_line(int fd, std::string& line);
void send_line(int fd, const std::string& text);
// Turns one line into one SDK call. Throws Exception or std::invalid_argument on a failure,
// and returns false when the hand refused a grip
bool apply_command(Hand& hand, const std::string& line);
void wait_next_period();
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const HandSide side = (argc > 1 && std::string(argv[1]) == "right") ? HandSide::Right : HandSide::Left;
  const int      port = argc > 3 ? std::atoi(argv[3]) : 5555;
  const std::optional<HandModel> hand_model = parse_hand_model(argc > 4 ? argv[4] : "gen2");
  if (!hand_model) {
    print_line("error", "hand_model must be gen2 or gen2b, got %s", argv[4]);
    return 1;
  }

  const int listener = open_listener(port);
  if (listener < 0) {
    print_line("error", "cannot listen on port %d", port);
    return 1;
  }
  int client = -1;

  try {
    HandConfig config{argc > 2 ? argv[2] : "can0", side, *hand_model};
    config.auto_home = false;   // the client decides when to home

    // The destructor confirms the stop and closes the link on the way out
    HandManager manager;
    Hand hand = manager.create(config);

    auto last_lifecycle = HandLifecycle::Disconnected;
    auto last_homing    = HomingState::NotRun;

    print_line("info", "listening on 127.0.0.1:%d", port);

    bool greet_client = false;
    Diagnostics diagnostics(hand.get_description());

    while (!g_shutdown.load()) {
      if (client < 0) {
        client = ::accept(listener, nullptr, nullptr);
        greet_client = client >= 0;   // a fresh client has not seen the state yet
      }

      // Published apart from the commands, because the hand can fault while the client is idle
      hand.get_diagnostics(diagnostics);
      if (client >= 0 && (greet_client || diagnostics.lifecycle != last_lifecycle ||
                          diagnostics.homing_state != last_homing)) {
        send_line(client, std::string("state ") + to_string(diagnostics.lifecycle) + " " +
                              to_string(diagnostics.homing_state));
        last_lifecycle = diagnostics.lifecycle;
        last_homing    = diagnostics.homing_state;
        greet_client   = false;
      }

      std::string line;
      if (client >= 0 && read_line(client, line)) {
        try {
          send_line(client, apply_command(hand, line) ? "ok" : "err refused, the reason is in the server log");
        } catch (const Exception& error) {
          // No retry here. Whether to ask again is the client's call
          send_line(client, std::string("err ") + error.what());
        } catch (const std::invalid_argument& error) {
          send_line(client, std::string("err ") + error.what());
        }
      }
      wait_next_period();
    }
  } catch (const Exception& error) {
    print_line("error", "failed: %s", error.what());
    if (client >= 0) ::close(client);
    ::close(listener);
    return 1;
  }

  if (client >= 0) ::close(client);
  ::close(listener);
  return 0;
}

namespace
{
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

int open_listener(int port)
{
  const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
  if (fd < 0) return -1;

  int on = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &on, sizeof(on));

  sockaddr_in address{};
  address.sin_family      = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port        = htons(static_cast<uint16_t>(port));

  if (::bind(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) < 0 ||
      ::listen(fd, 1) < 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

bool read_line(int fd, std::string& line)
{
  char buffer[256];
  const ssize_t received = ::recv(fd, buffer, sizeof(buffer), MSG_DONTWAIT);
  if (received > 0) g_rx.append(buffer, static_cast<std::size_t>(received));

  const std::size_t end = g_rx.find('\n');
  if (end == std::string::npos) return false;

  line = g_rx.substr(0, end);
  g_rx.erase(0, end + 1);
  if (!line.empty() && line.back() == '\r') line.pop_back();
  return true;
}

void send_line(int fd, const std::string& text)
{
  const std::string payload = text + "\n";
  ::send(fd, payload.data(), payload.size(), MSG_NOSIGNAL);
}

bool apply_command(Hand& hand, const std::string& line)
{
  const std::size_t space = line.find(' ');
  const std::string verb  = line.substr(0, space);

  if (verb == "connect")     { hand.connect();            return true; }
  if (verb == "disconnect")  { hand.disconnect();         return true; }
  if (verb == "run")         { hand.run();                return true; }
  if (verb == "stop")        { hand.stop();               return true; }
  if (verb == "home")        { hand.home();               return true; }
  if (verb == "clear_fault") { hand.clear_fault();        return true; }
  if (verb == "quit")        { g_shutdown.store(true);    return true; }

  if (verb == "grip" && space != std::string::npos) {
    const double angle = std::atof(line.c_str() + space + 1);
    const HandDescription& description = hand.get_description();
    JointPositionCommand command(description);
    // grip drives the flexion joints only. The abduction joint is joint2 on the thumb and
    // joint1 on the other fingers
    for (std::size_t j = 0; j < description.active_joint_count; ++j) {
      const std::size_t joint = description.active_joints[j];
      const bool thumb = description.joint_finger[joint] == Finger::Thumb;
      const bool abduction = description.joint_names[joint].find(thumb ? "_joint2" : "_joint1") != std::string::npos;
      command.target[j] = abduction ? 0.0 : angle;
    }
    return hand.set_command(command);
  }

  throw std::invalid_argument("unknown command: " + line);
}

void wait_next_period()
{
  static auto next = std::chrono::steady_clock::now();
  next += std::chrono::milliseconds(20);
  std::this_thread::sleep_until(next);
}
}  // namespace
