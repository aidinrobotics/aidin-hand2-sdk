// Copyright (c) AIDIN ROBOTICS Inc.
// SPDX-License-Identifier: Apache-2.0

// AIDIN Hand Gen2 SDK, terminal client for 19_external_server
//
// Sends one command per key press over TCP and prints what the server answers.
// The server holds the Hand; this program only decides what to ask for.
//
// Run the server first, then: 19_external_client [host=127.0.0.1] [port=5555]

#include <arpa/inet.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <string>

namespace
{
constexpr const char* kName = "[example19]";

// Writes "[time] [name] [level] " in the layout of the SDK console log
void print_prefix(const char* level);
// One line in the layout of the SDK console log
void print_line(const char* level, const char* format, ...);
// The same line rewritten in place, for values that change while a pose is held
void print_live(const char* format, ...);

constexpr double kGripStep = 0.05;   // rad per key press
constexpr double kGripMax  = 0.60;   // beyond the reachable range the server clamps anyway

// A signal only asks the loop below to stop, so the terminal leaves raw mode on the way out
std::atomic<bool> g_shutdown{false};

termios g_saved_termios{};
bool    g_termios_saved = false;

// Raw mode so a single key press arrives without waiting for Enter
bool enter_raw_mode();
void restore_terminal();
int connect_to(const char* host, int port);
void send_line(int fd, const std::string& text);
// One status line, redrawn in place
void redraw(const std::string& state, double grip);
// Clears the status line, so the next print_line takes its place
void clear_status();
// Maps a key to the command the server understands. Returns an empty string when the
// key does nothing, so the caller can skip the send
std::string command_for(char key, double& grip);
}  // namespace

int main(int argc, char** argv)
{
  for (const int signal_number : {SIGINT, SIGTERM, SIGHUP, SIGTSTP}) {
    std::signal(signal_number, [](int) { g_shutdown.store(true); });
  }

  const char* host = argc > 1 ? argv[1] : "127.0.0.1";
  const int   port = argc > 2 ? std::atoi(argv[2]) : 5555;

  const int server = connect_to(host, port);
  if (server < 0) {
    print_line("error", "cannot reach %s:%d, start 19_external_server first", host, port);
    return 1;
  }
  if (!enter_raw_mode()) {
    print_line("error", "cannot switch the terminal to raw mode");
    ::close(server);
    return 1;
  }

  print_line("info", "c connect  d disconnect  r run  s stop  h home  f clear_fault  [ / ] grip  q quit");

  std::string state = "unknown";
  std::string rx;
  double grip = 0.0;
  bool   quit = false;
  redraw(state, grip);

  while (!quit && !g_shutdown.load()) {
    pollfd watched[2] = {{STDIN_FILENO, POLLIN, 0}, {server, POLLIN, 0}};
    // A signal makes poll() fail with EINTR, which is not a failure of its own
    if (::poll(watched, 2, 100) < 0 && !g_shutdown.load()) break;

    // 1) Key press -> command
    if (watched[0].revents & POLLIN) {
      char key = 0;
      if (::read(STDIN_FILENO, &key, 1) == 1) {
        if (key == 'q') {
          send_line(server, "quit");
          quit = true;
        } else if (const std::string command = command_for(key, grip); !command.empty()) {
          send_line(server, command);
          clear_status();
          print_line("info", "sent %s", command.c_str());
          redraw(state, grip);
        }
      }
    }

    // 2) Server line -> state or result
    if (watched[1].revents & POLLIN) {
      char buffer[256];
      const ssize_t received = ::recv(server, buffer, sizeof(buffer), 0);
      if (received <= 0) break;   // the server is gone
      rx.append(buffer, static_cast<std::size_t>(received));

      for (std::size_t end = rx.find('\n'); end != std::string::npos; end = rx.find('\n')) {
        std::string line = rx.substr(0, end);
        rx.erase(0, end + 1);
        if (!line.empty() && line.back() == '\r') line.pop_back();

        // state <lifecycle> <homing_state>, ok, or err <message>
        if (line.rfind("state ", 0) == 0) state = line.substr(6);
        clear_status();
        print_line(line.rfind("err ", 0) == 0 ? "warn" : "info", "server: %s", line.c_str());
        redraw(state, grip);
      }
    }
  }

  // Ctrl-C took the same exit as 'q', so tell the server too
  if (g_shutdown.load()) send_line(server, "quit");

  restore_terminal();
  std::printf("\n");
  ::close(server);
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

void print_live(const char* format, ...)
{
  std::printf("\r\033[K");
  print_prefix("info");
  va_list args;
  va_start(args, format);
  std::vprintf(format, args);
  va_end(args);
  std::fflush(stdout);
}

bool enter_raw_mode()
{
  if (tcgetattr(STDIN_FILENO, &g_saved_termios) != 0) return false;
  g_termios_saved = true;

  termios raw = g_saved_termios;
  raw.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
  raw.c_cc[VMIN]  = 0;
  raw.c_cc[VTIME] = 0;
  return tcsetattr(STDIN_FILENO, TCSANOW, &raw) == 0;
}

void restore_terminal()
{
  if (g_termios_saved) tcsetattr(STDIN_FILENO, TCSANOW, &g_saved_termios);
}

int connect_to(const char* host, int port)
{
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  if (fd < 0) return -1;

  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_port   = htons(static_cast<uint16_t>(port));
  if (::inet_pton(AF_INET, host, &address.sin_addr) != 1) {
    ::close(fd);
    return -1;
  }
  if (::connect(fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) != 0) {
    ::close(fd);
    return -1;
  }
  return fd;
}

void send_line(int fd, const std::string& text)
{
  const std::string payload = text + "\n";
  ::send(fd, payload.data(), payload.size(), MSG_NOSIGNAL);
}

void redraw(const std::string& state, double grip)
{
  print_live("[%s]  grip=%.2f rad", state.c_str(), grip);
}

void clear_status()
{
  std::printf("\r\033[K");
}

std::string command_for(char key, double& grip)
{
  switch (key) {
    case 'c': return "connect";
    case 'd': return "disconnect";
    case 'r': return "run";
    case 's': return "stop";
    case 'h': return "home";
    case 'f': return "clear_fault";
    case '[':
      grip = std::max(0.0, grip - kGripStep);
      return "grip " + std::to_string(grip);
    case ']':
      grip = std::min(kGripMax, grip + kGripStep);
      return "grip " + std::to_string(grip);
    default: return {};
  }
}
}  // namespace
