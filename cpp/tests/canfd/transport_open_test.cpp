// Transport::open() refuses a missing or down interface, and bounds what a stalled send holds
#include <sched.h>
#include <unistd.h>

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "hand_core/comms/canfd/transport.hpp"

using namespace aidin_hand2;

namespace
{

int g_failures = 0;

// ctest reads this exit code as skipped
constexpr int kSkipped = 77;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

void test_missing_interface()
{
  canfd::Transport transport;
  const Status status = transport.open("aidin_no_if");
  check(status.code == 301, "missing interface is E301");
  check(status.message == "CAN interface 'aidin_no_if' not found",
        "missing interface message");
  check(!transport.is_open(), "missing interface leaves the transport closed");
}

// A fresh network namespace holds only lo, and it starts down
void test_down_interface()
{
  canfd::Transport transport;
  const Status status = transport.open("lo");
  std::printf("down interface: %s\n", status.message.c_str());
  check(status.code == 305, "down interface is E305");
  check(status.message == "CAN interface 'lo' is down",
        "down interface message");
  check(!transport.is_open(), "down interface leaves the transport closed");
}

bool write_file(const char* path, const std::string& text)
{
  std::FILE* file = std::fopen(path, "w");
  if (file == nullptr) return false;
  const bool written = std::fputs(text.c_str(), file) >= 0;
  return std::fclose(file) == 0 && written;
}

// Root inside the namespace, so that ip and tc run with its capabilities
bool map_root(uid_t uid, gid_t gid)
{
  return write_file("/proc/self/setgroups", "deny") &&
         write_file("/proc/self/uid_map", "0 " + std::to_string(uid) + " 1") &&
         write_file("/proc/self/gid_map", "0 " + std::to_string(gid) + " 1");
}

// A vcan whose qdisc lets almost nothing out, so every sent frame stays charged to the socket
bool make_stalled_vcan()
{
  return std::system("ip link add aidin_vcan type vcan 2>/dev/null && ip link set aidin_vcan up && "
                     "tc qdisc add dev aidin_vcan root tbf rate 8bit burst 100 limit 1000000 2>/dev/null") == 0;
}

// Two cycles of four frames fit, and the next send is refused at once instead of queueing
void test_stalled_send()
{
  canfd::Transport transport;
  const Status status = transport.open("aidin_vcan");
  check(status.ok(), "stalled vcan opens");

  canfd_frame frame{};
  frame.can_id = 0x111;
  frame.len = 64;
  int accepted = 0;
  while (accepted < 300 && transport.send(frame)) ++accepted;
  std::printf("stalled send: %d frames accepted\n", accepted);
  check(accepted >= 8 && accepted <= 16, "a stalled send holds two to four cycles of frames");
  check(transport.last_send_errno() == EAGAIN, "the send past the buffer is refused with EAGAIN");
}

}  // namespace

int main()
{
  test_missing_interface();

  // Read before unshare(), after which they read as the overflow ids
  const uid_t uid = getuid();
  const gid_t gid = getgid();

  // Needs unprivileged user namespaces, which some hosts restrict
  if (unshare(CLONE_NEWUSER | CLONE_NEWNET) != 0) {
    std::printf("transport_open: down case skipped (no user namespace)\n");
    return g_failures == 0 ? kSkipped : 1;
  }
  test_down_interface();

  // Needs the vcan module, ip and tc
  if (!map_root(uid, gid) || !make_stalled_vcan()) {
    std::printf("transport_open: stalled send case skipped (no vcan or tc)\n");
    return g_failures == 0 ? kSkipped : 1;
  }
  test_stalled_send();

  if (g_failures == 0) std::printf("transport_open: all checks passed\n");
  return g_failures == 0 ? 0 : 1;
}
