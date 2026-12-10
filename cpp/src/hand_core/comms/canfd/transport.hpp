#pragma once

#include <linux/can.h>

#include <cstdint>
#include <string>
#include <vector>

#include "types/status.hpp"

namespace aidin_hand2::canfd
{

// Owns one SocketCAN raw socket and moves frames, one instance per thread
class Transport {
 public:
  // --------------------------------- Socket ---------------------------------

  Transport() = default;
  ~Transport();

  Transport(const Transport&) = delete;
  Transport& operator=(const Transport&) = delete;

  // Binds to an interface that is already up
  [[nodiscard]] Status open(const std::string& interface);

  // Safe to call repeatedly
  void close();

  [[nodiscard]] bool is_open() const noexcept { return fd_ >= 0; }

  // --------------------------------- Frames ---------------------------------

  // Non-blocking, one frame, false when nothing arrived
  [[nodiscard]] bool recv(canfd_frame& frame);

  // The same, with the kernel's receive time in CLOCK_REALTIME ns
  [[nodiscard]] bool recv(canfd_frame& frame, std::int64_t& received_ns);

  // The same, also with the adapter's receive time, 0 when the driver gives none
  // The adapter's clock is its own: it drifts and jumps against the kernel's
  [[nodiscard]] bool recv(canfd_frame& frame, std::int64_t& received_ns, std::int64_t& hardware_ns);

  // Non-blocking, one frame, false when the TX queue is full or the send failed
  [[nodiscard]] bool send(const canfd_frame& frame);

  // errno of the last failed send, 0 when none failed or it was a short write
  [[nodiscard]] int last_send_errno() const noexcept { return last_send_errno_; }

  // -------------------------------- Filters ---------------------------------

  // Installs the kernel CAN ID filters, an empty list blocking every frame
  // False with errno set on failure
  [[nodiscard]] bool set_id_filters(const std::vector<can_filter>& filters);

 private:
  // Turns an open() errno into an E3xx Status naming the cause
  static Status open_failure(const std::string& interface, int err);

  // CAN raw socket, -1 when closed
  int fd_{-1};

  // Written only on a failed send
  int last_send_errno_{0};
};

}  // namespace aidin_hand2::canfd