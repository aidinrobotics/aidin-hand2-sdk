#include "hand_core/comms/canfd/transport.hpp"

#include <linux/can/raw.h>
#include <linux/errqueue.h>
#include <linux/net_tstamp.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <string>
#include <system_error>

namespace aidin_hand2::canfd
{

namespace
{

// Two cycles of up to four frames
constexpr int kSendBufferFrames = 8;

// Socket memory one sent CAN-FD frame holds until the adapter takes it
constexpr int kFrameChargeBytes = 896;

}  // namespace

// ---------------------------------- Socket ----------------------------------

Transport::~Transport()
{
  close();
}

Status Transport::open(const std::string& interface)
{
  // Every reopen goes through close() first
  if (fd_ >= 0) {
    return {error_code::kInternalError, "CAN transport already open on '" + interface + "'"};
  }

  // The name is checked before anything CAN specific
  if (if_nametoindex(interface.c_str()) == 0) {
    return open_failure(interface, errno);
  }

  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    return open_failure(interface, errno);
  }

  const int enable_canfd = 1;
  if (::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_FD_FRAMES,
                   &enable_canfd, sizeof(enable_canfd)) < 0) {
    const int saved_errno = errno;
    ::close(fd);
    return open_failure(interface, saved_errno);
  }

  // A stalled adapter makes the next send fail with EAGAIN instead of queueing old commands
  // The kernel doubles the value it is given
  const int send_buffer_bytes = kSendBufferFrames * kFrameChargeBytes / 2;
  (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &send_buffer_bytes, sizeof(send_buffer_bytes));

  // The kernel's receive time per frame, recv() reading the clock instead when it is missing,
  // and the adapter's own time when the driver gives one
  const int timestamping = SOF_TIMESTAMPING_RX_SOFTWARE | SOF_TIMESTAMPING_SOFTWARE |
                           SOF_TIMESTAMPING_RX_HARDWARE | SOF_TIMESTAMPING_RAW_HARDWARE;
  (void)::setsockopt(fd, SOL_SOCKET, SO_TIMESTAMPING, &timestamping, sizeof(timestamping));

  // ifr_ifindex shares storage with ifr_flags, the index copied out before the next ioctl
  // An interface removed since the name check fails here with ENODEV
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, interface.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    const int saved_errno = errno;
    ::close(fd);
    return open_failure(interface, saved_errno);
  }
  const int interface_index = ifr.ifr_ifindex;

  // bind() accepts a down interface, which then stays silent
  if (::ioctl(fd, SIOCGIFFLAGS, &ifr) < 0) {
    const int saved_errno = errno;
    ::close(fd);
    return open_failure(interface, saved_errno);
  }
  if ((ifr.ifr_flags & IFF_UP) == 0) {
    ::close(fd);
    return {error_code::kInterfaceDown, "CAN interface '" + interface + "' is down"};
  }

  // fd_ stays -1 until bind() succeeds
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = interface_index;
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    const int saved_errno = errno;
    ::close(fd);
    return open_failure(interface, saved_errno);
  }

  fd_ = fd;
  return {};
}

void Transport::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

// ---------------------------------- Frames ----------------------------------

bool Transport::recv(canfd_frame& frame)
{
  if (fd_ < 0) {
    return false;
  }
  const ssize_t received_byte_count = ::recv(fd_, &frame, sizeof(canfd_frame), MSG_DONTWAIT);

  // CANFD_MTU is a CAN-FD frame, CAN_MTU a classic or error frame
  return received_byte_count == static_cast<ssize_t>(CANFD_MTU) ||
         received_byte_count == static_cast<ssize_t>(CAN_MTU);
}

bool Transport::recv(canfd_frame& frame, std::int64_t& received_ns)
{
  std::int64_t hardware_ns = 0;
  return recv(frame, received_ns, hardware_ns);
}

bool Transport::recv(canfd_frame& frame, std::int64_t& received_ns, std::int64_t& hardware_ns)
{
  if (fd_ < 0) {
    return false;
  }
  alignas(cmsghdr) char control[CMSG_SPACE(sizeof(scm_timestamping)) + CMSG_SPACE(sizeof(timespec))];
  iovec buffer{&frame, sizeof(canfd_frame)};
  msghdr message{};
  message.msg_iov = &buffer;
  message.msg_iovlen = 1;
  message.msg_control = control;
  message.msg_controllen = sizeof(control);
  const ssize_t received_byte_count = ::recvmsg(fd_, &message, MSG_DONTWAIT);
  if (received_byte_count != static_cast<ssize_t>(CANFD_MTU) &&
      received_byte_count != static_cast<ssize_t>(CAN_MTU)) {
    return false;
  }

  timespec received{};
  timespec hardware{};
  for (cmsghdr* header = CMSG_FIRSTHDR(&message); header != nullptr; header = CMSG_NXTHDR(&message, header)) {
    if (header->cmsg_level == SOL_SOCKET && header->cmsg_type == SCM_TIMESTAMPING) {
      scm_timestamping stamps{};
      std::memcpy(&stamps, CMSG_DATA(header), sizeof(stamps));
      received = stamps.ts[0];
      hardware = stamps.ts[2];
    }
  }
  // The software stamp is CLOCK_REALTIME, so the fallback reads the same clock
  if (received.tv_sec == 0 && received.tv_nsec == 0) ::clock_gettime(CLOCK_REALTIME, &received);
  received_ns = static_cast<std::int64_t>(received.tv_sec) * 1000000000LL + received.tv_nsec;
  hardware_ns = static_cast<std::int64_t>(hardware.tv_sec) * 1000000000LL + hardware.tv_nsec;
  return true;
}

bool Transport::send(const canfd_frame& frame)
{
  if (fd_ < 0) {
    return false;
  }
  const ssize_t n = ::send(fd_, &frame, sizeof(canfd_frame), MSG_DONTWAIT);
  if (n == static_cast<ssize_t>(sizeof(canfd_frame))) {
    return true;
  }

  // A short write leaves errno unset and is recorded as 0
  last_send_errno_ = (n < 0) ? errno : 0;
  return false;
}

// --------------------------------- Filters ----------------------------------

bool Transport::set_id_filters(const std::vector<can_filter>& filters)
{
  if (fd_ < 0) {
    return false;
  }
  const void* data = filters.empty() ? nullptr : filters.data();
  const socklen_t len = static_cast<socklen_t>(filters.size() * sizeof(can_filter));
  return ::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, data, len) == 0;
}

// --------------------------------- Helpers ----------------------------------

Status Transport::open_failure(const std::string& interface, int err)
{
  switch (err) {
    case ENODEV:
      return {error_code::kInterfaceNotFound, "CAN interface '" + interface + "' not found"};
    case EPERM:
    case EACCES:
      return {error_code::kSocketPermissionDenied,
              "permission denied opening CAN socket on '" + interface + "'"};
    case EAFNOSUPPORT:
    case EPROTONOSUPPORT:
      return {error_code::kCanNotSupported, "CAN not supported by the kernel"};
    case ENOPROTOOPT:
      // setsockopt(CAN_RAW_FD_FRAMES) refused the option itself
      return {error_code::kCanFdNotConfigured,
              "kernel or interface '" + interface + "' is not configured for CAN-FD (CAN_RAW_FD_FRAMES)"};
    default:
      return {error_code::kInterfaceOpenFailed,
              "CAN interface '" + interface + "' could not be opened (" + std::generic_category().message(err) + ")"};
  }
}

}  // namespace aidin_hand2::canfd
