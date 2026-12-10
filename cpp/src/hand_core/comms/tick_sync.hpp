#pragma once

#include <cstdint>

namespace aidin_hand2
{

// Follows the hand's 2 ms state tick and places the control loop's wakeups a fixed offset after it
//
// The hand gateway puts its state frames 0x121..0x124 into a three slot FDCAN TX FIFO at each tick,
// retries 0x124 once about 0.4 ms later and then drops it. A command frame on the bus at the tick
// holds 0x121 back, the FIFO is still full at the retry, and 0x124 is lost. A loop on its own 2 ms
// clock drifts against the hand's and passes through that window again and again.
//
// The tick is the lower envelope of the arrival times of 0x121, the first frame of each tick, on
// CLOCK_MONOTONIC. The envelope drops fast to an early arrival and rises slowly, so a single 0x121
// held back by the bus does not move it. While commands flow, the gateway's ticks can all move later
// by up to about 1 ms and drift back over seconds; a run of late arrivals moves the envelope at once.
//
// The kernel receive time carries the USB delay, which varies by up to about 1 ms. When the adapter
// stamps frames itself, the arrival is its stamp moved onto CLOCK_MONOTONIC by the smallest
// (kernel time - adapter time) of all frames over the last 0.2..0.3 s, which is the bus time plus the
// shortest USB delay. The adapter clock drifts and jumps against the kernel's; a jump resets the map.
class TickSync {
 public:
  static constexpr long kPeriodNs = 2000000L;

  // The wakeup after the tick's 0x121 arrival envelope
  // 450 us puts the first command frame about 0.5 ms after the end of 0x121, behind the hand's bundle and
  // about 1.5 ms ahead of the next tick. Measured on a Gen2 hand: write() 0.6..1.05 ms before a 0x121 loses
  // 0x124 in up to 64 % of ticks; the gateway's tick can jump up to about 1 ms later at once while commands flow,
  // and from this offset a jump has to exceed about 1 ms before the commands land in front of it
  static constexpr long kOffsetNs = 450000L;

  // Forgets the tick, for a new session
  void reset() noexcept { *this = TickSync{}; }

  // Any received frame, mono_ns its kernel receive time on CLOCK_MONOTONIC, hw_ns the adapter's or 0
  void on_frame(std::int64_t mono_ns, std::int64_t hw_ns) noexcept;

  // The tick frame, after on_frame() for the same frame
  void on_tick_frame(std::int64_t mono_ns, std::int64_t hw_ns) noexcept;

  // Whether the envelope has enough arrivals and the last one is recent
  [[nodiscard]] bool locked(long now_ns) const noexcept;

  // The wakeup after a cycle that was due at wake_ns and ends at now_ns
  // Aligned: the tick slot about one period after wake_ns, later ones when the cycle overran
  // Not aligned: wake_ns + one period, an overrun skipping slots instead of running cycles back to back
  [[nodiscard]] long next_wakeup(long wake_ns, long now_ns) const noexcept;

 private:
  void anchor(std::int64_t mono_ns) noexcept;
  void reset_map(std::int64_t mono_ns, std::int64_t offset_ns) noexcept;

  // A tick envelope time, envelope_ns_ + k * kPeriodNs being the ticks around it
  std::int64_t envelope_ns_{0};
  bool         anchored_{false};

  // Arrivals since the last anchor, the envelope trusted from kLockArrivals on
  std::uint32_t anchored_arrivals_{0};

  // Consecutive arrivals far from the envelope, which re-anchor it once there are enough
  std::uint32_t far_arrivals_{0};

  // Consecutive late arrivals and the least late of them, which move the envelope once there are enough
  std::uint32_t late_arrivals_{0};
  std::int64_t  late_least_ns_{0};

  std::int64_t  last_arrival_ns_{0};

  // Adapter clock to CLOCK_MONOTONIC: the smallest (kernel - adapter) per bucket, over the last buckets
  static constexpr int kMapBuckets = 3;
  bool          map_valid_{false};
  std::int64_t  map_offset_ns_{0};
  std::int64_t  map_bucket_start_ns_{0};
  std::int64_t  map_bucket_min_[kMapBuckets]{};
  std::uint32_t map_far_samples_{0};
};

}  // namespace aidin_hand2
