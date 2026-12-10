#include "hand_core/comms/tick_sync.hpp"

namespace aidin_hand2
{

namespace
{

// The envelope steps half way down to an early arrival and 1/64 of the way up to a late one,
// a late arrival counted at most kRiseLimitNs
constexpr std::int64_t kRiseLimitNs = 200000;
constexpr int          kRiseShift   = 6;

// An arrival this far from the envelope is far, and this many in a row re-anchor it
constexpr std::int64_t  kFarNs       = 400000;
constexpr std::uint32_t kFarArrivals = 25;

// This many arrivals in a row later than kShiftNs move the envelope to the least late of them
constexpr std::int64_t  kShiftNs       = 60000;
constexpr std::uint32_t kShiftArrivals = 8;

// Arrivals after an anchor before the envelope is used
constexpr std::uint32_t kLockArrivals = 50;

// No 0x121 for this long ends the alignment, and a gap this long re-anchors
constexpr long kStaleNs = 100000000L;

// A wakeup is at least this far ahead of the cycle's end
constexpr long kMinLeadNs = 100000L;

// The clock map's bucket length, and the change of (kernel - adapter) that is a clock jump once
// kJumpSamples frames in a row show it
constexpr std::int64_t  kMapBucketNs = 100000000;
constexpr std::int64_t  kJumpNs      = 3000000;
constexpr std::uint32_t kJumpSamples = 3;

long floor_div(long a, long b)
{
  long q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) --q;
  return q;
}

}  // namespace

void TickSync::anchor(std::int64_t mono_ns) noexcept
{
  envelope_ns_ = mono_ns;
  anchored_ = true;
  anchored_arrivals_ = 1;
  far_arrivals_ = 0;
  late_arrivals_ = 0;
}

void TickSync::reset_map(std::int64_t mono_ns, std::int64_t offset_ns) noexcept
{
  map_valid_ = true;
  map_offset_ns_ = offset_ns;
  map_bucket_start_ns_ = mono_ns;
  for (std::int64_t& bucket_min : map_bucket_min_) bucket_min = offset_ns;
  map_far_samples_ = 0;
}

void TickSync::on_frame(std::int64_t mono_ns, std::int64_t hw_ns) noexcept
{
  if (hw_ns == 0) return;
  const std::int64_t offset = mono_ns - hw_ns;
  if (!map_valid_) {
    reset_map(mono_ns, offset);
    return;
  }
  if (offset > map_offset_ns_ + kJumpNs || offset < map_offset_ns_ - kJumpNs) {
    if (++map_far_samples_ >= kJumpSamples) {
      reset_map(mono_ns, offset);
    }
    return;
  }
  map_far_samples_ = 0;

  // A new bucket every kMapBucketNs, a long silence starting the map over
  const std::int64_t elapsed = mono_ns - map_bucket_start_ns_;
  if (elapsed >= kMapBucketNs * kMapBuckets) {
    reset_map(mono_ns, offset);
    return;
  }
  if (elapsed >= kMapBucketNs) {
    const std::int64_t steps = elapsed / kMapBucketNs;
    for (std::int64_t step = 0; step < steps; ++step) {
      for (int bucket = kMapBuckets - 1; bucket > 0; --bucket) map_bucket_min_[bucket] = map_bucket_min_[bucket - 1];
      map_bucket_min_[0] = offset;
    }
    map_bucket_start_ns_ += steps * kMapBucketNs;
  }
  if (offset < map_bucket_min_[0]) map_bucket_min_[0] = offset;
  std::int64_t smallest = map_bucket_min_[0];
  for (const std::int64_t bucket_min : map_bucket_min_) {
    if (bucket_min < smallest) smallest = bucket_min;
  }
  map_offset_ns_ = smallest;
}

void TickSync::on_tick_frame(std::int64_t kernel_ns, std::int64_t hw_ns) noexcept
{
  // The adapter's stamp on the kernel clock when there is one
  // Right after an adapter clock jump the map is still the old one for a few frames: those are skipped
  if (hw_ns != 0 && map_far_samples_ > 0) {
    return;
  }
  const std::int64_t mono_ns = (hw_ns != 0 && map_valid_) ? hw_ns + map_offset_ns_ : kernel_ns;
  const std::int64_t previous_arrival = last_arrival_ns_;
  last_arrival_ns_ = mono_ns;

  if (!anchored_ || mono_ns - previous_arrival > kStaleNs || mono_ns < envelope_ns_ - kPeriodNs / 2) {
    anchor(mono_ns);
    return;
  }

  // The tick nearest the arrival, and how late the arrival is against it
  const std::int64_t ticks = floor_div(mono_ns - envelope_ns_ + kPeriodNs / 2, kPeriodNs);
  const std::int64_t predicted = envelope_ns_ + ticks * kPeriodNs;
  const std::int64_t late = mono_ns - predicted;

  far_arrivals_ = (late > kFarNs || late < -kFarNs) ? far_arrivals_ + 1 : 0;
  if (far_arrivals_ >= kFarArrivals) {
    anchor(mono_ns);
    return;
  }

  if (late > kShiftNs) {
    late_least_ns_ = (late_arrivals_ == 0 || late < late_least_ns_) ? late : late_least_ns_;
    if (++late_arrivals_ >= kShiftArrivals) {
      // Every tick of the run was late: the tick itself moved
      envelope_ns_ = predicted + late_least_ns_;
      late_arrivals_ = 0;
      if (anchored_arrivals_ < UINT32_MAX) ++anchored_arrivals_;
      return;
    }
  } else {
    late_arrivals_ = 0;
  }

  if (late < 0) {
    envelope_ns_ = predicted + late / 2;
  } else {
    envelope_ns_ = predicted + ((late < kRiseLimitNs ? late : kRiseLimitNs) >> kRiseShift);
  }
  if (anchored_arrivals_ < UINT32_MAX) ++anchored_arrivals_;
}

bool TickSync::locked(long now_ns) const noexcept
{
  return anchored_ && anchored_arrivals_ >= kLockArrivals && now_ns - last_arrival_ns_ < kStaleNs;
}

long TickSync::next_wakeup(long wake_ns, long now_ns) const noexcept
{
  long next = wake_ns + kPeriodNs;
  if (locked(now_ns)) {
    // The slot in [wake + P/2, wake + 3P/2)
    const long slot = static_cast<long>(envelope_ns_) + kOffsetNs;
    const long lower = wake_ns + kPeriodNs / 2;
    next = slot - floor_div(slot - lower, kPeriodNs) * kPeriodNs;
  }

  // An overrun skips slots, so no two cycles run back to back
  if (next < now_ns + kMinLeadNs) {
    next += (floor_div(now_ns + kMinLeadNs - next, kPeriodNs) + 1) * kPeriodNs;
  }
  return next;
}

}  // namespace aidin_hand2
