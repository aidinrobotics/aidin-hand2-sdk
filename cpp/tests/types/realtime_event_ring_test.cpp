// Purpose: RealtimeEventRing on one thread (FIFO, pop on an empty ring, overflow drop with
//   count_dropped, slot reuse across the wrap) and as a two-thread SPSC queue (no loss, order kept)
// Method: one thread compares push and pop results against a fixed sequence, two threads push a
//   sequence number in detail with retry and the consumer checks it has no gap and no repeat

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

#include "types/realtime_event_ring.hpp"

namespace
{

using aidin_hand2::RealtimeEvent;
using aidin_hand2::RealtimeEventKind;
using aidin_hand2::RealtimeEventRing;

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

RealtimeEvent make_event(std::int32_t sequence)
{
  return {RealtimeEventKind::ActuatorErrorSet, static_cast<std::uint64_t>(sequence),
          sequence % 16, sequence};
}

void test_fifo_and_empty()
{
  RealtimeEventRing ring;
  RealtimeEvent out{};
  out.detail = -1;

  // Empty ring, pop is false and out is untouched
  check(!ring.pop(out), "pop on an empty ring is false");
  check(out.detail == -1, "a failed pop leaves out untouched");

  // FIFO, 5 pushes come back in the same order with the same fields
  for (std::int32_t i = 0; i < 5; ++i) check(ring.push(make_event(i)), "push succeeds with room left");
  for (std::int32_t i = 0; i < 5; ++i) {
    check(ring.pop(out), "pop succeeds as many times as push");
    check(out.detail == i && out.cycle == static_cast<std::uint64_t>(i) &&
              out.actuator_index == i % 16 && out.kind == RealtimeEventKind::ActuatorErrorSet,
          "pop returns the push order and fields");
  }
  check(!ring.pop(out), "pop after draining is false");
}

void test_overflow_drop()
{
  RealtimeEventRing ring;
  const std::size_t capacity = RealtimeEventRing::kCapacity;

  // Up to the capacity push succeeds, past it the event is dropped and counted without blocking
  for (std::size_t i = 0; i < capacity; ++i)
    check(ring.push(make_event(static_cast<std::int32_t>(i))), "push within the capacity succeeds");
  for (int i = 0; i < 6; ++i) check(!ring.push(make_event(999)), "push on a full ring is false");
  check(ring.count_dropped() == 6, "count_dropped is the number dropped");

  // A dropped event leaves no trace and the rest keep their order
  RealtimeEvent out{};
  for (std::size_t i = 0; i < capacity; ++i) {
    check(ring.pop(out), "a full ring pops its capacity");
    check(out.detail == static_cast<std::int32_t>(i), "FIFO order holds after a drop");
  }
  check(!ring.pop(out), "a dropped event is never popped");

  // After draining, push works again on the reused slots
  check(ring.push(make_event(7)), "push resumes after draining");
  check(ring.pop(out) && out.detail == 7, "the resumed push pops normally");
}

void test_wraparound()
{
  RealtimeEventRing ring;
  RealtimeEvent out{};
  // Many times the capacity one in, one out, across the index wrap at kCapacity
  for (std::int32_t i = 0; i < 3000; ++i) {
    check(ring.push(make_event(i)), "wraparound push succeeds");
    check(ring.pop(out) && out.detail == i, "wraparound pop value matches");
  }
  check(ring.count_dropped() == 0, "one in, one out drops nothing");
}

void test_spsc_lossless_order()
{
  RealtimeEventRing ring;
  constexpr std::int32_t kTotal = 200000;
  std::atomic<bool> go{false};

  // The producer retries on a full ring, checking the lossless path itself
  std::thread producer([&] {
    while (!go.load(std::memory_order_acquire)) {}
    for (std::int32_t i = 0; i < kTotal; ++i) {
      while (!ring.push(make_event(i))) {}
    }
  });

  std::int32_t received = 0;
  bool out_of_order = false;
  go.store(true, std::memory_order_release);
  RealtimeEvent out{};
  while (received < kTotal) {
    if (ring.pop(out)) {
      if (out.detail != received) out_of_order = true;  // consecutive numbers, no loss or repeat
      ++received;
    }
  }
  producer.join();

  check(!out_of_order, "two-thread pop sees the push sequence in order with no gap or repeat");
  check(!ring.pop(out), "the ring is empty once everything is consumed");
  std::printf("  spsc: %d events transferred lossless in order\n", kTotal);
}

}  // namespace

int main()
{
  test_fifo_and_empty();
  test_overflow_drop();
  test_wraparound();
  test_spsc_lossless_order();
  if (g_failures == 0) {
    std::printf("realtime_event_ring_test: PASS\n");
  }
  return g_failures;
}
