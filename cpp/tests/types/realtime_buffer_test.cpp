// RealtimeBuffer: a read takes the latest write once
// Two threads: reads are never torn and never go back, lost values allowed

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <thread>

#include "types/realtime_buffer.hpp"

namespace
{

int g_failures = 0;

void check(bool ok, const char* what)
{
  if (!ok) {
    std::printf("FAIL: %s\n", what);
    ++g_failures;
  }
}

// Both fields always carry the same value
struct Pair {
  std::uint64_t a;
  std::uint64_t b;
};

void test_single_thread()
{
  aidin_hand2::RealtimeBuffer<int> tb;
  int out = -1;

  check(!tb.read(out), "initial read is false");
  check(out == -1, "failed read leaves out untouched");

  tb.write(42);
  check(tb.read(out) && out == 42, "read after write gives that value");
  check(!tb.read(out), "read after consuming is false");

  // Latest wins: values written between reads are coalesced
  tb.write(100);
  tb.write(200);
  tb.write(300);
  check(tb.read(out) && out == 300, "read after several writes gives the latest");
  check(!tb.read(out), "read after consuming the latest is false");
}

void test_spsc_no_tearing()
{
  aidin_hand2::RealtimeBuffer<Pair> tb;
  constexpr std::uint64_t kN = 2'000'000;
  std::atomic<bool> go{false};

  std::thread producer([&] {
    while (!go.load(std::memory_order_acquire)) {}
    for (std::uint64_t i = 1; i <= kN; ++i) {
      tb.write(Pair{i, i});  // a torn read shows a != b
    }
  });

  std::uint64_t reads = 0, last = 0;
  bool torn = false, regressed = false;
  go.store(true, std::memory_order_release);
  Pair p{};
  // Polls until the producer's last value is seen
  while (last < kN) {
    if (tb.read(p)) {
      ++reads;
      if (p.a != p.b) torn = true;          // torn read
      if (p.a < last) regressed = true;      // latest wins never goes back
      last = p.a;
    }
  }
  producer.join();

  check(!torn, "no tearing across two threads (a==b always)");
  check(!regressed, "observed values never decrease (latest-wins)");
  check(reads > 0, "reader saw at least one value");
  std::printf("  spsc: %llu writes, %llu reads observed (loss allowed)\n",
              (unsigned long long)kN, (unsigned long long)reads);
}

}  // namespace

int main()
{
  test_single_thread();
  test_spsc_no_tearing();
  if (g_failures == 0) {
    std::printf("realtime_buffer_test: PASS\n");
  }
  return g_failures;
}
