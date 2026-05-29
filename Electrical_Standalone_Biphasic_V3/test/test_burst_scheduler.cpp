#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include "../burst_scheduler.h"

static int g_failures = 0;
#define CHECK(cond) do { if (!(cond)) { \
  printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #cond); g_failures++; } } while (0)
#define CHECK_EQ(a, b) do { long _a=(long)(a), _b=(long)(b); if (_a != _b) { \
  printf("FAIL %s:%d  %s == %s  (%ld != %ld)\n", __FILE__, __LINE__, #a, #b, _a, _b); g_failures++; } } while (0)

static void test_clamp() {
  // phase below MIN is raised to MIN
  BurstParams p{};
  p.phase_us = 10; p.intra_period_us = 50000; p.pulses_per_burst = 10;
  burstClamp(p, 50);
  CHECK_EQ(p.phase_us, 50);

  // phase above intra_period/2 is capped so the biphasic pair fits
  BurstParams q{};
  q.phase_us = 40000; q.intra_period_us = 50000; q.pulses_per_burst = 10;
  burstClamp(q, 50);
  CHECK_EQ(q.phase_us, 25000);

  // pulses_per_burst floored to 1
  BurstParams r{};
  r.phase_us = 2000; r.intra_period_us = 50000; r.pulses_per_burst = 0;
  burstClamp(r, 50);
  CHECK_EQ(r.pulses_per_burst, 1);
}

int main() {
  test_clamp();
  if (g_failures == 0) { printf("ALL TESTS PASSED\n"); return 0; }
  printf("%d FAILURES\n", g_failures); return 1;
}
