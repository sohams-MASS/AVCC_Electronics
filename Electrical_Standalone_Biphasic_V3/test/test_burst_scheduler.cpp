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

static void test_arm() {
  BurstParams p{};
  p.phase_us = 2000; p.intra_period_us = 50000; p.pulses_per_burst = 10;
  p.inter_burst_us = 9500000; p.pos_code = 255; p.neg_code = 0; p.neu_code = 128;

  // cathodic-first and alternating start with -V (down) leading
  p.polarity_mode = POL_CATHODIC_FIRST;
  CHECK(burstStartLeadNeg(p.polarity_mode) == true);
  p.polarity_mode = POL_ALTERNATING;
  CHECK(burstStartLeadNeg(p.polarity_mode) == true);
  // anodic-first starts with +V (up) leading
  p.polarity_mode = POL_ANODIC_FIRST;
  CHECK(burstStartLeadNeg(p.polarity_mode) == false);

  // burstArm initializes the state cleanly
  BurstState s{};
  p.polarity_mode = POL_CATHODIC_FIRST;
  burstArm(s, p, 1000);
  CHECK_EQ(s.phase, PH_LOBE_A);
  CHECK_EQ(s.pulseIdx, 0);
  CHECK(s.leadNeg == true);
  CHECK_EQ(s.nextEdge_us, 1000);
}

static void test_one_burst_cathodic() {
  BurstParams p{};
  p.phase_us = 2000; p.intra_period_us = 50000; p.pulses_per_burst = 10;
  p.inter_burst_us = 9500000; p.pos_code = 255; p.neg_code = 0; p.neu_code = 128;
  p.polarity_mode = POL_CATHODIC_FIRST;

  BurstState s{};
  burstArm(s, p, 0);

  // Walk all 10 pulses of the first burst.
  for (int pulse = 0; pulse < 10; pulse++) {
    uint32_t edgeA = s.nextEdge_us;
    // LOBE_A: -V leads (cathodic-first)
    CHECK_EQ(s.phase, PH_LOBE_A);
    uint8_t cA = burstAdvance(s);
    CHECK_EQ(cA, 0);                       // neg_code
    CHECK_EQ(s.phase, PH_LOBE_B);
    CHECK_EQ(s.nextEdge_us - edgeA, 2000); // lobe A is 2 ms

    // LOBE_B: +V trails
    uint8_t cB = burstAdvance(s);
    CHECK_EQ(cB, 255);                      // pos_code
    CHECK_EQ(s.phase, PH_INTRA_REST);
    CHECK_EQ(s.nextEdge_us - edgeA, 4000);  // +2 ms

    // INTRA_REST: neutral for remainder of the 50 ms period
    uint8_t cR = burstAdvance(s);
    CHECK_EQ(cR, 128);                      // neu_code
    CHECK_EQ(s.nextEdge_us - edgeA, 50000); // full intra period consumed
    CHECK_EQ(s.pulseIdx, pulse + 1);
  }

  // After the 10th pulse's INTRA_REST we are in the inter-burst gap.
  CHECK_EQ(s.phase, PH_INTER_REST);
  uint32_t beforeGap = s.nextEdge_us;
  uint8_t cGap = burstAdvance(s);
  CHECK_EQ(cGap, 128);                      // neutral during the gap
  CHECK_EQ(s.nextEdge_us - beforeGap, 9500000); // 9.5 s gap
  CHECK_EQ(s.phase, PH_LOBE_A);             // next burst armed
  CHECK_EQ(s.pulseIdx, 0);
  CHECK(s.leadNeg == true);                 // restarts cathodic-first

  // Total burst cycle from t=0 to next burst start = 10*50ms + 9.5s = 10 s
  CHECK_EQ(s.nextEdge_us, 10000000);
}

static void test_polarity_modes() {
  BurstParams p{};
  p.phase_us = 2000; p.intra_period_us = 50000; p.pulses_per_burst = 3;
  p.inter_burst_us = 100000; p.pos_code = 255; p.neg_code = 0; p.neu_code = 128;

  // ANODIC-FIRST: every pulse leads +V then -V
  p.polarity_mode = POL_ANODIC_FIRST;
  BurstState a{}; burstArm(a, p, 0);
  CHECK(a.leadNeg == false);
  for (int pulse = 0; pulse < 3; pulse++) {
    CHECK_EQ(burstAdvance(a), 255); // lobe A = +V
    CHECK_EQ(burstAdvance(a), 0);   // lobe B = -V
    CHECK_EQ(burstAdvance(a), 128); // rest
  }
  CHECK_EQ(a.phase, PH_INTER_REST);

  // ALTERNATING: pulse 1 down-up (-,+), pulse 2 up-down (+,-), pulse 3 down-up
  p.polarity_mode = POL_ALTERNATING;
  BurstState b{}; burstArm(b, p, 0);
  CHECK_EQ(burstAdvance(b), 0);   CHECK_EQ(burstAdvance(b), 255); burstAdvance(b); // pulse1 -,+
  CHECK_EQ(burstAdvance(b), 255); CHECK_EQ(burstAdvance(b), 0);   burstAdvance(b); // pulse2 +,-
  CHECK_EQ(burstAdvance(b), 0);   CHECK_EQ(burstAdvance(b), 255); burstAdvance(b); // pulse3 -,+
  CHECK_EQ(b.phase, PH_INTER_REST);
  // Next burst resets to down-up (cathodic) start.
  burstAdvance(b); // consume inter-burst gap -> arm next burst
  CHECK(b.leadNeg == true);
  CHECK_EQ(burstAdvance(b), 0);   // first pulse of new burst leads -V again
}

int main() {
  test_clamp();
  test_arm();
  test_one_burst_cathodic();
  test_polarity_modes();
  if (g_failures == 0) { printf("ALL TESTS PASSED\n"); return 0; }
  printf("%d FAILURES\n", g_failures); return 1;
}
