# Burst v3 Electrical Standalone — Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a new standalone 12-channel ESP32 sketch (`Electrical_Standalone_Biphasic_V3`) that delivers a per-channel burst stimulation protocol (biphasic pulses → bursts → inter-burst gaps → per-channel auto-stop) with a web UI, defaulting to the reference protocol (2 ms/phase, 20 Hz, 10 pulses/burst, 9.5 s gap, 15 V, 60 min, cathodic-first).

**Architecture:** The novel timing logic (the burst state machine) is factored into a pure, Arduino-free header `burst_scheduler.h` so it can be unit-tested natively with `g++`. The `.ino` is the integration layer: it forks V2's verbatim DAC/WiFi/NVS/web plumbing and drives the pure scheduler from a Core-1 prio-15 `waveformTask`, with `millis()`-based per-channel auto-stop. Updates cross from `loop()` to the task via a FreeRTOS queue.

**Tech Stack:** ESP32 Arduino core (FreeRTOS, WebServer, Preferences, direct GPIO), C++17 for the host-side unit tests (`g++`).

**Reference spec:** `docs/superpowers/specs/2026-05-28-burst-v3-electrical-design.md`

---

## File Structure

- `Electrical_Standalone_Biphasic_V3/burst_scheduler.h` — **NEW, pure logic.** Phase/polarity enums, `BurstParams`, `BurstState`, and the pure functions `burstClamp()`, `burstStartLeadNeg()`, `burstArm()`, `burstAdvance()`. No Arduino/FreeRTOS/GPIO dependencies — includes only `<cstdint>`. This is the unit-tested heart.
- `Electrical_Standalone_Biphasic_V3/test_burst_scheduler.cpp` — **NEW, host test.** Native `g++` test exercising the state machine. Not flashed; lives beside the sketch (Arduino IDE ignores non-`.ino`/non-`.h` `.cpp` only if it's outside the build — see note in Task 6). Compiled standalone.
- `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino` — **NEW, integration.** Forks V2; includes `burst_scheduler.h`; owns config arrays, NVS, `ApplyMsg`, `applyMessage()`, `waveformTask` (drives the pure scheduler + duration auto-stop), and the web UI.

**Source to fork:** `Electrical_Standalone_Biphasic_V2/Electrical_Standalone_Biphasic_V2.ino` (referred to below as **V2**, with line numbers).

> **Note on the test `.cpp`:** the Arduino IDE compiles every `.cpp`/`.ino` in the sketch folder. To keep `test_burst_scheduler.cpp` from being pulled into the firmware build, it lives in a subfolder the IDE ignores: `Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp`. The Arduino IDE only compiles sources in the top sketch folder and `src/`, never `test/`. The header stays in the top folder so the `.ino` can `#include "burst_scheduler.h"`.

---

## Task 1: Pure scheduler header skeleton + timing clamp (TDD)

**Files:**
- Create: `Electrical_Standalone_Biphasic_V3/burst_scheduler.h`
- Test: `Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp`

- [ ] **Step 1: Write the failing test**

Create `Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp`:

```cpp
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
```

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: FAIL to compile — `burst_scheduler.h: No such file or directory` (and `BurstParams`/`burstClamp` undefined).

- [ ] **Step 3: Write minimal implementation**

Create `Electrical_Standalone_Biphasic_V3/burst_scheduler.h`:

```cpp
#pragma once
// =====================================================================
//  burst_scheduler.h — PURE burst state-machine logic (no Arduino deps)
//
//  Host-testable with g++. The .ino includes this and supplies the DAC
//  write + time source; this header only computes "what code to emit
//  next and how long until the next edge".
// =====================================================================
#include <cstdint>

enum BurstPhase : uint8_t {
  PH_IDLE = 0, PH_LOBE_A, PH_LOBE_B, PH_INTRA_REST, PH_INTER_REST
};

enum PolarityMode : uint8_t {
  POL_CATHODIC_FIRST = 0,  // down-up: −V lobe leads every pulse (default)
  POL_ANODIC_FIRST   = 1,  // up-down: +V lobe leads every pulse
  POL_ALTERNATING    = 2   // starts down-up, flips lead/trail each pulse
};

struct BurstParams {
  uint32_t phase_us;          // width of EACH lobe
  uint32_t intra_period_us;   // 1e6 / intra-burst freq
  uint16_t pulses_per_burst;
  uint32_t inter_burst_us;    // neutral gap after a burst
  uint8_t  pos_code;          // DAC code for +amp
  uint8_t  neg_code;          // DAC code for −amp
  uint8_t  neu_code;          // DAC code for 0 V
  uint8_t  polarity_mode;     // PolarityMode
};

struct BurstState {
  BurstPhase phase;
  uint16_t   pulseIdx;        // pulses completed in the current burst
  bool       leadNeg;         // does the −V lobe lead the current pulse?
  uint32_t   nextEdge_us;     // absolute micros() deadline for next transition
  BurstParams p;
};

// Each lobe ≤ intra_period/2 so the biphasic pair fits one intra-burst period.
inline void burstClamp(BurstParams& p, uint32_t min_pulse_us) {
  if (p.phase_us < min_pulse_us) p.phase_us = min_pulse_us;
  uint32_t half = p.intra_period_us / 2;
  if (half == 0) half = 1;
  if (p.phase_us > half) p.phase_us = half;
  if (p.pulses_per_burst < 1) p.pulses_per_burst = 1;
}
```

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: `ALL TESTS PASSED`

- [ ] **Step 5: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/burst_scheduler.h" "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp"
git commit -m "Add burst_scheduler.h with timing clamp + native test harness"
```

---

## Task 2: Arm + per-mode starting polarity (TDD)

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/burst_scheduler.h`
- Test: `Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp`

- [ ] **Step 1: Write the failing test**

Add to `test_burst_scheduler.cpp` (a new function, and call it from `main`):

```cpp
static void test_arm() {
  BurstParams p{};
  p.phase_us = 2000; p.intra_period_us = 50000; p.pulses_per_burst = 10;
  p.inter_burst_us = 9500000; p.pos_code = 255; p.neg_code = 0; p.neu_code = 128;

  // cathodic-first and alternating start with −V (down) leading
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
```
Add `test_arm();` to `main()` before the summary.

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: FAIL to compile — `burstStartLeadNeg`/`burstArm` not declared.

- [ ] **Step 3: Write minimal implementation**

Append to `burst_scheduler.h` (after `burstClamp`):

```cpp
// Cathodic-first and alternating both begin a burst with the −V lobe
// leading; anodic-first begins with the +V lobe.
inline bool burstStartLeadNeg(uint8_t polarity_mode) {
  return polarity_mode != POL_ANODIC_FIRST;
}

inline void burstArm(BurstState& s, const BurstParams& p, uint32_t startAt_us) {
  s.p           = p;
  s.phase       = PH_LOBE_A;
  s.pulseIdx    = 0;
  s.leadNeg     = burstStartLeadNeg(p.polarity_mode);
  s.nextEdge_us = startAt_us;
}
```

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: `ALL TESTS PASSED`

- [ ] **Step 5: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/burst_scheduler.h" "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp"
git commit -m "Add burstArm + per-mode starting polarity"
```

---

## Task 3: `burstAdvance` — one full burst cycle, cathodic-first (TDD)

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/burst_scheduler.h`
- Test: `Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp`

This is the core. The test arms a channel with the reference protocol and steps it through a complete burst, asserting the exact code sequence and edge deltas: 10 pulses of (neg, pos, neutral) at 50 ms spacing, then a 9.5 s inter-burst gap, then the next burst restarts.

- [ ] **Step 1: Write the failing test**

Add to `test_burst_scheduler.cpp` and call from `main`:

```cpp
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
    // LOBE_A: −V leads (cathodic-first)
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

  // Total burst cycle = 10 * 50 ms + 9.5 s = 10 s
  // (10 pulses arming at t=0 consumed 500 ms to reach PH_INTER_REST entry,
  //  then +9.5 s.) Verify the cycle length from t=0 to next burst start.
  CHECK_EQ(s.nextEdge_us, 10000000);
}
```

- [ ] **Step 2: Run test to verify it fails**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: FAIL to compile — `burstAdvance` not declared.

- [ ] **Step 3: Write minimal implementation**

Append to `burst_scheduler.h`:

```cpp
// Advance the state machine one transition. Returns the DAC code to write
// NOW for the phase being entered, and updates phase / nextEdge_us / pulseIdx
// / leadNeg. Mirrors the per-phase structure of V2's advanceChannel().
inline uint8_t burstAdvance(BurstState& s) {
  uint8_t code;
  switch (s.phase) {
    case PH_LOBE_A:                              // leading lobe
      code = s.leadNeg ? s.p.neg_code : s.p.pos_code;
      s.phase = PH_LOBE_B;
      s.nextEdge_us += s.p.phase_us;
      break;

    case PH_LOBE_B:                              // trailing lobe (opposite)
      code = s.leadNeg ? s.p.pos_code : s.p.neg_code;
      s.phase = PH_INTRA_REST;
      s.nextEdge_us += s.p.phase_us;
      break;

    case PH_INTRA_REST: {                        // neutral, rest of intra period
      code = s.p.neu_code;
      uint32_t biphasic  = 2u * s.p.phase_us;
      uint32_t intraRest = (s.p.intra_period_us > biphasic)
                           ? (s.p.intra_period_us - biphasic) : 0u;
      s.pulseIdx++;
      if (s.p.polarity_mode == POL_ALTERNATING) s.leadNeg = !s.leadNeg;
      s.nextEdge_us += intraRest;
      s.phase = (s.pulseIdx < s.p.pulses_per_burst) ? PH_LOBE_A : PH_INTER_REST;
      break;
    }

    case PH_INTER_REST:                          // neutral inter-burst gap
      code = s.p.neu_code;
      s.pulseIdx    = 0;
      s.leadNeg     = burstStartLeadNeg(s.p.polarity_mode);
      s.nextEdge_us += s.p.inter_burst_us;
      s.phase       = PH_LOBE_A;
      break;

    case PH_IDLE:
    default:
      code = s.p.neu_code;
      break;
  }
  return code;
}
```

- [ ] **Step 4: Run test to verify it passes**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: `ALL TESTS PASSED`

- [ ] **Step 5: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/burst_scheduler.h" "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp"
git commit -m "Add burstAdvance: full burst cycle (cathodic-first) verified"
```

---

## Task 4: Polarity modes — anodic-first and alternating (TDD)

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp`

This task adds no production code — it proves the already-written `burstAdvance` handles the other two polarity modes. If a test fails, fix `burst_scheduler.h`.

- [ ] **Step 1: Write the failing test**

Add to `test_burst_scheduler.cpp` and call from `main`:

```cpp
static void test_polarity_modes() {
  BurstParams p{};
  p.phase_us = 2000; p.intra_period_us = 50000; p.pulses_per_burst = 3;
  p.inter_burst_us = 100000; p.pos_code = 255; p.neg_code = 0; p.neu_code = 128;

  // ANODIC-FIRST: every pulse leads +V then −V
  p.polarity_mode = POL_ANODIC_FIRST;
  BurstState a{}; burstArm(a, p, 0);
  CHECK(a.leadNeg == false);
  for (int pulse = 0; pulse < 3; pulse++) {
    CHECK_EQ(burstAdvance(a), 255); // lobe A = +V
    CHECK_EQ(burstAdvance(a), 0);   // lobe B = −V
    CHECK_EQ(burstAdvance(a), 128); // rest
  }
  CHECK_EQ(a.phase, PH_INTER_REST);

  // ALTERNATING: pulse 1 down-up (−,+), pulse 2 up-down (+,−), pulse 3 down-up
  p.polarity_mode = POL_ALTERNATING;
  BurstState b{}; burstArm(b, p, 0);
  CHECK_EQ(burstAdvance(b), 0);   CHECK_EQ(burstAdvance(b), 255); burstAdvance(b); // pulse1 −,+
  CHECK_EQ(burstAdvance(b), 255); CHECK_EQ(burstAdvance(b), 0);   burstAdvance(b); // pulse2 +,−
  CHECK_EQ(burstAdvance(b), 0);   CHECK_EQ(burstAdvance(b), 255); burstAdvance(b); // pulse3 −,+
  CHECK_EQ(b.phase, PH_INTER_REST);
  // Next burst resets to down-up (cathodic) start.
  burstAdvance(b); // consume inter-burst gap → arm next burst
  CHECK(b.leadNeg == true);
  CHECK_EQ(burstAdvance(b), 0);   // first pulse of new burst leads −V again
}
```

- [ ] **Step 2: Run test to verify it fails (or passes immediately)**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: PASS (logic already implemented in Task 3). If any line FAILs, fix `burst_scheduler.h` until green — this task exists to lock the polarity contract.

- [ ] **Step 3: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp"
git commit -m "Lock polarity-mode contract (anodic-first + alternating) with tests"
```

---

## Task 5: Scaffold the `.ino` — verbatim V2 plumbing + scheduler include

**Files:**
- Create: `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino`

This task ports the **unchanged** infrastructure from V2 and wires in the pure header. No burst-specific config yet — just a sketch that compiles in concept and parks all channels neutral.

- [ ] **Step 1: Create the file with the header block, includes, and verbatim plumbing**

Create `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino` with the following top matter, then port the listed verbatim blocks from V2:

```cpp
// =====================================================================
//  SAUMEL ELECTRICAL — BURST V3 (per-channel burst protocol, standalone)
//
//  Standalone 12-channel rig. Each channel independently runs a BURST
//  protocol: trains of symmetric biphasic pulses grouped into bursts,
//  separated by a neutral inter-burst gap, for a per-channel total
//  duration after which that channel auto-stops (parks neutral).
//
//  Per-channel fields (web UI, with reference-protocol defaults):
//    • Phase (ms)        width of EACH biphasic lobe          (2.0)
//    • Intra Hz          pulse rate inside a burst            (20)
//    • Pulses/burst      pulses per burst                     (10)
//    • Inter-burst (s)   neutral gap after each burst         (9.5)
//    • Amp (V)           lobe amplitude, mirrored ±           (15)
//    • Duration (min)    run time before this channel stops   (60)
//    • Polarity          cathodic-first / anodic-first / alt  (cathodic)
//
//  Reference: 10 pulses @ 20 Hz = 500 ms burst, +9.5 s gap = burst every
//  10 s; over 60 min → 360 bursts → ~3,600 pulses.
//
//  Burst timing math lives in burst_scheduler.h (pure, unit-tested).
//  AP:  SSID "AVCC_Biphasic_V3"  password "12345678"  → http://192.168.4.1
// =====================================================================

#include <Arduino.h>
#include <WiFi.h>
#define WEBSERVER_MAX_POST_ARGS 96      // 12 ch × up to 8 fields
#include <WebServer.h>
#include <Preferences.h>
#include <soc/gpio_struct.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

#include "burst_scheduler.h"

// Forward declarations for Arduino's auto-prototype generator.
struct ApplyMsg;
```

Then port these blocks **verbatim** from V2 (copy the code exactly; line numbers are V2's current lines):

1. **Pins** — V2 lines 49–66 (`WR1..WR3`, `DB7..DB0`, `DAC_SEL1/0`, `NCH`).
2. **DAC neutral code** — V2 line 69 (`CODE_NEU = 0x80`).
3. **`voltsToCode()`** and the amp/pulse guardrail constants it needs — V2 lines 71–87, but keep only `MIN_AMP_V`, `MAX_AMP_V`, `MIN_PULSE_US`, `APPLY_GRACE_US`, and `voltsToCode()`. (Frequency guardrails are redefined in Task 7.)
4. **WiFi/web globals** — V2 lines 89–93, but change `AP_SSID` to `"AVCC_Biphasic_V3"`.
5. **Low-level DAC bus** — V2 lines 167–227 verbatim: `setBus8`, `channelToChipAndDac`, `setDacSelect`, `strobeWR`, `mapLogicalToPhysical` (keep the 2↔3/6↔7/10↔11 remap — deliberate), `writeChannelCode`.
6. **Time helpers** — V2 lines 253–257: `nowUs()`, `due()`.

- [ ] **Step 2: Add the channel-state array and a neutral-park helper**

Append:

```cpp
static const uint8_t NEU_CODE = CODE_NEU;

// One pure burst state machine per channel (defined in burst_scheduler.h).
static BurstState chs[NCH];

// Per-channel auto-stop deadline (millis). 0 == not running.
static uint32_t chStopAt_ms[NCH];

// Published to the web UI so it can show per-channel running state.
static volatile bool chanActive[NCH];

static inline void parkAllNeutral() {
  for (uint8_t i = 0; i < NCH; i++) {
    chs[i].phase   = PH_IDLE;
    chanActive[i]  = false;
    chStopAt_ms[i] = 0;
    writeChannelCode(i + 1, NEU_CODE);
  }
}
```

- [ ] **Step 3: Verify the header includes cleanly from C++**

There is no on-device compiler here, so verify the header is self-consistent and include-safe by compiling a trivial TU that includes it twice (catches missing `#pragma once`, undeclared symbols):

Run:
```bash
printf '#include "Electrical_Standalone_Biphasic_V3/burst_scheduler.h"\n#include "Electrical_Standalone_Biphasic_V3/burst_scheduler.h"\nint main(){BurstState s{};burstArm(s,BurstParams{},0);return (int)burstAdvance(s);}\n' > /tmp/inc_check.cpp && g++ -std=c++17 -Wall -c /tmp/inc_check.cpp -o /tmp/inc_check.o && echo "HEADER OK"
```
Expected: `HEADER OK`

- [ ] **Step 4: Sanity-check no forbidden patterns crept in**

Run:
```bash
grep -n 'String +=\|+= String\|\.ino' "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino" || echo "no String accumulation"
```
Expected: `no String accumulation` (project rule: HTML is streamed, never accumulated).

- [ ] **Step 5: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"
git commit -m "Scaffold Burst v3 sketch: verbatim V2 plumbing + scheduler include"
```

---

## Task 6: Config model, NVS persistence, and cross-task message

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino`

- [ ] **Step 1: Add per-channel config state and frequency/duration guardrails**

Append after the plumbing (replace the V2 single-freq/pulse/amp config block — this is the burst config):

```cpp
// ---------- BURST GUARDRAILS ----------
static const float    MIN_INTRA_HZ   = 0.1f;
static const float    MAX_INTRA_HZ   = 100.0f;
static const uint16_t MIN_PULSES     = 1;
static const uint16_t MAX_PULSES     = 1000;
static const float    MIN_INTER_S    = 0.0f;
static const float    MAX_INTER_S    = 600.0f;     // 10 min cap
static const float    MIN_DUR_MIN    = 0.1f;
static const float    MAX_DUR_MIN    = 1440.0f;    // 24 h cap
static const uint8_t  POL_DEFAULT    = POL_CATHODIC_FIRST;

// ---------- CONFIG (loop() only) ----------
static bool     cfgEnable[NCH];
static float    cfgPhaseMs[NCH];     // lobe width, ms
static float    cfgIntraHz[NCH];     // intra-burst pulse rate
static uint16_t cfgPulses[NCH];      // pulses per burst
static float    cfgInterS[NCH];      // inter-burst gap, seconds
static float    cfgAmpV[NCH];        // 0..15 V
static float    cfgDurMin[NCH];      // total run, minutes
static uint8_t  cfgPolarity[NCH];    // PolarityMode

static bool runningAny    = false;
static bool dirtySettings = false;
```

- [ ] **Step 2: Add factory defaults and NVS load/save**

Append (NVS namespace `saumel_bv3` — distinct from V2):

```cpp
static Preferences prefs;
static const char* NVS_NS = "saumel_bv3";

static void factoryDefaultsToRAM() {
  for (int i = 0; i < NCH; i++) {
    cfgEnable[i]   = true;
    cfgPhaseMs[i]  = 2.0f;
    cfgIntraHz[i]  = 20.0f;
    cfgPulses[i]   = 10;
    cfgInterS[i]   = 9.5f;
    cfgAmpV[i]     = MAX_AMP_V;
    cfgDurMin[i]   = 60.0f;
    cfgPolarity[i] = POL_DEFAULT;
  }
  dirtySettings = true;
}

static void loadSettingsFromFlash() {
  prefs.begin(NVS_NS, true);
  for (int i = 0; i < NCH; i++) {
    char k[8];
    snprintf(k, sizeof(k), "en%02d", i); cfgEnable[i]   = prefs.getBool (k, true);
    snprintf(k, sizeof(k), "ph%02d", i); cfgPhaseMs[i]  = prefs.getFloat(k, 2.0f);
    snprintf(k, sizeof(k), "ih%02d", i); cfgIntraHz[i]  = prefs.getFloat(k, 20.0f);
    snprintf(k, sizeof(k), "pb%02d", i); cfgPulses[i]   = (uint16_t)prefs.getUInt(k, 10);
    snprintf(k, sizeof(k), "ib%02d", i); cfgInterS[i]   = prefs.getFloat(k, 9.5f);
    snprintf(k, sizeof(k), "a%02d",  i); cfgAmpV[i]     = prefs.getFloat(k, MAX_AMP_V);
    snprintf(k, sizeof(k), "dm%02d", i); cfgDurMin[i]   = prefs.getFloat(k, 60.0f);
    snprintf(k, sizeof(k), "po%02d", i); cfgPolarity[i] = (uint8_t)prefs.getUChar(k, POL_DEFAULT);
  }
  prefs.end();
  dirtySettings = false;
}

static void saveSettingsToFlash() {
  prefs.begin(NVS_NS, false);
  for (int i = 0; i < NCH; i++) {
    char k[8];
    snprintf(k, sizeof(k), "en%02d", i); prefs.putBool (k, cfgEnable[i]);
    snprintf(k, sizeof(k), "ph%02d", i); prefs.putFloat(k, cfgPhaseMs[i]);
    snprintf(k, sizeof(k), "ih%02d", i); prefs.putFloat(k, cfgIntraHz[i]);
    snprintf(k, sizeof(k), "pb%02d", i); prefs.putUInt (k, cfgPulses[i]);
    snprintf(k, sizeof(k), "ib%02d", i); prefs.putFloat(k, cfgInterS[i]);
    snprintf(k, sizeof(k), "a%02d",  i); prefs.putFloat(k, cfgAmpV[i]);
    snprintf(k, sizeof(k), "dm%02d", i); prefs.putFloat(k, cfgDurMin[i]);
    snprintf(k, sizeof(k), "po%02d", i); prefs.putUChar(k, cfgPolarity[i]);
  }
  prefs.end();
  dirtySettings = false;
}
```

- [ ] **Step 3: Add the cross-task ApplyMsg and queue**

Append:

```cpp
enum ApplyKind : uint8_t { APPLY_RUN = 1, APPLY_STOP_ALL = 2 };

struct ApplyMsg {
  ApplyKind   kind;
  bool        enabled[NCH];
  BurstParams params[NCH];     // pre-clamped per-channel burst params
  uint32_t    duration_ms[NCH];
};

static QueueHandle_t applyQueue = nullptr;
static const int APPLY_QUEUE_DEPTH = 4;
```

- [ ] **Step 4: Verify no String accumulation and field-key uniqueness**

Run:
```bash
grep -n 'String +=' "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino" || echo "ok no accumulation"
```
Expected: `ok no accumulation`

Manually confirm the 8 NVS key prefixes are distinct: `en ph ih pb ib a dm po` — yes, all unique.

- [ ] **Step 5: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"
git commit -m "Add Burst v3 config model, NVS persistence, and ApplyMsg"
```

---

## Task 7: `applyMessage`, duration auto-stop, and `waveformTask`

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino`

- [ ] **Step 1: Add `applyMessage` (arms each enabled channel via the pure scheduler)**

Append:

```cpp
static void applyMessage(const ApplyMsg &m) {
  parkAllNeutral();                       // never leave a channel mid-pulse
  if (m.kind == APPLY_STOP_ALL) return;

  uint32_t startUs = nowUs() + APPLY_GRACE_US;
  uint32_t nowMs   = millis();
  for (uint8_t i = 0; i < NCH; i++) {
    if (!m.enabled[i]) continue;
    BurstParams p = m.params[i];
    burstClamp(p, MIN_PULSE_US);          // defense in depth
    burstArm(chs[i], p, startUs);
    chStopAt_ms[i] = nowMs + (APPLY_GRACE_US / 1000) + m.duration_ms[i];
    chanActive[i]  = true;
  }
}
```

- [ ] **Step 2: Add the next-event helper and `waveformTask`**

Append (adapted from V2 lines 326–379, with duration auto-stop added):

```cpp
// Smallest µs gap from `now` to the next scheduled edge; UINT32_MAX if idle.
static inline uint32_t usToNextEvent(uint32_t now) {
  uint32_t minGap = UINT32_MAX;
  for (uint8_t i = 0; i < NCH; i++) {
    if (chs[i].phase == PH_IDLE) continue;
    int32_t gap = (int32_t)(chs[i].nextEdge_us - now);
    if (gap <= 0) return 0;
    if ((uint32_t)gap < minGap) minGap = (uint32_t)gap;
  }
  return minGap;
}

// Park any channel whose total duration has elapsed (millis()-based so it
// survives the ~71-min micros() wrap on long runs).
static inline void serviceDurations() {
  uint32_t nowMs = millis();
  for (uint8_t i = 0; i < NCH; i++) {
    if (chs[i].phase == PH_IDLE) continue;
    if ((int32_t)(nowMs - chStopAt_ms[i]) >= 0) {
      chs[i].phase  = PH_IDLE;
      chanActive[i] = false;
      writeChannelCode(i + 1, NEU_CODE);
    }
  }
}

static void waveformTask(void *) {
  const int MAX_EVENTS_PER_BURST = 200;
  while (true) {
    // 1. Drain pending apply messages — newest wins.
    ApplyMsg m;
    while (xQueueReceive(applyQueue, &m, 0) == pdTRUE) applyMessage(m);

    // 2. Expire finished channels.
    serviceDurations();

    // 3. Run the per-channel scheduler.
    for (int events = 0; events < MAX_EVENTS_PER_BURST; events++) {
      uint32_t t = nowUs();
      int8_t fired = -1;
      for (uint8_t i = 0; i < NCH; i++) {
        if (chs[i].phase == PH_IDLE) continue;
        if (due(t, chs[i].nextEdge_us)) {
          uint8_t code = burstAdvance(chs[i]);   // pure logic decides code + next edge
          writeChannelCode(i + 1, code);
          fired = i;
          break;
        }
      }
      if (fired < 0) break;
    }

    // 4. Adaptive yield (identical strategy to V2; handles multi-second gaps).
    uint32_t gap = usToNextEvent(nowUs());
    if (gap == UINT32_MAX) {
      vTaskDelay(pdMS_TO_TICKS(10));
    } else if (gap > 5000) {
      uint32_t sleepMs = (gap - 2000) / 1000;
      if (sleepMs > 0) vTaskDelay(pdMS_TO_TICKS(sleepMs));
    } else if (gap > 2000) {
      vTaskDelay(pdMS_TO_TICKS(1));
    } else if (gap > 500) {
      taskYIELD();
    }
    // gap ≤ 500 µs: spin-wait.
  }
}
```

- [ ] **Step 3: Verify header/logic still green (no regression in pure layer)**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: `ALL TESTS PASSED`

- [ ] **Step 4: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"
git commit -m "Add applyMessage, duration auto-stop, and waveformTask"
```

---

## Task 8: Web UI — per-channel table, polarity select, apply/stop/save/load/factory

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino`

- [ ] **Step 1: Add the page head (streamed; adapted from V2 lines 384–403)**

Append, reusing V2's CSS verbatim but with the V3 title and a `select` style:

```cpp
static const char* PAGE_HEAD =
  "<!DOCTYPE html><html><head><meta charset='utf-8'>"
  "<meta name='viewport' content='width=device-width,initial-scale=1'>"
  "<title>Saumel Electrical (Burst v3)</title>"
  "<style>"
  "body{font-family:system-ui,sans-serif;background:#111;color:#eee;margin:14px}"
  "h1{font-size:18px;margin:0 0 12px}"
  "table{border-collapse:collapse;width:100%;max-width:920px}"
  "th,td{padding:6px 8px;border-bottom:1px solid #333;text-align:left}"
  "th{font-weight:600;background:#1c1c1c}"
  "input[type=number]{width:72px;background:#222;color:#eee;border:1px solid #333;padding:4px;border-radius:3px}"
  "select{background:#222;color:#eee;border:1px solid #333;padding:4px;border-radius:3px}"
  ".ch{text-align:center;font-weight:700;width:40px}"
  ".btn{display:inline-block;margin:14px 6px 0 0;padding:8px 14px;border-radius:4px;border:0;font-weight:600;cursor:pointer}"
  ".apply{background:#2266dd;color:#fff}"
  ".stop{background:#aa3333;color:#fff}"
  ".save{background:#2a8a3a;color:#fff}"
  ".neutral{background:#444;color:#eee}"
  ".dirty{color:#fb6;margin-left:8px;font-size:13px}"
  ".status{margin-top:14px;font-size:13px;color:#9af}"
  "</style></head><body>";

// Emits the three <option>s for a channel's polarity select.
static void sendPolarityOptions(int ch, uint8_t sel) {
  char buf[320];
  snprintf(buf, sizeof(buf),
    "<select name='po%d'>"
    "<option value='0'%s>cathodic-first</option>"
    "<option value='1'%s>anodic-first</option>"
    "<option value='2'%s>alternating</option>"
    "</select>",
    ch,
    sel == POL_CATHODIC_FIRST ? " selected" : "",
    sel == POL_ANODIC_FIRST   ? " selected" : "",
    sel == POL_ALTERNATING    ? " selected" : "");
  server.sendContent(buf);
}
```

- [ ] **Step 2: Add the per-channel row and root handler**

Append:

```cpp
static void sendChannelRow(int i) {
  char buf[640];
  int ch = i + 1;
  const char* chk = cfgEnable[i] ? " checked" : "";
  const char* run = chanActive[i] ? "running" : "stopped";
  snprintf(buf, sizeof(buf),
    "<tr>"
      "<td class='ch'>%d</td>"
      "<td><input type='checkbox' name='en%d' value='1'%s></td>"
      "<td><input type='number' step='0.1'  min='0.05' name='ph%d' value='%.2f'></td>"
      "<td><input type='number' step='0.1'  min='%.2f' max='%.2f' name='ih%d' value='%.2f'></td>"
      "<td><input type='number' step='1'    min='%u'   max='%u'   name='pb%d' value='%u'></td>"
      "<td><input type='number' step='0.1'  min='%.2f' max='%.2f' name='ib%d' value='%.2f'></td>"
      "<td><input type='number' step='0.1'  min='%.1f' max='%.1f' name='a%d'  value='%.1f'></td>"
      "<td><input type='number' step='1'    min='%.2f' max='%.1f' name='dm%d' value='%.1f'></td>"
      "<td>",
    ch,
    ch, chk,
    ch, cfgPhaseMs[i],
    MIN_INTRA_HZ, MAX_INTRA_HZ, ch, cfgIntraHz[i],
    (unsigned)MIN_PULSES, (unsigned)MAX_PULSES, ch, (unsigned)cfgPulses[i],
    MIN_INTER_S, MAX_INTER_S, ch, cfgInterS[i],
    MIN_AMP_V, MAX_AMP_V, ch, cfgAmpV[i],
    MIN_DUR_MIN, MAX_DUR_MIN, ch, cfgDurMin[i]);
  server.sendContent(buf);
  sendPolarityOptions(ch, cfgPolarity[i]);
  // close polarity cell, show per-channel run state
  char tail[64];
  snprintf(tail, sizeof(tail), "</td><td>%s</td></tr>", run);
  server.sendContent(tail);
}

static void handleRoot() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  server.sendContent(PAGE_HEAD);

  char hdr[520];
  snprintf(hdr, sizeof(hdr),
    "<h1>Saumel Electrical &mdash; Burst v3 (%s)%s</h1>"
    "<form method='POST' action='/apply'>"
    "<table><thead><tr>"
    "<th>Ch</th><th>On</th><th>Phase (ms)</th><th>Intra Hz</th><th>Pulses/burst</th>"
    "<th>Inter-burst (s)</th><th>Amp (V)</th><th>Duration (min)</th><th>Polarity</th><th>State</th>"
    "</tr></thead><tbody>",
    runningAny ? "running" : "stopped",
    dirtySettings ? "<span class='dirty'>&#9679; unsaved changes</span>" : "");
  server.sendContent(hdr);

  for (int i = 0; i < NCH; i++) sendChannelRow(i);

  server.sendContent(
    "</tbody></table>"
    "<button class='btn apply'   type='submit'>Apply</button>"
    "<button class='btn stop'    type='submit' formaction='/stop'>Stop All</button>"
    "<button class='btn save'    type='submit' formaction='/save'>Save</button>"
    "<button class='btn neutral' type='submit' formaction='/load'>Load</button>"
    "<button class='btn neutral' type='submit' formaction='/factory'>Factory Reset</button>"
    "</form>"
    "<div class='status'>"
    "Each channel fires bursts of biphasic pulses: Pulses/burst pulses at Intra Hz, then a "
    "neutral Inter-burst gap, repeating until Duration elapses (then that channel parks at 0&nbsp;V). "
    "Phase sets each lobe width; Polarity picks the leading phase (cathodic-first = &minus;V leads, "
    "the lower-threshold default). Reference: 10 pulses @20&nbsp;Hz (500&nbsp;ms) + 9.5&nbsp;s gap = "
    "a burst every 10&nbsp;s; 60&nbsp;min &rarr; ~3,600 pulses. Save persists the last-applied config; "
    "Load reloads it (Apply to use); Factory Reset rewrites the form with defaults (Save to persist)."
    "</div></body></html>");
  server.client().stop();
}
```

- [ ] **Step 3: Add arg parsers and `handleApply` (clamps + converts to BurstParams)**

Append:

```cpp
static float argFloatOrDefault(const String &k, float def) {
  if (!server.hasArg(k)) return def;
  return server.arg(k).toFloat();
}
static long argLongOrDefault(const String &k, long def) {
  if (!server.hasArg(k)) return def;
  return server.arg(k).toInt();
}

static void handleApply() {
  ApplyMsg m{};
  m.kind = APPLY_RUN;
  bool anyEnabled = false;

  for (int i = 0; i < NCH; i++) {
    String chS = String(i + 1);
    bool  en  = server.hasArg("en" + chS);
    float ph  = argFloatOrDefault("ph" + chS, cfgPhaseMs[i]);
    float ih  = argFloatOrDefault("ih" + chS, cfgIntraHz[i]);
    long  pb  = argLongOrDefault ("pb" + chS, cfgPulses[i]);
    float ib  = argFloatOrDefault("ib" + chS, cfgInterS[i]);
    float a   = argFloatOrDefault("a"  + chS, cfgAmpV[i]);
    float dm  = argFloatOrDefault("dm" + chS, cfgDurMin[i]);
    long  po  = argLongOrDefault ("po" + chS, cfgPolarity[i]);

    // Clamp to guardrails.
    if (ph < 0.05f)         ph = 0.05f;
    if (ih < MIN_INTRA_HZ)  ih = MIN_INTRA_HZ;
    if (ih > MAX_INTRA_HZ)  ih = MAX_INTRA_HZ;
    if (pb < MIN_PULSES)    pb = MIN_PULSES;
    if (pb > MAX_PULSES)    pb = MAX_PULSES;
    if (ib < MIN_INTER_S)   ib = MIN_INTER_S;
    if (ib > MAX_INTER_S)   ib = MAX_INTER_S;
    if (a  < MIN_AMP_V)     a  = MIN_AMP_V;
    if (a  > MAX_AMP_V)     a  = MAX_AMP_V;
    if (dm < MIN_DUR_MIN)   dm = MIN_DUR_MIN;
    if (dm > MAX_DUR_MIN)   dm = MAX_DUR_MIN;
    if (po < 0 || po > 2)   po = POL_DEFAULT;

    cfgEnable[i]   = en;
    cfgPhaseMs[i]  = ph;
    cfgIntraHz[i]  = ih;
    cfgPulses[i]   = (uint16_t)pb;
    cfgInterS[i]   = ib;
    cfgAmpV[i]     = a;
    cfgDurMin[i]   = dm;
    cfgPolarity[i] = (uint8_t)po;

    BurstParams &p = m.params[i];
    p.phase_us         = (uint32_t)lroundf(ph * 1000.0f);
    p.intra_period_us  = (uint32_t)lroundf(1.0e6f / ih);
    p.pulses_per_burst = (uint16_t)pb;
    p.inter_burst_us   = (uint32_t)lroundf(ib * 1.0e6f);
    p.pos_code         = voltsToCode(+a);
    p.neg_code         = voltsToCode(-a);
    p.neu_code         = NEU_CODE;
    p.polarity_mode    = (uint8_t)po;
    burstClamp(p, MIN_PULSE_US);

    m.enabled[i]     = en;
    m.duration_ms[i] = (uint32_t)lroundf(dm * 60000.0f);
    if (en) anyEnabled = true;
  }
  runningAny    = anyEnabled;
  dirtySettings = true;

  xQueueSend(applyQueue, &m, 0);
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}
```

- [ ] **Step 4: Add stop/save/load/factory/notfound handlers (mirror V2 lines 522–558)**

Append `handleStop`, `handleSave`, `handleLoad`, `handleFactory`, `handleNotFound` exactly as in V2 (lines 522–558) — they are agnostic to the config fields and need no change.

- [ ] **Step 5: Verify HTML is streamed, never accumulated, and buffers are sized**

Run:
```bash
grep -n 'String +=\|sendContent' "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino" | head -40
```
Expected: multiple `server.sendContent(...)` calls and **no** `String +=`. Confirm `sendChannelRow`'s `buf[640]` is large enough — the format string with 12-channel worst-case values is < 600 chars.

- [ ] **Step 6: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"
git commit -m "Add Burst v3 web UI: per-channel table, polarity select, apply/save/load"
```

---

## Task 9: `setup()` / `loop()` and final verification

**Files:**
- Modify: `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino`

- [ ] **Step 1: Add `setup()` and `loop()` (adapted from V2 lines 563–633)**

Append, with the V3 banner/SSID and the same task spawn:

```cpp
void setup() {
  Serial.begin(115200);
  delay(150);
  Serial.println();
  Serial.println("Saumel Electrical standalone (Burst v3 — per-channel burst protocol)");

  loadSettingsFromFlash();

  const int allPins[] = {
    DB7, DB6, DB5, DB4, DB3, DB2, DB1, DB0,
    DAC_SEL1, DAC_SEL0, WR1, WR2, WR3
  };
  for (int p : allPins) pinMode(p, OUTPUT);
  digitalWrite(WR1, HIGH);
  digitalWrite(WR2, HIGH);
  digitalWrite(WR3, HIGH);

  for (uint8_t i = 0; i < NCH; i++) {
    chs[i].phase   = PH_IDLE;
    chanActive[i]  = false;
    chStopAt_ms[i] = 0;
    writeChannelCode(i + 1, NEU_CODE);
  }

  applyQueue = xQueueCreate(APPLY_QUEUE_DEPTH, sizeof(ApplyMsg));
  if (!applyQueue) {
    Serial.println("FATAL: queue creation failed");
    while (true) vTaskDelay(1000);
  }

  WiFi.mode(WIFI_AP);
  WiFi.setSleep(false);
  bool apOk = WiFi.softAP(AP_SSID, AP_PASS, WIFI_CH, false, 4);
  Serial.printf("softAP: %s\n", apOk ? "OK" : "FAIL");
  Serial.print("AP IP: "); Serial.println(WiFi.softAPIP());

  server.on("/",        HTTP_GET,  handleRoot);
  server.on("/apply",   HTTP_POST, handleApply);
  server.on("/stop",    HTTP_POST, handleStop);
  server.on("/save",    HTTP_POST, handleSave);
  server.on("/load",    HTTP_POST, handleLoad);
  server.on("/factory", HTTP_POST, handleFactory);
  server.onNotFound(handleNotFound);
  server.begin();
  Serial.printf("Web UI ready: connect to '%s' (pw: %s) -> http://192.168.4.1\n",
                AP_SSID, AP_PASS);

  disableCore1WDT();

  xTaskCreatePinnedToCore(waveformTask, "waveform", 4096, nullptr, 15, nullptr, 1);
  Serial.println("ready.");
}

void loop() {
  server.handleClient();
}
```

- [ ] **Step 2: Final structural verification of the whole sketch**

Run:
```bash
grep -c 'server.on(' "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"   # expect 6
grep -n 'String +=' "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino" || echo "no String accumulation OK"
grep -n 'AVCC_Biphasic_V3\|saumel_bv3' "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"  # SSID + NVS ns present
```
Expected: `6`; `no String accumulation OK`; both `AVCC_Biphasic_V3` and `saumel_bv3` present.

- [ ] **Step 3: Re-run the full native test suite (final regression gate)**

Run:
```bash
g++ -std=c++17 -Wall "Electrical_Standalone_Biphasic_V3/test/test_burst_scheduler.cpp" -o /tmp/tbs && /tmp/tbs
```
Expected: `ALL TESTS PASSED`

- [ ] **Step 4: On-hardware verification checklist (manual, for the user)**

The Arduino toolchain isn't available in this environment, so the firmware compile + flash is done by the user in the Arduino IDE (ESP32 board package). Verify on hardware:
- Sketch compiles in Arduino IDE for the ESP32 target (open the `Electrical_Standalone_Biphasic_V3` folder; the `test/` subfolder is ignored by the IDE build).
- Join AP `AVCC_Biphasic_V3` (pw `12345678`), browse to `http://192.168.4.1`, confirm the 12-row table renders with defaults (2.0 / 20 / 10 / 9.5 / 15 / 60 / cathodic-first).
- Apply with one channel enabled; on a scope confirm: 10 biphasic pulses (−V then +V, 2 ms/phase) at 50 ms spacing, then ~9.5 s neutral, repeating; "State" column shows `running`.
- Set a short Duration (e.g. 0.2 min) and confirm the channel auto-parks neutral and reads `stopped` after ~12 s.
- Switch Polarity to anodic-first and confirm the leading lobe flips to +V.

- [ ] **Step 5: Commit**

```bash
git add "Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino"
git commit -m "Add setup/loop; complete Burst v3 sketch"
```

---

## Self-Review notes

- **Spec coverage:** timing model (Tasks 3–4), polarity toggle + default cathodic-first (Tasks 2–4, 7–8), per-channel params + editable defaults (Tasks 6–8), per-channel auto-stop duration (Task 7), separate sketch + AP/NVS namespacing (Tasks 5, 6, 9), guardrails (Tasks 1, 7), streamed HTML / no String accumulation (Tasks 5–9 checks), reused V2 plumbing incl. deliberate pin remap (Task 5). All covered.
- **Type consistency:** `BurstParams`/`BurstState`/`BurstPhase`/`PolarityMode`, `burstClamp(params,min)`, `burstArm(state,params,startUs)`, `burstAdvance(state)`, `burstStartLeadNeg(mode)` are used identically across header, tests, and `.ino`. `ApplyMsg{kind,enabled[],params[],duration_ms[]}` matches its producer (`handleApply`) and consumer (`applyMessage`). NVS key prefixes (`en ph ih pb ib a dm po`) are unique and consistent between load/save.
- **No placeholders:** every code step contains full code; verbatim-port steps cite exact V2 line ranges.
