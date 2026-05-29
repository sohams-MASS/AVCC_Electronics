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
  POL_CATHODIC_FIRST = 0,  // down-up: -V lobe leads every pulse (default)
  POL_ANODIC_FIRST   = 1,  // up-down: +V lobe leads every pulse
  POL_ALTERNATING    = 2   // starts down-up, flips lead/trail each pulse
};

struct BurstParams {
  uint32_t phase_us;          // width of EACH lobe
  uint32_t intra_period_us;   // 1e6 / intra-burst freq
  uint16_t pulses_per_burst;
  uint32_t inter_burst_us;    // neutral gap after a burst
  uint8_t  pos_code;          // DAC code for +amp
  uint8_t  neg_code;          // DAC code for -amp
  uint8_t  neu_code;          // DAC code for 0 V
  uint8_t  polarity_mode;     // PolarityMode
};

struct BurstState {
  BurstPhase phase;
  uint16_t   pulseIdx;        // pulses completed in the current burst
  bool       leadNeg;         // does the -V lobe lead the current pulse?
  uint32_t   nextEdge_us;     // absolute micros() deadline for next transition
  BurstParams p;
};

// Each lobe <= intra_period/2 so the biphasic pair fits one intra-burst period.
inline void burstClamp(BurstParams& p, uint32_t min_pulse_us) {
  if (p.phase_us < min_pulse_us) p.phase_us = min_pulse_us;
  uint32_t half = p.intra_period_us / 2;
  if (half == 0) half = 1;
  if (p.phase_us > half) p.phase_us = half;
  if (p.pulses_per_burst < 1) p.pulses_per_burst = 1;
}

// Cathodic-first and alternating both begin a burst with the -V lobe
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
