# Burst v3 — Electrical Standalone Biphasic (V3) Design

**Date:** 2026-05-28
**Sketch:** `Electrical_Standalone_Biphasic_V3/Electrical_Standalone_Biphasic_V3.ino` (new; forked from `Electrical_Standalone_Biphasic_V2`)
**Status:** Approved design, pre-implementation

## 1. Purpose

A standalone 12-channel ESP32 rig that delivers a **burst** stimulation protocol for
neuronal cultures, designed to be gentler than continuous tonic stimulation on
glutamate-buffering-deficient cultures (~3,600 pulses/hour vs. ~18,000 for 5 Hz tonic).

Reference protocol (per-channel defaults):

- **Pulse:** symmetric biphasic, 2 ms/phase, 15 V
- **Burst:** 10 pulses at 20 Hz intra-burst rate (= 500 ms burst window)
- **Inter-burst interval:** 9.5 s of neutral (→ a burst every 10 s, 0.1 Hz burst rate)
- **Total duration:** 1 hour → 360 bursts → ~3,600 pulses

V2 (continuous alternating biphasic) is left untouched. V3 is a separate sketch.

## 2. Timing model

Three nested timing layers, evaluated per channel:

```
PULSE (biphasic):   lead lobe (phase_us) → trail lobe (phase_us)   polarity set by Polarity mode
INTRA-BURST period: PULSE → neutral rest, repeating at intra-burst freq   (20 Hz → 50 ms period)
BURST:              N pulses, each consuming a full intra-burst period     (10 → 500 ms window)
INTER-BURST gap:    neutral hold for the interval                          (9.5 s)
                    └─ burst cycle = N·intra_period + inter_burst = 500 ms + 9.5 s = 10 s
TOTAL duration:     channel parks neutral + goes IDLE when its own duration elapses (60 min default)
```

Arithmetic check: 10 pulses × 50 ms = 500 ms burst window; + 9.5 s gap = 10 s cycle;
3600 s / 10 s = 360 bursts × 10 pulses = **3,600 pulses/hour**.

The last pulse of a burst consumes its full intra-burst period (including its intra-rest
tail) before the inter-burst gap is added, so burst window + gap are strictly additive.

## 3. Polarity

The leading phase sets neuronal activation threshold, so it is exposed per channel.
"down-up" = negative (cathodic) lobe first; "up-down" = positive (anodic) lobe first.

Per-channel **Polarity** field, three modes:

- **Fixed cathodic-first (down-up)** — *default*. Lead lobe = −V, trail = +V, every pulse identical.
  Lower threshold, most efficient, reproducible recruitment across the whole train.
- **Fixed anodic-first (up-down)** — Lead lobe = +V, trail = −V, every pulse identical.
- **Alternating** — Starts down-up, flips lead/trail order each pulse (V2 heritage). Odd/even
  pulses are physiologically non-identical; provided for empirical A/B comparison.

All three modes are charge-balanced per pulse (symmetric lobes), so none accumulates net DC.

## 4. Architecture

Identical skeleton to V2 (fork it):

- **Core 1, prio 15 — `waveformTask`:** owns all DAC writes and the per-channel scheduler;
  adaptive yield loop (already handles multi-second gaps).
- **Core 1, prio 1 — `loop()`:** `server.handleClient()`.
- **Cross-task:** `loop()` → `waveformTask` via FreeRTOS `applyQueue` (newest message wins;
  `parkAllNeutral()` on every apply so no channel is left mid-pulse).
- **AP:** SSID `AVCC_Biphasic_V3`, password `12345678`, `http://192.168.4.1`.
- **NVS namespace:** `saumel_bv3` (distinct from V2's `saumel_bi2`).

Reused verbatim from V2: pin map, `mapLogicalToPhysical` channel remap (2↔3, 6↔7, 10↔11
— deliberate, keep it), `voltsToCode`, low-level DAC bus (`setBus8`/`setDacSelect`/`strobeWR`/
`writeChannelCode`), streamed-HTML web pattern (no `String +=`).

## 5. Scheduler (per-channel phase state machine)

Extends V2's machine. Phases:

```
PH_IDLE, PH_LOBE_A, PH_LOBE_B, PH_INTRA_REST, PH_INTER_REST
```

Per-channel state adds: `pulseIdx` (0..N-1), `pulsesPerBurst`, `interBurst_us`,
`polarityMode`, `leadNeg` (current pulse's leading polarity), `stopAt_ms`.

Transitions (driven by `nextEdge_us`, computed with `micros()`):

- **PH_LOBE_A:** write lead lobe (`leadNeg ? neg_code : pos_code`); `nextEdge += phase_us`; → PH_LOBE_B.
- **PH_LOBE_B:** write trail lobe (`leadNeg ? pos_code : neg_code`); `nextEdge += phase_us`; → PH_INTRA_REST.
- **PH_INTRA_REST:** write neutral; `nextEdge += (intra_period − 2·phase_us)`; `pulseIdx++`;
  update `leadNeg` per polarity mode (toggle only in Alternating). If `pulseIdx < pulsesPerBurst`
  → PH_LOBE_A; else → PH_INTER_REST.
- **PH_INTER_REST:** write neutral (already neutral); `nextEdge += interBurst_us`; `pulseIdx = 0`;
  reset `leadNeg` to the mode's burst-start value; → PH_LOBE_A.

**Duration / auto-stop:** on apply, `stopAt_ms = startMillis + duration_ms`. `waveformTask`
parks that channel neutral and sets `PH_IDLE` once `(int32_t)(millis() − stopAt_ms) >= 0`.
Duration uses `millis()` (wraps ~49 days) rather than `micros()` (wraps ~71 min), so total
durations beyond 71 min are safe. Edge timing keeps using `micros()` because every inter-edge
gap is ≤ 9.5 s, well within the 32-bit `micros()` difference window.

**Status feedback:** `waveformTask` publishes a `volatile bool chanActive[NCH]` array so the
web UI can show per-channel running/stopped (durations differ per channel).

## 6. Web UI

Per-channel table, 12 rows. Columns:

| On | Phase (ms) | Intra Hz | Pulses/burst | Inter-burst (s) | Amp (V) | Duration (min) | Polarity |
|----|-----------|----------|--------------|-----------------|---------|----------------|----------|

Defaults: `2.0 · 20 · 10 · 9.5 · 15 · 60 · Fixed cathodic-first`.

- Polarity is a `<select>` (Fixed cathodic-first / Fixed anodic-first / Alternating).
- Buttons (same as V2): **Apply / Stop All / Save / Load / Factory Reset**.
- Status block: per-channel running state + derived burst cycle (e.g. "burst every 10.0 s")
  and computed pulses-over-duration, for sanity checking.
- HTML streamed in chunks, no `String +=` accumulation (project rule).
- NVS persists all per-channel fields (enable, phase, intra-Hz, pulses, inter-burst, amp,
  duration, polarity).

**Cross-task message (`ApplyMsg`)** carries, per channel: `enabled`, `phase_us`,
`intra_period_us`, `pulsesPerBurst`, `interBurst_us`, `pos_code`, `neg_code`, `polarityMode`,
`duration_ms`.

## 7. Guardrails

- Phase clamped so `2·phase_us ≤ intra_period_us` (biphasic pair must fit one intra-burst period).
- `phase_us ≥ MIN_PULSE_US` (50 µs).
- `pulsesPerBurst ≥ 1`.
- `interBurst_us ≥ 0` (0 = back-to-back bursts).
- Amp clamped 0–15 V.
- `duration_ms > 0`.
- Intra-burst freq clamped to a sane band (e.g. 0.1–100 Hz).

Clamps applied both in `handleApply()` (snapshot pushed to the queue is already valid) and in
the scheduler's `clampTiming()` (defense in depth).

## 8. Out of scope (YAGNI)

- No ESP-NOW, no master coordination (standalone, like V2).
- No ramping, no per-pulse amplitude shaping.
- No logging/telemetry beyond the live status block.
- Continuous (non-burst) mode is not included — that is V2's job.

## 9. Open questions

None outstanding. Design approved 2026-05-28.
