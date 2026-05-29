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

// ---------- PINS (verbatim from Electrical_Receiver_V2) ----------
static const int WR1 = 23;
static const int WR2 = 25;
static const int WR3 = 26;

static const int DB7 = 2;
static const int DB6 = 4;
static const int DB5 = 5;
static const int DB4 = 12;
static const int DB3 = 13;
static const int DB2 = 14;
static const int DB1 = 15;
static const int DB0 = 16;

static const int DAC_SEL1 = 18;
static const int DAC_SEL0 = 17;

static const uint8_t NCH = 12;

// ---------- DAC CODES ----------
static const uint8_t CODE_NEU = 0x80;  //   0V (DAC midpoint)

// ---------- GUARDRAILS ----------
static const float    MIN_AMP_V     = 0.0f;
static const float    MAX_AMP_V     = 15.0f;
static const uint32_t MIN_PULSE_US  = 50;
static const uint32_t APPLY_GRACE_US = 200000;  // 200 ms before first edge

// Map a signed voltage in [-15, +15] V to an 8-bit DAC code centered at 0x80.
static inline uint8_t voltsToCode(float v) {
  if (v < -MAX_AMP_V) v = -MAX_AMP_V;
  if (v > +MAX_AMP_V) v = +MAX_AMP_V;
  float code = ((v + MAX_AMP_V) / (2.0f * MAX_AMP_V)) * 255.0f;
  int   c    = (int)lroundf(code);
  if (c < 0) c = 0; if (c > 255) c = 255;
  return (uint8_t)c;
}

// ---------- WIFI / WEB ----------
static const uint8_t WIFI_CH = 1;
const char* AP_SSID = "AVCC_Biphasic_V3";
const char* AP_PASS = "12345678";
WebServer server(80);

// =====================================================================
//  LOW-LEVEL DAC BUS
// =====================================================================
static inline void setBus8(uint8_t v) {
  uint32_t set = 0, clr = 0;
  if (v & 0x01) set |= (1UL << DB0); else clr |= (1UL << DB0);
  if (v & 0x02) set |= (1UL << DB1); else clr |= (1UL << DB1);
  if (v & 0x04) set |= (1UL << DB2); else clr |= (1UL << DB2);
  if (v & 0x08) set |= (1UL << DB3); else clr |= (1UL << DB3);
  if (v & 0x10) set |= (1UL << DB4); else clr |= (1UL << DB4);
  if (v & 0x20) set |= (1UL << DB5); else clr |= (1UL << DB5);
  if (v & 0x40) set |= (1UL << DB6); else clr |= (1UL << DB6);
  if (v & 0x80) set |= (1UL << DB7); else clr |= (1UL << DB7);
  GPIO.out_w1tc = clr;
  GPIO.out_w1ts = set;
}

static inline void channelToChipAndDac(uint8_t ch1based,
                                        int &wrPin, uint8_t &dacSel) {
  uint8_t idx     = ch1based - 1;
  uint8_t chipIdx = idx / 4;
  dacSel = idx % 4;
  wrPin  = (chipIdx == 0) ? WR1 : (chipIdx == 1) ? WR2 : WR3;
}

static inline void setDacSelect(uint8_t dacSel) {
  if (dacSel & 0x01) GPIO.out_w1ts = (1UL << DAC_SEL0);
  else               GPIO.out_w1tc = (1UL << DAC_SEL0);
  if (dacSel & 0x02) GPIO.out_w1ts = (1UL << DAC_SEL1);
  else               GPIO.out_w1tc = (1UL << DAC_SEL1);
}

static inline void strobeWR(int wrPin) {
  GPIO.out_w1tc = (1UL << wrPin);
  delayMicroseconds(2);
  GPIO.out_w1ts = (1UL << wrPin);
}

static inline uint8_t mapLogicalToPhysical(uint8_t ch1based) {
  switch (ch1based) {
    case 2:  return 3;
    case 3:  return 2;
    case 6:  return 7;
    case 7:  return 6;
    case 10: return 11;
    case 11: return 10;
    default: return ch1based;
  }
}

static inline void writeChannelCode(uint8_t ch1based, uint8_t code) {
  uint8_t phys = mapLogicalToPhysical(ch1based);
  int wrPin; uint8_t dacSel;
  channelToChipAndDac(phys, wrPin, dacSel);

  setBus8(code);
  delayMicroseconds(1);
  setDacSelect(dacSel);
  delayMicroseconds(1);
  strobeWR(wrPin);
}

// =====================================================================
//  TIME HELPERS
// =====================================================================
static inline uint32_t nowUs() { return (uint32_t)micros(); }

static inline bool due(uint32_t t, uint32_t deadline) {
  return (int32_t)(t - deadline) >= 0;
}

// =====================================================================
//  PER-CHANNEL STATE
// =====================================================================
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

// ---------- FACTORY DEFAULTS + NVS ----------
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

// ---------- CROSS-TASK APPLY MESSAGE + QUEUE ----------
enum ApplyKind : uint8_t { APPLY_RUN = 1, APPLY_STOP_ALL = 2 };

struct ApplyMsg {
  ApplyKind   kind;
  bool        enabled[NCH];
  BurstParams params[NCH];     // pre-clamped per-channel burst params
  uint32_t    duration_ms[NCH];
};

static QueueHandle_t applyQueue = nullptr;
static const int APPLY_QUEUE_DEPTH = 4;

// ---------- APPLY MESSAGE HANDLER ----------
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

// ---------- SCHEDULER RUNTIME ----------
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
