// =====================================================================
//  SAUMEL ELECTRICAL — BURST V3 (per-channel burst protocol, standalone)
//
//  Standalone 12-channel rig. Each channel independently runs a BURST
//  protocol: trains of symmetric biphasic pulses grouped into bursts,
//  separated by a neutral inter-burst gap, for a per-channel total
//  duration after which that channel auto-stops (parks neutral).
//
//  Per-channel fields (web UI, with reference-protocol defaults):
//    • Phase (us)        width of EACH biphasic lobe          (2000)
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
static volatile uint32_t chStopAt_ms[NCH];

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
static const float    MAX_INTRA_HZ   = 500.0f;
static const uint16_t MIN_PULSES     = 1;
static const uint16_t MAX_PULSES     = 1000;
static const float    MIN_INTER_S    = 0.0f;
static const float    MAX_INTER_S    = 600.0f;     // 10 min cap
static const float    MIN_DUR_MIN    = 0.1f;
static const float    MAX_DUR_MIN    = 1440.0f;    // 24 h cap
static const uint8_t  POL_DEFAULT    = POL_CATHODIC_FIRST;

// ---------- CONFIG (loop() only) ----------
static bool     cfgEnable[NCH];
static float    cfgPhaseUs[NCH];     // lobe width, microseconds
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
    cfgPhaseUs[i]  = 2000.0f;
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
    snprintf(k, sizeof(k), "pu%02d", i); cfgPhaseUs[i]  = prefs.getFloat(k, 2000.0f);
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
    snprintf(k, sizeof(k), "pu%02d", i); prefs.putFloat(k, cfgPhaseUs[i]);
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

// =====================================================================
//  WEB UI
// =====================================================================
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
  ".cap{display:block;font-size:11px;color:#888;margin-top:2px}"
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

static void sendChannelRow(int i) {
  char buf[768];
  int ch = i + 1;
  const char* chk = cfgEnable[i] ? " checked" : "";
  const char* run = chanActive[i] ? "running" : "stopped";
  snprintf(buf, sizeof(buf),
    "<tr>"
      "<td class='ch'>%d</td>"
      "<td><input type='checkbox' name='en%d' value='1'%s></td>"
      "<td><input type='number' step='1'    min='50'   name='ph%d' value='%.0f'>"
        "<span class='cap' id='cap%d'></span></td>"
      "<td><input type='number' step='0.1'  min='%.2f' max='%.2f' name='ih%d' value='%.2f'></td>"
      "<td><input type='number' step='1'    min='%u'   max='%u'   name='pb%d' value='%u'></td>"
      "<td><input type='number' step='0.1'  min='%.2f' max='%.2f' name='ib%d' value='%.2f'></td>"
      "<td><input type='number' step='0.1'  min='%.1f' max='%.1f' name='a%d'  value='%.1f'></td>"
      "<td><input type='number' step='0.1'  min='%.2f' max='%.1f' name='dm%d' value='%.1f'></td>"
      "<td>",
    ch,
    ch, chk,
    ch, cfgPhaseUs[i], ch,
    MIN_INTRA_HZ, MAX_INTRA_HZ, ch, cfgIntraHz[i],
    (unsigned)MIN_PULSES, (unsigned)MAX_PULSES, ch, (unsigned)cfgPulses[i],
    MIN_INTER_S, MAX_INTER_S, ch, cfgInterS[i],
    MIN_AMP_V, MAX_AMP_V, ch, cfgAmpV[i],
    MIN_DUR_MIN, MAX_DUR_MIN, ch, cfgDurMin[i]);
  server.sendContent(buf);
  sendPolarityOptions(ch, cfgPolarity[i]);
  // close polarity cell, show per-channel run state
  char tail[64];
  snprintf(tail, sizeof(tail), "</td><td id='st%d'>%s</td></tr>", ch, run);
  server.sendContent(tail);
}

static void handleRoot() {
  server.setContentLength(CONTENT_LENGTH_UNKNOWN);
  server.send(200, "text/html", "");
  server.sendContent(PAGE_HEAD);

  char hdr[520];
  snprintf(hdr, sizeof(hdr),
    "<h1>Saumel Electrical &mdash; Burst v3 (<span id='hstate'>%s</span>)%s</h1>"
    "<form method='POST' action='/apply'>"
    "<table><thead><tr>"
    "<th>Ch</th><th>On</th><th>Phase (&micro;s)</th><th>Intra Hz</th><th>Pulses/burst</th>"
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
    "Load reloads it (Apply to use); Factory Reset rewrites the form with defaults (Save to persist). "
    "At high Intra&nbsp;Hz each phase is capped to half the period (shown under each Phase field); "
    "e.g. 500&nbsp;Hz &rarr; &le;1000&nbsp;&micro;s/phase."
    "</div>"
    "<script>"
    "(function(){"
    "function upd(ch){"
    "var ih=document.querySelector('[name=ih'+ch+']');"
    "var ph=document.querySelector('[name=ph'+ch+']');"
    "var cap=document.getElementById('cap'+ch);"
    "if(!ih||!ph||!cap)return;"
    "var f=parseFloat(ih.value);"
    "if(!(f>0)){cap.innerHTML='';return;}"
    "var m=Math.floor(1e6/(2*f));"
    "ph.max=m;"
    "cap.innerHTML='max '+m+' &micro;s';"
    "cap.style.color=(parseFloat(ph.value)>m)?'#fb6':'#888';"
    "}"
    "document.querySelectorAll('[name^=ih]').forEach(function(el){"
    "var ch=el.name.slice(2);"
    "upd(ch);"
    "el.addEventListener('input',function(){upd(ch);});"
    "var ph=document.querySelector('[name=ph'+ch+']');"
    "if(ph)ph.addEventListener('input',function(){upd(ch);});"
    "});"
    "function poll(){"
    "fetch('/status').then(function(r){return r.json();}).then(function(a){"
    "var any=false;"
    "a.forEach(function(o,i){"
    "var st=document.getElementById('st'+(i+1));"
    "if(!st)return;"
    "if(o.a){st.textContent=o.r>0?('running ('+o.r+'s)'):'running';st.style.color='#7d7';any=true;}"
    "else{st.textContent='stopped';st.style.color='#888';}"
    "});"
    "var h=document.getElementById('hstate');"
    "if(h)h.textContent=any?'running':'stopped';"
    "}).catch(function(){});"
    "}"
    "setInterval(poll,2000);poll();"
    "})();"
    "</script>"
    "</body></html>");
  server.client().stop();
}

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
    float ph  = argFloatOrDefault("ph" + chS, cfgPhaseUs[i]);
    float ih  = argFloatOrDefault("ih" + chS, cfgIntraHz[i]);
    long  pb  = argLongOrDefault ("pb" + chS, cfgPulses[i]);
    float ib  = argFloatOrDefault("ib" + chS, cfgInterS[i]);
    float a   = argFloatOrDefault("a"  + chS, cfgAmpV[i]);
    float dm  = argFloatOrDefault("dm" + chS, cfgDurMin[i]);
    long  po  = argLongOrDefault ("po" + chS, cfgPolarity[i]);

    // Clamp to guardrails.
    if (ph < (float)MIN_PULSE_US) ph = (float)MIN_PULSE_US;   // 50 us floor
    if (ph > 1000000.0f)          ph = 1000000.0f;            // 1 s ceiling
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
    cfgPhaseUs[i]  = ph;
    cfgIntraHz[i]  = ih;
    cfgPulses[i]   = (uint16_t)pb;
    cfgInterS[i]   = ib;
    cfgAmpV[i]     = a;
    cfgDurMin[i]   = dm;
    cfgPolarity[i] = (uint8_t)po;

    BurstParams &p = m.params[i];
    p.phase_us         = (uint32_t)lroundf(ph);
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

static void handleStop() {
  ApplyMsg m{};
  m.kind = APPLY_STOP_ALL;
  xQueueSend(applyQueue, &m, 0);
  runningAny = false;

  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

// Persist whatever is currently in RAM (the last applied / loaded state).
// Form fields posted with this request are intentionally ignored — Save
// is decoupled from form edits so a typo in a field can't reach flash
// without going through Apply first.
static void handleSave() {
  saveSettingsToFlash();
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

static void handleLoad() {
  loadSettingsFromFlash();
  // RAM now matches flash; running channels are untouched (user must
  // press Apply if they want the loaded values to take effect).
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

static void handleFactory() {
  factoryDefaultsToRAM();
  server.sendHeader("Location", "/");
  server.send(303, "text/plain", "");
}

static void handleNotFound() {
  server.send(404, "text/plain", "Not found");
}

// Live per-channel run state for the UI poller. Returns a compact JSON array
// [{"a":1,"r":3580}, ...] where a = active (1/0) and r = whole seconds left
// until this channel's duration elapses (0 if stopped or already past).
static void handleStatus() {
  char js[320];
  int n = 0;
  js[n++] = '[';
  uint32_t now = millis();
  for (uint8_t i = 0; i < NCH; i++) {
    long rem = 0;
    if (chanActive[i]) {
      int32_t d = (int32_t)(chStopAt_ms[i] - now);
      rem = (d > 0) ? (d / 1000) : 0;
    }
    n += snprintf(js + n, sizeof(js) - n, "%s{\"a\":%d,\"r\":%ld}",
                  (i ? "," : ""), chanActive[i] ? 1 : 0, rem);
  }
  if (n < (int)sizeof(js) - 1) js[n++] = ']';
  js[n] = '\0';
  server.send(200, "application/json", js);
}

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
  server.on("/status",  HTTP_GET,  handleStatus);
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
