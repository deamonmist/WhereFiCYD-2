// =====================================================================
//  WhereFiCYD-2 by Deamonmist — TISIPHONE (curve + reflection check, right board)
//  Second pair of ears: measures the target on the same channel, draws the
//  bell curve, and runs CSI capture while Alecto's CSI button is on.
//  Tap any reading for a short explanation.
//
//  Board : ESP32 Dev Module (CYD E32R28T), arduino-esp32 core 4.0.0 (TFT_eSPI needs the 2-line SPI2_HOST/SPI3_HOST patch)
//  Libs  : TFT_eSPI with your working User_Setup_ILI9341.h. Nothing else.
//  Screen: portrait, rotation 0 (240 x 320)
//
//  Touch needs no setup. If taps land beside your finger, hold BOOT 1 s on
//  the waiting screen to align it.
//
//  Protocol v3: flash BOTH boards. Versions ignore each other.
// =====================================================================
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Preferences.h>
#include "WfUi.h"

// Bench switch: 1 = no sniffer and no CSI, only test the ESP-NOW link on the target channel.
#ifndef WF_LINK_TEST
#define WF_LINK_TEST 0
#endif

#if !defined(CONFIG_ESP_WIFI_CSI_ENABLED) && !defined(CONFIG_ESP32_WIFI_CSI_ENABLED)
#error "This core build has WiFi CSI disabled; CSI capture cannot work."
#endif

#define BATT_PIN  -1      // battery gauge stays hidden until this is set. E32R28T docs say 34: check against a meter first
#define BATT_DIV  2.0f    // divider ratio (2.0 for two equal resistors)

// CSI verdict thresholds (dB peak-to-null after calibration). Provisional:
// taken from the simulation, tune them against real captures.
#define RIPPLE_CLEAN 2.5f
#define RIPPLE_MIXED 6.0f

TFT_eSPI tft; WfTouch touch; WfSound sound;
TFT_eSprite spr = TFT_eSprite(&tft);
bool sprOk = false;
Preferences prefs;

static const uint8_t BCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

// ---------------- state ----------------
enum { ST_IDLE, ST_TRACK } st = ST_IDLE;
int pillShown = -1;                               // redraw the big word only when it changes
volatile bool tgtOn = false; uint8_t tgt[6]; uint8_t tgtCh = 1; char tgtSsid[33] = ""; bool tgtDev = false;
volatile bool pendLock = false, pendRelease = false, pendCal = false; WfLock lockMsg;
WfLive live; volatile uint32_t lastA = 0;         // latest packet from Alecto
volatile bool csiOn = false;                      // CSI capture running (off = RSSI mode)
volatile uint32_t cRxLock = 0, cRxLive = 0;     // diagnostics, counted in the WiFi task
uint32_t nTx = 0, nTxErr = 0; uint8_t curCh = 0;

// RSSI accumulators
volatile int32_t rSum = 0; volatile uint32_t rCnt = 0;
float emaT = -100; bool tValid = false; uint32_t lastPktT = 0;

// CSI accumulators + processed state
float csiAcc[WF_BINS]; volatile uint32_t csiN = 0;
float profEma[WF_BINS], rel[WF_BINS]; bool haveProf = false; uint32_t lastCsi = 0;
uint32_t csiWin = 0, csiWinStart = 0; uint16_t csiRate = 0;
float ripple = 0; uint8_t verdict = V_NOCSI;

// calibration
float base[WF_BINS]; bool calValid = false; uint32_t calDoneUntil = 0, calFailUntil = 0; uint8_t calFailReason = 0;

// ---------------- callbacks (WiFi task: keep light) ----------------
void onRecv(const esp_now_recv_info_t *info, const uint8_t *d, int len) {
  if (wfOk(d, len, M_LOCK, sizeof(WfLock))) { memcpy((void *)&lockMsg, d, sizeof(WfLock)); pendLock = true; cRxLock = cRxLock + 1; return; }
  if (wfOk(d, len, M_LIVE, sizeof(WfLive))) {
    portENTER_CRITICAL(&mux); memcpy(&live, d, sizeof(WfLive)); portEXIT_CRITICAL(&mux);
    lastA = millis(); cRxLive = cRxLive + 1; return;
  }
  if (wfOk(d, len, M_RELEASE, sizeof(WfSimple))) { pendRelease = true; return; }
  if (wfOk(d, len, M_CAL, sizeof(WfSimple))) { pendCal = true; return; }
}
// Diagnostics: what PHY the target transmits with, and whether CSI fires at all.
volatile uint32_t dB = 0, dG = 0, dN = 0, dCsiAny = 0;   // target frames: 11b / 11g OFDM / 11n HT; CSI callbacks from any MAC
void onSniff(void *buf, wifi_promiscuous_pkt_type_t type) {
  if (!tgtOn) return;
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  if (p->rx_ctrl.sig_len < 24) return;
  if (memcmp(p->payload + 10, tgt, 6) != 0) return;
  portENTER_CRITICAL(&mux); rSum += p->rx_ctrl.rssi; rCnt = rCnt + 1; portEXIT_CRITICAL(&mux);
  if (p->rx_ctrl.sig_mode) dN = dN + 1;            // HT (802.11n): has LTF, gives CSI
  else if (p->rx_ctrl.rate <= 3) dB = dB + 1;      // 1/2/5.5/11 Mbps DSSS (802.11b): no LTF, no CSI
  else dG = dG + 1;                                // legacy OFDM 6-54 Mbps (802.11g): gives CSI
}
void onCsi(void *ctx, wifi_csi_info_t *info) {
  if (info) dCsiAny = dCsiAny + 1;
  if (!tgtOn || !csiOn || !info || !info->buf || info->len < 128) return;
  if (memcmp(info->mac, tgt, 6) != 0) return;
  const int8_t *b = info->buf;               // LLTF: [imag, real] per subcarrier, order 0..31, -32..-1
  float p[WF_BINS], m = 0;
  for (int i = 0; i < WF_BINS; i++) {
    int k = wfBinToK(i), idx = k >= 0 ? k : 64 + k;
    float im = b[2 * idx], re = b[2 * idx + 1];
    p[i] = re * re + im * im;
  }
  if (info->first_word_invalid) p[26] = p[27];   // ESP32 hw quirk: subcarrier +1 garbage
  for (int i = 0; i < WF_BINS; i++) m += p[i];
  m /= WF_BINS; if (m < 1.0f) return;
  portENTER_CRITICAL(&mux);
  for (int i = 0; i < WF_BINS; i++) csiAcc[i] += p[i] / m;   // normalised: AGC-gain independent
  csiN = csiN + 1;
  portEXIT_CRITICAL(&mux);
}

// ---------------- radio control ----------------
void idleFrame(); void drawTrackFrame();
void sendTo(const void *m, size_t n) {
  esp_err_t e = esp_now_send(BCAST, (const uint8_t *)m, n);
  if (e == ESP_OK) nTx = nTx + 1; else nTxErr = nTxErr + 1;
}
// Sniffer mode is switched on around set_channel: in plain STA mode the driver refuses a channel change while a scan/connect is pending.
bool setCh(uint8_t ch) {
  esp_wifi_set_promiscuous(true);
  esp_err_t e = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
#if WF_LINK_TEST
  esp_wifi_set_promiscuous(false);
#endif
  uint8_t pc = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pc, &sc); curCh = pc;
  Serial.printf("[T] set ch %u: %s, radio now on ch %u\n", ch, esp_err_to_name(e), pc);
  return e == ESP_OK && pc == ch;
}
void resetMeasure() {
  portENTER_CRITICAL(&mux); rSum = 0; rCnt = 0; csiN = 0; for (int i = 0; i < WF_BINS; i++) csiAcc[i] = 0; portEXIT_CRITICAL(&mux);
  tValid = false; emaT = -100; haveProf = false; lastCsi = 0; csiRate = 0; csiWin = 0; csiWinStart = millis();
  ripple = 0; verdict = V_NOCSI;
  portENTER_CRITICAL(&mux); live = WfLive(); live.trend = TR_WAIT; live.level10 = -1000; live.best10 = -9990; portEXIT_CRITICAL(&mux);
}
WfLive getLive() { WfLive l; portENTER_CRITICAL(&mux); l = live; portEXIT_CRITICAL(&mux); return l; }
void setCsi(bool on) {
  if (on == csiOn) return;
  portENTER_CRITICAL(&mux); csiN = 0; for (int i = 0; i < WF_BINS; i++) csiAcc[i] = 0; portEXIT_CRITICAL(&mux);
  haveProf = false; ripple = 0; verdict = V_NOCSI; csiRate = 0; csiWin = 0; csiWinStart = millis();
  for (int i = 0; i < WF_BINS; i++) rel[i] = 0;
#if !WF_LINK_TEST
  esp_err_t e = esp_wifi_set_csi(on);
  Serial.printf("[T] CSI %s: %s\n", on ? "ON" : "OFF", esp_err_to_name(e));
  if (e != ESP_OK) return;                         // stays as it was; loop() retries
#endif
  csiOn = on;
}
void doLock() {
  WfLock m; memcpy(&m, (const void *)&lockMsg, sizeof m); pendLock = false;
  uint8_t here = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&here, &sc);
  bool same = tgtOn && !memcmp(tgt, m.bssid, 6) && tgtCh == m.ch;
  Serial.printf("[T] LOCK '%s' ch%u heard on ch%u%s\n", m.ssid, m.ch, here, same ? " (already tracking, re-ack only)" : "");
  WfAck a; wfHdr(a.h, M_ACK); memcpy(a.bssid, m.bssid, 6); a.ch = m.ch;
  for (int i = 0; i < 3; i++) { sendTo(&a, sizeof a); delay(10); }   // answer on the channel the LOCK arrived on
  lastA = millis();
  if (same) { if (here != tgtCh) setCh(tgtCh); return; }
  tgtOn = false;
  memcpy(tgt, m.bssid, 6); tgtCh = m.ch; strlcpy(tgtSsid, m.ssid, 33); tgtDev = m.isDev;
  resetMeasure();
  setCh(tgtCh);
  lastA = millis(); tgtOn = true; st = ST_TRACK;
  tip.open = false; drawTrackFrame();
}
void goIdle() {
  tgtOn = false; pendRelease = false;
  setCsi(false);
  setCh(WF_HOME_CH);
  st = ST_IDLE; tip.open = false; sound.pct = -1; idleFrame();
  Serial.println("[T] idle on home channel, waiting for a LOCK");
}
void doCal() {
  pendCal = false;
  uint32_t now = millis();
  uint8_t r = CALR_OK;
  if (!csiOn) r = CALR_CSIOFF;
  else if (!haveProf) r = CALR_NOCSI;
  else if (now - lastCsi > 2000) r = CALR_STALECSI;
  Serial.printf("[T] CAL request: csiOn=%d csi=%u/s\n", (int)csiOn, csiRate);
  if (r != CALR_OK) {
    calFailReason = r; calFailUntil = now + 2000;
    Serial.printf("[T] CAL FAILED: %s\n", wfCalReason(r));
    return;
  }
  memcpy(base, profEma, sizeof base); calValid = true;
  prefs.putBytes("base", base, sizeof base); prefs.putBool("ok", true);
  calDoneUntil = now + 2000; calFailUntil = 0;
  Serial.println("[T] CAL OK: CSI baseline saved to flash");
}

// ---------------- processing ----------------
void tickRssi(uint32_t now) {
  int32_t s; uint32_t c;
  portENTER_CRITICAL(&mux); s = rSum; c = rCnt; rSum = 0; rCnt = 0; portEXIT_CRITICAL(&mux);
  if (c) { float r = (float)s / c; emaT = tValid ? emaT * 0.75f + r * 0.25f : r; tValid = true; lastPktT = now; }
  if (tValid && now - lastPktT > (tgtDev ? 60000u : 2000u)) tValid = false;   // devices go quiet between bursts
}
void tickCsi(uint32_t now) {
  if (!csiOn) return;
  float acc[WF_BINS]; uint32_t n;
  portENTER_CRITICAL(&mux); n = csiN; memcpy(acc, csiAcc, sizeof acc); csiN = 0; for (int i = 0; i < WF_BINS; i++) csiAcc[i] = 0; portEXIT_CRITICAL(&mux);
  if (n) {
    for (int i = 0; i < WF_BINS; i++) {
      float d = 10.0f * log10f(acc[i] / n + 1e-6f);
      profEma[i] = haveProf ? profEma[i] * 0.7f + d * 0.3f : d;
    }
    haveProf = true; lastCsi = now; csiWin += n;
  }
  if (now - csiWinStart >= 1000) { csiRate = csiWin * 1000 / (now - csiWinStart); csiWin = 0; csiWinStart = now; }
  if (!haveProf || now - lastCsi > 2000) { verdict = V_NOCSI; return; }
  float mean = 0;
  for (int i = 0; i < WF_BINS; i++) { rel[i] = profEma[i] - (calValid ? base[i] : 0); mean += rel[i]; }
  mean /= WF_BINS;
  float lo = 1e9, hi = -1e9;
  for (int i = 0; i < WF_BINS; i++) {
    rel[i] -= mean;
    if (abs(wfBinToK(i)) <= 24) { lo = min(lo, rel[i]); hi = max(hi, rel[i]); }   // skip filter-edge bins
  }
  ripple = hi - lo;
  verdict = ripple < RIPPLE_CLEAN ? V_CLEAN : ripple < RIPPLE_MIXED ? V_MIXED : V_BOUNCE;
}
static inline uint32_t ageMs(uint32_t now, uint32_t t);

void sendStatus(uint32_t now) {
  WfStatus s; wfHdr(s.h, M_STATUS);
  s.rssiT10 = (int16_t)(emaT * 10); s.ageT = (uint16_t)min(ageMs(now, lastPktT), (uint32_t)65000);
  s.ripple10 = (uint16_t)(ripple * 10); s.verdict = verdict; s.csiRate = csiRate;
  s.flags = (calValid ? F_CALVALID : 0) | (csiOn ? F_CSION : 0) | (now < calDoneUntil ? F_CALDONE : 0) | (tValid ? F_SIGNAL : 0)
            | (now < calFailUntil ? (F_CALFAIL | ((calFailReason << CALR_SHIFT) & CALR_MASK)) : 0);
  for (int i = 0; i < WF_BINS; i++) s.prof[i] = (int8_t)constrain(lroundf(rel[i] * 4), -127, 127);
  sendTo(&s, sizeof s);
}

// ---------------- drawing ----------------
#if BATT_PIN >= 0
int battPct() { float v = analogReadMilliVolts(BATT_PIN) * BATT_DIV / 1000.0f; return constrain((int)((v - 3.3f) * 111), 0, 100); }
void drawBattery() {
  int p = battPct(); tft.fillRect(204, 4, 34, 15, C_BG); tft.drawRect(206, 5, 26, 13, C_DIM); tft.fillRect(232, 9, 3, 5, C_DIM);
  tft.fillRect(208, 7, 22 * p / 100, 9, p < 20 ? C_BAD : C_HOT);
}
#else
void drawBattery() {}
#endif
void idleFrame() {
  tft.fillScreen(C_BG); text(tft, "WhereFi", 118, 6, 4, C_PINK, TR_DATUM); text(tft, "CYD-2", 122, 6, 4, C_ORANGE);
  text(tft, "Ready to help", 120, 262, 4, C_INK, MC_DATUM); text(tft, "Pick something to find on Alecto", 120, 292, 2, C_DIM, MC_DATUM);
}
void drawIdle(uint32_t now) {
  static uint32_t last = 0; if (now - last < 120) return; last = now;
  int q = (now / 40) % 60; tft.fillRect(24, 44, 192, 192, C_BG);
  for (int k = 0; k < 3; k++) { int rr = (20 + q + k * 20) % 80 + 10; tft.drawCircle(120, 140, rr, ramp(1.0f - rr / 100.0f)); }
  drawBattery();
}
// y: 0 name | 28 curve | 204 status | 240 signal | 292 footer
void drawTrackFrame() { tft.fillScreen(C_BG); text(tft, fit(tgtSsid, 200, 4).c_str(), 4, 2, 4, C_HOT); pillShown = -1; }
void drawTrack(uint32_t now) {
  WfLive l = getLive(); bool link = ageMs(now, lastA) < 1500;
  float level = l.level10 / 10.0f, diff = l.diff10 / 10.0f; int p = wfPct(level), bp = wfPct(l.best10 / 10.0f);
  bool show = link && l.trend != TR_LOST && l.level10 > -1000, best = l.best10 > -5000;
  drawBattery();
  const int W = 240, H = 172, baseY = H - 4;
  TFT_eSPI *g = sprOk ? (TFT_eSPI *)&spr : &tft; int oy = sprOk ? 0 : 28;
  if (sprOk) spr.fillSprite(C_BG); else tft.fillRect(0, 28, W, H, C_BG);
  if (show) {
    // Filled = signal now. Pale outline = a few seconds ago. Dashes = best spot so far.
    float t = p / 100.0f, hmax = 8 + t * 138, h0 = 8 + wfPct(level - diff) * 1.38f, sig = 44; int py = -1;
    for (int x = 0; x < W; x++) {
      float gx = expf(-((x - 120.0f) * (x - 120.0f)) / (2 * sig * sig)); int h = (int)(gx * hmax);
      if (h > 0) g->drawFastVLine(x, oy + baseY - h, h, ramp((0.15f + 0.85f * t) * (0.35f + 0.65f * gx)));
    }
    if (l.trend == TR_WARMER || l.trend == TR_COLDER || l.trend == TR_STEADY) for (int x = 0; x < W; x++) {
      int y = oy + baseY - (int)(expf(-((x - 120.0f) * (x - 120.0f)) / (2 * sig * sig)) * h0);
      if (py >= 0) g->drawFastVLine(x, min(y, py), abs(y - py) + 2, C_INK);
      py = y;
    }
    if (best) { int y = oy + baseY - 8 - (int)(bp * 1.38f); for (int x = 0; x < 204; x += 10) g->drawFastHLine(x, y, 5, C_HOT); text(*g, "BEST", 208, y - 3, 1, C_HOT); }
  } else text(*g, link ? "Can't hear it from here" : "Lost touch with Alecto", 120, oy + H / 2, 2, C_DIM, MC_DATUM);
  infoDot(*g, 229, oy + H - 12);
  if (sprOk) spr.pushSprite(0, 28);
  int st = link ? (int)l.trend : 99;
  if (st != pillShown) { pillShown = st; trendPill(st, 4, 204); }
  tft.fillRect(120, 204, 120, 32, C_BG); text(tft, show ? wfNear(p) : "", 236, 212, 2, C_INK, TR_DATUM);
  // big number, redrawn only when it changes
  static int lastP = -2; static uint32_t lastFull = 0; int shown = show ? p : -1;
  if (shown != lastP || now - lastFull > 3000) {
    lastP = shown; lastFull = now; char b[12]; if (show) snprintf(b, sizeof b, "%d%%", p); else strcpy(b, "--");
    tft.fillRect(0, 240, 130, 46, C_BG); tft.setFreeFont(&FreeSansBold24pt7b); text(tft, b, 6, 262, 1, show ? pctCol(p) : C_DIM, ML_DATUM); tft.setTextFont(1);
  }
  char b[48]; tft.fillRect(130, 240, 110, 46, C_BG); if (best) { snprintf(b, sizeof b, "best %d%%", bp); text(tft, b, 214, 254, 2, C_HOT, TR_DATUM); } infoDot(tft, 228, 262);
  tft.fillRect(0, 292, 240, 28, C_BG); uint16_t c = C_DIM;
  if (csiOn) {
    const char *v = "Reflections: checking..."; 
    if (verdict == V_CLEAN) { v = "Reflections: clear path"; c = C_HOT; } else if (verdict == V_MIXED) { v = "Reflections: some"; c = C_PINK; } else if (verdict == V_BOUNCE) { v = "Reflections: mostly bounced"; c = C_PURPLE; }
    strlcpy(b, v, sizeof b);
  } else {
    char ta[8] = "--", tt[8] = "--"; if (link && l.validA) snprintf(ta, 8, "%d%%", wfPct(l.rssiA10 / 10.0f)); if (tValid) snprintf(tt, 8, "%d%%", wfPct(emaT));
    snprintf(b, sizeof b, "Alecto %s    Tisiphone %s", ta, tt);
  }
  text(tft, b, 6, 298, 2, c); infoDot(tft, 228, 305);
}
void openTip(int y) {
  char v[64] = ""; WfLive l = getLive(); float level = l.level10 / 10.0f;
  if (st == ST_IDLE) { showTip("Tisiphone", "", "I'm the second pair of ears. Two antennas average out dead spots. Pick something on Alecto and I'll show how strong it is."); return; }
  if (y < 26) { snprintf(v, sizeof v, "Channel %d", tgtCh); showTip(tgtSsid, v, "What we're hunting. Both boards are tuned to its channel and ignore everything else."); }
  else if (y < 202) showTip("The curve", "Taller and hotter = closer", "Filled is now. The pale outline is a few seconds ago: grow past it and you're getting warmer. Dashes mark your best spot.");
  else if (y < 238) { snprintf(v, sizeof v, "%s  (%+.0f dB)", trendWord(l.trend), l.diff10 / 10.0f); showTip("Warmer / colder", v, "Compares the last second or two with a few seconds before. It reads change, so it only works while you walk."); }
  else if (y < 288) { snprintf(v, sizeof v, "%d%%  (%.0f dBm)", wfPct(level), level); showTip("Signal", v, "How loud the target is, averaged over both boards. 100% is touching it. BEST is the strongest spot you've stood in."); }
  else if (csiOn) { snprintf(v, sizeof v, "Waviness %.1f dB, %u readings/s%s", ripple, csiRate, calValid ? "" : ", uncalibrated"); showTip("Reflections", v, "Is the signal coming straight at you, or bouncing off a wall or window? If it's mostly bounced, move before trusting it."); }
  else showTip("Each board", "Alecto left, Tisiphone right", "What each antenna hears by itself. They differ by a few percent all the time. That's normal and doesn't show direction.");
}

// Age of a timestamp that another task may have set AFTER our 'now' was taken.
// Plain (now - t) underflows to ~4e9 in that case and reads as "ancient".
static inline uint32_t ageMs(uint32_t now, uint32_t t) { int32_t d = (int32_t)(now - t); return d < 0 ? 0 : (uint32_t)d; }

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  pinMode(21, OUTPUT); digitalWrite(21, HIGH);
  tft.init(); tft.setRotation(0);
  uiColours(); pinMode(0, INPUT_PULLUP);
  spr.setColorDepth(8); sprOk = spr.createSprite(240, 172) != nullptr;
  if (!sprOk) Serial.println("Sprite alloc failed, drawing direct (some flicker)");
  touch.begin(); sound.begin(); splash();

  prefs.begin("wfcyd2", false);
  calValid = prefs.getBool("ok", false);
  if (calValid && prefs.getBytes("base", base, sizeof base) != sizeof base) calValid = false;

  WiFi.mode(WIFI_STA); WiFi.disconnect();
  if (esp_now_init() != ESP_OK) Serial.println("ESP-NOW init failed");
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t p = {}; memcpy(p.peer_addr, BCAST, 6); p.channel = 0; p.ifidx = WIFI_IF_STA; p.encrypt = false;
  esp_now_add_peer(&p);

#if !WF_LINK_TEST
  wifi_promiscuous_filter_t f = {WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA};
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(onSniff);
  esp_wifi_set_promiscuous(true);                 // CSI from non-associated frames needs sniffer mode
  wifi_csi_config_t cfg = {};
  cfg.lltf_en = true; cfg.htltf_en = false; cfg.stbc_htltf2_en = false;
  cfg.ltf_merge_en = false; cfg.channel_filter_en = false;   // no smoothing: it would hide the ripple
  cfg.manu_scale = false; cfg.shift = 0;
  if (esp_wifi_set_csi_config(&cfg) != ESP_OK) Serial.println("CSI config failed");
  esp_wifi_set_csi_rx_cb(onCsi, nullptr);
  esp_wifi_set_csi(false);                         // RSSI mode until Alecto asks for CSI
#endif
  setCh(WF_HOME_CH); idleFrame();
  Serial.printf("Tisiphone up. csi_cal=%d linktest=%d\n", calValid, (int)WF_LINK_TEST);
}

uint32_t tRssi = 0, tCsi = 0;
void loop() {
  uint32_t now = millis();
  if (pendLock) doLock();
  if (pendRelease) goIdle();
  now = millis();                                  // doLock()/goIdle() take time and reset lastA
  serialKeys(); int x = 0, y = 0;
  if (touch.get(x, y)) {
    sound.tapTick();
    if (tip.open) { tipTap(x, y); if (st == ST_IDLE) idleFrame(); else drawTrackFrame(); } else openTip(y);
  }
  if (st == ST_IDLE) { if (bootHeld()) { runTouchSetup(); tip.open = false; idleFrame(); } if (!tip.open) drawIdle(now); return; }
  if (pendCal) doCal();
  if (ageMs(now, lastA) > 6000) { Serial.println("[T] Alecto silent 6 s"); goIdle(); return; }   // stay on the target channel a while so Alecto can find us
  { WfLive l = getLive(); if (l.wantCsi != csiOn) setCsi(l.wantCsi);
    if ((bool)l.sound != sound.on) sound.set(l.sound);
    sound.warmer = l.trend == TR_WARMER; sound.pct = ageMs(now, lastA) > 1500 || l.trend == TR_LOST || l.trend == TR_QUIET || l.level10 <= -1000 ? -1 : wfPct(l.level10 / 10.0f); }
  if (now - tRssi >= 100) { tRssi = now; tickRssi(now); }
  if (now - tCsi >= 200) { tCsi = now; tickCsi(now); sendStatus(now); if (!tip.open) drawTrack(now); }
  static uint32_t tLog = 0;
  if (now - tLog >= 2000) { tLog = now; Serial.printf("[T] ch%u Alecto heard %lums ago rxLive=%lu rxLock=%lu tx=%lu err=%lu tValid=%d csi=%u/s\n", curCh,
      (unsigned long)ageMs(now, lastA), (unsigned long)cRxLive, (unsigned long)cRxLock, (unsigned long)nTx, (unsigned long)nTxErr, (int)tValid, csiRate); }
  static uint32_t tDiag = 0;
  if (now - tDiag >= 2000) { tDiag = now;
    uint32_t b = dB, g = dG, n = dN, c = dCsiAny; dB = 0; dG = 0; dN = 0; dCsiAny = 0;
    Serial.printf("[T] target frames last 2 s: 11b=%lu  11g-OFDM=%lu  11n-HT=%lu | CSI callbacks from ANY device=%lu\n",
                  (unsigned long)b, (unsigned long)g, (unsigned long)n, (unsigned long)c);
    if (csiOn && c == 0) Serial.println("[T]   CSI pipeline silent for every device: CSI capture itself is not running");
    else if (csiOn && b && !g && !n) Serial.println("[T]   target sends only 802.11b frames: no CSI possible from it until it uses OFDM rates");
  }
}
