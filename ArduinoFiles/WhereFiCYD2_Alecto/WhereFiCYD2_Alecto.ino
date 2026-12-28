// =====================================================================
//  WhereFiCYD-2 by Deamonmist — ALECTO (list + control, left board)
//  Warmer/colder WiFi finder for networks AND the devices using them.
//
//  Board : ESP32 Dev Module (CYD E32R28T), arduino-esp32 core 4.0.0 (TFT_eSPI needs the 2-line SPI2_HOST/SPI3_HOST patch)
//  Libs  : TFT_eSPI with your working User_Setup_ILI9341.h. Nothing else.
//  Screen: portrait, rotation 0 (240 x 320)
//
//  LIST  : networks or devices, strongest first. Tap one for details.
//  INFO  : what it is, in plain words. FIND IT starts the hunt.
//  TRACK : both boards measure it. SWEEP = turn in place for a direction,
//          SOUND = clicks, CSI = reflection check. Tap any reading for a
//          short explanation.
//  Touch : needs no setup. If taps land beside your finger, hold BOOT 1 s
//          on the list screen to align it.
//
//  Protocol v3: flash BOTH boards. Versions ignore each other.
// =====================================================================
#include <WiFi.h>
#include <esp_wifi.h>
#include <esp_now.h>
#include <Preferences.h>
#include "WfUi.h"
#include "WfTrend.h"
#include "WfSweep.h"
#include "WfDevices.h"
#include "WfMakers.h"

// Bench switch: 1 = never enable the sniffer (no RSSI/CSI), only test the ESP-NOW link on the target channel.
#ifndef WF_LINK_TEST
#define WF_LINK_TEST 0
#endif

// ---------------- types (defined before any function so Arduino's prototypes see them) ----------------
struct Net { char ssid[33]; uint8_t bssid[6]; int8_t rssi; uint8_t ch; uint8_t enc; uint32_t first, last; bool isDev, joined, busy; uint8_t ap[6]; };

TFT_eSPI tft; WfTouch touch; WfSound sound; Preferences uiPrefs;
TFT_eSprite cardSpr = TFT_eSprite(&tft), barSpr = TFT_eSprite(&tft), graphSpr = TFT_eSprite(&tft);

// ---------------- lists ----------------
#define MAXNET 48
Net nets[MAXNET]; int nNets = 0;
enum { S_SIG, S_NAME, S_NEW } sortMode = S_SIG;
enum { TAB_NET, TAB_DEV } tab = TAB_NET;
int scroll = 0;
const int ROWS = 5, ROW_H = 39, LIST_Y = 78;       // 39 px = 7 mm, about a fingertip
Net shown[ROWS]; int nShown = 0;                   // exactly what is on screen, so a tap can't hit a re-sorted row
WfDevTable devTab, devCopy;                        // written by the sniffer / snapshot for drawing
volatile bool discover = false; volatile uint8_t hopCh = 1; uint32_t hopT = 0;

// ---------------- state ----------------
enum { MODE_LIST, MODE_INFO, MODE_TRACK } mode = MODE_LIST;
enum { SW_OFF, SW_READY, SW_TURN, SW_DONE } sw = SW_OFF;
Net tgt; bool linked = false; uint8_t view = TR_WAIT;   // view = the state shown on both screens
WfTrend trend; bool csiWant = false; uint32_t csiSince = 0;
WfSweep sweep; uint32_t swT = 0; int swDrawn = -1;
static const int HN = 116; int8_t hist[HN];        // strength history, one bar per 250 ms (0 = silent, else percent + 1)
static const uint8_t BCAST[6] = {0xFF,0xFF,0xFF,0xFF,0xFF,0xFF};

// sniffer accumulators (written in WiFi task)
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool sniffOn = false; uint8_t sniffMac[6];
volatile int32_t rSum = 0; volatile uint32_t rCnt = 0;
float emaA = -100; bool aValid = false; uint32_t lastPktA = 0;

// from Tisiphone
volatile bool ackGot = false;
WfStatus tStat; volatile bool statNew = false; uint32_t lastStat = 0;

uint32_t calWait = 0, calMsgUntil = 0; bool calOk = false; char calWhy[40] = "";   // CSI calibration handshake

// ---------------- diagnostics / link state ----------------
volatile uint32_t cRxAck = 0, cRxStat = 0;       // counted in the WiFi task
uint32_t nTx = 0, nTxErr = 0; int lastTxErr = 0;
uint8_t curCh = 0; bool wantProm = false;
enum { RL_OK, RL_TGT, RL_HOME } rl = RL_OK;      // relink phase: normal / searching on target ch / searching on home ch
uint32_t rlT = 0, rlPing = 0, lastHeard = 0; uint8_t relinks = 0, rlCyc = 0;

static inline uint32_t ageMs(uint32_t now, uint32_t t) { int32_t d = (int32_t)(now - t); return d < 0 ? 0 : (uint32_t)d; }


// ---------------- radio callbacks ----------------
void onRecv(const esp_now_recv_info_t *info, const uint8_t *d, int len) {
  if (wfOk(d, len, M_ACK, sizeof(WfAck))) { ackGot = true; cRxAck = cRxAck + 1; return; }
  if (wfOk(d, len, M_STATUS, sizeof(WfStatus))) {
    portENTER_CRITICAL(&mux); memcpy(&tStat, d, sizeof(WfStatus)); statNew = true; cRxStat = cRxStat + 1; portEXIT_CRITICAL(&mux);
  }
}
void onSniff(void *buf, wifi_promiscuous_pkt_type_t type) {
  const wifi_promiscuous_pkt_t *p = (const wifi_promiscuous_pkt_t *)buf;
  if (p->rx_ctrl.sig_len < 24) return;
  if (discover) {
    uint32_t now = millis();
    portENTER_CRITICAL(&mux); devTab.frame(p->payload, p->rx_ctrl.sig_len, p->rx_ctrl.rssi, hopCh, now); portEXIT_CRITICAL(&mux);
    return;
  }
  if (!sniffOn) return;
  if (memcmp(p->payload + 10, sniffMac, 6) != 0) return;   // addr2 = transmitter
  portENTER_CRITICAL(&mux); rSum += p->rx_ctrl.rssi; rCnt = rCnt + 1; portEXIT_CRITICAL(&mux);
}
void sendTo(const void *m, size_t n) {
  esp_err_t e = esp_now_send(BCAST, (const uint8_t *)m, n);
  if (e == ESP_OK) nTx = nTx + 1; else { nTxErr = nTxErr + 1; lastTxErr = (int)e; }
}
// Sniffer mode is switched on around set_channel: in plain STA mode the driver refuses a channel change while a scan/connect is pending.
bool setCh(uint8_t ch) {
  esp_wifi_set_promiscuous(true);
  esp_err_t e = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
  if (!wantProm) esp_wifi_set_promiscuous(false);
  uint8_t pc = 0; wifi_second_chan_t sc; esp_wifi_get_channel(&pc, &sc); curCh = pc;
  Serial.printf("[A] set ch %u: %s, radio now on ch %u\n", ch, esp_err_to_name(e), pc);
  return e == ESP_OK && pc == ch;
}


// ---------------- naming things ----------------
bool isOpen(uint8_t e) { return e == WIFI_AUTH_OPEN; }
const char *encName(uint8_t e) {
  switch ((wifi_auth_mode_t)e) {
    case WIFI_AUTH_OPEN: return "None (open)";
    case WIFI_AUTH_WEP: return "WEP (old, broken)";
    case WIFI_AUTH_WPA_PSK: return "WPA (old)";
    case WIFI_AUTH_WPA2_PSK: return "WPA2 password";
    case WIFI_AUTH_WPA_WPA2_PSK: return "WPA/WPA2 password";
    case WIFI_AUTH_WPA3_PSK: return "WPA3 password";
    case WIFI_AUTH_WPA2_WPA3_PSK: return "WPA2/WPA3 password";
    default: return "Special login";
  }
}
String macStr(const uint8_t *m) { char b[18]; snprintf(b, 18, "%02X:%02X:%02X:%02X:%02X:%02X", m[0],m[1],m[2],m[3],m[4],m[5]); return b; }
uint32_t quietMs(uint32_t now);
const Net *netOf(const uint8_t *b) { for (int i = 0; i < nNets; i++) if (!memcmp(nets[i].bssid, b, 6)) return &nets[i]; return nullptr; }
const char *kindName(uint8_t k) {
  switch (k) {
    case K_CAM: return "Makes cameras, doorbells, alarms";
    case K_GADGET: return "Plugs, sensors, speakers, cheap cameras";
    case K_PC: return "Usually a laptop or PC";
    case K_PHONE: return "Phones, tablets, laptops, TVs";
    case K_TV: return "TV, streaming or speakers";
    case K_PRINTER: return "Printers and PCs";
    case K_NET: return "Network gear";
    case K_GAME: return "Game console";
    default: return "Not on my list of common makers";
  }
}
void devName(const uint8_t *mac, char *out, int n) {   // the friendliest honest name we can give a device
  const WfMaker &m = wfMaker(mac);
  if (m.name[0]) snprintf(out, n, "%s %s", m.name, m.kind == K_CAM ? "camera?" : m.kind == K_GADGET ? "gadget" : m.kind == K_PC ? "computer" : "device");
  else snprintf(out, n, "%s %02X%02X", wfPrivateMac(mac) ? "Phone or laptop" : "Unknown device", mac[4], mac[5]);
}

// ---------------- network scanning ----------------
void startScan() { WiFi.scanNetworks(true, true, false, 110); }
void mergeScan(int n) {
  uint32_t now = millis();
  for (int i = 0; i < n; i++) {
    const uint8_t *b = WiFi.BSSID(i); if (!b) continue;
    int j = 0; for (; j < nNets; j++) if (!memcmp(nets[j].bssid, b, 6)) break;
    if (j == nNets) {
      if (nNets < MAXNET) nNets++;
      else { int w = 0; for (int k = 1; k < nNets; k++) if (nets[k].last < nets[w].last) w = k; j = w; }
      memcpy(nets[j].bssid, b, 6); nets[j].first = now;
    }
    strlcpy(nets[j].ssid, WiFi.SSID(i).c_str(), 33);
    nets[j].rssi = WiFi.RSSI(i); nets[j].ch = WiFi.channel(i); nets[j].enc = WiFi.encryptionType(i); nets[j].last = now;
  }
  for (int j = 0; j < nNets;) {                    // drop anything unseen for 60 s
    if (now - nets[j].last > 60000) nets[j] = nets[--nNets]; else j++;
  }
  WiFi.scanDelete();
}

// ---------------- device discovery (DEVICES tab) ----------------
void discoverStart() {
  esp_wifi_scan_stop(); WiFi.scanDelete();
  portENTER_CRITICAL(&mux); devTab.n = 0; portEXIT_CRITICAL(&mux);
  wifi_promiscuous_filter_t f = {WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA};
  esp_wifi_set_promiscuous_filter(&f); esp_wifi_set_promiscuous_rx_cb(onSniff); esp_wifi_set_promiscuous(true);
  hopCh = 1; hopT = millis(); esp_wifi_set_channel(hopCh, WIFI_SECOND_CHAN_NONE); discover = true;
}
void discoverStop() { discover = false; esp_wifi_set_promiscuous(false); }
void discoverStep(uint32_t now) {
  if (now - hopT < HOP_MS) return;
  hopT = now; uint8_t next = hopCh >= HOP_LAST ? 1 : hopCh + 1;
  if (next == 1) { portENTER_CRITICAL(&mux); devTab.endSweep(now); portEXIT_CRITICAL(&mux); }
  esp_wifi_set_channel(next, WIFI_SECOND_CHAN_NONE); hopCh = next;
}

// ---------------- LIST screen ----------------
bool before(const Net &a, const Net &b) {
  if (sortMode == S_NAME) { int c = strcasecmp(a.ssid[0] ? a.ssid : "~", b.ssid[0] ? b.ssid : "~"); return c ? c < 0 : a.rssi > b.rssi; }
  return sortMode == S_NEW ? a.first > b.first : a.rssi > b.rssi;
}
int gather(Net *out, int maxN) {                   // current tab as one sorted list
  int n = 0;
  if (tab == TAB_NET) { for (; n < nNets && n < maxN; n++) out[n] = nets[n]; }
  else {
    portENTER_CRITICAL(&mux); devCopy = devTab; portEXIT_CRITICAL(&mux);
    for (; n < devCopy.n && n < maxN; n++) {
      const WfDev &d = devCopy.d[n]; Net &o = out[n]; memset(&o, 0, sizeof o);
      memcpy(o.bssid, d.mac, 6); memcpy(o.ap, d.ap, 6); devName(d.mac, o.ssid, sizeof o.ssid);
      o.rssi = d.rssi; o.first = d.first; o.last = d.last; o.isDev = true; o.joined = d.joined; o.busy = WfDevTable::busy(d);
      const Net *a = d.joined ? netOf(d.ap) : nullptr; o.ch = a ? a->ch : d.ch;   // its network's channel is the truth, ours is a guess
    }
  }
  for (int i = 1; i < n; i++) { Net v = out[i]; int j = i - 1; while (j >= 0 && before(v, out[j])) { out[j + 1] = out[j]; j--; } out[j + 1] = v; }
  return n;
}
void drawListFrame() {
  tft.fillScreen(C_BG);
  button(2, 2, 117, 38, "NETWORKS", "", tab == TAB_NET); button(121, 2, 117, 38, "DEVICES", "", tab == TAB_DEV);
  button(2, 43, 186, 32, sortMode == S_SIG ? "Strongest first" : sortMode == S_NAME ? "By name" : "Newest first", "", false);
  button(192, 43, 46, 32, "?", "", false);
  button(2, 276, 84, 42, "UP", "", false); button(154, 276, 84, 42, "DOWN", "", false);
}
void bars(int x, int y, int pct, uint16_t c) { for (int i = 0; i < 4; i++) tft.fillRect(x + i * 6, y + 18 - (i + 1) * 4, 4, (i + 1) * 4, pct >= 10 + i * 22 ? c : C_LINE); }
void drawList() {
  static Net all[MAXNET]; int n = gather(all, MAXNET);
  scroll = constrain(scroll, 0, max(0, n - ROWS)); nShown = 0; char b[64];
  for (int r = 0; r < ROWS; r++) {
    int y = LIST_Y + r * ROW_H; tft.fillRect(0, y, 240, ROW_H, C_BG);
    if (scroll + r >= n) continue;
    const Net &e = all[scroll + r]; shown[nShown++] = e;
    bool old = ageMs(millis(), e.last) > 20000; int p = wfPct(e.rssi); uint16_t col = old ? C_DIM : pctCol(p);
    bars(4, y + 8, p, col);
    text(tft, fit(e.ssid, 160, 2).c_str(), 34, y + 4, 2, e.ssid[0] && !old ? C_INK : C_DIM);
    if (e.isDev) {
      const Net *a = e.joined ? netOf(e.ap) : nullptr;
      if (!e.joined) strcpy(b, "not connected"); else snprintf(b, sizeof b, "on %s", !a ? "an unlisted network" : a->ssid[0] ? a->ssid : "a hidden network");
      if (e.busy) { char t[64]; snprintf(t, sizeof t, "BUSY %.50s", b); strcpy(b, t); }
    } else strcpy(b, isOpen(e.enc) ? "Open, no password" : "Password protected");
    text(tft, fit(b, 160, 1).c_str(), 34, y + 24, 1, e.busy ? C_ORANGE : C_DIM);
    snprintf(b, sizeof b, "%d%%", p); text(tft, b, 236, y + 10, 2, col, TR_DATUM);
    tft.drawFastHLine(4, y + ROW_H - 1, 232, C_LINE);
  }
  if (!n) { text(tft, tab == TAB_NET ? "Looking for networks..." : "Listening for devices...", 120, 150, 2, C_INK, MC_DATUM); if (tab == TAB_DEV) text(tft, "They only show up when they talk", 120, 172, 1, C_DIM, MC_DATUM); }
  tft.fillRect(88, 276, 64, 42, C_BG);
  snprintf(b, sizeof b, "%d-%d", n ? scroll + 1 : 0, min(n, scroll + ROWS)); text(tft, b, 120, 288, 2, C_INK, MC_DATUM);
  snprintf(b, sizeof b, "of %d", n); text(tft, b, 120, 306, 2, C_DIM, MC_DATUM);
}
void showList() { mode = MODE_LIST; drawListFrame(); drawList(); }

// ---------------- INFO screen: one target, in plain words ----------------
const int INFO_Y = 40, INFO_H = 42;
void infoRow(int i, const char *label, const char *val, uint16_t c) {
  int y = INFO_Y + i * INFO_H; tft.fillRoundRect(2, y, 236, INFO_H - 4, 7, C_PANEL);
  text(tft, label, 10, y + 5, 1, C_DIM); text(tft, fit(val, 196, 2).c_str(), 10, y + 17, 2, c); infoDot(tft, 224, y + 19);
}
void drawInfo() {
  char b[64]; tft.fillScreen(C_BG); text(tft, fit(tgt.ssid, 232, 4).c_str(), 4, 8, 4, C_HOT);
  int p = wfPct(tgt.rssi); snprintf(b, sizeof b, "%d%%  %s", p, wfNear(p)); infoRow(0, "SIGNAL", b, pctCol(p));
  if (tgt.isDev) {
    const Net *a = tgt.joined ? netOf(tgt.ap) : nullptr;
    infoRow(1, "CONNECTED TO", !tgt.joined ? "Nothing right now" : a ? (a->ssid[0] ? a->ssid : "A hidden network") : "A network not on my list", C_INK);
    infoRow(2, "ACTIVITY", tgt.busy ? "Sending a lot" : "Light", tgt.busy ? C_ORANGE : C_INK);
  } else {
    infoRow(1, "SECURITY", encName(tgt.enc), isOpen(tgt.enc) ? C_ORANGE : C_INK);
    snprintf(b, sizeof b, "Channel %d", tgt.ch); infoRow(2, "RADIO LANE", b, C_INK);
  }
  const WfMaker &m = wfMaker(tgt.bssid); infoRow(3, "MAKER", m.name[0] ? m.name : wfPrivateMac(tgt.bssid) ? "Made-up address" : "Unknown", C_INK);
  infoRow(4, "ADDRESS", macStr(tgt.bssid).c_str(), C_INK);
  button(2, 256, 84, 62, "BACK", "", false); button(90, 256, 148, 62, "FIND IT", "start the hunt", true);
}
void infoTip(int i) {
  char v[64]; const WfMaker &m = wfMaker(tgt.bssid);
  if (i == 0) { snprintf(v, sizeof v, "%d%%  (%d dBm)", wfPct(tgt.rssi), tgt.rssi); showTip("Signal", v, "How loud it is from here. 100% means you're right on top of it. Walls, metal and people all lower it."); }
  else if (i == 1 && tgt.isDev) showTip("Connected to", "", "The network this device is using. In a rental, look for things on the host's network that nobody mentioned.");
  else if (i == 1) showTip("Security", encName(tgt.enc), "How the network is locked. Open means anyone nearby can join it.");
  else if (i == 2 && tgt.isDev) showTip("Activity", tgt.busy ? "Sending a lot" : "Light", "How much it uploads. A live camera uploads steadily, but so do backups and video calls.");
  else if (i == 2) { snprintf(v, sizeof v, "Channel %d", tgt.ch); showTip("Radio lane", v, "WiFi is split into lanes called channels. Both boards tune to this one while they hunt."); }
  else if (i == 3) showTip("Maker", m.name[0] ? kindName(m.kind) : "", wfPrivateMac(tgt.bssid) ? "It uses a made-up address, so the maker can't be looked up. Phones and laptops do this for privacy. Extra networks on one router do it too." : "Who made its WiFi hardware, looked up from the address. The brand on the box can be different.");
  else showTip("Address", macStr(tgt.bssid).c_str(), "Its hardware ID. Two things can share a name but not this, so this is what I lock onto.");
}

// ---------------- TRACK screen ----------------
int bestPct() { return wfPct(max(trend.best, trend.level)); }   // never show a best below where you're standing
// y: 0 name | 36 status | 72 signal card | 132 heat bar | 176 graph | 262 buttons
char lastPill[64] = "";
void drawTrackButtons() {
  button(2, 262, 56, 56, "BACK", "", false); button(61, 262, 57, 56, "SWEEP", "direction", false);
  button(121, 262, 57, 56, "SOUND", sound.on ? "on" : "off", sound.on); button(181, 262, 57, 56, "CSI", csiWant ? "on" : "off", csiWant);
}
void drawTrackFrame() {
  tft.fillScreen(C_BG); text(tft, fit(tgt.ssid, 208, 4).c_str(), 4, 6, 4, C_HOT); infoDot(tft, 229, 16);
  lastPill[0] = 0; swDrawn = -1; drawTrackButtons();
}
void pushHist() { memmove(hist, hist + 1, HN - 1); hist[HN - 1] = (view == TR_LOST || view == TR_QUIET) ? 0 : (int8_t)(wfPct(trend.level) + 1); }
void drawStatus(uint8_t st, const char *l1, const char *l2, uint16_t c) {
  char k[64]; snprintf(k, sizeof k, "%d%s%s", st, l1, l2); if (!strcmp(k, lastPill)) return;
  strlcpy(lastPill, k, sizeof lastPill);
  trendPill(st, 2, 36); tft.fillRect(118, 36, 122, 32, C_BG);
  text(tft, l1, 122, 36, 2, c); text(tft, l2, 122, 52, 2, c);
}
void drawCard(bool heard) {
  const int W = 236, H = 56; char b[24]; int p = wfPct(trend.level);
  cardSpr.fillSprite(C_BG); cardSpr.fillRoundRect(0, 0, W, H, 9, C_PANEL);
  if (heard) snprintf(b, sizeof b, "%d%%", p); else strcpy(b, "--");
  cardSpr.setFreeFont(&FreeSansBold24pt7b); text(cardSpr, b, 8, 28, 1, heard ? pctCol(p) : C_DIM, ML_DATUM); cardSpr.setTextFont(1);
  text(cardSpr, heard ? wfNear(p) : "Not heard", 214, 9, 2, C_INK, TR_DATUM);
  if (trend.hasBest()) { snprintf(b, sizeof b, "best %d%%", bestPct()); text(cardSpr, b, 214, 30, 2, C_HOT, TR_DATUM); }
  infoDot(cardSpr, 226, 28); cardSpr.pushSprite(2, 72);
}
void drawBar(bool heard) {                         // cold-to-hot strip with a YOU marker and a BEST flag
  const int x0 = 4, w = 228; barSpr.fillSprite(C_BG);
  for (int i = 0; i < w; i++) barSpr.drawFastVLine(x0 + i, 12, 12, ramp(0.12f + 0.88f * i / w));
  if (trend.hasBest()) { int bx = x0 + bestPct() * (w - 1) / 100; barSpr.fillRect(bx - 1, 9, 3, 17, C_INK); text(barSpr, "BEST", constrain(bx, 14, 222), 4, 1, C_HOT, MC_DATUM); }
  if (heard) { int yx = x0 + wfPct(trend.level) * (w - 1) / 100; for (int k = 0; k < 7; k++) barSpr.drawFastHLine(yx - k, 21 + k, 2 * k + 1, C_INK); text(barSpr, "YOU", constrain(yx, 12, 224), 34, 1, C_INK, MC_DATUM); }
  barSpr.pushSprite(2, 132);
}
void drawGraph(const WfStatus &s, bool csiUp, uint32_t now) {
  const int W = 236, H = 80;
  graphSpr.fillSprite(C_BG); graphSpr.fillRoundRect(0, 0, W, H, 9, C_PANEL);
  if (!csiWant) {
    text(graphSpr, "Last 30 seconds", 8, 5, 1, C_DIM);
    for (int i = 0; i < HN; i++) if (hist[i]) { int h = 3 + (hist[i] - 1) * 56 / 100; graphSpr.fillRect(2 + i * 2, H - 4 - h, 2, h, ramp(0.1f + 0.9f * hist[i] / 100.0f)); }
    if (trend.hasBest()) { int y = H - 7 - bestPct() * 56 / 100; for (int x = 4; x < W - 6; x += 8) graphSpr.drawFastHLine(x, y, 4, C_INK); }
  } else {
    const char *v = "Starting..."; uint16_t c = C_DIM;
    if (csiUp && s.verdict == V_CLEAN) { v = "Clear path"; c = C_HOT; } else if (csiUp && s.verdict == V_MIXED) { v = "Some reflection"; c = C_PINK; } else if (csiUp && s.verdict == V_BOUNCE) { v = "Mostly reflection"; c = C_PURPLE; }
    else if (!linked) v = "Needs Tisiphone"; else if (csiUp && now - csiSince > 5000) v = "This one can't be checked";
    if (now < calMsgUntil) { v = calOk ? "Calibrated" : calWhy; c = calOk ? C_HOT : C_BAD; }
    text(graphSpr, v, 8, 4, 2, c);
    if (csiUp && s.verdict != V_NOCSI) for (int k = 0; k < WF_BINS; k++) {
      int h = constrain((int)(s.prof[k] * 0.9f), -26, 26), x = 12 + k * 4 + (k >= 26 ? 4 : 0);
      if (h >= 0) graphSpr.fillRect(x, 50 - h, 3, h + 1, c); else graphSpr.fillRect(x, 50, 3, -h + 1, c);
    }
  }
  infoDot(graphSpr, 226, 11); graphSpr.pushSprite(2, 176);
}
void drawTrack() {
  WfStatus s; portENTER_CRITICAL(&mux); s = tStat; portEXIT_CRITICAL(&mux);
  uint32_t now = millis(); bool fresh = linked && ageMs(now, lastStat) < 1500, csiUp = csiWant && fresh && (s.flags & F_CSION);
  const char *a = "Hold still", *b = "3 seconds"; uint16_t c = C_INK; char q[24];
  if (view == TR_WARMER) { a = "Keep going"; b = "this way"; c = C_ORANGE; }
  else if (view == TR_LOST) { a = "Can't hear it."; b = "Move around"; c = C_BAD; }
  else if (view == TR_QUIET) { snprintf(q, sizeof q, "for %lu seconds", (unsigned long)(quietMs(now) / 1000)); a = "It went silent"; b = q; }
  else if (trend.passedIt()) { a = "You passed it."; b = "Go back a bit"; c = C_HOT; }
  else if (view == TR_COLDER) { a = "Wrong way."; b = "Turn around"; c = C_PURPLE; }
  else if (view == TR_STEADY) { a = "Take a few"; b = "steps"; }
  drawStatus(view, a, b, c);
  drawCard(view != TR_LOST); drawBar(view != TR_LOST); drawGraph(s, csiUp, now);
}
void trackTip(int y) {
  char v[80]; WfStatus s; portENTER_CRITICAL(&mux); s = tStat; portEXIT_CRITICAL(&mux);
  if (y < 34) { snprintf(v, sizeof v, "%s channel %d", macStr(tgt.bssid).c_str(), tgt.ch); showTip(tgt.ssid, v, tgt.isDev ? "The device you're hunting. I can only follow it while it's talking, so silent spells are normal." : "The network you're hunting. This leads you to the box that broadcasts it."); }
  else if (y < 70) { snprintf(v, sizeof v, "%s  (%+.0f dB)", trendWord(view), trend.diff); showTip("Warmer / colder", v, "Compares the last second or two with a few seconds before. It reads change, so it only works while you walk."); }
  else if (y < 130) {
    char t[8] = "--", l[8] = "--"; if (linked && (s.flags & F_SIGNAL)) snprintf(t, sizeof t, "%d%%", wfPct(s.rssiT10 / 10.0f)); if (aValid) snprintf(l, sizeof l, "%d%%", wfPct(emaA));
    snprintf(v, sizeof v, "Alecto %s, Tisiphone %s, average %.0f dBm", l, t, trend.level);
    showTip("Signal", v, "How loud the target is. 100% is touching it. A weak gadget may never reach 100%, so trust warmer and colder more.");
  }
  else if (y < 174) { if (trend.hasBest()) snprintf(v, sizeof v, "Best so far: %d%%", bestPct()); else strcpy(v, "No best spot yet"); showTip("Best spot", v, "YOU is the signal here. BEST is the strongest place you've stood. If YOU drops well below BEST, you walked past it.", "RESET BEST"); }
  else if (csiWant) { snprintf(v, sizeof v, "Waviness %.1f dB, %u readings/s", s.ripple10 / 10.0f, s.csiRate); showTip("Reflections", v, "Flat bars: it comes straight at you. Wavy: it's bouncing off something. To calibrate, stand 1 m from your own router.", "CALIBRATE"); }
  else showTip("History", "Last 30 seconds", "Signal over time, newest on the right. The dashed line is your best spot. Gaps mean it went silent.");
}

// ---------------- SWEEP: turn in place to get a direction ----------------
const int DX = 120, DY = 172, DR = 74;
void slice(int i, uint16_t c) {                    // one 10 degree wedge, 0 = straight ahead, clockwise
  float a0 = (i * 10 - 90) * 0.0174533f, a1 = (i * 10 + 10.5f - 90) * 0.0174533f;
  int x0 = DX + cosf(a0) * DR, y0 = DY + sinf(a0) * DR, x1 = DX + cosf(a1) * DR, y1 = DY + sinf(a1) * DR;
  int u0 = DX + cosf(a0) * 32, v0 = DY + sinf(a0) * 32, u1 = DX + cosf(a1) * 32, v1 = DY + sinf(a1) * 32;
  tft.fillTriangle(x0, y0, x1, y1, u0, v0, c); tft.fillTriangle(x1, y1, u0, v0, u1, v1, c);
}
void sweepFrame() {
  tft.fillRect(0, 34, 240, 286, C_BG); swDrawn = -1; lastPill[0] = 0;
  if (sw == SW_READY) {
    text(tft, "Which way is it?", 120, 48, 4, C_PINK, MC_DATUM);
    int y = wrapText("1. Hold me flat against your chest, screens facing you.", 10, 70, 222, 2, 18, C_INK) + 6;
    y = wrapText("2. Tap START. Turn right in one full circle, keeping pace with the ring. It takes 20 seconds.", 10, y, 222, 2, 18, C_INK) + 6;
    wrapText("Your body blocks the signal, so it's strongest when you face it.", 10, y, 222, 2, 18, C_DIM);
    button(2, 262, 84, 56, "CANCEL", "", false); button(90, 262, 148, 56, "START", "", true);
  } else if (sw == SW_TURN) {
    tft.drawCircle(DX, DY, DR + 3, C_LINE); button(2, 262, 236, 56, "CANCEL", "", false);
  } else {
    for (int i = 0; i < WfSweep::N; i++) if (sweep.enough) slice(i, sweep.sm[i] > -150 ? ramp(sweep.peak > sweep.low ? 0.15f + 0.85f * (sweep.sm[i] - sweep.low) / (sweep.peak - sweep.low) : 0.2f) : C_LINE);
    if (sweep.enough && sweep.clear) {
      float a = (sweep.angle - 90) * 0.0174533f; int mx = DX + cosf(a) * DR, my = DY + sinf(a) * DR;
      tft.fillCircle(mx, my, 9, C_INK); tft.fillCircle(mx, my, 6, C_ORANGE);
    }
    button(2, 262, 116, 56, "DONE", "", false); button(122, 262, 116, 56, "AGAIN", "", true);
  }
}
void drawSweep(uint32_t now) {
  char b[16];
  if (sw == SW_TURN) {
    int32_t t = (int32_t)(now - swT);
    if (t < 0) {                                   // 3-2-1 before the start
      int k = -t / 1000 + 1; if (k == swDrawn) return;
      swDrawn = k; tft.fillRect(0, 36, 240, 30, C_BG); text(tft, "Get ready", 120, 50, 4, C_INK, MC_DATUM);
      tft.fillCircle(DX, DY, 28, C_BG); snprintf(b, sizeof b, "%d", k); text(tft, b, DX, DY, 4, C_HOT, MC_DATUM); return;
    }
    int done = sweep.slot(t);
    if (swDrawn < 100) { tft.fillRect(0, 36, 240, 30, C_BG); text(tft, "Turn right, slowly", 120, 50, 4, C_PINK, MC_DATUM); swDrawn = 100; }
    else if (swDrawn - 100 == done) return;
    for (int i = swDrawn - 100; i < done; i++) slice(i, sweep.cnt[i] ? ramp((wfPct(sweep.at(i)) + 12) / 112.0f) : C_LINE);
    slice(done, C_INK); swDrawn = 100 + done;      // white wedge = where you should be facing right now
    tft.fillCircle(DX, DY, 28, C_BG); snprintf(b, sizeof b, "%d", max(1, (int)((SWEEP_MS - t) / 1000) + 1)); text(tft, b, DX, DY, 4, C_HOT, MC_DATUM);
  } else if (sw == SW_DONE) {
    // Live check: as they turn back toward the mark, tell them when they're on it.
    int st = !sweep.enough ? 1 : !sweep.clear ? 2 : (view != TR_LOST && trend.level >= sweep.peak - 1.5f) ? 3 : 4;
    if (st == swDrawn) return;
    swDrawn = st; tft.fillRect(0, 34, 240, 54, C_BG); tft.fillCircle(DX, DY, 28, C_BG);
    if (st == 1) { text(tft, "Too quiet to tell", 120, 48, 4, C_BAD, MC_DATUM); text(tft, "It hardly transmitted. Try again.", 120, 74, 2, C_DIM, MC_DATUM); }
    else if (st == 2) { text(tft, "No clear direction", 120, 48, 4, C_PURPLE, MC_DATUM); text(tft, "Move a few steps and try again", 120, 74, 2, C_DIM, MC_DATUM); }
    else { text(tft, sweep.where(), 120, 48, 4, C_HOT, MC_DATUM); text(tft, st == 3 ? "Signal peaks here. Walk forward." : "Turn that way to check", 120, 74, 2, st == 3 ? C_ORANGE : C_INK, MC_DATUM); }
    text(tft, "YOU", DX, DY, 2, C_INK, MC_DATUM);
  }
}
void sweepSet(int s) {
  sw = (decltype(sw))s;
  if (s == SW_TURN) { sweep.reset(); swT = millis() + 3000; }
  if (s == SW_OFF) { trend.restart(); view = TR_WAIT; drawTrackFrame(); drawTrack(); } else { sweepFrame(); drawSweep(millis()); }
}

// ---------------- lock / relink / release ----------------
void startSniff() {
#if !WF_LINK_TEST
  memcpy(sniffMac, tgt.bssid, 6);
  portENTER_CRITICAL(&mux); rSum = 0; rCnt = 0; portEXIT_CRITICAL(&mux);
  wifi_promiscuous_filter_t f = {WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA};
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous_rx_cb(onSniff);
  wantProm = true; esp_wifi_set_promiscuous(true);
  sniffOn = true;
#endif
}
void lockTarget() {
  const Net n = tgt;
  if (discover) discoverStop();
  tft.fillScreen(C_BG); text(tft, "Waking Tisiphone", 120, 145, 4, C_PINK, MC_DATUM); text(tft, "a few seconds", 120, 175, 2, C_DIM, MC_DATUM);
  esp_wifi_scan_stop();
  { uint32_t w = millis(); while (WiFi.scanComplete() == WIFI_SCAN_RUNNING && millis() - w < 3000) delay(10); }
  WiFi.scanDelete();
  sniffOn = false; wantProm = false;
  setCh(WF_HOME_CH);
  WfLock m; wfHdr(m.h, M_LOCK); memcpy(m.bssid, n.bssid, 6); m.ch = n.ch; strlcpy(m.ssid, n.ssid, 33); m.isDev = n.isDev;
  ackGot = false; uint32_t t0 = millis(), tp = 0;
  while (!ackGot && millis() - t0 < 6000) { if (millis() - tp >= 150) { tp = millis(); sendTo(&m, sizeof m); } delay(5); }
  linked = ackGot;
  Serial.printf("[A] handshake %s after %lu ms (tx %lu, tx errors %lu, last err %d)\n", linked ? "OK" : "FAILED",
                (unsigned long)(millis() - t0), (unsigned long)nTx, (unsigned long)nTxErr, lastTxErr);
  delay(200);                                      // let Tisiphone finish its ACK burst and hop first
  ackGot = false; statNew = false; lastStat = 0; lastHeard = millis();
  aValid = false; emaA = -100; calWait = calMsgUntil = 0; view = TR_WAIT; sw = SW_OFF;
  rl = RL_OK; relinks = 0;
  trend.reset(); csiWant = false; memset(hist, 0, sizeof hist);   // every hunt starts in RSSI mode
  wantProm = !WF_LINK_TEST;
  setCh(tgt.ch);
  startSniff();
  mode = MODE_TRACK; drawTrackFrame(); drawTrack();
  touch.flush();                                   // impatient taps during linking must not hit BACK
}
// Self-healing: if Tisiphone goes quiet, call out LOCK on the target channel, then on the home channel, and alternate.
void relinkStep(uint32_t now) {
  if (rl == RL_OK) {
    if (ageMs(now, lastHeard) <= 2000) return;
    rl = RL_TGT; rlT = now; rlPing = 0; ackGot = false; relinks++; rlCyc = 0;
    Serial.printf("[A] no STATUS for 2 s, relink #%u (searching ch %u)\n", relinks, curCh);
  }
  if (rl == RL_HOME && ackGot) {                   // Tisiphone was waiting on the home channel
    ackGot = false; Serial.println("[A] Tisiphone answered on home channel, rejoining target channel");
    delay(200); wantProm = !WF_LINK_TEST; setCh(tgt.ch); startSniff(); rl = RL_OK; lastHeard = millis(); return;
  }
  if (rl == RL_TGT && ackGot) { ackGot = false; rl = RL_OK; lastHeard = now; Serial.println("[A] Tisiphone answered on target channel"); return; }
  if (now - rlPing >= 200) {
    rlPing = now;
    WfLock m; wfHdr(m.h, M_LOCK); memcpy(m.bssid, tgt.bssid, 6); m.ch = tgt.ch; strlcpy(m.ssid, tgt.ssid, 33); m.isDev = tgt.isDev;
    sendTo(&m, sizeof m);
  }
  // After 2 failed rounds, hunt solo: stay on the target channel and only peek at home for 1.5 s every 12 s.
  if (rl == RL_TGT && now - rlT > (rlCyc < 2 ? 2000u : 12000u)) { rl = RL_HOME; rlT = now; wantProm = false; sniffOn = false; setCh(WF_HOME_CH); }
  else if (rl == RL_HOME && now - rlT > (rlCyc < 2 ? 2500u : 1500u)) { rl = RL_TGT; rlCyc++; rlT = now; wantProm = !WF_LINK_TEST; setCh(tgt.ch); startSniff(); }
}
void release() {
  WfSimple m; wfHdr(m.h, M_RELEASE);
  for (int i = 0; i < 3; i++) { sendTo(&m, sizeof m); delay(30); }
  sniffOn = false; wantProm = false; esp_wifi_set_promiscuous(false);
  rl = RL_OK; linked = false; csiWant = false;
  sw = SW_OFF; sound.pct = -1;
  if (tab == TAB_DEV) discoverStart(); else startScan();
  showList();
}


// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  pinMode(21, OUTPUT); digitalWrite(21, HIGH);     // CYD backlight
  pinMode(0, INPUT_PULLUP);
  tft.init(); tft.setRotation(0); uiColours();
  cardSpr.setColorDepth(16); barSpr.setColorDepth(16); graphSpr.setColorDepth(16);
  if (!cardSpr.createSprite(236, 56) || !barSpr.createSprite(236, 40) || !graphSpr.createSprite(236, 80)) Serial.println("Sprite alloc failed: some panels will be blank");
  touch.begin(); sound.begin();
  uiPrefs.begin("wfui", false); sound.set(uiPrefs.getBool("snd", false));
  splash();

  WiFi.mode(WIFI_STA); WiFi.disconnect();
  if (esp_now_init() != ESP_OK) Serial.println("ESP-NOW init failed");
  esp_now_register_recv_cb(onRecv);
  esp_now_peer_info_t p = {}; memcpy(p.peer_addr, BCAST, 6); p.channel = 0; p.ifidx = WIFI_IF_STA; p.encrypt = false;
  esp_now_add_peer(&p);
  startScan(); showList();
}

uint32_t tList = 0, tTick = 0, tDraw = 0, tHist = 0;
uint32_t ageA(uint32_t now) { return aValid ? ageMs(now, lastPktA) : 999999; }
uint32_t ageT(uint32_t now) {                      // time since Tisiphone heard the target, as of now
  WfStatus s; portENTER_CRITICAL(&mux); s = tStat; portEXIT_CRITICAL(&mux);
  return linked && lastStat && ageMs(now, lastStat) < 1500 && (s.flags & F_SIGNAL) ? s.ageT + ageMs(now, lastStat) : 999999;
}
uint32_t quietMs(uint32_t now) { return min(ageA(now), ageT(now)); }

void think(uint32_t now) {                         // 10 Hz: fuse both boards, decide what to say
  WfStatus st; portENTER_CRITICAL(&mux); st = tStat; portEXIT_CRITICAL(&mux);
  if (rl == RL_HOME) return;                       // off channel on purpose
  // Networks beacon 10x a second. Devices talk in bursts: learn only while they talk, freeze while they don't.
  uint32_t lim = tgt.isDev ? 600 : 2200; bool a = ageA(now) < lim, t = ageT(now) < lim;
  if (a || t || !tgt.isDev) trend.tick(a, emaA, t, st.rssiT10 / 10.0f);
  uint32_t q = quietMs(now);
  view = !tgt.isDev ? trend.state : q > 60000 ? TR_LOST : q > 3000 ? TR_QUIET : trend.state;
  int32_t st0 = (int32_t)(now - swT);
  if (sw == SW_TURN && st0 >= 0) {
    if (st0 < SWEEP_MS) { if (a || t) sweep.add(st0, trend.now); }
    else {
      sweep.finish(); Serial.printf("[A] sweep: enough=%d clear=%d angle=%d peak=%.1f low=%.1f\n", (int)sweep.enough, (int)sweep.clear, sweep.angle, sweep.peak, sweep.low);
      sweepSet(SW_DONE);
    }
  }
  if (sw != SW_OFF && view != TR_LOST) view = TR_SWEEP;
  sound.warmer = view == TR_WARMER; sound.pct = (view == TR_LOST || view == TR_QUIET || trend.n < 3) ? -1 : wfPct(trend.level);
}
void trackTouch(int x, int y) {
  if (sw != SW_OFF) {
    if (y < 254) return;
    if (sw == SW_READY) sweepSet(x < 88 ? SW_OFF : SW_TURN); else if (sw == SW_TURN) sweepSet(SW_OFF); else sweepSet(x < 120 ? SW_OFF : SW_READY);
    return;
  }
  if (y < 259) { trackTip(y); return; }
  if (x < 60) { button(2, 262, 56, 56, "BACK", "", true); release(); }
  else if (x < 120) sweepSet(SW_READY);
  else if (x < 180) { sound.set(!sound.on); uiPrefs.putBool("snd", sound.on); sound.tapTick(); drawTrackButtons(); }
  else { csiWant = !csiWant; csiSince = millis(); calWait = calMsgUntil = 0; drawTrackButtons(); drawTrack(); Serial.printf("[A] CSI %s\n", csiWant ? "ON" : "OFF"); }
}
void listTouch(int x, int y) {
  if (y < 41) {
    int want = x < 120 ? TAB_NET : TAB_DEV; if (want == tab) return;
    tab = (decltype(tab))want; scroll = 0;
    if (tab == TAB_DEV) discoverStart(); else { discoverStop(); startScan(); }
    showList();
  } else if (y < LIST_Y) {
    if (x < 190) { sortMode = sortMode == S_SIG ? S_NAME : sortMode == S_NAME ? S_NEW : S_SIG; scroll = 0; showList(); }
    else if (tab == TAB_NET) showTip("Networks", "Boxes that broadcast WiFi", "Routers, extenders, hotspots, some cameras. Tap one to see what it is, then hunt it down. Only 2.4 GHz ones show up.");
    else showTip("Devices", "Things that use WiFi", "Phones, TVs, plugs, cameras. A hidden camera is usually here, not under Networks. Quiet ones take a while to appear. BUSY means it's uploading a lot.");
  } else if (y >= LIST_Y + ROWS * ROW_H) {
    bool up = x < 120; button(up ? 2 : 154, 276, 84, 42, up ? "UP" : "DOWN", "", true); scroll += up ? -ROWS : ROWS;
    drawList(); delay(60); button(up ? 2 : 154, 276, 84, 42, up ? "UP" : "DOWN", "", false);
  } else {
    int i = constrain((y - LIST_Y) / ROW_H, 0, ROWS - 1); if (i >= nShown) return;
    tft.drawRoundRect(0, LIST_Y + i * ROW_H, 240, ROW_H, 6, C_PINK); tgt = shown[i]; mode = MODE_INFO; delay(60); drawInfo();
  }
}
void redraw() {
  if (mode == MODE_LIST) showList(); else if (mode == MODE_INFO) drawInfo();
  else if (sw != SW_OFF) sweepFrame(); else { drawTrackFrame(); drawTrack(); }
}

void loop() {
  uint32_t now = millis(); int x = 0, y = 0; serialKeys();
  bool tapped = touch.get(x, y); if (tapped) sound.tapTick();
  if (tapped && tip.open) {                        // a tooltip eats the tap that closes it
    bool act = tipTap(x, y); tapped = false;
    if (act && mode == MODE_TRACK && csiWant) {
      WfSimple m; wfHdr(m.h, M_CAL); for (int i = 0; i < 3; i++) { sendTo(&m, sizeof m); delay(20); }
      calWait = millis(); Serial.println("[A] CSI CAL requested");
    } else if (act && mode == MODE_TRACK) trend.reset();
    redraw();
  }
  now = millis();                                  // the block above can take a while
  if (mode != MODE_TRACK) {
    if (tab == TAB_DEV) discoverStep(now);
    else { int sc = WiFi.scanComplete(); if (sc >= 0) { mergeScan(sc); startScan(); } else if (sc == WIFI_SCAN_FAILED) startScan(); }
    if (mode == MODE_LIST) {
      if (now - tList > 1000 && !touch.held && !tip.open) { tList = now; drawList(); }   // don't shuffle rows under a finger
      if (bootHeld()) { runTouchSetup(); tip.open = false; showList(); return; }
      if (tapped) listTouch(x, y);
    } else if (tapped) {
      if (y >= 250) { if (x < 88) { button(2, 256, 84, 62, "BACK", "", true); delay(60); showList(); } else lockTarget(); }
      else if (y >= INFO_Y) infoTip(min(4, (y - INFO_Y) / INFO_H));
    }
    return;
  }
  if (now - tTick >= 100) {                        // 10 Hz
    tTick = now; int32_t s; uint32_t c;
    portENTER_CRITICAL(&mux); s = rSum; c = rCnt; rSum = 0; rCnt = 0; portEXIT_CRITICAL(&mux);
    if (c) { float r = (float)s / c; emaA = aValid ? emaA * 0.75f + r * 0.25f : r; aValid = true; lastPktA = now; }
    if (rl == RL_HOME) lastPktA = now;             // off channel on purpose: freeze the reading, don't call it lost
    if (aValid && now - lastPktA > (tgt.isDev ? 60000u : 2000u)) aValid = false;
    think(now);
    WfLive m; wfHdr(m.h, M_LIVE); m.rssiA10 = (int16_t)(emaA * 10); m.validA = aValid; m.wantCsi = csiWant; m.trend = view; m.sound = sound.on;
    m.level10 = (int16_t)(trend.level * 10); m.diff10 = (int16_t)(trend.diff * 10); m.best10 = trend.hasBest() ? (int16_t)(max(trend.best, trend.level) * 10) : -9990;
    sendTo(&m, sizeof m);
  }
  if (statNew) {
    statNew = false; lastStat = now; lastHeard = now; linked = true;
    if (rl == RL_TGT) { rl = RL_OK; Serial.println("[A] relink OK (STATUS back on target channel)"); }
    if (calWait && (tStat.flags & F_CALDONE)) {
      calWait = 0; calOk = true; calMsgUntil = now + 4000;
      Serial.println("[A] CAL OK (CSI baseline confirmed by Tisiphone)");
    } else if (calWait && (tStat.flags & F_CALFAIL)) {
      uint8_t r = (tStat.flags & CALR_MASK) >> CALR_SHIFT;
      calWait = 0; calOk = false; calMsgUntil = now + 5000; strlcpy(calWhy, wfCalReason(r), sizeof calWhy);
      Serial.printf("[A] CAL FAILED (Tisiphone says): %s | Tisiphone csi=%u/s, Alecto RSSI valid=%d %.1f\n",
                    calWhy, tStat.csiRate, (int)aValid, emaA);
      if (r == CALR_NOCSI || r == CALR_STALECSI)
        Serial.println("[A]   hint: target may only be sending 802.11b beacons (no CSI). Put traffic on it or disable 11b rates.");
    }
  }
  relinkStep(now);
  if (now - tHist >= 250) { tHist = now; pushHist(); }
  static uint32_t tLog = 0;
  if (now - tLog >= 2000) { tLog = now; Serial.printf("[A] ch%u rl=%d tx=%lu err=%lu rxS=%lu rxA=%lu heard %lums ago emaA=%.1f level=%.1f change=%+.1f state=%u csi=%d\n", curCh, (int)rl,
      (unsigned long)nTx, (unsigned long)nTxErr, (unsigned long)cRxStat, (unsigned long)cRxAck, (unsigned long)(ageMs(now, lastHeard)), emaA, trend.level, trend.diff, trend.state, (int)csiWant); }
  if (calWait && now - calWait > 3000) {
    calWait = 0; calOk = false; calMsgUntil = now + 5000; strlcpy(calWhy, "no reply from Tisiphone", sizeof calWhy);
    Serial.println("[A] CAL FAILED: Tisiphone never answered the CAL request (3 s). Link drop or old Tisiphone firmware.");
  }
  if (now - tDraw >= 200 && !tip.open) { tDraw = now; if (sw != SW_OFF) drawSweep(now); else drawTrack(); }
  if (tapped) trackTouch(x, y);
}
