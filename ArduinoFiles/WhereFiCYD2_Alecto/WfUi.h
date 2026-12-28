// WfUi.h — look, feel and tooltips shared by both screens. Portrait 240 x 320.
#pragma once
#include <TFT_eSPI.h>
#include "WhereFiProto.h"
#include "WfTouch.h"
#include "WfSound.h"

extern TFT_eSPI tft; extern WfTouch touch; extern WfSound sound;
static uint16_t C_BG, C_PANEL, C_LINE, C_INK, C_DIM, C_PINK, C_PURPLE, C_ORANGE, C_HOT, C_BAD;

static uint16_t ramp(float t) {                    // cold (dark purple) -> hot (orange, gold)
  static const uint8_t R[][3] = {{28,8,40},{70,20,100},{155,77,255},{255,61,154},{255,138,31},{255,210,122}};
  if (t < 0) t = 0; if (t > 1) t = 1;
  float f = t * 5; int i = (int)f; if (i > 4) i = 4; f -= i;
  return tft.color565(R[i][0] + (R[i+1][0]-R[i][0])*f, R[i][1] + (R[i+1][1]-R[i][1])*f, R[i][2] + (R[i+1][2]-R[i][2])*f);
}
static uint16_t pctCol(int p) { return ramp(max(p, 32) / 100.0f); }   // never darker than readable
static void uiColours() {
  C_BG = tft.color565(13,7,17); C_PANEL = tft.color565(26,13,34); C_LINE = tft.color565(62,38,80);
  C_INK = tft.color565(243,232,246); C_DIM = tft.color565(178,156,190); C_PINK = tft.color565(255,61,154);
  C_PURPLE = tft.color565(155,77,255); C_ORANGE = tft.color565(255,138,31); C_HOT = tft.color565(255,210,122); C_BAD = tft.color565(255,90,90);
}
static String fit(const char *s, int maxW, int font) {
  String o = (s && s[0]) ? String(s) : String("Hidden network");
  if (tft.textWidth(o, font) <= maxW) return o;
  while (o.length() > 1 && tft.textWidth(o + "..", font) > maxW) o.remove(o.length() - 1);
  return o + "..";
}
static void text(TFT_eSPI &g, const char *s, int x, int y, int font, uint16_t c, uint8_t datum = TL_DATUM) {
  g.setTextDatum(datum); g.setTextColor(c); g.drawString(s, x, y, font);
}
// Big finger button. sub = small state line under the label ("" for none)
static void button(int x, int y, int w, int h, const char *label, const char *sub, bool on) {
  tft.fillRoundRect(x, y, w, h, 9, on ? C_PINK : C_PANEL); tft.drawRoundRect(x, y, w, h, 9, on ? C_PINK : C_LINE);
  text(tft, label, x + w / 2, y + h / 2 - (sub[0] ? 8 : 0), 2, on ? TFT_BLACK : C_INK, MC_DATUM);
  if (sub[0]) text(tft, sub, x + w / 2, y + h / 2 + 11, 1, on ? TFT_BLACK : C_DIM, MC_DATUM);
}
static void infoDot(TFT_eSPI &g, int x, int y) {   // the "tap me to find out" mark
  g.drawCircle(x, y, 6, C_DIM); text(g, "i", x + 1, y + 1, 1, C_DIM, MC_DATUM);
}
// Word wrap. Returns the y after the last line.
static int wrapText(const char *s, int x, int y, int maxW, int font, int lineH, uint16_t c) {
  char line[64] = ""; tft.setTextDatum(TL_DATUM); tft.setTextColor(c);
  while (*s) {
    char w[32]; int n = 0; while (*s && *s != ' ' && n < 31) w[n++] = *s++; w[n] = 0; while (*s == ' ') s++;
    char t[96]; snprintf(t, sizeof t, line[0] ? "%s %s" : "%s%s", line, w);
    if (line[0] && (tft.textWidth(t, font) > maxW || strlen(t) > 62)) { tft.drawString(line, x, y, font); y += lineH; strlcpy(line, w, sizeof line); }
    else strlcpy(line, t, sizeof line);
  }
  if (line[0]) { tft.drawString(line, x, y, font); y += lineH; }
  return y;
}
// Tooltip card. Any tap closes it; if there is an action button, tapping that returns true from tipTap().
struct WfTipState { bool open = false, hasAct = false; }; static WfTipState tip;
static void showTip(const char *title, const char *value, const char *body, const char *act = "") {
  tip.open = true; tip.hasAct = act[0];
  tft.fillRoundRect(6, 36, 228, 248, 12, C_PANEL); tft.drawRoundRect(6, 36, 228, 248, 12, C_PINK); tft.drawRoundRect(7, 37, 226, 246, 11, C_PINK);
  text(tft, fit(title, 204, 4).c_str(), 18, 48, 4, C_PINK);
  int y = 80;
  if (value[0]) y = wrapText(value, 18, y, 204, 2, 18, C_HOT) + 6;
  wrapText(body, 18, y, 204, 2, 18, C_INK);
  if (tip.hasAct) { button(14, 230, 124, 46, act, "", true); button(144, 230, 82, 46, "CLOSE", "", false); }
  else button(14, 230, 212, 46, "GOT IT", "", false);
}
static bool tipTap(int x, int y) { bool a = tip.hasAct && x < 141 && y >= 222 && y < 290; tip.open = false; return a; }

static const char *trendWord(uint8_t s) {
  switch (s) { case TR_WARMER: return "WARMER"; case TR_COLDER: return "COLDER"; case TR_STEADY: return "STEADY"; case TR_WAIT: return "WAIT"; case TR_QUIET: return "QUIET"; case TR_SWEEP: return "TURN"; case TR_LOST: return "LOST"; default: return "NO LINK"; }
}
static void trendPill(uint8_t s, int x, int y) {   // 104 x 30
  uint16_t bg = s == TR_WARMER ? C_ORANGE : s == TR_COLDER ? C_PURPLE : s == TR_SWEEP ? C_PINK : C_LINE;
  uint16_t fg = (s == TR_WARMER || s == TR_COLDER || s == TR_SWEEP) ? TFT_BLACK : (s == TR_STEADY || s == TR_WAIT || s == TR_QUIET) ? C_INK : C_BAD;
  tft.fillRoundRect(x, y, 104, 30, 9, bg); tft.setFreeFont(&FreeSansBold9pt7b); text(tft, trendWord(s), x + 52, y + 14, 1, fg, MC_DATUM); tft.setTextFont(1);
}
static void splash() {
  tft.fillScreen(C_BG); text(tft, "WhereFi", 120, 120, 4, C_PINK, MC_DATUM); text(tft, "CYD-2", 120, 150, 4, C_ORANGE, MC_DATUM);
  text(tft, "by Deamonmist", 120, 182, 2, C_DIM, MC_DATUM); delay(1200);
}

// Optional alignment (hold BOOT 1 s). Only needed if taps land beside the finger.
static void runTouchSetup() {
  static const int sx[4] = {30, 210, 210, 30}, sy[4] = {30, 30, 290, 290};
  int rx[4], ry[4]; bool ok = true; const char *why = "";
  touch.pause();
  tft.fillScreen(C_BG); text(tft, "Touch alignment", 120, 150, 4, C_PINK, MC_DATUM); text(tft, "Hands off for a second", 120, 180, 2, C_DIM, MC_DATUM);
  delay(800); int thr = touch.floorZ(150) + 30;
  for (int i = 0; i < 4 && ok; i++) {
    tft.fillScreen(C_BG); text(tft, "Press the dot", 120, 150, 4, C_PINK, MC_DATUM); text(tft, "with your finger, and hold", 120, 180, 2, C_DIM, MC_DATUM);
    tft.drawCircle(sx[i], sy[i], 18, C_ORANGE); tft.fillCircle(sx[i], sy[i], 6, C_HOT);
    static int bx[40], by[40]; int n = 0, seen = 0; uint32_t t0 = millis();
    while (n < 40 && millis() - t0 < 12000) {
      WfRaw r = touch.read();
      if (r.z >= thr && WfTap::sane(r)) { if (++seen > 5) { bx[n] = r.x; by[n] = r.y; n++; } }
      else if (n >= 15) break; else if (seen) seen--;
      delay(6);
    }
    if (n < 15) { ok = false; why = "Timed out"; break; }
    rx[i] = wfMedian(bx, n); ry[i] = wfMedian(by, n);
    tft.fillCircle(sx[i], sy[i], 18, C_HOT);
    uint32_t t1 = millis(), up = t1; while (millis() - up < 200 && millis() - t1 < 5000) { if (touch.read().z >= thr) up = millis(); delay(6); }
  }
  if (ok) { WfCal c = touch.cal; float m = wfFit(rx, ry, sx, sy, 4, c); if (m < 0 || m > 18) { ok = false; why = "Presses didn't line up"; } else touch.save(c); }
  tft.fillScreen(C_BG); text(tft, ok ? "Saved" : "Not changed", 120, 150, 4, ok ? C_HOT : C_BAD, MC_DATUM); text(tft, why, 120, 180, 2, C_DIM, MC_DATUM);
  delay(1200); touch.resume();
}
static bool bootHeld() {                           // BOOT button down for 1 s
  static uint32_t t = 0; if (digitalRead(0) == HIGH) { t = 0; return false; }
  if (!t) { t = millis(); return false; } if (millis() - t < 1000) return false; t = 0; return true;
}
static void serialKeys() { if (Serial.available() && Serial.read() == 'd') touch.debug = !touch.debug; }
