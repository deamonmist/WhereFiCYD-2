// WfTouch.h — finger-first XPT2046 driver for the CYD. No setup needed: works from the first tap.
//
// The usual library wants stylus pressure (300). This one asks "is something steadily
// touching?" instead of "is it pressed hard?", learns the panel's idle level by itself,
// reads slowly enough for a light contact to settle, and runs in its own task so a tap
// is caught even while the screen is being drawn.
#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <Preferences.h>
#include "WfTapLogic.h"

#define T_IRQ  36
#define T_MOSI 32
#define T_MISO 39
#define T_CLK  25
#define T_CS   33

struct WfTapEvt { int16_t x, y, z; };

class WfTouch {
public:
  WfCal cal; volatile bool held = false, debug = false;

  void begin() {
    cal = {0.0f, -240.0f / 3560.0f, 240.0f + 240.0f * 240.0f / 3560.0f, 320.0f / 3500.0f, 0.0f, -200.0f * 320.0f / 3500.0f, 0};
    prefs.begin("wftouch", false);
    WfCal c; bool saved = prefs.getBytesLength("cal") == sizeof c && prefs.getBytes("cal", &c, sizeof c) == sizeof c;
    if (saved) cal = c;
    pinMode(T_CS, OUTPUT); digitalWrite(T_CS, HIGH); pinMode(T_IRQ, INPUT);
    spi.begin(T_CLK, T_MISO, T_MOSI, -1);
    int f = floorZ(60); if (f < 400) tap.floor.seed(f);   // 400+ = a finger was already on the glass
    Serial.printf("[touch] idle %d, touch at %d, mapping: %s. Send d for live readings\n", f, tap.on(), saved ? "saved" : "built-in");
    q = xQueueCreate(4, sizeof(WfTapEvt));
    xTaskCreatePinnedToCore(taskFn, "touch", 3072, this, 2, nullptr, 1);
  }
  bool get(int &x, int &y) {
    WfTapEvt e; if (!q || xQueueReceive(q, &e, 0) != pdTRUE) return false;
    x = e.x; y = e.y;
    Serial.printf("[touch] tap %d,%d pressure %d\n", e.x, e.y, e.z);
    return true;
  }
  void flush() { if (q) xQueueReset(q); }          // forget taps made during a wait screen

  // ---- used by the optional alignment screen ----
  void pause() { paused = true; delay(20); }
  void resume() { WfFloor f = tap.floor; tap = WfTap(); tap.floor = f; held = false; flush(); paused = false; }
  void save(const WfCal &c) { cal = c; prefs.putBytes("cal", &cal, sizeof cal); }
  int floorZ(int n) { int m = 0; for (int i = 0; i < n; i++) { int z = read().z; if (z > m) m = z; delay(2); } return m; }

  WfRaw read() {
    WfRaw r; int x[5], y[5];
    r.pen = digitalRead(T_IRQ) == LOW;             // must be sampled before talking to the chip
    spi.beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0)); digitalWrite(T_CS, LOW);
    int z0 = readZ();
    spi.transfer(0x91); spi.transfer16(0xD1); spi.transfer16(0x91);      // throw the first pair away while the lines settle
    for (int i = 0; i < 5; i++) { x[i] = spi.transfer16(0xD1) >> 3; y[i] = spi.transfer16(0x91) >> 3; }
    spi.transfer16(0);
    int z1 = readZ();
    spi.transfer(0xD0); spi.transfer16(0);         // power down, contact line back on
    digitalWrite(T_CS, HIGH); spi.endTransaction();
    r.z = z0 < z1 ? z0 : z1;                       // lower of before/after: rejects a finger leaving mid-read
    r.x = wfMedian(x, 5); r.y = wfMedian(y, 5);
    return r;
  }
private:
  SPIClass spi{VSPI}; Preferences prefs; QueueHandle_t q = nullptr; WfTap tap; volatile bool paused = false;

  int readZ() {
    spi.transfer(0xB1); int z1 = spi.transfer16(0xC1) >> 3; int z2 = spi.transfer16(0) >> 3;
    int z = z1 + 4095 - z2; return z < 0 ? 0 : z;
  }
  static void taskFn(void *p) {
    WfTouch *t = (WfTouch *)p; int k = 0;
    for (;;) {
      if (!t->paused) {
        WfRaw r = t->read(); int rx, ry;
        if (t->tap.feed(r, rx, ry)) {
          int x, y; wfApply(t->cal, rx, ry, x, y);
          WfTapEvt e = {(int16_t)x, (int16_t)y, (int16_t)r.z}; xQueueSend(t->q, &e, 0);
        }
        t->held = t->tap.down;
        if (t->debug && ++k % 12 == 0) Serial.printf("[touch] z %4d (idle %d, touch at %d) pen %d raw %4d,%4d %s\n", r.z, t->tap.floor.value, t->tap.on(), (int)r.pen, r.x, r.y, t->tap.down ? "DOWN" : "");
      }
      vTaskDelay(pdMS_TO_TICKS(8));
    }
  }
};
