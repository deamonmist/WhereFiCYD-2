// WfSound.h — Geiger-style clicks: faster = closer. Needs a small speaker on the CYD's SPEAK connector.
// Pins from the E32R28T pin table: IO26 audio out, IO4 amplifier enable (low = on).
#pragma once
#include <Arduino.h>
#define SND_PIN 26
#define SND_EN  4

class WfSound {
public:
  volatile bool on = false; volatile int pct = -1; volatile bool warmer = false;   // pct < 0 = silent
  void begin() {
    pinMode(SND_EN, OUTPUT); digitalWrite(SND_EN, HIGH);
    ledcAttach(SND_PIN, 2000, 8); ledcWrite(SND_PIN, 0);
    xTaskCreatePinnedToCore(taskFn, "sound", 2560, this, 2, nullptr, 1);
  }
  void set(bool v) { on = v; digitalWrite(SND_EN, v ? LOW : HIGH); }
  void tapTick() { if (on) ui = true; }            // short high tick confirms a touch
  // 0 % = one click every 1.2 s, 100 % = 22 per second. Each step up in signal shortens the gap by the same ratio.
  static int gapMs(int p) { return (int)(1200.0f * powf(45.0f / 1200.0f, p / 100.0f)); }
private:
  volatile bool ui = false;
  static void beep(int hz, int ms) { ledcWriteTone(SND_PIN, hz); vTaskDelay(pdMS_TO_TICKS(ms)); ledcWrite(SND_PIN, 0); }
  static void taskFn(void *p) {
    WfSound *s = (WfSound *)p; uint32_t last = 0;
    for (;;) {
      if (s->on && s->ui) { s->ui = false; beep(3800, 8); }
      if (s->on && s->pct >= 0 && millis() - last >= (uint32_t)gapMs(s->pct)) { last = millis(); beep(s->warmer ? 2400 : 1600, 4); }
      vTaskDelay(pdMS_TO_TICKS(4));
    }
  }
};
