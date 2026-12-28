// WfSweep.h — turn-in-place direction finder. Pure maths, no hardware calls.
// Your body blocks WiFi. Hold the device to your chest and turn one full circle:
// the signal is strongest while you face the source.
#pragma once
#include <stdint.h>
#define SWEEP_MS    20000   // one full turn
#define SWEEP_CLEAR 4.0f    // dB between best and worst side needed to name a direction

struct WfSweep {
  static const int N = 36;                         // 10 degrees each
  float sum[N]; int cnt[N]; float sm[N]; float peak, low; int angle; bool clear, enough;
  WfSweep() { reset(); }
  void reset() { for (int i = 0; i < N; i++) { sum[i] = 0; cnt[i] = 0; sm[i] = -100; } peak = low = -100; angle = 0; clear = enough = false; }
  int slot(uint32_t ms) const { int s = (int)(ms * N / SWEEP_MS); return s < 0 ? 0 : s >= N ? N - 1 : s; }
  void add(uint32_t ms, float v) { int s = slot(ms); sum[s] += v; cnt[s]++; }
  float at(int i) const { return cnt[i] ? sum[i] / cnt[i] : -200; }
  void finish() {
    int full = 0; for (int i = 0; i < N; i++) full += cnt[i] > 0;
    enough = full >= N * 6 / 10;
    if (!enough) return;
    peak = -999; low = 999; int pi = 0;
    for (int i = 0; i < N; i++) {                  // average over about 90 degrees: a body shadow is wide, fading is narrow
      float a = 0, w = 0;
      for (int k = -4; k <= 4; k++) { int j = (i + k + N) % N; if (cnt[j]) { float g = 5 - (k < 0 ? -k : k); a += g * at(j); w += g; } }
      sm[i] = w > 0 ? a / w : -200;
      if (w > 0) { if (sm[i] > peak) { peak = sm[i]; pi = i; } if (sm[i] < low) low = sm[i]; }
    }
    angle = pi * 360 / N + 5; clear = peak - low >= SWEEP_CLEAR;
  }
  const char *where() const {
    static const char *W[8] = {"Straight ahead", "Ahead, to your right", "To your right", "Behind, to your right", "Behind you", "Behind, to your left", "To your left", "Ahead, to your left"};
    return W[((angle + 22) / 45) % 8];
  }
};
