// WfTrend.h — warmer/colder logic for WhereFiCYD-2 by Deamonmist
// Pure maths, no hardware calls. Call tick() 10 times per second.
//
// Compares the average strength of the last 1.5 s with the 2.5 s before that.
// Only change over time counts, so transmit power and antenna mismatch cancel out.
#pragma once
#include <stdint.h>
#include <string.h>
#include "WhereFiProto.h"

// Tuning, from simulation: 2.0 = twice as jumpy when you drift on the spot, 4.0 = misses slow walks.
#ifndef TREND_ON
#define TREND_ON   3.0f   // dB of change needed to call WARMER / COLDER
#endif
#ifndef TREND_OFF
#define TREND_OFF  1.0f   // dB it must fall back to before returning to STEADY
#endif

struct WfTrend {
  static const int N = 40, REC = 15, MIN_N = 25;   // 4.0 s of history, 1.5 s "now" window, 2.5 s before first verdict
  float s[N]; int n; float skew; int skewN; uint8_t state; float level, diff, now, best; int sinceBest;

  WfTrend() { reset(); }
  void reset() { n = 0; skew = 0; skewN = 0; state = TR_WAIT; level = now = -100; diff = 0; best = -999; sinceBest = 0; }
  void restart() { n = 0; diff = 0; state = TR_WAIT; }          // forget recent history, keep the best spot
  bool hasBest() const { return best > -500; }
  bool passedIt() const { return hasBest() && best - level >= 8.0f && sinceBest > 30 && state != TR_WARMER; }

  void tick(bool aOk, float a, bool tOk, float t) {
    if (!aOk && !tOk) { n = 0; diff = 0; state = TR_LOST; return; }   // never show a stale verdict
    float v;
    if (aOk && tOk) {
      // Learn how far apart the two boards read, so one board dropping out doesn't look like movement.
      if (skewN == 0) n = 0;                       // history so far was single-board: start clean
      if (skewN < 50) skewN++;
      skew += ((t - a) - skew) / skewN;            // plain average first, slow follow after 5 s
      v = (a + t) * 0.5f;
    } else v = aOk ? a + skew * 0.5f : t - skew * 0.5f;

    if (n == N) { memmove(s, s + 1, (N - 1) * sizeof(float)); n--; }
    s[n++] = v;
    now = v;
    int k = n < 5 ? n : 5; level = mean(n - k, n);
    // Best spot uses the 1.5 s average, so one lucky spike can't set a record you can never find again.
    if (sinceBest < 100000) sinceBest++;
    if (n >= REC) { float m = mean(n - REC, n); if (m > best) { best = m; sinceBest = 0; } }
    if (n < MIN_N) { state = TR_WAIT; diff = 0; return; }
    diff = mean(n - REC, n) - mean(0, n - REC);
    if (diff >= TREND_ON) state = TR_WARMER;
    else if (diff <= -TREND_ON) state = TR_COLDER;
    else if (state == TR_WARMER && diff > TREND_OFF) {}
    else if (state == TR_COLDER && diff < -TREND_OFF) {}
    else state = TR_STEADY;
  }
private:
  float mean(int a, int b) const { float m = 0; for (int i = a; i < b; i++) m += s[i]; return b > a ? m / (b - a) : 0; }
};
