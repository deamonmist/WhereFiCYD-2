// WfTapLogic.h — finger tap detection + calibration maths. Pure maths, no hardware calls.
#pragma once
#include <stdint.h>
#include <stdlib.h>
#include <math.h>

struct WfRaw { int z, x, y; bool pen; };           // pressure, raw position, chip's own "contact" line
struct WfCal { float ax, bx, cx, ay, by, cy; int32_t zOn; };   // raw -> screen (zOn unused, kept so saved setups still load)

static inline int wfMedian(int *v, int n) {
  for (int i = 1; i < n; i++) { int k = v[i], j = i - 1; while (j >= 0 && v[j] > k) { v[j + 1] = v[j]; j--; } v[j + 1] = k; }
  return n & 1 ? v[n / 2] : (v[n / 2 - 1] + v[n / 2]) / 2;
}

// Learns the panel's untouched pressure reading all by itself, forever.
// Looks at the quietest part of each second (so rapid tapping can't fool it), then keeps the
// lowest of the last 8 seconds. A case edge leaning on the glass does raise it, so a pinched
// panel still works, and a "stuck" touch lets go after ~8 s.
struct WfFloor {
  int buf[125], k = 0, blk[8], i = 0, value = 0;
  WfFloor() { seed(0); }
  void seed(int z) { for (int j = 0; j < 8; j++) blk[j] = z; value = z; }
  void feed(int z) {
    buf[k++] = z; if (k < 125) return;
    k = 0; wfMedian(buf, 125);                     // sorts it
    blk[i] = buf[31] + 6 * (buf[50] - buf[12]); i = (i + 1) % 8;   // resting level + allowance for how noisy it is
    value = blk[0]; for (int j = 1; j < 8; j++) if (blk[j] < value) value = blk[j];
  }
};

// Feed one reading every 8 ms. Returns true once per press.
// A light finger is accepted because steadiness, not force, is what proves it's real.
struct WfTap {
  WfFloor floor; bool down = false; uint8_t n = 0, miss = 0; int bx[4], by[4];
  int on() const { int t = floor.value + 30; return t < 40 ? 40 : t; }
  int off() const { return floor.value + (on() - floor.value) / 2; }
  static bool sane(const WfRaw &r) { return r.x > 90 && r.x < 4000 && r.y > 90 && r.y < 4000; }   // floating inputs sit at the rails
  bool feed(const WfRaw &r, int &ox, int &oy) {
    floor.feed(r.z);
    bool touch = sane(r) && (r.z >= on() || (r.pen && r.z >= off()));
    if (down) {                                    // already fired: wait for a real lift (~40 ms)
      if (r.z < off() || !sane(r)) { if (++miss >= 5) { down = false; n = miss = 0; } } else miss = 0;
      return false;
    }
    if (!touch) { if (n && ++miss > 3) n = miss = 0; return false; }   // tolerate flicker in a light press
    miss = 0; bx[n & 3] = r.x; by[n & 3] = r.y; n++;
    if (n < 4) return false;                       // ~32 ms of contact
    int x[4], y[4]; for (int i = 0; i < 4; i++) { x[i] = bx[i]; y[i] = by[i]; }
    int mx = wfMedian(x, 4), my = wfMedian(y, 4);  // arrays are now sorted
    if (x[3] - x[0] > 220 || y[3] - y[0] > 220) { if (n > 40) n = 4; return false; }   // still landing, or just electrical noise
    ox = mx; oy = my; down = true; miss = 0;
    return true;
  }
};

static inline void wfApply(const WfCal &c, int rx, int ry, int &x, int &y) {
  x = (int)lroundf(c.ax * rx + c.bx * ry + c.cx); y = (int)lroundf(c.ay * rx + c.by * ry + c.cy);
  x = x < 0 ? 0 : x > 239 ? 239 : x; y = y < 0 ? 0 : y > 319 ? 319 : y;
}
// Least-squares fit from n touched targets. Handles mirrored and swapped axes by itself.
// Returns the worst miss in pixels, or -1 if the points are unusable.
static inline float wfFit(const int *rx, const int *ry, const int *sx, const int *sy, int n, WfCal &c) {
  double mx = 0, my = 0, ux = 0, uy = 0;
  for (int i = 0; i < n; i++) { mx += rx[i]; my += ry[i]; ux += sx[i]; uy += sy[i]; }
  mx /= n; my /= n; ux /= n; uy /= n;
  double xx = 0, yy = 0, xy = 0, xu = 0, yu = 0, xv = 0, yv = 0;
  for (int i = 0; i < n; i++) {
    double a = rx[i] - mx, b = ry[i] - my, u = sx[i] - ux, v = sy[i] - uy;
    xx += a * a; yy += b * b; xy += a * b; xu += a * u; yu += b * u; xv += a * v; yv += b * v;
  }
  double det = xx * yy - xy * xy;
  if (xx < 1e6 || yy < 1e6 || det < 0.1 * xx * yy) return -1;   // targets landed on top of each other
  c.ax = (xu * yy - yu * xy) / det; c.bx = (yu * xx - xu * xy) / det; c.cx = ux - c.ax * mx - c.bx * my;
  c.ay = (xv * yy - yv * xy) / det; c.by = (yv * xx - xv * xy) / det; c.cy = uy - c.ay * mx - c.by * my;
  float worst = 0;
  for (int i = 0; i < n; i++) {
    float ex = c.ax * rx[i] + c.bx * ry[i] + c.cx - sx[i], ey = c.ay * rx[i] + c.by * ry[i] + c.cy - sy[i];
    float e = sqrtf(ex * ex + ey * ey); if (e > worst) worst = e;
  }
  return worst;
}
