// WhereFiProto.h — shared ESP-NOW protocol for WhereFiCYD-2 by Deamonmist
// Keep this file IDENTICAL in the Alecto and Tisiphone sketch folders.
#pragma once
#include <stdint.h>

#define WF_MAGIC    0xD3A9    // v3 protocol. Bumped so old and new firmware ignore each other: flash BOTH boards
#define WF_PAIR     0x2C      // change on both boards if two kits are in one room
#define WF_HOME_CH  1         // channel both boards meet on before a lock
#define WF_BINS     52        // LLTF data subcarriers: -26..-1, +1..+26

// bin b (0..51) <-> subcarrier k
static inline int wfBinToK(int b) { return b < 26 ? b - 26 : b - 25; }

enum : uint8_t { M_LOCK = 1, M_ACK = 2, M_LIVE = 3, M_STATUS = 4, M_RELEASE = 5, M_CAL = 6 };
enum : uint8_t { TR_LOST = 0, TR_WAIT = 1, TR_STEADY = 2, TR_WARMER = 3, TR_COLDER = 4, TR_QUIET = 5, TR_SWEEP = 6 };   // warmer/colder state
enum : uint8_t { V_NOCSI = 0, V_CLEAN = 1, V_MIXED = 2, V_BOUNCE = 3 };

#define F_CALVALID 0x01   // Tisiphone holds a stored CSI baseline
#define F_CALDONE  0x02   // a CAL request just succeeded (held ~2 s)
#define F_SIGNAL   0x04   // Tisiphone is hearing the target right now
#define F_CALFAIL  0x08   // a CAL request just failed (held ~2 s); reason in bits 4-6
#define CALR_SHIFT 4
#define CALR_MASK  0x70
#define F_CSION    0x80   // CSI capture is running on Tisiphone
enum : uint8_t { CALR_OK = 0, CALR_NOCSI = 1, CALR_STALECSI = 2, CALR_CSIOFF = 3 };
static inline const char *wfCalReason(uint8_t r) {
  switch (r) {
    case CALR_NOCSI:    return "no CSI from target yet";
    case CALR_STALECSI: return "CSI stopped (>2 s old)";
    case CALR_CSIOFF:   return "CSI is off";
    default:            return "ok";
  }
}

typedef struct __attribute__((packed)) { uint16_t magic; uint8_t pair; uint8_t type; } WfHdr;

typedef struct __attribute__((packed)) { WfHdr h; uint8_t bssid[6]; uint8_t ch; char ssid[33]; uint8_t isDev; } WfLock;   // isDev: target is a device, not a network (bursty, so be patient)
typedef struct __attribute__((packed)) { WfHdr h; uint8_t bssid[6]; uint8_t ch; } WfAck;
// Alecto -> Tisiphone, 10x per second while tracking. Alecto does the thinking, Tisiphone draws.
// wantCsi rides in every packet, so a lost packet or a rebooted board corrects itself within 100 ms.
typedef struct __attribute__((packed)) {
  WfHdr    h;
  int16_t  rssiA10;    // Alecto RSSI x10 (smoothed)
  uint8_t  validA;     // Alecto is hearing the target
  uint8_t  wantCsi;    // 1 = CSI mode, 0 = RSSI only
  uint8_t  trend;      // TR_*
  int16_t  level10;    // fused strength of both boards x10, dBm
  int16_t  diff10;     // now minus a few seconds ago x10, dB (+ = warmer)
  int16_t  best10;     // strongest spot of this hunt x10, dBm (-9990 = none yet)
  uint8_t  sound;      // clicks on/off, so a speaker works on either board
} WfLive;
typedef struct __attribute__((packed)) {
  WfHdr    h;
  int16_t  rssiT10;    // Tisiphone RSSI x10 (smoothed)
  uint16_t ageT;       // ms since Tisiphone last heard the target
  uint16_t ripple10;   // CSI peak-to-null across subcarriers x10, dB
  uint8_t  verdict;    // V_*
  uint8_t  flags;      // F_*
  uint16_t csiRate;    // CSI packets/s from the target
  int8_t   prof[WF_BINS]; // calibrated CSI shape, dB x4, mean removed
} WfStatus;
typedef struct __attribute__((packed)) { WfHdr h; } WfSimple;

// Plain-language scale used everywhere on screen: 0 % = barely there (-95 dBm), 100 % = right on top of it (-35 dBm).
static inline int wfPct(float dbm) { float p = (dbm + 95.0f) * 100.0f / 60.0f; return p < 0 ? 0 : p > 100 ? 100 : (int)(p + 0.5f); }
static inline const char *wfNear(int pct) { return pct >= 85 ? "Right here" : pct >= 65 ? "Very close" : pct >= 45 ? "Close" : pct >= 25 ? "Far" : "Far away"; }

static inline void wfHdr(WfHdr &h, uint8_t t) { h.magic = WF_MAGIC; h.pair = WF_PAIR; h.type = t; }
static inline bool wfOk(const uint8_t *d, int len, uint8_t t, int need) {
  if (len < need) return false;
  const WfHdr *h = (const WfHdr *)d;
  return h->magic == WF_MAGIC && h->pair == WF_PAIR && h->type == t;
}
