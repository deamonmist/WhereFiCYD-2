// WfDevices.h — finds gadgets, not just routers, by listening for who is transmitting.
// Passive: nothing is sent, nothing is decoded beyond the addresses every WiFi frame carries in the clear.
#pragma once
#include <stdint.h>
#include <string.h>
#define DEV_MAX   40
#define HOP_LAST  11       // US channels. 13 elsewhere
#define HOP_MS    250      // time on each channel
#define BUSY_KBS  25.0f    // kB/s upstream that counts as "sending a lot" (about what a small video stream needs)

struct WfDev { uint8_t mac[6], ap[6]; bool joined; int8_t rssi, chRssi; uint8_t ch, busyBits; uint32_t first, last, bytes; };

struct WfDevTable {
  WfDev d[DEV_MAX]; int n = 0;
  // One raw 802.11 frame from the sniffer. Returns true if it came from a device (not an access point).
  bool frame(const uint8_t *p, int len, int8_t rssi, uint8_t ch, uint32_t now) {
    if (len < 24) return false;
    uint8_t type = (p[0] >> 2) & 3, sub = p[0] >> 4; bool to = p[1] & 1, from = p[1] & 2;
    const uint8_t *src = p + 10, *ap = nullptr;
    if (type == 2) { if (!to || from) return false; ap = p + 4; }               // data going up to an access point
    else if (type == 0) {
      if (sub == 4) { if (src[0] & 2) return false; }                           // probe: a passing phone's throwaway address can't be hunted, skip it
      else if (sub == 0 || sub == 2 || sub == 10 || sub == 11 || sub == 12) { ap = p + 16; if (!memcmp(ap, src, 6)) return false; }
      else return false;
    } else return false;
    if (src[0] & 1) return false;
    int j = 0; for (; j < n; j++) if (!memcmp(d[j].mac, src, 6)) break;
    if (j == n) {
      if (n < DEV_MAX) n++; else { j = 0; for (int k = 1; k < n; k++) if (d[k].last < d[j].last) j = k; }
      memset(&d[j], 0, sizeof(WfDev)); memcpy(d[j].mac, src, 6); d[j].first = now; d[j].rssi = rssi; d[j].chRssi = -128;
    }
    WfDev &e = d[j];
    if (ap && !(ap[0] & 1)) { memcpy(e.ap, ap, 6); e.joined = true; }
    if (rssi >= e.chRssi) { e.chRssi = rssi; e.ch = ch; }                       // neighbours leak across channels: loudest wins
    e.rssi = (int8_t)((e.rssi * 3 + rssi) / 4); e.last = now; e.bytes += len;
    return true;
  }
  void endSweep(uint32_t now) {                    // after every full pass over the channels
    for (int i = 0; i < n;) {
      float kbs = d[i].bytes / (float)HOP_MS;      // bytes per ms on its channel = kB/s
      d[i].busyBits = (d[i].busyBits << 1) | (kbs >= BUSY_KBS); d[i].bytes = 0; d[i].chRssi = d[i].chRssi > -126 ? d[i].chRssi - 2 : -128;
      if (now - d[i].last > 120000) d[i] = d[--n]; else i++;
    }
  }
  static bool busy(const WfDev &e) { int c = 0; for (int i = 0; i < 5; i++) c += e.busyBits >> i & 1; return c >= 3; }   // 3 of the last 5 passes
};
