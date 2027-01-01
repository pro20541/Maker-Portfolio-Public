#pragma once
#include <math.h>
#include <stdint.h>

struct ReferenceScan {
  static const int bins = 36;
  uint16_t nearest[bins] = {};
  uint16_t range[bins] = {};
  uint8_t hits[bins] = {};
  bool synced = false;
  uint32_t sequence = 0;
  uint32_t stamp = 0;

  bool fresh(uint32_t now) const {
    return sequence && now - stamp <= 450;
  }

  static int sector(int degrees) {
    return ((degrees % 360 + 365) % 360) / 10;
  }

  void point(float angle, float mm, bool boundary, uint32_t now) {
    if (boundary) {
      for (int i = 0; i < bins; ++i) {
        range[i] = hits[i] >= 2 ? nearest[i] : 0;
        hits[i] = nearest[i] = 0;
      }
      if (synced) {
        ++sequence;
        stamp = now;
      }
      synced = true;
    }
    if (!synced || !(mm >= 1 && mm <= 12000 && angle >= 0 && angle <= 360)) return;
    int i = sector((int)angle);
    if (!nearest[i] || mm < nearest[i]) nearest[i] = (uint16_t)mm;
    if (hits[i] < 255) ++hits[i];
  }
};

struct BoxGuide {
  enum State { Learning, Drive, Arrived, Blocked, Lost };
  uint16_t reference[ReferenceScan::bins] = {};
  uint16_t previous = 0;
  int bearing, travel;
  int progress = 0;
  static const int clearance = 250;

  BoxGuide(int degrees, int mm) : bearing(degrees), travel(mm) {}

  State update(const ReferenceScan& scan) {
    int i = ReferenceScan::sector(bearing);
    int current = scan.range[i];
    if (!current) return previous ? Lost : Learning;
    for (int offset = -20; offset <= 20; offset += 10) {
      int distance = scan.range[ReferenceScan::sector(bearing + offset)];
      if (distance && distance <= clearance) return Blocked;
    }
    if (!previous) {
      previous = current;
      return Learning;
    }
    int change = previous - current;
    previous = current;
    if (!reference[i]) {
      if (change < -30 || change > 30) return Learning;
      for (int k = 0; k < ReferenceScan::bins; ++k) reference[k] = scan.range[k];
      if (current < travel + clearance) return Blocked;
    }
    if (change < -60 || change > 200) return Lost;
    progress = reference[i] - current;
    if (progress < -60) return Lost;
    return progress >= travel ? Arrived : Drive;
  }
};
