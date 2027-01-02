#pragma once
#include "ReferenceScan.h"

class CornerScan {
  struct Point {
    float forward, right;
  };
  float rays[181] = {};
  int angleBin = -1;
  int first = -1;
  int last = -1;
  int frontHits = 0;
  bool blocked = false;
  float length, width, tolerance;

  Point at(int i) const {
    float a = i * 0.01745329252f;
    return {rays[i] * cosf(a), rays[i] * sinf(a)};
  }

  bool straight(int start, int end) const {
    Point a = at(start), b = at(end);
    float dx = b.forward - a.forward, dy = b.right - a.right;
    float limit = 20 * hypotf(dx, dy);
    for (int i = start + 1; i < end; ++i) {
      if (!rays[i]) continue;
      Point p = at(i);
      if (fabsf(dx * (p.right - a.right) - dy * (p.forward - a.forward)) > limit)
        return false;
    }
    return true;
  }

  bool longFace(int start, int end) const {
    Point a = at(start), b = at(end);
    float dx = a.forward - b.forward, dy = a.right - b.right;
    float span = hypotf(dx, dy);
    return end - start >= 6 && dx > 0 && fabsf(dy) < 0.18f * dx &&
           fabsf(span - length) <= tolerance && fabsf(span - width) > tolerance &&
           straight(start, end);
  }

  bool match(int start, int end) {
    if (end - start < 6) return false;
    if (!longFace(start, end)) {
      Point a = at(start), b = at(end);
      int bend = start;
      float largest = 0;
      for (int i = start + 1; i < end; ++i) {
        if (!rays[i]) continue;
        Point p = at(i);
        float area = fabsf((b.forward - a.forward) * (p.right - a.right) -
                           (b.right - a.right) * (p.forward - a.forward));
        if (area > largest) {
          bend = i;
          largest = area;
        }
      }
      Point c = at(bend);
      bool longFirst = longFace(start, bend);
      if (!longFirst && !longFace(bend, end)) return false;
      Point outer = longFirst ? b : a;
      float depth = outer.right - c.right;
      if (fabsf(outer.forward - c.forward) > 15 + 0.15f * depth ||
          depth <= 0 || depth > width + tolerance ||
          !straight(longFirst ? bend : start, longFirst ? end : bend)) return false;
      if (longFirst) end = bend;
      else start = bend;
    }
    first = start;
    last = end;
    return true;
  }

  bool locate() {
    int prev = -1, start = -1, matches = 0;
    for (int i = 0; i <= 180; ++i) {
      if (!rays[i]) continue;
      if (prev < 0 || i - prev > 3) start = -1;
      else if (rays[prev] - rays[i] > 80) start = i;
      else if (rays[i] - rays[prev] > 80) {
        if (start >= 0 && match(start, prev)) ++matches;
        start = -1;
      }
      prev = i;
    }
    return matches == 1;
  }

public:
  bool found = false, clear = false;
  float center = 0, side = 0;
  uint32_t sequence = 0, stamp = 0;

  CornerScan(float longMm, float shortMm)
    : length(longMm), width(shortMm), tolerance(fminf(40, (longMm - shortMm) * 0.4f)) {}

  void point(float angle, float mm, int bearing, uint32_t now) {
    if (!(angle >= 0 && angle <= 360)) return;
    int bin = (int(angle + 0.5f) - bearing + 390) % 360;
    if (angleBin >= 0 && bin + 180 < angleBin) {
      found = length > width && width > 0 && locate();
      if (found) {
        Point a = at(first), b = at(last);
        center = (a.forward + b.forward) / 2;
        side = (a.right + b.right) / 2;
      }
      clear = !blocked && frontHits >= 2;
      ++sequence;
      stamp = now;
      for (float &r : rays) r = 0;
      frontHits = 0;
      blocked = false;
    }
    angleBin = bin;
    if (!(mm >= 1 && mm <= 12000)) return;
    int i = bin - 30;
    if (i >= -20 && i <= 20) {
      ++frontHits;
      if (mm <= BoxGuide::clearance) blocked = true;
    }
    if (i >= 0 && i <= 180 && (!rays[i] || rays[i] > mm)) rays[i] = mm;
  }
};

struct CornerGuide {
  float initial = 0, previous = 0, side = 0;
  bool seen = false, driving = false;
  float progress = 0;
  int travel;

  explicit CornerGuide(int mm) : travel(mm) {}

  BoxGuide::State update(const CornerScan& scan) {
    if (!scan.clear || !scan.found || scan.side <= BoxGuide::clearance) {
      seen = false;
      if (!driving) return BoxGuide::Learning;
      return scan.clear && !scan.found ? BoxGuide::Lost : BoxGuide::Blocked;
    }
    float step = previous - scan.center;
    float drift = fabsf(side - scan.side);
    previous = scan.center;
    if (!driving) {
      side = scan.side;
      bool stable = seen && fabsf(step) <= 30 && drift <= 30;
      seen = true;
      if (!stable) return BoxGuide::Learning;
      driving = true;
      initial = scan.center;
    } else if (drift > 60 || step < -60 || step > 200) return BoxGuide::Lost;
    progress = initial - scan.center;
    if (progress < -60) return BoxGuide::Lost;
    return progress >= travel ? BoxGuide::Arrived : BoxGuide::Drive;
  }
};
