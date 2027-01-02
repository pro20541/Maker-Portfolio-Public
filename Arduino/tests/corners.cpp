#include <cassert>
#include <initializer_list>
#include "../libraries/PortfolioSensors/CornerScan.h"

static void sweep(CornerScan& scan, float center, float length = 500, float depth = 400,
                  bool obstacle = false, bool missing = false, int bearing = 270) {
  for (int i = -30; i <= 330; ++i) {
    float angle = (i + bearing + 360) % 360;
    float a = i * 0.01745329252f;
    float dx = cosf(a), dy = sinf(a);
    float range = 2200;
    float low = center - length / 2, high = center + length / 2;
    if (dy > 0 && fabsf(depth * dx / dy - center) <= length / 2)
      range = depth / dy;
    if (fabsf(dx) > 0.001f) {
      float r = (dx > 0 ? low : high) / dx;
      float otherSide = length == 500 ? 300 : 500;
      if (r > 0 && r * dy >= depth && r * dy <= depth + otherSide) range = fminf(range, r);
    }
    if (obstacle && i == 0) range = 190;
    if (missing && i > 90) range = 0;
    scan.point(angle, range, bearing, 100);
  }
}

int main() {
  CornerScan scan(500, 300);
  CornerGuide guide(290);
  sweep(scan, 150);
  assert(scan.found && fabsf(scan.center - 150) < 10);
  assert(guide.update(scan) == BoxGuide::Learning);
  sweep(scan, 150);
  assert(guide.update(scan) == BoxGuide::Drive);
  CornerGuide active = guide;
  for (int center = 100; center >= -100; center -= 50) {
    sweep(scan, center);
    assert(guide.update(scan) == BoxGuide::Drive);
    assert(fabsf(guide.progress - (150 - center)) < 12);
  }
  sweep(scan, -150);
  assert(guide.update(scan) == BoxGuide::Arrived);
  sweep(scan, 0, 300);
  assert(!scan.found && active.update(scan) == BoxGuide::Lost);
  sweep(scan, 100, 500, 400, true);
  assert(active.update(scan) == BoxGuide::Blocked);
  sweep(scan, 0, 500, 400, false, true);
  assert(!scan.found && active.update(scan) == BoxGuide::Lost);
  sweep(scan, -150);
  assert(active.update(scan) == BoxGuide::Lost);
  for (int depth : {350, 400, 500, 600}) {
    for (int position = -400; position <= 400; ++position) {
      sweep(scan, position, 500, depth);
      assert(scan.found && fabsf(scan.center - position) < 15);
      sweep(scan, position, 300, depth);
      assert(!scan.found);
    }
  }
  CornerScan rotated(500, 300);
  sweep(rotated, 80, 500, 400, false, false, 180);
  assert(rotated.found && fabsf(rotated.center - 80) < 10);
}
