#include <cassert>
#include "../Robot-Tour/TimedCourse/RouteControl.h"
#include "../libraries/PortfolioSensors/ReferenceScan.h"

int main() {
  RouteControl pid;
  assert(pid.wrap(358) == -2 && pid.wrap(-358) == 2);
  assert(pid.correction(0, .02f) == 0);
  float transient = pid.correction(2, .02f);
  float steady = pid.correction(2, .02f);
  assert(transient > steady && steady > 10);
  assert(pid.correction(2, .02f) > steady);
  for (int i = 0; i < 1000; ++i) assert(pid.correction(179, .02f) <= 45);
  assert(pid.integral == 12);
  assert(pid.pace(100, 2, 20) > pid.pace(100, 4, 20));
  assert(pid.pace(100, 4, 10) > pid.pace(100, 4, 30));
  assert(pid.pace(100, -1, 20) <= 240);

  ReferenceScan scan;
  assert(!scan.fresh(0));
  scan.point(0, 1010, true, 1);
  scan.point(359, 1000, false, 2);
  scan.point(10, 12, false, 3);
  scan.point(0, 0, true, 200);
  assert(scan.fresh(650) && !scan.fresh(651));
  assert(scan.range[0] == 1000 && !scan.range[1]);
  BoxGuide guide(0, 500);
  assert(guide.update(scan) == BoxGuide::Learning);
  scan.point(0, 1000, false, 300);
  scan.point(2, 1010, false, 350);
  scan.point(0, 0, true, 400);
  assert(guide.update(scan) == BoxGuide::Drive);
  auto edge = guide, missing = guide, obstruction = guide;
  for (int mm = 900; mm > 500; mm -= 100) {
    scan.range[0] = mm;
    assert(guide.update(scan) == BoxGuide::Drive);
  }
  scan.range[0] = 500;
  assert(guide.update(scan) == BoxGuide::Arrived);
  assert(guide.reference[0] == 1000 && guide.progress == 500);
  scan.range[0] = 1350;
  assert(edge.update(scan) == BoxGuide::Lost);
  scan.range[0] = 0;
  assert(missing.update(scan) == BoxGuide::Lost);
  scan.range[0] = 975;
  scan.range[35] = 200;
  assert(obstruction.update(scan) == BoxGuide::Blocked);
}
