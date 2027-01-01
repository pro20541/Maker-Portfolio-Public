#pragma once
#include <math.h>

struct RouteControl {
  float integral = 0;
  float previous = 0;
  bool started = false;

  static float bound(float n, float low, float high) {
    return n < low ? low : (n > high ? high : n);
  }

  static float wrap(float degrees) {
    while (degrees > 180) degrees -= 360;
    while (degrees < -180) degrees += 360;
    return degrees;
  }

  float correction(float error, float dt) {
    float rate = started ? wrap(error - previous) / dt : 0;
    previous = error;
    started = true;
    integral = bound(integral + error * dt, -12, 12);
    return bound(5.0f * error + 0.8f * integral + 0.15f * rate, -45, 45);
  }

  static float pace(float cmLeft, float secondsLeft, float measuredCmPerSec) {
    float required = secondsLeft > 0.05f ? cmLeft / secondsLeft : 60;
    required = bound(required, 0, 60);
    return bound(55 + 3 * required + 1.2f * (required - measuredCmPerSec), 75, 240);
  }
};
