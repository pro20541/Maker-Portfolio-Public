#pragma once
#include <Arduino.h>

class BridgeMotor {
  uint8_t forwardPin, reversePin;
  bool ready = false;
public:
  BridgeMotor(uint8_t a, uint8_t b) : forwardPin(a), reversePin(b) {}
  bool begin() {
    ready = ledcAttach(forwardPin, 500, 8) && ledcAttach(reversePin, 500, 8);
    motorStop();
    return ready;
  }
  void motorStop() {
    if (!ready) return;
    ledcWrite(forwardPin, 0);
    ledcWrite(reversePin, 0);
  }
  void motorGo(uint8_t duty) {
    if (!ready) return;
    ledcWrite(reversePin, 0);
    ledcWrite(forwardPin, duty);
  }
  void motorRev(uint8_t duty) {
    if (!ready) return;
    ledcWrite(forwardPin, 0);
    ledcWrite(reversePin, duty);
  }
};
