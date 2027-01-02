# Arduino

| Project | Sketches |
| --- | --- |
| Robot Tour | [Timed course](Robot-Tour/TimedCourse/TimedCourse.ino) · [90° turn test](Robot-Tour/Turn90Test/Turn90Test.ino) |
| Three-wheel navigation | [Waypoint route](Three-Wheel/WaypointRoute/WaypointRoute.ino) · [LiDAR distance stop](Three-Wheel/LidarDistanceStop/LidarDistanceStop.ino) · [LiDAR stop with heading control](Three-Wheel/LidarStopWithHeading/LidarStopWithHeading.ino) |
| Three-wheel tests | [Encoder out-and-back](Three-Wheel/EncoderOutAndBack/EncoderOutAndBack.ino) · [Heading and turns](Three-Wheel/HeadingAndTurnTest/HeadingAndTurnTest.ino) · [Wheel pulse counter](Three-Wheel/WheelPulseCounter/WheelPulseCounter.ino) · [Motor C reverse](Three-Wheel/MotorCReverseTest/MotorCReverseTest.ino) |
| Crash cart | [Encoder drive](Crash-Cart/EncoderDrive/EncoderDrive.ino) · [Timed drive and turn](Crash-Cart/TimedDriveAndTurn/TimedDriveAndTurn.ino) · [Crash data logger](Crash-Cart/CrashDataLogger/CrashDataLogger.ino) |
| Stair climber | [Encoder drive](Crash-Cart/EncoderDrive/EncoderDrive.ino) with `STAIR_MODE` set to `1` |

## Setup

- **Robot Tour:** Uno, AVR 1.8.6, MPU6050 1.4.4.
- **Cart drives:** Uno R4 WiFi, renesas_uno 1.5.1, MPU9250 0.4.8. Set Wi-Fi credentials locally for `EncoderDrive`. **`TimedDriveAndTurn` starts automatically.**
- **LiDAR and logger:** ESP32 3.0.7, LDS 0.6.5, [shared headers](libraries/PortfolioSensors) (`--libraries Arduino/libraries` from the repo root). Heading and logger need MPU6050 1.4.4; logger also needs Adafruit MPU6050 2.2.9. Check sensor orientation and RX/TX pins 26/27. Serial: 115200 baud, `g` start, `s` stop.

- **[Two-corner tracking](libraries/PortfolioSensors/CornerScan.h):** In `LidarDistanceStop`, place the box on the robot’s right with its long side parallel to travel. Send `b length width travel` in millimeters, followed by a newline. The robot tracks the midpoint of the long side and stops after the requested distance. `g` uses the separate forward-distance test.

[Control tests](tests/controls.cpp) and [corner tests](tests/corners.cpp) use simulated inputs.

Albert C. helped program Robot Tour. Mia H. and I built the crash cart.
