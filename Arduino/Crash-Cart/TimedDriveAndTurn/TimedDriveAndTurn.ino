

#include <Arduino.h>
#include <Wire.h>
#include "MPU9250.h"

const uint8_t PWM_PIN_LEFT   = 5;
const uint8_t PWM_PIN_RIGHT  = 6;
const uint8_t DIR_LEFT       = 7;
const uint8_t DIR_RIGHT      = 8;

const bool LEFT_DIR_ACTIVE_HIGH  = true;
const bool RIGHT_DIR_ACTIVE_HIGH = true;

const float   CONVERTER_MAX_OUT_V   = 10.0f;
const uint8_t DUTY_FULL_SCALE       = 255;
const float   VEHICLE_MAX_VOLTS     = 10.0f;

const float BASE_VOLTS              = 10.0f;
const float STRAIGHT_KP_V_PER_DEG   = 0.40f;
const float STRAIGHT_MAX_ADJ_VOLTS  = 4.0f;
const float HEADING_DEADBAND_DEG    = 1.0f;
const float CONTROL_PERIOD_MS       = 20.0f;
const float STRAIGHT_TIME_SECONDS   = 1.0f;

const unsigned LEFT_START_DELAY_MS  = 120;
const unsigned START_BOOST_MS       = 300;
const float    RIGHT_START_BOOST_V  = 0.8f;

const float TURN_SPEED_VOLTS        = 8.0f;
const float TURN_TOL_DEG            = 2.0f;
const unsigned TURN_STABLE_TICKS    = 8;
const unsigned TURN_MIN_RUNTIME_MS  = 400;

const float   MAG_DECLINATION_DEG   = 0.0f;
const size_t  FILTER_ITERATIONS     = 15;
const unsigned DEBUG_WINDOW_MS      = 10000;
const unsigned DEBUG_PRINT_EVERY_MS = 25;

MPU9250 mpu;

static inline float wrap360(float deg) {
  while (deg < 0.0f)   deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}
static inline float angleErrorDeg(float target, float current) {
  float e = target - current;
  while (e > 180.0f)   e -= 360.0f;
  while (e <= -180.0f) e += 360.0f;
  return e;
}
static inline uint8_t voltsToDuty(float volts) {
  volts = constrain(volts, 0.0f, CONVERTER_MAX_OUT_V);
  float duty = (volts / CONVERTER_MAX_OUT_V) * (float)DUTY_FULL_SCALE;
  int d = (int)(duty + 0.5f);
  return (uint8_t)constrain(d, 0, 255);
}
static inline float clampVehicleVolts(float v) {
  return constrain(v, 0.0f, VEHICLE_MAX_VOLTS);
}

void setMotorSigned(int side                   , float signedVolts) {
  bool forward = (signedVolts >= 0.0f);
  float magV   = clampVehicleVolts(fabs(signedVolts));

  if (side == 0) {

    bool dirLevel = forward ? LEFT_DIR_ACTIVE_HIGH : !LEFT_DIR_ACTIVE_HIGH;
    digitalWrite(DIR_LEFT, dirLevel);
    analogWrite(PWM_PIN_LEFT, voltsToDuty(magV));
  } else {

    bool dirLevel = forward ? RIGHT_DIR_ACTIVE_HIGH : !RIGHT_DIR_ACTIVE_HIGH;
    digitalWrite(DIR_RIGHT, dirLevel);
    analogWrite(PWM_PIN_RIGHT, voltsToDuty(magV));
  }
}

void setBothSigned(float leftSignedV, float rightSignedV) {
  setMotorSigned(0, leftSignedV);
  setMotorSigned(1, rightSignedV);
}

void stopBoth() {
  analogWrite(PWM_PIN_LEFT,  0);
  analogWrite(PWM_PIN_RIGHT, 0);

}

void setup() {
  pinMode(PWM_PIN_LEFT,  OUTPUT);
  pinMode(PWM_PIN_RIGHT, OUTPUT);
  pinMode(DIR_LEFT,      OUTPUT);
  pinMode(DIR_RIGHT,     OUTPUT);
  stopBoth();

  Serial.begin(115200);
  Serial.println(F("\nMPU-9250: 10s debug → 1s straight @10V (strong P) → pivot +90°"));

  Wire.begin();
  Wire.setClock(400000UL);
  delay(50);

  mpu.verbose(true);

  MPU9250Setting setting;
  setting.accel_fs_sel     = ACCEL_FS_SEL::A8G;
  setting.gyro_fs_sel      = GYRO_FS_SEL::G1000DPS;
  setting.mag_output_bits  = MAG_OUTPUT_BITS::M16BITS;
  setting.fifo_sample_rate = FIFO_SAMPLE_RATE::SMPL_200HZ;
  setting.gyro_fchoice     = 0x03;
  setting.gyro_dlpf_cfg    = GYRO_DLPF_CFG::DLPF_41HZ;
  setting.accel_fchoice    = 0x01;
  setting.accel_dlpf_cfg   = ACCEL_DLPF_CFG::DLPF_45HZ;

  if (!mpu.setup(0x68, setting)) {
    Serial.println(F("ERROR: mpu.setup(0x68) failed. If AD0 is HIGH, change to 0x69."));
  }

  mpu.ahrs(true);
  mpu.selectFilter(QuatFilterSel::MADGWICK);
  mpu.setFilterIterations(FILTER_ITERATIONS);
  mpu.setMagneticDeclination(MAG_DECLINATION_DEG);

  Serial.print(F("MPU9250: ")); Serial.println(mpu.isConnectedMPU9250() ? F("OK") : F("NOT FOUND"));
  Serial.print(F("AK8963 : ")); Serial.println(mpu.isConnectedAK8963()  ? F("OK") : F("NOT FOUND"));
}

void loop() {

  float lastHeading = 0.0f;
  unsigned long t0 = millis(), lastPrint = 0;
  Serial.println(F("\nDEBUG: printing headings for 10 seconds..."));
  while (millis() - t0 < DEBUG_WINDOW_MS) {
    if (mpu.update()) {
      float h = wrap360(mpu.getYaw() + MAG_DECLINATION_DEG);
      lastHeading = h;
      if (millis() - lastPrint >= DEBUG_PRINT_EVERY_MS) {
        lastPrint = millis();
        Serial.print(F("Heading (deg): ")); Serial.println(h, 1);
      }
    }
  }
  float heading0 = lastHeading;
  Serial.print(F("Initial heading = ")); Serial.print(heading0, 1); Serial.println(F(" deg"));

  Serial.println(F("STRAIGHT: 1.00 s at 10 V (strong P steering)"));
  const unsigned long straightStart = millis();
  unsigned long nextTick = straightStart + (unsigned long)CONTROL_PERIOD_MS;

  while (millis() - straightStart < (unsigned long)(STRAIGHT_TIME_SECONDS * 1000.0f)) {
    (void)mpu.update();

    if ((long)(millis() - nextTick) >= 0) {
      nextTick += (unsigned long)CONTROL_PERIOD_MS;

      float hdg = wrap360(mpu.getYaw() + MAG_DECLINATION_DEG);
      float err = angleErrorDeg(heading0, hdg);

      float adj = 0.0f;
      if (fabs(err) > HEADING_DEADBAND_DEG) {
        adj = STRAIGHT_KP_V_PER_DEG * err;
        if (adj >  STRAIGHT_MAX_ADJ_VOLTS) adj =  STRAIGHT_MAX_ADJ_VOLTS;
        if (adj < -STRAIGHT_MAX_ADJ_VOLTS) adj = -STRAIGHT_MAX_ADJ_VOLTS;
      }

      float leftCmd  = BASE_VOLTS + adj;
      float rightCmd = BASE_VOLTS - adj;

      unsigned long sinceStart = millis() - straightStart;
      if (sinceStart < START_BOOST_MS) rightCmd += RIGHT_START_BOOST_V;
      if (sinceStart < LEFT_START_DELAY_MS) leftCmd = 0.0f;

      setBothSigned(+leftCmd, +rightCmd);

      static unsigned long lastDbg = 0;
      if (millis() - lastDbg >= 200) {
        lastDbg = millis();
        Serial.print(F("HDG=")); Serial.print(hdg, 1);
        Serial.print(F(" err=")); Serial.print(err, 1);
        Serial.print(F(" adj=")); Serial.print(adj, 2);
        Serial.print(F(" L=")); Serial.print(leftCmd, 2);
        Serial.print(F(" R=")); Serial.println(rightCmd, 2);
      }
    }
  }

  float targetTurn = wrap360(heading0 + 90.0f);
  Serial.print(F("TURN: target = ")); Serial.print(targetTurn, 1); Serial.println(F(" deg (pivot)"));

  const unsigned long turnStart = millis();
  nextTick = turnStart + (unsigned long)CONTROL_PERIOD_MS;
  unsigned stable = 0;

  while (true) {
    (void)mpu.update();

    if ((long)(millis() - nextTick) >= 0) {
      nextTick += (unsigned long)CONTROL_PERIOD_MS;

      float hdg = wrap360(mpu.getYaw() + MAG_DECLINATION_DEG);
      float err = angleErrorDeg(targetTurn, hdg);

      bool allowCheck = (millis() - turnStart) > TURN_MIN_RUNTIME_MS;

      float leftCmdSigned  = 0.0f;
      float rightCmdSigned = 0.0f;

      if (err > 0) {
        leftCmdSigned  = +TURN_SPEED_VOLTS;
        rightCmdSigned = -TURN_SPEED_VOLTS;
      } else if (err < 0) {
        leftCmdSigned  = -TURN_SPEED_VOLTS;
        rightCmdSigned = +TURN_SPEED_VOLTS;
      } else {

        leftCmdSigned = rightCmdSigned = 0.0f;
      }

      setBothSigned(leftCmdSigned, rightCmdSigned);

      if (allowCheck && fabs(err) <= TURN_TOL_DEG) {
        if (++stable >= TURN_STABLE_TICKS) break;
      } else {
        stable = 0;
      }

      static unsigned long lastDbg2 = 0;
      if (millis() - lastDbg2 >= 200) {
        lastDbg2 = millis();
        Serial.print(F("TURN HDG=")); Serial.print(hdg, 1);
        Serial.print(F(" tgt=")); Serial.print(targetTurn, 1);
        Serial.print(F(" err=")); Serial.print(err, 1);
        Serial.print(F(" Lcmd=")); Serial.print(leftCmdSigned, 2);
        Serial.print(F(" Rcmd=")); Serial.println(rightCmdSigned, 2);
      }
    }
  }

  stopBoth();
  Serial.println(F("DONE: +90° pivot complete, motors off.\n"));

  delay(2000);
}
