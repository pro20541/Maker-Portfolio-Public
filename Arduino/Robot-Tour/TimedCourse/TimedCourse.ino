#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "RouteControl.h"

const unsigned long TARGET_RUN_MS = 20000;
const unsigned long EXPECTED_TURN_MS = 2300;
unsigned long runStart;
bool routeFault = false;

#define ENC_COUNTS_PER_CM 50.7
#define TURN_SPEED 90
#define MOVE_SPEED 180
#define BUTTON_PIN 7

MPU6050 mpu;
#define INTERRUPT_PIN 2

#define ENC1_A 3
#define ENC1_B 4
#define ENC2_A 5
#define ENC2_B 6

#define MOTC_IN1 A1
#define MOTC_IN2 A0
#define MOTC_PWM 9
#define MOTA_IN1 A3
#define MOTA_IN2 A2
#define MOTA_PWM 10

float global_yaw;

volatile long encoder1Count = 0;
volatile long encoder2Count = 0;
bool lastEnc1A = 0;
bool lastEnc2A = 0;

bool dmpReady = false;
uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorFloat gravity;
float ypr[3];

volatile bool mpuInterrupt = false;
void dmpDataReady() {
  mpuInterrupt = true;
}
void mpusetup() {
  Wire.begin();
  mpu.initialize();

  pinMode(INTERRUPT_PIN, INPUT);

  devStatus = mpu.dmpInitialize();

  mpu.setXAccelOffset(-2009);
  mpu.setYAccelOffset(-176);
  mpu.setZAccelOffset(272);
  mpu.setXGyroOffset(153);
  mpu.setYGyroOffset(85);
  mpu.setZGyroOffset(-65);

  if (devStatus == 0) {

    mpu.setDMPEnabled(true);

    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();

    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();

  } else {

  }

  if (mpu.testConnection()) {

  } else {

    while (1)
      ;
  }
}
int buffersize = 1000;
int giro_deadzone = 1;

int mean_gz = 0;
int gz_offset = 0;
const int samples = 1000;
long sum_gz = 0;
int16_t ax, ay, az, gx, gy, gz;

long i = 0, buff_ax = 0, buff_ay = 0, buff_az = 0, buff_gx = 0, buff_gy = 0, buff_gz = 0;
void meansensors() {
  while (i < (buffersize + 101)) {

    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    if (i > 100 && i <= (buffersize + 100)) {

      buff_gz = buff_gz + gz;
    }
    if (i == (buffersize + 100)) {

      mean_gz = buff_gz / buffersize;
    }
    i++;
    delay(2);
  }
}
void findmpuoffset() {

  meansensors();
  mpu.setZGyroOffset(0);

  gz_offset = -mean_gz / 4;
  while (true) {

    mpu.setZGyroOffset(gz_offset);

    meansensors();

    if (abs(mean_gz) <= giro_deadzone) {
      break;
    } else {
      gz_offset = gz_offset - mean_gz / (giro_deadzone + 1);

    }

  }

  mpu.setZGyroOffset(gz_offset);
}

void flushMPUFIFO() {
  while (mpu.getFIFOCount() > 0) {
    mpu.resetFIFO();
    delay(10);
  }
}
int normalizeDegree(int degree) {
  while (degree < -180) degree += 360;
  while (degree > 180) degree -= 360;
  return (degree + 360) % 360;
}
float getYaw() {
  unsigned long start = millis();
  while (dmpReady && millis() - start < 200) {
    if (!mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) continue;
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    if (isfinite(ypr[0])) return ypr[0] * 180 / M_PI;
  }
  routeFault = true;
  return NAN;
}

void motorsetup() {
  pinMode(MOTA_IN1, OUTPUT);
  pinMode(MOTA_IN2, OUTPUT);
  pinMode(MOTA_PWM, OUTPUT);
  pinMode(MOTC_IN1, OUTPUT);
  pinMode(MOTC_IN2, OUTPUT);
  pinMode(MOTC_PWM, OUTPUT);
}

void control_main(int one, int two, int three) {
  if (one != 10) {
    digitalWrite(MOTA_IN1, one < 0 ? LOW : HIGH);
    digitalWrite(MOTA_IN2, one < 0 ? HIGH : LOW);
    analogWrite(MOTA_PWM, one == 0 ? 255 : abs(one));
    if (one == 0) {
      digitalWrite(MOTA_IN1, LOW);
      digitalWrite(MOTA_IN2, LOW);
      analogWrite(MOTA_PWM, 0);
    }
  }

  if (three != 10) {
    digitalWrite(MOTC_IN1, three < 0 ? HIGH : LOW);
    digitalWrite(MOTC_IN2, three < 0 ? LOW : HIGH);
    analogWrite(MOTC_PWM, three == 0 ? 255 : abs(three));
    if (three == 0) {
      digitalWrite(MOTC_IN1, LOW);
      digitalWrite(MOTC_IN2, LOW);
      analogWrite(MOTC_PWM, 0);
    }
  }
}

void control(int one, int three) {
  int two = 0;
  static int g_one = 0, g_two = 0, g_three = 0;
  if (one != 0 && one != 10 && one == g_one) one = 10;
  if (two != 0 && two != 10 && two == g_two) two = 10;
  if (three != 0 && three != 10 && three == g_three) three = 10;
  control_main(one, two, three);
  g_one = one;
  g_two = two;
  g_three = three;
}

ISR(PCINT2_vect) {
  bool enc1A = digitalRead(ENC1_A);
  bool enc1B = digitalRead(ENC1_B);
  if (enc1A != lastEnc1A) {
    encoder1Count += (enc1A == enc1B) ? 1 : -1;
    lastEnc1A = enc1A;
  }

  bool enc2A = digitalRead(ENC2_A);
  bool enc2B = digitalRead(ENC2_B);
  if (enc2A != lastEnc2A) {
    encoder2Count += (enc2A == enc2B) ? 1 : -1;
    lastEnc2A = enc2A;
  }
}

void encodersetup() {
  pinMode(ENC1_A, INPUT_PULLUP);
  pinMode(ENC1_B, INPUT_PULLUP);
  pinMode(ENC2_A, INPUT_PULLUP);
  pinMode(ENC2_B, INPUT_PULLUP);

  PCICR |= (1 << PCIE2);
  PCMSK2 |= (1 << PCINT19) | (1 << PCINT20) | (1 << PCINT21) | (1 << PCINT22);
}

void printEncoderAndYaw(long count1, long count2, float yaw) {

  float dist1 = count1 / (float)ENC_COUNTS_PER_CM;
  float dist2 = count2 / (float)ENC_COUNTS_PER_CM;

}
int stabilizeYaw(float initialYaw, float currentYaw, int motor, int direction, int speed = 80, int time = 45, float att = 1) {
  int speed_reduction = 0;
  float yawDifference = currentYaw - initialYaw;
  int value = -255 + speed_reduction;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

  direction *= -1;
  if (abs(yawDifference) > att) {

    if (yawDifference > 0) {

      control(-direction * speed, direction * speed);

    } else {

      control(direction * speed, -direction * speed);
    }
    return millis() + time;
  }
  return millis();
}
void stab(float ang, int time = 1000, int speed = 100, int delays = 45) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)time) {
    float yaw = getYaw();
    if (!isfinite(yaw)) break;
    if (fabs(RouteControl::wrap(yaw - ang)) <= 1) continue;
    stabilizeYaw(ang, yaw, 1, 1, speed, delays);
    delay(delays);
    brake();
    delay(7);
    control(0, 0);
  }
  control(0, 0);
}
void moveDistance(float cm) {
  long targetCounts = cm * ENC_COUNTS_PER_CM;

  noInterrupts();
  encoder1Count = 0;
  encoder2Count = 0;
  interrupts();

  float initialYaw = getYaw();
  int speedLeft = MOVE_SPEED;
  int speedRight = MOVE_SPEED;
  while (true) {
    noInterrupts();
    long count1 = abs(encoder1Count);
    long count2 = abs(encoder2Count);
    interrupts();

    if (abs(count1) >= targetCounts && abs(count2) >= targetCounts) break;

    float currentYaw = getYaw();

    printEncoderAndYaw(count1, count2, currentYaw);

    if (isnan(currentYaw)) continue;
    printEncoderAndYaw(count1, count2, currentYaw);

    float yawError = currentYaw - initialYaw;

    if (yawError > 180) yawError -= 360;
    if (yawError < -180) yawError += 360;
    if (speedLeft != 0) {
      int speedLeft = MOVE_SPEED;
    }
    if (speedRight != 0) {
      int speedRight = MOVE_SPEED;
    }

    if (speedRight != 0) {
      if (yawError < .5) {
        speedRight = MOVE_SPEED - 40;
        speedLeft = MOVE_SPEED;
      }
    }
    if (speedLeft != 0) {
      if (yawError > -.5) {
        speedLeft = MOVE_SPEED - 40;
        speedRight = MOVE_SPEED;
        ;
      }
    }

    if (count2 >= targetCounts) speedLeft = 0;
    if (count1 >= targetCounts) speedRight = 0;

    control(speedLeft, speedRight);
  }

  control(0, 0);
  delay(10);
  control(0, 0);
  delay(10);
  control(0, 0);
  delay(10);
  control(0, 0);
  delay(10);
  control(0, 0);
  delay(10);
  control(0, 0);
  delay(10);
  control(0, 0);
}
float getYawError(float initialYaw) {
  float currentYaw = getYaw();

  float yawError = currentYaw - initialYaw;

  if (yawError > 180) yawError -= 360;
  if (yawError < -180) yawError += 360;
  return yawError;
}

float getYawErrorS(float initialYaw) {
  float currentYaw = getYawS();
  if (currentYaw > 2221 && currentYaw < 2223) { return 2222; }

  float yawError = currentYaw - initialYaw;

  if (yawError > 180) yawError -= 360;
  if (yawError < -180) yawError += 360;
  return yawError;
}
void move(float cm, bool back = false) {
  long targetCounts = abs(cm) * ENC_COUNTS_PER_CM;
  if (back) {
    targetCounts *= 1.15;
  }

  noInterrupts();
  encoder1Count = 0;
  encoder2Count = 0;
  interrupts();

  long count1 = 0;
  long count2 = 0;
  int offset = 50;
  float speed = 80;

  float starting_yaw = global_yaw;

  digitalWrite(MOTA_IN2, cm < 0 ? LOW : HIGH);
  digitalWrite(MOTA_IN1, cm < 0 ? HIGH : LOW);
  digitalWrite(MOTC_IN2, cm < 0 ? HIGH : LOW);
  digitalWrite(MOTC_IN1, cm < 0 ? LOW : HIGH);

  int speedLeft = speed;

  int speedRight = speed;
  float cruising_speed = speed;
  int start_speed_change = millis();
  float stime = millis();
  while (count1 < .99 * targetCounts && count2 < .99 * targetCounts) {
    if (millis() - stime > 5000) { return; }
    if (count1 < .2 * targetCounts && count2 < .2 * targetCounts) {

      if (abs(start_speed_change - millis()) > 20) {
        start_speed_change = millis();
        speed += 4;
      }

      if (speed >= MOVE_SPEED) {
        speed = 255;

      }
    }

    cruising_speed = speed;

    noInterrupts();
    count1 = abs(encoder1Count);
    count2 = abs(encoder2Count);
    interrupts();

    float c2 = count2;
    float c1 = count1;
    float ratio = c2 / c1;

    speedLeft = speed;

    speedRight = speed;

    float yawError = getYawError(starting_yaw);
    if (!back) {
      if (yawError > 2) {
        if (speedRight != 0) {
          if (yawError < 0) {
            speedRight = speed - offset * speed / 240 * 1.5 + 10;
            speedLeft = speed;
          }
        }
        if (speedLeft != 0) {
          if (yawError > 0) {
            speedLeft = speed - offset * speed / 240 * 1.5 + 10;
            speedRight = speed;
          }
        }
      } else {
        if (speedRight != 0) {
          if (yawError < 0) {
            speedRight = speed - offset * speed / 240 * .4 + 10;
            speedLeft = speed;
          }
        }
        if (speedLeft != 0) {
          if (yawError > 0) {
            speedLeft = speed - offset * speed / 240 * .4 + 10;
            speedRight = speed;
          }
        }
      }
    } else {
      if (yawError > 2) {
        if (speedRight != 0) {
          if (yawError < 0) {
            speedLeft = speed - offset * speed / 240 * 1.5 + 10;
            speedRight = speed;
          }
        }
        if (speedLeft != 0) {
          if (yawError > 0) {
            speedRight = speed - offset * speed / 240 * 1.5 + 10;
            speedLeft = speed;
          }
        }
      } else {
        if (speedRight != 0) {
          if (yawError < 0) {
            speedLeft = speed - offset * speed / 240 * .4 + 10;
            speedRight = speed;
          }
        }
        if (speedLeft != 0) {
          if (yawError > 0) {
            speedRight = speed - offset * speed / 240 * .4 + 10;
            speedLeft = speed;
          }
        }
      }
    }
    if (!back) {
      analogWrite(MOTA_PWM, speedLeft);
      analogWrite(MOTC_PWM, speedRight * (.8));
    } else {
      analogWrite(MOTA_PWM, speedLeft * .9);
      analogWrite(MOTC_PWM, speedRight * (.777));
    }

  }

  if (back) {
    digitalWrite(MOTA_IN1, LOW);
    digitalWrite(MOTA_IN2, LOW);
    digitalWrite(MOTC_IN1, LOW);
    digitalWrite(MOTC_IN2, LOW);
    return;
  }
  while (count1 < targetCounts && count2 < targetCounts) {
    if (millis() - stime > 5000) { return; }
    noInterrupts();
    count1 = abs(encoder1Count);
    count2 = abs(encoder2Count);
    interrupts();

    speed = cruising_speed * 0.5 * abs((count1 - targetCounts) / targetCounts) + 15;
    if (speed < 70) { speed = 70; }

    speedLeft = speed;

    speedRight = speed;

    float yawError = getYawError(starting_yaw);

    if (speedRight != 0) {
      if (yawError < 0) {
        speedRight = speed - offset * speed / 240 + 12;
        speedLeft = speed;
      }
    }
    if (speedLeft != 0) {
      if (yawError > 0) {
        speedLeft = speed - offset * speed / 240 + 12;
        speedRight = speed;
        ;
      }
    }

    control(speed, speed);

    delay(1);
  }

  digitalWrite(MOTA_IN1, LOW);
  digitalWrite(MOTA_IN2, LOW);
  digitalWrite(MOTC_IN1, LOW);
  digitalWrite(MOTC_IN2, LOW);
}

bool finalMove(float cm, float routeCmLeft, int turnsLeft, int pausesLeft) {
  RouteControl pid;
  noInterrupts();
  encoder1Count = encoder2Count = 0;
  interrupts();
  unsigned long last = millis(), leftAt = last, rightAt = last;
  long left = 0, right = 0;
  float progress = 0, measured = 0;
  bool reached = false;
  while (true) {
    float yaw = getYaw();
    unsigned long now = millis();
    if (!isfinite(yaw) || now - runStart > TARGET_RUN_MS + 5000UL) break;
    if (now - last < 20) continue;
    float dt = (now - last) * .001f;
    last = now;
    noInterrupts();
    long a = abs(encoder1Count), b = abs(encoder2Count);
    interrupts();
    if (a != left) leftAt = now;
    if (b != right) rightAt = now;
    if (now - leftAt > 600 || now - rightAt > 600) break;
    left = a;
    right = b;
    float travelled = (left + right) / (2.0f * ENC_COUNTS_PER_CM);
    if (travelled >= cm) {
      reached = true;
      break;
    }
    measured += 0.3f * ((travelled - progress) / dt - measured);
    progress = travelled;
    float available = (float)TARGET_RUN_MS - (now - runStart)
                      - turnsLeft * EXPECTED_TURN_MS - pausesLeft * 125.0f;
    float speed = RouteControl::pace(routeCmLeft - progress, available * .001f, measured);
    float trim = pid.correction(RouteControl::wrap(yaw - global_yaw), dt);
    int leftPWM = RouteControl::bound(speed - trim, 0, 255);
    int rightPWM = RouteControl::bound((speed + trim) * .8f, 0, 255);
    control(-leftPWM, -rightPWM);
  }
  control(0, 0);
  return reached;
}
float getYawS() {
  if (!dmpReady) { return 2222; }

  if (mpuInterrupt) {

    mpuInterrupt = false;

    mpuIntStatus = mpu.getIntStatus();
    fifoCount = mpu.getFIFOCount();

    if ((mpuIntStatus & 0x10) || fifoCount == 1024) {
      mpu.resetFIFO();

    } else if (mpuIntStatus & 0x02) {
      while (fifoCount < packetSize) fifoCount = mpu.getFIFOCount();
      mpu.getFIFOBytes(fifoBuffer, packetSize);
      fifoCount -= packetSize;

      mpu.dmpGetQuaternion(&q, fifoBuffer);
      mpu.dmpGetGravity(&gravity, &q);
      mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

      float yaw = ypr[0] * 180 / M_PI;
      float pitch = ypr[1] * 180 / M_PI;
      float roll = ypr[2] * 180 / M_PI;

      if (isnan(yaw)) { return 2222; }
      return yaw;
    }
  }

  return 2222;
}
int global_reduction = 0;
void turnDegrees(float degrees) {
  int timer = 0;
  float initial = global_yaw;

  float target = initial + degrees;

  if (target > 360) target -= 360;
  if (target < 0) target += 360;
  global_yaw = target;
  int TURN_SPEED_ = -(75 - global_reduction / 20);
  if (abs(TURN_SPEED_) < 70) { TURN_SPEED_ = -70; }
  if (degrees > 0) {
    control(TURN_SPEED_, -TURN_SPEED_);
  } else {
    control(-TURN_SPEED_, TURN_SPEED_);
  }
  unsigned long start = millis();
  while (true) {
    float error = getYawError(target);
    if (!isfinite(error) || millis() - start > 3000) {
      routeFault = true;
      control(0, 0);
      return;
    }
    if (abs(error) < 10) break;
  }
  brake();
  control(0, 0);
  stab(target, 1500, 90 - global_reduction, 35);

  control(0, 0);
  control(0, 0);
  digitalWrite(MOTA_IN1, LOW);
  digitalWrite(MOTA_IN2, LOW);
  digitalWrite(MOTC_IN1, LOW);
  digitalWrite(MOTC_IN2, LOW);
}
void turnCountsRight() {
  noInterrupts();
  encoder1Count = 0;
  encoder2Count = 0;
  interrupts();
  int count1 = 0;
  int count2 = 0;
  int count_turn = 510;
  int degrees = 90;
  float initial = global_yaw;

  float target = initial + degrees;

  if (target > 360) target -= 360;
  if (target < 0) target += 360;
  global_yaw = target;

  digitalWrite(MOTA_IN1, HIGH);
  digitalWrite(MOTA_IN2, LOW);
  digitalWrite(MOTC_IN1, HIGH);
  digitalWrite(MOTC_IN2, LOW);
  int temphold = 1;
  while (abs(encoder1Count) < count_turn && abs(encoder2Count) < count_turn) {

    if (count_turn > encoder1Count) {
      analogWrite(MOTC_PWM, 75);

    } else {
      digitalWrite(MOTC_IN1, HIGH);
      digitalWrite(MOTC_IN2, HIGH);

    }
    if (count_turn > encoder2Count) {
      analogWrite(MOTA_PWM, 75);

    } else {
      digitalWrite(MOTA_IN1, HIGH);
      digitalWrite(MOTA_IN2, HIGH);

    }
  }

  digitalWrite(MOTA_IN1, LOW);
  digitalWrite(MOTA_IN2, LOW);
  digitalWrite(MOTC_IN1, LOW);
  digitalWrite(MOTC_IN2, LOW);
}
void brake() {
  digitalWrite(MOTA_IN1, HIGH);
  digitalWrite(MOTA_IN2, HIGH);
  digitalWrite(MOTC_IN1, HIGH);
  digitalWrite(MOTC_IN2, HIGH);
}
int turn(int degree) {
  float currentYaw = global_yaw;

  float target = currentYaw + degree;
  int shift = 1;
  if (degree < 0) { shift = -1; }
  if (target > 180) {
    target -= 360;

  } else if (target < -180) {
    target += 360;
  }
  global_yaw = (target);

  int begin4 = 0;

  float yawDifference = getYawError(target);

  if (360 - abs(yawDifference) < abs(yawDifference)) {
    yawDifference = 360 - abs(yawDifference);
  }

  float updated = 60;
  float start = millis();
  float start_speed_change = millis();
  float start_turn_break = millis();

  float stime = millis();
  while (abs(yawDifference) > 0.8 * abs(degree)) {
    if (millis() - stime > 5000) { return; }
    currentYaw = getYaw();
    if (currentYaw / abs(currentYaw) > target / abs(target) && shift == 1) {
      currentYaw -= 360;
    } else if (currentYaw / abs(currentYaw) < target / abs(target) && shift == 1) {
      currentYaw += 360;
    }
    yawDifference = getYawError(target);
    if (180 - abs(yawDifference) < abs(yawDifference)) { yawDifference = 180 - abs(yawDifference); }

    if (abs(start_speed_change - millis()) > 40) {
      start_speed_change = millis();
      updated += 3;
    }

    if (updated > TURN_SPEED - 125) {
      updated = TURN_SPEED - 125;
      break;
    }
    control(updated * shift, updated * shift * -1);

  }

  bool specialcase = false;
  if (yawDifference < 0) {
    specialcase = true;
    yawDifference *= -1;
  }
  while (abs(yawDifference) > 8) {

    if (millis() - stime > 5000) { return; }
    currentYaw = getYaw();
    if (currentYaw / abs(currentYaw) > target / abs(target) && shift) {
      currentYaw -= 360;
    } else if (currentYaw / abs(currentYaw) < target / abs(target) && shift) {
      currentYaw += 360;
    }
    yawDifference = getYawError(target);
    if (180 - abs(yawDifference) < abs(yawDifference)) { yawDifference = 180 - abs(yawDifference); }

    if (yawDifference < 0) { yawDifference *= -1; }

    if (abs(start_speed_change - millis()) > 15) {
      start_speed_change = millis();
      updated -= 20;
    }
    if (abs(start_turn_break - millis()) > 300) {
      start_turn_break = millis();
      brake();
      delay(30);
    }

    if (updated < 80) {
      updated = 80;

    }
    updated = 70;
    control(updated * shift, updated * shift * -1);

  }
  brake();
  control(0, 0);
  stab(target, 1000, 90, 20);
  control(0, 0);
}

void warmupMPU(int warmupTimeMs = 3000) {

  unsigned long startTime = millis();
  while (millis() - startTime < warmupTimeMs) {
    float smtg = getYaw();

  }

}

void front(float num = 1) {
  for (int i = 0; i < num; i++) {
    move(50);
    delay(125);
  }
}

void back(float num = 1) {
  for (int i = 0; i < num; i++) {
    move(-50, true);
    delay(125);
  }
}
void tRight() {
  turnDegrees(90);
  delay(125);
}

void tLeft() {
  turnDegrees(-90);
  delay(125);
}

void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  mpusetup();
  motorsetup();
  encodersetup();

  warmupMPU(2000);

}
void printdata(int x) {
  int time = millis();
  int newx = millis();
  float huh = 0;
  long count1;
  long count2;

  noInterrupts();
  encoder1Count = 0;
  encoder2Count = 0;
  interrupts();

  while (abs(time - newx) < x) {
    newx = millis();

    noInterrupts();
    count1 = abs(encoder1Count);
    count2 = abs(encoder2Count);
    interrupts();

    float currentYaw = getYaw();

    if (isnan(currentYaw)) continue;
    printEncoderAndYaw(count1, count2, currentYaw);

    delay(20);
  }
}
void loop() {
  while (digitalRead(BUTTON_PIN) == HIGH) delay(10);
  runStart = millis();
  routeFault = false;
  global_yaw = getYaw();
  const int route[] = {30, -90, 50, 90, 50, 50, 90, 50, -90, 50};
  const int legs = sizeof(route) / sizeof(route[0]);
  int remaining = 0, turns = 0;
  for (int leg : route) {
    if (abs(leg) == 90) ++turns;
    else remaining += leg;
  }
  for (int i = 0; i < legs && !routeFault; ++i) {
    int leg = route[i];
    if (abs(leg) == 90) {
      if (leg < 0) tRight();
      else tLeft();
      --turns;
    } else {
      if (!finalMove(leg, remaining, turns, legs - i - 1)) break;
      remaining -= leg;
      if (i + 1 < legs) delay(125);
    }
  }
  control(0, 0);
  while (digitalRead(BUTTON_PIN) == LOW) delay(10);
}
