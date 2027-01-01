#include "Wire.h"
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#define ENC_COUNTS_PER_CM 24
#define TURN_SPEED 255
#define MOVE_SPEED 255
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

  Serial.println(F("Testing MPU6050 connection..."));
  Serial.println(mpu.testConnection() ? F("MPU6050 connected") : F("MPU6050 connection failed"));

  Serial.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  mpu.setXAccelOffset(-1894	);
  mpu.setYAccelOffset(	-291);
  mpu.setZAccelOffset(277);
  mpu.setXGyroOffset(151);
  mpu.setYGyroOffset(84	);
  mpu.setZGyroOffset(-66);

  if (devStatus == 0) {
    Serial.println(F("Enabling DMP..."));
    mpu.setDMPEnabled(true);

    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();

    dmpReady = true;
    packetSize = mpu.dmpGetFIFOPacketSize();
    Serial.println(F("DMP ready!"));
  } else {
    Serial.print(F("DMP init failed (code "));
    Serial.print(devStatus);
    Serial.println(F(")"));
  }}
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
  if (!dmpReady) { return NAN;}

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

      return yaw;

    }

  }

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
      if (one==0){
       digitalWrite(MOTA_IN1,LOW);
    digitalWrite(MOTA_IN2,LOW);
     analogWrite(MOTA_PWM,0);
    }
  }

  if (three != 10) {
    digitalWrite(MOTC_IN1, three < 0 ? HIGH : LOW);
    digitalWrite(MOTC_IN2, three < 0 ? LOW : HIGH);
    analogWrite(MOTC_PWM, three == 0 ? 255 : abs(three));
    if (three==0){
       digitalWrite(MOTC_IN1,LOW);
    digitalWrite(MOTC_IN2,LOW);
    analogWrite(MOTC_PWM,0);
    }
  }
}

void control(int one, int three) {
  int two=0;
  static int g_one = 0, g_two = 0, g_three = 0;
  if (one != 0 && one != 10 && one == g_one) one = 10;
  if (two != 0 && two != 10 && two == g_two) two = 10;
  if (three != 0 && three != 10 && three == g_three) three = 10;
  control_main(one, two, three);d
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

  Serial.print("Dist1: ");
  Serial.print(dist1, 2);
  Serial.print(" cm | Dist2: ");
  Serial.print(dist2, 2);
  Serial.print(" cm | Yaw: ");
  Serial.print(yaw, 2);
  Serial.println(" deg");
}

void moveDistance(float cm) {
  long targetCounts = cm * ENC_COUNTS_PER_CM;

  noInterrupts();
  encoder1Count = 0;
  encoder2Count = 0;
  interrupts();

  float initialYaw = getYaw();
  int speedLeft=MOVE_SPEED;
  int speedRight = MOVE_SPEED;
  while (true) {
    noInterrupts();
    long count1 = abs(encoder1Count);
    long count2 = abs(encoder2Count);
    interrupts();

    if (abs(count1) >= targetCounts && abs(count2) >= targetCounts) break;

    float currentYaw = getYaw();

    if (isnan(currentYaw)) continue;
            printEncoderAndYaw(count1,count2,currentYaw);

    float yawError = currentYaw - initialYaw;

    if (yawError > 180) yawError -= 360;
    if (yawError < -180) yawError += 360;
  if (speedLeft!=0){
    int speedLeft = MOVE_SPEED;}
      if (speedRight!=0){
    int speedRight = MOVE_SPEED;}

     if ((abs(count1)-abs(targetCounts))<300){
    if (yawError < -180) yawError += 360;
  if (speedLeft!=0){
    int speedLeft = MOVE_SPEED-100;}
      if (speedRight!=0){
    int speedRight = MOVE_SPEED-100;}

    }

     if (speedLeft!=0){
   if (yawError > .5) speedRight -= 10;}
      if (speedRight!=0){
   if (yawError < -.5) speedLeft -= 10;}

    if (count1 >= targetCounts) speedLeft = 0;
    if (count2 >= targetCounts) speedRight = 0;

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
void move(float cm){
  long targetCounts = cm * ENC_COUNTS_PER_CM;

  noInterrupts();
  encoder1Count = 0;
  encoder2Count = 0;
  interrupts();

  long count1 = 0;
  long count2 = 0;
  float speed = 0;

  Serial.println("Starting!");

  while (count1 < 0.2 * targetCounts && count2 < 0.2 * targetCounts){
    speed += 0.5;
    if (speed >= MOVE_SPEED){
      speed -= 0.5;
      break;
    }

    noInterrupts();
    count1 = abs(encoder1Count);
    count2 = abs(encoder2Count);
    interrupts();

    digitalWrite(MOTA_IN1, cm > 0 ? LOW : HIGH);
    digitalWrite(MOTA_IN2, cm > 0 ? HIGH : LOW);
    analogWrite(MOTA_PWM, speed);

    digitalWrite(MOTC_IN1, cm > 0 ? HIGH : LOW);
    digitalWrite(MOTC_IN2, cm > 0 ? LOW : HIGH);
    analogWrite(MOTC_PWM, speed);

    delay(1);
  }

  float cruising_speed = speed;

  while (count1 < 0.8 * targetCounts && count2 < 0.8 * targetCounts){
    noInterrupts();
    count1 = abs(encoder1Count);
    count2 = abs(encoder2Count);
    interrupts();
  }

  while (count1 < targetCounts && count2 < targetCounts){
    noInterrupts();
    count1 = abs(encoder1Count);
    count2 = abs(encoder2Count);
    interrupts();

    speed = cruising_speed * abs((count1 - targetCounts)/targetCounts) + 3;

    digitalWrite(MOTA_IN1, cm > 0 ? LOW : HIGH);
    digitalWrite(MOTA_IN2, cm > 0 ? HIGH : LOW);
    analogWrite(MOTA_PWM, speed);

    digitalWrite(MOTC_IN1, cm > 0 ? HIGH : LOW);
    digitalWrite(MOTC_IN2, cm > 0 ? LOW : HIGH);
    analogWrite(MOTC_PWM, speed);

    delay(1);
  }

  digitalWrite(MOTA_IN1, LOW);
  digitalWrite(MOTA_IN2, LOW);
  digitalWrite(MOTC_IN1, LOW);
  digitalWrite(MOTC_IN2, LOW);
}
void turnDegrees(float degrees) {
  float initial=NAN;
  while (true){
   initial = getYaw();
   if (isnan(initial)) continue;break;}
  float target = initial + degrees;
  if (target > 360) target -= 360;
  if (target < 0) target += 360;

  if (degrees > 0) {
    control(TURN_SPEED, -TURN_SPEED);
  } else {
    control(-TURN_SPEED, TURN_SPEED);
  }

  while (true) {
    float current = getYaw();
    if (isnan(current)) continue;

    float error = target - current;

    if (error > 180) error -= 360;
    if (error < -180) error += 360;
    if (abs(error) < 5) break;
  }

  control(0, 0);
   control(0, 0);
    control(0, 0);
      digitalWrite(MOTA_IN1, LOW);
  digitalWrite(MOTA_IN2, LOW);
  digitalWrite(MOTC_IN1, LOW);
  digitalWrite(MOTC_IN2, LOW);
}
int stabilizeYaw(float initialYaw, float currentYaw, int motor, int direction, int speed=80,int time=45, float att = 1) {
  int speed_reduction=0;
  float yawDifference = currentYaw - initialYaw;
  int value = -255 + speed_reduction;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

  if (abs(yawDifference) > att) {
      Serial.println("yawDifference");

      Serial.println(yawDifference);

    if (yawDifference > 0) {

      control(-direction*speed,direction*speed);

    } else {

   control(direction*speed,-direction*speed);
    }
  return millis()+time;
  }
  return millis();
}
void stab(float ang, int time=1000, int speed=100,int delays=45) {

  int start222 = millis();
  int now222 = start222+1;
  int timer=0;
  int comeback=millis();
  int var =0;
      Serial.println("actually");
      Serial.println(time);
      Serial.println(now222);
            Serial.println(start222);

  while (abs(now222 - start222) < time) {

    now222 = millis();

    float yaw = getYaw();
    if (!isnan(yaw)) {
      Serial.print("yaw: ");
      Serial.println(yaw);

    comeback=millis();
       if (var ==0){timer=stabilizeYaw(ang, yaw, 1, 1, speed,delays);}
      if (timer>0 && var==0){var=1;}
      if (comeback>timer){control(0,0);var=0; control(0,0); delay(30);}

    }
  }

        control(0,0);
    control(0,0);
delay(100);
  control(0,0);
   control(0,0);
    control(0,0);

  control(0,0);

}
int turn(int degree) {
  int degrees=degree;
  float initial=NAN;
  while (true){
   initial = getYaw();
   if (isnan(initial)) continue;break;}
   float target = initial + degree;
  if (target > 360) target -= 360;
  if (target < 0) target += 360;

  if (degrees > 0) {
    control(TURN_SPEED, -TURN_SPEED);
  } else {
    control(-TURN_SPEED,TURN_SPEED);
  }

  int begin4 = 0;
  float currentYaw = 0;
  int yawDifference = 0;

  float yaw_i = getYaw();
  int updated;
  while (begin4 == 0 or (abs(yawDifference) > 20)) {
    begin4 = 1;
    if (abs(yawDifference)>45){

        if (degrees > 0) {
          updated=TURN_SPEED-150;
    control(updated, -updated);
  } else {
    control(-updated,updated);
  }
    }

    while (true) {
      yaw_i = getYaw();
      if (!isnan(yaw_i)) { break; }

    }

    currentYaw = yaw_i;
    float initialYaw=initial;
    yawDifference = currentYaw - target;

    int value = 255;

    if (yawDifference > 180) {
      yawDifference -= 360;
    } else if (yawDifference < -180) {
      yawDifference += 360;
    }
  }
  control(0, 0);

  delay(1000);

  stab(target,1600,100,25);

    delay(10);

  control(0, 0);
    delay(10);

}
void warmupMPU(int warmupTimeMs = 3000) {
  Serial.print("Warming up MPU6050...");
  unsigned long startTime = millis();
  while (millis() - startTime < warmupTimeMs) {
    float smtg = getYaw();

  }
  Serial.println(" done.");
}
void setup() {
  Serial.begin(115200);

  pinMode(BUTTON_PIN, INPUT_PULLUP);

  mpusetup();
  motorsetup();
  encodersetup();
 warmupMPU(2000);

}

void loop() {
    while (digitalRead(BUTTON_PIN) == HIGH) {
    delay(10);
  }

  turn(-90);

}
