#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
MPU6050 mpu;

#define DEBUG
#ifdef DEBUG

#define DPRINTSTIMER(t)    for (static unsigned long SpamTimer; (unsigned long)(millis() - SpamTimer) >= (t); SpamTimer = millis())
#define  DPRINTSFN(StrSize,Name,...) {char S[StrSize];Serial.print("\t");Serial.print(Name);Serial.print(" "); Serial.print(dtostrf((float)__VA_ARGS__ ,S));}
#define DPRINTLN(...)      Serial.println(__VA_ARGS__)
#else
#define DPRINTSTIMER(t)    if(false)
#define DPRINTSFN(...)
#define DPRINTLN(...)
#endif

#define PINA 13
#define PINB 12
#define PINC 17
#define PIND 16
#define PINE 18
#define PINF 2

#include <ESP32MX1508.h>

#define RES 8
#define FREQ  500

int MPUOffsets[6] = {-4281  ,-814 ,1726,  36, -34 ,-17};

void i2cSetup() {

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  Wire.begin();

#elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
  Fastwire::setup(400, true);
#endif
}

volatile bool mpuInterrupt = false;
void dmpDataReady() {
  mpuInterrupt = true;
}

int FifoAlive = 0;
int IsAlive = -20;

uint8_t mpuIntStatus;
uint8_t devStatus;
uint16_t packetSize;
uint16_t fifoCount;
uint8_t fifoBuffer[64];

Quaternion q;
VectorInt16 aa;
VectorInt16 aaReal;
VectorInt16 aaWorld;
VectorFloat gravity;
float euler[3];
float ypr[3];
byte StartUP = 100;

void MPU6050Connect() {
  static int MPUInitCntr = 0;

  mpu.initialize();

  devStatus = mpu.dmpInitialize();

  if (devStatus != 0) {

    char * StatStr[5] { "No Error", "initial memory load failed", "DMP configuration updates failed", "3", "4"};

    MPUInitCntr++;

    if (MPUInitCntr >= 10) return;
    delay(1000);
    MPU6050Connect();
    return;
  }
  mpu.setXAccelOffset(MPUOffsets[0]);
  mpu.setYAccelOffset(MPUOffsets[1]);
  mpu.setZAccelOffset(MPUOffsets[2]);
  mpu.setXGyroOffset(MPUOffsets[3]);
  mpu.setYGyroOffset(MPUOffsets[4]);
  mpu.setZGyroOffset(MPUOffsets[5]);

  mpu.setDMPEnabled(true);

  attachInterrupt(digitalPinToInterrupt(19), dmpDataReady, RISING);
  mpuIntStatus = mpu.getIntStatus();

  packetSize = mpu.dmpGetFIFOPacketSize();
  delay(1000);
  mpu.resetFIFO();
  mpu.getIntStatus();
  mpuInterrupt = false;
}

float GetDMP() {

  static unsigned long LastGoodPacketTime;
  mpuInterrupt = false;
  FifoAlive = 1;
  fifoCount = mpu.getFIFOCount();
  if ((!fifoCount) || (fifoCount % packetSize)) {

    mpu.resetFIFO();
  } else {
    while (fifoCount  >= packetSize) {
      mpu.getFIFOBytes(fifoBuffer, packetSize);
      fifoCount -= packetSize;
    }
    LastGoodPacketTime = millis();
    MPUMath();

  }
}

float Yaw, Pitch, Roll;
int MPUMath() {
  mpu.dmpGetQuaternion(&q, fifoBuffer);
  mpu.dmpGetGravity(&gravity, &q);
  mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
  Yaw = (ypr[0] * 180.0 / M_PI);
  Pitch = (ypr[1] *  180.0 / M_PI);
  Roll = (ypr[2] *  180.0 / M_PI);

  return Yaw;

}

     MX1508 motorA(PINA,PINB, 0, 1, RES,500);
MX1508 motorB(PINC,PIND, 2, 3, RES,500);
 MX1508 motorC(PINE,PINF, 4, 5, RES,500);

void setup() {
  Serial.begin(115200);

  while (!Serial);

  i2cSetup();

  MPU6050Connect();

}

float yaw=0;
int start=1;
void loop() {
  if (start==1){
    start=0;

    motorC.motorRev(255);

  }

}
