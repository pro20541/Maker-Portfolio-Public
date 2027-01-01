#ifndef ESP32
#error This example runs on ESP32
#endif

#include <LDS_RPLIDAR_A1.h>
#include <cmath>
#include <BridgeMotor.h>
#include <ReferenceScan.h>

const uint8_t LDS_MOTOR_EN_PIN = 19;
const uint8_t LDS_MOTOR_PWM_PIN = 33;

#define LDS_MOTOR_PWM_FREQ 20000
#define LDS_MOTOR_PWM_BITS 11
#define LDS_MOTOR_PWM_CHANNEL 33

HardwareSerial LidarSerial(2);
LDS_RPLIDAR_A1 lidar;
unsigned long scanStartTime = 0;
long scanDuration = 250;
int object = 0;
const int MAX_DATA_POINTS = 1000;
float averageDistances[360] = { 0 };
float distances[MAX_DATA_POINTS] = { 0 };
float angles[MAX_DATA_POINTS] = { 0 };
int dataIndex = 0;
int fixer = 0;
int speed = 2047;
double conv = (3.141592653589793238463 / 180.0);
int corner = 0;
double robot_angle = 0;
double lidar_angle = 0;
double lidar_distance = 0;
double robot_x;
double robot_y;

int tx1;
int tx2;
int ty1;
int ty2;

double x_value[] = { 0, 0 };
double y_value[] = { 0, 500 };
int size = sizeof(x_value) / sizeof(x_value[0]);

#define RES 8
#define FREQ 500

#define PINA 13
#define PINB 12
#define PINC 4
#define PIND 16
#define PINE 18
#define PINF 2

#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
#include "Wire.h"
#endif

MPU6050 mpu;

#define INTERRUPT_PIN 23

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

#include "esp_task_wdt.h"

BridgeMotor motorA(PINA, PINB), motorB(PINC, PIND), motorC(PINE, PINF);
ReferenceScan scan;
const int TRAVEL_BEARING = 180;

void setup() {
  Serial.begin(115200);
  if (!motorA.begin() || !motorB.begin() || !motorC.begin()) {
    Serial.println("Motor PWM unavailable");
    while (true) delay(100);
  }

  init_robot(314, 0);

  LDS::result_t result;
  int begin = 1;

  while (begin == 1 || result < 0) {
    begin = 0;
    Serial.print("LiDAR model ");
    Serial.println(lidar.getModelName());
    Serial.print("LiDAR RX buffer size ");
    Serial.print(LidarSerial.setRxBufferSize(1024));

    uint32_t baud_rate = lidar.getSerialBaudRate();
    Serial.print(", baud rate ");
    Serial.println(baud_rate);

    LidarSerial.begin(baud_rate, SERIAL_8N1, 26, 27);

    lidar.setScanPointCallback(lidar_scan_point_callback);
    lidar.setPacketCallback(lidar_packet_callback);
    lidar.setSerialWriteCallback(lidar_serial_write_callback);
    lidar.setSerialReadCallback(lidar_serial_read_callback);
    lidar.setMotorPinCallback(lidar_motor_pin_callback);
    lidar.init();

    result = lidar.start();
    Serial.print("LiDAR start() result: ");
    Serial.println(lidar.resultCodeToString(result));

    if (result < 0) {
      Serial.println("Is the LiDAR connected to ESP32?");
    }
  }

#if I2CDEV_IMPLEMENTATION == I2CDEV_ARDUINO_WIRE
  Wire.begin();
  Wire.setClock(400000);
#elif I2CDEV_IMPLEMENTATION == I2CDEV_BUILTIN_FASTWIRE
  Fastwire::setup(400, true);
#endif

  Serial.println(F("Initializing I2C devices..."));
  mpu.initialize();
  pinMode(INTERRUPT_PIN, INPUT);

  Serial.println(F("Testing device connections..."));
  Serial.println(mpu.testConnection() ? F("MPU6050 connection successful") : F("MPU6050 connection failed"));

  Serial.println(F("Initializing DMP..."));
  devStatus = mpu.dmpInitialize();

  int MPUOffsets[6] = { -4281, -814, 1726, 36, -34, -17 };
  mpu.setXAccelOffset(MPUOffsets[0]);
  mpu.setYAccelOffset(MPUOffsets[1]);
  mpu.setZAccelOffset(MPUOffsets[2]);
  mpu.setXGyroOffset(MPUOffsets[3]);
  mpu.setYGyroOffset(MPUOffsets[4]);
  mpu.setZGyroOffset(MPUOffsets[5]);

  if (devStatus == 0) {

    Serial.println(F("Enabling DMP..."));
    mpu.setDMPEnabled(true);

    Serial.print(F("Enabling interrupt detection (Arduino external interrupt "));
    Serial.print(digitalPinToInterrupt(INTERRUPT_PIN));
    Serial.println(F(")..."));
    attachInterrupt(digitalPinToInterrupt(INTERRUPT_PIN), dmpDataReady, RISING);
    mpuIntStatus = mpu.getIntStatus();

    Serial.println(F("DMP ready! Waiting for first interrupt..."));
    dmpReady = true;

    packetSize = mpu.dmpGetFIFOPacketSize();
  } else {
    Serial.print(F("DMP Initialization failed (code "));
    Serial.print(devStatus);
    Serial.println(F(")"));
  }
}


void convert_distances(int angle_offset) {

}

void workable_angle() {
  for (int i = 0; i < size; i += 2) {
    tx1 = x_value[i];
    tx2 = x_value[i + 1];
    ty1 = y_value[i];
    ty2 = y_value[i + 1];
  }
}
void init_robot(double robot_x_, double robot_y_) {
  robot_x = robot_x_;
  robot_y = robot_y_;
}
float angle_l_to_r(float num) {
  num = 360 - num + 90;

  if (num > 359) {
    num -= 359;
  }
  if (num < 0) {
    num = 359 + num;
  }
  return num;
}

float anglezero(float num) {

  if (num > 359) {
    num -= 359;
  }
  if (num < 0) {
    num = 359 + num;
  }
  return num;
}

float anglez(float num, float extra) {
  return anglezero(angle_l_to_r(num) - extra);
}
int get_pos(int angle, int angle_offset) {
  double dist_select[size] = { 0 };
  float displacement;
  float expected[360][size] = { 1000 };

  for (int i = 0; i < size; i += 2) {
    tx1 = x_value[i];
    tx2 = x_value[i + 1];
    ty1 = y_value[i];
    ty2 = y_value[i + 1];
    int t_angle;
    int t_distance;
    for (int x = tx1; x < tx2; x++) {
      for (int y = tx1; y < tx2; y++) {
        t_angle = std::atan((y - robot_y) / (x - robot_x));
        if (t_angle > 359) {
          t_angle -= 359;
        }
        if (t_angle < 0) {
          t_angle = 359 + t_angle;
        }
        t_distance = std::sqrt(std::pow((y - robot_y), 2) + std::pow((x - robot_x), 2));
        if (expected[t_angle][i] == 1000) {
          expected[t_angle][i] = t_distance;
        } else {
          expected[t_angle][i] = (expected[t_angle][i] + t_distance) / 2;
        }
        dist_select[i] += expected[t_angle][i];
      }
    }
  }

  int problem = 1;

  int fourth_case = 0;
  while (problem == 1) {
    if (fourth_case == 4) {
      problem = 0;
    }

    for (int i = 0; i < size; i += 2) {
      if (dist_select[i] <= dist_select[object]) {
        object = i;
      }
    }

    corner = 0;
    for (int i = 0; i < size; i += 2) {
      tx1 = x_value[object] - x_value[i];
      tx2 = x_value[object + 1] - x_value[i + 1];
      ty1 = y_value[object] - y_value[i];
      ty2 = y_value[object + 1] - y_value[i + 1];
      if (tx1 == 0 && tx2 == 0 && ty1 == 0 && ty2 == 0) {
        corner += 1;
      }
    }
    if (corner > 2) {
      dist_select[object] += 10000000000;
      fourth_case += 1;
    } else {
      problem = 0;
    }
  }

  corner = 0;
  int mid_angle;
  double test_distance;
  double test_distance_add;
  int rate_change = 1;
  for (int i = 0; i < size; i += 2) {
    tx1 = x_value[object] - x_value[i];
    ty1 = y_value[object] - y_value[i];
    if (tx1 == 0 && ty1 == 0) {
      corner += 1;
    }
  }

  int cons = 0;
  int minus = 1;
  int cons2 = 0;
  int minus2 = 1;
  if ((y_value[object] - robot_y) <= 0) {
    if ((x_value[object] - robot_x) <= 0) {
      cons = 90;
    } else {
      cons = 270;

    }
  } else {

    if ((x_value[object] - robot_x) <= 0) {
      cons = 90;

    } else {
      cons = 270;
    }
  }

  if ((y_value[object + 1] - robot_y) <= 0) {
    if ((x_value[object + 1] - robot_x) <= 0) {
      cons2 = 90;
    } else {
      cons2 = 270;

    }
  } else {

    if ((x_value[object + 1] - robot_x) <= 0) {
      cons2 = 90;
      minus2 = -1;
    } else {
      cons2 = 270;
    }
  }
  angle_offset = anglezero(angle_offset);
  mid_angle = (angle_l_to_r((std::atan((y_value[object] - robot_y) / (x_value[object] - robot_x)) * (180.0 / 3.141592653589793238463) ) +
                     (std::atan((y_value[object + 1] - robot_y) / (x_value[object + 1] - robot_x)) * (180.0 / 3.141592653589793238463) ))
                      / 2
              );

  int mid_angle_d = anglezero(mid_angle-angle_offset);

  if (x_value[object] == x_value[object + 1] ) {
    test_distance = abs(abs(std::tan(angle_l_to_r(mid_angle))) * x_value[object + corner] - y_value[object + corner]);
    test_distance_add = abs(abs(std::tan(angle_l_to_r(mid_angle) + 1)) * x_value[object + corner] - y_value[object + corner]);
    if ((test_distance - test_distance_add) < 0) {
      rate_change = -1;
    }
  } else {
    test_distance = abs(abs(1 / std::tan(angle_l_to_r(mid_angle))) * y_value[object + corner] - x_value[object + corner]);
    test_distance_add = abs(abs(1 / std::tan(angle_l_to_r(mid_angle) + 1)) * y_value[object + corner] - x_value[object + corner]);
    if ((test_distance - test_distance_add) < 0) {
      rate_change = -1;
    }
  }

  int counter = mid_angle;
  double conster = 0;
  int select_func;
  if (averageDistances[mid_angle_d] < 1) {
    return 1;
  }
  if (x_value[object] == x_value[object + 1]) {
    select_func = 1;

    conster = abs(std::cos(angle_l_to_r(mid_angle) * conv) * averageDistances[mid_angle_d]);

  } else {
    select_func = 0;
    conster = abs(std::sin(angle_l_to_r(mid_angle) * conv) * averageDistances[mid_angle_d]);
  }

  double compare;

  while (true) {
    if (averageDistances[counter-angle_offset] < 1) {
      return 1;
    }
    if (select_func == 0) {
      compare = abs(std::sin(angle_l_to_r(counter) * conv) * averageDistances[counter-angle_offset]);
    } else {
      compare = abs(std::cos(angle_l_to_r(counter) * conv) * averageDistances[counter-angle_offset]);
    }

    if ((compare - conster) > 50) {
      break;
    }

    counter += rate_change;

    if (counter == 360) {
      counter = 0;
    }
    if (counter == -1) {
      counter = 359;
    }
  }

  counter -= rate_change;

  if (averageDistances[counter-angle_offset] < 1) {
    return 1;
  }

  return counter;
}
void control(int one, int two, int three) {
  if (one == 10) {
  } else if (one == 0) {
    motorA.motorStop();

  } else if (one < 0) {
    motorA.motorRev(-one);

  } else {
    motorA.motorGo(one);
  }
  if (two == 10) {
  } else if (two == 0) {
    motorB.motorStop();

  } else if (two < 0) {
    motorB.motorRev(-two);
  } else {
    motorB.motorGo(two);
  }
  if (three == 10) {
  } else if (three == 0) {
    motorC.motorStop();

  } else if (three < 0) {
    motorC.motorRev(-three);
  } else {
    motorC.motorGo(three);
  }
}
int right(int degree,int initialYaw){
    control(255,255,-255);
   initialYaw=anglezero(initialYaw+degree);
  int begin4=0;
  float currentYaw=0;
  int yawDifference=0;

  float yaw_i = getYaw();
  while(begin4==0 or (abs(yawDifference) > 1)){
  begin4=1;

  while (true) {
    yaw_i = getYaw();
    if (!isnan(yaw_i)) {break;}

  }

      currentYaw=yaw_i;
    yawDifference = currentYaw - initialYaw;
    Serial.println(currentYaw);
    Serial.println(initialYaw);
  int value = 255 ;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;

  }

  }
  control(0, 0, 0);
  return initialYaw;
  }
int left(int degree,int initialYaw){
    control(-255,-255,255);
   initialYaw=anglezero(initialYaw-degree);
  int begin4=0;
  float currentYaw=0;
  int yawDifference=0;

  float yaw_i = getYaw();
  while(begin4==0 or (abs(yawDifference) > 1)){
  begin4=1;

  while (true) {
    yaw_i = getYaw();
    if (!isnan(yaw_i)) {break;}

  }

      currentYaw=yaw_i;
    yawDifference = currentYaw - initialYaw;

  int value = 255 ;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;

  }

  }
  control(0, 0, 0);
  return initialYaw;
  }

void stabilizeYaw(float initialYaw, float currentYaw, int motor, int direction) {
  float yawDifference = currentYaw - initialYaw;
  int value = 255 * direction;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

  if (abs(yawDifference) > 3) {

    if (yawDifference > 0) {

      if (motor == 1) {
        control(-value, 10, 10);
      } else if (motor == 2) {
        control(10, value, 10);

      } else {

        control(10, 10, -value);
      }

    } else {

      if (motor == 1) {
        control(value, 10, 10);
      } else if (motor == 2) {
        control(10, -value, 10);

      } else {
        control(10, 10, value);
      }

    }
  } else {
    if (motor == 1) {
      control(0, 10, 10);
    } else if (motor == 2) {
      control(10, 0, 10);

    } else {
      control(10, 10, 0);
    }
  }
}

void ninety(float initialYaw, float currentYaw, int motor, int direction) {
  float yawDifference = currentYaw - initialYaw;
  int value = 90 * direction;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

    if (yawDifference > 1) {

      if (motor == 1) {
        control(-value, 10, 10);
      } else if (motor == 2) {
        control(10, value, value);

      } else {

        control(10, 10, -value);
      }

    } else {

      if (motor == 1) {
        control(value, 10, 10);
      } else if (motor == 2) {
        control(10, value+80*direction, value+80*direction);

      } else {
        control(10, 10, value);
      }

    }

}

float robot_xt;
float robot_yt;
float t_displacement;
int begin5 = 0;
int direction = 1;

int movement(int angle, int direction) {
  int motor = 1;
  angle = anglezero(angle);
  int speed = 255*direction;

   if (angle == 90 or angle==-90) {

    speed=200;
    if (angle == -90) {
      speed = -200;
    }
    control(-speed, 10, 10);

    motor = 2;
  }
  else if (angle == 0 or angle == 180 or angle ==360) {

    control(10, -speed, -speed);

    motor = 1;
  }
   else if (angle == 120 or angle == 240) {

    control(10, -speed, -speed);

    motor = 1;
  }
   else if (angle == 30 ) {

    control(-speed, speed, 10);

    motor = 3;
  }
   else if (angle == 330 ) {

    control(speed, 10, speed);

    motor = 2;
  }

 return motor;

}
void move_forward(int distance) {
  BoxGuide guide(TRAVEL_BEARING, distance);
  uint32_t start = millis(), lastScan = scan.sequence;
  BoxGuide::State state = BoxGuide::Learning;
  float initialYaw = NAN;
  uint32_t lastYaw = start;
  while (millis() - start < 8000) {
    lidar.loop();
    if (Serial.available() && Serial.read() == 's') break;
    if (state == BoxGuide::Drive && !scan.fresh(millis())) break;
    float yaw = getYaw();
    if (isfinite(yaw)) {
      if (!isfinite(initialYaw)) initialYaw = yaw;
      lastYaw = millis();
      if (state == BoxGuide::Drive) ninety(initialYaw, yaw, 2, -1);
    }
    if (millis() - lastYaw > 300) break;
    if (!isfinite(initialYaw)) continue;
    if (scan.sequence == lastScan) continue;
    lastScan = scan.sequence;
    state = guide.update(scan);
    if (state == BoxGuide::Learning) continue;
    if (state != BoxGuide::Drive) break;
    movement(90, -1);
  }
  motorA.motorStop();
  motorB.motorStop();
  motorC.motorStop();
  Serial.println(state == BoxGuide::Arrived ? "Target reached" : "Run stopped");
}

int lidar_serial_read_callback() {
  return LidarSerial.read();
}

size_t lidar_serial_write_callback(const uint8_t* buffer, size_t length) {
  return LidarSerial.write(buffer, length);
}
float test;
void lidar_scan_point_callback(float angle_deg, float distance_mm, float quality, bool scan_completed) {
  scan.point(angle_deg, distance_mm, scan_completed, millis());
  if (distance_mm > 0) {
    distances[dataIndex] = distance_mm;
    angles[dataIndex] = angle_deg;
    dataIndex = (dataIndex + 1) % MAX_DATA_POINTS;

    test = dataIndex;
  }
}

void lidar_motor_pin_callback(float value, LDS::lds_pin_t lidar_pin) {
  ledcAttach(33, LDS_MOTOR_PWM_FREQ, LDS_MOTOR_PWM_BITS);
  ledcWrite(33, 1400);
}

void lidar_packet_callback(uint8_t* packet, uint16_t length, bool scan_completed) {
  return;
}

void lidarTask() {

  lidar.loop();

  float angleSums[360] = { 0 };
  int angleCounts[360] = { 0 };

  for (int i = 0; i < MAX_DATA_POINTS; i++) {
    int angleIdx;
    if ((angles[i] - (int)angles[i]) > .5) {
      angleIdx = (int)angles[i] + 1;
    } else {
      angleIdx = (int)angles[i];
    }
    if (angleIdx >= 0 && angleIdx < 360) {
      angleSums[angleIdx] += distances[i];
      angleCounts[angleIdx]++;
    }
  }

  for (int i = 0; i < 360; i++) {
    if (angleCounts[i] > 0) {
      averageDistances[i] = angleSums[i] / angleCounts[i];
    } else {

      int leftIdx = (i - 1 + 360) % 360;
      int rightIdx = (i + 1) % 360;
      if (angleCounts[leftIdx] > 0 || angleCounts[rightIdx] > 0) {
        averageDistances[i] = (angleSums[leftIdx] + angleSums[rightIdx]) / (angleCounts[leftIdx] + angleCounts[rightIdx]);
      } else {
        averageDistances[i] = 0.01;
      }

    }
  }

  Serial.println();
  Serial.println();
  Serial.println(test);

  Serial.println();

}

int normalizeDegree(int degree) {

  while (degree < -180) degree += 360;
  while (degree > 180) degree -= 360;

  int normalized = (degree + 360) % 360;

  return normalized;
}

float getYaw() {
  if (!dmpReady) return NAN;
  if (mpu.dmpGetCurrentFIFOPacket(fifoBuffer)) {
    mpu.dmpGetQuaternion(&q, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    return normalizeDegree(ypr[0] * 180 / M_PI);
  }
  return NAN;
}

void loop() {
  lidar.loop();
  if (Serial.available() && Serial.read() == 'g') move_forward(500);
}
