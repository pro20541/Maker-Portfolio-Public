#ifndef ESP32
#error This example runs on ESP32
#endif

#include <LDS_RPLIDAR_A1.h>
#include <cmath>
#include <BridgeMotor.h>
#include <ReferenceScan.h>
#include <FS.h>
#include <SPIFFS.h>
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
const int MAX_DATA_POINTS = 400;
float averageDistances[360] = { 0 };
float last_value[800] = { 0 };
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

#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

Adafruit_MPU6050 MPU;
MPU6050 mpu;

#define INTERRUPT_PIN 23
ReferenceScan scan;
const int BARRIER_BEARING = 0;
const float MASS_KG = 8.0f;
struct Sample {
  uint32_t ms;
  float ax, ay, az, forceN;
  int rangeMM, scanAgeMS;
};
Sample samples[1000];

int pos = 0;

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

const int motor1EnablePin = 2;
const int motor1In1 = 16;
const int motor1In2 = 36;

const int motor2EnablePin = 0;
const int motor2In3 = 4;
const int motor2In4 = 36;

const int freq = 5000;
const int resolution = 8;
const int motor1PwmChannel = 0;
const int motor2PwmChannel = 1;
#define ARRAY_SIZE 200
static double myArray[ARRAY_SIZE];
void setup() {

  Serial.begin(115200);
  if (!SPIFFS.begin(false)) {
    Serial.println("Mount failed; flash not formatted");
    while (true) delay(100);
  }

  if (!MPU.begin()) {
    Serial.println("Failed to find MPU6050 chip");
    while (1) {
      delay(10);
    }
  }
  Serial.println("MPU6050 initialized");

  MPU.setAccelerometerRange(MPU6050_RANGE_2_G);

  MPU.setGyroRange(MPU6050_RANGE_250_DEG);

  MPU.setFilterBandwidth(MPU6050_BAND_5_HZ);

  delay(100);


  init_robot(314, 0);

  LDS::result_t result;
  int begin = 1;

  while ( begin == 1) {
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

  Wire.setClock(400000);
}

BridgeMotor motorA(PINA, PINB), motorB(PINC, PIND), motorC(PINE, PINF);

#define FILENAME "/data.bin"

void saveArray(double* array, size_t length) {

  File file = SPIFFS.open(FILENAME, FILE_WRITE);
  if (!file) {
    Serial.println("Failed to open file for writing.");
    return;
  }

  for (size_t i = 0; i < length; i++) {
    if (file.write((uint8_t*)&array[i], sizeof(double)) != sizeof(double)) {
      Serial.println("Error writing to file.");
      file.close();
      return;
    }
    if (i % 100 == 0) delay(0);
  }

  file.close();

}

void loadArray(double* array, size_t length) {
  Serial.println("Loading array from SPIFFS...");
  File file = SPIFFS.open(FILENAME, FILE_READ);
  if (!file) {
    Serial.println("Failed to open file for reading.");
    return;
  }

  for (size_t i = 0; i < length; i++) {
    if (file.readBytes((char*)&array[i], sizeof(double)) != sizeof(double)) {
      Serial.println("Error reading file or end of file reached.");
      file.close();
      return;
    }
    if (i % 100 == 0) delay(0);
  }

  file.close();
  Serial.println("Array loaded successfully.");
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
void move_forward(float distance, int current_angle) {
  if (distance < 0) {
    direction = -1;
  }
  float displacement = 0;
  if (current_angle == 0) {
    distance = abs(distance + robot_y);
  } else {
    distance = abs(distance + robot_x);
  }

  float yaw_i = getYaw();

  while (true) {
    yaw_i = getYaw();
    if (!isnan(yaw_i)) {break;}

  }

  Serial.print("distance:   ");
  Serial.println(distance);

  speed = 2047;
  float prev_displacement = 0;
  int begin2 = 0;
  int motor = movement(current_angle, direction);
  control(0,0,0);
  while (true) {
    float yaw = getYaw();
     if (!isnan(yaw)) {
      Serial.print("yaw: ");
      Serial.println(yaw);
      if (abs(current_angle)==90){
 ninety(yaw_i, yaw, motor, direction);
      }
      else{
             Serial.print("WIERRREDREEWJKHWKLDIKFDSHP:SEFI: ");
      stabilizeYaw(yaw_i, yaw, motor, direction);}}

    int motor = movement(current_angle, direction);

    unsigned long startTime;

    lidar.loop();

    lidarTask();

    int counter = get_pos(0, current_angle);

    Serial.print("counter:   ");
    Serial.println(counter);
    Serial.print("displacement:   ");
    Serial.println(displacement);
    Serial.println(t_displacement);

    if (counter != 1) {

      if (angle_l_to_r(counter) <= 180) {
        robot_yt = y_value[object + corner] - abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
      } else {
        robot_yt = y_value[object + corner] + abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
      }
      if (angle_l_to_r(counter) <= 270 && counter >= 90) {
        robot_xt = x_value[object + corner] + abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
      } else {
        robot_xt = x_value[object + corner] - abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
      }
      Serial.println("har");
      Serial.println(abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle]);

      if (current_angle == 0) {

        t_displacement = (robot_yt);
      } else {
        t_displacement = (robot_xt);
      }

      if (abs(prev_displacement - t_displacement) < 5 and begin2 != 2) {

        Serial.println("prob:   ");

        if (angle_l_to_r(counter) <= 180) {
          robot_y = y_value[object + corner] - abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
        } else {
          robot_y = y_value[object + corner] + abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
        }
        if (angle_l_to_r(counter) <= 270 && counter >= 90) {
          robot_x = x_value[object + corner] + abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
        } else {
          robot_x = x_value[object + corner] - abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter-current_angle];
        }

        if (current_angle == 0) {
          displacement = (robot_y);
        } else {
          displacement = (robot_x);
        }
      }
      prev_displacement = t_displacement;
    }
    begin2 = 1;

    Serial.println("end:   ");

  }
  Serial.print("displacement:   ");
  Serial.println(displacement);
  motorC.motorStop();
  motorB.motorStop();
  motorA.motorStop();
}
int math_detect(){
  int cr=0;

int x=0;int y=0;
for (int i=270;i<360;i++){
  x = std::round(std::sin(i)*averageDistances[i]);
  y = abs(std::round(std::cos(i)*averageDistances[i]));

 if(x<400 and x>-400 and averageDistances[i]!=.01){
  for(int k=0;k<3;k++){
  if (last_value[(x+399+k)]-y>300){

  cr+=1;}}
   last_value[x+400]=y;
 }

}
for (int i=0;i<90;i++){

 if(x<400 and x>-400 and averageDistances[i]>.01){
  for(int k=0;k<3;k++){
  if (last_value[(x+399+k)]-y>300){

  cr+=1;}}
   last_value[x+400]=y;
 }

}

if(cr>6){ return 1;}
return 0;

}
void detect(int distance,int current_angle,int direction) {
  if (distance < 0) {
    direction = -1;
  }
  float displacement = 0;
  if (current_angle == 0) {
    distance = abs(distance + robot_y);
  } else {
    distance = abs(distance + robot_x);
  }

  float yaw_i = getYaw();

  while (true) {
    yaw_i = getYaw();
    if (!isnan(yaw_i)) {break;}

  }

  Serial.print("distance:   ");
  Serial.println(distance);

  speed = 2047;
  float prev_displacement = 0;
  int begin2 = 0;
  int motor = movement(current_angle, direction);
  control(0,0,0);
  while (true) {
    float yaw = getYaw();
     if (!isnan(yaw)) {
      Serial.print("yaw: ");
      Serial.println(yaw);
      if (abs(current_angle)==90){
 ninety(yaw_i, yaw, motor, direction);
      }
      else{
             Serial.print("WIERRREDREEWJKHWKLDIKFDSHP:SEFI: ");
      stabilizeYaw(yaw_i, yaw, motor, direction);}}

    int motor = movement(current_angle, direction);

    unsigned long startTime;

    lidar.loop();

    lidarTask();

    int counter = get_pos(0, current_angle);

    begin2 = 1;

    Serial.println("end:   ");

  }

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
  ledcWrite(33, 2000);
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

  int l=0;
  for (int i = 0; i < 360; i++) {
    l=i;
    if (angleCounts[i] > 0) {
      averageDistances[i] = angleSums[i] / angleCounts[i];
    } else {

      int leftIdx = (i - 1 + 360) % 360;
      int rightIdx = (i + 1) % 360;
      if (angleCounts[leftIdx] > 0 || angleCounts[rightIdx] > 0) {
        averageDistances[i] = (angleSums[leftIdx] + angleSums[rightIdx]) /(angleCounts[leftIdx] + angleCounts[rightIdx]);
      } else {
        averageDistances[i] = 0.01;
      }

    }
  }
  for (int i = 0; i < 360; i++) {
   Serial.print(averageDistances[i]);Serial.print(",");}

  Serial.println();
  Serial.println();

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

float force(float mass, float ax, float ay, float az) {
  return mass * sqrt(ax * ax + ay * ay + az * az);
}

void disk_s(){if (!SPIFFS.begin(false)) {
    Serial.println("SPIFFS Mount Failed.");
    while (true);
  }
  Serial.println("SPIFFS Initialized.");

  static double loadedArray[ARRAY_SIZE];
  loadArray(loadedArray, ARRAY_SIZE);

  for (size_t i = 0; i < ARRAY_SIZE; i++) {
    Serial.print( loadedArray[i]);
        Serial.print( ",");
         if (i % 100 == 0) delay(0);
  }
Serial.println();
Serial.println();

  Serial.println("Setup complete.");}
  int fc=0;
  int pf=0;
  void stabilizeYaw_2(float initialYaw, float currentYaw, int motor, int direction, int speed_reduction,int red=0, float att = 2) {
  float yawDifference = currentYaw - initialYaw;
  int value = -255 + speed_reduction;
 speed=220*direction;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

  if (abs(yawDifference) > att) {

    if (yawDifference > 0) {

      if (motor == 1) {
         if(true){
          control(10, 0, -speed + direction * 0 + red * direction);
               }
               else{ control(10, -speed + direction * 0 + red * direction, -speed + direction * 90 + red * direction);}

          control(10, -speed + direction * 0 + red * direction, -speed + direction * 90 + red * direction);
      } else if (motor == 2) {
          ledcWrite(2, 200);
            ledcWrite(15, 0);

      } else {

        control(10, 10, -value);
      }

    } else {

      if (motor == 1) {

        if(true){
               control(10, -speed + direction * 0 + red * direction, -speed + direction * 120 + red * direction);}
               else{ control(10, -speed + direction * 0 + red * direction, -speed + direction * 90 + red * direction);}
      } else if (motor == 2) {

         ledcWrite(2, 0);
            ledcWrite(15, 200);

      } else {
        control(10, 10, value);
      }

    }
  } else {
    if (motor == 1) {
      control(0, 10, 10);
    } else if (motor == 2) {

    } else {
      control(10, 10, 0);
    }
      control(10, -speed  + red * direction, -speed + direction * 0 + red * direction+direction * 10);
  }
}
void more_yaw(){

    float yaw = getYaw();
    if (!isnan(yaw)) {

        stabilizeYaw_2(0, yaw, 2, 1, 0,0);
      }

}
void loop() {
  lidar.loop();
  if (!Serial.available() || Serial.read() != 'g') return;
  if (!scan.fresh(millis())) {
    Serial.println("Waiting for live scans");
    return;
  }

  uint32_t start = millis(), last = start - 10;
  size_t count = 0;
  while (millis() - start < 10000 && count < sizeof(samples) / sizeof(samples[0])) {
    lidar.loop();
    if (Serial.available() && Serial.read() == 's') break;
    uint32_t now = millis();
    if (now - last < 10) continue;
    last = now;
    sensors_event_t a, g, temp;
    if (!MPU.getEvent(&a, &g, &temp)) continue;
    float ax = a.acceleration.x, ay = a.acceleration.y, az = a.acceleration.z;
    int mm = scan.range[ReferenceScan::sector(BARRIER_BEARING)];
    uint32_t age = now - scan.stamp;
    bool valid = mm > 0 && scan.fresh(now);
    samples[count++] = {now - start, ax, ay, az, force(MASS_KG, ax, ay, az),
                        valid ? mm : -1, valid ? (int)age : -1};
  }

  File logFile = SPIFFS.open("/crashes.csv", FILE_APPEND);
  bool saved = logFile && logFile.println("time_ms,ax,ay,az,force_N,range_mm,scan_age_ms");
  for (size_t i = 0; i < count; ++i) {
    const Sample &s = samples[i];
    char row[128];
    int len = snprintf(row, sizeof(row), "%lu,%.4f,%.4f,%.4f,%.3f,%d,%d\n",
                       (unsigned long)s.ms, s.ax, s.ay, s.az, s.forceN, s.rangeMM, s.scanAgeMS);
    if (len <= 0 || len >= (int)sizeof(row)) { saved = false; continue; }
    if (saved && logFile.write((const uint8_t*)row, len) != (size_t)len) saved = false;
    Serial.print(row);
  }
  logFile.close();
  Serial.println(saved ? "Log appended" : "Incomplete log; check serial output");
}
