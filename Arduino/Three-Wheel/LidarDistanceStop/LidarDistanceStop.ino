#ifndef ESP32
  #error This example runs on ESP32
#endif

#include <LDS_RPLIDAR_A1.h>
#include <cmath>
#include <BridgeMotor.h>
#include <ReferenceScan.h>
#include <CornerScan.h>

const uint8_t LDS_MOTOR_EN_PIN = 19;
const uint8_t LDS_MOTOR_PWM_PIN = 33;

#define LDS_MOTOR_PWM_FREQ    20000
#define LDS_MOTOR_PWM_BITS    11
#define LDS_MOTOR_PWM_CHANNEL 33

HardwareSerial LidarSerial(2);
LDS_RPLIDAR_A1 lidar;
unsigned long scanStartTime = 0;
long scanDuration = 250;
int object = 0;
const int MAX_DATA_POINTS = 1000;
float averageDistances[360] = {0};
float distances[MAX_DATA_POINTS] = {0};
float angles[MAX_DATA_POINTS] = {0};
int dataIndex = 0;
int fixer = 0;
int speed = 2047;
   double conv=(3.141592653589793238463/180.0);
   int corner=0;
double robot_angle = 0;
double lidar_angle = 0;
double lidar_distance = 0;
double robot_x;
double robot_y;

int tx1;
int tx2;
int ty1;
int ty2;

double x_value[] = {0, 0};
double y_value[] = {0, 500};
const int size = sizeof(x_value) / sizeof(x_value[0]);

#define RES 8
#define FREQ  500

#define PINA 13
#define PINB 12
#define PINC 17
#define PIND 16
#define PINE 18
#define PINF 2

  #include "esp_task_wdt.h"

BridgeMotor motorA(PINA, PINB), motorB(PINC, PIND), motorC(PINE, PINF);
ReferenceScan scan;
const int TRAVEL_BEARING = 270;
CornerScan* sideScan = nullptr;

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
void init_robot(double robot_x_, double robot_y_){
  robot_x=robot_x_;
  robot_y=robot_y_;

}
float angle_l_to_r(float num){
  num=360-num+90;

  if (num > 359) {
    num -= 359;
  }
  if (num < 0) {
    num = 359 + num;
  }
  return num;}
int get_pos(int angle, int angle_offset) {
  double dist_select[size] = {0};
  float displacement;
  float expected[360][size] = {1000};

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

  int cons=0;
  int minus=1;
    int cons2=0;
  int minus2=1;
  if ((y_value[object] - robot_y)<=0){
    if((x_value[object] - robot_x)<=0){
      cons=90;
    }
    else{
      cons=270;

    }
  }
  else {

    if((x_value[object] - robot_x)<=0){
      cons=90;

    }
    else{
      cons=270;

    }

  }

 if ((y_value[object+1] - robot_y)<=0){
    if((x_value[object+1] - robot_x)<=0){
      cons2=90;
    }
    else{
      cons2=270;

    }
  }
  else {

    if((x_value[object+1] - robot_x)<=0){
      cons2=90;
       minus2=-1;
    }
    else{
      cons2=270;

    }

  }

  mid_angle = 360-((std::atan((y_value[object] - robot_y) / (x_value[object] - robot_x))*  (180.0/3.141592653589793238463)+cons) +
              (std::atan((y_value[object + 1] - robot_y) / (x_value[object + 1] - robot_x))*  (180.0/3.141592653589793238463)+cons2)) / 2 +angle_offset;

  if (mid_angle > 359) {
    mid_angle -= 359;
  }
  if (mid_angle < 0) {
    mid_angle = 359 + mid_angle;
  }
  if (x_value[object] == x_value[object + 1]) {
    test_distance = abs(abs(std::tan(angle_l_to_r(mid_angle))) * x_value[object+ corner] - y_value[object + corner]);
    test_distance_add = abs(abs(std::tan(angle_l_to_r(mid_angle) + 1)) * x_value[object+ corner] - y_value[object + corner]);
    if ((test_distance - test_distance_add) < 0) {
      rate_change = -1;
    }
  } else {
     test_distance = abs(abs(1/std::tan(angle_l_to_r(mid_angle))) * y_value[object+ corner] - x_value[object + corner]);
    test_distance_add = abs(abs(1/std::tan(angle_l_to_r(mid_angle) + 1)) * y_value[object+ corner] - x_value[object + corner]);
    if ((test_distance - test_distance_add) < 0) {
      rate_change = -1;
    }
  }

  int counter = mid_angle;
  double conster=0;
  int select_func;
  if (averageDistances[mid_angle] <1) {
    return 1;
  }
  if (x_value[object] == x_value[object + 1]) {
    select_func = 1;

    conster = abs(std::cos(angle_l_to_r(mid_angle)*conv) * averageDistances[mid_angle]);

  } else {
    select_func = 0;
    conster = abs(std::sin(angle_l_to_r(mid_angle)*conv) * averageDistances[mid_angle]);
  }

  double compare;

  while (true) {
    if (averageDistances[counter] <1 ) {
      return 1;
    }
    if (select_func == 0) {
      compare = abs(std::sin(angle_l_to_r(counter)*conv) * averageDistances[counter]);
    } else {
      compare = abs(std::cos(angle_l_to_r(counter)*conv) * averageDistances[counter]);
    }

    if ((compare-conster ) > 50) {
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

  counter-=rate_change;
   Serial.println(".....Q");
   Serial.println(mid_angle);
   Serial.println(counter);
   Serial.println(averageDistances[counter]);
   Serial.println(averageDistances[counter+1]);

if (averageDistances[counter] <1 ) {
      return 1;
    }

   return counter;
}
float robot_xt;
float robot_yt;
float t_displacement;
void move_forward(int distance) {
  BoxGuide guide(TRAVEL_BEARING, distance);
  uint32_t start = millis(), lastScan = scan.sequence;
  BoxGuide::State state = BoxGuide::Learning;
  while (millis() - start < 8000) {
    lidar.loop();
    if (Serial.available() && Serial.read() == 's') break;
    if (state == BoxGuide::Drive && !scan.fresh(millis())) break;
    if (scan.sequence == lastScan) continue;
    lastScan = scan.sequence;
    state = guide.update(scan);
    if (state == BoxGuide::Learning) continue;
    if (state != BoxGuide::Drive) break;
    motorC.motorRev(150);
    motorB.motorRev(150);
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
  if (sideScan) sideScan->point(angle_deg, quality > 0 ? distance_mm : 0, TRAVEL_BEARING, millis());
  scan.point(angle_deg, distance_mm, scan_completed, millis());
  if (distance_mm > 0) {
    distances[dataIndex] = distance_mm;
    angles[dataIndex] = angle_deg;
    dataIndex = (dataIndex + 1) % MAX_DATA_POINTS;

    test=distance_mm;
  }
}

void lidar_motor_pin_callback(float value, LDS::lds_pin_t lidar_pin) {
  ledcAttach(33, LDS_MOTOR_PWM_FREQ, LDS_MOTOR_PWM_BITS);
  ledcWrite(33, 2047);
}

void lidar_packet_callback(uint8_t* packet, uint16_t length, bool scan_completed) {
  return;
}

void lidarTask() {

    lidar.loop();

    float angleSums[360] = {0};
    int angleCounts[360] = {0};

    for (int i = 0; i < MAX_DATA_POINTS; i++) {
      int angleIdx;
      if((angles[i]- (int)angles[i])>.5){
        angleIdx= (int)angles[i]+1;
      }
      else{
       angleIdx = (int)angles[i];}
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
          averageDistances[i] = (angleSums[leftIdx] + angleSums[rightIdx]) /
                                (angleCounts[leftIdx] + angleCounts[rightIdx]);
        } else {
          averageDistances[i] = 0.01;
        }
        Serial.print(averageDistances[i]);
        Serial.print(",");

      }
    }
    Serial.println();
    Serial.println(test);
    Serial.println();

}

void driveAlongBox(int length, int width, int travel) {
  CornerScan corners(length, width);
  CornerGuide guide(travel);
  sideScan = &corners;
  uint32_t start = millis(), last = 0;
  BoxGuide::State state = BoxGuide::Learning;
  while (millis() - start < 8000) {
    if (Serial.available() && Serial.read() == 's') break;
    uint32_t prior = corners.stamp;
    lidar.loop();
    if (state == BoxGuide::Drive && millis() - prior > 450) break;
    if (last == corners.sequence || corners.sequence < 2) continue;
    last = corners.sequence;
    state = guide.update(corners);
    if (state == BoxGuide::Learning) continue;
    if (state != BoxGuide::Drive) break;
    motorC.motorRev(150);
    motorB.motorRev(150);
  }
  sideScan = nullptr;
  motorA.motorStop();
  motorB.motorStop();
  motorC.motorStop();
  Serial.println(state == BoxGuide::Arrived ? "Target reached" : "Run stopped");
}

void boxCommand(const char* args) {
  int length, width, travel;
  char extra;
  if (sscanf(args, "%5d %5d %5d %c", &length, &width, &travel, &extra) == 3 &&
      length <= 3000 && width >= 100 && length - width >= 80 &&
      travel > 0 && travel <= length) {
    driveAlongBox(length, width, travel);
  } else Serial.println("b length_mm width_mm travel_mm");
}

void loop() {
  static char args[32];
  static int count = -1;
  lidar.loop();
  if (!Serial.available()) return;
  char command = Serial.read();
  if (command == 's') count = -1;
  else if (command == 'b') count = 0;
  else if (count < 0) {
    if (command == 'g') move_forward(500);
  } else if (command == '\n' || command == '\r') {
    args[count] = 0;
    count = -1;
    boxCommand(args);
  } else if (count < 31) args[count++] = command;
  else args[0] = '?';
}
