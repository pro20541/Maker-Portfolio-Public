#ifndef ESP32
#error This example runs on ESP32
#endif

#include <LDS_RPLIDAR_A1.h>
#include <cmath>
#include <ESP32MX1508.h>
#include <Adafruit_PCF8574.h>
int g_one = 0;
int g_two = 0;
int g_three = 0;
float yaw_i = 0;
int boff=0;
const uint8_t LDS_MOTOR_EN_PIN = 19;
const uint8_t LDS_MOTOR_PWM_PIN = 33;
int h = 0;
int k = -1;
#define S0 26
#define S1 27
#define S2 32
#define S3 25
#define sensorOut 33

int counter_A = 0;
void ISR_countA() {
  counter_A++;
}
int counter_B = 0;
void ISR_countB() {
  counter_B++;
}
const float stepcount = 20.00;

const float wheeldiameter = 101.6;
int CMtoSteps(float cm) {

  int result;
  float circumference = (wheeldiameter * 3.14) / 25.4;
  float cm_step = circumference / stepcount;

  float f_result = cm / cm_step;
  result = (int)f_result;

  return result;
}

int redMin = 35;
int redMax = 205;
int greenMin = 30;
int greenMax = 250;
int blueMin = 28;
int blueMax = 200;

int redPW = 0;
int greenPW = 0;
int bluePW = 0;

int redValue;
int greenValue;
int blueValue;

Adafruit_PCF8574 pcf;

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

#define PINA 12
#define PINB 13
#define PINC 2
#define PIND 18
#define PINE 4
#define PINF 17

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

void setup() {
  Serial.begin(115200);
  attachInterrupt(digitalPinToInterrupt(33), ISR_countA, RISING);
  attachInterrupt(digitalPinToInterrupt(34), ISR_countB, RISING);

  while (!Serial)
    ;

  init_robot(314, 0);

  LDS::result_t result;
  int begin = 1;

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

  int MPUOffsets[6] = { -3901,	-821	,1777	,31	,-32	,-16 };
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
  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(sensorOut, INPUT);

  digitalWrite(S0, HIGH);
  digitalWrite(S1, LOW);
}

MX1508 motorA(PINA, PINB, 0, 1, RES, 500);
MX1508 motorB(PINC, PIND, 2, 3, RES, 500);
MX1508 motorC(PINE, PINF, 4, 5, RES, 500);

void convert_distances(int angle_offset) {

}

struct color_ty {
  int r;
  int g;
  int b;
};

struct color_ty colors() {
  struct color_ty values;

  delay(20);

  bluePW = getBluePW();

  blueValue = map(bluePW, blueMin, blueMax, 255, 0);

  values.r = 1;
  values.b = blueValue;
  values.g = 1;
  return values;
}

int getRedPW() {

  digitalWrite(S2, LOW);

  digitalWrite(S3, LOW);

  int PW;

  PW = pulseIn(sensorOut, LOW);

  return PW;
}

int getGreenPW() {

  digitalWrite(S2, HIGH);
  digitalWrite(S3, HIGH);

  int PW;

  PW = pulseIn(sensorOut, LOW);

  return PW;
}

int getBluePW() {

  digitalWrite(S2, LOW);
  digitalWrite(S3, HIGH);

  int PW;

  PW = pulseIn(sensorOut, LOW);

  return PW;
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
float angle_l_to_r(auto num) {
  num = 360 - num + 90;

  if (num > 359) {
    num -= 359;
  }
  if (num < 0) {
    num = 359 + num;
  }
  return num;
}

float anglezero(auto num) {

  if (num > 359) {
    num -= 359;
  }
  if (num < 0) {
    num = 359 + num;
  }
  return num;
}

float anglez(auto num, auto extra) {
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
  mid_angle = (angle_l_to_r((std::atan((y_value[object] - robot_y) / (x_value[object] - robot_x)) * (180.0 / 3.141592653589793238463)) +
                            (std::atan((y_value[object + 1] - robot_y) / (x_value[object + 1] - robot_x)) * (180.0 / 3.141592653589793238463)))
               / 2);

  int mid_angle_d = anglezero(mid_angle - angle_offset);

  if (x_value[object] == x_value[object + 1]) {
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
    if (averageDistances[counter - angle_offset] < 1) {
      return 1;
    }
    if (select_func == 0) {
      compare = abs(std::sin(angle_l_to_r(counter) * conv) * averageDistances[counter - angle_offset]);
    } else {
      compare = abs(std::cos(angle_l_to_r(counter) * conv) * averageDistances[counter - angle_offset]);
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

  if (averageDistances[counter - angle_offset] < 1) {
    return 1;
  }

  return counter;
}
void control(int one, int two, int three) {

  int counter__ = 100;
  int one_ = one;
  int two_ = two;
  int three_ = three;

  int tspeed = 255;

  if (one != 0 && one != 10 && one == g_one) { one_ = 10; }
  if (two != 0 && two != 10 && two == g_two) { two_ = 10; }
  if (three != 0 && three != 10 && three == g_three) { three_ = 10; }

  control_main(one_, two_, three_);

}
void control_main(int one, int two, int three) {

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
    motorC.motorRev(-three+30);
  } else {
    motorC.motorGo(three-30);
  }
}
int right(int degree, int initialYaw) {
  control(255, 255, -255);
  initialYaw = anglezero(initialYaw + degree);
  int begin4 = 0;
  float currentYaw = 0;
  int yawDifference = 0;

  float yaw_i = getYaw();
  while (begin4 == 0 or (abs(yawDifference) > 1)) {
    begin4 = 1;

    while (true) {
      yaw_i = getYaw();
      if (!isnan(yaw_i)) { break; }

    }

    currentYaw = yaw_i;
    yawDifference = currentYaw - initialYaw;
    Serial.println(currentYaw);
    Serial.println(initialYaw);
    int value = 255;

    if (yawDifference > 180) {
      yawDifference -= 360;
    } else if (yawDifference < -180) {
      yawDifference += 360;
    }
  }
  control(0, 0, 0);
  return initialYaw;
}
int left(int degree, int initialYaw) {
  control(-255, -255, 255);
  initialYaw = anglezero(initialYaw - degree);
  int begin4 = 0;
  float currentYaw = 0;
  int yawDifference = 0;

  float yaw_i = getYaw();
  while (begin4 == 0 or (abs(yawDifference) > 1)) {
    begin4 = 1;

    while (true) {
      yaw_i = getYaw();
      if (!isnan(yaw_i)) { break; }

    }

    currentYaw = yaw_i;
    yawDifference = currentYaw - initialYaw;

    int value = 255;

    if (yawDifference > 180) {
      yawDifference -= 360;
    } else if (yawDifference < -180) {
      yawDifference += 360;
    }
  }
  control(0, 0, 0);
  return initialYaw;
}
void stabilizeYaw_2(float initialYaw, float currentYaw, int motor, int direction, int speed_reduction,int red=0, float att = 0) {
  float yawDifference = currentYaw - initialYaw;
  int value = -210 + 50;
 speed=180*direction;red=0;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }
 int ral=55*direction;
  if (abs(yawDifference) > att) {

    if (yawDifference*direction > 0) {

      if (motor == 1) {
         if(true){

      control(10, -speed + direction * 140 + red * direction, -speed + direction * 0 + red * direction+ral);
               }
               else{ control(10, -speed + direction * 30 + red * direction, -speed  + red * direction+ral);}

      } else if (motor == 2) {
        control(10, value, 10);

      } else {

        control(10, 10, -value);
      }

    } else {

      if (motor == 1) {

        if(true){
               control(10, -speed + direction * 0 + red * direction, -speed + direction * 30 + red * direction+ral);}
               else{ control(10, -speed + direction * 0 + red * direction, -speed + direction * 90 + red * direction);}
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
      control(10, -speed  + red * direction, -speed + direction * 0 + red * direction+ral);
  }
}
void stabilizeYaw(float initialYaw, float currentYaw, int motor, int direction, int speed_reduction, float att =.5) {
  initialYaw=0;
  att=0;
  float yawDifference = currentYaw - initialYaw;
  int value = -255 + speed_reduction;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

  if (abs(yawDifference) > att) {

    if (yawDifference > att) {

      if (motor == 1) {

        control(value, -value,  value);
      } else if (motor == 2) {
        control(10, value, 10);

      } else {

        control(10, 10, -value);
      }

    } else {

      if (motor == 1) {

         control(-value, value,  -value);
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
int cal = 0;
void cal_fix(int direction) {

  if (cal > 125) {
    cal = 125;
  }

  if (cal < -130) {
    cal = -130;
  }

}
void speedup(int speed, int direction) {
  int counter = 100;
  while (counter != speed - 1) {
    delay(.1);
    counter += 1;
    control(counter * direction, 10, 10);
  }
}

void ninety(float initialYaw, float currentYaw, int motor, int direction,int edit) {

  float yawDifference = currentYaw - initialYaw;
  int value = 120 * direction;
    int tal=0;

  int ff=0;

  if (yawDifference > 180) {
    yawDifference -= 360;
  } else if (yawDifference < -180) {
    yawDifference += 360;
  }

  if (yawDifference > 0) {

    if (motor == 1) {
      control(-value, 10, 10);
    } else if (motor == 2) {
      if (direction == -1) {

        cal = -120;
        cal_fix(direction);
        control(10,0,0);
      } else {

        cal = 120;
        cal_fix(direction);
        control(10, value + cal * direction+10, -value - cal * direction+tal * direction-ff-(170+edit*2)*direction);
      }

    } else{

      control(10, 10, -value);
    }

  } else if (yawDifference < 0){

    if (motor == 1) {
      control(value, 10, 10);
    } else if (motor == 2) {

      if (direction == 1) {
        cal = -120;
        cal_fix(direction);
          control(10 ,0,0);

      } else {
        cal = 120;
        cal_fix(direction);
        control(10, -250-edit, -value - cal * direction+direction*(45+edit));
      }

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

int movement(int angle, int direction, int red) {
  int motor = 1;
  angle = anglezero(angle);
  int speed = 230 * direction;

  if (angle == 90 or angle == -90) {

    speed = abs(220);

    control(speed * direction - 0 * direction, 10, 10);

    motor = 2;
  } else if (angle == 0 or angle == 180 or angle == 360) {

    motor = 1;
  } else if (angle == 120 or angle == 240) {

    control(10, -speed, -speed);

    motor = 1;
  } else if (angle == 30) {

    control(-speed, speed, 10);

    motor = 3;
  } else if (angle == 330) {

    control(speed, 10, speed);

    motor = 2;
  }

  return motor;
}
int sub=1;
int move_forward(int p, int q,float reduction=1.0,bool bonus=false, int yy=0) {
  int direction = 1;
  if (p < h || q < k) {
    direction = -1;
  }
  int current_angle;
  int change;
  int forw=35;
  if (q == k) {
    current_angle = 90;
    change =(int)( 46);
  } else {
    current_angle = 0;
    change = (forw);
  }
  int use=0;
  int stt=20;
  if (k == -1) { change = stt; }
  if (q==-72){use=1;change=sub*4;direction=1;q=k;}else{sub=abs(p-h);}
  if (abs(q)==100){direction=q/-100;use=1;change=p; current_angle=yy;}

  float displacement = 0;

  speed = 2047;
  float prev_displacement = 0;
  int begin2 = 0;
  int motor = movement(current_angle, direction, 0);
  control(0, 0, 0);
  int begin = millis();
  int theend = millis();
  int begin3 = millis();
  int theend2 = 0;
  int dd = 0;

  counter_A = 0;
    counter_B = 0;
  int red = 0;
  int countM=0;
  int ps=0;

  int nt=15;
  while (true) {

    if ((abs(p - h) == 1) || (abs(q - k) == 1) || use==1) {
      red = 10;
      if ( ps==0){change=((int)(change*reduction));ps=1;}
      if (bonus && ps==0){change=(int) (change/2+8); ps=1;}
    }

       Serial.println("CONTROL ");

        Serial.println(countM);

    theend2 = millis();
    if (current_angle!=90){countM=counter_A;}else{countM=counter_B;}
    if (change==forw && (countM>nt) ){ nt+=15; motorA.motorBrake();
  motorB.motorBrake();
  motorC.motorBrake();
  motorC.motorStop();
  motorB.motorStop();
  motorA.motorStop();
  control(0, 0, 0);
  delay(1000);}
    if (countM >= change) {
      if (change==forw || change==stt){
      motorA.motorBrake();
  motorB.motorBrake();
  motorC.motorBrake();
  motorC.motorStop();
  motorB.motorStop();
  motorA.motorStop();}
  control(0, 0, 0);
  delay(400);
      nt=10;

      if (use==1){break;}
      counter_A -= change;
      counter_B -= change;
      if (change==stt){change= (int)( forw);}

      begin3 = millis();

      if (q == k) {
        h += direction;
      } else {
        k += direction;
      }
      if (h == p && k == q && use==0) {
        dd = 1;
        h = p;
        k = q;
        break;
        begin = millis();
        theend = millis();

      }
    }
    theend = millis();
    if (dd == 1 && (abs(theend - begin) > 450)) {
      h = p;
      k = q;
      break;
    }

    theend = millis();
    float yaw = getYaw();
    if (!isnan(yaw)) {

      if (current_angle == 90) {
        ninety(0, yaw, motor, direction,0);

      } else {

        stabilizeYaw_2(0, yaw, motor, direction, 50,red);
      }
    }
    else{

      }

    int motor = movement(current_angle, direction, red);

    unsigned long startTime;

    int counter = get_pos(0, current_angle);

    if (counter != 1) {

      if (angle_l_to_r(counter) <= 180) {
        robot_yt = y_value[object + corner] - abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
      } else {
        robot_yt = y_value[object + corner] + abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
      }
      if (angle_l_to_r(counter) <= 270 && counter >= 90) {
        robot_xt = x_value[object + corner] + abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
      } else {
        robot_xt = x_value[object + corner] - abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
      }
      Serial.println("har");
      Serial.println(abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle]);

      if (current_angle == 0) {

        t_displacement = (robot_yt);
      } else {
        t_displacement = (robot_xt);
      }

      if (abs(prev_displacement - t_displacement) < 5 && begin2 != 2) {

        Serial.println("prob:   ");

        if (angle_l_to_r(counter) <= 180) {
          robot_y = y_value[object + corner] - abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
        } else {
          robot_y = y_value[object + corner] + abs(std::sin(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
        }
        if (angle_l_to_r(counter) <= 270 && counter >= 90) {
          robot_x = x_value[object + corner] + abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
        } else {
          robot_x = x_value[object + corner] - abs(std::cos(angle_l_to_r(counter) * conv)) * averageDistances[counter - current_angle];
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

  }

  delay(10);
  motorA.motorBrake();
  motorB.motorBrake();
  motorC.motorBrake();
  motorC.motorStop();
  motorB.motorStop();
  motorA.motorStop();
  control(0, 0, 0);
  delay(10);
  begin = millis();
  theend = millis();
   if (abs(current_angle)==90){
    direction*=-1;
   }
  int huh = 2000;
  while (theend - begin < abs(huh)) {
    theend = millis();
    float yaw = getYaw();
    if (!isnan(yaw)) {

      if ((theend - begin < abs(huh - 50))) {
        stabilizeYaw(0, yaw, 1, direction, 40, .2);
      }
    }
  }
  control(0, 0, 0);
  control(0, 0, 0);
  control(0, 0, 0);
  control(0, 0, 0);

  cal = 0;
 if (abs(current_angle)==90 && sub>1){

    }
  if (bonus){ motor = move_forward(change, 100*direction,1,false,current_angle);}
  boff+=1;
  return motor;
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
    return normalizeDegree(ypr[0] * 180 / M_PI)+boff/10;
  }
  return NAN;
}
void stab(int motor, int time) {

  int start222 = millis();
  int now222 = start222;
  while (abs(now222 - start222) < time) {
    now222 = millis();

    float yaw = getYaw();
    if (!isnan(yaw)) {

      stabilizeYaw(0, yaw, motor, 1, 0);
    }
  }
}

void loop() {

  int initial_angle = 0;
  int degrees = 0;

  initial_angle = 0;

  int motor = 1;

     h=2;
    k=-1;

          motor = move_forward(2, 0,1);

          motor = move_forward(1, 0,1);

              motor = move_forward(1, 1);
              motor = move_forward(3, 1);
               motor = move_forward(3, 0);
               motor = move_forward(4, 0);
               motor = move_forward(3, 0);
               motor = move_forward(3, 3);
               motor = move_forward(1, 3);
               motor = move_forward(1, 2);
               motor = move_forward(0, 2);
               motor = move_forward(0, 3);
               motor = move_forward(0, 2);
               motor = move_forward(1, 2);
               motor = move_forward(1, 0);
               motor = move_forward(0, 0);
               motor = move_forward(0, 1);
               motor = move_forward(0, 0);
               motor = move_forward(1, 0);
               motor = move_forward(1, 3);
               motor = move_forward(3, 3);

  while (true) {

    Serial.println("10-second delay task");
    vTaskDelay(10000 / portTICK_PERIOD_MS);
  }
}
