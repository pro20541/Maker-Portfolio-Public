#include <Arduino.h>
#include <Wire.h>
#include "MPU9250.h"
#include "WiFiS3.h"

char ssid[] = "";
char pass[] = "";
WiFiServer server(80);

IPAddress local_IP(192, 168, 4, 1);
IPAddress gateway(192, 168, 4, 1);
IPAddress subnet(255, 255, 255, 0);

bool isMoving = false;
float heading0 = 0.0f;
float currentHdg = 0.0f;
float currentErr = 0.0f;
float currentVelocityMS = 0.0f;
float smoothedVelocity = 0.0f;

#ifndef STAIR_MODE
#define STAIR_MODE 0
#endif
const float FIXED_VOLTS = 9.0f;
const unsigned long RUN_LIMIT_MS = 10000;
unsigned long startedAt, lastHeadingAt, lastTickAt;
bool haveHeading = false;
const uint8_t ENCODER_A   = 3;
const uint8_t ENCODER_B   = 4;
const uint8_t PWM_PIN_LEFT=5, PWM_PIN_RIGHT=6, DIR_LEFT=7, DIR_RIGHT=8;

const float TARGET_VELOCITY_MS = 0.32f;
const float WHEEL_DIAMETER     = 0.1778f;
const float ENCODER_PPR        = 134.4f;
const float VEL_KP             = 1.2f;

const float BATTERY_TOTAL_VOLTS = 24.0f;
const float MOTOR_SAFETY_LIMIT  = 12.0f;

volatile long encoderTicks = 0;
long prevTicks = 0;
unsigned long lastVelTime = 0;

float dynamicBaseVolts = 9.0f;
const float MAX_BASE_VOLTS = MOTOR_SAFETY_LIMIT;
const float CONSTANT_ADJ_VOLTS = 7.0f;
const float HEADING_DEADBAND_DEG = 1.0f;

MPU9250 mpu;

void countEncoder() {
  if (digitalRead(ENCODER_B) == HIGH) encoderTicks++;
  else encoderTicks--;
}

static inline float wrap360(float deg) {
  while (deg < 0.0f) deg += 360.0f;
  while (deg >= 360.0f) deg -= 360.0f;
  return deg;
}

static inline float angleErrorDeg(float target, float current) {
  float e = target - current;
  while (e > 180.0f) e -= 360.0f;
  while (e <= -180.0f) e += 360.0f;
  return e;
}

static inline uint8_t voltsToDuty(float volts) {
  float safeVolts = constrain(volts, 0.0f, MOTOR_SAFETY_LIMIT);
  return (uint8_t)((safeVolts / BATTERY_TOTAL_VOLTS) * 255.0f);
}

void setMotorSigned(int side, float signedVolts) {
  bool forward = (signedVolts >= 0.0f);
  float magV = fabs(signedVolts);
  if (side == 0) {
    digitalWrite(DIR_LEFT, forward ? HIGH : LOW);
    analogWrite(PWM_PIN_LEFT, voltsToDuty(magV));
  } else {
    digitalWrite(DIR_RIGHT, forward ? HIGH : LOW);
    analogWrite(PWM_PIN_RIGHT, voltsToDuty(magV));
  }
}

void setup() {
  Serial.begin(115200);

  pinMode(PWM_PIN_LEFT, OUTPUT); pinMode(PWM_PIN_RIGHT, OUTPUT);
  pinMode(DIR_LEFT, OUTPUT); pinMode(DIR_RIGHT, OUTPUT);

  setMotorSigned(0, 0);
  setMotorSigned(1, 0);
  if (!STAIR_MODE) {
    pinMode(ENCODER_A, INPUT_PULLUP);
    pinMode(ENCODER_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_A), countEncoder, RISING);
    Wire.begin();
    Wire.setClock(400000UL);
    if (!mpu.setup(0x68)) {
      Serial.println("MPU9250 not ready");
      while (true) delay(100);
    }
  }
  if (!ssid[0] || strlen(pass) < 8) {
    Serial.println("Set local Wi-Fi credentials before running");
    while (true) delay(100);
  }

  WiFi.config(local_IP, gateway, subnet);
  WiFi.beginAP(ssid, pass);
  server.begin();

  Serial.println("System Booted.");
}
void stopDrive() {
  isMoving = false;
  setMotorSigned(0, 0);
  setMotorSigned(1, 0);
}

void loop() {
  unsigned long now = millis();
  if (!STAIR_MODE && mpu.update() && isfinite(mpu.getYaw())) {
    currentHdg = wrap360(mpu.getYaw());
    currentErr = angleErrorDeg(heading0, currentHdg);
    lastHeadingAt = now;
    haveHeading = true;
  }

  if (!STAIR_MODE && now - lastVelTime >= 100) {
    long ticks = encoderTicks;
    float dt = (now - lastVelTime) * .001f;
    if (ticks != prevTicks) lastTickAt = now;
    float rawVel = fabs((ticks - prevTicks) / ENCODER_PPR * PI * WHEEL_DIAMETER / dt);
    smoothedVelocity = smoothedVelocity * 0.7f + rawVel * 0.3f;
    currentVelocityMS = smoothedVelocity;
    if (isMoving) {
      float velError = TARGET_VELOCITY_MS - currentVelocityMS;
      dynamicBaseVolts += velError * VEL_KP * dt;
      dynamicBaseVolts = constrain(dynamicBaseVolts, 0.0f, MAX_BASE_VOLTS);
    }
    prevTicks = ticks;
    lastVelTime = now;
  }

  bool ready = STAIR_MODE || (haveHeading && now - lastHeadingAt < 300);
  if (isMoving && (!ready || now - startedAt >= RUN_LIMIT_MS ||
      (!STAIR_MODE && now - lastTickAt > 750))) stopDrive();

  WiFiClient client = server.available();
  if (client) {
    client.setTimeout(30);
    String request = client.readStringUntil('\r');
    if (request.startsWith("GET /START ") && !isMoving && ready) {
      heading0 = currentHdg;
      currentErr = 0;
      dynamicBaseVolts = FIXED_VOLTS;
      startedAt = lastTickAt = now;
      isMoving = true;
    }
    if (request.startsWith("GET /STOP ")) stopDrive();

    client.println("HTTP/1.1 200 OK\nContent-type:text/html\n");
    client.print("<html><head><meta name='viewport' content='width=device-width, initial-scale=1'>");
    client.print("<style>body{background:#0f172a;color:#f8fafc;font-family:sans-serif;text-align:center;padding:20px;} .card{background:#1e293b;border-radius:16px;padding:20px;margin-bottom:16px;border:1px solid #334155;max-width:400px;margin:auto;} .val{font-size:2em;font-weight:bold;color:#10b981;}</style></head><body>");
    client.print("<div class='card'><h2>Interrupt Drive</h2><a href='/START' style='color:#10b981;text-decoration:none;font-size:1.5em;'>START</a> | <a href='/STOP' style='color:#f43f5e;text-decoration:none;font-size:1.5em;'>STOP</a></div>");
    client.print("<div class='card'><h3>Heading</h3><p class='val'>" + String(currentHdg, 1) + "&deg;</p><p>Error: " + String(currentErr, 1) + "&deg;</p></div>");
    client.print("<div class='card'><h3>Speed</h3><p class='val'>" + String(currentVelocityMS, 2) + " m/s</p></div></body></html>");
    client.stop();
  }

  if (isMoving && STAIR_MODE) {
    setMotorSigned(0, FIXED_VOLTS);
    setMotorSigned(1, FIXED_VOLTS);
  } else if (isMoving) {
    static unsigned long nextTick = 0;
    if ((long)(millis() - nextTick) >= 0) {
      nextTick = millis() + 20;
      float adj = 0.0f;
      if (fabs(currentErr) > HEADING_DEADBAND_DEG) {
        adj = (currentErr > 0) ? CONSTANT_ADJ_VOLTS : -CONSTANT_ADJ_VOLTS;
      }
      setMotorSigned(0, dynamicBaseVolts + adj);
      setMotorSigned(1, dynamicBaseVolts - adj);
    }
  }
}
