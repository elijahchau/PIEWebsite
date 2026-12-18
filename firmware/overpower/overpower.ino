// AwRM - overpower version
// Homes the arm, then always pushes a bit harder than the player.
// The harder the strain gauge says they push, the harder the motor pushes back.

#include <Wire.h>
#include <Servo.h>
#include <HX711.h>

// MT6701 encoder
const uint8_t MT6701_ADDR = 0x06;
const uint8_t ANGLE_REG_H = 0x03;

// pins
const int SPARK_MAX_PIN = 9;
const int limitPin = 8;
const int HX711_DT_PIN = 6;
const int HX711_SCK_PIN = 7;
const int redLED = 13;
const int greenLED = 12;

Servo sparkMax;
HX711 straingauge;

const unsigned long SAMPLE_INTERVAL = 20;  // 50 Hz

// motor
const float MAX_MOTOR_OUTPUT = 1;
const int MAX_PWM_SWING = 200;   // full output = 1700 us, not 2000. don't want to go higher
const float RAMP_RATE = 5;       // max change in output per second (0 to full in 0.2 s)
const float MIN_PUSH = 0.3;      // always push at least this much so the arm holds
const float OVERPOWER_MARGIN = 0.2;  // how much harder than the player we push

// strain gauge
// FORCE_SIGN: push the handle the way a player would (toward 200 deg) and watch serial.
// if the force goes negative, flip this to -1
const int FORCE_SIGN = 1;
const float FORCE_FULL_SCALE = 50000.0;    // counts for a really hard push. tune this!
const int FORCE_AVG = 3;                   // ~0.3 s of readings at 10 Hz
const unsigned long FORCE_STALE_MS = 500;  // no new reading for this long = sensor is gone

// angles (degrees)
const float HOME_ANGLE = 250;  // typical 250
const float ANGLE_LIMIT = 40;  // stop if we go further than this from home
float previousAngle = 0;
float continuousAngle = 0;
bool firstAngleReading = true;

// homing
const float HOME_TOLERANCE = 2.0;
const float HOME_OUTPUT = 0.25;
const unsigned long HOME_TIMEOUT = 10000;
bool homingComplete = false;

unsigned long lastSampleTime = 0;
unsigned long lastRampTime = 0;

// force stuff (raw HX711 counts after tare, + = player pushing)
bool hx711Found = false;
long force = 0;
long forceDelta = 0;
long forceBuf[FORCE_AVG] = {0};
int forceIdx = 0;
int forceCount = 0;
float forceAvg = 0;
unsigned long lastForceTime = 0;

float motorOutput = 0;
float targetOutput = 0;


float readMT6701Angle() {
  Wire.beginTransmission(MT6701_ADDR);
  Wire.write(ANGLE_REG_H);
  if (Wire.endTransmission(false) != 0) return -1.0;

  if (Wire.requestFrom(MT6701_ADDR, (uint8_t)2) != 2) return -1.0;

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  // 14 bit angle: 8 bits from the first byte, top 6 bits of the second
  uint16_t rawAngle = ((uint16_t)highByte << 6) | (lowByte >> 2);
  return rawAngle * 360.0 / 16384.0;
}

float readContinuousAngle() {
  float angle = readMT6701Angle();
  if (angle < 0) return -1.0;

  if (firstAngleReading) {
    previousAngle = angle;
    continuousAngle = angle;
    firstAngleReading = false;
    return continuousAngle;
  }

  // if it jumped more than 180 it wrapped past 0/360
  float diff = angle - previousAngle;
  if (diff > 180.0) diff -= 360.0;
  else if (diff < -180.0) diff += 360.0;

  continuousAngle += diff;
  previousAngle = angle;
  return continuousAngle;
}

// only call this when is_ready() is true, otherwise read() sits and waits
void updateForce() {
  long f = FORCE_SIGN * (straingauge.read() - straingauge.get_offset());  // subtract the tare

  forceDelta = (forceCount == 0) ? 0 : f - force;
  force = f;

  // short rolling average so one noisy reading doesn't jerk the motor
  forceBuf[forceIdx] = f;
  forceIdx = (forceIdx + 1) % FORCE_AVG;
  if (forceCount < FORCE_AVG) forceCount++;

  long sum = 0;
  for (int i = 0; i < forceCount; i++) sum += forceBuf[i];
  forceAvg = (float)sum / forceCount;

  lastForceTime = millis();
}

// true if we have a recent reading we can trust
bool forceOK() {
  return hx711Found && forceCount > 0 && millis() - lastForceTime < FORCE_STALE_MS;
}

// 0 = not pushing, 1 = pushing as hard as FORCE_FULL_SCALE (or more)
float playerEffort() {
  return constrain(forceAvg / FORCE_FULL_SCALE, 0.0, 1.0);
}

// move current toward target but never by more than maxStep
float slewTo(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

void printMotorBar(int percent) {
  const int BAR_WIDTH = 20;
  int filled = constrain(abs(percent), 0, 100) * BAR_WIDTH / 100;

  Serial.print("Motor: ");
  Serial.print(percent);
  Serial.print("% [");
  for (int i = 0; i < BAR_WIDTH; i++) {
    Serial.print(i < filled ? "#" : "-");
  }
  Serial.print("]");
}

void returnToHome() {
  unsigned long startTime = millis();
  Serial.println("Returning motor to HOME position...");

  while (millis() - startTime < HOME_TIMEOUT) {
    float angle = readMT6701Angle();

    if (angle < 0) {
      sparkMax.writeMicroseconds(1500);
      Serial.println("Angle sensor error!");
      delay(100);
      continue;
    }

    // shortest way around
    float error = angle - HOME_ANGLE;
    if (error > 180.0) error -= 360.0;
    else if (error < -180.0) error += 360.0;

    Serial.print("Homing angle: ");
    Serial.print(angle);
    Serial.print("  error: ");
    Serial.println(error);

    if (abs(error) <= HOME_TOLERANCE) {
      sparkMax.writeMicroseconds(1500);
      Serial.println("HOME POSITION REACHED!");
      homingComplete = true;
      delay(5000);  // gives the player time to grab on
      return;
    }

    int swing = (int)(HOME_OUTPUT / MAX_MOTOR_OUTPUT * 500);
    if (error > 0) sparkMax.writeMicroseconds(1500 - swing);  // too high, go down
    else           sparkMax.writeMicroseconds(1500 + swing);  // too low, go up

    delay(50);
  }

  sparkMax.writeMicroseconds(1500);
  Serial.println("HOMING TIMEOUT - MOTOR STOPPED");
}

// stop the motor, red light on, and hang here until reset
void stopForever(const char *why) {
  sparkMax.writeMicroseconds(1500);
  digitalWrite(greenLED, LOW);
  digitalWrite(redLED, HIGH);
  Serial.println(why);
  while (1);
}

void setup() {
  Serial.begin(115200);
  Wire.begin();

  straingauge.begin(HX711_DT_PIN, HX711_SCK_PIN);
  pinMode(limitPin, INPUT_PULLUP);
  pinMode(redLED, OUTPUT);
  pinMode(greenLED, OUTPUT);
  digitalWrite(redLED, HIGH);
  digitalWrite(greenLED, LOW);

  sparkMax.attach(SPARK_MAX_PIN, 1000, 2000);
  sparkMax.writeMicroseconds(1500);

  delay(1000);

  // tare = average a few readings with nobody touching the arm and call that zero
  if (straingauge.is_ready()) {
    Serial.println("HX711 connected!");
    straingauge.tare();
    hx711Found = true;
  } else {
    Serial.println("HX711 not detected! pushing at full output instead");
  }

  Serial.println("Angle | Force | Effort | Target | Motor");

  returnToHome();
  digitalWrite(redLED, LOW);
  digitalWrite(greenLED, LOW);

  lastSampleTime = millis();
  lastRampTime = millis();
}

void loop() {
  if (digitalRead(limitPin) == LOW) {
    stopForever("Limit switch triggered");
  }

  if (millis() - lastSampleTime < SAMPLE_INTERVAL) return;
  lastSampleTime += SAMPLE_INTERVAL;

  float angle = readContinuousAngle();

  // HX711 is slower than this loop, so most passes there's no new reading
  if (hx711Found && straingauge.is_ready()) updateForce();

  // how hard do we want to push?
  if (forceOK()) {
    // whatever the player is doing, plus a bit
    targetOutput = constrain(playerEffort() + OVERPOWER_MARGIN, MIN_PUSH, MAX_MOTOR_OUTPUT);
  } else {
    // no strain gauge, just push as hard as we're allowed (the old behaviour)
    targetOutput = MAX_MOTOR_OUTPUT;
  }

  // don't jump straight to the target, ramp toward it
  unsigned long now = millis();
  if (angle >= 0) {
    motorOutput = slewTo(motorOutput, targetOutput, RAMP_RATE * (now - lastRampTime) / 1000.0);
  }
  lastRampTime = now;

  if (angle < 0) {
    // bad encoder read, don't drive blind. try again next loop
    motorOutput = 0;
    sparkMax.writeMicroseconds(1500);
  } else if (continuousAngle < HOME_ANGLE - ANGLE_LIMIT ||
             continuousAngle > HOME_ANGLE + ANGLE_LIMIT) {
    stopForever("Angle out of range");
  } else {
    int pwm = 1500 + (int)(motorOutput / MAX_MOTOR_OUTPUT * MAX_PWM_SWING);
    sparkMax.writeMicroseconds(pwm);
  }

  // everything on one line
  Serial.print("Angle: ");
  if (angle >= 0) {
    Serial.print(angle, 2);
    Serial.print(" deg");
  } else {
    Serial.print("ERROR");
  }

  Serial.print(" | Force: ");
  if (forceOK()) {
    Serial.print(forceAvg, 0);
    Serial.print(" (delta ");
    Serial.print(forceDelta);
    Serial.print(") | Effort: ");
    Serial.print(playerEffort() * 100, 0);
    Serial.print("%");
  } else {
    Serial.print("N/A");
  }

  Serial.print(" | Target: ");
  Serial.print(targetOutput * 100, 0);
  Serial.print("% | ");
  printMotorBar((int)(motorOutput * 100));
  Serial.println();
}
