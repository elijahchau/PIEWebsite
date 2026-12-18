#include <Wire.h>
#include <Servo.h>
#include <HX711.h>

// MT6701
const uint8_t MT6701_ADDR = 0x06;
const uint8_t ANGLE_REG_H = 0x03;

// SPARK MAX
const int SPARK_MAX_PIN = 9;

const int limitPin = 8;

// HX711
const int HX711_DT_PIN = 6;
const int HX711_SCK_PIN = 7;

// LEDs
const int redLED = 13;
const int greenLED = 12;

Servo sparkMax;
HX711 straingauge;

const unsigned long SAMPLE_INTERVAL = 20; // 50 Hz
const int AVG_WINDOW = 10;                 // 1 second

// Motor settings
const float MAX_MOTOR_OUTPUT = 1;
const float RAMP_RATE = 5;

// Force settings
const float FORCE_SCALE = 50000.0;
const float SUDDEN_CHANGE_THRESHOLD = 10000.0;
const float DELTA_FORCE_PERCENT_THRESHOLD = 10.0;

// Angle settings
const float HOME_ANGLE = 250; // degrees //typical 250
float previousAngle = 0;
float continuousAngle = 0;
bool firstAngleReading = true;

// Home positioning
const float HOME_TOLERANCE = 2.0;
const float HOME_OUTPUT = 0.25;
const unsigned long HOME_TIMEOUT = 10000;
bool homingComplete = false;

// Recovery settings
const float RECOVERY_OUTPUT = 2.0;
bool recoveryMode = false;

// Timing
unsigned long lastSampleTime = 0;
unsigned long lastRampTime = 0;

// Force calculations
long previousForce = 0;
bool firstForceReading = true;

long forceSamples[AVG_WINDOW] = {0};
int sampleIndex = 0;
int sampleCount = 0;

float movingAverage = 0;
float deltaForcePercent = 0;
long deltaForceADC = 0;

// Motor output
float rampOutput = 0;
float motorOutput = 0;

float readMT6701Angle() {
  Wire.beginTransmission(MT6701_ADDR);
  Wire.write(ANGLE_REG_H);

  if (Wire.endTransmission(false) != 0) {
    return -1.0;
  }

  uint8_t received = Wire.requestFrom(
    MT6701_ADDR, (uint8_t)2
  );

  if (received != 2) {
    return -1.0;
  }

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  uint16_t rawAngle =
    ((uint16_t)highByte << 6) | (lowByte >> 2);

  return rawAngle * 360.0 / 16384.0;
}

float readContinuousAngle() {

  float angle = readMT6701Angle();

  if (angle < 0) {
    return -1.0;
  }

  if (firstAngleReading) {

    previousAngle = angle;
    continuousAngle = angle;

    firstAngleReading = false;

    return continuousAngle;
  }

  float difference = angle - previousAngle;

  // Detect wraparound
  if (difference > 180.0) {
    difference -= 360.0;
  }
  else if (difference < -180.0) {
    difference += 360.0;
  }

  continuousAngle += difference;

  previousAngle = angle;

  return continuousAngle;
}

void printMotorBar(int output) {

  const int BAR_WIDTH = 20;

  int magnitude = constrain(abs(output), 0, 100);
  int filled = magnitude * BAR_WIDTH / 100;

  Serial.print("Motor Output: ");
  Serial.print(output);
  Serial.print("% [");

  for (int i = 0; i < BAR_WIDTH; i++) {
    if (i < filled) {
      Serial.print("#");
    } else {
      Serial.print("-");
    }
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

    float error = angle - HOME_ANGLE;

    // Normalize error to [-180, 180] for shortest path
    if (error > 180.0) {
      error -= 360.0;
    } else if (error < -180.0) {
      error += 360.0;
    }
    Serial.print("Error: ");
    Serial.println(error);

    Serial.print("Homing Angle: ");
    Serial.println(angle);

    // Stop when within home tolerance
    if (abs(error) <= HOME_TOLERANCE) {
      sparkMax.writeMicroseconds(1500);
      Serial.println("HOME POSITION REACHED!");
      homingComplete = true;
      delay(5000);
      return;
    }

    int pwm;

    if (error > 0) {
      // Angle too high: decrease angle
      pwm = 1500 - (int)(HOME_OUTPUT / MAX_MOTOR_OUTPUT * 500);
    }
    else {
      // Angle too low: increase angle
      pwm = 1500 + (int)(HOME_OUTPUT / MAX_MOTOR_OUTPUT * 500);
    }

    sparkMax.writeMicroseconds(pwm);

    delay(50);
  }

  // Timeout safety stop
  sparkMax.writeMicroseconds(1500);
  Serial.println("HOMING TIMEOUT - MOTOR STOPPED");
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

  if (straingauge.is_ready()) {
    Serial.println("HX711 connected!");
    straingauge.tare();
  } else {
    Serial.println("HX711 not detected!");
  }

  Serial.println(
    "Angle | Force (ADC) | Delta Force (%) | "
    "1s Avg (ADC) | Motor Output"
  );

  // Return motor to home position on startup
  returnToHome();
  digitalWrite(redLED, LOW);
  digitalWrite(greenLED, LOW);

  lastSampleTime = millis();
  lastRampTime = millis();
}

void loop() {
  if (digitalRead(limitPin) == LOW) {
    Serial.println("Limit switch triggered");
    sparkMax.writeMicroseconds(1500);
    digitalWrite(greenLED, LOW);
    digitalWrite(redLED, HIGH);
    while (1);
  }

  if (millis() - lastSampleTime >= SAMPLE_INTERVAL) {

    lastSampleTime += SAMPLE_INTERVAL;

    // Read MT6701
    float angle = readContinuousAngle();

    // Read HX711
    long forceRaw = 0;
    bool forceReady = straingauge.is_ready();

    // Gradually increase motor output
    unsigned long currentTime = millis();

    if (angle >= 0) {

      float elapsedSeconds =
        (currentTime - lastRampTime) / 1000.0;

      rampOutput += RAMP_RATE * elapsedSeconds;

      rampOutput = constrain(
        rampOutput, 0, MAX_MOTOR_OUTPUT
      );
    }

    lastRampTime = currentTime;

    motorOutput = rampOutput;

    // Motor control and limit recovery

    if (angle < 0) {

      // Sensor error or force sensor unavailable
      motorOutput = 0;
      sparkMax.writeMicroseconds(1500);

    }
    else {

      // Check whether motor has exceeded limits
      if (
        continuousAngle < HOME_ANGLE - 40 ||
        continuousAngle > HOME_ANGLE + 40
      ) {
        sparkMax.writeMicroseconds(1500);
        digitalWrite(greenLED, LOW);
        digitalWrite(redLED, HIGH);
        while (1);
      }
      else {
        int pwm = 1500 +
          (int)(motorOutput / MAX_MOTOR_OUTPUT * 200);

        sparkMax.writeMicroseconds(pwm);
      }
    }

    // Print everything on ONE line
    Serial.print("Angle: ");

    if (angle >= 0) {
      Serial.print(angle, 2);
      Serial.print(" deg");
    } else {
      Serial.print("ERROR");
    }

    Serial.print(" | Force: ");

    if (forceReady) {
      Serial.print(forceRaw);
      Serial.print(" ADC");
    } else {
      Serial.print("NOT READY");
    }

    Serial.print(" | Delta Force: ");

    if (forceReady) {
      Serial.print(deltaForcePercent, 2);
      Serial.print("%");
    } else {
      Serial.print("N/A");
    }

    Serial.print(" | Delta ADC: ");
    if (forceReady) {
      Serial.print(deltaForceADC);
    } else {
      Serial.print("N/A");
    }

    Serial.print(" | 1s Avg: ");

    if (forceReady) {
      Serial.print(movingAverage, 2);
      Serial.print(" ADC");
    } else {
      Serial.print("N/A");
    }

    Serial.print(" | Ramp: ");
    Serial.print(rampOutput, 1);
    Serial.print("%");

    Serial.print(" | ");

    printMotorBar((int)motorOutput);

    Serial.println();
  }
}
