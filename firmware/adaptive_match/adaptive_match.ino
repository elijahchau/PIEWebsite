#include <Wire.h>
#include <Servo.h>
#include <math.h>

// ==========================================
// HARDWARE CONFIGURATION
// ==========================================

// MT6701
const uint8_t MT6701_ADDR = 0x06;
const uint8_t ANGLE_REG_H = 0x03;

// SPARK MAX
const int SPARK_MAX_PIN = 9;
Servo sparkMax;

// Limit switch
const int limitPin = 8;

// LEDs
const int redLED = 13;
const int greenLED = 12;


// ==========================================
// ANGLE SETTINGS
// ==========================================

const float HOME_ANGLE = 250.0;

// Player wins by decreasing the angle
const float PLAYER_WIN_ANGLE = HOME_ANGLE - 50.0;

// Safety boundaries
const float MIN_ANGLE = HOME_ANGLE - 60.0;
const float MAX_ANGLE = HOME_ANGLE + 50.0;

// Encoder tracking
float previousAngle = 0;
float continuousAngle = 0;
bool firstAngleReading = true;


// ==========================================
// HOMING SETTINGS
// ==========================================

const float HOME_OUTPUT = 0.2;
const float HOME_TOLERANCE = 2.0;

const unsigned long HOME_TIMEOUT = 10000;

bool homingComplete = false;


// ==========================================
// MATCH SETTINGS
// ==========================================

// Countdown before match
const unsigned long MATCH_START_DELAY = 3000;

// Motor output limits
// Positive output drives toward the robot's side.
// Verify direction with the mechanism unloaded.

const float FIGHT_START_OUTPUT = 0.2;
const float FIGHT_MAX_OUTPUT = 0.5;

// Resistance pattern
const unsigned long CYCLE_DURATION = 2000;

// Initially, motor fights for 1.1 seconds
const unsigned long DRIVE_START_TIME = 1100;

// Eventually, motor fights for 1.5 seconds
const unsigned long DRIVE_MAX_TIME = 2000;

// Difficulty reaches maximum after 20 seconds
const unsigned long DIFFICULTY_RAMP_TIME = 20000;


// ==========================================
// MATCH STATES
// ==========================================

enum MatchState {
  WAITING,
  PLAYING,
  PLAYER_WON,
  FAULT
};

MatchState matchState = WAITING;

unsigned long matchStartTime = 0;


// ==========================================
// TIMING
// ==========================================

const unsigned long SAMPLE_INTERVAL = 20;

unsigned long lastSampleTime = 0;
unsigned long lastPrintTime = 0;


// ==========================================
// MOTOR CONTROL
// ==========================================

float motorOutput = 0;


// ==========================================
// ENCODER FUNCTIONS
// ==========================================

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

  // Detect encoder wraparound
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


// ==========================================
// MOTOR FUNCTIONS
// ==========================================

void setMotorOutput(float output) {

  output = constrain(output, -1.0, 1.0);

  int pwm = 1500 + (int)(output * 500);

  sparkMax.writeMicroseconds(pwm);

  motorOutput = output;
}


void stopMotor() {

  setMotorOutput(0);
}


// ==========================================
// SAFETY FUNCTIONS
// ==========================================

void enterFault(const char* message) {

  stopMotor();

  matchState = FAULT;

  digitalWrite(redLED, HIGH);
  digitalWrite(greenLED, LOW);

  Serial.println(message);
}


// ==========================================
// HOMING
// ==========================================

bool returnToHome() {

  unsigned long startTime = millis();

  Serial.println("Returning to HOME...");

  while (millis() - startTime < HOME_TIMEOUT) {

    float angle = readMT6701Angle();

    if (angle < 0) {
      stopMotor();
      Serial.println("ANGLE SENSOR ERROR");
      return false;
    }

    float error = angle - HOME_ANGLE;

    // Find shortest angular distance
    if (error > 180.0) {
      error -= 360.0;
    }
    else if (error < -180.0) {
      error += 360.0;
    }

    Serial.print("Homing angle: ");
    Serial.println(angle);

    // Home reached
    if (fabs(error) <= HOME_TOLERANCE) {

      stopMotor();

      Serial.println("HOME POSITION REACHED!");

      return true;
    }

    // Correct toward HOME
    if (error > 0) {
      setMotorOutput(-HOME_OUTPUT);
    }
    else {
      setMotorOutput(HOME_OUTPUT);
    }

    delay(20);
  }

  stopMotor();

  Serial.println("HOMING TIMEOUT");

  return false;
}


// ==========================================
// MATCH CONTROL
// ==========================================

float calculateDifficulty(float elapsedSeconds) {

  float progress =
    constrain(
      elapsedSeconds / (DIFFICULTY_RAMP_TIME / 1000.0),
      0.0,
      1.0
    );

  return FIGHT_START_OUTPUT +
    progress * (FIGHT_MAX_OUTPUT - FIGHT_START_OUTPUT);
}


unsigned long calculateDriveDuration(float elapsedSeconds) {

  float progress =
    constrain(
      elapsedSeconds / (DIFFICULTY_RAMP_TIME / 1000.0),
      0.0,
      1.0
    );

  return DRIVE_START_TIME +
    (unsigned long)(
      progress * (DRIVE_MAX_TIME - DRIVE_START_TIME)
    );
}


void runMatch(float angle) {

  unsigned long currentTime = millis();

  // Start countdown
  if (matchState == WAITING) {

    unsigned long elapsed =
      currentTime - matchStartTime;

    if (elapsed < MATCH_START_DELAY) {

      stopMotor();

      digitalWrite(redLED, HIGH);
      digitalWrite(greenLED, LOW);

      return;
    }

    matchStartTime = currentTime;

    matchState = PLAYING;

    digitalWrite(redLED, LOW);
    digitalWrite(greenLED, HIGH);

    Serial.println("MATCH STARTED!");

    return;
  }


  // Check player victory
  if (angle <= PLAYER_WIN_ANGLE) {

    stopMotor();

    matchState = PLAYER_WON;

    digitalWrite(greenLED, HIGH);
    digitalWrite(redLED, LOW);

    Serial.println("======================");
    Serial.println("      PLAYER WINS!");
    Serial.println("======================");

    return;
  }


  // Match has finished
  if (matchState != PLAYING) {
    stopMotor();
    return;
  }


  // Calculate elapsed match time
  float elapsedSeconds =
    (currentTime - matchStartTime) / 1000.0;


  // Calculate increasing motor strength
  float fightStrength =
    calculateDifficulty(elapsedSeconds);


  // Calculate how long motor fights each cycle
  unsigned long driveDuration =
    calculateDriveDuration(elapsedSeconds);


  // Determine position within resistance cycle
  unsigned long cyclePosition =
    (currentTime - matchStartTime) % CYCLE_DURATION;


  // Alternate between fighting and giving ground
  if (cyclePosition < driveDuration) {

    // Robot actively fights the player
    setMotorOutput(fightStrength);

  }
  else {

    // Robot temporarily gives ground
    stopMotor();

  }


  // Debug output
  if (currentTime - lastPrintTime >= 200) {

    lastPrintTime = currentTime;

    Serial.print("Angle: ");
    Serial.print(angle, 2);

    Serial.print(" | Strength: ");
    Serial.print(fightStrength * 100, 1);
    Serial.print("%");

    Serial.print(" | Drive: ");
    Serial.print(driveDuration);
    Serial.print(" ms");

    Serial.print(" | Motor: ");

    if (motorOutput > 0) {
      Serial.println("FIGHTING");
    }
    else {
      Serial.println("GIVING GROUND");
    }
  }
}


// ==========================================
// SETUP
// ==========================================

void setup() {

  Serial.begin(115200);

  Wire.begin();

  pinMode(limitPin, INPUT_PULLUP);

  pinMode(redLED, OUTPUT);
  pinMode(greenLED, OUTPUT);

  digitalWrite(redLED, HIGH);
  digitalWrite(greenLED, LOW);

  sparkMax.attach(SPARK_MAX_PIN, 1000, 2000);

  stopMotor();

  delay(1000);

  // Home motor
  homingComplete = returnToHome();

  if (!homingComplete) {

    enterFault("HOMING FAILED");

    return;
  }

  // Initialize encoder tracking at home
  firstAngleReading = true;

  float angle = readContinuousAngle();

  if (angle < 0) {

    enterFault("ENCODER INITIALIZATION FAILED");

    return;
  }

  Serial.println("======================");
  Serial.println("ROBOT ARM WRESTLING");
  Serial.println("======================");

  Serial.println("Get ready!");

  matchStartTime = millis();

  lastSampleTime = millis();
  lastPrintTime = millis();

}


// ==========================================
// MAIN LOOP
// ==========================================

void loop() {

  // Stop permanently after a fault or victory
  if (matchState == FAULT ||
      matchState == PLAYER_WON) {

    stopMotor();

    return;
  }


  // Sample encoder at 50 Hz
  if (millis() - lastSampleTime < SAMPLE_INTERVAL) {
    return;
  }

  lastSampleTime = millis();


  // Check limit switch
  if (digitalRead(limitPin) == LOW) {

    enterFault("LIMIT SWITCH TRIGGERED");

    return;
  }


  // Read encoder
  float angle = readContinuousAngle();

  if (angle < 0) {

    enterFault("ENCODER ERROR");

    return;
  }


  // Check mechanical safety boundaries
  if (continuousAngle < MIN_ANGLE ||
      continuousAngle > MAX_ANGLE) {

    enterFault("ANGLE SAFETY LIMIT EXCEEDED");

    return;
  }


  // Run match
  runMatch(continuousAngle);

}
