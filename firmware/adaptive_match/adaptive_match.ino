// AwRM - adaptive match
// The version the player can actually win. The robot reads how hard the player
// is pushing (strain gauge + HX711) and pushes back with a fraction of that.
// The fraction grows over the first 20 s, so the match gets harder the longer
// it goes. Push it 50 deg past home and you win.

#include <Wire.h>
#include <Servo.h>
#include <HX711.h>
#include <math.h>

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

// angles (degrees)
const float HOME_ANGLE = 250.0;
const float PLAYER_WIN_ANGLE = HOME_ANGLE - 50.0;  // player wins by pushing the angle down
const float MIN_ANGLE = HOME_ANGLE - 60.0;         // safety limits
const float MAX_ANGLE = HOME_ANGLE + 50.0;

float previousAngle = 0;
float continuousAngle = 0;
bool firstAngleReading = true;

// homing
const float HOME_OUTPUT = 0.2;
const float HOME_TOLERANCE = 2.0;
const unsigned long HOME_TIMEOUT = 10000;
bool homingComplete = false;

// match settings
// positive output pushes against the player (angle goes up)
// (check the direction with nothing attached before you trust it!)
const unsigned long MATCH_START_DELAY = 3000;  // countdown

const float FIGHT_START_OUTPUT = 0.2;  // never push less than this while fighting
const float FIGHT_MAX_OUTPUT = 0.5;    // ...or more than this

// how much of the player's effort we push back with.
// starts under 1 so the player gains ground, ends at 1 = stalemate
const float MATCH_START_RATIO = 0.6;
const float MATCH_MAX_RATIO = 1.0;

const unsigned long CYCLE_DURATION = 2000;        // one push/rest cycle
const unsigned long DRIVE_START_TIME = 1100;      // pushes 1.1 s of each cycle at the start
const unsigned long DRIVE_MAX_TIME = 2000;        // ...and the full 2 s by the end of the ramp
const unsigned long DIFFICULTY_RAMP_TIME = 20000; // hits max difficulty after 20 s

// gearbox protection
const float OUTPUT_SLEW = 2.0;  // max change in output per second (0 to 0.5 in 0.25 s)
const long SUDDEN_CHANGE_THRESHOLD = 10000;    // force jump (counts) in one reading = a yank
const unsigned long SPIKE_BACKOFF_MS = 300;    // ease off this long after a yank

// strain gauge
// FORCE_SIGN: push the handle the way a player would (toward 200 deg) and watch serial.
// if the force goes negative, flip this to -1
const int FORCE_SIGN = 1;
const float FORCE_FULL_SCALE = 50000.0;    // counts for a really hard push. tune this!
const int FORCE_AVG = 3;                   // ~0.3 s of readings at 10 Hz
const unsigned long FORCE_STALE_MS = 500;  // no new reading for this long = sensor is gone

enum MatchState { WAITING, PLAYING, PLAYER_WON, FAULT };
MatchState matchState = WAITING;
unsigned long matchStartTime = 0;

const unsigned long SAMPLE_INTERVAL = 20;  // 50 Hz
unsigned long lastSampleTime = 0;
unsigned long lastPrintTime = 0;

float motorOutput = 0;
float targetOutput = 0;
unsigned long backoffUntil = 0;

// force stuff (raw HX711 counts after tare, + = player pushing)
bool hx711Found = false;
long force = 0;
long forceDelta = 0;
long forceBuf[FORCE_AVG] = {0};
int forceIdx = 0;
int forceCount = 0;
float forceAvg = 0;
unsigned long lastForceTime = 0;


float readMT6701Angle() {
  Wire.beginTransmission(MT6701_ADDR);
  Wire.write(ANGLE_REG_H);
  if (Wire.endTransmission(false) != 0) return -1.0;

  if (Wire.requestFrom(MT6701_ADDR, (uint8_t)2) != 2) return -1.0;

  uint8_t highByte = Wire.read();
  uint8_t lowByte = Wire.read();

  // 14 bit angle: all of the first byte + top 6 bits of the second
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

  // a jump of more than 180 means it wrapped around 0/360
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

// -1 to 1  ->  1000 to 2000 us
void setMotorOutput(float output) {
  output = constrain(output, -1.0, 1.0);
  sparkMax.writeMicroseconds(1500 + (int)(output * 500));
  motorOutput = output;
}

// straight to neutral, no ramp. used for wins, faults and homing
void stopMotor() {
  setMotorOutput(0);
}

void enterFault(const char *message) {
  stopMotor();
  matchState = FAULT;
  digitalWrite(redLED, HIGH);
  digitalWrite(greenLED, LOW);
  Serial.println(message);
}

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

    // shortest way around
    float error = angle - HOME_ANGLE;
    if (error > 180.0) error -= 360.0;
    else if (error < -180.0) error += 360.0;

    Serial.print("Homing angle: ");
    Serial.println(angle);

    if (fabs(error) <= HOME_TOLERANCE) {
      stopMotor();
      Serial.println("HOME POSITION REACHED!");
      return true;
    }

    if (error > 0) setMotorOutput(-HOME_OUTPUT);
    else           setMotorOutput(HOME_OUTPUT);

    delay(20);
  }

  stopMotor();
  Serial.println("HOMING TIMEOUT");
  return false;
}

// 0 at the start of the match, 1 once DIFFICULTY_RAMP_TIME has passed
float rampProgress(float elapsedSeconds) {
  return constrain(elapsedSeconds / (DIFFICULTY_RAMP_TIME / 1000.0), 0.0, 1.0);
}

// only used if the strain gauge isn't working: strength just ramps with time
float calculateDifficulty(float elapsedSeconds) {
  return FIGHT_START_OUTPUT +
         rampProgress(elapsedSeconds) * (FIGHT_MAX_OUTPUT - FIGHT_START_OUTPUT);
}

float calculateMatchRatio(float elapsedSeconds) {
  return MATCH_START_RATIO +
         rampProgress(elapsedSeconds) * (MATCH_MAX_RATIO - MATCH_START_RATIO);
}

unsigned long calculateDriveDuration(float elapsedSeconds) {
  return DRIVE_START_TIME +
         (unsigned long)(rampProgress(elapsedSeconds) * (DRIVE_MAX_TIME - DRIVE_START_TIME));
}

void runMatch(float angle) {
  unsigned long now = millis();

  // countdown, red light on
  if (matchState == WAITING) {
    if (now - matchStartTime < MATCH_START_DELAY) {
      stopMotor();
      digitalWrite(redLED, HIGH);
      digitalWrite(greenLED, LOW);
      return;
    }

    matchStartTime = now;
    matchState = PLAYING;
    digitalWrite(redLED, LOW);
    digitalWrite(greenLED, HIGH);
    Serial.println("MATCH STARTED!");
    return;
  }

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

  if (matchState != PLAYING) {
    stopMotor();
    return;
  }

  float elapsedSeconds = (now - matchStartTime) / 1000.0;
  unsigned long driveDuration = calculateDriveDuration(elapsedSeconds);
  unsigned long cyclePosition = (now - matchStartTime) % CYCLE_DURATION;
  float matchRatio = calculateMatchRatio(elapsedSeconds);

  if (cyclePosition >= driveDuration) {
    targetOutput = 0;  // rest part of the cycle, give ground
  } else if (now < backoffUntil) {
    targetOutput = 0;  // player just yanked the arm, ease off so we don't shock the gearbox
  } else if (forceOK()) {
    // push back with a fraction of what the player is putting in
    targetOutput = FIGHT_MAX_OUTPUT * playerEffort() * matchRatio;
    targetOutput = constrain(targetOutput, FIGHT_START_OUTPUT, FIGHT_MAX_OUTPUT);
  } else {
    targetOutput = calculateDifficulty(elapsedSeconds);  // no strain gauge, time based ramp
  }

  // ramp toward the target instead of jumping
  setMotorOutput(slewTo(motorOutput, targetOutput, OUTPUT_SLEW * SAMPLE_INTERVAL / 1000.0));

  // print a few times a second, not every loop
  if (now - lastPrintTime >= 200) {
    lastPrintTime = now;

    Serial.print("Angle: ");
    Serial.print(angle, 2);
    Serial.print(" | Force: ");
    if (forceOK()) {
      Serial.print(forceAvg, 0);
      Serial.print(" | Effort: ");
      Serial.print(playerEffort() * 100, 0);
      Serial.print("% | Ratio: ");
      Serial.print(matchRatio, 2);
    } else {
      Serial.print("N/A (time mode)");
    }
    Serial.print(" | Drive: ");
    Serial.print(driveDuration);
    Serial.print(" ms | Target: ");
    Serial.print(targetOutput * 100, 0);
    Serial.print("% | Motor: ");
    Serial.print(motorOutput * 100, 0);
    Serial.println(now < backoffUntil ? "% BACKING OFF" : "%");
  }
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
  stopMotor();

  delay(1000);

  // zero the strain gauge before anyone grabs the handle.
  // if it's missing we still play, just with the time based ramp
  if (straingauge.is_ready()) {
    straingauge.tare();
    hx711Found = true;
    Serial.println("HX711 connected!");
  } else {
    Serial.println("HX711 not detected, using time based difficulty");
  }

  homingComplete = returnToHome();
  if (!homingComplete) {
    enterFault("HOMING FAILED");
    return;
  }

  // start continuous angle tracking from home
  firstAngleReading = true;
  if (readContinuousAngle() < 0) {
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

void loop() {
  // after a win or a fault, just sit at neutral until reset
  if (matchState == FAULT || matchState == PLAYER_WON) {
    stopMotor();
    return;
  }

  if (millis() - lastSampleTime < SAMPLE_INTERVAL) return;
  lastSampleTime = millis();

  // limit switch first, before anything else
  if (digitalRead(limitPin) == LOW) {
    enterFault("LIMIT SWITCH TRIGGERED");
    return;
  }

  float angle = readContinuousAngle();
  if (angle < 0) {
    enterFault("ENCODER ERROR");
    return;
  }

  if (continuousAngle < MIN_ANGLE || continuousAngle > MAX_ANGLE) {
    enterFault("ANGLE SAFETY LIMIT EXCEEDED");
    return;
  }

  // only read the HX711 when it says it has something, so we never wait on it
  if (hx711Found && straingauge.is_ready()) {
    updateForce();

    // a big jump in one reading means the player yanked the arm
    if (matchState == PLAYING && forceDelta > SUDDEN_CHANGE_THRESHOLD) {
      backoffUntil = millis() + SPIKE_BACKOFF_MS;
    }
  }

  runMatch(continuousAngle);
}
