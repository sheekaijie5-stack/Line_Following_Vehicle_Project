#include <Arduino.h>
#include <LiquidCrystal.h>
#include <avr/interrupt.h>
#include <util/atomic.h>
#include <math.h>

LiquidCrystal lcd(8, 9, 4, 5, 6, 7);
const byte keypadPin = A0;
const byte IN1 = A1;
const byte IN2 = A2;
const byte IN3 = A3;
const byte IN4 = A4;
const byte mpuSdaPin = 11;
const byte mpuSclPin = 12;
const unsigned int i2cHalfPeriodUs = 5;
const unsigned long i2cClockTimeoutUs = 2000;

const int drivePower = 200;
const int climbPower = 255; // 100% uphill
const int turnPower = 158;
const int slowTurnPower = 107; // About 42% for the last 65 degrees
const float rampEnterDeg = 6.0f;
const float flatPitchDeg = 3.0f;
const unsigned long rampConfirmMs = 150;
const unsigned long levelConfirmMs = 120;
const unsigned long topStopMs = 4000;
const float turnTargetDeg = 360.0f;
const float turnToleranceDeg = 3.0f;
const float initialBrakeSeconds = 0.04f; // Initial estimate of coasting after braking
const unsigned long driveTimeoutMs = 20000;
const unsigned long turnTimeoutMs = 9000;
const unsigned long sampleIntervalUs = 10000;
const unsigned long maxSampleGapUs = 100000;
const unsigned long displayIntervalMs = 125;
const float gyroLsbPerDegPerSec = 32.8f;
const float degreesPerRadian = 57.2957795f;
const float tiltFilterTauSeconds = 0.5f;

enum Phase { Ready, Driving, OnRamp, CrestStop, Turning, TurnSettling, Finished, Fault };
Phase phase = Ready;
unsigned long phaseStartedAt, conditionSince, lastSampleUs, lastDisplayAt;
unsigned long turnStartedAt;
float headingDeg, stoppedYawSum, stoppedYawBias;
float brakeSeconds = initialBrakeSeconds;
float angleAtBrake, rateAtBrake;
unsigned int stoppedSamples;
int turnDirection = 1; // +1 clockwise, -1 for a small correction
byte corrections;
byte mpuAddress = 0x68;

struct Vector3 {
  float x;
  float y;
  float z;
};

struct Motion {
  Vector3 acceleration;
  Vector3 gyroRate;
};

Vector3 levelGravity = {0.0f, 0.0f, 1.0f};
Vector3 estimatedGravity = {0.0f, 0.0f, 1.0f};
Vector3 gyroBias = {0.0f, 0.0f, 0.0f};
float tiltDeg = 0.0f;
float peakRampDeg = 0.0f;
float turnDegrees = 0.0f;
float previousYawRate = 0.0f;

bool readMotion(Motion &motion);
float vectorLength(const Vector3 &vector);
void updateTilt(const Motion &motion, float dt);
float yawRate(const Motion &motion);
void enterPhase(Phase next);

const byte motorMask = _BV(PC1) | _BV(PC2) | _BV(PC3) | _BV(PC4);
volatile byte leftPwm, rightPwm, leftDriveBit, rightDriveBit;

ISR(TIMER2_COMPA_vect) {
  static byte step = 0;
  static byte offset = 0;
  // Cycle through five offsets so every threshold from 0 to 254 is
  // checked once in five PWM periods, keeping the motor frequency near 400 Hz.
  byte threshold = step * 5 + offset;
  byte bits = 0;
  if (threshold < leftPwm) bits |= leftDriveBit;
  if (threshold < rightPwm) bits |= rightDriveBit;
  PORTC = (PORTC & ~motorMask) | bits;
  if (++step == 51) {
    step = 0;
    if (++offset == 5) offset = 0;
  }
}

void setupMotors() {
  const byte pins[] = {IN1, IN2, IN3, IN4};
  for (byte pin : pins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    TCCR2B = 0;
    TIMSK2 = 0;
    TCCR2A = _BV(WGM21);
    TCNT2 = 0;
    OCR2A = 97; // 16 MHz / 8 / 98 / 51 steps = approximately 400 Hz
    TIFR2 = _BV(OCF2A);
    TIMSK2 = _BV(OCIE2A);
    TCCR2B = _BV(CS21);
  }
}

// Signed left and right wheel power. Forward is IN4 HIGH and IN1 HIGH.
void driveMotors(int left, int right) {
  byte leftDuty = min(255, abs(left));
  byte rightDuty = min(255, abs(right));
  byte leftMask = digitalPinToBitMask(left < 0 ? IN3 : IN4);
  byte rightMask = digitalPinToBitMask(right < 0 ? IN2 : IN1);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    leftDriveBit = leftMask;
    rightDriveBit = rightMask;
    leftPwm = leftDuty;
    rightPwm = rightDuty;
    if (left == 0 && right == 0) PORTC &= ~motorMask;
  }
}

void driveStraight(float rate, float dt) {
  headingDeg += rate * dt;
  // Positive yaw is leftward. Speed up the left wheel to correct it.
  float trim = 4.08f * headingDeg + 0.459f * rate;
  int correction = (int)roundf(constrain(trim, -71.0f, 71.0f));
  int power = (phase == OnRamp) ? climbPower : drivePower;
  driveMotors(power + correction, power - correction);
}

void failAndStop(const __FlashStringHelper *message) {
  driveMotors(0, 0);
  phase = Fault;
  lcd.clear();
  lcd.print(F("Stopped"));
  lcd.setCursor(0, 1);
  lcd.print(message);
}

// Software I2C uses open-drain signals. The bus needs external pull-ups
// at the voltage supported by the MPU-6050 breakout.
void i2cRelease(byte pin) {
  pinMode(pin, INPUT);
}

void i2cPullLow(byte pin) {
  pinMode(pin, OUTPUT);
}

bool i2cRaiseClock() {
  i2cRelease(mpuSclPin);
  const unsigned long startedAt = micros();
  while (digitalRead(mpuSclPin) == LOW) {
    if (micros() - startedAt >= i2cClockTimeoutUs) return false;
  }
  delayMicroseconds(i2cHalfPeriodUs);
  return true;
}

bool i2cStart() {
  i2cRelease(mpuSdaPin);
  delayMicroseconds(i2cHalfPeriodUs);
  if (!i2cRaiseClock() || digitalRead(mpuSdaPin) == LOW) return false;
  i2cPullLow(mpuSdaPin);
  delayMicroseconds(i2cHalfPeriodUs);
  i2cPullLow(mpuSclPin);
  delayMicroseconds(i2cHalfPeriodUs);
  return true;
}

bool i2cStop() {
  i2cPullLow(mpuSclPin);
  i2cPullLow(mpuSdaPin);
  delayMicroseconds(i2cHalfPeriodUs);
  const bool clockReleased = i2cRaiseClock();
  i2cRelease(mpuSdaPin);
  delayMicroseconds(i2cHalfPeriodUs);
  return clockReleased && digitalRead(mpuSdaPin) == HIGH;
}

bool i2cWriteBit(bool high) {
  if (high) {
    i2cRelease(mpuSdaPin);
  } else {
    i2cPullLow(mpuSdaPin);
  }
  delayMicroseconds(i2cHalfPeriodUs);
  if (!i2cRaiseClock()) return false;
  i2cPullLow(mpuSclPin);
  return true;
}

bool i2cReadBit(bool &high) {
  i2cRelease(mpuSdaPin);
  delayMicroseconds(i2cHalfPeriodUs);
  if (!i2cRaiseClock()) return false;
  high = digitalRead(mpuSdaPin) == HIGH;
  i2cPullLow(mpuSclPin);
  return true;
}

bool i2cWriteByte(byte value) {
  for (byte mask = 0x80; mask != 0; mask >>= 1) {
    if (!i2cWriteBit((value & mask) != 0)) return false;
  }
  bool nack;
  return i2cReadBit(nack) && !nack;
}

bool i2cReadByte(byte &value, bool acknowledge) {
  value = 0;
  for (byte bit = 0; bit < 8; bit++) {
    bool high;
    if (!i2cReadBit(high)) return false;
    value = (value << 1) | high;
  }
  return i2cWriteBit(!acknowledge);
}

bool readRegisters(byte reg, byte *data, byte count) {
  const byte writeAddress = mpuAddress << 1;
  bool ok = i2cStart() && i2cWriteByte(writeAddress) && i2cWriteByte(reg)
         && i2cStart() && i2cWriteByte(writeAddress | 1);
  for (byte i = 0; ok && i < count; i++) {
    ok = i2cReadByte(data[i], i + 1 < count);
  }
  return i2cStop() && ok;
}

bool writeRegister(byte reg, byte data) {
  const bool ok = i2cStart() && i2cWriteByte(mpuAddress << 1)
               && i2cWriteByte(reg) && i2cWriteByte(data);
  return i2cStop() && ok;
}

bool configureMpu() {
  byte who = 0;
  if (!readRegisters(0x75, &who, 1) || who != 0x68) {
    mpuAddress = 0x69;
    if (!readRegisters(0x75, &who, 1) || who != 0x68) return false;
  }
  if (!writeRegister(0x6B, 0x01)) return false; // Wake and use gyro clock.
  delay(100);
  return writeRegister(0x1A, 0x03) && // Digital low-pass filter.
         writeRegister(0x19, 0x09) && // 100 Hz output.
         writeRegister(0x1B, 0x10) && // Gyro +/-1000 deg/s.
         writeRegister(0x1C, 0x00); // Accelerometer +/-2 g.
}

int16_t signedWord(byte highByte, byte lowByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

bool readMotion(Motion &motion) {
  byte data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;
  // A disconnected or unpowered device can leave a bus stuck at zero.
  if (!(data[0] | data[1] | data[2] | data[3] | data[4] | data[5])) return false;
  const float accelLsbPerG = 16384.0f; // MPU-6050 at +/-2 g.
  motion.acceleration.x = signedWord(data[0], data[1]) / accelLsbPerG;
  motion.acceleration.y = signedWord(data[2], data[3]) / accelLsbPerG;
  motion.acceleration.z = signedWord(data[4], data[5]) / accelLsbPerG;
  motion.gyroRate.x = signedWord(data[8], data[9]) / gyroLsbPerDegPerSec;
  motion.gyroRate.y = signedWord(data[10], data[11]) / gyroLsbPerDegPerSec;
  motion.gyroRate.z = signedWord(data[12], data[13]) / gyroLsbPerDegPerSec;
  return true;
}

float vectorLength(const Vector3 &vector) {
  return sqrtf(vector.x * vector.x + vector.y * vector.y + vector.z * vector.z);
}

bool calibrateOnLevelFloor() {
  const unsigned int samples = 120;
  Vector3 gravitySum = {0.0f, 0.0f, 0.0f};
  Vector3 gyroSum = {0.0f, 0.0f, 0.0f};
  for (unsigned int i = 0; i < samples; i++) {
    Motion motion;
    if (!readMotion(motion)) return false;
    gravitySum.x += motion.acceleration.x;
    gravitySum.y += motion.acceleration.y;
    gravitySum.z += motion.acceleration.z;
    gyroSum.x += motion.gyroRate.x;
    gyroSum.y += motion.gyroRate.y;
    gyroSum.z += motion.gyroRate.z;
    delay(10);
  }
  const float gravityLength = vectorLength(gravitySum);
  if (gravityLength < 0.8f * samples || gravityLength > 1.2f * samples) return false;
  levelGravity = {gravitySum.x / gravityLength,
                  gravitySum.y / gravityLength,
                  gravitySum.z / gravityLength};
  estimatedGravity = levelGravity;
  gyroBias = {gyroSum.x / samples, gyroSum.y / samples, gyroSum.z / samples};
  tiltDeg = 0.0f;
  return true;
}

void updateTilt(const Motion &motion, float dt) {
  const float rotationX = (motion.gyroRate.x - gyroBias.x) * dt / degreesPerRadian;
  const float rotationY = (motion.gyroRate.y - gyroBias.y) * dt / degreesPerRadian;
  const float rotationZ = (motion.gyroRate.z - gyroBias.z) * dt / degreesPerRadian;
  // Predict the gravity direction in the sensor frame using the gyro.
  Vector3 gravity = {
    estimatedGravity.x + rotationZ * estimatedGravity.y - rotationY * estimatedGravity.z,
    estimatedGravity.y + rotationX * estimatedGravity.z - rotationZ * estimatedGravity.x,
    estimatedGravity.z + rotationY * estimatedGravity.x - rotationX * estimatedGravity.y
  };
  // Limit the accelerometer correction during motor acceleration. The gyro
  // still follows a real change of ramp angle immediately.
  const float accelerationLength = vectorLength(motion.acceleration);
  if (accelerationLength >= 0.8f && accelerationLength <= 1.2f) {
    const float alignment = (gravity.x * motion.acceleration.x +
                             gravity.y * motion.acceleration.y +
                             gravity.z * motion.acceleration.z) / accelerationLength;
    const float blend = dt / (tiltFilterTauSeconds + dt);
    const float weight = (alignment > 0.996f) ? blend : 0.1f * blend;
    const float gyroWeight = 1.0f - weight;
    const float accelWeight = weight / accelerationLength;
    gravity.x = gyroWeight * gravity.x + accelWeight * motion.acceleration.x;
    gravity.y = gyroWeight * gravity.y + accelWeight * motion.acceleration.y;
    gravity.z = gyroWeight * gravity.z + accelWeight * motion.acceleration.z;
  }
  const float gravityLength = vectorLength(gravity);
  estimatedGravity = {gravity.x / gravityLength,
                      gravity.y / gravityLength,
                      gravity.z / gravityLength};
  const float alignment = estimatedGravity.x * levelGravity.x +
                          estimatedGravity.y * levelGravity.y +
                          estimatedGravity.z * levelGravity.z;
  tiltDeg = acosf(fminf(1.0f, fmaxf(-1.0f, alignment))) * degreesPerRadian;
}

// Project onto the up axis learned on the floor, even if the module is rotated.
float yawRate(const Motion &motion) {
  return (motion.gyroRate.x - gyroBias.x) * levelGravity.x
       + (motion.gyroRate.y - gyroBias.y) * levelGravity.y
       + (motion.gyroRate.z - gyroBias.z) * levelGravity.z;
}

void enterPhase(Phase next) {
  phase = next;
  phaseStartedAt = millis();
  conditionSince = 0;
  lastDisplayAt = phaseStartedAt - displayIntervalMs;
}

bool heldLongEnough(bool condition, unsigned long now, unsigned long duration) {
  if (!condition) {
    conditionSince = 0;
    return false;
  }
  if (conditionSince == 0) conditionSince = now;
  return now - conditionSince >= duration;
}

// Write only changed characters. This keeps the LCD stable during gyro sampling.
void showRow(byte row, const char *text) {
  static char screen[2][16];
  bool nextToCursor = false;
  for (byte x = 0; x < 16; ++x) {
    char c = *text ? *text++ : ' ';
    if (screen[row][x] == c) {
      nextToCursor = false;
    } else {
      if (!nextToCursor) lcd.setCursor(x, row);
      lcd.write(c);
      screen[row][x] = c;
      nextToCursor = true;
    }
  }
}

void showMotion() {
  char line[24];
  bool live = phase == Driving || phase == OnRamp;
  int16_t tenths = (int16_t)roundf((live ? tiltDeg : peakRampDeg) * 10.0f);
  snprintf(line, sizeof(line), "%s %d.%d deg", live ? "Ramp" : "Peak",
           tenths / 10, tenths % 10);
  showRow(0, line);
  if (phase == Driving) {
    showRow(1, "Driving straight");
  } else if (phase == OnRamp) {
    showRow(1, "Climbing");
  } else if (phase == CrestStop) {
    unsigned long held = millis() - phaseStartedAt;
    unsigned long left = (held < topStopMs) ? topStopMs - held : 0;
    byte secondsLeft = (left + 999) / 1000;
    snprintf(line, sizeof(line), "Top: hold %d s", secondsLeft);
    showRow(1, line);
  } else {
    snprintf(line, sizeof(line), "%s %ld deg", phase == Finished ? "Done" : "Turn",
             lroundf(turnDegrees));
    showRow(1, line);
  }
  lastDisplayAt = millis();
}

void commandTurn() {
  float remaining = turnDirection * (turnTargetDeg - turnDegrees);
  int power = (remaining > 65.0f) ? turnPower : slowTurnPower;
  int left = turnDirection * power;
  // The reference car used 95% right-wheel power during a pivot.
  driveMotors(left, -(left * 95 / 100));
}

void updateTurn(float rate, float dt, unsigned long now) {
  // Integrate signed angular velocity through braking and any final correction.
  float clockwiseRate = stoppedYawBias - rate;
  turnDegrees += 0.5f * (previousYawRate + clockwiseRate) * dt;
  previousYawRate = clockwiseRate;
  float error = turnTargetDeg - turnDegrees;
  if (now - turnStartedAt >= turnTimeoutMs || turnDegrees < -20.0f) {
    failAndStop(F("Check turn"));
    return;
  }
  if (phase == Turning) {
    // The reference reported 20 degrees of overshoot at speed. Reduce the
    // lead as the car slows, then measure where it actually comes to rest.
    float lead = constrain(turnDirection * clockwiseRate * brakeSeconds, 0.0f, 20.0f);
    if (turnDirection * error <= lead) {
      driveMotors(0, 0);
      angleAtBrake = turnDegrees;
      rateAtBrake = clockwiseRate;
      enterPhase(TurnSettling);
    } else {
      commandTurn();
    }
  } else if (heldLongEnough(fabsf(clockwiseRate) < 5.0f, now, 180)) {
    if (fabsf(error) <= turnToleranceDeg) {
      enterPhase(Finished);
    } else if (corrections < 3) {
      // Use measured coasting to improve the next stop on this surface.
      if (fabsf(rateAtBrake) > 15.0f) {
        float coast = (turnDegrees - angleAtBrake) / rateAtBrake;
        brakeSeconds = constrain(coast, 0.0f, 0.15f);
      }
      ++corrections;
      turnDirection = error > 0.0f ? 1 : -1;
      enterPhase(Turning);
      commandTurn();
    } else {
      failAndStop(F("Turn inaccurate"));
    }
  }
}

void setup() {
  setupMotors();
  pinMode(keypadPin, INPUT);
  lcd.begin(16, 2);
  // Leave both output latches LOW. Release the bus using INPUT mode.
  digitalWrite(mpuSdaPin, LOW);
  digitalWrite(mpuSclPin, LOW);
  i2cRelease(mpuSdaPin);
  i2cRelease(mpuSclPin);
  delay(100);
  if (!configureMpu()) {
    failAndStop(F("MPU not found"));
    return;
  }
  showRow(0, "Press SELECT");
  showRow(1, "On level floor");
}

void loop() {
  if (phase == Finished || phase == Fault) return;
  if (phase == Ready) {
    int key = analogRead(keypadPin);
    if (!heldLongEnough(key >= 600 && key < 850, millis(), 50)) return;
    showRow(0, "Calibrating");
    showRow(1, "Keep car still");
    delay(350); // Let the chassis settle after the button press.
    if (!calibrateOnLevelFloor()) {
      failAndStop(F("Check MPU/level"));
      return;
    }
    enterPhase(Driving);
    lastSampleUs = micros();
    driveMotors(drivePower, drivePower);
    return;
  }
  unsigned long sampleUs = micros();
  unsigned long elapsedUs = sampleUs - lastSampleUs;
  if (elapsedUs < sampleIntervalUs) return;
  if (elapsedUs > maxSampleGapUs) {
    failAndStop(F("Sample timeout"));
    return;
  }
  lastSampleUs = sampleUs;
  Motion motion;
  if (!readMotion(motion)) {
    failAndStop(F("MPU read error"));
    return;
  }
  unsigned long now = millis();
  float dt = elapsedUs * 0.000001f;
  float rate = yawRate(motion);
  if (phase == Driving || phase == OnRamp) {
    if (now - phaseStartedAt >= driveTimeoutMs) {
      failAndStop(phase == Driving ? F("Ramp not seen") : F("Top not seen"));
      return;
    }
    updateTilt(motion, dt);
    if (phase == Driving) {
      if (heldLongEnough(tiltDeg >= rampEnterDeg, now, rampConfirmMs)) {
        peakRampDeg = tiltDeg;
        enterPhase(OnRamp);
      }
    } else {
      peakRampDeg = fmaxf(peakRampDeg, tiltDeg);
      if (heldLongEnough(tiltDeg <= flatPitchDeg, now, levelConfirmMs)) {
        driveMotors(0, 0);
        enterPhase(CrestStop);
      }
    }
    if (phase != CrestStop) driveStraight(rate, dt);
  } else if (phase == CrestStop) {
    unsigned long held = now - phaseStartedAt;
    // Use the stationary portion of the pause to refine the yaw zero.
    if (held >= 1000 && fabsf(rate) < 3.0f) {
      stoppedYawSum += rate;
      ++stoppedSamples;
    }
    if (held >= topStopMs) {
      if (stoppedSamples > 0) stoppedYawBias = stoppedYawSum / stoppedSamples;
      enterPhase(Turning);
      turnStartedAt = phaseStartedAt;
      commandTurn();
    }
  } else {
    updateTurn(rate, dt, now);
  }
  if (phase != Fault && millis() - lastDisplayAt >= displayIntervalMs) showMotion();
}