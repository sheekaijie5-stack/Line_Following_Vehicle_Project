#include <LiquidCrystal.h>
#include <math.h>
#include <avr/interrupt.h>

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

const float rampEnterDeg = 6.0f;
const float flatPitchDeg = 5.0f;
const unsigned long rampConfirmMs = 80;
const unsigned long crestSettleMs = 4000;
const unsigned long turnSettleMs = 150;
const unsigned long climbTimeoutMs = 20000;
const unsigned long turnTimeoutMs = 8000;
const float turnTargetDeg = 360.0f;
// The last run settled at 380 degrees; command the stop 20 degrees earlier.
const float turnBrakeLeadDeg = 20.0f;

const unsigned long sampleIntervalUs = 10000;
const unsigned long maxSampleGapUs = 100000;
const unsigned long displayIntervalMs = 100;
const float gyroLsbPerDegPerSec = 32.8f;  // MPU-6050 at +/-1000 deg/s.
const float degreesPerRadian = 57.2957795f;
const float tiltFilterTauSeconds = 0.35f;

enum Phase { Ready, Driving, OnRamp, CrestStop, Turning, TurnSettling, Finished, Fault };
Phase phase = Ready;
unsigned long phaseStartedAt = 0;
unsigned long driveStartedAt = 0;
unsigned long conditionSince = 0;
unsigned long lastSampleUs = 0;
unsigned long lastDisplayAt = 0;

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
void correctForwardHeading(const Motion &motion, float dt);
float vectorLength(const Vector3 &vector);
void updateTilt(const Motion &motion, float dt);

// Starting right-wheel power when driving forward. The gyro trims it while driving.
const byte rightForwardPowerPercent = 100;
const byte rightTurnPowerPercent = 95;
const byte minForwardPowerPercent = 50;
const byte maxForwardPowerPercent = 100;
static_assert(rightForwardPowerPercent >= minForwardPowerPercent &&
              rightForwardPowerPercent <= maxForwardPowerPercent,
              "Forward power is outside the steering range");
static_assert(rightTurnPowerPercent >= 1 && rightTurnPowerPercent <= 100,
              "Turn power must be 1 to 100 percent");
float forwardHeadingErrorDeg = 0.0f;
const byte rightMotorPortMask = _BV(PC1) | _BV(PC2);  // Uno A1 and A2.
const byte rightPwmInterrupts = _BV(OCIE2A) | _BV(OCIE2B);
const unsigned int rightPwmPeriodTicks = F_CPU / 64UL / 1000UL;
volatile byte rightMotorDriveBits = 0;

ISR(TIMER2_COMPA_vect) {
  PORTC = (PORTC & ~rightMotorPortMask) | rightMotorDriveBits;
}

ISR(TIMER2_COMPB_vect) {
  PORTC &= ~rightMotorPortMask;
}

void setRightPwmPercent(byte percent) {
  OCR2B = rightPwmPeriodTicks * percent / 100 - 1;
}

void correctForwardHeading(const Motion &motion, float dt) {
  // Project the gyro onto the chassis-up axis measured on the starting floor.
  // Positive yaw is a left turn, so reduce right-wheel power to steer back.
  const float yawRate = (motion.gyroRate.x - gyroBias.x) * levelGravity.x
                      + (motion.gyroRate.y - gyroBias.y) * levelGravity.y
                      + (motion.gyroRate.z - gyroBias.z) * levelGravity.z;
  forwardHeadingErrorDeg += yawRate * dt;
  const float power = rightForwardPowerPercent - 1.5f * forwardHeadingErrorDeg
                                               - 0.2f * yawRate;
  const float bounded = fminf(maxForwardPowerPercent, fmaxf(minForwardPowerPercent, power));
  setRightPwmPercent((byte)(bounded + 0.5f));
}

void configureRightMotorPwm() {
  TCCR2B = 0;
  TIMSK2 &= ~rightPwmInterrupts;
  TCCR2A = _BV(WGM21);
  OCR2A = rightPwmPeriodTicks - 1;
  setRightPwmPercent(rightForwardPowerPercent);
  TCCR2B = _BV(CS22);  // Prescaler 64, approximately 1 kHz.
}

// The left motor stays at full power. The right direction inputs are pulsed
// while moving, so the L298N wiring and ENA/ENB jumpers stay in place.
void driveMotors(int left, int right) {
  static int previousLeft = 0;
  static int previousRight = 0;

  if (left == previousLeft && right == previousRight) return;

  TIMSK2 &= ~rightPwmInterrupts;
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW);
  digitalWrite(IN4, LOW);

  if (previousLeft != 0 || previousRight != 0) delay(5);

  digitalWrite(IN1, right > 0 ? HIGH : LOW);
  digitalWrite(IN2, right < 0 ? HIGH : LOW);
  digitalWrite(IN3, left < 0 ? HIGH : LOW);
  digitalWrite(IN4, left > 0 ? HIGH : LOW);

  const byte power = right > 0 ? rightForwardPowerPercent : rightTurnPowerPercent;
  if (right != 0 && power < 100) {
    setRightPwmPercent(power);
    rightMotorDriveBits = right > 0 ? _BV(PC1) : _BV(PC2);
    TCNT2 = 0;
    TIFR2 = _BV(OCF2A) | _BV(OCF2B);
    TIMSK2 |= rightPwmInterrupts;
  }
  previousLeft = left;
  previousRight = right;
}

void clearRow(byte row) {
  lcd.setCursor(0, row);
  lcd.print(F("                "));
  lcd.setCursor(0, row);
}

void failAndStop(const __FlashStringHelper *message) {
  driveMotors(0, 0);
  phase = Fault;
  clearRow(0);
  lcd.print(F("Stopped"));
  clearRow(1);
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

  if (!writeRegister(0x6B, 0x01)) return false;  // Wake and use gyro clock.
  delay(100);
  return writeRegister(0x1A, 0x03) &&  // Digital low-pass filter.
         writeRegister(0x19, 0x09) &&  // 100 Hz output.
         writeRegister(0x1B, 0x10) &&  // Gyro +/-1000 deg/s.
         writeRegister(0x1C, 0x00);    // Accelerometer +/-2 g.
}

int16_t signedWord(byte highByte, byte lowByte) {
  return (int16_t)(((uint16_t)highByte << 8) | lowByte);
}

bool readMotion(Motion &motion) {
  byte data[14];
  if (!readRegisters(0x3B, data, sizeof(data))) return false;

  const float accelLsbPerG = 16384.0f;  // MPU-6050 at +/-2 g.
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

  // Use accelerometer correction when the measured magnitude is near 1 g.
  const float accelerationLength = vectorLength(motion.acceleration);
  if (accelerationLength >= 0.8f && accelerationLength <= 1.2f) {
    const float gyroWeight = tiltFilterTauSeconds / (tiltFilterTauSeconds + dt);
    const float accelWeight = (1.0f - gyroWeight) / accelerationLength;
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

void showMotion() {
  clearRow(0);
  const bool showLiveAngle = phase == Driving || phase == OnRamp;
  lcd.print(showLiveAngle ? F("Ramp: ") : F("Peak: "));
  lcd.print(showLiveAngle ? tiltDeg : peakRampDeg, 1);
  lcd.print(F(" deg"));

  clearRow(1);
  switch (phase) {
    case Driving: lcd.print(F("Approaching ramp")); break;
    case OnRamp: lcd.print(F("Climbing")); break;
    case CrestStop: lcd.print(F("Top: stopped")); break;
    case Turning:
    case TurnSettling:
    case Finished:
      lcd.print(phase == Finished ? F("Done ") : F("Turn "));
      lcd.print(fabsf(turnDegrees), 0);
      lcd.print(F(" deg"));
      break;
    default: break;
  }

  lastDisplayAt = millis();
}

void setup() {
  const byte motorPins[] = {IN1, IN2, IN3, IN4};
  for (byte pin : motorPins) {
    digitalWrite(pin, LOW);
    pinMode(pin, OUTPUT);
  }

  configureRightMotorPwm();
  lcd.begin(16, 2);
  // Write the output latch LOW before switching these pins to open drain.
  digitalWrite(mpuSdaPin, LOW);
  digitalWrite(mpuSclPin, LOW);
  i2cRelease(mpuSdaPin);
  i2cRelease(mpuSclPin);

  if (!configureMpu()) {
    failAndStop(F("MPU not found"));
    return;
  }

  lcd.print(F("Press SELECT"));
  lcd.setCursor(0, 1);
  lcd.print(F("On level floor"));
}

void loop() {
  if (phase == Finished || phase == Fault) return;

  if (phase == Ready) {
    const int reading = analogRead(keypadPin);
    if (!heldLongEnough(reading >= 600 && reading < 800, millis(), 50)) return;

    clearRow(0);
    lcd.print(F("Calibrating"));
    clearRow(1);
    lcd.print(F("Keep car still"));

    if (!calibrateOnLevelFloor()) {
      failAndStop(F("MPU read error"));
      return;
    }

    forwardHeadingErrorDeg = 0.0f;
    driveMotors(1, 1);
    enterPhase(Driving);
    driveStartedAt = phaseStartedAt;
    lastSampleUs = micros();
    return;
  }

  const unsigned long sampleUs = micros();
  const unsigned long elapsedUs = sampleUs - lastSampleUs;
  if (elapsedUs < sampleIntervalUs) return;
  if (elapsedUs > maxSampleGapUs) {
    failAndStop(F("Sample timeout"));
    return;
  }

  Motion motion;
  if (!readMotion(motion)) {
    failAndStop(F("MPU read error"));
    return;
  }
  lastSampleUs = sampleUs;

  const unsigned long now = millis();
  const float dt = elapsedUs / 1000000.0f;
  updateTilt(motion, dt);

  if (phase == Driving || phase == OnRamp) {
    if (now - driveStartedAt >= climbTimeoutMs) {
      failAndStop(phase == Driving ? F("Ramp not seen") : F("Top not seen"));
      return;
    }
    correctForwardHeading(motion, dt);
  }

  switch (phase) {
    case Driving:
      if (heldLongEnough(tiltDeg >= rampEnterDeg, now, rampConfirmMs)) {
        peakRampDeg = tiltDeg;
        enterPhase(OnRamp);
      }
      break;

    case OnRamp:
      peakRampDeg = fmaxf(peakRampDeg, tiltDeg);
      if (tiltDeg <= flatPitchDeg) {
        driveMotors(0, 0);
        enterPhase(CrestStop);
      }
      break;

    case CrestStop:
      if (now - phaseStartedAt >= crestSettleMs) {
        turnDegrees = 0.0f;
        previousYawRate = 0.0f;
        // Turn clockwise with the left wheels forward and right wheels reversed.
        driveMotors(1, -1);
        enterPhase(Turning);
        lastSampleUs = micros();
      }
      break;

    case Turning:
    case TurnSettling: {
      const float yawRate = motion.gyroRate.z - gyroBias.z;
      turnDegrees += 0.5f * (previousYawRate + yawRate) * dt;
      previousYawRate = yawRate;

      if (phase == Turning) {
        if (fabsf(turnDegrees) >= turnTargetDeg - turnBrakeLeadDeg) {
          driveMotors(0, 0);
          enterPhase(TurnSettling);
        } else if (now - phaseStartedAt >= turnTimeoutMs) {
          failAndStop(F("Turn timeout"));
          return;
        }
      } else if (now - phaseStartedAt >= turnSettleMs) {
        enterPhase(Finished);
      }
      break;
    }

    default: break;
  }

  if (millis() - lastDisplayAt >= displayIntervalMs) showMotion();
}
