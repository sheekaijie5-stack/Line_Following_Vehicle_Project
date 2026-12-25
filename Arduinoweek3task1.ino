// Arduino Uno R3 (ATmega328P), two digital IR sensors and two wheel encoders.
#include <Arduino.h>
#include <LiquidCrystal.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

// 16x2 parallel LCD keypad shield: RS, Enable, D4, D5, D6, D7.
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

const byte leftsensor = 2, rightsensor = A3;
const byte IN1 = 12, IN2 = 13, ENA = 11;  // Right motor
const byte IN3 = A2, IN4 = A1, ENB = 3;   // Left motor
const byte RIGHT_ENCODER = A4, LEFT_ENCODER = A5;

const byte LEFT_BLACK = LOW, RIGHT_BLACK = LOW;
const bool REVERSE_LEFT = true, REVERSE_RIGHT = true;
const bool SENSOR_TEST = false;  // true: motors off, show IR and encoder readings
const int BASE_PWM = 150, PIVOT_PWM = 250;
const float KP = 250.0f, KI = 200.0f, KD = 17.0f;
const unsigned long SAMPLE_MS = 5, SIDE_MEMORY_MS = 200, SEARCH_MS = 790;

const float WHEEL_DIAMETER_CM = 6.5f;
const unsigned int PULSES_PER_WHEEL_REV = 40;  // One rising edge per slot
const float CM_PER_PULSE = PI * WHEEL_DIAMETER_CM / PULSES_PER_WHEEL_REV;

const float STOP_DISTANCE_CM = 255.0f;
const unsigned long STOP_DURATION_MS = 3000UL;

// Uno R3 port C: A4 = bit 4, A5 = bit 5.
const byte RIGHT_MASK = _BV(PC4), LEFT_MASK = _BV(PC5);
volatile byte previousPort;
volatile uint32_t leftTicks = 0, rightTicks = 0;
volatile int32_t signedWheelTicks = 0;  // Sum of both signed wheel counts
volatile int8_t leftSign = 1, rightSign = 1;

unsigned long lastSample, lastSideTime, searchStart, lastReport;
int lastSide = 0, previousError = 0;
bool searching = false, tracking = false;
float integral = 0, filteredRate = 0;

ISR(PCINT1_vect) {
  byte current = PINC;
  byte rising = current & ~previousPort;
  previousPort = current;

  if (rising & LEFT_MASK) {
    ++leftTicks;
    signedWheelTicks += leftSign;
  }
  if (rising & RIGHT_MASK) {
    ++rightTicks;
    signedWheelTicks += rightSign;
  }
}

void setupEncoders() {
  pinMode(RIGHT_ENCODER, INPUT_PULLUP);
  pinMode(LEFT_ENCODER, INPUT_PULLUP);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    PCMSK1 |= RIGHT_MASK | LEFT_MASK;
    PCIFR = _BV(PCIF1);
    previousPort = PINC;
    PCICR |= _BV(PCIE1);
  }
}

// The LCD and the stop condition both use this calculation.
float lcdDistanceCm(int32_t ticks) {
  return ticks * CM_PER_PULSE;
}

void showDistance(float cm) {
  static byte previousWidth = 0;
  lcd.setCursor(0, 1);  // Bottom row
  byte width = lcd.print(cm, 1);
  width += lcd.print(F(" cm"));
  for (byte i = width; i < previousWidth; ++i) lcd.write(' ');
  previousWidth = width;
}

void reportDistance(unsigned long now) {
  if (now - lastReport < 250) return;
  lastReport = now;

  uint32_t left, right;
  int32_t signedTotal;
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    left = leftTicks;
    right = rightTicks;
    signedTotal = signedWheelTicks;
  }

  if (SENSOR_TEST) {
    Serial.print(F("IR L=")); Serial.print(digitalRead(leftsensor));
    Serial.print(F(" R=")); Serial.print(digitalRead(rightsensor));
    Serial.print(F(" | ticks L=")); Serial.print(left);
    Serial.print(F(" R=")); Serial.print(right);
    Serial.print(F(" | "));
  }

  Serial.print(F("Left_cm=")); Serial.print(left * CM_PER_PULSE, 1.0);
  Serial.print(F(" Right_cm=")); Serial.print(right * CM_PER_PULSE, 1.0);
  float carCm = lcdDistanceCm(signedTotal);
  Serial.print(F(" Car_cm=")); Serial.println(carCm, 1);

  static int32_t lastDisplayedTicks = 0;
  if (signedTotal != lastDisplayedTicks) {
    showDistance(carCm);
    lastDisplayedTicks = signedTotal;
  }
}

void motor(byte enable, byte forward, byte reverse, int speed, bool invert) {
  speed = constrain(speed, -255, 255);
  if (invert) speed = -speed;
  digitalWrite(forward, speed > 0 ? HIGH : LOW);
  digitalWrite(reverse, speed < 0 ? HIGH : LOW);
  analogWrite(enable, abs(speed));
}

void drive(int left, int right) {
  // During coasting, keep the last direction commanded for each wheel.
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    if (left != 0) leftSign = (left > 0) ? 1 : -1;
    if (right != 0) rightSign = (right > 0) ? 1 : -1;
  }
  motor(ENB, IN3, IN4, left, REVERSE_LEFT);
  motor(ENA, IN1, IN2, right, REVERSE_RIGHT);
}

void setup() {
  const byte outputs[] = {ENA, ENB, IN1, IN2, IN3, IN4};
  for (byte pin : outputs) pinMode(pin, OUTPUT);
  drive(0, 0);

  pinMode(leftsensor, INPUT);
  pinMode(rightsensor, INPUT);
  Serial.begin(115200);
  setupEncoders();

  lcd.begin(16, 2);
  lcd.print(F("Car distance"));
  showDistance(0.0f);

  lastSample = millis();
}

void loop() {
  unsigned long now = millis();
  reportDistance(now);
  if (SENSOR_TEST) return;

  unsigned long elapsed = now - lastSample;
  if (elapsed < SAMPLE_MS) return;
  lastSample = now;

  // Pause once when the LCD distance reaches the target.
  enum StopState { BEFORE_STOP, PAUSED, RESUMED };
  static StopState stopState = BEFORE_STOP;
  static unsigned long pauseStart;

  if (stopState == BEFORE_STOP) {
    int32_t ticks;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      ticks = signedWheelTicks;
    }

    float displayCm = lcdDistanceCm(ticks);
    if (displayCm >= STOP_DISTANCE_CM) {
      // Apply the L298N brake to both motors.
      digitalWrite(IN1, LOW);
      digitalWrite(IN2, LOW);
      digitalWrite(IN3, LOW);
      digitalWrite(IN4, LOW);
      analogWrite(ENA, 255);
      analogWrite(ENB, 255);

      pauseStart = now;
      stopState = PAUSED;
      showDistance(displayCm);
    }
  }

  if (stopState == PAUSED) {
    unsigned long pausedMs = now - pauseStart;

    if (pausedMs < STOP_DURATION_MS) {
      static unsigned long lastSecondsShown = 0;
      unsigned long secondsLeft =
          (STOP_DURATION_MS - pausedMs + 999UL) / 1000UL;

      // Write only to the top row when the countdown changes.
      if (secondsLeft != lastSecondsShown) {
        lcd.setCursor(0, 0);
        lcd.print(F("Stopped: "));
        lcd.print(secondsLeft);
        lcd.print(F(" s    "));
        lastSecondsShown = secondsLeft;
      }
      return;
    }

    // Restore the top row after the countdown finishes.
    lcd.setCursor(0, 0);
    lcd.print(F("Car distance    "));

    // Exclude the pause from the existing line-search timers.
    if (searching) searchStart += pausedMs;
    if (lastSide != 0) lastSideTime += pausedMs;
    stopState = RESUMED;
  }

  bool leftBlack = digitalRead(leftsensor) == LEFT_BLACK;
  bool rightBlack = digitalRead(rightsensor) == RIGHT_BLACK;

  if (!leftBlack && !rightBlack) {
    if (tracking) {
      searchStart = now;
      searching = lastSide != 0 && now - lastSideTime <= SIDE_MEMORY_MS;
    }
    tracking = false;

    if (searching && now - searchStart < SEARCH_MS) {
      drive(lastSide * PIVOT_PWM, -lastSide * PIVOT_PWM);
    } else {
      searching = false;
      drive(0, 0);
    }
    return;
  }

  int error = (int)leftBlack - (int)rightBlack;  // Positive turns right
  if (error != 0) {
    lastSide = error;
    lastSideTime = now;
  }

  if (!tracking) {
    previousError = error;
    filteredRate = integral = 0;
  }
  tracking = true;
  searching = false;

  float dt = elapsed * 0.001f;
  integral = constrain(integral + error * dt, -1.0f, 1.0f);
  float rate = (error - previousError) / dt;
  filteredRate += dt / (0.05f + dt) * (rate - filteredRate);
  previousError = error;

  int correction = (int)(KP * error + KI * integral + KD * filteredRate);
  drive(BASE_PWM + correction, BASE_PWM - correction);
}
