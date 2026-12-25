// Arduino Uno + L298N + SN-HC-SR04
// Drive forward. Stop when the ultrasonic sensor reads 30 cm or less.
#include <Arduino.h>

const byte IN1 = 12, IN2 = A5, ENA = 11;  // Right motor
const byte IN3 = A2, IN4 = A1, ENB = 3;   // Left motor
const byte trigPin = 13, echoPin = 2;

const byte LEFT_PWM = 120, RIGHT_PWM = 120;
const bool REVERSE_LEFT = true, REVERSE_RIGHT = true;
const bool SENSOR_TEST = false;  // true: keep motors off and print distance

const int STOP_DISTANCE_CM = 30;
const unsigned long ULTRASONIC_INTERVAL_MS = 20;
const unsigned long ECHO_TIMEOUT_US = 8000UL;

unsigned long lastPing;

void drive(byte left, byte right) {
  analogWrite(ENB, left);
  analogWrite(ENA, right);
}

void setup() {
  const byte outputs[] = {ENA, ENB, IN1, IN2, IN3, IN4, trigPin};
  for (byte pin : outputs) {
    pinMode(pin, OUTPUT);
  }
  pinMode(echoPin, INPUT);

  drive(0, 0);
  digitalWrite(trigPin, LOW);

  // Set both motors to forward using your existing wiring.
  digitalWrite(IN3, REVERSE_LEFT ? LOW : HIGH);
  digitalWrite(IN4, REVERSE_LEFT ? HIGH : LOW);
  digitalWrite(IN1, REVERSE_RIGHT ? LOW : HIGH);
  digitalWrite(IN2, REVERSE_RIGHT ? HIGH : LOW);

  if (SENSOR_TEST) {
    Serial.begin(115200);
  }

  // Take the first distance reading before moving.
  lastPing = millis() - ULTRASONIC_INTERVAL_MS;
}

void loop() {
  unsigned long now = millis();
  if (now - lastPing < ULTRASONIC_INTERVAL_MS) return;
  lastPing = now;

  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);

  unsigned long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT_US);
  int distanceCm = duration == 0 ? -1 : (int)(duration * 0.0343f * 0.5f);

  if (SENSOR_TEST) {
    Serial.print(F("Distance (cm): "));
    Serial.println(distanceCm);  // -1 means no echo
    return;
  }

  if (distanceCm >= 0 && distanceCm <= STOP_DISTANCE_CM) {
    drive(0, 0);                 // Obstacle detected: stop both wheels.
  } else {
    drive(LEFT_PWM, RIGHT_PWM);  // Path clear or no echo: drive forward.
  }
}
