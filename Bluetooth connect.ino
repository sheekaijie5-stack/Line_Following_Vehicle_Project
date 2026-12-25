#include <SoftwareSerial.h>

const byte ENA = 11, IN1 = 12, IN2 = A5;  // Right motor
const byte ENB = 3,  IN3 = A2, IN4 = A1;  // Left motor

SoftwareSerial bt(1, 0);   // RX, TX

byte speedVal = 180;        // 0-255
char lastCmd = 'S';

void setMotor(byte en, byte inA, byte inB, int spd) {
  if (spd > 0)      { digitalWrite(inA, HIGH); digitalWrite(inB, LOW); }
  else if (spd < 0) { digitalWrite(inA, LOW);  digitalWrite(inB, HIGH); }
  else              { digitalWrite(inA, LOW);  digitalWrite(inB, LOW); }
  analogWrite(en, abs(spd));
}

void drive(int left, int right) {
  setMotor(ENB, IN3, IN4, left);
  setMotor(ENA, IN1, IN2, right);
}

void runCommand(char c) {
  switch (c) {
    case 'F': drive( speedVal,  speedVal); break;  // forward
    case 'B': drive(-speedVal, -speedVal); break;  // backward
    case 'L': drive(-speedVal,  speedVal); break;  // pivot left
    case 'R': drive( speedVal, -speedVal); break;  // pivot right
    case 'S': drive(0, 0);                 break;  // stop
    default: return;
  }
  lastCmd = c;
}

void setup() {
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  drive(0, 0);
  bt.begin(9600);        // HC-05 default data baud rate
  bt.setTimeout(50);
}

void loop() {
  if (bt.available()) {
    char c = bt.read();
    if (c == 'v') {                       // slider sends "v 150"
      speedVal = constrain(bt.parseInt(), 0, 255);
      runCommand(lastCmd);                // apply new speed right away
    } else {
      runCommand(c);
    }
  }
}
