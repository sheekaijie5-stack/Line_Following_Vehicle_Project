#include <LiquidCrystal.h>

const uint8_t LCD_RS = 8;
const uint8_t LCD_EN = 9;
const uint8_t LCD_D4 = 4;
const uint8_t LCD_D5 = 5;
const uint8_t LCD_D6 = 6;
const uint8_t LCD_D7 = 7;
LiquidCrystal display(LCD_RS, LCD_EN, LCD_D4, LCD_D5, LCD_D6, LCD_D7);

const uint8_t KEYPAD_PIN = A0;

const uint8_t IR_LEFT_PIN  = A4;
const uint8_t IR_RIGHT_PIN = A3;

const uint8_t R_DIR_A = 12;
const uint8_t R_DIR_B = 13;
const uint8_t R_PWM   = 11;
const uint8_t L_DIR_A = A2;
const uint8_t L_DIR_B = A1;
const uint8_t L_PWM   = 3;

const int CRUISE_SPEED = 120;
const int PIVOT_SPEED  = 220;

const int DIR_FWD  =  1;
const int DIR_REV  = -1;
const int DIR_STOP =  0;

const uint8_t ENC_LEFT_PIN  = 2;
const uint8_t ENC_RIGHT_PIN = A5;

const float WHEEL_CIRC_CM  = 20.42;
const int   SLOTS_PER_TURN = 20;

struct Encoder {
uint8_t pin;
int     prevLevel;
long    ticks;
};

Encoder encL = { ENC_LEFT_PIN,  HIGH, 0 };
Encoder encR = { ENC_RIGHT_PIN, HIGH, 0 };

const unsigned long PIVOT_TIME_MS   = 310;
const unsigned long SCREEN_REFRESH  = 200;
const unsigned long LOOP_PAUSE_MS   = 10;

unsigned long runStartMs     = 0;
unsigned long frozenRunMs    = 0;
unsigned long pivotBeganMs   = 0;
unsigned long lastScreenMs   = 0;

enum RobotMode { MODE_FOLLOW, MODE_PIVOT, MODE_DONE };
RobotMode mode = MODE_FOLLOW;

enum Key { KEY_RIGHT, KEY_UP, KEY_DOWN, KEY_LEFT, KEY_SELECT, KEY_NONE };

Key scanKeypad() {
int raw = analogRead(KEYPAD_PIN);
if (raw < 50)  return KEY_RIGHT;
if (raw < 195) return KEY_UP;
if (raw < 380) return KEY_DOWN;
if (raw < 555) return KEY_LEFT;
if (raw < 790) return KEY_SELECT;
return KEY_NONE;
}

void driveMotor(uint8_t pinA, uint8_t pinB, uint8_t pwmPin, int dir, int speed) {
analogWrite(pwmPin, speed);
switch (dir) {
case DIR_FWD:  digitalWrite(pinA, LOW);  digitalWrite(pinB, HIGH); break;
case DIR_REV:  digitalWrite(pinA, HIGH); digitalWrite(pinB, LOW);  break;
default:       digitalWrite(pinA, LOW);  digitalWrite(pinB, LOW);  break;
}
}

void setDrive(int rightDir, int leftDir, int speed) {
driveMotor(R_DIR_A, R_DIR_B, R_PWM, rightDir, speed);
driveMotor(L_DIR_A, L_DIR_B, L_PWM, leftDir,  speed);
}

void goStraight()  { setDrive(DIR_FWD,  DIR_FWD,  CRUISE_SPEED); }
void pivotLeft()   { setDrive(DIR_REV,  DIR_FWD,  PIVOT_SPEED);  }
void pivotRight()  { setDrive(DIR_FWD,  DIR_REV,  PIVOT_SPEED);  }
void halt()        { setDrive(DIR_STOP, DIR_STOP, 0);            }

void sampleEncoder(Encoder &e) {
int level = digitalRead(e.pin);
if (level == HIGH && e.prevLevel == LOW) {
e.ticks++;
}
e.prevLevel = level;
}

float travelledMeters() {
long meanTicks = (encL.ticks + encR.ticks) / 2;
float cm = ((float)meanTicks / SLOTS_PER_TURN) * WHEEL_CIRC_CM;
return cm / 100.0;
}

unsigned long runTimeMs() {
if (mode == MODE_DONE) return frozenRunMs;
return millis() - runStartMs;
}

void refreshScreen() {
if (millis() - lastScreenMs < SCREEN_REFRESH) return;
lastScreenMs = millis();

display.setCursor(0, 0);
display.print("Time: ");
display.print(runTimeMs() / 1000.0, 1);
display.print(" s   ");

display.setCursor(0, 1);
display.print("Dist: ");
display.print(travelledMeters(), 2);
display.print(" m   ");
}

void beginPivot(bool toLeft) {
if (toLeft) pivotLeft();
else        pivotRight();
mode = MODE_PIVOT;
pivotBeganMs = millis();
}

void setup() {
display.begin(16, 2);

uint8_t outputs[] = { R_DIR_A, R_DIR_B, L_DIR_A, L_DIR_B, R_PWM, L_PWM };
for (uint8_t i = 0; i < sizeof(outputs); i++) {
pinMode(outputs[i], OUTPUT);
}

pinMode(IR_LEFT_PIN,  INPUT);
pinMode(IR_RIGHT_PIN, INPUT);
pinMode(ENC_LEFT_PIN,  INPUT_PULLUP);
pinMode(ENC_RIGHT_PIN, INPUT_PULLUP);

display.setCursor(0, 0);
display.print("Press SELECT");
display.setCursor(0, 1);
display.print("to Start Robot");

do {
delay(50);
} while (scanKeypad() != KEY_SELECT);

display.clear();
display.setCursor(0, 0);
display.print("Robot running...");
delay(1000);
display.clear();

runStartMs = millis();
}

void loop() {
sampleEncoder(encL);
sampleEncoder(encR);
refreshScreen();

int leftIR  = digitalRead(IR_LEFT_PIN);
int rightIR = digitalRead(IR_RIGHT_PIN);

if (mode == MODE_DONE) {
halt();
return;
}

if (leftIR == LOW && rightIR == LOW) {
frozenRunMs = millis() - runStartMs;
mode = MODE_DONE;
halt();
return;
}

if (mode == MODE_PIVOT) {
if (millis() - pivotBeganMs < PIVOT_TIME_MS) return;
mode = MODE_FOLLOW;
}

if      (leftIR == LOW  && rightIR == HIGH) beginPivot(true);
else if (leftIR == HIGH && rightIR == LOW)  beginPivot(false);
else if (leftIR == HIGH && rightIR == HIGH) goStraight();

delay(LOOP_PAUSE_MS);
}
