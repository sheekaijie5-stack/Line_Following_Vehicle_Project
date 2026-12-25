#include <LiquidCrystal.h>

// --- LCD Pin Mapping (Safe digital pins: RS, EN, D4, D5, D6, D7) ---
LiquidCrystal lcd(8, 9, 4, 5, 6, 7);

// --- Motor A Pin Mapping (Left Side: OUT1 & OUT2) ---
const int ena = 11;  // Speed control (PWM) - Pin 11
const int in1 = 12;  // Direction 1 - Pin 12
const int in2 = 13;  // Direction 2 - Pin 13

// --- Motor B Pin Mapping (Right Side: OUT3 & OUT4) ---
const int enb = 3;   // Speed control (PWM) - Pin 3
const int in3 = A2;  // Direction 3 - Analog Pin A2
const int in4 = A1;  // Direction 4 - Analog Pin A1

void setup() {
  // Initialize the LCD (16 columns, 2 rows)
  lcd.begin(16, 2);
  
  // Set all motor control pins as outputs
  pinMode(ena, OUTPUT);
  pinMode(in1, OUTPUT);
  pinMode(in2, OUTPUT);
  pinMode(enb, OUTPUT);
  pinMode(in3, OUTPUT);
  pinMode(in4, OUTPUT);

  // Welcome message on LCD
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("4WD Robot Ready");
  lcd.setCursor(0, 1);
  lcd.print("Challenge 10s");
  delay(2000); // Wait 2 seconds before starting the run
}

void loop() {
  // --- START 10-SECOND STRAIGHT LINE RUN ---
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Moving Straight:");

  // Turn on Left Side (Motors 1 & 2)
  digitalWrite(in1, LOW);
  digitalWrite(in2, HIGH);
  analogWrite(ena, 200);   // Speed for left side

  // Turn on Right Side (Motors 3 & 4)
  digitalWrite(in3, LOW);
  digitalWrite(in4, HIGH);
  analogWrite(enb, 205);   // Speed for right side

  // Count for exactly 10 seconds, updating the LCD every 1 second
  for (int i = 1; i <= 10; i++) {
    lcd.setCursor(0, 1);
    lcd.print("Time: ");
    lcd.print(i);
    lcd.print(" sec     "); // Extra spaces clear lingering old text
    delay(1000);             // Wait 1 exact second
  }

  // --- STOP ALL MOTORS AFTER 10 SECONDS ---
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  digitalWrite(in3, LOW);
  digitalWrite(in4, LOW);
  analogWrite(ena, 0);
  analogWrite(enb, 0);

  // Display completion message on LCD
  lcd.clear();
  lcd.setCursor(0, 0);
  lcd.print("Challenge Done!");
  lcd.setCursor(0, 1);
  lcd.print("Time: 10s Elapsed");

  // Halts the loop so the 10-second run executes once per reset button press
  while (true) {
    // Do nothing forever until Arduino reset is pressed
  }
}
