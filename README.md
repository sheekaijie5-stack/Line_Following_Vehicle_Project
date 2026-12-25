Arduino code for the EEEE1027 project car. The car uses an Arduino Uno Rev3,
an LCD keypad shield, an L298N motor driver, two infrared (IR) sensors and
a wheel encoder.

## Code

### Week 1
- **W1_LCD_Countdown**: shows a 10 s countdown on the LCD
- **W1_Straight_Run**: drives the car straight for 10 s

### Week 2
- **W2_Wheel_Encoder**: measures distance and shows it on the LCD
- **W2_Line_Following**: follows the line for Track Challenge 

### Week 3
- **W3_Task1_PID**: PID line following with a 3 s stop at 260 cm
- **W3_Task2_Ramp**: ramp angle, stop at the top and 360 degree turn (MPU-6050)
- **W3_Task3_Obstacle**: stops when an obstacle is detected (HC-SR04)
- **W3_Task4_Bluetooth**: controls the car from a (android only) phone (HC-05)

## How to run
1. Open the program's .ino file in the Arduino IDE.
2. Select the Arduino Uno board and the correct port.
3. Click Upload.

For W3_Task4_Bluetooth, unplug the HC-05 before uploading, because it shares
pins D0 and D1 with the USB connection.
