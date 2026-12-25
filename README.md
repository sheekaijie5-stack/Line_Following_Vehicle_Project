# EEEE1027 Line-Following Car

Arduino code for the EEEE1027 project car. The car uses an Arduino Uno Rev3,
an LCD keypad shield, an L298N motor driver, two infrared (IR) sensors and
a wheel encoder.

## Code

### Week 1
- **Arduinoweek1project.ino**: drives the car straight for 10 s, with the time on the LCD

### Week 2
- **Arduinoweek2project.ino**: follows the line for Track Challenge 1 and shows the time and distance on the LCD

### Week 3
- **Arduinoweek3task1.ino**: PID line following with a 3 s stop at 260 cm
- **Arduinoweek3Rampup360.ino**: ramp angle, stop at the top and 360 degree turn (MPU-6050)
- **Arduinoweek3ultrasonicsensor.ino**: stops when an obstacle is detected (HC-SR04)
- **Bluetooth_connect.ino**: controls the car from an Android phone (HC-05)

## How to run
1. Open the program's .ino file in the Arduino IDE. If asked, let it create a folder for the file.
2. Select the Arduino Uno board and the correct port.
3. Click Upload.

For Bluetooth_connect.ino, unplug the HC-05 before uploading, because it shares
pins D0 and D1 with the USB connection.
