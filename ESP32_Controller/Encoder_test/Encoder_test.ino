#include <Wire.h>
#include <ESP32Servo.h>
#include <AS5600.h>

#define SERIAL Serial

AS5600 as5600;  // Correct class name

void setup() {
  SERIAL.begin(115200);
  Wire.begin(4, 16);

  SERIAL.println(">>>>>>>>>>>>>>>>>>>>>>>>>>> ");
  
  if (as5600.detectMagnet() == 0) {
    while (1) {
      if (as5600.detectMagnet() == 1) {
        SERIAL.print("Current Magnitude: ");
        SERIAL.println(as5600.readMagnitude());
        break;
      } else {
        SERIAL.println("Cannot detect magnet");
      }
      delay(1000);
    }
  }
}

float convertRawAngleToDegrees(word newAngle) {
  return newAngle * 0.087890625;
}

void loop() {
  float angle = convertRawAngleToDegrees(as5600.readAngle());
  SERIAL.println(angle, 2);
  delay(100);
}
