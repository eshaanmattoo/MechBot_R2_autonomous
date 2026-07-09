/*
  Sensor Mega I2C scanner
  -----------------------
  Upload this to the sensing Mega when debugging the MPU9250/MPU9255 connection.
  Open Serial Monitor at 115200 baud.

  Arduino Mega I2C pins:
    SDA -> 20
    SCL -> 21

  Common MPU9250/MPU9255 I2C addresses:
    0x68 or 0x69 for the MPU accel/gyro
    0x0C for the AK8963 magnetometer when bypass mode is active
*/

#include <Wire.h>

void enableMpuBypass(byte address) {
  Wire.beginTransmission(address);
  Wire.write(0x6A);  // USER_CTRL
  Wire.write(0x00);  // disable MPU I2C master
  Wire.endTransmission();
  delay(10);

  Wire.beginTransmission(address);
  Wire.write(0x37);  // INT_PIN_CFG
  Wire.write(0x02);  // BYPASS_EN
  Wire.endTransmission();
  delay(10);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) {
    ;  // Wait for native USB boards; harmless on Mega.
  }

  Wire.begin();
  Serial.println("Sensor Mega I2C scanner");
  Serial.println("Expected MPU9250/MPU9255 address is usually 0x68 or 0x69.");
  Serial.println("The scanner will also try to enable bypass so the AK8963 can appear at 0x0C.");
}

void loop() {
  byte foundCount = 0;

  enableMpuBypass(0x68);
  enableMpuBypass(0x69);

  Serial.println("Scanning...");
  for (byte address = 1; address < 127; address++) {
    Wire.beginTransmission(address);
    byte error = Wire.endTransmission();

    if (error == 0) {
      Serial.print("I2C device found at 0x");
      if (address < 16) {
        Serial.print("0");
      }
      Serial.println(address, HEX);
      foundCount++;
    } else if (error == 4) {
      Serial.print("Unknown I2C error at 0x");
      if (address < 16) {
        Serial.print("0");
      }
      Serial.println(address, HEX);
    }
  }

  if (foundCount == 0) {
    Serial.println("No I2C devices found.");
  }
  Serial.println();
  delay(2000);
}
