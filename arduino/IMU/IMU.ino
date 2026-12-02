#include <Wire.h>
#include <math.h>
const int MPU = 0x68;
float yaw = 0;
unsigned long lastT;

void setup() {
  Serial.begin(115200);
  Wire.begin(); 
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(); // wake up
  Wire.beginTransmission(MPU); Wire.write(0x75); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 1);
  Serial.print("WHO_AM_I = 0x"); Serial.println(Wire.read(), HEX);   // expect 68
  lastT = millis();
}

void loop() {
  Wire.beginTransmission(MPU); Wire.write(0x3B); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 14);
  int16_t ax = Wire.read()<<8 | Wire.read();
  int16_t ay = Wire.read()<<8 | Wire.read();
  int16_t az = Wire.read()<<8 | Wire.read();
  Wire.read(); Wire.read();                           // skip temperature
  Wire.read(); Wire.read(); Wire.read(); Wire.read(); // skip gyro X, Y
  int16_t gz = Wire.read()<<8 | Wire.read();

  float dt = (millis() - lastT) / 1000.0; lastT = millis();
  float roll  = atan2(ay, az) * 180 / PI;
  float pitch = atan2(-ax, sqrt((float)ay*ay + (float)az*az)) * 180 / PI;
  yaw += (gz / 131.0) * dt;

  Serial.print("Roll ");   Serial.print(roll, 1);
  Serial.print("  Pitch "); Serial.print(pitch, 1);
  Serial.print("  Yaw ");   Serial.println(yaw, 1);
  delay(50);
}