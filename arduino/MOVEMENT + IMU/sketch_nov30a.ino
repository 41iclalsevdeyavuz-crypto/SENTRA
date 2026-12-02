#include <Wire.h>
const int ENA=25, IN1=26, IN2=27, ENB=33, IN3=32, IN4=13;   // use your fixed pin order
const int MPU = 0x68;
float yaw = 0, gzOffset = 0, target = 0;
unsigned long lastT;
char mode = 'x';
int base = 180;          // driving speed
float SIGN = 1;          // set to -1 if corrections go the wrong way

// ---------- motors ----------
void motor(int en, int a, int b, int s) {
  s = constrain(s, -255, 255);
  digitalWrite(a, s > 0); digitalWrite(b, s < 0); analogWrite(en, abs(s));
}
void drive(int l, int r) { motor(ENA,IN1,IN2,l); motor(ENB,IN3,IN4,r); }

// ---------- IMU ----------
void wakeIMU() { Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(); delay(100); }
int16_t readGz() {
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  uint8_t h = Wire.read(), l = Wire.read();
  return (h << 8) | l;
}
void updateYaw() {
  float dt = (micros() - lastT) / 1e6; lastT = micros();
  yaw += SIGN * ((readGz() - gzOffset) / 131.0) * dt;
}

// ---------- setup ----------
void setup() {
  Serial.begin(115200);
  int pins[] = {ENA,IN1,IN2,ENB,IN3,IN4};
  for (int p : pins) pinMode(p, OUTPUT);
  Wire.begin(21, 22); delay(200); wakeIMU();

  Serial.println("Calibrating gyro... keep still");
  long sum = 0;
  for (int i = 0; i < 500; i++) { sum += readGz(); delay(2); }
  gzOffset = sum / 500.0;
  lastT = micros();
  Serial.println("Ready: w=straight  a=turn left 90  d=turn right 90  s=back  x=stop");
}

// ---------- loop ----------
void loop() {
  updateYaw();

  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'w') { mode = 'w'; target = yaw; }
    if (c == 's') { mode = 's'; }
    if (c == 'a') { mode = 't'; target = yaw + 90; }
    if (c == 'd') { mode = 't'; target = yaw - 90; }
    if (c == 'x') { mode = 'x'; }
  }

  float err = target - yaw;

  if (mode == 'w') {                       // straight with heading hold
    int c = constrain(4 * err, -60, 60);
    drive(base - c, base + c);
  }
  else if (mode == 's') drive(-base, -base);
  else if (mode == 't') {                  // turn in place to target
    if (abs(err) < 2) { drive(0, 0); mode = 'x'; Se-rial.println("Turn done"); }
    else {
      int s = constrain(3 * err, -200, 200);
      if (abs(s) < 130) s = (s > 0) ? 130 : -130;   // minimum to overcome friction
      drive(-s, s);
    }
  }
  else drive(0, 0);

  static unsigned long p = 0;
  if (millis() - p > 200) { p = millis(); Serial.printf("mode=%c yaw=%6.1f target=%6.1f\n", mode, yaw, target); }
  delay(5);
}