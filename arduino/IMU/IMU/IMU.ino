const int ENA=5, IN1=7, IN2=8, ENB=6, IN3=9, IN4=10;
int speed = 200;

void motor(int en, int a, int b, int s) {   // s = -255..255
  digitalWrite(a, s > 0);
  digitalWrite(b, s < 0);
  analogWrite(en, abs(s));
}

void drive(int left, int right) {
  motor(ENA, IN1, IN2, left);
  motor(ENB, IN3, IN4, right);
}

void setup() {
  int pins[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pins) pinMode(p, OUTPUT);
  Serial.begin(9600);
  Serial.println("w=forward s=back a=left d=right x=stop +/- speed");
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'w') drive( speed,  speed);
    if (c == 's') drive(-speed, -speed);
    if (c == 'a') drive(-speed,  speed);   // spin left
    if (c == 'd') drive( speed, -speed);   // spin right
    if (c == 'x') drive(0, 0);
    if (c == '+') speed = min(speed + 25, 255);
    if (c == '-') speed = max(speed - 25, 0);
    if (c != '\n' && c != '\r') { Serial.print(c); Serial.print("  speed="); Serial.println(speed); }
  }
}