// EEE309 SENTRA - ESP32 robot: phone buttons + route commands from the laptop
// Wi-Fi network "SENTRA" (password sentra123), control page at http://192.168.4.1
// Commands:  /turn?deg=X  (+ = left)   /go?ms=X  (drive straight)   /status -> busy/idle
//            /trim?v=X  (straight-line balance, try -40..40; put the best value in TRIM below)
// Turns are PIVOT turns (one wheel drives, the other stops) - they need much less force,
// so they work even on 4x AA batteries.
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

// ---------------- pins ----------------
const int ENA = 25, IN1 = 26, IN2 = 27;     // left motor
const int ENB = 33, IN3 = 13, IN4 = 32;     // right motor (IN3/IN4 swapped = correct direction)
const int MPU = 0x68;                       // IMU address

// ---------------- settings ----------------
int   base       = 200;     // straight-line speed (0-255)
int   TURN_SPEED = 180;     // pivot-turn speed (18650 batteries are strong - 255 caused brownouts)
bool  USE_IMU    = false;   // false = turns by time; true = turns by IMU angle
float MS_PER_DEG = 10.0;    // time-based turns: ms per degree (calibrate: old x 90 / real angle)
int   RAMP_MS    = 250;     // soft start: motors speed up over this time (stops current spikes)
int   TRIM       = 20;       // straight-line balance: + = left wheel faster, - = right wheel faster (test with /trim?v=)
float SIGN       = 1;       // IMU only: set to -1 if IMU turns never stop

// ---------------- state ----------------
float yaw = 0, gzOffset = 0, target = 0;
unsigned long lastT = 0, goUntil = 0, turnUntil = 0, moveStart = 0;
int   turnDir = 1;
char  mode = 'x';           // x = stop, w = forward, s = back, g = timed go, t = turn
WebServer server(80);

// ---------------- motors ----------------
void motor(int en, int a, int b, int s) {
  s = constrain(s, -255, 255);
  digitalWrite(a, s > 0);
  digitalWrite(b, s < 0);
  analogWrite(en, abs(s));
}
void drive(int l, int r) { motor(ENA, IN1, IN2, l); motor(ENB, IN3, IN4, r); }

// soft start: 30% -> 100% of the requested speed during the first RAMP_MS of a move
int ramp(int speed) {
  unsigned long t = millis() - moveStart;
  if (t >= (unsigned long)RAMP_MS) return speed;
  return (int)((long)speed * (30 + 70 * (long)t / RAMP_MS) / 100);   // signed maths: works for negative speeds too
}

// pivot turn: dir > 0 = left (right wheel drives), dir < 0 = right (left wheel drives)
void pivot(int dir, int speed) {
  if (dir > 0) drive(0, speed);
  else         drive(speed, 0);
}

// ---------------- IMU ----------------
void wakeIMU() {
  Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission();
  delay(100);
}
int16_t readGz() {
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU, 2);
  uint8_t h = Wire.read(), l = Wire.read();
  return (h << 8) | l;
}
void updateYaw() {
  float dt = (micros() - lastT) / 1e6;
  lastT = micros();
  yaw += SIGN * ((readGz() - gzOffset) / 131.0) * dt;
}

// ---------------- commands ----------------
void startTurn(float deg) {
  if (abs(deg) < 1) return;
  mode = 't';
  moveStart = millis();
  turnDir = (deg > 0) ? 1 : -1;
  if (USE_IMU) target = yaw + deg;
  else         turnUntil = millis() + RAMP_MS / 2 + (unsigned long)(abs(deg) * MS_PER_DEG);   // + time lost in the ramp
}

void command(char c) {
  if (c == 'w') { mode = 'w'; target = yaw; moveStart = millis(); }
  if (c == 's') { mode = 's'; moveStart = millis(); }
  if (c == 'a') startTurn(90);
  if (c == 'd') startTurn(-90);
  if (c == 'x') { mode = 'x'; }
}

// ---------------- phone page ----------------
const char PAGE[] PROGMEM = R"rawliteral(
<html><head><meta name=viewport content='width=device-width'>
<style>button{width:90px;height:70px;font-size:22px;margin:5px}</style></head>
<body style='text-align:center;font-family:sans-serif'><h2>SENTRA</h2>
<button onclick="f('w')">&#8593;</button><br>
<button onclick="f('a')">&#8630; 90</button><button onclick="f('x')">STOP</button><button onclick="f('d')">90 &#8631;</button><br>
<button onclick="f('s')">&#8595;</button>
<p id=y></p>
<script>
function f(c){fetch('/cmd?c='+c)}
setInterval(()=>fetch('/yaw').then(r=>r.text()).then(t=>y.innerText='Yaw: '+t),500)
</script></body></html>
)rawliteral";

// ---------------- setup ----------------
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);   // ignore short voltage dips caused by the motors
  Serial.begin(115200);
  int pins[] = {ENA, IN1, IN2, ENB, IN3, IN4};
  for (int p : pins) pinMode(p, OUTPUT);
  drive(0, 0);

  if (USE_IMU) {
    Wire.begin(21, 22); delay(200); wakeIMU();
    long sum = 0;
    for (int i = 0; i < 500; i++) { sum += readGz(); delay(2); }   // keep still while calibrating
    gzOffset = sum / 500.0;
  }
  lastT = micros();

  WiFi.softAP("SENTRA", "sentra123");
  WiFi.setTxPower(WIFI_POWER_15dBm);            // smaller current bursts, still good range with the antenna
  Serial.print("Open on phone: http://"); Serial.println(WiFi.softAPIP());

  server.on("/",       []() { server.send(200, "text/html", PAGE); });
  server.on("/cmd",    []() { command(server.arg("c")[0]); server.send(200, "text/plain", "ok"); });
  server.on("/yaw",    []() { server.send(200, "text/plain", String(yaw, 1)); });
  server.on("/turn",   []() { startTurn(server.arg("deg").toFloat()); server.send(200, "text/plain", "ok"); });
  server.on("/go",     []() { target = yaw; moveStart = millis(); goUntil = millis() + server.arg("ms").toInt(); mode = 'g';
                              server.send(200, "text/plain", "ok"); });
  server.on("/trim",   []() { if (server.hasArg("v")) TRIM = constrain(server.arg("v").toInt(), -80, 80);
                              server.send(200, "text/plain", "TRIM=" + String(TRIM)); });
  server.on("/status", []() { server.send(200, "text/plain", (mode == 't' || mode == 'g') ? "busy" : "idle"); });
  server.begin();
}

// ---------------- loop ----------------
void loop() {
  server.handleClient();
  if (USE_IMU) updateYaw();
  if (Serial.available()) command(Serial.read());

  float err = target - yaw;

  if (mode == 'w' || mode == 'g') {                         // straight (IMU heading hold if enabled)
    if (mode == 'g' && millis() > goUntil) { drive(0, 0); mode = 'x'; }
    else {
      int c = USE_IMU ? constrain(4 * err, -60, 60) : 0;
      drive(ramp(base - c + TRIM), ramp(base + c - TRIM));
    }
  }
  else if (mode == 's') {
    drive(-ramp(base + TRIM), -ramp(base - TRIM));
  }
  else if (mode == 't' && !USE_IMU) {                        // pivot turn by time
    if (millis() > turnUntil) { drive(0, 0); mode = 'x'; }
    else pivot(turnDir, ramp(TURN_SPEED));
  }
  else if (mode == 't') {                                    // pivot turn by IMU angle
    if (abs(err) < 2) { drive(0, 0); mode = 'x'; }
    else pivot(err > 0 ? 1 : -1, ramp(TURN_SPEED));
  }
  else {
    drive(0, 0);
  }
  delay(5);
}
