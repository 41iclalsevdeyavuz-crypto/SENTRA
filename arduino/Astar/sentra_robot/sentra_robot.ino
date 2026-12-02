// EEE309 SENTRA - ESP32 robot: phone buttons + route commands from the laptop
// Wi-Fi network "SENTRA" (password sentra123), page at http://192.168.4.1
// New for A*:  /turn?deg=X  (+ = left)   /go?ms=X  (straight, IMU heading hold)   /status -> busy/idle
#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>

const int ENA=25, IN1=26, IN2=27, ENB=33, IN3=13, IN4=32;   // fixed pin order
const int MPU = 0x68;
float yaw = 0, gzOffset = 0, target = 0, SIGN = 1;
unsigned long lastT, goUntil = 0;
char mode = 'x';
int base = 200;

// ---- IMU switch ----
bool  USE_IMU    = false;   // false = ignore IMU: no heading correction, turns by time
float MS_PER_DEG = 5.0;     // calibrate: time for a 90 deg turn (ms) / 90
int   TURN_SPEED = 180;
unsigned long turnUntil = 0;
int turnDir = 1;
WebServer server(80);

void motor(int en,int a,int b,int s){ s=constrain(s,-255,255); digitalWrite(a,s>0); digitalWrite(b,s<0); analogWrite(en,abs(s)); }
void drive(int l,int r){ motor(ENA,IN1,IN2,l); motor(ENB,IN3,IN4,r); }

void wakeIMU(){ Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(); delay(100); }
int16_t readGz(){
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU,2); uint8_t h=Wire.read(), l=Wire.read(); return (h<<8)|l;
}
void updateYaw(){ float dt=(micros()-lastT)/1e6; lastT=micros(); yaw += SIGN*((readGz()-gzOffset)/131.0)*dt; }

void startTurn(float deg){
  mode = 't';
  if (USE_IMU) target = yaw + deg;
  else { turnDir = (deg > 0) ? 1 : -1; turnUntil = millis() + (unsigned long)(abs(deg) * MS_PER_DEG); }
}

void command(char c){
  if (c=='w'){ mode='w'; target=yaw; }
  if (c=='s'){ mode='s'; }
  if (c=='a') startTurn(90);
  if (c=='d') startTurn(-90);
  if (c=='x'){ mode='x'; }
}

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

void setup(){
  Serial.begin(115200);
  int pins[]={ENA,IN1,IN2,ENB,IN3,IN4}; for(int p:pins) pinMode(p,OUTPUT);
  if (USE_IMU){
    Wire.begin(21,22); delay(200); wakeIMU();
    long sum=0; for(int i=0;i<500;i++){ sum+=readGz(); delay(2);} gzOffset=sum/500.0;
  }
  lastT=micros();

  WiFi.softAP("SENTRA", "sentra123");
  WiFi.setTxPower(WIFI_POWER_8_5dBm);          // low power until the antenna arrives
  Serial.print("Open on phone: http://"); Serial.println(WiFi.softAPIP());

  server.on("/", [](){ server.send(200,"text/html",PAGE); });
  server.on("/cmd", [](){ command(server.arg("c")[0]); server.send(200,"text/plain","ok"); });
  server.on("/yaw", [](){ server.send(200,"text/plain",String(yaw,1)); });
  server.on("/turn", [](){ startTurn(server.arg("deg").toFloat()); server.send(200,"text/plain","ok"); });
  server.on("/go", [](){ target = yaw; goUntil = millis() + server.arg("ms").toInt(); mode='g'; server.send(200,"text/plain","ok"); });
  server.on("/status", [](){ server.send(200,"text/plain", (mode=='t'||mode=='g') ? "busy" : "idle"); });
  server.begin();
}

void loop(){
  server.handleClient();
  if (USE_IMU) updateYaw();
  if (Serial.available()) command(Serial.read());

  float err = target - yaw;
  if (mode=='w' || mode=='g'){                                  // straight with heading hold
    if (mode=='g' && millis() > goUntil){ drive(0,0); mode='x'; }
    else { int c = USE_IMU ? constrain(4*err,-60,60) : 0; drive(base-c, base+c); }
  }
  else if (mode=='s') drive(-base,-base);
  else if (mode=='t' && !USE_IMU){                              // turn by time
    if (millis() > turnUntil){ drive(0,0); mode='x'; }
    else drive(-turnDir*TURN_SPEED, turnDir*TURN_SPEED);
  }
  else if (mode=='t'){                                          // turn by IMU angle
    if (abs(err)<2){ drive(0,0); mode='x'; }
    else { int s=constrain(3*err,-200,200); if(abs(s)<150) s=(s>0)?150:-150; drive(-s,s); }
  }
  else drive(0,0);
  delay(5);
}