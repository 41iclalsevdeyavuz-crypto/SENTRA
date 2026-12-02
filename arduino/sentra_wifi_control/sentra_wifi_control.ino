#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>

const int ENA=25, IN1=26, IN2=27, ENB=33, IN3=13, IN4=32;const int MPU = 0x68;
float yaw = 0, gzOffset = 0, target = 0, SIGN = 1;
unsigned long lastT;
char mode = 'x';
int base = 180;
WebServer server(80);

void motor(int en,int a,int b,int s){ s=constrain(s,-255,255); digitalWrite(a,s>0); digitalWrite(b,s<0); analogWrite(en,abs(s)); }
void drive(int l,int r){ motor(ENA,IN1,IN2,l); motor(ENB,IN3,IN4,r); }

void wakeIMU(){ Wire.beginTransmission(MPU); Wire.write(0x6B); Wire.write(0); Wire.endTransmission(); delay(100); }
int16_t readGz(){
  Wire.beginTransmission(MPU); Wire.write(0x47); Wire.endTransmission(false);
  Wire.requestFrom(MPU,2); uint8_t h=Wire.read(), l=Wire.read(); return (h<<8)|l;
}
void updateYaw(){ float dt=(micros()-lastT)/1e6; lastT=micros(); yaw += SIGN*((readGz()-gzOffset)/131.0)*dt; }

void command(char c){
  if (c=='w'){ mode='w'; target=yaw; }
  if (c=='s'){ mode='s'; }
  if (c=='a'){ mode='t'; target=yaw+90; }
  if (c=='d'){ mode='t'; target=yaw-90; }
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
  Wire.begin(21,22); delay(200); wakeIMU();
  long sum=0; for(int i=0;i<500;i++){ sum+=readGz(); delay(2);} gzOffset=sum/500.0;
  lastT=micros();

  WiFi.softAP("SENTRA", "sentra123");          // network name + password
  WiFi.setTxPower(WIFI_POWER_8_5dBm);          // low power until antenna arrives
  Serial.print("Open on phone: http://"); Serial.println(WiFi.softAPIP());

  server.on("/", [](){ server.send(200,"text/html",PAGE); });
  server.on("/cmd", [](){ command(server.arg("c")[0]); server.send(200,"text/plain","ok"); });
  server.on("/yaw", [](){ server.send(200,"text/plain",String(yaw,1)); });
  server.begin();
}

void loop(){
  server.handleClient();
  updateYaw();
  if (Serial.available()) command(Serial.read());   // USB still works too

  float err = target - yaw;
  if (mode=='w'){ int c=constrain(4*err,-60,60); drive(base-c, base+c); }
  else if (mode=='s') drive(-base,-base);
  else if (mode=='t'){
    if (abs(err)<2){ drive(0,0); mode='x'; }
    else { int s=constrain(3*err,-200,200); if(abs(s)<130) s=(s>0)?130:-130; drive(-s,s); }
  }
  else drive(0,0);
  delay(5);
}