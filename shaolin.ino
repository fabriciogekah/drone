#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include <MPU6050_light.h>

// ===== WIFI =====
const char* ssid = "Shaolin V2";
const char* password = "dubistweltmeister";

// ===== MOTORES =====
#define mFL 25
#define mFR 17
#define mBL 27
#define mBR 18

#define PWMF 20000
#define RES 8

// ===== CONTROLE =====
volatile int throttle = 0, yaw = 0, pitch = 0, roll = 0;
bool armado = false;
bool angleMode = true;

// ===== FAILSAFE =====
unsigned long lastPacket = 0;
#define FAILSAFE_TIME 500

// ===== MPU =====
MPU6050 mpu(Wire);
float angleX=0, angleY=0;
float alpha = 0.98;

// ===== PID =====
float Kp_p=1.8, Ki_p=0.02, Kd_p=3.0;
float Kp_r=1.45, Ki_r=0.05, Kd_r=3.0;

float err_p=0, prev_p=0, sum_p=0;
float err_r=0, prev_r=0, sum_r=0;

// ===== SERVIDOR =====
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// ===== PWM =====
void setupPWM(){
  ledcAttach(mFL, PWMF, RES);
  ledcAttach(mFR, PWMF, RES);
  ledcAttach(mBL, PWMF, RES);
  ledcAttach(mBR, PWMF, RES);

  ledcWrite(mFL,0);
  ledcWrite(mFR,0);
  ledcWrite(mBL,0);
  ledcWrite(mBR,0);
}

void stopMotors(){
  ledcWrite(mFL,0);
  ledcWrite(mFR,0);
  ledcWrite(mBL,0);
  ledcWrite(mBR,0);
}

// ===== WEBSOCKET =====
void onWS(AsyncWebSocket * server, AsyncWebSocketClient * client,
 AwsEventType type, void * arg, uint8_t *data, size_t len){
  if(type == WS_EVT_DATA){

    String msg = "";
    for (size_t i = 0; i < len; i++) {
      msg += (char)data[i];
    }

    if(msg == "ARM"){
      armado = true;
      return;
    }

    if(msg == "DISARM"){
      armado = false;
      stopMotors();
      return;
    }

    if(msg == "MODE"){
      angleMode = !angleMode;
      return;
    }

    sscanf(msg.c_str(), "%d,%d,%d,%d", &throttle, &yaw, &pitch, &roll);
    lastPacket = millis();
  }
}

// ===== LOOP CONTROLE (CORE 0) =====
void controlTask(void *pv){
  const int dt = 20;

  while(true){
    if(!armado){
      stopMotors();
      vTaskDelay(5);
      continue;
    }

    if(millis() - lastPacket > FAILSAFE_TIME){
      throttle = 0;
      yaw = pitch = roll = 0;
      stopMotors();
      vTaskDelay(pdMS_TO_TICKS(dt));
      continue;
    }

    mpu.update();

    // filtro complementar
    float dt_s = dt / 1000.0;
    angleX = alpha*(angleX + mpu.getGyroY()*dt_s) + (1-alpha)*mpu.getAccAngleY();
    angleY = alpha*(angleY + mpu.getGyroX()*dt_s) + (1-alpha)*mpu.getAccAngleX();

    float corr_p=0, corr_r=0;

    if(angleMode){
      err_p = pitch - angleX;
      sum_p = constrain(sum_p + err_p, -100, 100);
      corr_p = Kp_p*err_p + Ki_p*sum_p + Kd_p*(err_p-prev_p);
      prev_p = err_p;

      err_r = roll - angleY;
      sum_r = constrain(sum_r + err_r, -100, 100);
      corr_r = Kp_r*err_r + Ki_r*sum_r + Kd_r*(err_r-prev_r);
      prev_r = err_r;
    } else {
      corr_p = pitch;
      corr_r = roll;
    }

    int fl = throttle - corr_p + corr_r + yaw;
    int fr = throttle - corr_p - corr_r - yaw;
    int bl = throttle + corr_p + corr_r - yaw;
    int br = throttle + corr_p - corr_r + yaw;

    fl = constrain(fl,0,255);
    fr = constrain(fr,0,255);
    bl = constrain(bl,0,255);
    br = constrain(br,0,255);

    ledcWrite(mFL,fl);
    ledcWrite(mFR,fr);
    ledcWrite(mBL,bl);
    ledcWrite(mBR,br);

    // envia telemetria
    String json = "{";
    json += "\"fl\":" + String(fl) + ",";
    json += "\"fr\":" + String(fr) + ",";
    json += "\"bl\":" + String(bl) + ",";
    json += "\"br\":" + String(br) + ",";
    json += "\"armed\":" + String(armado ? 1 : 0) + ",";
    json += "\"mode\":" + String(angleMode ? 1 : 0);
    json += "}";
    ws.textAll(json);

    Serial.println(json);
    Serial.println("Clientes WS: " + String(ws.count()));

    ws.cleanupClients();

    vTaskDelay(pdMS_TO_TICKS(dt));
  }
}

// ===== SETUP =====
void setup(){
  delay(3000);

  Serial.begin(115200);

  Wire.begin();
  mpu.begin();
  delay(1000);
  mpu.calcOffsets();

  setupPWM();

  WiFi.mode(WIFI_OFF);
  delay(100);

  WiFi.mode(WIFI_AP);
  delay(100);

  WiFi.softAP(ssid, password);

  if(!LittleFS.begin()){
  Serial.println("Erro LittleFS");
  return;
  }

  ws.onEvent(onWS);
  server.addHandler(&ws);

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();

  xTaskCreatePinnedToCore(controlTask,"control",5000,NULL,1,NULL,0);
}

void loop(){}