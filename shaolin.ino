#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <LittleFS.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <Preferences.h>

// ===== WIFI =====
const char* ssid = "Shaolin V2";
const char* password = "dubistweltmeister";

// ===== MOTORES =====
#define mFL 25
#define mFR 18
#define mBL 12
#define mBR 17

#define PWMF 20000
#define RES 8

// ===== AJUSTES GERAIS =====
#define LOOP_MS           10      // periodo do loop de controle (ms)
#define REF_DT            0.02f   // periodo em que os ganhos PID originais foram ajustados (20 ms)
#define FILTER_TAU        0.98f   // constante de tempo do filtro complementar (s) - equivale ao alpha 0.98 @ 20 ms
#define FAILSAFE_TIME     500     // ms sem pacote de controle -> desarma
#define MIN_THROTTLE      8       // armado, mas abaixo disso os motores ficam desligados
#define ARM_MAX_THROTTLE  10      // so arma com throttle <= isso
#define TELEMETRY_MS      100     // telemetria a 10 Hz

// ===== IMU =====
#define MPU_ADDR          0x68
#define IMU_DLPF_CFG      3       // filtro interno do MPU6050: 3 = ~44 Hz
#define CALIB_SAMPLES     128     // amostras paradas seguidas para calibrar
#define CALIB_MOVE_DPS    3.0f    // variacao do giro entre amostras que conta como "mexeu"
#define CALIB_TIMEOUT_MS  8000

// ===== ESTADO DE CONTROLE =====
volatile int throttle = 0, yaw = 0, pitch = 0, roll = 0;   // comandos dos sticks (-100..100, throttle 0..255)
volatile bool armado = false;
volatile bool angleMode = true;
volatile bool failsafe = false;          // true se o ultimo desarme foi por perda de sinal
volatile unsigned long lastPacket = 0;

// ===== MPU =====
MPU6050 mpu(Wire);
volatile bool imuOk = false;
volatile bool calibrated = false;
volatile bool calibrating = false;
volatile bool calibRequest = true;       // calibra no boot
volatile bool orientOk = false;          // eixo "cima" bate com a gravidade na calibracao

float gBias[3] = {0,0,0};                // vies do giroscopio (eixos do sensor, graus/s)
float aAvg[3]  = {0,0,1};                // media do acelerometro parado (eixos do sensor, g)
float pitchTrim = 0, rollTrim = 0;       // ajuste de "nivelado" (graus)

float angP = 0, angR = 0;                // atitude estimada: pitch + = nariz p/ baixo, roll + = lado direito p/ baixo

// ===== ORIENTACAO DO SENSOR =====
// Codigos de eixo do sensor: 0:+X 1:-X 2:+Y 3:-Y 4:+Z 5:-Z
// fwd = eixo do sensor que aponta para a FRENTE do drone
// up  = eixo do sensor que aponta para CIMA
// Padrao (0, 4): X para frente, Z para cima (igual ao codigo original).
struct Orient { int8_t m[3][3]; };       // corpo = m * sensor  (linhas: frente, esquerda, cima)
Orient orient;
volatile uint8_t orientFwd = 0, orientUp = 4;
portMUX_TYPE orientMux = portMUX_INITIALIZER_UNLOCKED;

// ===== PID =====
float Kp_p=1.8, Ki_p=0.02, Kd_p=3.0;
float Kp_r=1.45, Ki_r=0.05, Kd_r=3.0;
float maxAngle = 30.0;                   // angulo maximo (graus) com o stick no fundo, modo ANGLE

float sum_p=0, sum_r=0;

Preferences prefs;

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

void resetPID(){
  sum_p = 0;
  sum_r = 0;
}

// ===== ORIENTACAO: MATEMATICA =====
static bool validOrient(int f, int u){
  return f >= 0 && f <= 5 && u >= 0 && u <= 5 && (f / 2) != (u / 2);
}

static void axisVec(int code, int v[3]){
  v[0] = v[1] = v[2] = 0;
  v[code / 2] = (code & 1) ? -1 : 1;
}

static Orient buildOrient(int fwd, int up){
  int f[3], u[3], l[3];
  axisVec(fwd, f);
  axisVec(up, u);
  // esquerda = cima x frente  (corpo: X frente, Y esquerda, Z cima)
  l[0] = u[1]*f[2] - u[2]*f[1];
  l[1] = u[2]*f[0] - u[0]*f[2];
  l[2] = u[0]*f[1] - u[1]*f[0];
  Orient o;
  for(int j = 0; j < 3; j++){
    o.m[0][j] = f[j];
    o.m[1][j] = l[j];
    o.m[2][j] = u[j];
  }
  return o;
}

static void toBody(const Orient &o, const float s[3], float b[3]){
  for(int i = 0; i < 3; i++){
    b[i] = o.m[i][0]*s[0] + o.m[i][1]*s[1] + o.m[i][2]*s[2];
  }
}

// mesmas formulas da biblioteca (getAccAngleX/Y), mas sobre o vetor ja no referencial do drone
static float accPitchDeg(const float b[3]){
  return -atan2f(b[0], sqrtf(b[1]*b[1] + b[2]*b[2])) * RAD_TO_DEG;
}
static float accRollDeg(const float b[3]){
  return atan2f(b[1], sqrtf(b[0]*b[0] + b[2]*b[2])) * RAD_TO_DEG;
}

static Orient getOrient(){
  Orient o;
  portENTER_CRITICAL(&orientMux);
  o = orient;
  portEXIT_CRITICAL(&orientMux);
  return o;
}

// recalcula o "nivelado" e a checagem da gravidade com a orientacao atual
static void recomputeTrim(){
  if(!calibrated){
    pitchTrim = 0;
    rollTrim = 0;
    orientOk = false;
    return;
  }
  Orient o = getOrient();
  float b[3];
  toBody(o, aAvg, b);
  pitchTrim = accPitchDeg(b);
  rollTrim  = accRollDeg(b);
  orientOk  = (b[2] > 0.8f);   // parado e nivelado, "cima" deve apontar contra a gravidade
}

static void applyOrientation(int f, int u){
  Orient o = buildOrient(f, u);
  portENTER_CRITICAL(&orientMux);
  orient = o;
  portEXIT_CRITICAL(&orientMux);
  orientFwd = f;
  orientUp = u;
  recomputeTrim();
}

// ===== CONFIG NA FLASH =====
void loadConfig(){
  Kp_p = prefs.getFloat("kp_p", Kp_p);
  Ki_p = prefs.getFloat("ki_p", Ki_p);
  Kd_p = prefs.getFloat("kd_p", Kd_p);
  Kp_r = prefs.getFloat("kp_r", Kp_r);
  Ki_r = prefs.getFloat("ki_r", Ki_r);
  Kd_r = prefs.getFloat("kd_r", Kd_r);
  maxAngle = prefs.getFloat("maxAng", maxAngle);

  int f = prefs.getUChar("fwd", 0);
  int u = prefs.getUChar("up", 4);
  if(!validOrient(f, u)){ f = 0; u = 4; }
  applyOrientation(f, u);
}

// ===== PRONTO PARA ARMAR? (0 = sim; senao, o motivo) =====
// 1 throttle alto | 2 sem sinal | 3 IMU falhou | 4 calibrando | 6 calibracao pendente | 7 orientacao incompativel
int armBlocker(){
  if(!imuOk) return 3;
  if(calibrating) return 4;
  if(!calibrated) return 6;
  if(!orientOk) return 7;
  if(millis() - lastPacket > FAILSAFE_TIME) return 2;
  if(throttle > ARM_MAX_THROTTLE) return 1;
  return 0;
}

// ===== WEBSOCKET =====
void onWS(AsyncWebSocket * s, AsyncWebSocketClient * client,
 AwsEventType type, void * arg, uint8_t *data, size_t len){
  if(type != WS_EVT_DATA) return;

  AwsFrameInfo *info = (AwsFrameInfo*)arg;
  if(!(info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT)) return;
  if(len == 0 || len > 40) return;

  char msg[48];
  memcpy(msg, data, len);
  msg[len] = 0;

  if(strcmp(msg, "ARM") == 0){
    if(armBlocker() == 0){
      failsafe = false;
      armado = true;
    }
    return;
  }

  if(strcmp(msg, "DISARM") == 0){
    armado = false;
    failsafe = false;
    stopMotors();
    return;
  }

  if(strcmp(msg, "MODE") == 0){ angleMode = !angleMode; return; }
  if(strcmp(msg, "MODE:1") == 0){ angleMode = true; return; }
  if(strcmp(msg, "MODE:0") == 0){ angleMode = false; return; }

  int t, y, p, r;
  if(sscanf(msg, "%d,%d,%d,%d", &t, &y, &p, &r) == 4){
    throttle = constrain(t, 0, 255);
    yaw      = constrain(y, -100, 100);
    pitch    = constrain(p, -100, 100);
    roll     = constrain(r, -100, 100);
    lastPacket = millis();
  }
}

// ===== ROTAS HTTP =====
static bool parseParam(AsyncWebServerRequest *r, const char* name, float lo, float hi, float &out){
  if(!r->hasParam(name)) return false;
  const char* s = r->getParam(name)->value().c_str();
  char *end = NULL;
  float f = strtof(s, &end);
  if(end == s) return false;
  while(*end == ' ') end++;
  if(*end != '\0') return false;
  if(!(f >= lo && f <= hi)) return false;   // tambem rejeita NaN e infinito
  out = f;
  return true;
}

void handleGetConfig(AsyncWebServerRequest *r){
  char buf[320];
  snprintf(buf, sizeof(buf),
    "{\"kp_p\":%.3f,\"ki_p\":%.3f,\"kd_p\":%.3f,"
    "\"kp_r\":%.3f,\"ki_r\":%.3f,\"kd_r\":%.3f,"
    "\"maxAngle\":%.1f,\"fwd\":%d,\"up\":%d,\"imu\":%d}",
    Kp_p, Ki_p, Kd_p, Kp_r, Ki_r, Kd_r, maxAngle,
    (int)orientFwd, (int)orientUp, imuOk ? 1 : 0);
  r->send(200, "application/json", buf);
}

void handleSetPID(AsyncWebServerRequest *r){
  if(armado){
    r->send(409, "text/plain; charset=utf-8", "Desarme o drone antes de salvar.");
    return;
  }

  const char* names[7] = {"kp_p","ki_p","kd_p","kp_r","ki_r","kd_r","maxAngle"};
  float v[7];
  for(int i = 0; i < 7; i++){
    float lo = 0, hi = 100;
    if(i == 6){ lo = 5; hi = 60; }
    if(!parseParam(r, names[i], lo, hi, v[i])){
      String m = String("Valor invalido: ") + names[i];
      r->send(400, "text/plain; charset=utf-8", m);
      return;
    }
  }

  Kp_p = v[0]; Ki_p = v[1]; Kd_p = v[2];
  Kp_r = v[3]; Ki_r = v[4]; Kd_r = v[5];
  maxAngle = v[6];

  prefs.putFloat("kp_p", Kp_p);
  prefs.putFloat("ki_p", Ki_p);
  prefs.putFloat("kd_p", Kd_p);
  prefs.putFloat("kp_r", Kp_r);
  prefs.putFloat("ki_r", Ki_r);
  prefs.putFloat("kd_r", Kd_r);
  prefs.putFloat("maxAng", maxAngle);

  r->send(200, "text/plain; charset=utf-8", "ok");
}

void handleSetOrient(AsyncWebServerRequest *r){
  if(armado){
    r->send(409, "text/plain; charset=utf-8", "Desarme o drone antes de mudar a orientacao.");
    return;
  }
  float f, u;
  if(!parseParam(r, "fwd", 0, 5, f) || !parseParam(r, "up", 0, 5, u)){
    r->send(400, "text/plain; charset=utf-8", "Parametros invalidos.");
    return;
  }
  int fi = (int)f, ui = (int)u;
  if(!validOrient(fi, ui)){
    r->send(400, "text/plain; charset=utf-8", "Frente e cima precisam ser eixos diferentes.");
    return;
  }
  applyOrientation(fi, ui);
  prefs.putUChar("fwd", fi);
  prefs.putUChar("up", ui);
  r->send(200, "text/plain; charset=utf-8", "ok");
}

void handleCalibrate(AsyncWebServerRequest *r){
  if(armado){
    r->send(409, "text/plain; charset=utf-8", "Desarme o drone antes de calibrar.");
    return;
  }
  if(!imuOk){
    r->send(409, "text/plain; charset=utf-8", "MPU6050 nao encontrado.");
    return;
  }
  calibRequest = true;
  r->send(200, "text/plain; charset=utf-8", "ok");
}

// ===== TELEMETRIA =====
static void sendTelemetry(int fl, int fr, int bl, int br){
  if(ws.count() > 0){
    char buf[220];
    snprintf(buf, sizeof(buf),
      "{\"fl\":%d,\"fr\":%d,\"bl\":%d,\"br\":%d,\"armed\":%d,\"mode\":%d,"
      "\"blk\":%d,\"fs\":%d,\"pitch\":%.1f,\"roll\":%.1f}",
      fl, fr, bl, br, armado ? 1 : 0, angleMode ? 1 : 0,
      armBlocker(), failsafe ? 1 : 0, angP, angR);
    ws.textAll(buf);
  }
  ws.cleanupClients();
}

// ===== LOOP CONTROLE (CORE 0) =====
void controlTask(void *pv){
  TickType_t lastWake = xTaskGetTickCount();
  unsigned long lastUs = micros();
  unsigned long lastTelem = 0;

  bool wasArmed = false;
  bool lastMode = angleMode;

  // calibracao
  float gSum[3] = {0,0,0}, aSum[3] = {0,0,0}, prevG[3] = {0,0,0};
  int calibCount = 0;
  unsigned long calibStart = 0;

  while(true){
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(LOOP_MS));

    // dt real
    unsigned long nowUs = micros();
    float dt = (nowUs - lastUs) * 1e-6f;
    lastUs = nowUs;
    dt = constrain(dt, 0.001f, 0.05f);
    unsigned long nowMs = millis();

    // --- failsafe: perdeu o sinal -> desarma e exige ARM de novo (com throttle baixo)
    if(armado && (nowMs - lastPacket > FAILSAFE_TIME)){
      armado = false;
      failsafe = true;
      throttle = 0;
      yaw = pitch = roll = 0;
      stopMotors();
    }

    // --- leitura do IMU (sempre, armado ou nao)
    float sAcc[3] = {0,0,0}, sGyr[3] = {0,0,0};
    if(imuOk){
      mpu.update();
      sAcc[0] = mpu.getAccX();  sAcc[1] = mpu.getAccY();  sAcc[2] = mpu.getAccZ();
      sGyr[0] = mpu.getGyroX(); sGyr[1] = mpu.getGyroY(); sGyr[2] = mpu.getGyroZ();
    }

    // --- calibracao (drone desarmado e parado)
    if(calibRequest && !armado && !calibrating && imuOk){
      calibRequest = false;
      calibrating = true;
      calibrated = false;
      orientOk = false;
      calibCount = 0;
      for(int i = 0; i < 3; i++){ gSum[i] = 0; aSum[i] = 0; }
      calibStart = nowMs;
    }

    if(calibrating){
      bool moved = false;
      if(calibCount > 0){
        for(int i = 0; i < 3; i++){
          if(fabsf(sGyr[i] - prevG[i]) > CALIB_MOVE_DPS) moved = true;
        }
      }
      for(int i = 0; i < 3; i++) prevG[i] = sGyr[i];

      if(moved){
        calibCount = 0;
        for(int i = 0; i < 3; i++){ gSum[i] = 0; aSum[i] = 0; }
      } else {
        for(int i = 0; i < 3; i++){ gSum[i] += sGyr[i]; aSum[i] += sAcc[i]; }
        calibCount++;
      }

      if(calibCount >= CALIB_SAMPLES){
        for(int i = 0; i < 3; i++){
          gBias[i] = gSum[i] / calibCount;
          aAvg[i]  = aSum[i] / calibCount;
        }
        calibrated = true;
        calibrating = false;
        recomputeTrim();
      } else if(nowMs - calibStart > CALIB_TIMEOUT_MS){
        calibrating = false;   // falhou: continua sem calibracao (bloqueia o ARM)
      }
    }

    // --- atitude
    if(imuOk && !calibrating){
      Orient o = getOrient();
      float g[3] = { sGyr[0]-gBias[0], sGyr[1]-gBias[1], sGyr[2]-gBias[2] };
      float gb[3], ab[3];
      toBody(o, g, gb);
      toBody(o, sAcc, ab);

      float accP = accPitchDeg(ab) - pitchTrim;
      float accR = accRollDeg(ab) - rollTrim;
      float rateR = gb[0];   // giro em torno do eixo da frente
      float rateP = gb[1];   // giro em torno do eixo da esquerda

      if(armado){
        float alpha = FILTER_TAU / (FILTER_TAU + dt);
        angP = alpha*(angP + rateP*dt) + (1-alpha)*accP;
        angR = alpha*(angR + rateR*dt) + (1-alpha)*accR;
      } else {
        angP = accP;       // desarmado: segue o acelerometro (comeca o voo ja alinhado)
        angR = accR;
      }

      // --- controle
      int fl = 0, fr = 0, bl = 0, br = 0;

      if(armado){
        if(!wasArmed || angleMode != lastMode) resetPID();

        if(throttle < MIN_THROTTLE){
          resetPID();          // sem throttle: motores desligados e PID zerado
        } else {
          float corr_p = 0, corr_r = 0;

          if(angleMode){
            float scale = maxAngle / 100.0f;
            float err_p = pitch*scale - angP;
            float err_r = roll*scale  - angR;

            sum_p = constrain(sum_p + err_p*(dt/REF_DT), -100, 100);
            sum_r = constrain(sum_r + err_r*(dt/REF_DT), -100, 100);

            // D sobre a taxa do giroscopio (derivada do erro = -taxa), nas mesmas unidades do original
            float d_p = -rateP * REF_DT;
            float d_r = -rateR * REF_DT;

            corr_p = Kp_p*err_p + Ki_p*sum_p + Kd_p*d_p;
            corr_r = Kp_r*err_r + Ki_r*sum_r + Kd_r*d_r;
          } else {
            corr_p = pitch;
            corr_r = roll;
          }

          float t = throttle;
          fl = constrain((int)lroundf(t - corr_p + corr_r + yaw), 0, 255);
          fr = constrain((int)lroundf(t - corr_p - corr_r - yaw), 0, 255);
          bl = constrain((int)lroundf(t + corr_p + corr_r - yaw), 0, 255);
          br = constrain((int)lroundf(t + corr_p - corr_r + yaw), 0, 255);
        }
      } else {
        resetPID();
      }

      wasArmed = armado;
      lastMode = angleMode;

      if(armado){
        ledcWrite(mFL, fl);
        ledcWrite(mFR, fr);
        ledcWrite(mBL, bl);
        ledcWrite(mBR, br);
      } else {
        stopMotors();
      }

      if(nowMs - lastTelem >= TELEMETRY_MS){
        lastTelem = nowMs;
        sendTelemetry(fl, fr, bl, br);
      }
    } else {
      // sem IMU ou calibrando: nunca armado
      armado = false;
      wasArmed = false;
      stopMotors();
      if(nowMs - lastTelem >= TELEMETRY_MS){
        lastTelem = nowMs;
        sendTelemetry(0, 0, 0, 0);
      }
    }
  }
}

// ===== SETUP =====
void setup(){
  Serial.begin(115200);

  setupPWM();                       // motores em zero o quanto antes

  prefs.begin("shaolin", false);
  loadConfig();

  Wire.begin();
  Wire.setClock(400000);

  for(int i = 0; i < 5 && !imuOk; i++){
    imuOk = (mpu.begin() == 0);
    if(!imuOk) delay(200);
  }

  if(imuOk){
    Wire.beginTransmission(MPU_ADDR);   // filtro digital interno (DLPF)
    Wire.write(0x1A);
    Wire.write(IMU_DLPF_CFG);
    Wire.endTransmission();
    delay(100);
  } else {
    Serial.println("MPU6050 nao encontrado");
  }

  WiFi.softAP(ssid,password);

  if(!LittleFS.begin()){
    Serial.println("Erro LittleFS");
  }

  ws.onEvent(onWS);
  server.addHandler(&ws);

  server.on("/getConfig", HTTP_GET, handleGetConfig);
  server.on("/setPID", HTTP_GET, handleSetPID);
  server.on("/setOrient", HTTP_GET, handleSetOrient);
  server.on("/calibrate", HTTP_GET, handleCalibrate);

  server.serveStatic("/", LittleFS, "/").setDefaultFile("index.html");
  server.begin();

  xTaskCreatePinnedToCore(controlTask,"control",6144,NULL,1,NULL,0);
}

void loop(){}
