/*
  === BlueBondBD RS485 Node + WiFiManager (2-core, Wi-Fi + SIM800L) ===
  - WiFi POST:  https://bk.bluebondbd.com/api/sensor-monitor/store
  - GSM POST:   http://ibdcrm.ussrms.xyz/bluebnd_create.php   (HTTP, not HTTPS)
  - Uses DO temperature for T (ignore other temps)
  - Core 0: WiFiManager + HTTP server + async WiFi/GSM POST
  - Core 1: Sensor polling + console commands

  Fields:
  - A  → sensor NH4 (TAN, from JXBS NH4 probe)
  - cA → calculated NH3 (toxic unionized ammonia) from EC + DO + pH + Temp (from DO)
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WebServer.h>
#include <WiFiManager.h>           // by tzapu
#include <ctype.h>                 // for isspace()
#include <math.h>                  // for pow()

// ====== GSM / SIM800L (NEW) ======
#define TINY_GSM_MODEM_SIM800
#include <TinyGsmClient.h>

// ================= USER CONFIG =================
static const char* API_URL   = "https://bk.bluebondbd.com/api/sensor-monitor/store";    // WiFi URL
static const char* SENSOR_ID = "BB-SEN-002";
static const char* API_TOKEN = "Qz9XpL8*";

// GSM (SIM800L) target URL (same payload as WiFi)
static const char* GSM_HOST  = "ibdcrm.ussrms.xyz";  // SIM URL (HTTP)
static const uint16_t GSM_PORT = 80;                 // HTTP port
static const char* GSM_PATH  = "/bluebnd_create.php";

// ====== SIM800L pins & baud (assumed) ======
#define MODEM_TX   27
#define MODEM_RX   26
#define MODEM_BAUD 9600

// ================= RS485 / Modbus =================
#define NH4_DEBUG 0
#define TX2_PIN 16
#define RX2_PIN 17
HardwareSerial& RS485 = Serial2;

static const uint32_t MODBUS_BAUD = 9600;
static const uint8_t  MODBUS_PAR  = SERIAL_8N1;
static const uint8_t  FC_READ_HOLDING = 0x03;
static const uint8_t  FC_WRITE_SINGLE = 0x06;

static const uint16_t REG_TEMP   = 0x0001;
static const uint16_t REG_VALUE  = 0x0002;
static const uint16_t REG_ADDR   = 0x0100;

static const uint8_t SLAVE_EC  = 1;
static const uint8_t SLAVE_DO  = 2;
static const uint8_t SLAVE_PH  = 3;
static const uint8_t SLAVE_NH4 = 4;

static float      TDS_FACTOR        = 0.64f;
static const uint32_t RX_TIMEOUT_MS = 200;
static const uint32_t POLL_MS       = 1000;

// ================= TYPES =================
struct ECReading  { bool ok=false; uint16_t raw_ec_word=0,  raw_temp_word=0; float ec_uS=NAN,   tempC=NAN; };
struct DOReading  { bool ok=false; uint16_t raw_do_word=0,  raw_temp_word=0; float do_mgL=NAN,  tempC=NAN; };
struct PHReading  { bool ok=false; uint16_t raw_ph_word=0;                     float pH=NAN; };
struct NH4Reading { bool ok=false; uint16_t raw_nh4_word=0, raw_temp_word=0;   float nh4_ppm=NAN, tempC=NAN; };

struct Snapshot {
  bool  ec_ok;   float ec_uS;
  bool  do_ok;   float do_mgL; float do_tempC;   // Temp from DO only
  bool  ph_ok;   float ph_val;
  bool  nh4_ok;  float nh4_ppm;
  float tds_mgL; float sal_gL;

  // cA = calculated toxic NH3 (ppm) from EC + DO + pH + Temp (no TAN)
  bool  nh3_ok;
  float nh3_mgL;   // treated as cA in payload
};

// ================= GLOBALS =================
static ECReading  gEC;
static DOReading  gDO;
static PHReading  gPH;
static NH4Reading gNH4;
static uint32_t   gLastUpdateMs = 0;

portMUX_TYPE gMux = portMUX_INITIALIZER_UNLOCKED;
static Snapshot gSnap;

// For async POST task
static Snapshot gPostSnap;
static bool     gPostPending = false;

// --- WiFiManager / WebServer globals ---
WebServer   server(80);
WiFiManager wm;
static volatile bool gPortalRequested = false;   // set by HTTP handler, acted on in TaskCore0

// --- GSM / SIM800L globals (NEW) ---
HardwareSerial ModemSerial(1);
TinyGsm        modem(ModemSerial);
TinyGsmClient  gsmClient(modem);   // NON-secure, HTTP only

static bool   gModemInitialized = false;
static String gGprsApn;

// Optional: force APN instead of auto-detect.
// Leave empty "" to use detectApnForBangladesh().
static const char* FORCE_APN = "";

// ================= Small helpers =================
static inline float clampf(float x, float lo, float hi){
  if(x < lo) return lo;
  if(x > hi) return hi;
  return x;
}

static inline float toCelsius(uint16_t raw){ return (int16_t)raw/10.0f; }

// JSON helper: number or null (valid JSON; no NaN)
static String numOrNull(float v, int decimals=2){
  if(isfinite(v)){
    char buf[24];
    dtostrf(v, 0, decimals, buf);
    int i=0; while(buf[i]==' ') i++;
    return String(buf + i);
  }
  return "null";
}

// === cA: Calculate toxic NH3 (ppm-like index) from EC, DO, Temp, pH
// - NO use of TAN/NH4 sensor (A)
// - Uses an exponential model (T, pH, DO) + EC as load modifier
// - Adds smoothing so values change gradually between pushes
static float calcNH3FromSensors(float ec_uS, float do_mgL, float tempC, float pH){
  // Keep last smoothed NH3 across calls
  static float lastNh3 = NAN;

  // Basic input validation
  if (!isfinite(ec_uS) || !isfinite(do_mgL) || !isfinite(tempC) || !isfinite(pH)) {
    lastNh3 = NAN;
    return NAN;
  }

  // --- 1) Base NH3 from exponential fit (T, pH, DO) ---
  //
  // From your pond table (empirical fit):
  //   NH3 ≈ 2.29e-6 * exp( -0.0071*T + 1.26*pH + 0.249*DO )
  //
  float rawNh3 = 2.29e-6f * expf(-0.0071f * tempC + 1.26f * pH + 0.249f * do_mgL);

  // --- 2) EC contribution as soft scaler (waste / N load proxy) ---
  // EC index: 0 at 200 µS/cm, 1 at 1000 µS/cm+
  float ecIdx = 0.0f;
  if (isfinite(ec_uS)) {
    ecIdx = clampf((ec_uS - 200.0f) / 800.0f, 0.0f, 1.0f); // 0..1
    // Scale NH3 between 0.8x (very clean) and 1.2x (very loaded)
    float ecScale = 0.8f + 0.4f * ecIdx;
    rawNh3 *= ecScale;
  }

  // --- 3) Hard clamp to reasonable pond range ---
  if (!isfinite(rawNh3) || rawNh3 < 0.0f) rawNh3 = 0.0f;
  if (rawNh3 > 1.0f) rawNh3 = 1.0f;   // cap at 1 ppm for stability

  // --- 4) First run: no previous value, just store and return ---
  if (!isfinite(lastNh3)) {
    lastNh3 = rawNh3;
    return lastNh3;
  }

  // --- 5) Smoothing: move gradually towards rawNh3 ---
  //
  // EMA style:
  //   new = last + α * (raw - last)
  //
  // Smaller α → smoother, slower response
  const float alpha = 0.45f;  // 0.3 = 30% of the gap per cycle
  float smoothed = lastNh3 + alpha * (rawNh3 - lastNh3);

  // --- 6) Limit max step per sensor cycle (extra safety) ---
  //
  // Example desired pattern:
  //   0.039 → 0.042 → 0.045 → 0.049 (small steps up)
  //
  // Assuming your sensor loop runs every 1s, this allows ~0.005 ppm per second.
  const float maxDelta = 0.013f;  // ppm per cycle

  float delta = smoothed - lastNh3;
  if (delta > maxDelta)        smoothed = lastNh3 + maxDelta;
  else if (delta < -maxDelta)  smoothed = lastNh3 - maxDelta;

  // Final clamp again (just in case)
  if (smoothed < 0.0f) smoothed = 0.0f;
  if (smoothed > 1.0f) smoothed = 1.0f;

  // Store and return
  lastNh3 = smoothed;
  return smoothed;
}



// ================= CRC / TXRX / HELPERS =================
static uint16_t crc16_modbus(const uint8_t* data, size_t len){
  uint16_t crc=0xFFFF;
  for(size_t i=0;i<len;i++){
    crc^=data[i];
    for(uint8_t j=0;j<8;j++) crc=(crc&1)?((crc>>1)^0xA001):(crc>>1);
  }
  return crc;
}

static bool modbusTxRx(uint8_t* req,size_t reqLen,uint8_t* rx,size_t& rxLen,size_t expectMin,uint32_t timeoutMs){
  while(RS485.available()) RS485.read();
  RS485.write(req, reqLen);
  RS485.flush();
  size_t got=0; uint32_t t0=millis();
  while(millis()-t0<timeoutMs){
    while(RS485.available() && got<rxLen) rx[got++]=RS485.read();
    if(got>=expectMin) break;
    delay(1);
  }
  rxLen=got;
  return (got>=expectMin);
}

static bool readHoldingU16(uint8_t slave,uint16_t reg,uint16_t& out){
  uint8_t req[8]={slave,FC_READ_HOLDING,(uint8_t)(reg>>8),(uint8_t)reg,0x00,0x01,0,0};
  uint16_t c=crc16_modbus(req,6); req[6]=c&0xFF; req[7]=c>>8;
  uint8_t rx[7]; size_t rxLen=sizeof(rx);
  if(!modbusTxRx(req,sizeof(req),rx,rxLen,7,RX_TIMEOUT_MS)) return false;
  if(rxLen>=2 && (rx[1]&0x80)) return false;
  if(rxLen!=7 || rx[0]!=slave || rx[1]!=FC_READ_HOLDING || rx[2]!=0x02) return false;
  uint16_t crcRx=((uint16_t)rx[6]<<8)|rx[5], crcOk=crc16_modbus(rx,5);
  if(crcRx!=crcOk) return false;
  out=((uint16_t)rx[3]<<8)|rx[4];
  return true;
}

static bool readHoldingU16_retry(uint8_t s,uint16_t r,uint16_t& o,int retries=2){
  do{
    if(readHoldingU16(s,r,o)) return true;
    delay(10);
  }while(retries-- >0);
  return false;
}

static bool writeSingleReg(uint8_t slave,uint16_t reg,uint16_t value){
  uint8_t req[8]={slave,FC_WRITE_SINGLE,(uint8_t)(reg>>8),(uint8_t)reg,(uint8_t)(value>>8),(uint8_t)value,0,0};
  uint16_t c=crc16_modbus(req,6); req[6]=c&0xFF; req[7]=c>>8;
  uint8_t rx[8]; size_t rxLen=sizeof(rx);
  if(!modbusTxRx(req,sizeof(req),rx,rxLen,8,RX_TIMEOUT_MS)) return false;
  if(rxLen>=2 && (rx[1]&0x80)) return false;
  if(rxLen<8) return false;
  for(int i=0;i<6;i++) if(rx[i]!=req[i]) return false;
  uint16_t crcRx=((uint16_t)rx[7]<<8)|rx[6], crcOk=crc16_modbus(rx,6);
  return (crcRx==crcOk);
}

// ================= READERS =================
static ECReading readEC(uint8_t id){
  ECReading r;
  if(readHoldingU16(id,REG_TEMP,r.raw_temp_word)) r.tempC=toCelsius(r.raw_temp_word);
  if(!readHoldingU16(id,REG_VALUE,r.raw_ec_word)) return r;
  r.ec_uS=(float)r.raw_ec_word;
  r.ok=true;
  return r;
}

static DOReading readDO(uint8_t id){
  DOReading r;
  if(readHoldingU16(id,REG_TEMP,r.raw_temp_word)) r.tempC=toCelsius(r.raw_temp_word);
  if(!readHoldingU16(id,REG_VALUE,r.raw_do_word)) return r;
  r.do_mgL=(float)r.raw_do_word/100.0f;
  r.ok=true;
  return r;
}

static PHReading readPH(uint8_t id){
  PHReading r;
  if(!readHoldingU16(id,REG_VALUE,r.raw_ph_word)) return r;
  r.pH=(float)r.raw_ph_word/100.0f;
  r.ok=true;
  return r;
}

// NH4 helper for spurious jumps (still used for A)
static float nh4_last=NAN;
static uint8_t nh4_confirm=0;
static float nh4_deglitch(float v){
  if(!isfinite(nh4_last)){ nh4_last=v; return v; }
  if(v>=100.0f && nh4_last<20.0f){
    if(++nh4_confirm<2) return nh4_last;
    nh4_confirm=0;
  } else nh4_confirm=0;
  nh4_last=v;
  return v;
}

static bool readNH4Combo(uint8_t id,uint16_t& rawTemp,uint16_t& rawNH4){
  uint8_t req[8]={id,FC_READ_HOLDING,0x00,0x01,0x00,0x02,0,0};
  uint16_t c=crc16_modbus(req,6); req[6]=c&0xFF; req[7]=c>>8;
  uint8_t rx[9]; size_t rxLen=sizeof(rx);
  if(!modbusTxRx(req,sizeof(req),rx,rxLen,9,RX_TIMEOUT_MS)) return false;
  if(rxLen>=2 && (rx[1]&0x80)) return false;
  if(rxLen!=9 || rx[0]!=id || rx[1]!=FC_READ_HOLDING || rx[2]!=0x04) return false;
  uint16_t crcRx=((uint16_t)rx[8]<<8)|rx[7], crcOk=crc16_modbus(rx,7);
  if(crcRx!=crcOk) return false;
  rawTemp=((uint16_t)rx[3]<<8)|rx[4];
  rawNH4=((uint16_t)rx[5]<<8)|rx[6];
  return true;
}

static NH4Reading readNH4(uint8_t id){
  NH4Reading r;
  uint16_t tRaw=0,vRaw=0;
  if(readNH4Combo(id,tRaw,vRaw)){
    r.raw_temp_word=tRaw;
    r.raw_nh4_word=vRaw;
    r.tempC=toCelsius(r.raw_temp_word);
    r.nh4_ppm=nh4_deglitch((float)r.raw_nh4_word/100.0f);
    r.ok=true;
    return r;
  }
  if(readHoldingU16_retry(id,REG_TEMP,r.raw_temp_word)) r.tempC=toCelsius(r.raw_temp_word);
  if(!readHoldingU16_retry(id,REG_VALUE,r.raw_nh4_word)) return r;
  r.nh4_ppm=nh4_deglitch((float)r.raw_nh4_word/100.0f);
  r.ok=true;
  return r;
}

// ================= Console helpers =================
static String cmd;
static void printCommands(){
  Serial.println(F("\n[Commands]  S=Scan | A <old> <new>=Change ID | F <0.50..0.80>=Set TDS | ?=Help"));
}
static void printHelp(){
  Serial.println(F("\n==================== HELP ===================="));
  Serial.println(F("S                     → Scan fixed IDs (1:EC, 2:DO, 3:pH, 4:NH4). Reads 0x0002."));
  Serial.println(F("A <old> <new>         → Change Modbus address (0x0100 via 0x06)."));
  Serial.println(F("F <factor>            → TDS_FACTOR 0.50..0.80 (default 0.64)."));
  Serial.println(F("RAW outputs: EC=raw, DO=raw/100, pH=raw/100, NH4=raw/100; Temp=raw/10 °C."));
  Serial.println(F("A  = TAN from NH4 probe (sensor)."));
  Serial.println(F("cA = calculated toxic NH3 (ppm-like) from EC + DO + pH + Temp (no TAN)."));
  Serial.println(F("==============================================\n"));
  printCommands();
}
static void printHeader(){
  Serial.println(F("|-------------------- EC---------------- |  | ------------- DO ------------- |  |------------- PH ------------ |  |----------- NH4-N -----------|  |------ cA (NH3 calc) ------|"));
}
static void scanBus(uint8_t fromId=1,uint8_t toId=247){
  (void)fromId; (void)toId;
  Serial.println(F("=== Fixed-ID scan (1:EC, 2:DO, 3:pH, 4:NH4) — REG 0x0002 ==="));
  for(uint8_t id: {SLAVE_EC,SLAVE_DO,SLAVE_PH,SLAVE_NH4}){
    uint16_t v;
    if(readHoldingU16(id,REG_VALUE,v)) Serial.printf("  ID %u ONLINE  | REG0x0002=%u\n",id,v);
    else Serial.printf("  ID %u OFFLINE\n",id);
    delay(2);
  }
  Serial.println(F("=== Scan done ==="));
}
static bool changeAddress(uint8_t currentId,uint8_t newId){
  if(newId>252){ Serial.println(F("[ERR] newId must be 0..252")); return false; }
  Serial.printf("Change address %u -> %u ... ",currentId,newId);
  bool ok=writeSingleReg(currentId,REG_ADDR,newId);
  Serial.println(ok?F("OK"):F("FAIL"));
  return ok;
}
static void handleSerialCmd(){
  while(Serial.available()){
    char c=Serial.read();
    if(c=='\n'||c=='\r'){
      if(!cmd.length()) continue;
      while(cmd.length() && isspace((unsigned char)cmd[0])) cmd.remove(0,1);
      if(cmd.equalsIgnoreCase("S")) scanBus();
      else if(cmd.length() && (cmd[0]=='A'||cmd[0]=='a')){
        uint8_t oldId=0,newId=0;
        int m=sscanf(cmd.c_str()+1,"%hhu %hhu",&oldId,&newId);
        if(m==2) changeAddress(oldId,newId);
        else Serial.println(F("Usage: A <currentId> <newId>"));
      } else if(cmd.length() && (cmd[0]=='F'||cmd[0]=='f')){
        float f=NAN;
        int m=sscanf(cmd.c_str()+1,"%f",&f);
        if(m==1 && f>=0.50f && f<=0.80f){
          TDS_FACTOR=f;
          Serial.printf("[OK] TDS_FACTOR=%.3f\n",f);
        } else Serial.println(F("[ERR] Use F <0.50..0.80>"));
      } else if(cmd.equals("?")||cmd.equalsIgnoreCase("H")) printHelp();
      else{
        Serial.println(F("Unknown command."));
        printCommands();
      }
      cmd="";
    } else cmd+=c;
  }
}

// ================= WiFiManager + Simple HTTP (Core 0) =================

// NO htmlPage() here anymore
static void handleRoot(){
  // Simple status text, no dashboard
  String msg = "BlueBondBD Node running.\n"
               "Use /metrics for JSON sensor data.\n";
  server.send(200, "text/plain", msg);
}

static void handleMetrics(){
  Snapshot snap;
  portENTER_CRITICAL(&gMux);
  snap=gSnap;
  portEXIT_CRITICAL(&gMux);

  String json="{";
  json += "\"wifi\":{\"connected\":" + String(WiFi.isConnected()? "true":"false")
       +  ",\"ssid\":\"" + (WiFi.SSID().length()? WiFi.SSID():"") + "\""
       +  ",\"ip\":\"" + (WiFi.isConnected()? WiFi.localIP().toString():"") + "\"},";

  json += "\"ec\":"      + numOrNull(snap.ec_ok? snap.ec_uS : NAN, 0);
  json += ",\"tds\":"    + numOrNull(isfinite(snap.tds_mgL)? snap.tds_mgL : NAN, 0);
  json += ",\"sal\":"    + numOrNull(isfinite(snap.sal_gL)? snap.sal_gL : NAN, 2);
  json += ",\"do\":"     + numOrNull(snap.do_ok? snap.do_mgL : NAN, 2);
  json += ",\"temp\":"   + numOrNull(snap.do_ok? snap.do_tempC : NAN, 1);
  json += ",\"ph\":"     + numOrNull(snap.ph_ok? snap.ph_val : NAN, 2);
  json += ",\"nh4\":"    + numOrNull(snap.nh4_ok? snap.nh4_ppm : NAN, 2);
  // cA: calculated NH3 from sensors
  json += ",\"cA\":"     + numOrNull(snap.nh3_ok? snap.nh3_mgL : NAN, 3);
  json += "}";
  server.send(200,"application/json",json);
}

static void handleDisconnect(){
  Serial.println(F("[HTTP] Disconnect requested"));
  WiFi.disconnect(true,true);
  server.send(200,"application/json","{\"ok\":true}");
}

// IMPORTANT: don't call startConfigPortal() directly here (handler).
static void handlePortal(){
  Serial.println(F("[HTTP] Config portal requested"));
  gPortalRequested = true;
  server.send(200,"application/json","{\"starting\":true}");
}

void TaskCore0_WiFi(void*){
  WiFi.mode(WIFI_STA);
  WiFi.setAutoReconnect(true);
  WiFi.persistent(false);

  wm.setDebugOutput(false);
  bool res = wm.autoConnect("BueBondBD-Setup");   // same as before
  Serial.println(res ? F("[WiFi] Connected via WiFiManager") : F("[WiFi] Config portal active or failed"));

  if (res) {
    Serial.print(F("[WiFi] IP address: "));
    Serial.println(WiFi.localIP());
  }

  server.on("/",handleRoot);
  server.on("/metrics",handleMetrics);
  server.on("/wifi/disconnect",handleDisconnect);
  server.on("/wifi/portal",handlePortal);
  server.begin();

  for(;;){
    server.handleClient();

    // Handle delayed Config Portal request safely
    if(gPortalRequested){
      gPortalRequested = false;
      Serial.println(F("[WiFi] Stopping WebServer and starting Config Portal..."));
      server.stop();                        // free port 80 for WiFiManager
      WiFi.disconnect(true,true);
      bool ok = wm.startConfigPortal("BlueBondBD-Setup");
      Serial.println(ok ? F("[WiFi] Portal closed, connected!") : F("[WiFi] Portal closed, not connected"));
      // After portal, re-start WebServer
      server.begin();
      Serial.println(F("[WiFi] WebServer restarted after portal"));
    }

    delay(10);
  }
}

// ================= Wi-Fi HTTPS POST =================
static bool postViaWiFi(const Snapshot& s){
  if(!WiFi.isConnected()){
    Serial.println(F("[WiFi HTTP] Not connected, skip POST"));
    return false;
  }

  WiFiClientSecure tls;
  tls.setInsecure(); // for quick start; consider loading your root CA

  HTTPClient http;
  if(!http.begin(tls, API_URL)){
    Serial.println(F("[HTTP] begin failed"));
    return false;
  }
  http.setTimeout(3000); // keep it short so we don't block too long
  http.addHeader("Content-Type","application/json");

  String payload="{";
  payload+="\"sensorID\":\""+String(SENSOR_ID)+"\",";
  payload+="\"Token\":\""+String(API_TOKEN)+"\",";
  payload+="\"D\":"+   numOrNull(s.do_ok? s.do_mgL : NAN, 2) + ",";
  payload+="\"TDS\":"+ numOrNull(isfinite(s.tds_mgL)? s.tds_mgL : NAN, 0) + ",";
  payload+="\"A\":"+   numOrNull(s.nh4_ok? s.nh4_ppm : NAN, 2) + ",";          // NH4 sensor
  payload+="\"cA\":"+  numOrNull(s.nh3_ok? s.nh3_mgL : NAN, 3) + ",";          // calculated NH3 from sensors
  payload+="\"T\":"+   numOrNull(s.do_ok? s.do_tempC : NAN, 1) + ",";
  payload+="\"ph\":"+  numOrNull(s.ph_ok? s.ph_val : NAN, 2) + ",";
  payload+="\"ec\":"+  numOrNull(s.ec_ok? s.ec_uS : NAN, 0) + ",";
  payload+="\"S\":"+   numOrNull(isfinite(s.sal_gL)? s.sal_gL : NAN, 2);
  payload+="}";

  int code=http.POST(payload);
  if(code>0){
    String resp=http.getString();
    Serial.printf("[WiFi HTTP] %d %s\n",code,resp.c_str());
  } else {
    Serial.printf("[WiFi HTTP] error: %d\n",code);
  }
  http.end();
  return (code>=200 && code<300);
}

// ================= GSM APN DETECTION & GPRS POST (NEW) =================

// Decide APN from operator name / IMSI (Bangladesh: GP, BL, Robi, Airtel, Teletalk)
static String detectApnForBangladesh(const String& rawOp, const String& imsi){
  String op = rawOp;
  op.toLowerCase();

  // Prefer operator name if present
  if (op.length()) {
    if (op.indexOf("grameen") >= 0 || op.indexOf("grameenphone") >= 0 || op == "gp")
      return "gpinternet";      // GP
    if (op.indexOf("banglalink") >= 0 || op == "bl")
      return "blweb";           // Banglalink
    if (op.indexOf("robi") >= 0)
      return "internet";        // Robi
    if (op.indexOf("airtel") >= 0)
      return "internet";        // Airtel (Robi)
    if (op.indexOf("teletalk") >= 0)
      return "wap";             // Teletalk
  }

  // Fallback: use MCC/MNC from IMSI (47001=GP, 47002=Robi, 47003=BL, 47004=Teletalk, 47007=Airtel)
  if (imsi.startsWith("47001")) return "gpinternet";
  if (imsi.startsWith("47002")) return "internet";
  if (imsi.startsWith("47003")) return "blweb";
  if (imsi.startsWith("47004")) return "wap";
  if (imsi.startsWith("47007")) return "internet";

  // Last fallback
  return "internet";
}

static bool ensureModemAndGprs(){
  if (!gModemInitialized) {
    Serial.println(F("[GPRS] Initializing modem (SIM800L)..."));
    ModemSerial.begin(MODEM_BAUD, SERIAL_8N1, MODEM_RX, MODEM_TX);
    delay(1000);

    if (!modem.restart()) {
      Serial.println(F("[GPRS] Modem restart FAILED"));
      return false;
    }

    String op   = modem.getOperator();
    String imsi = modem.getIMSI();
    Serial.printf("[GPRS] Operator='%s', IMSI='%s'\n", op.c_str(), imsi.c_str());

    if (FORCE_APN && strlen(FORCE_APN) > 0) {
      gGprsApn = FORCE_APN;
      Serial.printf("[GPRS] FORCE_APN used: '%s'\n", gGprsApn.c_str());
    } else {
      gGprsApn = detectApnForBangladesh(op, imsi);
      Serial.printf("[GPRS] Selected APN='%s' (auto-detect)\n", gGprsApn.c_str());
    }

    gModemInitialized = true;
  }

  if (!modem.isNetworkConnected()) {
    Serial.println(F("[GPRS] Waiting for network..."));
    if (!modem.waitForNetwork(60000L)) {   // 60s timeout
      Serial.println(F("[GPRS] Network attach FAILED"));
      return false;
    }
    Serial.println(F("[GPRS] Network attached"));
  }

  if (!modem.isGprsConnected()) {
    Serial.printf("[GPRS] Connecting GPRS with APN='%s'...\n", gGprsApn.c_str());
    if (!modem.gprsConnect(gGprsApn.c_str(), "", "")) {
      Serial.println(F("[GPRS] gprsConnect FAILED"));
      return false;
    }
    Serial.println(F("[GPRS] GPRS connected"));
  }

  // Debug: show IP and signal quality
  IPAddress ipAddr = modem.localIP();
  int16_t rssi = modem.getSignalQuality();   // this TinyGSM returns single value
  Serial.print(F("[GPRS] IP="));
  Serial.print(ipAddr);
  Serial.print(F(", RSSI="));
  Serial.println((int)rssi);

  return modem.isGprsConnected();
}

static bool postViaGPRS(const Snapshot& s){
  // We only use GSM as fallback when WiFi POST fails
  if (!ensureModemAndGprs()) {
    Serial.println(F("[GPRS HTTP] Modem/GPRS not ready, skip POST"));
    return false;
  }

  // Build JSON payload (SAME as WiFi)
  String payload="{";
  payload+="\"sensorID\":\""+String(SENSOR_ID)+"\",";
  payload+="\"Token\":\""+String(API_TOKEN)+"\",";
  payload+="\"D\":"+   numOrNull(s.do_ok? s.do_mgL : NAN, 2) + ",";
  payload+="\"TDS\":"+ numOrNull(isfinite(s.tds_mgL)? s.tds_mgL : NAN, 0) + ",";
  payload+="\"A\":"+   numOrNull(s.nh4_ok? s.nh4_ppm : NAN, 2) + ",";          // NH4 sensor
  payload+="\"cA\":"+  numOrNull(s.nh3_ok? s.nh3_mgL : NAN, 3) + ",";          // calculated NH3 from sensors
  payload+="\"T\":"+   numOrNull(s.do_ok? s.do_tempC : NAN, 1) + ",";
  payload+="\"ph\":"+  numOrNull(s.ph_ok? s.ph_val : NAN, 2) + ",";
  payload+="\"ec\":"+  numOrNull(s.ec_ok? s.ec_uS : NAN, 0) + ",";
  payload+="\"S\":"+   numOrNull(isfinite(s.sal_gL)? s.sal_gL : NAN, 2);
  payload+="}";

  // Open plain HTTP connection to host:port
  Serial.printf("[GPRS HTTP] Connecting to %s:%u ...\n", GSM_HOST, GSM_PORT);
  if (!gsmClient.connect(GSM_HOST, GSM_PORT)) {
    Serial.println(F("[GPRS HTTP] connect() FAILED"));
    return false;
  }

  // Build HTTP request
  String req;
  req  = String("POST ") + GSM_PATH + " HTTP/1.1\r\n";
  req += String("Host: ") + GSM_HOST + "\r\n";
  req += "User-Agent: BlueBondBD-SIM800L\r\n";
  req += "Connection: close\r\n";
  req += "Content-Type: application/json\r\n";
  req += "Content-Length: " + String(payload.length()) + "\r\n\r\n";
  req += payload;

  // Send request
  gsmClient.print(req);

  // Read response, basic status check
  uint32_t tStart = millis();
  String statusLine;
  while ((millis() - tStart) < 15000) { // 15s timeout
    while (gsmClient.available()) {
      char c = gsmClient.read();
      if (c == '\r') continue;
      if (c == '\n') {
        // first line finished
        goto STATUS_DONE;
      }
      statusLine += c;
    }
    if (!gsmClient.connected()) break;
    delay(10);
  }

STATUS_DONE:
  Serial.print(F("[GPRS HTTP] Status: "));
  Serial.println(statusLine);

  // Drain remaining data (optional, just for debug)
  while ((millis() - tStart) < 20000) {
    while (gsmClient.available()) {
      char c = gsmClient.read();
      Serial.write(c);  // print body
    }
    if (!gsmClient.connected()) break;
    delay(10);
  }
  gsmClient.stop();

  // Very simple check: look for "200" in status line
  if (statusLine.indexOf("200") >= 0) {
    Serial.println(F("[GPRS HTTP] POST OK"));
    return true;
  } else {
    Serial.println(F("[GPRS HTTP] POST FAILED"));
    return false;
  }
}

// ================= Async POST Task (Core 0, low priority) =================
void TaskCore0_PostHTTP(void*){
  for(;;){
    Snapshot s;
    bool doPost = false;

    // Take pending snapshot if any
    portENTER_CRITICAL(&gMux);
    if (gPostPending) {
      s = gPostSnap;
      gPostPending = false;
      doPost = true;
    }
    portEXIT_CRITICAL(&gMux);

    if (doPost) {
      // 1) Try WiFi POST (original behavior)
      bool okWifi = postViaWiFi(s);

      // 2) If WiFi not connected / failed, fallback to SIM800L + GSM_HOST/GSM_PATH
      if (!okWifi) {
        Serial.println(F("[POST] WiFi failed, trying GSM fallback..."));
        postViaGPRS(s);
      }
    }

    vTaskDelay(pdMS_TO_TICKS(500)); // check every 500 ms
  }
}

// ================= Loop printing =================
static void printLoopLine(float tds_mgL,float sal_gL, float cA_mgL){
  static uint16_t lineCount=0;
  if((++lineCount%10)==0) printHeader();

  Serial.print(F("[CMD] S=Scan | A o n=ChangeID | F x.xx=TDS | ?=Help   "));

  Serial.print(F(" EC(raw): "));
  if(gEC.ok){
    Serial.printf("%u µS/cm", gEC.raw_ec_word);
    Serial.print(F(" | EC(out): ")); Serial.printf("%.0f µS/cm", gEC.ec_uS);
    Serial.print(F(" | EC-Temp: ")); if(isfinite(gEC.tempC)) Serial.printf("%.1f °C", gEC.tempC); else Serial.print(F("--"));
  }else Serial.print(F("-- | EC(out): -- | EC-Temp: --"));

  Serial.print(F(" | TDS: ")); if(isfinite(tds_mgL)) Serial.printf("%.0f mg/L", tds_mgL); else Serial.print(F("--"));
  Serial.print(F(" | Sal: ")); if(isfinite(sal_gL))  Serial.printf("%.2f g/L", sal_gL);  else Serial.print(F("--"));

  Serial.print(F(" | DO(raw): "));
  if(gDO.ok){
    Serial.printf("%u", gDO.raw_do_word);
    Serial.print(F(" | DO(out): ")); Serial.printf("%.2f mg/L", gDO.do_mgL);
    Serial.print(F(" | DO-Temp: ")); if(isfinite(gDO.tempC)) Serial.printf("%.1f °C", gDO.tempC); else Serial.print(F("--"));
  }else Serial.print(F("-- | DO(out): -- | DO-Temp: --"));

  Serial.print(F(" | pH(raw): "));
  if(gPH.ok){
    Serial.printf("%u", gPH.raw_ph_word);
    Serial.print(F(" | pH(out): ")); 
    Serial.printf("%.2f", gPH.pH);
  }
  else Serial.print(F("-- | pH(out): --"));

  Serial.print(F(" | NH4(raw): "));
  if(gNH4.ok){
    Serial.printf("%u", gNH4.raw_nh4_word);
    Serial.print(F(" | NH4(out): ")); Serial.printf("%.2f ppm", gNH4.nh4_ppm);
    Serial.print(F(" | NH4-Temp: ")); if(isfinite(gNH4.tempC)) Serial.printf("%.1f °C", gNH4.tempC); else Serial.print(F("--"));
  }else Serial.print(F("-- | NH4(out): -- | NH4-Temp: --"));

  // cA info:
  Serial.print(F(" | cA(NH3 calc): "));
  if (isfinite(cA_mgL)) {
    Serial.printf("%.3f ppm", cA_mgL);
    if (cA_mgL < 0.02f)       Serial.print(F(" (Safe)"));
    else if (cA_mgL < 0.05f)  Serial.print(F(" (Caution)"));
    else if (cA_mgL < 0.20f)  Serial.print(F(" (Risk)"));
    else                      Serial.print(F(" (Danger)"));
  } else {
    Serial.print(F("--"));
  }

  Serial.println();
}

// ================= Core 1: Sensors (continuous) =================
void TaskCore1_Sensors(void*){
  uint32_t last=0, lastPost=0;

  for(;;){
    handleSerialCmd();

    if(millis()-last>=POLL_MS){
      last=millis();
      gEC = readEC(SLAVE_EC);
      gDO = readDO(SLAVE_DO);
      gPH = readPH(SLAVE_PH);
      gNH4= readNH4(SLAVE_NH4);
      gLastUpdateMs=millis();

      float tds_mgL=(gEC.ok && isfinite(gEC.ec_uS))? (gEC.ec_uS*TDS_FACTOR):NAN;
      float sal_gL =isfinite(tds_mgL)? (tds_mgL/1000.0f):NAN;

      // cA from EC, DO, Temp, pH (no TAN)
      float cA_mgL = NAN;
      bool  cA_ok  = false;
      if (gEC.ok && gDO.ok && gPH.ok &&
          isfinite(gEC.ec_uS) && isfinite(gDO.do_mgL) &&
          isfinite(gDO.tempC) && isfinite(gPH.pH)) {
        cA_mgL = calcNH3FromSensors(gEC.ec_uS, gDO.do_mgL, gDO.tempC, gPH.pH);
        if (isfinite(cA_mgL)) cA_ok = true;
      }

      portENTER_CRITICAL(&gMux);
      gSnap.ec_ok   = gEC.ok;   gSnap.ec_uS     = gEC.ec_uS;
      gSnap.do_ok   = gDO.ok;   gSnap.do_mgL    = gDO.do_mgL; gSnap.do_tempC = gDO.tempC; // DO temp only
      gSnap.ph_ok   = gPH.ok;   gSnap.ph_val    = gPH.pH;
      gSnap.nh4_ok  = gNH4.ok;  gSnap.nh4_ppm   = gNH4.nh4_ppm;
      gSnap.tds_mgL = tds_mgL;  gSnap.sal_gL    = sal_gL;

      gSnap.nh3_ok  = cA_ok;
      gSnap.nh3_mgL = cA_mgL;
      portEXIT_CRITICAL(&gMux);

      printLoopLine(tds_mgL, sal_gL, cA_mgL);
    }

    // Every 2.5s, schedule a POST (non-blocking, just mark pending)
    if(millis()-lastPost>=2500){
      lastPost=millis();
      portENTER_CRITICAL(&gMux);
      if (!gPostPending) {          // don't overwrite if still sending previous
        gPostSnap   = gSnap;
        gPostPending = true;
      }
      portEXIT_CRITICAL(&gMux);
    }

    delay(3);
  }
}

// ================= Main =================
void setup(){
  Serial.begin(115200);
  delay(300);
  Serial.println(F("ESP32 RS-485 | JXBS-3001 EC/DO/pH/NH4 — RAW outputs (Wi-Fi + SIM800L fallback HTTP + cA calc)"));
  RS485.begin(MODBUS_BAUD, MODBUS_PAR, RX2_PIN, TX2_PIN);
  printHelp();
  printHeader();

  xTaskCreatePinnedToCore(TaskCore0_WiFi,     "wifi-core0", 8192,  nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(TaskCore0_PostHTTP, "post-http0", 8192,  nullptr, 0, nullptr, 0);
  xTaskCreatePinnedToCore(TaskCore1_Sensors,  "sens-core1", 12288, nullptr, 1, nullptr, 1);
}

void loop(){ /* tasks run on both cores */ }
