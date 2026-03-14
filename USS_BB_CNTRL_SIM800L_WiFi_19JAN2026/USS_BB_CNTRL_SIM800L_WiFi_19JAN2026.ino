/******************************************************
 * ESP32 + WiFiManager + SIM800L fallback (HTTPS/HTTP)
 * Dual-core version:
 *   - Core 0: WiFi polling + 90s reconnect window + WiFiManager portal
 *   - Core 1: GPRS (SIM800L) polling (only when WiFi down)
 *
 * Behavior:
 *   - On boot: try Wi-Fi for 90 seconds (reconnect every 5s).
 *              If not connected -> open WiFiManager portal (unlimited).
 *   - If Wi-Fi drops later: again try 90 seconds, then open portal.
 *
 * Relay via BC547:
 *   ESP32 HIGH -> Relay ON
 *   ESP32 LOW  -> Relay OFF
 ******************************************************/

// ===== Control IDs & Endpoints =====
static const char* CONTROL_ID = "BB-CON-001";
static const char* TOKEN      = "Qz9XpL8*";

// WiFi endpoint
static const char* WIFI_URL   = "https://bk.bluebondbd.com/api/device-control/status";

// GPRS endpoint (HTTP)
static const char* GPRS_HOST    = "ibdcrm.ussrms.xyz";
static const char* GPRS_PATH    = "/bluebnd_status.php";
static const uint16_t GPRS_PORT = 80;

// ===== Timeouts =====
static const uint32_t WIFI_HTTP_TIMEOUT_MS = 10000;
static const uint32_t GPRS_HTTP_TIMEOUT_MS = 15000;

// ===== Headers =====
static const char* USER_AGENT = "BlueBondCtrl/ESP32 (WiFi|SIM800L)";
static const char* HDR_X_CTRL = "X-Control-ID";

// ===== Preferences =====
#include <Preferences.h>
Preferences prefs;

// ===== Relay =====
#define RELAY_PIN   26
#define RELAY_ON    HIGH
#define RELAY_OFF   LOW

String g_lastStatus = "OFF";

// ===== SIM800L UART pins (SIM800 TX->16, SIM800 RX->17) =====
#define MODEM_RX 16
#define MODEM_TX 17
#define MODEM_PWR_PIN -1

// ===== SIM800 TLS toggle =====
#define USE_SIM800_TLS false

/******** Includes ********/
#include <stdarg.h>
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <WiFiManager.h>

#define TINY_GSM_MODEM_SIM800
#define TINY_GSM_RX_BUFFER 1024
#include <TinyGsmClient.h>

/******** Globals ********/
enum Transport { TRANS_NONE, TRANS_WIFI, TRANS_GPRS };
Transport lastTransport = TRANS_NONE;
String lastStatusString = "Unknown";

// SIM800 objects
HardwareSerial SerialAT(1);
TinyGsm modem(SerialAT);

#if USE_SIM800_TLS
  TinyGsmClientSecure gsmClient(modem);
#else
  TinyGsmClient gsmClient(modem);
#endif

// APN (Bangladesh)
String gprsApn  = "gpinternet";
String gprsUser = "";
String gprsPass = "";

/******** Forward decls ********/
void applyRelay(const String &status);
void applyRelayAndPersist(const String& status);
void showStatusToSerial();

String buildWiFiManagerInfo();
void rememberConnectedAp(const String& ssid, const String& pass);

String buildControlPayload();
String parseStatusFromJsonStrict(const String& body);

bool getStatusViaWiFi(int attempt);
bool getStatusViaGPRS(Client& client, int attempt);

bool ensureGprsReady();
void selectBangladeshApn();

bool runWiFiManagerPortal();

void TaskWiFiPoll(void* pvParameters);
void TaskGprsPoll(void* pvParameters);

// ===== Logging helpers =====
inline void logHead(const char* transport, int attempt) {
  Serial.printf("[#%d][%s] ", attempt, transport);
}
inline void logln(const char* s) { Serial.println(s); }
inline void logf(const char* fmt, ...) {
  char buf[256];
  va_list ap; va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(buf);
}

// ===== backoff =====
uint32_t backoffMs(int attempt, uint32_t base=2000, uint32_t cap=30000) {
  uint32_t factor = 1UL << min(attempt-1, 10);
  uint32_t m = min<uint32_t>(cap, base * factor);
  return m + (uint32_t)(esp_random() % 1000);
}

/******** Setup ********/
void setup() {
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);

  Serial.begin(115200);
  delay(150);

  prefs.begin("soilctrl", false);
  g_lastStatus = prefs.getString("status", "OFF");
  applyRelayAndPersist(g_lastStatus);
  Serial.printf("[BOOT] Restored last status: %s\n", g_lastStatus.c_str());

  if (MODEM_PWR_PIN >= 0) {
    pinMode(MODEM_PWR_PIN, OUTPUT);
    digitalWrite(MODEM_PWR_PIN, HIGH);
  }

  // WiFi setup (ESP32 compatible)
  WiFi.mode(WIFI_STA);
  WiFi.persistent(true);
  WiFi.setAutoReconnect(true);
  WiFi.setSleep(false);

  // try saved creds immediately
  WiFi.begin();

  showStatusToSerial();

  xTaskCreatePinnedToCore(TaskWiFiPoll, "wifi-poll", 8192, nullptr, 1, nullptr, 0);
  xTaskCreatePinnedToCore(TaskGprsPoll, "gprs-poll", 8192, nullptr, 1, nullptr, 1);
}

void loop() {
  vTaskDelay(100 / portTICK_PERIOD_MS);
}

/******** WiFiManager portal ********/
bool runWiFiManagerPortal() {
  Serial.println(F("[WiFi] Opening WiFiManager portal (unlimited)..."));

  WiFiManager wm;
  wm.setTitle("BlueBond Controller (WiFi + SIM800L)");

  String infoHtml = buildWiFiManagerInfo();
  WiFiManagerParameter infoParam(infoHtml.c_str());
  wm.addParameter(&infoParam);

  bool ok = wm.autoConnect("BlueBondController_AP");

  if (ok) {
    Serial.print(F("[WiFi] Connected via portal. IP: "));
    Serial.println(WiFi.localIP());
    lastTransport = TRANS_WIFI;

    // save to AP history
    rememberConnectedAp(wm.getWiFiSSID(), wm.getWiFiPass());
  } else {
    Serial.println(F("[WiFi] Portal failed/closed. Keeping credentials (NOT wiping)."));
    WiFi.disconnect(false); // DON'T erase NVS
    WiFi.mode(WIFI_STA);
    lastTransport = TRANS_GPRS;
  }

  showStatusToSerial();
  return ok;
}

/******** WiFi HTTPS fetch ********/
bool getStatusViaWiFi(int attempt) {
  logHead("WiFi", attempt);
  logln("POST → HTTPS");

  String payload = buildControlPayload();

  WiFiClientSecure tls;
  tls.setTimeout(WIFI_HTTP_TIMEOUT_MS);
  tls.setInsecure(); // TODO: replace with CA cert later

  HTTPClient http;
  if (!http.begin(tls, WIFI_URL)) {
    logHead("WiFi", attempt); logln("http.begin failed");
    return false;
  }

  http.setTimeout(WIFI_HTTP_TIMEOUT_MS);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("User-Agent", USER_AGENT);
  http.addHeader(HDR_X_CTRL, CONTROL_ID);

  int code = http.POST(payload);
  logHead("WiFi", attempt); logf("HTTP %d\n", code);

  String body;
  if (code > 0 && code != HTTP_CODE_NO_CONTENT) {
    body = http.getString();
    Serial.println(F("\n----- [WiFi RAW RESPONSE BODY] -----"));
    Serial.println(body);
    Serial.println(F("------- [END WiFi RAW] --------------\n"));
  }
  http.end();

  if (code == 200) {
    String s = parseStatusFromJsonStrict(body);
    if (s.length()) { applyRelayAndPersist(s); return true; }
    logHead("WiFi", attempt); logln("JSON parse failed");
    return false;
  } else if (code == 204 || code == 304) {
    logHead("WiFi", attempt); logln("No content/Not modified");
    return true;
  }
  return false;
}

/******** GPRS HTTP fetch ********/
bool getStatusViaGPRS(Client& client, int attempt) {
  logHead("GPRS", attempt);
  logln("POST → HTTP");

  String payload = buildControlPayload();

  if (!client.connect(GPRS_HOST, GPRS_PORT)) {
    logHead("GPRS", attempt); logln("connect failed");
    return false;
  }

  String req;
  req.reserve(256 + payload.length());
  req += "POST "; req += GPRS_PATH; req += " HTTP/1.1\r\n";
  req += "Host: "; req += String(GPRS_HOST); req += "\r\n";
  req += "User-Agent: "; req += USER_AGENT; req += "\r\n";
  req += "Connection: close\r\n";
  req += "Content-Type: application/json\r\n";
  req += "X-Control-ID: "; req += CONTROL_ID; req += "\r\n";
  req += "Content-Length: "; req += String(payload.length()); req += "\r\n\r\n";
  req += payload;

  client.setTimeout(GPRS_HTTP_TIMEOUT_MS);
  size_t written = client.print(req);
  if (written != req.length()) {
    logHead("GPRS", attempt); logln("short write");
    client.stop();
    return false;
  }

  uint32_t t0 = millis();
  String resp;
  while (millis() - t0 < GPRS_HTTP_TIMEOUT_MS) {
    while (client.available()) {
      resp += (char)client.read();
      t0 = millis();
      yield();
    }
    if (!client.connected()) break;
    delay(5);
  }
  client.stop();

  int sep = resp.indexOf("\r\n\r\n");
  if (sep < 0) {
    logHead("GPRS", attempt); logln("bad response (no header/body)");
    return false;
  }

  String head = resp.substring(0, sep);
  String body = resp.substring(sep + 4);

  Serial.println(F("\n----- [GPRS RAW RESPONSE] -----"));
  Serial.println(resp);
  Serial.println(F("----- [END GPRS RAW] -----\n"));

  int sp1 = head.indexOf(' ');
  int sp2 = head.indexOf(' ', sp1 + 1);
  int code = (sp1 > 0 && sp2 > sp1) ? head.substring(sp1 + 1, sp2).toInt() : -1;

  logHead("GPRS", attempt); logf("HTTP %d\n", code);

  if (code == 200) {
    String s = parseStatusFromJsonStrict(body);
    if (s.length()) { applyRelayAndPersist(s); return true; }
    logHead("GPRS", attempt); logln("JSON parse failed");
    return false;
  } else if (code == 204 || code == 304) {
    logHead("GPRS", attempt); logln("No content/Not modified");
    return true;
  }
  return false;
}

/******** JSON parse ********/
String parseStatusFromJsonStrict(const String& body) {
  int k = body.indexOf("\"status\"");
  if (k < 0) return "";
  int q1 = body.indexOf('"', k + 8);
  if (q1 < 0) return "";
  int q2 = body.indexOf('"', q1 + 1);
  if (q2 < 0) return "";
  String val = body.substring(q1 + 1, q2);
  val.trim();
  if (val == "ON" || val == "OFF") return val;
  return "";
}

/******** Payload ********/
String buildControlPayload() {
  String s;
  s.reserve(80);
  s += "{\"control_ID\":\""; s += CONTROL_ID;
  s += "\",\"Token\":\""; s += TOKEN; s += "\"}";
  return s;
}

/******** Relay ********/
void applyRelay(const String &status) {
  if (status == "ON") digitalWrite(RELAY_PIN, RELAY_ON);
  else                digitalWrite(RELAY_PIN, RELAY_OFF);

  Serial.print("[RELAY] status="); Serial.print(status);
  Serial.print(" -> pin=");
  Serial.println(digitalRead(RELAY_PIN) == HIGH ? "HIGH (ON)" : "LOW (OFF)");
}

void applyRelayAndPersist(const String& status) {
  if (status == "ON" || status == "OFF") {
    applyRelay(status);
    g_lastStatus = status;
    prefs.putString("status", g_lastStatus);
    lastStatusString = g_lastStatus;
    Serial.printf("[APPLY] Relay → %s (persisted)\n", g_lastStatus.c_str());
  }
}

/******** Info ********/
void showStatusToSerial() {
  Serial.print(F("[INFO] Transport: "));
  if (lastTransport == TRANS_WIFI) Serial.print(F("Wi-Fi"));
  else if (lastTransport == TRANS_GPRS) Serial.print(F("SIM800L"));
  else Serial.print(F("None"));
  Serial.print(F(" | Server status: "));
  Serial.println(lastStatusString);
}

/******** Save last 5 APs ********/
void rememberConnectedAp(const String& ssid, const String& pass) {
  if (!ssid.length()) return;

  String ssidSlots[5];
  String passSlots[5];
  for (int i = 0; i < 5; i++) {
    ssidSlots[i] = prefs.getString(("ssid" + String(i)).c_str(), "");
    passSlots[i] = prefs.getString(("pass" + String(i)).c_str(), "");
  }

  String newSsid[5];
  String newPass[5];
  int idx = 0;

  newSsid[idx] = ssid;
  newPass[idx] = pass;
  idx++;

  for (int i = 0; i < 5 && idx < 5; i++) {
    if (ssidSlots[i].length() && ssidSlots[i] != ssid) {
      newSsid[idx] = ssidSlots[i];
      newPass[idx] = passSlots[i];
      idx++;
    }
  }

  for (int i = 0; i < 5; i++) {
    prefs.putString(("ssid" + String(i)).c_str(), newSsid[i]);
    prefs.putString(("pass" + String(i)).c_str(), newPass[i]);
  }
}

/******** WiFiManager info panel + quick connect ********/
String buildWiFiManagerInfo() {
  String transText = "None yet";
  if (lastTransport == TRANS_WIFI) transText = "Wi-Fi";
  else if (lastTransport == TRANS_GPRS) transText = "SIM800L";

  String savedSsid[5];
  String savedPass[5];
  for (int i = 0; i < 5; i++) {
    savedSsid[i] = prefs.getString(("ssid" + String(i)).c_str(), "");
    savedPass[i] = prefs.getString(("pass" + String(i)).c_str(), "");
  }

  String html;
  html  = "<div style='padding:8px;border:1px solid #ccc;border-radius:8px;margin:8px 0'>";
  html += "<h3>Device " + String(CONTROL_ID) + "</h3>";
  html += "<p>Last transport used: <b>" + transText + "</b></p>";
  html += "<hr><h4>Connect to Saved AP</h4>";

  bool any = false;
  html += "<select id='savedAp' style='width:100%;padding:4px;border-radius:4px;border:1px solid #ccc' onchange='onSavedApChange(this)'>";
  html += "<option value=''>-- Select saved Wi-Fi --</option>";

  for (int i = 0; i < 5; i++) {
    if (savedSsid[i].length()) {
      any = true;
      html += "<option value='" + String(i) + "'>" + savedSsid[i] + "</option>";
    }
  }
  html += "</select>";

  if (!any) {
    html += "<p><em>No saved Wi-Fi networks yet. Connect once and they will appear here.</em></p>";
  }

  html += "<script type='text/javascript'>";
  html += "var apSsid = []; var apPass = [];";
  for (int i = 0; i < 5; i++) {
    if (savedSsid[i].length()) {
      String sEsc = savedSsid[i];
      String pEsc = savedPass[i];
      sEsc.replace("'", "\\'");
      pEsc.replace("'", "\\'");
      html += "apSsid[" + String(i) + "]='" + sEsc + "';";
      html += "apPass[" + String(i) + "]='" + pEsc + "';";
    }
  }

  html += "function onSavedApChange(sel){";
  html += " var v = sel.value; if(!v){return;}";
  html += " var idx = parseInt(v);";
  html += " var s = document.getElementById('s') || document.querySelector('input[name=\"s\"]');";
  html += " var p = document.getElementById('p') || document.querySelector('input[name=\"p\"]');";
  html += " if(s){ s.value = apSsid[idx] || ''; }";
  html += " if(p){ p.value = apPass[idx] || ''; }";
  html += " var f = (s && s.form) ? s.form : document.forms[0];";
  html += " if(f){ f.submit(); }";
  html += "}";
  html += "</script>";

  html += "</div>";
  return html;
}

/******** SIM800 readiness ********/
void selectBangladeshApn() {
  String oper = modem.getOperator();
  oper.trim();
  String u = oper; u.toUpperCase();

  gprsApn = "gpinternet"; gprsUser = ""; gprsPass = "";

  if (u.indexOf("GRAMEEN") >= 0 || u.indexOf("GP") >= 0) gprsApn = "gpinternet";
  else if (u.indexOf("ROBI") >= 0 || u.indexOf("AKTEL") >= 0) gprsApn = "internet";
  else if (u.indexOf("BANGLALINK") >= 0 || u.indexOf("BL") >= 0) gprsApn = "blweb";
  else if (u.indexOf("TELETALK") >= 0) gprsApn = "web";

  Serial.print(F("[GPRS] Operator: ")); Serial.println(oper);
  Serial.print(F("[GPRS] APN: ")); Serial.println(gprsApn);
}

bool ensureGprsReady() {
  static bool serialInited = false;

  if (!serialInited) {
    Serial.println(F("[GPRS] Serial init..."));
    SerialAT.begin(9600, SERIAL_8N1, MODEM_RX, MODEM_TX);
    delay(600);
    serialInited = true;
  }

  if (!modem.testAT()) {
    Serial.println(F("[GPRS] No AT; retry..."));
    modem.testAT(2000);
  }

  if (!modem.isNetworkConnected()) {
    Serial.print(F("[GPRS] Waiting for network..."));
    if (!modem.waitForNetwork(60000)) {
      Serial.println(F(" FAIL"));
      return false;
    }
    Serial.println(F(" OK"));
  }

  if (!modem.isGprsConnected()) {
    selectBangladeshApn();
    Serial.print(F("[GPRS] Connecting APN... "));
    Serial.println(gprsApn);
    if (!modem.gprsConnect(gprsApn.c_str(), gprsUser.c_str(), gprsPass.c_str())) {
      Serial.println(F("[GPRS] APN connect FAIL"));
      return false;
    }
    Serial.println(F("[GPRS] APN connect OK"));
  }

  return true;
}

/******** Tasks ********/

// Core 0: WiFi polling + 90s reconnect window + portal
void TaskWiFiPoll(void* pvParameters) {
  const uint32_t WIFI_POLL_MS = 500;
  const uint32_t RECONNECT_WINDOW_MS = 90000;
  const uint32_t RECONNECT_TRY_EVERY_MS = 5000;

  int wifiAttempt = 1;
  uint32_t nextPollAt = 0;

  bool windowActive = true;         // start window at boot
  uint32_t windowStart = millis();
  uint32_t lastTry = 0;

  Serial.println(F("[WiFiTask] Core0 started"));
  Serial.println(F("[WiFi] Boot: try 90s then portal..."));

  for (;;) {
    uint32_t now = millis();
    wl_status_t st = WiFi.status();

    if (st == WL_CONNECTED) {
      windowActive = false;

      if (now >= nextPollAt) {
        bool ok = getStatusViaWiFi(wifiAttempt);
        if (ok) {
          lastTransport = TRANS_WIFI;
          wifiAttempt = 1;
          nextPollAt = now + WIFI_POLL_MS;
        } else {
          uint32_t d = backoffMs(wifiAttempt++, 2000, 20000);
          Serial.printf("[WiFi] Backoff %lu ms\n", (unsigned long)d);
          nextPollAt = now + d;
        }
        showStatusToSerial();
      }

      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    // not connected -> start a new window if needed
    if (!windowActive) {
      windowActive = true;
      windowStart = now;
      lastTry = 0;
      Serial.println(F("[WiFi] Disconnected. Start 90s reconnect window..."));
    }

    // try reconnect every 5s
    if (now - lastTry >= RECONNECT_TRY_EVERY_MS) {
      Serial.println(F("[WiFi] Trying WiFi.reconnect() ..."));
      WiFi.reconnect();
      lastTry = now;
    }

    // window expired -> portal
    if (now - windowStart >= RECONNECT_WINDOW_MS) {
      Serial.println(F("[WiFi] 90s expired -> WiFiManager portal"));
      runWiFiManagerPortal();

      // if still not connected, next loop starts a fresh window again
      windowActive = false;
      windowStart = millis();
      lastTry = 0;
    }

    vTaskDelay(500 / portTICK_PERIOD_MS);
  }
}

// Core 1: GPRS polling (only when WiFi down)
void TaskGprsPoll(void* pvParameters) {
  const uint32_t NORMAL_POLL_MS = 5000;
  int gprsAttempt = 1;
  uint32_t nextPollAt = 0;

  Serial.println(F("[GPRSTask] Core1 started"));

  for (;;) {
    uint32_t now = millis();

    if (WiFi.status() == WL_CONNECTED) {
      gprsAttempt = 1;
      nextPollAt = now + NORMAL_POLL_MS;
      vTaskDelay(1000 / portTICK_PERIOD_MS);
      continue;
    }

    if (now >= nextPollAt) {
      if (!ensureGprsReady()) {
        uint32_t d = backoffMs(gprsAttempt++, 2000, 30000);
        Serial.printf("[GPRS] Not ready; backoff %lu ms\n", (unsigned long)d);
        nextPollAt = now + d;
        showStatusToSerial();
      } else {
        bool ok = getStatusViaGPRS(gsmClient, gprsAttempt);
        if (ok) {
          lastTransport = TRANS_GPRS;
          gprsAttempt = 1;
          nextPollAt = now + NORMAL_POLL_MS;
        } else {
          uint32_t d = backoffMs(gprsAttempt++, 2000, 30000);
          Serial.printf("[GPRS] Backoff %lu ms\n", (unsigned long)d);
          nextPollAt = now + d;
        }
        showStatusToSerial();
      }
    }

    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}
