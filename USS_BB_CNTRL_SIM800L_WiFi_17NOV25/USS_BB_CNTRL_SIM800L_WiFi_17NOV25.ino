/******************************************************
 * ESP32 + WiFiManager + SIM800L fallback (HTTPS/HTTP)
 * Dual-core version:
 *   - Core 0: WiFi HTTP polling + WiFiManager portal
 *   - Core 1: GPRS (SIM800L) HTTP polling
 *
 * Polls: https://bk.bluebondbd.com/api/device-control/status
 * Expects: { "status": "ON" } or { "status": "OFF" }
 *
 * Relay via BC547 NPN driver:
 *   ESP32 HIGH -> BC547 sinks module IN -> Relay ON
 *   ESP32 LOW  -> IN pulled up -> Relay OFF
 * => ACTIVE-HIGH logic at the ESP32 pin
 ******************************************************/

// ===== Control IDs & Endpoints =====
static const char* CONTROL_ID = "BB-CON-002";
static const char* TOKEN      = "Qz9XpL8*";

// WiFi endpoint (UPDATED)
static const char* WIFI_URL   = "https://bk.bluebondbd.com/api/device-control/status";

// GPRS endpoint (UPDATED PATH only; still HTTP on port 80)
static const char* GPRS_HOST  = "ibdcrm.ussrms.xyz";
static const char* GPRS_PATH  = "/bluebnd_status.php";
static const uint16_t GPRS_PORT = 80;

// ===== Timeouts (bounded blocking) =====
static const uint32_t WIFI_HTTP_TIMEOUT_MS = 10000;  // 10s
static const uint32_t GPRS_HTTP_TIMEOUT_MS = 15000;  // 15s
static const uint32_t SOCKET_FLUSH_MS      = 1000;

// ===== User-Agent / extra hint header =====
static const char* USER_AGENT = "BlueBondCtrl/ESP32 (WiFi|SIM800L)";
static const char* HDR_X_CTRL = "X-Control-ID";

// ===== Preferences (persist last status) =====
#include <Preferences.h>
Preferences prefs;

// Last known relay status (default OFF on first boot)
String g_lastStatus = "OFF";

// Relay: GPIO26 with BC547 driver
#define RELAY_PIN   26
#define RELAY_ON    HIGH
#define RELAY_OFF   LOW

// ===== Dynamic GPRS APN (Bangladesh auto-detect) =====
// Default to GP APN, but will be overridden by operator detection
String gprsApn  = "gpinternet";
String gprsUser = "";
String gprsPass = "";

// SIM800L UART pins (ESP32)  (SIM800 TX->16, SIM800 RX->17)
#define MODEM_RX 16    // ESP32 RX  <-  SIM800 TX
#define MODEM_TX 17    // ESP32 TX  ->  SIM800 RX
#define MODEM_PWR_PIN -1 // set to valid pin if you control PWRKEY/EN

/******** Server (legacy constants, kept for compatibility) ********/
const char* HOST = "bk.bluebondbd.com";
const int   HTTPS_PORT = 443;
const int   HTTP_PORT  = 80;               // fallback for SIM800 if TLS fails
const char* PATH = "/api/device-control/status";

// Toggle this if your SIM800L TLS is finicky.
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
uint32_t lastPollMillis = 0;   // kept for compatibility (not used now)

// SIM800 objects
HardwareSerial SerialAT(1);
TinyGsm modem(SerialAT);

#if USE_SIM800_TLS
  TinyGsmClientSecure gsmClient(modem);
#else
  TinyGsmClient gsmClient(modem);
#endif

/******** Forward decls ********/
void applyRelay(const String &status);
void showStatusToSerial();
String buildWiFiManagerInfo();
String parseStatusFromJsonStrict(const String& body);
String buildControlPayload();
bool parseHttpStatus200(const String& httpResponse);
bool ensureGprsReady();
void rememberConnectedAp(const String& ssid, const String& pass);
void selectBangladeshApn();   // APN auto-detect

// network fetchers
bool getStatusViaWiFi(int attempt);
bool getStatusViaGPRS(Client& client, int attempt);

// dual-core tasks
void TaskWiFiPoll(void* pvParameters);
void TaskGprsPoll(void* pvParameters);

// WiFiManager helper (runs on Core 0)
bool runWiFiManagerPortal();

// ===== Structured logging helpers =====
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

// ===== Exponential backoff + jitter =====
uint32_t backoffMs(int attempt, uint32_t base=2000, uint32_t cap=30000) {
  // attempt: 1→base, 2→2*base, 3→4*base ... up to cap
  uint32_t factor = 1UL << min(attempt-1, 10); // clamp shift
  uint32_t m = min<uint32_t>(cap, base * factor);
  return m + (uint32_t)(esp_random() % 1000); // jitter up to 1s
}

// ===== Apply relay + persist last known status =====
void applyRelayAndPersist(const String& status) {
  if (status == "ON" || status == "OFF") {
    applyRelay(status);                 // actually toggle hardware
    g_lastStatus = status;
    prefs.putString("status", g_lastStatus);
    lastStatusString = g_lastStatus;    // keep info panel accurate
    Serial.printf("[APPLY] Relay → %s (persisted)\n", g_lastStatus.c_str());
  }
}

/******** APN auto-selection for Bangladeshi SIMs ********/
void selectBangladeshApn() {
  String oper = modem.getOperator();   // e.g. "Grameenphone", "ROBI", "Banglalink", "Teletalk"
  oper.trim();
  Serial.print(F("[GPRS] Reported operator: "));
  Serial.println(oper);

  String u = oper;
  u.toUpperCase();

  // Default: GP APN
  gprsApn  = "gpinternet";
  gprsUser = "";
  gprsPass = "";

  if (u.indexOf("GRAMEEN") >= 0 || u.indexOf("GP") >= 0) {
    // Grameenphone
    gprsApn  = "gpinternet";
  } else if (u.indexOf("ROBI") >= 0 || u.indexOf("AKTEL") >= 0) {
    // Robi (ex-Aktel)
    gprsApn  = "internet";
  } else if (u.indexOf("BANGLALINK") >= 0 || u.indexOf("BL") >= 0) {
    // Banglalink
    gprsApn  = "blweb";   // common public APN
  } else if (u.indexOf("TELETALK") >= 0) {
    // Teletalk
    gprsApn  = "web";
  } else {
    // Unknown operator → stick with default GP APN
    gprsApn  = "gpinternet";
  }

  Serial.print(F("[GPRS] Selected APN: "));
  Serial.println(gprsApn);
}

/******** GPRS readiness ********/
bool ensureGprsReady() {
  static bool serialInited = false;

  if (!serialInited) {
    Serial.println(F("[GPRS] Serial init..."));
    SerialAT.begin(9600, SERIAL_8N1, MODEM_RX, MODEM_TX);
    delay(600);
    serialInited = true;
  }

  if (!modem.testAT()) {
    Serial.println(F("[GPRS] Modem no AT; retrying..."));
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
    // auto-detect APN for Bangladeshi operators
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

/******** Setup ********/
void setup() {
  // Anti-glitch: ensure relay OFF at boot
  pinMode(RELAY_PIN, OUTPUT);
  digitalWrite(RELAY_PIN, RELAY_OFF);

  Serial.begin(115200);
  delay(150);

  prefs.begin("soilctrl", false);
  g_lastStatus = prefs.getString("status", "OFF");

  // Apply last known on boot (safety: default OFF if never saved)
  applyRelayAndPersist(g_lastStatus);
  Serial.printf("[BOOT] Restored last status: %s\n", g_lastStatus.c_str());

  if (MODEM_PWR_PIN >= 0) {
    pinMode(MODEM_PWR_PIN, OUTPUT);
    digitalWrite(MODEM_PWR_PIN, HIGH); // adjust if your board needs LOW
  }

  // WiFi STA mode
  WiFi.mode(WIFI_STA);

  showStatusToSerial();

  // ===== Create tasks on both cores =====
  // Core 0 → WiFi polling + WiFiManager portal
  xTaskCreatePinnedToCore(
    TaskWiFiPoll,
    "wifi-poll",
    8192,
    nullptr,
    1,
    nullptr,
    0
  );

  // Core 1 → GPRS polling (SIM800L)
  xTaskCreatePinnedToCore(
    TaskGprsPoll,
    "gprs-poll",
    8192,
    nullptr,
    1,
    nullptr,
    1
  );
}

/******** Main loop (unused now; tasks do the work) ********/
void loop() {
  vTaskDelay(100 / portTICK_PERIOD_MS);
}

/******** WiFiManager helper (Core 0) ********/
// Returns true if WiFi is connected after portal, false otherwise
bool runWiFiManagerPortal() {
  Serial.println(F("[WiFi] Starting WiFiManager portal (no timeout, Core0)..."));

  WiFiManager wm;
  wm.setTitle("BlueBond Controller (WiFi + SIM800L)");

  // Unlimited portal time (default; no setConfigPortalTimeout)

  // Info panel
  String infoHtml = buildWiFiManagerInfo();
  WiFiManagerParameter infoParam(infoHtml.c_str());
  wm.addParameter(&infoParam);

  // autoConnect:
  // 1) Try saved AP credentials first.
  // 2) If fail, open AP "BlueBondController_AP" for config (unlimited).
  bool wifiOK = wm.autoConnect("BlueBondController_AP");

  if (wifiOK) {
    Serial.print(F("[WiFi] Connected via WiFiManager. IP: "));
    Serial.println(WiFi.localIP());
    lastTransport = TRANS_WIFI;

    // remember this SSID + password in the last-5 history
    String ssid = wm.getWiFiSSID();
    String pass = wm.getWiFiPass();
    rememberConnectedAp(ssid, pass);
  } else {
    Serial.println(F("[WiFi] WiFiManager failed / portal closed without config."));
    WiFi.disconnect(true);
    WiFi.mode(WIFI_STA);
    lastTransport = TRANS_GPRS;
  }

  showStatusToSerial();
  return wifiOK;
}

/******** WiFi fetch (with RAW body logging) ********/
bool getStatusViaWiFi(int attempt) {
  logHead("WiFi", attempt);
  logln("POST → HTTPS (bk.bluebondbd.com)");

  String payload = buildControlPayload();
  
  // PAYLOAD body
    Serial.println(F("\n----- [PAYLOAD RAW  BODY] ---------"));
    Serial.println(payload);
    Serial.println(F("---------- [END WiFi RAW] -----------\n"));
  

  WiFiClientSecure tls;
  tls.setTimeout(WIFI_HTTP_TIMEOUT_MS);
  // tls.setCACert(ROOT_CA_PEM); // RECOMMENDED
  tls.setInsecure();              // TEMP if you don't have CA yet

  HTTPClient http;
  if (!http.begin(tls, WIFI_URL)) {
    logHead("WiFi", attempt); logln("http.begin() failed");
    return false;
  }

  http.setTimeout(WIFI_HTTP_TIMEOUT_MS);
  http.addHeader("Content-Type", "application/json");
  http.addHeader("User-Agent", USER_AGENT);
  http.addHeader(HDR_X_CTRL, CONTROL_ID);
 // http.addHeader("Accept", "application/json");                         // NEW
 // http.addHeader("Authorization", String("Bearer ") + TOKEN);           // NEW


  int code = http.POST(payload);
  int len  = http.getSize();
  logHead("WiFi", attempt); logf("HTTP %d, bytes=%d\n", code, len);

  String body;
  if (code > 0 && code != HTTP_CODE_NO_CONTENT) {
    body = http.getString(); // bounded by setTimeout

    // RAW WiFi response body
    Serial.println(F("\n----- [WiFi RAW RESPONSE BODY] -----"));
    Serial.println(body);
    Serial.println(F("------- [END WiFi RAW] --------------\n"));
  }
  http.end();

  if (code == 200) {
    String s = parseStatusFromJsonStrict(body);
    if (s.length()) { applyRelayAndPersist(s); return true; }
    logHead("WiFi", attempt); logln("Bad/unknown JSON → no change");
    return false;
  } else if (code == 204 || code == 304) {
    logHead("WiFi", attempt); logln("No content/Not modified → keep last");
    return true; // soft-success
  }

  return false;
}

/******** GPRS fetch (with RAW full HTTP logging) ********/
bool getStatusViaGPRS(Client& client, int attempt) {
  logHead("GPRS", attempt);
  logln("POST → HTTP (ibdcrm.ussrms.xyz)");

  String payload = buildControlPayload();
  String host = GPRS_HOST;

  if (!client.connect(GPRS_HOST, GPRS_PORT)) {
    logHead("GPRS", attempt); logln("connect() failed");
    return false;
  }

  String req;
  req.reserve(256 + payload.length());
  req += "POST "; req += GPRS_PATH; req += " HTTP/1.1\r\n";
  req += "Host: "; req += host; req += "\r\n";
  req += "User-Agent: "; req += USER_AGENT; req += "\r\n";
  req += "Connection: close\r\n";
  req += "Content-Type: application/json\r\n";
  //req += "Accept: application/json\r\n";                                // NEW
  //req += "Authorization: Bearer "; req += TOKEN; req += "\r\n";         // NEW
  req += "X-Control-ID: "; req += CONTROL_ID; req += "\r\n";
  req += "Content-Length: "; req += String(payload.length()); req += "\r\n\r\n";
  req += payload;

  client.setTimeout(GPRS_HTTP_TIMEOUT_MS);
  size_t written = client.print(req);
  if (written != req.length()) {
    logHead("GPRS", attempt); logln("short write");
    client.stop(); return false;
  }

  uint32_t t0 = millis();
  String resp;
  while (millis() - t0 < GPRS_HTTP_TIMEOUT_MS) {
    while (client.available()) {
      char c = client.read();
      resp += c;
      t0 = millis();
      yield();
    }
    if (!client.connected()) break;
    delay(5);
  }
  client.stop();

  int sep = resp.indexOf("\r\n\r\n");
  if (sep < 0) {
    logHead("GPRS", attempt); logln("no header/body separator");
    return false;
  }
  String head = resp.substring(0, sep);
  String body = resp.substring(sep + 4);

  // RAW GPRS response (headers + body)
  Serial.println(F("\n----- [GPRS RAW RESPONSE] -----"));
  Serial.println(resp);
  Serial.println(F("----- [END GPRS RAW] -----\n"));

  int sp1 = head.indexOf(' ');
  int sp2 = head.indexOf(' ', sp1 + 1);
  int code = (sp1 > 0 && sp2 > sp1) ? head.substring(sp1 + 1, sp2).toInt() : -1;

  logHead("GPRS", attempt); logf("HTTP %d, bytes=%d\n", code, body.length());

  if (code == 200) {
    String s = parseStatusFromJsonStrict(body);
    if (s.length()) { applyRelayAndPersist(s); return true; }
    logHead("GPRS", attempt); logln("Bad/unknown JSON → no change");
    return false;
  } else if (code == 204 || code == 304) {
    logHead("GPRS", attempt); logln("No content/Not modified → keep last");
    return true;
  }

  return false;
}

/******** Helpers ********/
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

bool parseHttpStatus200(const String& httpResponse) {
  int lineEnd = httpResponse.indexOf("\r\n");
  if (lineEnd < 0) return false;
  String firstLine = httpResponse.substring(0, lineEnd);
  firstLine.trim();
  return (firstLine.indexOf(" 200") > 0);
}

String buildControlPayload() {
  String s;
  s.reserve(64);
  s += "{\"control_ID\":\""; s += CONTROL_ID;
  s += "\",\"Token\":\""; s += TOKEN; s += "\"}";
  return s;
}

void applyRelay(const String &status) {
  if (status == "ON") {
    digitalWrite(RELAY_PIN, RELAY_ON);
  } else {
    digitalWrite(RELAY_PIN, RELAY_OFF);
  }
  Serial.print("[RELAY] status="); Serial.print(status);
  Serial.print(" -> pin=");
  Serial.println(digitalRead(RELAY_PIN) == HIGH ? "HIGH (ON)" : "LOW (OFF)");
}

void showStatusToSerial() {
  Serial.print(F("[INFO] Transport: "));
  if (lastTransport == TRANS_WIFI) Serial.print(F("Wi-Fi"));
  else if (lastTransport == TRANS_GPRS) Serial.print(F("SIM800L"));
  else Serial.print(F("None"));
  Serial.print(F(" | Server status: "));
  Serial.println(lastStatusString);
}

/******** SSID + Password history (last 5) ********/
void rememberConnectedAp(const String& ssid, const String& pass) {
  if (!ssid.length()) return;

  // Load existing slots
  String ssidSlots[5];
  String passSlots[5];
  for (int i = 0; i < 5; i++) {
    String kS = "ssid" + String(i);
    String kP = "pass" + String(i);
    ssidSlots[i] = prefs.getString(kS.c_str(), "");
    passSlots[i] = prefs.getString(kP.c_str(), "");
  }

  // Build new list: current AP first, then previous ones (no duplicates)
  String newSsid[5];
  String newPass[5];
  int idx = 0;

  newSsid[idx]  = ssid;
  newPass[idx]  = pass;
  idx++;

  for (int i = 0; i < 5 && idx < 5; i++) {
    if (ssidSlots[i].length() && ssidSlots[i] != ssid) {
      newSsid[idx] = ssidSlots[i];
      newPass[idx] = passSlots[i];
      idx++;
    }
  }

  // Save back to prefs
  for (int i = 0; i < 5; i++) {
    String kS = "ssid" + String(i);
    String kP = "pass" + String(i);
    prefs.putString(kS.c_str(), newSsid[i]);
    prefs.putString(kP.c_str(), newPass[i]);
  }

  Serial.print(F("[WiFi] Remembered AP history: "));
  for (int i = 0; i < 5; i++) {
    if (newSsid[i].length()) {
      Serial.print(newSsid[i]);
      if (i < 4) Serial.print(F(", "));
    }
  }
  Serial.println();
}

// WiFiManager info panel (shown in portal) + quick connect helpers
String buildWiFiManagerInfo() {
  String transText = "None yet";
  if (lastTransport == TRANS_WIFI) transText = "Wi-Fi";
  else if (lastTransport == TRANS_GPRS) transText = "SIM800L";

  // Load last 5 APs from prefs
  String savedSsid[5];
  String savedPass[5];
  for (int i = 0; i < 5; i++) {
    String kS = "ssid" + String(i);
    String kP = "pass" + String(i);
    savedSsid[i] = prefs.getString(kS.c_str(), "");
    savedPass[i] = prefs.getString(kP.c_str(), "");
  }

  String html;
  html  = "<div style='padding:8px;border:1px solid #ccc;border-radius:8px;margin:8px 0'>";
  html += "<h3>Device " + String(CONTROL_ID) + "</h3>";
  html += "<p>Last transport used: <b>" + transText + "</b></p>";

  // Quick connect section
  html += "<hr>";
  html += "<h4>Connect to Saved AP</h4>";

  bool any = false;
  html += "<select id='savedAp' style='width:100%;padding:4px;border-radius:4px;border:1px solid #ccc' ";
  html += "onchange='onSavedApChange(this)'>";
  html += "<option value=''>-- Select saved Wi-Fi --</option>";

  for (int i = 0; i < 5; i++) {
    if (savedSsid[i].length()) {
      any = true;
      html += "<option value='" + String(i) + "'>";
      html += savedSsid[i];
      html += "</option>";
    }
  }
  html += "</select>";

  if (!any) {
    html += "<p><em>No saved Wi-Fi networks yet. Connect once and they will appear here.</em></p>";
  }

  // JS arrays with SSID + password and auto-connect logic
  html += "<script type='text/javascript'>";
  html += "var apSsid = [];";
  html += "var apPass = [];";
  for (int i = 0; i < 5; i++) {
    if (savedSsid[i].length()) {
      // NOTE: this simple replacement avoids breaking single-quote JS strings in common cases
      String sEsc = savedSsid[i];
      String pEsc = savedPass[i];
      sEsc.replace("'", "\\'");
      pEsc.replace("'", "\\'");
      html += "apSsid[" + String(i) + "]='" + sEsc + "';";
      html += "apPass[" + String(i) + "]='" + pEsc + "';";
    }
  }

  html += "function onSavedApChange(sel){";
  html += " var v = sel.value;";
  html += " if(!v){return;}";
  html += " var idx = parseInt(v);";
  html += " var s = document.getElementById('s') || document.querySelector('input[name=\"s\"]');";
  html += " var p = document.getElementById('p') || document.querySelector('input[name=\"p\"]');";
  html += " if(s){ s.value = apSsid[idx] || ''; }";
  html += " if(p){ p.value = apPass[idx] || ''; }";
  html += " var f = (s && s.form) ? s.form : document.forms[0];";
  html += " if(f){ f.submit(); }";  // auto-submit to connect
  html += "}";
  html += "</script>";

  html += "</div>";
  return html;
}

/******** Dual-core tasks ********/

// Core 0: WiFi HTTP polling + WiFiManager control
void TaskWiFiPoll(void* pvParameters) {
  const uint32_t NORMAL_POLL_MS = 500;          // WiFi polling interval
  const uint32_t RECONNECT_INTERVAL_MS = 5000; // 5s between WiFi.begin() attempts
  const int      MAX_RECONNECT_ATTEMPTS_BEFORE_PORTAL = 6;

  int wifiAttempt = 1;
  uint32_t nextPollAt = 0;

  bool startupPortalDone = false;
  bool everConnectedWifi = false;
  uint32_t lastReconnectTry = 0;
  int reconnectAttempts = 0;

  Serial.println(F("[WiFiTask] Started on Core 0"));

  for (;;) {
    uint32_t now = millis();
    wl_status_t st = WiFi.status();

    // ===== CASE: WiFi currently connected =====
    if (st == WL_CONNECTED) {
      everConnectedWifi = true;
      reconnectAttempts = 0; // reset

      if (now >= nextPollAt) {
        bool ok = getStatusViaWiFi(wifiAttempt);
        if (ok) {
          lastTransport = TRANS_WIFI;
          wifiAttempt = 1;
          nextPollAt = now + NORMAL_POLL_MS;
        } else {
          uint32_t d = backoffMs(wifiAttempt++, 2000, 20000); // 2s→...→20s
          Serial.printf("[WiFi] Backoff %lu ms\n", (unsigned long)d);
          nextPollAt = now + d;
        }
        showStatusToSerial();
      }

      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    // ===== CASE: WiFi is NOT connected =====
    // GPRS (Core 1) will handle traffic now.

    // 1) On startup, first time: open portal immediately (unlimited)
    if (!startupPortalDone && !everConnectedWifi) {
      Serial.println(F("[WiFi] No Wi-Fi at startup -> running initial WiFiManager portal..."));
      startupPortalDone = true;
      runWiFiManagerPortal();
      // after portal returns, either WiFi connected or still not; loop will re-check status
      vTaskDelay(500 / portTICK_PERIOD_MS);
      continue;
    }

    // 2) After we have had WiFi once and it dropped:
    if (everConnectedWifi) {
      // Try reconnecting to saved AP via WiFi.begin() every RECONNECT_INTERVAL_MS
      if (now - lastReconnectTry > RECONNECT_INTERVAL_MS) {
        Serial.println(F("[WiFi] Disconnected after being connected. Trying WiFi.begin() to saved AP..."));
        WiFi.begin();   // uses stored credentials from WiFiManager
        lastReconnectTry = now;
        reconnectAttempts++;
      }

      // If many reconnect attempts failed, reopen WiFiManager portal (unlimited)
      if (reconnectAttempts >= MAX_RECONNECT_ATTEMPTS_BEFORE_PORTAL) {
        Serial.println(F("[WiFi] Reconnect attempts exceeded. Reopening WiFiManager portal..."));
        reconnectAttempts = 0;
        runWiFiManagerPortal();
        // After portal, if still not connected the loop continues with GPRS active.
        lastReconnectTry = millis();
      }
    } else {
      // neverConnectedWifi && startupPortalDone but still no WiFi:
      // do nothing special; GPRS keeps working; user can reset if needed
    }

    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

// Core 1: GPRS HTTP polling (only when WiFi NOT connected)
void TaskGprsPoll(void* pvParameters) {
  const uint32_t NORMAL_POLL_MS = 5000; // regular poll interval
  int gprsAttempt = 1;
  uint32_t nextPollAt = 0;

  Serial.println(F("[GPRSTask] Started on Core 1"));

  for (;;) {
    uint32_t now = millis();

    // Only use GPRS when WiFi is NOT connected
    if (WiFi.status() == WL_CONNECTED) {
      // WiFi is handling things; keep GPRS idle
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
          uint32_t d = backoffMs(gprsAttempt++, 2000, 30000); // 2s→...→30s
          Serial.printf("[GPRS] Backoff %lu ms\n", (unsigned long)d);
          nextPollAt = now + d;
        }
        showStatusToSerial();
      }
    }

    vTaskDelay(100 / portTICK_PERIOD_MS); // small yield
  }
}
