#include "WebPortal.h"

#include <ESPAsyncWebServer.h>
#include <Preferences.h>
#include <WiFi.h>
#include <esp_random.h>
#include <esp_wifi.h>
#include <time.h>

#include "WebPortalPages.h"
#include "RestartCause.h"
#include "secrets.h" // SETTINGS_PASSWORD - gitignored, copy secrets.h.example to fill in

// ===================== Shared state owned by main.cpp =====================
// Plain extern globals/functions, matching this codebase's existing flat
// style rather than introducing a bigger shared-state header.
extern bool wifiConnected;
extern float sensorVoltage;
extern float sensorPercentage;
extern float sensorWaterLevel;
extern bool completedFirstSensorReading;
extern unsigned long lastHeardFromSensorTime;
extern bool isFilling;
extern bool fillingPaused;
extern void adjustDesiredWaterLevel(float delta);
extern void toggleFreezeProtect();
extern void checkFilling();
extern float getPreferredWaterLevel();
extern bool getFreezeProtectState();
// Capacitive-pad diagnostics, so pad sensitivity drift and I2C bus recovery
// are observable from the settings page rather than only via a serial cable.
extern size_t formatTouchDiagnostics(char *out, size_t outLen);
extern uint32_t getTouchI2cRecoveryCount();
extern int16_t getTouchTouchDelta();
extern size_t formatRadioDiagnostics(char *out, size_t outLen);
extern esp_reset_reason_t bootResetReason;
extern RestartCause bootRestartCause;
extern const char *resetReasonName(esp_reset_reason_t reason);
extern const char *restartCauseName(RestartCause cause);

namespace WebPortal {

// ===================== Config, persisted in NVS under "wcv9" =====================
static Preferences prefs;
static String savedStaSsid;
static String savedStaPass;
static bool apConfirmed = false;
static String carbonHost;
static uint16_t carbonPort = CARBON_CACHE_PORT_DEFAULT;

static const char *AP_SSID = "WaterController-Setup";
static const char *NTP_SERVER = "pool.ntp.org";
// US Central time with automatic DST (CST6CDT, DST starts 2nd Sun in March, ends 1st Sun in November)
static const char *TZ_INFO = "CST6CDT,M3.2.0,M11.1.0";

static AsyncWebServer server(80);

// ===================== Session/auth =====================
// Single admin, single active session - proportionate to a LAN-only,
// one-household embedded device, not multi-user/enterprise auth.
static char sessionToken[33] = {0}; // 32 hex chars + NUL, 0-length = no session
static uint32_t sessionLastActivityMs = 0;
static const uint32_t SESSION_TTL_MS = 30UL * 60UL * 1000UL;

static uint8_t loginFailCount = 0;
static bool loginLockoutActive = false;
static uint32_t loginLockoutStartMs = 0;
static const uint8_t LOGIN_MAX_FAILS = 5;
static const uint32_t LOGIN_LOCKOUT_MS = 5UL * 60UL * 1000UL;

// ===================== WiFi test-then-confirm state machine =====================
enum WifiTestState { WIFI_TEST_IDLE, WIFI_TEST_TESTING, WIFI_TEST_SUCCESS, WIFI_TEST_FAILED };
static WifiTestState wifiTestState = WIFI_TEST_IDLE;
static uint32_t wifiTestStartMs = 0;
static uint32_t wifiTestResultStartMs = 0;
static String pendingTestSsid;
static String pendingTestPass;
static const uint32_t WIFI_TEST_TIMEOUT_MS = 20000;
static const uint32_t WIFI_TEST_RESULT_DISPLAY_MS = 8000;

static bool lastWifiConnectedState = false;

// ===================== STA reconnect =====================
// The ESP32 doesn't always recover from every disconnect on its own (e.g. an
// AP-side CCMP replay rejection can drop the driver to a bare "INIT" state
// that a soft WiFi.reconnect() won't reliably clear) - so once WiFi has been
// confirmed working, re-issue a full WiFi.begin() while disconnected.
//
// Retries back off exponentially. The core's own auto-reconnect is disabled
// because it retries instantly after every failure, which together with a
// fixed-interval begin() hammered the AP with association attempts for as
// long as an outage lasted - enough for many APs to temporarily block the
// client while every other device stays connected.
static uint32_t lastReconnectAttemptMs = 0;
static uint32_t reconnectDelayMs = 0;
static uint32_t disconnectedSinceMs = 0;  // when the current outage started
static uint32_t lastRadioResetMs = 0;
static const uint32_t RECONNECT_FIRST_DELAY_MS = 1000;   // quick retry for a one-off blip
static const uint32_t RECONNECT_MIN_DELAY_MS = 15000;    // long enough for scan+auth+DHCP to finish
static const uint32_t RECONNECT_MAX_DELAY_MS = 60000;
// If still down after this long, power-cycle the WiFi driver entirely, in
// case it is wedged in a state that begin() alone doesn't clear.
static const uint32_t RADIO_RESET_AFTER_MS = 10UL * 60UL * 1000UL;

// ===================== WiFi diagnostics =====================
// Exposed via metrics and the status page so drops can be diagnosed after the
// fact. wifiLastDisconnectReason is written from the WiFi event task.
static volatile uint8_t wifiLastDisconnectReason = 0;
static uint32_t wifiDropCount = 0;        // connected -> disconnected edges
static uint32_t wifiReconnectAttempts = 0;
static uint32_t wifiRadioResetCount = 0;

// ===================== Pending reboot =====================
static bool rebootPending = false;
static uint32_t rebootRequestedMs = 0;
static const uint32_t REBOOT_DELAY_MS = 500; // lets the HTTP response flush first

// ===================== Small helpers =====================

static String jsonEscape(const String &in) {
  String out;
  out.reserve(in.length() + 4);
  for (size_t i = 0; i < in.length(); i++) {
    char c = in[i];
    if (c == '"' || c == '\\') {
      out += '\\';
    }
    out += c;
  }
  return out;
}

static String getCookieValue(AsyncWebServerRequest *request, const String &name) {
  if (!request->hasHeader("Cookie")) {
    return String();
  }
  String cookie = request->header("Cookie");
  String key = name + "=";
  int idx = cookie.indexOf(key);
  if (idx < 0) {
    return String();
  }
  int start = idx + key.length();
  int end = cookie.indexOf(';', start);
  if (end < 0) {
    end = cookie.length();
  }
  return cookie.substring(start, end);
}

static bool isAuthed(AsyncWebServerRequest *request) {
  if (sessionToken[0] == '\0') {
    return false;
  }
  if (millis() - sessionLastActivityMs > SESSION_TTL_MS) {
    sessionToken[0] = '\0';
    return false;
  }
  String token = getCookieValue(request, "session");
  if (token.length() == 0 || token != String(sessionToken)) {
    return false;
  }
  sessionLastActivityMs = millis(); // sliding expiry
  return true;
}

static void startSession(AsyncWebServerResponse *response) {
  uint32_t r[4] = {esp_random(), esp_random(), esp_random(), esp_random()};
  snprintf(sessionToken, sizeof(sessionToken), "%08x%08x%08x%08x", r[0], r[1], r[2], r[3]);
  sessionLastActivityMs = millis();
  response->addHeader("Set-Cookie", String("session=") + sessionToken + "; Path=/; HttpOnly; Max-Age=1800");
}

static String renderPage(const char *pageProgmem) {
  String html(pageProgmem);
  html.replace("%CSS%", String(PORTAL_CSS));
  return html;
}

// ===================== WiFi state machine =====================

// disconnectReasonName() is unsafe for 0, which is what we hold before the
// first disconnect event.
static const char *reasonName(uint8_t reason) {
  return reason ? WiFi.disconnectReasonName((wifi_err_reason_t)reason) : "none";
}

static void onWifiEvent(arduino_event_id_t event, arduino_event_info_t info) {
  if (event != ARDUINO_EVENT_WIFI_STA_DISCONNECTED) {
    return;
  }
  uint8_t reason = info.wifi_sta_disconnected.reason;
  // ASSOC_LEAVE is our own WiFi.disconnect() before a retry - keep the
  // reason that actually caused the outage instead.
  if (reason != WIFI_REASON_ASSOC_LEAVE) {
    wifiLastDisconnectReason = reason;
  }
}

// STA settings applied before every connect. Re-applied each time because a
// radio reset (WIFI_OFF) restores the driver defaults.
static void applyStaRadioConfig() {
  WiFi.setAutoReconnect(false); // serviceStaReconnect() owns retry pacing
  // Modem sleep makes the STA skip beacons; with some APs that shows up as
  // beacon-timeout disconnects. This device is mains powered.
  WiFi.setSleep(false);
  // Default fast scan joins the first AP found with this SSID, not the
  // strongest - matters with mesh nodes / multiple APs.
  WiFi.setScanMethod(WIFI_ALL_CHANNEL_SCAN);
  WiFi.setSortMethod(WIFI_CONNECT_AP_BY_SIGNAL);
  // The C6 defaults to 802.11ax (WiFi 6), which has known interop problems
  // with some APs. This device needs a few hundred bytes a minute, so b/g/n
  // costs nothing.
  esp_err_t err = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
  if (err != ESP_OK) {
    Serial.printf("WiFi: set protocol failed: %s\n", esp_err_to_name(err));
  }
}

// Connects to previously-confirmed STA credentials and marks the retry clock
// so serviceStaReconnect() doesn't immediately pile on another attempt.
static void beginStaConnect(const String &ssid, const String &pass) {
  applyStaRadioConfig();
  WiFi.begin(ssid.c_str(), pass.c_str());
  lastReconnectAttemptMs = millis();
}

static void beginWifiTest(const String &ssid, const String &pass) {
  pendingTestSsid = ssid;
  pendingTestPass = pass;
  wifiTestState = WIFI_TEST_TESTING;
  wifiTestStartMs = millis();
  WiFi.mode(WIFI_AP_STA);
  WiFi.softAP(AP_SSID); // re-assert AP so the settings page stays reachable during the test
  applyStaRadioConfig();
  WiFi.begin(pendingTestSsid.c_str(), pendingTestPass.c_str());
}

static void serviceWifiTestStateMachine() {
  if (wifiTestState == WIFI_TEST_TESTING) {
    if (WiFi.status() == WL_CONNECTED) {
      prefs.putString("sta_ssid", pendingTestSsid);
      prefs.putString("sta_pass", pendingTestPass);
      prefs.putBool("ap_confirmed", true);
      savedStaSsid = pendingTestSsid;
      savedStaPass = pendingTestPass;
      apConfirmed = true;
      wifiTestState = WIFI_TEST_SUCCESS;
      wifiTestResultStartMs = millis();
    } else if (millis() - wifiTestStartMs > WIFI_TEST_TIMEOUT_MS) {
      WiFi.disconnect();
      if (savedStaSsid.length() > 0) {
        beginStaConnect(savedStaSsid, savedStaPass); // restore the previously-working connection
      }
      wifiTestState = WIFI_TEST_FAILED;
      wifiTestResultStartMs = millis();
    }
  } else if (wifiTestState == WIFI_TEST_SUCCESS || wifiTestState == WIFI_TEST_FAILED) {
    if (millis() - wifiTestResultStartMs > WIFI_TEST_RESULT_DISPLAY_MS) {
      if (wifiTestState == WIFI_TEST_SUCCESS) {
        WiFi.mode(WIFI_STA); // confirmed - drop the AP for good until an explicit reset
      } else {
        WiFi.mode(WIFI_AP);
        WiFi.softAP(AP_SSID);
      }
      wifiTestState = WIFI_TEST_IDLE;
    }
  }
}

static void serviceWifiConnectedEdge() {
  bool nowConnected = WiFi.status() == WL_CONNECTED;
  if (nowConnected == lastWifiConnectedState) {
    return;
  }
  lastWifiConnectedState = nowConnected;
  wifiConnected = nowConnected;
  if (nowConnected) {
    Serial.printf("WiFi connected, IP: %s, BSSID: %s, channel: %ld, RSSI: %d dBm\n",
                  WiFi.localIP().toString().c_str(), WiFi.BSSIDstr().c_str(), (long)WiFi.channel(),
                  (int)WiFi.RSSI());
    configTzTime(TZ_INFO, NTP_SERVER);
    disconnectedSinceMs = 0;
  } else {
    wifiDropCount++;
    disconnectedSinceMs = millis();
    // Retry quickly once, then back off - see serviceStaReconnect().
    lastReconnectAttemptMs = millis();
    reconnectDelayMs = RECONNECT_FIRST_DELAY_MS;
    uint8_t reason = wifiLastDisconnectReason;
    Serial.printf("WiFi disconnected, reason %u (%s)\n", reason,
                  reasonName(reason));
  }
}

// Only relevant once WiFi has been confirmed and we're not mid-test - the
// AP-only (unconfigured) and WiFi-test states manage the radio themselves.
static void serviceStaReconnect() {
  if (!apConfirmed || wifiTestState != WIFI_TEST_IDLE) {
    return;
  }
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }
  uint32_t now = millis();
  if (disconnectedSinceMs == 0) {
    // Never connected since boot - the initial begin() is in flight.
    disconnectedSinceMs = now;
    reconnectDelayMs = RECONNECT_MIN_DELAY_MS;
  }
  if (now - lastReconnectAttemptMs < reconnectDelayMs) {
    return;
  }

  wifiReconnectAttempts++;
  reconnectDelayMs = reconnectDelayMs < RECONNECT_MIN_DELAY_MS ? RECONNECT_MIN_DELAY_MS
                                                                : min(reconnectDelayMs * 2, RECONNECT_MAX_DELAY_MS);
  uint8_t reason = wifiLastDisconnectReason;
  bool resetRadio = now - disconnectedSinceMs > RADIO_RESET_AFTER_MS &&
                    (lastRadioResetMs == 0 || now - lastRadioResetMs > RADIO_RESET_AFTER_MS);
  if (resetRadio) {
    Serial.printf("WiFi down %lus (last reason %u: %s) - resetting WiFi driver\n",
                  (unsigned long)((now - disconnectedSinceMs) / 1000), reason,
                  reasonName(reason));
    wifiRadioResetCount++;
    lastRadioResetMs = now;
    WiFi.mode(WIFI_OFF);
    WiFi.mode(WIFI_STA);
  } else {
    Serial.printf("WiFi still disconnected (last reason %u: %s) - retrying, next in %lus\n", reason,
                  reasonName(reason), (unsigned long)(reconnectDelayMs / 1000));
    WiFi.disconnect();
  }
  beginStaConnect(savedStaSsid, savedStaPass);
}

static const char *wifiTestStateName() {
  switch (wifiTestState) {
  case WIFI_TEST_TESTING:
    return "testing";
  case WIFI_TEST_SUCCESS:
    return "success";
  case WIFI_TEST_FAILED:
    return "failed";
  default:
    return "idle";
  }
}

// ===================== Route handlers =====================

static void handleRoot(AsyncWebServerRequest *request) {
  if (isAuthed(request)) {
    request->send(200, "text/html", renderPage(SETTINGS_PAGE_HTML));
  } else {
    request->send(200, "text/html", renderPage(LOGIN_PAGE_HTML));
  }
}

static void handleLogin(AsyncWebServerRequest *request) {
  if (loginLockoutActive) {
    if (millis() - loginLockoutStartMs > LOGIN_LOCKOUT_MS) {
      loginLockoutActive = false;
    } else {
      uint32_t retryAfterSec = (LOGIN_LOCKOUT_MS - (millis() - loginLockoutStartMs)) / 1000;
      char body[48];
      snprintf(body, sizeof(body), "{\"retryAfterSec\":%lu}", (unsigned long)retryAfterSec);
      request->send(429, "application/json", body);
      return;
    }
  }

  String password = request->hasArg("password") ? request->arg("password") : "";
  if (password.length() > 0 && password == SETTINGS_PASSWORD) {
    loginFailCount = 0;
    AsyncWebServerResponse *response = request->beginResponse(200, "text/plain", "ok");
    startSession(response);
    request->send(response);
    return;
  }

  loginFailCount++;
  if (loginFailCount >= LOGIN_MAX_FAILS) {
    loginLockoutActive = true;
    loginLockoutStartMs = millis();
    loginFailCount = 0;
  }
  request->send(401, "text/plain", "unauthorized");
}

static void handleLogout(AsyncWebServerRequest *request) {
  sessionToken[0] = '\0';
  request->send(200, "text/plain", "ok");
}

static void handleStatus(AsyncWebServerRequest *request) {
  if (!isAuthed(request)) {
    request->send(401, "text/plain", "unauthorized");
    return;
  }

  bool apActive = WiFi.getMode() == WIFI_AP || WiFi.getMode() == WIFI_AP_STA;
  String staSsid = wifiConnected ? WiFi.SSID() : savedStaSsid;
  String staIp = wifiConnected ? WiFi.localIP().toString() : "";
  String apIp = apActive ? WiFi.softAPIP().toString() : "";
  long lastHeardSecsAgo = completedFirstSensorReading ? (long)((millis() - lastHeardFromSensorTime) / 1000) : -1;

  // ~86 chars per pad at worst (4-digit readings, signed delta) plus
  // brackets, and up to ~95 more per pad for the PHANTOM_TRACE counters.
  char touchPads[832];
  formatTouchDiagnostics(touchPads, sizeof(touchPads));

  char radio[320];
  formatRadioDiagnostics(radio, sizeof(radio));

  uint8_t lastReason = wifiLastDisconnectReason;

  char body[2304];
  snprintf(body, sizeof(body),
           "{\"wifiConnected\":%s,\"apActive\":%s,\"staSsid\":\"%s\",\"staIp\":\"%s\","
           "\"apIp\":\"%s\","
           "\"wifiTest\":\"%s\",\"sensorWaterLevel\":%.2f,\"sensorVoltage\":%.2f,"
           "\"sensorPercentage\":%.1f,\"preferredWaterLevel\":%.1f,\"inFreezeProtect\":%s,"
           "\"isFilling\":%s,\"fillingPaused\":%s,\"lastHeardSecsAgo\":%ld,"
           "\"carbonHost\":\"%s\",\"carbonPort\":%u,\"uptimeMs\":%lu,"
           "\"touchPads\":%s,\"touchDelta\":%d,\"touchI2cRecoveries\":%lu,"
           "\"resetReason\":\"%s\",\"restartCause\":\"%s\",\"radio\":%s,"
           "\"wifiRssi\":%d,\"wifiDrops\":%lu,\"wifiReconnectAttempts\":%lu,"
           "\"wifiRadioResets\":%lu,\"wifiLastReason\":\"%u %s\"}",
           wifiConnected ? "true" : "false", apActive ? "true" : "false", jsonEscape(staSsid).c_str(),
           staIp.c_str(), apIp.c_str(), wifiTestStateName(), sensorWaterLevel, sensorVoltage, sensorPercentage,
           getPreferredWaterLevel(), getFreezeProtectState() ? "true" : "false", isFilling ? "true" : "false",
           fillingPaused ? "true" : "false", lastHeardSecsAgo, jsonEscape(carbonHost).c_str(), carbonPort,
           (unsigned long)millis(), touchPads, (int)getTouchTouchDelta(),
           (unsigned long)getTouchI2cRecoveryCount(), resetReasonName(bootResetReason),
           restartCauseName(bootRestartCause), radio, wifiConnected ? (int)WiFi.RSSI() : 0,
           (unsigned long)wifiDropCount, (unsigned long)wifiReconnectAttempts,
           (unsigned long)wifiRadioResetCount, lastReason,
           reasonName(lastReason));
  request->send(200, "application/json", body);
}

static void handleLevel(AsyncWebServerRequest *request) {
  if (!isAuthed(request)) {
    request->send(401, "text/plain", "unauthorized");
    return;
  }
  float delta = request->hasArg("delta") ? request->arg("delta").toFloat() : 0.0f;
  adjustDesiredWaterLevel(delta);
  checkFilling();
  request->send(200, "text/plain", "ok");
}

static void handleFreeze(AsyncWebServerRequest *request) {
  if (!isAuthed(request)) {
    request->send(401, "text/plain", "unauthorized");
    return;
  }
  toggleFreezeProtect();
  checkFilling();
  request->send(200, "text/plain", "ok");
}

static void handleWifiConfig(AsyncWebServerRequest *request) {
  if (!isAuthed(request)) {
    request->send(401, "text/plain", "unauthorized");
    return;
  }
  String ssid = request->hasArg("ssid") ? request->arg("ssid") : "";
  String pass = request->hasArg("password") ? request->arg("password") : "";
  if (ssid.length() == 0) {
    request->send(400, "text/plain", "ssid required");
    return;
  }
  beginWifiTest(ssid, pass);
  request->send(200, "text/plain", "testing");
}

static void handleCarbonConfig(AsyncWebServerRequest *request) {
  if (!isAuthed(request)) {
    request->send(401, "text/plain", "unauthorized");
    return;
  }
  String host = request->hasArg("host") ? request->arg("host") : "";
  int port = request->hasArg("port") ? request->arg("port").toInt() : 0;
  if (host.length() == 0 || port <= 0 || port > 65535) {
    request->send(400, "text/plain", "invalid host/port");
    return;
  }
  setCarbonConfig(host, (uint16_t)port);
  request->send(200, "text/plain", "ok");
}

static void handleReboot(AsyncWebServerRequest *request) {
  if (!isAuthed(request)) {
    request->send(401, "text/plain", "unauthorized");
    return;
  }
  rebootPending = true;
  rebootRequestedMs = millis();
  request->send(200, "text/plain", "rebooting");
}

static void registerRoutes() {
  server.on("/", HTTP_GET, handleRoot);
  server.on("/login", HTTP_POST, handleLogin);
  server.on("/logout", HTTP_POST, handleLogout);
  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/level", HTTP_POST, handleLevel);
  server.on("/api/freeze", HTTP_POST, handleFreeze);
  server.on("/api/wifi", HTTP_POST, handleWifiConfig);
  server.on("/api/carbon", HTTP_POST, handleCarbonConfig);
  server.on("/api/reboot", HTTP_POST, handleReboot);
}

// ===================== Public API =====================

void begin() {
  prefs.begin("wcv9", false);
  apConfirmed = prefs.getBool("ap_confirmed", false);
  savedStaSsid = prefs.getString("sta_ssid", "");
  savedStaPass = prefs.getString("sta_pass", "");
  carbonHost = prefs.getString("carbon_host", CARBON_CACHE_HOSTNAME_DEFAULT);
  carbonPort = prefs.getUShort("carbon_port", CARBON_CACHE_PORT_DEFAULT);

  registerRoutes();
  WiFi.onEvent(onWifiEvent);

  if (apConfirmed && savedStaSsid.length() > 0) {
    WiFi.mode(WIFI_STA);
    beginStaConnect(savedStaSsid, savedStaPass);
    Serial.printf("Connecting to WiFi \"%s\"...\n", savedStaSsid.c_str());
  } else {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID);
    Serial.printf("Access point \"%s\" started, IP: %s\n", AP_SSID, WiFi.softAPIP().toString().c_str());
  }

  server.begin();
}

void poll() {
  serviceWifiTestStateMachine();
  serviceWifiConnectedEdge();
  serviceStaReconnect();
  if (rebootPending && millis() - rebootRequestedMs > REBOOT_DELAY_MS) {
    restartWithCause(RESTART_CAUSE_WEB_REQUEST);
  }
}

String getCarbonHost() { return carbonHost; }

uint16_t getCarbonPort() { return carbonPort; }

uint32_t getWifiDropCount() { return wifiDropCount; }
uint32_t getWifiReconnectAttempts() { return wifiReconnectAttempts; }
uint32_t getWifiRadioResetCount() { return wifiRadioResetCount; }
uint8_t getWifiLastDisconnectReason() { return wifiLastDisconnectReason; }

void setCarbonConfig(const String &host, uint16_t port) {
  carbonHost = host;
  carbonPort = port;
  prefs.putString("carbon_host", host);
  prefs.putUShort("carbon_port", port);
}

void resetWifiAndReboot() {
  prefs.remove("sta_ssid");
  prefs.remove("sta_pass");
  prefs.putBool("ap_confirmed", false);
  restartWithCause(RESTART_CAUSE_WIFI_RESET);
}

} // namespace WebPortal
