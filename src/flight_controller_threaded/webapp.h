#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <AsyncTCP.h>             // by ESP32Async
#include <ESPAsyncWebServer.h>    // by ESP32Async
#include <WiFiUdp.h>
#include <string.h>

//#include "commands.h"
#include "index_html.h"
#include "mon_struts.h"
#include "esp_heap_caps.h"

// ---- WiFi Settings ---- //
#define USE_ACCESS_POINT true 

const char *AP_SSID = "Aerial Matrix";
const char *AP_PASS = "12345678"; // at least 8 characters

IPAddress AP_IP(192, 168, 4, 1);
IPAddress AP_GATEWAY(192, 168, 4, 1);
IPAddress AP_SUBNET(255, 255, 255, 0);

const char *WIFI_SSID = "your_ssid"; // only used when USE_ACCESS_POINT is false
const char *WIFI_PASS = "your_password";
// ------------------

// ---- Monitoring ---- //
static char  buf[SYSMON_LINES_BUF_BYTES];
static char *lines[SYSMON_MAX_LINES];
// -------------------- //

// ---- Attachments ---- //
// Only the LIGHT module is identified by its sense-pin voltage.
// Grove AI, Portenta AI and Environmental modules have no sense pin wired,
// so they are detected through the health API instead (see "Module health").
#define LIGHT_MODULE          2500    //  2.0V (PCB divider)
// (unused now - no sense pin on these modules)
//#define GROVE_AI_MODULE       2500    //  2.0V
//#define PORTENTA_AI_MODULE    1850    //  1.5V
//#define ENVIRONMENTAL_MODULE  1250    //  1.0V

#define ATTACHMENT_1        18
#define ATTACHMENT_1_SENSE  17
#define ATTACHMENT_2        5
#define ATTACHMENT_2_SENSE  4
volatile uint8_t togglePin = 0;   // set from attachment detection (see updateTogglePin)

#define ATTACH_TOLERANCE   100   // +/- ADC counts around each signature
#define ATTACH_SCAN_MS     500   // how often the loop rescans the attachments
 
enum AttachmentType : uint8_t {
  ATT_NONE = 0,
  ATT_LIGHT,
  ATT_GROVE_AI,
  ATT_PORTENTA_AI,
  ATT_ENVIRONMENTAL
};
 
// attachments[0] = attachment 1, attachments[1] = attachment 2
// (each port holds at most one module; either port may be empty)
static AttachmentType attachments[2] = { ATT_NONE, ATT_NONE };

static const char *attachmentName(AttachmentType t) {
  switch (t) {
    case ATT_LIGHT:         return "LIGHT";
    case ATT_GROVE_AI:      return "GROVE_AI";
    case ATT_PORTENTA_AI:   return "PORTENTA_AI";
    case ATT_ENVIRONMENTAL: return "ENVIRONMENTAL";
    default:                return "NONE";
  }
}

// Sense-pin read: only the light module can be identified this way.
static AttachmentType readSensedAttachment(uint8_t sensePin) {
  int counts = analogRead(sensePin);
  if (abs(counts - LIGHT_MODULE) <= ATTACH_TOLERANCE) return ATT_LIGHT;
  return ATT_NONE;  // empty port, or a module with no sense pin
}
// --------------------- //

// ---- Module health / data ---- //
#define MODULE_TIMEOUT_MS 15000     // a module is "attached" while it has pinged within this window

// Modules that are detected via the health API (no sense pin)
enum HealthModule : uint8_t {
  HM_ENV = 0,
  HM_GROVE,
  HM_PORTENTA,
  HM_COUNT
};

struct ModuleHealth {
  volatile uint32_t lastSeen;
  volatile bool     everSeen;
  volatile int8_t   requestedPort;   // -1 = module didn't say, 0 = port 1, 1 = port 2
};

static ModuleHealth modHealth[HM_COUNT] = {
  { 0, false, -1 },   // HM_ENV
  { 0, false, -1 },   // HM_GROVE
  { 0, false, -1 },   // HM_PORTENTA
};

static const AttachmentType hmAttachType[HM_COUNT] = {
  ATT_ENVIRONMENTAL, ATT_GROVE_AI, ATT_PORTENTA_AI
};

// Which port each health module currently occupies (-1 = none). Sticky, so a
// module doesn't hop between ports as other modules come and go.
static int8_t hmSlot[HM_COUNT] = { -1, -1, -1 };

static bool moduleAlive(HealthModule m) {
  if (!modHealth[m].everSeen) return false;
  return (millis() - modHealth[m].lastSeen) <= MODULE_TIMEOUT_MS;
}

// Record a health ping. Optional ?port=1 or ?port=2 pins the module to a port.
static void markHealth(HealthModule m, AsyncWebServerRequest *request) {
  if (request->hasParam("port")) {
    int p = request->getParam("port")->value().toInt();
    modHealth[m].requestedPort = (p == 1 || p == 2) ? (int8_t)(p - 1) : (int8_t)-1;
  }
  modHealth[m].lastSeen = millis();
  modHealth[m].everSeen = true;
}

// Defined in the .ino: true if the IMU, motors or buzzer already use this GPIO.
bool pinReserved(uint8_t pin);

// Combine sense-pin readings (light) with health pings (env / Grove / Portenta).
// A sense pin that something else uses is never read: analogRead() would switch it
// to analog input (e.g. GPIO 13 is also the IMU reset line on the current PCB).
static void checkAttachments() {
  AttachmentType next[2];
  next[0] = pinReserved(ATTACHMENT_1_SENSE) ? ATT_NONE : readSensedAttachment(ATTACHMENT_1_SENSE);
  next[1] = pinReserved(ATTACHMENT_2_SENSE) ? ATT_NONE : readSensedAttachment(ATTACHMENT_2_SENSE);

  // 1) Release ports held by modules that timed out
  for (uint8_t m = 0; m < HM_COUNT; m++) {
    if (!moduleAlive((HealthModule)m)) hmSlot[m] = -1;
  }

  // 2) Keep live modules where they were, unless a sensed module took the port
  for (uint8_t m = 0; m < HM_COUNT; m++) {
    if (hmSlot[m] < 0) continue;
    if (next[hmSlot[m]] == ATT_NONE) next[hmSlot[m]] = hmAttachType[m];
    else                             hmSlot[m] = -1;
  }

  // 3) Newly alive modules that asked for a specific port
  for (uint8_t m = 0; m < HM_COUNT; m++) {
    if (hmSlot[m] >= 0 || !moduleAlive((HealthModule)m)) continue;
    int8_t want = modHealth[m].requestedPort;
    if (want >= 0 && next[want] == ATT_NONE) {
      next[want] = hmAttachType[m];
      hmSlot[m] = want;
    }
  }

  // 4) Remaining alive modules take the first free port
  for (uint8_t m = 0; m < HM_COUNT; m++) {
    if (hmSlot[m] >= 0 || !moduleAlive((HealthModule)m)) continue;
    for (int8_t p = 0; p < 2; p++) {
      if (next[p] == ATT_NONE) {
        next[p] = hmAttachType[m];
        hmSlot[m] = p;
        break;
      }
    }
  }

  attachments[0] = next[0];
  attachments[1] = next[1];
}

// Latest correction from the AI module
static volatile float    aiDeltaX = 0.0f;
static volatile float    aiDeltaY = 0.0f;
static volatile uint32_t aiDataMs = 0;
 
bool getAiCorrection(float *dx, float *dy, uint32_t *ageMs) {
  if (!aiDataMs) return false;
  *dx = aiDeltaX;
  *dy = aiDeltaY;
  *ageMs = millis() - aiDataMs;
  return true;
}
 
// Formats "<label>: <status>" into out. Stack buffer, no heap (String concatenation
// every 2.5 s churned the heap and fragmented it over long sessions).
static void moduleStatus(char *out, size_t len, const char *label, HealthModule m) {
  if (!modHealth[m].everSeen) { snprintf(out, len, "%s: WAITING (no contact yet)", label); return; }
  uint32_t age = millis() - modHealth[m].lastSeen;
  snprintf(out, len, "%s: %s (%lu ms since last)", label,
           age > MODULE_TIMEOUT_MS ? "TIMEOUT" : "OK", (unsigned long)age);
}
// ------------------------------ //


AsyncWebServer server(80);
AsyncEventSource events("/events");

// The page (~71 KB) is streamed straight from flash in pieces as the network takes them.
// send_P(200, "text/html", PAGE) used to do this, but in current ESPAsyncWebServer
// versions it copies the whole page into a String first, which needs ONE free 71 KB block
// of RAM. Once the page grew and the new features used some heap, that block often
// wasn't there: the copy failed and the browser got an empty, white page while small
// replies (/acc/light/state) still worked. The callback response exists in both the old
// and the new library and never needs more than one network buffer.
void handleRoot(AsyncWebServerRequest *request) {
  static const size_t len = sizeof(PAGE) - 1;
  AsyncWebServerResponse *r = request->beginResponse("text/html", len,
      [](uint8_t *buf, size_t maxLen, size_t index) -> size_t {
        if (index >= len) return 0;
        size_t n = len - index;
        if (n > maxLen) n = maxLen;
        memcpy(buf, PAGE + index, n);
        return n;
      });
  r->addHeader("Cache-Control", "no-cache");
  request->send(r);
}

// ---- Dev mode: live PID tuning (/dev/...) ----
// GET  /dev/pid                             -> JSON: gains, D filter, trims, I terms, attitude
// POST /dev/pid?axis=rp|roll|pitch|yaw[&kp=][&ki=][&kd=][&dlpf=]   (any subset)
// POST /dev/ireset | /dev/level | /dev/save | /dev/defaults
// Dev mode (live PID tuning), in the .ino
const char *devSetGains(const char *axis, float kp, float ki, float kd);
const char *devSetDlpf(float hz);
void devIReset();
const char *devLevel();
const char *devSave();
void devDefaults();
int devPidJson(char *out, size_t len);
static bool argStr(AsyncWebServerRequest *r, const char *name, String &out) {
  if (r->hasParam(name))       { out = r->getParam(name)->value(); return true; }
  if (r->hasParam(name, true)) { out = r->getParam(name, true)->value(); return true; }
  return false;
}
static float argNum(AsyncWebServerRequest *r, const char *name) {   // NaN = absent or not a number
  String v;
  if (!argStr(r, name, v)) return NAN;
  char *end;
  float f = strtof(v.c_str(), &end);
  return (end == v.c_str() || *end) ? -1.0f /* out of range -> refused */ : f;
}
static void sendPidJson(AsyncWebServerRequest *request) {
  char buf[480];
  devPidJson(buf, sizeof buf);
  AsyncWebServerResponse *r = request->beginResponse(200, "application/json", buf);
  r->addHeader("Cache-Control", "no-store");
  request->send(r);
}
static void devReply(AsyncWebServerRequest *request, const char *err) {
  if (err) request->send(409, "text/plain", err);
  else sendPidJson(request);
}
void devPidGet(AsyncWebServerRequest *request) { sendPidJson(request); }
void devPidSet(AsyncWebServerRequest *request) {
  const char *err = nullptr;
  float dlpf = argNum(request, "dlpf");
  if (!isnan(dlpf)) err = devSetDlpf(dlpf);
  String axis;
  if (!err && argStr(request, "axis", axis))
    err = devSetGains(axis.c_str(), argNum(request, "kp"), argNum(request, "ki"), argNum(request, "kd"));
  devReply(request, err);
}
void devIResetH(AsyncWebServerRequest *request)   { devIReset(); devReply(request, nullptr); }
void devLevelH(AsyncWebServerRequest *request)    { devReply(request, devLevel()); }
void devSaveH(AsyncWebServerRequest *request)     { devReply(request, devSave()); }
void devDefaultsH(AsyncWebServerRequest *request) { devDefaults(); devReply(request, nullptr); }

// GET /mem: heap numbers as plain text, to check memory from a browser without serial.
void handleMem(AsyncWebServerRequest *request) {
  char buf[128];
  snprintf(buf, sizeof buf, "free %u B, lowest %u B, largest block %u B, page %u B",
           (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
           (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
           (unsigned)(sizeof(PAGE) - 1));
  request->send(200, "text/plain", buf);
}

// ---- Defined in flight_controller_threaded.ino ----
#define FLIGHT_MSG_LEN 96    // must equal LOG_MSG_LEN (checked by static_assert there)
static int getFlightData(char out[][FLIGHT_MSG_LEN], int max);
extern volatile bool armed;
bool requestArm();
void requestDisarm(const char *why);
void setPilotThrottle(float t, uint8_t source);
extern volatile uint32_t pilotMs;
extern volatile uint8_t  linkState;
extern volatile float    appliedPilot;
extern volatile int      throttleLimitPct;
extern const char * volatile lastDisarmReason;
extern volatile uint32_t disarmCount;
const char *lastArmRefusal();
void logEvent(const char *fmt, ...);
static int getTemp();

// ---------------- Light attachment (USB-C) ----------------
// Ported from the hub's light state machine (cadencarter/Projects, AttachmentWebpageTest).
// The lamp has one button that steps through its modes in this order, back to Off after
// the last one (the page uses the same order):
//   0 Off, 1 Spotlight, 2 Floodlight, 3 Ultra Bright, 4 Red Light, 5 Flashing Red
// The controller can't read the lamp's mode, so it counts button presses. The count
// starts at 0 (Off) each time the light is plugged in (or moves port).
//
// If the lamp is on and the button hasn't been pressed for 6 seconds, the next press
// turns it Off instead of moving to the next mode. When the lamp is Off, a press always
// turns it on to Spotlight, however long it has been.
//
// The lamp ignores the very first press after it is plugged in, so that first click
// sends two presses: a wake-up press, then after WAKE_GAP_MS the press that turns it on
// (far enough apart that the lamp doesn't see a double-click). Later clicks send one.
//
// Presses are queued and run from the web task's loop (updatePress), so the request is
// answered straight away. The old handler held the pin with delay() inside the request,
// which stalled the async web server. The queue is shared between the server's network
// task (handleToggle) and the web task (updatePress), hence the spinlock.
#define LIGHT_MODES         6
#define LIGHT_TIMEOUT_MS    6000UL  // lamp on + no press for this long: next press = Off
#define PRESS_MS            300     // how long the toggle pin is held HIGH for each press
#define PRESS_GAP_MS        150     // pause between queued presses
#define WAKE_GAP_MS         1000    // pause between the wake-up press and the real one
#define MAX_QUEUED_PRESSES  8

struct QueuedPress { uint16_t gapBeforeMs; bool wake; };
static portMUX_TYPE lightMux = portMUX_INITIALIZER_UNLOCKED;
static QueuedPress pressQueue[MAX_QUEUED_PRESSES];
static int      pendingPresses = 0;
static bool     pressing = false;
static uint32_t pressStateAt = 0;          // when the current press (or gap) started
static uint8_t  pressPin = 0;              // pin held HIGH by the current press (web task only)
static int      lightMode = 0;
static uint32_t lastLightPress = 0;        // millis() of the lamp's last real press (or plug-in)
static bool     firstPressSincePlugIn = true;
static volatile bool lightModeDirty = false;   // push the new mode to the page

static int currentLightMode() {
  taskENTER_CRITICAL(&lightMux); int m = lightMode; taskEXIT_CRITICAL(&lightMux);
  return m;
}
static bool lightPressBusy() {
  taskENTER_CRITICAL(&lightMux); bool b = pressing || pendingPresses > 0; taskEXIT_CRITICAL(&lightMux);
  return b;
}
// Light plugged in, moved port or unplugged: drop queued presses, the lamp starts Off.
static void lightReset() {
  taskENTER_CRITICAL(&lightMux);
  lightMode = 0;
  lastLightPress = millis();
  firstPressSincePlugIn = true;
  pendingPresses = 0;
  taskEXIT_CRITICAL(&lightMux);
  lightModeDirty = true;
}

// Web task, every loop: starts the next queued press, and ends it after PRESS_MS.
static void updatePress() {
  uint32_t now = millis();
  uint8_t pin = togglePin;
  bool start = false, end = false, wake = false;
  taskENTER_CRITICAL(&lightMux);
  if (pressing) {
    if (now - pressStateAt >= PRESS_MS) { pressing = false; pressStateAt = now; end = true; }
  } else if (pendingPresses > 0 && pin && now - pressStateAt >= pressQueue[0].gapBeforeMs) {
    wake = pressQueue[0].wake;
    for (int i = 1; i < pendingPresses; i++) pressQueue[i - 1] = pressQueue[i];
    pendingPresses--;
    lastLightPress = now;   // the lamp's 6-second timer starts from its real last press
    pressing = true; pressStateAt = now;
    start = true;
  }
  taskEXIT_CRITICAL(&lightMux);
  if (end && pressPin) { digitalWrite(pressPin, LOW); pressPin = 0; }
  if (start) {
    pressPin = pin;
    digitalWrite(pin, HIGH);
    if (wake) logEvent("[light] wake-up press (lamp ignores the first press after plug-in)");
  }
}

// GET /acc/light/toggle -> new mode number (0-5)
void handleToggle(AsyncWebServerRequest *request){
  if (!togglePin) { request->send(409, "text/plain", "No light attached"); return; }
  bool full = false;
  taskENTER_CRITICAL(&lightMux);
  if (pendingPresses > MAX_QUEUED_PRESSES - 2) {
    full = true;
  } else {
    // Idle: nothing queued or running, and 6 s or more since the lamp's last press.
    bool idle = pendingPresses == 0 && !pressing && millis() - lastLightPress >= LIGHT_TIMEOUT_MS;
    if (firstPressSincePlugIn && lightMode == 0) {
      pressQueue[pendingPresses++] = {0, true};             // wake-up press, ignored by the lamp
      pressQueue[pendingPresses++] = {WAKE_GAP_MS, false};  // turns it on to Spotlight
      firstPressSincePlugIn = false;
    } else {
      pressQueue[pendingPresses++] = {PRESS_GAP_MS, false};
    }
    // Lamp on and idle for 6 s: this press turns it Off. From Off it always goes to Spotlight.
    lightMode = (lightMode != 0 && idle) ? 0 : (lightMode + 1) % LIGHT_MODES;
    lastLightPress = millis();   // updated again when the press really happens
  }
  int mode = lightMode;
  taskEXIT_CRITICAL(&lightMux);
  if (full) { request->send(503, "text/plain", "Too many presses waiting"); return; }
  lightModeDirty = true;
  char buf[4]; snprintf(buf, sizeof buf, "%d", mode);
  request->send(200, "text/plain", buf);
}

// GET /acc/light/state -> mode number the controller thinks the lamp is in
void handleLightState(AsyncWebServerRequest *request){
  char buf[4]; snprintf(buf, sizeof buf, "%d", currentLightMode());
  request->send(200, "text/plain", buf);
}

// GET /acc/light/sync?mode=N: the lamp missed a press and the page is out of step. Tells
// the controller which mode the lamp is really in, without pressing the button.
void handleLightSync(AsyncWebServerRequest *request){
  int mode = request->hasParam("mode") ? request->getParam("mode")->value().toInt() : -1;
  if (!request->hasParam("mode") || mode < 0 || mode >= LIGHT_MODES) {
    request->send(400, "text/plain", "mode must be 0-5");
    return;
  }
  taskENTER_CRITICAL(&lightMux); lightMode = mode; taskEXIT_CRITICAL(&lightMux);
  lightModeDirty = true;
  char buf[4]; snprintf(buf, sizeof buf, "%d", mode);
  request->send(200, "text/plain", buf);
}

// ---------------- GPS + environment attachment (Wi-Fi) ----------------
// Its own ESP32-C3 joins this AP and sends one JSON reading every 3 s by UDP to the AP's
// address (cadencarter/Projects, Attachment_GPSandEnviro). Each reading also counts as
// its health ping, and is forwarded to the page as an "envData" event, with the
// sender's address added as "from".
#define ENV_UDP_PORT 12345   // must match RECEIVER_PORT in Attachment_GPSandEnviro
static WiFiUDP envUdp;
static bool envUdpOn = false;
static char envPacket[700];
static char envEvent[740];
static uint32_t envPackets = 0, envRejected = 0;

static void receiveEnv() {
  if (!envUdpOn) return;
  for (int n = 0; n < 4; n++) {   // a few per loop at most
    int len = envUdp.parsePacket();
    if (len <= 0) return;
    IPAddress from = envUdp.remoteIP();
    len = envUdp.read((uint8_t *)envPacket, sizeof envPacket - 1);
    if (len <= 0) continue;
    envPacket[len] = '\0';
    while (len && (envPacket[len - 1] == '\n' || envPacket[len - 1] == '\r' || envPacket[len - 1] == ' '))
      envPacket[--len] = '\0';
    // Only JSON objects; a too-long packet is cut off and has no closing brace.
    if (len < 3 || envPacket[0] != '{' || envPacket[len - 1] != '}') { envRejected++; continue; }
    for (int i = 0; i < len; i++) if (envPacket[i] == '\n' || envPacket[i] == '\r') envPacket[i] = ' ';
    envPackets++;
    modHealth[HM_ENV].lastSeen = millis();
    modHealth[HM_ENV].everSeen = true;
    if (events.count() > 0) {
      snprintf(envEvent, sizeof envEvent, "{\"from\":\"%u.%u.%u.%u\",%s",
               from[0], from[1], from[2], from[3], envPacket + 1);
      events.send(envEvent, "envData", millis());
    }
  }
}

// Health endpoints. Optional ?port=1 / ?port=2 tells us which port the module is plugged into.
void envHealth(AsyncWebServerRequest *request){
  markHealth(HM_ENV, request);
  request->send(200, "text/plain", "OK");
}

void groveHealth(AsyncWebServerRequest *request){
  markHealth(HM_GROVE, request);
  request->send(200, "text/plain", "OK");
}

void portentaHealth(AsyncWebServerRequest *request){
  markHealth(HM_PORTENTA, request);
  request->send(200, "text/plain", "OK");
}


void reboot(AsyncWebServerRequest *request){
  if (armed) { request->send(409, "text/plain", "Disarm before rebooting"); return; }
  request->send(200, "text/plain", "Rebooting");
  delay(200);   // let the reply go out first
  ESP.restart();
}
// ---- Heap watch ---- //
// Every status tick, compare free internal heap against the value 60 s after boot.
// A real leak shows up here as a steady downward trend; it is logged (always, not
// only in debug mode) each time another HEAP_LEAK_STEP bytes have gone missing.
#define HEAP_BASELINE_MS  60000
#define HEAP_LEAK_STEP    8192
#define HEAP_LOW_BYTES    32768
static void heapWatch() {
  static uint32_t baseline = 0, reported = 0;
  static bool lowWarned = false;
  uint32_t freeNow  = (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
  uint32_t largest  = (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
  if (!baseline) {
    if (millis() >= HEAP_BASELINE_MS) baseline = reported = freeNow;
    return;
  }
  if (reported > freeNow && reported - freeNow >= HEAP_LEAK_STEP) {
    reported = freeNow;
    logEvent("[heap] free %lu B (down %lu B since baseline), largest block %lu B",
             (unsigned long)freeNow, (unsigned long)(baseline - freeNow), (unsigned long)largest);
  }
  if (!lowWarned && freeNow < HEAP_LOW_BYTES) {
    lowWarned = true;
    logEvent("[heap] LOW: only %lu B free", (unsigned long)freeNow);
  }
}

// Real arm state for the page, so it can't show "Disarmed" while the motors are live
// (page reload, second phone) or "Armed" after a failsafe disarm.
static void sendEscState() {
  events.send(armed ? "ARMED" : "DISARMED", "escState", millis());
}

// The light is switched through the control pin of whichever port it is plugged into.
static void updateTogglePin() {
  uint8_t want = attachments[0] == ATT_LIGHT ? ATTACHMENT_1
               : attachments[1] == ATT_LIGHT ? ATTACHMENT_2 : 0;
  if (want && pinReserved(want)) want = 0;   // never drive a pin the IMU/motors use
  if (want == togglePin) return;
  if (togglePin) digitalWrite(togglePin, LOW);   // never leave the old port mid-press
  if (want) { pinMode(want, OUTPUT); digitalWrite(want, LOW); }
  togglePin = want;
  pressPin = 0;
  taskENTER_CRITICAL(&lightMux); pressing = false; taskEXIT_CRITICAL(&lightMux);
  lightReset();   // newly plugged-in (or moved) lamp starts Off
  logEvent("[light] %s", want ? (want == ATTACHMENT_1 ? "on port 1" : "on port 2") : "removed");
}

static void sendLightMode() {
  if (!togglePin) return;
  char buf[4]; snprintf(buf, sizeof buf, "%d", currentLightMode());
  events.send(buf, "lightMode", millis());
}

void systemStatus(){
  heapWatch();
  if (events.count() == 0) return;   // nobody listening: don't queue anything

  char msg[96];
  snprintf(msg, sizeof msg, "att1: %s, att2: %s", attachmentName(attachments[0]), attachmentName(attachments[1]));
  events.send(msg, "attachments", millis());

  moduleStatus(msg, sizeof msg, "env", HM_ENV);
  events.send(msg, "envHealth", millis());
  moduleStatus(msg, sizeof msg, "grove", HM_GROVE);
  events.send(msg, "groveHealth", millis());
  moduleStatus(msg, sizeof msg, "portenta", HM_PORTENTA);
  events.send(msg, "portentaHealth", millis());

  sendEscState();
  sendLightMode();

  snprintf(msg, sizeof msg, "temp: %d", getTemp());
  events.send(msg, "temperature", millis());

  // Monitor report: ONE single-line event instead of ~20, lines separated by '|' (the
  // page splits on it; task names have '|' replaced). Not '\n': some ESPAsyncWebServer
  // versions end the event at a newline, and the RAM lines after it were lost. The lines
  // sit back to back in buf, NUL-terminated, so joining is turning those NULs into '|'.
  // No backlog check: the library caps each client's own queue, and the old average
  // across clients let one dead connection block the report for everyone.
  int n = system_monitor_get_lines(buf, sizeof buf, lines, SYSMON_MAX_LINES);
  for (int j = 0; j + 1 < n; j++) lines[j][strlen(lines[j])] = '|';
  if (n > 0) events.send(lines[0], "monitoringData", millis());
}
void armESC(AsyncWebServerRequest *request){
  // Goes through the same safety checks as the serial command (IMU alive, level).
  if (requestArm()) request->send(200, "text/plain", "ARMED");
  else request->send(409, "text/plain", String("Arm refused: ") + lastArmRefusal());
}
void disarmESC(AsyncWebServerRequest *request){
  requestDisarm("web");
  request->send(200, "text/plain", "DISARMED");
}

// ---- Pilot throttle over a WebSocket ----
// The page sends "t:<0-100>" about 10x a second while armed (that stream is also the
// link heartbeat: the flight task's failsafe starts when it stops), and "kill" from the
// Cut motors button. Only one phone flies: the first to send a throttle owns it until it
// goes quiet for a second or disconnects; others get "busy".
AsyncWebSocket ws("/ws");
#define WS_MAX_CLIENTS 2
#define PILOT_WEB_SOURCE 1      // = PILOT_WEB in the .ino
static volatile uint32_t pilotClient = 0;

static void onWsEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type,
                      void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_CONNECT) {
    if (server->count() > WS_MAX_CLIENTS) client->close();
    return;
  }
  if (type == WS_EVT_DISCONNECT) {
    if (client->id() == pilotClient) pilotClient = 0;   // the failsafe takes it from here
    return;
  }
  if (type != WS_EVT_DATA) return;
  AwsFrameInfo *info = (AwsFrameInfo *)arg;
  if (!info->final || info->index != 0 || info->len != len || info->opcode != WS_TEXT || len == 0 || len > 15) return;
  char msg[16];
  memcpy(msg, data, len);
  msg[len] = '\0';

  if (strcmp(msg, "kill") == 0) { requestDisarm("Cut motors (web)"); return; }
  if (msg[0] != 't' || msg[1] != ':' || !armed) return;
  char *end;
  float pct = strtof(msg + 2, &end);
  if (end == msg + 2 || *end != '\0' || !(pct >= 0.0f && pct <= 100.0f)) return;
  uint32_t id = client->id();
  if (pilotClient && pilotClient != id && millis() - pilotMs < 1000) { client->text("busy"); return; }
  pilotClient = id;
  setPilotThrottle(pct / 100.0f, PILOT_WEB_SOURCE);
}

// "thr: 42, link: OK, limit: 70": what the flight task is actually using.
static void sendPilotState() {
  static const char *lnk[] = {"OK", "HOLD", "DESCEND"};
  char msg[48];
  snprintf(msg, sizeof msg, "thr: %.0f, link: %s, limit: %d",
           (float)appliedPilot * 100.0f, lnk[linkState % 3], (int)throttleLimitPct);
  events.send(msg, "pilot", millis());
}

static bool getFloatArg(AsyncWebServerRequest *request, const char *name, float &out){
  if (request->hasParam(name)) {
    out = request->getParam(name)->value().toFloat();
    return true;
  }
  if (request->hasParam(name, true)) {
    out = request->getParam(name, true)->value().toFloat();
    return true;
  }
  return false;
}
 
// AI module reports correction ~1/s:  /acc/ai/data?dx=1.5&dy=-0.8[&w=40&h=32][&conf=87&cls=0][&type=portenta][&port=1]
// type defaults to grove; pass type=portenta when the Portenta is the sender.
void aiData(AsyncWebServerRequest *request){
  float dx, dy;
  if (!getFloatArg(request, "dx", dx) || !getFloatArg(request, "dy", dy)) {
    request->send(400, "text/plain", "Missing dx or dy");
    return;
  }
  aiDeltaX = dx;
  aiDeltaY = dy;
  aiDataMs = millis();

  // Optional bounding-box size (w, h), same pixel units as dx/dy
  float bw = 0, bh = 0;
  const bool hasBox = getFloatArg(request, "w", bw) && getFloatArg(request, "h", bh) && bw > 0 && bh > 0;
  // Optional detection details, as the Grove Vision AI reports them: confidence 0-100
  // and class id (class 0 = person in the current model).
  float conf = -1, cls = -1;
  const bool hasConf = getFloatArg(request, "conf", conf) && conf >= 0 && conf <= 100;
  const bool hasCls  = getFloatArg(request, "cls", cls) && cls >= 0 && cls < 1000;
 
  // A data report also proves the module is alive
  HealthModule m = HM_GROVE;
  if (request->hasParam("type") &&
      request->getParam("type")->value().equalsIgnoreCase("portenta")) {
    m = HM_PORTENTA;
  }
  markHealth(m, request);

  // Push the target to the web page right away so the marker on the camera image
  // follows it (single line: no '\n' in an SSE event). Skipped when nobody is watching.
  if (events.count() > 0) {
    char msg[128];
    int n = snprintf(msg, sizeof msg, "dx: %.1f, dy: %.1f", dx, dy);
    if (hasBox  && n < (int)sizeof msg) n += snprintf(msg + n, sizeof msg - n, ", w: %.0f, h: %.0f", bw, bh);
    if (hasConf && n < (int)sizeof msg) n += snprintf(msg + n, sizeof msg - n, ", conf: %.0f", conf);
    if (hasCls  && n < (int)sizeof msg) n += snprintf(msg + n, sizeof msg - n, ", cls: %.0f", cls);
    events.send(msg, "aiData", millis());
  }

  // TODO: hand dx/dy to the flight controller here if it should act on them immediately
  request->send(200, "text/plain", "OK");
}



// --- WEB THREAD BELOW --- //

void webApplication(void *pvParameters)
{
  system_monitor_begin();   // CPU/heap sampling runs in this task (no separate task)

  // Report attachment pins that clash with the flight hardware (they are skipped).
  const uint8_t attPins[4] = {ATTACHMENT_1, ATTACHMENT_1_SENSE, ATTACHMENT_2, ATTACHMENT_2_SENSE};
  for (uint8_t p : attPins)
    if (pinReserved(p)) logEvent("[pins] attachment GPIO %u is used by the flight hardware - ignored", p);

  // togglePin 0 means "not configured". Don't drive GPIO0 (a boot strapping pin).
  if (togglePin) {
    pinMode(togglePin, OUTPUT);
    digitalWrite(togglePin, LOW);
  }

  static char webQueue[3][FLIGHT_MSG_LEN];
  int count;
  static uint32_t lastRun = 0;
  static uint32_t lastAttachScan = 0;

#if USE_ACCESS_POINT
  WiFi.softAPConfig(AP_IP, AP_GATEWAY, AP_SUBNET);
  // Stations = the phone/laptop showing the page PLUS every Wi-Fi module (Grove AI,
  // Portenta, environmental), which join this AP to report in. 2 locked out the second
  // module once a phone was connected. 4 = phone + laptop + 2 modules (or 1 viewer + 3).
  WiFi.softAP(AP_SSID, AP_PASS, 1 /*channel*/, 0 /*not hidden*/, 4 /*max stations*/);
  Serial.print("Connect to Wi-Fi '");
  Serial.print(AP_SSID);
  Serial.println("', then open:");
  Serial.println(WiFi.softAPIP()); // 192.168.4.1 by default
#else
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Open in your browser: ");
  Serial.println(WiFi.localIP());
#endif

  server.on("/", handleRoot);
  server.on("/mem", handleMem);                          // heap check from a browser
  server.on("/dev/pid", HTTP_GET, devPidGet);            // dev mode: live PID tuning
  server.on("/dev/pid", HTTP_POST, devPidSet);
  server.on("/dev/ireset", HTTP_POST, devIResetH);
  server.on("/dev/level", HTTP_POST, devLevelH);
  server.on("/dev/save", HTTP_POST, devSaveH);
  server.on("/dev/defaults", HTTP_POST, devDefaultsH);

  // ---    Flight Control    --- //
  // Arm and reboot are POST-only, so a browser prefetch, link preview or address-bar
  // autocomplete of the URL can never arm the motors. Disarm accepts any method.
  server.on("/reboot", HTTP_POST, reboot);
  server.on("/esc/arm", HTTP_POST, armESC);
  server.on("/esc/disarm", disarmESC);

  // ---    Attachments       --- //
  server.on("/acc/light/toggle", handleToggle);          // press the light's button -> new mode 0-5
  server.on("/acc/light/state", handleLightState);       // mode the controller thinks the lamp is in
  server.on("/acc/light/sync", handleLightSync);         // ?mode=N: correct it without pressing
  server.on("/acc/env/health", envHealth);               // health of environmental module(s)
  server.on("/acc/grove/health", groveHealth);           // health of Grove AI module(s)
  server.on("/acc/portenta/health", portentaHealth);     // health of Portenta AI module(s)
  server.on("/acc/ai/data", aiData);                     // accepts data from ai modules

  ws.onEvent(onWsEvent);
  server.addHandler(&ws);
  server.addHandler(&events);
  server.begin();
  envUdpOn = envUdp.begin(ENV_UDP_PORT);   // GPS + environment readings

  for(;;){

    // Flight data (attitude + motor vectors) has priority: always sent while a browser
    // is connected. It used to be skipped whenever the link was backed up, and with the
    // motors spinning the WiFi link is slower, so the page froze on the last disarmed
    // values as soon as you armed. The event source caps each client's queue itself,
    // so memory stays bounded; the low-priority monitor report is what backs off now.
    count = getFlightData(webQueue, 3);
    if (events.count() > 0) {
      for(int i = 0; i < count; i++) {
        events.send(webQueue[i], "flightData", millis());
      }
    }

    system_monitor_poll();

    if (millis() - lastAttachScan >= ATTACH_SCAN_MS) {
      lastAttachScan = millis();
      // The toggle pin is HIGH during a press; don't rescan the ports until it is done.
      if (!lightPressBusy()) {
        checkAttachments();
        updateTogglePin();
      }
    }
    updatePress();
    receiveEnv();
    if (lightModeDirty && events.count() > 0) { lightModeDirty = false; sendLightMode(); }

    static bool lastArmed = false;
    if (armed != lastArmed) {          // push arm/disarm (incl. failsafe) immediately
      lastArmed = armed;
      if (events.count() > 0) { sendEscState(); sendPilotState(); }
    }
    // Why it disarmed (failsafe, watchdog, button...), once per disarm
    static uint32_t lastDisarmSent = 0;
    if (disarmCount != lastDisarmSent && events.count() > 0) {
      lastDisarmSent = disarmCount;
      events.send(lastDisarmReason, "disarmReason", millis());
    }
    // Throttle actually applied + link state, 4x a second while armed (and on changes)
    static uint32_t lastPilotSent = 0;
    static uint8_t lastLink = 0;
    if (armed && events.count() > 0 && (millis() - lastPilotSent >= 250 || linkState != lastLink)) {
      lastPilotSent = millis();
      lastLink = linkState;
      sendPilotState();
    }
    // Free closed WebSocket clients (each holds a buffer until cleaned up)
    static uint32_t lastWsClean = 0;
    if (millis() - lastWsClean >= 1000) { lastWsClean = millis(); ws.cleanupClients(WS_MAX_CLIENTS); }

    if (millis() - lastRun >= 2500) {
      lastRun = millis();
      systemStatus();
    }
    vTaskDelay(10);
  }
}