#pragma once
#include <Arduino.h>
#include <WiFi.h>
#include <esp_wifi.h>
#include <AsyncTCP.h>             // by ESP32Async
#include <ESPAsyncWebServer.h>    // by ESP32Async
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
bool ledState = false;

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

void handleRoot(AsyncWebServerRequest *request) { request->send_P(200, "text/html", PAGE); }

// ---- Defined in flight_controller_threaded.ino ----
#define FLIGHT_MSG_LEN 96    // must equal LOG_MSG_LEN (checked by static_assert there)
static int getFlightData(char out[][FLIGHT_MSG_LEN], int max);
extern volatile bool armed;
bool requestArm();
void requestDisarm(const char *why);
const char *lastArmRefusal();
void logEvent(const char *fmt, ...);
static int getTemp();

// new below
#define PRESS_MS 150 // try 100-300 if the lamp doesn't respond

void handleToggle(AsyncWebServerRequest *request){
  if(!togglePin){
    request->send(500, "text/plain", "No toggle pin configured");
    return;
  }
  digitalWrite(togglePin, HIGH);
  delay(PRESS_MS);
  digitalWrite(togglePin, LOW);
  ledState = !ledState;
  request->send(200, "text/plain", ledState ? "ON" : "OFF");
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
  if (want) { pinMode(want, OUTPUT); digitalWrite(want, LOW); }
  togglePin = want;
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
 
// AI module reports correction ~1/s:  /acc/ai/data?dx=1.5&dy=-0.8[&w=40&h=32][&type=portenta][&port=1]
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
    char msg[72];
    if (hasBox) snprintf(msg, sizeof msg, "dx: %.1f, dy: %.1f, w: %.0f, h: %.0f", dx, dy, bw, bh);
    else        snprintf(msg, sizeof msg, "dx: %.1f, dy: %.1f", dx, dy);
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

  // ---    Flight Control    --- //
  // Arm and reboot are POST-only, so a browser prefetch, link preview or address-bar
  // autocomplete of the URL can never arm the motors. Disarm accepts any method.
  server.on("/reboot", HTTP_POST, reboot);
  server.on("/esc/arm", HTTP_POST, armESC);
  server.on("/esc/disarm", disarmESC);

  // ---    Attachments       --- //
  server.on("/acc/light/toggle", handleToggle);          // toggle light attachment(s)
  server.on("/acc/env/health", envHealth);               // health of environmental module(s)
  server.on("/acc/grove/health", groveHealth);           // health of Grove AI module(s)
  server.on("/acc/portenta/health", portentaHealth);     // health of Portenta AI module(s)
  server.on("/acc/ai/data", aiData);                     // accepts data from ai modules

  server.addHandler(&events);
  server.begin();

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
      checkAttachments();
      updateTogglePin();
    }

    static bool lastArmed = false;
    if (armed != lastArmed) {          // push arm/disarm (incl. failsafe) immediately
      lastArmed = armed;
      if (events.count() > 0) sendEscState();
    }

    if (millis() - lastRun >= 2500) {
      lastRun = millis();
      systemStatus();
    }
    vTaskDelay(10);
  }
}