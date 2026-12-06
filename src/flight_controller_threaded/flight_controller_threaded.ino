#include <Adafruit_BNO08x.h>
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/ledc.h"
#include "driver/temperature_sensor.h"
#include <stdarg.h>
#include <string.h>
#include "esp_system.h"   // esp_reset_reason()
#include "esp_attr.h"     // RTC_NOINIT_ATTR
#include "esp_timer.h"    // motor watchdog timer
#include <Preferences.h>   // tuned PID gains / trims saved in flash (NVS)

#include "flight_math.h"

// commands
#include "commands.h"
#include "webapp.h"
#include "core_usage.h"
#include "notes.h"

#define BNO08X_RESET 13
Adafruit_BNO08x bno08x(BNO08X_RESET);
sh2_SensorValue_t sensorValue;

// ---------------- Hardware Pins ----------------
// --- Motor Pins
// !! VERIFY with the `motor fl|fr|rl|rr` command (PROPS OFF) before flying !!
// The old code comments and the web UI disagree with these names about which
// motor is where. Each name here must be the motor at that PHYSICAL corner:
// FL = front-left, FR = front-right, RL = rear-left, RR = rear-right.
// If `motor fl` spins some other corner, swap the pin numbers here.
#define FL_M 7    //M4
#define FR_M 2    //M2
#define RL_M 1    //M1
#define RR_M 6    //M3

// --- IMU I2C Pins
#define GYRO_SDA 15      //QWIIC - Blue
#define GYRO_SCL 16     //QWIIC - Yellow

// --- Status LED Pins
//#define R_LED = 5;
//#define G_LED = 6;
//#define B_LED = 7;
// ---------------- Hardware Pins ----------------

// ---------------- Airframe / IMU mounting ----------------
// Body convention used by the controller:
//   +roll  = RIGHT side down       +pitch = NOSE up       +yaw = nose turns right
// !! VERIFY with the `imu` command (PROPS OFF) before flying !!
//   1. Tilt the right side down -> roll must go POSITIVE.
//   2. Raise the nose           -> pitch must go POSITIVE.
//   If the wrong angle moves, set IMU_SWAP_ROLL_PITCH 1. If the right angle moves
//   the wrong way, flip its sign. The gyro rate is flipped together with the angle,
//   so the D term can never end up with the wrong sign on its own.
#define IMU_SWAP_ROLL_PITCH  0
#define IMU_ROLL_SIGN        1
#define IMU_PITCH_SIGN       1
#define IMU_YAW_SIGN         1
// Prop direction: 1 if the front-left & rear-right props spin CLOCKWISE seen from above.
#define FL_PROP_CW           1
// ---------------- Airframe / IMU mounting ----------------

// ---------------- Debugging ----------------
#define ENABLE_ROLL_CORRECTION      1
#define ENABLE_PITCH_CORRECTION     1
#define ENABLE_YAW_CORRECTION       0
#define DEBUG_PRINT                 1
#define ENABLE_SERIAL_CMDS          1
#define ENABLE_WEB                  1
#define ENABLE_MOTORS               1
// ---------------- Debugging ----------------

// ---------------- Timing ----------------
// 5 ms = 200 Hz, matching the IMU report rate. (Was 10 ms = 100 Hz despite the comment.)
const TickType_t periodTicks = pdMS_TO_TICKS(5);
#define DEBUG_PRINT_EVERY   20        // loops between telemetry messages (20 -> 10 Hz)
// ---------------- Timing ----------------

// ---------------- Motor output ----------------
struct MotorOutputs {
  int FL, FR, RL, RR;
};

// ---------------- PID gains ----------------
// Output units are PWM counts (1 count ~ 0.98 us at 250 Hz / 12 bit).
// kp: counts per degree of error, kd: counts per deg/s, ki: counts per deg*s.
// dLpfHz: D-term gyro low-pass, 0 = off. Tune all of these live with the `pid` command.
// These are the compiled-in DEFAULTS. Gains tuned from the web page's dev mode (or
// `pid`) and saved with "Save to flash" / `pid save` replace them at boot.
//
// Starting point for the real drone: F450 frame, 2212 920KV motors, 30 A ESCs, 1045 props,
// ~5 lb with payload. From the Monte Carlo sim (test/flight_sim.cpp, `./flight_sim 920kv`):
// 1.6 / 1.0 / 0.35 (flown in the first flight test) leaves a ~30-43 deg stuck lean and
// snowballs in some builds. kp 2.2-2.8 / ki 0.8 kp / kd 0.6 holds level (~2 deg, no
// snowball) on 3S and 4S; 2.5 sits in the middle of that range. On 3S, kp 2.0 is right at
// the edge (kd 0.5 there -> ~30 deg lean). Keep kd at about 0.6: from ~0.8 up the 10"
// props are too slow to follow and the frame shakes. Fast shaking -> lower kp.
// Weight: on 3S keep it at ~5 lb or under (thrust-to-weight ~1.45); at 6 lb on 3S
// (~1.2) no gains stop it snowballing in the sim.
static const fm::PIDGains ROLL_DEFAULT  = {2.5f, 2.0f, 0.6f, 0.0f};
static const fm::PIDGains PITCH_DEFAULT = {2.5f, 2.0f, 0.6f, 0.0f};
static const fm::PIDGains YAW_DEFAULT   = {0.0f, 0.0f, 0.5f, 0.0f};
fm::PIDGains rollGains  = ROLL_DEFAULT;
fm::PIDGains pitchGains = PITCH_DEFAULT;
// Yaw: rate damping only (kd on yaw rate, no heading hold). It resists spinning up
// from motor torque mismatch. The old {kp 0.6, kd 0} was heading-hold with no damping,
// which oscillates. Only active with ENABLE_YAW_CORRECTION 1 - check FL_PROP_CW first.
fm::PIDGains yawGains   = YAW_DEFAULT;
// Gains are changed by the web server's task and the serial task while the flight task
// is using them: writers take this lock, and the flight task copies all three under it
// once per loop, so it never runs on a half-updated set.
static portMUX_TYPE gainsMux = portMUX_INITIALIZER_UNLOCKED;
// Board-mount misalignment, degrees. Use the `level` command with the frame sitting
// level to measure these, then paste the printed values here.
#define ROLL_TRIM     0.0f
#define PITCH_TRIM    0.0f

// ---------------- PID persistent state ----------------
// IMPORTANT: yaw gets a much smaller output ceiling than roll/pitch.
// Yaw is a rotational nudge; roll/pitch are what actually keep you level
// and need the majority of the available PWM headroom.
//
// I zone 25 deg, no relax, I limit 100 counts (was 10 deg / 30 deg/s / 60 counts).
// Flight test: the drone leaned one way, kept going, and never corrected. A real steady
// imbalance (CG offset, one ESC stronger, a bent prop) tips it past 10 deg before the I
// term has built up; with the old 10 deg zone the I term then stopped growing and P
// alone couldn't hold it, so it settled into a permanent lean and accelerated that way.
// Sim (test/flight_math_test.cpp, imbalance needing 25 counts): old -> stuck at ~19 deg,
// new -> back to level in ~3 s. The relax rule was only there for windup while the
// frame was handled on the ground; since the throttle rework the I term doesn't
// integrate at idle (I_MIN_PWM), so it is off.
//                       integral, |I| limit, |out| limit (PWM counts), I zone (deg), I relax (deg/s)
fm::PIDState rollState  = {0, 100, 250, 25, 0};
fm::PIDState pitchState = {0, 100, 250, 25, 0};
fm::PIDState yawState   = {0, 50, 120, 0, 0};

// ---------------- Orientation state (body frame, written by flight task only) ----------------
volatile float currentRoll = 0, currentPitch = 0, currentYaw = 0;
volatile float gyroRollRate = 0, gyroPitchRate = 0, gyroYawRate = 0;
float yawHold = 0;
float rollTrim = ROLL_TRIM, pitchTrim = PITCH_TRIM;
volatile bool     imuOk = false;          // BNO085 found and reports enabled
volatile uint32_t imuLastUs = 0;          // micros() of the last attitude sample
volatile uint32_t imuResets = 0;

// ---------------- Shared control state (written by CLI / web, read by flight task) ----------------
volatile bool armed = false;              // only the flight task sets this true
volatile bool armRequest = false;
const char * volatile armRefusal = "";
volatile bool debug = false;
volatile int8_t   motorTestIdx = -1;      // -1 = off, otherwise fm::M_FL..M_RR
volatile uint32_t motorTestUntilMs = 0;
volatile float lastMix[4] = {0, 0, 0, 0}; // what the mixer wants, even while disarmed

// ---------------- Motor Control ----------------
#define PWM_FREQUENCY       250   // Hz
#define PWM_RESOLUTION      12    // bits  ->  0 - 4095, one count = 1e6/250/4096 = 0.977 us
#define COUNTS_TO_US(c)     ((c) * (1000000.0f / PWM_FREQUENCY / 4096.0f))

#define MIN_PWM           1138    // ~1111 us: ESC "zero throttle" (used to arm ESCs, and while disarmed)
#define MAX_PWM           2512    // ~2453 us: NOTE most ESCs saturate at 2000 us (2048 counts) unless
                                  // calibrated to this range; anything above that is dead travel.
#define OFF_PWM           256     // ~250 us, invalid pulse used only during boot
#define ARMED_IDLE_PWM    (MIN_PWM + 40)  // lowest output while armed, so motors never stall mid-air
#define MOTOR_TEST_PWM    (MIN_PWM + 80)  // gentle spin for `motor` command
#define MOTOR_TEST_MS     1500

// ---------------- Safety ----------------
// Failsafe thresholds. These were tight enough that normal hiccups cut the motors in
// testing (a BNO085 self-reset or an I2C stall while the motors spin up easily takes
// longer than 100 ms; one noisy 60 deg sample was enough to disarm), so they now give
// short glitches room and only trip on something that persists.
#define IMU_TIMEOUT_US     200000  // no attitude for 200 ms while armed -> disarm (was 100 ms)
#define IMU_GAP_US          30000  // attitude older than this: hold the I term (don't integrate stale data)
#define TILT_CUTOFF_DEG    75.0f   // tilted beyond this ...
#define TILT_CUTOFF_MS     250     // ... for this long -> disarm (was 60 deg, instantly)
#define TILT_FLIP_DEG      100.0f  // roll past this (upside down): disarm at once
#define ARM_MAX_TILT_DEG   20.0f   // refuse to arm unless roughly level
#define THROTTLE_SLEW      400.0f  // counts/s: max change of the collective throttle (smooths slider jumps)

// ---------------- Pilot throttle ----------------
// No RC receiver: throttle comes from the web page (slider, over a WebSocket) or the
// serial `throttle` command. Arming only spins the props at idle; the drone climbs
// only when the pilot raises the throttle.
//   0 %   = ARMED_IDLE_PWM
//   100 % = throttleLimitPct of the way from idle to PILOT_FULL_PWM (full ESC travel)
// The web page re-sends the throttle 10x a second. If that stops (phone locked, Wi-Fi
// drop, page closed) for PILOT_TIMEOUT_MS: hold the last throttle for FS_HOLD_MS (a
// Wi-Fi hiccup), then lower it by FS_DESCENT_PCT_S per second, and disarm once
// it has been at 0 for FS_DISARM_MS. Serial input has no timeout (USB, bench use).
#define PILOT_FULL_PWM       2048    // ~2000 us: where most ESCs reach full throttle
#define PILOT_TIMEOUT_MS     1000    // was 500 ms: Wi-Fi gets choppier with the motors running
#define FS_HOLD_MS           2000    // was 1 s
#define FS_DESCENT_PCT_S     5.0f    // % of the slider per second (40 % -> 0 in 8 s)
#define FS_DISARM_MS         3000
#define I_MIN_PWM            1325    // I term only integrates above this collective (~liftoff),
                                     // so it doesn't wind up while sitting on the ground at idle
#define BENCH_PREVIEW_PWM    1475    // collective used for the `imu` mixer preview while disarmed
enum { PILOT_NONE = 0, PILOT_WEB, PILOT_SERIAL };
using fm::LINK_OK; using fm::LINK_HOLD; using fm::LINK_DESCEND;
volatile float    pilotThrottle = 0.0f;   // 0..1, last value from the pilot
volatile uint32_t pilotMs = 0;            // millis() of the last web update
volatile uint8_t  pilotSource = PILOT_NONE;
// 100 (was 70): a ~5 lb F450 hovers at ~71 % (4S) to ~82 % (3S) throttle, so a 70 % cap
// could keep it from lifting off. Lower it with `throttle limit N` for light test rigs.
volatile int      throttleLimitPct = 100; // slider 100 % = this share of the travel
volatile uint8_t  linkState = LINK_OK;    // written by the flight task, shown on the page
volatile float    appliedPilot = 0.0f;    // 0..1 the flight task is actually using

void setPilotThrottle(float t, uint8_t source) {
  pilotThrottle = fm::clampf(t, 0.0f, 1.0f);
  pilotSource = source;
  pilotMs = millis();
}
// ---------------- Threading ----------------
TaskHandle_t FlightThread =       NULL;
TaskHandle_t CLIThread =          NULL;
TaskHandle_t WEBThread =          NULL;



// ---------------- loggin stuff ----------------
// --- Print
// Sized from real usage: the longest message is ~80 chars, and each queue is drained
// every 10-20 ms while at most ~10 messages/s go in. Was 64 x 128 B per queue
// (16 KB of heap for the pair); now 16 x 96 B (3 KB). Longer messages are
// truncated by vsnprintf, never overrun.
constexpr size_t LOG_MSG_LEN   = 96;   // max chars per message
constexpr size_t LOG_QUEUE_LEN = 16;   // messages buffered per queue
constexpr size_t CMD_LINE_LEN  = 64;
static_assert(LOG_MSG_LEN == FLIGHT_MSG_LEN, "webapp.h FLIGHT_MSG_LEN must match LOG_MSG_LEN");

struct LogMsg { char text[LOG_MSG_LEN]; };

static QueueHandle_t logQueueCMD = NULL;
static QueueHandle_t logQueueWEB = NULL;
static uint32_t droppedLogsCMD = 0;
static uint32_t droppedLogsWEB = 0;
#define CMD_MAX 128

temperature_sensor_handle_t temp_handle = NULL;
temperature_sensor_config_t temp_sensor_config = TEMPERATURE_SENSOR_CONFIG_DEFAULT(10, 70);
// ---------------- ^ Variable Settings ^ ----------------

// ---------------- Crash breadcrumb ----------------
// A crash (panic, watchdog) reboots the board immediately (CONFIG_ESP_SYSTEM_PANIC_
// PRINT_REBOOT), so a crash in startup becomes a boot loop that looks like a lock-up.
// The current startup stage is kept in RTC memory that survives that reboot; the next
// boot reports where the last one crashed, and skips the IMU if that's where it was.
enum BootStage : uint32_t {
  STAGE_NONE = 0, STAGE_ESC, STAGE_TUNE, STAGE_IMU_BEGIN, STAGE_IMU_ENABLE,
  STAGE_TASKS, STAGE_RUNNING, STAGE_IMU_READ,
};
static const char *stageName(uint32_t s) {
  static const char *n[] = {"unknown", "ESC setup", "startup tune", "IMU start (begin_I2C)",
                            "IMU report enable", "starting web/serial tasks", "running",
                            "running (flight task reading the IMU)"};
  return s < sizeof(n) / sizeof(n[0]) ? n[s] : "unknown";
}
#define STAGE_MAGIC 0xB0075AFEu
RTC_NOINIT_ATTR static uint32_t bootStage;
RTC_NOINIT_ATTR static uint32_t bootStageMagic;
static inline void setStage(uint32_t s) { bootStage = s; bootStageMagic = STAGE_MAGIC; }

char lastCrash[80] = "";                   // filled in setup() if the last boot crashed
volatile bool imuSkipped = false;         // IMU start crashed last boot: not tried this boot
volatile bool imuInitDone = false;        // flight task finished (or skipped) IMU start

// ---------------- Logging ----------------
// always=false: telemetry, only printed on serial when `debug on`.
// always=true : events (arm/disarm/failsafe), always printed.
static void vlog(bool always, const char *fmt, va_list args) {
  LogMsg msg;
  vsnprintf(msg.text, sizeof(msg.text), fmt, args);

  // Timeout of 0 = never block the caller; drop the message if the queue is full
  if ((debug || always) && logQueueCMD) {
    if (xQueueSend(logQueueCMD, &msg, 0) != pdTRUE) {
      __atomic_add_fetch(&droppedLogsCMD, 1, __ATOMIC_RELAXED);
    }
  }
  if (logQueueWEB) {
    if (xQueueSend(logQueueWEB, &msg, 0) != pdTRUE) {
      __atomic_add_fetch(&droppedLogsWEB, 1, __ATOMIC_RELAXED);
    }
  }
}
void logf(const char *fmt, ...)      { va_list a; va_start(a, fmt); vlog(false, fmt, a); va_end(a); }
void logEvent(const char *fmt, ...)  { va_list a; va_start(a, fmt); vlog(true,  fmt, a); va_end(a); }
// ---------------- Logging ----------------


// ---------------- BNO085 setup ----------------
static bool enableIMUReports() {
  // GAME rotation vector = gyro + accel only. The plain rotation vector also fuses
  // the magnetometer, which motor currents and the battery leads disturb; on a
  // drone that shows up as attitude jumps.
  bool ok = bno08x.enableReport(SH2_GAME_ROTATION_VECTOR, 5000);   // 5 ms = 200 Hz
  ok &= bno08x.enableReport(SH2_GYROSCOPE_CALIBRATED, 5000);
  return ok;
}

void setupIMU() {
  Wire.begin(GYRO_SDA, GYRO_SCL);
  Wire.setClock(400000);   // default 100 kHz makes each BNO085 read take several ms
  setStage(STAGE_IMU_BEGIN);
  bool found = bno08x.begin_I2C(0x4A, &Wire);
  setStage(STAGE_IMU_ENABLE);
  if (found) {
    // The library writes every incoming report through a pointer it only learns on the
    // first getSensorEvent() call; until then it is NULL. enableReport() below can
    // receive a report while it waits on a slow/flaky sensor, and the library would
    // write it through that NULL pointer: a StoreProhibited panic, then a boot loop.
    // Give it our buffer (a global, so the pointer stays valid) before anything else.
    bno08x.getSensorEvent(&sensorValue);
  }
  if (!found) {
    Serial.println("!! BNO085 not found on I2C - arming is disabled !!");
    imuOk = false;
    return;
  }
  imuOk = enableIMUReports();
  if (!imuOk) Serial.println("!! BNO085 report enable failed - arming is disabled !!");
  bno08x.wasReset();   // clear the power-on reset flag so readIMU() only reports real resets
}
// ---------------- BNO085 setup ----------------

// ---------------- ESC setup ----------------
static void writeMotors(int fl, int fr, int rl, int rr) {
#if ENABLE_MOTORS
  ledcWrite(FL_M, fl);
  ledcWrite(FR_M, fr);
  ledcWrite(RL_M, rl);
  ledcWrite(RR_M, rr);
#endif
}

void setupESC() {
  ledcAttach(FL_M, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttach(FR_M, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttach(RL_M, PWM_FREQUENCY, PWM_RESOLUTION);
  ledcAttach(RR_M, PWM_FREQUENCY, PWM_RESOLUTION);

  writeMotors(OFF_PWM, OFF_PWM, OFF_PWM, OFF_PWM);
  vTaskDelay(pdMS_TO_TICKS(250));

  Serial.println("Arming ESCs — keep propellers clear!");
  writeMotors(MIN_PWM, MIN_PWM, MIN_PWM, MIN_PWM);
  vTaskDelay(pdMS_TO_TICKS(2500));
  Serial.println("ESCs armed!");
}
// ---------------- ESC setup ----------------


// ---------------- Pull latest sensor data ----------------
// Converts sensor-frame readings to the body convention described at the top.
static void storeAttitude(float sRoll, float sPitch, float sYaw) {
#if IMU_SWAP_ROLL_PITCH
  float r = sPitch, p = sRoll;
#else
  float r = sRoll, p = sPitch;
#endif
  currentRoll  = IMU_ROLL_SIGN  * r - rollTrim;
  currentPitch = IMU_PITCH_SIGN * p - pitchTrim;
  currentYaw   = IMU_YAW_SIGN   * sYaw;
}

static void storeRates(float gx, float gy, float gz) {   // rad/s in, deg/s out
  const float R2D = 57.2957795f;
#if IMU_SWAP_ROLL_PITCH
  float r = gy, p = gx;
#else
  float r = gx, p = gy;
#endif
  gyroRollRate  = IMU_ROLL_SIGN  * r * R2D;
  gyroPitchRate = IMU_PITCH_SIGN * p * R2D;
  gyroYawRate   = IMU_YAW_SIGN   * gz * R2D;
}

// Returns true if orientation was updated this call.
bool readIMU() {
  if (!imuOk) return false;

  // The BNO085 can reset itself (brown-out when motors spin up, I2C glitch). After a
  // reset ALL reports are off, so attitude silently freezes unless we re-enable them.
  if (bno08x.wasReset()) {
    imuResets++;
    enableIMUReports();
    logEvent("[imu] BNO085 reset detected (#%u), reports re-enabled", (unsigned)imuResets);
  }

  bool updated = false;
  while (bno08x.getSensorEvent(&sensorValue)) {
    if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
      float r, p, y;
      fm::quatToEuler(sensorValue.un.gameRotationVector.real,
                      sensorValue.un.gameRotationVector.i,
                      sensorValue.un.gameRotationVector.j,
                      sensorValue.un.gameRotationVector.k, r, p, y);
      if (isfinite(r) && isfinite(p) && isfinite(y)) {
        storeAttitude(r, p, y);
        imuLastUs = micros();
        updated = true;
      }
    } else if (sensorValue.sensorId == SH2_GYROSCOPE_CALIBRATED) {
      storeRates(sensorValue.un.gyroscope.x, sensorValue.un.gyroscope.y,
                 sensorValue.un.gyroscope.z);
    }
  }
  return updated;
}
// ---------------- Pull latest sensor data ----------------

static void resetControllers() {
  rollState.integral = pitchState.integral = yawState.integral = 0;
  rollState.dRate = pitchState.dRate = yawState.dRate = 0;
  yawHold = currentYaw;
}

// GPIOs the flight hardware owns. The web/attachment code never touches these.
bool pinReserved(uint8_t pin) {
  const int used[] = {FL_M, FR_M, RL_M, RR_M, GYRO_SDA, GYRO_SCL, BNO08X_RESET, BUZZER};
  for (int p : used) if (p >= 0 && p == pin) return true;
  return false;
}

// ---------------- Motor watchdog ----------------
// The IMU library has unbounded loops (it retries a refused I2C write forever). If the
// flight task ever stalls in one while armed, the ESC outputs keep sending the last
// throttle on their own and nothing would stop the motors. A system timer checks every
// 20 ms that the flight loop is still running; after 250 ms of silence while armed it
// forces zero throttle and disarms. It only writes the motor outputs and flags, so it
// cannot get stuck itself; the flight task logs the event when (if) it resumes.
#define FLIGHT_STALL_MS 150   // was 100 ms; the IMU driver can block on an I2C retry
volatile uint32_t flightBeatMs = 0;       // flight loop heartbeat (millis)
volatile bool motorWatchdogTripped = false;
static void motorWatchdog(void *) {
  if (armed && (millis() - flightBeatMs) > FLIGHT_STALL_MS) {
    armed = false;
    writeMotors(MIN_PWM, MIN_PWM, MIN_PWM, MIN_PWM);
    motorWatchdogTripped = true;
  }
}
static void startMotorWatchdog() {
  const esp_timer_create_args_t args = { .callback = motorWatchdog, .arg = nullptr,
                                         .dispatch_method = ESP_TIMER_TASK, .name = "motor_wd" };
  esp_timer_handle_t t;
  if (esp_timer_create(&args, &t) == ESP_OK) esp_timer_start_periodic(t, 20000);
  else Serial.println("!! motor watchdog could not start");
}

// ---------------- Arming (shared with web) ----------------
// Called from CLI/web. The flight task does the actual checks and state reset, so
// nothing else ever touches the PID state while it is running.
bool requestArm() {
  if (armed) return true;
  if (!imuInitDone) {
    armRefusal = "flight task is stuck starting the IMU (check IMU wiring, then power-cycle)";
    return false;
  }
  armRefusal = "";
  armRequest = true;
  for (int i = 0; i < 40 && armRequest; i++) vTaskDelay(pdMS_TO_TICKS(5));
  if (armRequest) { armRequest = false; armRefusal = "flight task did not respond"; }
  return armed;
}
const char *lastArmRefusal() { return armRefusal; }

const char * volatile lastDisarmReason = "";   // shown on the web page
volatile uint32_t disarmCount = 0;             // bumps on every disarm (page sends the reason once)
void requestDisarm(const char *why) {
  bool was = armed;
  armed = false;
  pilotThrottle = 0.0f;
  if (was) {
    lastDisarmReason = why;
    disarmCount++;
    logEvent("[safety] DISARMED: %s", why);
  }
}

// ---------------- External Control ----------------
static void cmdThrottle(int argc, char **argv) {
  static const char *src[] = {"none", "web", "serial"};
  static const char *lnk[] = {"OK", "LOST - holding", "LOST - descending"};
  if (argc < 2) {
    Serial.printf("throttle %.0f %% (source %s, link %s), limit %d %%: 100 %% = %.0f us\n",
                  pilotThrottle * 100.0f, src[pilotSource % 3], lnk[linkState % 3], throttleLimitPct,
                  COUNTS_TO_US(ARMED_IDLE_PWM + throttleLimitPct / 100.0f * (PILOT_FULL_PWM - ARMED_IDLE_PWM)));
    return;
  }
  if (strcasecmp(argv[1], "limit") == 0) {
    int v = argc >= 3 ? atoi(argv[2]) : 0;
    if (v < 10 || v > 100) { Serial.println("usage: throttle limit <10-100>"); return; }
    throttleLimitPct = v;
    Serial.printf("Throttle limit %d %%\n", v);
    return;
  }
  if (!armed) { Serial.println("Arm first (esc arm). Arming resets the throttle to 0 %."); return; }
  float t = pilotThrottle * 100.0f;
  if (strcasecmp(argv[1], "up") == 0)        t += 5;
  else if (strcasecmp(argv[1], "down") == 0) t -= 5;
  else {
    char *end;
    float v = strtof(argv[1], &end);
    if (end == argv[1] || *end != '\0') { Serial.println("usage: throttle [<0-100> | up | down | limit <10-100>]"); return; }
    t = v;
  }
  setPilotThrottle(t / 100.0f, PILOT_SERIAL);
  Serial.printf("Throttle %.0f %%\n", pilotThrottle * 100.0f);
}
static void cmdESC(int argc, char **argv) {
  if (argc < 2) { Serial.printf("ESCs are %s\n", armed ? "ARMED" : "disarmed"); return; }
  if (strcasecmp(argv[1], "arm") == 0) {
    if (requestArm()) Serial.println("ESCs ARMED");
    else Serial.printf("Arm refused: %s\n", lastArmRefusal());
  } else if (strcasecmp(argv[1], "disarm") == 0) {
    requestDisarm("command");
    Serial.println("ESCs disarmed");
  } else Serial.println("usage: esc [arm|disarm]");
}
static void cmdDebug(int argc, char **argv) {
  if (argc < 2) { Serial.println("usage: debug [on|off]"); return; }
  if (strcasecmp(argv[1], "on") == 0) debug = true;
  else if (strcasecmp(argv[1], "off") == 0) debug = false;
  else Serial.printf("Invalid input: %s\n", argv[1]);
}
static void cmdImu(int, char **) {
  uint32_t age = micros() - imuLastUs;
  Serial.printf("IMU %s, last sample %lu ms ago, resets %u\n",
                imuOk ? "OK" : "NOT AVAILABLE", (unsigned long)(age / 1000), (unsigned)imuResets);
  Serial.printf("roll %+7.2f  pitch %+7.2f  yaw %+7.2f  (deg; +roll = right side down, +pitch = nose up)\n",
                currentRoll, currentPitch, currentYaw);
  Serial.printf("rate roll %+7.1f  pitch %+7.1f  yaw %+7.1f  (deg/s)\n",
                gyroRollRate, gyroPitchRate, gyroYawRate);
  // The I terms are what keep the motors unequal on a level surface after the frame has
  // been handled while armed; they reset on every arm (or `pid ireset`).
  Serial.printf("I term (held correction) roll %+5.1f us  pitch %+5.1f us\n",
                COUNTS_TO_US(rollGains.ki * rollState.integral), COUNTS_TO_US(pitchGains.ki * pitchState.integral));
  Serial.printf("mixer FL %4.0f  FR %4.0f  RL %4.0f  RR %4.0f  (the LOW side should be higher)\n",
                lastMix[0], lastMix[1], lastMix[2], lastMix[3]);
}
static void cmdMotor(int argc, char **argv) {
  static const char *names[4] = {"fl", "fr", "rl", "rr"};
  if (argc < 2) { Serial.println("usage: motor [fl|fr|rl|rr]   (PROPS OFF! spins one motor briefly)"); return; }
  if (armed) { Serial.println("Disarm first"); return; }
  for (int i = 0; i < 4; i++) {
    if (strcasecmp(argv[1], names[i]) == 0) {
      motorTestUntilMs = millis() + MOTOR_TEST_MS;
      motorTestIdx = i;
      Serial.printf("Spinning %s for %d ms - it must be the %s motor\n", names[i], MOTOR_TEST_MS,
                    i == 0 ? "FRONT-LEFT" : i == 1 ? "FRONT-RIGHT" : i == 2 ? "REAR-LEFT" : "REAR-RIGHT");
      return;
    }
  }
  Serial.printf("Unknown motor '%s'\n", argv[1]);
}
static void cmdLevel(int, char **) {
  if (armed) { Serial.println("Disarm first"); return; }
  // currentRoll/Pitch already have the old trim subtracted.
  rollTrim  += currentRoll;
  pitchTrim += currentPitch;
  Serial.printf("Level captured (roll %.2f, pitch %.2f). `pid save` keeps it across reboots,\n"
                "or set #define ROLL_TRIM %.2ff / PITCH_TRIM %.2ff\n", rollTrim, pitchTrim, rollTrim, pitchTrim);
}
// The sensor is enabled once in setup(). Enabling/disabling it on every read raced
// between the web task and the CLI task (one could disable it mid-read of the other).
// Live gain tuning (serial). Values are not saved: paste the printed line into the code.
//   pid                         show all gains
//   pid rp|roll|pitch|yaw kp|ki|kd <value>     (rp = roll and pitch together)
//   pid dlpf <Hz>               D-term low-pass for roll and pitch (0 = off)
//   pid ireset                  clear the I terms now (they also reset on every arm)
//   pid save                    keep the current gains + level trims across reboots (disarmed only)
//   pid defaults                back to the compiled-in values (and erase the saved copy)
static void printGains() {
  auto pr = [](const char *n, const fm::PIDGains &g) {
    Serial.printf("  %-5s kp %.3f  ki %.3f  kd %.3f  dlpf %.0f Hz\n", n, g.kp, g.ki, g.kd, g.dLpfHz);
  };
  pr("roll", rollGains); pr("pitch", pitchGains); pr("yaw", yawGains);
  Serial.printf("  yaw correction is %s (ENABLE_YAW_CORRECTION)\n", ENABLE_YAW_CORRECTION ? "ON" : "OFF");
}
static void cmdPid(int argc, char **argv) {
  if (argc == 1) { printGains(); return; }
  if (argc == 2 && strcasecmp(argv[1], "save") == 0) {
    const char *err = devSave();
    Serial.println(err ? err : "Gains and trims saved to flash (used from the next boot on)");
    return;
  }
  if (argc == 2 && strcasecmp(argv[1], "defaults") == 0) {
    devDefaults();
    Serial.println("Compiled-in gains and trims restored (saved copy erased)");
    printGains(); return;
  }
  if (argc == 2 && strcasecmp(argv[1], "ireset") == 0) {
    // The flight task owns the integrators; a float store is atomic, so zeroing them
    // here is safe (worst case one loop pass integrates on the old value).
    rollState.integral = pitchState.integral = yawState.integral = 0;
    Serial.println("I terms cleared");
    return;
  }
  char *end;
  if (argc == 3 && strcasecmp(argv[1], "dlpf") == 0) {
    float hz = strtof(argv[2], &end);
    if (*end || hz < 0 || hz > 200) { Serial.println("dlpf must be 0..200 Hz"); return; }
    taskENTER_CRITICAL(&gainsMux);
    rollGains.dLpfHz = pitchGains.dLpfHz = hz;
    taskEXIT_CRITICAL(&gainsMux);
    printGains(); return;
  }
  if (argc != 4) { Serial.println("usage: pid [rp|roll|pitch|yaw kp|ki|kd <value>] | pid dlpf <Hz> | pid ireset | pid save | pid defaults"); return; }
  float v = strtof(argv[3], &end);
  if (*end || v < 0 || v > 20) { Serial.println("value must be a number 0..20"); return; }
  fm::PIDGains *targets[2] = {nullptr, nullptr};
  if      (strcasecmp(argv[1], "rp") == 0)    { targets[0] = &rollGains; targets[1] = &pitchGains; }
  else if (strcasecmp(argv[1], "roll") == 0)  targets[0] = &rollGains;
  else if (strcasecmp(argv[1], "pitch") == 0) targets[0] = &pitchGains;
  else if (strcasecmp(argv[1], "yaw") == 0)   targets[0] = &yawGains;
  else { Serial.printf("unknown axis '%s'\n", argv[1]); return; }
  if (strcasecmp(argv[2], "kp") && strcasecmp(argv[2], "ki") && strcasecmp(argv[2], "kd")) {
    Serial.printf("unknown term '%s'\n", argv[2]); return;
  }
  taskENTER_CRITICAL(&gainsMux);
  for (auto *g : targets) {
    if (!g) continue;
    if      (strcasecmp(argv[2], "kp") == 0) g->kp = v;
    else if (strcasecmp(argv[2], "ki") == 0) g->ki = v;
    else                                     g->kd = v;
  }
  taskEXIT_CRITICAL(&gainsMux);
  if (armed) Serial.println("(applied in flight)");
  printGains();
}
// ---------------- Dev mode: live PID tuning from the web page ----------------
// Used by webapp.h (/dev/...) and the `pid save` / `pid defaults` commands.
#define TUNE_MAGIC 0x50494431u   // "PID1": bump if the layout of TuneBlob changes
struct TuneBlob { uint32_t magic; fm::PIDGains roll, pitch, yaw; float rollTrim, pitchTrim; };
static bool tuneSaved = false;   // gains in use came from / match flash

// All values come in as text from the page; a value outside its range is refused.
static bool okGain(float v) { return isfinite(v) && v >= 0.0f && v <= 20.0f; }

// axis: "roll", "pitch", "yaw" or "rp" (roll and pitch together). NaN = leave unchanged.
const char *devSetGains(const char *axis, float kp, float ki, float kd) {
  fm::PIDGains *t[2] = {nullptr, nullptr};
  if      (!strcmp(axis, "rp"))    { t[0] = &rollGains; t[1] = &pitchGains; }
  else if (!strcmp(axis, "roll"))  t[0] = &rollGains;
  else if (!strcmp(axis, "pitch")) t[0] = &pitchGains;
  else if (!strcmp(axis, "yaw"))   t[0] = &yawGains;
  else return "axis must be roll, pitch, yaw or rp";
  if ((!isnan(kp) && !okGain(kp)) || (!isnan(ki) && !okGain(ki)) || (!isnan(kd) && !okGain(kd)))
    return "gains must be 0..20";
  taskENTER_CRITICAL(&gainsMux);
  for (auto *g : t) {
    if (!g) continue;
    if (!isnan(kp)) g->kp = kp;
    if (!isnan(ki)) g->ki = ki;
    if (!isnan(kd)) g->kd = kd;
  }
  taskEXIT_CRITICAL(&gainsMux);
  tuneSaved = false;
  logEvent("[tune] %s kp %.3f ki %.3f kd %.3f%s", axis, t[0]->kp, t[0]->ki, t[0]->kd, armed ? " (in flight)" : "");
  return nullptr;
}
const char *devSetDlpf(float hz) {
  if (!isfinite(hz) || hz < 0.0f || hz > 200.0f) return "D filter must be 0..200 Hz";
  taskENTER_CRITICAL(&gainsMux);
  rollGains.dLpfHz = pitchGains.dLpfHz = hz;
  taskEXIT_CRITICAL(&gainsMux);
  tuneSaved = false;
  return nullptr;
}
void devIReset() { rollState.integral = pitchState.integral = yawState.integral = 0; }
const char *devLevel() {
  if (armed) return "Disarm first";
  if (!imuOk || micros() - imuLastUs > IMU_TIMEOUT_US) return "IMU not reporting";
  rollTrim  += currentRoll;    // currentRoll/Pitch already have the old trim subtracted
  pitchTrim += currentPitch;
  tuneSaved = false;
  logEvent("[tune] level captured: trim roll %.2f pitch %.2f", rollTrim, pitchTrim);
  return nullptr;
}
// Writing flash stalls the CPU caches for a few ms, so only while disarmed.
const char *devSave() {
  if (armed) return "Disarm before saving (writing flash pauses the CPU briefly)";
  TuneBlob b;
  b.magic = TUNE_MAGIC;
  taskENTER_CRITICAL(&gainsMux);
  b.roll = rollGains; b.pitch = pitchGains; b.yaw = yawGains;
  taskEXIT_CRITICAL(&gainsMux);
  b.rollTrim = rollTrim; b.pitchTrim = pitchTrim;
  Preferences p;
  if (!p.begin("tune", false)) return "Couldn't open flash storage";
  bool ok = p.putBytes("v1", &b, sizeof b) == sizeof b;
  p.end();
  if (!ok) return "Saving to flash failed";
  tuneSaved = true;
  logEvent("[tune] gains and trims saved to flash");
  return nullptr;
}
void devDefaults() {
  taskENTER_CRITICAL(&gainsMux);
  rollGains = ROLL_DEFAULT; pitchGains = PITCH_DEFAULT; yawGains = YAW_DEFAULT;
  taskEXIT_CRITICAL(&gainsMux);
  rollTrim = ROLL_TRIM; pitchTrim = PITCH_TRIM;
  if (!armed) {   // erase the saved copy too (flash write: disarmed only)
    Preferences p;
    if (p.begin("tune", false)) { p.remove("v1"); p.end(); }
  }
  tuneSaved = false;
  logEvent("[tune] compiled-in defaults restored");
}
// Boot: use the saved gains/trims if there are any (called before the flight task starts).
static void loadTune() {
  Preferences p;
  if (!p.begin("tune", true)) return;
  TuneBlob b;
  size_t n = p.getBytesLength("v1") == sizeof b ? p.getBytes("v1", &b, sizeof b) : 0;
  p.end();
  if (n != sizeof b || b.magic != TUNE_MAGIC) return;
  const fm::PIDGains *g[3] = {&b.roll, &b.pitch, &b.yaw};
  for (auto *x : g)
    if (!okGain(x->kp) || !okGain(x->ki) || !okGain(x->kd) || !isfinite(x->dLpfHz) || x->dLpfHz < 0 || x->dLpfHz > 200) return;
  if (!isfinite(b.rollTrim) || !isfinite(b.pitchTrim) || fabsf(b.rollTrim) > 30 || fabsf(b.pitchTrim) > 30) return;
  rollGains = b.roll; pitchGains = b.pitch; yawGains = b.yaw;
  rollTrim = b.rollTrim; pitchTrim = b.pitchTrim;
  tuneSaved = true;
  Serial.printf("[tune] using saved gains: roll kp %.2f ki %.2f kd %.2f, trims %.2f / %.2f\n",
                rollGains.kp, rollGains.ki, rollGains.kd, rollTrim, pitchTrim);
}
// One line of JSON for the page (single line: it is a plain HTTP reply, but keep it tidy).
int devPidJson(char *out, size_t len) {
  fm::PIDGains r, pi, y;
  taskENTER_CRITICAL(&gainsMux);
  r = rollGains; pi = pitchGains; y = yawGains;
  taskEXIT_CRITICAL(&gainsMux);
  return snprintf(out, len,
    "{\"roll\":{\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f},\"pitch\":{\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f},"
    "\"yaw\":{\"kp\":%.3f,\"ki\":%.3f,\"kd\":%.3f},\"dlpf\":%.1f,\"trim\":{\"roll\":%.2f,\"pitch\":%.2f},"
    "\"i_us\":{\"roll\":%.1f,\"pitch\":%.1f,\"yaw\":%.1f},\"att\":{\"roll\":%.2f,\"pitch\":%.2f},"
    "\"yawOn\":%s,\"saved\":%s,\"armed\":%s}",
    r.kp, r.ki, r.kd, pi.kp, pi.ki, pi.kd, y.kp, y.ki, y.kd, r.dLpfHz, rollTrim, pitchTrim,
    COUNTS_TO_US(r.ki * rollState.integral), COUNTS_TO_US(pi.ki * pitchState.integral), COUNTS_TO_US(y.ki * yawState.integral),
    (float)currentRoll, (float)currentPitch,
    ENABLE_YAW_CORRECTION ? "true" : "false", tuneSaved ? "true" : "false", armed ? "true" : "false");
}

static int getTemp() {
  float tsens_out = 0;
  if (!temp_handle || temperature_sensor_get_celsius(temp_handle, &tsens_out) != ESP_OK) return 0;
  return (int)lroundf(tsens_out);
}
// ---------------- External Control ----------------

// ---------------- Main entry point ----------------
// desiredX/Y/Z in range roughly [-1, 1] (e.g. from joystick/RC, normalized)
// maxTiltDeg caps how aggressively x/y get turned into lean angle.
// baseThrottle is the collective throttle (already ramped by the caller).
fm::Mix computeMotorOutputs(float desiredX, float desiredY, float baseThrottle,
                            float dt, bool integrate, float maxTiltDeg = 25.0f) {
  // Map desired movement -> target angles
  float targetRoll  = fm::clampf(desiredX, -1.0f, 1.0f) * maxTiltDeg;
  float targetPitch = fm::clampf(desiredY, -1.0f, 1.0f) * maxTiltDeg;

  float errorRoll  = targetRoll  - currentRoll;
  float errorPitch = targetPitch - currentPitch;
  float errorYaw   = fm::wrap180(yawHold - currentYaw);

  fm::PIDGains rg, pg, yg;   // one consistent set per loop (see gainsMux)
  taskENTER_CRITICAL(&gainsMux);
  rg = rollGains; pg = pitchGains; yg = yawGains;
  taskEXIT_CRITICAL(&gainsMux);

  float rollOut  = ENABLE_ROLL_CORRECTION  ? fm::pidUpdate(errorRoll,  gyroRollRate,  dt, integrate, rg, rollState)  : 0;
  float pitchOut = ENABLE_PITCH_CORRECTION ? fm::pidUpdate(errorPitch, gyroPitchRate, dt, integrate, pg, pitchState) : 0;
  float yawOut   = ENABLE_YAW_CORRECTION   ? fm::pidUpdate(errorYaw,   gyroYawRate,   dt, integrate, yg, yawState)   : 0;

  return fm::mixQuadX(baseThrottle, rollOut, pitchOut, yawOut, FL_PROP_CW,
                      ARMED_IDLE_PWM, MAX_PWM);
}
// ---------------- Main entry point ----------------



// ---------------- Thread Health Check ----------------
void checkTaskAlive(TaskHandle_t handle, const char* name) {
  if (handle == NULL) {
    Serial.printf("[%s] Handle is NULL — task was never created or was deleted\n", name);
    return;
  }

  eTaskState state = eTaskGetState(handle);
  const char* stateStr;
  switch (state) {
    case eRunning:   stateStr = "Running"; break;
    case eReady:     stateStr = "Ready"; break;
    case eBlocked:   stateStr = "Blocked"; break;
    case eSuspended: stateStr = "Suspended"; break;
    case eDeleted:   stateStr = "Deleted"; break;
    default:         stateStr = "Unknown"; break;
  }
  Serial.printf("[%s] State: %s\n", name, stateStr);
}
// ---------------- Thread Health Check ----------------



// ---------------- CommandLineInterface Thread ----------------
// Copies up to `max` queued flight messages into the caller's buffers.
// (The old version returned pointers into a local variable: every entry pointed at
// the same dead stack buffer.)
static int getFlightData(char out[][FLIGHT_MSG_LEN], int max){
  LogMsg msg;
  int index = 0;

  if (logQueueWEB && xQueueReceive(logQueueWEB, &msg, pdMS_TO_TICKS(10)) == pdTRUE){
    do {
      memcpy(out[index], msg.text, LOG_MSG_LEN);
      index++;
    } while (index < max && xQueueReceive(logQueueWEB, &msg, 0) == pdTRUE);
  }

  uint32_t dropped = __atomic_exchange_n(&droppedLogsWEB, 0, __ATOMIC_RELAXED);
  if (dropped && debug) Serial.printf("[web-logger] dropped %u messages\n", dropped);
  return index;
}

#if ENABLE_SERIAL_CMDS
void commandLineInterface(void *pvParameters) {
  LogMsg msg;
  char   line[CMD_LINE_LEN];
  size_t len = 0;
  bool   overflow = false;

  for (;;) {
    // --- Print to serial ---
    if (xQueueReceive(logQueueCMD, &msg, pdMS_TO_TICKS(10)) == pdTRUE) {
      Serial.println(msg.text);
      while (xQueueReceive(logQueueCMD, &msg, 0) == pdTRUE) {
        Serial.println(msg.text);
      }
    }

    // --- Count messages not sent ---
    uint32_t dropped = __atomic_exchange_n(&droppedLogsCMD, 0, __ATOMIC_RELAXED);
    if (dropped) Serial.printf("[cmd-logger] dropped %u messages\n", dropped);

    // --- Handle incoming serial data ---
    while (Serial.available()) {
      char c = Serial.read();
      if (c == '\r' || c == '\n') {
        if (overflow) {
          Serial.print("[error] line too long, discarded\n");
        } else if (len > 0) {
          line[len] = '\0';
          dispatchCommand(line);
        }
        len = 0;
        overflow = false;
      } else if (c == 0x08 || c == 0x7F) {          // backspace / delete
        if (len > 0) len--;
      } else if (isprint((unsigned char)c)) {
        if (len < CMD_LINE_LEN - 1) line[len++] = c;
        else overflow = true;
      }
    }
  }
}
#endif
// ---------------- CommandLineInterface Thread ----------------





// ---------------- FlightController Thread ----------------
void flightController(void *pvParameters) {
  float desiredX = 0.0f; // lateral
  float desiredY = 0.0f; // forward/back

  float baseThrottle = ARMED_IDLE_PWM;
  int counter = 0;
  uint32_t lastUs = micros();

  // Initialise ONCE. Resetting it every iteration (as before) turns
  // vTaskDelayUntil into a plain delay, so the period became 10 ms + work time.
  TickType_t lastWakeTime = xTaskGetTickCount();

  if (imuSkipped) {
    logEvent("[imu] NOT started: %s. Check the IMU wiring/connector, then reboot.", lastCrash);
  } else {
    setupIMU();
  }
  setStage(STAGE_RUNNING);
  imuInitDone = true;     // setup() waits for this before starting the web/serial tasks

  for(;;){
    vTaskDelayUntil(&lastWakeTime, periodTicks);

    uint32_t now = micros();
    float dt = fm::clampf((now - lastUs) * 1e-6f, 0.0005f, 0.02f);
    lastUs = now;

    flightBeatMs = millis();
    if (motorWatchdogTripped) {
      motorWatchdogTripped = false;
      lastDisarmReason = "motor watchdog: flight loop stalled";
      disarmCount++;
      logEvent("[safety] DISARMED by motor watchdog: flight loop stalled > %d ms", FLIGHT_STALL_MS);
    }
    setStage(STAGE_IMU_READ);
    readIMU();
    setStage(STAGE_RUNNING);
    uint32_t imuAge = micros() - imuLastUs;
    bool imuFresh = imuOk && imuAge < IMU_TIMEOUT_US;
    bool imuCurrent = imuOk && imuAge < IMU_GAP_US;   // false during a short gap

    // --- Arm request from CLI / web ---
    if (armRequest) {
      if (imuSkipped)                                    armRefusal = "IMU skipped: last boot crashed while starting it (see `status`)";
      else if (!imuFresh)                                armRefusal = "IMU not reporting";
      else if (fabsf(currentRoll)  > ARM_MAX_TILT_DEG ||
               fabsf(currentPitch) > ARM_MAX_TILT_DEG)   armRefusal = "not level";
      else {
        motorTestIdx = -1;
        resetControllers();
        baseThrottle = ARMED_IDLE_PWM;
        pilotThrottle = 0.0f;          // arming never starts above idle
        pilotSource = PILOT_NONE;
        linkState = LINK_OK;
        armed = true;
        logEvent("[safety] ARMED");
      }
      armRequest = false;
    }

    // --- Failsafes ---
    if (armed && !imuFresh) requestDisarm("IMU data stale (no attitude for 200 ms)");
    static uint32_t tiltSinceMs = 0;
    bool tilted = fabsf(currentRoll) > TILT_CUTOFF_DEG || fabsf(currentPitch) > TILT_CUTOFF_DEG;
    if (!armed || !tilted) tiltSinceMs = 0;
    else if (!tiltSinceMs) tiltSinceMs = millis() | 1;   // never 0 while set
    if (armed && fabsf(currentRoll) > TILT_FLIP_DEG) requestDisarm("flipped over");
    else if (armed && tiltSinceMs && millis() - tiltSinceMs > TILT_CUTOFF_MS)
      requestDisarm("tilted past 75 deg for 0.25 s");

    bool isArmed = armed;

    // --- Pilot throttle, with the web link failsafe (fm::linkFailsafe) ---
    static const fm::LinkConfig linkCfg = {PILOT_TIMEOUT_MS, FS_HOLD_MS, FS_DESCENT_PCT_S / 100.0f, FS_DISARM_MS};
    static fm::LinkFailsafe fs = {0.0f, 0.0f, LINK_OK};
    float pilot = pilotThrottle;
    uint8_t link = LINK_OK;
    if (isArmed && pilotSource == PILOT_WEB) {
      bool disarmNow;
      uint32_t lastMs = pilotMs;                     // read before millis(): the web task may
      int32_t age = (int32_t)(millis() - lastMs);    // update it in between (age would wrap)
      pilot = fm::linkFailsafe(pilot, age > 0 ? (float)age : 0.0f, dt, linkCfg, fs, disarmNow);
      link = (uint8_t)fs.state;
      if (link != LINK_OK && linkState == LINK_OK)
        logEvent("[safety] throttle link lost: holding %.0f %%, then descending", fs.throttle * 100.0f);
      if (link == LINK_OK && linkState != LINK_OK) logEvent("[safety] throttle link back");
      if (disarmNow) requestDisarm("throttle link lost (descended to idle)");
    } else {
      fs.state = LINK_OK;
    }
    linkState = link;
    appliedPilot = isArmed ? pilot : 0.0f;

    float targetThrottle = ARMED_IDLE_PWM +
        pilot * (throttleLimitPct / 100.0f) * (PILOT_FULL_PWM - ARMED_IDLE_PWM);
    if (isArmed) baseThrottle = fm::approach(baseThrottle, targetThrottle, THROTTLE_SLEW * dt);
    else {
      baseThrottle = ARMED_IDLE_PWM;
      resetControllers();
    }
    // The I term only integrates near/above liftoff throttle: sitting on the ground at
    // idle, any tilt of the surface would otherwise wind it up before takeoff.
    bool integrate = isArmed && baseThrottle >= I_MIN_PWM && imuCurrent;

    // Mixer runs even while disarmed (at the target throttle) so `imu` can show
    // what it would do when you tilt the frame by hand.
    fm::Mix mix = computeMotorOutputs(desiredX, desiredY,
                                      isArmed ? baseThrottle : (float)BENCH_PREVIEW_PWM, dt, integrate);
    for (int i = 0; i < 4; i++) lastMix[i] = mix.m[i];

    MotorOutputs m;
    if (isArmed) {
      m = { (int)mix.m[fm::M_FL], (int)mix.m[fm::M_FR], (int)mix.m[fm::M_RL], (int)mix.m[fm::M_RR] };
    } else {
      // Disarmed: keep sending a valid zero-throttle pulse. The old code sent duty 0
      // (no pulse at all). Most ESCs treat that as signal loss and then refuse to
      // re-arm when the signal comes back at hover throttle.
      m = { MIN_PWM, MIN_PWM, MIN_PWM, MIN_PWM };
      int8_t t = motorTestIdx;
      if (t >= 0) {
        if ((int32_t)(millis() - motorTestUntilMs) < 0) {
          int *slot[4] = { &m.FL, &m.FR, &m.RL, &m.RR };
          *slot[t] = MOTOR_TEST_PWM;
        } else motorTestIdx = -1;
      }
    }
    writeMotors(m.FL, m.FR, m.RL, m.RR);

  #if DEBUG_PRINT
    if (++counter >= DEBUG_PRINT_EVERY) {
      counter = 0;
      // Format expected by the web UI: "Orientation: heading,roll,pitch" and
      // "Motors: FL,FR,RL,RR" in microseconds, as ONE single-line message with the two
      // parts separated by '|' (the page splits on it). Never put '\n' in an event:
      // some ESPAsyncWebServer versions end the event at the newline, and the rest
      // arrives as an unnamed event the page ignores (that is how the Motors part,
      // and with it the vectors and motor cards, went missing).
      logf("Orientation: %.1f, %.2f, %.2f|Motors: %.0f, %.0f, %.0f, %.0f",
           currentYaw, currentRoll, currentPitch,
           COUNTS_TO_US(m.FL), COUNTS_TO_US(m.FR), COUNTS_TO_US(m.RL), COUNTS_TO_US(m.RR));
    }
  #endif
  }
}
// ---------------- FlightController Thread ----------------





// ---------------- System Management ----------------
void setup() {
  Serial.begin(115200);

  // Did the last boot crash? (See "Crash breadcrumb".)
  esp_reset_reason_t why = esp_reset_reason();
  bool crashed = why == ESP_RST_PANIC || why == ESP_RST_INT_WDT ||
                 why == ESP_RST_TASK_WDT || why == ESP_RST_WDT;
  uint32_t lastStage = (bootStageMagic == STAGE_MAGIC) ? bootStage : STAGE_NONE;
  if (crashed) {
    snprintf(lastCrash, sizeof lastCrash, "last boot crashed (%s) during: %s",
             why == ESP_RST_PANIC ? "panic" : "watchdog", stageName(lastStage));
    Serial.printf("!! %s\n", lastCrash);
    // Crashed while starting the IMU: don't try again this boot, so the board stays up
    // (serial + web) instead of boot-looping. A manual reboot/power cycle retries it.
    imuSkipped = (lastStage == STAGE_IMU_BEGIN || lastStage == STAGE_IMU_ENABLE);
  }

  setStage(STAGE_ESC);
  setupESC();     // ESC signal first, so the ESCs see a valid pulse as early as possible
  startMotorWatchdog();
  loadTune();      // saved PID gains / level trims, if any (before the flight task starts)
  if (temperature_sensor_install(&temp_sensor_config, &temp_handle) == ESP_OK)
    temperature_sensor_enable(temp_handle);
  else temp_handle = NULL;

  // Notify user drone is ready:
  // NOTE: BUZZER (notes.h) is GPIO 15, which is also the IMU's SDA on this PCB. The tune
  // must stay BEFORE the flight task starts I2C (it does: tasks are created below).
  // Playing tone() after that would take the SDA pin away from the IMU.
  setStage(STAGE_TUNE);
  setupTune();

  // Create the queues before any task that uses them.
  logQueueCMD = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogMsg));
  #if ENABLE_WEB
    logQueueWEB = xQueueCreate(LOG_QUEUE_LEN, sizeof(LogMsg));
  #endif

  // Flight Thread FIRST: it starts the IMU, and nothing else should be running while it
  // does (WiFi bring-up competes for the CPU, and a crash there would be blamed on the
  // IMU by the breadcrumb). Wait up to 3 s for it; if the IMU start hangs, carry on so
  // serial and the web page still come up.
  xTaskCreatePinnedToCore(
    flightController,               // task function
    "FlightCtrl",                   // name
    8192,                           // stack size (bytes) — increase if stack overflow occurs
    NULL,                           // parameter
    24,                             // priority (higher = more urgent; was 1)
    &FlightThread,                  // handle
    1                               // core
  );
  for (int i = 0; i < 300 && !imuInitDone; i++) vTaskDelay(pdMS_TO_TICKS(10));
  if (!imuInitDone) Serial.println("!! IMU start is taking over 3 s (stuck?) - starting web/serial anyway");

  #if ENABLE_WEB
    xTaskCreate(
      webApplication,               // task function
      "WebApplication",             // name
      6144,                         // stack size (bytes) — increase if stack overflow occurs
      NULL,                         // parameter
      5,                            // priority (higher = more urgent; was 1)
      &WEBThread                    // handle
    );
  #endif

  // Serial Thread
  #if ENABLE_SERIAL_CMDS
    xTaskCreate(
      commandLineInterface,         // task function
      "CommandLineInterface",       // name
      4096,                         // stack size (bytes) — increase if stack overflow occurs
      NULL,                         // parameter
      5,                            // priority (higher = more urgent; was 1)
      &CLIThread                    // handle
    );
  #endif

  // (No separate monitoring task: the web task samples CPU/heap itself.)
}

void loop() {
  vTaskDelay(2500); // 2.5 Seconds
  //checkTaskAlive(CLIThread, " [CLI] ");
  //checkTaskAlive(FlightThread, " [Flight] ");
  // --- Maybe add LED stuff here? ---
}
// ---------------- System Management ----------------
