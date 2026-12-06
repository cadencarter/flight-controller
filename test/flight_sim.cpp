// Monte Carlo flight sim: does a hands-off hover stay level, or does it lean one way and
// snowball (flight test, Dec 2026)?
//
// Each run builds a random "imperfect drone" (CG offset, motor-to-motor thrust mismatch,
// mass, inertia, motor lag, sensor delay, IMU mounting offset, noise, gusts) and flies the
// firmware's own control code on it: fm::pidUpdate + fm::mixQuadX from flight_math.h, with
// the flight loop's throttle slew, I-term gating at liftoff (I_MIN_PWM) and the tilt
// failsafe. Takeoff from the ground, then 30 s of hover with no stick input.
//
// Build and run from the repo root:
//   g++ -std=c++17 -O2 -I src/flight_controller_threaded -o flight_sim test/flight_sim.cpp && ./flight_sim
//
// The plant is a generic ~600 g X quad (same family as Sim in flight_math_test.cpp), not
// a measurement of the real frame: read the results as "old vs new settings on the same
// set of imperfect drones", not as exact angles for the real one.
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <deque>
#include <vector>
#include <algorithm>
#include "flight_math.h"

// ---- firmware constants (flight_controller_threaded.ino) ----
static const float MIN_PWM = 1138, ARMED_IDLE_PWM = MIN_PWM + 40, MAX_PWM = 2512;
static const float THROTTLE_SLEW = 400.0f, I_MIN_PWM = 1325;
static const float TILT_CUTOFF_DEG = 75.0f, TILT_CUTOFF_S = 0.25f;
static const float DT = 0.005f;   // 200 Hz flight loop
static const float R2D = 57.2957795f, G = 9.81f;

struct Rng {   // small deterministic generator, so every config flies the same drones
  uint64_t s;
  explicit Rng(uint64_t seed) : s(seed * 6364136223846793005ull + 1442695040888963407ull) {}
  float u() { s = s * 6364136223846793005ull + 1442695040888963407ull; return ((s >> 33) & 0xFFFFFF) / 16777216.0f; }
  float range(float a, float b) { return a + (b - a) * u(); }
  float gauss() { float a = fmaxf(u(), 1e-7f), b = u(); return sqrtf(-2 * logf(a)) * cosf(6.2831853f * b); }
};

struct Drone {   // one random imperfect drone
  float mass, I, kT[4], tau, latency, cgRoll, cgPitch, mountRoll, mountPitch;
  float gyroNoise, angNoise;
};
static const float L = 0.08f;                                    // m, motor to axis
static const float KT_NOM = 1.47f / (1475 - MIN_PWM);            // N per count (hover at 1475)

static Drone makeDrone(Rng &r, float harsh = 1.0f) {   // harsh 2 = twice the CG offset, worse motors, slower sensors
  Drone d;
  d.mass = r.range(0.54f, 0.66f);
  d.I = 0.004f * r.range(0.6f, 1.6f);
  for (int i = 0; i < 4; i++) d.kT[i] = KT_NOM * (1 + (harsh > 1 ? 0.08f : 0.05f) * fmaxf(-2, fminf(2, r.gauss())));   // ~+-5 % per motor
  d.tau = r.range(0.020f, 0.050f);
  d.latency = r.range(0.005f, harsh > 1 ? 0.040f : 0.025f);
  d.cgRoll = r.range(-0.02f, 0.02f) * harsh;    // N*m
  d.cgPitch = r.range(-0.02f, 0.02f) * harsh;
  d.mountRoll = r.range(-1.5f, 1.5f);   // deg, IMU not trimmed
  d.mountPitch = r.range(-1.5f, 1.5f);
  d.gyroNoise = 2.0f;                   // deg/s, prop vibration
  d.angNoise = 0.2f;                    // deg
  return d;
}

struct Settings { const char *name; fm::PIDGains g; fm::PIDState st; };

struct Result {
  bool diverged = false, failsafe = false;
  float maxTilt = 0, leanLast10 = 0, worstLast10 = 0, maxDriftSpeed = 0, iRoll = 0, iPitch = 0;
  std::vector<float> trace;   // tilt magnitude once a second
};

// Flies one drone. Optional upset: at upsetT a 0.25 s torque kick on roll.
static Result fly(const Drone &d, const Settings &s, uint64_t noiseSeed, float upsetT = -1, float upsetTorque = 0) {
  Rng r(noiseSeed);
  Result res;
  fm::PIDState rs = s.st, ps = s.st;
  float ang[2] = {0, 0}, rate[2] = {0, 0}, thrust[4] = {0, 0, 0, 0}, vel[2] = {0, 0};
  bool airborne = false;
  // the pilot's throttle: hold altitude, i.e. a collective that hovers this drone
  float kTavg = (d.kT[0] + d.kT[1] + d.kT[2] + d.kT[3]) / 4;
  float hoverCmd = MIN_PWM + d.mass * G / 4 / kTavg;
  float base = ARMED_IDLE_PWM;
  std::deque<float> q;   // delayed sensor samples: roll, pitch, rollRate, pitchRate
  int delaySteps = std::max(1, (int)lroundf(d.latency / DT));
  float tiltOver = 0, sumLean = 0; int nLean = 0;
  const float T = 32.0f;
  for (int k = 0; k * DT < T; k++) {
    float t = k * DT;
    // --- sensors (delayed, noisy, with the IMU mounting offset) ---
    q.push_back(ang[0] * R2D + d.mountRoll + d.angNoise * r.gauss());
    q.push_back(ang[1] * R2D + d.mountPitch + d.angNoise * r.gauss());
    q.push_back(rate[0] * R2D + d.gyroNoise * r.gauss());
    q.push_back(rate[1] * R2D + d.gyroNoise * r.gauss());
    while ((int)q.size() > 4 * delaySteps) for (int i = 0; i < 4; i++) q.pop_front();
    float mRoll = q[0], mPitch = q[1], mRR = q[2], mPR = q[3];

    // --- firmware flight loop ---
    float target = t < 0.5f ? ARMED_IDLE_PWM : (airborne ? hoverCmd : hoverCmd + 60);   // arm, then lift off
    base = fm::approach(base, target, THROTTLE_SLEW * DT);
    bool integrate = base >= I_MIN_PWM;
    float ro = fm::pidUpdate(-mRoll, mRR, DT, integrate, s.g, rs);
    float po = fm::pidUpdate(-mPitch, mPR, DT, integrate, s.g, ps);
    fm::Mix m = fm::mixQuadX(base, ro, po, 0, true, ARMED_IDLE_PWM, MAX_PWM);

    // --- plant ---
    float tot = 0;
    for (int i = 0; i < 4; i++) {
      float tgt = fmaxf(0, (m.m[i] - MIN_PWM) * d.kT[i]);
      thrust[i] += (tgt - thrust[i]) * (DT / d.tau);
      tot += thrust[i];
    }
    if (!airborne && tot > d.mass * G) airborne = true;
    if (airborne) {
      float gust[2] = {0, 0};
      if (fmodf(t, 2.0f) < 0.15f && t > 3) {   // a gust every 2 s, random direction and size
        Rng gr(noiseSeed * 977 + (uint64_t)(t / 2));
        gust[0] = gr.range(-0.015f, 0.015f); gust[1] = gr.range(-0.015f, 0.015f);
      }
      if (upsetT > 0 && t >= upsetT && t < upsetT + 0.25f) gust[0] += upsetTorque;
      // FL=0 FR=1 RL=2 RR=3; +roll = right side down, +pitch = nose up
      float rollT  = ((thrust[0] + thrust[2]) - (thrust[1] + thrust[3])) * L;
      float pitchT = ((thrust[0] + thrust[1]) - (thrust[2] + thrust[3])) * L;
      float acc[2] = {(rollT - d.cgRoll + gust[0]) / d.I, (pitchT - d.cgPitch + gust[1]) / d.I};
      for (int a = 0; a < 2; a++) { rate[a] += acc[a] * DT; ang[a] += rate[a] * DT; }
      // a lean accelerates the drone sideways: that is the "trend" the team saw
      vel[0] += G * tanf(fmaxf(-1.4f, fminf(1.4f, ang[0]))) * DT;
      vel[1] += G * tanf(fmaxf(-1.4f, fminf(1.4f, ang[1]))) * DT;
    }

    float tilt = sqrtf(ang[0] * ang[0] + ang[1] * ang[1]) * R2D;
    res.maxTilt = fmaxf(res.maxTilt, tilt);
    if (k % 200 == 0) res.trace.push_back(tilt);
    if (t > 3) res.maxDriftSpeed = fmaxf(res.maxDriftSpeed, sqrtf(vel[0] * vel[0] + vel[1] * vel[1]));
    if (fabsf(ang[0] * R2D) > TILT_CUTOFF_DEG || fabsf(ang[1] * R2D) > TILT_CUTOFF_DEG) tiltOver += DT; else tiltOver = 0;
    if (tiltOver > TILT_CUTOFF_S) { res.failsafe = res.diverged = true; break; }
    if (tilt > 45) res.diverged = true;
    if (t > T - 10) { sumLean += tilt; nLean++; res.worstLast10 = fmaxf(res.worstLast10, tilt); }
    // drag keeps the sideways speed from growing forever while it is level
    vel[0] *= 1 - 0.3f * DT; vel[1] *= 1 - 0.3f * DT;
  }
  res.leanLast10 = nLean ? sumLean / nLean : 90;
  if (res.failsafe) res.worstLast10 = res.leanLast10 = 90;
  res.iRoll = s.g.ki * rs.integral; res.iPitch = s.g.ki * ps.integral;
  return res;
}

static float pct(std::vector<float> v, float p) {
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, (size_t)(p * (v.size() - 1) + 0.5f))];
}

int main() {
  const fm::PIDGains cur = {1.6f, 1.0f, 0.35f, 0.0f}, stiff = {3.0f, 2.5f, 0.6f, 0.0f};
  const fm::PIDState oldSt = {0, 60, 250, 10, 30}, newSt = {0, 100, 250, 25, 0};
  Settings cfg[] = {
    {"OLD zone (10 deg/relax/60), current gains", cur, oldSt},
    {"NEW zone (25 deg/no relax/100), current gains", cur, newSt},
    {"OLD zone, gains 3 / 2.5 / 0.6", stiff, oldSt},
    {"NEW zone, gains 3 / 2.5 / 0.6", stiff, newSt},
  };
  const int N = 300;
  std::vector<Drone> drones;
  Rng dr(42);
  for (int i = 0; i < N; i++) drones.push_back(makeDrone(dr));

  printf("Monte Carlo: %d random imperfect drones, takeoff + 30 s hands-off hover, gusts every 2 s\n", N);
  printf("(CG offset up to 0.02 N*m per axis, motors +-5 %%, inertia x0.6-1.6, motor lag 20-50 ms,\n"
         " sensor delay 5-25 ms, IMU mount offset +-1.5 deg untrimmed, gyro noise 2 deg/s)\n\n");
  printf("%-48s %9s %9s %10s %10s %10s %12s\n", "", "snowball", "failsafe", "max tilt", "lean last", "worst lean", "max drift");
  printf("%-48s %9s %9s %10s %10s %10s %12s\n", "", "(>45 deg)", "(75 deg)", "median", "10 s, p95", "last 10 s", "speed, p95");
  int worstIdx[4] = {0, 0, 0, 0};
  for (int c = 0; c < 4; c++) {
    int div = 0, fs = 0; std::vector<float> mx, lean, worst, drift;
    float worstLean = -1;
    for (int i = 0; i < N; i++) {
      Result r = fly(drones[i], cfg[c], 1000 + i);
      div += r.diverged; fs += r.failsafe;
      mx.push_back(r.maxTilt); lean.push_back(r.leanLast10); worst.push_back(r.worstLast10); drift.push_back(r.maxDriftSpeed);
      if (r.worstLast10 > worstLean) { worstLean = r.worstLast10; worstIdx[c] = i; }
    }
    printf("%-48s %8d%% %8d%% %8.1f d %8.1f d %8.1f d %9.1f m/s\n", cfg[c].name, div * 100 / N, fs * 100 / N,
           pct(mx, 0.5f), pct(lean, 0.95f), *std::max_element(worst.begin(), worst.end()), pct(drift, 0.95f));
  }

  // The drone the OLD settings handled worst, flown with every config: tilt once a second.
  int w = worstIdx[0];
  const Drone &d = drones[w];
  printf("\nWorst drone for the old settings (#%d: CG %.3f / %.3f N*m, motors %+.0f/%+.0f/%+.0f/%+.0f %%, inertia x%.2f):\n",
         w, d.cgRoll, d.cgPitch, (d.kT[0] / KT_NOM - 1) * 100, (d.kT[1] / KT_NOM - 1) * 100,
         (d.kT[2] / KT_NOM - 1) * 100, (d.kT[3] / KT_NOM - 1) * 100, d.I / 0.004f);
  printf("  tilt (deg) at t = 0..31 s\n");
  for (int c = 0; c < 4; c++) {
    Result r = fly(d, cfg[c], 1000 + w);
    printf("  %-46s", cfg[c].name);
    for (size_t i = 0; i < r.trace.size(); i += 2) printf("%5.0f", r.trace[i]);
    printf("%s\n", r.failsafe ? "  -> FAILSAFE" : "");
  }
  printf("  (every 2nd second shown)\n");

  // Upset recovery: a hard 0.25 s roll kick at t = 12 s on 100 drones -> does it come back, overshoot?
  printf("\nUpset recovery: 0.25 s roll kick (0.06 N*m) at t = 12 s, 100 drones\n");
  for (int c = 0; c < 4; c++) {
    int div = 0; std::vector<float> lean;
    for (int i = 0; i < 100; i++) {
      Result r = fly(drones[i], cfg[c], 5000 + i, 12.0f, 0.06f);
      div += r.diverged; lean.push_back(r.leanLast10);
    }
    printf("  %-46s snowball %3d%%   lean last 10 s p95 %5.1f deg\n", cfg[c].name, div, pct(lean, 0.95f));
  }
  // Harsh set: twice the CG offset, motors +-8 %, sensor delay up to 40 ms.
  printf("\nHarsh set: %d drones with CG offset up to 0.04 N*m, motors +-8 %%, sensor delay up to 40 ms\n", N);
  std::vector<Drone> harsh;
  Rng hr(7);
  for (int i = 0; i < N; i++) harsh.push_back(makeDrone(hr, 2.0f));
  for (int c = 0; c < 4; c++) {
    int div = 0, fs = 0; std::vector<float> lean, mx;
    for (int i = 0; i < N; i++) {
      Result r = fly(harsh[i], cfg[c], 9000 + i);
      div += r.diverged; fs += r.failsafe; lean.push_back(r.leanLast10); mx.push_back(r.maxTilt);
    }
    printf("  %-46s snowball %3d%%  failsafe %3d%%  max tilt p95 %5.1f deg  lean last 10 s p95 %5.1f deg, worst %5.1f deg\n",
           cfg[c].name, div * 100 / N, fs * 100 / N, pct(mx, 0.95f), pct(lean, 0.95f), *std::max_element(lean.begin(), lean.end()));
  }
  return 0;
}
