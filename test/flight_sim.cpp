// Monte Carlo flight sim: does a hands-off hover stay level, or does it lean one way and
// snowball (flight test, Dec 2026)?
//
// Each run builds a random "imperfect drone" (CG / payload offset, motor-to-motor thrust
// mismatch, mass, inertia, motor lag, sensor delay, IMU mounting offset, noise, gusts) and
// flies the firmware's own control code on it: fm::pidUpdate + fm::mixQuadX from
// flight_math.h, with the flight loop's throttle slew, I-term gating at liftoff
// (I_MIN_PWM), the pilot throttle cap and the tilt failsafe. ESCs saturate at 2000 us
// (2048 counts) like real ones, even though the mixer allows up to MAX_PWM.
// Takeoff from the ground, then 30 s of hover with no stick input.
//
// Two drone profiles:
//   small: generic ~600 g X quad (the earlier reference)
//   7 lb : ~3.2 kg with payload, 400-650 mm frame, hover at 35-70 % throttle, slower
//          motors (bigger props), payload up to 2.5 cm off centre
// The real frame wasn't measured: read results as "which settings survive the whole
// range of plausible drones", not as exact angles for the real one.
//
// Build and run from the repo root:
//   g++ -std=c++17 -O2 -I src/flight_controller_threaded -o flight_sim test/flight_sim.cpp && ./flight_sim
//   ./flight_sim 5lb     only the 5 lb F450 section          (~45 s)
//   ./flight_sim 920kv   the exact motors: 2212 920KV + 1045 (~20 s)
//   ./flight_sim weight 5 [3s|4s]   one all-up weight in lb
//   ./flight_sim weights [3s|4s]    2 - 10 lb sweep (also: tools/flight_sim.html, with a slider)
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <vector>
#include "flight_math.h"

// ---- firmware constants (flight_controller_threaded.ino) ----
static const float MIN_PWM = 1138, ARMED_IDLE_PWM = MIN_PWM + 40, MAX_PWM = 2512;
static const float ESC_FULL = 2048;                  // ~2000 us: real ESCs give no more thrust above this
static const float PILOT_FULL_PWM = 2048, THROTTLE_LIMIT = 0.70f;   // firmware default: slider 100 % = 70 % of the travel
static const float THROTTLE_SLEW = 400.0f, I_MIN_PWM = 1325;
static const float TILT_CUTOFF_DEG = 75.0f, TILT_CUTOFF_S = 0.25f;
static const float DT = 0.005f;   // 200 Hz flight loop
static const float R2D = 57.2957795f, G = 9.81f;
static const float PILOT_MAX = ARMED_IDLE_PWM + THROTTLE_LIMIT * (PILOT_FULL_PWM - ARMED_IDLE_PWM);
// The flight comparisons give the pilot the full range (`throttle limit 100`), so a heavy
// drone that can't lift off under the 70 % cap doesn't count as "level". The cap itself is
// reported separately.
static const float SIM_PILOT_MAX = PILOT_FULL_PWM;

struct Rng {   // small deterministic generator, so every config flies the same drones
  uint64_t s;
  explicit Rng(uint64_t seed) : s(seed * 6364136223846793005ull + 1442695040888963407ull) {}
  float u() { s = s * 6364136223846793005ull + 1442695040888963407ull; return ((s >> 33) & 0xFFFFFF) / 16777216.0f; }
  float range(float a, float b) { return a + (b - a) * u(); }
  float gauss() { float a = fmaxf(u(), 1e-7f), b = u(); return sqrtf(-2 * logf(a)) * cosf(6.2831853f * b); }
};

struct Profile {
  const char *name;
  float massLo, massHi;        // kg
  float lLo, lHi;              // m, motor to the roll/pitch axis (= half the motor spacing)
  float iFacLo, iFacHi;        // inertia = iFac * mass * l^2
  float hoverLo, hoverHi;      // hover throttle as a fraction of MIN_PWM..2048
  float tauLo, tauHi;          // s, motor time constant
  float latLo, latHi;          // s, sensor delay
  float cgOffset;              // m, max CG / payload offset per axis
  float mismatch;              // motor thrust mismatch (1 sigma)
};
// small: m 0.6, l 0.08, I 0.004 -> iFac ~1.0; CG torque up to 0.02 N*m ~ 3.4 mm offset
static const Profile SMALL = {"small ~600 g", 0.54f, 0.66f, 0.08f, 0.08f, 0.6f, 1.6f, 0.36f, 0.38f,
                              0.020f, 0.050f, 0.005f, 0.025f, 0.0034f, 0.05f};
// 7 lb: 400-650 mm motor-to-motor diagonal -> l = 0.14..0.23 m; inertia 0.5-1.0 m l^2
static const Profile HEAVY = {"7 lb (~3.2 kg)", 2.9f, 3.4f, 0.14f, 0.23f, 0.5f, 1.0f, 0.35f, 0.70f,
                              0.040f, 0.100f, 0.005f, 0.025f, 0.025f, 0.05f};

struct Drone {
  float mass, l, I, kT[4], hoverCmd, tau, latency, cgRoll, cgPitch, mountRoll, mountPitch;
  bool quad = false;     // quadratic prop thrust: T = tmax * u^2, u = throttle 0..1 (real props)
  float tmax[4] = {0, 0, 0, 0}, tw = 0;
};

// F450 frame (450 mm motor-to-motor diagonal -> 159 mm from each motor to the roll/pitch
// axis), 1045 props on 2212-class motors, 3.2 kg with payload. Thrust-to-weight `tw`
// depends on the motors and battery: fixed per call so the effect can be read directly.
static Drone makeF450(Rng &r, float tw, float massLo = 3.0f, float massHi = 3.4f, float tauLo = 0.05f, float tauHi = 0.09f) {
  Drone d;
  d.mass = r.range(massLo, massHi);
  d.l = 0.159f;
  // kg m^2: ~0.006 for the bare frame/motors/arms, plus the battery and payload in the
  // middle (they add less inertia than their weight suggests: they sit near the axis)
  d.I = 0.006f + (d.mass - 1.0f) * r.range(0.002f, 0.007f);
  d.tau = r.range(tauLo, tauHi);          // 10" props spin up slower than small ones
  d.latency = r.range(0.005f, 0.025f);
  d.quad = true; d.tw = tw;
  for (int i = 0; i < 4; i++) d.tmax[i] = tw * d.mass * G / 4 * (1 + 0.05f * fmaxf(-2, fminf(2, r.gauss())));
  float tsum = d.tmax[0] + d.tmax[1] + d.tmax[2] + d.tmax[3];
  d.hoverCmd = MIN_PWM + sqrtf(fminf(1.0f, d.mass * G / tsum)) * (ESC_FULL - MIN_PWM);
  for (int i = 0; i < 4; i++) d.kT[i] = d.tmax[i] / (ESC_FULL - MIN_PWM);   // unused with quad
  d.cgRoll = r.range(-0.025f, 0.025f) * d.mass * G;
  d.cgPitch = r.range(-0.025f, 0.025f) * d.mass * G;
  d.mountRoll = r.range(-1.5f, 1.5f);
  d.mountPitch = r.range(-1.5f, 1.5f);
  return d;
}

static Drone makeDrone(const Profile &p, Rng &r) {
  Drone d;
  d.mass = r.range(p.massLo, p.massHi);
  d.l = r.range(p.lLo, p.lHi);
  d.I = r.range(p.iFacLo, p.iFacHi) * d.mass * d.l * d.l;
  float hoverFrac = r.range(p.hoverLo, p.hoverHi);
  d.hoverCmd = MIN_PWM + hoverFrac * (ESC_FULL - MIN_PWM);
  float kTnom = d.mass * G / 4 / (d.hoverCmd - MIN_PWM);     // N per count, linear thrust
  for (int i = 0; i < 4; i++) d.kT[i] = kTnom * (1 + p.mismatch * fmaxf(-2, fminf(2, r.gauss())));
  d.tau = r.range(p.tauLo, p.tauHi);
  d.latency = r.range(p.latLo, p.latHi);
  d.cgRoll = r.range(-p.cgOffset, p.cgOffset) * d.mass * G;   // N*m
  d.cgPitch = r.range(-p.cgOffset, p.cgOffset) * d.mass * G;
  d.mountRoll = r.range(-1.5f, 1.5f);   // deg, IMU not trimmed
  d.mountPitch = r.range(-1.5f, 1.5f);
  return d;
}

struct Settings { const char *name; fm::PIDGains g; fm::PIDState st; };

struct Result {
  bool diverged = false, failsafe = false, noLiftoff = false;
  float maxTilt = 0, leanLast10 = 0, maxDriftSpeed = 0, rateRms = 0, satFrac = 0;
  std::vector<float> trace;   // tilt once a second
};

// Flies one drone: arm, take off, 30 s hands-off hover with gusts.
static Result fly(const Drone &d, const Settings &s, uint64_t noiseSeed) {
  Rng r(noiseSeed);
  Result res;
  fm::PIDState rs = s.st, ps = s.st;
  float ang[2] = {0, 0}, rate[2] = {0, 0}, thrust[4] = {0, 0, 0, 0}, vel[2] = {0, 0};
  bool airborne = false;
  float kTavg = (d.kT[0] + d.kT[1] + d.kT[2] + d.kT[3]) / 4;
  float hoverCmd = d.quad ? d.hoverCmd : MIN_PWM + d.mass * G / 4 / kTavg;   // what the pilot holds once airborne
  float base = ARMED_IDLE_PWM;
  std::deque<float> q;
  int delaySteps = std::max(1, (int)lroundf(d.latency / DT));
  float tiltOver = 0, sumLean = 0, sumRate2 = 0; int nLast = 0, nSat = 0, nAir = 0;
  const float T = 32.0f, gustMax = 0.3f * d.mass * d.l;        // gust torque scales with size
  for (int k = 0; k * DT < T; k++) {
    float t = k * DT;
    // sensors: delayed, noisy, IMU mounting offset
    q.push_back(ang[0] * R2D + d.mountRoll + 0.2f * r.gauss());
    q.push_back(ang[1] * R2D + d.mountPitch + 0.2f * r.gauss());
    q.push_back(rate[0] * R2D + 2.0f * r.gauss());
    q.push_back(rate[1] * R2D + 2.0f * r.gauss());
    while ((int)q.size() > 4 * delaySteps) for (int i = 0; i < 4; i++) q.pop_front();

    // firmware flight loop. The pilot can't command more than the slider cap.
    float want = t < 0.5f ? ARMED_IDLE_PWM : (airborne ? hoverCmd : hoverCmd + 60);
    float target = fminf(want, SIM_PILOT_MAX);
    base = fm::approach(base, target, THROTTLE_SLEW * DT);
    bool integrate = base >= I_MIN_PWM;
    float ro = fm::pidUpdate(-q[0], q[2], DT, integrate, s.g, rs);
    float po = fm::pidUpdate(-q[1], q[3], DT, integrate, s.g, ps);
    fm::Mix m = fm::mixQuadX(base, ro, po, 0, true, ARMED_IDLE_PWM, MAX_PWM);

    // plant: ESCs saturate at 2048 counts
    float tot = 0; bool sat = false;
    for (int i = 0; i < 4; i++) {
      float cmd = fminf(m.m[i], ESC_FULL);
      if (m.m[i] > ESC_FULL) sat = true;
      float u = fmaxf(0, (cmd - MIN_PWM) / (ESC_FULL - MIN_PWM));
      float tgt = d.quad ? d.tmax[i] * u * u : fmaxf(0, (cmd - MIN_PWM) * d.kT[i]);
      thrust[i] += (tgt - thrust[i]) * (DT / d.tau);
      tot += thrust[i];
    }
    if (!airborne && tot > d.mass * G) airborne = true;
    if (airborne) {
      nAir++; nSat += sat;
      float gust[2] = {0, 0};
      if (fmodf(t, 2.0f) < 0.15f && t > 3) {
        Rng gr(noiseSeed * 977 + (uint64_t)(t / 2));
        gust[0] = gr.range(-gustMax, gustMax); gust[1] = gr.range(-gustMax, gustMax);
      }
      // FL=0 FR=1 RL=2 RR=3; +roll = right side down, +pitch = nose up
      float rollT  = ((thrust[0] + thrust[2]) - (thrust[1] + thrust[3])) * d.l;
      float pitchT = ((thrust[0] + thrust[1]) - (thrust[2] + thrust[3])) * d.l;
      float acc[2] = {(rollT - d.cgRoll + gust[0]) / d.I, (pitchT - d.cgPitch + gust[1]) / d.I};
      for (int a = 0; a < 2; a++) { rate[a] += acc[a] * DT; ang[a] += rate[a] * DT; }
      vel[0] += G * tanf(fmaxf(-1.4f, fminf(1.4f, ang[0]))) * DT;
      vel[1] += G * tanf(fmaxf(-1.4f, fminf(1.4f, ang[1]))) * DT;
      vel[0] *= 1 - 0.3f * DT; vel[1] *= 1 - 0.3f * DT;
    }
    float tilt = sqrtf(ang[0] * ang[0] + ang[1] * ang[1]) * R2D;
    res.maxTilt = fmaxf(res.maxTilt, tilt);
    if (k % 200 == 0) res.trace.push_back(tilt);
    if (t > 3) res.maxDriftSpeed = fmaxf(res.maxDriftSpeed, sqrtf(vel[0] * vel[0] + vel[1] * vel[1]));
    if (fabsf(ang[0] * R2D) > TILT_CUTOFF_DEG || fabsf(ang[1] * R2D) > TILT_CUTOFF_DEG) tiltOver += DT; else tiltOver = 0;
    if (tiltOver > TILT_CUTOFF_S) { res.failsafe = res.diverged = true; break; }
    if (tilt > 45) res.diverged = true;
    if (t > T - 10) { sumLean += tilt; sumRate2 += (rate[0] * rate[0] + rate[1] * rate[1]) * R2D * R2D; nLast++; }
  }
  res.noLiftoff = !airborne;
  res.leanLast10 = res.failsafe ? 90 : (nLast ? sumLean / nLast : 0);
  res.rateRms = nLast ? sqrtf(sumRate2 / nLast) : 0;
  res.satFrac = nAir ? (float)nSat / nAir : 0;
  return res;
}

static float pct(std::vector<float> v, float p) {
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, (size_t)(p * (v.size() - 1) + 0.5f))];
}

struct Summary { int div, fs, noLift; float maxTiltP50, leanP95, leanWorst, driftP95, rateRmsP95, satP95; };
static Summary run(const std::vector<Drone> &ds, const Settings &s, uint64_t seed) {
  Summary out = {0, 0, 0, 0, 0, 0, 0, 0, 0};
  std::vector<float> mx, lean, drift, rr, sat;
  for (size_t i = 0; i < ds.size(); i++) {
    Result r = fly(ds[i], s, seed + i);
    out.div += r.diverged; out.fs += r.failsafe; out.noLift += r.noLiftoff;
    mx.push_back(r.maxTilt); lean.push_back(r.leanLast10); drift.push_back(r.maxDriftSpeed);
    rr.push_back(r.rateRms); sat.push_back(r.satFrac);
  }
  out.maxTiltP50 = pct(mx, 0.5f); out.leanP95 = pct(lean, 0.95f);
  out.leanWorst = *std::max_element(lean.begin(), lean.end());
  out.driftP95 = pct(drift, 0.95f); out.rateRmsP95 = pct(rr, 0.95f); out.satP95 = pct(sat, 0.95f);
  return out;
}

static void table(const Profile &p, const std::vector<Drone> &ds, const Settings *cfg, int n) {
  printf("\n== %s: %zu random drones, takeoff + 30 s hands-off hover, gusts every 2 s ==\n", p.name, ds.size());
  printf("%-44s %8s %8s %9s %9s %9s %10s %10s\n", "", "snowball", "failsafe", "max tilt", "lean p95", "lean max",
         "drift p95", "wobble p95");
  printf("%-44s %8s %8s %9s %9s %9s %10s %10s\n", "", "(>45)", "(75)", "median", "last 10s", "last 10s", "m/s", "deg/s rms");
  for (int c = 0; c < n; c++) {
    Summary s = run(ds, cfg[c], 1000);
    printf("%-44s %7d%% %7d%% %7.1f d %7.1f d %7.1f d %8.1f %10.1f\n", cfg[c].name, s.div * 100 / (int)ds.size(),
           s.fs * 100 / (int)ds.size(), s.maxTiltP50, s.leanP95, s.leanWorst, s.driftP95, s.rateRmsP95);
  }
}

// The exact power system: 2212 920KV motors, 30 A ESCs, 1045 props. Typical figures:
// ~0.83 kg max thrust per motor on 3S, ~1.15 kg on 4S. `./flight_sim 920kv`.
static void sweep920() {
  const fm::PIDState newSt = {0, 100, 250, 25, 0};
  struct Case { const char *name; float thrustPerMotorKg, mLo, mHi; };
  Case cases[] = {{"5 lb, 3S", 0.83f, 2.15f, 2.4f}, {"5 lb, 4S", 1.15f, 2.15f, 2.4f}, {"6 lb, 3S", 0.83f, 2.6f, 2.85f}};
  const float kps[] = {1.8f, 2.0f, 2.2f, 2.5f, 2.8f}, kds[] = {0.45f, 0.5f, 0.6f, 0.7f};
  for (auto &c : cases) {
    std::vector<Drone> f; Rng fr(920);
    for (int i = 0; i < 300; i++) {
      float m = fr.range(c.mLo, c.mHi);
      Rng one(1000 + i);
      f.push_back(makeF450(one, 4 * c.thrustPerMotorKg / m, m, m, 0.03f, 0.06f));
    }
    printf("2212 920KV + 1045, %s (T/W ~%.2f): snowball %% / lean p95 deg / wobble p95 deg/s, ki = 0.8 kp, motor lag 30-60 ms\n        ",
           c.name, 4 * c.thrustPerMotorKg / ((c.mLo + c.mHi) / 2));
    for (float kd : kds) printf("    kd %-4.2f        ", kd);
    printf("\n");
    for (float kp : kps) {
      printf("kp %-4.1f ", kp);
      for (float kd : kds) {
        Settings s = {"", {kp, 0.8f * kp, kd, 0.0f}, newSt}; Summary r = run(f, s, 6000);
        printf("  %3d%% %4.1f %5.1f  ", r.div * 100 / (int)f.size(), r.leanP95, r.rateRmsP95);
      }
      printf("\n");
    }
  }
}

// Weight: the drone (F450, 2212 920KV, 1045, firmware default gains 2.5 / 2.0 / 0.6) at a
// given all-up weight. Drones that can't lift off are counted separately and left out of
// the lean / snowball numbers. tools/flight_sim.html runs the same model with a slider.
struct WeightResult { float tw, hoverPct, noLiftPct, snowballPct, leanP95, wobbleP95; };
static WeightResult evalWeight(float lb, float thrustPerMotorKg, const fm::PIDGains &g, float cgOffsetM, int n) {
  const fm::PIDState st = {0, 100, 250, 25, 0};
  WeightResult w = {0, 0, 0, 0, 0, 0};
  std::vector<float> lean, wob;
  int noLift = 0, snow = 0;
  float m0 = lb * 0.4536f;
  w.tw = 4 * thrustPerMotorKg / m0;
  w.hoverPct = w.tw > 1 ? sqrtf(1 / w.tw) * 100 : 100;
  for (int i = 0; i < n; i++) {
    Rng one(1000 + i);
    float m = m0 * one.range(0.98f, 1.02f);
    Drone d = makeF450(one, 4 * thrustPerMotorKg / m, m, m, 0.03f, 0.06f);
    d.cgRoll *= cgOffsetM / 0.025f; d.cgPitch *= cgOffsetM / 0.025f;
    Settings s = {"", g, st};
    Result r = fly(d, s, 6000 + i);
    if (r.noLiftoff) { noLift++; continue; }
    snow += r.diverged; lean.push_back(r.leanLast10); wob.push_back(r.rateRms);
  }
  w.noLiftPct = 100.0f * noLift / n;
  if (!lean.empty()) {
    w.snowballPct = 100.0f * snow / lean.size();
    w.leanP95 = pct(lean, 0.95f); w.wobbleP95 = pct(wob, 0.95f);
  }
  return w;
}

int main(int argc, char **argv) {
  if (argc > 1 && !strcmp(argv[1], "920kv")) { sweep920(); return 0; }
  // ./flight_sim weight <lb> [3s|4s]   or   ./flight_sim weights [3s|4s]  (2 - 10 lb)
  if (argc > 1 && (!strcmp(argv[1], "weight") || !strcmp(argv[1], "weights"))) {
    bool sweep = !strcmp(argv[1], "weights");
    const char *batt = argc > (sweep ? 2 : 3) ? argv[sweep ? 2 : 3] : "3s";
    float thrust = !strcmp(batt, "4s") ? 1.15f : 0.83f;
    const fm::PIDGains g = {2.5f, 2.0f, 0.6f, 0.0f};
    printf("F450, 2212 920KV + 1045 on %s, gains 2.5 / 2.0 / 0.6, payload offset up to 2.5 cm, 200 builds\n", !strcmp(batt, "4s") ? "4S" : "3S");
    printf("weight      T/W   hover thr   can't lift   snowball   lean p95   wobble p95\n");
    std::vector<float> lbs;
    if (sweep) for (float lb = 2.0f; lb <= 10.01f; lb += 0.5f) lbs.push_back(lb);
    else if (argc > 2) lbs.push_back((float)atof(argv[2]));
    for (float lb : lbs) {
      WeightResult w = evalWeight(lb, thrust, g, 0.025f, 200);
      if (w.noLiftPct >= 100) { printf("%4.1f lb   %5.2f       -        100 %%          -          -            -\n", lb, w.tw); continue; }
      printf("%4.1f lb   %5.2f    %4.0f %%      %5.0f %%     %5.0f %%   %6.1f d   %6.1f d/s\n", lb, w.tw, w.hoverPct, w.noLiftPct,
             w.snowballPct, w.leanP95, w.wobbleP95);
    }
    return 0;
  }
  // `./flight_sim 5lb` runs only the 5 lb F450 section (the full run takes several minutes)
  const bool only5 = argc > 1 && !strcmp(argv[1], "5lb");
  const fm::PIDGains cur = {1.6f, 1.0f, 0.35f, 0.0f}, stiff = {3.0f, 2.5f, 0.6f, 0.0f};
  const fm::PIDState oldSt = {0, 60, 250, 10, 30}, newSt = {0, 100, 250, 25, 0};
  Settings cfg[] = {
    {"OLD zone (10 deg/relax/60), gains 1.6/1/.35", cur, oldSt},
    {"NEW zone (25 deg/no relax/100), 1.6/1/.35", cur, newSt},
    {"OLD zone, gains 3/2.5/.6", stiff, oldSt},
    {"NEW zone, gains 3/2.5/.6", stiff, newSt},
  };
  const int N = 300;

  std::vector<Drone> small, heavy;
  Rng a(42), b(43);
  for (int i = 0; i < N; i++) small.push_back(makeDrone(SMALL, a));
  for (int i = 0; i < N; i++) heavy.push_back(makeDrone(HEAVY, b));

  if (!only5) {
  table(SMALL, small, cfg, 4);
  table(HEAVY, heavy, cfg, 4);

  // Heavy drone: how hard is it to lift off / hold attitude near the top of the range?
  int overCap = 0, highHover = 0;
  for (auto &d : heavy) {
    float kTavg = (d.kT[0] + d.kT[1] + d.kT[2] + d.kT[3]) / 4, hc = MIN_PWM + d.mass * G / 4 / kTavg;
    overCap += hc + 60 > PILOT_MAX;
    highHover += hc > MIN_PWM + 0.6f * (ESC_FULL - MIN_PWM);
  }
  printf("\n7 lb: %d of %d drones need more than the 70 %% slider cap (%.0f counts) to lift off;\n"
         "      %d hover above 60 %% throttle (little headroom left for corrections).\n", overCap, N, PILOT_MAX, highHover);

  // Gain sweep on the heavy set (new zone): look for a starting point that holds level
  // without wobbling. ki = 0.8 kp.
  printf("\n7 lb gain sweep (new zone, ki = 0.8 x kp): snowball %% / lean p95 / wobble p95 deg/s\n        ");
  const float kds[] = {0.35f, 0.6f, 1.0f, 1.5f, 2.0f};
  for (float kd : kds) printf("   kd %-4.2f          ", kd);
  printf("\n");
  for (float kp : {1.6f, 2.5f, 3.5f, 5.0f, 7.0f}) {
    printf("kp %-4.1f ", kp);
    for (float kd : kds) {
      Settings s = {"", {kp, 0.8f * kp, kd, 0.0f}, newSt};
      Summary r = run(heavy, s, 1000);
      printf("  %3d%% %4.1f %5.1f   ", r.div * 100 / N, r.leanP95, r.rateRmsP95);
    }
    printf("\n");
  }

  // ---- The real frame: F450 + 1045 props at ~3.2 kg, by thrust-to-weight ----
  // 2212 920-1000 KV + 1045: ~0.85 kg max thrust per motor on 3S, ~1.15 kg on 4S
  // -> at 3.2 kg, thrust-to-weight ~1.05 (3S) to ~1.45 (4S). Builders aim for >= 2.
  printf("\n== F450 (159 mm motor-to-axis), 1045 props, 3.0-3.4 kg, 200 drones per row ==\n");
  printf("thrust/wt  hover thr | gains 1.6/1/.35        | gains 3.5/2.8/1.0      | gains 5/4/1.5\n");
  printf("                     | snowball  lean p95     | snowball  lean p95     | snowball  lean p95\n");
  for (float tw : {1.1f, 1.3f, 1.5f, 1.8f, 2.2f, 2.8f}) {
    std::vector<Drone> f; Rng fr(77);
    for (int i = 0; i < 200; i++) f.push_back(makeF450(fr, tw));
    printf("   %.1f      %4.0f %%   |", tw, sqrtf(1 / tw) * 100);
    for (auto g : {fm::PIDGains{1.6f, 1.0f, 0.35f, 0}, fm::PIDGains{3.5f, 2.8f, 1.0f, 0}, fm::PIDGains{5.0f, 4.0f, 1.5f, 0}}) {
      Settings s = {"", g, newSt}; Summary r = run(f, s, 3000);
      printf("  %3d %%   %5.1f deg     |", r.div * 100 / (int)f.size(), r.leanP95);
    }
    printf("\n");
  }

  // Best gains depend on thrust-to-weight: more thrust per count = the same gains act
  // stiffer. Sweep per T/W (ki = 0.8 kp), mark the most robust combo.
  printf("\nF450 gain sweep per thrust-to-weight (200 drones each): snowball %% / lean p95 deg / wobble p95 deg/s\n");
  const float fkp[] = {1.0f, 1.6f, 2.5f, 3.5f}, fkd[] = {0.35f, 0.6f, 1.0f, 1.5f};
  for (float tw : {1.3f, 1.5f, 1.8f, 2.2f}) {
    std::vector<Drone> f; Rng fr(77);
    for (int i = 0; i < 200; i++) f.push_back(makeF450(fr, tw));
    printf("T/W %.1f (hover ~%.0f %%)\n        ", tw, sqrtf(1 / tw) * 100);
    for (float kd : fkd) printf("    kd %-4.2f        ", kd);
    printf("\n");
    float bestScore = 1e9, bkp = 0, bkd = 0;
    for (float kp : fkp) {
      printf("kp %-4.1f ", kp);
      for (float kd : fkd) {
        Settings s = {"", {kp, 0.8f * kp, kd, 0.0f}, newSt};
        Summary r = run(f, s, 3000);
        printf("  %3d%% %4.1f %5.1f  ", r.div * 100 / (int)f.size(), r.leanP95, r.rateRmsP95);
        float score = r.div * 10.0f + r.leanP95 + 0.2f * r.rateRmsP95;
        if (score < bestScore) { bestScore = score; bkp = kp; bkd = kd; }
      }
      printf("\n");
    }
    printf("  -> best here: kp %.1f ki %.1f kd %.2f\n", bkp, 0.8f * bkp, bkd);
  }

  }   // !only5

  // ---- 5 lb (the likely weight): 2.1-2.4 kg, 3S (T/W ~1.5) and 4S (T/W ~2.0) ----
  // Motor response is the biggest unknown, so every row is run with quick (30-50 ms) and
  // slow (60-90 ms) motors; gains that hold in both are the ones to trust.
  printf("\n== F450, 5 lb (2.1-2.4 kg), 1045 props: snowball %% / lean p95 deg / wobble p95 deg/s, ki = 0.8 kp ==\n");
  struct Case { const char *name; float tw, tauLo, tauHi; };
  Case cases[] = {{"3S (T/W 1.5), quick motors", 1.5f, 0.03f, 0.05f}, {"3S (T/W 1.5), slow motors", 1.5f, 0.06f, 0.09f},
                  {"4S (T/W 2.0), quick motors", 2.0f, 0.03f, 0.05f}, {"4S (T/W 2.0), slow motors", 2.0f, 0.06f, 0.09f}};
  const float k5p[] = {1.6f, 2.0f, 2.5f, 3.0f}, k5d[] = {0.35f, 0.45f, 0.6f, 0.8f};
  for (auto &cs : cases) {
    std::vector<Drone> f; Rng fr(55);
    for (int i = 0; i < 200; i++) f.push_back(makeF450(fr, cs.tw, 2.1f, 2.4f, cs.tauLo, cs.tauHi));
    printf("%s\n        ", cs.name);
    for (float kd : k5d) printf("    kd %-4.2f        ", kd);
    printf("\n");
    for (float kp : k5p) {
      printf("kp %-4.1f ", kp);
      for (float kd : k5d) {
        Settings s = {"", {kp, 0.8f * kp, kd, 0.0f}, newSt};
        Summary r = run(f, s, 4000);
        printf("  %3d%% %4.1f %5.1f  ", r.div * 100 / (int)f.size(), r.leanP95, r.rateRmsP95);
      }
      printf("\n");
    }
  }

  if (only5) return 0;
  // The worst heavy drone for the old settings, tilt every 2 s
  int worst = 0; float wl = -1;
  for (int i = 0; i < N; i++) { Result r = fly(heavy[i], cfg[0], 1000 + i); if (r.leanLast10 > wl) { wl = r.leanLast10; worst = i; } }
  const Drone &d = heavy[worst];
  printf("\nWorst 7 lb drone for the old settings (#%d: %.2f kg, arm %.2f m, payload offset %.1f / %.1f cm, hover %.0f %%):\n",
         worst, d.mass, d.l, d.cgRoll / (d.mass * G) * 100, d.cgPitch / (d.mass * G) * 100,
         (d.hoverCmd - MIN_PWM) / (ESC_FULL - MIN_PWM) * 100);
  printf("  tilt (deg) at t = 0, 2, 4 ... 30 s\n");
  Settings show[] = {cfg[0], cfg[1], cfg[3], {"NEW zone, gains 3.5/2.8/1.0", {3.5f, 2.8f, 1.0f, 0.0f}, newSt}};
  for (auto &s : show) {
    Result r = fly(d, s, 1000 + worst);
    printf("  %-44s", s.name);
    for (size_t i = 0; i < r.trace.size(); i += 2) printf("%4.0f", r.trace[i]);
    printf("%s\n", r.failsafe ? "  -> FAILSAFE" : "");
  }
  return 0;
}
