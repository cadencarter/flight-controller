// Host-side tests for src/flight_controller_threaded/flight_math.h
//   g++ -std=c++17 -O2 -I src/flight_controller_threaded test/flight_math_test.cpp -o /tmp/fmt && /tmp/fmt
//
// 1. Unit checks: quaternion->Euler, mixer torque directions, desaturation, PID.
// 2. Closed-loop sim of a generic ~600 g quad (rigid body + motor lag + sensor delay),
//    run with the ORIGINAL mixer and the fixed one. Airframe numbers are guesses, so
//    this only shows qualitative behaviour (does each axis get corrected at all).
#include <cstdio>
#include <cstdint>
#include <cmath>
#include <deque>
#include "flight_math.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("FAIL: " __VA_ARGS__); printf("\n"); } } while (0)

// Body torques from 4 motor commands (FL, FR, RL, RR), FL prop clockwise.
// roll + = right side down, pitch + = nose up, yaw + = nose right.
static void torques(const float m[4], float &r, float &p, float &y) {
  r = (m[fm::M_FL] + m[fm::M_RL]) - (m[fm::M_FR] + m[fm::M_RR]);
  p = (m[fm::M_FL] + m[fm::M_FR]) - (m[fm::M_RL] + m[fm::M_RR]);
  y = (m[fm::M_FR] + m[fm::M_RL]) - (m[fm::M_FL] + m[fm::M_RR]);   // CCW props push nose right
}

static void unitTests() {
  // --- quatToEuler: 10 deg about X, 10 deg about Y, identity, and an out-of-range quaternion
  float r, p, y;
  float h = 10.0f * (float)M_PI / 360.0f;
  fm::quatToEuler(cosf(h), sinf(h), 0, 0, r, p, y);
  CHECK(fabsf(r - 10) < 0.01f && fabsf(p) < 0.01f, "quat X: roll %.3f pitch %.3f", r, p);
  fm::quatToEuler(cosf(h), 0, sinf(h), 0, r, p, y);
  CHECK(fabsf(p - 10) < 0.01f && fabsf(r) < 0.01f, "quat Y: roll %.3f pitch %.3f", r, p);
  fm::quatToEuler(0.7072f, 0, 0.7072f, 0, r, p, y);   // |q| slightly > 1, gimbal edge
  CHECK(std::isfinite(p), "quat clamp: pitch is NaN");

  // --- mixer: each axis command must produce torque on THAT axis only
  const char *axis[3] = {"roll", "pitch", "yaw"};
  for (int a = 0; a < 3; a++) {
    float in[3] = {0, 0, 0}; in[a] = 50;
    fm::Mix mx = fm::mixQuadX(1500, in[0], in[1], in[2], true, 1178, 2512);
    float t[3]; torques(mx.m, t[0], t[1], t[2]);
    for (int b = 0; b < 3; b++) {
      if (a == b) CHECK(t[b] > 0, "mixer %s cmd gives %s torque %.1f (want >0)", axis[a], axis[b], t[b]);
      else        CHECK(fabsf(t[b]) < 1e-3f, "mixer %s cmd leaks into %s (%.1f)", axis[a], axis[b], t[b]);
    }
  }

  // --- desaturation: near idle, the roll differential must survive (old code clipped it away)
  fm::Mix lo = fm::mixQuadX(1190, 100, 0, 0, true, 1178, 2512);
  float tr, tp, ty; torques(lo.m, tr, tp, ty);
  CHECK(fabsf(tr - 400) < 1, "desat low: roll torque %.1f, want 400", tr);
  for (int i = 0; i < 4; i++) CHECK(lo.m[i] >= 1178 && lo.m[i] <= 2512, "desat low: motor %d out of range", i);
  fm::Mix nan = fm::mixQuadX(1500, NAN, 0, 0, true, 1178, 2512);
  for (int i = 0; i < 4; i++) CHECK(nan.m[i] == 1178, "NaN input must give idle");

  // --- PID: I term is bounded by iLimit; no integration when told not to
  fm::PIDGains g = {1, 0.5f, 0};
  fm::PIDState s = {0, 60, 250};
  for (int i = 0; i < 100000; i++) fm::pidUpdate(10, 0, 0.005f, true, g, s);
  CHECK(fabsf(g.ki * s.integral - 60) < 0.01f, "I term %.2f, want 60", g.ki * s.integral);
  fm::PIDState s2 = {0, 60, 250};
  fm::pidUpdate(10, 0, 0.005f, false, g, s2);
  CHECK(s2.integral == 0, "integrated while integrate=false");
  // saturation guard: kp alone pins the output at +250; the integral must not grow
  fm::PIDGains hot = {50, 0.5f, 0};
  fm::PIDState s3 = {0, 60, 250};
  for (int i = 0; i < 1000; i++) fm::pidUpdate(10, 0, 0.005f, true, hot, s3);
  CHECK(s3.integral == 0, "integrated into saturation (%.2f)", s3.integral);
  // ...but it may unwind (error opposite to the saturated output)
  s3.integral = 20; fm::pidUpdate(-1, -400, 0.005f, true, hot, s3);   // D pins output high, error negative
  CHECK(s3.integral < 20, "could not unwind while saturated");
  // relax: no integration while the axis rotates faster than iRelax
  fm::PIDState s5 = {0, 60, 250, 10, 30};
  for (int i = 0; i < 200; i++) fm::pidUpdate(5, 45, 0.005f, true, g, s5);
  CHECK(s5.integral == 0, "integrated while rotating faster than iRelax");
  for (int i = 0; i < 200; i++) fm::pidUpdate(5, 10, 0.005f, true, g, s5);
  CHECK(s5.integral > 0, "did not integrate while rotating slowly");
  // integration zone: no GROWTH while |error| >= iZone ...
  fm::PIDState s4 = {0, 60, 250, 10};
  for (int i = 0; i < 200; i++) fm::pidUpdate(30, 0, 0.005f, true, g, s4);
  CHECK(s4.integral == 0, "integrated outside the I zone");
  // ... but an existing I term may always shrink, even outside the zone / while rotating fast
  fm::PIDState s6 = {40, 60, 250, 10, 30};
  fm::pidUpdate(-25, 60, 0.005f, true, g, s6);
  CHECK(s6.integral < 40, "I term could not unwind outside the zone");
  for (int i = 0; i < 200; i++) fm::pidUpdate(5, 0, 0.005f, true, g, s4);
  CHECK(s4.integral > 0, "did not integrate inside the I zone");
}

// ---------------- closed-loop sim ----------------
struct Sim {
  // Generic ~600 g X quad. Thrust linear in counts above 1138; hover ~1475.
  const float kT = 1.47f / (1475 - 1138);  // N per count per motor
  const float l = 0.08f;                    // m, motor to roll/pitch axis
  const float kQ = 0.012f;                  // N*m per N of thrust (prop drag)
  const float I = 0.004f, Iz = 0.007f;      // kg m^2
  const float tau = 0.03f;                  // s, motor time constant
  const float distRoll = 0.01f, distPitch = 0.01f;   // N*m: CG offset
  float ang[3] = {0, 0, 0}, rate[3] = {0, 0, 0};      // rad, rad/s (roll, pitch, yaw)
  float thrust[4] = {0, 0, 0, 0};

  void step(const int cmd[4], float dt) {
    for (int i = 0; i < 4; i++) {
      float tgt = (cmd[i] - 1138) * kT;
      thrust[i] += (tgt - thrust[i]) * (dt / tau);
    }
    float r, p, y; torques(thrust, r, p, y);
    float acc[3] = {(r * l + distRoll) / I, (p * l + distPitch) / I, y * kQ / Iz};
    for (int a = 0; a < 3; a++) { rate[a] += acc[a] * dt; ang[a] += rate[a] * dt; }
  }
};

static void runSim(bool fixedMixer) {
  const float R2D = 57.2957795f, dt = 0.005f;
  Sim sim;
  sim.ang[0] = 10 / R2D; sim.ang[1] = -10 / R2D;     // start 10 deg off on both axes
  fm::PIDGains gR = {1.6f, fixedMixer ? 1.0f : 0.02f, 0.35f}, gP = gR;
  fm::PIDState sR = {0, 60, 250}, sP = {0, 60, 250};
  float oldIntR = 0, oldIntP = 0;
  std::deque<float> delay;                            // ~10 ms sensor latency
  float maxAbs[2] = {0, 0};
  bool tipped = false;
  for (int k = 0; k < 600; k++) {                     // 3 s
    float meas[4] = {sim.ang[0] * R2D, sim.ang[1] * R2D, sim.rate[0] * R2D, sim.rate[1] * R2D};
    for (float v : meas) delay.push_back(v);
    if (delay.size() > 8) for (int i = 0; i < 4; i++) delay.pop_front();
    float roll = delay[0], pitch = delay[1], rr = delay[2], pr = delay[3];
    int cmd[4];
    if (fixedMixer) {
      float ro = fm::pidUpdate(-roll, rr, dt, true, gR, sR);
      float po = fm::pidUpdate(-pitch, pr, dt, true, gP, sP);
      fm::Mix m = fm::mixQuadX(1475, ro, po, 0, true, 1178, 2512);
      for (int i = 0; i < 4; i++) cmd[i] = (int)m.m[i];
    } else {
      // The original code, verbatim in behaviour (incl. the clamp-then-add integral).
      auto oldPid = [&](float e, float rate, float &integ, fm::PIDGains &g) {
        integ = e * dt + fm::clampf(integ, -25, 25);
        integ = fm::clampf(integ, -75, 75);
        return fm::clampf(g.kp * e + g.ki * integ - g.kd * rate, -250, 250);
      };
      float ro = oldPid(-roll, rr, oldIntR, gR), po = oldPid(-pitch, pr, oldIntP, gP);
      float T = 1475;
      float fl = T - po + ro, fr = T + po + ro, rl = T + po - ro, rrm = T - po - ro;
      // Pin names taken at face value (fl variable = front-left motor).
      cmd[fm::M_FL] = (int)fm::clampf(fl, 1138, 2512); cmd[fm::M_FR] = (int)fm::clampf(fr, 1138, 2512);
      cmd[fm::M_RL] = (int)fm::clampf(rl, 1138, 2512); cmd[fm::M_RR] = (int)fm::clampf(rrm, 1138, 2512);
    }
    sim.step(cmd, dt);
    if (k > 300) for (int a = 0; a < 2; a++) maxAbs[a] = fmaxf(maxAbs[a], fabsf(sim.ang[a] * R2D));
    if (fabsf(sim.ang[0]) > 1.2f || fabsf(sim.ang[1]) > 1.2f) { tipped = true; break; }
  }
  printf("%-14s roll %+8.2f deg  pitch %+8.2f deg  yaw rate %+8.1f deg/s  %s\n",
         fixedMixer ? "fixed mixer:" : "original code:", sim.ang[0] * R2D, sim.ang[1] * R2D,
         sim.rate[2] * R2D, tipped ? "(FLIPPED)" : "");
  if (fixedMixer) {
    CHECK(!tipped && fabsf(sim.ang[0] * R2D) < 1.0f && fabsf(sim.ang[1] * R2D) < 1.0f,
          "fixed mixer did not converge to within 1 deg (peak in last 1.5 s: roll %.2f pitch %.2f)", maxAbs[0], maxAbs[1]);
  }
}

// ---------------- robustness scenarios ----------------
// The previous pidUpdate (no anti-windup, no D filter), for comparison.
static float oldPidUpdate(float error, float rate, float dt, const fm::PIDGains &g, fm::PIDState &s) {
  if (g.ki > 0.0f) {
    s.integral += error * dt;
    float iMax = s.iLimit / g.ki;
    s.integral = fm::clampf(s.integral, -iMax, iMax);
  }
  return fm::clampf(g.kp * error + g.ki * s.integral - g.kd * rate, -s.outLimit, s.outLimit);
}

struct Opts {
  float tilt0 = 0;          // deg, initial roll
  float gyroNoise = 0;      // deg/s RMS added to the measured rates
  float yawDist = 0;        // N*m constant yaw torque (motor/prop mismatch)
  bool oldPid = false;
  float dLpfHz = 0;
  float yawKd = 0;          // 0 = yaw correction off
  float secs = 4;
};
struct Result { float overshoot, finalRoll, jitter, yawRate; bool tipped; };

static Result flight(const Opts &o) {
  const float R2D = 57.2957795f, dt = 0.005f;
  Sim sim;
  sim.ang[0] = o.tilt0 / R2D;
  fm::PIDGains g = {1.6f, 1.0f, 0.35f, o.dLpfHz}, gy = {0, 0, o.yawKd, 0};
  fm::PIDState sR = {0, 60, 250, o.oldPid ? 0.0f : 10.0f}, sP = sR, sY = {0, 50, 120, 0};
  uint32_t seed = 12345;
  auto gauss = [&]() {   // Box-Muller on a small LCG: deterministic noise
    auto u = [&]() { seed = seed * 1664525u + 1013904223u; return ((seed >> 8) + 0.5f) / 16777216.0f; };
    return sqrtf(-2.0f * logf(u())) * cosf(6.2831853f * u());
  };
  Result r = {0, 0, 0, 0, false};
  double sumSq = 0; float prevCmd = NAN; int n = 0;
  for (int k = 0; k < (int)(o.secs / dt); k++) {
    float roll = sim.ang[0] * R2D, pitch = sim.ang[1] * R2D;
    float rr = sim.rate[0] * R2D + o.gyroNoise * gauss(), pr = sim.rate[1] * R2D + o.gyroNoise * gauss();
    float yr = sim.rate[2] * R2D + o.gyroNoise * gauss();
    float ro = o.oldPid ? oldPidUpdate(-roll, rr, dt, g, sR) : fm::pidUpdate(-roll, rr, dt, true, g, sR);
    float po = o.oldPid ? oldPidUpdate(-pitch, pr, dt, g, sP) : fm::pidUpdate(-pitch, pr, dt, true, g, sP);
    float yo = o.yawKd > 0 ? fm::pidUpdate(0, yr, dt, false, gy, sY) : 0;
    fm::Mix m = fm::mixQuadX(1475, ro, po, yo, true, 1178, 2512);
    int cmd[4]; for (int i = 0; i < 4; i++) cmd[i] = (int)m.m[i];
    if (!std::isnan(prevCmd)) { sumSq += (cmd[0] - prevCmd) * (cmd[0] - prevCmd); n++; }
    prevCmd = cmd[0];
    sim.step(cmd, dt);
    sim.rate[2] += o.yawDist / sim.Iz * dt;
    if (o.tilt0 > 0) r.overshoot = fmaxf(r.overshoot, -sim.ang[0] * R2D);   // past level, other side
    if (fabsf(sim.ang[0]) > 1.2f || fabsf(sim.ang[1]) > 1.2f) { r.tipped = true; break; }
  }
  r.finalRoll = sim.ang[0] * R2D;
  r.jitter = n ? sqrtf(sumSq / n) : 0;   // RMS step-to-step change of one motor command
  r.yawRate = sim.rate[2] * R2D;
  return r;
}

static void robustness() {
  printf("\nRobustness scenarios (same airframe model):\n");
  // 1) Big upset that saturates the controller: windup -> overshoot past level.
  Opts a; a.tilt0 = 45; a.oldPid = true;  Result oldR = flight(a);
  a.oldPid = false;                        Result newR = flight(a);
  printf("  45 deg upset    overshoot past level: old %.2f deg, new %.2f deg; final roll new %.2f\n",
         oldR.overshoot, newR.overshoot, newR.finalRoll);
  CHECK(!newR.tipped && fabsf(newR.finalRoll) < 1.0f, "45 deg upset did not settle (%.2f)", newR.finalRoll);
  CHECK(newR.overshoot < oldR.overshoot * 0.5f, "anti-windup did not reduce overshoot");

  // 2) Gyro noise from vibration: D term turns it into motor twitching.
  Opts b; b.gyroNoise = 30; b.tilt0 = 5;
  Result raw = flight(b); b.dLpfHz = 40; Result filt = flight(b);
  printf("  30 deg/s gyro noise  motor jitter RMS: no filter %.1f counts, 40 Hz D filter %.1f counts; final roll %.2f / %.2f\n",
         raw.jitter, filt.jitter, raw.finalRoll, filt.finalRoll);
  CHECK(!filt.tipped && fabsf(filt.finalRoll) < 1.5f, "D filter run did not settle (%.2f)", filt.finalRoll);
  CHECK(filt.jitter < raw.jitter * 0.7f, "D filter did not reduce jitter enough");

  // 3) Motor/prop torque mismatch: with no yaw control the drone keeps spinning up.
  Opts c; c.yawDist = 0.004f; c.secs = 6;
  Result spin = flight(c); c.yawKd = 0.5f; Result damped = flight(c);
  printf("  yaw torque mismatch  yaw rate after 6 s: no yaw control %.0f deg/s, yaw damping kd 0.5 %.0f deg/s\n",
         spin.yawRate, damped.yawRate);
  CHECK(fabsf(damped.yawRate) < fabsf(spin.yawRate) * 0.2f, "yaw damping did not hold the spin down");
  CHECK(!damped.tipped && fabsf(damped.finalRoll) < 1.0f, "yaw damping upset roll (%.2f)", damped.finalRoll);
}

// Board armed on the bench and moved around by hand, then put back level. The angle
// follows a scripted handling sequence (no physics); prints the I term left over.
static void benchHandling() {
  const float dt = 0.005f, C2US = 1000000.0f / 250 / 4096;
  // segments: {target angle deg, seconds to get there, seconds held there}
  struct Seg { float to, move, hold; };
  const Seg segs[] = {{8, 0.3f, 0.4f}, {-6, 0.4f, 0.3f}, {5, 0.3f, 0.5f}, {-9, 0.5f, 0.2f},
                      {7, 0.4f, 0.4f}, {-4, 0.3f, 0.6f}, {9, 0.4f, 0.3f}, {0, 0.5f, 3.0f}};
  float leftover[2] = {0, 0};
  for (int relax = 0; relax <= 1; relax++) {
    fm::PIDGains g = {1.6f, 1.0f, 0.35f, 0};
    fm::PIDState st = {0, 60, 250, 10, relax ? 30.0f : 0.0f};
    float ang = 0, heldI = 0;
    for (int rep = 0; rep < 3; rep++)
      for (const Seg &sg : segs) {
        float rate = (sg.to - ang) / sg.move;
        for (float t = 0; t < sg.move; t += dt) { ang += rate * dt; fm::pidUpdate(-ang, rate, dt, true, g, st); }
        ang = sg.to;
        for (float t = 0; t < sg.hold; t += dt) fm::pidUpdate(-ang, 0, dt, true, g, st);
      }
    heldI = g.ki * st.integral * C2US;
    printf("  bench handling, then level   I term left: %+5.1f us  (%s)\n", heldI, relax ? "I relax 30 deg/s" : "no relax");
    leftover[relax] = fabsf(heldI);
  }
  // Holding the frame still at a tilt winds the I term exactly like a real offset in
  // flight would, so relax can only remove the part built up while moving.
  CHECK(leftover[1] <= leftover[0], "relax left more I term than no relax");
}

// Takeoff with a wound-up I term (left over from the bench): it must drain, not freeze.
static void preloadedTakeoff() {
  const float R2D = 57.2957795f, dt = 0.005f;
  Sim sim;
  fm::PIDGains g = {1.6f, 1.0f, 0.35f, 0};
  fm::PIDState sR = {37.0f / g.ki, 60, 250, 10, 30}, sP = {0, 60, 250, 10, 30};   // 37 counts = measured on the bench
  float peak = 0;
  for (int k = 0; k < 2400; k++) {                                                 // 12 s
    float ro = fm::pidUpdate(-sim.ang[0] * R2D, sim.rate[0] * R2D, dt, true, g, sR);
    float po = fm::pidUpdate(-sim.ang[1] * R2D, sim.rate[1] * R2D, dt, true, g, sP);
    fm::Mix m = fm::mixQuadX(1475, ro, po, 0, true, 1178, 2512);
    int cmd[4]; for (int i = 0; i < 4; i++) cmd[i] = (int)m.m[i];
    sim.step(cmd, dt);
    peak = fmaxf(peak, fabsf(sim.ang[0] * R2D));
  }
  printf("  takeoff with 37 counts of wound-up roll I   peak tilt %.1f deg, after 12 s roll %.2f deg, I %.1f counts\n",
         peak, sim.ang[0] * R2D, g.ki * sR.integral);
  CHECK(fabsf(sim.ang[0] * R2D) < 1.0f, "preloaded I term froze the drone at %.1f deg", sim.ang[0] * R2D);
}

// Web throttle link failsafe: 200 Hz loop, link drops with the drone at 40 %.
static void linkFailsafeTest() {
  const fm::LinkConfig c = {500, 1000, 0.05f, 3000};
  fm::LinkFailsafe f = {0, 0, fm::LINK_OK};
  const float dt = 0.005f;
  bool disarm = false;
  float out = 0, ageMs = 0, t = 0, disarmAt = -1, holdOut = -1, at2s = -1;
  // link OK: passes the pilot value through
  out = fm::linkFailsafe(0.4f, 100, dt, c, f, disarm);
  CHECK(out == 0.4f && f.state == fm::LINK_OK && !disarm, "link OK passes 40 %% through (%.2f)", out);
  // link lost at t = 0 (last message at t = 0)
  for (int i = 0; i < 20000 && disarmAt < 0; i++) {
    t = i * dt; ageMs = t * 1000;
    out = fm::linkFailsafe(0.9f /* stale pilot value must be ignored */, ageMs, dt, c, f, disarm);
    if (ageMs > 400 && ageMs < 500) CHECK(f.state == fm::LINK_OK, "still OK at %.0f ms", ageMs);
    if (ageMs > 1000 && ageMs < 1100) holdOut = out;
    if (fabsf(t - 2.5f) < dt / 2) at2s = out;
    if (disarm) disarmAt = t;
  }
  // the first lost step latches the throttle being sent when the link went (0.9 here
  // is what the pilot value read as at that moment, so that is what it holds)
  CHECK(fabsf(holdOut - 0.9f) < 1e-4f, "holds the last throttle for 1 s (%.3f)", holdOut);
  CHECK(at2s > 0.8f && at2s < 0.9f, "descending 5 %%/s after the hold (%.3f at 2.5 s)", at2s);
  float expect = 0.5f + 1.0f + 0.9f / 0.05f + 3.0f;   // timeout + hold + descent + idle wait
  CHECK(disarmAt > 0 && fabsf(disarmAt - expect) < 0.1f, "disarms after descending to 0 + 3 s (%.2f s, expect %.2f)", disarmAt, expect);
  // link back mid-descent: pilot value used again, state OK
  fm::LinkFailsafe g = {0, 0, fm::LINK_OK};
  for (int i = 0; i < 400; i++) fm::linkFailsafe(0.4f, i * 5.0f, dt, c, g, disarm);   // 2 s lost
  CHECK(g.state == fm::LINK_DESCEND, "descending after 2 s lost");
  out = fm::linkFailsafe(0.3f, 50, dt, c, g, disarm);
  CHECK(g.state == fm::LINK_OK && out == 0.3f && !disarm, "link back: pilot value again (%.2f)", out);
  printf("web throttle link failsafe: hold 1 s, descend 5 %%/s, disarm at %.2f s after a drop at 90 %%\n", disarmAt);
}

// Flight test: a steady imbalance (CG offset, one ESC stronger) made the drone lean one
// way and never correct. Same plant as Sim, roll only, starting level, 20 s.
static float imbalanceLean(float needCounts, const fm::PIDGains &g, fm::PIDState s) {
  const float R2D = 57.2957795f, dt = 0.005f, kT = 1.47f / (1475 - 1138), l = 0.08f, I = 0.004f, tau = 0.03f;
  float ang = 0, rate = 0, thrust[4] = {1.47f, 1.47f, 1.47f, 1.47f};
  std::deque<float> dl;
  for (int k = 0; k < 4000; k++) {
    dl.push_back(ang * R2D); dl.push_back(rate * R2D);
    if (dl.size() > 4) { dl.pop_front(); dl.pop_front(); }        // 10 ms sensor latency
    float out = fm::pidUpdate(-dl[0], dl[1], dt, true, g, s);
    fm::Mix m = fm::mixQuadX(1475, out, 0, 0, true, 1178, 2512);
    for (int i = 0; i < 4; i++) thrust[i] += ((m.m[i] - 1138) * kT - thrust[i]) * (dt / tau);
    float torque = ((thrust[0] + thrust[2]) - (thrust[1] + thrust[3])) * l;
    rate += (torque - needCounts * 4 * kT * l) / I * dt; ang += rate * dt;
    if (fabsf(ang * R2D) > 90) return 90;
  }
  return ang * R2D;
}
static void steadyImbalance() {
  const fm::PIDGains g = {1.6f, 1.0f, 0.35f, 0.0f};
  const fm::PIDState now = {0, 100, 250, 25, 0}, old = {0, 60, 250, 10, 30};   // firmware defaults: new / before
  printf("steady imbalance (counts needed -> lean after 20 s): ");
  for (float need : {10.0f, 25.0f, 40.0f}) {
    float a = imbalanceLean(need, g, now), b = imbalanceLean(need, g, old);
    printf("%.0f: %.1f deg (old zone %.1f)  ", need, a, b);
    CHECK(fabsf(a) < 1.0f, "imbalance of %.0f counts left a %.1f deg lean", need, a);
  }
  CHECK(fabsf(imbalanceLean(25, g, old)) > 5.0f, "old 10 deg zone no longer reproduces the stuck lean");
  printf("\n");
}

int main() {
  steadyImbalance();
  linkFailsafeTest();
  unitTests();
  preloadedTakeoff();
  robustness();
  benchHandling();
  printf("Closed-loop sim, 3 s, start at roll +10 / pitch -10 deg, CG offset disturbance:\n");
  runSim(false);
  runSim(true);
  printf(failures ? "\n%d FAILURE(S)\n" : "\nall checks passed\n", failures);
  return failures ? 1 : 0;
}
