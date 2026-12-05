#pragma once
// Pure control math: no Arduino / FreeRTOS dependencies, so it can be unit-tested
// on a PC (see test/flight_math_test.cpp).
#include <math.h>

namespace fm {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline float wrap180(float a) {
  while (a > 180.0f)  a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Move `cur` toward `target` by at most `step`.
inline float approach(float cur, float target, float step) {
  if (cur < target) return (cur + step > target) ? target : cur + step;
  return (cur - step < target) ? target : cur - step;
}

// ---------------- Quaternion -> Euler (degrees, ZYX / aerospace order) ----------------
// roll  = rotation about sensor X, pitch = about sensor Y, yaw = about sensor Z.
inline void quatToEuler(float qr, float qi, float qj, float qk,
                        float &roll, float &pitch, float &yaw) {
  const float R2D = 57.2957795f;
  float sqr = qr * qr, sqi = qi * qi, sqj = qj * qj, sqk = qk * qk;
  float n = sqr + sqi + sqj + sqk;
  if (n < 1e-6f) n = 1.0f;
  roll  = atan2f(2.0f * (qj * qk + qi * qr), sqr - sqi - sqj + sqk) * R2D;
  // asin() of a value even slightly outside [-1, 1] is NaN, and NaN in the PID
  // turns into garbage motor commands. Clamp the argument.
  pitch = asinf(clampf(2.0f * (qr * qj - qi * qk) / n, -1.0f, 1.0f)) * R2D;
  yaw   = atan2f(2.0f * (qi * qj + qk * qr), sqr + sqi - sqj - sqk) * R2D;
}

// ---------------- PID ----------------
// dLpfHz: low-pass cutoff for the measured rate used by the D term (0 = off). Motor/prop
// vibration shows up as gyro noise, and the D term turns that straight into motor
// twitching; a 30-60 Hz cutoff usually removes it without adding much lag.
struct PIDGains { float kp, ki, kd, dLpfHz; };

struct PIDState {
  float integral;   // accumulated error, deg*s
  float iLimit;     // max |I term|, in output units (PWM counts)
  float outLimit;   // max |output|, in output units (PWM counts)
  float iZone;      // only integrate while |error| < iZone degrees (0 = always)
  float iRelax;     // only integrate while |rate| < iRelax deg/s (0 = always)
  float dRate;      // filtered rate for the D term (internal)
};

// Angle-mode PID with derivative on the measured rate (no derivative kick).
// `integrate` should be false on the ground / while disarmed.
// Anti-windup, two parts:
//  - integration zone: the I term is for small steady offsets (CG, mounting), so it only
//    integrates while |error| < iZone. Before, it piled up during every large recovery
//    (a gust, a hard tilt) and then overshot past level.
//  - saturation: it never grows in a direction that pushes an output already at its
//    limit further into the limit.
//  - relax: no integration while the axis is rotating fast (|rate| >= iRelax). Being
//    moved around by hand (or a sharp manoeuvre) otherwise winds the I term up, and
//    once the frame is back on a level surface the error is 0, so nothing unwinds it:
//    the motors stay unbalanced until the next arm.
// The zone and relax only stop the I term GROWING. Shrinking it (error pushing it back
// toward zero) is always allowed: otherwise an I term that itself tilts the drone past
// the zone freezes, and the drone settles into a permanent lean where P just balances
// the stuck I term (sim: 36 us of I at takeoff -> stuck at 25 deg).
inline float pidUpdate(float error, float measuredRate, float dt, bool integrate,
                       const PIDGains &g, PIDState &s) {
  if (g.dLpfHz > 0.0f) {
    float rc = 1.0f / (6.2831853f * g.dLpfHz);
    s.dRate += (measuredRate - s.dRate) * (dt / (rc + dt));
  } else {
    s.dRate = measuredRate;
  }
  float pd = g.kp * error - g.kd * s.dRate;
  bool unwinding = (s.integral > 0.0f && error < 0.0f) || (s.integral < 0.0f && error > 0.0f);
  bool growOk = (s.iZone <= 0.0f || fabsf(error) < s.iZone) &&
                (s.iRelax <= 0.0f || fabsf(measuredRate) < s.iRelax);
  if (integrate && g.ki > 0.0f && (unwinding || growOk)) {
    float iMax = s.iLimit / g.ki;
    float next = clampf(s.integral + error * dt, -iMax, iMax);
    float outNext = pd + g.ki * next;
    bool saturated = fabsf(outNext) > s.outLimit;
    bool unwinding = (error > 0.0f) != (outNext > 0.0f);
    if (!saturated || unwinding) s.integral = next;
  }
  return clampf(pd + g.ki * s.integral, -s.outLimit, s.outLimit);
}

// ---------------- Quad-X mixer ----------------
// Motor order everywhere: 0=FL, 1=FR, 2=RL, 3=RR  (PHYSICAL positions on the frame).
// Sign convention for the inputs (body frame):
//   roll  > 0 : torque that lowers the RIGHT side
//   pitch > 0 : torque that raises the NOSE
//   yaw   > 0 : torque that turns the nose RIGHT (clockwise seen from above)
// flPropCw: true if the front-left and rear-right props spin clockwise seen from above.
enum { M_FL = 0, M_FR = 1, M_RL = 2, M_RR = 3 };

struct Mix { float m[4]; };

inline Mix mixQuadX(float throttle, float roll, float pitch, float yaw,
                    bool flPropCw, float lo, float hi) {
  // A prop's reaction torque opposes its spin, so to yaw clockwise you speed up
  // the counter-clockwise props.
  float y = flPropCw ? yaw : -yaw;
  float c[4];
  c[M_FL] =  roll + pitch - y;
  c[M_FR] = -roll + pitch + y;
  c[M_RL] =  roll - pitch + y;
  c[M_RR] = -roll - pitch - y;

  Mix o;
  if (!isfinite(throttle) || !isfinite(roll) || !isfinite(pitch) || !isfinite(yaw)) {
    for (int i = 0; i < 4; i++) o.m[i] = lo;
    return o;
  }

  // Desaturation: keep the motor-to-motor DIFFERENCES (that is what holds attitude)
  // and give up collective throttle instead. Plain per-motor clamping silently
  // throws attitude authority away when a motor hits a limit.
  float cmax = c[0], cmin = c[0];
  for (int i = 1; i < 4; i++) { cmax = fmaxf(cmax, c[i]); cmin = fminf(cmin, c[i]); }
  float span = cmax - cmin, range = hi - lo;
  if (span > range && span > 0.0f) {
    float k = range / span;
    for (int i = 0; i < 4; i++) c[i] *= k;
    cmax *= k; cmin *= k;
  }
  float t = throttle;
  if (t + cmax > hi) t = hi - cmax;
  if (t + cmin < lo) t = lo - cmin;
  for (int i = 0; i < 4; i++) o.m[i] = clampf(t + c[i], lo, hi);
  return o;
}

// ---------------- Pilot link failsafe ----------------
// Web throttle: the page re-sends the throttle every 100 ms. When that stops for
// timeoutMs: hold the last throttle for holdMs (brief Wi-Fi hiccup), then lower it by
// descentPerS (0..1 per second), and ask for a disarm once it has sat at 0 for disarmMs.
// When the link comes back, the pilot's value is used again (the caller slews it).
enum { LINK_OK = 0, LINK_HOLD = 1, LINK_DESCEND = 2 };
struct LinkFailsafe {
  float throttle;      // throttle used while lost
  float zeroForMs;     // how long it has been at 0
  int state;           // LINK_OK / LINK_HOLD / LINK_DESCEND
};
struct LinkConfig { float timeoutMs, holdMs, descentPerS, disarmMs; };

// Returns the throttle (0..1) to use. `ageMs` = time since the last pilot update.
inline float linkFailsafe(float pilot, float ageMs, float dt, const LinkConfig &c,
                          LinkFailsafe &f, bool &disarm) {
  disarm = false;
  if (ageMs <= c.timeoutMs) { f.state = LINK_OK; f.zeroForMs = 0.0f; return pilot; }
  if (f.state == LINK_OK) { f.throttle = pilot; f.zeroForMs = 0.0f; }
  if (ageMs > c.timeoutMs + c.holdMs) {
    f.state = LINK_DESCEND;
    f.throttle = fmaxf(0.0f, f.throttle - c.descentPerS * dt);
  } else {
    f.state = LINK_HOLD;
  }
  if (f.throttle <= 0.0f) {
    f.zeroForMs += dt * 1000.0f;
    if (f.zeroForMs > c.disarmMs) disarm = true;
  }
  return f.throttle;
}

}  // namespace fm
