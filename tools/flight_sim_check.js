// Checks that the browser sim (tools/flight_sim.html) agrees with the C++ reference
// (test/flight_sim.cpp) across the weight range. They use different random generators, so
// they are compared statistically, not bit for bit.
//
//   g++ -std=c++17 -O2 -I src/flight_controller_threaded -o flight_sim test/flight_sim.cpp
//   node tools/flight_sim_check.js ./flight_sim
const fs = require("fs"), path = require("path"), { execFileSync } = require("child_process");

const html = fs.readFileSync(path.join(__dirname, "flight_sim.html"), "utf8");
const src = html.slice(html.indexOf("// ==SIM=="), html.indexOf("// ==/SIM==")).replace(/^\/\/ ==SIM==.*$/m, "");
const SIM = new Function(src + "\nreturn SIM;")();

const bin = process.argv[2] || "./flight_sim";
let fails = 0;
for (const batt of ["3s", "4s"]) {
  const cpp = {};
  for (const line of execFileSync(bin, ["weights", batt], { encoding: "utf8" }).split("\n")) {
    const m = /^\s*([\d.]+) lb\s+([\d.]+)\s+(?:([\d.]+) %|-)\s+([\d.]+) %\s+(?:([\d.]+) %\s+([\d.]+) d\s+([\d.]+) d\/s|-\s+-)/.exec(line);
    if (m) cpp[m[1]] = { tw: +m[2], noLift: +m[4], snow: m[5] == null ? NaN : +m[5], lean: m[6] == null ? NaN : +m[6], wob: m[7] == null ? NaN : +m[7] };
  }
  console.log(`\n${batt.toUpperCase()}   weight | C++: can't lift / snowball / lean p95 / wobble | JS: same | ok?`);
  for (const key of Object.keys(cpp)) {
    const c = cpp[key];
    const j = SIM.evaluate({ lb: +key, batt, gains: { kp: 2.5, ki: 2.0, kd: 0.6, dLpfHz: 0 }, cgCm: 2.5, capPct: 100, n: 200 });
    // Same verdict band and close numbers. The 95th-percentile lean is only compared where
    // the flight is clean on both sides: once a few % of builds snowball, or the drone
    // shakes, p95 sits on the failing tail and jumps with small random differences, so there
    // the snowball rate and "shaking or not" are compared instead.
    const okLift = Math.abs(c.noLift - j.noLiftPct) <= 15;
    const bothDown = c.noLift >= 100 && j.noLiftPct >= 100;
    const okSnow = bothDown || Math.abs(c.snow - j.snowballPct) <= 10;
    const clean = c.snow < 3 && j.snowballPct < 3 && c.wob < 60 && j.wobbleP95 < 60;
    const okShake = bothDown || (c.wob > 60) === (j.wobbleP95 > 60) || Math.abs(c.wob - j.wobbleP95) < 30;
    const okLean = bothDown || !clean || (c.lean < 5 && j.leanP95 < 5) || Math.abs(c.lean - j.leanP95) <= Math.max(12, 0.3 * c.lean);
    const ok = okLift && okSnow && okLean && okShake;
    fails += !ok;
    const f = v => (isFinite(v) ? v.toFixed(0) : "-").padStart(4);
    console.log(`     ${key.padStart(5)} lb | ${f(c.noLift)} % ${f(c.snow)} % ${f(c.lean)}° ${f(c.wob)}°/s | ${f(j.noLiftPct)} % ${f(j.snowballPct)} % ${f(j.leanP95)}° ${f(j.wobbleP95)}°/s | ${ok ? "ok" : "MISMATCH"}`);
  }
}
console.log(fails ? `\n${fails} MISMATCH(ES)` : "\nbrowser sim agrees with the C++ reference");
process.exit(fails ? 1 : 0);
