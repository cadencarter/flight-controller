# Pre-flight bench check (PROPS OFF)

The mixer and IMU mapping depend on how the board, IMU and motors are physically
wired. Three sources in the old code disagreed about which pin drives which motor,
so verify all of this before flying. It takes about 5 minutes over serial (115200).

1. **Motor positions:** run `motor fl`, `motor fr`, `motor rl`, `motor rr`.
   Each must spin the front-left, front-right, rear-left and rear-right motor
   respectively. If not, swap the `FL_M / FR_M / RL_M / RR_M` pin numbers.
2. **Prop direction:** while a motor spins, note its direction (seen from above).
   Front-left and rear-right should match each other, and the other two the
   opposite. Set `FL_PROP_CW` (only matters once yaw correction is enabled).
3. **IMU axes:** run `imu` repeatedly while tilting the frame by hand.
   - Right side down → `roll` goes **positive**.
   - Nose up → `pitch` goes **positive**.
   - Wrong angle moves → `IMU_SWAP_ROLL_PITCH 1`. Right angle, wrong sign → flip
     `IMU_ROLL_SIGN` / `IMU_PITCH_SIGN`.
4. **Mixer direction:** still with `imu`, the `mixer` line must show the motors on
   the **low** side with the **higher** numbers (it's pushing that side back up).
   If the high side gets more, stop: something in steps 1–3 is wrong.
5. **Level trim:** set the frame on a level surface and run `level`. Paste the
   printed `ROLL_TRIM` / `PITCH_TRIM` into the sketch.
6. **Arm test:** `esc arm` should refuse if the IMU isn't reporting or the frame is
   tilted more than 20°. Once armed, holding it past 75° for a quarter second must
   disarm, and the page shows why ("Disarmed: tilted past 75 deg ...").

First flights: tether the drone and keep it low. The default gains (kp 2.5, ki 2.0,
kd 0.6) are the sim's starting point for this F450 with 2212 920KV motors and 1045 props
at ~5 lb (`test/flight_sim.cpp`, `./flight_sim 920kv`). On 3S keep the all-up weight at
~5 lb or less. Tune live in the web page's **Dev mode**, one value at a time:

- leans and drifts slowly, or recovers lazily → raise kp (up to ~2.8; ki = 0.8 × kp)
- rocks or overshoots after a correction → raise kd a little (keep it at ~0.6 or less
  on 10" props: higher makes the frame shake)
- fast shaking → lower kp, then kd

Then **Level now** and **Save to flash**. If gains were saved to flash before, they still
override these defaults: press **Restore defaults** in dev mode first.

The throttle slider's 100 % is full power by default; `throttle limit N` caps it lower
for light test rigs.
