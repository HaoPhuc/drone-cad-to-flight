# Changes — 6 Dec 2026, round 2: faster and no delay

Goal: remove the lag between pressing a key and the drone reacting, and fly at real-drone speeds.

## Why it felt delayed

1. **Slow target acceleration.** The target speed ramped at only 1.5 m/s², so reaching even 1 m/s took 0.7 s.
2. **Altitude and yaw were stepped references** (0.1 m or 2° every 0.08 s) feeding slow loops. Altitude lagged metres behind a fast climb: its D term only saw the measurement, so it braked against every commanded climb. Yaw lagged about 0.5 s, because its rate damper braked every commanded turn.
3. **`fly` did about 10 Python calls per tick** and redrew the status line 50 times a second.
4. **Motor saturation.** Pushing harder made a big yaw or tilt command drive two motors to 0 rpm. The drone lost thrust, tilted to 56–85° and drifted.
5. **Slow attitude loop** (about 5 rad/s bandwidth), so fast tilt changes overshot.

## What changed

**Keys are now rate commands** (`fly.m`, about 50 Hz loop, one keyboard read per tick, writes to the model only when a key changes):

| | Normal | Sport (hold Shift) |
|---|---|---|
| W/S, A/D | 15 m/s | 21 m/s |
| Up | 6 m/s | 8 m/s |
| Down | 6 m/s | 6 m/s |
| Q/E | 90 °/s | 120 °/s |

The horizontal and climb speeds match the DJI Mavic 3 (Normal 15 m/s / Sport 21 m/s, 6–8 m/s up, 6 m/s down). The status line shows `RT x1.00` (simulated seconds per real second). Measured at about 1.0, so the sim keeps up.

**Model** (`upgradeModel` stages F, H, G):
- `v_fwd_cmd` / `v_right_cmd` → `bodyToWorld` (rotates by the *target* heading) → acceleration limit 5 m/s² → position target, with smoothed acceleration feedforward.
- `vz_cmd` → acceleration limit 4 m/s² → `z_ref` integrator (starts at 1.3 m, never below 0), with climb-rate and acceleration feedforward.
- `yaw_rate_cmd` → acceleration limit 0.9 rad/s² (the most this airframe's props can deliver) → `yaw_ref` integrator, with rate feedforward.
- Mixer priority: thrust > roll/pitch > yaw, and every motor stays at ≥ 10%.
- Tilt limited to 35° combined (exact `atan`, not small-angle).
- Gain sweeps:

| Loop | Before | After |
|---|---|---|
| attitude | P 300, D 100 | P 2500, D 400 |
| altitude | P 200, I 2, D 263 | P 2000, I 5, D 1400 |
| yaw | P 14000, damper 7400 | P 20000, damper 14000 |

## Results (all 10 checks pass)

| | Result |
|---|---|
| W tap (1 m/s) | half speed **0.20 s** after press, stopped **0.30 s** after release |
| Sprint 15 m/s for 6 s | ends exactly 90.00 m ahead, max tilt 31°, 0 mm altitude loss |
| Turn while flying 5 m/s | tilt ≤ 34°, settles cleanly |
| Climb 6 m/s for 2 s | +12.00 m, 47 mm overshoot, settled 1.27 s after release |
| Hover / takeoff | 1.302 m, no overshoot (was 1.407 m) |
| 90°/s turn | 4.8° behind target at release, 4.4° overshoot |

Getting to full speed takes time, as on a real drone: 0 → 15 m/s takes about 3 s at 5 m/s², and stopping from 15 m/s takes about 3 s. Yaw ramps up over about 1.7 s, because this airframe's props can only produce a small yaw torque.

---

# Changes — 6 Dec 2026, round 1: controllable in all directions

Goal: make the drone controllable in every direction.

## What was wrong

1. **You couldn't fly anywhere.** Position hold always pulled the drone back to (0, 0), because `x_ref` and `y_ref` were fixed at 0 and `fly.m` never changed them. W/A/S/D only added a tilt that position hold fought against, so the drone leaned about 0.7 m and then got pulled back.
2. **W/S were backwards.** The front props are at +y (block names *front left/right*). W raised `pitch_ref`, which lifts the nose, so W flew the drone backward.
3. **Q/E were backwards.** E added positive yaw. Positive yaw turns counter-clockwise seen from above, which is a left turn, so E turned left.
4. **Turning past 180° made it go wild.** The yaw error was never wrapped, so when the reference jumped from +180 to −180 the controller saw a 360° error. Test result on the old model: it spun about 2.5 turns the wrong way and drifted **12 m** away.
5. **Held keys repeated too fast.** Both keys of an axis shared one repeat counter, and the released key reset it every tick. Held keys stepped about every 0.03 s instead of every 0.08 s.
6. **Directions didn't turn with the drone.** Manual tilt was in world axes, so after a 90° turn "forward" went sideways.
7. **Yaw overshoot.** About 13%, taking 3.9 s to settle.
8. **`checkflight.m`** compared deg/s values against rad/s limits, and it left the model with its test settings.

## What changed

**Model** (`models/fixYawControl.slx`, changed by `upgradeModel.m`; old file in `archive/fixYawControl_pre_upgrade.slx`)
- `x_ref` / `y_ref` are now **Integrators** fed by new speed inputs `vx_cmd` / `vy_cmd` (m/s). Holding a key moves the target, and releasing it leaves the target (and the drone) where it is.
- `vx_slew` / `vy_slew` limit how fast the target speeds up or slows down (1.5 m/s²).
- `ax_ff` / `ay_ff` feed the target's acceleration forward into the position loop. Overshoot when stopping dropped from 226 mm to 25 mm.
- `yaw_err_wrap` wraps the yaw error into ±180°, so the drone always turns the short way.
- The motor mixer gets roll/pitch and boosts thrust by 1/√(cos·cos) when tilted, so it doesn't sink while moving sideways.
- Yaw gains were retuned by a sweep: `PID Controller3` P went from 3500 to 14000, and the damper `Gain` from 2500 to 7400. Overshoot is now 1.6% (was 13%), and it settles in 1.3 s (was 3.9 s).

**Scripts**
- `fly.m` was rewritten. W/S = forward/back and A/D = left/right, both relative to where the nose points. Up/Down = altitude, Q/E = turn left/right. Each key has its own repeat counter, and the altitude command can't go below 0. Simscape logging is off during flights (it was slowing the sim), and every setting fly borrows is given back afterwards.
- `headingToWorld.m` (new) is the one place that converts forward/right into world x/y. Both `fly` and the tests use it. (Retired in round 2, when the model took over this job; now in `archive/`.)
- `flighttest.m` (new) runs 7 scripted flights and prints PASS/FAIL. Run it after any model change.
- `upgradeModel.m` (new) is the script that made the model changes. It is safe to rerun, and it saves only if all tests pass.
- `checkflight.m`: unit bug fixed (reads rad/s explicitly), it restores the model settings afterwards, and the stale messages are updated.
- `run_flighttest.bat` runs the tests without opening the MATLAB window.

**Housekeeping**
- The old experiment models moved from `models/` to `archive/`.
- `logs/` was added to `.gitignore`.

## Test results (after the change)

| Check | Result |
|---|---|
| hover | 0.0 mm drift |
| forward (W for 2 s) | ends at (0, 2.00) m, 25 mm overshoot |
| strafe (D for 2 s) | ends at (2.00, 0) m, 25 mm overshoot |
| turn left 90°, then W | heading 90.0°, ends at (−2.00, 0) m, i.e. along the new nose |
| keep turning through 180° | turns +210° the short way (old model: −897°, 12 m drift) |
| climb 1 m while turning | 0.0 mm sideways drift |
| 10° yaw step | 1.6% overshoot, 1.26 s settle |

Full log: `logs/upgrade_log_clean.txt`.
