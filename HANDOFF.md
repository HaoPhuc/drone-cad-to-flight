# HANDOFF

Notes for anyone (including future me) picking up this project: what was broken, what was done about it, what was learned along the way, and what is still open.

## The project

A quadcopter built from CAD, imported into Simscape Multibody (`models/fixYawControl.slx`), flown from the MATLAB command line with `fly` (`fly.m` + `keypoll.py` for keyboard input). The user flies it with W/S/A/D (move along / across the nose), Up/Down (climb), Q/E (turn) and Shift (Sport). Every key is a rate command. See the README for details.

Everything here was done on R2026b. Older MATLAB (R2025b) cannot load the model. MATLAB on this machine rejects Java subclassing, so keyboard input goes through a small Python helper (`keypoll.py`) loaded with `py.importlib`.

## Initial problems, in the order they showed up

**The drone was not controllable at all.**
No input path existed between the keyboard and the model. Fixed by adding `keypoll.py` (polls key states) and `fly.m`, which runs the sim, reads keys, and writes reference variables (`x_ref`, `y_ref`, `z_ref`, `yaw_ref`, roll/pitch trim) into the model workspace while it runs.

**The drone flew to the right immediately after takeoff.**
Stale reference and trim values from a previous run survived into the next one, so the controller started chasing an offset. Fixed by always taking off from neutral references and resetting stale values in the model on takeoff (commit `c636a70`).

**No yaw control existed.**
The model had no yaw path at all. Added `yaw_ref`, Q/E keys in `fly.m`, and a yaw loop in the model: yaw error → PID → motor mixer differential (commits `da19057`, `3cb29d7`).

**After the user edited gains (Gain2/Gain3), the drone stopped flying.**
This produced the first real debugging workflow: instead of guessing, build a scripted diagnostic that flies the model for a couple of seconds and prints verdicts. That became `checkflight.m` (now in `tools/`) (commit `3013bd0`). Along the way a syntax error in it (an unescaped quote inside a string, MATLAB error at line 102) was fixed — worth remembering that MATLAB parse errors quote the offending string fragment and it is usually exactly what it says.

**Simulation time ran ~8x slower than real time.**
The model had pacing enabled (the screenshot showed 0.12x). Pacing is nice for watching, useless for control testing. `fly` now runs the session with pacing off (and on a fixed-step ode4 solver at 1 ms) and restores the on-disk solver settings when it exits (commit `45bbadb`).

**Yaw worked but was not steady: the drone shifted while yawing, could not yaw in place.**
This was the long one — see below.

## The yaw investigation: thought process

The symptom was "it yaws, but it drifts and shoots up/down instead of spinning in place". Rather than tuning blind, the approach was: instrument first, explain second, change the model third, and validate every change in simulation before saving it to the `.slx`.

**Instrument and cross-check.** Simulink was tapped at the motor commands and the Simscape simlog was read for the actual state. This immediately produced a trap: numbers from the two sources did not agree, showing e.g. a "2.25 s yaw delay" and a "7.9 rad/s spike". Both turned out to be artifacts of indexing a Simscape log against To Workspace time grids that do not line up, plus the fact that the 6-DOF joint angular velocity `S.w` is logged in **deg/s, not rad/s**. A cross-validated run (prop speed command vs. actual prop speed, same time base) showed the loop actually responds in ~10 ms. Lesson: never trust a measurement that mixes logging backends; re-measure on one time base before believing anything.

**Explain the z-shoot.** Thrust scales with rpm squared. Any yaw command speeds up two motors and slows the other two, which raises the *sum of squares* — so holding a yaw command continuously adds lift. This is structural, not a tuning issue. The fix was a thrust-compensating mixer: after computing the four motor speeds, rescale them so the sum of their squares always equals the collective value. Total thrust is then mathematically independent of roll/pitch/yaw commands. Validated: altitude coupling while climbing and yawing went from +5.6 cm to 0.000 m.

**Explain the drift.** Yawing while translating dragged the drone off its path, and cross-axis inertia coupled yaw into roll/pitch trim. Fixed by restoring a neutral trim state, clamping manual pitch/roll trim into position-hold authority (`3c54d84`), and wrapping the yaw reference into (-pi, pi] to match the atan2 measurement seam, avoiding 360-degree unwinding (`6640338`).

**Make it fly nicer.** Key steps doubled (z 0.1 m, tilt 1 degree, yaw 2 degrees), held keys repeat every 0.08 s, position PIDs retuned (P = 2.0, saturation at 2.5 m/s^2). A 2 m move now settles in ~3.3 s with 6 mm overshoot; a 10 degree yaw step completes in 1.7 s with a small damped overshoot.

The final model (`ccc9a48`) contains the thrust-compensating mixer and retuned gains. In simulation, hover drift is 4 mm and max tilt during yaw is 0.25 degrees.

## New problems spotted along the way

These were discovered while debugging, not reported by the user:

- **`S.w` units.** The simlog angular velocity is deg/s. `checkflight.m` thresholds written as "rad/s" were actually being compared against deg/s — which is why its diverging verdicts misfired. The thresholds still need to be corrected or relabeled.
- **Mixed logging time bases.** Simscape simlog and To Workspace taps sample on different grids. Mixing them produces phantom delays and spikes. Use one source per measurement, or cross-validate as above.
- **No motor or propeller dynamics.** The props are aerodynamic force blocks driven directly by rpm commands; there is no rotor inertia or motor lag. The sim is more forgiving than any real drone will be, so gains that look good here will be optimistic on hardware.
- **Prop inflow ports unconnected.** The Aerodynamic Propeller blocks' Va/Vv inflow ports (4, 5) are left open, so inflow effects are approximated away.
- **CAD mass.** The imported body mass (5.43 kg) does not match a buildable quadcopter; dynamics are scaled accordingly.
- **World-frame manual tilt.** Manual pitch/roll references are in the world frame, so at large yaw angles "forward" no longer means the drone's forward. A clamp limits the damage; a proper fix is yaw-compensating the manual references.
- **MATLAB scripting gotchas** (cost real time, recorded here to save the next person): `find_system` returns mixed cell/char — normalize every entry; MATLAB Function block outports have empty names — tap by port index; To Workspace returns timeseries objects; PIDs are named like `PID Controller3`, not `PID3`; paced `sim` inside `-batch` produces garbled logs — always disable pacing in test scripts; sims longer than ~300 s must run as a background process, not a blocking shell call.

## Update 6 Dec 2026: controllable in all directions

Full list with numbers in `CHANGES.md`. In short:

- **Root cause of "can't fly around":** `x_ref`/`y_ref` were constants at 0, so position hold always pulled the drone home and W/A/S/D only fought it. They are now integrators of `vx_cmd`/`vy_cmd`. `fly` writes a speed while a key is held, so the target slides and stops where you let go. A rate limiter (1.5 m/s²) and acceleration feedforward keep the stop clean (25 mm overshoot).
- **Key directions were wrong:** the front props are at +y, so W used to fly backward and E turned left. Both are fixed, and movement is now relative to the nose (first `headingToWorld.m`, later the model's `bodyToWorld` block), which also closes old open problem 5.
- **Yaw seam:** the yaw error is wrapped (`yaw_err_wrap`). The old model spun about 2.5 turns and drifted 12 m when yawing through 180°.
- **Key repeat bug** in `fly.m`: the two keys of an axis shared one counter, so held keys stepped every tick.
- **Old open problem 3 (yaw overshoot):** solved by a gain sweep. P 3500→14000, damper 2500→7400; 1.6% overshoot, 1.26 s settle.
- **Old open problem 4 (altitude dip while moving):** tilt compensation in the mixer. No dip in the move tests.
- **Old open problem 2 (`checkflight` units):** it reads `values('rad/s')` now and restores settings.
- **Old open problem 6 (housekeeping):** legacy models are in `archive/`.
- **Old open problem 1 (yaw pivots off-center):** checked the geometry. The four prop force points are symmetric about the body frame within 0.3 mm, the CoM is 0.1 mm off-axis horizontally (3.3 mm low), and the raw STEP extents are symmetric. So physically the drone spins about its center, and the remaining suspects are visual (camera angle, or old-model behaviour such as the seam spin). This still needs a look in Mechanics Explorer with the new model.

New tooling: `tools/flighttest.m` (7 scripted checks, temporary From Workspace inputs, everything on one Simscape-log time base, restores the model afterwards) and `tools/upgradeModel.m` (applies the model changes, validates, and saves only if all checks pass).

Lessons from this round:
- `simscape.logging.Series.time` is a method, so `series.time(:)` fails. Assign it first.
- `SimscapeLogDecimation` must be set as a number, not a string.
- With nested functions, an `onCleanup` runs after the shared variables are destroyed. Use try/catch.
- Set `SimMechanicsOpenEditorOnUpdate` to off for scripted sims, or Mechanics Explorer pops up on every run.
- With a type-2 position loop (PD on a double integrator), any ramping target must overshoot unless the target's acceleration is fed forward. Rate limiting alone barely helps (226 → 226 mm). Feedforward fixed it (25 mm).

## Update 6 Dec 2026, round 2: no delay, real-drone speeds

Details and numbers are in `CHANGES.md`. Architecture now: `fly` writes four rate commands (`v_fwd_cmd`, `v_right_cmd`, `vz_cmd`, `yaw_rate_cmd`). Each goes through a rate limiter (acceleration limit) into an integrator that *is* the target (`x_ref`/`y_ref` via `bodyToWorld`, `z_ref`, `yaw_ref`), with acceleration or rate feedforward into the loops. The mixer prioritises thrust > roll/pitch > yaw. Gains were re-tuned by sweeps in `upgradeModel` (G2 attitude, G altitude, G3 yaw).

Lessons:
- The altitude PID has `c = 0` (D on the measurement), so it brakes against any commanded climb. Setting `c = 1` gives a huge kick at t = 0, because the target starts at 1.3 m with the drone on the ground. Use explicit rate feedforward with gain D instead.
- Motor saturation was the real cause of the "flips at speed / huge yaw overshoot". Fix it with mixer priority, and keep the yaw acceleration limit at or below the airframe's yaw authority (about 1 rad/s²).
- If the per-axis tilt clamp allows about 45° on diagonals or while turning, clamp the combined tilt instead.
- A sweep is only as good as its test: the first altitude sweep was invalid because the expected climb height ignored the acceleration ramp.
- Opening MATLAB through computer use (`open_application`) starts a NEW instance each time; click the existing window instead.

## Model layout (tidied 6 Dec 2026)

`tools/tidyModel.m` grouped the flat diagram into subsystems: Targets, Position control, Attitude control, Yaw control, Altitude control, Mixer and Plant (all Simscape blocks plus the sensors). Ports are named after their signals. Only blocks moved, and all 10 `flighttest` checks give identical numbers. Consequences for scripts:
- The command blocks `fly` writes (`v_fwd_cmd`, `v_right_cmd`, `vz_cmd`, `yaw_rate_cmd`, `pitch_ref`, `roll_ref`) are still on the top level.
- The Simscape log is now nested: `out.simlog.Plant.x6_DOF_Joint`. `flighttest` and `checkflight` handle both layouts.
- `upgradeModel` refuses to run on the tidied model (its block paths assume the flat layout). It's kept as a record of how the model was changed.

## Open problems

1. **Camera does not follow the drone.** At 15–21 m/s it leaves the Mechanics Explorer view in about a second. Add a tracking camera there (Camera Manager), or a camera frame attached to the body.
2. **Physics realism (unchanged):** no motor/rotor lag, prop inflow ports open, 5.43 kg CAD mass, no aerodynamic drag on the body (so top speed is limited only by the commanded speed). Gains are optimistic for hardware.
3. **Yaw authority is low** (about 1 rad/s² max), so turns take about 1.7 s to reach full rate. That's physical for these props; bigger props or more prop torque would be needed.
4. **Unit note:** the yaw damper's PS-Simulink converter has unit `inherit` and outputs rad/s, while the simlog shows deg/s. Set it explicitly to `rad/s`.

## How to work on this repo

- Use R2026b: `C:\Program Files\MATLAB\R2026b\bin\matlab.exe`. Run scripts with `matlab -batch`.
- Validate any model change with a scripted sim **before** saving the `.slx`. Preserve the on-disk solver defaults (variable-step auto, StopTime inf, Simscape logging all) when saving — `fly` relies on overriding them at runtime, and checkflight-style scripts rely on the logging.
- Keep reference blocks as plain numeric constants; `fly` writes them through the model workspace.
- After any mixer or gain change, run `addpath tools; flighttest` (or `tools/run_flighttest.bat`); all 10 checks must pass before saving.
