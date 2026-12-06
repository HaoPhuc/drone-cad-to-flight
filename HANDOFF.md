# HANDOFF

Notes for anyone (including future me) picking up this project: what was broken, what was done about it, what was learned along the way, and what is still open.

## The project

A quadcopter built from CAD, imported into Simscape Multibody (`models/fixYawControl.slx`), flown from the MATLAB command line with `fly` (`fly.m` + `keypoll.py` for keyboard input). The user controls it with WASD (move), arrow keys (tilt), Q/E (yaw), and space/shift or similar for altitude — see the README for the exact keys.

Everything here was done on R2026b. Older MATLAB (R2025b) cannot load the model. MATLAB on this machine rejects Java subclassing, so keyboard input goes through a small Python helper (`keypoll.py`) loaded with `py.importlib`.

## Initial problems, in the order they showed up

**The drone was not controllable at all.**
No input path existed between the keyboard and the model. Fixed by adding `keypoll.py` (polls key states) and `fly.m`, which runs the sim, reads keys, and writes reference variables (`x_ref`, `y_ref`, `z_ref`, `yaw_ref`, roll/pitch trim) into the model workspace while it runs.

**The drone flew to the right immediately after takeoff.**
Stale reference and trim values from a previous run survived into the next one, so the controller started chasing an offset. Fixed by always taking off from neutral references and resetting stale values in the model on takeoff (commit `c636a70`).

**No yaw control existed.**
The model had no yaw path at all. Added `yaw_ref`, Q/E keys in `fly.m`, and a yaw loop in the model: yaw error → PID → motor mixer differential (commits `da19057`, `3cb29d7`).

**After the user edited gains (Gain2/Gain3), the drone stopped flying.**
This produced the first real debugging workflow: instead of guessing, build a scripted diagnostic that flies the model for a couple of seconds and prints verdicts. That became `checkflight.m` (commit `3013bd0`). Along the way a syntax error in it (an unescaped quote inside a string, MATLAB error at line 102) was fixed — worth remembering that MATLAB parse errors quote the offending string fragment and it is usually exactly what it says.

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

## Open problems

**1. Yaw still "looks" like it rotates about the wrong axis.**
In simulation, a hover yaw wanders only 4 mm, which is as close to a perfect in-place spin as the model can measure. So if the user still sees an off-axis rotation in Mechanics Explorer, the prime suspect is the CAD origin sitting off the visual center of the body — the drone would then pivot around a point that is not its middle. This needs human eyes: confirm whether the drone pivots off-center, wobbles, or curves when yawing while moving. If confirmed, the fix is moving the model's reference frame to the visual center.

**2. `checkflight.m` thresholds are wrong by a unit.**
Its angular-rate limits were written assuming rad/s but the log is deg/s. Update the numbers (roughly 57x larger) or convert the signal.

**3. Yaw response has ~13% overshoot and takes 2.5-3 s to fully settle.**
Acceptable now, but if it bothers anyone: raise `PID Controller3` P (currently 3500) slightly, or add a small D term, or increase the yaw damper `Gain` (currently 2500). Change one knob at a time and re-run the validation sims.

**4. Altitude dips ~8 cm during fast position moves.**
Inherent to tilt-to-translate: accelerating forward requires tilting, which steals thrust from the vertical axis. The altitude PID recovers it. A feedforward tilt-compensation term in the mixer would remove most of it.

**5. Manual tilt is world-frame at large yaw** (see above). Yaw-compensate the manual pitch/roll references in `fly.m` / `posToTilt` if it becomes annoying.

**6. Housekeeping.**
`models/` still holds legacy experiments (`fourmotor.slx`, `fourmotor_correctmotor.slx`, `hover model.slx`, `pidtest.slx`, `fixYawControl.slx.original`) that could move to `archive/`. A stale `fixYawControl.slx.autosave` and a `fixYawControl.slx.bak` backup may still be on disk and can be deleted once the current model is trusted. `slprj/`, `__pycache__/`, and `fixYawControl.slxc` are build artifacts.

## How to work on this repo

- Use R2026b: `C:\Program Files\MATLAB\R2026b\bin\matlab.exe`. Run scripts with `matlab -batch`.
- Validate any model change with a scripted sim **before** saving the `.slx`. Preserve the on-disk solver defaults (variable-step auto, StopTime inf, Simscape logging all) when saving — `fly` relies on overriding them at runtime, and checkflight-style scripts rely on the logging.
- Keep reference blocks as plain numeric constants; `fly` writes them through the model workspace.
- After any mixer or gain change, re-run the standard checks: fresh-load hover (expect drift under ~1 cm), 2 m position step, 10 degree yaw step, and yaw-during-climb (expect no altitude coupling).
