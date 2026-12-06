# CHANGES

Every problem this project has had so far, what caused it, and how it was solved. In order, from the first version to now (6 Dec 2026). The numbers come from simulation (`flighttest`, `checkflight`).

## Part 1: getting it to fly at all

**The drone could not be controlled.**
Nothing connected the keyboard to the model. Solved with `keypoll.py`, which reads the physical key state through the Windows API, so it works whichever window has focus. It is needed because this MATLAB rejects Java key listeners. `fly.m` starts the simulation, reads the keys and writes the references into the model while it runs.

**The drone flew to the right right after takeoff.**
Reference and trim values from the previous run were saved in the model, so the next run started by chasing an old offset. Solved by always resetting every reference to neutral before takeoff.

**There was no yaw control.**
The model had no yaw path at all. Added a yaw reference, the Q/E keys, and a yaw loop: yaw error → PID → differential motor speeds in the mixer.

**After editing gains, the drone stopped flying.**
Guessing wasn't working, so `checkflight.m` (now in `tools/`) was written: it flies the model for 2 s and prints verdicts (sinking, diverging, drifting, solver blow-up). This became the debugging method for everything after: test in a script first, then change the model.

**The simulation ran about 8x slower than real time.**
Pacing and a slow variable-step solver were on. `fly` now borrows a fixed-step ode4 solver at 1 ms for the session and gives the model its own settings back afterwards.

**The drone shot up or down while yawing.**
Thrust grows with rpm squared. A yaw command speeds up two motors and slows the other two, which raises the sum of squares, so yawing added lift. Solved with a thrust-compensating mixer that rescales the four speeds so the sum of squares always matches the collective. Altitude change while climbing and yawing went from 5.6 cm to 0.

**The drone drifted while yawing.**
Old trim values and cross-coupling between axes pushed it sideways. Solved by resetting trims, clamping the manual tilt, and retuning the position loop (P = 2, acceleration limited to 2.5 m/s²). A 2 m move then settled in about 3.3 s.

**Measurements disagreed with each other.**
Numbers from the Simscape log and from Simulink taps showed fake delays and spikes. The two logs sample on different time grids, and the log stores angular velocity in deg/s, not rad/s. Lesson: measure everything from one log, on one time base. All tests now do this.

## Part 2: controllable in all directions

**You could not fly anywhere: the drone always went back to (0, 0).**
This was the main problem. The position targets `x_ref` and `y_ref` were fixed at 0, and `fly` never changed them. W/A/S/D only added a tilt, and position hold fought against it: the drone leaned about 0.7 m and got pulled home. Solved by turning the targets into integrators of a speed command. Holding a key makes the target slide, and releasing it leaves the target (and the drone) where it is.

**W flew backward and E turned left.**
The prop frames named "front" sit at +y, so the nose is +y. W raised the pitch reference, which lifts the nose and flies backward. E added positive yaw, which is a left (counter-clockwise) turn. Both were flipped. On top of that, "forward" now follows the nose instead of the world axes, so after a 90° turn W still flies where the nose points.

**Turning past 180° made the drone go wild.**
The yaw error was never wrapped. When the target heading jumped from +180° to -180°, the controller saw a 360° error and spun the long way round. In a test the old model spun about 2.5 turns the wrong way and drifted 12 m. Solved by wrapping the yaw error into ±180° (block `yaw_err_wrap`), so the drone always turns the short way.

**Held keys repeated much faster than intended.**
In `fly.m` the two keys of an axis shared one repeat counter, so the key that was up reset it on every tick. Solved by giving each key its own counter. In round 3 the whole step/repeat idea was replaced by rate commands.

**The drone overshot about 25 cm when a move key was released.**
The position loop (PD on a double integrator) always lags a moving target and catches up by overshooting when the target stops. Limiting the target's acceleration barely helped. Solved by feeding the target's acceleration forward into the position loop, so the drone accelerates together with its target. Overshoot went from 226 mm to 25 mm.

**Yaw overshot about 13% and took 3.9 s to settle.**
A gain sweep picked faster, better-damped yaw gains. Overshoot went to 1.6% and settling to 1.3 s.

**Altitude dipped while moving sideways.**
Tilting to move points part of the thrust sideways. The mixer now raises the collective by 1/sqrt(cos(roll)·cos(pitch)).

**`checkflight.m` gave wrong verdicts.**
It compared angular velocity in deg/s against rad/s limits. It now asks the log for rad/s explicitly and restores the model's settings when it is done.

**Yaw seemed to pivot off-centre.**
Checked against the geometry. The prop force points are symmetric about the body frame within 0.3 mm and the centre of mass is within 0.1 mm horizontally, so the drone physically spins about its centre. The off-centre look came from the old bugs above (seam spin, world-frame tilt) or from the camera angle.

## Part 3: no delay, real-drone speeds

**Pressing a key had a noticeable delay.**
There were several causes, and each was fixed:

- The target speed could only change by 1.5 m/s², so even 1 m/s took 0.7 s. It is now 5 m/s², which is about 27° of tilt, similar to camera drones.
- Altitude and yaw were small steps (0.1 m and 2° every 0.08 s) fed to slow loops. Every key is now a rate command (`v_fwd_cmd`, `v_right_cmd`, `vz_cmd`, `yaw_rate_cmd`). The model integrates it into the target, with an acceleration limit and feedforward.
- The altitude loop only differentiates the measurement, so it braked against every commanded climb. Solved by feeding the target climb rate forward with the same gain. Changing the controller setting `c` to 1 was tried, but it kicks the drone at startup.
- The yaw damper braked every commanded turn. Solved by feeding the turn rate forward through the same gain.
- `fly` made about 10 Python calls per tick and redrew the status line 50 times a second. It now reads all keys in one call (`keys_down`) and only writes to the model when a key changes.

Result: a W tap reaches half speed 0.2 s after the press and stops 0.3 s after the release. Altitude settles 1.3 s after a 12 m climb. A turn is about 5° behind its target. The sim itself runs at about 1x real time: the status line shows `RT x1.00`.

**The drone was too slow compared with real drones.**
Speeds now match a DJI Mavic 3: Normal 15 m/s horizontal, 6 m/s up and down. Sport (hold Shift) is 21 m/s, 8 m/s up, 6 m/s down. Turning is 90°/s, or 120°/s in Sport. A 6 s sprint at 15 m/s ends exactly 90.00 m ahead with no altitude loss.

**At speed the drone flipped or tilted to 56–85°.**
Big yaw or tilt commands drove two motors to 0 rpm, so thrust collapsed. Solved like a real flight controller: the mixer gives priority to thrust, then roll/pitch, then yaw, and keeps every motor at 10% or more of the collective. The tilt reference also uses the exact atan (not the small-angle a/g), and the combined tilt is capped at 35°.

**Fast tilt changes overshot.**
The roll/pitch loops were slow (about 5 rad/s). A sweep picked P 2500, D 400, and the acceleration feedforward is now smoothed over 0.15 s so it doesn't kick. Max tilt in the sprint dropped from 56° to 31°.

**The sprint ended 2 m off to the side.**
A 1–2° heading wobble during hard acceleration bent the 90 m path. "Forward" now follows the target heading, not the measured heading.

**Fast turns overshot by up to 80°.**
These props can only make a small yaw torque, about 1 rad/s² of yaw acceleration. Asking for more saturated the motors. The yaw acceleration limit is now 0.9 rad/s², with retuned gains (P 20000, damper 14000). Overshoot is now 4.4°. The cost is that a turn takes about 1.7 s to reach full rate, which is a physical limit of this airframe.

**Altitude overshot 10 cm on takeoff.**
A sweep retuned the altitude loop (P 2000, I 5, D 1400). Takeoff now settles at 1.30 m with no overshoot.

## Part 4: a readable model

**The diagram was a flat tangle of about 90 blocks.**
`tools/tidyModel.m` grouped it into subsystems that follow the signal flow: keyboard commands → Targets → Position control → Attitude, Yaw and Altitude control → Mixer → Plant (the Simscape drone), with the measurements fed back. Every port is named after its signal (`x target`, `heading target`, `u_roll`, `motor 1 FL`, `rotZ`…). Only blocks moved; all 10 flight checks give exactly the same numbers as before.

## How to check

Run `addpath tools; flighttest` (or double-click `tools/run_flighttest.bat`). It flies 10 scripted manoeuvres: hover, forward, strafe, sprint, turn then forward, turn while moving, turning through 180°, climb, climb while turning, and a fast turn. It prints PASS/FAIL with the measured numbers. All 10 pass. `tools/upgradeModel.m` holds every model change and the gain sweeps, and it saves the model only if all checks pass. The model from before these changes is in git (commit `ccc9a48`).

## Still open

- The Mechanics Explorer camera doesn't follow the drone. At 15 m/s it leaves the view in about a second.
- Physics simplifications: no motor lag, prop inflow ignored, 5.43 kg CAD mass, no air drag on the body.
- Turning is slow to ramp up (yaw torque limit of the props).
