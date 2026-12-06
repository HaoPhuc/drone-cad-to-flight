# EXPLAINATION

How the drone simulation works: what every part of `models/fixYawControl.slx` does and why it is there, how the control loops fit together, and how `fly.m` and the motor mixer work. For the history of what was broken and fixed, see `CHANGES.md`.

## The big picture

A quadcopter can only push in one direction: along its own "up" axis, by spinning its four propellers. Everything else comes from spinning some propellers faster than others:

- **Up/down:** all four faster or slower.
- **Tilt (roll/pitch):** one side faster than the other, so the drone leans.
- **Move sideways:** lean first, so part of the thrust points sideways. It cannot slide sideways without tilting.
- **Turn (yaw):** each propeller also twists the body the opposite way it spins (drag torque). Two diagonal props spin one way and the other two the other way, so speeding up one pair twists the drone around.

That is why the controller is a **cascade**: a chain of loops, each one asking the next one for something.

```
 keyboard        Targets            Position control         Attitude control        Mixer          Plant
 (fly.m)   --->  where the   --->   "to get there I need  -->  "to lean that much  -->  4 motor  -->  Simscape
 speeds          drone should be    this acceleration,         I need this roll/        speeds        drone
                 (x, y, z, yaw)     so this much tilt"         pitch effort"
                                    Altitude control: "this much total thrust"  ----^
                                    Yaw control:      "this much twist"         ----^
        ^                                                                                     |
        +---------------- measurements: x, y, z, rotX, rotY, rotZ, wz ------------------------+
```

The outer loops (position) are slow and the inner loops (attitude) are fast. This only works if each inner loop settles much faster than the loop around it, so the outer loop can treat it as "done instantly".

**Axes used everywhere:** world z points up. The drone's nose is its body **+y** axis and its right side is body **+x** (that's where the props named "front" and "right" are). `rotX` is rotation about x, which for this drone is **pitch** (nose up/down). `rotY` is rotation about y, which is **roll**. `rotZ` is **yaw** (heading), positive = counter-clockwise seen from above = turning left.

## Top level of the model

Open the model and you see, left to right:

**Keyboard commands** — six Constant blocks that `fly.m` changes while the simulation runs:

| Block | Unit | Meaning |
|---|---|---|
| `v_fwd_cmd` | m/s | speed along the nose (W/S) |
| `v_right_cmd` | m/s | speed to the right (D/A) |
| `vz_cmd` | m/s | climb speed (Up/Down) |
| `yaw_rate_cmd` | rad/s | turn speed (Q/E) |
| `pitch_ref`, `roll_ref` | rad | manual tilt trims, kept at 0 (left over from the first version) |

Then the subsystems **Targets → Position control → Attitude / Yaw / Altitude control → Mixer → Plant**, with the measurements fed back from Plant. Each is explained below.

## Why the keys are speeds that get integrated, not targets

This is the most important design choice, and it took a few attempts to get right.

**The naive way:** each key press moves the target by a fixed step (for example, W moves the target 0.1 m forward). That was the first version, and it caused most of the problems:

- **Jumps kick the controller.** A target that jumps 0.1 m every 80 ms is a staircase. Every step suddenly creates an error, and the D (derivative) part of a PID reacts to that sudden change with a huge spike. The drone jerks on every step.
- **The target can ask for the impossible.** A step asks the drone to be somewhere else *now*. The drone can only accelerate so fast, so it lags behind, then catches up too fast and overshoots.
- **It's slow.** MATLAB has to send a new value 12+ times a second, and each update takes time.

**The way it works now:** a key sets a **speed**, and the model integrates that speed into the target. While W is held at 15 m/s, the target position moves forward 15 m every second, smoothly, at the model's own 1 ms time step.

```
v_fwd_cmd --> rate limiter --> integrator --> target position (x_ref)
  (m/s)       (max 5 m/s²)     ∫ dt
                    |
                    +--> derivative --> acceleration feedforward
```

What each piece buys:

- **Releasing the key stops the drone where it is.** The speed goes to 0, the integrator stops changing, and the target stays at the spot where you let go. No "return to home" fight.
- **The rate limiter makes the target physically possible.** It limits how fast the target speed can change (5 m/s² horizontally, about 27° of tilt). The target therefore never accelerates faster than the drone can, so the drone can actually follow it.
- **Feedforward: we know what the drone must do in advance.** The target's speed and acceleration are known exactly (they come out of the rate limiter). Feeding them straight to the controller ("accelerate at 5 m/s² now") means the drone moves *with* the target instead of first falling behind and then reacting to the error. The feedback part then only corrects small mistakes. This cut the overshoot when stopping from 226 mm to 25 mm.
- **MATLAB only talks to the model when a key changes.** Holding W is one message, not twelve per second, so there's no lag from the keyboard loop.

There is a physics reason too. A drone controlled by a PD position loop is a "type 2" system. That kind of loop *must* overshoot when it chases a target that accelerates, unless it is told the target's acceleration (feedforward). Rate limiting alone barely helped (226 mm → 226 mm); feedforward fixed it.

## Subsystem: Targets

Turns the four speed commands into four smooth targets plus their feedforward signals.

**`bodyToWorld`** (MATLAB Function). The keys are relative to the nose ("forward" = where the nose points), but positions are in world x/y. It rotates the speed by the heading ψ:

```
vx = v_right·cos ψ − v_fwd·sin ψ
vy = v_right·sin ψ + v_fwd·cos ψ
```

It uses the **target** heading (`yaw_ref`), not the measured one. With the measured heading, a 1–2° wobble during hard acceleration bent a 90 m sprint 2 m sideways. (The comment inside the block still says "MEASURED"; the wiring is what counts: input 3 comes from `yaw_ref`.)

**`vx_slew`, `vy_slew`** (Rate Limiter, ±5 m/s²). Limit the target's horizontal acceleration.

**`x_ref`, `y_ref`** (Integrator). Speed → target position. They start at 0, so the drone holds its takeoff spot until you press something.

**`ax_ff`, `ay_ff`** (Transfer Fcn s/(0.15s+1)). The derivative of the limited speed = the target's acceleration, used as feedforward. A plain derivative would jump instantly when a key is pressed and kick the attitude loops. The 0.15 s smoothing spreads that over a short moment.

**`yaw_rate_slew`** (±0.9 rad/s²) → **`yaw_ref`** (Integrator). Same idea for the heading. The limit is low because these propellers can only make a small twisting torque: about 1 rad/s² is the most the airframe can do. Asking for more saturates the motors and the turn overshoots by up to 80°.

**`yaw_rate_ff`** (Gain 14000). The commanded turn rate, fed forward to the yaw controller (see Yaw control).

**`vz_slew`** (±4 m/s²) → **`z_ref`** (Integrator, starts at 1.3 m, limited to 0–100 m). Altitude target. It starts at 1.3 m, so the drone takes off by itself. The lower limit of 0 means holding Down can't push the target underground.

**`az_ff` → `az_ff_gain`** (204) and **`vz_ff_gain`** (1400). Climb acceleration and climb speed, fed forward to the altitude controller (see Altitude control for where these numbers come from).

## Subsystem: Position control

Turns "where the drone should be" into "how much it should tilt".

**`sum_xerr`, `sum_yerr`** = target − measured position (the error, in metres).

**`PIDx`, `PIDy`** (P 2, D 2.45, output limited to ±2.5 m/s²). Error → corrective acceleration. There is no I term: nothing constantly pushes the drone sideways, so it isn't needed. P and D set a damping ratio of about 0.87 (barely any overshoot). The output limit stops a big error from commanding a dangerous tilt.

**`sum_ax`, `sum_ay`** = PID output + acceleration feedforward from Targets. This is the total acceleration the drone should have.

**`posToTilt`** (MATLAB Function). The key physics step. To accelerate sideways at *a*, the thrust must lean by an angle θ with tan θ = a/g. It also has to know which way the drone is facing, because tilting "forward" means a different world direction at each heading:

```matlab
rotY_add = atan((ax*cos ψ + ay*sin ψ)/g);   % roll
rotX_add = atan((ax*sin ψ − ay*cos ψ)/g);   % pitch
% then the combined tilt sqrt(rotX² + rotY²) is limited to 35°
```

Here ψ is the **measured** heading. This is physics: the drone tilts relative to where it actually points. 35° is the DJI Mavic 3's sport-mode limit, and the tilt is capped *combined* because capping each axis separately allowed about 45° on diagonals.

**`sum_pitchref`, `sum_rollref`** = tilt from posToTilt + manual trim (`pitch_ref`, `roll_ref`, normally 0). Outputs: `rotX target`, `rotY target`.

## Subsystem: Attitude control

Makes the drone lean by the requested angles. This is the fastest loop, because everything else depends on it.

**`Minus1`, `Minus2`** = target angle − measured angle.

**`PID Controller1`** (roll, rotY) and **`PID Controller2`** (pitch, rotX). P 2500, D 400, no I. The output is a motor-speed difference in rpm (`u_roll`, `u_pitch`). Rough physics: one rpm of difference gives about 0.08 rad/s² of angular acceleration. These gains put the loop at roughly 15 rad/s with good damping, about three times faster than the old P 300 / D 100, which let fast tilt changes overshoot from a 35° target to 56°.

## Subsystem: Yaw control

Turns the drone to the target heading.

**`Minus3`** = target heading − measured heading (`rotZ`).

**`yaw_err_wrap`** (Fcn `atan2(sin u, cos u)`). Wraps the error into −180°…+180°. Without it, when the measured heading crosses the ±180° seam, the error suddenly looks like 360°. The drone then spins the long way round (the old model did 2.5 turns the wrong way and drifted 12 m).

**`PID Controller3`** (P 20000, I 1) → heading error to twisting effort.

**`Gain`** (14000) × measured turn rate `wz`, **subtracted**: a damper that resists spinning, which stops the heading from overshooting.

**`yaw_rate_ff`** (14000) × commanded turn rate, **added**. Without it, the damper would also resist every turn you *ask* for, and the drone would lag about 0.5 s behind. Adding the same gain times the commanded rate means the damper only acts on the *difference* between how fast you want to turn and how fast it is turning.

```
u_yaw = P·(wrapped heading error) − 14000·wz + 14000·wz_command
      = P·error − 14000·(wz − wz_command)
```

## Subsystem: Altitude control

Sets the total thrust (collective motor speed `rpm_col`).

**`Constant`** (4000 rpm). Roughly the motor speed needed to hover. A base value, so the PID only has to supply corrections.

**`PID Controller (2DOF)`** (P 2000, I 5, D 1400, b = 1, c = 0). Altitude error → extra rpm. It's a 2-degree-of-freedom PID, and `c = 0` means the D part only looks at the measured height, not at the target. That avoids a huge kick at the start, when the target is 1.3 m and the drone is still on the ground. The downside is that during a commanded climb the D part sees the drone moving up and *brakes* it. Hence:

**`vz_ff_gain`** (= D = 1400) × target climb speed. It cancels that braking, so the D part effectively acts on (target speed − actual speed).

**`az_ff_gain`** (204) × target climb acceleration. Thrust grows with rpm², so near hover a small rpm change Δr changes the acceleration by about (2g/4000)·Δr. To get acceleration *a* you need Δr ≈ 4000·a/(2·9.81) ≈ 204·a.

**`Sum1`** = 4000 + PID + both feedforwards → `rpm_col`. The I term (5) slowly removes any leftover offset, for example if 4000 rpm isn't exactly the hover speed.

## Subsystem: Mixer

Turns the four "efforts" (collective, roll, pitch, yaw) into four motor speeds. This is the `MotorMixer` MATLAB Function plus unit conversion.

Motor layout (seen from above, nose up the page):

```
   M1 front-left  (spins +)      M2 front-right (spins −)
                \                /
                 \     nose ↑   /
                 /              \
   M3 back-left  (spins −)       M4 back-right (spins +)
```

Diagonal pairs spin the same way (M1+M4 one way, M2+M3 the other), so at equal speeds the twisting torques cancel.

**Step 1 — tilt compensation.** When the drone leans, only cos(rotX)·cos(rotY) of the thrust points up. Thrust grows with rpm², so the collective is raised by 1/√(cos·cos) to keep the height while moving. The cos·cos value is clamped at ≥ 0.5 so this can never run away.

```matlab
c   = max(cos(rotX) * cos(rotY), 0.5);
col = rpm_col / sqrt(c);
```

**Step 2 — priority.** Motors can't spin below 0. If the roll/pitch/yaw commands are huge, two motors would be asked for negative speed: they stop, thrust collapses, and the drone flips (this happened at speed before). So, like a real flight controller, the mixer gives priority **thrust > roll/pitch > yaw**. Roll + pitch may use at most 80% of the collective, yaw gets whatever is left of 90%, and so every motor keeps at least 10%:

```matlab
rp = abs(ur) + abs(up);
if rp > 0.8*col, scale ur and up down so rp = 0.8*col, end
yawMax = 0.9*col - rp;
uy = clamp(uy, -yawMax, yawMax);
```

**Step 3 — mix.** Each effort speeds up the motors on one side and slows the other:

```matlab
M1 = col + roll + pitch + yaw     % front-left
M2 = col - roll + pitch - yaw     % front-right
M3 = col + roll - pitch - yaw     % back-left
M4 = col - roll - pitch + yaw     % back-right
```

- `+roll` speeds up the left motors (M1, M3): left side up, drone rolls right.
- `+pitch` speeds up the front motors (M1, M2): nose up.
- `+yaw` speeds up the M1+M4 pair and slows M2+M3: their drag torques no longer cancel and the body twists.

**Step 4 — keep total thrust exact.** Because thrust grows with rpm², speeding two motors up by Δ and slowing two down by Δ still *adds* thrust: (r+Δ)² + (r−Δ)² > 2r². Turning used to make the drone climb. So the four speeds are rescaled so the sum of squares always equals 4·col²:

```matlab
w = [M1 M2 M3 M4];
w = w * 2*col / sqrt(sum(w.^2));
```

Total thrust then depends only on the collective, never on roll/pitch/yaw.

**`Gain1`–`Gain4`** (2π/60) convert rpm to rad/s, which is what the propeller blocks take. **`rpm_sat1`–`4`** clip at 0 (no negative speeds). Their upper limit of 8000 is applied *after* the conversion, so it's actually 8000 rad/s (about 76 000 rpm) and never reached. Treat it as a "no negative speed" guard, not a real motor limit.

## Subsystem: Plant (the physical drone)

Everything here is Simscape (physical modelling), not control logic.

- **`File Solid`.** The drone body imported from `cad/drone_final_2.STEP`. The shape comes from CAD, with mass 5.43 kg and the inertia set by hand. Its reference frame is the body frame used everywhere.
- **`6-DOF Joint`.** Connects the body to the world with all six freedoms (3 positions, 3 rotations), so the drone can fly freely. It also acts as the sensor: it reports position (Px, Py, Pz), orientation (quaternion Q) and angular velocity (w). Those come out through the PS-Simulink converters as `x`, `y`, `z`, `wz` and the quaternion.
- **`World Frame1`, `Mechanism Configuration`** (gravity [0 0 −g], so z is up) and **`Solver Configuration1`**: required setup blocks for any Simscape Multibody model.
- **`Rigid Transform` … `Rigid Transform3`.** Place a frame at each motor, ±0.215 m from the centre. Two of them are rotated 180° about x; together with the propeller "direction" settings, that makes neighbouring props counter-rotate while all four still push up.
- **`Aerodynamic Propeller` (×4, Simscape Driveline).** Take the shaft speed and compute thrust and drag torque from the propeller's coefficients. That's where thrust ∝ rpm² comes from. Their airflow inputs (Va, Vv) are left open, so the effect of the drone's own speed on the props is ignored.
- **`Simulink-PS Converter` (×4).** Turn the motor-speed signals from the mixer into physical signals for the propellers.
- **`front left` / `front right` / `back left` / `back right`** (External Force and Torque). Apply each propeller's thrust (Fz) and torque (Tz) to the body at its motor frame.
- **`ground`.** An Infinite Plane plus Spatial Contact Force, so the drone sits on the ground instead of falling forever.
- **`quatToEuler`** (MATLAB Function). Turns the joint's quaternion into the three angles the controllers use (rotX, rotY, rotZ, in z-y-x order). The joint works in quaternions because they never break down; Euler angles have a singularity at ±90° pitch, which this drone never comes near.

The sensors are ideal: exact, no noise, no delay. A real drone would get these from an IMU and GPS/vision, with noise and filtering.

## The flight loop (`fly.m`)

`fly` sets the model up, then runs a loop about 50 times a second until you press Esc.

**Setup.** Load the model, check that the six command blocks exist, and reset them to 0, so the drone always takes off from a neutral state, whatever was saved last time. Load `keypoll.py` through MATLAB's Python interface. Then **borrow** some settings for the session (fixed-step ode4 solver at 1 ms, pacing at 1x real time, Simscape logging off) and remember the originals. An `onCleanup` object guarantees they are put back, and the commands zeroed, however `fly` ends (Esc, Ctrl+C or an error).

Why those settings: pacing at 1x makes simulated time run at wall-clock speed, so the keys feel real. A fixed 1 ms step is fast enough to keep up. Logging is off because nobody reads it during a flight and it costs speed.

**Each tick:**

```matlab
pause(pollInterval);                          % 20 ms; also lets the simulation run
mask = double(keypoll.keys_down(pyCodes));    % ONE call reads all 10 keys
down = bitand(mask, 2.^(0:9)) > 0;            % bit i = key i is held
key  = cell2struct(num2cell(down), keyNames, 2);
```

- **`pause` matters.** MATLAB and the simulation share one thread. The pause is when the simulation gets to advance.
- **`keys_down`** asks Windows for the physical state of each key (`GetAsyncKeyState`), so it works whichever window has focus. It returns one number with one bit per key, which is one Python call instead of ten.

```matlab
mode  = 1 + key.Shift;                  % 1 normal, 2 sport
fwd   = key.W - key.S;                  % +1, 0 or -1
right = key.D - key.A;
h = speed.horizontal(mode);
if fwd ~= 0 && right ~= 0, h = h/sqrt(2); end   % diagonal: same total speed
cmd = [fwd*h, right*h, up/down speed, turn speed];

changed = cmd ~= last;                  % only write what changed
for k = find(changed), writeValue(block k, cmd(k)); end
```

- Opposite keys cancel (W+S = 0).
- On a diagonal both components are divided by √2, so W+D isn't √2 times faster than W alone.
- **Only changed values are written.** `set_param` on a running model is the slowest thing in the loop, and holding a key changes nothing after the first tick.

**Display.** The status line is rewritten only when a command changes, or once a second, because redrawing the command window 50 times a second slows everything down. `RT x1.00` is simulated seconds per real second: below 1 means the simulation can't keep up with real time. The heading shown is estimated in `fly` from the commanded turn rate (display only; the model has the real one).

**Shutdown.** Esc (or the simulation stopping) ends the loop. The simulation is stopped, and the `onCleanup` resets the commands and restores the settings.

## The tools (`tools/`)

- **`flighttest.m`** flies 10 scripted manoeuvres (hover, forward, strafe, sprint, turn then forward, turn while moving, turn through 180°, climb, climb while turning, fast turn) and prints PASS/FAIL with measured numbers. It temporarily replaces the command blocks with pre-planned input signals (From Workspace blocks), runs the simulation, reads everything from the Simscape log on one time base, and puts the model back exactly as it was. Run it after any change.
- **`checkflight.m`** — a quick 2 s "why won't it fly" diagnostic.
- **`upgradeModel.m`** — the script that made every model change and ran the gain sweeps (a record; it won't rerun on the tidied model).
- **`tidyModel.m`** grouped the model into the subsystems described here.
- **`setup.ps1`, `checkSetup.m`** — the setup for a new computer (started by `setup.bat`).

## Simplifications to keep in mind

The simulation is easier to control than a real drone:

- motors change speed instantly (no motor lag)
- the sensors are perfect
- there's no air drag on the body
- the props ignore their own airflow
- the mass comes from CAD

Gains tuned here would be too aggressive on real hardware and would need retuning.
