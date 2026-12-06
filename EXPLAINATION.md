# EXPLAINATION

How the drone simulation works: what the blocks in `models/fixYawControl.slx` do, why they are there, and how `fly.m` and the motor mixer work. For what was broken and fixed along the way, see `CHANGES.md`.

## The idea in one minute

A quadcopter can only push in one direction: up, along its own body. Everything else comes from spinning some propellers faster than others.

- **To climb**, all four spin faster.
- **To tilt**, one side spins faster than the other.
- **To move sideways**, it has to tilt first, so part of the thrust points sideways. It cannot slide without tilting.
- **To turn**, each propeller also twists the body a little the opposite way it spins. Two diagonal props spin one way and the other two the other way. Speeding up one pair makes the drone rotate.

So the controller is a chain. The position loop decides how much to tilt, the tilt loop decides how hard to push each side, and the mixer turns that into four motor speeds. The outer loop (position) is slow and the inner loop (tilt) is fast. This works because the inner loop finishes its job long before the outer one needs the next thing.

The model reads left to right in the same order:

keyboard commands → Targets → Position control → Attitude / Yaw / Altitude control → Mixer → Plant (the drone)

The measurements come back from the Plant to the controllers.

**Directions used everywhere:** world z points up. The nose is the drone's +y axis and its right side is +x (that is where the props named "front" and "right" sit). rotX is pitch (nose up/down), rotY is roll, rotZ is the heading. A positive heading change means turning left.

## Why the keys set speeds instead of positions

This is the most important design choice.

**The first version moved the target in steps.** Each press of W moved the target 0.1 m forward. That caused three problems:

- Every step was a sudden jump, and the controller reacted with a jerk.
- A jump asks the drone to be somewhere else instantly, which it can't do. It fell behind, then caught up too fast and overshot.
- MATLAB had to send a new value more than ten times a second, which added lag.

**Now a key sets a speed, and the model turns that speed into a moving target.** While you hold W, the target slides forward smoothly. The model updates it every millisecond on its own. This gives four benefits:

- **Letting go stops the drone where it is.** The speed drops to zero, so the target stops moving and stays at that spot.
- **The target never asks for something impossible.** A rate limiter caps how fast the target can speed up or slow down (5 m/s² sideways, about 27° of tilt).
- **The drone knows in advance what to do.** The target's speed and acceleration are known exactly, so they are handed straight to the controller ("accelerate now"). This is called feedforward. The drone moves together with the target instead of chasing it, and the feedback only fixes small errors. This cut the overshoot when stopping from 226 mm to 25 mm.
- **MATLAB only talks to the model when a key changes**, so the keyboard adds no delay.

## Targets

This block turns the four key speeds into four smooth targets: position x, y, height z, and heading.

**bodyToWorld** turns "forward/right" into world x/y using the heading. Forward always means where the nose points. It uses the target heading rather than the measured one. A small heading wobble during hard acceleration used to bend a long sprint sideways. The comment inside the block still says "measured"; the wiring is what counts.

**The rate limiters** (`vx_slew`, `vy_slew`, `vz_slew`, `yaw_rate_slew`) cap how quickly each target may speed up. The limits are 5 m/s² sideways and 4 m/s² vertically. Turning is capped at 0.9 rad/s², because these propellers can only twist the body weakly. Asking for more made turns overshoot badly.

**The integrators** (`x_ref`, `y_ref`, `z_ref`, `yaw_ref`) add up the speed into a target position or heading.

- x and y start at 0, so the drone holds its takeoff spot.
- z starts at 1.3 m, so the drone takes off by itself. It can never go below 0.

**The feedforward blocks** take the target's acceleration and speed and pass them to the controllers.

- `ax_ff`, `ay_ff` and `az_ff` give the acceleration. They are slightly smoothed (over 0.15 s) so a key press doesn't cause a jolt.
- `yaw_rate_ff`, `az_ff_gain` and `vz_ff_gain` scale those signals for the yaw and altitude controllers.

## Position control

This block turns "where the drone should be" into "how much to tilt".

First it takes the difference between the target and the measured position.

**PIDx and PIDy** turn that error into a corrective acceleration (P = 2, D = 2.45). The output is capped at 2.5 m/s² so a large error can't cause a dangerous tilt. There is no I term, because nothing keeps pushing the drone sideways.

The corrective acceleration is added to the feedforward acceleration from Targets. The result is the total acceleration the drone should have.

**posToTilt** turns that acceleration into a tilt angle. To accelerate sideways at a, the thrust has to lean by an angle whose tangent is a/g. It also accounts for which way the drone is facing, because "tilt forward" points in a different world direction at every heading. This block uses the measured heading, because the tilt has to match where the drone really points. The total tilt is capped at 35°, which is the DJI Mavic 3's sport-mode limit.

## Attitude control

This block makes the drone lean by the requested angles. It is the fastest loop, because everything else depends on it.

It takes the difference between the target and the measured pitch and roll. **PID Controller1** (roll) and **PID Controller2** (pitch) turn that error into a speed difference between motors (P = 2500, D = 400). Earlier, weaker gains let fast tilt changes overshoot from a 35° target to 56°.

## Yaw control

This block turns the drone to the target heading.

**The heading error is wrapped into −180° to +180° first** (block `yaw_err_wrap`). Without this, crossing the 180° mark made the error look like 360°. The drone then spun the long way round, about 2.5 turns in one test.

**PID Controller3** turns the heading error into a twisting effort.

**The damper** (block `Gain`) resists spinning, in proportion to the measured turn rate. That stops the heading from overshooting.

**The turn-rate feedforward** cancels the damper during a turn you asked for. Without it, the damper also fought every requested turn, and the drone lagged about half a second behind. Together they mean the damper only resists the difference between how fast you want to turn and how fast it is turning.

## Altitude control

This block sets the total thrust.

- **A base of 4000 rpm** is roughly the motor speed needed to hover, so the controller only has to add small corrections.
- **The PID** turns the height error into extra rpm. Its D part only looks at the measured height, not the target. That avoids a big kick at takeoff, when the target is 1.3 m but the drone is still on the ground.
- **The climb-speed feedforward** fixes a side effect of that: the D part saw the drone climbing and braked it. The feedforward cancels that braking during a climb you asked for.
- **The climb-acceleration feedforward** adds about 204 rpm per m/s² of acceleration. That number comes from thrust growing with rpm squared, close to hover speed.
- **The I part** slowly removes any leftover height error, for example if 4000 rpm isn't exactly the hover speed.

## Mixer

This block turns the four efforts (total thrust, roll, pitch, yaw) into four motor speeds.

The motors sit at front-left (M1), front-right (M2), back-left (M3) and back-right (M4). Diagonal pairs spin the same way (M1 with M4, M2 with M3), so at equal speeds their twisting cancels out.

The mixer code (`MotorMixer`) works in four steps.

**1. Tilt compensation.** When the drone leans, less of its thrust points up. The total is raised a bit so the drone doesn't sink while moving.

**2. Priority.** A motor can't spin backwards. If a command is very large, two motors would be asked to stop; thrust then collapses and the drone flips (this happened at high speed before). Like a real flight controller, the mixer serves total thrust first, then roll and pitch, then yaw. Every motor keeps at least 10% of the base speed.

**3. Mixing.** Each effort speeds up one side and slows the other.

- Roll speeds up the left motors, so the left side lifts.
- Pitch speeds up the front motors, so the nose lifts.
- Yaw speeds up one diagonal pair and slows the other. Their twisting no longer cancels, so the drone turns.

**4. Keeping total thrust exact.** Thrust grows with speed squared. Speeding two motors up and slowing two down by the same amount still adds thrust, which used to make the drone climb while turning. The four speeds are rescaled so the total thrust always equals what the altitude controller asked for.

After the mixer, the speeds are converted from rpm to rad/s for the propeller blocks, and clipped so they can't go negative. The upper limit on those blocks is never reached, so treat it as a guard against negative speeds, not a real motor limit.

## Plant (the drone itself)

Everything in this block is the physical model, not control logic.

- **The body** (`File Solid`) comes from the CAD file, with a mass of 5.43 kg.
- **The 6-DOF joint** lets the body move and rotate freely. It is also the "sensor": it reports position, orientation and turn rate.
- **The four propeller blocks** turn motor speed into thrust and twisting torque, the way a real propeller does. Their small transform blocks place each one at its motor, 21.5 cm from the centre.
- **The force blocks** (`front left`, etc.) apply each propeller's push and twist to the body.
- **The ground** (an infinite plane with contact) lets the drone sit on the floor instead of falling forever.
- **quatToEuler** turns the joint's orientation (a quaternion, which never breaks down) into the three angles the controllers use.
- **World, gravity and solver blocks** are required setup for any Simscape model.

The sensors here are perfect: exact, no noise, no delay. A real drone would have noisy sensors that need filtering.

## The flight loop (fly.m)

**Before flying**, `fly`:

- loads the model and resets all commands to zero, so the drone always starts neutral;
- loads the small Python helper that reads the keyboard;
- temporarily switches the model to a fast fixed-step solver, real-time speed and no logging, and remembers the old settings. They are always put back at the end, even after an error or Ctrl+C.

**Then it repeats about 50 times a second:**

1. **Wait 20 ms.** This also gives the simulation time to run, because MATLAB and the simulation share one thread.
2. **Read every key in one call.** The helper asks Windows which keys are physically held, so it works whichever window is in front.
3. **Work out the four speeds.** Opposite keys cancel (W and S together = 0). Holding Shift switches to Sport speeds. On a diagonal (W+D), each direction is reduced so the total speed stays the same.
4. **Send only what changed to the model.** Holding a key sends one message, not fifty a second. Updating a running model is the slowest step in the loop.
5. **Update the status line** only when something changed or once a second, because redrawing every tick slows things down. "RT x1.00" means the simulation keeps up with real time. Lower than 1 means it is falling behind.

**Esc** ends the loop, stops the simulation and restores everything.

## Tools

The `tools` folder has the helper scripts:

- **flighttest** flies 10 planned manoeuvres and reports PASS/FAIL with the measured numbers. Run it after any change.
- **checkflight** is a quick 2-second "why won't it fly" check.
- **upgradeModel** and **tidyModel** are the scripts that changed and reorganised the model. They are kept as a record.
- **setup** and **checkSetup** prepare a new computer.

## Keep in mind

The simulation is kinder than reality:

- motors respond instantly;
- sensors are perfect;
- there is no air drag on the body;
- the mass comes from CAD.

Gains that work here would need retuning on a real drone.
