# drone-cad-to-flight

CAD a drone in SOLIDWORKS, import it into Simscape Multibody, and fly it in simulation with the keyboard.

## Objectives

- CAD a drone
- Import into Simscape Multibody and simulate using Simulink
- Find safe and optimized regions of parameters for operating the drone
- Control a single block thrust
- Develop a reasonable physics environment
- Control a 4-motor device

## What's in this repo

- `fly.m` — entry point. Run `fly` and it does everything: loads the model, opens the 3D view, starts the simulation, and hands you the keyboard.
- `keypoll.py` — small helper fly.m uses to read the keyboard (works no matter which window you have open).
- models/
  - `fixYawControl.slx` — the main drone model, controlled by altitude, pitch, and roll references.
  - `fourmotor.slx` — four-motor experiment.
  - `fourmotor_correctmotor.slx` — four-motor experiment with corrected motor axes.
  - `hover model.slx` — early hover experiment.
  - `pidtest.slx` — PID tuning sandbox.
- cad/
  - `drone_final_2.STEP` — full drone assembly (neutral STEP format).
  - `body.SLDPRT`, `cap.SLDPRT`, `motor.SLDPRT`, `stand.SLDPRT`, `wing.SLDPRT` — SOLIDWORKS source parts.
- archive/
  - `updown.m` — old altitude-only controller script (replaced by fly.m).
  - `updown.slx` — its matching model.

## How to fly

1. Open MATLAB in this folder.
2. Type `fly` in the command window. Mechanics Explorer opens with the drone assembled and the simulation starts.
3. Use the keyboard:
   - Up / Down — altitude, 0.05 m per step
   - W / S — pitch, 0.5 deg per step
   - A / D — roll, 0.5 deg per step
   - Q / E — yaw, 1 deg per step (left / right)
   - Esc — stop the simulation and end the session

The current altitude, pitch, and roll show on one line in the command window while you fly. Holding a key repeats its step about every 0.1 s.

The model also has position hold: the drone automatically returns to its takeoff spot (x = 0, y = 0). Pitch and roll keys make it lean and drift while held; release and it flies back and holds.

## Good to know

- Keyboard control works even when Mechanics Explorer or any other window has focus, so you never need a separate control panel.
- Keys are captured system-wide, so avoid typing W, A, S, or D in other programs while flying.
- Ctrl+C also stops the session cleanly.
- If something misbehaves, the header comment of `fly.m` has a workflow graph and a debugging map.
