# drone-cad-to-flight

CAD a drone in SOLIDWORKS, import it into Simscape Multibody, and fly it
in simulation with the keyboard.

## Objectives

- CAD a drone
- Import into Simscape Multibody and simulate using Simulink
- Find safe and optimized regions of parameters for operating the drone

For control systems:
- Control a single block thrust
- Develop a reasonable physics environment
- Control 4 motor device

## Repository layout

```
fly.m                  Entry point: keyboard flight session (run `fly`)
keypoll.py             Win32 key-state polling helper used by fly.m
models/                Simulink / Simscape Multibody models
  fixYawControl.slx      Main drone model (z / pitch / roll references)
  fourmotor.slx          Four-motor experiments
  fourmotor_correctmotor.slx
  hover model.slx        Early hover experiment
  pidtest.slx            PID tuning sandbox
cad/                   Mechanical CAD
  drone_final_2.STEP     Full assembly (neutral format)
  body/cap/motor/stand/wing.SLDPRT   SOLIDWORKS source parts
archive/               Superseded experiments
  updown.m / updown.slx  Altitude-only controller (predecessor of fly.m)
```

## Flying the drone

1. Open MATLAB in this folder (models/ is put on the path by fly.m).
2. Type:

   ```matlab
   fly
   ```

   This loads and opens `fixYawControl`, opens Mechanics Explorer with the
   drone assembled, starts the simulation paced at 1x real time, and
   enters the keyboard flight loop.

3. Controls (work no matter which window has focus):

   | Key        | Action                              |
   |------------|-------------------------------------|
   | Up / Down  | Altitude (z) reference, +/- 0.05 m  |
   | W / S      | Pitch reference, +/- 0.5 deg        |
   | A / D      | Roll reference, +/- 0.5 deg         |
   | Esc        | Stop simulation and end the session |

   Current references are shown on one updating line in the command
   window. Holding a key repeats its step about every 0.1 s.

Notes and troubleshooting live in the header comment of `fly.m`
(workflow graph + debugging map). Key polling is system-wide, so avoid
typing W/A/S/D in other applications while flying.
