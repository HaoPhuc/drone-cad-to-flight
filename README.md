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

- `fly.m` — entry point. Run `fly`: it loads the model, opens the 3D view, starts the simulation and hands you the keyboard.
- `keypoll.py` — small helper that fly.m uses to read the keyboard (works whichever window is open).
- tools/ — scripts for testing and changing the model (run `addpath tools` first)
  - `flighttest.m` — 10 scripted test flights with PASS/FAIL; run after any model change.
  - `checkflight.m` — quick 2-second "why doesn't it fly" diagnostic.
  - `upgradeModel.m` — the script that made all model changes and tuned the gains (already applied; safe to rerun).
  - `run_flighttest.bat` — runs `flighttest` without the MATLAB window.
  - `tidyModel.m` — grouped the model into those subsystems (already applied).
  - `setup.ps1`, `checkSetup.m` — used by `setup.bat`; `checkSetup` can also be run on its own.
- `setup.bat`, `requirements.txt` — one-time setup for a new computer (see below).
- `EXPLAINATION.md` — how the model, the control loops, `fly.m` and the motor mixer work, and why.
- `CHANGES.md` — every problem so far and how it was solved.
- models/
  - `fixYawControl.slx` — the drone model. The top level reads left to right: keyboard commands (written by `fly`) → Targets → Position control → Attitude, Yaw and Altitude control → Mixer → Plant (the Simscape drone), with the measurements fed back. Double-click a block to look inside.
- cad/
  - `drone_final_2.STEP` — full drone assembly (neutral STEP format).
  - `body.SLDPRT`, `cap.SLDPRT`, `motor.SLDPRT`, `stand.SLDPRT`, `wing.SLDPRT` — SOLIDWORKS source parts.
- archive/
  - older models (`fourmotor`, `fourmotor_correctmotor`, `hover model`, `pidtest`, `updown`). The model from before 6 Dec is in git (commit `ccc9a48`).

## Setup on a new computer

You need Windows, MATLAB R2026b with Simulink, Simscape, Simscape Multibody and Simscape Driveline, Python 3.13 (64-bit, from python.org) and Java (OpenJDK 21). `requirements.txt` lists the same. There are no pip packages.

1. Download this project.
2. Double-click `setup.bat`. It installs Python and Java with `winget` if they're missing, then opens MATLAB in the background to check everything, connect Python and Java, and compile the model. Every line should say `OK`.
3. No MATLAB yet? Open a terminal as administrator (Start → type `cmd` → Run as administrator), go to the project folder with `cd`, and run:
   `setup.bat -InstallMatlab`
   This installs MATLAB R2026b and the four toolboxes from the command line. You still need a MathWorks license (for example your university's) and sign in the first time MATLAB starts.
4. If setup says it set Java, restart MATLAB once.

## How to fly

1. Open MATLAB R2026b in this folder.
2. Type `fly`. Mechanics Explorer opens and the drone takes off to 1.3 m.
3. Keys:
   - W / S — fly forward / backward (the way the nose points)
   - A / D — fly left / right (relative to the nose)
   - Up / Down — climb / descend
   - Q / E — turn left / right
   - Shift (hold) — Sport mode
   - Esc — stop

Every key is a speed: hold it to move, release it and the drone stops and holds there. Normal mode flies at 15 m/s horizontally, 6 m/s up/down and 90°/s turning. Sport mode flies at 21 m/s, 8 m/s up and 120°/s (DJI Mavic 3 class). The drone accelerates at up to 5 m/s² (about 27° of tilt), so reaching full speed takes about 3 s, as on a real drone. The speeds are the `speed.*` lines at the top of `fly.m`.

The status line shows `RT x1.00`: simulated seconds per real second. If it drops well below 1, the simulation can't keep up and everything will feel slow.

## Good to know

- Keys are read system-wide, so avoid typing W, A, S, D, Q, E in other programs while flying.
- Ctrl+C also stops the session cleanly.
- After changing the model, run `addpath tools; flighttest` before saving it.
- If something misbehaves, the header of `fly.m` has a workflow and a debugging map.
- Simulink's build files go to `build/` (ignored by git); it's safe to delete.
