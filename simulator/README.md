# NUMA simulator

Runs the robot program (`main_walkcycletest`) on a Windows or Linux PC and shows it on a 3D robot in the browser.

Double-click `start-simulator.bat`, then open http://localhost:8137 if it does not open by itself.
On Linux: `pip install ziglang`, then `python3 run.py` in this folder.
The first run downloads a C++ compiler (about 100 MB) into `.toolchain`. Python 3 is needed.

Save any robot source file and the program is rebuilt and restarted. If it does not compile, the
errors appear on the page and the last working version keeps running.

## What is real and what is simulated

The robot sources in this copy of the repository are compiled unmodified, so the commanded angles
are the ones the robot code computes. A change made on the robot itself shows up here only once it
is in this copy too. Only what they talk to is replaced:

| On the robot | Here | File |
|---|---|---|
| PCA9685 servo boards | PWM counts are recorded and sent to the page | `sim/platform.cpp` |
| 8BitDo gamepad | The page queues the same Linux input events | `sim/platform.cpp` |
| SDL face screen | Draw calls are repeated on a canvas | `sim/platform.cpp`, `sim/shim/SDL2` |
| `steady_clock` | A clock that can pause, slow down and step | `sim/shim/prelude.h` |

Joint positions come from the PWM counts. Link lengths, offsets, gear ratios and limits are read
from the compiled code by `sim/telemetry.cpp`.

## Limits of the model

- A servo gets slower with load, in a straight line from its rated speed down to a standstill at its
  stall torque. That line is an assumption. Inertia and overshoot are left out.
- The robot code sends pulses and assumes how far each servo turns. If a real joint differs, correct
  its travel in `web/calibration.js`. Only the head pan has been corrected (60 degrees, as seen on the robot).
- The vertical hip has a stiff spring: 5 kg on the knee bends it 5 degrees. The spring, the grip of the
  feet (friction 0.7) and the landing hits are estimates. Feet step up onto bumps instantly.
- Torque, jolt and power are estimates; `web/load.js` lists what is left out.
- Weights are estimates: 5 kg body and load, 0.5 kg per leg. Servo speed, torque and current
  come from the DS3240 and DS5160 datasheets at 6.8 and 8.4 V.
- The head, the lights and the top of the body are drawn by guess.

## Testing a change on the test route

"Run test route" drives the route in `sim/route.txt` with the working code and with another version
(`main` by default, any branch or commit works), in all three walk cycles. It runs faster than real
time, always on flat floor, and the same code always gives the same numbers. "Watch it" plays the
working code's run in the 3D view.

Torque, jolt, drift and IK miss are the level the worst leg stays below 99% of the time.
If you edit the route or the weights, run both versions again before comparing.

## Driving another version by hand

This runs the code from the `main` branch beside the working files, at http://localhost:8138:

    start-simulator.bat --ref main --port 8138

Load figures use springy feet and frame (see `pressure()` in `web/kinematics.js`), so a slow landing
loads a leg more gently than a fast one.

## Standard tests, split screen and dashboard

`web/tests.js` lists the 16 standard tests. Double-click `watch-simulations.bat` to play them four at a
time at 5x, calculated in 1 ms steps. Each directional test walks 10 seconds forward, left and diagonally over 5 mm bumps in fixed
places. The next part starts once the robot
stands still. `/dashboard.html` shows the results per round, from `web/results.json`. `web/benchmark.js`
runs the larger set of conditions, as a check before code is proposed.

What is still being worked on is in `ONGOING-IMPROVEMENTS.md`.

Every test round, with its figures and what was decided, is kept in [`log/`](log/README.md).
