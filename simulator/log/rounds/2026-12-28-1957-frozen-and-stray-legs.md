# Frozen and stray legs on the real robot

**Code:** 1b8313f as "before", 2d32a90 as "after", 6355fe1 as "original".

**Question:** First run on the real robot. Mir: "legs go off in weird directions sometimes and the ik seems to freeze". The servos stay powered and rigid but stop updating. The log of the robot held 242 failed writes to the servo boards. What causes it, and does the simulator use the angles of the robot code?

**Setup:** Random driving with the planner and body code, 40 runs of 1 minute per mode, foot places worked out from the PWM counts. The same with noisy sticks, 300 runs per mode. The real PCA9685.c against a model of the three chips, with resets, broken transfers and wrong bits. The whole program under ThreadSanitizer. Loads: sudden.txt, route.txt and sprint.txt.

## Result: servo boards

A write that starts one register too far runs past the last channel and wraps into the MODE1 register (NXP datasheet). That clears the auto increment. The board then confirms every write but its outputs keep their last values, until the program restarts. One wrong bit in the start address is enough. Board 0x41 drives all knees and horizontal hips, 0x42 all vertical hips, so half of each leg freezes. Mir confirmed that this is what it looked like. Not yet proven on the robot.

| 5 minutes of walking | Before: angles wrong | Before: boards stuck at the end | After: angles wrong | After: stuck |
|---|---|---|---|---|
| 1 wrong bit in 100000 bytes | 0.00% | 0 of 3 | 0.00% | 0 |
| 1 in 10000 | 60.6% | 2 of 3 | 0.02% | 0 |
| 1 in 1000 | 94.1% | 3 of 3 | 0.21% | 0 |
| 1 in 100 transfers breaks off | 0.17% | 0 of 3 | 0.00% | 0 |
| 1 in 5 transfers breaks off | 3.84% | 0 of 3 | 0.83% | 0 |

A board that resets stays off in the old code and comes back at the next update in the new code. Bytes per update: about 200 before, 134 after, checks included.

## Result: legs out of reach or hanging

Lifted feet more than 1 cm / 3 cm away from where the planner wants them:

| Random driving | Original | Before | After |
|---|---|---|---|
| Walking and changing height | 39.5% / 25% | 18.2% / 6.6% | 1.2% / 0.0% |
| Also looking around | not listed | 14.2% / 4.6% | 1.0% / 0.0% |
| Also changing the stance | not listed | 28.8% / 19.5% | 1.7% / 0.1% |

- Longest time a leg hung in the air: 23.4 s in the original, 18.7 s before, 1.5 s after.
- The stick follower went up to 1.82 times full stick after quick moves. Now 1.00. The body never ran away.
- No crash, NaN or deadlock found. The gamepad thread wrote the shared state without its lock, fixed.
- The original code has the reach faults, the hanging legs and the board fault too.

## Result: loads

Average of the 10 highest knee parts / highest, in % of the limit:

| Test | Before | After |
|---|---|---|
| sudden, 3 legs, 12.2 cm | 62 / 73 | 55 / 59 |
| sudden, 3 legs, 18.2 cm | 90 / 112 | 90 / 112 |
| sudden, 2 legs, 12.2 cm | 54 / 57 | 50 / 53 |
| sudden, 2 legs, 18.2 cm | 63 / 69 | 61 / 67 |
| sudden, 1 leg, 12.2 cm | 58 / 63 | 52 / 56 |
| sudden, 1 leg, 18.2 cm | 55 / 64 | 60 / 77 |
| route, 3 legs, 18.2 cm | 69 / 95 | 68 / 92 |
| sprint | 79 / 87 | 79 / 87 |

The vertical hip at 12.2 cm with 3 legs went from 170 to 133%. No collisions. At 12.2 cm the walk covers 5 to 9% less ground.

## Result: does the simulator use the angles of the code?

Yes. Over 511,182 leg servo angles in four routes, the angle the simulator works out from the PWM counts differs by 0.13° on average and 0.30° at most from the angle the code asks for, which is the rounding of the pulse. With 10° added to one knee servo in the robot code, that knee servo moved 10.0° in the simulator and its foot 1.5 cm, and the other five legs did not change. What the simulator does not show: writes that get lost or damaged on the way to the boards.

## Decision

Mir (2026-12-28): "push the fixes and driver retries and ill go test it". Pushed as 2d32a90.

## Missing

- Later on the same evening the 5 V supply of the Raspberry Pi dropped too low for about 4 s, and five writes failed at that moment on all three boards. The Pi also powers the board chips, so low voltage can cause the failed writes too. In the model, all boards silent for 4 s and then reset: the new code has them back at the next update, the old code never.
- Where the noise comes from, and whether this was the cause on the robot. The new code writes "[Servo] ... lost its settings" to its log each time it repairs a board.
- One set of runs per load figure, so small differences are within the usual spread.
- No 32-bit build in this round. The computing time was not measured.
