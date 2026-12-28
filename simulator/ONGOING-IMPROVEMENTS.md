# Ongoing improvements to the walking code

State of 28 December 2026. Places in the robot code that are still being worked on are marked
`IN PROGRESS`. All figures come from the simulator, at a body height of 18.2 cm, not from the robot.

## What this branch has now

- Feet lift, swing and land gently, and the body speeds up and brakes gradually.
- Turning and curves step ahead along the curve, with full steps.
- Step circles with a radius of 12 cm for every walk cycle (`stepAreaRadius_` in `PathPlanner.hpp`).
- A stance of 36 cm in the crouch, narrowing to 32 cm when standing up. The body tilts around a point
  10 cm above its centre.
- A + double-tap Up stands up to 18.2 cm, A + double-tap Down goes back to the crouch.

Against the original code on the same test route:

| | 3 legs at a time | 2 legs | 1 leg |
|---|---|---|---|
| Highest knee load, % of its limit | 109 to 88 | 120 to 70 | 114 to 81 |
| Highest horizontal hip load, % | 74 to 47 | 87 to 36 | 84 to 38 |
| Highest vertical hip load, % | 147 to 112 | 158 to 135 | 189 to 181 |
| Distance, cm | 510 to 673 | 532 to 439 | 518 to 173 |
| Average power, W | 34 to 32 | 25 to 28 | 24 to 27 |

The limit is half of what the servo can hold at standstill. With 2 legs and 1 leg the new code is
slower and uses a little more power.

## Being worked on

1. **Jerk limit** (`updateBodyMotion`, `limitSwing`, `computeFootHeights`). Only accelerations are
   limited now, so a push still starts and stops at once. A limit has to be worked out from the servos
   and the legs, and tested for the body, the swing, the lift and the landing.
2. **Slowdown at the changeover** (`limitSwing`, `updateBodyMotion`). With 3 legs the code asks for an
   even speed, but the simulated body drops about 10% for a moment when the feet land. The likely
   cause: a foot lands standing still under a body that moves on. With 2 legs the asked speed itself
   varies by about 15%, and with 1 leg it drops up to 46%, because the body waits for the swinging leg.
3. **Lift order with 1 leg at a time** (`selectNextGroupToLift`). The order depends on how the walk
   started. A fixed order, together with lifting while the last foot is landing, makes the forward
   speed more even (from 12% to 7% variation).
4. **Top speed** (`maxRobotSpeedCmPerSec`, `maxSwingSpeed`). Wanted: one top speed for 3 legs, and a
   simple fraction of it for 2 legs and 1 leg. The hip and knee servos already reach their rated speed
   during a swing, so a faster swing alone makes feet slip and land harder.
5. **Collisions.** Every run checks bones (25 mm), knees (50 mm) and feet (35 mm) for contact. With
   12 cm circles none has been found so far. Full tilts and turning at 18.2, 21.2 and 24.2 cm still
   have to be checked. From 16 cm circles on, legs touch each other in turns.

Tried settings that did not make it are left out of this branch.
