# Look around fully while walking, at 27 cm

**Code:** 50660be, against 020eb82 with the same 27 cm height.

**Question:** Mir, after a run on the robot: "new preset pose can move up another 2cm. For some reason looking arround with right stick is limited when walking. remove that limit."

**Setup:** 3 legs, full stick ahead for 8 s at 27 cm with the look stick held at full, 1 ms steps. The highest 1% of the time is left out. Random driving with looks, 40 runs of 1 minute per height, foot places from the PWM counts.

## Result: loads

Look while walking, in degrees of turn / tilt at full stick. 10 / 0 was in use, 30 / 30 is the same as when standing.

| Look | Turn / tilt | Speed cm/s | Slip cm/s | Knee | Vertical hip |
|---|---|---|---|---|---|
| none | 10 / 0° | 24.4 | 13 | 78% | 114% |
| none | 30 / 30° | 24.4 | 13 | 78% | 114% |
| side | 10 / 0° | 24.3 | 19.2 | 78% | 121% |
| side | 15 / 15° | 24.2 | 25.5 | 77% | 134% |
| side | 20 / 20° | 24.1 | 33.9 | 76% | 157% |
| side | 30 / 30° | 23.5 | 49.4 | 75% | 242% |
| up | 10 / 0° | 24.0 | 13.5 | 76% | 129% |
| up | 15 / 15° | 24.4 | 15.7 | 84% | 126% |
| up | 20 / 20° | 24.2 | 17.9 | 84% | 282% |
| up | 30 / 30° | 20.4 | 31.8 | 72% | 213% |
| down | 10 / 0° | 24.4 | 15.2 | 77% | 119% |
| down | 15 / 15° | 23.4 | 37.7 | 72% | 214% |
| down | 20 / 20° | 22.4 | 42.7 | 83% | 260% |
| down | 30 / 30° | 18.9 | 41.4 | 88% | 333% |
| 80% up and side | 10 / 0° | 23.9 | 20.6 | 74% | 124% |
| 80% up and side | 15 / 15° | 24.3 | 18.1 | 95% | 126% |
| 80% up and side | 20 / 20° | 23.9 | 26.2 | 98% | 216% |
| 80% up and side | 30 / 30° | 13.3 | 28.9 | 58% | 201% |

With 1 leg at a time at 27 cm the vertical hip goes from 126 to 132% up to 134 to 258%. 200% is the stall torque.

## Result: stray feet

Lifted feet more than 1 cm / 3 cm astray while walking:

| Height | 10 / 0 | 30 / 30 | 30 / 30, body straightens when a foot is out of reach (chosen) |
|---|---|---|---|
| 17.2 cm | 0.99 / 0.00% | 4.54 / 0.93% | 0.88 / 0.05% |
| 22.2 cm | 0.00 / 0.00% | 1.61 / 0.53% | 0.01 / 0.00% |
| 27 cm | 0.00 / 0.00% | 1.05 / 0.49% | 0.02 / 0.01% |
| 30 cm | 0.00 / 0.00% | 1.21 / 0.96% | 0.10 / 0.08% |

Straightening at 0.25, 0.5 and 1.0° per update was tried. 1.0 is a little better on stray feet, but gives about twice as many quick servo moves. The steps shorten from 10 to 7 cm for a look straight up or down and to 4 cm for a diagonal one.

## Decision

Mir: "remove that limit", then "Push new version to git". Pushed as 50660be with the full 30°. Mir was told that the vertical hips go far over their limit, with 15° as the way back.

## Missing

- How the hips hold up on the robot.
- Collisions were not checked in this round.
