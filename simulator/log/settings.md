# Settings: what was tried and what is in use

In use = in 8d7e1f0 on `simulated-walk-cycle-improvements`. The links name the round (day-time in UTC).

| Setting | In use | Tried | What showed | Decided by | Rounds |
|---|---|---|---|---|---|
| Step circle radius | 10 cm, shorter where a leg cannot reach | 8, 10, 12, 14, 16, 18 cm | Larger is faster in the slow cycles, but loads the knee. Slip from 14, collisions at 18 | Mir | [28-0037](rounds/2026-12-28-0037-step-circle-sweep.md), [28-0247](rounds/2026-12-28-0247-step-circles.md), [28-0254](rounds/2026-12-28-0254-check-10-cm.md), [28-2320](rounds/2026-12-28-2320-standing-height-28.md) |
| Body jerk limit | 20 m/s³ | 5, 10, 20, 40 m/s³, none | 20 gives the lowest knee peaks. Stricter is worse | Mir | [28-0147](rounds/2026-12-28-0147-jerk-limit.md) |
| Foot swing jerk limit | 360 m/s³ | 140, 180, 225, 360, 720 m/s³, none | See the round | Claude, accepted by Mir | [28-0147](rounds/2026-12-28-0147-jerk-limit.md) |
| Body acceleration limit | 200 cm/s², 200 °/s² | 30 to 400 cm/s², none, own values for braking | Now that jerk and stick are limited, 90 to 400 score the same. 60 is worse | Claude's advice, accepted | [27-2353](rounds/2026-12-27-2353-full-evaluation.md), [28-0335](rounds/2026-12-28-0335-body-acceleration.md) |
| Joystick follower, up / down | 0.1 / 0.2 s | 0.1 to 0.5 s, 0.15 / 0.25 s, none | Slower does not protect better | Mir | [28-0227](rounds/2026-12-28-0227-joystick-follower.md), [28-0218](rounds/2026-12-28-0218-follower-on-the-body.md) |
| Low-pass on the stick | none | 50 to 280 ms, 40 / 120 ms and others | Works, but stops later than the follower | Mir | [27-2353](rounds/2026-12-27-2353-full-evaluation.md), [28-0155](rounds/2026-12-28-0155-stick-low-pass.md) |
| Top speed, 3 / 2 / 1 legs | 30 / 15 / 6 cm/s asked, 27 / 14 / 5.5 reached (was 25 / 12.5 / 5) | up to 40 cm/s asked | About 26 is free with 3 legs, above that feet drag | Mir | [28-0058](rounds/2026-12-28-0058-equal-speed-top-speed.md), [28-0129](rounds/2026-12-28-0129-top-speed.md), [29-0015](rounds/2026-12-29-0015-walk-30.md) |
| Foot swing speed | 56 cm/s (was 48) | 48 to 70 cm/s | Faster swings make the servos fall behind and feet drag | Claude, from the test | [28-0058](rounds/2026-12-28-0058-equal-speed-top-speed.md), [28-0129](rounds/2026-12-28-0129-top-speed.md), [29-0015](rounds/2026-12-29-0015-walk-30.md) |
| Step height | 5 cm | 15, 6, 5, 4 cm | Lower steps land softer in the simulator. On the robot 4 cm made the feet drag. 5 slips more from 25 cm height up | Mir | [27-1855](rounds/2026-12-27-1855-soft-steps.md), [27-2353](rounds/2026-12-27-2353-full-evaluation.md), [28-2024](rounds/2026-12-28-2024-height-buttons-and-foot-lift.md) |
| Stance | 36 cm at 12.2 cm, 32 cm from 15.2 cm up | 28 to 40 cm | Wide costs hip load, narrow runs out of travel when low | Mir | [27-2018](rounds/2026-12-27-2018-large-benchmark.md), [27-2313](rounds/2026-12-27-2313-pivot-stance-footing.md) |
| Tilt pivot above centre | 10 cm | 0 to 18 cm | All six feet carry at full tilt from 18 cm height | Mir | [27-2313](rounds/2026-12-27-2313-pivot-stance-footing.md) |
| Tilt, standing | 30° | 20, 30° | Works from 18 cm height | Mir | [27-2313](rounds/2026-12-27-2313-pivot-stance-footing.md), [28-0012](rounds/2026-12-28-0012-hip-suspension-landing-hits.md) |
| Tilt / twist, walking | 30° / 30° (was 0 / 10) | full, 20, 15, half, none | Tilting while legs are lifted overloads the vertical hips, up to 333% at 27 cm | Mir | [27-2006](rounds/2026-12-27-2006-round-1-turning.md), [27-2353](rounds/2026-12-27-2353-full-evaluation.md), [28-2045](rounds/2026-12-28-2045-look-while-walking.md) |
| Standing height | 12.2 cm at boot, 30 cm by A + double tap Up (was 18.2, 25, 27, then 28) | 12.2 to 30 cm | Higher spares the knees and gives room to tilt. Slip rises from 25 cm. On the robot 21 to 24 cm walked best | Mir | [27-2018](rounds/2026-12-27-2018-large-benchmark.md), [27-2353](rounds/2026-12-27-2353-full-evaluation.md), [28-2024](rounds/2026-12-28-2024-height-buttons-and-foot-lift.md), [28-2045](rounds/2026-12-28-2045-look-while-walking.md), [28-2320](rounds/2026-12-28-2320-standing-height-28.md), [29-0015](rounds/2026-12-29-0015-walk-30.md) |
| Height steps and limits | 3 cm per tap, 9.2 to 45 cm, walking up to 30 cm | 5 cm per tap, up to 30 cm | The legs are stretched at 38.7 cm | Mir, walking limit Claude | [28-2024](rounds/2026-12-28-2024-height-buttons-and-foot-lift.md), [28-2320](rounds/2026-12-28-2320-standing-height-28.md) |
| Least lift of a foot | 1 cm | 0.5, 1, 2, 3 cm, no limit on the reach | Below 1 cm the foot drags, above it more feet go astray | Claude | [28-2024](rounds/2026-12-28-2024-height-buttons-and-foot-lift.md) |
| 1-leg lift order | fixed, even pauses | 7 variants | Overlap looked good in the first test, but gave no clear gain later | Accepted by Mir | [28-0056](rounds/2026-12-28-0056-one-leg-lift-order.md), [28-0142](rounds/2026-12-28-0142-tried-and-dropped.md) |
| Sprint speed | 40 cm/s reached, 44 asked | 30 to 112 cm/s asked | 67 with the vertical hip at 107% average, 132% peak, knee 45% and 81% | Mir: 40 cm/s, the real servos are too slow for 67 (first 50, then 67) | [28-0321](rounds/2026-12-28-0321-sprint-mode.md), [28-0327](rounds/2026-12-28-0327-sprint-load.md), [28-0408](rounds/2026-12-28-0408-sprint-best.md), [28-0500](rounds/2026-12-28-0500-sprint-poses.md), [28-0540](rounds/2026-12-28-0540-sprint-60.md), [28-1306](rounds/2026-12-28-1306-symmetric-sprint.md), [28-1355](rounds/2026-12-28-1355-side-gearing.md), [28-1508](rounds/2026-12-28-1508-stretched-step-circles.md), [28-1559](rounds/2026-12-28-1559-wider-middle-feet.md), [28-1945](rounds/2026-12-28-1945-sprint-40.md) |
| Sprint foot places | 33.5 cm middle feet, corner feet 17.5 cm to the side and 26 ahead or behind | middle feet 29 to 47 cm, corner feet 11 to 28 cm to the side | Closer spares the vertical hip, but slips more and loads the knee. Slips at the start from 44 cm | Mir, with the 40 cm/s sprint (38 cm with the 67) | [28-0327](rounds/2026-12-28-0327-sprint-load.md), [28-0408](rounds/2026-12-28-0408-sprint-best.md), [28-0500](rounds/2026-12-28-0500-sprint-poses.md), [28-0540](rounds/2026-12-28-0540-sprint-60.md), [28-1306](rounds/2026-12-28-1306-symmetric-sprint.md), [28-1355](rounds/2026-12-28-1355-side-gearing.md), [28-1508](rounds/2026-12-28-1508-stretched-step-circles.md), [28-1559](rounds/2026-12-28-1559-wider-middle-feet.md), [28-1945](rounds/2026-12-28-1945-sprint-40.md) |
| Sprint height | 18.2 cm while the button is held, or higher if set, from 15 cm up | 18.2 to 27.2 cm | Taller is faster with a pose made for it: 65, 70, 77, 76 cm/s at 18, 21, 24, 27 cm | Mir, with the 40 cm/s sprint | [28-0500](rounds/2026-12-28-0500-sprint-poses.md), [28-0540](rounds/2026-12-28-0540-sprint-60.md) |
| Lead on the horizontal hip servos | none | 0 to 25 ms | Hardly any speed, up to 38% more load on them | Not in the code | [28-0500](rounds/2026-12-28-0500-sprint-poses.md) |
| Sprint acceleration | 120 cm/s², 120 °/s² | 70, 100, 120, 150, 200 cm/s² | Lower slips less and stops later. 120 chosen | Claude, accepted by Mir | [28-0327](rounds/2026-12-28-0327-sprint-load.md) |
| Sprint speed to the side | 40 cm/s asked, 38 reached | 28 to 52 cm/s asked | 40 asked gives 38. More only slips | Claude, accepted by Mir | [28-0408](rounds/2026-12-28-0408-sprint-best.md) |
| Sprint change of legs | 45 ms before landing with the ground (22 ms until 068ea7c) | 0 to 60 ms | 22 ms brakes the body less: 37 to 54 cm/s within a step, was 28 to 57 | Claude, accepted by Mir | [28-0408](rounds/2026-12-28-0408-sprint-best.md) |
| Turning speed | 45 °/s with 3 legs, 25 and 8 with 2 and 1 legs | 30, 45 °/s | 45 reached with 3 legs. The servos allow 25 with 2 legs and 8 with 1 | Mir | [28-0408](rounds/2026-12-28-0408-sprint-best.md) |
| Stick follower in the sprint | same as the walk | 0.1 / 0.2 to 0.5 / 0.8 s | Slower does not lower the loads | Claude, accepted by Mir | [28-0327](rounds/2026-12-28-0327-sprint-load.md) |
| Order of recentring after a stop | furthest feet first | nearest or furthest first | Furthest first lowers the worst knee peaks with 3 legs and the average with 1 leg. No difference with 2 | Mir | [28-0333](rounds/2026-12-28-0333-stop-order.md), [28-0345](rounds/2026-12-28-0345-stop-order-all-cycles.md) |
| Servo travel a step may ask for | 2° past the end | 30° for the hips and 2° for the knee, 2° for all | 30° sent lifted feet several cm astray when low | Claude, in the push asked for by Mir | [28-1957](rounds/2026-12-28-1957-frozen-and-stray-legs.md) |
| Slowest foot swing, longest time in the air | 25 cm/s, 1.5 s | none | Without them legs hung in the air for up to 19 s | Claude, in the push asked for by Mir | [28-1957](rounds/2026-12-28-1957-frozen-and-stray-legs.md) |
| Stance by hand | 28 to 40 cm | no limit | Beyond it the legs run out of reach | Claude, in the push asked for by Mir | [28-1957](rounds/2026-12-28-1957-frozen-and-stray-legs.md) |
| Lowest body height while stepping | 12.2 cm | 9.2 cm and up | Lower, the feet cannot lift 4 cm | Claude, in the push asked for by Mir | [28-1957](rounds/2026-12-28-1957-frozen-and-stray-legs.md) |

## Settings of the model

| Setting | Value | Where it comes from |
|---|---|---|
| Weight | body 5 kg, legs 0.5 kg each | Mir |
| Knee and horizontal hip servo | DS3240, 45 kg·cm, 0.17 s/60° at 6.8 V | Type and voltage from Mir, figures from the datasheet |
| Vertical hip servo | DS5160, 60 kg·cm, 0.13 s/60° at 8.4 V | Torque from Mir, speed from the datasheet |
| Load limit | half of stall torque | Assumption |
| Speed under load | straight line to standstill at stall | Assumption. Mir: "estimate is fine" |
| Hip suspension | 5° at 5 kg | Mir |
| Suspension damping | 30 ms | Guess |
| Friction, hit stiffness, foot weight | 0.7, 30000 N/m, 0.25 kg | Guesses |
| Collision shapes | bones 25 mm, knees 50 mm, feet 35 mm | Set on 28 December, source not noted |
| Physics step | 1 ms | [28-0045](rounds/2026-12-28-0045-physics-step.md): 0.5 to 2 ms score the same |

## Open

- No button starts the sprint since f90e874 (Mir, 28 December). Its settings above are kept in the code, unused.
- What breaks in the real knee, and when.
- First run on the real robot on 28 December: no loads or timing measured. Noise or low voltage at the servo boards is the open question, see [28-1957](rounds/2026-12-28-1957-frozen-and-stray-legs.md).
- Mir (28 December): full sprint is too fast for the real servos, so the servo speeds of the model are too optimistic.
- The simulator has not been started on Windows since the Linux change.
- The fixed beat of the sprint for the normal 3-leg walk: not tested as such.
