# Test and development log

Every test round of the walking code: what was asked, how it was tested, what came out, what was decided and why.
**Look here before testing a setting**, it may have been tried already.

| Where | What |
|---|---|
| [settings.md](settings.md) | Per setting: values tried, value in use, who decided, and the round to read |
| [rounds/](rounds/) | One page (.md) and the figures (.csv) per round. File names start with date and time in UTC |
| [data/](data/) | Raw measurements of the first day, as they came out of the simulator |
| `find.py` | Search in the figures and pages |

## Searching

    python3 find.py knee_peak --setting "step circle"     rows about step circles, with the knee peak columns
    python3 find.py --test sudden --legs 3                every sudden-stick test with 3 legs at a time
    python3 find.py --code 12b816c                        everything measured with one version
    python3 find.py --text suspension                     pages that mention a word

## Rounds

| Round (UTC) | What | Led to |
|---|---|---|
| 27 Dec 18:41 | [First baseline of the original code](rounds/2026-12-27-1841-first-baseline.md) | Fix bugs, try softer steps |
| 27 Dec 18:55 | [Soft steps and bug fixes](rounds/2026-12-27-1855-soft-steps.md) | Keep the softer landing |
| 27 Dec 19:35 | [Test route with the real weights](rounds/2026-12-27-1935-test-route-real-weights.md) | Improve turns next |
| 27 Dec 20:06 | [Round 1: turning, real servos and gear ratios](rounds/2026-12-27-2006-round-1-turning.md) | New base |
| 27 Dec 20:18 | [Large benchmark: height, stance and look](rounds/2026-12-27-2018-large-benchmark.md) | Stand higher, 32 cm wide |
| 27 Dec 20:50 | [Round 2: level body, steps limited by reach](rounds/2026-12-27-2050-round-2-level-body.md) | Replaced round 1 |
| 27 Dec 22:11 | [Strain per leg and joint](rounds/2026-12-27-2211-leg-strain.md) | Move the tilt pivot |
| 27 Dec 23:13 | [Tilt pivot, stance and footing](rounds/2026-12-27-2313-pivot-stance-footing.md) | Pivot 10 cm, stance 36 to 32 cm |
| 27 Dec 23:53 | [Full evaluation of the new settings (round 3)](rounds/2026-12-27-2353-full-evaluation.md) | Approved as d9b8907 |
| 28 Dec 00:12 | [Hip suspension, landing hits and step circle use](rounds/2026-12-28-0012-hip-suspension-landing-hits.md) | Keep the suspension in the model |
| 28 Dec 00:24 | [Computing time per update](rounds/2026-12-28-0024-computing-time.md) | Light enough |
| 28 Dec 00:37 | [Step circle size, 8 to 18 cm](rounds/2026-12-28-0037-step-circle-sweep.md) | 12 cm, later replaced |
| 28 Dec 00:45 | [Size of the physics step and playback speed](rounds/2026-12-28-0045-physics-step.md) | 1 ms steps, 5x playback |
| 28 Dec 00:55 | [Reference: original against 12 cm step circles](rounds/2026-12-28-0055-reference-12-cm.md) | Reference to check against |
| 28 Dec 00:56 | [Lift order of the 1-leg walk](rounds/2026-12-28-0056-one-leg-lift-order.md) | Fixed lift order |
| 28 Dec 00:58 | [Loads at equal speed, and what limits the top speed](rounds/2026-12-28-0058-equal-speed-top-speed.md) | 25 / 12.5 / 5 cm/s |
| 28 Dec 01:00 | [Dip in body speed when the legs change over](rounds/2026-12-28-0100-speed-at-changeover.md) | Smooth the changeover |
| 28 Dec 01:11 | [Cloud simulator against the laptop](rounds/2026-12-28-0111-reference-check.md) | Tests moved to the cloud |
| 28 Dec 01:19 | [Slowdown when the legs change over](rounds/2026-12-28-0119-body-speed-dip.md) | Foot swings only once it is up |
| 28 Dec 01:29 | [Top speed with 3 legs](rounds/2026-12-28-0129-top-speed.md) | 25 / 12.5 / 5 cm/s |
| 28 Dec 01:42 | [1-leg overlap and first steps](rounds/2026-12-28-0142-tried-and-dropped.md) | No overlap, no shorter first steps |
| 28 Dec 01:44 | [Full check before the stick filter](rounds/2026-12-28-0144-check-before-filter.md) | Look into the stop |
| 28 Dec 01:47 | [Jerk limits](rounds/2026-12-28-0147-jerk-limit.md) | Body jerk 20 m/s³ |
| 28 Dec 01:55 | [Low-pass on the sticks](rounds/2026-12-28-0155-stick-low-pass.md) | Replaced by the follower |
| 28 Dec 01:57 | [Faster return after a stop](rounds/2026-12-28-0157-return-to-centre-speed.md) | Left as it was |
| 28 Dec 02:01 | [Full check with the low-pass](rounds/2026-12-28-0201-check-with-low-pass.md) | Replaced by the follower |
| 28 Dec 02:18 | [Smoothing on the body instead of the stick](rounds/2026-12-28-0218-follower-on-the-body.md) | Follower on the joystick only |
| 28 Dec 02:27 | [Joystick follower](rounds/2026-12-28-0227-joystick-follower.md) | 0.1 s up, 0.2 s down |
| 28 Dec 02:29 | [Full check with the follower](rounds/2026-12-28-0229-check-with-follower.md) | Shown for approval |
| 28 Dec 02:37 | [New version against the original](rounds/2026-12-28-0237-against-the-original.md) | Try shorter steps |
| 28 Dec 02:47 | [Step circle radius](rounds/2026-12-28-0247-step-circles.md) | 10 cm |
| 28 Dec 02:54 | [Check of 10 cm circles before the push](rounds/2026-12-28-0254-check-10-cm.md) | Pushed as 12b816c |
| 28 Dec 03:21 | [Sprint mode](rounds/2026-12-28-0321-sprint-mode.md) | 50 cm/s, lower the peaks first |
| 28 Dec 03:27 | [Lower loads in the sprint](rounds/2026-12-28-0327-sprint-load.md) | Feet closer, gentler acceleration |
| 28 Dec 03:33 | [Which feet to recentre first after a stop](rounds/2026-12-28-0333-stop-order.md) | Suggested for the normal walk |
| 28 Dec 03:35 | [Peak body acceleration](rounds/2026-12-28-0335-body-acceleration.md) | Hardly matters from 0.9 m/s² up, 2 m/s² stays |
| 28 Dec 03:45 | [Stop order, all walk cycles](rounds/2026-12-28-0345-stop-order-all-cycles.md) | Better with 3 legs and 1 leg, approved and pushed |
| 28 Dec 04:00 | [Sprint with the new stop order](rounds/2026-12-28-0400-sprint-check.md) | Pushed at 50 cm/s |
| 28 Dec 04:08 | [Smoother sprint in every direction, faster turning, fastest stance](rounds/2026-12-28-0408-sprint-best.md) | Pushed as f19dbcd. Fastest 64 cm/s |
| 28 Dec 04:10 | [Sprint over higher bumps, speed within a step](rounds/2026-12-28-0410-sprint-bumps.md) | Fine up to 10 mm, speed swings with every step |
| 28 Dec 04:33 | [Speed at which the eyes squint](rounds/2026-12-28-0433-squint-speed.md) | On above 28, off below 26 cm/s, pushed |
| 28 Dec 05:00 | [Fastest sprint pose, sideways servos driven harder](rounds/2026-12-28-0500-sprint-poses.md) | Fastest 77 cm/s, 60 cm/s at the present hip load. Not in the code |
| 28 Dec 05:40 | [Sprint at 60 cm/s, standing taller](rounds/2026-12-28-0540-sprint-60.md) | Proposed, waiting for Mir |
| 28 Dec 13:06 | [Fastest sprint pose, made symmetric](rounds/2026-12-28-1306-symmetric-sprint.md) | 75 cm/s ahead and back, was 77 and 71. Not in the code |
| 28 Dec 13:55 | [Normal stance with faster side joints](rounds/2026-12-28-1355-side-gearing.md) | 75 cm/s with side joints 1.4 times as fast. Needs other gears |
| 28 Dec 15:08 | [Front and back step circles further out](rounds/2026-12-28-1508-stretched-step-circles.md) | 2.5 cm further out: 84 cm/s with a lower knee load. Needs other gears |
| 28 Dec 15:59 | [Middle feet further out, present gears, and servo power](rounds/2026-12-28-1559-wider-middle-feet.md) | 60 to 72 cm/s from 32 to 47 cm, slips from 44 cm. 67 cm/s at 38 cm, pushed as 068ea7c. Limited by servo speed, not power |
| 28 Dec 16:49 | [Boot buttons and input lock](rounds/2026-12-28-1649-boot-input-lock.md) | A boots, B exits, input ignored for 1 s. Pushed as dc3ed76 |
| 28 Dec 18:29 | [Check before the first run on the real robot](rounds/2026-12-28-1829-before-first-robot-run.md) | Walk is ready to try, sprint later. Tweaks pushed as fddcad8 |
| 28 Dec 18:47 | [Face change on X + Up](rounds/2026-12-28-1847-face-button.md) | Never stops the robot by accident. Pushed as 7880ca5 |
| 28 Dec 18:53 | [Happy and sad emotes](rounds/2026-12-28-1853-emotes.md) | Never stop the robot, same drawing time as the normal eyes. Pushed as 37db630 |
| 28 Dec 19:57 | [Frozen and stray legs on the real robot](rounds/2026-12-28-1957-frozen-and-stray-legs.md) | Servo boards could get stuck, legs were asked beyond their reach. Fixed and pushed as 2d32a90 |
| 28 Dec 19:45 | [Sprint at 40 cm/s with servo speed to spare](rounds/2026-12-28-1945-sprint-40.md) | The real servos are too slow for 67. 40 cm/s pushed as 8d7e1f0, still 36 with servos 30% slower |
| 28 Dec 20:24 | [Height buttons, higher steps, and the slip at 15.2 cm](rounds/2026-12-28-2024-height-buttons-and-foot-lift.md) | 5 cm per tap, double tap to 25 cm, 5 cm foot lift, slip fixed. Pushed as 020eb82 |
| 28 Dec 20:45 | [Look around fully while walking, at 27 cm](rounds/2026-12-28-2045-look-while-walking.md) | Full look in the walk, vertical hips far over their limit during it. Pushed as 50660be |
| 28 Dec 21:15 | [Twenty wiggles and dances](rounds/2026-12-28-2115-dances.md) | All within the servo limits in the simulator. Mir picked four, pushed as 393616f, on circle since f90e874 |
| 28 Dec 22:09 | [Boot screen with closed eyes](rounds/2026-12-28-2209-boot-screen.md) | Eyes open slowly at boot, walk unchanged. Pushed as 6634be3, then opening in 2 s without a jump as 6c4b414 |
| 28 Dec 23:20 | [Standing height 28 cm, taps of 3 cm, step circles checked](rounds/2026-12-28-2320-standing-height-28.md) | Circles are 10 cm in use, shorter only where a leg cannot reach. Pushed as c296e2a |
| 28 Dec 23:40 | [Crab rave, headbang, tippy taps with the front feet up](rounds/2026-12-28-2340-crab-rave-headbang.md) | Balance is tight in the tippy taps, 4 cm. Height and look now work in a dance. Pushed as 36bfa9b |
| 29 Dec 00:15 | [Walk at up to 30 cm/s, standing height 30 cm](rounds/2026-12-29-0015-walk-30.md) | 27 cm/s reached ahead, curves 20% quicker. Knees stall to the side if servos are 30% slow. Pushed as d1cd962 |
| 29 Dec 01:00 | [Headbob while standing and walking](rounds/2026-12-29-0100-headbob.md) | Body moves half as far in a walk, up to 12% more vertical hip load at 28 cm. Pushed as e56dcf7 |
| 29 Dec 01:14 | [More aggressive bop](rounds/2026-12-29-0114-aggressive-bop.md) | Twice as deep, vertical hip 61% of the limit at 28 cm. Pushed as 5498d53 |
| 30 Dec 01:52 | [Joint emote on X + double tap Up](rounds/2026-12-30-0152-joint-button.md) | One tap still changes the face, 0.45 s later. Pushed as 3b771ee |
| 30 Dec 02:10 | [Flashing words on X + double tap Down](rounds/2026-12-30-0210-flashing-words.md) | One tap still plays sad, 0.45 s later. The face goes on where it was. Pushed as 177539d |
| 30 Dec 02:21 | [Drawing time of the joint on the Pi](rounds/2026-12-30-0221-joint-drawing-time.md) | Thickest smoke 16 ms per picture, was 61. Pushed as d05d6d8 |

## Versions

| Commit | What |
|---|---|
| 6355fe1 | Original code, `main` |
| d7977a9 | Original with bug fixes |
| 01b32c4 | Soft steps |
| 7522b07 | Round 1: full steps in turns |
| 34e5380 | Round 2: level body, steps limited by reach |
| d9b8907 | Round 3: new settings, 8 cm step circles |
| 046ceeb | 12 cm step circles |
| d1048fb | Same robot code as 046ceeb, with the simulator added |
| b75ac75 | Smooth walk: jerk limits, joystick follower, 10 cm step circles |
| 12b816c | Same robot code, simulator also on Linux, sudden stick tests |
| 823717c | After a stop, the furthest-out feet go back first |
| cedda21 | Sprint mode: hold B, double tap B keeps it on |
| cf77f1d | Eyes only: squint at high speed, red eyes on double tap Minus. The walk is the same as cedda21 |
| f19dbcd | Smoother sprint in every direction, turning 45 °/s |
| 068ea7c | Sprint at 67 cm/s, body at 24.2 cm while the button is held, middle feet at 38 cm |
| dc3ed76 | Boot with A, exit with B, 1 s input lock. The walk is the same as 068ea7c |
| fddcad8 | Stops when the gamepad drops out, X stops, height limits, no steps at boot. The walk is practically the same as 068ea7c |
| 7880ca5 | Face change on X + Up instead of double tap Minus. The walk is the same as fddcad8 |
| 37db630 | Happy and sad emotes on X + Right and X + Down. The walk is the same as fddcad8 |
| 2d32a90 | Servo boards recover by themselves, legs stay within reach, no leg hangs in the air |
| 8d7e1f0 | Sprint slowed to 40 cm/s at 18.2 cm height |
| 020eb82 | 5 cm height steps up to 45 cm, double tap up to 25 cm, 5 cm foot lift, no slip at 15.2 cm |
| 50660be | Full look while walking, double tap up to 27 cm |
| 393616f | Four dances on Plus + arrows, walk the same as 50660be |
| f90e874 | Dances on B + arrows, sprint off the gamepad. Sprint tests need 393616f or older |
| 6634be3 | Boot screen: closed eyes under the instructions, open slowly. The walk is the same as f90e874 |
| 6c4b414 | Boot screen: eyes open in 2 s and end on the first idle frame. The walk is the same as f90e874 |
| c296e2a | Height taps of 3 cm, double tap up to 28 cm |
| 36bfa9b | Crab rave, headbang, new tippy taps, look and height work in a dance. The walk is the same as c296e2a |
| e56dcf7 | Headbob on a tap of B. The walk without it is the same as c296e2a |
| eef40ac | Dance buttons: B + Up headbang, double tap Up bop, Left hello wave, double tap Left crab rave |
| 5498d53 | More aggressive bop. The walk is unchanged |
| d1cd962 | Top speed 30 cm/s, foot swing 56 cm/s, double tap up to 30 cm |

"Trial" and "patch" mean code that was only tried out and is not in this repository, so it cannot be looked up.
From 28 December 01:11 UTC on, a column `part` says which section of a walk a row covers. "whole walk" is the total.

## When can two figures be compared?

Only with the same test, height and model. The model of the robot changed along the way:

| Since (UTC) | Change |
|---|---|
| 27 Dec, 19:35 | Body 5 kg plus 0.5 kg per leg, was 3 kg in total |
| 27 Dec, 20:06 | Real servos and gear ratios. Loads before this are not comparable |
| 27 Dec, 23:26 | Vertical hip counted as 60 kg·cm, was 70. The CSV files use 60 wherever scores were saved |
| 28 Dec, 00:01 | Spring in the vertical hip, landing hits and dragging feet |
| 28 Dec, 00:50 | Servos get slower under load, 1 ms steps |

100% load is half of a servo's stall torque. `_load_pct` and `_99_pct` leave out the highest 1% of the time, `_peak_pct` does not.
All figures come from the simulator, except the drawing times of 30 December, which were measured on the Pi of the robot.

## Adding a round

1. Run `python3 find.py` for the setting first, and name earlier results in the new page.
2. Copy the headings of an existing page to `rounds/<date>-<UTC time>-<short-name>.md`: code, question, setup, result, decision (who and why), missing.
3. Save the figures as a `.csv` with the same name, one row per run. The first columns are always
   `code,legs,test,height_cm,setting,value`, then the measures with their unit in the name. The last column is `kept`:
   `raw` for a score saved by the simulator, `summary` for a figure copied from a report. More files may add a word to the name.
4. Add a line to the table above and update `settings.md`.
5. Write down what was not measured. Do not fill gaps.

Robot code that is not approved yet stays out of the log: describe settings and results only.
