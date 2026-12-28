# Check before the first run on the real robot

**Code:** 5f69844 (same robot code as dc3ed76), against 6355fe1. "tweaks" are small safety changes, pushed after this round as fddcad8.

**Question:** Mir: "Its time for a test run. Do a full viability evaluation". Is the code ready for the robot, and what should change first?

**Setup:** Built with GCC 12 for 32-bit ARM. Planner, body and gamepad code run directly with a stand-in clock and gamepad. Test route with 3, 2 and 1 legs, `sudden.txt` with 3 legs and `sprint.txt`, at 18.2 cm height, 1 ms steps.

## Result

- It builds without errors for the Pi. The old `RobotController.o` stored in the repository, linked with the new code, stops the program at the start: `make` does not notice changed headers. `make clean` avoids it.
- When the gamepad drops out, the last stick and B stay in force, also after a reconnect. The original does the same.
- Right after booting all six feet step 4 cm outward, because they start at 32 cm and the crouch asks for 36 cm.
- A + Up goes on to 45 cm. Walking stays within the servo travel up to about 32 cm.
- After a sprint at full stick the planned body motion needs 35 cm and 0.73 s to stop.
- Computing time per update on the PC while walking: 1.5 µs, original 1.5 µs. At standstill it is less than the original, which prints all the time.

| Knee, average of the 10 highest parts / highest | Original | New |
|---|---|---|
| Test route, 3 legs | 91% / 115% | 78% / 94% |
| Test route, 2 legs | 82% / 115% | 49% / 59% |
| Test route, 1 leg | 94% / 159% | 43% / 59% |

Vertical hip, highest without the top 0.1%: 137 / 154 / 171% in the original, 123 / 118 / 165% now. Sprint: knee 97%, vertical hip 133%, horizontal hip 131%. No collisions. Loads with the tweaks are the same within the usual spread.

## Decision

Walking can be tried on the robot, the sprint not in the first session (Claude's advice). Mir approved the tweaks, pushed as fddcad8.

## Missing

Nothing was measured on the Pi or the robot. Open: speed of the servo bus, and how fast the Pi notices that the gamepad is gone.
