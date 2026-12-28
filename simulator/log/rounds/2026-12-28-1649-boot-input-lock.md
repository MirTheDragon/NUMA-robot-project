# Boot buttons and input lock

**Code:** dc3ed76, against 4cdba15 (same robot code as 068ea7c)

**Question:** Mir: boot with A, exit with circle (B on this pad), and ignore input for about 1 s while booting. Does anything pressed while booting still reach the robot, and is the walk unchanged?

**Setup:** Scripted gamepad events at the boot prompt and just after it, simulator in fast mode. "Effect" is the time from the robot's start until its servo, light or pose output first differs from a run without input. Then the normal test route with 3, 2 and 1 legs, old against new code.

## Result

- A boots, B exits, X and Y do nothing at the prompt.
- Stick, light, movement lock, sprint toggle and height buttons, all pressed and let go within 0.9 s: no effect at all.
- A stick held from boot starts to work after 1000 ms. In the old code it did after 56 ms, and a Y press switched the light on.
- The test route has the same length and parts. It is not identical tick by tick, because the old code boots 0.2 s later in the script. Loads were not scored.

## Decision

Lock of 1 s, counted from the robot's start. Asked for and approved by Mir, and pushed.

`run.py` now presses A and then Y, so it gets past the prompt in both versions, and tests start 1.4 s after the prompt.

## Missing

Not tried on the real pad and robot. A button pressed during the lock and let go after it still counts as a click.
