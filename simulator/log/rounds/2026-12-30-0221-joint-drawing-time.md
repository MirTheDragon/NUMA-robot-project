# Drawing time of the joint on the Pi

**Code:** d05d6d8, against f093ce8

**Question:** The joint plays choppy on the Pi, see also [the joint button](2026-12-30-0152-joint-button.md). Which part is slow, and does it reach 30 pictures a second?

**Setup:** Drawing time per picture, measured on the real Pi and its own screen, servos off, called every 33 ms. The budget is 33 ms. The boot prompt was drawing underneath in the first measurement. The same faces were also drawn off screen on a PC for 900 frames with old and new code.

## Result

| Part | f093ce8, mean ms | d05d6d8, mean ms |
|---|---|---|
| Normal eyes | 13.3 | 13.8 |
| Joint, 0 to 4 s | 41.8 | 14.3 |
| Joint, 4 to 8 s, thickest smoke | 61.1 | 15.9 |
| High eyes, 8 to 20 s | 35.6 to 37.9 | 11.4 |

- Not only the smoke was slow, also every eye with lids: SDL2_gfx sends each row of a polygon on its own. Now equal rows become one box and all boxes of a shape are sent together.
- The longest single picture with the new code took 25.9 ms.
- Idle, happy, sad, squint and red eyes are the same pixel for pixel.
- The joint now follows the clock, so slow pictures do not stretch it.

## Decision

Approved by Mir on a card, pushed as d05d6d8.

## Missing

Not timed while the robot walks, after 20 s, or for the flashing words with this code.
