# Hip suspension, landing hits and step circle use

**Code:** 6355fe1, 34e5380, d9b8907 and trials with a gentler landing

**Question:** How hard does the knee get hit at landing, and how well are the step circles used?

**Setup:** Mir: the vertical hip is direct drive with a bit of suspension, about 5° at 5 kg, and has the fewest problems. **Knees are what break.** The model now has that spring, landing hits and dragging feet. 18.2 cm, plus 21.2 and 24.2 cm for full tilts (`-full-tilt`).

## Result

- Hardest landing on the route, original to new, 3 / 2 / 1 legs: 3.9 to 1.5, 4.0 to 1.3 and 3.3 to 1.4 N·m.
- Highest knee load with hits: 4.9 to 2.9, 5.8 to 1.7 and 6.6 to 1.9 N·m.
- Share of the time that the feet move usefully, walking straight: 85 to 88, 84 to 92 and 69 to 89%. Walking and turning together: 59 to 92, 58 to 93 and 74 to 88%.

## Decision

The suspension stays on in all later tests. Test heights moved to 18.2, 21.2 and 24.2 cm (Mir), because full tilt only works from 18 cm up. Next: larger step circles against the lost speed.

## Missing

- 5 kg and 5° come from Mir. The 30 ms damping, hit stiffness (30000 N/m), foot weight (0.25 kg) and friction (0.7) are guesses.
- What exactly breaks in the real knee, and when, is not known yet.
