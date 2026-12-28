# Crab rave, headbang, and tippy taps with the front feet up

**Code:** 36bfa9b. The walk is the same as c296e2a.

**Question:** Mir asked for a crab rave (front and back legs stay down, middle legs flail) and a headbang, then both 30% faster. Tippy taps: "lift the front legs for the entirety of the animation", then "only move tippy tap 8cm back", tilting from side to side and a bit faster. Look and height have to keep working in a dance. Does NUMA stay upright, and can slower servos do it?

**Setup:** Real program with scripted buttons, 1 ms steps, at 12.2, 18.2, 28 and 33 cm. Loads in % of the limit, which is half the stall torque, without the highest 1% of the time. Servo speed is what is asked for, in % of the datasheet speed. New here is the balance: the weight of body (5 kg) and legs (0.5 kg each), shifted by the acceleration, and how far it stays inside the feet on the floor.

## Result, standing at 28 cm

| Dance | Fastest servo | Vertical hip | Knee | Balance left |
|---|---|---|---|---|
| Crab rave, 1.17 swings per second | 65% | 78% | 19% | 13.9 cm |
| Headbang, 1.3 per second | 82% | 56% | 12% | 27.6 cm |
| Tippy taps, 8 cm back, 1.7 taps per second and foot | 50% | 131% | 32% | 3.9 cm |

- Tippy taps by distance back: 5, 8, 11, 13 cm gave 138, 124, 110, 100% on the vertical hip and 2.4, 3.8, 5.2, 6.1 cm of balance (without the larger tilt). Stopped halfway, 8 cm leaves 1.9 cm.
- Tippy taps from the boot crouch: vertical hip 167%, because the feet stand further out there.
- Tilt of 6° instead of 5° in the tippy taps: with servos at 60% speed a middle foot comes off, peaks of 210%.
- Servos at 60% speed: headbang and crab rave still make at least 98% of the moves, 86% for the flailing knees at 18.2 cm and lower. The headbang then slips up to 12 cm/s.
- No collisions, smallest gap 2.7 cm. A full look up at 18.2 cm brings the vertical hip to about 140% in most dances.

## Tried and changed

- Changing the height in a dance changed the stance, so the walk lifted front and back feet while the middle ones were in the air: only two feet left on the floor. The stance now waits until the dance is over.
- Full look plus headbang asked for 281% of the knee speed. The body now joins in with a quarter of the look in the headbang and not at all in the tippy taps. The head always looks.
- Height and look in a normal walk, at 17 to 37 cm with 5 looks: both stay as set. Only above 30 cm the body comes down to 30 for the steps and goes back up after, and a full look gives way a little where a leg cannot reach.

## Decision

Mir after the preview: "perfect [...] push it all to numa for testing". Pushed as 36bfa9b. The 5° tilt and the 20% faster taps are Claude's values for "a bit".

## Missing

Nothing ran on the real robot. Where the weight of the head and battery sits is not known, 0.7 kg extra in the head takes about 0.5 cm off the balance. The head servo and the swinging head are not in the model.
