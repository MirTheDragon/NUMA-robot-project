# Which feet to recentre first after a stop, all walk cycles

- Question: Does lifting the furthest-out group first after a stop, instead of the nearest one, also help with 2 legs and 1 leg and at other heights?
- Context: Follows round 2026-12-28-0333. 12b816c with 10 cm circles. stops1 to stops4 are walks with 18 stops each at uneven moments, made from fixed random seeds, not in the repository. 18.2 cm: 72 stops per walk cycle, 15.2, 21.2 and 24.2 cm: 36 each. Also sudden to sudden4, the normal walk and bumps. Simulator with 5 kg body and 0.5 kg legs, servo speed falling with load, 1 ms physics, 8 ms robot tick. Knee percentages are of half the stall torque.
- Result: 3 legs at 18.2 cm: the 10 worst stops average 84% instead of 100%, 0 instead of 3 of 72 over the limit. At the other heights the 10 worst are 4 to 5 points lower. 1 leg: the average stop is 6 points lower at every height. 2 legs: no clear difference. The plain sudden walks do not change with 3 legs, and only within the noise with 2 legs and 1 leg. 96 runs without a collision.
- Decision: Claude suggested it, Mir approved it (03:59 UTC).
- Missing: nothing.
- Runs in the CSV: 96.
