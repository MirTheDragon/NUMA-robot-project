# New version against the original

- Question: What are the speed and peak load gains against the original code?
- Context: All test walks, 12 cm circles. Simulator with 5 kg body and 0.5 kg legs, servo speed falling with load, 1 ms physics, 8 ms robot tick. Knee percentages are of half the stall torque.
- Result: 3 legs 18.3 to 23.7 cm/s, knee peak 107 to 100%. 2 legs 19.0 to 11.9 cm/s, 120 to 61%. 1 leg 4.5 to 4.4 cm/s, 110 to 59%.
- Decision: Mir asked why slow walking loads the knees more, which led to the step circle round.
- Missing: nothing.
- Runs in the CSV: 54.
