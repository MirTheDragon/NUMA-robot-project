# 1-leg overlap and first steps

- Question: Do overlapping lifts or shorter or quicker first steps help?
- Context: ov = the next leg lifts while the last one lands. l3 to l85 = shorter first steps. quick = quick steps until the rhythm is even. Simulator with 5 kg body and 0.5 kg legs, servo speed falling with load, 1 ms physics, 8 ms robot tick. Knee percentages are of half the stall torque.
- Result: No clear gain from overlap or shorter first steps. Quick steps helped the 1-leg start but not 2 groups.
- Decision: Claude dropped overlap and shorter first steps, and kept quick steps for walk cycles with more than 2 groups.
- Missing: runs of two forms of "all feet down while braking" (one no gain, one worse: knee 161%), whose files were overwritten.
- Runs in the CSV: 21.
