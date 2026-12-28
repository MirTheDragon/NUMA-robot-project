# Joystick follower

- Question: Which follower setting is best?
- Context: Up to 12 sudden-move walks (432 moves) per setting with 3 legs. sudden5 to sudden12 are extra walks made from fixed random seeds, not in the repository. Simulator with 5 kg body and 0.5 kg legs, servo speed falling with load, 1 ms physics, 8 ms robot tick. Knee percentages are of half the stall torque.
- Result: Every setting is clearly better than no filter. Knee differences between settings are mostly noise. 0.1/0.2 s stops in 0.23 s, the low-pass in 0.32 s.
- Decision: Claude suggested 0.1 s up and 0.2 s down, Mir accepted (02:34 UTC).
- Missing: nothing.
- Runs in the CSV: 184.
