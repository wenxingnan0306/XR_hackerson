---
name: quanta-d1-d3
description: Task notes for the D1 tool sorting, D2 bulb unscrewing and D3 bag replacement scenes.
---

# D1 tool sorting

- A basket is the red/blue basket on the left/right; the target list is in the user instruction.
- Pick a visible item by its top; `move` down, `grasp`, lift, move over the correct basket, release.
- For a single continuous reach/lift/place, `vla_act` is available: it captures the
  three cameras, asks WALL-X for a 32-row action chunk and executes a short prefix.
  Use it for the coarse approach, then verify with `capture_scene`; keep `move`
  for small, precise corrections.
- Case 1: one screw kit and one tape roll into basket A. Case 2: two scissors and two pliers into A. Case 3: both baskets each receive screw kit, driver kit, two tapes, two scissors and two pliers.

# D2 bulb

- The bulb is in the fixed socket at the table centre; the soft pad is left-front.
- Grasp the bulb, rotate the gripper about the vertical axis, release and regrasp to continue the turn, then lift and place it on the pad.
- Do not lift before the thread is released; the simulator keeps it in the socket until enough rotation accumulates.

# D3 bag

- The old bag is inside the white bin; the new folded bag is to the right of the bin; the tray is left-front.
- Remove the old bag to the tray, then pick the new bag, place it over the bin rim, release and verify the rim coverage.

Use only `move`, `grasp`, `release`, `hold`, `vla_act`, `capture_scene`, `view_env_state`, `finish`.
`vla_act` runs one WALL-X action chunk; it does not declare success, so verify with `capture_scene`.

<!-- Evidence index: C-QSIM-015, C-QSIM-016 -->
