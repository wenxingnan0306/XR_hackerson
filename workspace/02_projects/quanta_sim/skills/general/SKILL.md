---
name: quanta-sim-general
description: Safe tool order for the local Quanta X1 Pro rehearsal simulator. Read before any physical action.
---

# Quanta rehearsal tool order

These instructions apply to the rehearsal simulator. The official EX001 profile
provides its own robot tools and physical task skills.

1. Call `capture_scene` first; the three RGB views are the only current observation.
2. Use `move` to an approach pose above the target, then a second `move` down to the grasp pose. Keep each motion small; the arm is kinematic and does not need force control.
3. `grasp` closes the parallel jaws (opening 0). `release` opens them (opening 1). Verify from the returned image, not from the grasp call alone.
4. After lifting, move above the destination, lower, release, and `capture_scene` again.
5. `finish` only when the required items and basket/container are visible in the final image.

Do not use `exec_command`, `view_image`, shell, files or simulator internals. They are not robot actions and waste the episode.

<!-- Evidence index: C-QSIM-015, C-QSIM-016 -->
