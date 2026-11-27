# Placeholder for official hand-off documents.

The three official documents this project was built against are **not** stored in
this image:

1. `自变量黑客松深圳场—选手指南.docx` — competition guide (schedule, rules, FAQ)
2. `量子一号Pro 推理录制与三路相机.docx` — recording and three-camera workflow
3. `Wallx API + 推理教程.docx` — the full Wall-X API and harness tutorial

They belong to the organisers; keep the originals wherever the team stores them.
The extracted plain text used during development lives in
`quanta_sim_docker/docs_src/` (outside the image) for review.

Facts taken from them that the code depends on:

| Fact | Where it is enforced |
|---|---|
| API pose is the bare flange; `rotation_rpy = [roll, pitch, yaw]`, `R = Rz·Ry·Rx` | `quanta_sim/wallx.py` |
| Chunk is 32 rows at `row_dt_s = 0.0337` | `quanta_sim/wallx.py`, `harness_bridge.py` |
| Gripper ranges: G `0..1.526`, H `0..4.6` (API units) | `wallx.py`, `harness_bridge.py` |
| Robot client may point `--model-address` at our own WebSocket server | `harness_bridge.py` |
| Instruction may be rewritten per chunk to a sub-goal | `subgoal_planner.py` |
| Actions may be adjusted in the harness | `harness_bridge.py --mode clamp` |
| Live G jaw opening is 1.89 rad (physical, not the API scale) | documented in `REAL_ROBOT.md` |
| X1 Pro URDF is not public | `quanta_sim/robot.py` refuses to fake the G jaw |
| Calibration lives at `/opt/xr/config/calibration` | `REAL_ROBOT.md` |

`robot_probe.py` and `compare_fk.py` exist because the documents disagree on the
gripper scale in three places; those scripts measure the real machine instead of
assuming.
