"""One normalization of the official EX001 observation for every consumer.

The client reports the gripper in its own raw units while the environment
protocol, the tools and the model prompt all speak normalized 0=closed,
1=open.  Both the live environment and the planner proxy must publish exactly
the same numbers, so the conversion lives here instead of being repeated.
"""
from __future__ import annotations

GRIPPER_FULL_OPEN = 1.526
SIDES = ("left", "right")


def gripper_opening(raw) -> float:
    return max(0.0, min(1.0, float(raw) / GRIPPER_FULL_OPEN))


def measured_state(observation) -> dict:
    """Return the joint/pose/gripper view used by the prompt and the tools."""
    actual = observation["state"]
    extras = observation.get("extra_state") or {}
    arms = {}
    for index, side in enumerate(SIDES, start=1):
        arm = actual[f"{side}_ee"]
        raw_gripper = float(arm["gripper"])
        arms[side] = {
            "control_pose": {"position": [float(x) for x in arm["position"]],
                             "rotation_rpy": [float(x) for x in arm["rotation_rpy"]]},
            "joints": [float(x) for x in extras.get(f"follow{index}_joints", [])],
            "gripper": gripper_opening(raw_gripper),
            "gripper_raw_ex001": raw_gripper,
        }
    result = {"state_version": int(observation.get("state_version", 0)),
              "arms": arms}
    body = {}
    for name in ("head_pose", "lift", "car_pose"):
        if name in actual:
            value = actual[name]
            body[name] = value.tolist() if hasattr(value, "tolist") else value
    if body:
        result["body"] = body
    return result
