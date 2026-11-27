"""Action-block contract shared by the EX001 bridge and offline tools."""

import numpy as np


# API units. The client maps these to the physical gripper's scale.
GRIPPER_MAX = {
    "quanta_x1_pro": 1.526,
    "quanta_x1_pro/gripper-g": 1.526,
    "quanta_x1_pro/gripper-h": 4.6,
    "teletwin_desktop/gripper-g": 1.526,
    "teletwin_desktop/gripper-h": 4.6,
}
HORIZON = 32


def validate_actions(actions: dict, embodiment: str, return_body: dict) -> None:
    if not isinstance(actions, dict) or not {"left_ee", "right_ee"} <= actions.keys():
        raise ValueError("API reply lacks both arm action blocks")
    if embodiment not in GRIPPER_MAX:
        raise ValueError("unsupported embodiment")
    for arm in ("left_ee", "right_ee"):
        block = actions[arm]
        if not isinstance(block, dict):
            raise ValueError(f"invalid action block: {arm}")
        for key, shape in (("position", (HORIZON, 3)), ("rotation_rpy", (HORIZON, 3)),
                           ("gripper", (HORIZON,))):
            values = np.asarray(block.get(key), dtype=float)
            if values.shape != shape or not np.isfinite(values).all():
                raise ValueError(f"invalid actions: {arm}.{key}")
            if key == "gripper" and ((values < 0).any() or (values > GRIPPER_MAX[embodiment]).any()):
                raise ValueError(f"gripper out of range: {arm}")
    for switch, action in (("car_pose", "velocity_decomposed_odom"),
                           ("head_pose", "head_pose"), ("lift", "lift")):
        if return_body.get(switch) is False and action in actions:
            raise ValueError(f"API returned disabled action: {action}")
