"""Score the D1 Case 1 final state using simulation object poses."""
from collections import Counter

import mujoco


def contents(model, data, basket_name):
    basket_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "basket_" + basket_name)
    if basket_id < 0:
        raise ValueError("Unknown basket: " + basket_name)
    center = data.xpos[basket_id]
    result = Counter()
    for category, count in (("screw_box", 3), ("driver_box", 3), ("tape", 5),
                            ("scissors", 5), ("pliers", 5)):
        for index in range(count):
            body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"{category}_{index}")
            position = data.xpos[body_id] - center
            if abs(position[0]) < 0.09 and abs(position[1]) < 0.09 and 0.0 < position[2] < 0.11:
                result[category] += 1
    return result


def score_case_1(model, data):
    """Return a provisional 10-point score with individual criteria."""
    observed = contents(model, data, "A")
    criteria = {
        "screw_box_present": 4 if observed["screw_box"] >= 1 else 0,
        "tape_present": 4 if observed["tape"] >= 1 else 0,
        "no_extra_items": 2 if sum(observed.values()) == observed["screw_box"] + observed["tape"]
                          and observed["screw_box"] <= 1 and observed["tape"] <= 1 else 0,
    }
    return {"score": sum(criteria.values()), "criteria": criteria, "contents": dict(observed)}
