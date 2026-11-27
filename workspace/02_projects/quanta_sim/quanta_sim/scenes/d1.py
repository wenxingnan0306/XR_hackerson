"""D1: 实训营工具包分拣与配套 (tool-kit sorting and kitting)."""
from __future__ import annotations

import mujoco
import numpy as np

from .common import (
    TABLE_TOP, Scene, add_basket, add_box, add_cylinder, add_visual_mesh, base_spec,
    compile_scene,
)

CATEGORIES = ("screw_box", "driver_box", "tape", "scissors", "pliers")
INSTRUCTIONS = {
    1: "往 A 篮放 1 套螺丝套装、1 卷双面胶。",
    2: "往 A 篮放 2 把剪刀、2 把剥线钳。",
    3: "两个篮子各放：螺丝套装 1、螺丝批套装 1、双面胶 2、剪刀 2、剥线钳 2。",
}
TARGETS = {
    1: {"A": {"screw_box": 1, "tape": 1}, "B": {}},
    2: {"A": {"scissors": 2, "pliers": 2}, "B": {}},
    3: {"A": {"screw_box": 1, "driver_box": 1, "tape": 2, "scissors": 2, "pliers": 2},
        "B": {"screw_box": 1, "driver_box": 1, "tape": 2, "scissors": 2, "pliers": 2}},
}


def _build(case: int) -> Scene:
    spec = base_spec()
    world = spec.worldbody
    add_basket(world, "basket_A", [0.28, 0.14, TABLE_TOP], [0.12, 0.12, 0.075],
               [0.80, 0.12, 0.12, 1.0])
    add_basket(world, "basket_B", [0.28, -0.14, TABLE_TOP], [0.12, 0.12, 0.075],
               [0.12, 0.25, 0.80, 1.0])

    # Five categories in five rows.  Dimensions are provisional stand-ins for
    # the measured props; they are deliberately small enough for the H jaws.
    for i in range(3):
        add_box(world, f"screw_box_{i}", [0.46 + 0.06 * i, -0.30, TABLE_TOP + 0.014],
                [0.028, 0.020, 0.012], [0.80, 0.86, 0.92, 0.65], mass=0.08)
        add_box(world, f"driver_box_{i}", [0.46 + 0.06 * i, -0.18, TABLE_TOP + 0.016],
                [0.029, 0.022, 0.014], [0.12, 0.12, 0.13, 1.0], mass=0.12)
    for i in range(5):
        add_cylinder(world, f"tape_{i}", [0.44 + 0.06 * i, -0.06, TABLE_TOP + 0.014],
                     0.026, 0.012, [0.92, 0.87, 0.65, 1.0], mass=0.06)
        add_box(world, f"scissors_{i}", [0.44 + 0.06 * i, 0.06, TABLE_TOP + 0.008],
                [0.012, 0.050, 0.006], [0.70, 0.18, 0.16, 1.0], mass=0.04)
        add_box(world, f"pliers_{i}", [0.44 + 0.06 * i, 0.18, TABLE_TOP + 0.009],
                [0.013, 0.050, 0.007], [0.22, 0.25, 0.28, 1.0], mass=0.06)

    add_visual_mesh(spec, "basket_A", "basket_visual", "basket.obj",
                    [0.80, 0.12, 0.12, 1.0])
    add_visual_mesh(spec, "basket_B", "basket_visual", "basket.obj",
                    [0.12, 0.25, 0.80, 1.0])
    for i in range(3):
        add_visual_mesh(spec, f"screw_box_{i}", "screw_box_visual", "screw_box.obj",
                        [0.82, 0.88, 0.95, 0.55])
        add_visual_mesh(spec, f"driver_box_{i}", "driver_box_visual", "driver_box.obj",
                        [0.10, 0.10, 0.12, 1.0])
    for i in range(5):
        add_visual_mesh(spec, f"tape_{i}", "tape_visual", "tape.obj",
                        [0.88, 0.80, 0.58, 1.0])
        add_visual_mesh(spec, f"scissors_{i}", "scissors_visual", "scissors.obj",
                        [0.75, 0.18, 0.15, 1.0])
        add_visual_mesh(spec, f"pliers_{i}", "pliers_visual", "pliers.obj",
                        [0.22, 0.25, 0.28, 1.0])

    specs = []
    for name, category in [(f"{c}_{i}", c) for c in CATEGORIES for i in range(3 if c in ("screw_box", "driver_box") else 5)]:
        specs.append((name, category, [0, 0, 0], 0.110, 0.115))
    for name, category, offset, radius, gap in specs:
        if category in ("scissors", "pliers"):
            specs = [(n, c, o, r, 0.045 if c in ("scissors", "pliers") else g)
                     for n, c, o, r, g in specs]
            break

    return compile_scene(
        spec, f"d1_case{case}", INSTRUCTIONS[case], 2400,
        {"task": "D1", "case": case, "targets": TARGETS[case],
         "note": "Provisional prop dimensions; not measured from the official kit."},
        score_d1, specs,
    )


def _in_basket(scene: Scene, item_name: str, basket: str) -> bool:
    p = scene.body_position(item_name)
    c = scene.body_position("basket_" + basket)
    return abs(p[0] - c[0]) < 0.11 and abs(p[1] - c[1]) < 0.11 and c[2] - 0.03 < p[2] < c[2] + 0.16


def _contents(scene: Scene, basket: str) -> dict[str, int]:
    result = {category: 0 for category in CATEGORIES}
    for name, item in scene.items.items():
        if item.category in result and _in_basket(scene, name, basket):
            result[item.category] += 1
    return result


def score_d1(scene: Scene) -> dict:
    case = scene.metadata["case"]
    a = _contents(scene, "A")
    b = _contents(scene, "B")
    target = TARGETS[case]
    criteria = {}
    if case in (1, 2):
        for category, count in target["A"].items():
            criteria[f"A_{category}"] = round(4.0 if a[category] >= count else 0.0, 2)
        extra = sum(max(0, a[c] - target["A"].get(c, 0)) for c in CATEGORIES)
        criteria["A_no_extra"] = 2.0 if extra == 0 and sum(a.values()) == sum(target["A"].values()) else 0.0
    else:
        for basket, observed, wanted in (("A", a, target["A"]), ("B", b, target["B"])):
            ok = all(observed[c] == wanted.get(c, 0) for c in CATEGORIES)
            criteria[f"{basket}_list_correct"] = 4.5 if ok else 0.0
        criteria["table_not_disturbed"] = 1.0 if all(
            scene.body_position(name)[2] > TABLE_TOP - 0.05 for name in scene.items) else 0.0
    score = round(sum(criteria.values()), 2)
    return {"task": "D1", "case": case, "score": score, "criteria": criteria,
            "A": a, "B": b, "success": score >= 9.5}


def make(case: int = 1) -> Scene:
    if case not in INSTRUCTIONS:
        raise ValueError("D1 case must be 1, 2 or 3")
    return _build(case)
