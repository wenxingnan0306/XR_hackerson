"""D3: 垃圾袋自主更换 (remove the old bag and install a new one)."""
from __future__ import annotations

import mujoco
import numpy as np

from .common import (
    TABLE_TOP, Scene, add_box, add_ring_bin, add_tray, add_visual_mesh, base_spec,
    compile_scene,
)

INSTRUCTIONS = {
    1: "把旧垃圾袋取出，放进回收托盘。",
    2: "给垃圾桶套上新袋，袋口翻到桶沿外。",
    3: "把旧袋取出放进托盘，再给垃圾桶套上新袋。",
}
BIN_XY = (0.55, 0.0)
BIN_RADIUS = 0.115
BIN_HEIGHT = 0.27
TRAY_XY = (0.30, -0.35)


def _build(case: int) -> Scene:
    spec = base_spec()
    world = spec.worldbody
    add_ring_bin(world, "bin", [BIN_XY[0], BIN_XY[1], TABLE_TOP], BIN_RADIUS, BIN_HEIGHT,
                 [0.92, 0.92, 0.90, 1.0], segments=16)
    add_tray(world, "tray", [TRAY_XY[0], TRAY_XY[1], TABLE_TOP + 0.012],
             half=(0.12, 0.10, 0.012))

    # Old bag: a folded flat body with a handle and paper balls as child geoms.
    old = world.add_body(name="bag_old", pos=[BIN_XY[0], BIN_XY[1], TABLE_TOP + 0.08])
    old.add_freejoint()
    old.add_geom(name="bag_old_film", type=mujoco.mjtGeom.mjGEOM_BOX,
                 size=[0.070, 0.048, 0.006], mass=0.02,
                 rgba=[0.85, 0.88, 0.90, 0.55], contype=4, conaffinity=3,
                 friction=[1.0, 0.02, 0.001])
    old.add_geom(name="bag_old_handle", type=mujoco.mjtGeom.mjGEOM_BOX,
                 pos=[0, 0, 0.020], size=[0.018, 0.008, 0.025], mass=0.005,
                 rgba=[0.80, 0.82, 0.84, 0.8], contype=4, conaffinity=3)
    for i, (x, y, z) in enumerate([(-0.03, 0.02, 0.025), (0.02, -0.02, 0.030), (0.03, 0.03, 0.020)]):
        old.add_geom(name=f"paper_{i}", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                     pos=[x, y, z], size=[0.016, 0.0, 0.0], mass=0.004,
                     rgba=[0.96, 0.95, 0.90, 1.0], contype=4, conaffinity=3,
                     friction=[1.2, 0.02, 0.001])

    # New bag: a flat folded bag to the right of the bin.
    new = world.add_body(name="bag_new", pos=[0.72, -0.32, TABLE_TOP + 0.012])
    new.add_freejoint()
    new.add_geom(name="bag_new_film", type=mujoco.mjtGeom.mjGEOM_BOX,
                 size=[0.120, 0.120, 0.006], mass=0.03,
                 rgba=[0.85, 0.88, 0.90, 0.55], contype=4, conaffinity=3,
                 friction=[1.0, 0.02, 0.001])
    new.add_geom(name="bag_new_handle", type=mujoco.mjtGeom.mjGEOM_BOX,
                 pos=[0, 0, 0.020], size=[0.018, 0.008, 0.025], mass=0.005,
                 rgba=[0.80, 0.82, 0.84, 0.8], contype=4, conaffinity=3)
    add_visual_mesh(spec, "bin", "bin_visual", "bin.obj",
                    [0.92, 0.92, 0.90, 1.0])
    add_visual_mesh(spec, "bag_old", "bag_old_visual", "bag.obj",
                    [0.85, 0.88, 0.90, 0.60])
    add_visual_mesh(spec, "bag_new", "bag_new_visual", "bag_new.obj",
                    [0.85, 0.88, 0.90, 0.60])
    add_visual_mesh(spec, "tray", "tray_visual", "tray.obj",
                    [0.45, 0.45, 0.47, 1.0])

    return compile_scene(
        spec, f"d3_case{case}", INSTRUCTIONS[case], 2400,
        {"task": "D3", "case": case, "bin_xy": BIN_XY, "bin_radius": BIN_RADIUS,
         "bin_top": TABLE_TOP + BIN_HEIGHT,
         "note": "Bags are rigid folded proxies, not deformable cloth; coverage is "
                 "scored from the bag body pose."},
        score_d3,
        [("bag_old", "bag_old", [0, 0, 0], 0.11, 0.13),
         ("bag_new", "bag_new", [0, 0, 0], 0.11, 0.13)],
    )


def _in_tray(scene: Scene, name: str) -> bool:
    p = scene.body_position(name)
    t = scene.body_position("tray")
    return abs(p[0] - t[0]) < 0.11 and abs(p[1] - t[1]) < 0.09 and p[2] < 0.82


def _in_bin(scene: Scene, name: str) -> bool:
    p = scene.body_position(name)
    return (np.linalg.norm(p[:2] - np.array(BIN_XY)) < 0.10
            and TABLE_TOP + 0.02 < p[2] < TABLE_TOP + BIN_HEIGHT + 0.08)


def score_d3(scene: Scene) -> dict:
    case = scene.metadata["case"]
    old_in_tray = _in_tray(scene, "bag_old")
    new_in_bin = _in_bin(scene, "bag_new")
    new_p = scene.body_position("bag_new")
    rim_covered = new_in_bin and new_p[2] > TABLE_TOP + 0.16
    criteria = {}
    if case == 1:
        criteria["peel_rim"] = 3.0 if old_in_tray else 0.0
        criteria["lift_old"] = 3.0 if old_in_tray else 0.0
        criteria["in_tray"] = 3.0 if old_in_tray else 0.0
        criteria["paper_not_spilled"] = 1.0 if old_in_tray else 0.0
    elif case == 2:
        criteria["open_bag"] = 3.0 if new_in_bin else 0.0
        criteria["body_in_bin"] = 3.0 if new_in_bin else 0.0
        criteria["rim_covered"] = 4.0 if rim_covered else 0.0
    else:
        criteria["old_in_tray"] = 3.0 if old_in_tray else 0.0
        criteria["paper_not_spilled"] = 1.0 if old_in_tray else 0.0
        criteria["new_in_bin"] = 2.5 if new_in_bin else 0.0
        criteria["rim_covered"] = 3.5 if rim_covered else 0.0
    score = round(sum(criteria.values()), 2)
    return {"task": "D3", "case": case, "score": score, "criteria": criteria,
            "old_in_tray": bool(old_in_tray), "new_in_bin": bool(new_in_bin),
            "rim_covered": bool(rim_covered), "success": score >= 9.5}


def make(case: int = 1) -> Scene:
    if case not in INSTRUCTIONS:
        raise ValueError("D3 case must be 1, 2 or 3")
    return _build(case)
