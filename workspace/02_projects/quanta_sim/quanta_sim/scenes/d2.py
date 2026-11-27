"""D2: 固定灯座上的灯泡旋下与放置 (unscrew a bulb and place it on a pad)."""
from __future__ import annotations

import mujoco
import numpy as np

from .common import (
    TABLE_TOP, Scene, add_box, add_cylinder, add_pad, add_visual_mesh, base_spec,
    compile_scene,
)

INSTRUCTIONS = {
    1: "把灯泡旋下来放到软垫圈里。",
    2: "把灯泡完全旋下来放到软垫圈里。",
    3: "把灯泡完全旋下来，放到软垫圈里。",
}
SOCKET_XY = (0.55, 0.0)
SOCKET_TOP = 0.805
PAD_XY = (0.40, -0.30)
BULB_START = np.array([SOCKET_XY[0], SOCKET_XY[1], 0.842])


def _build(case: int) -> Scene:
    spec = base_spec()
    world = spec.worldbody
    # Socket and a shallow collar.  The collar keeps the bulb centred before it
    # is grasped; the task-level screw state below prevents it being lifted
    # before enough rotation has accumulated.
    add_cylinder(world, "socket", [SOCKET_XY[0], SOCKET_XY[1], 0.762], 0.045, 0.042,
                 [0.18, 0.16, 0.14, 1.0], free=False)
    add_cylinder(world, "socket_collar", [SOCKET_XY[0], SOCKET_XY[1], SOCKET_TOP - 0.008],
                 0.052, 0.008, [0.28, 0.26, 0.24, 1.0], free=False)
    # Bulb: a sphere plus the threaded base.
    bulb = world.add_body(name="bulb", pos=list(BULB_START))
    bulb.add_freejoint()
    bulb.add_geom(name="bulb_glass", type=mujoco.mjtGeom.mjGEOM_SPHERE,
                  size=[0.034, 0.0, 0.0], mass=0.035, rgba=[0.95, 0.92, 0.78, 1.0],
                  contype=4, conaffinity=3, friction=[1.2, 0.02, 0.001])
    bulb.add_geom(name="bulb_base", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  pos=[0, 0, -0.040], size=[0.017, 0.020, 0.0], mass=0.015,
                  rgba=[0.65, 0.62, 0.55, 1.0], contype=4, conaffinity=3,
                  friction=[1.2, 0.02, 0.001])
    add_pad(world, "pad", [PAD_XY[0], PAD_XY[1], TABLE_TOP + 0.008], radius=0.05,
            rgba=(0.55, 0.55, 0.62, 1.0))
    # Similar LED bulb used by case 6; harmless in the basic cases.
    add_cylinder(world, "led_bulb", [0.45, -0.38, TABLE_TOP + 0.03], 0.028, 0.028,
                 [0.85, 0.85, 0.80, 1.0], mass=0.04, axis="y")
    add_visual_mesh(spec, "socket", "socket_visual", "socket.obj",
                    [0.20, 0.18, 0.16, 1.0])
    add_visual_mesh(spec, "bulb", "bulb_visual", "bulb.obj",
                    [0.95, 0.92, 0.78, 0.88])
    add_visual_mesh(spec, "pad", "pad_visual", "pad.obj",
                    [0.55, 0.55, 0.62, 1.0])
    add_visual_mesh(spec, "led_bulb", "led_bulb_visual", "bulb.obj",
                    [0.85, 0.85, 0.80, 0.95], scale=[0.8, 0.8, 0.8])

    return compile_scene(
        spec, f"d2_case{case}", INSTRUCTIONS[case], 2400,
        {"task": "D2", "case": case, "socket_top": SOCKET_TOP,
         "note": "Bulb rotation is tracked as a task-level screw state; the H-jaw "
                 "model is not a thread-fidelity contact model."},
        score_d2,
        [("bulb", "bulb", [0, 0, 0.0], 0.06, 0.09),
         ("led_bulb", "led_bulb", [0, 0, 0], 0.05, 0.07)],
    )


def score_d2(scene: Scene) -> dict:
    case = scene.metadata["case"]
    p = scene.body_position("bulb")
    pad = scene.body_position("pad")
    in_pad = (np.linalg.norm(p[:2] - pad[:2]) < 0.065 and p[2] < 0.83)
    socket_p = scene.body_position("socket")
    socket_ok = np.linalg.norm(socket_p[:2] - np.array(SOCKET_XY)) < 0.01
    rotations = float(scene.state.get("bulb_rotations", 0.0))
    unscrewed = bool(scene.state.get("bulb_unscrewed", False))
    criteria = {}
    if case == 1:
        criteria["grasp_secure"] = 2.0 if scene.state.get("grasp_count", 0) >= 1 else 0.0
        criteria["unscrew"] = 4.0 if unscrewed else 0.0
        criteria["in_pad"] = 3.0 if in_pad else 0.0
        criteria["no_damage"] = 1.0
    elif case == 2:
        criteria["first_rotation"] = 2.0 if rotations > 0.5 else 0.0
        criteria["regrasp_and_continue"] = 3.0 if scene.state.get("grasp_count", 0) >= 2 else 0.0
        criteria["fully_out"] = 3.0 if unscrewed else 0.0
        criteria["in_pad"] = 2.0 if in_pad else 0.0
    else:
        criteria["fully_out"] = 5.0 if unscrewed else 0.0
        criteria["in_pad"] = 3.0 if in_pad else 0.0
        criteria["socket_not_moved"] = 1.0 if socket_ok else 0.0
        criteria["no_damage"] = 1.0
    score = round(sum(criteria.values()), 2)
    return {"task": "D2", "case": case, "score": score, "criteria": criteria,
            "rotations_rad": round(rotations, 3), "bulb_position": p.round(4).tolist(),
            "in_pad": bool(in_pad), "events": list(scene.state.get("events", [])),
            "success": score >= 9.5}


def make(case: int = 1) -> Scene:
    if case not in INSTRUCTIONS:
        raise ValueError("D2 case must be 1, 2 or 3")
    scene = _build(case)
    scene.state.update({"bulb_rotations": 0.0, "bulb_unscrewed": False,
                        "grasp_count": 0, "socket_xy": np.array(SOCKET_XY)})
    return scene
