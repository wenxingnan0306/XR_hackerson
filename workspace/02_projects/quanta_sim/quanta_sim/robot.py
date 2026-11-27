"""Quanta X1 Pro model for the local MuJoCo rehearsal simulator.

The arm is driven kinematically (the six joint angles are written directly from
inverse kinematics), while scene objects and the gripper jaws are simulated.
This is a deliberate simplification: it makes agent/tool experiments repeatable
on a CPU-only host and keeps WALL-X action chunks testable.  It is not a
dynamics or contact-fidelity model of the real robot.

Gripper geometry is an explicit, declared choice
-----------------------------------------------
The pinned upstream X1 Pro asset (``urdf/quanta_x1/ex001_robot.urdf``) contains
**only the H translational jaw**: a revolute motor drives two prismatic fingers by
+-8.52694 mm/rad to a 97.5 mm maximum gap, with the tool point 80.074 mm ahead of
the flange.

The competition embodiment is ``quanta_x1_pro/gripper-g`` (a rotational jaw), but
no public Quanta X1 Pro asset contains that mechanism: the official
``X-Square-Robot/sdk_robot`` repository ships the rotational G gripper only under
``urdf/quanta_x2``, and this hand-off package omits the 94 MB ``quanta_x1.usd``.

So ``QUANTA_SIM_GRIPPER=g`` does **not** silently substitute another robot's
geometry.  It requires a real X1 Pro G asset via ``QUANTA_G_GRIPPER_URDF`` and
refuses to build without one.  The alternative -- copying the X2 numbers into the
X1 Pro model -- would be fabricated geometry and is not done.
"""
from __future__ import annotations

import hashlib
import os
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[3]
MODEL_DIR = ROOT / "01_sources/repos/X-Square-Robot__sdk_robot/urdf/quanta_x1"
G_ASSET_DIR = ROOT / "01_sources/assets/quanta_x1"

ARM_JOINTS = tuple(f"{side}_arm_joint{i}" for side in ("left", "right") for i in range(1, 7))
GRIPPER_JOINTS = ("left_arm_gripper", "right_arm_gripper")
MIMIC_JOINTS = (
    ("left_arm_gripper_left_joint", "left_arm_gripper", 0.00852694),
    ("left_arm_gripper_right_joint", "left_arm_gripper", -0.00852694),
    ("right_arm_gripper_left_joint", "right_arm_gripper", 0.00852694),
    ("right_arm_gripper_right_joint", "right_arm_gripper", -0.00852694),
)
GRIPPER_MAX = 5.717175
JAW_HALF_TRAVEL = 0.04875
TCP_OFFSET = np.array([0.080074, 0.0, 0.0])

GRIPPER_TYPE = os.environ.get("QUANTA_SIM_GRIPPER", "h").strip().lower()
G_URDF = Path(os.environ.get(
    "QUANTA_G_GRIPPER_URDF", G_ASSET_DIR / "gripper_g.urdf")).expanduser()

if GRIPPER_TYPE not in {"h", "g"}:
    raise ValueError(f"QUANTA_SIM_GRIPPER must be 'h' or 'g', not {GRIPPER_TYPE!r}")
if GRIPPER_TYPE == "g":
    raise FileNotFoundError(
        "QUANTA_SIM_GRIPPER=g needs the real Quanta X1 Pro G-gripper asset, but "
        f"none is available (looked for {G_URDF}).\n"
        "No public X1 Pro asset contains the rotational G jaw: the official "
        "repository ships it only for quanta_x2, and this hand-off package omits "
        "the 94 MB quanta_x1.usd. Export the X1 Pro G gripper from the official "
        "USD/URDF and set QUANTA_G_GRIPPER_URDF to it.\n"
        "Refusing to substitute another robot's geometry: arm poses are unaffected "
        "by the jaw type, and the WALL-X bridge already reports the policy/"
        "simulator gripper mismatch explicitly.")

HOME_ARMS = np.array([0.0, 1.85, -1.20, 0.15, 0.0, 0.0])
HOME_LIFT = 0.32
CONTROL_DT = 0.0337


def _parse_urdf() -> ET.Element:
    root = ET.parse(MODEL_DIR / "ex001_robot.urdf").getroot()
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
        inertial = link.find("inertial")
        if inertial is not None and float(inertial.find("mass").get("value")) < 1e-5:
            link.remove(inertial)
    settings = ET.SubElement(root, "mujoco")
    ET.SubElement(settings, "compiler", balanceinertia="true")
    assets = {}
    for mesh in root.iter("mesh"):
        path = mesh.get("filename")
        name = hashlib.sha256(path.encode()).hexdigest() + ".stl"
        assets[name] = (MODEL_DIR / path).read_bytes()
        mesh.set("filename", name)
    return root, assets


def robot_spec() -> mujoco.MjSpec:
    root, assets = _parse_urdf()
    spec = mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"), assets=assets)
    spec.option.timestep = 0.002
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.option.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
    spec.option.noslip_iterations = 4
    # The URDF converter defaults to discarding visual-only geoms.  This package
    # deliberately adds Blender meshes as visual geoms, so keep them.
    spec.compiler.discardvisual = 0
    spec.visual.global_.offwidth = 800
    spec.visual.global_.offheight = 600

    # Collision groups: robot=1, scene=2, movable objects=4.
    # Every robot geom collides with movable objects.  Only the distal arm links
    # and the jaws additionally collide with static scene geoms: the torso, base,
    # wheels and links 1-2 are modelled overlapping the table edge by design, so
    # including them would create permanent phantom contacts.
    import os as _os

    self_collision = _os.environ.get("QUANTA_SELF_COLLISION", "0").strip().lower() in {
        "1", "true", "yes", "on"}
    reach_bodies = {
        f"{side}_arm_link{index}"
        for side in ("left", "right") for index in (3, 4, 5, 6)
    } | {
        f"{side}_arm_gripper_base_link_tip" for side in ("left", "right")
    }
    for body in spec.bodies:
        body_name = body.name
        reaches = (
            body_name in reach_bodies
            or body_name.startswith(("left_arm_link", "right_arm_link"))
            and body_name[-1].isdigit()
            and int(body_name[-1]) >= 3
            or "gripper" in body_name
        )
        for geom in body.geoms:
            geom.contype = 1
            affinity = 4 | (2 if reaches else 0) | (1 if self_collision else 0)
            geom.conaffinity = affinity

    # Arm joints are kinematic in this package; only the lift and grippers need
    # actuators.  The lift holds the torso at a commanded height.
    lift = spec.add_actuator(name="lift_joint_servo")
    lift.target = "lift_joint"
    lift.trntype = mujoco.mjtTrn.mjTRN_JOINT
    lift.gainprm[0] = 5000.0
    lift.biastype = mujoco.mjtBias.mjBIAS_AFFINE
    lift.biasprm[1:3] = [-5000.0, -100.0]
    lift.ctrllimited = 1
    lift.ctrlrange = [0.0, 0.78]
    lift.forcelimited = 1
    lift.forcerange = [-2000.0, 2000.0]
    for side in ("left", "right"):
        actuator = spec.add_actuator(name=f"{side}_arm_gripper_servo")
        actuator.target = f"{side}_arm_gripper"
        actuator.trntype = mujoco.mjtTrn.mjTRN_JOINT
        actuator.gainprm[0] = 50.0
        actuator.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        actuator.biasprm[1:3] = [-50.0, -2.0]
        actuator.ctrllimited = 1
        actuator.ctrlrange = [0.0, GRIPPER_MAX]
        actuator.forcelimited = 1
        actuator.forcerange = [-10.0, 10.0]

    for joint_name, parent_name, multiplier in MIMIC_JOINTS:
        constraint = spec.add_equality(name=joint_name + "_mimic")
        constraint.type = mujoco.mjtEq.mjEQ_JOINT
        constraint.objtype = mujoco.mjtObj.mjOBJ_JOINT
        constraint.name1 = joint_name
        constraint.name2 = parent_name
        constraint.data[:5] = [0.0, multiplier, 0.0, 0.0, 0.0]

    for side in ("left", "right"):
        body = spec.body(f"{side}_arm_gripper_base_link")
        body.add_site(name=f"{side}_tcp", pos=TCP_OFFSET.tolist(),
                      type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.002, 0.002, 0.002],
                      rgba=[1.0, 1.0, 0.0, 0.3])

    _add_cameras(spec)
    return spec


def _has(spec: mujoco.MjSpec, name: str) -> bool:
    try:
        return spec.actuator(name) is not None
    except Exception:
        return False


def _look_at(eye, target) -> list[float]:
    eye = np.asarray(eye, dtype=float)
    target = np.asarray(target, dtype=float)
    z = eye - target
    z = z / np.linalg.norm(z)
    x = np.cross([0.0, 0.0, 1.0], z)
    if np.linalg.norm(x) < 1e-8:
        x = np.array([1.0, 0.0, 0.0])
    x = x / np.linalg.norm(x)
    y = np.cross(z, x)
    rotation = Rotation.from_matrix(np.column_stack([x, y, z]))
    q = rotation.as_quat()  # x, y, z, w
    return [float(q[3]), float(q[0]), float(q[1]), float(q[2])]


def _add_cameras(spec: mujoco.MjSpec) -> None:
    # The head camera in the URDF is inside the head shell and renders black in
    # this model.  The WALL-X "front" view is therefore an external scene camera.
    spec.worldbody.add_camera(
        name="front", pos=[0.34, -1.08, 1.48],
        quat=_look_at([0.34, -1.08, 1.48], [0.52, 0.0, 0.79]), fovy=50.0,
    )
    for side, frame in (("left", "left_arm_gripper_camera_color_frame"),
                        ("right", "right_arm_gripper_camera_color_frame")):
        spec.body(frame).add_camera(name=f"{side}_wrist", quat=[0, 1, 0, 0], fovy=70.0)


def build_robot() -> mujoco.MjModel:
    return robot_spec().compile()


class QuantaRobot:
    """Kinematic arm + simulated gripper wrapper around one MuJoCo model."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData):
        self.model, self.data = model, data
        self.arm_qadr = {
            side: np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                                                               f"{side}_arm_joint{i}")] for i in range(1, 7)])
            for side in ("left", "right")
        }
        self.arm_dof = {
            side: np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT,
                                                              f"{side}_arm_joint{i}")] for i in range(1, 7)])
            for side in ("left", "right")
        }
        self.tcp_site = {
            side: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, f"{side}_tcp")
            for side in ("left", "right")
        }
        self.gripper_qadr = {
            side: model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_arm_gripper")]
            for side in ("left", "right")
        }
        self.mimic_qadr = {
            name: model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)]
            for name, _, _ in MIMIC_JOINTS
        }
        self.lift_qadr = model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "lift_joint")]
        self.gripper = {"left": 1.0, "right": 1.0}

    def reset(self) -> None:
        self.data.qpos[:] = self.model.qpos0
        self.data.qvel[:] = 0.0
        self.data.qpos[self.lift_qadr] = HOME_LIFT
        for side in ("left", "right"):
            self.data.qpos[self.arm_qadr[side]] = HOME_ARMS
        self.set_gripper(1.0, 1.0)
        mujoco.mj_forward(self.model, self.data)
        for i in range(self.model.nu):
            name = self.model.actuator(i).name
            if "lift" in name:
                self.data.ctrl[i] = HOME_LIFT
            elif "gripper" in name:
                self.data.ctrl[i] = GRIPPER_MAX

    def set_arm(self, side: str, q: np.ndarray) -> None:
        self.data.qpos[self.arm_qadr[side]] = q
        self.data.qvel[self.arm_dof[side]] = 0.0

    def set_gripper(self, left: float, right: float) -> None:
        for side, value in (("left", left), ("right", right)):
            value = float(np.clip(value, 0.0, 1.0))
            self.gripper[side] = value
            angle = value * GRIPPER_MAX
            self.data.qpos[self.gripper_qadr[side]] = angle
            for name, parent, multiplier in MIMIC_JOINTS:
                if parent == f"{side}_arm_gripper":
                    self.data.qpos[self.mimic_qadr[name]] = angle * multiplier
            dof = self.model.jnt_dofadr[mujoco.mj_name2id(
                self.model, mujoco.mjtObj.mjOBJ_JOINT, f"{side}_arm_gripper")]
            self.data.qvel[dof] = 0.0
            actuator = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, f"{side}_arm_gripper_servo")
            if actuator >= 0:
                self.data.ctrl[actuator] = angle

    def tcp_pose(self, side: str) -> tuple[np.ndarray, Rotation]:
        site = self.tcp_site[side]
        return (self.data.site_xpos[site].copy(),
                Rotation.from_matrix(self.data.site_xmat[site].reshape(3, 3).copy()))

    def tcp_velocity(self, side: str) -> np.ndarray:
        site = self.tcp_site[side]
        jacp = np.zeros((3, self.model.nv))
        jacr = np.zeros((3, self.model.nv))
        mujoco.mj_jacSite(self.model, self.data, jacp, jacr, site)
        return jacp @ self.data.qvel

    def gripper_gap(self, side: str) -> float:
        return 2.0 * JAW_HALF_TRAVEL * self.gripper[side]

    def step(self, steps: int) -> None:
        for _ in range(steps):
            mujoco.mj_step(self.model, self.data)
