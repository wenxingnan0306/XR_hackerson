"""Load the manufacturer's Quanta X1 Pro URDF into MuJoCo for inspection."""
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parents[2]
MODEL_DIR = ROOT / "01_sources/repos/X-Square-Robot__sdk_robot/urdf/quanta_x1"


def robot_spec():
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
    return mujoco.MjSpec.from_string(ET.tostring(root, encoding="unicode"), assets=assets)


def load_robot():
    return robot_spec().compile()


def prepare_simulation(spec):
    """Add experimental servos and disable robot self-collision.

    Group 1 robot shapes interact with group 2 scene shapes. This does not
    validate self-collision and must not be treated as a physical safety model.
    """
    root = ET.parse(MODEL_DIR / "ex001_robot.urdf").getroot()
    for geom in spec.geoms:
        geom.contype, geom.conaffinity = 1, 2

    joints = {joint.get("name"): joint for joint in root.findall("joint")}
    names = ["lift_joint"]
    names += [f"{side}_arm_joint{i}" for side in ("left", "right") for i in range(1, 7)]
    names += [f"{side}_arm_gripper" for side in ("left", "right")]
    for name in names:
        joint = spec.joint(name)
        if name.endswith("_gripper"):
            joint.armature = 0.01
        limit = joints[name].find("limit")
        gain = 5000.0 if name == "lift_joint" else 8.0
        servo = spec.add_actuator(name=name + "_servo")
        servo.target = name
        servo.trntype = mujoco.mjtTrn.mjTRN_JOINT
        servo.gainprm[0] = gain
        servo.biastype = mujoco.mjtBias.mjBIAS_AFFINE
        servo.biasprm[1:3] = [-gain, -100.0 if name == "lift_joint" else -1.0]
        servo.ctrllimited = 1
        servo.ctrlrange = [float(limit.get("lower")), float(limit.get("upper"))]
        effort = float(limit.get("effort"))
        servo.forcelimited = 1
        servo.forcerange = [-effort, effort]
    for joint in root.findall("joint"):
        mimic = joint.find("mimic")
        if mimic is None:
            continue
        constraint = spec.add_equality(name=joint.get("name") + "_mimic")
        constraint.type = mujoco.mjtEq.mjEQ_JOINT
        constraint.objtype = mujoco.mjtObj.mjOBJ_JOINT
        constraint.name1 = joint.get("name")
        constraint.name2 = mimic.get("joint")
        constraint.data[:5] = [float(mimic.get("offset", "0")),
                               float(mimic.get("multiplier", "1")), 0, 0, 0]
    camera_frames = {
        "front": "camera_head_front_color_optical_frame",
        "left_wrist": "left_arm_gripper_camera_color_frame",
        "right_wrist": "right_arm_gripper_camera_color_frame",
    }
    for name, frame in camera_frames.items():
        spec.body(frame).add_camera(name=name, quat=[0, 1, 0, 0], fovy=60)
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    return spec


if __name__ == "__main__":
    model = load_robot()
    print(f"Loaded Quanta X1 Pro: {model.nq} positions, {model.nbody} bodies, {model.ngeom} geometries")
