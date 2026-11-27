"""Compare the G-jaw USD and URDF arm kinematics in a local simulation."""
from pathlib import Path

from isaacsim import SimulationApp


def main():
    app = SimulationApp({"headless": True, "width": 640, "height": 480})
    try:
        import numpy as np
        import mujoco
        from pxr import UsdPhysics
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
        from isaacsim.core.utils.stage import add_reference_to_stage, get_current_stage
        from isaacsim.core.utils.types import ArticulationAction
        from scipy.spatial.transform import Rotation
        import import_robot
        import kinematics

        root = Path(__file__).resolve().parents[2]
        world = World(stage_units_in_meters=1.0)
        world.get_physics_context().set_gravity(0.0)
        add_reference_to_stage(str(root / "01_sources/assets/quanta_x1/quanta_x1.usd"), "/World/Robot")
        anchor = UsdPhysics.FixedJoint.Define(get_current_stage(), "/World/anchor")
        anchor.CreateBody1Rel().SetTargets(["/World/Robot/base_link"])
        robot = world.scene.add(SingleArticulation(prim_path="/World/Robot/base_link", name="quanta"))
        frames = {side: SingleXFormPrim(f"/World/Robot/{side}_arm_gripper_base_link")
                  for side in ("left", "right")}
        world.reset()
        model = import_robot.prepare_simulation(import_robot.robot_spec()).compile()
        data = mujoco.MjData(model)
        configurations = ([0, 0, 0, 0, 0, 0], [0, 0.15, -0.15, 0, 0, 0],
                          [0, 0.30, -0.30, 0, 0, 0], [0.2, 0.5, -0.4, 0.1, 0.2, -0.2])
        for target_joints in configurations:
            names = [f"{side}_arm_joint{i}" for side in ("left", "right") for i in range(1, 7)]
            indexes = [robot.get_dof_index(name) for name in names]
            target = np.tile(target_joints, 2)
            command = ArticulationAction(joint_positions=target, joint_indices=np.asarray(indexes))
            for _ in range(180):
                robot.apply_action(command)
                world.step(render=False)
            measured = robot.get_joint_positions()
            for side in ("left", "right"):
                ids, _ = kinematics.arm_indices(model, side)
                data.qpos[model.jnt_qposadr[ids]] = [measured[robot.get_dof_index(f"{side}_arm_joint{i}")]
                                                       for i in range(1, 7)]
            mujoco.mj_forward(model, data)
            for side in ("left", "right"):
                usd_pos, usd_quat = frames[side].get_world_pose()
                pose = kinematics.ee_pose(model, data, side)
                usd_rotation = Rotation.from_quat(np.roll(usd_quat, -1))
                rot_error = np.linalg.norm((usd_rotation * pose.rotation.inv()).as_rotvec())
                print("FK_COMPARISON", target_joints, side, "offset", (usd_pos - pose.position).tolist(),
                      "rotation_error_rad", float(rot_error), flush=True)
    except Exception:
        import traceback
        traceback.print_exc()
        raise
    finally:
        app.close()


if __name__ == "__main__":
    main()
