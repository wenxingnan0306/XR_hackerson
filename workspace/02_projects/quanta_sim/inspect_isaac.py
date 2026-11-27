"""Inspect the G-gripper robot in a headless Isaac Sim session."""
from pathlib import Path

from isaacsim import SimulationApp


def main():
    app = SimulationApp({"headless": True, "width": 640, "height": 480})
    try:
        from isaacsim.core.api import World
        from isaacsim.core.prims import SingleArticulation
        from isaacsim.core.utils.stage import add_reference_to_stage
        from isaacsim.core.utils.types import ArticulationAction
        import numpy as np

        root = Path(__file__).resolve().parents[2]
        asset = root / "01_sources/assets/quanta_x1/quanta_x1.usd"
        world = World(stage_units_in_meters=1.0)
        world.get_physics_context().set_gravity(0.0)
        add_reference_to_stage(str(asset), "/World/Robot")
        robot = world.scene.add(SingleArticulation(prim_path="/World/Robot/base_link", name="quanta"))
        world.reset()
        print("QUANTA_DOF_NAMES", robot.dof_names, flush=True)
        print("QUANTA_POSITIONS", robot.get_joint_positions().tolist(), flush=True)
        indexes = [robot.get_dof_index(f"{side}_arm_gripper") for side in ("left", "right")]
        target = ArticulationAction(joint_positions=np.array([0.4, 0.4]), joint_indices=np.array(indexes))
        for _ in range(240):
            robot.apply_action(target)
            world.step(render=False)
        values = robot.get_joint_positions()
        for side in ("left", "right"):
            names = [f"{side}_arm_gripper", f"{side}_arm_gripper_left_joint", f"{side}_arm_gripper_right_joint"]
            print("QUANTA_GRIPPER", side, [float(values[robot.get_dof_index(n)]) for n in names], flush=True)
    finally:
        app.close()


if __name__ == "__main__":
    main()
