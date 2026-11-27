"""Apply simultaneous Cartesian targets to the local MuJoCo position servos."""
import math

import mujoco
import numpy as np

from kinematics import solve_ee


class SimulatorExecutor:
    def __init__(self, model, data):
        self.model = model
        self.data = data
        self._elapsed = 0.0
        self._steps = 0

    def apply_frame(self, left, right, left_gripper, right_gripper, duration=0.0337):
        """Solve both arms before moving, then advance one shared simulation clock.

        Targets use world-frame gripper-base EE poses. Gripper values are in
        the current model's own motor units. This class does not translate G
        commands to the H-jaw model.
        """
        if not math.isfinite(duration) or duration <= 0:
            raise ValueError("duration must be positive and finite")
        commands = {}
        for side, pose, gripper in (("left", left, left_gripper), ("right", right, right_gripper)):
            q = solve_ee(self.model, self.data, side, pose)
            for index, value in enumerate(q, start=1):
                commands[f"{side}_arm_joint{index}_servo"] = float(value)
            commands[f"{side}_arm_gripper_servo"] = float(gripper)

        ctrl = self.data.ctrl.copy()
        for name, value in commands.items():
            index = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if index < 0 or not np.isfinite(value):
                raise ValueError(f"invalid actuator or command: {name}")
            lower, upper = self.model.actuator_ctrlrange[index]
            if not lower <= value <= upper:
                raise ValueError(f"{name} target outside actuator limits")
            ctrl[index] = value

        self.data.ctrl[:] = ctrl
        self._elapsed += duration
        target_steps = round(self._elapsed / self.model.opt.timestep)
        count = target_steps - self._steps
        start_time = self.data.time
        for _ in range(count):
            mujoco.mj_step(self.model, self.data)
        self._steps = target_steps
        if (not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all()
                or not math.isclose(self.data.time, start_time + count * self.model.opt.timestep,
                                    abs_tol=1e-8)):
            raise RuntimeError("simulation became unstable or reset during execution")
        return count
