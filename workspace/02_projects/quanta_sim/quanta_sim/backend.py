"""uni-robot-agent environment backend for the local Quanta rehearsal scenes."""
from __future__ import annotations

import math
import os
import threading
import time
from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from uni_robot_agent.services.environment.contracts import (
    ArmCommand,
    ArmControlCapabilities,
    ArmDescription,
    CameraDescription,
    EnvironmentDescription,
    EnvironmentState,
    JointCommand,
    JointTarget,
    NativeCommand,
    PoseCommand,
    RequestRejected,
    StepReceipt,
)
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation

from .kinematics import solve_tcp
from .robot import CONTROL_DT, GRIPPER_MAX, QuantaRobot
from .scenes.common import Scene

CAMERAS = ("front", "left_wrist", "right_wrist")


@dataclass
class Attached:
    name: str
    body: int
    side: str
    rel_position: np.ndarray
    rel_rotation: Rotation


class QuantaBackend:
    """Kinematic arms, simulated objects, scalar parallel-jaw grippers."""

    def __init__(self, scene: Scene, *, episode_id: str = "quanta-sim", width: int = 800, height: int = 600):
        self.scene = scene
        self.model = scene.model
        self.data = scene.data
        self.robot: QuantaRobot = scene.robot
        self.episode_id = episode_id
        self.width, self.height = width, height
        self.steps = 0
        self.ended = False
        self.attached: Attached | None = None
        self._suppressed: dict[str, tuple[dict[int, int], dict[int, int]]] = {}
        self._renderer: mujoco.Renderer | None = None
        # One renderer per camera so parallel streams do not share a GL context.
        self._live_renderers: dict[str, mujoco.Renderer] = {}
        self._live_scene_option: mujoco.MjvOption | None = None
        self._scene_option = mujoco.MjvOption()
        self._scene_option.geomgroup[3] = 0
        self._self_collision = os.environ.get("QUANTA_SELF_COLLISION", "0").strip().lower() in {
            "1", "true", "yes", "on"}
        # Guards MjData between physics stepping and the live view renderer: the
        # two run on different threads and share one renderer context.
        self.live_lock = threading.RLock()
        self._substeps = max(1, round(CONTROL_DT / self.model.opt.timestep))

        arm_control = ArmControlCapabilities(
            commands=["pose"], pose_solver="native", rotation="full",
            gripper="continuous",
        )
        self.description = EnvironmentDescription(
            arms=[
                ArmDescription(
                    name=side, control_frame="world", rotation_radius_m=0.12,
                    grasp_site_description=(
                        "Midpoint between the two parallel H-jaw pads, 80 mm from the "
                        "gripper base along its local +X. Opening is normalized 0 closed, 1 open."
                    ),
                    joint_names=[f"{side}_arm_joint{i}" for i in range(1, 7)],
                    control=arm_control,
                )
                for side in ("left", "right")
            ],
            cameras=[CameraDescription(name=name, role=("scene" if name == "front" else "wrist"),
                                       has_depth=False, has_calibration=False)
                     for name in CAMERAS],
            control_frequency_hz=1.0 / CONTROL_DT,
            max_episode_steps=scene.max_steps,
            metadata={"task": scene.metadata.get("task"), "case": scene.metadata.get("case"),
                      "physical_hardware": False,
                      "gripper": "parallel H jaw, normalized 0..1",
                      "note": "Kinematic arm; objects are rigid-body physics; grasp is an attach model."},
        )
        self._prepare_d2()

    # -- lifecycle ---------------------------------------------------------
    def _prepare_d2(self) -> None:
        if self.scene.metadata.get("task") != "D2":
            return
        bulb = self.scene.item("bulb").body
        qadr = self.model.jnt_qposadr[self.model.body_jntadr[bulb]]
        self.scene.state["bulb_initial_qpos"] = self.data.qpos[qadr:qadr + 7].copy()
        self.scene.state["bulb_initial_rot"] = Rotation.from_quat(
            np.roll(self.scene.state["bulb_initial_qpos"][3:], -1))

    def episode_identity(self):
        return self.scene.instruction, dict(self.scene.metadata)

    def read_state(self) -> EnvironmentState:
        mujoco.mj_forward(self.model, self.data)
        arms = {}
        for side in ("left", "right"):
            p, r = self.robot.tcp_pose(side)
            q = self.data.qpos[self.robot.arm_qadr[side]].copy()
            arms[side] = {
                "control_pose": {"position": tuple(float(x) for x in p),
                                 "quaternion": tuple(float(x) for x in np.roll(r.as_quat(), 1))},
                "joints": [float(x) for x in q],
                "gripper": float(self.robot.gripper[side]),
                "gripper_command": float(self.robot.gripper[side]),
                "metadata": {"tcp_source": "mujoco_site"},
            }
        return EnvironmentState(arms=arms, state_version=self.steps,
                                native_steps=self.steps, ended=self.ended)

    def validate_commands(self, commands, mode):
        if mode not in {"pose", "joints"}:
            raise RequestRejected("Only pose and joint commands are available")
        if not commands:
            raise RequestRejected("At least one command is required")
        for command in commands:
            if isinstance(command, PoseCommand):
                if command.solver not in {"native", "dls"}:
                    raise RequestRejected("Unknown pose solver")
                arms = command.arms
            elif isinstance(command, JointCommand):
                arms = command.arms
            else:
                raise RequestRejected("Only pose or joint commands are available")
            if not arms or not set(arms) <= {"left", "right"}:
                raise RequestRejected("Commands must target left and/or right")
            for target in arms.values():
                if isinstance(target, (ArmCommand, JointTarget)):
                    if not 0 <= float(target.gripper) <= 1:
                        raise RequestRejected("Gripper must be normalized 0..1")
                    if isinstance(target, JointTarget) and len(target.joints) != 6:
                        raise RequestRejected("Joint targets need six arm angles")
                    if isinstance(target, ArmCommand):
                        q = target.pose.quaternion
                        if not np.isfinite(q).all():
                            raise RequestRejected("Pose quaternion must be finite")
                else:
                    raise RequestRejected("Unsupported arm target")

    def step_pose(self, command: PoseCommand) -> StepReceipt:
        self.validate_commands([command], "pose")
        if self.ended:
            raise RequestRejected("Episode has ended")
        qpos_target = {}
        gripper_target = {}
        for side in ("left", "right"):
            qpos_target[side] = self.data.qpos[self.robot.arm_qadr[side]].copy()
            gripper_target[side] = self.robot.gripper[side]
        for side, target in command.arms.items():
            if isinstance(target, JointTarget):
                qpos_target[side] = np.asarray(target.joints, dtype=float)
            elif isinstance(target, ArmCommand):
                p = np.asarray(target.pose.position, dtype=float)
                rot = Rotation.from_quat(np.roll(np.asarray(target.pose.quaternion, dtype=float), -1))
                qpos_target[side] = solve_tcp(self.model, self.data, self.robot, side, p, rot)
            else:
                raise RequestRejected("Unsupported arm target")
            gripper_target[side] = float(target.gripper)
        self._execute(qpos_target, gripper_target)
        return StepReceipt(accepted=True, state=self.read_state(), diagnostics={
            "physics_substeps": self._substeps, "attached": None if self.attached is None else self.attached.name,
        }, execution_outcome="none", stop_confirmed=True)

    def step_joints(self, command: JointCommand) -> StepReceipt:
        self.validate_commands([command], "joints")
        if self.ended:
            raise RequestRejected("Episode has ended")
        qpos_target = {side: self.data.qpos[self.robot.arm_qadr[side]].copy()
                       for side in ("left", "right")}
        gripper_target = {side: self.robot.gripper[side] for side in ("left", "right")}
        for side, target in command.arms.items():
            qpos_target[side] = np.asarray(target.joints, dtype=float)
            gripper_target[side] = float(target.gripper)
        self._execute(qpos_target, gripper_target)
        return StepReceipt(accepted=True, state=self.read_state(),
                           diagnostics={"physics_substeps": self._substeps},
                           execution_outcome="none", stop_confirmed=True)

    def step_native(self, command: NativeCommand) -> StepReceipt:
        raise RequestRejected("Raw native actions are unavailable")

    def preview_joints(self, commands):
        raise RequestRejected("Joint previews are unavailable")

    def _execute(self, qpos_target, gripper_target) -> None:
        with self.live_lock:
            for _ in range(self._substeps):
                for side in ("left", "right"):
                    self.data.qpos[self.robot.arm_qadr[side]] = qpos_target[side]
                    self.data.qvel[self.robot.arm_dof[side]] = 0.0
                self.robot.set_gripper(gripper_target["left"], gripper_target["right"])
                self._suppress_nearby()
                self._maybe_attach(gripper_target)
                self._update_attached()
                self._stabilize_screw()
                mujoco.mj_step(self.model, self.data)
            self.steps += 1
            mujoco.mj_forward(self.model, self.data)
            self._update_task_state()
            if self.steps >= self.scene.max_steps:
                self.ended = True

    def _gripper_command(self, targets) -> float:
        return max(float(targets["left"]), float(targets["right"]))

    def _maybe_attach(self, gripper_target) -> None:
        if self.attached is not None:
            if min(gripper_target.values()) > 0.65:
                self._detach()
            return
        closed_sides = [side for side, value in gripper_target.items() if value < 0.25]
        if not closed_sides:
            return
        best = None
        for name, item in self.scene.items.items():
            if not item.movable:
                continue
            p = self.data.xpos[item.body]
            for side in closed_sides:
                tcp, _ = self.robot.tcp_pose(side)
                distance = float(np.linalg.norm(p - tcp))
                if distance <= item.grasp_radius and (best is None or distance < best[0]):
                    best = (distance, name, side, item)
        if best is None:
            return
        _, name, side, item = best
        tcp, tcp_rot = self.robot.tcp_pose(side)
        body_rot = Rotation.from_quat(np.roll(self.data.xquat[item.body], -1))
        body_pos = self.data.xpos[item.body].copy()
        rel_pos = tcp_rot.inv().apply(body_pos - tcp)
        rel_rot = tcp_rot.inv() * body_rot
        self.attached = Attached(name, item.body, side, rel_pos, rel_rot)
        self.scene.state["grasp_count"] = int(self.scene.state.get("grasp_count", 0)) + 1
        self.scene.state.setdefault("events", []).append(
            {"event": "attach", "item": name, "side": side, "step": self.steps})
        if name == "bulb":
            self.scene.state["screw_last_yaw"] = float(tcp_rot.as_euler("xyz")[2])

    def _detach(self) -> None:
        if self.attached is not None:
            self.scene.state.setdefault("events", []).append(
                {"event": "detach", "item": self.attached.name,
                 "side": self.attached.side, "step": self.steps})
        self.attached = None

    def _suppress_nearby(self) -> None:
        """Keep the jaws from knocking a candidate away before the grasp latch."""
        for name, item in self.scene.items.items():
            if not item.movable:
                continue
            p = self.data.xpos[item.body]
            near = min(float(np.linalg.norm(p - self.robot.tcp_pose(side)[0]))
                       for side in ("left", "right")) < item.grasp_radius + 0.03
            start = self.model.body_geomadr[item.body]
            geoms = range(start, start + self.model.body_geomnum[item.body])
            if near and name not in self._suppressed:
                contype = {g: int(self.model.geom_contype[g]) for g in geoms}
                conaffinity = {g: int(self.model.geom_conaffinity[g]) for g in geoms}
                self._suppressed[name] = (contype, conaffinity)
                for g in geoms:
                    # Drop only the robot contacts while the jaws close: contype 8
                    # is "suppressed object", conaffinity 6 keeps table and other
                    # objects, and robot affinity 6 no longer matches contype 8.
                    self.model.geom_contype[g] = 8
                    self.model.geom_conaffinity[g] = 6
            elif not near and name in self._suppressed and (self.attached is None or self.attached.name != name):
                contype, conaffinity = self._suppressed.pop(name)
                for g, value in contype.items():
                    self.model.geom_contype[g] = value
                    self.model.geom_conaffinity[g] = conaffinity[g]

    def _update_attached(self) -> None:
        if self.attached is None:
            return
        item = self.scene.items.get(self.attached.name)
        if item is None:
            return
        if item.name == "bulb" and not self.scene.state.get("bulb_unscrewed", False):
            return  # screw state owns the bulb pose
        tcp, tcp_rot = self.robot.tcp_pose(self._attached_side())
        pos = tcp + tcp_rot.apply(self.attached.rel_position)
        rot = tcp_rot * self.attached.rel_rotation
        self._set_free_body(item.body, pos, rot)

    def _attached_side(self) -> str:
        # The attach model keeps the side that first touched the object.
        return "left" if self.attached is None else self.attached.side

    def _set_free_body(self, body: int, pos, rot: Rotation) -> None:
        jnt = self.model.body_jntadr[body]
        if jnt < 0 or self.model.jnt_type[jnt] != mujoco.mjtJoint.mjJNT_FREE:
            return
        qadr = self.model.jnt_qposadr[jnt]
        self.data.qpos[qadr:qadr + 3] = pos
        self.data.qpos[qadr + 3:qadr + 7] = np.roll(rot.as_quat(), 1)
        dof = self.model.jnt_dofadr[jnt]
        self.data.qvel[dof:dof + 6] = 0.0

    def _stabilize_screw(self) -> None:
        if self.scene.metadata.get("task") != "D2":
            return
        if self.scene.state.get("bulb_unscrewed", False):
            return
        bulb = self.scene.item("bulb")
        q0 = self.scene.state["bulb_initial_qpos"]
        if self.attached is None or self.attached.name != "bulb":
            self._set_free_body(bulb.body, q0[:3], Rotation.from_quat(np.roll(q0[3:], -1)))
            return
        tcp, tcp_rot = self.robot.tcp_pose(self._attached_side())
        yaw = float(tcp_rot.as_euler("xyz")[2])
        last = self.scene.state.get("screw_last_yaw", yaw)
        delta = math.atan2(math.sin(yaw - last), math.cos(yaw - last))
        self.scene.state["screw_last_yaw"] = yaw
        rotations = float(self.scene.state.get("bulb_rotations", 0.0)) + delta
        self.scene.state["bulb_rotations"] = rotations
        threshold = 2 * math.pi if self.scene.metadata["case"] == 1 else 4 * math.pi
        if abs(rotations) >= threshold:
            self.scene.state["bulb_unscrewed"] = True
        rot = self.scene.state["bulb_initial_rot"] * Rotation.from_euler("z", rotations)
        # Keep the bulb in the socket until the thread is fully released.
        self._set_free_body(bulb.body, q0[:3], rot)

    def _update_task_state(self) -> None:
        # Hook kept for task-specific side effects; the D1/D2/D3 scorers read
        # the MuJoCo body poses directly.
        return None

    def capture(self, cameras=None, *, high_resolution=False) -> CapturedObservation:
        names = list(CAMERAS) if cameras is None else list(cameras)
        if not names or len(names) != len(set(names)) or set(names) - set(CAMERAS):
            raise RequestRejected("Select unique configured cameras")
        if self._renderer is None:
            self._renderer = mujoco.Renderer(self.model, height=self.height, width=self.width)
            self._apply_render_flags(self._renderer)
        frames = {}
        with self.live_lock:
            for name in names:
                self._renderer.update_scene(self.data, camera=name,
                                            scene_option=self._scene_option)
                rgb = self._renderer.render().copy()
                frames[name] = CameraFrame(rgb=rgb)
            state = self.read_state()
        return CapturedObservation(self.episode_id, self.steps, time.time(),
                                   state.model_dump(mode="json"), frames,
                                   terminated=self.ended)

    def _live_option(self) -> mujoco.MjvOption:
        """Render options for the live view.

        ``QUANTA_LIVE_QUALITY=smooth`` (default) hides the decorative Blender
        meshes (group 1). The physics proxies still draw the same objects, so the
        view stays truthful while skipping ~11k triangles; ``full`` draws them.
        """
        quality = os.environ.get("QUANTA_LIVE_QUALITY", "smooth").strip().lower()
        if quality == "full":
            return self._scene_option
        if self._live_scene_option is None:
            option = mujoco.MjvOption()
            option.geomgroup[3] = 0          # hidden collision proxies stay hidden
            option.geomgroup[1] = 0          # decorative meshes off in smooth mode
            self._live_scene_option = option
        return self._live_scene_option

    def render_live(self, camera: str = "front") -> bytes:
        """Render one PNG frame of the *current* state for a live view.

        The URA run console is a recorder: it polls archived snapshots twice a
        second and only gains a frame at tool boundaries, so a long ``move`` looks
        frozen there.  This path renders the same ``MjData`` continuously, which
        is what makes motion visible while a tool is still running.

        Each thread gets its own renderer: a MuJoCo GL context is not shareable
        across threads, and separate contexts let several camera streams render in
        parallel instead of queueing behind one.
        """
        if camera not in CAMERAS:
            raise RequestRejected("Unknown camera")
        with self.live_lock:
            renderer = self._live_renderers.get(camera)
            if renderer is None:
                width = int(os.environ.get("QUANTA_LIVE_WIDTH", "448"))
                height = int(round(width * 0.75))
                renderer = mujoco.Renderer(self.model, height=height, width=width)
                self._apply_render_flags(renderer)
                self._live_renderers[camera] = renderer
            option = self._live_option()
            renderer.update_scene(self.data, camera=camera, scene_option=option)
            rgb = renderer.render().copy()
        from PIL import Image

        import io as _io

        buffer = _io.BytesIO()
        Image.fromarray(rgb).save(buffer, format="JPEG", quality=80)
        return buffer.getvalue()

    @staticmethod
    def _apply_render_flags(renderer) -> None:
        """Apply the render-quality switches that dominate software rendering.

        Shadow mapping alone costs roughly 12x in OSMesa (892 ms -> 73 ms for a
        three-camera capture at 800x600), so live monitoring turns it off by
        default. Set QUANTA_RENDER_SHADOWS=1 for pretty, slower frames.
        """
        flags = renderer.scene.flags
        want_shadows = os.environ.get("QUANTA_RENDER_SHADOWS", "0").strip().lower() in {
            "1", "true", "yes", "on"}
        flags[mujoco.mjtRndFlag.mjRND_SHADOW] = want_shadows
        if os.environ.get("QUANTA_RENDER_REFLECTIONS", "0").strip().lower() not in {"1", "true", "yes", "on"}:
            flags[mujoco.mjtRndFlag.mjRND_REFLECTION] = False

    def finish(self, reason: str, status: str | None = None) -> dict:
        self.ended = True
        score = self.scene.score()
        return {"task_success": bool(score.get("success")), "score": score,
                "native_steps": self.steps, "reason": reason,
                "collisions": self.collision_report()}

    def collision_report(self) -> dict:
        """Summarise deep penetrations so an episode cannot silently tunnel.

        The arms are kinematic, so MuJoCo detects these contacts but cannot
        stop them; reporting is the only honest signal available here.
        """
        mujoco.mj_forward(self.model, self.data)
        counts = {"robot_object": 0, "robot_scene": 0, "robot_self": 0,
                  "object_object": 0, "object_scene": 0}
        worst = 0.0
        for index in range(self.data.ncon):
            contact = self.data.contact[index]
            kinds = sorted((int(self.model.geom_contype[contact.geom1]),
                            int(self.model.geom_contype[contact.geom2])))
            depth = float(-contact.dist) if contact.dist < 0 else 0.0
            if depth <= 0:
                continue
            worst = max(worst, depth)
            if kinds == [1, 4]:
                counts["robot_object"] += 1
            elif kinds == [1, 2]:
                counts["robot_scene"] += 1
            elif kinds == [1, 1]:
                counts["robot_self"] += 1
            elif kinds == [4, 4]:
                counts["object_object"] += 1
            elif kinds == [2, 4]:
                counts["object_scene"] += 1
        penetrating = sum(value for key, value in counts.items()
                          if key in ("robot_object", "robot_scene", "object_object"))
        return {"counts": counts, "max_penetration_m": round(worst, 5),
                "penetrating_contacts": penetrating, "self_collision_enabled": self._self_collision}

    def close(self) -> None:
        self._detach()
        for name, (contype, conaffinity) in list(self._suppressed.items()):
            for g, value in contype.items():
                self.model.geom_contype[g] = value
                self.model.geom_conaffinity[g] = conaffinity[g]
        self._suppressed.clear()
        if self._renderer is not None:
            self._renderer.close()
            self._renderer = None
        for renderer in self._live_renderers.values():
            renderer.close()
        self._live_renderers.clear()
