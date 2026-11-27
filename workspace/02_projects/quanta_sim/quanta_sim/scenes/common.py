"""Shared geometry helpers for the D1-D3 rehearsal scenes."""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from ..robot import QuantaRobot, robot_spec

TABLE_TOP = 0.72
TABLE_CENTRE = (0.52, 0.0)
TABLE_HALF = (0.30, 0.55)
ASSET_DIR = Path(__file__).resolve().parents[2] / "assets"


@dataclass
class SceneItem:
    name: str
    body: int
    category: str
    grasp_offset: np.ndarray = field(default_factory=lambda: np.zeros(3))
    grasp_radius: float = 0.07
    max_gap: float = 0.09
    movable: bool = True


@dataclass
class Scene:
    name: str
    model: mujoco.MjModel
    data: mujoco.MjData
    robot: QuantaRobot
    items: dict[str, SceneItem]
    instruction: str
    max_steps: int
    metadata: dict
    score_fn: Callable[["Scene"], dict]
    initial_qpos: np.ndarray
    state: dict = field(default_factory=dict)

    def reset(self) -> None:
        self.data.qpos[:] = self.initial_qpos
        self.data.qvel[:] = 0.0
        self.robot.reset()
        mujoco.mj_forward(self.model, self.data)

    def score(self) -> dict:
        return self.score_fn(self)

    def body_position(self, name: str) -> np.ndarray:
        body = self.items[name].body if name in self.items else mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        if body < 0:
            raise KeyError(name)
        return self.data.xpos[body].copy()

    def body_rotation(self, name: str) -> Rotation:
        body = self.items[name].body if name in self.items else mujoco.mj_name2id(
            self.model, mujoco.mjtObj.mjOBJ_BODY, name)
        return Rotation.from_quat(np.roll(self.data.xquat[body], -1))

    def item(self, name: str) -> SceneItem:
        return self.items[name]


def base_spec():
    spec = robot_spec()
    spec.meshdir = str(ASSET_DIR)
    world = spec.worldbody
    world.add_light(pos=[0.4, -0.8, 2.6], dir=[0.0, 0.2, -1.0],
                    diffuse=[0.9, 0.9, 0.9], specular=[0.35, 0.35, 0.35])
    world.add_light(pos=[-0.8, 0.7, 2.2], dir=[0.4, -0.4, -1.0],
                    diffuse=[0.45, 0.45, 0.45], specular=[0.15, 0.15, 0.15])
    world.add_light(pos=[0.30, -1.35, 1.55], dir=[0.0, 0.35, -1.0],
                    diffuse=[0.55, 0.55, 0.55], specular=[0.20, 0.20, 0.20])
    world.add_geom(name="backdrop", type=mujoco.mjtGeom.mjGEOM_BOX,
                   pos=[1.18, 0.0, 0.78], size=[0.02, 1.7, 0.78],
                   rgba=[0.90, 0.90, 0.88, 1.0], contype=0, conaffinity=0)
    world.add_geom(name="backdrop_left", type=mujoco.mjtGeom.mjGEOM_BOX,
                   pos=[0.55, 1.35, 0.78], size=[1.0, 0.02, 0.78],
                   rgba=[0.88, 0.88, 0.86, 1.0], contype=0, conaffinity=0)
    world.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE,
                   size=[2.0, 2.0, 0.1], rgba=[0.82, 0.82, 0.82, 1.0],
                   contype=2, conaffinity=4, friction=[0.9, 0.02, 0.001])
    world.add_geom(name="table", type=mujoco.mjtGeom.mjGEOM_BOX,
                   pos=[TABLE_CENTRE[0], TABLE_CENTRE[1], 0.69],
                   size=[TABLE_HALF[0], TABLE_HALF[1], 0.03],
                   rgba=[0.72, 0.63, 0.51, 1.0],
                   contype=2, conaffinity=4, friction=[0.9, 0.02, 0.001])
    for name, pos, size in (
        ("table_edge_front", [TABLE_CENTRE[0], TABLE_CENTRE[1] - TABLE_HALF[1], 0.706],
         [TABLE_HALF[0], 0.012, 0.014]),
        ("table_edge_back", [TABLE_CENTRE[0], TABLE_CENTRE[1] + TABLE_HALF[1], 0.706],
         [TABLE_HALF[0], 0.012, 0.014]),
        ("table_edge_left", [TABLE_CENTRE[0] - TABLE_HALF[0], TABLE_CENTRE[1], 0.706],
         [0.012, TABLE_HALF[1], 0.014]),
        ("table_edge_right", [TABLE_CENTRE[0] + TABLE_HALF[0], TABLE_CENTRE[1], 0.706],
         [0.012, TABLE_HALF[1], 0.014]),
    ):
        world.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size,
                       rgba=[0.53, 0.43, 0.32, 1.0], contype=0, conaffinity=0, group=1)
    return spec


def add_box(world, name, pos, half, rgba, *, mass=0.05, friction=(1.0, 0.02, 0.001),
            free=True, category="", grasp_offset=None, grasp_radius=0.07, max_gap=0.09):
    body = world.add_body(name=name, pos=list(pos))
    if free:
        body.add_freejoint()
    body.add_geom(name=name + "_geom", type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=list(half), mass=mass, rgba=list(rgba),
                  friction=list(friction), contype=4 if free else 2,
                  conaffinity=7 if free else 4, group=3)
    return body


def add_cylinder(world, name, pos, radius, halfheight, rgba, *, mass=0.05,
                 free=True, axis="z", friction=(1.0, 0.02, 0.001)):
    body = world.add_body(name=name, pos=list(pos))
    if free:
        body.add_freejoint()
    if axis == "x":
        quat = [0.7071068, 0.0, 0.7071068, 0.0]
    elif axis == "y":
        quat = [0.7071068, 0.7071068, 0.0, 0.0]
    else:
        quat = [1.0, 0.0, 0.0, 0.0]
    body.add_geom(name=name + "_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  size=[radius, halfheight, 0.0], mass=mass, rgba=list(rgba),
                  quat=quat, friction=list(friction), contype=4 if free else 2,
                  conaffinity=3 if free else 4, group=3)
    return body


def add_basket(world, name, pos, half, rgba):
    """An open-top basket built from five collision boxes."""
    body = world.add_body(name=name, pos=list(pos))
    hx, hy, hz = half
    thickness = 0.008
    body.add_geom(name=name + "_bottom", type=mujoco.mjtGeom.mjGEOM_BOX,
                  pos=[0, 0, thickness], size=[hx, hy, thickness],
                  rgba=list(rgba), contype=2, conaffinity=4, friction=[0.8, 0.02, 0.001], group=3)
    for suffix, p, s in (
        ("front", [hx, 0, hz], [thickness, hy, hz]),
        ("back", [-hx, 0, hz], [thickness, hy, hz]),
        ("left", [0, hy, hz], [hx, thickness, hz]),
        ("right", [0, -hy, hz], [hx, thickness, hz]),
    ):
        body.add_geom(name=f"{name}_{suffix}", type=mujoco.mjtGeom.mjGEOM_BOX,
                      pos=p, size=s, rgba=list(rgba), contype=2, conaffinity=4,
                      friction=[0.8, 0.02, 0.001], group=3)
    return body


def add_ring_bin(world, name, pos, radius, height, rgba, segments=16):
    """A hollow cylindrical bin made from boxes; the top is open."""
    body = world.add_body(name=name, pos=list(pos))
    thickness = 0.008
    body.add_geom(name=name + "_bottom", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  pos=[0, 0, thickness], size=[radius, thickness, 0.0],
                  rgba=list(rgba), contype=2, conaffinity=4, friction=[0.8, 0.02, 0.001], group=3)
    for i in range(segments):
        angle = 2 * np.pi * i / segments
        # Box tangents approximate the cylinder wall.
        x, y = radius * np.cos(angle), radius * np.sin(angle)
        body.add_geom(name=f"{name}_wall{i}", type=mujoco.mjtGeom.mjGEOM_BOX,
                      pos=[x, y, height / 2],
                      size=[0.012, 2 * np.pi * radius / segments * 0.55, height / 2],
                      quat=[np.cos(angle / 2), 0.0, 0.0, np.sin(angle / 2)],
                      rgba=list(rgba), contype=2, conaffinity=4, friction=[0.8, 0.02, 0.001], group=3)
    return body


def add_pad(world, name, pos, radius=0.05, rgba=(0.55, 0.55, 0.60, 1.0)):
    body = world.add_body(name=name, pos=list(pos))
    body.add_geom(name=name + "_geom", type=mujoco.mjtGeom.mjGEOM_CYLINDER,
                  size=[radius, 0.008, 0.0], rgba=list(rgba),
                  contype=2, conaffinity=4, friction=[1.0, 0.02, 0.001], group=3)
    return body


def add_tray(world, name, pos, half=(0.12, 0.10, 0.012), rgba=(0.45, 0.45, 0.47, 1.0)):
    body = world.add_body(name=name, pos=list(pos))
    body.add_geom(name=name + "_geom", type=mujoco.mjtGeom.mjGEOM_BOX,
                  size=list(half), rgba=list(rgba),
                  contype=2, conaffinity=4, friction=[0.8, 0.02, 0.001], group=3)
    return body


def item_from_body(world, scene_items, name, body, category, **kwargs):
    return None


def compile_scene(spec, name, instruction, max_steps, metadata, score_fn, item_specs):
    model = spec.compile()
    items = register_items(model, item_specs)
    data = mujoco.MjData(model)
    robot = QuantaRobot(model, data)
    robot.reset()
    mujoco.mj_forward(model, data)
    initial_qpos = data.qpos.copy()
    scene = Scene(name=name, model=model, data=data, robot=robot, items=items,
                  instruction=instruction, max_steps=max_steps, metadata=metadata,
                  score_fn=score_fn, initial_qpos=initial_qpos)
    scene.reset()
    return scene


def body_id(model, name):
    return mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, name)


def register_items(model, specs):
    return {name: SceneItem(name=name, body=body_id(model, name), category=category,
                            grasp_offset=np.asarray(offset, dtype=float),
                            grasp_radius=radius, max_gap=max_gap)
            for name, category, offset, radius, max_gap in specs}


def add_visual_mesh(spec, body_name, mesh_name, filename, rgba,
                    pos=(0.0, 0.0, 0.0), scale=None):
    """Attach a Blender-exported visual mesh; collision stays in group 3."""
    spec.meshdir = str(ASSET_DIR)
    existing = {mesh.name for mesh in spec.meshes}
    if mesh_name not in existing:
        mesh = spec.add_mesh(name=mesh_name, file=filename)
        if scale is not None:
            mesh.scale = list(scale)
    body = spec.body(body_name)
    body.add_geom(name=body_name + "_visual", type=mujoco.mjtGeom.mjGEOM_MESH,
                  meshname=mesh_name, pos=list(pos), rgba=list(rgba),
                  contype=0, conaffinity=0, group=1)
