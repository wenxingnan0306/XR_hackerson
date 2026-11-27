"""Build an offline E27 collision scene from a supplied, local robot URDF."""

import hashlib
from collections import Counter
from pathlib import Path
from xml.etree import ElementTree

import mujoco
import numpy as np

from e27_transfer import HeldBulb, _quaternion


HELD_BULB_GEOM = "__e27_held_bulb"
HELD_BULB_BODY = "__e27_held_bulb_frame"


def _mesh_file(filename, urdf_root, package_roots):
    if filename.startswith("package://"):
        package, separator, relative = filename.removeprefix("package://").partition("/")
        if not separator or package not in package_roots:
            raise ValueError(f"no local package root for collision mesh {filename!r}")
        root = package_roots[package]
    elif "://" not in filename:
        root, relative = urdf_root, filename
    else:
        raise ValueError(f"collision mesh must come from a declared local directory: {filename!r}")
    result = (root / relative).resolve()
    if not result.is_relative_to(root) or not result.is_file():
        raise ValueError(f"collision mesh is missing or outside its declared root: {filename!r}")
    return result


def _load_spec(path, package_roots):
    try:
        tree = ElementTree.parse(path)
    except ElementTree.ParseError as error:
        raise ValueError(f"invalid resolved URDF: {error}") from error
    root = tree.getroot()
    if root.tag != "robot":
        raise ValueError("expected a resolved URDF with a robot root")
    names = Counter(item.get("name") for item in root.findall("link/collision") if item.get("name"))
    fixed_links = {child.get("link") for child in root.findall("joint[@type='fixed']/child")}
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
        for index, collision in enumerate(link.findall("collision"), start=1):
            if names[collision.get("name")] != 1:
                generated = f"__e27_{link.get('name')}_collision_{index}"
                if generated in names:
                    raise ValueError(f"generated collision name already exists: {generated!r}")
                collision.set("name", generated)
        inertial = link.find("inertial")
        mass = link.find("inertial/mass")
        if link.get("name") in fixed_links and mass is not None and 0 < float(mass.get("value")) < 1e-5:
            # Vendor exports can give fixed camera-frame placeholders a
            # singular inertia. FK and collision geometry do not use it.
            link.remove(inertial)
    settings = root.find("mujoco")
    if settings is None:
        settings = ElementTree.SubElement(root, "mujoco")
    compiler = settings.find("compiler")
    if compiler is None:
        compiler = ElementTree.SubElement(settings, "compiler")
    compiler.set("fusestatic", "false")
    compiler.set("discardvisual", "true")
    compiler.set("strippath", "false")
    compiler.attrib.pop("meshdir", None)
    sources = {}
    assets = {}
    for mesh in root.findall("link/collision/geometry/mesh"):
        filename = mesh.get("filename")
        if not filename:
            raise ValueError("URDF collision mesh is missing a filename")
        source = _mesh_file(filename, path.parent, package_roots)
        if source not in sources:
            alias = hashlib.sha256(str(source).encode()).hexdigest() + source.suffix.lower()
            assets[alias] = source.read_bytes()
            sources[source] = alias
        mesh.set("filename", sources[source])
    return mujoco.MjSpec.from_string(ElementTree.tostring(root, encoding="unicode"), assets=assets)


def _numeric(value, shape, label):
    array = np.asarray(value, dtype=float)
    if array.shape != (shape,) or not np.isfinite(array).all():
        raise ValueError(f"{label} must have {shape} finite values")
    return array


def _pose(entry):
    position = _numeric(entry["position_m"], 3, "pose position")
    orientation = _numeric(entry["quaternion_wxyz"], 4, "pose quaternion")
    if not np.isclose(np.linalg.norm(orientation), 1, rtol=0, atol=1e-6):
        raise ValueError("pose quaternion must be unit length")
    return position, orientation


def attach_held_bulb(spec, held: HeldBulb, flange_site: str):
    """Attach the observed bulb envelope to the measured flange for the sweep."""
    if spec.geom(HELD_BULB_GEOM) is not None or spec.body(HELD_BULB_BODY) is not None:
        raise ValueError("scene already uses a reserved held-bulb name")
    spec.compiler.fusestatic = False
    baseline = spec.compile()
    site_id = mujoco.mj_name2id(baseline, mujoco.mjtObj.mjOBJ_SITE, flange_site)
    if site_id < 0 or baseline.site_bodyid[site_id] == 0:
        raise ValueError("held bulb needs a flange on the actual arm")
    parent = baseline.body(int(baseline.site_bodyid[site_id])).name
    flange = _quaternion(baseline.site_quat[site_id])
    orientation = flange * _quaternion(held.quaternion_flange_wxyz)
    half = _numeric(held.half_extents_m, 3, "held bulb half-extents")
    if np.any(half <= 0):
        raise ValueError("held bulb half-extents must be positive")
    local = _numeric(held.center_flange_m, 3, "held bulb center in flange")
    body = spec.body(parent).add_body(
        name=HELD_BULB_BODY, pos=baseline.site_pos[site_id] + flange.apply(local),
        quat=np.roll(orientation.as_quat(), 1),
    )
    body.add_geom(name=HELD_BULB_GEOM, type=mujoco.mjtGeom.mjGEOM_BOX, size=half, contype=1, conaffinity=1)


def compile_urdf_scene(
    path: Path, *, flange_mounts, scene_obstacles, required_collision_links, package_roots=None,
    held: HeldBulb | None = None, held_flange_site: str | None = None,
):
    """Add explicitly calibrated flange sites and measured fixed scene geometry.

    Flange poses are relative to named URDF links. Obstacle poses are in the
    fixed, calibrated body frame. Box dimensions are half-extents in metres.
    """
    path = path.resolve()
    roots = {name: (path.parent / folder).resolve() for name, folder in (package_roots or {}).items()}
    spec = _load_spec(path, roots)
    if not required_collision_links:
        raise ValueError("list the robot collision links required for this G geometry")
    for name in required_collision_links:
        body = spec.body(name)
        if body is None or not any(geom.contype or geom.conaffinity for geom in body.geoms):
            raise ValueError(f"required URDF link lacks imported collision geometry: {name!r}")
    if len(flange_mounts) != 2:
        raise ValueError("provide both calibrated flange sites")
    for site, entry in flange_mounts.items():
        body = spec.body(entry["parent_link"])
        if not site or body is None:
            raise ValueError(f"unknown URDF parent link for flange {site!r}")
        pos, quat = _pose(entry)
        body.add_site(name=site, pos=pos, quat=quat)
    if not scene_obstacles:
        raise ValueError("provide measured table, fixture and scene obstacles")
    types = {"box": (mujoco.mjtGeom.mjGEOM_BOX, 3), "cylinder": (mujoco.mjtGeom.mjGEOM_CYLINDER, 2),
             "sphere": (mujoco.mjtGeom.mjGEOM_SPHERE, 1)}
    for name, entry in scene_obstacles.items():
        if not name or entry.get("shape") not in types or spec.geom(name) is not None:
            raise ValueError(f"invalid or conflicting scene obstacle {name!r}")
        kind, size_count = types[entry["shape"]]
        dimensions = _numeric(entry["size_m"], size_count, f"{name} size")
        if np.any(dimensions <= 0):
            raise ValueError(f"obstacle {name!r} must have positive dimensions")
        pos, quat = _pose(entry)
        spec.worldbody.add_geom(name=name, type=kind, size=np.pad(dimensions, (0, 3 - size_count)),
                                pos=pos, quat=quat, contype=1, conaffinity=1)
    if held is not None:
        if not held_flange_site:
            raise ValueError("provide the calibrated flange site for the held bulb")
        attach_held_bulb(spec, held, held_flange_site)
    return spec.compile()
