"""Plan one free-space EX001 transfer block for a measured, held bulb."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation

from e27_offline import ARMS, DISABLED_BODY, EMBODIMENT, _action_rows, _measured_pose, _progress, _sync_state, _vector
from wallx_action_contract import HORIZON, validate_actions


@dataclass(frozen=True)
class HeldBulb:
    bulb_id: str
    arm: str
    center_flange_m: tuple[float, float, float]
    quaternion_flange_wxyz: tuple[float, float, float, float]
    half_extents_m: tuple[float, float, float]


@dataclass(frozen=True)
class TrayInterior:
    tray_id: str
    floor_center_m: tuple[float, float, float]
    quaternion_wxyz: tuple[float, float, float, float]
    half_extents_xy_m: tuple[float, float]
    rim_height_m: float
    target_xy_m: tuple[float, float] = (0.0, 0.0)


@dataclass(frozen=True)
class TransferLimits:
    transit_height_m: float
    hover_gap_m: float
    position_tolerance_m: float
    rim_margin_m: float
    max_segment_m: float
    max_flange_step_m: float


@dataclass(frozen=True)
class TransferCandidate:
    stage: str
    reply: dict | None
    held_bottom_in_tray_m: float
    target_in_tray_m: tuple[float, float, float]


@dataclass(frozen=True)
class TrayLanding:
    sequence: int
    capture_id: str
    bulb_id: str
    tray_id: str
    gap_m: tuple[float, float]
    footprint_min_xy_m: tuple[float, float]
    footprint_max_xy_m: tuple[float, float]


def low_release_ready(landing: TrayLanding, tray: TrayInterior, max_release_gap_m: float) -> bool:
    """Check measured bounds for a near-floor release.

    The gap bounds include measurement uncertainty. The footprint bounds
    include uncertainty and projected movement along gravity up to landing
    in this tray's frame. The maximum gap comes from validation with the
    same bulb, tray and release orientation.
    """
    if landing.tray_id != tray.tray_id:
        raise ValueError("landing observations must reference the locked tray")
    if not np.isfinite(max_release_gap_m) or max_release_gap_m <= 0:
        raise ValueError("a measured low-release gap limit is required")
    gap_lower, gap_upper = _planar(landing.gap_m, "gap interval")
    lower = _planar(landing.footprint_min_xy_m, "landing footprint minimum")
    upper = _planar(landing.footprint_max_xy_m, "landing footprint maximum")
    interior = _planar(tray.half_extents_xy_m, "tray interior half-extents")
    if gap_lower > gap_upper or np.any(lower >= upper) or np.any(interior <= 0):
        raise ValueError("need ordered measurements and a positive tray interior")
    return bool(0 <= gap_lower <= gap_upper <= max_release_gap_m
                and np.all(lower >= -interior) and np.all(upper <= interior))


def _quaternion(value):
    quat = np.asarray(value, dtype=float)
    if quat.shape != (4,) or not np.isfinite(quat).all() or not np.isclose(np.linalg.norm(quat), 1, rtol=0, atol=1e-6):
        raise ValueError("need a finite unit quaternion in wxyz order")
    return Rotation.from_quat(np.roll(quat, -1))


def _planar(value, label):
    result = np.asarray(value, dtype=float)
    if result.shape != (2,) or not np.isfinite(result).all():
        raise ValueError(f"{label} must be a finite XY pair")
    return result


def plan_transfer_step(request, *, held: HeldBulb, tray: TrayInterior, limits: TransferLimits):
    """Replan from the measured flange before each lift, carry, or lower block.

    The bulb is conservatively bounded by a measured oriented box. The tray is
    a measured rectangular interior, with its bottom at local z zero. Transit
    height is the required minimum height of the bulb's bottom above that
    plane, including other obstacles along the carry route. The final block
    stops above the support surface with a closed grip.
    """
    if not held.bulb_id or held.arm not in ARMS or not tray.tray_id:
        raise ValueError("need the locked held bulb, active arm and intended tray")
    positive_limits = (limits.transit_height_m, limits.hover_gap_m, limits.position_tolerance_m,
                       limits.max_segment_m, limits.max_flange_step_m)
    if (not all(np.isfinite(value) and value > 0 for value in positive_limits)
            or not np.isfinite(limits.rim_margin_m) or limits.rim_margin_m < 0
            or not np.isfinite(tray.rim_height_m) or tray.rim_height_m < 0):
        raise ValueError("provide finite transfer bounds and a measured tray rim")
    if limits.transit_height_m < max(tray.rim_height_m + limits.rim_margin_m, limits.hover_gap_m):
        raise ValueError("transit height must clear the tray rim and hover level")
    half = _vector(held.half_extents_m, "held bulb half-extents")
    interior = _planar(tray.half_extents_xy_m, "tray interior half-extents")
    target_xy = _planar(tray.target_xy_m, "tray target")
    if np.any(half <= 0) or np.any(interior <= 0):
        raise ValueError("bulb and tray dimensions must be positive")
    floor = _vector(tray.floor_center_m, "tray floor center")
    tray_rotation = _quaternion(tray.quaternion_wxyz)
    local_center = _vector(held.center_flange_m, "held bulb center in flange")
    bulb_rotation = _quaternion(held.quaternion_flange_wxyz)
    active = ARMS[held.arm]
    state = _sync_state(request)
    flange, rpy, _ = _measured_pose(state, active)
    orientation = Rotation.from_euler("xyz", rpy)
    held_center = tray_rotation.inv().apply(flange + orientation.apply(local_center) - floor)
    held_rotation = tray_rotation.inv() * orientation * bulb_rotation
    footprint = np.abs(held_rotation.as_matrix()) @ half
    planar_room = interior - footprint[:2] - limits.rim_margin_m
    if np.any(np.abs(target_xy) > planar_room):
        raise ValueError("the held bulb footprint does not fit the specified tray target")

    bottom = float(held_center[2] - footprint[2])
    on_target = (np.linalg.norm(held_center[:2] - target_xy) <= limits.position_tolerance_m
                 and np.all(np.abs(held_center[:2]) <= planar_room))
    destination = held_center.copy()
    if not on_target and bottom < limits.transit_height_m:
        stage = "raise_for_transfer"
        destination[2] = footprint[2] + limits.transit_height_m + limits.position_tolerance_m
    elif not on_target:
        stage = "carry_above_tray"
        destination[:2] = target_xy
    elif bottom > limits.hover_gap_m + limits.position_tolerance_m:
        stage = "lower_to_hover"
        destination[2] = footprint[2] + limits.hover_gap_m
    else:
        return TransferCandidate("assess_tray_release", None, bottom,
                                 (*target_xy.tolist(), float(held_center[2])))

    travel = tray_rotation.apply(destination - held_center)
    progress = _progress()
    allowed = min(limits.max_segment_m, limits.max_flange_step_m / float(np.diff(progress).max()))
    distance = np.linalg.norm(travel)
    if distance > allowed:
        travel *= allowed / distance
    actions = {}
    for name in ARMS.values():
        position, measured_rpy, grip = _measured_pose(state, name)
        positions = np.repeat(position[None, :], HORIZON, axis=0)
        if name == active:
            positions += progress[:, None] * travel
        orientations = np.repeat(measured_rpy[None, :], HORIZON, axis=0)
        actions[name] = _action_rows(positions, orientations, grip)
    validate_actions(actions, EMBODIMENT, DISABLED_BODY)
    reply = {"embodiment": EMBODIMENT, "actions": actions}
    return TransferCandidate(stage, reply, bottom, tuple(destination.tolist()))
