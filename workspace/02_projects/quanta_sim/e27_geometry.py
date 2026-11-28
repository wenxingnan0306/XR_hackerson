"""Fixed-rig, paired-arm geometry checks for recorded EX001 candidate blocks.

The checked path is the model's bounded, joint-linear reconstruction. Robot
client interpolation and the as-built geometry need independent verification.
"""

import argparse
import hashlib
import json
from dataclasses import asdict, dataclass
from itertools import combinations
from math import ceil
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from e27_grasp import ContactBand, JawCalibration, generate_pregrasps, rank_pregrasps
from e27_offline import (ARMS, ReleaseFrame, SocketAxis, TurnLimits, inspect_wallx_turn, plan_trial_lift,
                         plan_turn, release_evidence)
from e27_transfer import HeldBulb, TransferLimits, TrayInterior, plan_transfer_step
from e27_urdf import HELD_BULB_GEOM, attach_held_bulb, compile_urdf_scene
from e27_vla_review import (ApproachLimits, SweptGeometry, _paths, logged_observation, logged_preview_inputs,
                            read_logged_record, review_wallx_pregrasp)
from e27_workflow import select_target


@dataclass(frozen=True)
class ArmBinding:
    """Map recorded joint angles into the model and declare limits in model radians."""

    joints: tuple[str, ...]
    flange_site: str
    feedback_key: str
    feedback_sign: tuple[float, ...]
    feedback_zero_rad: tuple[float, ...]
    limits_rad: tuple[tuple[float, float], ...]


@dataclass(frozen=True)
class SweepLimits:
    position_error_m: float
    rotation_error_rad: float
    max_joint_step_rad: float
    max_clearance_error_m: float
    model_uncertainty_m: float
    distance_cap_m: float
    max_samples: int


@dataclass(frozen=True)
class SweepReport:
    geometry: SweptGeometry | None
    reason: str | None
    sample_count: int


@dataclass(frozen=True)
class HeldContacts:
    arm: str
    pad_geoms: tuple[str, ...]


@dataclass(frozen=True)
class _Arm:
    joint_ids: tuple[int, ...]
    qpos_index: np.ndarray
    site: int
    feedback_key: str
    sign: np.ndarray
    zero: np.ndarray
    lower: np.ndarray
    upper: np.ndarray


def _model_id(model, kind, name):
    index = mujoco.mj_name2id(model, kind, name)
    if index < 0:
        raise ValueError(f"model has no {name!r}")
    return index


def _binding(model, binding):
    ids = tuple(_model_id(model, mujoco.mjtObj.mjOBJ_JOINT, name) for name in binding.joints)
    indices = np.asarray(ids, dtype=int)
    if not ids or len(set(ids)) != len(ids) or not binding.feedback_key:
        raise ValueError("each arm needs distinct named joints and a feedback field")
    if (np.any(model.jnt_type[indices] != mujoco.mjtJoint.mjJNT_HINGE)
            or not np.all(model.jnt_limited[indices])):
        raise ValueError("arm joints must be limited revolute joints")
    sign = np.asarray(binding.feedback_sign, dtype=float)
    zero = np.asarray(binding.feedback_zero_rad, dtype=float)
    bounds = np.asarray(binding.limits_rad, dtype=float)
    if (sign.shape != indices.shape or zero.shape != indices.shape or bounds.shape != (len(ids), 2)
            or not np.isin(sign, [-1, 1]).all()
            or not np.isfinite(zero).all() or not np.isfinite(bounds).all()):
        raise ValueError("joint signs, zero offsets and physical joint bounds must match the arm joints")
    lower = np.maximum(bounds[:, 0], model.jnt_range[indices, 0])
    upper = np.minimum(bounds[:, 1], model.jnt_range[indices, 1])
    if np.any(lower >= upper):
        raise ValueError("model and hardware joint limits have no common interval")
    return _Arm(ids, model.jnt_qposadr[indices],
                _model_id(model, mujoco.mjtObj.mjOBJ_SITE, binding.flange_site),
                binding.feedback_key, sign, zero, lower, upper)


def _ancestors(model, body_id):
    while body_id:
        yield body_id
        body_id = model.body_parentid[body_id]


def _scene_pairs(model, arms, obstacles, attached_pairs, held_contacts):
    moving_bodies = {
        name: {model.jnt_bodyid[joint] for joint in arm.joint_ids} for name, arm in arms.items()
    }

    def owner(body):
        parents = set(_ancestors(model, body))
        matches = [name for name, bodies in moving_bodies.items() if bodies.intersection(parents)]
        if len(matches) > 1:
            raise ValueError("arm kinematic chains must not move one another")
        return matches[0] if matches else None

    enabled = np.flatnonzero(model.geom_contype | model.geom_conaffinity)
    shapes = {
        mujoco.mjtGeom.mjGEOM_PLANE, mujoco.mjtGeom.mjGEOM_SPHERE, mujoco.mjtGeom.mjGEOM_CAPSULE,
        mujoco.mjtGeom.mjGEOM_ELLIPSOID, mujoco.mjtGeom.mjGEOM_CYLINDER,
        mujoco.mjtGeom.mjGEOM_BOX, mujoco.mjtGeom.mjGEOM_MESH,
    }
    if not set(model.geom_type[enabled]).issubset(shapes):
        raise ValueError("collision scene contains geometry outside the supported distance models")
    owners = {geom: owner(model.geom_bodyid[geom]) for geom in enabled}
    if set(owners.values()).intersection(arms) != set(arms):
        raise ValueError("collision model needs enabled geometry for both arms")
    if any(owner(model.site_bodyid[arm.site]) != name for name, arm in arms.items()):
        raise ValueError("each flange site must be on its bound arm")
    obstacle_ids = {_model_id(model, mujoco.mjtObj.mjOBJ_GEOM, name) for name in obstacles}
    if not obstacle_ids or any(geom not in owners or owners[geom] is not None for geom in obstacle_ids):
        raise ValueError("name the enabled, fixed scene obstacles to include in the sweep")
    ignore = set()
    for names in attached_pairs:
        if HELD_BULB_GEOM in names:
            raise ValueError("held-bulb exceptions must identify its measured pad contacts")
        first, second = sorted(_model_id(model, mujoco.mjtObj.mjOBJ_GEOM, name) for name in names)
        body1, body2 = model.geom_bodyid[[first, second]]
        sides = {owners.get(first), owners.get(second)} - {None}
        adjacent = body1 == body2 or model.body_parentid[body1] == body2 or model.body_parentid[body2] == body1
        if (first not in owners or second not in owners or obstacle_ids.intersection((first, second))
                or len(sides) != 1 or not adjacent):
            raise ValueError("only adjacent robot links may be excluded, never a cross-arm or obstacle pair")
        ignore.add((first, second))
    if held_contacts is not None:
        held = _model_id(model, mujoco.mjtObj.mjOBJ_GEOM, HELD_BULB_GEOM)
        side = ARMS.get(held_contacts.arm)
        if side is None or owners.get(held) != side or not held_contacts.pad_geoms:
            raise ValueError("held envelope and observed pad contacts must be on the carrying arm")
        for name in held_contacts.pad_geoms:
            pad = _model_id(model, mujoco.mjtObj.mjOBJ_GEOM, name)
            if pad == held or owners.get(pad) != side or pad in obstacle_ids:
                raise ValueError("only the carrying arm's observed pad contacts may touch the held envelope")
            ignore.add(tuple(sorted((held, pad))))
    moving = [geom for geom, side in owners.items() if side is not None]
    plane = mujoco.mjtGeom.mjGEOM_PLANE
    if np.any(model.geom_type[moving] == plane):
        raise ValueError("moving collision geometry must be bounded")
    pairs = [(a, b) for a, b in combinations(enabled, 2)
             if (owners[a] is not None or owners[b] is not None)
             and model.geom_bodyid[a] != model.geom_bodyid[b] and (a, b) not in ignore]
    return pairs, np.asarray(moving, dtype=int)


class PairedArmSweep:
    def __init__(self, model, *, arms, fixed_qpos, measured_grippers, session_id, observation_version,
                 obstacles, limits: SweepLimits, attached_pairs=(), held_contacts: HeldContacts | None = None):
        if set(arms) != {"left_ee", "right_ee"}:
            raise ValueError("provide left_ee and right_ee arm bindings")
        if (not all(np.isfinite(value) and value > 0 for value in vars(limits).values())
                or type(limits.max_samples) is not int or limits.max_samples < 2
                or limits.distance_cap_m <= limits.max_clearance_error_m + limits.model_uncertainty_m):
            raise ValueError("provide positive sweep bounds, a sample budget, and a usable distance cap")
        if model.nmocap or np.any(~np.isin(model.jnt_type, [mujoco.mjtJoint.mjJNT_HINGE, mujoco.mjtJoint.mjJNT_SLIDE])):
            raise ValueError("the sweep requires a fixed-root model with scalar joints")
        if model.opt.disableflags & mujoco.mjtDisableBit.mjDSBL_NATIVECCD:
            raise ValueError("the model must use the native collision distance implementation")
        self.model, self.limits = model, limits
        self.arms = {name: _binding(model, binding) for name, binding in arms.items()}
        if (not session_id or type(observation_version) is not int or observation_version < 1
                or set(measured_grippers) != set(arms) or not all(np.isfinite(v) for v in measured_grippers.values())):
            raise ValueError("bind fixed model state and gripper openings to the captured EX001 observation")
        self.observation_ref = (session_id, observation_version)
        self.measured_grippers = dict(measured_grippers)
        left, right = self.arms["left_ee"], self.arms["right_ee"]
        if set(left.joint_ids).intersection(right.joint_ids) or left.feedback_key == right.feedback_key:
            raise ValueError("the two arms must have independent joints and telemetry")
        self.fixed_qpos = np.array(fixed_qpos, dtype=float, copy=True)
        if self.fixed_qpos.shape != (model.nq,) or not np.isfinite(self.fixed_qpos).all():
            raise ValueError("provide the captured qpos state for the fixed lift, grippers and other joints")
        self.pairs, moving = _scene_pairs(model, self.arms, obstacles, attached_pairs, held_contacts)
        slide = model.jnt_qposadr[model.jnt_type == mujoco.mjtJoint.mjJNT_SLIDE]
        # Triangle-inequality bound on the distance from any hinge anchor to
        # any moving surface point. A hinge contributes at most twice its
        # anchor offset, and all non-arm slide translations stay fixed.
        self.radius_m = float(
            np.linalg.norm(model.body_pos, axis=1).sum()
            + 2 * np.linalg.norm(model.jnt_pos, axis=1).sum()
            + np.abs(self.fixed_qpos[slide] - model.qpos0[slide]).sum()
            + (np.linalg.norm(model.geom_pos[moving], axis=1) + model.geom_rbound[moving]).max()
        )

    def _current(self, request, paths, data):
        observation = request["observation"]
        if (observation.get("session_id"), observation.get("state_version")) != self.observation_ref:
            raise ValueError("fixed geometry belongs to another EX001 observation")
        extra = observation.get("extra_state", {})
        data.qpos[:] = self.fixed_qpos
        for name, arm in self.arms.items():
            if not np.allclose(paths[name].gripper_api, self.measured_grippers[name], rtol=0, atol=1e-9):
                raise ValueError("fixed-gripper geometry cannot certify an opening change")
            feedback = np.asarray(extra.get(arm.feedback_key), dtype=float)
            if feedback.shape != arm.sign.shape or not np.isfinite(feedback).all():
                raise ValueError(f"missing measured joint seed for {name}")
            q = arm.sign * feedback + arm.zero
            if np.any(q < arm.lower) or np.any(q > arm.upper):
                raise ValueError(f"measured seed outside verified joint limits for {name}")
            data.qpos[arm.qpos_index] = q
        mujoco.mj_kinematics(self.model, data)
        for name, arm in self.arms.items():
            path = paths[name]
            error = self._pose_error(data, arm.site, path.position_m[0],
                                     Rotation.from_euler("xyz", path.rotation_rpy[0]))
            if not self._matches(error):
                raise ValueError(f"measured flange does not match the calibrated model for {name}")
        return data.qpos.copy()

    def _pose_error(self, data, site, target_position, target_rotation):
        actual_rotation = Rotation.from_matrix(data.site_xmat[site].reshape(3, 3))
        return np.r_[data.site_xpos[site] - target_position,
                     (target_rotation * actual_rotation.inv()).as_rotvec()]

    def _matches(self, error):
        return (np.linalg.norm(error[:3]) <= self.limits.position_error_m
                and np.linalg.norm(error[3:]) <= self.limits.rotation_error_rad)

    def _solve(self, data, arm, position, rotation):
        start = data.qpos[arm.qpos_index].copy()
        step = self.limits.max_joint_step_rad
        weighting = self.limits.position_error_m / self.limits.rotation_error_rad
        weights = np.array([1, 1, 1, weighting, weighting, weighting])

        def residual(values):
            data.qpos[arm.qpos_index] = values
            mujoco.mj_kinematics(self.model, data)
            error = self._pose_error(data, arm.site, position, rotation)
            return error * weights

        if self._matches(residual(start) / weights):
            return True
        target = least_squares(residual, start, bounds=(np.maximum(arm.lower, start - step),
                                                        np.minimum(arm.upper, start + step)), max_nfev=80).x
        residual(target)
        return self._matches(self._pose_error(data, arm.site, position, rotation))

    def _distance(self, data, qpos):
        data.qpos[:] = qpos
        mujoco.mj_kinematics(self.model, data)
        distances = [mujoco.mj_geomDistance(self.model, data, a, b, self.limits.distance_cap_m, None)
                     for a, b in self.pairs]
        return float(np.min(distances)) if np.isfinite(distances).all() else float("nan")

    def inspect(self, request, paths) -> SweepReport:
        """Return a conservative model-path bound or the first missing check."""
        data = mujoco.MjData(self.model)
        try:
            previous = self._current(request, paths, data)
        except ValueError as error:
            return SweepReport(None, str(error), 0)
        moving = np.concatenate([arm.qpos_index for arm in self.arms.values()])
        joint_lower = np.concatenate([arm.lower for arm in self.arms.values()])
        joint_upper = np.concatenate([arm.upper for arm in self.arms.values()])
        joint_margin = float(np.minimum(previous[moving] - joint_lower, joint_upper - previous[moving]).min())
        last_distance = distance = self._distance(data, previous)
        sample_count = 1
        if not np.isfinite(distance):
            return SweepReport(None, "collision distance was unavailable", sample_count)
        left_path = paths["left_ee"]
        for row in range(1, len(left_path.position_m)):
            data.qpos[:] = previous
            for name, arm in self.arms.items():
                path = paths[name]
                if not self._solve(data, arm, path.position_m[row], Rotation.from_euler("xyz", path.rotation_rpy[row])):
                    return SweepReport(None, f"{name} row {row} needs an unreachable or discontinuous IK step",
                                       sample_count)
            target = data.qpos.copy()
            delta = target - previous
            travel = self.radius_m * float(np.abs(delta[moving]).sum())
            subdivisions = max(1, ceil(travel / self.limits.max_clearance_error_m))
            if sample_count + subdivisions > self.limits.max_samples:
                return SweepReport(None, "sweep sample budget exceeded", sample_count)
            # Each surface moves at most radius * L1(dq). Each location is at
            # most half a subdivision from a sample, for each of the two geoms.
            discount = travel / subdivisions
            segment_min = last_distance
            for sample in range(1, subdivisions + 1):
                last_distance = self._distance(data, previous + delta * (sample / subdivisions))
                sample_count += 1
                if not np.isfinite(last_distance):
                    return SweepReport(None, "collision distance was unavailable", sample_count)
                segment_min = min(segment_min, last_distance)
            distance = min(distance, segment_min - discount)
            joint_margin = min(joint_margin, float(np.minimum(target[moving] - joint_lower,
                                                              joint_upper - target[moving]).min()))
            previous = target
        return SweepReport(SweptGeometry(distance - self.limits.model_uncertainty_m, joint_margin),
                           None, sample_count)

    def __call__(self, request, paths) -> SweptGeometry | None:
        return self.inspect(request, paths).geometry


def _selected_axis(scene, socket_id, *, record, log_root):
    if "socket_grounding" not in scene:
        return SocketAxis(**scene["socket_axis"]), {}
    from e27_grounding import ground_recorded_rgb_rim

    options = dict(scene["socket_grounding"])
    if options.get("socket_id") != socket_id:
        raise ValueError("rim evidence must identify the selected socket")
    grounded = ground_recorded_rgb_rim(
        record, log_root, session_id=scene["session_id"], observation_version=scene["observation_version"],
        **options,
    )
    return grounded.axis, {"grounded_socket_axis": asdict(grounded)}


def _search_grasps(setup, request, reply, *, limits, swept_check, record, log_root):
    search = setup["grasp_search"]
    if (search["session_id"], search["observation_version"]) != (setup["session_id"], setup["observation_version"]):
        raise ValueError("grasp scene uses a different EX001 observation")
    target = select_target(
        search["seated_pairs"], search["tray_id"], socket_hint=search.get("socket_hint"),
        bulb_hint=search.get("bulb_hint"), protected_ids=search.get("protected_ids", ()),
    )
    axis, grounding = _selected_axis(search, target.socket_id, record=record, log_root=log_root)
    candidates = generate_pregrasps(
        target, axis, ContactBand(**search["contact_band"]),
        {name: JawCalibration(**calibration) for name, calibration in search["jaws"].items()},
        azimuths_rad=search["azimuths_rad"], standoff_m=search["standoff_m"],
        pad_clearance_m=search["pad_clearance_m"], max_coaxial_error_m=search["max_coaxial_error_m"],
    )
    ranked = rank_pregrasps(request, candidates, limits=limits, swept_check=swept_check)
    screened = next((entry for entry in ranked if entry.review.accepted), None)
    considered = [
        {"grasp": asdict(entry.candidate), "accepted": entry.review.accepted, **asdict(entry.review)}
        for entry in ranked
    ]
    if screened is None:
        return {"accepted_model_path": False, "selected_grasp": None, "harness_candidates": considered,
                "wallx_review": None, "reasons": ("no_eligible_pregrasp",), **grounding}
    candidate = screened.candidate
    wallx_review = {"status": "unavailable"}
    if reply is not None:
        try:
            wallx = review_wallx_pregrasp(
                request, reply, arm=candidate.arm, flange_goal_m=candidate.pregrasp_position_m,
                flange_goal_rpy=candidate.rotation_rpy, limits=limits, swept_check=swept_check,
            )
        except (TypeError, ValueError, KeyError) as error:
            wallx_review = {"accepted": False, "reasons": ("invalid_wallx_candidate",), "error": str(error)}
        else:
            wallx_review = {"accepted": wallx.accepted, **asdict(wallx)}
    return {"accepted_model_path": True, "selected_grasp": asdict(candidate), "harness_candidates": considered,
            "wallx_review": wallx_review, "reasons": (), **grounding}


def _carry_scene(setup):
    scene = setup["carry_plan"]
    assert_ref = (setup["session_id"], setup["observation_version"])
    if ((scene["session_id"], scene["observation_version"]) != assert_ref
            or scene["bulb_currently_held"] is not True):
        raise ValueError("carry geometry needs the observed held bulb in the current EX001 capture")
    held = HeldBulb(**scene["held"])
    tray = TrayInterior(**scene["tray"])
    if held.arm not in ARMS:
        raise ValueError("carry geometry needs a valid active arm")
    tray_geoms = set(scene["tray_geoms"])
    if not tray_geoms or not tray_geoms <= set(setup["obstacles"]):
        raise ValueError("the configured tray collision geometry must be included in the sweep")
    proof = dict(scene["release"])
    frames = tuple(ReleaseFrame(**frame) for frame in proof.pop("frames"))
    if (proof.pop("session_id") != setup["session_id"] or not frames
            or any(frame.bulb_id != held.bulb_id or frame.socket_id != scene["source_socket_id"]
                   or frame.sequence > setup["observation_version"] for frame in frames)):
        raise ValueError("release proof must match the carried bulb and precede this capture")
    if release_evidence(frames, **proof) != "released":
        raise ValueError("verify the bulb has physically detached before planning transfer")
    contacts = HeldContacts(held.arm, tuple(scene["contact_pad_geoms"]))
    return held, tray, TransferLimits(**scene["limits"]), contacts


def _review_path(request, reply, *, sweep, min_clearance_m, min_joint_margin_rad):
    minimums = (min_clearance_m, min_joint_margin_rad)
    if not all(np.isfinite(value) and value >= 0 for value in minimums):
        raise ValueError("sweep review margins must be finite and nonnegative")
    report = sweep.inspect(request, _paths(request, reply))
    if report.geometry is None:
        return {"accepted_model_path": False, "reasons": ("swept_geometry_unverified",),
                "geometry_reason": report.reason, "samples": report.sample_count}
    reasons = []
    if report.geometry.min_clearance_m <= 0 or report.geometry.min_clearance_m < min_clearance_m:
        reasons.append("swept_clearance_below_limit")
    if report.geometry.min_joint_margin_rad <= 0 or report.geometry.min_joint_margin_rad < min_joint_margin_rad:
        reasons.append("joint_margin_below_limit")
    return {"accepted_model_path": not reasons, "reasons": reasons,
            "metrics": asdict(report.geometry), "samples": report.sample_count}


def _review_transfer(request, held, tray, limits, *, sweep, margins):
    plan = plan_transfer_step(request, held=held, tray=tray, limits=limits)
    details = {"carry_stage": plan.stage, "bulb_id": held.bulb_id, "tray_id": tray.tray_id,
               "held_bottom_in_tray_m": plan.held_bottom_in_tray_m,
               "target_in_tray_m": plan.target_in_tray_m}
    if plan.reply is None:
        return {**details, "accepted_model_path": False, "reasons": ("tray_release_unverified",)}
    return {**details, **_review_path(request, plan.reply, sweep=sweep, **margins)}


def _contact_scene(setup):
    scene = setup["contact_plan"]
    if ((scene["session_id"], scene["observation_version"]) != (setup["session_id"], setup["observation_version"])
            or scene["bulb_currently_held"] is not True):
        raise ValueError("contact review needs the held bulb and axis from this EX001 capture")
    held = HeldBulb(**scene["exposed_bulb"])
    socket_geoms = set(scene["socket_geoms"])
    if not scene["socket_id"] or not held.bulb_id or held.arm not in ARMS:
        raise ValueError("contact review needs the locked bulb, socket and active arm")
    if not socket_geoms or not socket_geoms <= set(setup["obstacles"]):
        raise ValueError("include the socket's external geometry in the contact sweep")
    return held, HeldContacts(held.arm, tuple(scene["contact_pad_geoms"]))


def _review_contact(scene, request, reply, held, *, sweep, margins, record, log_root):
    axis, grounding = _selected_axis(scene, scene["socket_id"], record=record, log_root=log_root)
    parameters = dict(scene["parameters"])
    offset = scene["flange_to_grasp_m"]
    phase = scene["phase"]
    if phase == "turn":
        limits = TurnLimits(**parameters.pop("limits"))
        candidate = plan_turn(request, arm=held.arm, flange_to_grasp_m=offset, axis_point_m=axis.point_m,
                              axis_out=axis.outward, limits=limits, **parameters)
    elif phase == "trial_lift":
        candidate = plan_trial_lift(request, arm=held.arm, axis_out=axis.outward, **parameters)
    else:
        raise ValueError("contact phase must be turn or trial_lift")
    diagnostics = {"arm": held.arm, "axis_out": axis.outward, "flange_to_grasp_m": offset}
    wallx = {"status": "unavailable"}
    if reply is not None and reply["actions"] is not None:
        try:
            wallx = {"status": "measured_prediction", **inspect_wallx_turn(request, reply, **diagnostics)}
        except (ValueError, TypeError, KeyError) as error:
            wallx = {"status": "invalid_prediction", "reason": str(error)}
    return {
        "contact_phase": phase, "arm": held.arm, "bulb_id": held.bulb_id, "socket_id": scene["socket_id"],
        "collision_scope": "robot_and_exposed_bulb", "thread_contact_modeled": False,
        "candidate_motion": inspect_wallx_turn(request, candidate, **diagnostics),
        "wallx_motion": wallx, **grounding, **_review_path(request, candidate, sweep=sweep, **margins),
    }


def review_setup(
    setup_path: Path, log_path: Path, index: int, *, search_grasps=False, plan_transfer=False, plan_contact=False,
):
    setup = json.loads(setup_path.read_text(encoding="utf-8"))
    if sum((search_grasps, plan_transfer, plan_contact)) > 1:
        raise ValueError("choose one geometry review mode")
    arms = {name: ArmBinding(**binding) for name, binding in setup["arms"].items()}
    held = tray = transfer_limits = held_contacts = held_flange = None
    if plan_transfer:
        held, tray, transfer_limits, held_contacts = _carry_scene(setup)
    elif plan_contact:
        held, held_contacts = _contact_scene(setup)
    if held is not None:
        held_flange = arms[ARMS[held.arm]].flange_site
    if ("model_xml" in setup) == ("robot_urdf" in setup):
        raise ValueError("choose a prepared model_xml or an explicitly calibrated robot_urdf scene")
    if "robot_urdf" in setup:
        model_path = setup_path.parent / setup["robot_urdf"]
        model = compile_urdf_scene(
            model_path, flange_mounts=setup["flange_mounts"], scene_obstacles=setup["scene_obstacles"],
            required_collision_links=setup["required_collision_links"], package_roots=setup.get("package_roots"),
            held=held, held_flange_site=held_flange,
        )
    else:
        model_path = setup_path.parent / setup["model_xml"]
        if held is None:
            model = mujoco.MjModel.from_xml_path(str(model_path))
        else:
            spec = mujoco.MjSpec.from_file(str(model_path))
            attach_held_bulb(spec, held, held_flange)
            model = spec.compile()
    moving = {joint for arm in arms.values() for joint in arm.joints}
    model_joints = {mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in range(model.njnt)}
    captured = setup["fixed_joint_positions"]
    if None in model_joints or set(captured) != model_joints - moving:
        raise ValueError("provide captured positions for exactly the named non-arm joints in the model")
    fixed = model.qpos0.copy()
    for name, value in captured.items():
        joint = _model_id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        fixed[model.jnt_qposadr[joint]] = value
    sweep = PairedArmSweep(
        model, arms=arms, fixed_qpos=fixed, measured_grippers=setup["measured_grippers"],
        session_id=setup["session_id"], observation_version=setup["observation_version"],
        obstacles=setup["obstacles"], attached_pairs=setup.get("attached_pairs", ()),
        limits=SweepLimits(**setup["sweep_limits"]), held_contacts=held_contacts,
    )
    record = read_logged_record(log_path, index)
    checked = None

    def collect(request, paths):
        nonlocal checked
        checked = sweep.inspect(request, paths)
        return checked.geometry

    reference = {"session_id": setup["session_id"], "observation_version": setup["observation_version"]}
    if (search_grasps or plan_transfer or plan_contact) and record.get("kind") == "capture":
        request, reply = logged_observation(record, **reference), None
    else:
        request, reply = logged_preview_inputs(record, **reference)
    if plan_transfer or plan_contact:
        margins = {name: setup["approach_limits"][name] for name in ("min_clearance_m", "min_joint_margin_rad")}
        if plan_contact:
            details = _review_contact(setup["contact_plan"], request, reply, held, sweep=sweep, margins=margins,
                                      record=record, log_root=log_path.parent)
        else:
            details = _review_transfer(request, held, tray, transfer_limits, sweep=sweep, margins=margins)
    elif search_grasps:
        limits = ApproachLimits(**setup["approach_limits"])
        details = _search_grasps(setup, request, reply, limits=limits, swept_check=sweep,
                                 record=record, log_root=log_path.parent)
    else:
        limits = ApproachLimits(**setup["approach_limits"])
        review = review_wallx_pregrasp(
            request, reply, arm=setup["arm"], flange_goal_m=setup["flange_goal_m"],
            flange_goal_rpy=setup["flange_goal_rpy"], limits=limits, swept_check=collect,
        )
        details = {"accepted_model_path": review.accepted, **asdict(review),
                   "geometry_reason": checked.reason if checked else None,
                   "samples": checked.sample_count if checked else 0}
    compiled = np.empty(mujoco.mj_sizeModel(model), dtype=np.uint8)
    mujoco.mj_saveModel(model, None, compiled)
    return {
        "session_id": setup["session_id"], "observation_version": setup["observation_version"],
        "log_index": index, "model_xml_sha256": hashlib.sha256(model_path.read_bytes()).hexdigest(),
        "compiled_model_sha256": hashlib.sha256(compiled).hexdigest(), "mujoco_version": mujoco.__version__,
        **details,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description="Review an EX001 path against a fixed calibrated model.")
    parser.add_argument("setup", type=Path, help="JSON describing the calibrated scene and captured state")
    parser.add_argument("calls", type=Path, help="recorded EX001 preview or capture JSONL")
    parser.add_argument("--index", type=int, required=True, help="candidate's receipt/log index")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--search-grasps", action="store_true", help="rank top and side poses for the recorded scene")
    mode.add_argument("--plan-transfer", action="store_true", help="review a carry segment with the held bulb")
    mode.add_argument("--plan-contact", action="store_true", help="review one bounded turn or axial probe")
    args = parser.parse_args(argv)
    try:
        result = review_setup(args.setup, args.calls, args.index,
                              search_grasps=args.search_grasps, plan_transfer=args.plan_transfer,
                              plan_contact=args.plan_contact)
    except (OSError, TypeError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result["accepted_model_path"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
