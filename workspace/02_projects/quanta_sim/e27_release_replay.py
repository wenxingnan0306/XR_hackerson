"""Measure bulb release from saved EX001 images of a fixed socket."""

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from e27_grounding import recorded_rgb_snapshot, triangulate_rgb_points
from e27_offline import ARMS, ReleaseFrame, _measured_pose, _unit_axis, _vector, release_evidence
from e27_vla_review import read_logged_record


@dataclass(frozen=True)
class _Capture:
    version: int
    flange_position: np.ndarray
    flange_rotation: Rotation
    bulb_marker: np.ndarray | None
    thread_end: np.ndarray | None


def _read_capture(log, sample, *, session_id, arm, cameras, calibrations):
    version = sample["observation_version"]
    record = read_logged_record(log, sample["index"])
    snapshot = recorded_rgb_snapshot(record, log.parent, session_id=session_id, observation_version=version,
                                     cameras=cameras, calibrations=calibrations)
    features = {name: sample[name] for name in ("bulb_marker_rc", "thread_end_rc") if sample.get(name) is not None}
    points = triangulate_rgb_points(snapshot, cameras=cameras, correspondences_rc=features.values(),
                                    stationary=sample["stationary"])
    measured = dict(zip(features, (np.asarray(point) for point in points), strict=True))
    position, rpy, _ = _measured_pose(snapshot.state, ARMS[arm])
    return _Capture(version, position, Rotation.from_euler("xyz", rpy),
                    measured.get("bulb_marker_rc"), measured.get("thread_end_rc"))


def replay_release(
    log: Path, *, session_id, bulb_id, arm, cameras, calibrations, grounded_axis, baseline, after,
    min_clearance_m, clearance_error_m, max_grip_drift_m, min_probe_rise_m,
):
    """Compare the same bulb marker before and after an axial trial lift.

    The mounted socket and its axis stay fixed within this scene. The marker is
    the same physical point on the bulb in every measured view. The thread end
    must be the lowest visible thread point along the known seat axis; leave it
    missing if the lowest end cannot be established.
    """
    socket_id = grounded_axis["socket_id"]
    axis_version = grounded_axis["state_version"]
    if (arm not in ARMS or not bulb_id or not socket_id or grounded_axis["episode_id"] != session_id
            or type(axis_version) is not int or not 1 <= axis_version <= baseline["observation_version"]):
        raise ValueError("need the fixed socket axis and trial lift from the same EX001 scene")
    if (not all(np.isfinite(value) and value >= 0 for value in (min_clearance_m, clearance_error_m, max_grip_drift_m))
            or not np.isfinite(min_probe_rise_m) or min_probe_rise_m <= 0):
        raise ValueError("need finite release bounds and a positive measured probe rise threshold")
    cameras = tuple(cameras)
    capture_options = {"session_id": session_id, "arm": arm, "cameras": cameras, "calibrations": calibrations}
    before = _read_capture(log, baseline, **capture_options)
    axis = _unit_axis(grounded_axis["axis"]["outward"])
    mouth = _vector(grounded_axis["axis"]["point_m"], "socket mouth")
    before_grip = None
    if before.bulb_marker is not None:
        before_grip = before.flange_rotation.inv().apply(before.bulb_marker - before.flange_position)

    frames, samples = [], []
    previous = before.version
    for sample in after:
        current = _read_capture(log, sample, **capture_options)
        if current.version <= previous:
            raise ValueError("post-probe EX001 observations must be distinct and in acquisition order")
        previous = current.version
        flange_rise = float((current.flange_position - before.flange_position) @ axis)
        drift = bulb_rise = gap = None
        if before_grip is not None and current.bulb_marker is not None:
            grip = current.flange_rotation.inv().apply(current.bulb_marker - current.flange_position)
            drift = float(np.linalg.norm(grip - before_grip))
            bulb_rise = float((current.bulb_marker - before.bulb_marker) @ axis)
        if current.thread_end is not None:
            gap = float((current.thread_end - mouth) @ axis)
        samples.append({"index": sample["index"], "observation_version": current.version,
                        "flange_rise_m": flange_rise, "bulb_rise_m": bulb_rise,
                        "bulb_to_gripper_drift_m": drift, "thread_clearance_m": gap})
        if drift is not None and gap is not None:
            frames.append(ReleaseFrame(current.version, f"{session_id}:{current.version}", bulb_id, socket_id,
                                       gap, clearance_error_m, drift, flange_rise_m=flange_rise,
                                       bulb_rise_m=bulb_rise))

    limits = {"lift_started_after": before.version, "socket_fixed": True, "min_clearance_m": min_clearance_m,
              "max_grip_drift_m": max_grip_drift_m, "min_probe_rise_m": min_probe_rise_m}
    if any(sample["bulb_to_gripper_drift_m"] is not None
           and sample["bulb_to_gripper_drift_m"] > max_grip_drift_m for sample in samples):
        status = "grip_slipped"
    elif len(frames) != len(samples):
        status = "insufficient_evidence"
    else:
        status = release_evidence(frames, **limits)
    proof = {"session_id": session_id, **limits, "frames": [asdict(frame) for frame in frames]}
    return {"status": status, "socket_id": socket_id, "bulb_id": bulb_id, "arm": arm,
            "axis_version": axis_version, "samples": samples, "release": proof if status == "released" else None}


def main(argv=None):
    parser = argparse.ArgumentParser(description="Review a recorded E27 trial lift on a fixed socket.")
    parser.add_argument("setup", type=Path, help="JSON with the grounded axis, camera calibrations and marked frames")
    parser.add_argument("captures", type=Path, help="EX001 capture or preview JSONL")
    args = parser.parse_args(argv)
    try:
        options = json.loads(args.setup.read_text(encoding="utf-8"))
        result = replay_release(args.captures, **options)
    except (OSError, TypeError, ValueError, KeyError) as error:
        parser.error(str(error))
    print(json.dumps(result, ensure_ascii=False, allow_nan=False))
    return 0 if result["status"] == "released" else 1


if __name__ == "__main__":
    raise SystemExit(main())
