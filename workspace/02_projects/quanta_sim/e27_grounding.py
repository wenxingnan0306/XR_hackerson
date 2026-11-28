"""Ground a selected socket rim in calibrated EX001 observations."""

import argparse
import hashlib
import io
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.spatial.transform import Rotation

from e27_offline import ARMS, SocketAxis, _measured_pose, _sync_state, fit_socket_axis
from e27_vla_review import logged_observation, read_logged_record
from uni_robot_agent.services.environment.snapshots import CameraFrame, CapturedObservation
from uni_robot_agent.tools.scene.geometry import project_pixels
from uni_robot_agent.tools.scene.triangulation import triangulate


BODY_FRAME = "ex001_body"


@dataclass(frozen=True)
class GroundedAxis:
    socket_id: str
    episode_id: str
    state_version: int
    source: str
    cameras: tuple[str, ...]
    point_count: int
    axis: SocketAxis


def _frame(snapshot, name):
    frame = snapshot.cameras[name]
    calibration = frame.calibration or {}
    if (calibration.get("status") != "valid" or calibration.get("world_frame") != BODY_FRAME
            or calibration.get("rectified") is not True
            or frame.intrinsic_K is None or frame.T_world_from_optical is None):
        raise ValueError(f"{name} requires valid rectified calibration in the EX001 body frame")
    intrinsic = np.asarray(frame.intrinsic_K, dtype=float)
    if (intrinsic.shape != (3, 3) or not np.isfinite(intrinsic).all()
            or min(intrinsic[0, 0], intrinsic[1, 1]) <= 0
            or not np.allclose(intrinsic[2], [0, 0, 1])
            or not np.allclose([intrinsic[0, 1], intrinsic[1, 0]], 0)):
        raise ValueError(f"{name} needs rectified pinhole intrinsics with positive focal lengths")
    transform = np.asarray(frame.T_world_from_optical, dtype=float)
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError(f"{name} has an invalid optical-to-body transform")
    rotation = transform[:3, :3]
    if (not np.allclose(transform[3], [0, 0, 0, 1])
            or not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5)):
        raise ValueError(f"{name} optical-to-body transform must be rigid and right-handed")
    return frame


def _axis(snapshot, socket_id, source, cameras, points, fit_options):
    if not socket_id:
        raise ValueError("the selected socket needs a tracked identity")
    axis = fit_socket_axis(points, **fit_options)
    return GroundedAxis(socket_id, snapshot.episode_id, snapshot.state_version,
                        source, tuple(cameras), len(points), axis)


def ground_depth_rim(
    snapshot: CapturedObservation, *, socket_id, camera, pixels_rc, **fit_options,
) -> GroundedAxis:
    """Use explicitly associated rim pixels and metric depth aligned to RGB."""
    frame = _frame(snapshot, camera)
    if (frame.calibration.get("depth_aligned_to_rgb") is not True or frame.depth_m is None
            or frame.depth_m.shape != frame.rgb.shape[:2]):
        raise ValueError("need metric depth aligned to the calibrated RGB frame")
    calibrated = project_pixels(frame, pixels_rc)
    return _axis(snapshot, socket_id, "aligned_depth", (camera,), calibrated["points_xyz"], fit_options)


def triangulate_rgb_points(snapshot: CapturedObservation, *, cameras, correspondences_rc, stationary: bool):
    """Triangulate corresponding physical points in a stationary recorded view."""
    cameras = tuple(cameras)
    if stationary is not True:
        raise ValueError("reacquire views while the socket and both cameras are stationary")
    if not 2 <= len(cameras) <= 3 or len(set(cameras)) != len(cameras):
        raise ValueError("select two or three distinct calibrated cameras")
    frames = [_frame(snapshot, name) for name in cameras]
    points = []
    for correspondence in correspondences_rc:
        result = triangulate(frames, correspondence)
        if not result["valid"]:
            raise ValueError("unusable landmark correspondence: " + ", ".join(result["reasons"]))
        points.append(result["point_xyz"])
    return points


def ground_rgb_rim(
    snapshot: CapturedObservation, *, socket_id, cameras, correspondences_rc,
    stationary: bool, **fit_options,
) -> GroundedAxis:
    """Fit a rim using the same physical points in distinct calibrated views."""
    cameras = tuple(cameras)
    points = triangulate_rgb_points(snapshot, cameras=cameras, correspondences_rc=correspondences_rc,
                                    stationary=stationary)
    return _axis(snapshot, socket_id, "calibrated_rgb", cameras, points, fit_options)


def _recorded_camera(metadata, root, name, calibration, state):
    path = (root / metadata["file"]).resolve()
    if not path.is_relative_to(root):
        raise ValueError(f"{name} image must belong to the selected EX001 log directory")
    raw = path.read_bytes()
    digest = hashlib.sha256(raw).hexdigest()
    if len(raw) != metadata["bytes"] or metadata["sha256"] not in (digest, digest[:16]):
        raise ValueError(f"{name} image does not match the selected capture")
    with Image.open(io.BytesIO(raw)) as image:
        if image.size != tuple(calibration["image_size"]):
            raise ValueError(f"{name} image size does not match the calibration")
        rgb = np.asarray(image.convert("RGB"))
    optical = np.asarray(calibration["T_mount_from_optical"], dtype=float)
    if optical.shape != (4, 4):
        raise ValueError(f"{name} needs a 4x4 optical-to-mount transform")
    mount = calibration["mount"]
    if mount in ARMS.values():
        position, rpy, _ = _measured_pose(state, mount)
        body_from_flange = np.eye(4)
        body_from_flange[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
        body_from_flange[:3, 3] = position
        optical = body_from_flange @ optical
    elif mount != BODY_FRAME:
        raise ValueError(f"{name} mount must name the EX001 body or an arm flange")
    return CameraFrame(rgb=rgb, intrinsic_K=np.asarray(calibration["intrinsic_K"], dtype=float),
                       T_world_from_optical=optical,
                       calibration={"status": calibration["status"], "world_frame": BODY_FRAME,
                                    "rectified": calibration["rectified"]})


def recorded_rgb_snapshot(record, log_root: Path, *, session_id, observation_version, cameras, calibrations):
    """Load the calibrated images and flange poses belonging to this EX001 frame."""
    request = logged_observation(record, session_id=session_id, observation_version=observation_version)
    state = _sync_state(request)
    root = log_root.resolve()
    cameras = tuple(cameras)
    frames = {name: _recorded_camera(record["images"][name], root, name, calibrations[name], state)
              for name in cameras}
    return CapturedObservation(session_id, observation_version, record["time"], state, frames)


def ground_recorded_rgb_rim(
    record, log_root: Path, *, session_id, observation_version, socket_id, cameras, calibrations,
    correspondences_rc, stationary, fit_options,
):
    """Recover a socket axis from the exact stored EX001 images and flange poses."""
    cameras = tuple(cameras)
    snapshot = recorded_rgb_snapshot(record, log_root, session_id=session_id, observation_version=observation_version,
                                     cameras=cameras, calibrations=calibrations)
    return ground_rgb_rim(snapshot, socket_id=socket_id, cameras=cameras, correspondences_rc=correspondences_rc,
                          stationary=stationary, **fit_options)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Fit a socket axis from a recorded EX001 RGB capture.")
    parser.add_argument("setup", type=Path, help="JSON containing the capture reference, calibrations and rim points")
    parser.add_argument("calls", type=Path, help="the EX001 capture or preview JSONL")
    parser.add_argument("--index", type=int, required=True)
    args = parser.parse_args(argv)
    try:
        setup = json.loads(args.setup.read_text(encoding="utf-8"))
        record = read_logged_record(args.calls, args.index)
        grounded = ground_recorded_rgb_rim(record, args.calls.parent, **setup)
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.error(str(error))
    print(json.dumps(asdict(grounded), ensure_ascii=False, allow_nan=False))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
