"""Ground a selected socket rim in calibrated EX001 observations."""

from dataclasses import dataclass

import numpy as np

from e27_offline import SocketAxis, fit_socket_axis
from uni_robot_agent.services.environment.snapshots import CapturedObservation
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


def ground_rgb_rim(
    snapshot: CapturedObservation, *, socket_id, cameras, correspondences_rc,
    stationary: bool, **fit_options,
) -> GroundedAxis:
    """Triangulate corresponding rim landmarks from a stationary frozen snapshot.

    Each correspondence supplies one pixel per distinct camera, in camera order.
    Landmarks must refer to the same physical points, not equally spaced samples
    from different view-dependent silhouettes.
    """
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
            raise ValueError("unusable rim correspondence: " + ", ".join(result["reasons"]))
        points.append(result["point_xyz"])
    return _axis(snapshot, socket_id, "calibrated_rgb", cameras, points, fit_options)
