"""Frame conversion for a two-arm Quanta bridge, driven by measured calibration.

Verified on the real robot (see ``arm_frame_calibration.json``): the SDK reports
the **bare flange** pose in an arm-local frame that is axis-aligned with the URDF
arm root, and both arms share one base origin of ``[-0.1185, -0.0024, -0.1185]``
in URDF coordinates.

So a bridge needs exactly one translation and no rotation:

    urdf_world = sdk_arm_local + arm_base_origin
    sdk_arm_local = urdf_world - arm_base_origin

Wall-X's ``position`` is the bare flange, so this is all that is required to feed
the action model. To command the physical grab point, add the official
``flange_to_tool`` offset from ``/opt/xr/config/calibration/gripper_tcp.yaml``.

Do not hard-code these numbers elsewhere: load them from the calibration file so
that a fresh measurement on another robot replaces them in one place.
"""
from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path

import numpy as np

DEFAULT_CALIBRATION = Path(os.environ.get(
    "QUANTA_ARM_CALIBRATION",
    Path(__file__).resolve().parent.parent / "arm_frame_calibration.json"))


@dataclass
class ArmFrame:
    """Translation between the SDK arm-local frame and the URDF world frame."""

    origin: np.ndarray
    flange_to_tool: np.ndarray
    gripper_type: str = "G"
    sdk_range: tuple[float, float] = (0.0, 4.5)
    api_range: tuple[float, float] = (0.0, 1.526)

    # -- pose --------------------------------------------------------------
    def to_urdf_world(self, position) -> np.ndarray:
        return np.asarray(position, dtype=float) + self.origin

    def from_urdf_world(self, position) -> np.ndarray:
        return np.asarray(position, dtype=float) - self.origin

    def flange_to_grab_point(self, position) -> np.ndarray:
        """Bare flange -> physical tool point (same orientation)."""
        return np.asarray(position, dtype=float) + self.flange_to_tool

    def grab_point_to_flange(self, position) -> np.ndarray:
        return np.asarray(position, dtype=float) - self.flange_to_tool

    # -- gripper -----------------------------------------------------------
    def gripper_to_api(self, sdk_value: float) -> float:
        """SDK gripper scale -> the WALL-X API scale."""
        lo, hi = self.sdk_range
        span = hi - lo
        if abs(span) < 1e-9:
            return 0.0
        normalized = (float(sdk_value) - lo) / span
        a_lo, a_hi = self.api_range
        return float(np.clip(normalized, 0.0, 1.0) * (a_hi - a_lo) + a_lo)

    def gripper_from_api(self, api_value: float) -> float:
        """The WALL-X API scale -> the SDK gripper scale."""
        a_lo, a_hi = self.api_range
        span = a_hi - a_lo
        if abs(span) < 1e-9:
            return self.sdk_range[0]
        normalized = (float(api_value) - a_lo) / span
        lo, hi = self.sdk_range
        return float(np.clip(normalized, 0.0, 1.0) * (hi - lo) + lo)

    def describe(self) -> dict:
        return {
            "arm_base_origin_urdf_m": self.origin.tolist(),
            "flange_to_tool_m": self.flange_to_tool.tolist(),
            "rotation_applied": False,
            "gripper_type": self.gripper_type,
            "gripper_sdk_range": list(self.sdk_range),
            "gripper_api_range": list(self.api_range),
        }


def load(path: Path | None = None) -> ArmFrame:
    path = Path(path or DEFAULT_CALIBRATION)
    if not path.is_file():
        raise FileNotFoundError(
            f"arm calibration not found: {path}\n"
            "Run robot_probe.py on the robot, then validate_arm_frame.py, then set "
            "QUANTA_ARM_CALIBRATION or place the file at the default path.")
    data = json.loads(path.read_text(encoding="utf-8"))
    origin = data.get("arm_base_origin_urdf_m") or {}
    # Both arms measured identically; use the left entry and let a per-arm value
    # override it when a future calibration differs.
    left = origin.get("left")
    if left is None:
        raise ValueError(f"{path}: arm_base_origin_urdf_m.left missing")
    tool = data.get("flange_to_tool_m") or [0.0, 0.0, 0.0]
    gripper = data.get("gripper") or {}
    return ArmFrame(
        origin=np.asarray(left, dtype=float),
        flange_to_tool=np.asarray(tool, dtype=float),
        gripper_type=str(gripper.get("type", "G")),
        sdk_range=tuple(gripper.get("sdk_range", (0.0, 4.5))),
        api_range=tuple(gripper.get("api_range", (0.0, 1.526))),
    )
