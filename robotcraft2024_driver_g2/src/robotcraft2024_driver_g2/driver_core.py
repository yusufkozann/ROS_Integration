"""ROS-independent sensor conversion and quaternion helpers for the RobotCraft 2024 driver."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Dict, Tuple


@dataclass(frozen=True)
class IRSensorSpec:
    """Configuration for a Sharp GP2Y0A21YK0F infrared range sensor."""

    name: str
    frame_id: str
    input_topic: str
    output_topic: str
    field_of_view_rad: float = 0.034906585  # ~2 degrees
    min_range_m: float = 0.10
    max_range_m: float = 0.80


DEFAULT_IR_SENSORS: Dict[str, IRSensorSpec] = {
    "front": IRSensorSpec("front", "front_ir", "/front_distance", "/ir_front_sensor"),
    "right": IRSensorSpec("right", "right_ir", "/right_distance", "/ir_right_sensor"),
    "left": IRSensorSpec("left", "left_ir", "/left_distance", "/ir_left_sensor"),
}


def sanitize_ir_distance(
    raw_value: float,
    spec: IRSensorSpec,
    input_in_millimeters: bool = False,
) -> float:
    """Convert raw IR reading to meters and clamp within valid sensor bounds.

    Non-finite readings return ``float('inf')`` per REP-117 semantics for invalid
    or out-of-range measurements.
    """
    if not math.isfinite(raw_value) or raw_value <= 0.0:
        return float("inf")

    distance_m = raw_value / 1000.0 if input_in_millimeters else float(raw_value)
    if distance_m < spec.min_range_m:
        return spec.min_range_m
    if distance_m > spec.max_range_m:
        return float("inf")
    return distance_m


def normalize_quaternion(x: float, y: float, z: float, w: float) -> Tuple[float, float, float, float]:
    """Return a unit quaternion; falls back to identity (0, 0, 0, 1) if norm is degenerate."""
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values):
        return (0.0, 0.0, 0.0, 1.0)
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-9:
        return (0.0, 0.0, 0.0, 1.0)
    return (x / norm, y / norm, z / norm, w / norm)
