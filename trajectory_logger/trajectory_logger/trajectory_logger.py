from __future__ import annotations

import json
import math
import os
import subprocess
import sys
import time
from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Iterable

import rclpy
from gazebo_msgs.msg import ContactsState
from gazebo_msgs.srv import GetEntityState
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster
from std_msgs.msg import Empty as EmptyMsg, String


Vector3 = tuple[float, float, float]
Quaternion = tuple[float, float, float, float]


class TimestampAlignmentError(ValueError):
    pass


@dataclass(frozen=True)
class Pose3:
    position: Vector3
    orientation: Quaternion


@dataclass(frozen=True)
class RigidTransform:
    translation: Vector3
    rotation: Quaternion


@dataclass(frozen=True)
class StampedPose:
    stamp_sec: float
    pose: Pose3


def _finite(values: Iterable[float]) -> bool:
    return all(math.isfinite(value) for value in values)


def _number_or_none(value: float) -> float | None:
    return float(value) if math.isfinite(float(value)) else None


def _claim_evaluation_marker(run_dir: Path) -> bool:
    marker = run_dir / "evaluation.triggered"
    try:
        descriptor = os.open(marker, os.O_CREAT | os.O_EXCL | os.O_WRONLY, 0o600)
    except FileExistsError:
        return False
    with os.fdopen(descriptor, "w", encoding="utf-8") as marker_file:
        marker_file.write(f"{datetime.now(timezone.utc).isoformat()}\n")
        marker_file.flush()
        os.fsync(marker_file.fileno())
    return True


def _gazebo_model_from_collision_name(name: str) -> str:
    parts = name.split("::")
    if parts and parts[0] in ("world", "default"):
        parts = parts[1:]
    return parts[0].split("/", 1)[0] if parts else ""


def normalize_quaternion(q: Quaternion) -> Quaternion:
    if not _finite(q):
        raise ValueError("Quaternion components must be finite")
    norm = math.sqrt(sum(component * component for component in q))
    if norm <= 1e-12:
        raise ValueError("Quaternion norm must be positive")
    return tuple(component / norm for component in q)  # type: ignore[return-value]


def quaternion_multiply(a: Quaternion, b: Quaternion) -> Quaternion:
    ax, ay, az, aw = normalize_quaternion(a)
    bx, by, bz, bw = normalize_quaternion(b)
    return normalize_quaternion(
        (
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz,
        )
    )


def quaternion_inverse(q: Quaternion) -> Quaternion:
    x, y, z, w = normalize_quaternion(q)
    return (-x, -y, -z, w)


def rotate_vector(q: Quaternion, vector: Vector3) -> Vector3:
    x, y, z, w = normalize_quaternion(q)
    vx, vy, vz = vector
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + y * tz - z * ty,
        vy + w * ty + z * tx - x * tz,
        vz + w * tz + x * ty - y * tx,
    )


def compose_transforms(a: RigidTransform, b: RigidTransform) -> RigidTransform:
    translated = rotate_vector(a.rotation, b.translation)
    return RigidTransform(
        tuple(a.translation[i] + translated[i] for i in range(3)),
        quaternion_multiply(a.rotation, b.rotation),
    )


def inverse_transform(transform: RigidTransform) -> RigidTransform:
    rotation = quaternion_inverse(transform.rotation)
    translated = rotate_vector(rotation, transform.translation)
    return RigidTransform(tuple(-component for component in translated), rotation)


def world_to_odom_transform(world_base: Pose3, odom_base: Pose3) -> RigidTransform:
    world_from_base = RigidTransform(
        world_base.position, normalize_quaternion(world_base.orientation)
    )
    odom_from_base = RigidTransform(
        odom_base.position, normalize_quaternion(odom_base.orientation)
    )
    return compose_transforms(world_from_base, inverse_transform(odom_from_base))


def transform_pose(transform: RigidTransform | None, pose: Pose3) -> Pose3:
    if transform is None:
        raise ValueError("A valid transform is required")
    rotated = rotate_vector(transform.rotation, pose.position)
    return Pose3(
        tuple(transform.translation[i] + rotated[i] for i in range(3)),
        quaternion_multiply(transform.rotation, pose.orientation),
    )


def world_to_odom_pose(world_from_odom: RigidTransform, world_pose: Pose3) -> Pose3:
    return transform_pose(inverse_transform(world_from_odom), world_pose)


def _slerp(a: Quaternion, b: Quaternion, fraction: float) -> Quaternion:
    qa = normalize_quaternion(a)
    qb = normalize_quaternion(b)
    dot = sum(qa[i] * qb[i] for i in range(4))
    if dot < 0.0:
        qb = tuple(-value for value in qb)  # type: ignore[assignment]
        dot = -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:
        return normalize_quaternion(
            tuple(qa[i] + fraction * (qb[i] - qa[i]) for i in range(4))  # type: ignore[arg-type]
        )
    angle = math.acos(dot)
    sin_angle = math.sin(angle)
    first = math.sin((1.0 - fraction) * angle) / sin_angle
    second = math.sin(fraction * angle) / sin_angle
    return normalize_quaternion(
        tuple(first * qa[i] + second * qb[i] for i in range(4))  # type: ignore[arg-type]
    )


def interpolate_pose_at(
    samples: Iterable[StampedPose],
    stamp_sec: float,
    tolerance_sec: float,
) -> tuple[Pose3, float]:
    if not math.isfinite(stamp_sec):
        raise TimestampAlignmentError("Requested timestamp is not finite")
    if not math.isfinite(tolerance_sec) or tolerance_sec <= 0.0:
        raise ValueError("Synchronization tolerance must be finite and positive")
    ordered = sorted(samples, key=lambda sample: sample.stamp_sec)
    if not ordered:
        raise TimestampAlignmentError("No odometry samples are available")

    exact = [sample for sample in ordered if abs(sample.stamp_sec - stamp_sec) <= 1e-9]
    if exact:
        return exact[-1].pose, 0.0

    before = [sample for sample in ordered if sample.stamp_sec < stamp_sec]
    after = [sample for sample in ordered if sample.stamp_sec > stamp_sec]
    if not before or not after:
        raise TimestampAlignmentError("No odometry samples bracket the source timestamp")
    left, right = before[-1], after[0]
    left_error = stamp_sec - left.stamp_sec
    right_error = right.stamp_sec - stamp_sec
    if max(left_error, right_error) > tolerance_sec:
        raise TimestampAlignmentError(
            "Odometry bracket exceeds synchronization tolerance "
            f"({left_error:.6f}s, {right_error:.6f}s > {tolerance_sec:.6f}s)"
        )
    span = right.stamp_sec - left.stamp_sec
    if span <= 0.0:
        raise TimestampAlignmentError("Odometry timestamps are not strictly increasing")
    fraction = left_error / span
    position = tuple(
        left.pose.position[i] + fraction * (right.pose.position[i] - left.pose.position[i])
        for i in range(3)
    )
    orientation = _slerp(left.pose.orientation, right.pose.orientation, fraction)
    return Pose3(position, orientation), max(left_error, right_error)


def interpolate_transform_at(
    samples: Iterable[tuple[float, RigidTransform, float]],
    stamp_sec: float,
    tolerance_sec: float,
) -> tuple[RigidTransform, float, float]:
    if not math.isfinite(stamp_sec):
        raise TimestampAlignmentError("Requested timestamp is not finite")
    if not math.isfinite(tolerance_sec) or tolerance_sec <= 0.0:
        raise ValueError("Synchronization tolerance must be finite and positive")
    ordered = sorted(samples, key=lambda sample: sample[0])
    exact = [sample for sample in ordered if abs(sample[0] - stamp_sec) <= 1e-9]
    if exact:
        _, transform, odom_sync_error = exact[-1]
        if odom_sync_error > tolerance_sec:
            raise TimestampAlignmentError(
                "Transform odometry match exceeds synchronization tolerance"
            )
        return transform, 0.0, odom_sync_error

    before = [sample for sample in ordered if sample[0] < stamp_sec]
    after = [sample for sample in ordered if sample[0] > stamp_sec]
    if not before or not after:
        raise TimestampAlignmentError("No transform samples bracket the source timestamp")
    left, right = before[-1], after[0]
    left_error = stamp_sec - left[0]
    right_error = right[0] - stamp_sec
    if max(left_error, right_error) > tolerance_sec:
        raise TimestampAlignmentError("Transform samples exceed synchronization tolerance")
    odom_sync_error = max(left[2], right[2])
    if odom_sync_error > tolerance_sec:
        raise TimestampAlignmentError(
            "Transform odometry match exceeds synchronization tolerance"
        )
    span = right[0] - left[0]
    if span <= 0.0:
        raise TimestampAlignmentError("Transform timestamps are not strictly increasing")
    fraction = left_error / span
    translation = tuple(
        left[1].translation[index]
        + fraction * (right[1].translation[index] - left[1].translation[index])
        for index in range(3)
    )
    rotation = _slerp(left[1].rotation, right[1].rotation, fraction)
    return (
        RigidTransform(translation, rotation),
        max(left_error, right_error),
        odom_sync_error,
    )


def stamp_to_sec(stamp: Any) -> float:
    return float(stamp.sec) + float(stamp.nanosec) * 1e-9


def pose_from_message(message: Any) -> Pose3:
    position = message.position
    orientation = message.orientation
    pose = Pose3(
        (float(position.x), float(position.y), float(position.z)),
        (
            float(orientation.x),
            float(orientation.y),
            float(orientation.z),
            float(orientation.w),
        ),
    )
    if not _finite((*pose.position, *pose.orientation)):
        raise ValueError("Pose contains non-finite values")
    return Pose3(pose.position, normalize_quaternion(pose.orientation))


def pose_dict(pose: Pose3) -> dict[str, Any]:
    return {
        "position_m": list(pose.position),
        "orientation_xyzw": list(pose.orientation),
    }


def transform_dict(transform: RigidTransform) -> dict[str, Any]:
    return {
        "translation_m": list(transform.translation),
        "rotation_xyzw": list(transform.rotation),
    }


class TrajectoryLogger(Node):
    def __init__(self) -> None:
        super().__init__("trajectory_logger")
        self.declare_parameter("robot_model_name", "tiago_lite")
        self.declare_parameter("robot_base_frame", "base_footprint")
        self.declare_parameter("world_frame", "world")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("state_service", "/gazebo/get_entity_state")
        self.declare_parameter(
            "actor_model_names",
            [
                "group_01_person_01_male_suit",
                "group_01_person_02_female",
                "group_02_person_01_female",
                "group_02_person_02_male",
            ],
        )
        self.declare_parameter("sync_tolerance_sec", 0.05)
        self.declare_parameter("state_query_rate_hz", 50.0)
        self.declare_parameter("actor_query_rate_hz", 10.0)
        self.declare_parameter("velocity_max_gap_sec", 1.0)
        self.declare_parameter("groups_world_json", "[]")
        self.declare_parameter("target_world_json", "")
        self.declare_parameter("contact_topic", "")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("experiment_metadata_json", "{}")
        self.declare_parameter("evaluation_config_json", "{}")
        self.declare_parameter("policy_name", "unknown")
        self.declare_parameter("world_name", "unknown")
        self.declare_parameter("robot_configuration", "tiago_lite")
        self.declare_parameter("random_seed", -1)
        self.declare_parameter(
            "output_dir", "/workspaces/GP_Navigation_Experiment/results"
        )
        self.declare_parameter("run_id", "")

        self.world_frame = str(self.get_parameter("world_frame").value)
        self.odom_frame = str(self.get_parameter("odom_frame").value)
        self.robot_model_name = str(self.get_parameter("robot_model_name").value)
        self.base_frame = str(self.get_parameter("robot_base_frame").value)
        self.tolerance = float(self.get_parameter("sync_tolerance_sec").value)
        self.velocity_max_gap = float(
            self.get_parameter("velocity_max_gap_sec").value
        )
        self.actors = [str(name) for name in self.get_parameter("actor_model_names").value]
        if not self.world_frame or not self.odom_frame or not self.robot_model_name:
            raise ValueError("Frame names and robot model name must not be empty")
        if not math.isfinite(self.tolerance) or self.tolerance <= 0.0:
            raise ValueError("sync_tolerance_sec must be finite and positive")
        if not math.isfinite(self.velocity_max_gap) or self.velocity_max_gap <= 0.0:
            raise ValueError("velocity_max_gap_sec must be finite and positive")
        if len(set(self.actors)) != len(self.actors):
            raise ValueError("actor_model_names must contain unique stable entity names")

        self.groups = json.loads(str(self.get_parameter("groups_world_json").value))
        target_json = str(self.get_parameter("target_world_json").value)
        self.target = json.loads(target_json) if target_json else None
        self.experiment_metadata = json.loads(
            str(self.get_parameter("experiment_metadata_json").value)
        )
        self.evaluation_config = json.loads(
            str(self.get_parameter("evaluation_config_json").value)
        )
        if not isinstance(self.experiment_metadata, dict):
            raise ValueError("experiment_metadata_json must be a JSON object")
        if not isinstance(self.evaluation_config, dict):
            raise ValueError("evaluation_config_json must be a JSON object")
        self._validate_static_configuration()

        run_id = str(self.get_parameter("run_id").value).strip()
        if not run_id:
            run_id = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S.%fZ")
        self.run_id = run_id
        self.run_dir = Path(str(self.get_parameter("output_dir").value)).expanduser() / (
            f"trajectory_{self.run_id}"
        )
        self.run_dir.mkdir(parents=True, exist_ok=False)
        self._files = {
            "trajectory": (self.run_dir / "trajectory.jsonl").open("w", encoding="utf-8"),
            "scans": (self.run_dir / "scans.jsonl").open("w", encoding="utf-8"),
            "commands": (self.run_dir / "commands.jsonl").open("w", encoding="utf-8"),
            "gp_predictions": (self.run_dir / "gp_predictions.jsonl").open("w", encoding="utf-8"),
            "contacts": (self.run_dir / "contacts.jsonl").open("w", encoding="utf-8"),
            "diagnostics": (self.run_dir / "diagnostics.jsonl").open("w", encoding="utf-8"),
            "transforms": (self.run_dir / "transforms.jsonl").open("w", encoding="utf-8"),
            "humans": (self.run_dir / "humans.jsonl").open("w", encoding="utf-8"),
            "groups": (self.run_dir / "groups.jsonl").open("w", encoding="utf-8"),
            "target": (self.run_dir / "target.jsonl").open("w", encoding="utf-8"),
        }

        self.odom_samples: deque[StampedPose] = deque(maxlen=500)
        self._last_odom_stamp = -math.inf
        self.pending_robot: deque[tuple[float, Pose3]] = deque()
        self.transform_samples: deque[tuple[float, RigidTransform, float]] = deque(
            maxlen=500
        )
        self.pending_actors: deque[dict[str, Any]] = deque()
        self.actor_futures: dict[str, Any] = {}
        self.last_actor_pose: dict[str, tuple[float, Pose3]] = {}
        self._last_actor_stamp: dict[str, float] = {}
        self._robot_future: Any | None = None
        self._actor_index = 0
        self._last_actor_query_wall = 0.0
        self._last_static_record_stamp = -1.0
        self._warned_tf = False
        self._finalized = False
        self._completion_status: str | None = None
        self._completion_reason: str | None = None
        self._completion_source: str | None = None
        self._completion_requested = False
        self._completion_deadline_wall = 0.0
        self._evaluation_triggered = False

        self.tf_broadcaster = TransformBroadcaster(self)
        self.state_client = self.create_client(
            GetEntityState, str(self.get_parameter("state_service").value)
        )
        self.create_subscription(
            Odometry, str(self.get_parameter("odom_topic").value), self._odom_callback, 100
        )
        self.create_subscription(Twist, "/cmd_vel", self._command_callback, 100)
        self.create_subscription(
            LaserScan,
            str(self.get_parameter("scan_topic").value),
            self._scan_callback,
            20,
        )
        self.create_subscription(
            String,
            "/gp_controller/inference_diagnostics",
            self._gp_diagnostics_callback,
            100,
        )
        self.create_subscription(
            EmptyMsg, "/metrics/finish", self._legacy_finish_callback, 10
        )
        self.create_subscription(
            String, "/experiment/complete", self._experiment_complete_callback, 10
        )
        contact_topic = str(self.get_parameter("contact_topic").value).strip()
        if contact_topic:
            self.create_subscription(
                ContactsState, contact_topic, self._contacts_callback, 100
            )

        state_rate = float(self.get_parameter("state_query_rate_hz").value)
        actor_rate = float(self.get_parameter("actor_query_rate_hz").value)
        if not math.isfinite(state_rate) or state_rate <= 0.0:
            raise ValueError("state_query_rate_hz must be finite and positive")
        if not math.isfinite(actor_rate) or actor_rate <= 0.0:
            raise ValueError("actor_query_rate_hz must be finite and positive")
        robot_query_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(
            1.0 / state_rate,
            self._robot_state_tick,
            clock=robot_query_clock,
        )
        pending_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.01, self._process_pending, clock=pending_clock)
        self.create_timer(1.0 / actor_rate, self._actor_state_tick)
        self.create_timer(0.1, self._static_configuration_tick)

        self._metadata = {
            "run_id": self.run_id,
            "policy_name": str(self.get_parameter("policy_name").value),
            "world_name": str(self.get_parameter("world_name").value),
            "robot_configuration": str(self.get_parameter("robot_configuration").value),
            "random_seed": (
                int(self.get_parameter("random_seed").value)
                if int(self.get_parameter("random_seed").value) >= 0
                else None
            ),
            "experiment": self.experiment_metadata,
            "evaluation_config": self.evaluation_config,
            "started_wall_time_utc": datetime.now(timezone.utc).isoformat(),
            "started_sim_time_s": None,
            "ended_sim_time_s": None,
            "completion": {
                "status": "running",
                "reason": None,
                "source": None,
                "evaluation_status": "not_started",
            },
            "software": {
                "python_version": sys.version.split()[0],
                "ros_distro": os.environ.get("ROS_DISTRO"),
                "logger_package_version": "0.1.0",
            },
            "gp_model_identity": None,
            "state_source": {
                "service": str(self.get_parameter("state_service").value),
                "message_type": "gazebo_msgs/srv/GetEntityState",
                "timestamp": "response.header.stamp (Gazebo simulation time)",
                "world_frame": self.world_frame,
                "robot_model_name": self.robot_model_name,
                "robot_pose_reference": (
                    "Gazebo model root; expected to coincide with base_footprint"
                ),
                "query_schedule": (
                    "steady-clock polling; source timestamp remains "
                    "GetEntityState.response.header.stamp"
                ),
            },
            "odometry_source": {
                "topic": str(self.get_parameter("odom_topic").value),
                "frame_id": self.odom_frame,
                "child_frame_id": self.base_frame,
                "timestamp": "Odometry.header.stamp",
            },
            "transform": {
                "parent_frame": self.world_frame,
                "child_frame": self.odom_frame,
                "calculation": "T_world_odom = T_world_base * inverse(T_odom_base)",
                "published_stamp": "matched Gazebo robot-state response timestamp",
                "sync_tolerance_sec": self.tolerance,
                "odom_interpolation": "linear position interpolation and quaternion SLERP",
                "velocity_max_gap_sec": self.velocity_max_gap,
            },
            "actor_model_names": self.actors,
            "groups_world": self.groups,
            "target_world": self.target,
            "recording_sources": {
                "robot_trajectory": {
                    "topic": str(self.get_parameter("odom_topic").value),
                    "timestamp": "Odometry.header.stamp",
                    "frame_id": self.odom_frame,
                    "child_frame_id": self.base_frame,
                },
                "laser_scan": {
                    "topic": str(self.get_parameter("scan_topic").value),
                    "timestamp": "LaserScan.header.stamp",
                    "frame_id": "LaserScan.header.frame_id",
                    "raw_ranges_units": (
                        "m; non-finite readings encoded as null with a false validity mask"
                    ),
                },
                "nonhuman_obstacle_distance": {
                    "available": False,
                    "unavailable_reason": (
                        "Raw scans are preserved, but no validated human/obstacle "
                        "segmentation source is configured"
                    ),
                },
                "commanded_velocity": {
                    "topic": "/cmd_vel",
                    "timestamp": (
                        "logger callback receipt time in simulation clock; Twist has no header"
                    ),
                    "coordinate_frame": self.base_frame,
                },
                "gp_uncertainty": {
                    "topic": "/gp_controller/inference_diagnostics",
                    "timestamp": (
                        "prediction_stamp_sim_s; associated odometry and scan stamps are preserved"
                    ),
                    "physical_units": (
                        "m^2/s^2 for linear variance and rad^2/s^2 for angular variance"
                    ),
                },
                "contacts": {
                    "topic": contact_topic or None,
                    "available": bool(contact_topic),
                    "unavailable_reason": (
                        None if contact_topic else
                        "No contact topic configured; proximity is not treated as physical contact"
                    ),
                    "classification": (
                        "Gazebo collision names matched against robot model and "
                        "configured actor model names"
                    ),
                },
                "completion_topics": ["/experiment/complete", "/metrics/finish"],
            },
            "simulation_time_enabled": bool(self.get_parameter("use_sim_time").value),
        }
        self._write_metadata()
        self.get_logger().info(
            f"Logging timestamped Gazebo states to {self.run_dir}; "
            f"publishing {self.world_frame}->{self.odom_frame} only after "
            f"odometry is bracketed within {self.tolerance:.3f}s."
        )

    def _validate_static_configuration(self) -> None:
        if not isinstance(self.groups, list):
            raise ValueError("groups_world_json must be a JSON list")
        for group in self.groups:
            if not isinstance(group, dict) or not group.get("group_id"):
                raise ValueError("Each group must have a stable group_id")
            if not isinstance(group["group_id"], str):
                raise ValueError("Each group_id must be a string")
            if len(group.get("center", [])) != 3:
                raise ValueError("Each group center must be a world-frame [x, y, z]")
            radius = float(group.get("radius_m", float("nan")))
            if not math.isfinite(radius) or radius <= 0.0:
                raise ValueError("Each group radius_m must be finite and positive")
            if not all(math.isfinite(float(value)) for value in group["center"]):
                raise ValueError("Group centers must be finite")
            member_ids = group.get("member_ids")
            if (
                not isinstance(member_ids, list)
                or not member_ids
                or any(
                    not isinstance(member_id, str) or not member_id
                    for member_id in member_ids
                )
            ):
                raise ValueError("Each group must include non-empty string member_ids")
            if len(set(member_ids)) != len(member_ids):
                raise ValueError("Group member_ids must be unique")
            polygon = group.get("o_space_polygon_world")
            if polygon is not None:
                if not isinstance(polygon, list) or len(polygon) < 3:
                    raise ValueError("o_space_polygon_world must contain at least three points")
                for point in polygon:
                    if not isinstance(point, list) or len(point) not in (2, 3):
                        raise ValueError("O-space polygon points must be [x, y] or [x, y, z]")
                    if not all(math.isfinite(float(value)) for value in point):
                        raise ValueError("O-space polygon coordinates must be finite")
        if self.target is not None:
            if not isinstance(self.target, dict) or not self.target.get("target_id"):
                raise ValueError("target_world_json must include target_id")
            if not isinstance(self.target["target_id"], str):
                raise ValueError("target_id must be a string")
            if len(self.target.get("position", [])) != 3:
                raise ValueError("Target position must be a world-frame [x, y, z]")
            if len(self.target.get("orientation_xyzw", [])) != 4:
                raise ValueError("Target orientation must be world-frame quaternion [x, y, z, w]")
            values = [*self.target["position"], *self.target["orientation_xyzw"]]
            if not all(math.isfinite(float(value)) for value in values):
                raise ValueError("Target pose must contain finite values")
            normalize_quaternion(tuple(float(value) for value in self.target["orientation_xyzw"]))
            for name in ("position_tolerance_m", "heading_tolerance_rad"):
                if name in self.target:
                    value = float(self.target[name])
                    if not math.isfinite(value) or value <= 0.0:
                        raise ValueError(f"Target {name} must be finite and positive")
            if "group_id" in self.target and not isinstance(self.target["group_id"], str):
                raise ValueError("Target group_id must be a string")

    def _write_jsonl(self, key: str, record: dict[str, Any]) -> None:
        serialized = json.dumps(record, allow_nan=False, separators=(",", ":"))
        self._files[key].write(serialized + "\n")

    def _write_metadata(self) -> None:
        temp_path = self.run_dir / "metadata.json.tmp"
        serialized = json.dumps(self._metadata, indent=2, allow_nan=False) + "\n"
        with temp_path.open("w", encoding="utf-8") as file:
            file.write(serialized)
            file.flush()
            os.fsync(file.fileno())
        temp_path.replace(self.run_dir / "metadata.json")
        directory_fd = os.open(self.run_dir, os.O_RDONLY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)

    def _record_diagnostic(self, event: str, reason: str, **details: Any) -> None:
        self._write_jsonl(
            "diagnostics",
            {
                "event": event,
                "reason": reason,
                "receipt_stamp_sim_s": stamp_to_sec(
                    self.get_clock().now().to_msg()
                ),
                **details,
            },
        )

    def _command_callback(self, message: Twist) -> None:
        stamp = stamp_to_sec(self.get_clock().now().to_msg())
        values = [
            message.linear.x, message.linear.y, message.linear.z,
            message.angular.x, message.angular.y, message.angular.z,
        ]
        valid = _finite(values)
        self._write_jsonl(
            "commands",
            {
                "receipt_stamp_sim_s": stamp,
                "source_stamp_sim_s": None,
                "timestamp_policy": (
                    "callback_received_time; geometry_msgs/Twist has no source header"
                ),
                "source_topic": "/cmd_vel",
                "coordinate_frame": self.base_frame,
                "linear_mps": [
                    float(value) if math.isfinite(value) else None for value in values[:3]
                ],
                "angular_radps": [
                    float(value) if math.isfinite(value) else None for value in values[3:]
                ],
                "linear_x_mps": (
                    float(message.linear.x) if math.isfinite(message.linear.x) else None
                ),
                "angular_z_radps": (
                    float(message.angular.z) if math.isfinite(message.angular.z) else None
                ),
                "valid": valid,
                "invalid_reason": (
                    None if valid else "non_finite_command_component"
                ),
            },
        )

    def _scan_callback(self, message: LaserScan) -> None:
        ranges = [_number_or_none(value) for value in message.ranges]
        range_min = _number_or_none(message.range_min)
        range_max = _number_or_none(message.range_max)
        bounds_valid = (
            range_min is not None
            and range_max is not None
            and range_min >= 0.0
            and range_max > range_min
        )
        range_mask = [
            bounds_valid
            and value is not None
            and range_min <= value <= range_max
            for value in ranges
        ]
        intensities = [_number_or_none(value) for value in message.intensities]
        valid = (
            math.isfinite(stamp_to_sec(message.header.stamp))
            and len(ranges) > 0
            and bounds_valid
        )
        self._write_jsonl(
            "scans",
            {
                "source_stamp_sim_s": stamp_to_sec(message.header.stamp),
                "source_topic": str(self.get_parameter("scan_topic").value),
                "source_frame": message.header.frame_id or None,
                "angle_min_rad": _number_or_none(message.angle_min),
                "angle_max_rad": _number_or_none(message.angle_max),
                "angle_increment_rad": _number_or_none(message.angle_increment),
                "time_increment_sec": _number_or_none(message.time_increment),
                "scan_time_sec": _number_or_none(message.scan_time),
                "range_min_m": range_min,
                "range_max_m": range_max,
                "ranges_m": ranges,
                "range_valid_mask": range_mask,
                "valid_range_count": sum(range_mask),
                "non_finite_range_count": sum(value is None for value in ranges),
                "intensities": intensities,
                "valid": valid,
                "invalid_reason": None if valid else "invalid_scan_metadata_or_empty_ranges",
            },
        )

    def _gp_diagnostics_callback(self, message: String) -> None:
        receipt_stamp = stamp_to_sec(self.get_clock().now().to_msg())
        try:
            data = json.loads(
                message.data,
                parse_constant=lambda value: (_ for _ in ()).throw(
                    ValueError(f"Invalid JSON numeric constant: {value}")
                ),
            )
            if not isinstance(data, dict):
                raise ValueError("GP diagnostic must be a JSON object")
        except (json.JSONDecodeError, ValueError) as error:
            self._write_jsonl(
                "gp_predictions",
                {
                    "receipt_stamp_sim_s": receipt_stamp,
                    "source_stamp_sim_s": None,
                    "valid": False,
                    "uncertainty_valid": False,
                    "invalid_reason": f"invalid_gp_diagnostic_json: {error}",
                    "raw_message": message.data,
                },
            )
            return
        record = {
            "receipt_stamp_sim_s": receipt_stamp,
            "source_stamp_sim_s": data.get("prediction_stamp_sim_s"),
            "robot_state_stamp_sim_s": data.get("robot_state_stamp_sim_s"),
            "scan_source_stamp_sim_s": data.get("scan_source_stamp_sim_s"),
            "timestamp_policy": (
                "source timestamps supplied by GP controller; receipt time retained separately"
            ),
            **data,
        }
        uncertainty = data.get("predictive_variance_physical")
        uncertainty_valid = (
            isinstance(uncertainty, list)
            and len(uncertainty) == 2
            and all(
                isinstance(value, (int, float))
                and math.isfinite(float(value))
                and float(value) >= 0.0
                for value in uncertainty
            )
            and data.get("valid") is True
        )
        record["uncertainty_valid"] = uncertainty_valid
        model_identity = data.get("model_identity")
        if (
            isinstance(model_identity, dict)
            and self._metadata.get("gp_model_identity") is None
        ):
            self._metadata["gp_model_identity"] = model_identity
            model_name = model_identity.get("model_name")
            if isinstance(model_name, str) and self._metadata["policy_name"] == "unknown":
                self._metadata["policy_name"] = model_name
            self._write_metadata()
        if not uncertainty_valid:
            record["uncertainty_invalid_reason"] = (
                "missing_or_invalid_physical_predictive_variance"
            )
        self._write_jsonl("gp_predictions", record)

    def _contacts_callback(self, message: ContactsState) -> None:
        stamp = stamp_to_sec(message.header.stamp)
        if not message.states:
            self._write_jsonl(
                "contacts",
                {
                    "source_stamp_sim_s": stamp,
                    "source_topic": str(self.get_parameter("contact_topic").value),
                    "source_frame": message.header.frame_id or None,
                    "contact_active": False,
                    "robot_involved": False,
                    "classification": "no_contact",
                    "valid": math.isfinite(stamp),
                    "invalid_reason": (
                        None if math.isfinite(stamp) else "non_finite_contact_timestamp"
                    ),
                },
            )
            return
        for contact in message.states:
            first = str(contact.collision1_name)
            second = str(contact.collision2_name)
            first_model = _gazebo_model_from_collision_name(first)
            second_model = _gazebo_model_from_collision_name(second)
            robot_involved = (
                first_model == self.robot_model_name
                or second_model == self.robot_model_name
            )
            other_model = (
                second_model if first_model == self.robot_model_name else first_model
            )
            if not robot_involved:
                classification = "not_robot_contact"
            elif other_model in self.actors:
                classification = "robot_human"
            else:
                classification = "robot_obstacle"
            self._write_jsonl(
                "contacts",
                {
                    "source_stamp_sim_s": stamp,
                    "source_topic": str(self.get_parameter("contact_topic").value),
                    "source_frame": message.header.frame_id or None,
                    "collision1_name": first,
                    "collision2_name": second,
                    "contact_active": True,
                    "robot_involved": robot_involved,
                    "other_model_name": other_model if robot_involved else None,
                    "classification": classification,
                    "contact_point_count": len(contact.contact_positions),
                    "valid": math.isfinite(stamp),
                    "invalid_reason": (
                        None if math.isfinite(stamp)
                        else "non_finite_contact_timestamp"
                    ),
                },
            )

    def _legacy_finish_callback(self, _message: EmptyMsg) -> None:
        self._finalize_and_evaluate(
            "completed", "legacy /metrics/finish signal", "/metrics/finish"
        )

    def _experiment_complete_callback(self, message: String) -> None:
        try:
            event = json.loads(message.data)
        except json.JSONDecodeError as error:
            self.get_logger().error(f"Ignoring malformed /experiment/complete event: {error}")
            self._record_diagnostic(
                "completion_rejected", f"invalid_json: {error}", raw_message=message.data
            )
            return
        if not isinstance(event, dict):
            self._record_diagnostic(
                "completion_rejected", "completion event must be a JSON object"
            )
            return
        status = event.get("status", "completed")
        reason = event.get("reason", "experiment completion event")
        if status not in ("completed", "manual_stop", "failed"):
            self._record_diagnostic(
                "completion_rejected", f"unsupported completion status: {status!r}"
            )
            return
        if not isinstance(reason, str) or not reason.strip():
            self._record_diagnostic(
                "completion_rejected", "completion reason must be a non-empty string"
            )
            return
        self._finalize_and_evaluate(status, reason, "/experiment/complete")

    def _finalize_and_evaluate(
        self, status: str, reason: str, source: str
    ) -> None:
        if self._finalized or self._completion_requested:
            self.get_logger().warning("Ignoring duplicate experiment completion event")
            return
        self._completion_status = status
        self._completion_reason = reason
        self._completion_source = source
        self._completion_requested = True
        self._completion_deadline_wall = time.monotonic() + 1.0

    def _finish_completed_run(self) -> None:
        if self._finalized:
            return
        self._completion_requested = False
        self._finalize_streams(self._completion_source)
        self._run_evaluator_once()
        if rclpy.ok():
            rclpy.shutdown()

    def _finalize_manual_stop(self) -> None:
        if self._finalized:
            return
        self._completion_status = "manual_stop"
        self._completion_reason = "keyboard interrupt"
        self._completion_source = "SIGINT"
        self._completion_requested = True
        self._process_robot_states(force=True)
        self._process_actor_states(force=True)
        outstanding = len(self.actor_futures) + int(self._robot_future is not None)
        if outstanding:
            self._record_diagnostic(
                "completion_pending_queries",
                "Outstanding Gazebo state queries were cancelled during manual stop",
                outstanding_query_count=outstanding,
            )
        if self._robot_future is not None:
            self._robot_future.cancel()
            self._robot_future = None
        for future in self.actor_futures.values():
            future.cancel()
        self.actor_futures.clear()
        self._finish_completed_run()

    def _finalize_streams(self, source: str | None) -> None:
        if self._finalized:
            return
        self._metadata["ended_sim_time_s"] = stamp_to_sec(
            self.get_clock().now().to_msg()
        )
        self._metadata["ended_wall_time_utc"] = datetime.now(timezone.utc).isoformat()
        self._metadata["completion"] = {
            "status": self._completion_status or "incomplete",
            "reason": self._completion_reason or "logger shutdown without a completion event",
            "source": source,
            "evaluation_status": "pending" if source else "not_started",
        }
        failures = []
        for file in self._files.values():
            try:
                file.flush()
                os.fsync(file.fileno())
            except OSError as error:
                failures.append(str(error))
            finally:
                try:
                    file.close()
                except OSError as error:
                    failures.append(str(error))
        if failures:
            self._metadata["completion"]["finalization_errors"] = failures
            self._metadata["completion"]["evaluation_status"] = "not_started"
        self._finalized = True
        self._write_metadata()
        if failures:
            raise OSError("Failed to flush one or more trajectory streams: " + "; ".join(failures))

    def _run_evaluator_once(self) -> None:
        if self._evaluation_triggered:
            return
        if not _claim_evaluation_marker(self.run_dir):
            self._evaluation_triggered = True
            self.get_logger().warning(
                "Evaluation already triggered for this run; refusing duplicate execution"
            )
            return
        self._evaluation_triggered = True
        self._metadata["completion"]["evaluation_status"] = "running"
        self._write_metadata()
        evaluator = Path(__file__).with_name("trajectory_evaluator.py")
        try:
            result = subprocess.run(
                [sys.executable, str(evaluator), "--run-dir", str(self.run_dir)],
                check=False,
                capture_output=True,
                text=True,
                timeout=300,
            )
        except (OSError, subprocess.TimeoutExpired) as error:
            self._metadata["completion"]["evaluation_status"] = "failed"
            self._metadata["completion"]["evaluation_error"] = str(error)
            self._write_metadata()
            self.get_logger().error(f"Automatic trajectory evaluation failed: {error}")
            return
        self._metadata["completion"]["evaluation_status"] = (
            "completed" if result.returncode == 0 else "failed"
        )
        self._metadata["completion"]["evaluation_return_code"] = result.returncode
        self._metadata["completion"]["evaluation_stdout"] = result.stdout[-4000:]
        self._metadata["completion"]["evaluation_stderr"] = result.stderr[-4000:]
        self._write_metadata()
        if result.returncode != 0:
            self.get_logger().error(
                f"Trajectory evaluator exited with {result.returncode}: {result.stderr[-1000:]}"
            )
        else:
            self.get_logger().info(f"Trajectory evaluation written to {self.run_dir}")

    def _odom_callback(self, message: Odometry) -> None:
        stamp = stamp_to_sec(message.header.stamp)
        linear = message.twist.twist.linear
        angular = message.twist.twist.angular
        twist_values = [
            linear.x, linear.y, linear.z, angular.x, angular.y, angular.z
        ]
        reasons: list[str] = []
        if message.header.frame_id != self.odom_frame:
            reasons.append(
                f"unexpected_odom_frame:{message.header.frame_id!r}"
            )
        if message.child_frame_id != self.base_frame:
            reasons.append(
                f"unexpected_child_frame:{message.child_frame_id!r}"
            )
        if not math.isfinite(stamp):
            reasons.append("non_finite_odometry_timestamp")
        try:
            pose = pose_from_message(message.pose.pose)
        except ValueError as error:
            pose = None
            reasons.append(f"invalid_odometry_pose:{error}")
        if not _finite(twist_values):
            reasons.append("non_finite_odometry_twist")
        if stamp <= self._last_odom_stamp:
            reasons.append("non_increasing_odometry_timestamp")
        if math.isfinite(stamp):
            self._last_odom_stamp = max(self._last_odom_stamp, stamp)
        if reasons:
            self._write_jsonl(
                "trajectory",
                {
                    "source_stamp_sim_s": _number_or_none(stamp),
                    "source_topic": str(self.get_parameter("odom_topic").value),
                    "frame_id": message.header.frame_id or None,
                    "child_frame_id": message.child_frame_id or None,
                    "position_odom_m": (
                        list(pose.position) if pose is not None else None
                    ),
                    "orientation_odom_xyzw": (
                        list(pose.orientation) if pose is not None else None
                    ),
                    "yaw_odom_rad": (
                        yaw_from_quaternion(pose.orientation)
                        if pose is not None else None
                    ),
                    "linear_velocity_body_mps": [
                        _number_or_none(value) for value in twist_values[:3]
                    ],
                    "angular_velocity_body_radps": [
                        _number_or_none(value) for value in twist_values[3:]
                    ],
                    "linear_x_mps": _number_or_none(linear.x),
                    "angular_z_radps": _number_or_none(angular.z),
                    "speed_mps": (
                        math.hypot(linear.x, linear.y)
                        if _finite((linear.x, linear.y)) else None
                    ),
                    "valid": False,
                    "invalid_reason": ";".join(reasons),
                },
            )
            self._record_diagnostic(
                "odometry_rejected", ";".join(reasons),
                source_stamp_sim_s=_number_or_none(stamp),
            )
            return
        assert pose is not None
        self._write_jsonl(
            "trajectory",
            {
                "source_stamp_sim_s": stamp,
                "source_topic": str(self.get_parameter("odom_topic").value),
                "frame_id": message.header.frame_id,
                "child_frame_id": message.child_frame_id,
                "position_odom_m": list(pose.position),
                "orientation_odom_xyzw": list(pose.orientation),
                "yaw_odom_rad": yaw_from_quaternion(pose.orientation),
                "linear_velocity_body_mps": list(twist_values[:3]),
                "angular_velocity_body_radps": list(twist_values[3:]),
                "linear_x_mps": float(linear.x),
                "angular_z_radps": float(angular.z),
                "speed_mps": math.hypot(linear.x, linear.y),
                "valid": True,
            },
        )
        self.odom_samples.append(StampedPose(stamp, pose))
        if self._metadata["started_sim_time_s"] is None:
            self._metadata["started_sim_time_s"] = stamp
            self._write_metadata()

    def _robot_state_tick(self) -> None:
        if self._completion_requested or self._robot_future is not None:
            return
        if not self.state_client.service_is_ready():
            return
        request = GetEntityState.Request()
        request.name = self.robot_model_name
        request.reference_frame = self.world_frame
        self._robot_future = self.state_client.call_async(request)
        self._robot_future.add_done_callback(self._robot_state_response)

    def _robot_state_response(self, future: Any) -> None:
        self._robot_future = None
        try:
            response = future.result()
            stamp = stamp_to_sec(response.header.stamp)
            if not response.success:
                self._record_invalid_transform(stamp, "Gazebo robot state query failed")
                return
            if response.header.frame_id != self.world_frame:
                try:
                    world_pose = pose_from_message(response.state.pose)
                except ValueError:
                    world_pose = None
                self._record_invalid_transform(
                    stamp,
                    f"Gazebo robot state frame is {response.header.frame_id!r}, "
                    f"expected {self.world_frame!r}",
                    world_pose,
                )
                return
            pose = pose_from_message(response.state.pose)
            self.pending_robot.append((stamp, pose))
        except Exception as error:
            self.get_logger().error(f"Gazebo robot-state response failed: {error}")
            self._record_invalid_transform(None, f"Robot-state response error: {error}")

    def _record_invalid_transform(
        self, stamp: float | None, reason: str, world_pose: Pose3 | None = None
    ) -> None:
        self._write_jsonl(
            "transforms",
            {
                "source_stamp_sim_s": stamp,
                "source_frame": self.world_frame,
                "target_frame": self.odom_frame,
                "robot_world_pose": (
                    pose_dict(world_pose) if world_pose is not None else None
                ),
                "transform_stamp_sim_s": None,
                "sync_error_sec": None,
                "valid": False,
                "invalid_reason": reason,
                "sync_tolerance_sec": self.tolerance,
            },
        )

    def _process_pending(self) -> None:
        if self._finalized:
            return
        force = (
            self._completion_requested
            and time.monotonic() >= self._completion_deadline_wall
        )
        self._process_robot_states(force=force)
        self._process_actor_states(force=force)
        if not self._completion_requested:
            return
        no_outstanding_queries = self._robot_future is None and not self.actor_futures
        no_pending_observations = not self.pending_robot and not self.pending_actors
        if no_outstanding_queries and no_pending_observations:
            self._finish_completed_run()
        elif force:
            outstanding = len(self.actor_futures) + int(self._robot_future is not None)
            self._record_diagnostic(
                "completion_pending_queries",
                "Outstanding Gazebo queries exceeded the completion drain timeout",
                outstanding_query_count=outstanding,
                pending_robot_observation_count=len(self.pending_robot),
                pending_actor_observation_count=len(self.pending_actors),
            )
            if self._robot_future is not None:
                self._robot_future.cancel()
                self._robot_future = None
            for future in self.actor_futures.values():
                future.cancel()
            self.actor_futures.clear()
            self._finish_completed_run()

    def _process_robot_states(self, force: bool = False) -> None:
        now = stamp_to_sec(self.get_clock().now().to_msg())
        while self.pending_robot:
            stamp, world_base = self.pending_robot[0]
            try:
                odom_base, sync_error = interpolate_pose_at(
                    self.odom_samples, stamp, self.tolerance
                )
            except TimestampAlignmentError as error:
                if not force and now - stamp <= self.tolerance:
                    break
                self.pending_robot.popleft()
                self._record_invalid_transform(stamp, str(error), world_base)
                continue
            self.pending_robot.popleft()
            transform = world_to_odom_transform(world_base, odom_base)
            message = TransformStamped()
            message.header.stamp.sec = int(stamp)
            message.header.stamp.nanosec = int(round((stamp - int(stamp)) * 1e9))
            if message.header.stamp.nanosec >= 1_000_000_000:
                message.header.stamp.sec += 1
                message.header.stamp.nanosec -= 1_000_000_000
            message.header.frame_id = self.world_frame
            message.child_frame_id = self.odom_frame
            (
                message.transform.translation.x,
                message.transform.translation.y,
                message.transform.translation.z,
            ) = transform.translation
            (
                message.transform.rotation.x,
                message.transform.rotation.y,
                message.transform.rotation.z,
                message.transform.rotation.w,
            ) = transform.rotation
            self.tf_broadcaster.sendTransform(message)
            self.transform_samples.append((stamp, transform, sync_error))
            self._write_jsonl(
                "transforms",
                {
                    "source_stamp_sim_s": stamp,
                    "transform_stamp_sim_s": stamp,
                    "odom_bracket_max_error_sec": sync_error,
                    "sync_tolerance_sec": self.tolerance,
                    "source_frame": self.world_frame,
                    "target_frame": self.odom_frame,
                    "robot_entity": self.robot_model_name,
                    "robot_base_frame": self.base_frame,
                    "robot_world_pose": pose_dict(world_base),
                    "robot_odom_pose_interpolated": pose_dict(odom_base),
                    "world_from_odom": transform_dict(transform),
                    "valid": True,
                },
            )

    def _actor_state_tick(self) -> None:
        if (
            self._completion_requested
            or not self.actors
            or not self.state_client.service_is_ready()
        ):
            return
        actor = self.actors[self._actor_index % len(self.actors)]
        if actor in self.actor_futures:
            return
        request = GetEntityState.Request()
        request.name = actor
        request.reference_frame = self.world_frame
        future = self.state_client.call_async(request)
        self.actor_futures[actor] = future
        future.add_done_callback(
            lambda completed, actor_name=actor: self._actor_state_response(
                actor_name, completed
            )
        )
        self._actor_index += 1

    def _actor_state_response(self, actor: str, future: Any) -> None:
        self.actor_futures.pop(actor, None)
        try:
            response = future.result()
            stamp = stamp_to_sec(response.header.stamp)
            if not response.success:
                self.pending_actors.append(
                    {
                        "actor_id": actor,
                        "source_stamp_sim_s": stamp,
                        "source_frame": response.header.frame_id or None,
                        "world_pose": (
                            pose_from_message(response.state.pose)
                            if response.header.frame_id == self.world_frame
                            else None
                        ),
                        "invalid_reason": "Gazebo actor state query failed",
                    }
                )
                return
            if response.header.frame_id != self.world_frame:
                try:
                    raw_pose = pose_from_message(response.state.pose)
                except ValueError:
                    raw_pose = None
                self.pending_actors.append(
                    {
                        "actor_id": actor,
                        "source_stamp_sim_s": stamp,
                        "source_frame": response.header.frame_id,
                        "raw_pose": pose_dict(raw_pose) if raw_pose is not None else None,
                        "invalid_reason": "Unexpected Gazebo actor source frame",
                    }
                )
                return
            self.pending_actors.append(
                {
                    "actor_id": actor,
                    "source_stamp_sim_s": stamp,
                    "world_pose": pose_from_message(response.state.pose),
                    "world_twist": {
                        "linear_mps": [
                            response.state.twist.linear.x,
                            response.state.twist.linear.y,
                            response.state.twist.linear.z,
                        ],
                        "angular_radps": [
                            response.state.twist.angular.x,
                            response.state.twist.angular.y,
                            response.state.twist.angular.z,
                        ],
                    },
                }
            )
        except Exception as error:
            self.get_logger().error(f"Gazebo actor-state response failed for {actor}: {error}")
            self.pending_actors.append(
                {
                    "actor_id": actor,
                    "source_stamp_sim_s": None,
                    "invalid_reason": f"Actor-state response error: {error}",
                }
            )

    def _process_actor_states(self, force: bool = False) -> None:
        now = stamp_to_sec(self.get_clock().now().to_msg())
        pending_count = len(self.pending_actors)
        for _ in range(pending_count):
            observation = self.pending_actors.popleft()
            if observation.get("invalid_reason"):
                self._write_jsonl(
                    "humans",
                    {
                        **observation,
                        "world_pose": (
                            pose_dict(observation["world_pose"])
                            if isinstance(observation.get("world_pose"), Pose3)
                            else observation.get("world_pose")
                        ),
                        "source_topic": str(self.get_parameter("state_service").value),
                        "source_frame": observation.get("source_frame", self.world_frame),
                        "target_frame": self.odom_frame,
                        "transform_stamp_sim_s": None,
                        "transform_valid": False,
                        "sync_tolerance_sec": self.tolerance,
                    },
                )
                continue
            stamp = float(observation["source_stamp_sim_s"])
            actor_id = str(observation["actor_id"])
            previous_stamp = self._last_actor_stamp.get(actor_id)
            if previous_stamp is not None and stamp <= previous_stamp:
                self._write_jsonl(
                    "humans",
                    {
                        "actor_id": actor_id,
                        "source_stamp_sim_s": stamp,
                        "source_frame": self.world_frame,
                        "target_frame": self.odom_frame,
                        "world_pose": pose_dict(observation["world_pose"]),
                        "world_twist": observation.get("world_twist"),
                        "transform_stamp_sim_s": None,
                        "transform_valid": False,
                        "sync_tolerance_sec": self.tolerance,
                        "invalid_reason": "non_increasing_actor_timestamp",
                    },
                )
                self._record_diagnostic(
                    "actor_observation_rejected",
                    "non_increasing_actor_timestamp",
                    actor_id=actor_id,
                    source_stamp_sim_s=stamp,
                )
                continue
            self._last_actor_stamp[actor_id] = stamp
            try:
                transform, tf_bracket_error, odom_sync_error = interpolate_transform_at(
                    self.transform_samples, stamp, self.tolerance
                )
            except TimestampAlignmentError as error:
                if not force and now - stamp <= self.tolerance:
                    self.pending_actors.append(observation)
                    continue
                if not self._warned_tf:
                    self.get_logger().warning(
                        f"Actor transform unavailable at source time {stamp:.6f}: {error}"
                    )
                    self._warned_tf = True
                self._write_jsonl(
                    "humans",
                    {
                        "actor_id": observation["actor_id"],
                        "source_stamp_sim_s": stamp,
                        "source_frame": self.world_frame,
                        "target_frame": self.odom_frame,
                        "world_pose": pose_dict(observation["world_pose"]),
                        "world_twist": observation["world_twist"],
                        "transform_stamp_sim_s": None,
                        "sync_error_sec": None,
                        "tf_interpolation_bracket_error_sec": None,
                        "transform_valid": False,
                        "invalid_reason": (
                            "world_to_odom_transform_unavailable_at_source_time: "
                            f"{error}"
                        ),
                        "sync_tolerance_sec": self.tolerance,
                    },
                )
                continue

            odom_pose = world_to_odom_pose(transform, observation["world_pose"])
            previous = self.last_actor_pose.get(observation["actor_id"])
            odom_velocity: dict[str, Any] | None = None
            if previous is not None:
                previous_stamp, previous_pose = previous
                dt = stamp - previous_stamp
                if dt > 0.0 and dt <= self.velocity_max_gap:
                    yaw_now = yaw_from_quaternion(odom_pose.orientation)
                    yaw_before = yaw_from_quaternion(previous_pose.orientation)
                    yaw_delta = wrap_angle(yaw_now - yaw_before)
                    odom_velocity = {
                        "source": "finite_difference_of_transformed_odom_poses",
                        "linear_mps": [
                            (odom_pose.position[i] - previous_pose.position[i]) / dt
                            for i in range(3)
                        ],
                        "speed_mps": math.dist(
                            odom_pose.position[:2], previous_pose.position[:2]
                        )
                        / dt,
                        "angular_z_radps": yaw_delta / dt,
                        "interval_sec": dt,
                    }
            self.last_actor_pose[observation["actor_id"]] = (stamp, odom_pose)
            self._write_jsonl(
                "humans",
                {
                    "actor_id": observation["actor_id"],
                    "source_topic": str(self.get_parameter("state_service").value),
                    "source_stamp_sim_s": stamp,
                    "transform_stamp_sim_s": stamp,
                    "sync_error_sec": 0.0,
                    "tf_interpolation_bracket_error_sec": tf_bracket_error,
                    "odom_bracket_max_error_sec": odom_sync_error,
                    "sync_tolerance_sec": self.tolerance,
                    "source_frame": self.world_frame,
                    "target_frame": self.odom_frame,
                    "world_pose": pose_dict(observation["world_pose"]),
                    "world_twist": observation["world_twist"],
                    "odom_pose": pose_dict(odom_pose),
                    "odom_velocity": odom_velocity,
                    "odom_velocity_valid": odom_velocity is not None,
                    "transform_valid": True,
                },
            )

    def _static_configuration_tick(self) -> None:
        if not self.groups and self.target is None:
            return
        if not self.transform_samples:
            stamp = stamp_to_sec(self.get_clock().now().to_msg())
            if stamp <= self._last_static_record_stamp:
                return
            self._last_static_record_stamp = stamp
            for group in self.groups:
                self._write_jsonl(
                    "groups",
                    {
                        "group_id": group["group_id"],
                        "member_ids": group.get("member_ids", []),
                        "geometry_source": group.get("geometry_source"),
                        "source_stamp_sim_s": None,
                        "source_timestamp_policy": "static_world_configuration",
                        "transform_attempt_stamp_sim_s": stamp,
                        "transform_stamp_sim_s": None,
                        "sync_error_sec": None,
                        "sync_tolerance_sec": self.tolerance,
                        "source_frame": self.world_frame,
                        "target_frame": self.odom_frame,
                        "center_world": group["center"],
                        "interaction_radius_m": group["radius_m"],
                        "o_space_polygon_world": group.get("o_space_polygon_world"),
                        "o_space_polygon_odom": None,
                        "transform_valid": False,
                        "invalid_reason": "world_to_odom_transform_unavailable",
                    },
                )
            if self.target is not None:
                self._write_jsonl(
                    "target",
                    {
                        "target_id": self.target["target_id"],
                        "source_stamp_sim_s": None,
                        "source_timestamp_policy": "static_world_configuration",
                        "transform_attempt_stamp_sim_s": stamp,
                        "transform_stamp_sim_s": None,
                        "sync_error_sec": None,
                        "sync_tolerance_sec": self.tolerance,
                        "source_frame": self.world_frame,
                        "target_frame": self.odom_frame,
                        "world_pose": self.target,
                        "odom_pose": None,
                        "group_id": self.target.get("group_id"),
                        "position_tolerance_m": self.target.get("position_tolerance_m"),
                        "heading_tolerance_rad": self.target.get("heading_tolerance_rad"),
                        "transform_valid": False,
                        "invalid_reason": "world_to_odom_transform_unavailable",
                    },
                )
            return
        stamp, transform, odom_sync_error = self.transform_samples[-1]
        if stamp <= self._last_static_record_stamp:
            return
        self._last_static_record_stamp = stamp
        for group in self.groups:
            center_world = Pose3(
                tuple(float(value) for value in group["center"]),
                (0.0, 0.0, 0.0, 1.0),
            )
            self._write_jsonl(
                "groups",
                {
                    "group_id": group["group_id"],
                    "member_ids": group.get("member_ids", []),
                    "geometry_source": group.get("geometry_source"),
                    "source_stamp_sim_s": None,
                    "source_timestamp_policy": "static_world_configuration",
                    "transform_stamp_sim_s": stamp,
                    "sync_error_sec": None,
                    "odom_bracket_max_error_sec": odom_sync_error,
                    "sync_tolerance_sec": self.tolerance,
                    "source_frame": self.world_frame,
                    "target_frame": self.odom_frame,
                    "center_world": list(center_world.position),
                    "center_odom": list(
                        world_to_odom_pose(transform, center_world).position
                    ),
                    "interaction_radius_m": float(group["radius_m"]),
                    "o_space_polygon_world": group.get("o_space_polygon_world"),
                    "o_space_polygon_odom": (
                        [
                            list(
                                world_to_odom_pose(
                                    transform,
                                    Pose3(
                                        (
                                            float(point[0]),
                                            float(point[1]),
                                            float(point[2]) if len(point) == 3 else 0.0,
                                        ),
                                        (0.0, 0.0, 0.0, 1.0),
                                    ),
                                ).position[:2]
                            )
                            for point in group["o_space_polygon_world"]
                        ]
                        if group.get("o_space_polygon_world") is not None
                        else None
                    ),
                    "transform_valid": True,
                },
            )
        if self.target is not None:
            target_world = Pose3(
                tuple(float(value) for value in self.target["position"]),
                normalize_quaternion(
                    tuple(float(value) for value in self.target["orientation_xyzw"])
                ),
            )
            self._write_jsonl(
                "target",
                {
                    "target_id": self.target["target_id"],
                    "source_stamp_sim_s": None,
                    "source_timestamp_policy": "static_world_configuration",
                    "transform_stamp_sim_s": stamp,
                    "sync_error_sec": None,
                    "odom_bracket_max_error_sec": odom_sync_error,
                    "sync_tolerance_sec": self.tolerance,
                    "source_frame": self.world_frame,
                    "target_frame": self.odom_frame,
                    "world_pose": pose_dict(target_world),
                    "odom_pose": pose_dict(world_to_odom_pose(transform, target_world)),
                    "group_id": self.target.get("group_id"),
                    "position_tolerance_m": self.target.get("position_tolerance_m"),
                    "heading_tolerance_rad": self.target.get("heading_tolerance_rad"),
                    "transform_valid": True,
                },
            )

    def destroy_node(self) -> bool:
        if not self._finalized:
            self._finalize_streams(None)
        return super().destroy_node()


def yaw_from_quaternion(q: Quaternion) -> float:
    x, y, z, w = normalize_quaternion(q)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = TrajectoryLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._finalize_manual_stop()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
