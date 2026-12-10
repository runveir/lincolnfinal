from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from collections import defaultdict
from datetime import datetime
from pathlib import Path
from typing import Any, Iterable


def _number(value: Any) -> float | None:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return None
    result = float(value)
    return result if math.isfinite(result) else None


def _vector(value: Any, size: int = 2) -> list[float] | None:
    if not isinstance(value, list) or len(value) < size:
        return None
    values = [_number(item) for item in value[:size]]
    return [float(item) for item in values] if all(item is not None for item in values) else None


def _angle_wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _read_json(path: Path, warnings: list[dict[str, Any]]) -> dict[str, Any]:
    try:
        value = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        warnings.append({"code": "missing_file", "file": path.name})
        return {}
    except (OSError, json.JSONDecodeError) as error:
        warnings.append({"code": "invalid_json", "file": path.name, "detail": str(error)})
        return {}
    if not isinstance(value, dict):
        warnings.append({"code": "invalid_metadata_shape", "file": path.name})
        return {}
    return value


def _read_jsonl(
    path: Path, warnings: list[dict[str, Any]]
) -> tuple[list[dict[str, Any]], int]:
    records: list[dict[str, Any]] = []
    malformed = 0
    try:
        with path.open(encoding="utf-8") as file:
            for line_number, line in enumerate(file, start=1):
                if not line.strip():
                    continue
                try:
                    value = json.loads(line)
                except json.JSONDecodeError as error:
                    malformed += 1
                    warnings.append(
                        {
                            "code": "malformed_jsonl_record",
                            "file": path.name,
                            "line": line_number,
                            "detail": str(error),
                        }
                    )
                    continue
                if not isinstance(value, dict):
                    malformed += 1
                    warnings.append(
                        {
                            "code": "invalid_jsonl_record_shape",
                            "file": path.name,
                            "line": line_number,
                        }
                    )
                    continue
                records.append(value)
    except FileNotFoundError:
        warnings.append({"code": "missing_file", "file": path.name})
    except OSError as error:
        warnings.append(
            {"code": "unreadable_file", "file": path.name, "detail": str(error)}
        )
    return records, malformed


def _config_value(
    config: dict[str, Any], key: str, default: float | None = None
) -> float | None:
    value = _number(config.get(key))
    return value if value is not None else default


def _make_robot_samples(
    records: list[dict[str, Any]],
    warnings: list[dict[str, Any]],
    expected_frame: str | None = None,
    expected_child_frame: str | None = None,
) -> tuple[list[dict[str, Any]], int]:
    result = []
    invalid_count = 0
    last_stamp = -math.inf
    for row in records:
        stamp = _number(row.get("source_stamp_sim_s"))
        position = _vector(row.get("position_odom_m"))
        yaw = _number(row.get("yaw_odom_rad"))
        frame_mismatch = (
            (expected_frame is not None and row.get("frame_id") != expected_frame)
            or (
                expected_child_frame is not None
                and row.get("child_frame_id") != expected_child_frame
            )
        )
        if (
            row.get("valid") is not True
            or stamp is None
            or position is None
            or yaw is None
            or frame_mismatch
        ):
            invalid_count += 1
            if frame_mismatch:
                warnings.append(
                    {
                        "code": "robot_frame_mismatch",
                        "frame_id": row.get("frame_id"),
                        "child_frame_id": row.get("child_frame_id"),
                    }
                )
            continue
        if stamp <= last_stamp:
            invalid_count += 1
            warnings.append(
                {
                    "code": "non_monotonic_robot_timestamp",
                    "source_stamp_sim_s": stamp,
                    "previous_stamp_sim_s": last_stamp,
                }
            )
            continue
        last_stamp = stamp
        linear = row.get("linear_velocity_body_mps")
        angular = row.get("angular_velocity_body_radps")
        linear_vector = _vector(linear, 3)
        angular_vector = _vector(angular, 3)
        speed = _number(row.get("speed_mps"))
        signed_linear = _number(row.get("linear_x_mps"))
        angular_z = _number(row.get("angular_z_radps"))
        result.append(
            {
                "t": stamp,
                "x": position[0],
                "y": position[1],
                "yaw": yaw,
                "speed": speed,
                "linear_x": signed_linear,
                "angular_z": angular_z,
                "velocity_valid": (
                    linear_vector is not None
                    and angular_vector is not None
                    and speed is not None
                    and signed_linear is not None
                    and angular_z is not None
                ),
            }
        )
    return result, invalid_count


def _make_human_samples(
    records: list[dict[str, Any]],
    warnings: list[dict[str, Any]],
    expected_frame: str | None = None,
) -> tuple[dict[str, list[dict[str, Any]]], int]:
    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    invalid_count = 0
    last_stamps: dict[str, float] = {}
    for row in records:
        actor_id = row.get("actor_id")
        stamp = _number(row.get("source_stamp_sim_s"))
        pose = row.get("odom_pose")
        position = _vector(pose.get("position")) if isinstance(pose, dict) else None
        orientation = _vector(pose.get("orientation"), 4) if isinstance(pose, dict) else None
        if (
            row.get("transform_valid") is not True
            or not isinstance(actor_id, str)
            or stamp is None
            or position is None
            or orientation is None
            or (
                expected_frame is not None
                and row.get("target_frame") != expected_frame
            )
        ):
            invalid_count += 1
            continue
        if stamp <= last_stamps.get(actor_id, -math.inf):
            invalid_count += 1
            warnings.append(
                {
                    "code": "duplicate_or_non_monotonic_human_timestamp",
                    "actor_id": actor_id,
                    "source_stamp_sim_s": stamp,
                    "previous_stamp_sim_s": last_stamps.get(actor_id),
                }
            )
            continue
        last_stamps[actor_id] = stamp
        x, y, z, w = orientation
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        velocity = row.get("odom_velocity")
        speed = (
            _number(velocity.get("speed_mps"))
            if isinstance(velocity, dict)
            else None
        )
        sample = {"t": stamp, "x": position[0], "y": position[1], "yaw": yaw, "speed": speed}
        grouped[actor_id].append(sample)
    return dict(grouped), invalid_count


def _interpolate_entity(
    samples: list[dict[str, Any]], stamp: float, max_gap: float
) -> dict[str, Any] | None:
    if not samples:
        return None
    for sample in samples:
        if abs(sample["t"] - stamp) <= 1e-9:
            return dict(sample)
    before = None
    after = None
    for sample in samples:
        if sample["t"] < stamp:
            before = sample
        elif sample["t"] > stamp:
            after = sample
            break
    if before is None or after is None:
        return None
    span = after["t"] - before["t"]
    if span <= 0.0 or span > max_gap:
        return None
    fraction = (stamp - before["t"]) / span
    result: dict[str, Any] = {"t": stamp}
    for key in ("x", "y", "radius", "speed"):
        first = _number(before.get(key))
        second = _number(after.get(key))
        result[key] = (
            first + fraction * (second - first)
            if first is not None and second is not None
            else None
        )
    first_yaw = _number(before.get("yaw"))
    second_yaw = _number(after.get("yaw"))
    result["yaw"] = (
        _angle_wrap(first_yaw + fraction * _angle_wrap(second_yaw - first_yaw))
        if first_yaw is not None and second_yaw is not None
        else None
    )
    result["polygon"] = before.get("polygon") or after.get("polygon")
    result["geometry_source"] = before.get("geometry_source") or after.get("geometry_source")
    return result


def _make_group_samples(
    records: list[dict[str, Any]], expected_frame: str | None = None
) -> dict[str, list[dict[str, Any]]]:
    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for row in records:
        group_id = row.get("group_id")
        stamp = _number(row.get("transform_stamp_sim_s"))
        center = _vector(row.get("center_odom"))
        radius = _number(row.get("interaction_radius_m"))
        if (
            row.get("transform_valid") is not True
            or not isinstance(group_id, str)
            or stamp is None
            or center is None
            or radius is None
            or radius <= 0.0
            or (
                expected_frame is not None
                and row.get("target_frame") != expected_frame
            )
        ):
            continue
        polygon = row.get("o_space_polygon_odom")
        grouped[group_id].append(
            {
                "t": stamp,
                "x": center[0],
                "y": center[1],
                "radius": radius,
                "polygon": polygon if isinstance(polygon, list) else None,
                "geometry_source": row.get("geometry_source"),
            }
        )
    for samples in grouped.values():
        samples.sort(key=lambda sample: sample["t"])
    return dict(grouped)


def _make_target_samples(
    records: list[dict[str, Any]], expected_frame: str | None = None
) -> dict[str, list[dict[str, Any]]]:
    grouped: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for row in records:
        target_id = row.get("target_id")
        stamp = _number(row.get("transform_stamp_sim_s"))
        pose = row.get("odom_pose")
        position = _vector(pose.get("position")) if isinstance(pose, dict) else None
        orientation = (
            _vector(pose.get("orientation"), 4) if isinstance(pose, dict) else None
        )
        if (
            row.get("transform_valid") is not True
            or not isinstance(target_id, str)
            or stamp is None
            or position is None
            or orientation is None
            or (
                expected_frame is not None
                and row.get("target_frame") != expected_frame
            )
        ):
            continue
        x, y, z, w = orientation
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        grouped[target_id].append(
            {
                "t": stamp,
                "x": position[0],
                "y": position[1],
                "yaw": yaw,
                "position_tolerance": _number(row.get("position_tolerance_m")),
                "heading_tolerance": _number(row.get("heading_tolerance_rad")),
                "group_id": row.get("group_id"),
            }
        )
    for samples in grouped.values():
        samples.sort(key=lambda sample: sample["t"])
    return dict(grouped)


def _stats(values: list[float]) -> dict[str, float | int | None]:
    if not values:
        return {"count": 0, "mean": None, "std": None, "max": None}
    return {
        "count": len(values),
        "mean": statistics.fmean(values),
        "std": statistics.pstdev(values),
        "max": max(values),
    }


def _violation_summary(
    series: list[dict[str, Any]],
    threshold: float,
    max_gap: float,
    gap_merge: float,
) -> dict[str, Any]:
    valid = [item for item in series if _number(item.get("value")) is not None]
    values = [float(item["value"]) for item in valid]
    violating = [item for item in valid if float(item["value"]) > threshold]
    episodes: list[list[dict[str, float]]] = []
    for item in violating:
        current = {"t": float(item["t"]), "value": float(item["value"])}
        if episodes and current["t"] - episodes[-1][-1]["t"] <= max_gap + gap_merge:
            episodes[-1].append(current)
        else:
            episodes.append([current])
    total_duration = sum(
        episode[-1]["t"] - episode[0]["t"] for episode in episodes
    )
    interval_gaps = 0
    severity = 0.0
    for first, second in zip(valid, valid[1:]):
        dt = float(second["t"]) - float(first["t"])
        if dt <= 0.0:
            continue
        if dt > max_gap:
            interval_gaps += 1
            continue
        excess_first = max(0.0, float(first["value"]) - threshold)
        excess_second = max(0.0, float(second["value"]) - threshold)
        severity += 0.5 * (excess_first + excess_second) * dt
    durations = [episode[-1]["t"] - episode[0]["t"] for episode in episodes]
    return {
        **_stats(values),
        "threshold": threshold,
        "violating_valid_sample_count": len(violating),
        "violation_percentage": (
            100.0 * len(violating) / len(valid) if valid else None
        ),
        "episode_count": len(episodes),
        "total_violation_duration_s": total_duration,
        "mean_episode_duration_s": (
            statistics.fmean(durations) if durations else 0.0
        ),
        "longest_episode_duration_s": max(durations) if durations else 0.0,
        "integrated_severity": severity if valid else None,
        "excluded_long_intervals": interval_gaps,
        "episode_gap_merge_tolerance_s": gap_merge,
        "integration": (
            "trapezoidal positive excess over valid adjacent intervals "
            "no longer than max_valid_gap_sec"
        ),
    }


def _point_in_polygon(point: tuple[float, float], polygon: list[list[float]]) -> bool:
    x, y = point
    inside = False
    previous = polygon[-1]
    for current in polygon:
        x1, y1 = float(previous[0]), float(previous[1])
        x2, y2 = float(current[0]), float(current[1])
        if (y1 > y) != (y2 > y):
            crossing_x = (x2 - x1) * (y - y1) / (y2 - y1) + x1
            if x < crossing_x:
                inside = not inside
        previous = current
    return inside


def _orientation(
    a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]
) -> float:
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _segments_intersect(
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
    d: tuple[float, float],
) -> bool:
    ab_c = _orientation(a, b, c)
    ab_d = _orientation(a, b, d)
    cd_a = _orientation(c, d, a)
    cd_b = _orientation(c, d, b)
    epsilon = 1e-12

    def on_segment(
        first: tuple[float, float],
        point: tuple[float, float],
        second: tuple[float, float],
    ) -> bool:
        return (
            min(first[0], second[0]) - epsilon
            <= point[0] <= max(first[0], second[0]) + epsilon
            and min(first[1], second[1]) - epsilon
            <= point[1] <= max(first[1], second[1]) + epsilon
        )

    if ab_c * ab_d < 0.0 and cd_a * cd_b < 0.0:
        return True
    return (
        (abs(ab_c) <= epsilon and on_segment(a, c, b))
        or (abs(ab_d) <= epsilon and on_segment(a, d, b))
        or (abs(cd_a) <= epsilon and on_segment(c, a, d))
        or (abs(cd_b) <= epsilon and on_segment(c, b, d))
    )


def _segment_intersects_polygon(
    first: tuple[float, float],
    second: tuple[float, float],
    polygon: list[list[float]],
) -> bool:
    if _point_in_polygon(first, polygon) or _point_in_polygon(second, polygon):
        return True
    for index, point in enumerate(polygon):
        next_point = polygon[(index + 1) % len(polygon)]
        if _segments_intersect(
            first,
            second,
            (float(point[0]), float(point[1])),
            (float(next_point[0]), float(next_point[1])),
        ):
            return True
    return False


def _convex_hull(points: list[tuple[float, float]]) -> list[list[float]] | None:
    unique = sorted(set(points))
    if len(unique) < 3:
        return None

    def half(items: Iterable[tuple[float, float]]) -> list[tuple[float, float]]:
        result: list[tuple[float, float]] = []
        for point in items:
            while len(result) >= 2 and _orientation(result[-2], result[-1], point) <= 0.0:
                result.pop()
            result.append(point)
        return result

    hull = half(unique)[:-1] + half(reversed(unique))[:-1]
    if len(hull) < 3:
        return None
    return [[point[0], point[1]] for point in hull]


def _rank_auc(scores: list[float], labels: list[int]) -> float | None:
    positives = sum(label == 1 for label in labels)
    negatives = sum(label == 0 for label in labels)
    if not positives or not negatives:
        return None
    ordered = sorted(range(len(scores)), key=lambda index: scores[index])
    rank_sum = 0.0
    cursor = 0
    while cursor < len(ordered):
        end = cursor + 1
        while end < len(ordered) and scores[ordered[end]] == scores[ordered[cursor]]:
            end += 1
        average_rank = ((cursor + 1) + end) / 2.0
        rank_sum += sum(
            average_rank for index in ordered[cursor:end] if labels[index] == 1
        )
        cursor = end
    return (
        rank_sum - positives * (positives + 1) / 2.0
    ) / (positives * negatives)


def _sparc(signal: list[float], fs: float, padlevel: int, fc: float, amp_th: float) -> float:
    import numpy as np

    if len(signal) < 3:
        raise ValueError("SPARC requires at least three samples")
    nfft = int(2 ** math.ceil(math.log2(len(signal))) * 2**padlevel)
    frequencies = np.arange(nfft, dtype=np.float64) * fs / nfft
    magnitude = np.abs(np.fft.fft(np.asarray(signal, dtype=np.float64), nfft))
    maximum = float(np.max(magnitude))
    if maximum <= 0.0:
        raise ValueError("SPARC signal has zero spectral magnitude")
    magnitude /= maximum
    selected = frequencies <= fc
    frequencies = frequencies[selected]
    magnitude = magnitude[selected]
    threshold_indices = np.flatnonzero(magnitude >= amp_th)
    if len(threshold_indices) < 2:
        raise ValueError("SPARC amplitude threshold selects fewer than two frequencies")
    start, end = int(threshold_indices[0]), int(threshold_indices[-1])
    frequencies = frequencies[start:end + 1]
    magnitude = magnitude[start:end + 1]
    frequency_span = float(frequencies[-1] - frequencies[0])
    if frequency_span <= 0.0:
        raise ValueError("SPARC selected frequency span is zero")
    dx = np.diff(frequencies) / frequency_span
    dy = np.diff(magnitude)
    return -float(np.sum(np.sqrt(dx * dx + dy * dy)))


def _sparc_longest_segment(
    samples: list[dict[str, Any]], signal_key: str, max_gap: float, fs: float,
    padlevel: int, cutoff: float, amplitude_threshold: float
) -> dict[str, Any]:
    valid = [
        sample for sample in samples
        if sample.get("velocity_valid") and _number(sample.get(signal_key)) is not None
    ]
    segments: list[list[dict[str, Any]]] = []
    for sample in valid:
        if not segments or sample["t"] - segments[-1][-1]["t"] > max_gap:
            segments.append([sample])
        else:
            segments[-1].append(sample)
    if not segments:
        return {"value": None, "reason": "no_valid_signal_segments", "segment_count": 0}
    segment = max(segments, key=len)
    if len(segment) < 4:
        return {
            "value": None,
            "reason": "longest_valid_signal_segment_has_fewer_than_four_samples",
            "segment_count": len(segments),
        }
    start, end = segment[0]["t"], segment[-1]["t"]
    count = int(math.floor((end - start) * fs)) + 1
    if count < 4:
        return {
            "value": None,
            "reason": "resampled_segment_is_too_short",
            "segment_count": len(segments),
        }
    times = [start + index / fs for index in range(count)]
    source_times = [item["t"] for item in segment]
    source_values = [float(item[signal_key]) for item in segment]
    cursor = 0
    resampled = []
    for target_time in times:
        while cursor + 1 < len(source_times) and source_times[cursor + 1] < target_time:
            cursor += 1
        if cursor + 1 >= len(source_times):
            resampled.append(source_values[-1])
            continue
        span = source_times[cursor + 1] - source_times[cursor]
        fraction = (target_time - source_times[cursor]) / span if span > 0 else 0.0
        resampled.append(
            source_values[cursor]
            + fraction * (source_values[cursor + 1] - source_values[cursor])
        )
    try:
        value = _sparc(resampled, fs, padlevel, cutoff, amplitude_threshold)
    except (ImportError, ValueError) as error:
        return {
            "value": None,
            "reason": str(error),
            "segment_count": len(segments),
            "sample_count": len(resampled),
        }
    return {
        "value": value,
        "reason": None,
        "segment_count": len(segments),
        "sample_count": len(resampled),
        "duration_s": times[-1] - times[0],
        "resampling": (
            "linear interpolation on a uniform grid within the longest continuous "
            "valid segment; no extrapolation across gaps"
        ),
    }


def _motion_events(
    samples: list[dict[str, Any]], max_gap: float, config: dict[str, Any]
) -> dict[str, Any]:
    velocity = [sample for sample in samples if sample.get("velocity_valid")]
    moving_threshold = _config_value(config, "moving_speed_threshold_mps", 0.1)
    stop_deadband = _config_value(config, "stop_speed_deadband_mps", 0.05)
    stop_window = _config_value(config, "stop_transition_max_sec", 0.5)
    separation = _config_value(config, "event_min_separation_sec", 1.0)
    reversal_deadband = _config_value(config, "reversal_deadband_mps", 0.05)
    reversal_persistence = _config_value(config, "reversal_persistence_sec", 0.2)
    heading_threshold = _config_value(config, "heading_change_threshold_rad", 0.5)
    heading_separation = _config_value(config, "heading_event_min_separation_sec", 1.0)
    assert moving_threshold is not None and stop_deadband is not None
    assert stop_window is not None and separation is not None
    assert reversal_deadband is not None and reversal_persistence is not None
    assert heading_threshold is not None and heading_separation is not None

    stops: list[float] = []
    last_stop = -math.inf
    for index, sample in enumerate(velocity):
        if sample["speed"] is None or sample["speed"] < moving_threshold:
            continue
        for later in velocity[index + 1:]:
            delta_t = later["t"] - sample["t"]
            if delta_t > stop_window:
                break
            if delta_t <= 0 or later["speed"] is None:
                continue
            if later["speed"] <= stop_deadband and later["t"] - last_stop >= separation:
                stops.append(later["t"])
                last_stop = later["t"]
                break

    signs = []
    for sample in velocity:
        signed = sample["linear_x"]
        sign = 1 if signed is not None and signed > reversal_deadband else (
            -1 if signed is not None and signed < -reversal_deadband else 0
        )
        signs.append((sample, sign))
    reversal_times: list[float] = []
    previous_sign = 0
    last_reversal = -math.inf
    index = 0
    while index < len(signs):
        sample, sign = signs[index]
        if sign == 0:
            index += 1
            continue
        if previous_sign and sign != previous_sign:
            end_index = index
            while (
                end_index + 1 < len(signs)
                and signs[end_index + 1][1] == sign
                and signs[end_index + 1][0]["t"] - signs[end_index][0]["t"] <= max_gap
            ):
                end_index += 1
            if (
                signs[end_index][0]["t"] - sample["t"] >= reversal_persistence
                and sample["t"] - last_reversal >= separation
            ):
                reversal_times.append(sample["t"])
                last_reversal = sample["t"]
            previous_sign = sign
            index = end_index + 1
            continue
        previous_sign = sign
        index += 1

    heading_events = 0
    last_heading_event = -math.inf
    accumulated_heading = 0.0
    total_heading_change = 0.0
    for first, second in zip(samples, samples[1:]):
        dt = second["t"] - first["t"]
        if dt <= 0 or dt > max_gap:
            accumulated_heading = 0.0
            continue
        delta = abs(_angle_wrap(second["yaw"] - first["yaw"]))
        total_heading_change += delta
        accumulated_heading += delta
        if (
            accumulated_heading >= heading_threshold
            and second["t"] - last_heading_event >= heading_separation
        ):
            heading_events += 1
            last_heading_event = second["t"]
            accumulated_heading = 0.0
    return {
        "abrupt_stop_count": len(stops),
        "abrupt_stop_times_sim_s": stops,
        "reversal_count": len(reversal_times),
        "reversal_times_sim_s": reversal_times,
        "heading_change_count": heading_events,
        "total_absolute_heading_change_rad": total_heading_change,
        "event_thresholds": {
            "moving_speed_threshold_mps": moving_threshold,
            "stop_speed_deadband_mps": stop_deadband,
            "stop_transition_max_sec": stop_window,
            "minimum_event_separation_sec": separation,
            "reversal_deadband_mps": reversal_deadband,
            "reversal_persistence_sec": reversal_persistence,
            "heading_change_threshold_rad": heading_threshold,
            "heading_event_min_separation_sec": heading_separation,
        },
    }


def _collision_metrics(
    records: list[dict[str, Any]], metadata: dict[str, Any], warnings: list[dict[str, Any]],
    merge_gap: float
) -> dict[str, Any]:
    source = metadata.get("recording_sources", {}).get("contacts", {})
    if not isinstance(source, dict) or source.get("available") is not True:
        warnings.append(
            {
                "code": "collision_data_unavailable",
                "reason": (
                    source.get("unavailable_reason", "No authoritative contact source configured")
                    if isinstance(source, dict)
                    else "No authoritative contact source configured"
                ),
            }
        )
        return {
            "available": False,
            "collision_count": None,
            "robot_human_count": None,
            "robot_obstacle_count": None,
            "collision_duration_s": None,
        }
    valid_rows = [row for row in records if row.get("valid") is True]
    if not valid_rows:
        warnings.append(
            {
                "code": "contact_stream_unverified",
                "reason": (
                    "Contact topic was configured but no timestamped contact-state "
                    "messages were recorded"
                ),
            }
        )
        return {
            "available": False,
            "collision_count": None,
            "robot_human_count": None,
            "robot_obstacle_count": None,
            "collision_duration_s": None,
        }
    events: list[dict[str, Any]] = []
    for row in valid_rows:
        if row.get("contact_active") is not True or row.get("robot_involved") is not True:
            continue
        stamp = _number(row.get("source_stamp_sim_s"))
        first = str(row.get("collision1_name", ""))
        second = str(row.get("collision2_name", ""))
        pair = tuple(sorted((first, second)))
        classification = row.get("classification", "unknown")
        if stamp is None:
            continue
        if (
            events
            and events[-1]["pair"] == pair
            and stamp - events[-1]["end_time_s"] <= merge_gap
        ):
            events[-1]["end_time_s"] = stamp
            events[-1]["samples"] += 1
        else:
            events.append(
                {
                    "pair": pair,
                    "classification": classification,
                    "start_time_s": stamp,
                    "end_time_s": stamp,
                    "samples": 1,
                }
            )
    output_events = []
    for event in events:
        duration = (
            event["end_time_s"] - event["start_time_s"]
            if event["samples"] > 1
            else None
        )
        output_events.append(
            {
                "entities": list(event["pair"]),
                "classification": event["classification"],
                "start_time_s": event["start_time_s"],
                "end_time_s": event["end_time_s"],
                "duration_s": duration,
                "contact_sample_count": event["samples"],
            }
        )
    robot_human = sum(event["classification"] == "robot_human" for event in events)
    robot_obstacle = sum(event["classification"] == "robot_obstacle" for event in events)
    durations = [
        event["duration_s"]
        for event in output_events
        if event["duration_s"] is not None
    ]
    return {
        "available": True,
        "collision_count": len(events),
        "robot_human_count": robot_human,
        "robot_obstacle_count": robot_obstacle,
        "collision_duration_s": sum(durations) if durations else None,
        "events": output_events,
        "deduplication_gap_sec": merge_gap,
        "duration_note": (
            "Duration is reported only when a contact event has multiple timestamped "
            "samples; single-sample duration is unknown."
        ),
    }


def evaluate_run(run_dir: str | Path) -> tuple[dict[str, Any], dict[str, Any], str]:
    directory = Path(run_dir).expanduser().resolve()
    warnings: list[dict[str, Any]] = []
    metadata = _read_json(directory / "metadata.json", warnings)
    config = metadata.get("evaluation_config", {})
    if not isinstance(config, dict):
        config = {}
        warnings.append({"code": "invalid_evaluation_config", "detail": "Expected JSON object"})

    for key in (
        "max_valid_gap_sec",
        "human_interpolation_max_gap_sec",
        "geometry_max_gap_sec",
        "rmi_zero_distance_epsilon_m",
        "gp_state_alignment_max_sec",
        "gp_scan_alignment_max_sec",
        "d_c_m",
        "d_p_m",
        "robot_radius_m",
        "human_radius_m",
        "rmi_threshold",
        "aq_sigma_pos_m",
        "aq_sigma_heading_rad",
        "sparc_sampling_hz",
        "sparc_cutoff_hz",
        "sparc_amplitude_threshold",
    ):
        if key in config:
            value = _number(config[key])
            if value is None or value <= 0.0:
                raise ValueError(f"evaluation_config.{key} must be finite and positive")
    if "violation_gap_merge_sec" in config:
        value = _number(config["violation_gap_merge_sec"])
        if value is None or value < 0.0:
            raise ValueError(
                "evaluation_config.violation_gap_merge_sec must be finite and non-negative"
            )
    if "contact_merge_gap_sec" in config:
        value = _number(config["contact_merge_gap_sec"])
        if value is None or value < 0.0:
            raise ValueError(
                "evaluation_config.contact_merge_gap_sec must be finite and non-negative"
            )

    max_gap = _config_value(config, "max_valid_gap_sec", 0.5)
    human_gap = _config_value(config, "human_interpolation_max_gap_sec", 0.6)
    geometry_gap = _config_value(config, "geometry_max_gap_sec", max_gap)
    gap_merge = _config_value(config, "violation_gap_merge_sec", 0.0)
    rmi_epsilon = _config_value(config, "rmi_zero_distance_epsilon_m", 1e-6)
    gp_state_alignment = _config_value(config, "gp_state_alignment_max_sec", 0.1)
    gp_scan_alignment = _config_value(config, "gp_scan_alignment_max_sec", 0.2)
    assert max_gap is not None and human_gap is not None
    assert (
        geometry_gap is not None
        and gap_merge is not None
        and rmi_epsilon is not None
        and gp_state_alignment is not None
        and gp_scan_alignment is not None
    )
    effective_defaults = {
        "max_valid_gap_sec": max_gap,
        "human_interpolation_max_gap_sec": human_gap,
        "geometry_max_gap_sec": geometry_gap,
        "violation_gap_merge_sec": gap_merge,
        "rmi_zero_distance_epsilon_m": rmi_epsilon,
        "gp_state_alignment_max_sec": gp_state_alignment,
        "gp_scan_alignment_max_sec": gp_scan_alignment,
    }
    for key, value in effective_defaults.items():
        if key not in config:
            warnings.append(
                {
                    "code": "evaluation_default_used",
                    "parameter": key,
                    "value": value,
                    "reason": "Explicit evaluator operational default; recorded in metrics output",
                }
            )

    raw: dict[str, list[dict[str, Any]]] = {}
    malformed = 0
    for key, filename in (
        ("trajectory", "trajectory.jsonl"),
        ("scans", "scans.jsonl"),
        ("humans", "humans.jsonl"),
        ("groups", "groups.jsonl"),
        ("target", "target.jsonl"),
        ("gp", "gp_predictions.jsonl"),
        ("contacts", "contacts.jsonl"),
        ("commands", "commands.jsonl"),
        ("transforms", "transforms.jsonl"),
    ):
        raw[key], bad = _read_jsonl(directory / filename, warnings)
        malformed += bad

    odometry_source = metadata.get("odometry_source", {})
    transform_config = metadata.get("transform", {})
    expected_odom_frame = (
        odometry_source.get("frame_id")
        if isinstance(odometry_source, dict)
        else None
    ) or (
        transform_config.get("child_frame")
        if isinstance(transform_config, dict)
        else None
    )
    expected_base_frame = (
        odometry_source.get("child_frame_id")
        if isinstance(odometry_source, dict)
        else None
    )
    trajectory, invalid_robot = _make_robot_samples(
        raw["trajectory"], warnings, expected_odom_frame, expected_base_frame
    )
    humans, invalid_humans = _make_human_samples(
        raw["humans"], warnings, expected_odom_frame
    )
    groups = _make_group_samples(raw["groups"], expected_odom_frame)
    targets = _make_target_samples(raw["target"], expected_odom_frame)
    valid_robot_count = len(trajectory)
    velocity_samples = [sample for sample in trajectory if sample.get("velocity_valid")]
    if not trajectory:
        warnings.append({"code": "robot_trajectory_unavailable"})
    if not humans:
        warnings.append({"code": "human_observations_unavailable"})
    if not groups:
        warnings.append({"code": "group_geometry_unavailable"})

    evaluation_config = config
    dc = _config_value(evaluation_config, "d_c_m")
    robot_radius = _config_value(evaluation_config, "robot_radius_m")
    human_radius = _config_value(evaluation_config, "human_radius_m")
    dp = _config_value(evaluation_config, "d_p_m")
    if dp is None and robot_radius is not None and human_radius is not None:
        dp = robot_radius + human_radius
    if dc is None or dc <= 0:
        warnings.append(
            {
                "code": "sii_rmi_parameter_unavailable",
                "reason": (
                    "evaluation_config.d_c_m must contain the selected personal-space distance"
                ),
            }
        )
    sigma_personal = dc / 2.0 if dc is not None and dc > 0 else None
    sii_tc = math.exp(-2.0)
    sii_tp = (
        math.exp(-(dp * dp) / (2.0 * sigma_personal * sigma_personal))
        if dp is not None and sigma_personal is not None
        else None
    )
    rmi_threshold = (
        _config_value(config, "rmi_threshold")
        if _config_value(config, "rmi_threshold") is not None
        else (2.0 / dc if dc is not None and dc > 0 else None)
    )

    social_series: list[dict[str, Any]] = []
    group_series: list[dict[str, Any]] = []
    for robot in trajectory:
        t = robot["t"]
        valid_humans = []
        distances = []
        distances_by_actor = {}
        sii_per_human = []
        rmi_per_human = []
        for actor_id, samples in humans.items():
            human = _interpolate_entity(samples, t, human_gap)
            if human is None:
                continue
            distance = math.hypot(robot["x"] - human["x"], robot["y"] - human["y"])
            distances.append(distance)
            distances_by_actor[actor_id] = distance
            valid_humans.append(actor_id)
            if sigma_personal is not None:
                sii_per_human.append(
                    math.exp(-(distance * distance) / (2.0 * sigma_personal * sigma_personal))
                )
            if distance <= rmi_epsilon:
                rmi_per_human.append(None)
                warnings.append(
                    {
                        "code": "rmi_zero_distance",
                        "timestamp_sim_s": t,
                        "actor_id": actor_id,
                        "distance_m": distance,
                    }
                )
                continue
            if (
                robot.get("speed") is not None
                and human.get("speed") is not None
                and human.get("yaw") is not None
            ):
                beta = _angle_wrap(
                    math.atan2(human["y"] - robot["y"], human["x"] - robot["x"])
                    - robot["yaw"]
                )
                phi = _angle_wrap(
                    math.atan2(robot["y"] - human["y"], robot["x"] - human["x"])
                    - human["yaw"]
                )
                rmi_per_human.append(
                    (2.0 + robot["speed"] * math.cos(beta) + human["speed"] * math.cos(phi))
                    / distance
                )
        sii = max(sii_per_human) if sii_per_human else None
        rmi_valid = [value for value in rmi_per_human if value is not None]
        rmi = max(rmi_valid) if rmi_valid else None
        social_series.append(
            {
                "timestamp_sim_s": t,
                "sii": sii,
                "rmi": rmi,
                "minimum_human_distance_m": min(distances) if distances else None,
                "per_human_distance_m": distances_by_actor,
                "valid_human_count": len(valid_humans),
                "valid_human_ids": valid_humans,
            }
        )

        per_group = []
        for group_id, samples in groups.items():
            group = _interpolate_entity(samples, t, geometry_gap)
            if group is None or group.get("radius") is None:
                continue
            radius_sigma = group["radius"] / 2.0
            distance = math.hypot(robot["x"] - group["x"], robot["y"] - group["y"])
            per_group.append(
                math.exp(-(distance * distance) / (2.0 * radius_sigma * radius_sigma))
            )
        group_series.append(
            {
                "timestamp_sim_s": t,
                "sgi": max(per_group) if per_group else None,
                "valid_group_count": len(per_group),
            }
        )

    sii_series = [
        {"t": item["timestamp_sim_s"], "value": item["sii"]}
        for item in social_series
    ]
    rmi_series = [
        {"t": item["timestamp_sim_s"], "value": item["rmi"]}
        for item in social_series
    ]
    sgi_series = [
        {"t": item["timestamp_sim_s"], "value": item["sgi"]}
        for item in group_series
    ]
    sii = {
        "available": (
            sigma_personal is not None
            and any(item["sii"] is not None for item in social_series)
        ),
        "thresholds": {"psychological": sii_tc, "physical_distance": sii_tp},
        "time_series": social_series,
        "psychological": _violation_summary(sii_series, sii_tc, max_gap, gap_merge),
        "physical_distance": (
            _violation_summary(sii_series, sii_tp, max_gap, gap_merge)
            if sii_tp is not None else None
        ),
        "parameter_d_c_m": dc,
        "parameter_d_p_m": dp,
    }
    if not sii["available"]:
        warnings.append(
            {
                "code": "sii_unavailable",
                "reason": "Missing d_c_m or valid synchronized human observations",
            }
        )

    if not any(item["sgi"] is not None for item in group_series):
        warnings.append(
            {
                "code": "sgi_unavailable",
                "reason": "No valid timestamped group centre/radius in odom",
            }
        )

    target_id = None
    experiment_target = metadata.get("target_world")
    if isinstance(experiment_target, dict):
        target_id = experiment_target.get("target_id")
    if target_id is None and len(targets) == 1:
        target_id = next(iter(targets))
    target_samples = targets.get(target_id, []) if isinstance(target_id, str) else []
    arrival_position_tolerance = _number(
        target_samples[0].get("position_tolerance") if target_samples else None
    )
    arrival_heading_tolerance = _number(
        target_samples[0].get("heading_tolerance") if target_samples else None
    )
    target_errors: list[dict[str, Any]] = []
    arrival_time = None
    first_arrival = None
    target_matches = 0
    if target_samples:
        for robot in trajectory:
            target = _interpolate_entity(target_samples, robot["t"], geometry_gap)
            if target is None:
                continue
            position_error = math.hypot(robot["x"] - target["x"], robot["y"] - target["y"])
            heading_error = abs(_angle_wrap(robot["yaw"] - target["yaw"]))
            error = {
                "t": robot["t"],
                "position_error_m": position_error,
                "heading_error_rad": heading_error,
            }
            target_errors.append(error)
            target_matches += 1
            if (
                arrival_time is None
                and arrival_position_tolerance is not None
                and arrival_heading_tolerance is not None
                and position_error <= arrival_position_tolerance
                and heading_error <= arrival_heading_tolerance
            ):
                arrival_time = robot["t"]
                first_arrival = error
    arrival_reached = arrival_time is not None
    final_error = (
        target_errors[-1]
        if target_errors
        and trajectory
        and abs(target_errors[-1]["t"] - trajectory[-1]["t"]) <= geometry_gap
        else None
    )
    if not target_samples:
        aq_failure_reason = "target missing or target transform unavailable"
        warnings.append({"code": "target_unavailable", "reason": aq_failure_reason})
    elif arrival_position_tolerance is None or arrival_heading_tolerance is None:
        aq_failure_reason = "arrival tolerances missing from target configuration"
        warnings.append({"code": "arrival_tolerances_missing"})
    elif not trajectory:
        aq_failure_reason = "insufficient valid trajectory"
    elif not arrival_reached:
        position_ok = any(
            item["position_error_m"] <= arrival_position_tolerance for item in target_errors
        )
        heading_ok = any(
            item["heading_error_rad"] <= arrival_heading_tolerance for item in target_errors
        )
        if not position_ok:
            aq_failure_reason = "position tolerance not reached"
        elif not heading_ok:
            aq_failure_reason = "heading tolerance not reached"
        else:
            aq_failure_reason = "position and heading tolerances were not reached simultaneously"
    else:
        aq_failure_reason = None

    if arrival_reached:
        pre_arrival_group_series = [
            {"t": item["timestamp_sim_s"], "value": item["sgi"]}
            for item in group_series
            if item["timestamp_sim_s"] < arrival_time
        ]
    elif (
        target_samples
        and arrival_position_tolerance is not None
        and arrival_heading_tolerance is not None
    ):
        pre_arrival_group_series = sgi_series
    else:
        pre_arrival_group_series = []
    sgi_pre = (
        _violation_summary(pre_arrival_group_series, math.exp(-2.0), max_gap, gap_merge)
        if any(item["value"] is not None for item in pre_arrival_group_series)
        else None
    )
    sgi_full_result = (
        _violation_summary(sgi_series, math.exp(-2.0), max_gap, gap_merge)
        if any(item["value"] is not None for item in sgi_series)
        else None
    )
    aq_sigma_pos = _config_value(config, "aq_sigma_pos_m", 0.25)
    aq_sigma_heading = _config_value(config, "aq_sigma_heading_rad", 0.5)
    if "aq_sigma_pos_m" not in config or "aq_sigma_heading_rad" not in config:
        warnings.append(
            {
                "code": "aq_design_scale_default_used",
                "values": {
                    "aq_sigma_pos_m": aq_sigma_pos,
                    "aq_sigma_heading_rad": aq_sigma_heading,
                },
                "reason": "Methodology starting design scales, not robot-specific measurements",
            }
        )
    final_position_error = final_error["position_error_m"] if final_error else None
    final_heading_error = final_error["heading_error_rad"] if final_error else None
    position_score = (
        math.exp(-(final_position_error**2) / (2.0 * aq_sigma_pos**2))
        if final_position_error is not None and aq_sigma_pos and aq_sigma_pos > 0
        else None
    )
    orientation_score = (
        math.exp(-(final_heading_error**2) / (2.0 * aq_sigma_heading**2))
        if final_heading_error is not None and aq_sigma_heading and aq_sigma_heading > 0
        else None
    )

    target_group_id = None
    if isinstance(experiment_target, dict):
        target_group_id = experiment_target.get("group_id")
    if target_group_id is None and len(groups) == 1:
        target_group_id = next(iter(groups))
        warnings.append(
            {
                "code": "target_group_inferred_single_group",
                "group_id": target_group_id,
                "reason": (
                    "Target configuration omitted group_id and exactly one group "
                    "was configured"
                ),
            }
        )
    crossing_count: int | None = None
    crossing_source = None
    if isinstance(target_group_id, str) and target_group_id in groups:
        group_rows = groups[target_group_id]
        crossing_count = 0
        crossing_source = "configured_o_space_polygon"
        previous_robot = None
        previous_inside = False
        observed_geometry = False
        for robot in trajectory:
            if arrival_time is not None and robot["t"] >= arrival_time:
                break
            group = _interpolate_entity(group_rows, robot["t"], geometry_gap)
            polygon = group.get("polygon") if group else None
            if not isinstance(polygon, list) or len(polygon) < 3:
                member_ids = []
                source_rows = [
                    row for row in raw["groups"] if row.get("group_id") == target_group_id
                ]
                if source_rows:
                    member_ids = source_rows[-1].get("member_ids", [])
                member_points = []
                for member_id in member_ids:
                    person = _interpolate_entity(humans.get(member_id, []), robot["t"], human_gap)
                    if person is not None:
                        member_points.append((person["x"], person["y"]))
                polygon = _convex_hull(member_points)
                if polygon is not None:
                    crossing_source = "convex_hull_of_group_member_positions"
            if not isinstance(polygon, list) or len(polygon) < 3:
                previous_robot = None
                previous_inside = False
                continue
            observed_geometry = True
            current_point = (robot["x"], robot["y"])
            inside = _point_in_polygon(current_point, polygon)
            if previous_robot is not None:
                dt = robot["t"] - previous_robot["t"]
                if dt <= max_gap and not previous_inside and (
                    inside
                    or _segment_intersects_polygon(
                        (previous_robot["x"], previous_robot["y"]),
                        current_point,
                        polygon,
                    )
                ):
                    crossing_count += 1
            previous_robot = robot
            previous_inside = inside
        if not observed_geometry:
            crossing_count = None
            crossing_source = None
    if crossing_count is None:
        warnings.append(
            {
                "code": "group_crossing_unavailable",
                "reason": (
                    "No explicit O-space polygon or valid member-position convex hull "
                    "was available"
                ),
            }
        )
    max_pre_arrival_sgi = (
        sgi_pre["max"] if isinstance(sgi_pre, dict) else None
    )
    group_score = (
        (1.0 - max_pre_arrival_sgi) * math.exp(-crossing_count)
        if max_pre_arrival_sgi is not None and crossing_count is not None
        else None
    )
    if (
        not target_samples
        or arrival_position_tolerance is None
        or arrival_heading_tolerance is None
        or position_score is None
        or orientation_score is None
        or group_score is None
    ):
        aq_score = None
    elif arrival_reached:
        aq_score = position_score * orientation_score * group_score
    else:
        aq_score = 0.0
    aq = {
        "status": "available" if aq_score is not None else "unavailable",
        "score": aq_score,
        "arrival_reached": (
            arrival_reached
            if target_samples
            and arrival_position_tolerance is not None
            and arrival_heading_tolerance is not None
            else None
        ),
        "arrival_time_s": arrival_time,
        "arrival_position_tolerance_m": arrival_position_tolerance,
        "arrival_heading_tolerance_rad": arrival_heading_tolerance,
        "first_arrival_errors": first_arrival,
        "final_position_error_m": final_position_error,
        "final_heading_error_rad": final_heading_error,
        "position_score": position_score,
        "orientation_score": orientation_score,
        "group_score": group_score,
        "max_pre_arrival_sgi": max_pre_arrival_sgi,
        "group_crossing_count": crossing_count,
        "group_crossing_geometry_source": crossing_source,
        "failure_reason": aq_failure_reason,
        "sigma_pos_m": aq_sigma_pos,
        "sigma_heading_rad": aq_sigma_heading,
        "target_valid_sample_count": target_matches,
        "failed_arrival_rule": (
            "AQ=0 only when arrival is validly assessed and not reached; if prerequisites "
            "or pre-arrival SGI/crossing are unavailable, AQ remains null."
        ),
    }
    sgi = {
        "threshold": math.exp(-2.0),
        "full_trajectory": sgi_full_result,
        "pre_arrival": sgi_pre,
        "time_series": group_series,
    }

    rmi = {
        "available": any(item["rmi"] is not None for item in social_series),
        "threshold": rmi_threshold,
        "time_series": rmi_series,
        "summary": (
            _violation_summary(rmi_series, rmi_threshold, max_gap, gap_merge)
            if rmi_threshold is not None else None
        ),
        "threshold_statistics_available": rmi_threshold is not None,
        "zero_distance_epsilon_m": rmi_epsilon,
    }
    if not rmi["available"]:
        warnings.append(
            {
                "code": "rmi_unavailable",
                "reason": "Missing d_c_m, synchronized actual velocities, or valid humans",
            }
        )
    elif rmi_threshold is None:
        warnings.append(
            {
                "code": "rmi_threshold_unavailable",
                "reason": (
                    "RMI values are computed, but d_c_m is missing so violation "
                    "statistics cannot be thresholded"
                ),
            }
        )

    path_length = 0.0
    omitted_path_intervals = 0
    for first, second in zip(trajectory, trajectory[1:]):
        dt = second["t"] - first["t"]
        if dt > max_gap:
            omitted_path_intervals += 1
            continue
        path_length += math.hypot(second["x"] - first["x"], second["y"] - first["y"])
    path_duration = (
        trajectory[-1]["t"] - trajectory[0]["t"] if len(trajectory) > 1 else None
    )

    linear_speed_values = [
        sample["speed"] for sample in velocity_samples if sample["speed"] is not None
    ]
    signed_linear_values = [
        sample["linear_x"] for sample in velocity_samples
        if sample["linear_x"] is not None
    ]
    angular_values = [
        sample["angular_z"] for sample in velocity_samples
        if sample["angular_z"] is not None
    ]
    linear_acceleration = []
    angular_acceleration = []
    for first, second in zip(velocity_samples, velocity_samples[1:]):
        dt = second["t"] - first["t"]
        if dt <= 0 or dt > max_gap:
            continue
        linear_acceleration.append((second["speed"] - first["speed"]) / dt)
        angular_acceleration.append((second["angular_z"] - first["angular_z"]) / dt)
    linear_jerk = []
    angular_jerk = []
    acceleration_times = [
        0.5 * (first["t"] + second["t"])
        for first, second in zip(velocity_samples, velocity_samples[1:])
        if 0 < second["t"] - first["t"] <= max_gap
    ]
    for index in range(1, len(linear_acceleration)):
        dt = acceleration_times[index] - acceleration_times[index - 1]
        if dt > 0 and dt <= max_gap:
            linear_jerk.append(
                (linear_acceleration[index] - linear_acceleration[index - 1]) / dt
            )
            angular_jerk.append(
                (angular_acceleration[index] - angular_acceleration[index - 1]) / dt
            )
    events = _motion_events(trajectory, max_gap, config)
    motion = {
        "valid_velocity_sample_count": len(velocity_samples),
        "mean_linear_speed_mps": (
            statistics.fmean(linear_speed_values) if linear_speed_values else None
        ),
        "peak_linear_speed_mps": max(linear_speed_values) if linear_speed_values else None,
        "mean_signed_linear_velocity_mps": (
            statistics.fmean(signed_linear_values) if signed_linear_values else None
        ),
        "mean_abs_angular_speed_radps": (
            statistics.fmean(abs(value) for value in angular_values)
            if angular_values else None
        ),
        "peak_abs_angular_speed_radps": max(
            (abs(value) for value in angular_values), default=None
        ),
        "mean_abs_linear_acceleration_mps2": (
            statistics.fmean(abs(value) for value in linear_acceleration)
            if linear_acceleration else None
        ),
        "peak_abs_linear_acceleration_mps2": max(
            (abs(value) for value in linear_acceleration), default=None
        ),
        "mean_abs_angular_acceleration_radps2": (
            statistics.fmean(abs(value) for value in angular_acceleration)
            if angular_acceleration else None
        ),
        "peak_abs_angular_acceleration_radps2": max(
            (abs(value) for value in angular_acceleration), default=None
        ),
        **events,
    }
    jerk = {
        "mean_abs_linear_jerk_mps3": (
            statistics.fmean(abs(value) for value in linear_jerk)
            if linear_jerk else None
        ),
        "peak_abs_linear_jerk_mps3": max((abs(value) for value in linear_jerk), default=None),
        "mean_abs_angular_jerk_radps3": (
            statistics.fmean(abs(value) for value in angular_jerk)
            if angular_jerk else None
        ),
        "peak_abs_angular_jerk_radps3": max((abs(value) for value in angular_jerk), default=None),
        "valid_linear_jerk_sample_count": len(linear_jerk),
        "valid_angular_jerk_sample_count": len(angular_jerk),
        "derivative_method": (
            "finite differences using source simulation-time intervals; intervals "
            "exceeding max_valid_gap_sec are omitted"
        ),
    }
    fs = _config_value(config, "sparc_sampling_hz")
    if fs is None and len(velocity_samples) > 1:
        intervals = [
            second["t"] - first["t"]
            for first, second in zip(velocity_samples, velocity_samples[1:])
            if 0 < second["t"] - first["t"] <= max_gap
        ]
        fs = 1.0 / statistics.median(intervals) if intervals else None
    if fs is None or fs <= 0:
        sparc = {
            "translational": {"value": None, "reason": "sampling frequency unavailable"},
            "rotational": {"value": None, "reason": "sampling frequency unavailable"},
        }
        warnings.append({"code": "sparc_sampling_rate_unavailable"})
    else:
        padlevel = int(_config_value(config, "sparc_padlevel", 4) or 4)
        cutoff = _config_value(config, "sparc_cutoff_hz", 10.0) or 10.0
        amplitude_threshold = _config_value(config, "sparc_amplitude_threshold", 0.05) or 0.05
        sparc = {
            "translational": _sparc_longest_segment(
                trajectory, "speed", max_gap, fs, padlevel, cutoff, amplitude_threshold
            ),
            "rotational": _sparc_longest_segment(
                trajectory, "angular_z", max_gap, fs, padlevel, cutoff, amplitude_threshold
            ),
            "sampling_frequency_hz": fs,
            "cutoff_frequency_hz": cutoff,
            "padding_level": padlevel,
            "amplitude_threshold": amplitude_threshold,
            "source": (
                "siva82kb/SPARC scripts/smoothness.py sparc(movement, fs, padlevel=4, "
                "fc=10.0, amp_th=0.05); negative spectral arc-length convention"
            ),
            "source_version": "master branch inspected 2026-02-19; no immutable commit pinned",
        }
        if sparc["translational"]["value"] is None:
            warnings.append(
                {
                    "code": "sparc_translational_unavailable",
                    "reason": sparc["translational"]["reason"],
                }
            )

    horizon_values = config.get("rb_horizons_s", [0.5, 1.0, 2.0])
    if not isinstance(horizon_values, list):
        horizon_values = [0.5, 1.0, 2.0]
        warnings.append(
            {
                "code": "invalid_rb_horizons",
                "detail": "Expected a list; using methodology horizons",
            }
        )
    gp_samples = []
    gp_alignment_rejected = 0
    for row in raw["gp"]:
        prediction_stamp = _number(row.get("prediction_stamp_sim_s"))
        if prediction_stamp is None:
            prediction_stamp = _number(row.get("source_stamp_sim_s"))
        robot_stamp = _number(row.get("robot_state_stamp_sim_s"))
        scan_stamp = _number(row.get("scan_source_stamp_sim_s"))
        std_values = _vector(row.get("predictive_std_physical"), 2)
        if (
            row.get("uncertainty_valid") is True
            and prediction_stamp is not None
            and robot_stamp is not None
            and scan_stamp is not None
            and std_values is not None
            and std_values[0] >= 0.0
        ):
            if (
                abs(prediction_stamp - robot_stamp) > gp_state_alignment
                or abs(scan_stamp - robot_stamp) > gp_scan_alignment
            ):
                gp_alignment_rejected += 1
                continue
            gp_samples.append(
                {
                    "t": robot_stamp,
                    "prediction_stamp_sim_s": prediction_stamp,
                    "sigma_v": std_values[0],
                }
            )
        elif row.get("uncertainty_valid") is True:
            gp_alignment_rejected += 1
    gp_samples.sort(key=lambda item: item["t"])
    if gp_alignment_rejected:
        warnings.append(
            {
                "code": "gp_uncertainty_alignment_rejected",
                "sample_count": gp_alignment_rejected,
                "reason": "Missing or out-of-tolerance prediction/odom/scan timestamp association",
            }
        )
    rb: dict[str, Any] = {}
    for raw_horizon in horizon_values:
        horizon = _number(raw_horizon)
        if horizon is None or horizon <= 0:
            continue
        observations = []
        for gp in gp_samples:
            nearest = min(
                social_series,
                key=lambda item: abs(item["timestamp_sim_s"] - gp["t"]),
                default=None,
            )
            if (
                nearest is None
                or abs(nearest["timestamp_sim_s"] - gp["t"]) > gp_state_alignment
                or nearest["minimum_human_distance_m"] is None
            ):
                continue
            start = gp["t"]
            end = start + horizon
            future = [
                item for item in social_series
                if start < item["timestamp_sim_s"] <= end
            ]
            if not future or social_series[-1]["timestamp_sim_s"] < end:
                continue
            surrounding = [
                item for item in social_series
                if item["timestamp_sim_s"] <= end
                and item["timestamp_sim_s"] >= start - max_gap
            ]
            if any(item["sii"] is None for item in future):
                continue
            if any(
                second["timestamp_sim_s"] - first["timestamp_sim_s"] > max_gap
                for first, second in zip(surrounding, surrounding[1:])
            ):
                continue
            if future[0]["timestamp_sim_s"] - start > max_gap:
                continue
            if end - future[-1]["timestamp_sim_s"] > max_gap:
                continue
            label = int(max(float(item["sii"]) for item in future) > sii_tc)
            observations.append(
                {
                    "sigma_v": gp["sigma_v"],
                    "proximity_score": -float(nearest["minimum_human_distance_m"]),
                    "label": label,
                }
            )
        labels = [item["label"] for item in observations]
        uncertainty_auc = _rank_auc(
            [item["sigma_v"] for item in observations], labels
        ) if observations else None
        proximity_auc = _rank_auc(
            [item["proximity_score"] for item in observations], labels
        ) if observations else None
        positive = sum(label == 1 for label in labels)
        negative = sum(label == 0 for label in labels)
        rb_value = 2.0 * uncertainty_auc - 1.0 if uncertainty_auc is not None else None
        if not gp_samples:
            status = (
                "not_applicable"
                if "non-gp" in str(metadata.get("policy_name", "")).lower()
                else "unavailable"
            )
            warning_reason = "No genuine GP predictive uncertainty samples"
        elif positive == 0 or negative == 0:
            status = "unavailable"
            warning_reason = "Future labels contain only one class"
        else:
            status = "available"
            warning_reason = None
        rb[str(horizon)] = {
            "status": status,
            "RB": rb_value,
            "uncertainty_AUROC": uncertainty_auc,
            "proximity_AUROC": proximity_auc,
            "uncertainty_minus_proximity_AUROC": (
                uncertainty_auc - proximity_auc
                if uncertainty_auc is not None and proximity_auc is not None
                else None
            ),
            "positive_sample_count": positive,
            "negative_sample_count": negative,
            "valid_aligned_sample_count": len(observations),
            "future_horizon_s": horizon,
            "future_violation_threshold": sii_tc,
            "strict_future_interval": "(t, t+k]",
            "complete_horizon_required": True,
            "distinct_future_violation_episode_count": (
                sii["psychological"]["episode_count"] if sii["available"] else None
            ),
            "unavailable_reason": warning_reason,
        }
        if warning_reason:
            warnings.append(
                {
                    "code": "rb_horizon_unavailable",
                    "horizon_s": horizon,
                    "reason": warning_reason,
                }
            )
    if not rb:
        warnings.append(
            {"code": "rb_unavailable", "reason": "No valid positive horizons configured"}
        )

    contacts = _collision_metrics(
        raw["contacts"],
        metadata,
        warnings,
        _config_value(config, "contact_merge_gap_sec", 0.25) or 0.25,
    )
    if len(trajectory) > 1:
        intervals = [
            second["t"] - first["t"]
            for first, second in zip(trajectory, trajectory[1:])
            if second["t"] > first["t"]
        ]
        observed_rate = 1.0 / statistics.median(intervals) if intervals else None
    else:
        observed_rate = None
    try:
        wall_duration = (
            datetime.fromisoformat(metadata["ended_wall_time_utc"])
            - datetime.fromisoformat(metadata["started_wall_time_utc"])
        ).total_seconds()
    except (KeyError, TypeError, ValueError):
        wall_duration = None
    obstacle_source = (
        metadata.get("recording_sources", {})
        .get("nonhuman_obstacle_distance", {})
        .get("available", False)
    )
    if not obstacle_source:
        warnings.append(
            {
                "code": "nonhuman_obstacle_distance_unavailable",
                "reason": (
                    "LaserScan is recorded but no validated human/obstacle "
                    "segmentation source is configured"
                ),
            }
        )
    metrics = {
        "run_id": metadata.get("run_id", directory.name),
        "policy_name": metadata.get("policy_name"),
        "gp_model_identity": metadata.get("gp_model_identity"),
        "arrival_reached": aq["arrival_reached"],
        "arrival_time_s": arrival_time,
        "path_length_m": path_length if trajectory else None,
        "path_duration_s": path_duration,
        "wall_duration_s": wall_duration,
        "initial_robot_pose_odom": (
            {
                "timestamp_sim_s": trajectory[0]["t"],
                "x_m": trajectory[0]["x"],
                "y_m": trajectory[0]["y"],
                "yaw_rad": trajectory[0]["yaw"],
                "frame_id": expected_odom_frame,
            }
            if trajectory else None
        ),
        "final_robot_pose_odom": (
            {
                "timestamp_sim_s": trajectory[-1]["t"],
                "x_m": trajectory[-1]["x"],
                "y_m": trajectory[-1]["y"],
                "yaw_rad": trajectory[-1]["yaw"],
                "frame_id": expected_odom_frame,
            }
            if trajectory else None
        ),
        "collision_count": contacts["collision_count"],
        "collision_duration_s": contacts["collision_duration_s"],
        "sii": sii,
        "sgi": sgi,
        "rmi": rmi,
        "aq": aq,
        "rb": rb,
        "sparc": sparc,
        "jerk": jerk,
        "motion": motion,
        "collisions": contacts,
        "commands": {
            "recorded_sample_count": len(raw["commands"]),
            "timestamp_policy": "logger callback receipt time; Twist has no message header",
        },
        "obstacles": {
            "closest_nonhuman_distance_m": None,
            "available": False,
            "reason": (
                "Raw LaserScan data is recorded, but no validated human/obstacle "
                "segmentation is available"
            ),
            "recorded_scan_count": len(raw["scans"]),
        },
        "data_quality": {
            "valid_robot_sample_count": valid_robot_count,
            "invalid_robot_sample_count": invalid_robot,
            "malformed_record_count": malformed,
            "valid_velocity_sample_count": len(velocity_samples),
            "recorded_scan_count": len(raw["scans"]),
            "valid_scan_record_count": sum(row.get("valid") is True for row in raw["scans"]),
            "valid_human_record_count": sum(len(values) for values in humans.values()),
            "invalid_human_record_count": invalid_humans,
            "valid_group_record_count": sum(
                row.get("transform_valid") is True for row in raw["groups"]
            ),
            "invalid_transform_record_count": sum(
                row.get("valid") is False for row in raw["transforms"]
            ),
            "observed_robot_sampling_frequency_hz": observed_rate,
            "excluded_long_path_intervals": omitted_path_intervals,
            "warnings": warnings,
        },
        "evaluation_parameters": {
            **effective_defaults,
            "d_c_m": dc,
            "d_p_m": dp,
            "robot_radius_m": robot_radius,
            "human_radius_m": human_radius,
            "rmi_threshold": rmi_threshold,
            "rb_horizons_s": horizon_values,
            "gp_state_alignment_max_sec": gp_state_alignment,
            "gp_scan_alignment_max_sec": gp_scan_alignment,
            "sparc_sampling_hz": fs,
            "max_valid_gap_source": (
                "metadata.evaluation_config"
                if "max_valid_gap_sec" in config else "evaluator default"
            ),
        },
    }
    warning_document = {
        "run_id": metrics["run_id"],
        "warning_count": len(warnings),
        "warnings": warnings,
        "unavailable_metrics": [
            name for name, available in (
                ("SII", sii["available"]),
                ("SGI", sgi_full_result is not None),
                ("RMI", rmi["available"]),
                ("AQ", aq["status"] == "available"),
                ("RB", any(item["status"] == "available" for item in rb.values())),
                ("collisions", contacts["available"]),
            )
            if not available
        ],
    }
    path_length_text = (
        metrics["path_length_m"]
        if metrics["path_length_m"] is not None
        else "unavailable"
    )
    report_lines = [
        f"Trajectory evaluation: {metrics['run_id']}",
        f"Policy: {metrics['policy_name']}",
        f"Valid robot samples: {valid_robot_count}; velocity samples: {len(velocity_samples)}",
        f"Duration: {path_duration if path_duration is not None else 'unavailable'} s",
        (
            f"Path length: {path_length_text} m"
        ),
        (
            f"Arrival: {aq['arrival_reached']}; AQ: "
            f"{aq['score'] if aq['score'] is not None else 'unavailable'}"
        ),
        (
            f"SII available: {sii['available']}; SGI available: "
            f"{sgi_full_result is not None}; RMI available: {rmi['available']}"
        ),
        (
            f"Collision data available: {contacts['available']}; "
            f"collision count: {contacts['collision_count']}"
        ),
        f"SPARC translational: {sparc['translational'].get('value', 'unavailable')}",
        f"Warnings: {len(warnings)}",
        "",
        "Unavailable metrics are null and described in evaluation_warnings.json.",
    ]
    return metrics, warning_document, "\n".join(report_lines) + "\n"


def _write_json_atomic(path: Path, value: dict[str, Any]) -> None:
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(
        json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    temporary.replace(path)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Evaluate one completed social-navigation run")
    parser.add_argument(
        "--run-dir", required=True, help="Run directory written by trajectory_logger"
    )
    arguments = parser.parse_args(argv)
    run_dir = Path(arguments.run_dir).expanduser().resolve()
    if not run_dir.is_dir():
        parser.error(f"Run directory does not exist: {run_dir}")
    try:
        metrics, warnings, report = evaluate_run(run_dir)
        _write_json_atomic(run_dir / "metrics.json", metrics)
        _write_json_atomic(run_dir / "evaluation_warnings.json", warnings)
        report_temp = run_dir / "report.txt.tmp"
        report_temp.write_text(report, encoding="utf-8")
        report_temp.replace(run_dir / "report.txt")
    except (OSError, ValueError, TypeError) as error:
        print(f"Evaluation failed: {error}", file=sys.stderr)
        return 1
    print(f"Evaluation written to {run_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
