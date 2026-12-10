import json
import math
import tempfile
import unittest
from pathlib import Path

from trajectory_logger.trajectory_evaluator import (
    _motion_events,
    _rank_auc,
    _sparc,
    _violation_summary,
    evaluate_run,
    main,
)
from trajectory_logger.trajectory_logger import (
    TrajectoryLogger,
    _claim_evaluation_marker,
)
from std_msgs.msg import String


def quaternion(yaw):
    return [0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)]


def robot_row(t, x=0.0, y=0.0, yaw=0.0, linear=0.0, angular=0.0):
    return {
        "source_stamp_sim_s": t,
        "frame_id": "odom",
        "child_frame_id": "base_footprint",
        "position_odom_m": [x, y, 0.0],
        "orientation_odom_xyzw": quaternion(yaw),
        "yaw_odom_rad": yaw,
        "linear_velocity_body_mps": [linear, 0.0, 0.0],
        "angular_velocity_body_radps": [0.0, 0.0, angular],
        "linear_x_mps": linear,
        "angular_z_radps": angular,
        "speed_mps": abs(linear),
        "valid": True,
    }


def human_row(actor_id, t, x, y=0.0, yaw=math.pi, speed=0.0):
    return {
        "actor_id": actor_id,
        "source_stamp_sim_s": t,
        "source_frame": "world",
        "target_frame": "odom",
        "world_pose": {
            "position": [x, y, 0.0],
            "orientation": quaternion(yaw),
        },
        "odom_pose": {
            "position": [x, y, 0.0],
            "orientation": quaternion(yaw),
        },
        "odom_velocity": {
            "speed_mps": speed,
            "linear_mps": [speed, 0.0, 0.0],
        },
        "transform_valid": True,
    }


def group_row(t, center_x=0.0, radius=1.0, polygon=None):
    return {
        "group_id": "group-a",
        "member_ids": ["person-a", "person-b", "person-c"],
        "geometry_source": "synthetic",
        "transform_stamp_sim_s": t,
        "center_world": [center_x, 0.0, 0.0],
        "center_odom": [center_x, 0.0, 0.0],
        "interaction_radius_m": radius,
        "o_space_polygon_odom": polygon,
        "transform_valid": True,
    }


def target_row(t, x=2.0, y=0.0, yaw=0.0):
    return {
        "target_id": "target-a",
        "group_id": "group-a",
        "transform_stamp_sim_s": t,
        "world_pose": {"position": [x, y, 0.0], "orientation": quaternion(yaw)},
        "odom_pose": {"position": [x, y, 0.0], "orientation": quaternion(yaw)},
        "position_tolerance_m": 0.05,
        "heading_tolerance_rad": 0.1,
        "transform_valid": True,
    }


def write_jsonl(path, rows):
    path.write_text(
        "".join(json.dumps(row, allow_nan=False) + "\n" for row in rows),
        encoding="utf-8",
    )


def make_run(
    directory,
    robot,
    humans=None,
    groups=None,
    targets=None,
    gp=None,
    contacts=None,
    config=None,
    target_config=True,
    contact_available=False,
):
    directory.mkdir(parents=True, exist_ok=True)
    metadata = {
        "run_id": "synthetic",
        "policy_name": "synthetic_gp",
        "target_world": (
            {"target_id": "target-a", "group_id": "group-a"}
            if target_config else None
        ),
        "evaluation_config": config or {},
        "recording_sources": {
            "contacts": {
                "available": contact_available,
                "unavailable_reason": "not configured",
            }
        },
    }
    (directory / "metadata.json").write_text(json.dumps(metadata), encoding="utf-8")
    streams = {
        "trajectory.jsonl": robot,
        "humans.jsonl": humans or [],
        "groups.jsonl": groups or [],
        "target.jsonl": targets or [],
        "gp_predictions.jsonl": gp or [],
        "contacts.jsonl": contacts or [],
        "commands.jsonl": [],
        "transforms.jsonl": [],
    }
    for filename, rows in streams.items():
        write_jsonl(directory / filename, rows)


class TrajectoryEvaluatorTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.root = Path(self.temp.name)

    def tearDown(self):
        self.temp.cleanup()

    def test_sii_at_personal_and_physical_distance_thresholds(self):
        path = self.root / "sii"
        make_run(
            path,
            [robot_row(0.0), robot_row(1.0)],
            [human_row("person-a", 0.0, 0.9), human_row("person-a", 1.0, 0.5)],
            config={
                "d_c_m": 0.9,
                "d_p_m": 0.5,
                "human_interpolation_max_gap_sec": 1.1,
            },
            target_config=False,
        )
        metrics, _, _ = evaluate_run(path)
        values = [entry["sii"] for entry in metrics["sii"]["time_series"]]
        self.assertAlmostEqual(values[0], math.exp(-2.0))
        self.assertAlmostEqual(
            metrics["sii"]["physical_distance"]["threshold"],
            math.exp(-(0.5**2) / (2.0 * 0.45**2)),
        )
        self.assertAlmostEqual(values[1], metrics["sii"]["physical_distance"]["threshold"])

    def test_sgi_at_center_and_interaction_boundary(self):
        path = self.root / "sgi"
        make_run(
            path,
            [robot_row(0.0), robot_row(1.0, x=1.0)],
            groups=[group_row(0.0), group_row(1.0)],
            target_config=False,
        )
        metrics, _, _ = evaluate_run(path)
        values = [row["sgi"] for row in metrics["sgi"]["time_series"]]
        self.assertAlmostEqual(values[0], 1.0)
        self.assertAlmostEqual(values[1], math.exp(-2.0))

    def test_rmi_uses_actual_velocity_and_heading(self):
        path = self.root / "rmi"
        robot = [robot_row(0.0, linear=0.5), robot_row(0.5, linear=0.5)]
        humans = [
            human_row("person-a", 0.0, 2.0, yaw=math.pi, speed=0.0),
            human_row("person-a", 0.5, 2.0, yaw=math.pi, speed=0.0),
        ]
        make_run(
            path,
            robot,
            humans,
            config={"d_c_m": 0.9, "human_interpolation_max_gap_sec": 0.6},
            target_config=False,
        )
        metrics, _, _ = evaluate_run(path)
        self.assertAlmostEqual(metrics["rmi"]["time_series"][0]["value"], 1.25)
        self.assertTrue(metrics["rmi"]["available"])

    def test_rmi_stationary_approaching_and_receding_headings(self):
        def score(robot_yaw, robot_speed, human_yaw, human_speed):
            path = self.root / f"rmi-{robot_yaw}-{robot_speed}-{human_yaw}"
            make_run(
                path,
                [
                    robot_row(0.0, yaw=robot_yaw, linear=robot_speed),
                    robot_row(0.5, yaw=robot_yaw, linear=robot_speed),
                ],
                [
                    human_row("person-a", 0.0, 2.0, yaw=human_yaw, speed=human_speed),
                    human_row("person-a", 0.5, 2.0, yaw=human_yaw, speed=human_speed),
                ],
                config={"d_c_m": 0.9, "human_interpolation_max_gap_sec": 0.6},
                target_config=False,
            )
            metrics, _, _ = evaluate_run(path)
            return metrics["rmi"]["time_series"][0]["value"]

        self.assertAlmostEqual(score(0.0, 0.0, math.pi, 0.0), 1.0)
        self.assertAlmostEqual(score(0.0, 0.5, math.pi, 0.5), 1.5)
        self.assertAlmostEqual(score(math.pi, 0.5, 0.0, 0.5), 0.5)

    def test_path_does_not_bridge_long_missing_intervals(self):
        path = self.root / "path-gap"
        make_run(
            path,
            [robot_row(0.0), robot_row(1.0, x=10.0), robot_row(2.0, x=20.0)],
            config={"max_valid_gap_sec": 0.5},
            target_config=False,
        )
        metrics, _, _ = evaluate_run(path)
        self.assertEqual(metrics["path_length_m"], 0.0)
        self.assertEqual(metrics["data_quality"]["excluded_long_path_intervals"], 2)
        self.assertEqual(metrics["path_duration_s"], 2.0)

    def test_rb_single_future_label_class_is_unavailable(self):
        robot = [robot_row(index * 0.1) for index in range(31)]
        humans = [
            human_row("person-a", index * 0.1, 3.0, yaw=math.pi)
            for index in range(31)
        ]
        gp = [
            {
                "source_stamp_sim_s": t,
                "prediction_stamp_sim_s": t,
                "robot_state_stamp_sim_s": t,
                "scan_source_stamp_sim_s": t,
                "predictive_std_physical": [0.2, 0.0],
                "uncertainty_valid": True,
            }
            for t in (0.0, 0.5, 1.0)
        ]
        path = self.root / "rb-one-class"
        make_run(
            path,
            robot,
            humans,
            gp=gp,
            config={"d_c_m": 0.9, "rb_horizons_s": [0.5]},
            target_config=False,
        )
        metrics, _, _ = evaluate_run(path)
        result = metrics["rb"]["0.5"]
        self.assertEqual(result["status"], "unavailable")
        self.assertEqual(result["positive_sample_count"], 0)
        self.assertIsNone(result["RB"])

    def test_violation_episodes_and_integrated_severity_use_time(self):
        summary = _violation_summary(
            [
                {"t": 0.0, "value": 0.0},
                {"t": 0.5, "value": 2.0},
                {"t": 1.5, "value": 2.0},
                {"t": 2.0, "value": 0.0},
            ],
            1.0,
            1.0,
            0.0,
        )
        self.assertEqual(summary["episode_count"], 1)
        self.assertEqual(summary["violation_percentage"], 50.0)
        self.assertAlmostEqual(summary["integrated_severity"], 1.5)
        self.assertAlmostEqual(summary["total_violation_duration_s"], 1.0)

    def test_aq_arrival_failure_and_group_crossing_deduplication(self):
        polygon = [[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]]
        robot = [
            robot_row(0.0, x=-2.0),
            robot_row(0.5, x=-0.5),
            robot_row(1.0, x=0.5),
            robot_row(1.5, x=2.0),
        ]
        path = self.root / "aq"
        make_run(
            path,
            robot,
            groups=[group_row(t, polygon=polygon) for t in (0.0, 0.5, 1.0, 1.5)],
            targets=[target_row(t) for t in (0.0, 0.5, 1.0, 1.5)],
            target_config=True,
        )
        metrics, _, _ = evaluate_run(path)
        self.assertTrue(metrics["aq"]["arrival_reached"])
        self.assertEqual(metrics["aq"]["group_crossing_count"], 1)
        self.assertGreater(metrics["aq"]["score"], 0.0)

        failed = self.root / "aq-failed"
        make_run(
            failed,
            [robot_row(0.0, x=-2.0), robot_row(1.0, x=-1.5)],
            groups=[
                group_row(
                    0.0,
                    polygon=[[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]],
                ),
                group_row(
                    1.0,
                    polygon=[[-1.0, -1.0], [1.0, -1.0], [1.0, 1.0], [-1.0, 1.0]],
                ),
            ],
            targets=[target_row(0.0), target_row(1.0)],
            target_config=True,
        )
        failed_metrics, _, _ = evaluate_run(failed)
        self.assertFalse(failed_metrics["aq"]["arrival_reached"])
        self.assertEqual(failed_metrics["aq"]["score"], 0.0)

    def test_rb_predictive_uncertainty_and_one_class_handling(self):
        robot = [robot_row(i / 10.0) for i in range(51)]
        humans = []
        for index in range(51):
            t = index / 10.0
            distance = max(0.2, 2.0 - 0.8 * t)
            humans.append(human_row("person-a", t, distance, yaw=math.pi, speed=0.0))
        gp = []
        for t, uncertainty in ((0.0, 0.1), (0.25, 0.1), (1.0, 1.0), (1.5, 1.0)):
            gp.append(
                {
                    "source_stamp_sim_s": t,
                    "prediction_stamp_sim_s": t,
                    "robot_state_stamp_sim_s": t,
                    "scan_source_stamp_sim_s": t,
                    "predictive_std_physical": [uncertainty, 0.0],
                    "uncertainty_valid": True,
                }
            )
        path = self.root / "rb"
        make_run(
            path,
            robot,
            humans,
            gp=gp,
            config={
                "d_c_m": 0.9,
                "human_interpolation_max_gap_sec": 0.2,
                "rb_horizons_s": [1.0],
            },
            target_config=False,
        )
        metrics, _, _ = evaluate_run(path)
        horizon = metrics["rb"]["1.0"]
        self.assertEqual(horizon["status"], "available")
        self.assertEqual(horizon["RB"], 1.0)
        self.assertEqual(horizon["proximity_AUROC"], 1.0)

        self.assertIsNone(_rank_auc([0.1, 0.2], [1, 1]))

    def test_path_duration_motion_and_collision_deduplication(self):
        robot = [
            robot_row(0.0, x=0.0, linear=0.2),
            robot_row(0.1, x=0.02, linear=0.2),
            robot_row(0.2, x=0.04, linear=0.0),
            robot_row(0.3, x=0.04, linear=-0.1),
            robot_row(0.4, x=0.03, linear=-0.1),
            robot_row(0.5, x=0.02, linear=-0.1),
        ]
        path = self.root / "motion"
        contacts = [
            {
                "source_stamp_sim_s": t,
                "valid": True,
                "contact_active": True,
                "robot_involved": True,
                "collision1_name": "tiago_lite::base",
                "collision2_name": "person-a::body",
                "classification": "robot_human",
            }
            for t in (0.0, 0.1, 0.8)
        ]
        make_run(
            path,
            robot,
            contacts=contacts,
            config={"contact_merge_gap_sec": 0.2, "reversal_persistence_sec": 0.1},
            target_config=False,
            contact_available=True,
        )
        metrics, _, _ = evaluate_run(path)
        self.assertAlmostEqual(metrics["path_length_m"], 0.06)
        self.assertAlmostEqual(metrics["path_duration_s"], 0.5)
        self.assertEqual(metrics["collisions"]["collision_count"], 2)
        self.assertEqual(metrics["collisions"]["robot_human_count"], 2)
        self.assertEqual(metrics["motion"]["abrupt_stop_count"], 1)
        self.assertEqual(metrics["motion"]["reversal_count"], 1)

    def test_sparc_preserves_negative_sign_and_rejects_short_signal(self):
        signal = [math.sin(2.0 * math.pi * index / 32.0) for index in range(128)]
        value = _sparc(signal, 50.0, 4, 10.0, 0.05)
        self.assertLessEqual(value, 0.0)
        with self.assertRaisesRegex(ValueError, "at least three"):
            _sparc([1.0, 2.0], 50.0, 4, 10.0, 0.05)

    def test_heading_change_events_are_not_counted_per_sample(self):
        samples = [
            {"t": index * 0.1, "yaw": index * 0.1, "speed": 0.0, "linear_x": 0.0,
             "angular_z": 0.0, "velocity_valid": True}
            for index in range(21)
        ]
        result = _motion_events(
            samples,
            0.2,
            {"heading_change_threshold_rad": 1.0, "heading_event_min_separation_sec": 1.0},
        )
        self.assertEqual(result["heading_change_count"], 2)

    def test_completion_event_and_evaluation_marker_are_exactly_once(self):
        class FakeLogger:
            def __init__(self):
                self.completions = []
                self.diagnostics = []

            def get_logger(self):
                class Log:
                    def error(self, _message):
                        pass
                return Log()

            def _record_diagnostic(self, *args, **kwargs):
                self.diagnostics.append((args, kwargs))

            def _finalize_and_evaluate(self, *args):
                self.completions.append(args)

        fake = FakeLogger()
        TrajectoryLogger._experiment_complete_callback(
            fake, String(data='{"status":"completed","reason":"mission finished"}')
        )
        TrajectoryLogger._experiment_complete_callback(
            fake, String(data='{"status":"manual_stop","reason":"operator stop"}')
        )
        self.assertEqual(
            fake.completions[0],
            ("completed", "mission finished", "/experiment/complete"),
        )
        self.assertEqual(
            fake.completions[1],
            ("manual_stop", "operator stop", "/experiment/complete"),
        )
        self.assertTrue(_claim_evaluation_marker(self.root))
        self.assertFalse(_claim_evaluation_marker(self.root))
        self.assertTrue((self.root / "evaluation.triggered").is_file())

    def test_missing_sources_are_unavailable_not_zero(self):
        path = self.root / "missing"
        make_run(path, [robot_row(0.0)], target_config=False)
        metrics, warnings, _ = evaluate_run(path)
        self.assertFalse(metrics["sii"]["available"])
        self.assertFalse(metrics["rmi"]["available"])
        self.assertIsNone(metrics["collision_count"])
        self.assertIn("collisions", warnings["unavailable_metrics"])

    def test_cli_writes_all_evaluation_outputs(self):
        path = self.root / "cli"
        make_run(path, [robot_row(0.0), robot_row(1.0, x=1.0)], target_config=False)
        self.assertEqual(main(["--run-dir", str(path)]), 0)
        for filename in ("metrics.json", "report.txt", "evaluation_warnings.json"):
            self.assertTrue((path / filename).is_file())
        self.assertTrue(json.loads((path / "metrics.json").read_text())["data_quality"])


if __name__ == "__main__":
    unittest.main()
